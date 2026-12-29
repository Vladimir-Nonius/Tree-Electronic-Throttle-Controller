//! Память, которую сброс не стирает: состояние контроллера в двух копиях и записи о неисправностях поездки (STRT-05, STOR-19).
//!
//! Копии пишут по очереди, по одной за цикл. Сброс застал запись посередине, значит, цела другая копия.
use crate::safety::RETAINED_SIZE;
use crate::safety::faults::FAULT_COUNT;
use crate::safety::limits::{RESET_COUNT_LIMIT, RESET_WINDOW_S};
use crate::safety::retained::{Reader, Writer, checksum};
use crate::safety::storage::{KEPT_BYTES, KeptRecord};

/// Сколько последних сбросов помним: больше предела на один, чтобы увидеть, что он превышен.
const RESETS_KEPT: usize = RESET_COUNT_LIMIT as usize + 1;

/// Что слой платы помнит о поездке сам, кроме состояния контроллера.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ride {
    /// Контрольная сумма программы, которая ведёт поездку. Состояние другой программы читать нельзя.
    program_checksum: u32,
    /// Циклы с начала счёта, сброс их не обнуляет. По ним видно, какая копия новее и как давно были сбросы.
    clock_ms: u32,
    pub ignition_on: bool,
    /// Когда были последние сбросы, новый первым.
    resets_ms: [Option<u32>; RESETS_KEPT],
}

impl Ride {
    pub fn new(program_checksum: u32) -> Self {
        Self { program_checksum, clock_ms: 0, ignition_on: false, resets_ms: [None; RESETS_KEPT] }
    }

    /// Ещё один цикл.
    pub fn tick(&mut self) {
        self.clock_ms = self.clock_ms.saturating_add(1);
    }

    /// Процессор сбросился в пути.
    pub fn note_reset(&mut self) {
        self.resets_ms.rotate_right(1);
        if let Some(newest) = self.resets_ms.first_mut() {
            *newest = Some(self.clock_ms);
        }
    }

    /// Сколько сбросов было за последние `reset_window_s`.
    pub fn reset_count(&self) -> u8 {
        let recent = |reset_ms: &&u32| self.clock_ms.saturating_sub(**reset_ms) < RESET_WINDOW_S.saturating_mul(1000);
        self.resets_ms.iter().flatten().filter(recent).count() as u8
    }

    fn save(&self, to: &mut Writer) {
        to.u32(self.program_checksum);
        to.u32(self.clock_ms);
        to.bool(self.ignition_on);
        for reset_ms in self.resets_ms {
            to.bool(reset_ms.is_some());
            to.u32(reset_ms.unwrap_or(0));
        }
    }

    fn load(from: &mut Reader) -> Option<Self> {
        let (program_checksum, clock_ms, ignition_on) = (from.u32()?, from.u32()?, from.bool()?);
        let mut resets_ms = [None; RESETS_KEPT];
        for reset_ms in &mut resets_ms {
            *reset_ms = from.bool()?.then_some(from.u32()?);
        }
        Some(Self { program_checksum, clock_ms, ignition_on, resets_ms })
    }
}

const RIDE_BYTES: usize = 4 + 4 + 1 + 5 * RESETS_KEPT;
const SUM_BYTES: usize = 4;

/// Одна копия. Состояние контроллера уже содержит свою контрольную сумму, у остального она своя.
#[derive(Clone, Debug)]
struct Copy {
    ride: [u8; RIDE_BYTES + SUM_BYTES],
    controller: [u8; RETAINED_SIZE],
}

impl Copy {
    const BLANK: Self = Self { ride: [0; RIDE_BYTES + SUM_BYTES], controller: [0; RETAINED_SIZE] };

    /// `None`: копия повреждена или пуста.
    fn ride(&self) -> Option<Ride> {
        let whole = |bytes: &[u8]| bytes.split_last_chunk().is_some_and(|(body, sum)| checksum(body) == u32::from_le_bytes(*sum));
        (whole(&self.ride) && whole(&self.controller)).then(|| Ride::load(&mut Reader::new(&self.ride)))?
    }
}

/// Вся память, которую сброс не стирает. Состоит из одних байтов: после включения питания в ней может лежать что угодно.
#[derive(Clone, Debug)]
pub struct Kept {
    copies: [Copy; 2],
    records: [KeptRecord; FAULT_COUNT],
}

impl Kept {
    pub const fn new() -> Self {
        Self { copies: [Copy::BLANK, Copy::BLANK], records: [[0; KEPT_BYTES]; FAULT_COUNT] }
    }

    /// Поездка, которую прервал сброс: её вела эта же программа, и зажигание было включено. Ответ: что помнил слой платы и
    /// состояние контроллера, из новой целой копии.
    pub fn interrupted_ride(&self, program_checksum: u32) -> Option<(Ride, &[u8])> {
        let copies = self.copies.iter().filter_map(|copy| Some((copy.ride()?, &copy.controller[..])));
        let newest = copies.filter(|(ride, _)| ride.program_checksum == program_checksum).max_by_key(|(ride, _)| ride.clock_ms);
        newest.filter(|(ride, _)| ride.ignition_on)
    }

    pub fn records(&self) -> &[KeptRecord; FAULT_COUNT] {
        &self.records
    }

    /// Прошлая поездка закончилась: всё, что от неё осталось, больше не нужно.
    pub fn forget(&mut self) {
        *self = Self::new();
    }

    /// Каждый цикл: чётный пишет одну копию, нечётный другую.
    pub fn save_ride(&mut self, ride: &Ride, controller: &[u8; RETAINED_SIZE]) {
        let [even, odd] = &mut self.copies;
        let copy = if ride.clock_ms.is_multiple_of(2) { even } else { odd };
        if let Some((body, sum)) = copy.ride.split_last_chunk_mut::<SUM_BYTES>() {
            ride.save(&mut Writer::new(body));
            *sum = checksum(body).to_le_bytes();
        }
        copy.controller = *controller;
    }

    pub fn save_record(&mut self, row: usize, record: KeptRecord) {
        if let Some(slot) = self.records.get_mut(row) {
            *slot = record;
        }
    }
}

impl Default for Kept {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::safety::Controller;

    const PROGRAM: u32 = 0xC0DE;

    /// Поездка из стольких циклов.
    fn ridden(cycles: u32) -> (Kept, Ride, [u8; RETAINED_SIZE]) {
        let (mut kept, mut ride) = (Kept::new(), Ride::new(PROGRAM));
        ride.ignition_on = true;
        let state = Controller::new(None).retained();
        for _ in 0..cycles {
            ride.tick();
            kept.save_ride(&ride, &state);
        }
        (kept, ride, state)
    }

    #[test]
    fn newest_copy_is_returned() {
        for cycles in 1..5 {
            let (kept, ride, state) = ridden(cycles);
            assert_eq!(kept.interrupted_ride(PROGRAM), Some((ride, &state[..])));
        }
    }

    /// STRT-05. Новая копия испорчена в любом байте: берут прежнюю, она на цикл старше. Испорчены обе: поездки нет (STRT-06).
    #[test]
    fn damaged_copy_is_not_used() {
        let (kept, _, _) = ridden(10);
        let spoil = |kept: &mut Kept, copy: usize, at: usize| {
            let copy = &mut kept.copies[copy];
            *copy.ride.iter_mut().chain(&mut copy.controller).nth(at).unwrap() ^= 0x10;
        };
        for at in 0..RIDE_BYTES + SUM_BYTES + RETAINED_SIZE {
            let mut one_bad = kept.clone();
            spoil(&mut one_bad, 0, at);
            assert_eq!(one_bad.interrupted_ride(PROGRAM).unwrap().0.clock_ms, 9, "{at}");
            spoil(&mut one_bad, 1, at / 2);
            assert_eq!(one_bad.interrupted_ride(PROGRAM), None, "{at}");
        }
    }

    /// Чужая программа, выключенное зажигание, забытая поездка, любой мусор после включения питания: продолжать нечего.
    #[test]
    fn nothing_to_continue() {
        let (mut kept, mut ride, state) = ridden(10);
        assert_eq!(kept.interrupted_ride(PROGRAM + 1), None);
        ride.ignition_on = false;
        ride.tick();
        kept.save_ride(&ride, &state);
        assert_eq!(kept.interrupted_ride(PROGRAM), None, "прежняя копия ещё цела, но она старше");
        let (mut kept, _, _) = ridden(10);
        kept.forget();
        assert_eq!(kept.interrupted_ride(PROGRAM), None);
        for fill in [0, 0xFF, 0x55] {
            let copy = Copy { ride: [fill; RIDE_BYTES + SUM_BYTES], controller: [fill; RETAINED_SIZE] };
            let garbage = Kept { copies: [copy.clone(), copy], records: [[fill; KEPT_BYTES]; FAULT_COUNT] };
            assert_eq!(garbage.interrupted_ride(PROGRAM), None);
        }
    }

    /// Код 62: считают сбросы за последние 10 с, старые забывают.
    #[test]
    fn only_recent_resets_count() {
        let mut ride = Ride::new(PROGRAM);
        let mut counts = vec![];
        for _ in 0..8 {
            (0..1000).for_each(|_| ride.tick());
            ride.note_reset();
            counts.push(ride.reset_count());
        }
        assert_eq!(counts, [1, 2, 3, 4, 5, 6, 6, 6]);
        (0..5000).for_each(|_| ride.tick());
        assert_eq!(ride.reset_count(), 5);
        (0..5000).for_each(|_| ride.tick());
        assert_eq!(ride.reset_count(), 0);
    }
}
