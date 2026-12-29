//! Проверки хранения на модели памяти. Питание пропадает посреди записи, куски портятся и не пишутся.
use super::super::live_profile::LIVE_PROFILE;
use super::super::*;
use super::layout::{Contents, Kind, Record};
use super::*;
use crate::safety::limits::{FAULT_LOG_SIZE, PROFILE_VERSION};
use crate::safety::retained::Writer;
use std::cell::Cell;
use std::collections::{BTreeMap, HashMap, HashSet};

// ---------------------------------------------------------------- модель памяти

/// Простые случайные числа: одинаковые при каждом запуске.
struct Dice(Cell<u64>);

impl Dice {
    fn new(seed: u64) -> Self {
        Self(Cell::new(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1))
    }

    fn next(&self, count: u32) -> u32 {
        let mut state = self.0.get();
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        self.0.set(state);
        (state >> 32) as u32 % count
    }

    /// Нули, которые не успели появиться: часть битов осталась единицами.
    fn half_written(&self, piece: Piece) -> Piece {
        piece.map(|byte| byte | self.next(256) as u8)
    }
}

type Place = (usize, usize);

/// Память процессора: две области по `AREA_PIECES` кусков.
struct Chip {
    pieces: [Vec<Piece>; 2],
    /// Недописанный кусок читается то так, то иначе. Здесь второе показание, `None`: прочитать нельзя.
    shaky: HashMap<Place, Option<Piece>>,
    /// Куски, которые не записываются.
    bad: HashSet<Place>,
    dice: Dice,
    operations: u32,
    /// На какой по счёту операции пропадёт питание.
    cut_at: Option<u32>,
    power_lost: bool,
    writes: u32,
    erases: u32,
}

fn index(area: Area) -> usize {
    match area {
        Area::First => 0,
        Area::Second => 1,
    }
}

impl Chip {
    fn new() -> Self {
        Self {
            pieces: [vec![BLANK; AREA_PIECES], vec![BLANK; AREA_PIECES]],
            shaky: HashMap::new(),
            bad: HashSet::new(),
            dice: Dice::new(1),
            operations: 0,
            cut_at: None,
            power_lost: false,
            writes: 0,
            erases: 0,
        }
    }

    /// Копия памяти, у которой питание пропадёт на операции `cut_at` от этой минуты.
    fn copy_with_cut(&self, cut_at: Option<u32>, seed: u64) -> Self {
        Self {
            pieces: self.pieces.clone(),
            shaky: self.shaky.clone(),
            bad: self.bad.clone(),
            dice: Dice::new(seed),
            operations: 0,
            cut_at,
            power_lost: false,
            writes: 0,
            erases: 0,
        }
    }

    /// Начала всех копий по порядку: область, место, вид и инвертированная ли.
    fn heads(&self) -> Vec<(Place, Kind, bool)> {
        let mut heads = vec![];
        for (area, pieces) in self.pieces.iter().enumerate() {
            let mut piece = 0;
            while piece < AREA_PIECES {
                let head = layout::Head::recognise(pieces[piece]);
                heads.extend(head.map(|head| ((area, piece), head.kind, head.inverted)));
                piece += head.map_or(1, |head| head.kind.copy_pieces());
            }
        }
        heads
    }

    /// Последняя запись этого вида в области: места всех кусков первой и второй копии.
    fn last_record(&self, area: usize, kind: Kind) -> [Vec<Place>; 2] {
        let last = |inverted: bool| {
            let heads = self.heads();
            let ((_, first), ..) = *heads.iter().rfind(|head| head.0.0 == area && head.1 == kind && head.2 == inverted).unwrap();
            (first..first + kind.copy_pieces()).map(|piece| (area, piece)).collect()
        };
        [last(false), last(true)]
    }

    /// Занять место так, чтобы в конце области осталось ровно столько чистых кусков.
    fn leave_free(&mut self, area: usize, free: usize) {
        let used = self.pieces[area].iter().rposition(|piece| *piece != BLANK).map_or(0, |last| last + 1);
        self.pieces[area][used..AREA_PIECES - free].fill([0; PIECE_BYTES]);
    }

    /// Испортить кусок одним из трёх способов.
    fn damage(&mut self, (area, piece): Place, way: u32) {
        let before = self.pieces[area][piece];
        self.pieces[area][piece] = match way {
            0 => [0; PIECE_BYTES],
            1 => std::array::from_fn(|_| self.dice.next(256) as u8),
            _ => std::array::from_fn(|byte| before[byte] ^ u8::from(byte == 3)),
        };
    }

    fn power_on(&mut self, cut_at: Option<u32>) {
        (self.operations, self.cut_at, self.power_lost) = (0, cut_at, false);
    }

    /// Начало операции. `None`: питания уже нет. «Да»: оно пропадает сейчас.
    fn operation(&mut self) -> Option<bool> {
        if self.power_lost {
            return None;
        }
        self.operations += 1;
        self.power_lost = self.cut_at == Some(self.operations);
        Some(self.power_lost)
    }
}

impl Memory for Chip {
    fn read(&self, area: Area, piece: usize) -> Option<Piece> {
        let place = (index(area), piece);
        match self.shaky.get(&place) {
            Some(other) if self.dice.next(2) == 0 => *other,
            _ => self.pieces[place.0].get(piece).copied(),
        }
    }

    fn write(&mut self, area: Area, piece: usize, value: Piece) -> bool {
        let place = (index(area), piece);
        let Some(cut) = self.operation() else { return false };
        self.writes += 1;
        let before = self.pieces[place.0][piece];
        let looks_blank = before == BLANK || self.shaky.get(&place) == Some(&Some(BLANK));
        assert!(looks_blank || self.bad.contains(&place), "пишем не на чистое место: {place:?}");
        if cut {
            let torn = self.dice.half_written(value);
            self.pieces[place.0][piece] = torn;
            match self.dice.next(4) {
                0 => _ = self.shaky.insert(place, Some(value)),
                1 => _ = self.shaky.insert(place, Some(BLANK)),
                2 => _ = self.shaky.insert(place, None),
                _ => {}
            }
            return false;
        }
        if self.bad.contains(&place) {
            self.pieces[place.0][piece] = value.map(|byte| byte & 0x7F);
            return self.read(area, piece) == Some(value);
        }
        // запись легла поверх недописанного куска, который выглядел чистым: старые слабые нули могут проступить потом
        self.pieces[place.0][piece] = value;
        if self.shaky.remove(&place).is_some() && before != BLANK {
            let weak: Piece = std::array::from_fn(|byte| value[byte] & before[byte]);
            if weak != value {
                self.shaky.insert(place, Some(weak));
            }
        }
        self.read(area, piece) == Some(value)
    }

    fn erase(&mut self, area: Area) {
        let area = index(area);
        let Some(cut) = self.operation() else { return };
        self.erases += 1;
        if !cut {
            self.pieces[area].fill(BLANK);
            self.shaky.retain(|place, _| place.0 != area);
            return;
        }
        // питание пропало: память стирают страницами по порядку, а внутри последней страницы куски стёрты вразнобой
        let page = self.dice.next(17) as usize * 256;
        self.shaky.retain(|(shaky_area, piece), _| *shaky_area != area || *piece >= page + 256);
        for (index, piece) in self.pieces[area].iter_mut().enumerate() {
            *piece = match if index < page { 0 } else { self.dice.next(3) } {
                _ if index >= page + 256 => *piece,
                0 => BLANK,
                1 => self.dice.half_written(*piece),
                _ => *piece,
            };
        }
    }
}

// ---------------------------------------------------------------- данные

/// Паспорт с приметным номером.
fn throttle(id: u32) -> ThrottleProfile {
    ThrottleProfile { rest_pct: id as f32, ..LIVE_PROFILE }
}

fn grip(id: u16) -> GripProfile {
    let ends = SensorEnds { closed_raw: 1000 + id, open_raw: 60_000 };
    GripProfile { sensor_1: ends, sensor_2: ends, main_sensor: 2 }
}

fn fault(ignition_number: u32, code: u8, repeats: u16) -> FaultRecord {
    FaultRecord {
        code,
        level: 1,
        measured: Some(ignition_number as f32 + f32::from(code) / 128.0),
        limit: code.is_multiple_of(2).then_some(5.0),
        detail: code % 3,
        repeats,
        time_ms: u32::from(code) * 10,
        start_kind: StartKind::Ignition,
        grip_pct: Some(33.0),
        position_pct: None,
        engine_rpm: 3000.0,
    }
}

/// Выход контроллера, который ничего не делает: режим «отключено», моста нет.
fn idle() -> Outputs {
    let blank = Storage::read(&Chip::new());
    let inputs = Inputs {
        throttle_raw_1: 0,
        throttle_raw_2: 0,
        grip_raw_1: 0,
        grip_raw_2: 0,
        throttle_supply_v: 5.0,
        grip_supply_1_v: 5.0,
        grip_supply_2_v: 5.0,
        supply_v: 13.0,
        bridge_status: BridgeStatus::Ok,
        engine_rpm: 0.0,
        ecu_age_ms: 0,
        add_request_pct: 0.0,
        start_kind: StartKind::None,
        ignition_on: false,
        human_command: HumanCommand::None,
        throttle_profile: blank.throttle_profile(),
        grip_profile: blank.grip_profile(),
        throttle_profile_status: blank.throttle_profile_status(),
        grip_profile_status: blank.grip_profile_status(),
        computer_request_pct: None,
        reset_count: 0,
        cycle_late_count: 0,
        self_test_status: SelfTestStatus::Ok,
        monitor_question: 0,
    };
    let outputs = Controller::new(None).step(&inputs);
    assert!(outputs.mode == Mode::Off && !outputs.bridge_command.is_on());
    outputs
}

/// Включённый контроллер: хранение и то, что к нему приходит.
struct Unit {
    storage: Storage,
    outputs: Outputs,
    records: FaultRecords,
    ignition_on: bool,
}

impl Unit {
    /// Запуск процессора не после сброса в пути, затем включение зажигания.
    fn key_on(chip: &mut Chip) -> Self {
        let mut unit = Self::power_on(chip);
        unit.storage.begin_ride();
        unit
    }

    fn power_on(chip: &mut Chip) -> Self {
        let mut storage = Storage::read(chip);
        storage.put_in_order(chip);
        Self { storage, outputs: idle(), records: FaultRecords::new(), ignition_on: true }
    }

    /// Сброс в пути: память только читают.
    fn reset(chip: &Chip) -> Self {
        Self { storage: Storage::read(chip), outputs: idle(), records: FaultRecords::new(), ignition_on: true }
    }

    fn tick(&mut self, chip: &mut Chip) {
        self.storage.step(chip, &self.outputs, &self.records, self.ignition_on);
        (self.outputs.new_throttle_profile, self.outputs.new_grip_profile) = (None, None);
    }

    fn saved(&self) -> bool {
        self.storage.all_saved(&self.records, self.ignition_on)
    }

    /// Работать, пока всё не сохранено. Ответ: сколько циклов прошло. Питание пропало: `None`.
    fn save(&mut self, chip: &mut Chip) -> Option<u32> {
        for passed in 0..2000 {
            if chip.power_lost {
                return None;
            }
            if self.saved() && self.outputs.new_throttle_profile.is_none() && self.outputs.new_grip_profile.is_none() {
                return Some(passed);
            }
            self.tick(chip);
        }
        panic!("за 2000 циклов не сохранено");
    }

    fn throttle_id(&self) -> Option<u32> {
        let found = self.storage.throttle_profile_status() != ProfileStatus::Missing;
        found.then(|| self.storage.throttle_profile().rest_pct as u32)
    }

    fn grip_id(&self) -> Option<u16> {
        self.storage.grip_profile().map(|profile| profile.sensor_1.closed_raw - 1000)
    }

    fn log(&self, chip: &Chip) -> Vec<(u32, u8, u16)> {
        self.storage.saved_faults(chip).map(|(ignition_number, record)| (ignition_number, record.code, record.repeats)).collect()
    }
}

/// Память, в которой обе калибровки сохранены, а зажигание включали один раз.
fn calibrated_chip() -> Chip {
    let mut chip = Chip::new();
    let mut unit = Unit::key_on(&mut chip);
    unit.outputs.new_throttle_profile = Some(throttle(1));
    unit.tick(&mut chip);
    unit.outputs.new_grip_profile = Some(grip(1));
    unit.save(&mut chip);
    chip
}

// ---------------------------------------------------------------- что и когда записывают

/// Каждый вид данных занимает ровно столько байтов, сколько для него отведено, и читается без изменений.
#[test]
fn data_survives_unchanged() {
    fn check<T: PartialEq + std::fmt::Debug>(
        kind: Kind,
        value: T,
        write: impl Fn(&mut Writer, &T),
        read: impl Fn(&mut crate::safety::retained::Reader) -> Option<T>,
    ) {
        let mut free = 0;
        let record = Record::new(kind, 7, |to| {
            write(to, &value);
            free = to.free_bytes();
        });
        assert!(free < PIECE_BYTES, "{kind:?}: лишних байтов {free}");
        assert_eq!(record.data(read), Some(value));
    }
    check(Kind::Throttle, LIVE_PROFILE, layout::write_throttle, layout::read_throttle);
    check(Kind::Grip, grip(5), layout::write_grip, layout::read_grip);
    let contents =
        Contents { ignition_number: 70_000, throttle_number: 2, grip_number: 3, throttle_one_copy: 4, grip_one_copy: 5 };
    check(Kind::Contents, contents, |to, contents| contents.write(to), Contents::read);
    let record = (9, fault(9, 31, 700));
    check(Kind::Fault, record, |to, (ignition, record)| layout::write_fault(to, *ignition, record), layout::read_fault);
    let sizes = [Kind::Throttle, Kind::Grip, Kind::Contents, Kind::Fault].map(|kind| kind.pieces() * PIECE_BYTES);
    assert_eq!((sizes, RIDE_ROOM * PIECE_BYTES, PROFILES_ROOM * PIECE_BYTES), ([576, 48, 64, 96], 5744, 1520));
}

/// Байты паспорта номер 1. Изменились: у паспорта другой состав, `PROFILE_VERSION` нужно увеличить, а здесь записать
/// новую сумму. Иначе программа прочитает прежний паспорт неверно.
#[test]
fn profile_layout_belongs_to_its_version() {
    let mut bytes = [0; 512];
    let mut to = Writer::new(&mut bytes);
    layout::write_throttle(&mut to, &LIVE_PROFILE);
    layout::write_grip(&mut to, &grip(5));
    assert_eq!((PROFILE_VERSION, retained::checksum(&bytes)), (1, 0x9596_56D8));
}

/// STOR-01, CAL-09, IND-10. Новая память. Сохранено не сразу, а когда записаны паспорт, оглавление и исходный паспорт. Новый
/// паспорт действует со следующего включения зажигания, и после отключения питания тоже.
#[test]
fn calibration_survives_power_off() {
    let mut chip = Chip::new();
    let mut unit = Unit::key_on(&mut chip);
    let missing = (None, ProfileStatus::Missing);
    let throttle_now = |unit: &Unit| (unit.throttle_id(), unit.storage.throttle_profile_status());
    let grip_now = |unit: &Unit| (unit.grip_id(), unit.storage.grip_profile_status());
    assert_eq!((throttle_now(&unit), throttle_now(&unit), unit.save(&mut chip)), (missing, missing, Some(8)));
    unit.outputs.new_throttle_profile = Some(throttle(1));
    assert_eq!(unit.save(&mut chip), Some(72 + 8 + 72));
    unit.outputs.new_throttle_profile = Some(throttle(2));
    assert_eq!(unit.save(&mut chip), Some(72 + 8));
    unit.outputs.new_grip_profile = Some(grip(1));
    assert_eq!(unit.save(&mut chip), Some(6 + 8));
    assert_eq!((throttle_now(&unit), unit.grip_id()), (missing, None));
    unit.storage.begin_ride();
    let good = ((Some(2), ProfileStatus::Ok), (Some(1), ProfileStatus::Ok));
    assert_eq!((throttle_now(&unit), grip_now(&unit)), good);
    let unit = Unit::key_on(&mut chip);
    assert_eq!((throttle_now(&unit), grip_now(&unit)), good);
    assert_eq!(unit.storage.throttle_profile(), &throttle(2));
}

/// STOR-05. В других режимах не пишут ничего, в режиме «отключено» не больше одного куска за цикл.
#[test]
fn writes_one_piece_per_cycle_and_only_while_off() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    unit.outputs.new_throttle_profile = Some(throttle(2));
    unit.records.restore(fault(2, 31, 1));
    let modes = [Mode::StartCheck, Mode::Normal, Mode::ForcedClosing, Mode::OpenLoopClosing, Mode::ThrottleCalibration];
    let written = chip.writes;
    for mode in modes.into_iter().chain([Mode::GripCalibration]) {
        unit.outputs.mode = mode;
        for _ in 0..100 {
            unit.tick(&mut chip);
        }
        assert_eq!((chip.writes, unit.saved()), (written, false), "{mode:?}");
    }
    unit.outputs.mode = Mode::Off;
    while !unit.saved() {
        let before = chip.writes;
        unit.tick(&mut chip);
        assert_eq!(chip.writes, before + 1);
    }
    assert_eq!(chip.writes - written, 8 + 72 + 8 + 12);
}

/// Калибровку повторили, пока прежний паспорт ещё пишут. Сохранён последний.
#[test]
fn newer_calibration_replaces_the_unfinished_one() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    unit.outputs.new_throttle_profile = Some(throttle(2));
    for _ in 0..40 {
        unit.tick(&mut chip);
    }
    unit.outputs.new_throttle_profile = Some(throttle(3));
    unit.save(&mut chip);
    assert_eq!(Unit::key_on(&mut chip).throttle_id(), Some(3));
}

/// STOR-06, STOR-19. После сброса в пути память не изменяют. Записи поездки возвращаются из памяти, которую сброс не стирает,
/// а сохранённое второй раз не пишут.
#[test]
fn reset_only_reads_and_returns_the_records() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    let mut kept = [[0x5A; KEPT_BYTES]; FAULT_COUNT];
    kept[3] = [0; KEPT_BYTES];
    unit.records.restore(fault(2, 21, 1));
    unit.save(&mut chip);
    unit.outputs.mode = Mode::Normal;
    for (code, repeats) in [(31, 1), (31, 2), (46, 9), (21, 1)] {
        unit.records.restore(fault(2, code, repeats));
        while let Some((row, bytes)) = unit.storage.record_to_keep(&unit.records) {
            kept[row] = bytes;
        }
    }
    let before = (chip.pieces.clone(), chip.writes, chip.erases);
    let mut after = Unit::reset(&chip);
    after.records = after.storage.recover_records(&kept);
    assert_eq!((chip.pieces.clone(), chip.writes, chip.erases), before);
    assert_eq!((&after.records, after.storage.ignition_number()), (&unit.records, unit.storage.ignition_number()));
    assert_eq!((after.throttle_id(), after.grip_id()), (Some(1), Some(1)));
    assert_eq!(after.save(&mut chip), Some(2 * 12));
    assert_eq!(after.log(&chip), [(2, 46, 9), (2, 31, 2), (2, 21, 1)]);
    // следующая поездка: прежние записи в этой памяти ещё лежат, но они чужие
    let mut next = Unit::key_on(&mut chip);
    next.save(&mut chip);
    let mut after = Unit::reset(&chip);
    assert_eq!(after.storage.recover_records(&kept), FaultRecords::new());
}

// ---------------------------------------------------------------- журнал

/// STOR-07, STOR-08. Хранят последние 64 записи, и перенос их не теряет. Повторы дописывают, когда зажигание выключено.
#[test]
fn log_keeps_the_newest_records() {
    let mut chip = calibrated_chip();
    let mut expected = vec![];
    for ride in 2..202u32 {
        let mut unit = Unit::key_on(&mut chip);
        for code in [11, 31, 46] {
            unit.records.restore(fault(ride, code, 1));
        }
        assert_eq!(unit.save(&mut chip), Some(8 + 3 * 12));
        unit.records.restore(fault(ride, 31, 500));
        assert!(unit.saved(), "пока зажигание включено, повторы не переписывают");
        unit.ignition_on = false;
        assert_eq!(unit.save(&mut chip), Some(12));
        expected.splice(0..0, [(ride, 46, 1), (ride, 31, 500), (ride, 11, 1)]);
        expected.truncate(FAULT_LOG_SIZE);
        assert_eq!(unit.log(&chip), expected);
        assert_eq!(Unit::reset(&chip).log(&chip), expected);
        assert_eq!(unit.storage.saved_faults(&chip).nth(1), Some((ride, fault(ride, 31, 500))));
    }
    // новую память стирают один раз. Дальше поездка занимает 57 кусков вместе с пропущенным. До первого переноса помещается
    // 56 поездок, затем журнал полон, действующее занимает 926 кусков, и переносят каждые 43 поездки
    assert_eq!(chip.erases, 1 + 1 + (200 - 56) / 43);
}

/// STOR-18. Процессор не перезапускали много поездок подряд. Место для журнала кончилось, а калибровка всё равно сохранена.
#[test]
fn faults_leave_room_for_profiles() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::power_on(&mut chip);
    let (mut rides, mut without_room) = (0, 0);
    while without_room < 3 {
        without_room += u32::from(unit.storage.contained.free() < PROFILES_ROOM + Kind::Fault.pieces());
        unit.storage.begin_ride();
        unit.records = FaultRecords::new();
        for row in &faults::FAULT_TABLE {
            unit.records.restore(fault(rides, row.code, 1));
        }
        unit.save(&mut chip);
        rides += 1;
    }
    assert!(unit.saved(), "записи, для которой нет места, не ждут");
    unit.outputs.new_throttle_profile = Some(throttle(2));
    unit.save(&mut chip);
    unit.outputs.new_grip_profile = Some(grip(2));
    unit.save(&mut chip);
    let next = Unit::key_on(&mut chip);
    assert_eq!((next.throttle_id(), next.grip_id()), (Some(2), Some(2)));
}

// ---------------------------------------------------------------- порча

/// STOR-02. Испорчен любой один кусок: паспорта, номер включения и журнал те же. После запуска процессора обе копии снова
/// целы, но состояние этой поездки говорит о повреждении.
#[test]
fn one_damaged_piece_changes_nothing() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    unit.records.restore(fault(2, 31, 1));
    unit.save(&mut chip);
    let (log, last) = (unit.log(&chip), chip.pieces[1].iter().rposition(|piece| *piece != BLANK).unwrap());
    let mut one_copy = 0;
    for piece in 0..=last {
        for way in 0..3 {
            let mut damaged = chip.copy_with_cut(None, 5);
            damaged.damage((1, piece), way);
            let unit = Unit::reset(&damaged);
            assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(1), Some(1)), "{piece} {way}");
            assert_eq!((unit.storage.ignition_number(), unit.log(&damaged)), (2, log.clone()), "{piece} {way}");
            let statuses = |unit: &Unit| [unit.storage.throttle_profile_status(), unit.storage.grip_profile_status()];
            let found = statuses(&unit);
            one_copy += found.iter().filter(|status| **status == ProfileStatus::OneCopyDamaged).count();
            assert!(!found.contains(&ProfileStatus::BothCopiesDamaged) && !found.contains(&ProfileStatus::Missing));
            assert_eq!(statuses(&Unit::power_on(&mut damaged)), found, "состояние не прячут");
            assert_eq!(statuses(&Unit::power_on(&mut damaged)), [ProfileStatus::Ok; 2], "{piece} {way}: копия не восстановлена");
        }
    }
    assert_eq!(one_copy, (72 + 6) * 3);
}

/// STOR-03, коды 53 и 54. Испорчены обе копии: у заслонки действует исходный паспорт, у ручки никакой. Так остаётся и после
/// следующих включений, пока не сохранят новую калибровку.
#[test]
fn both_copies_damaged_is_always_noticed() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    (unit.outputs.new_throttle_profile, unit.outputs.new_grip_profile) = (Some(throttle(2)), Some(grip(2)));
    unit.save(&mut chip);
    for try_number in 0..300 {
        let mut damaged = chip.copy_with_cut(None, try_number);
        let [throttle_copies, grip_copies] = [Kind::Throttle, Kind::Grip].map(|kind| chip.last_record(1, kind));
        for copy in throttle_copies.iter().chain(&grip_copies) {
            let place = copy[damaged.dice.next(copy.len() as u32) as usize];
            damaged.damage(place, try_number as u32 % 3);
        }
        for _ in 0..3 {
            let unit = Unit::key_on(&mut damaged);
            let statuses = [unit.storage.throttle_profile_status(), unit.storage.grip_profile_status()];
            assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(1), None), "{try_number}");
            assert_eq!(statuses, [ProfileStatus::BothCopiesDamaged; 2], "{try_number}");
        }
        let mut unit = Unit::key_on(&mut damaged);
        (unit.outputs.new_throttle_profile, unit.outputs.new_grip_profile) = (Some(throttle(3)), Some(grip(3)));
        unit.save(&mut damaged);
        let unit = Unit::key_on(&mut damaged);
        assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(3), Some(3)));
        assert_eq!(unit.storage.throttle_profile_status(), ProfileStatus::Ok);
        // исходного паспорта тоже нет: паспорта нет
        for copy in chip.last_record(1, Kind::Throttle).iter().chain(&chip.last_record(1, Kind::Baseline)) {
            chip.damage(copy[0], 0);
        }
        let unit = Unit::reset(&chip);
        assert_eq!((unit.throttle_id(), unit.storage.throttle_profile_status()), (None, ProfileStatus::Missing));
        chip = calibrated_chip();
        let mut unit = Unit::key_on(&mut chip);
        (unit.outputs.new_throttle_profile, unit.outputs.new_grip_profile) = (Some(throttle(2)), Some(grip(2)));
        unit.save(&mut chip);
    }
}

/// STOR-04. Паспорта от другого `profile_version` для программы не существуют, а номер включения из оглавления верен.
#[test]
fn profiles_of_another_version_are_ignored() {
    let mut chip = calibrated_chip();
    for (place, kind, _) in chip.heads() {
        let (area, first) = place;
        let mut bytes: Vec<u8> = chip.pieces[area][first..first + kind.copy_pieces()].concat();
        let inverted = bytes[0] != 0xA5;
        let turn = |bytes: &mut Vec<u8>| bytes.iter_mut().for_each(|byte| *byte = if inverted { !*byte } else { *byte });
        turn(&mut bytes);
        bytes[2] += 1;
        let end = bytes.len() - 4;
        let sum = retained::checksum(&bytes[..end]).to_le_bytes();
        bytes[end..].copy_from_slice(&sum);
        turn(&mut bytes);
        for (piece, bytes) in bytes.as_chunks::<PIECE_BYTES>().0.iter().enumerate() {
            chip.pieces[area][first + piece] = *bytes;
        }
    }
    let mut unit = Unit::key_on(&mut chip);
    let statuses = [unit.storage.throttle_profile_status(), unit.storage.grip_profile_status()];
    assert_eq!((statuses, unit.storage.ignition_number()), ([ProfileStatus::Missing; 2], 2));
    unit.outputs.new_throttle_profile = Some(throttle(5));
    unit.save(&mut chip);
    let unit = Unit::key_on(&mut chip);
    assert_eq!((unit.throttle_id(), unit.storage.throttle_profile_status()), (Some(5), ProfileStatus::Ok));
}

/// Недописанный паспорт не читался, и его номер достался следующему. Потом недописанный кусок вдруг прочитался. Действует тот
/// паспорт, который сохранили.
#[test]
fn torn_record_that_comes_back_does_not_win() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::power_on(&mut chip);
    unit.outputs.new_throttle_profile = Some(throttle(2));
    chip.power_on(Some(36)); // последний кусок первой копии
    assert_eq!(unit.save(&mut chip), None);
    chip.shaky.clear();
    let torn = *chip.last_record(1, Kind::Throttle)[0].last().unwrap();
    let whole = unit.storage.writing.unwrap().1;
    chip.power_on(None);
    let mut unit = Unit::power_on(&mut chip);
    assert_eq!(unit.throttle_id(), Some(1));
    unit.outputs.new_throttle_profile = Some(throttle(3));
    unit.save(&mut chip);
    assert_eq!(Unit::reset(&chip).throttle_id(), Some(3));
    chip.pieces[torn.0][torn.1] = whole.last_piece_of_first_copy();
    let unit = Unit::reset(&chip);
    assert_eq!((unit.throttle_id(), unit.storage.throttle_profile_status()), (Some(3), ProfileStatus::Ok));
}

/// STOR-16. Оглавление в области одно, цела одна его копия, и та завтра не прочитается. Места мало, нужен перенос. Сначала
/// оглавление записывают заново и только потом стирают прежнюю область. Питание пропадает в любую минуту.
#[test]
fn contents_are_confirmed_before_erasing() {
    for cut_at in 1..=40 {
        let mut chip = calibrated_chip();
        chip.leave_free(1, 100);
        Unit::power_on(&mut chip); // перенос: теперь всё лежит в первой области, оглавление там одно
        let [first_copy, second_copy] = chip.last_record(0, Kind::Contents);
        chip.damage(second_copy[0], 0);
        chip.leave_free(0, 100);
        chip.power_on(Some(cut_at));
        Unit::power_on(&mut chip);
        assert!(chip.power_lost);
        chip.damage(first_copy[0], 0);
        let unit = Unit::reset(&chip);
        assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(1), Some(1)), "{cut_at}");
    }
}

/// STOR-15. Питание пропало на последнем куске первой копии оглавления, когда перенос почти закончен. Этот кусок читается то
/// верно, то нет, при каждом чтении заново. Какая бы область ни оказалась действующей, паспорта целы.
#[test]
fn flickering_contents_do_not_lose_the_memory() {
    let mut chip = calibrated_chip();
    chip.leave_free(1, 100);
    let everything = Kind::Throttle.pieces() + Kind::Grip.pieces() + Kind::Baseline.pieces();
    let last_piece = 1 + everything + Kind::Contents.copy_pieces(); // первой операцией стёрли область
    chip.power_on(Some(last_piece as u32));
    let whole = {
        let mut whole = chip.copy_with_cut(None, 1);
        Unit::power_on(&mut whole);
        whole.pieces[0][everything + 3]
    };
    Unit::power_on(&mut chip);
    assert!(chip.power_lost);
    chip.shaky = HashMap::from([((0, everything + 3), Some(whole))]);
    chip.pieces[0][everything + 3] = [0; PIECE_BYTES];
    let mut chosen = HashSet::new();
    for seed in 0..500 {
        let mut chip = chip.copy_with_cut(None, seed);
        let unit = Unit::key_on(&mut chip);
        assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(1), Some(1)), "{seed}");
        chosen.insert(chip.erases);
        let unit = Unit::key_on(&mut chip);
        assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(1), Some(1)), "{seed}");
    }
    assert_eq!(chosen.len(), 2, "оглавление прочиталось и так, и эдак");
}

/// STOR-08, STOR-09. Зажигание выключили, запись переписывают с новым числом повторов, и питание пропадает на последнем куске
/// первой копии. Кусок читается через раз. Прежняя запись цела, поэтому неисправность из журнала не исчезает.
#[test]
fn torn_update_does_not_hide_the_saved_fault() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    unit.records.restore(fault(2, 31, 1));
    unit.save(&mut chip);
    unit.records.restore(fault(2, 31, 7));
    unit.ignition_on = false;
    chip.power_on(Some(Kind::Fault.copy_pieces() as u32));
    assert_eq!(unit.save(&mut chip), None);
    let place = *chip.last_record(1, Kind::Fault)[0].last().unwrap();
    chip.shaky = HashMap::from([(place, Some(unit.storage.writing.unwrap().1.last_piece_of_first_copy()))]);
    chip.pieces[place.0][place.1] = [0; PIECE_BYTES];
    let mut seen = HashSet::new();
    for seed in 0..200 {
        let chip = chip.copy_with_cut(None, seed);
        let log = Unit::reset(&chip).log(&chip);
        assert!(log.len() == 1 && log[0].1 == 31, "{seed}: {log:?}");
        seen.insert(log[0].2);
        // перенос тоже берёт то, что читается
        let mut chip = chip;
        chip.leave_free(1, 100);
        let unit = Unit::power_on(&mut chip);
        assert_eq!((unit.log(&chip).len(), unit.storage.contained.area), (1, Area::First), "{seed}");
    }
    assert_eq!(seen, HashSet::from([1, 7]));
}

/// Перенос оборван на последнем куске первой копии оглавления. Ответ: место куска и каким он был бы целым. Сейчас кусок не
/// читается.
fn unfinished_move(chip: &mut Chip) -> (Place, Piece) {
    let mut whole = chip.copy_with_cut(None, 1);
    Unit::power_on(&mut whole);
    let place = *whole.last_record(0, Kind::Contents)[0].last().unwrap();
    // первой операцией стёрли область, дальше каждый кусок это одна операция
    chip.power_on(Some(1 + place.1 as u32 + 1));
    Unit::power_on(chip);
    assert!(chip.power_lost);
    chip.shaky.clear();
    chip.pieces[place.0][place.1] = [0; PIECE_BYTES];
    chip.power_on(None);
    (place, whole.pieces[place.0][place.1])
}

/// STOR-16, STOR-21. Нашёл испытатель, путь А. Перенос оборван, затем запуск после сброса в пути: действует прежняя область, в
/// неё сохранили калибровку и неисправность. Назавтра недописанное оглавление второй области прочиталось. Действует всё равно
/// та область, в которую сохраняли последней.
#[test]
fn unfinished_move_does_not_win_later() {
    for new_profile in [true, false] {
        let mut chip = calibrated_chip();
        chip.leave_free(1, 300);
        let (place, whole) = unfinished_move(&mut chip);
        let mut unit = Unit::reset(&chip);
        assert_eq!((unit.throttle_id(), unit.storage.contained.area), (Some(1), Area::Second));
        unit.outputs.new_throttle_profile = new_profile.then(|| throttle(2));
        unit.records.restore(fault(1, 31, 1));
        unit.save(&mut chip);
        chip.pieces[place.0][place.1] = whole;
        let unit = Unit::key_on(&mut chip);
        assert_eq!(unit.throttle_id(), Some(if new_profile { 2 } else { 1 }));
        assert_eq!(unit.log(&chip), [(1, 31, 1)]);
    }
}

/// Нашёл испытатель, путь Б. Перенос оборван так же, следующий запуск снова стирает вторую область, и питание пропадает после
/// первой страницы: паспортов там уже нет, а недописанное оглавление осталось и прочиталось. Действует прежняя область.
#[test]
fn half_erased_area_does_not_win() {
    let mut chip = calibrated_chip();
    for ride in 2..40 {
        let mut unit = Unit::key_on(&mut chip);
        for code in [11, 31, 46] {
            unit.records.restore(fault(ride, code, 1));
        }
        unit.save(&mut chip);
    }
    chip.leave_free(1, 100);
    let (place, whole) = unfinished_move(&mut chip);
    let before = chip.copy_with_cut(None, 1);
    let log = Unit::reset(&chip).log(&chip);
    assert!(place.1 >= 256 && log.len() == FAULT_LOG_SIZE);
    for cut_at in 1..20 {
        let mut chip = before.copy_with_cut(Some(cut_at), u64::from(cut_at));
        Unit::power_on(&mut chip);
        if chip.erases > 0 {
            // стереть успели только первую страницу
            chip.pieces[0] = before.pieces[0].clone();
            chip.pieces[0][..256].fill(BLANK);
        }
        chip.shaky.clear();
        chip.pieces[place.0][place.1] = whole;
        let unit = Unit::reset(&chip);
        assert_eq!((unit.throttle_id(), unit.grip_id(), unit.log(&chip)), (Some(1), Some(1), log.clone()), "{cut_at}");
    }
}

/// STOR-21. Нашёл испытатель, путь В. Запись паспорта ручки оборвана дважды подряд, оба раза на последнем куске первой копии, и
/// ни одна пока не читается. Затем сохранили новую калибровку. Какая бы из недописанных ни прочиталась потом, действует она.
#[test]
fn saved_profile_beats_every_torn_one() {
    let mut chip = calibrated_chip();
    let mut torn = vec![];
    for id in [2, 3] {
        let mut unit = Unit::power_on(&mut chip);
        unit.outputs.new_grip_profile = Some(grip(id));
        chip.power_on(Some(3));
        assert_eq!(unit.save(&mut chip), None);
        chip.shaky.clear();
        let place = *chip.last_record(1, Kind::Grip)[0].last().unwrap();
        let first_piece = chip.pieces[1].iter().rposition(|piece| *piece != BLANK).unwrap();
        assert!(place.1 >= first_piece - 2);
        torn.push(((1, first_piece), unit.storage.writing.unwrap().1.last_piece_of_first_copy()));
        chip.pieces[1][first_piece] = [0; PIECE_BYTES];
        chip.power_on(None);
    }
    let mut unit = Unit::power_on(&mut chip);
    assert_eq!(unit.grip_id(), Some(1));
    unit.outputs.new_grip_profile = Some(grip(4));
    unit.save(&mut chip);
    for ((area, piece), whole) in torn {
        chip.pieces[area][piece] = whole;
        assert_eq!(Unit::reset(&chip).grip_id(), Some(4));
    }
}

/// STOR-22. Нашёл испытатель, находка 3. Калибровку оборвали на последнем куске первой копии. Человек видел, что она не
/// сохранена, и ездит дальше: каждое новое оглавление называет прежний паспорт. Через двадцать поездок недописанный паспорт
/// прочитался. Действует по-прежнему тот, который назвало оглавление.
#[test]
fn rejected_profile_never_comes_back() {
    for (kind, last_piece) in [(Kind::Throttle, 36), (Kind::Grip, 3)] {
        let mut chip = calibrated_chip();
        let mut unit = Unit::key_on(&mut chip);
        unit.save(&mut chip);
        (unit.outputs.new_throttle_profile, unit.outputs.new_grip_profile) =
            if kind == Kind::Throttle { (Some(throttle(2)), None) } else { (None, Some(grip(2))) };
        chip.power_on(Some(last_piece));
        assert_eq!(unit.save(&mut chip), None);
        let piece = chip.pieces[1].iter().rposition(|piece| *piece != BLANK).unwrap();
        let whole = unit.storage.writing.unwrap().1.last_piece_of_first_copy();
        chip.shaky.clear();
        chip.power_on(None);
        for ride in 0..20 {
            // пока его не отвергло новое оглавление, прочитаться он ещё мог бы, поэтому сейчас он не читается
            chip.pieces[1][piece] = [0; PIECE_BYTES];
            Unit::key_on(&mut chip).save(&mut chip);
            chip.pieces[1][piece] = whole;
            let unit = Unit::reset(&chip);
            assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(1), Some(1)), "{kind:?} {ride}");
            let statuses = [unit.storage.throttle_profile_status(), unit.storage.grip_profile_status()];
            assert_eq!(statuses, [ProfileStatus::Ok; 2], "{kind:?} {ride}");
        }
    }
}

/// Память, в которой один кусок в первый раз не читается, а потом читается.
struct ReadsLater<'a> {
    chip: &'a Chip,
    place: Place,
    asked: Cell<bool>,
}

impl Memory for ReadsLater<'_> {
    fn read(&self, area: Area, piece: usize) -> Option<Piece> {
        let first_time = (index(area), piece) == self.place && !self.asked.replace(true);
        if first_time { None } else { self.chip.read(area, piece) }
    }

    fn write(&mut self, _: Area, _: usize, _: Piece) -> bool {
        unreachable!("здесь только читают")
    }

    fn erase(&mut self, _: Area) {
        unreachable!("здесь только читают")
    }
}

/// Оглавление читают один раз. Недописанное не прочиталось, когда его искали, и прочиталось, когда дошла очередь до данных.
/// Паспорта и оглавление обязаны быть из одного чтения: прежнее оглавление и паспорт, который оно назвало.
#[test]
fn contents_are_read_only_once() {
    let mut chip = calibrated_chip();
    let contained = Storage::read(&chip).contained;
    let (before, next) = (contained.contents_number(), contained.last_number() + 1);
    let mut unit = Unit::key_on(&mut chip);
    chip.power_on(Some(5)); // дописана только первая копия оглавления
    assert_eq!(unit.save(&mut chip), None);
    chip.shaky.clear();
    let place = *chip.last_record(1, Kind::Contents)[0].last().unwrap();
    let later = ReadsLater { chip: &chip, place, asked: Cell::new(false) };
    let storage = Storage::read(&later);
    assert!(later.asked.get());
    assert_eq!((storage.contained.contents_number(), storage.ignition_number()), (before, 1));
    // при следующем запуске оно читается сразу
    let storage = Storage::read(&chip);
    assert_eq!((storage.contained.contents_number(), storage.ignition_number()), (next, 2));
}

/// STOR-23. Нашёл испытатель, находка 6. Питание пропало, кусок недописан, но выглядит чистым. После любого запуска первый
/// чистый кусок остаётся чистым, новые записи начинаются за ним.
#[test]
fn first_blank_piece_after_a_start_is_skipped() {
    for after_reset in [false, true] {
        let mut chip = calibrated_chip();
        let doubtful = chip.pieces[1].iter().rposition(|piece| *piece != BLANK).unwrap() + 1;
        let mut unit = if after_reset { Unit::reset(&chip) } else { Unit::power_on(&mut chip) };
        for id in [2, 3] {
            unit.outputs.new_throttle_profile = Some(throttle(id));
            unit.save(&mut chip);
        }
        let pieces = &chip.pieces[1][doubtful..doubtful + 1 + 2 * (72 + 8)];
        assert_eq!(pieces.iter().position(|piece| *piece != BLANK), Some(1));
        assert!(pieces[1..].iter().all(|piece| *piece != BLANK), "дальше пропусков нет");
        assert_eq!(Unit::reset(&chip).throttle_id(), Some(3));
    }
}

/// Нашёл испытатель, находка 5. Место кончилось, калибровку приняли, но не сохранили, и человек это видит. Со следующего
/// включения зажигания она всё равно действует. После выключения питания действует последняя сохранённая.
#[test]
fn accepted_profile_acts_even_when_it_is_not_saved() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    while unit.storage.contained.free() >= Kind::Throttle.pieces() + SPARE_ROOM {
        unit.storage.begin_ride();
        unit.save(&mut chip);
    }
    (unit.outputs.new_throttle_profile, unit.outputs.new_grip_profile) = (Some(throttle(2)), Some(grip(2)));
    for _ in 0..300 {
        unit.tick(&mut chip);
    }
    assert_eq!((unit.throttle_id(), unit.grip_id(), unit.saved()), (Some(1), Some(1), false));
    unit.storage.begin_ride();
    assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(2), Some(2)));
    assert_eq!(unit.storage.throttle_profile_status(), ProfileStatus::Ok);
    let unit = Unit::key_on(&mut chip);
    assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(1), Some(1)));
}

/// STOR-20. Нашёл испытатель, находка 8. Калибровку оборвали посреди второй копии, процессор сбросился в пути, и новый паспорт
/// действует с кодом 52. Зажигание включили раньше, чем копию восстановили, и питание снова пропало, в любую минуту.
/// Оглавление с новым номером включения этот паспорт не отвергает. Первая это калибровка или вторая, значения не имеет.
#[test]
fn acting_profile_is_never_rejected() {
    for first_calibration in [true, false] {
        for cut_at in 1..=100 {
            let mut chip = if first_calibration { Chip::new() } else { calibrated_chip() };
            let mut unit = Unit::key_on(&mut chip);
            unit.save(&mut chip);
            (unit.outputs.new_throttle_profile, unit.outputs.new_grip_profile) = (Some(throttle(2)), None);
            chip.power_on(Some(36 + 10));
            assert_eq!(unit.save(&mut chip), None);
            chip.shaky.clear();
            chip.power_on(Some(cut_at));
            let mut unit = Unit::reset(&chip);
            let damaged = (Some(2), ProfileStatus::OneCopyDamaged);
            assert_eq!((unit.throttle_id(), unit.storage.throttle_profile_status()), damaged);
            unit.storage.begin_ride();
            unit.save(&mut chip);
            chip.shaky.clear();
            assert_eq!(Unit::reset(&chip).throttle_id(), Some(2), "{first_calibration} {cut_at}");
        }
    }
}

/// STOR-19. Записи о неисправности целой досталась одна копия, и процессор сбросился в пути. Поездка та же, но сохранённой
/// эта запись не считается: её пишут заново.
#[test]
fn fault_with_one_copy_is_saved_again_after_a_reset() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    unit.save(&mut chip);
    unit.records.restore(fault(2, 31, 1));
    let (row, bytes) = unit.storage.record_to_keep(&unit.records).unwrap();
    let mut kept = [[0; KEPT_BYTES]; FAULT_COUNT];
    kept[row] = bytes;
    chip.power_on(Some(6 + 2));
    assert_eq!(unit.save(&mut chip), None);
    chip.shaky.clear();
    chip.power_on(None);
    let mut unit = Unit::reset(&chip);
    unit.records = unit.storage.recover_records(&kept);
    assert_eq!((unit.log(&chip), unit.saved()), (vec![(2, 31, 1)], false));
    assert_eq!(unit.save(&mut chip), Some(12));
    // первая, недоделанная, больше не читается, а неисправность из журнала не пропала
    let heads = chip.heads();
    let (first, ..) = heads.iter().find(|head| head.1 == Kind::Fault).unwrap();
    chip.pieces[first.0][first.1 + 5] = [0; PIECE_BYTES];
    assert_eq!(Unit::reset(&chip).log(&chip), [(2, 31, 1)]);
}

/// Нашёл испытатель, находка 2. Две записи получили один номер. Копии складывают по месту, а не по номеру, и действует та
/// запись, которая лежит дальше: обычная копия одной и инвертированная другой целого паспорта не составляют.
#[test]
fn copies_are_matched_by_place_not_by_number() {
    let mut chip = calibrated_chip();
    let number = Storage::read(&chip).contained.last_number() + 1;
    let end = chip.pieces[1].iter().rposition(|piece| *piece != BLANK).unwrap() + 1;
    let record = |id| Record::new(Kind::Throttle, number, |to| layout::write_throttle(to, &throttle(id)));
    // от калибровки 2 осталась первая копия, а калибровка 3 с тем же номером записана целиком
    let pieces = (0..36).map(|index| record(2).piece(index).unwrap()).chain((0..72).map(|index| record(3).piece(index).unwrap()));
    for (offset, piece) in pieces.enumerate() {
        chip.pieces[1][end + offset] = piece;
    }
    let state = |chip: &Chip| {
        let unit = Unit::reset(chip);
        (unit.throttle_id(), unit.storage.throttle_profile_status())
    };
    assert_eq!(state(&chip), (Some(3), ProfileStatus::Ok));
    chip.pieces[1][end + 36 + 5] = [0; PIECE_BYTES];
    assert_eq!(state(&chip), (Some(3), ProfileStatus::OneCopyDamaged));
}

/// STOR-09. Питание пропало на последнем куске первой копии нового паспорта. Сегодня этот кусок читается, а завтра нет. Когда
/// бы питание ни пропало ещё раз, действует новый паспорт или прежний. Повреждённым его не считают: повреждения не было.
#[test]
fn torn_profile_is_never_taken_for_a_damaged_one() {
    for (kind, last_piece) in [(Kind::Throttle, 36), (Kind::Grip, 3)] {
        for cut_at in 1..=180 {
            let mut chip = calibrated_chip();
            let mut unit = Unit::power_on(&mut chip);
            (unit.outputs.new_throttle_profile, unit.outputs.new_grip_profile) =
                if kind == Kind::Throttle { (Some(throttle(2)), None) } else { (None, Some(grip(2))) };
            chip.power_on(Some(last_piece));
            assert_eq!(unit.save(&mut chip), None);
            let place = *chip.last_record(1, kind)[0].last().unwrap();
            chip.shaky.clear();
            chip.pieces[place.0][place.1] = unit.storage.writing.unwrap().1.last_piece_of_first_copy();
            chip.power_on(Some(cut_at));
            let mut unit = Unit::key_on(&mut chip);
            unit.save(&mut chip);
            chip.pieces[place.0][place.1] = [0; PIECE_BYTES];
            let unit = Unit::reset(&chip);
            assert!(unit.throttle_id().is_some() && unit.grip_id().is_some(), "{kind:?} {cut_at}");
            for status in [unit.storage.throttle_profile_status(), unit.storage.grip_profile_status()] {
                assert!(matches!(status, ProfileStatus::Ok | ProfileStatus::OneCopyDamaged), "{kind:?} {cut_at} {status:?}");
            }
        }
    }
}

/// Перенос не удался: во второй области не пишется ни один кусок, или не помещается только вторая копия оглавления, а первая
/// там осталась целой. Действует прежняя область, и сохранённое в неё потом не теряется.
#[test]
fn failed_move_keeps_the_old_area() {
    let everything = Kind::Throttle.pieces() + Kind::Grip.pieces() + Kind::Baseline.pieces();
    for good_pieces in [0, everything + Kind::Contents.copy_pieces()] {
        let mut chip = calibrated_chip();
        chip.leave_free(1, 300);
        chip.bad = (good_pieces..AREA_PIECES).map(|piece| (0, piece)).collect();
        let mut unit = Unit::key_on(&mut chip);
        assert_eq!((chip.erases, unit.throttle_id(), unit.grip_id()), (2, Some(1), Some(1)));
        unit.outputs.new_throttle_profile = Some(throttle(2));
        unit.save(&mut chip);
        let unit = Unit::reset(&chip);
        assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(2), Some(1)), "{good_pieces}");
        let unit = Unit::key_on(&mut chip);
        assert_eq!((unit.throttle_id(), unit.grip_id()), (Some(2), Some(1)), "{good_pieces}");
    }
}

/// STOR-16. Зажигание включали много раз подряд, процессор не перезапускали, и место кончилось. Последние куски всё равно
/// свободны. Питание пропадает на последнем оглавлении, и утром его есть куда записать заново до того, как стирать.
#[test]
fn last_room_is_kept_for_the_contents() {
    let mut chip = calibrated_chip();
    chip.leave_free(1, 100);
    let mut unit = Unit::power_on(&mut chip); // перенос: в первой области одно оглавление
    while unit.storage.contained.free() >= Kind::Contents.pieces() + SPARE_ROOM {
        unit.storage.begin_ride();
        unit.save(&mut chip);
    }
    unit.storage.begin_ride();
    for _ in 0..100 {
        unit.tick(&mut chip);
    }
    let (free, saved) = (unit.storage.contained.free(), unit.saved());
    assert!(free >= SPARE_ROOM && !saved, "{free}");
    let writes = chip.writes;
    chip.power_on(Some(1 + Kind::Contents.pieces() as u32));
    Unit::power_on(&mut chip);
    // первые шесть кусков это новое оглавление, и только седьмой операцией стирают вторую область
    assert_eq!((chip.writes - writes, chip.erases > 0, chip.power_lost), (Kind::Contents.pieces() as u32, true, true));
}

/// STOR-21. У повреждённой записи номер стал огромным. Его не принимают всерьёз: иначе следующим записям не хватило бы чисел.
#[test]
fn absurd_number_is_ignored() {
    for (area, kind) in [(1, Kind::Throttle), (1, Kind::Fault), (0, Kind::Contents), (0, Kind::Grip)] {
        let mut chip = calibrated_chip();
        chip.leave_free(1, 100);
        let mut unit = Unit::key_on(&mut chip); // теперь действует первая область, а во второй прежние записи
        unit.records.restore(fault(2, 31, 1));
        unit.save(&mut chip);
        chip.leave_free(0, 100);
        let mut unit = Unit::key_on(&mut chip); // и обратно: действует вторая
        unit.records.restore(fault(3, 31, 1));
        unit.save(&mut chip);
        let last_number = Storage::read(&chip).contained.last_number();
        let (head_area, head_piece) = chip.last_record(area, kind)[0][0];
        chip.pieces[head_area][head_piece][4..].fill(0xFF);
        let storage = Storage::read(&chip);
        assert_eq!((storage.contained.area, storage.contained.last_number()), (Area::Second, last_number), "{kind:?}");
        let mut unit = Unit::key_on(&mut chip);
        unit.outputs.new_throttle_profile = Some(throttle(2));
        unit.save(&mut chip);
        assert_eq!(Unit::reset(&chip).throttle_id(), Some(2), "{kind:?}");
    }
}

/// Копию паспорта нужно восстановить, а места едва хватает на поездку. После восстановления его должно хватать снова.
#[test]
fn repair_does_not_eat_the_room_of_the_ride() {
    let mut chip = calibrated_chip();
    chip.damage(chip.last_record(1, Kind::Throttle)[0][7], 0);
    chip.leave_free(1, RIDE_ROOM + 50);
    let unit = Unit::power_on(&mut chip);
    assert_eq!((unit.storage.contained.area, unit.throttle_id()), (Area::First, Some(1)));
    assert!(unit.storage.contained.free() >= RIDE_ROOM);
}

/// Первая копия записи о неисправности перестала читаться уже после запуска. Запись берут из второй.
#[test]
fn fault_is_read_from_the_second_copy() {
    let mut chip = calibrated_chip();
    let mut unit = Unit::key_on(&mut chip);
    unit.records.restore(fault(2, 31, 1));
    unit.save(&mut chip);
    let [first_copy, second_copy] = chip.last_record(1, Kind::Fault);
    chip.damage(first_copy[2], 0);
    assert_eq!(unit.storage.saved_faults(&chip).next(), Some((2, fault(2, 31, 1))));
    chip.damage(second_copy[2], 0);
    assert_eq!(unit.storage.saved_faults(&chip).next(), None);
}

/// STOR-17. Каждый пятидесятый кусок не записывается. Всё сохранено, хотя и не с первого раза.
#[test]
fn bad_pieces_are_stepped_over() {
    for seed in 0..5 {
        let mut chip = Chip::new();
        let dice = Dice::new(seed + 100);
        chip.bad =
            (0..2).flat_map(|area| (0..AREA_PIECES).map(move |piece| (area, piece))).filter(|_| dice.next(50) == 0).collect();
        let mut known = Known::default();
        for _ in 0..150 {
            known.ride(&mut chip, &dice);
        }
        assert!(chip.erases > 1 && known.throttle_saved > 5, "{} {}", chip.erases, known.throttle_saved);
    }
}

// ---------------------------------------------------------------- обрывы питания

/// Что контроллер уже назвал сохранённым и что ему дали.
#[derive(Clone, Default)]
struct Known {
    throttle_given: u32,
    throttle_saved: u32,
    grip_given: u32,
    grip_saved: u32,
    ignition_saved: u32,
    /// Сколько раз пропадало питание. Каждый раз могла остаться недописанная запись о неисправности. Если она прочитается, то
    /// займёт в журнале место самой старой, а потом может исчезнуть.
    cuts: usize,
    /// Записи в том порядке, в каком их сохраняли: номер включения, код и сколько повторов.
    faults: Vec<((u32, u8), u16)>,
}

impl Known {
    /// Поездка: запуск процессора, проверка памяти, случайные события. Питание может пропасть в любую минуту.
    /// Каждый четвёртый запуск после сброса в пути.
    fn ride(&mut self, chip: &mut Chip, dice: &Dice) {
        self.ride_after(dice.next(4) == 0, chip, dice);
    }

    fn ride_after(&mut self, after_reset: bool, chip: &mut Chip, dice: &Dice) {
        self.check(chip, &Storage::read(chip));
        let mut unit = if after_reset { Unit::reset(chip) } else { Unit::power_on(chip) };
        assert!(after_reset || unit.storage.contained.free() >= RIDE_ROOM || chip.power_lost || !chip.bad.is_empty());
        let erases = chip.erases;
        if !after_reset {
            unit.storage.begin_ride();
        }
        // паспорт, который дали до обрыва питания и не сохранили, пропал вместе с оперативной памятью
        let (mut throttle_now, mut grip_now) = (self.throttle_saved, self.grip_saved);
        for _ in 0..1 + dice.next(4) {
            match dice.next(8) {
                0 => {
                    self.throttle_given += 1;
                    throttle_now = self.throttle_given;
                    unit.outputs.new_throttle_profile = Some(throttle(throttle_now));
                }
                1 => {
                    self.grip_given += 1;
                    grip_now = self.grip_given;
                    unit.outputs.new_grip_profile = Some(grip(grip_now as u16));
                }
                2 => unit.ignition_on = !unit.ignition_on,
                _ => {
                    let code = faults::FAULT_TABLE[dice.next(FAULT_COUNT as u32) as usize].code;
                    // после сброса в пути поездка та же, и повторы продолжаются
                    let key = (unit.storage.ignition_number(), code);
                    let saved = self.faults.iter().find(|(saved, _)| *saved == key).map_or(0, |(_, repeats)| *repeats);
                    let counted = unit.records.iter().find(|record| record.code == code).map_or(0, |record| record.repeats);
                    unit.records.restore(fault(key.0, code, saved.max(counted) + 1));
                }
            }
            if unit.save(chip).is_none() {
                self.cuts += 1;
                return;
            }
            (self.throttle_saved, self.grip_saved) = (throttle_now, grip_now);
            self.ignition_saved = unit.storage.ignition_number();
            // обещание касается только записей этой поездки: недописанная запись прежней может читаться через раз
            for (ignition_number, code, repeats) in unit.log(chip).into_iter().rev() {
                if ignition_number == self.ignition_saved && unit.records.iter().any(|record| record.code == code) {
                    match self.faults.iter_mut().find(|(key, _)| *key == (ignition_number, code)) {
                        Some((_, saved)) => *saved = repeats,
                        None => self.faults.push(((ignition_number, code), repeats)),
                    }
                }
            }
        }
        assert_eq!(chip.erases, erases, "в работе память не стирают");
    }

    /// Что прочитали после включения питания.
    fn check(&self, chip: &Chip, storage: &Storage) {
        let throttle_id = storage.throttle_profile().rest_pct as u32;
        let grip_id = storage.grip_profile().map_or(0, |profile| u32::from(profile.sensor_1.closed_raw) - 1000);
        assert!((self.throttle_saved..=self.throttle_given).contains(&throttle_id), "{} {throttle_id}", self.throttle_saved);
        assert!((self.grip_saved..=self.grip_given).contains(&grip_id), "{} {grip_id}", self.grip_saved);
        assert!(throttle_id == 0 || storage.throttle_profile() == &throttle(throttle_id));
        for (id, status) in [(throttle_id, storage.throttle_profile_status()), (grip_id, storage.grip_profile_status())] {
            let good = matches!(status, ProfileStatus::Ok | ProfileStatus::OneCopyDamaged);
            assert!(if id == 0 { status == ProfileStatus::Missing } else { good }, "{id} {status:?}");
        }
        assert!(storage.ignition_number() >= self.ignition_saved);
        let mut found = BTreeMap::new();
        for (ignition_number, record) in storage.saved_faults(chip) {
            assert_eq!(record, fault(ignition_number, record.code, record.repeats));
            found.insert((ignition_number, record.code), record.repeats);
        }
        // место в журнале занимают и записи, которые дописали, но не успели назвать сохранёнными
        let unconfirmed = found.keys().filter(|key| !self.faults.iter().any(|(saved, _)| saved == *key)).count();
        for (key, repeats) in self.faults.iter().rev().take(FAULT_LOG_SIZE - self.cuts - unconfirmed) {
            assert!(found.get(key).is_some_and(|found| found >= repeats), "пропала запись {key:?}");
        }
    }
}

/// STOR-09, STOR-15, STOR-16. Питание пропадает на каждой операции поездки, в начале которой память переносят, а затем ещё
/// раз в случайном месте следующей. Названное сохранённым не теряется.
#[test]
fn power_can_fail_at_any_moment() {
    std::thread::scope(|threads| {
        for seed in 1..=4 {
            threads.spawn(move || {
                let (cuts, moves) = power_fails_everywhere(seed);
                assert!(cuts > 1000 && moves > 1000, "{seed}: {cuts} {moves}");
            });
        }
    });
}

/// Одна история по этим правилам. Ответ: сколько раз пропадало питание и сколько раз стирали область.
fn power_fails_everywhere(seed: u64) -> (u32, u32) {
    let dice = Dice::new(seed);
    let (mut chip, mut known) = (Chip::new(), Known::default());
    // поездки, пока следующая не начнётся с переноса
    let (chip, known) = loop {
        let before = (chip.copy_with_cut(None, 7), known.clone());
        let erases = chip.erases;
        known.ride_after(false, &mut chip, &dice);
        if chip.erases > erases && before.1.throttle_saved > 0 && before.1.grip_saved > 0 {
            break before;
        }
    };
    let (mut cuts, mut moves) = (0, 0);
    for cut_at in 1.. {
        let mut chip = chip.copy_with_cut(Some(cut_at), seed + u64::from(cut_at));
        let mut known = known.clone();
        let dice = Dice::new(seed * 1000 + u64::from(cut_at));
        known.ride_after(false, &mut chip, &dice);
        if !chip.power_lost {
            break;
        }
        for _ in 0..3 {
            cuts += u32::from(chip.power_lost);
            let next_cut = (dice.next(3) > 0).then(|| 1 + dice.next(1200));
            chip.power_on(next_cut);
            known.ride(&mut chip, &dice);
        }
        moves += chip.erases;
        chip.power_on(None);
        known.check(&chip, &Storage::read(&chip));
    }
    (cuts, moves)
}
