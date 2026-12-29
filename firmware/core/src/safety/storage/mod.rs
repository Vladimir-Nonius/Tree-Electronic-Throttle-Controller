//! Хранение: паспорта и журнал неисправностей контроллера без питания (`docs/storage.ru.md`).
//!
//! Это часть ядра, но вызывает её слой платы, а не главный цикл. Записанное не исправляют: новая запись ложится следом за
//! прежней, действует последняя. Поэтому питание может пропасть в любой момент.
//!
//! | файл | дело |
//! |---|---|
//! | `layout` | из каких байтов состоит запись |
//! | `area` | что лежит в одной области, как прочитать её и дописать |
//! | этот | какая область и какие паспорта действуют, что записать дальше |
//!
//! Порядок вызовов:
//!
//! ```text
//! запуск процессора:   read ── не сброс в пути ──► put_in_order
//!                           └─ сброс в пути ─────► recover_records ──► Controller::restore_fault_records
//! включение зажигания: begin_ride, до измерения этого цикла
//! каждый цикл:         Controller::step ──► step ──► record_to_keep ──► память, которую сброс не стирает
//! ```
mod area;
mod layout;
#[cfg(test)]
mod tests;

pub use layout::KEPT_BYTES;

use super::fault_records::{FaultRecord, FaultRecords};
use super::faults::FAULT_COUNT;
use super::limits::STORAGE_AREA_BYTES;
use super::{COGGING_POINTS, GripProfile, Mode, Outputs, ProfileStatus, SensorEnds, TRAVEL_POINTS, ThrottleProfile};
use area::{Contained, FaultPlace, Progress, Stored, Writing};
use layout::{Contents, Kind, Record};

/// Кусок: наименьшая часть памяти, которую можно записать.
pub const PIECE_BYTES: usize = 8;
pub type Piece = [u8; PIECE_BYTES];
/// Чистый кусок: так выглядит стёртая память.
pub const BLANK: Piece = [0xFF; PIECE_BYTES];
/// Кусков в одной области.
pub const AREA_PIECES: usize = STORAGE_AREA_BYTES / PIECE_BYTES;

/// Последнее место в области. Его занимает только оглавление, которое при запуске приходится записать заново (STOR-16).
const SPARE_ROOM: usize = 2 * Kind::Contents.pieces();
/// Место для паспортов одной поездки: физический и исходный паспорт, паспорт ручки и три оглавления.
const PROFILES_ROOM: usize = 2 * Kind::Throttle.pieces() + Kind::Grip.pieces() + 3 * Kind::Contents.pieces() + SPARE_ROOM;
/// Место для всей поездки: паспорта и каждая неисправность таблицы.
const RIDE_ROOM: usize = PROFILES_ROOM + FAULT_COUNT * Kind::Fault.pieces();

/// Одна из двух областей.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    First,
    Second,
}

impl Area {
    fn other(self) -> Self {
        match self {
            Self::First => Self::Second,
            Self::Second => Self::First,
        }
    }
}

/// Три действия, которые нужны от платы.
pub trait Memory {
    /// Прочитать кусок. `None`: прочитать нельзя, кусок повреждён.
    fn read(&self, area: Area, piece: usize) -> Option<Piece>;
    /// Записать кусок на чистое место, прочитать его и сравнить. Ответ: записан ли.
    fn write(&mut self, area: Area, piece: usize, value: Piece) -> bool;
    fn erase(&mut self, area: Area);
}

/// Запись о неисправности для памяти, которую сброс не стирает.
pub type KeptRecord = [u8; KEPT_BYTES];

/// Паспорт, который действует в этой поездке, и его состояние.
#[derive(Clone, Copy, Debug)]
struct InUse<T> {
    profile: T,
    status: ProfileStatus,
}

/// Что пишут или чего не хватает.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Item {
    Contents,
    Throttle,
    Grip,
    Baseline,
    /// Строка таблицы неисправностей, поездка и число повторов, которое попадёт в запись.
    Fault {
        row: usize,
        ignition_number: u32,
        repeats: u16,
    },
}

impl Item {
    fn pieces(self) -> usize {
        match self {
            Self::Contents => Kind::Contents,
            Self::Throttle => Kind::Throttle,
            Self::Grip => Kind::Grip,
            Self::Baseline => Kind::Baseline,
            Self::Fault { .. } => Kind::Fault,
        }
        .pieces()
    }
}

/// Хранение и его память.
#[derive(Clone, Debug)]
pub struct Storage {
    /// Что лежит в действующей области.
    contained: Contained,
    /// Наибольший номер оглавления, который виден во второй области, даже недописанного. Оглавление действующей области
    /// обязано быть новее: недописанное может прочитаться завтра, и вторая область показалась бы действующей (STOR-16).
    rival_contents: u32,
    throttle: InUse<ThrottleProfile>,
    grip: InUse<Option<GripProfile>>,
    /// Калибровка передала новый паспорт, он ещё не записан.
    new_throttle: Option<ThrottleProfile>,
    new_grip: Option<GripProfile>,
    /// Новый паспорт записан и начнёт действовать со следующим включением зажигания.
    throttle_waits_for_start: bool,
    grip_waits_for_start: bool,
    ignition_number: u32,
    writing: Option<(Item, Writing)>,
    /// Сколько повторов уже записано, по строкам таблицы неисправностей. Ноль: записи этой поездки ещё нет.
    saved_repeats: [u16; FAULT_COUNT],
    /// То же для памяти, которую сброс не стирает.
    kept_repeats: [u16; FAULT_COUNT],
}

impl Storage {
    /// Прочитать память. Действует та область, в которой оглавление новее (STOR-15). Оглавления нет нигде: память чистая
    /// или чужая, паспортов в ней нет.
    pub fn read(memory: &impl Memory) -> Self {
        let [first, second] = [Area::First, Area::Second].map(|area| Contained::find_contents(memory, area));
        let (area, acting, rival) =
            if second.number() > first.number() { (Area::Second, second, first) } else { (Area::First, first, second) };
        let mut contained = match acting.newest {
            Some(contents) => Contained::read(memory, area, contents),
            None => Contained::foreign(memory, area),
        };
        let rival = rival.visible_number;
        contained.notice_number(rival);
        Self {
            rival_contents: if rival <= contained.last_number() { rival } else { 0 },
            throttle: throttle_in_use(&contained),
            grip: grip_in_use(&contained),
            new_throttle: None,
            new_grip: None,
            throttle_waits_for_start: false,
            grip_waits_for_start: false,
            ignition_number: contained.ignition_number,
            contained,
            writing: None,
            saved_repeats: [0; FAULT_COUNT],
            kept_repeats: [0; FAULT_COUNT],
        }
    }

    // ------------------------------------------------------------ что отдаёт

    /// Физический паспорт этой поездки. Состояние `Missing`: паспорта нет, и отдают пустой.
    pub fn throttle_profile(&self) -> &ThrottleProfile {
        &self.throttle.profile
    }

    pub fn throttle_profile_status(&self) -> ProfileStatus {
        self.throttle.status
    }

    pub fn grip_profile(&self) -> Option<GripProfile> {
        self.grip.profile
    }

    pub fn grip_profile_status(&self) -> ProfileStatus {
        self.grip.status
    }

    /// Номер нынешнего включения зажигания.
    pub fn ignition_number(&self) -> u32 {
        self.ignition_number
    }

    /// Всё, что нужно сохранить, записано и прочитано обратно (IND-10). Запись о неисправности, для которой не
    /// осталось места, не считается: ждать её бесполезно.
    pub fn all_saved(&self, records: &FaultRecords, ignition_on: bool) -> bool {
        self.writing.is_none() && self.missing().is_none() && self.unsaved_fault(records, ignition_on).is_none()
    }

    /// Одна запись журнала и номер её включения зажигания. Нулевая запись последняя. `None`: записей больше нет, `Some(None)`:
    /// эта не читается. Читать все за один цикл слишком долго.
    pub fn saved_fault(&self, memory: &impl Memory, index: usize) -> Option<Option<(u32, FaultRecord)>> {
        self.contained.faults.newest_first().nth(index).map(|place| self.contained.read_fault(memory, place))
    }

    /// Весь журнал, начиная с последней записи.
    #[cfg(test)]
    pub fn saved_faults(&self, memory: &impl Memory) -> impl Iterator<Item = (u32, FaultRecord)> {
        (0..).map_while(|index| self.saved_fault(memory, index)).flatten()
    }

    // ------------------------------------------------------------ запуск процессора

    /// Навести порядок: только до начала цикла управления и только если это не сброс в пути (STOR-06).
    pub fn put_in_order(&mut self, memory: &mut impl Memory) {
        // Прежде чем стирать, нужно надёжное оглавление, которое новее всего, что есть во второй области (STOR-16). Места для
        // него может не остаться. Тогда верим тому, что есть: иначе контроллер не сохранил бы больше ничего.
        if self.contained.contents.is_some() && self.missing() == Some(Item::Contents) {
            self.write_now(memory, Item::Contents);
        }
        if self.contained.contents.is_none() || self.contained.free() < self.room_for_missing().saturating_add(RIDE_ROOM) {
            self.move_to_other_area(memory);
        }
        while let Some(item) = self.missing().filter(|item| self.has_room(*item)) {
            if !self.write_now(memory, item) {
                break;
            }
        }
    }

    /// Перенос: всё действующее во вторую область, оглавление последним. Не поместилось: действует прежняя (STOR-15).
    fn move_to_other_area(&mut self, memory: &mut impl Memory) {
        let area = self.contained.area.other();
        memory.erase(area);
        let mut moved = Contained::blank(area, self.contained.last_number());
        if self.copy_everything(memory, &mut moved) {
            (self.contained, self.rival_contents) = (moved, 0);
            return;
        }
        // последней могла не поместиться вторая копия оглавления, а первая там осталась целой
        self.rival_contents = moved.last_number().saturating_add(1);
        self.contained.notice_number(self.rival_contents);
    }

    fn copy_everything(&self, memory: &mut impl Memory, to: &mut Contained) -> bool {
        if let Some(profile) = &self.contained.throttle
            && !to.append(memory, Kind::Throttle, |data| layout::write_throttle(data, &profile.value))
        {
            return false;
        }
        if let Some(profile) = &self.contained.grip
            && !to.append(memory, Kind::Grip, |data| layout::write_grip(data, &profile.value))
        {
            return false;
        }
        if let Some(profile) = &self.contained.baseline
            && !to.append(memory, Kind::Baseline, |data| layout::write_throttle(data, &profile.value))
        {
            return false;
        }
        for place in self.contained.faults.oldest_first() {
            let Some((ignition_number, record)) = self.contained.read_fault(memory, place) else { continue };
            if !to.append(memory, Kind::Fault, |data| layout::write_fault(data, ignition_number, &record)) {
                return false;
            }
        }
        let contents = self.contents_for(to);
        to.append(memory, Kind::Contents, |data| contents.write(data))
    }

    /// Записать недостающее сразу целиком. Ответ: записано ли.
    fn write_now(&mut self, memory: &mut impl Memory, item: Item) -> bool {
        let Some(mut writing) = self.begin(item, None) else { return false };
        loop {
            match self.contained.write_piece(memory, &mut writing) {
                Progress::Going => {}
                Progress::Done => return true,
                Progress::NoRoom => return false,
            }
        }
    }

    /// После сброса в пути: записи этой поездки из памяти, которую сброс не стирает (STOR-19). Записи прежних поездок и всё,
    /// у чего не сошлась контрольная сумма, пропускаем.
    pub fn recover_records(&mut self, kept: &[KeptRecord; FAULT_COUNT]) -> FaultRecords {
        let read = |kept: &KeptRecord| {
            let pieces = kept.as_chunks::<PIECE_BYTES>().0;
            let head = layout::Head::recognise(*pieces.first()?)?;
            let mut record = Record::blank();
            record.read(head, |index| pieces.get(index).copied()).then(|| record.data(layout::read_fault))?
        };
        let newest = kept.iter().filter_map(read).map(|(ignition_number, _)| ignition_number).max();
        self.ignition_number = self.ignition_number.max(newest.unwrap_or(0));
        let mut records = FaultRecords::new();
        for (ignition_number, record) in kept.iter().filter_map(read) {
            if ignition_number == self.ignition_number {
                records.restore(record);
            }
        }
        for ((record, kept), saved) in records.rows().iter().zip(&mut self.kept_repeats).zip(&mut self.saved_repeats) {
            let Some(record) = record else { continue };
            let same = |place: &&FaultPlace| (place.ignition_number, place.code) == (self.ignition_number, record.code);
            *kept = record.repeats;
            let place = self.contained.faults.newest_first().find(same).filter(|place| place.whole);
            *saved = place.map_or(0, |place| place.repeats);
        }
        records
    }

    // ------------------------------------------------------------ в работе

    /// Событие «включение зажигания»: новая поездка, новый паспорт начинает действовать. Вызывают до измерения. Паспорт
    /// действует, даже если его ещё не записали или не хватило места: калибровку приняли, а прежний мог быть от другой заслонки.
    pub fn begin_ride(&mut self) {
        self.ignition_number = self.ignition_number.saturating_add(1);
        (self.saved_repeats, self.kept_repeats) = ([0; FAULT_COUNT], [0; FAULT_COUNT]);
        let throttle_is_saved = core::mem::take(&mut self.throttle_waits_for_start);
        if let Some(profile) = self.new_throttle {
            self.throttle = InUse { profile, status: ProfileStatus::Ok };
        } else if throttle_is_saved {
            self.throttle = throttle_in_use(&self.contained);
        }
        let grip_is_saved = core::mem::take(&mut self.grip_waits_for_start);
        if self.new_grip.is_some() {
            self.grip = InUse { profile: self.new_grip, status: ProfileStatus::Ok };
        } else if grip_is_saved {
            self.grip = grip_in_use(&self.contained);
        }
    }

    /// Один цикл, после команды мосту. Пишет не больше одного куска и только в режиме «отключено» (STOR-05).
    pub fn step(&mut self, memory: &mut impl Memory, outputs: &Outputs, records: &FaultRecords, ignition_on: bool) {
        self.take_new_profiles(outputs);
        if outputs.mode != Mode::Off || outputs.bridge_command.is_on() {
            return;
        }
        let unfinished = self.writing.take();
        let Some((item, mut writing)) = unfinished.or_else(|| self.next(records, ignition_on)) else { return };
        match self.contained.write_piece(memory, &mut writing) {
            Progress::Going => self.writing = Some((item, writing)),
            Progress::Done => self.finish(item),
            Progress::NoRoom => {}
        }
    }

    /// Калибровка принята. Прежний паспорт, который ещё пишут, больше не нужен.
    fn take_new_profiles(&mut self, outputs: &Outputs) {
        if outputs.new_throttle_profile.is_some() {
            self.new_throttle = outputs.new_throttle_profile;
            self.writing = self.writing.filter(|(item, _)| *item != Item::Throttle);
        }
        if outputs.new_grip_profile.is_some() {
            self.new_grip = outputs.new_grip_profile;
            self.writing = self.writing.filter(|(item, _)| *item != Item::Grip);
        }
    }

    fn next(&self, records: &FaultRecords, ignition_on: bool) -> Option<(Item, Writing)> {
        let item = self.missing().or_else(|| self.unsaved_fault(records, ignition_on))?;
        if !self.has_room(item) {
            return None;
        }
        Some((item, self.begin(item, Some(records))?))
    }

    /// Поместится ли запись, не занимая последнего места.
    fn has_room(&self, item: Item) -> bool {
        self.contained.free() >= item.pieces().saturating_add(SPARE_ROOM)
    }

    /// Чего не хватает кроме записей о неисправностях. Таблица главы «Хранение», строки 1–4: действует первая.
    fn missing(&self) -> Option<Item> {
        let outdated = |contents: &Stored<Contents>| {
            !contents.whole() || contents.number <= self.rival_contents || contents.value != self.contents_for(&self.contained)
        };
        if self.contained.contents.as_ref().is_none_or(outdated) {
            Some(Item::Contents)
        } else if self.new_throttle.is_some() || self.contained.throttle.is_some_and(|profile| !profile.whole()) {
            Some(Item::Throttle)
        } else if self.new_grip.is_some() || self.contained.grip.is_some_and(|profile| !profile.whole()) {
            Some(Item::Grip)
        } else {
            let no_baseline = match &self.contained.baseline {
                Some(baseline) => !baseline.whole(),
                None => self.contained.throttle.is_some(),
            };
            no_baseline.then_some(Item::Baseline)
        }
    }

    /// Строки 5 и 6 той же таблицы. Место, отложенное для паспортов, записи о неисправностях не занимают (STOR-18).
    fn unsaved_fault(&self, records: &FaultRecords, ignition_on: bool) -> Option<Item> {
        if self.contained.free() < PROFILES_ROOM.saturating_add(Kind::Fault.pieces()) {
            return None;
        }
        let rows = records.rows().iter().zip(&self.saved_repeats).enumerate();
        rows.filter_map(|(row, (record, saved))| Some((row, record.as_ref()?.repeats, *saved)))
            .find(|(_, repeats, saved)| *saved == 0 || (!ignition_on && repeats > saved))
            .map(|(row, repeats, _)| Item::Fault { row, ignition_number: self.ignition_number, repeats })
    }

    /// Начать запись. `None`: записывать нечего.
    fn begin(&self, item: Item, records: Option<&FaultRecords>) -> Option<Writing> {
        let contained = &self.contained;
        Some(match item {
            Item::Contents => {
                let contents = self.contents_for(contained);
                contained.begin(Kind::Contents, |data| contents.write(data))
            }
            Item::Throttle => {
                let profile = self.new_throttle.or(self.contained.throttle.map(|stored| stored.value))?;
                contained.begin(Kind::Throttle, |data| layout::write_throttle(data, &profile))
            }
            Item::Grip => {
                let profile = self.new_grip.or(self.contained.grip.map(|stored| stored.value))?;
                contained.begin(Kind::Grip, |data| layout::write_grip(data, &profile))
            }
            Item::Baseline => {
                let profile = contained.baseline.or(contained.throttle)?.value;
                contained.begin(Kind::Baseline, |data| layout::write_throttle(data, &profile))
            }
            Item::Fault { row, ignition_number, .. } => {
                let record = records?.rows().get(row)?.as_ref()?;
                contained.begin(Kind::Fault, |data| layout::write_fault(data, ignition_number, record))
            }
        })
    }

    /// Запись закончена и прочитана обратно.
    fn finish(&mut self, item: Item) {
        match item {
            Item::Throttle => self.throttle_waits_for_start |= self.new_throttle.take().is_some(),
            Item::Grip => self.grip_waits_for_start |= self.new_grip.take().is_some(),
            // зажигание могли включить посреди записи: тогда она относится к прежней поездке
            Item::Fault { row, ignition_number, repeats } if ignition_number == self.ignition_number => {
                if let Some(saved) = self.saved_repeats.get_mut(row) {
                    *saved = repeats;
                }
            }
            Item::Contents | Item::Baseline | Item::Fault { .. } => {}
        }
    }

    /// Запись о неисправности, которую нужно положить в память, которую сброс не стирает: номер строки и байты.
    /// За цикл не больше одной (STOR-19).
    pub fn record_to_keep(&mut self, records: &FaultRecords) -> Option<(usize, KeptRecord)> {
        let mut rows = records.rows().iter().zip(&mut self.kept_repeats).enumerate();
        let (row, record, kept) = rows.find_map(|(row, (record, kept))| {
            let record = record.as_ref().filter(|record| record.repeats != *kept)?;
            Some((row, record, kept))
        })?;
        *kept = record.repeats;
        let bytes = Record::new(Kind::Fault, 0, |data| layout::write_fault(data, self.ignition_number, record));
        let mut kept_record = [0; KEPT_BYTES];
        for (index, place) in kept_record.as_chunks_mut::<PIECE_BYTES>().0.iter_mut().enumerate() {
            *place = bytes.piece(index)?;
        }
        Some((row, kept_record))
    }

    // ------------------------------------------------------------ общие вопросы

    /// Каким должно быть оглавление этой области. Потерянный паспорт остаётся названным: так видно, что он потерян.
    fn contents_for(&self, contained: &Contained) -> Contents {
        let named = named(&self.contained);
        let throttle = contained.throttle.as_ref().map(|stored| (stored.number, stored.whole()));
        let grip = contained.grip.as_ref().map(|stored| (stored.number, stored.whole()));
        let (throttle_number, throttle_one_copy) = numbers_to_name(throttle, named.throttle_number);
        let (grip_number, grip_one_copy) = numbers_to_name(grip, named.grip_number);
        Contents { ignition_number: self.ignition_number, throttle_number, grip_number, throttle_one_copy, grip_one_copy }
    }

    /// Сколько кусков займёт всё, чего не хватает: каждый вид записи не больше одного раза и ещё одно оглавление.
    fn room_for_missing(&self) -> usize {
        let kinds = [
            (self.contained.throttle.is_some_and(|profile| !profile.whole()), Kind::Throttle),
            (self.contained.grip.is_some_and(|profile| !profile.whole()), Kind::Grip),
            (self.contained.baseline.is_none_or(|baseline| !baseline.whole()), Kind::Baseline),
            (true, Kind::Contents),
        ];
        kinds.into_iter().filter(|(missing, _)| *missing).fold(0, |sum, (_, kind)| sum.saturating_add(kind.pieces()))
    }
}

/// Какие паспорта одного вида назовёт оглавление (STOR-20): тот, у которого целы обе копии, и более новый, у которого пока
/// цела одна. Действующий паспорт оглавление не отвергает никогда.
fn numbers_to_name(acting: Option<(u32, bool)>, named_number: u32) -> (u32, u32) {
    match acting {
        Some((number, true)) => (number, 0),
        Some((number, false)) if number != named_number => (named_number, number),
        Some((_, false)) | None => (named_number, 0),
    }
}

/// Что назвало последнее оглавление.
fn named(contained: &Contained) -> Contents {
    contained.contents.as_ref().map_or(Contents::default(), |contents| contents.value)
}

/// Какой физический паспорт действует и в каком он состоянии: таблица главы «Запуск процессора» (STOR-02, STOR-03).
fn throttle_in_use(contained: &Contained) -> InUse<ThrottleProfile> {
    let named_number = named(contained).throttle_number;
    match (&contained.throttle, &contained.baseline) {
        (Some(stored), _) => InUse { profile: stored.value, status: status_of(stored) },
        (None, Some(baseline)) if named_number > 0 => InUse { profile: baseline.value, status: ProfileStatus::BothCopiesDamaged },
        (None, _) => InUse { profile: NO_THROTTLE_PROFILE, status: ProfileStatus::Missing },
    }
}

fn grip_in_use(contained: &Contained) -> InUse<Option<GripProfile>> {
    let named_number = named(contained).grip_number;
    match &contained.grip {
        Some(stored) => InUse { profile: Some(stored.value), status: status_of(stored) },
        None if named_number > 0 => InUse { profile: None, status: ProfileStatus::BothCopiesDamaged },
        None => InUse { profile: None, status: ProfileStatus::Missing },
    }
}

fn status_of<T>(stored: &Stored<T>) -> ProfileStatus {
    if stored.whole() { ProfileStatus::Ok } else { ProfileStatus::OneCopyDamaged }
}

/// Паспорта нет. Упоры совпадают, поэтому измерение не верит ни одному датчику, а управление мост не просит.
pub const NO_THROTTLE_PROFILE: ThrottleProfile = ThrottleProfile {
    sensor_1: SensorEnds { closed_raw: 0, open_raw: 0 },
    sensor_2: SensorEnds { closed_raw: 0, open_raw: 0 },
    main_sensor: 1,
    rest_pct: 0.0,
    spring_closing_time_ms: 0.0,
    spring_v: [0.0; TRAVEL_POINTS],
    friction_avg_v: 0.0,
    inertia: 0.0,
    back_emf: 0.0,
    viscosity: 0.0,
    motor_delay_ms: 0.0,
    cogging_period_pct: 0.0,
    cogging_v: [0.0; COGGING_POINTS],
    motor_resistance_ohm: 0.0,
};
