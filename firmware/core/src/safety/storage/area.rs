//! Одна область памяти: что в ней лежит, как прочитать её и как дописать запись.
use super::layout::{self, Contents, Head, Kind, Record};
use super::{AREA_PIECES, Area, BLANK, Memory};
use crate::safety::fault_records::FaultRecord;
use crate::safety::limits::FAULT_LOG_SIZE;
use crate::safety::retained::Writer;
use crate::safety::{GripProfile, ThrottleProfile};

/// Данные последней записи одного вида. Какие копии целы, известно по отдельности.
#[derive(Clone, Copy, Debug)]
pub(super) struct Stored<T> {
    pub(super) value: T,
    pub(super) number: u32,
    /// Где начинается запись. По месту узнают вторую копию: она лежит сразу за первой.
    start: usize,
    usual_copy: bool,
    inverted_copy: bool,
}

impl<T> Stored<T> {
    /// Целы обе копии.
    pub(super) fn whole(&self) -> bool {
        self.usual_copy && self.inverted_copy
    }

    fn mark(&mut self, inverted: bool) {
        if inverted {
            self.inverted_copy = true;
        } else {
            self.usual_copy = true;
        }
    }

    /// Запомнить копию, если она новее прежней. Вторую копию той же записи только отметить: данные в ней те же.
    fn keep_newest(slot: &mut Option<Self>, value: T, place: Place) {
        let Place { number, start, inverted } = place;
        match slot {
            Some(stored) if (stored.number, stored.start) > (number, start) => {}
            Some(stored) if (stored.number, stored.start) == (number, start) => stored.mark(inverted),
            _ => {
                let mut stored = Self { value, number, start, usual_copy: false, inverted_copy: false };
                stored.mark(inverted);
                *slot = Some(stored);
            }
        }
    }
}

/// Копия, которую нашли: номер записи, где запись начинается и которая это из двух копий.
#[derive(Clone, Copy, Debug)]
struct Place {
    number: u32,
    start: usize,
    inverted: bool,
}

/// Номер записи о неисправности и место, где она начинается.
#[derive(Clone, Copy, Debug)]
struct Found {
    number: u32,
    start: usize,
}

/// Где лежит запись о неисправности и что нужно знать, не читая её.
#[derive(Clone, Copy, Debug)]
pub(super) struct FaultPlace {
    pub(super) ignition_number: u32,
    pub(super) code: u8,
    pub(super) repeats: u16,
    /// Целы обе копии. Одна могла не дописаться, тогда запись ещё не сохранена.
    pub(super) whole: bool,
    found: Found,
    /// Та же неисправность с меньшим числом повторов. Новая запись могла не дописаться и сейчас прочитаться, а потом нет.
    before: Option<Found>,
}

/// Последние `fault_log_size` записей о неисправностях в том порядке, в каком их записали (STOR-07).
#[derive(Clone, Copy, Debug)]
pub(super) struct FaultPlaces {
    /// Кольцо: перед `next` лежат последние записи, а с `next` начинаются самые старые.
    places: [Option<FaultPlace>; FAULT_LOG_SIZE],
    next: usize,
}

impl FaultPlaces {
    const fn new() -> Self {
        Self { places: [None; FAULT_LOG_SIZE], next: 0 }
    }

    pub(super) fn newest_first(&self) -> impl Iterator<Item = &FaultPlace> {
        let (later, earlier) = self.places.split_at_checked(self.next).unwrap_or_default();
        later.iter().rev().chain(earlier.iter().rev()).flatten()
    }

    pub(super) fn oldest_first(&self) -> impl Iterator<Item = &FaultPlace> {
        let (later, earlier) = self.places.split_at_checked(self.next).unwrap_or_default();
        earlier.iter().chain(later).flatten()
    }

    /// Учесть запись. Их приносят в том порядке, в каком они лежат, и номер включения в них не убывает. Поэтому прежнюю
    /// запись о той же неисправности ищут только среди последних, а не во всём журнале.
    fn keep(&mut self, new: FaultPlace) {
        let (later, earlier) = self.places.split_at_mut_checked(self.next).unwrap_or_default();
        let known = (later.iter_mut().rev().chain(earlier.iter_mut().rev()).flatten())
            .take_while(|place| place.ignition_number >= new.ignition_number)
            .find(|place| (place.ignition_number, place.code) == (new.ignition_number, new.code));
        match known {
            Some(place) if place.found.start == new.found.start => place.whole = true, // вторая копия той же записи
            Some(place) => *place = FaultPlace { before: Some(place.found), ..new },
            None => {
                if let Some(oldest) = self.places.get_mut(self.next) {
                    *oldest = Some(new);
                }
                self.next = self.next.saturating_add(1).checked_rem(FAULT_LOG_SIZE).unwrap_or(0);
            }
        }
    }
}

/// Запись, которую сейчас пишут по кускам.
#[derive(Clone, Copy, Debug)]
pub(super) struct Writing {
    record: Record,
    written: usize,
    start: usize,
}

#[cfg(test)]
impl Writing {
    pub(super) fn last_piece_of_first_copy(&self) -> super::Piece {
        self.record.piece(self.record.kind.copy_pieces() - 1).unwrap()
    }
}

/// Чем закончился один кусок.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Progress {
    Going,
    Done,
    NoRoom,
}

/// Оглавления одной области.
#[derive(Clone, Copy, Debug)]
pub(super) struct ContentsSeen {
    /// Новейшее целое.
    pub(super) newest: Option<Stored<Contents>>,
    /// Наибольший номер, который виден, даже у недописанного.
    pub(super) visible_number: u32,
}

impl ContentsSeen {
    /// Номер новейшего целого, ноль: оглавления нет.
    pub(super) fn number(&self) -> u32 {
        self.newest.as_ref().map_or(0, |contents| contents.number)
    }
}

/// Что лежит в области.
#[derive(Clone, Debug)]
pub(super) struct Contained {
    pub(super) area: Area,
    /// Сколько кусков занято. Дальше чисто.
    used: usize,
    last_number: u32,
    /// Наибольший номер включения зажигания, который здесь встретился.
    pub(super) ignition_number: u32,
    pub(super) throttle: Option<Stored<ThrottleProfile>>,
    pub(super) grip: Option<Stored<GripProfile>>,
    pub(super) baseline: Option<Stored<ThrottleProfile>>,
    pub(super) contents: Option<Stored<Contents>>,
    pub(super) faults: FaultPlaces,
}

impl Contained {
    /// Стёртая область. Номера записей продолжаются, иначе новое оглавление показалось бы старым.
    pub(super) fn blank(area: Area, last_number: u32) -> Self {
        Self {
            area,
            used: 0,
            last_number,
            ignition_number: 0,
            throttle: None,
            grip: None,
            baseline: None,
            contents: None,
            faults: FaultPlaces::new(),
        }
    }

    /// Прочитать область, оглавление которой уже известно. Второй раз его не читают: недописанное могло бы прочитаться иначе, и
    /// паспорта выбрали бы по одному оглавлению, а действовало бы другое.
    pub(super) fn read(memory: &impl Memory, area: Area, contents: Stored<Contents>) -> Self {
        let mut contained = Self::blank(area, contents.number);
        (contained.contents, contained.ignition_number) = (Some(contents), contents.value.ignition_number);
        contained.used = scan(
            memory,
            area,
            |_| true,
            |piece, head, record| match record {
                Some(record) if record.kind != Kind::Contents => contained.remember(piece, record, head.inverted),
                _ => contained.notice_number(head.number),
            },
        );
        contained
    }

    /// В области ничего нашего нет. Занятое место занято.
    pub(super) fn foreign(memory: &impl Memory, area: Area) -> Self {
        Self { used: scan(memory, area, |_| false, |_, _, _| {}), ..Self::blank(area, 0) }
    }

    /// Найти оглавления области. Остальные записи не проверяем, а пропускаем: так вдвое быстрее.
    pub(super) fn find_contents(memory: &impl Memory, area: Area) -> ContentsSeen {
        let mut seen = ContentsSeen { newest: None, visible_number: 0 };
        scan(
            memory,
            area,
            |kind| kind == Kind::Contents,
            |piece, head, record| {
                seen.visible_number = seen.visible_number.max(head.number);
                if let Some(record) = record {
                    // другой `profile_version`: номер включения верен, а паспортов для этой программы в нём нет
                    let contents = record.data(Contents::read).or_else(|| Contents::of_other_version(record));
                    remember(&mut seen.newest, contents, Place::of(record, piece, head.inverted));
                }
            },
        );
        seen
    }

    /// Номер записи, которая сейчас не читается. Недописанная может прочитаться завтра, поэтому следующая запись обязана
    /// получить номер больше (STOR-21). Слишком большой номер сам испорчен: столько записей в области не помещается.
    pub(super) fn notice_number(&mut self, number: u32) {
        if number <= self.last_number.saturating_add(AREA_PIECES as u32) {
            self.last_number = self.last_number.max(number);
        }
    }

    /// Учесть целую копию: прочитанную при запуске или только что записанную. Копии приходят в том порядке, в каком лежат.
    fn remember(&mut self, piece: usize, record: &Record, inverted: bool) {
        self.last_number = self.last_number.max(record.number);
        let place = Place::of(record, piece, inverted);
        let named = self.contents.as_ref().map_or(Contents::default(), |contents| contents.value);
        match record.kind {
            Kind::Throttle if !self.is_accepted(place.number, [named.throttle_number, named.throttle_one_copy]) => {}
            Kind::Throttle => remember(&mut self.throttle, record.data(layout::read_throttle), place),
            Kind::Grip if !self.is_accepted(place.number, [named.grip_number, named.grip_one_copy]) => {}
            Kind::Grip => remember(&mut self.grip, record.data(layout::read_grip), place),
            Kind::Baseline => remember(&mut self.baseline, record.data(layout::read_throttle), place),
            Kind::Contents => remember(&mut self.contents, record.data(Contents::read), place),
            Kind::Fault => {
                if let Some((ignition_number, FaultRecord { code, repeats, .. })) = record.data(layout::read_fault) {
                    self.ignition_number = self.ignition_number.max(ignition_number);
                    let found = Found { number: place.number, start: place.start };
                    self.faults.keep(FaultPlace { ignition_number, code, repeats, whole: false, found, before: None });
                }
            }
        }
    }

    /// Действует паспорт, который назвало оглавление, или записанный после него. Остальные оглавление уже отвергло: они от
    /// прежней калибровки или недописаны и прочитались только теперь (STOR-22).
    fn is_accepted(&self, number: u32, named_numbers: [u32; 2]) -> bool {
        named_numbers.contains(&number) || number > self.contents_number()
    }

    /// Прочитать запись о неисправности целиком. Первая копия не цела: берём вторую, она лежит следом. Не цела и она: берём
    /// прежнюю запись о той же неисправности.
    pub(super) fn read_fault(&self, memory: &impl Memory, place: &FaultPlace) -> Option<(u32, FaultRecord)> {
        let copies =
            |Found { number, start }: Found| [(number, start), (number, start.saturating_add(Kind::Fault.copy_pieces()))];
        copies(place.found).into_iter().chain(place.before.into_iter().flat_map(copies)).find_map(|(number, piece)| {
            let head = Head::recognise(memory.read(self.area, piece)?)?;
            let mut record = Record::blank();
            let whole = read_record(&mut record, memory, self.area, piece, head);
            (whole && record.number == number).then(|| record.data(layout::read_fault))?
        })
    }

    /// Номер действующего оглавления, ноль: его нет.
    pub(super) fn contents_number(&self) -> u32 {
        self.contents.as_ref().map_or(0, |contents| contents.number)
    }

    /// Наибольший номер, который видели в этой области и в оглавлениях второй.
    pub(super) fn last_number(&self) -> u32 {
        self.last_number
    }

    /// Сколько кусков ещё чисто.
    pub(super) fn free(&self) -> usize {
        AREA_PIECES.saturating_sub(self.used)
    }

    /// Начать новую запись. Она получает следующий номер.
    pub(super) fn begin(&self, kind: Kind, write_data: impl FnOnce(&mut Writer)) -> Writing {
        let record = Record::new(kind, self.last_number.saturating_add(1), write_data);
        Writing { record, written: 0, start: 0 }
    }

    /// Записать один кусок. Не записался: вся запись начинается заново на следующем чистом месте (STOR-17).
    pub(super) fn write_piece(&mut self, memory: &mut impl Memory, writing: &mut Writing) -> Progress {
        let kind = writing.record.kind;
        if self.free() < kind.pieces().saturating_sub(writing.written) {
            return Progress::NoRoom;
        }
        let Some(piece) = writing.record.piece(writing.written) else { return Progress::Done };
        if writing.written == 0 {
            writing.start = self.used;
        }
        let written = memory.write(self.area, self.used, piece);
        self.used = self.used.saturating_add(1);
        writing.written = if written { writing.written.saturating_add(1) } else { 0 };
        if writing.written < kind.pieces() {
            return Progress::Going;
        }
        self.remember(writing.start, &writing.record, false);
        self.remember(writing.start.saturating_add(kind.copy_pieces()), &writing.record, true);
        Progress::Done
    }

    /// Записать всё сразу. Только до начала цикла управления. Ответ: поместилось ли.
    pub(super) fn append(&mut self, memory: &mut impl Memory, kind: Kind, write_data: impl FnOnce(&mut Writer)) -> bool {
        let mut writing = self.begin(kind, write_data);
        loop {
            match self.write_piece(memory, &mut writing) {
                Progress::Going => {}
                Progress::Done => return true,
                Progress::NoRoom => return false,
            }
        }
    }
}

impl Place {
    fn of(record: &Record, piece: usize, inverted: bool) -> Self {
        let before = if inverted { record.kind.copy_pieces() } else { 0 };
        Self { number: record.number, start: piece.saturating_sub(before), inverted }
    }
}

/// Данных нет: запись от другой версии, для этой программы её не существует (STOR-04).
fn remember<T>(slot: &mut Option<Stored<T>>, value: Option<T>, place: Place) {
    if let Some(value) = value {
        Stored::keep_newest(slot, value, place);
    }
}

/// Перебрать по порядку копии нужных видов. Копия не цела: отдаём только её начало. Ответ: с какого куска можно писать.
///
/// Каждая копия находится сама по себе, по своему началу. Поэтому испорченный кусок не прячет то, что лежит за ним.
fn scan(
    memory: &impl Memory,
    area: Area,
    wanted: impl Fn(Kind) -> bool,
    mut found: impl FnMut(usize, Head, Option<&Record>),
) -> usize {
    let (mut piece, mut used) = (0usize, 0);
    let mut record = Record::blank(); // одна на всю область: переносить триста байтов ради каждой копии слишком долго
    while piece < AREA_PIECES {
        let start = memory.read(area, piece);
        if start == Some(BLANK) {
            piece = piece.saturating_add(1);
            continue;
        }
        let length = match start.and_then(Head::recognise) {
            Some(head) if !wanted(head.kind) => {
                if second_copy_follows(memory, area, piece, head) {
                    head.kind.copy_pieces()
                } else {
                    1
                }
            }
            Some(head) => {
                let whole = read_record(&mut record, memory, area, piece, head);
                found(piece, head, whole.then_some(&record));
                if whole { head.kind.copy_pieces() } else { 1 }
            }
            None => 1,
        };
        piece = piece.saturating_add(length);
        used = piece;
    }
    // После запуска первый чистый кусок не занимают (STOR-23). На нём могло пропасть питание: он недописан и только выглядит
    // чистым. Запись, которая легла бы на него, завтра могла бы не прочитаться.
    used.saturating_add(1).min(AREA_PIECES)
}

/// Лежит ли за этой копией вторая. Лежит, значит, первую дописали до конца, и её можно пропустить, не проверяя. От
/// недописанной записи осталось начало, а сразу за ней лежит другая, и пропускать её нельзя.
fn second_copy_follows(memory: &impl Memory, area: Area, piece: usize, head: Head) -> bool {
    let next = piece.saturating_add(head.kind.copy_pieces());
    let second = if next < AREA_PIECES { memory.read(area, next).and_then(Head::recognise) } else { None };
    !head.inverted && second.is_some_and(|second| second.inverted && (second.kind, second.number) == (head.kind, head.number))
}

/// Прочитать копию. Ответ: цела ли она.
fn read_record(record: &mut Record, memory: &impl Memory, area: Area, first_piece: usize, head: Head) -> bool {
    record.read(head, |index| {
        Some(first_piece.saturating_add(index)).filter(|piece| *piece < AREA_PIECES).and_then(|piece| memory.read(area, piece))
    })
}
