//! Из каких байтов состоит запись.
//!
//! ```text
//! знак, вид, версия, длина | номер | данные | набивка | контрольная сумма
//!   1     1     1       1  |   4   |        |         |        4
//! ```
//!
//! Длина считается в кусках. Во второй копии каждый бит противоположен. Здесь только укладка чисел, порядок записи не здесь.
use super::{PIECE_BYTES, Piece};
use crate::safety::fault_records::FaultRecord;
use crate::safety::limits::PROFILE_VERSION;
use crate::safety::retained::{Reader, Writer, checksum};
use crate::safety::{COGGING_POINTS, GripProfile, SensorEnds, StartKind, TRAVEL_POINTS, ThrottleProfile};

/// Знак начала. Инвертированный он другой, поэтому копии не путаются.
const SIGN: u8 = 0xA5;
/// Набивка до целого куска: не похожа ни на чистое место, ни на нули.
const FILLER: u8 = 0xA5;
/// Изменился состав записи о неисправности: увеличить, прежние записи программа пропустит.
const FAULT_VERSION: u8 = 1;

const HEAD_BYTES: usize = 8;
const SUM_BYTES: usize = 4;
const THROTTLE_BYTES: usize = 9 + 4 * (9 + TRAVEL_POINTS + COGGING_POINTS);
const GRIP_BYTES: usize = 9;
const CONTENTS_BYTES: usize = 20;
const FAULT_BYTES: usize = 34;

/// Наибольшая копия: физический паспорт.
const COPY_MAX_BYTES: usize = Kind::Throttle.copy_pieces() * PIECE_BYTES;
/// Копия записи о неисправности. В таком же виде запись ждёт в памяти, которую сброс не стирает.
pub const KEPT_BYTES: usize = Kind::Fault.copy_pieces() * PIECE_BYTES;

/// Вид записи. Номера стоят в памяти, изменять их нельзя.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    Throttle = 1,
    Grip = 2,
    Baseline = 3,
    Contents = 4,
    Fault = 5,
}

impl Kind {
    const ALL: [Self; 5] = [Self::Throttle, Self::Grip, Self::Baseline, Self::Contents, Self::Fault];

    const fn data_bytes(self) -> usize {
        match self {
            Self::Throttle | Self::Baseline => THROTTLE_BYTES,
            Self::Grip => GRIP_BYTES,
            Self::Contents => CONTENTS_BYTES,
            Self::Fault => FAULT_BYTES,
        }
    }

    /// Сколько кусков занимает одна копия.
    pub(super) const fn copy_pieces(self) -> usize {
        self.data_bytes().saturating_add(HEAD_BYTES).saturating_add(SUM_BYTES).div_ceil(PIECE_BYTES)
    }

    /// Сколько кусков занимает вся запись: две копии.
    pub(super) const fn pieces(self) -> usize {
        self.copy_pieces().saturating_mul(2)
    }

    /// Версия данных. Оглавление называет паспорта, поэтому номер у них общий (STOR-04).
    pub(super) const fn version(self) -> u8 {
        match self {
            Self::Throttle | Self::Grip | Self::Baseline | Self::Contents => PROFILE_VERSION,
            Self::Fault => FAULT_VERSION,
        }
    }
}

/// Начало копии: что это за запись.
#[derive(Clone, Copy, Debug)]
pub(super) struct Head {
    pub(super) kind: Kind,
    pub(super) number: u32,
    pub(super) inverted: bool,
}

impl Head {
    /// Начинается ли с этого куска копия, обычная или инвертированная.
    pub(super) fn recognise(piece: Piece) -> Option<Self> {
        [false, true].into_iter().find_map(|inverted| {
            let [sign, kind_number, _, pieces, number @ ..] = turned(piece, inverted);
            let kind = Kind::ALL.into_iter().find(|kind| *kind as u8 == kind_number)?;
            let number = u32::from_le_bytes(number);
            (sign == SIGN && usize::from(pieces) == kind.copy_pieces()).then_some(Self { kind, number, inverted })
        })
    }
}

/// Инвертированную копию перевернуть в обычную, и наоборот. Сразу восемь байтов: по одному было бы вчетверо дольше.
fn turned(piece: Piece, inverted: bool) -> Piece {
    let bits = u64::from_ne_bytes(piece);
    (if inverted { !bits } else { bits }).to_ne_bytes()
}

/// Одна запись, байты обычной копии.
#[derive(Clone, Copy, Debug)]
pub(super) struct Record {
    pub(super) kind: Kind,
    pub(super) version: u8,
    pub(super) number: u32,
    bytes: [u8; COPY_MAX_BYTES],
}

impl Record {
    pub(super) fn new(kind: Kind, number: u32, write_data: impl FnOnce(&mut Writer)) -> Self {
        let mut record = Self { kind, version: kind.version(), number, bytes: [FILLER; COPY_MAX_BYTES] };
        if let Some((body, sum)) = record.copy_mut().split_last_chunk_mut::<SUM_BYTES>() {
            let mut to = Writer::new(body);
            to.u8(SIGN);
            to.u8(kind as u8);
            to.u8(kind.version());
            to.u8(kind.copy_pieces() as u8);
            to.u32(number);
            write_data(&mut to);
            *sum = checksum(body).to_le_bytes();
        }
        record
    }

    /// Место, куда читают копии.
    pub(super) fn blank() -> Self {
        Self { kind: Kind::Contents, version: 0, number: 0, bytes: [FILLER; COPY_MAX_BYTES] }
    }

    /// Прочитать копию по кускам. «Нет»: она не цела, и пользоваться прочитанным нельзя.
    pub(super) fn read(&mut self, head: Head, mut piece: impl FnMut(usize) -> Option<Piece>) -> bool {
        self.kind = head.kind;
        for (index, place) in self.copy_mut().as_chunks_mut::<PIECE_BYTES>().0.iter_mut().enumerate() {
            let Some(piece) = piece(index) else { return false };
            *place = turned(piece, head.inverted);
        }
        let Some((body, sum)) = self.copy().split_last_chunk::<SUM_BYTES>() else { return false };
        let Some(([_, _, version, _, number @ ..], _)) = body.split_first_chunk::<HEAD_BYTES>() else { return false };
        let whole = checksum(body) == u32::from_le_bytes(*sum);
        (self.version, self.number) = (*version, u32::from_le_bytes(*number));
        whole
    }

    fn copy(&self) -> &[u8] {
        self.bytes.get(..self.kind.copy_pieces().saturating_mul(PIECE_BYTES)).unwrap_or_default()
    }

    fn copy_mut(&mut self) -> &mut [u8] {
        self.bytes.get_mut(..self.kind.copy_pieces().saturating_mul(PIECE_BYTES)).unwrap_or_default()
    }

    /// Кусок записи по порядку: сначала обычная копия, сразу за ней инвертированная. `None`: запись кончилась.
    pub(super) fn piece(&self, index: usize) -> Option<Piece> {
        let copy = self.copy().as_chunks::<PIECE_BYTES>().0;
        match copy.get(index) {
            Some(piece) => Some(*piece),
            None => copy.get(index.saturating_sub(copy.len())).map(|piece| turned(*piece, true)),
        }
    }

    /// Прочитать данные. Чужая версия: в них другой смысл, `None` (STOR-04).
    pub(super) fn data<T>(&self, read_data: impl FnOnce(&mut Reader) -> Option<T>) -> Option<T> {
        (self.version == self.kind.version()).then(|| read_data(&mut Reader::new(self.copy().get(HEAD_BYTES..)?)))?
    }
}

// ---------------------------------------------------------------- данные

/// Оглавление: номер включения зажигания и номера записей, в которых лежат действующие паспорта. Ноль: паспорта не было.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Contents {
    pub(super) ignition_number: u32,
    pub(super) throttle_number: u32,
    pub(super) grip_number: u32,
    /// Более новый паспорт, у которого пока цела одна копия. Прочитается: действует он. Не прочитается: действует названный
    /// выше, и повреждением это не считают, потому что новый могли не дописать.
    pub(super) throttle_one_copy: u32,
    pub(super) grip_one_copy: u32,
}

impl Contents {
    pub(super) fn write(&self, to: &mut Writer) {
        let Self { ignition_number, throttle_number, grip_number, throttle_one_copy, grip_one_copy } = *self;
        for number in [ignition_number, throttle_number, grip_number, throttle_one_copy, grip_one_copy] {
            to.u32(number);
        }
    }

    pub(super) fn read(from: &mut Reader) -> Option<Self> {
        Some(Self {
            ignition_number: from.u32()?,
            throttle_number: from.u32()?,
            grip_number: from.u32()?,
            throttle_one_copy: from.u32()?,
            grip_one_copy: from.u32()?,
        })
    }

    /// Оглавление от другого `profile_version`: номер включения верен, а паспортов для этой программы в нём нет.
    pub(super) fn of_other_version(record: &Record) -> Option<Self> {
        let from = &mut Reader::new(record.copy().get(HEAD_BYTES..)?);
        Some(Self { ignition_number: from.u32()?, ..Self::default() })
    }
}

/// Поля перечислены поимённо: появится новое, и программа не соберётся, пока его не начнут сохранять.
pub(super) fn write_throttle(to: &mut Writer, profile: &ThrottleProfile) {
    let ThrottleProfile {
        sensor_1,
        sensor_2,
        main_sensor,
        rest_pct,
        spring_closing_time_ms,
        spring_v,
        friction_avg_v,
        inertia,
        back_emf,
        viscosity,
        motor_delay_ms,
        cogging_period_pct,
        cogging_v,
        motor_resistance_ohm,
    } = profile;
    write_sensors(to, [sensor_1, sensor_2], *main_sensor);
    let numbers = [
        rest_pct,
        spring_closing_time_ms,
        friction_avg_v,
        inertia,
        back_emf,
        viscosity,
        motor_delay_ms,
        cogging_period_pct,
        motor_resistance_ohm,
    ];
    for number in numbers.into_iter().chain(spring_v).chain(cogging_v) {
        to.f32(*number);
    }
}

pub(super) fn read_throttle(from: &mut Reader) -> Option<ThrottleProfile> {
    let (sensor_1, sensor_2, main_sensor) = read_sensors(from)?;
    let mut profile = ThrottleProfile {
        sensor_1,
        sensor_2,
        main_sensor,
        rest_pct: from.f32()?,
        spring_closing_time_ms: from.f32()?,
        friction_avg_v: from.f32()?,
        inertia: from.f32()?,
        back_emf: from.f32()?,
        viscosity: from.f32()?,
        motor_delay_ms: from.f32()?,
        cogging_period_pct: from.f32()?,
        motor_resistance_ohm: from.f32()?,
        spring_v: [0.0; TRAVEL_POINTS],
        cogging_v: [0.0; COGGING_POINTS],
    };
    for number in profile.spring_v.iter_mut().chain(&mut profile.cogging_v) {
        *number = from.f32()?;
    }
    Some(profile)
}

pub(super) fn write_grip(to: &mut Writer, profile: &GripProfile) {
    let GripProfile { sensor_1, sensor_2, main_sensor } = profile;
    write_sensors(to, [sensor_1, sensor_2], *main_sensor);
}

pub(super) fn read_grip(from: &mut Reader) -> Option<GripProfile> {
    let (sensor_1, sensor_2, main_sensor) = read_sensors(from)?;
    Some(GripProfile { sensor_1, sensor_2, main_sensor })
}

fn write_sensors(to: &mut Writer, sensors: [&SensorEnds; 2], main_sensor: u8) {
    for SensorEnds { closed_raw, open_raw } in sensors {
        to.u16(*closed_raw);
        to.u16(*open_raw);
    }
    to.u8(main_sensor);
}

fn read_sensors(from: &mut Reader) -> Option<(SensorEnds, SensorEnds, u8)> {
    let mut ends = || Some(SensorEnds { closed_raw: from.u16()?, open_raw: from.u16()? });
    let (sensor_1, sensor_2) = (ends()?, ends()?);
    Some((sensor_1, sensor_2, from.u8()?))
}

/// Запись о неисправности вместе с номером включения зажигания.
pub(super) fn write_fault(to: &mut Writer, ignition_number: u32, record: &FaultRecord) {
    let FaultRecord { code, level, measured, limit, detail, repeats, time_ms, start_kind, grip_pct, position_pct, engine_rpm } =
        *record;
    to.u32(ignition_number);
    to.u32(time_ms);
    to.u8(code);
    to.u8(level);
    to.u8(detail);
    to.u8(match start_kind {
        StartKind::None => 0,
        StartKind::Ignition => 1,
        StartKind::Reset => 2,
    });
    to.u16(repeats);
    for number in [measured, limit, grip_pct, position_pct, Some(engine_rpm)] {
        to.f32(number.unwrap_or(f32::NAN)); // числа нет
    }
}

pub(super) fn read_fault(from: &mut Reader) -> Option<(u32, FaultRecord)> {
    let (ignition_number, time_ms) = (from.u32()?, from.u32()?);
    let (code, level, detail) = (from.u8()?, from.u8()?, from.u8()?);
    let start_kind = match from.u8()? {
        1 => StartKind::Ignition,
        2 => StartKind::Reset,
        _ => StartKind::None,
    };
    let repeats = from.u16()?;
    let mut number = || Some(from.f32()?).map(|number| Some(number).filter(|number| !number.is_nan()));
    let (measured, limit, grip_pct, position_pct) = (number()?, number()?, number()?, number()?);
    let engine_rpm = from.f32()?;
    let record =
        FaultRecord { code, level, measured, limit, detail, repeats, time_ms, start_kind, grip_pct, position_pct, engine_rpm };
    Some((ignition_number, record))
}
