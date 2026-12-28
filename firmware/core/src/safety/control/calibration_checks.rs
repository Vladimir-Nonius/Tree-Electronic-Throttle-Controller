//! Что проверяют обе калибровки в каждом цикле: защиту, пределы показаний и время (`docs/calibration.ru.md`,
//! «Чем заканчивается калибровка»).
//!
//! Неудача это всегда [`Rejection`]: причина, измеренное число и предел, который оно нарушило (CAL-15).
use core::cmp::Reverse;

use crate::safety::faults::{BridgeFault, FAULT_TABLE, Fault, FaultCodes, FaultRow, StartFault};
use crate::safety::limits::*;
use crate::safety::measurement::raw_in_range;
use crate::safety::{CalibrationReason, Rejection};

/// Калибровка продолжается или закончилась успешно. Неудача это `Err(Rejection)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CalibrationStep<Profile> {
    /// Номер шага или этапа и напряжение, которое он требует. `None`: мост нужно отключить.
    Running { step: u8, motor_voltage_request_v: Option<f32> },
    /// Новый паспорт.
    Accepted(Profile),
}

/// Число не больше предела, иначе результат не принимают. Не число предел тоже нарушает.
pub fn at_most(measured: f32, limit: f32, reason: CalibrationReason) -> Result<(), Rejection> {
    if measured <= limit { Ok(()) } else { Err(Rejection { reason, measured, limit }) }
}

/// Число не меньше предела, иначе результат не принимают.
pub fn at_least(measured: f32, limit: f32, reason: CalibrationReason) -> Result<(), Rejection> {
    if measured >= limit { Ok(()) } else { Err(Rejection { reason, measured, limit }) }
}

/// Защита не нашла ничего, что мешает калибровке (CAL-16).
pub fn check_faults(fault_codes: FaultCodes) -> Result<(), Rejection> {
    fault_found(fault_codes).map_or(Ok(()), Err)
}

/// Неисправность, с которой результат не принимают (CAL-16). Кодов несколько: называют код с наибольшим уровнем.
pub fn fault_found(fault_codes: FaultCodes) -> Option<Rejection> {
    let stopping = FAULT_TABLE.iter().filter(|row| fault_codes.contains(row.code) && stops_calibration(row));
    let worst = stopping.max_by_key(|row| (row.level, Reverse(row.code)))?;
    Some(Rejection { reason: CalibrationReason::FaultFound, measured: f32::from(worst.code), limit: 0.0 })
}

/// Мешает ли неисправность калибровке: уровень 1 и выше, запрет моста или мосту не хватает напряжения, код 46.
/// Повреждённый паспорт не мешает: калибровка его и заменяет.
fn stops_calibration(row: &FaultRow) -> bool {
    let profile_lost = matches!(row.fault, Fault::Start(StartFault::ThrottleProfileLost | StartFault::GripProfileLost));
    let bridge_is_weak = row.fault == Fault::Bridge(BridgeFault::Undervoltage);
    !profile_lost && (row.level >= 1 || row.inhibits_bridge || bridge_is_weak)
}

/// Показания двух датчиков в допустимых пределах. Одно неверное показание уже портит средние, поэтому ждать нечего.
pub fn check_range(raw: [u16; 2]) -> Result<(), Rejection> {
    let Some(wrong) = raw.into_iter().find(|raw| !raw_in_range(*raw)) else { return Ok(()) };
    let measured = scale_share(f32::from(wrong));
    let limit = if measured < RAW_MIN_SHARE { RAW_MIN_SHARE } else { RAW_MAX_SHARE };
    Err(Rejection { reason: CalibrationReason::SensorOutOfRange, measured, limit })
}

/// Показание или его изменение, доля шкалы.
pub fn scale_share(raw: f32) -> f32 {
    raw / RAW_FULL_SCALE
}

/// Сколько времени идёт калибровка, мс.
#[derive(Clone, Copy, Debug)]
pub struct Timer(u32);

impl Timer {
    pub const fn new() -> Self {
        Self(0)
    }

    /// Прошёл ещё один цикл. Срок вышел: результат не принимают (CAL-14).
    pub fn step(&mut self) -> Result<(), Rejection> {
        self.0 = self.0.saturating_add(1);
        at_most(self.0 as f32, CALIBRATION_TIME_MAX_MS as f32, CalibrationReason::TimeIsUp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found(codes: &[u8]) -> Option<f32> {
        let mut fault_codes = FaultCodes::default();
        codes.iter().for_each(|code| fault_codes.add(*code));
        fault_found(fault_codes).map(|rejection| rejection.measured)
    }

    /// CAL-16. Мешают: любой код уровня 1 и выше, запрет моста с уровнем 0 (42 и 81), мосту не хватает напряжения (46).
    /// Не мешают: паспорт (51–54) и остальные коды уровня 0.
    #[test]
    fn which_faults_stop_calibration() {
        for row in &FAULT_TABLE {
            let stops = (row.level >= 1 || [42, 46, 81].contains(&row.code)) && ![51, 52, 53, 54].contains(&row.code);
            assert_eq!(found(&[row.code]), stops.then_some(f32::from(row.code)), "код {}", row.code);
        }
    }

    /// Кодов несколько: наибольший уровень, при равных меньший номер. Паспорт не заслоняет настоящую причину.
    #[test]
    fn the_worst_fault_is_named() {
        for (codes, expected) in [
            (&[42, 24, 21][..], Some(21.0)),
            (&[24, 43, 23], Some(43.0)),
            (&[54, 42], Some(42.0)),
            (&[53, 54, 51], None),
            (&[], None),
        ] {
            assert_eq!(found(codes), expected, "{codes:?}");
        }
    }

    /// Пределы 2 и 98 % шкалы: 1311 и 64 224. Называют первый неверный датчик, долю шкалы и нарушенный предел.
    #[test]
    fn reading_out_of_range() {
        assert_eq!(check_range([1_311, 64_224]), Ok(()));
        for (raw, share, limit) in
            [([1_310, 30_000], 0.019_99, 0.02), ([30_000, 64_225], 0.980_01, 0.98), ([0, 65_535], 0.0, 0.02)]
        {
            let rejection = check_range(raw).unwrap_err();
            assert_eq!((rejection.reason, rejection.limit), (CalibrationReason::SensorOutOfRange, limit));
            assert!((rejection.measured - share).abs() < 1e-5, "{rejection:?}");
        }
    }

    /// CAL-14: 60 000 циклов можно, на следующем результат не принимают.
    #[test]
    fn time_is_up() {
        let mut timer = Timer::new();
        assert!((0..60_000).all(|_| timer.step().is_ok()));
        assert_eq!(timer.step(), Err(Rejection { reason: CalibrationReason::TimeIsUp, measured: 60_001.0, limit: 60_000.0 }));
    }

    /// CAL-15: предел сам допустим, а не число нет.
    #[test]
    fn limits_reject_not_a_number() {
        let reason = CalibrationReason::VoltageErrorLarge;
        assert!(
            at_most(0.3, 0.3, reason).is_ok() && at_most(0.31, 0.3, reason).is_err() && at_most(f32::NAN, 0.3, reason).is_err()
        );
        assert!(
            at_least(0.3, 0.3, reason).is_ok()
                && at_least(0.29, 0.3, reason).is_err()
                && at_least(f32::NAN, 0.3, reason).is_err()
        );
    }
}
