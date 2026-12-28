//! Управление: сколько вольт подать на мотор заслонки (`docs/control.ru.md`).
//!
//! | файл | часть |
//! |---|---|
//! | `position_controller` | регулятор: ведёт заслонку за заданием |
//! | `profile_tables` | пружина, трение и магниты в любом положении |
pub mod position_controller;
mod profile_tables;

/// Секунд в миллисекунде. Время в формулах секунды, а в паспорте и настройках миллисекунды.
const S_PER_MS: f32 = 0.001;

/// «огр» документа: `value`, но не меньше `low` и не больше `high`.
///
/// Не число остаётся не числом: защита обязана его увидеть (CTRL-22). `f32::clamp` здесь не годится: если не число граница,
/// он останавливает программу.
fn limit(value: f32, low: f32, high: f32) -> f32 {
    if value < low {
        low
    } else if value > high {
        high
    } else {
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// CTRL-22: не число проходит насквозь, а не число в границе не останавливает программу.
    #[test]
    fn limit_keeps_not_a_number() {
        assert_eq!([limit(5.0, 0.0, 2.0), limit(-5.0, 0.0, 2.0), limit(1.0, 0.0, 2.0)], [2.0, 0.0, 1.0]);
        assert!(limit(f32::NAN, -12.0, 12.0).is_nan());
        assert_eq!(limit(5.0, f32::NAN, f32::NAN), 5.0);
    }
}
