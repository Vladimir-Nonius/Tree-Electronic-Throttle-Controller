//! Закрытие без обратной связи: заслонку закрывает пружина, мотор её только замедляет (CTRL-10).
//!
//! Где заслонка, неизвестно, поэтому открыть её мотор не должен ни при какой ошибке. Пределов два: сила мотора не больше,
//! чем при калибровке, и коэффициент заполнения не больше `open_loop_duty_max` (CTRL-24).
use super::limit;
use crate::safety::ThrottleProfile;
use crate::safety::limits::*;
use crate::safety::retained::{Reader, Writer};

/// Память режима. Она переживает сброс процессора, поэтому режим не начинается повторно (CTRL-11).
#[derive(Clone, Copy, Debug)]
pub struct OpenLoopClosing {
    /// Сколько времени прошло с начала режима.
    open_loop_ms: u32,
    /// x_s: положение заслонки в начале режима. `None`: неизвестно.
    open_loop_start_pct: Option<f32>,
}

impl OpenLoopClosing {
    pub fn new() -> Self {
        Self { open_loop_ms: 0, open_loop_start_pct: None }
    }

    /// Время вышло: пора отключить мост.
    pub fn time_is_up(&self) -> bool {
        self.open_loop_ms >= OPEN_LOOP_CLOSING_TIME_MS
    }

    /// Один цикл. Ответ: сколько вольт требует режим. `None`: нет паспорта или x_s, мост нужно отключить. Время идёт и тогда.
    ///
    /// Сначала напряжение уравновешивает пружину, затем равномерно уменьшается до нуля.
    pub fn step(
        &mut self,
        position_pct: Option<f32>,
        profile: Option<&ThrottleProfile>,
        motor_gain: f32,
        supply_v: f32,
    ) -> Option<f32> {
        if self.open_loop_ms == 0 {
            self.open_loop_start_pct = position_pct;
        }
        let share_left = 1.0 - self.open_loop_ms as f32 / OPEN_LOOP_CLOSING_TIME_MS as f32;
        self.open_loop_ms = self.open_loop_ms.saturating_add(1);
        let hold_v = limit(motor_gain, f32::NEG_INFINITY, 1.0) * profile?.spring_at(self.open_loop_start_pct?);
        Some(limit(hold_v * share_left, f32::NEG_INFINITY, OPEN_LOOP_DUTY_MAX * supply_v))
    }

    pub fn save(&self, to: &mut Writer) {
        to.u32(self.open_loop_ms);
        to.optional_f32(self.open_loop_start_pct);
    }

    pub fn load(from: &mut Reader) -> Option<Self> {
        Some(Self { open_loop_ms: from.u32()?, open_loop_start_pct: from.optional_f32()? })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::safety::live_profile::LIVE_PROFILE;

    /// Напряжение в цикле `ms`, если режим начался на `start_pct`.
    fn voltage(ms: u32, start_pct: Option<f32>, motor_gain: f32, supply_v: f32) -> Option<f32> {
        let mut closing = OpenLoopClosing::new();
        // положение, которое пришло позже, x_s не изменяет
        let positions = core::iter::once(start_pct).chain(core::iter::repeat(Some(99.0)));
        let steps = positions.take(ms as usize + 1).map(|pct| closing.step(pct, Some(&LIVE_PROFILE), motor_gain, supply_v));
        steps.last().unwrap()
    }

    /// CTRL-10, CTRL-24: с 5 % заслонку держат 1,6 В, за 600 мс они уменьшаются до нуля. С 90 % нужно 2,3 В, но коэффициент
    /// заполнения не больше 0,12: при 14 В это 1,68 В. Поправка силы мотора 1,5 напряжения не увеличивает, а 0,8 уменьшает.
    #[test]
    fn voltage_falls_to_zero() {
        let near = |ms, start, gain, supply, expected: f32| {
            let volts = voltage(ms, Some(start), gain, supply).unwrap();
            assert!((volts - expected).abs() < 1e-3, "{ms} мс с {start} %: {volts}, надо {expected}");
        };
        let hold = LIVE_PROFILE.spring_at(5.0);
        near(0, 5.0, 1.0, 14.0, hold);
        near(300, 5.0, 1.0, 14.0, hold / 2.0);
        near(599, 5.0, 1.0, 14.0, hold / 600.0);
        near(0, 5.0, 1.5, 14.0, hold);
        near(0, 5.0, 0.8, 14.0, 0.8 * hold);
        near(0, 90.0, 1.0, 14.0, 1.68);
        near(0, 90.0, 1.0, 8.0, 0.96);
        near(500, 90.0, 1.0, 14.0, LIVE_PROFILE.spring_at(90.0) / 6.0);
    }

    /// Положения в начале режима не было, или нет паспорта: мост нужно отключить. Время всё равно идёт.
    #[test]
    fn nothing_to_hold_with() {
        assert_eq!(voltage(0, None, 1.0, 14.0), None);
        assert_eq!(voltage(10, None, 1.0, 14.0), None);
        let mut closing = OpenLoopClosing::new();
        for ms in 0..600 {
            assert!(!closing.time_is_up(), "{ms}");
            assert_eq!(closing.step(Some(50.0), None, 1.0, 14.0), None);
        }
        assert!(closing.time_is_up());
    }

    /// CTRL-22: паспорт испорчен, предел напряжения этого не прячет.
    #[test]
    fn voltage_error_is_not_hidden() {
        let spoiled = ThrottleProfile { spring_v: [f32::NAN; crate::safety::TRAVEL_POINTS], ..LIVE_PROFILE };
        assert!(OpenLoopClosing::new().step(Some(50.0), Some(&spoiled), 1.0, 14.0).unwrap().is_nan());
        assert!(OpenLoopClosing::new().step(Some(50.0), Some(&LIVE_PROFILE), f32::NAN, 14.0).unwrap().is_nan());
    }
}
