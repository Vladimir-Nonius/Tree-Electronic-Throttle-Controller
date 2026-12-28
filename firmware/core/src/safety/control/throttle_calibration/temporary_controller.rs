//! Временный регулятор: ведёт заслонку в шагах 1 и 2, пока паспорта нет (глава «Калибровка», «Чем двигают заслонку, пока
//! паспорта нет»). Рядом с именем стоит буква главы.
use crate::safety::control::calibration_checks::at_most;
use crate::safety::control::{CYCLE_S, History, limit, moved_towards};
use crate::safety::limits::*;
use crate::safety::{CalibrationReason, Rejection};

/// Числа главы: заслонка отстала на такую долю наибольшего отставания, и напряжение копится во столько раз быстрее.
const STUCK_LAG_SHARE: f32 = 0.7;
const STUCK_HURRY: f32 = 4.0;

/// Регулятор и его память.
#[derive(Clone, Copy, Debug)]
pub struct TemporaryController {
    /// K: сила мотора по напряжению трогания, В/%.
    gain: f32,
    /// r.
    setpoint_pct: f32,
    /// I.
    integral_v: f32,
    /// Последние положения: по ним берут скорость.
    positions: History<8>,
}

impl TemporaryController {
    /// Движение начинается там, где заслонка стоит. `breakaway_voltage_v`: U_0, `integral_v`: начальное I.
    pub const fn new(breakaway_voltage_v: f32, integral_v: f32, position_pct: f32) -> Self {
        Self {
            gain: breakaway_voltage_v / TEMPORARY_GAIN_PCT,
            setpoint_pct: position_pct,
            integral_v,
            positions: History::filled(position_pct),
        }
    }

    /// r.
    #[cfg(test)]
    pub fn setpoint_pct(&self) -> f32 {
        self.setpoint_pct
    }

    /// Задание дошло до конца движения.
    pub fn reached(&self, end_pct: f32) -> bool {
        self.setpoint_pct == end_pct
    }

    /// Задание не отстаёт от заслонки, которая его обогнала.
    pub fn keep_up_with(&mut self, position_pct: f32) {
        self.setpoint_pct = self.setpoint_pct.max(position_pct);
    }

    /// Один цикл: вести заслонку к `end_pct` со скоростью `speed_pct_s`. Ответ U, В. Нужно больше
    /// `calibration_voltage_max_v`: заслонка застряла (CAL-13).
    ///
    /// `hurry`: копить ли напряжение быстрее, когда заслонка застряла.
    pub fn step(&mut self, end_pct: f32, speed_pct_s: f32, hurry: bool, position_pct: f32) -> Result<f32, Rejection> {
        self.positions.push(position_pct);
        let setpoint_rate_pct_s = self.move_setpoint(end_pct, speed_pct_s, position_pct);
        let error_pct = self.setpoint_pct - position_pct;
        let stuck = error_pct.abs() > STUCK_LAG_SHARE * TEMPORARY_LAG_MAX_PCT;
        let hurry = if hurry && stuck { STUCK_HURRY } else { 1.0 };
        let integral_v = self.integral_v + TEMPORARY_INTEGRAL_RATE * self.gain * error_pct * hurry * CYCLE_S;
        self.integral_v = limit(integral_v, -CALIBRATION_VOLTAGE_MAX_V, CALIBRATION_VOLTAGE_MAX_V);
        let damping_v = TEMPORARY_DAMPING_S * self.gain * (setpoint_rate_pct_s - self.positions.slope_per_s());
        let motor_voltage_v = self.integral_v + self.gain * error_pct + damping_v;
        at_most(motor_voltage_v.abs(), CALIBRATION_VOLTAGE_MAX_V, CalibrationReason::ThrottleStuck)?;
        Ok(motor_voltage_v)
    }

    /// Задание движется, пока заслонка за ним успевает, иначе ждёт её. Ответ: v_r.
    fn move_setpoint(&mut self, end_pct: f32, speed_pct_s: f32, position_pct: f32) -> f32 {
        if (self.setpoint_pct - position_pct).abs() >= TEMPORARY_LAG_MAX_PCT {
            return 0.0;
        }
        let before_pct = self.setpoint_pct;
        self.setpoint_pct = moved_towards(before_pct, end_pct, speed_pct_s * CYCLE_S);
        (self.setpoint_pct - before_pct) / CYCLE_S
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// U_0 = 2,4 В, значит, K = 0,3 В/%. Заслонка стоит на 50 %, задание уходит вверх на 0,01 % за цикл. Посчитано по
    /// формулам главы: r = 50,01, I = 4 · 0,3 · 0,01 · 0,001, U = I + 0,3 · 0,01 + 0,012 · 0,3 · 10.
    #[test]
    fn first_cycle_by_hand() {
        let mut controller = TemporaryController::new(2.4, 0.0, 50.0);
        let motor_voltage_v = controller.step(97.0, 10.0, true, 50.0).unwrap();
        assert!((motor_voltage_v - (0.000_012 + 0.003 + 0.036)).abs() < 1e-5, "{motor_voltage_v}");
        assert!((controller.setpoint_pct - 50.01).abs() < 1e-4);
    }

    /// Заслонка застряла: задание за 0,1 с уходит на 1 % и ждёт. Дальше напряжение растёт на 0,3 · 4 · 4 В в секунду, а без
    /// спешки вчетверо медленнее. Больше 6 В не бывает, ни на открытие, ни на закрытие: `ThrottleStuck`, и названо напряжение,
    /// которое понадобилось.
    #[test]
    fn stuck_throttle() {
        for (end_pct, hurry, seconds) in
            [(97.0, true, 0.1 + 5.7 / 4.8), (97.0, false, 0.1 + 5.7 / 1.2), (1.0, true, 0.1 + 5.7 / 4.8)]
        {
            let mut controller = TemporaryController::new(2.4, 0.0, 50.0);
            let mut cycles = 0;
            let rejection = loop {
                match controller.step(end_pct, 10.0, hurry, 50.0) {
                    Ok(motor_voltage_v) => assert!(motor_voltage_v.abs() <= 6.0),
                    Err(rejection) => break rejection,
                }
                cycles += 1;
                assert!((controller.setpoint_pct - 50.0).abs() < 1.02, "{}", controller.setpoint_pct);
            };
            assert_eq!((rejection.reason, rejection.limit), (CalibrationReason::ThrottleStuck, 6.0));
            assert!((6.0..6.01).contains(&rejection.measured), "{rejection:?}");
            assert!((cycles as f32 / 1000.0 - seconds).abs() < 0.1, "{cycles} мс, надо {seconds} с");
        }
    }

    /// Накопленное напряжение I само не больше 6 В, хотя U из-за демпфирования ещё меньше.
    #[test]
    fn integral_is_limited() {
        let mut controller = TemporaryController::new(2.4, 5.9999, 50.9);
        (0..8).for_each(|cycle| controller.positions.push(49.0 + 0.125 * cycle as f32));
        let motor_voltage_v = controller.step(97.0, 10.0, true, 50.0).unwrap();
        assert!(controller.integral_v == 6.0 && motor_voltage_v < 6.0, "{} {motor_voltage_v}", controller.integral_v);
    }

    /// Задание доходит до конца точно и там стоит. Обратно ведут так же, напряжение другого знака.
    #[test]
    fn end_of_the_move() {
        for (end_pct, cycles) in [(50.5, 50_u32), (49.5, 50)] {
            let mut controller = TemporaryController::new(2.4, 0.0, 50.0);
            let first = (1..100_u32).find(|_| {
                let position_pct = controller.setpoint_pct;
                controller.step(end_pct, 10.0, true, position_pct).unwrap();
                controller.reached(end_pct)
            });
            assert!(first.unwrap().abs_diff(cycles) <= 1, "{end_pct}: {first:?}");
        }
    }

    /// Заслонка движется 20 %/с, задание 10 %/с: скорость, взятая по наклону, уменьшает напряжение на 0,012 · 0,3 · 10 В.
    #[test]
    fn damping() {
        let mut controller = TemporaryController::new(2.4, 0.0, 0.0);
        for cycle in 0..8 {
            controller.positions.push(0.02 * cycle as f32);
        }
        controller.setpoint_pct = 0.15;
        let motor_voltage_v = controller.step(97.0, 10.0, true, 0.16).unwrap();
        assert!((motor_voltage_v + 0.036).abs() < 1e-4, "{motor_voltage_v}");
    }
}
