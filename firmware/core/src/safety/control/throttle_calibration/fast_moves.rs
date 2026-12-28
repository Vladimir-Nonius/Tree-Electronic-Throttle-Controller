//! Шаг 3 калибровки заслонки: быстрые движения (`docs/calibration.ru.md`, «Шаг 3. Быстрые движения» и «Проверка чисел»).
//!
//! Обычный регулятор с временным паспортом выполняет две серии по 12 движений. По первой серии находят числа, на второй их
//! проверяют: этих движений они не видели. Движение здесь, уравнения в `motion_equation`.
use super::Progress;
use super::motion_equation::{Equations, MotionNumbers, MotionWindow, VoltageCheck};
use crate::safety::control::calibration_checks::{at_least, at_most};
use crate::safety::control::position_controller::PositionController;
use crate::safety::control::{CYCLE_S, CommonValues, moved_towards};
use crate::safety::limits::*;
use crate::safety::{CalibrationReason, Rejection, ThrottleProfile};

/// Одно движение: куда, % хода, и с какой скоростью движется задание, %/с.
type Move = (f32, f32);

/// Перед серией задание приходит сюда. В серию это движение не входит. Число главы.
const APPROACH: Move = (10.0, 100.0);
/// Движения серии, таблица главы. Разные скорости отделяют трение от ЭДС мотора, разные концы пружину от трения.
const MOVES: [Move; 12] = [
    (75.0, 800.0),
    (30.0, 300.0),
    (90.0, 500.0),
    (15.0, 800.0),
    (60.0, 150.0),
    (25.0, 500.0),
    (88.0, 800.0),
    (45.0, 150.0),
    (80.0, 600.0),
    (20.0, 800.0),
    (70.0, 400.0),
    (10.0, 600.0),
];

/// Что делает шаг 3. Расчёт в один цикл с движением не помещается: на это время мост отключают и считают по частям.
#[derive(Clone, Copy, Debug)]
enum Stage {
    /// Серия идёт.
    Moves,
    /// Решить уравнения серии.
    Solve,
    /// Серия вторая: решить уравнения обеих и проверить числа. Здесь лежат числа второй серии.
    Compare(MotionNumbers),
    /// Поставить числа в паспорт.
    Apply(MotionNumbers),
    /// Подготовить регулятор ко второй серии.
    Prepare,
}

/// Шаг 3 и его память.
#[derive(Clone, Copy, Debug)]
pub struct FastMoves {
    stage: Stage,
    /// С ним работает регулятор. Числа первой серии его уточняют.
    temporary: ThrottleProfile,
    controller: PositionController,
    /// Регулятор ещё не вёл заслонку в этой серии.
    start_again: bool,
    setpoint: SeriesSetpoint,
    window: MotionWindow,
    /// Уравнения серии, которая идёт, и первой серии.
    equations: Equations,
    first_series: Equations,
    /// Проверка чисел первой серии на второй. `None`: идёт первая.
    check: Option<VoltageCheck>,
}

impl FastMoves {
    /// Начать первую серию с действительного положения заслонки.
    pub fn new(temporary: ThrottleProfile, position_pct: f32) -> Self {
        Self {
            stage: Stage::Moves,
            temporary,
            controller: PositionController::new(&temporary),
            start_again: true,
            setpoint: SeriesSetpoint::new(position_pct),
            window: MotionWindow::empty(),
            equations: Equations::empty(),
            first_series: Equations::empty(),
            check: None,
        }
    }

    /// Паспорт, с которым сейчас работает регулятор.
    pub fn temporary_profile(&self) -> &ThrottleProfile {
        &self.temporary
    }

    /// Один цикл. `common`: скорость, сеть и границы напряжения. H и F шага 2 лежат в `measured`: с ними составляют уравнения
    /// обеих серий, иначе сложить их было бы нельзя. Ответ в конце: паспорт с числами обеих серий.
    pub fn step(
        &mut self,
        position_pct: f32,
        common: &CommonValues,
        measured: &ThrottleProfile,
    ) -> Result<Progress<ThrottleProfile>, Rejection> {
        match self.stage {
            Stage::Moves => return Ok(Progress::Running(Some(self.move_on(position_pct, common, measured)))),
            Stage::Solve => {
                let numbers = solve(&self.equations)?;
                self.stage = if self.check.is_some() { Stage::Compare(numbers) } else { Stage::Apply(numbers) };
            }
            Stage::Compare(second) => {
                let both = solve(&self.first_series.joined(&self.equations))?;
                self.check.as_ref().map_or(Ok(()), |check| compare_series(check, &second, &both))?;
                self.stage = Stage::Apply(both);
            }
            Stage::Apply(numbers) => {
                self.temporary = numbers.applied_to(measured);
                if self.check.is_some() {
                    return Ok(Progress::Done(self.temporary));
                }
                (self.check, self.stage) = (Some(VoltageCheck::new(numbers)), Stage::Prepare);
            }
            Stage::Prepare => self.start_second_series(position_pct),
        }
        Ok(Progress::Running(None))
    }

    /// Цикл серии: регулятор ведёт заслонку к заданию, а окно составляет уравнение по напряжению, которое получит мост.
    fn move_on(&mut self, position_pct: f32, common: &CommonValues, measured: &ThrottleProfile) -> f32 {
        let in_series = self.setpoint.in_series();
        if self.setpoint.step() {
            self.stage = Stage::Solve;
        }
        let inputs = common.controller_inputs(self.setpoint.setpoint_pct, position_pct);
        let start_again = core::mem::take(&mut self.start_again);
        let request_v = self.controller.step(&self.temporary, &inputs, start_again);
        let motor_voltage_v = common.limit_voltage(request_v);
        let limited = motor_voltage_v != request_v;
        // подход окно тоже видит: к началу серии в нём должны быть настоящие положения
        let equation = self.window.add(position_pct, motor_voltage_v, common.supply_v, limited, measured);
        if let Some(equation) = equation.filter(|_| in_series) {
            self.equations.add(&equation);
            self.check.iter_mut().for_each(|check| check.add(&equation));
        }
        request_v
    }

    /// Вторая серия идёт уже с числами первой. Регулятор готовят заново, начинает он с действительного положения.
    fn start_second_series(&mut self, position_pct: f32) {
        (self.controller, self.start_again) = (PositionController::new(&self.temporary), true);
        (self.stage, self.setpoint) = (Stage::Moves, SeriesSetpoint::new(position_pct));
        self.window = MotionWindow::empty();
        self.first_series = core::mem::replace(&mut self.equations, Equations::empty());
    }
}

/// Числа по уравнениям. Уравнений мало: называют, сколько их есть. Их хватило, а решения нет: называют ноль.
fn solve(equations: &Equations) -> Result<MotionNumbers, Rejection> {
    let (reason, limit) = (CalibrationReason::NotEnoughData, FAST_ROWS_MIN as f32);
    at_least(equations.count() as f32, limit, reason)?;
    equations.solve().ok_or(Rejection { reason, measured: 0.0, limit })
}

/// Проверка чисел (CAL-05). Подтвердились ли числа первой серии на второй, совпали ли две серии и не слишком ли велика задержка
/// мотора. `second`: числа второй серии, `both`: числа обеих вместе.
fn compare_series(check: &VoltageCheck, second: &MotionNumbers, both: &MotionNumbers) -> Result<(), Rejection> {
    let first = check.numbers();
    let mismatch = |first: f32, second: f32| (first / second - 1.0).abs();
    at_most(check.error_v(), CALIBRATION_ERROR_MAX_V, CalibrationReason::VoltageErrorLarge)?;
    at_most(mismatch(first.lag(), second.lag()), LAG_MISMATCH_MAX, CalibrationReason::SeriesDiffer)?;
    at_most(mismatch(first.speed_coef, second.speed_coef), SPEED_COEF_MISMATCH_MAX, CalibrationReason::SeriesDiffer)?;
    at_most(both.motor_delay_ms, MOTOR_DELAY_MAX_MS, CalibrationReason::MotorDelayLong)
}

/// Задание одной серии: подход к её началу, затем движения. После каждого задание стоит.
#[derive(Clone, Copy, Debug)]
struct SeriesSetpoint {
    setpoint_pct: f32,
    /// Которое движение идёт. Ноль: подход.
    move_number: usize,
    /// Сколько циклов задание уже стоит.
    stands_ms: u32,
}

impl SeriesSetpoint {
    fn new(position_pct: f32) -> Self {
        Self { setpoint_pct: position_pct, move_number: 0, stands_ms: 0 }
    }

    /// Уравнения составляют только по движениям серии, подход в неё не входит.
    fn in_series(&self) -> bool {
        self.move_number > 0
    }

    /// Один цикл. Ответ «да»: серия закончилась.
    fn step(&mut self) -> bool {
        let series_move = self.move_number.checked_sub(1).and_then(|index| MOVES.get(index));
        let (end_pct, speed_pct_s) = *series_move.unwrap_or(&APPROACH);
        if self.setpoint_pct != end_pct {
            self.setpoint_pct = moved_towards(self.setpoint_pct, end_pct, speed_pct_s * CYCLE_S);
            return false;
        }
        self.stands_ms = self.stands_ms.saturating_add(1);
        if self.stands_ms >= if self.in_series() { FAST_MOVE_PAUSE_MS } else { FAST_FIRST_PAUSE_MS } {
            (self.move_number, self.stands_ms) = (self.move_number.saturating_add(1), 0);
        }
        self.move_number > MOVES.len()
    }
}

#[cfg(test)]
mod tests {
    use super::super::motion_equation::Equation;
    use super::*;
    use crate::safety::TRAVEL_POINTS;
    use crate::safety::live_profile::LIVE_PROFILE;

    /// Концы и скорости движений переписаны из главы. Подход 100 + 400 мс, движения 1541 мс, двенадцать остановок по 110 мс:
    /// всего 3361 цикл. Из-за округления движение может закончиться на цикл позже.
    #[test]
    fn series_follows_the_chapter() {
        let table = [75, 30, 90, 15, 60, 25, 88, 45, 80, 20, 70, 10].into_iter();
        let speeds = [800, 300, 500, 800, 150, 500, 800, 150, 600, 800, 400, 600].into_iter();
        let mut expected = vec![(10, 100)];
        expected.extend(table.zip(speeds));
        let (mut setpoint, mut moves, mut cycles, mut approach) = (SeriesSetpoint::new(0.0), vec![(0, 0)], 0, 0);
        let mut fastest_pct_s = 0.0_f32;
        loop {
            let (before_pct, number) = (setpoint.setpoint_pct, setpoint.move_number);
            approach += u32::from(!setpoint.in_series());
            let done = setpoint.step();
            fastest_pct_s = fastest_pct_s.max((setpoint.setpoint_pct - before_pct).abs() * 1000.0);
            if setpoint.move_number != number {
                moves.push((setpoint.setpoint_pct.round() as i32, fastest_pct_s.round() as i32));
                fastest_pct_s = 0.0;
            }
            cycles += 1;
            if done {
                break;
            }
        }
        assert_eq!(moves[1..], expected);
        assert!((500..=501).contains(&approach), "{approach}");
        assert!((3361..=3374).contains(&cycles), "{cycles}");
    }

    const NUMBERS: MotionNumbers = MotionNumbers {
        inertia: 6.0e-5,
        speed_coef: 4.8e-3,
        friction_scale: 0.85,
        motor_delay_ms: 2.5,
        spring_correction_v: [0.0; 4],
    };

    /// Уравнение заслонки, которая открывается ровно, 200 % в секунду. Пружина 1 В, трение 0,8 В, напряжение больше нужного на
    /// `error_v`.
    fn row_with_error(error_v: f32) -> Equation {
        let measured = ThrottleProfile { spring_v: [1.0; TRAVEL_POINTS], friction_avg_v: 0.8, ..LIVE_PROFILE };
        let motor_voltage_v = 200.0 * 4.8e-3 + 0.85 * 0.8 + 1.0 + error_v;
        let mut window = MotionWindow::empty();
        let rows = (0..100).filter_map(|cycle| window.add(5.0 + 0.2 * cycle as f32, motor_voltage_v, 12.0, false, &measured));
        rows.last().unwrap()
    }

    fn check_with_error(error_v: f32) -> VoltageCheck {
        let mut check = VoltageCheck::new(NUMBERS);
        check.add(&row_with_error(error_v));
        check
    }

    /// CAL-05. Каждое условие таблицы и порядок причин.
    #[test]
    fn series_must_agree() {
        let good = check_with_error(0.29);
        let verdict = |check: &VoltageCheck, second: MotionNumbers, both: MotionNumbers| compare_series(check, &second, &both);
        assert_eq!(verdict(&good, NUMBERS, NUMBERS), Ok(()));
        let refused = |result: Result<(), Rejection>, reason, measured: f32, limit: f32| {
            let rejection = result.unwrap_err();
            assert_eq!((rejection.reason, rejection.limit), (reason, limit));
            assert!((rejection.measured - measured).abs() < 1e-3, "{rejection:?}");
        };
        let long_delay = MotionNumbers { motor_delay_ms: 6.1, ..NUMBERS };
        // запаздывание первой серии 7,2·10⁻⁵; у второй 6,0·10⁻⁵ + 4,8·10⁻³ · 0,0008 = 6,384·10⁻⁵: больше в 1,1278 раза
        let short_lag = MotionNumbers { motor_delay_ms: 0.8, ..NUMBERS };
        // 4,8 / 4,4 = 1,0909, а запаздывание почти то же: 7,2 / 7,1
        let small_speed = MotionNumbers { speed_coef: 4.4e-3, ..NUMBERS };
        refused(verdict(&check_with_error(0.31), short_lag, long_delay), CalibrationReason::VoltageErrorLarge, 0.31, 0.30);
        refused(verdict(&good, short_lag, long_delay), CalibrationReason::SeriesDiffer, 0.1278, 0.12);
        refused(verdict(&good, small_speed, long_delay), CalibrationReason::SeriesDiffer, 0.0909, 0.08);
        refused(verdict(&good, NUMBERS, long_delay), CalibrationReason::MotorDelayLong, 6.1, MOTOR_DELAY_MAX_MS);
        // вторая серия дала больше первой: расхождение берут по модулю
        let large_speed = MotionNumbers { speed_coef: 5.3e-3, ..NUMBERS };
        refused(verdict(&good, large_speed, NUMBERS), CalibrationReason::SeriesDiffer, 0.0943, 0.08);
    }

    /// Простая заслонка с числами живого паспорта. Мотор отвечает через 3 мс, магнитов нет.
    struct Throttle {
        position_pct: f32,
        velocity_pct_s: f32,
        /// Новое первым.
        voltages: [f32; 4],
    }

    impl Throttle {
        fn move_on(&mut self, motor_voltage_v: f32) {
            self.voltages.rotate_right(1);
            self.voltages[0] = motor_voltage_v;
            for _ in 0..10 {
                let motion_v = (LIVE_PROFILE.back_emf + LIVE_PROFILE.viscosity) * self.velocity_pct_s;
                let push_v = self.voltages[3] - motion_v - LIVE_PROFILE.spring_at(self.position_pct);
                let friction_v = push_v.clamp(-LIVE_PROFILE.friction_avg_v, LIVE_PROFILE.friction_avg_v);
                let moves = self.velocity_pct_s.abs() > 1.0;
                let friction_v = if moves { LIVE_PROFILE.friction_avg_v * self.velocity_pct_s.signum() } else { friction_v };
                self.velocity_pct_s += (push_v - friction_v) / LIVE_PROFILE.inertia * 0.0001;
                self.position_pct = (self.position_pct + self.velocity_pct_s * 0.0001).max(0.0);
            }
        }
    }

    /// Шаг 3 целиком. Временный паспорт вдвое ошибается в инерции и в D. Подход к первой серии уравнений не даёт. Вторая серия
    /// идёт с числами первой, регулятор для неё готов заново. Ответ получен по уравнениям обеих. Мост отключён, только пока
    /// шаг 3 считает.
    #[test]
    fn two_series_to_the_end() {
        let (inertia, speed_coef) = (LIVE_PROFILE.inertia, LIVE_PROFILE.back_emf + LIVE_PROFILE.viscosity);
        let temporary = ThrottleProfile { inertia: 2.0 * inertia, back_emf: 2.0 * speed_coef, viscosity: 0.0, ..LIVE_PROFILE };
        let limits = CommonValues {
            velocity_pct_s: 0.0,
            setpoint_lag_max_pct: 0.0,
            spring_closing_speed_pct_s: None,
            supply_v: 13.0,
            motor_voltage_min_v: -13.0,
            motor_voltage_max_v: 13.0,
        };
        let mut throttle = Throttle { position_pct: 0.0, velocity_pct_s: 0.0, voltages: [0.0; 4] };
        let mut moves = FastMoves::new(temporary, 0.0);
        let (mut second_series_profile, mut answer, mut calculation_cycles, mut controller_prepared) = (None, None, 0, true);
        for _ in 0..10_000 {
            let common = limits.with_own_motion(throttle.velocity_pct_s, moves.temporary_profile());
            match moves.stage {
                Stage::Moves if moves.setpoint.in_series() => {}
                Stage::Moves => assert_eq!(moves.equations.count(), 0),
                Stage::Solve if moves.check.is_none() => {
                    second_series_profile = Some(solve(&moves.equations).unwrap().applied_to(&LIVE_PROFILE));
                }
                Stage::Prepare => controller_prepared = false,
                Stage::Compare(_) => {
                    assert!(moves.first_series.count() > 500 && moves.equations.count() > 500);
                    answer = Some(solve(&moves.first_series.joined(&moves.equations)).unwrap().applied_to(&LIVE_PROFILE));
                }
                _ => {}
            }
            let moving = matches!(moves.stage, Stage::Moves);
            assert!(!moving || *moves.temporary_profile() == second_series_profile.unwrap_or(temporary));
            if moving && !core::mem::replace(&mut controller_prepared, true) {
                let fresh = PositionController::new(&second_series_profile.unwrap());
                assert_eq!(format!("{:?}", moves.controller), format!("{fresh:?}"));
            }
            match moves.step(throttle.position_pct, &common, &LIVE_PROFILE).unwrap() {
                Progress::Running(motor_voltage_v) => {
                    assert_eq!(motor_voltage_v.is_some(), moving);
                    calculation_cycles += u32::from(!moving);
                    throttle.move_on(motor_voltage_v.unwrap_or(0.0));
                }
                Progress::Done(found) => {
                    assert_eq!((Some(found), calculation_cycles), (answer, 5));
                    assert!((found.inertia / inertia - 1.0).abs() < 0.03, "{}", found.inertia);
                    assert!((found.back_emf / speed_coef - 1.0).abs() < 0.01, "{}", found.back_emf);
                    return;
                }
            }
        }
        panic!("серии не закончились");
    }

    /// Уравнений 499: названо их число. Их хватает, но все одинаковы, решения у них нет: названо число 0.
    #[test]
    fn series_needs_enough_equations() {
        let row = row_with_error(0.0);
        for (count, measured) in [(0, 0.0), (499, 499.0), (500, 0.0), (1000, 0.0)] {
            let mut equations = Equations::empty();
            (0..count).for_each(|_| equations.add(&row));
            let reason = CalibrationReason::NotEnoughData;
            assert_eq!(solve(&equations), Err(Rejection { reason, measured, limit: 500.0 }), "{count}");
        }
    }
}
