//! Калибровка заслонки: контроллер сам измеряет физический паспорт (`docs/calibration.ru.md`).
//!
//! | шаг | файл | что измеряет |
//! |---|---|---|
//! | 1 | `stops` | упоры, основной датчик, положение покоя, время свободного закрытия |
//! | 2 | `slow_pass` | пружина и трение |
//! | 3 | `free_closing`, `fast_moves`, `motion_equation` | инерция, D + B, задержка мотора, поправки пружины и трения |
//! | 4 | `free_closing`, `cogging` | вязкое трение и магниты мотора |
//!
//! В шагах 1 и 2 заслонку ведёт временный регулятор, `temporary_controller`. Здесь порядок шагов и то, что проверяют в каждом
//! цикле. Прежнему паспорту калибровка не верит: положение и скорость она вычисляет сама (CAL-19).
pub mod cogging;
mod fast_moves;
pub mod free_closing;
pub mod motion_equation;
pub mod slow_pass;
mod stops;
mod temporary_controller;

use super::calibration_checks::{CalibrationStep, Timer, check_faults, check_range};
use super::{CommonValues, S_PER_MS, Velocity};
use crate::safety::faults::FaultCodes;
use crate::safety::limits::*;
use crate::safety::{COGGING_POINTS, CalibrationReason, Measured, Rejection, SensorEnds, TRAVEL_POINTS, ThrottleProfile};
use cogging::Cogging;
use fast_moves::FastMoves;
use free_closing::FreeClosing;
use slow_pass::SlowPass;
use stops::Stops;

/// Один цикл шага калибровки.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Progress<Found> {
    /// Шаг продолжается и требует напряжение. `None`: мост отключён.
    Running(Option<f32>),
    /// Шаг закончен, вот что он нашёл.
    Done(Found),
}

/// Что калибровка делает сейчас.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    Stops,
    SlowPass,
    /// Мост отключён: инерция для временного паспорта.
    TemporaryInertia,
    FastMoves,
    /// Мост отключён.
    Viscosity,
    /// Мост отключён.
    Cogging,
}

impl Step {
    /// Номер шага главы: его видит человек (GCAL-07).
    fn number(self) -> u8 {
        match self {
            Self::Stops => 1,
            Self::SlowPass => 2,
            Self::TemporaryInertia | Self::FastMoves => 3,
            Self::Viscosity | Self::Cogging => 4,
        }
    }
}

/// Паспорт, в котором ещё ничего не измерено. Сопротивление мотора стенд измерить не может.
const NOTHING_MEASURED: ThrottleProfile = ThrottleProfile {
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
    motor_resistance_ohm: MOTOR_RESISTANCE_DEFAULT_OHM,
};

/// Калибровка заслонки и её память.
#[derive(Debug)]
pub(super) struct ThrottleCalibration {
    timer: Timer,
    step: Step,
    /// Что уже измерено. В конце это новый паспорт.
    profile: ThrottleProfile,
    // Память шагов. Каждый шаг начинает со своей заново.
    stops: Stops,
    slow_pass: SlowPass,
    cogging: Cogging,
    free_closing: FreeClosing,
    velocity: Velocity,
    fast_moves: FastMoves,
}

impl ThrottleCalibration {
    /// Встраивать обязательно, причина та же, что у `Control::blank`.
    #[inline(always)]
    pub fn new() -> Self {
        Self {
            timer: Timer::new(),
            step: Step::Stops,
            profile: NOTHING_MEASURED,
            stops: Stops::new(),
            slow_pass: SlowPass::new(0.0, 0.0),
            cogging: Cogging::empty(),
            free_closing: FreeClosing::find_inertia(),
            velocity: Velocity::new(),
            fast_moves: FastMoves::new(NOTHING_MEASURED, 0.0),
        }
    }

    /// Принят запрос калибровки. Память шагов 2–4 очистят сами шаги.
    pub fn restart(&mut self) {
        (self.timer, self.step, self.stops) = (Timer::new(), Step::Stops, Stops::new());
        self.profile = NOTHING_MEASURED;
    }

    /// Один цикл. Скорость и границы напряжения в `common` быстрые движения заменяют своими: по временному паспорту.
    pub(super) fn step(
        &mut self,
        measured: &Measured,
        fault_codes: FaultCodes,
        common: &mut CommonValues,
    ) -> Result<CalibrationStep<ThrottleProfile>, Rejection> {
        let raw = [measured.throttle_raw_1, measured.throttle_raw_2];
        self.check_conditions(measured, fault_codes, raw)?;
        let step = self.step.number();
        let motor_voltage_request_v = match self.step {
            Step::Stops => self.find_stops(raw)?,
            Step::SlowPass => self.pass_slowly(raw)?,
            Step::TemporaryInertia => self.find_temporary_inertia(raw),
            Step::FastMoves => self.move_fast(raw, common)?,
            Step::Viscosity => self.find_viscosity(),
            Step::Cogging => match self.cogging.search() {
                None => None,
                Some(found) => {
                    (self.profile.cogging_period_pct, self.profile.cogging_v) = (found.period_pct, found.cogging_v);
                    return Ok(CalibrationStep::Accepted(self.profile));
                }
            },
        };
        Ok(CalibrationStep::Running { step, motor_voltage_request_v })
    }

    /// Что проверяют в каждом цикле. Причин несколько: называют первую по этому порядку (CAL-14, CAL-16, CAL-20).
    fn check_conditions(&mut self, measured: &Measured, fault_codes: FaultCodes, raw: [u16; 2]) -> Result<(), Rejection> {
        check_faults(fault_codes)?;
        if !measured.supply_valid || measured.supply_v < START_SUPPLY_MIN_V {
            // недостоверна и слишком большая сеть, она нарушает другой предел
            let limit = if measured.supply_v > SUPPLY_VALID_MAX_V { SUPPLY_VALID_MAX_V } else { START_SUPPLY_MIN_V };
            return Err(Rejection { reason: CalibrationReason::SupplyLow, measured: measured.supply_v, limit });
        }
        check_range(raw)?;
        self.timer.step()
    }

    /// x по основному датчику, % хода.
    fn position_pct(&self, raw: [u16; 2]) -> f32 {
        match self.profile.main_sensor {
            2 => self.profile.sensor_2.position_pct(f32::from(raw[1])),
            _ => self.profile.sensor_1.position_pct(f32::from(raw[0])),
        }
    }

    /// Шаг 1.
    fn find_stops(&mut self, raw: [u16; 2]) -> Result<Option<f32>, Rejection> {
        let found = match self.stops.step(raw)? {
            Progress::Running(motor_voltage_request_v) => return Ok(motor_voltage_request_v),
            Progress::Done(found) => found,
        };
        self.profile.sensor_1 = found.sensor_1;
        self.profile.sensor_2 = found.sensor_2;
        self.profile.main_sensor = found.main_sensor;
        self.profile.rest_pct = found.rest_pct;
        self.profile.spring_closing_time_ms = found.spring_closing_time_ms;
        self.slow_pass = SlowPass::new(found.breakaway_voltage_v, self.position_pct(raw));
        self.cogging.clear();
        self.step = Step::SlowPass;
        Ok(None)
    }

    /// Шаг 2.
    fn pass_slowly(&mut self, raw: [u16; 2]) -> Result<Option<f32>, Rejection> {
        let position_pct = self.position_pct(raw);
        let found = match self.slow_pass.step(position_pct, &mut self.cogging)? {
            Progress::Running(motor_voltage_request_v) => return Ok(motor_voltage_request_v),
            Progress::Done(found) => found,
        };
        (self.profile.spring_v, self.profile.friction_avg_v) = (found.spring_v, found.friction_avg_v);
        self.free_closing = FreeClosing::find_inertia();
        self.step = Step::TemporaryInertia;
        Ok(None)
    }

    /// Начало шага 3: временный паспорт. Он может ошибаться почти вдвое, в числа он не входит.
    fn find_temporary_inertia(&mut self, raw: [u16; 2]) -> Option<f32> {
        let inertia = self.free_closing.step(&self.profile)?;
        let temporary = ThrottleProfile {
            inertia,
            back_emf: inertia / (MOTOR_TIME_DEFAULT_MS * S_PER_MS),
            motor_delay_ms: MOTOR_DELAY_DEFAULT_MS,
            ..self.profile
        };
        self.fast_moves = FastMoves::new(temporary, self.position_pct(raw));
        self.velocity = Velocity::new();
        self.step = Step::FastMoves;
        None
    }

    /// Шаг 3.
    fn move_fast(&mut self, raw: [u16; 2], common: &mut CommonValues) -> Result<Option<f32>, Rejection> {
        let position_pct = self.position_pct(raw);
        let velocity_pct_s = self.velocity.step(position_pct);
        *common = common.with_own_motion(velocity_pct_s, self.fast_moves.temporary_profile());
        self.profile = match self.fast_moves.step(position_pct, common, &self.profile)? {
            Progress::Running(motor_voltage_request_v) => return Ok(motor_voltage_request_v),
            Progress::Done(profile) => profile,
        };
        self.free_closing = FreeClosing::find_viscosity(self.profile.back_emf);
        self.step = Step::Viscosity;
        Ok(None)
    }

    /// Начало шага 4: разделить D + B. Пока это не сделано, вся сумма лежит в D.
    fn find_viscosity(&mut self) -> Option<f32> {
        let viscosity = self.free_closing.step(&self.profile)?;
        let speed_coef = self.profile.back_emf;
        (self.profile.back_emf, self.profile.viscosity) = (speed_coef - viscosity, viscosity);
        self.cogging.start_search(self.profile.inertia, speed_coef);
        self.step = Step::Cogging;
        None
    }
}

#[cfg(test)]
mod tests {
    use super::super::GripCalibration;
    use super::super::tests::measured;
    use super::*;
    use crate::safety::StartKind;
    use crate::safety::live_profile::LIVE_PROFILE;

    /// Обе калибровки вместе занимают не больше 28 КБ: столько памяти для них есть на стенде.
    #[test]
    fn memory_is_small() {
        let bytes = size_of::<ThrottleCalibration>() + size_of::<GripCalibration>();
        assert!(bytes <= 28 * 1024, "{bytes}");
    }

    /// CAL-19. В быстрых движениях v, U_min и U_max свои: по показаниям основного датчика и по временному паспорту. Здесь показание
    /// меняется на 80 из хода 40 000, это 200 %/с. D = 0,02, поэтому вращение даёт 4 В, а 5 А на 1 Ом ещё ± 5 В.
    #[test]
    fn fast_moves_use_their_own_motion() {
        let ends = SensorEnds { closed_raw: 50_000, open_raw: 10_000 };
        let temporary =
            ThrottleProfile { sensor_2: ends, main_sensor: 2, back_emf: 0.02, motor_resistance_ohm: 1.0, ..LIVE_PROFILE };
        let mut calibration = ThrottleCalibration::new();
        (calibration.step, calibration.profile, calibration.fast_moves) =
            (Step::FastMoves, temporary, FastMoves::new(temporary, 0.0));
        let mut common = CommonValues {
            velocity_pct_s: -5000.0,
            setpoint_lag_max_pct: 0.0,
            spring_closing_speed_pct_s: None,
            supply_v: 13.0,
            motor_voltage_min_v: -13.0,
            motor_voltage_max_v: 13.0,
        };
        for cycle in 0..20 {
            let readings = Measured { throttle_raw_2: 50_000 - 80 * cycle, ..measured(0.0, StartKind::None) };
            calibration.step(&readings, FaultCodes::default(), &mut common).unwrap();
        }
        assert!((common.velocity_pct_s - 200.0).abs() < 0.1, "{common:?}");
        assert!((common.motor_voltage_min_v + 1.0).abs() < 0.01 && (common.motor_voltage_max_v - 9.0).abs() < 0.01, "{common:?}");
        assert!(common.spring_closing_speed_pct_s.is_some());
    }
}
