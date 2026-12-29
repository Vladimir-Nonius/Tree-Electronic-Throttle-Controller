//! Управление: сколько вольт подать на мотор заслонки (`docs/control.ru.md`).
//!
//! Каждый цикл одинаков: событие изменяет память, затем общие величины, режим, напряжение этого режима и ограничение напряжения.
//! Мостом управление не распоряжается, оно только просит защиту отключить его.
//!
//! | файл | часть |
//! |---|---|
//! | `mode_selection` | выбор режима |
//! | `position_controller` | регулятор: ведёт заслонку за заданием |
//! | `start_check` | стартовая проверка |
//! | `open_loop_closing` | закрытие без обратной связи |
//! | `throttle_calibration` | калибровка заслонки, на каждый шаг свой файл |
//! | `grip_calibration` | калибровка ручки газа |
//! | `calibration_checks`, `sensor_resolution` | общее для двух калибровок: проверки каждого цикла, выбор основного датчика |
//! | `profile_tables` | пружина и магниты в любом положении |
mod calibration_checks;
mod grip_calibration;
mod mode_selection;
mod open_loop_closing;
pub mod position_controller;
mod profile_tables;
mod sensor_resolution;
mod start_check;
pub mod throttle_calibration;

use super::faults::FaultCodes;
use super::limits::*;
use super::retained::{Reader, Writer};
use super::{
    CalibrationStatus, ControlOutput, GripProfile, Measured, Mode, Previous, ProfileStatus, Rejection, Setpoint, StartKind,
    ThrottleProfile, flow_mark,
};
use calibration_checks::CalibrationStep;
use grip_calibration::GripCalibration;
use mode_selection::{ModeSelection, Situation};
use open_loop_closing::OpenLoopClosing;
use position_controller::{PositionController, PositionControllerInputs};
use start_check::StartCheck;
use throttle_calibration::ThrottleCalibration;

/// Секунд в миллисекунде. Время в формулах секунды, а в паспорте и настройках миллисекунды.
const S_PER_MS: f32 = 0.001;
/// dt: период цикла, с.
const CYCLE_S: f32 = CYCLE_PERIOD_MS as f32 * S_PER_MS;

/// Сколько положений помним для скорости и заданий для r_max: текущее и прошлые за всё окно.
const POSITIONS_KEPT: usize = VELOCITY_WINDOW_MS as usize + 1;
const SETPOINTS_KEPT: usize = LAG_WINDOW_MS as usize + 1;

/// Управление и его память.
#[derive(Debug)]
pub struct Control {
    mode_selection: ModeSelection,
    start_check: StartCheck,
    open_loop: OpenLoopClosing,
    /// `None`: при старте не было паспорта заслонки или ручки. Мотор тогда вести нечем.
    controller: Option<PositionController>,
    /// Регулятор вёл заслонку в прошлом цикле.
    controller_led: bool,
    velocity: Velocity,
    /// Последние задания. После события старта прошлых нет.
    setpoints: Option<History<SETPOINTS_KEPT>>,
    throttle_calibration: ThrottleCalibration,
    grip_calibration: GripCalibration,
}

/// Что управление помнит после сброса процессора (STRT-05).
#[derive(Clone, Copy, Debug)]
pub struct RetainedControl {
    mode_selection: ModeSelection,
    open_loop: OpenLoopClosing,
}

impl Control {
    /// События старта ещё не было, сохранённого состояния нет. Встраивать обязательно: иначе память калибровок при создании
    /// лежит в стеке дважды, а это ещё 20 КБ.
    #[inline(always)]
    pub fn blank() -> Self {
        Self {
            mode_selection: ModeSelection::new(),
            start_check: StartCheck::new(),
            open_loop: OpenLoopClosing::new(),
            controller: None,
            controller_led: false,
            velocity: Velocity::new(),
            setpoints: None,
            throttle_calibration: ThrottleCalibration::new(),
            grip_calibration: GripCalibration::new(),
        }
    }

    /// Один цикл управления.
    pub fn step(&mut self, cycle: u32, measured: &Measured, setpoint: &Setpoint, previous: &Previous) -> ControlOutput {
        self.handle_events(measured);
        // принятый запрос калибровки снимает закреплённый уровень, но защита сделает это позже в этом же цикле
        let previous = &match measured.accepted_calibration() {
            Some(_) => Previous { reaction_level: 0, fault_codes: FaultCodes::default(), ..*previous },
            None => *previous,
        };
        let mut common = self.common_values(measured, setpoint.setpoint_pct);
        let situation = Situation {
            setpoint_pct: setpoint.setpoint_pct,
            setpoint_lag_max_pct: common.setpoint_lag_max_pct,
            start_check_finished: self.start_check.finished(),
            open_loop_time_is_up: self.open_loop.time_is_up(),
        };
        let mode = self.mode_selection.choose(measured, previous, &situation);
        let demand = match mode {
            Mode::ThrottleCalibration => self.calibrate_throttle(measured, previous.fault_codes, &mut common),
            Mode::GripCalibration => self.calibrate_grip(measured, previous.fault_codes),
            _ => Demand {
                motor_voltage_request_v: self.run(mode, measured, setpoint.setpoint_pct, &common, previous.bridge_off_ms),
                calibration_status: self
                    .mode_selection
                    .interruption()
                    .map_or(CalibrationStatus::None, CalibrationStatus::Rejected),
                ..Demand::default()
            },
        };
        let motor_voltage_v = demand.motor_voltage_request_v.map_or(0.0, |request_v| common.limit_voltage(request_v));
        ControlOutput {
            mode,
            motor_voltage_request_v: demand.motor_voltage_request_v.unwrap_or(0.0),
            motor_voltage_v,
            bridge_off_request: demand.motor_voltage_request_v.is_none(), // CTRL-12
            start_check_result: self.start_check.result,
            gain_at_limit: self.controller.as_ref().is_some_and(PositionController::gain_at_limit),
            calibration_status: demand.calibration_status,
            new_throttle_profile: demand.new_throttle_profile,
            new_grip_profile: demand.new_grip_profile,
            flow_mark_3: flow_mark(cycle, 3),
        }
    }

    /// События изменяют память раньше всего остального. Старт и запрос калибровки в одном цикле: сначала старт.
    fn handle_events(&mut self, measured: &Measured) {
        if measured.start_kind != StartKind::None {
            self.start(measured);
        }
        if let Some(calibration) = measured.accepted_calibration() {
            self.start_calibration(calibration);
        }
    }

    /// Принят запрос калибровки. Прежнему паспорту она не верит, поэтому прежний регулятор больше не нужен. Без него
    /// закрытие без обратной связи считает x_s неизвестным и просит отключить мост. Ехать можно будет после нового старта.
    fn start_calibration(&mut self, calibration: Mode) {
        self.mode_selection.start_calibration(calibration);
        (self.open_loop, self.controller) = (OpenLoopClosing::new(), None);
        self.throttle_calibration.restart();
        self.grip_calibration = GripCalibration::new();
    }

    /// Событие старта: всё заново. Сброс процессора проверку не повторяет, а закрытие без обратной связи продолжает
    /// (STRT-20, CTRL-11). Регулятор готовят по паспорту, поэтому k_m и g тоже начальные.
    fn start(&mut self, measured: &Measured) {
        let profiles = [measured.throttle_profile_status, measured.grip_profile_status];
        let profiles_exist = !profiles.contains(&ProfileStatus::Missing);
        self.mode_selection.start(measured.start_kind, profiles_exist);
        self.controller = profiles_exist.then(|| PositionController::new(measured.throttle_profile));
        (self.controller_led, self.velocity, self.setpoints) = (false, Velocity::new(), None);
        if measured.start_kind == StartKind::Reset && profiles_exist {
            self.start_check = StartCheck::already_finished();
        } else {
            (self.start_check, self.open_loop) = (StartCheck::new(), OpenLoopClosing::new());
        }
    }

    /// Общие величины: их вычисляют в каждом цикле и в любом режиме.
    fn common_values(&mut self, measured: &Measured, setpoint_pct: f32) -> CommonValues {
        // пока положения нет, скорость равна нулю
        let velocity_pct_s = measured.position.pct.map_or(0.0, |position_pct| self.velocity.step(position_pct));
        let setpoints = self.setpoints.get_or_insert_with(|| History::filled(setpoint_pct));
        setpoints.push(setpoint_pct);
        let supply_v = if measured.supply_valid { measured.supply_v } else { SUPPLY_DEFAULT_V };
        // без паспорта D и R неизвестны, но и напряжения никто не требует
        let known_profile = self.controller.is_some().then_some(measured.throttle_profile);
        let (motor_voltage_min_v, motor_voltage_max_v) =
            known_profile.map_or((-supply_v, supply_v), |profile| voltage_limits(profile, velocity_pct_s, supply_v));
        CommonValues {
            velocity_pct_s,
            setpoint_lag_max_pct: setpoints.highest(),
            spring_closing_speed_pct_s: known_profile.map(spring_closing_speed_pct_s),
            supply_v,
            motor_voltage_min_v,
            motor_voltage_max_v,
        }
    }

    /// Один цикл калибровки заслонки (CAL-01).
    fn calibrate_throttle(&mut self, measured: &Measured, fault_codes: FaultCodes, common: &mut CommonValues) -> Demand {
        let result = self.throttle_calibration.step(measured, fault_codes, common);
        let (demand, new_throttle_profile) = self.report(result);
        Demand { new_throttle_profile, ..demand }
    }

    /// Один цикл калибровки ручки газа. Напряжения она не требует никогда (GCAL-01).
    fn calibrate_grip(&mut self, measured: &Measured, fault_codes: FaultCodes) -> Demand {
        let result = self.grip_calibration.step(measured, fault_codes);
        let (demand, new_grip_profile) = self.report(result);
        Demand { new_grip_profile, ..demand }
    }

    /// Что управление сообщает о калибровке. Она закончилась, успешно или нет: чтобы ехать, нужен новый старт (CAL-06, CAL-15).
    fn report<Profile>(&mut self, result: Result<CalibrationStep<Profile>, Rejection>) -> (Demand, Option<Profile>) {
        let (motor_voltage_request_v, calibration_status, new_profile) = match result {
            Ok(CalibrationStep::Running { step, motor_voltage_request_v }) => {
                (motor_voltage_request_v, CalibrationStatus::Running { step }, None)
            }
            Ok(CalibrationStep::Accepted(new_profile)) => (None, CalibrationStatus::Accepted, Some(new_profile)),
            Err(rejection) => (None, CalibrationStatus::Rejected(rejection), None),
        };
        if !matches!(calibration_status, CalibrationStatus::Running { .. }) {
            self.mode_selection.finish_calibration();
        }
        (Demand { motor_voltage_request_v, calibration_status, ..Demand::default() }, new_profile)
    }

    /// Выполнить режим. Ответ: сколько вольт он требует. `None`: просит отключить мост (CTRL-17).
    fn run(
        &mut self,
        mode: Mode,
        measured: &Measured,
        setpoint_pct: f32,
        common: &CommonValues,
        bridge_off_ms: u32,
    ) -> Option<f32> {
        // регулятор начинает заново, если в прошлом цикле не вёл заслонку (CTRL-20)
        let start_again = !core::mem::take(&mut self.controller_led) || bridge_off_ms > 0;
        let lead_to_pct = match mode {
            Mode::Off | Mode::ThrottleCalibration | Mode::GripCalibration => return None,
            Mode::ForcedClosing => return Some(common.forced_closing_v()),
            Mode::OpenLoopClosing => {
                let profile = self.controller.is_some().then_some(measured.throttle_profile);
                let motor_gain = self.controller.as_ref().map_or(1.0, PositionController::motor_gain);
                return self.open_loop.step(measured.position.pct, profile, motor_gain, common.supply_v);
            }
            Mode::StartCheck => self.start_check.step(measured, bridge_off_ms)?,
            Mode::Normal => setpoint_pct,
        };
        self.lead(lead_to_pct, measured, common, start_again)
    }

    /// Регулятор ведёт заслонку к `lead_to_pct`. Положения заслонки ещё не было ни разу: вести некуда, `None`.
    fn lead(&mut self, lead_to_pct: f32, measured: &Measured, common: &CommonValues, start_again: bool) -> Option<f32> {
        let (controller, position_pct) = (self.controller.as_mut()?, measured.position.pct?);
        self.controller_led = true;
        Some(controller.step(measured.throttle_profile, &common.controller_inputs(lead_to_pct, position_pct), start_again))
    }

    /// Сохранить то, что сброс процессора не должен стереть (STRT-05, CTRL-11, CTRL-21).
    pub fn save(&self, to: &mut Writer) {
        self.mode_selection.save(to);
        self.open_loop.save(to);
    }

    /// Прочитать сохранённое.
    pub fn load(from: &mut Reader) -> Option<RetainedControl> {
        Some(RetainedControl { mode_selection: ModeSelection::load(from)?, open_loop: OpenLoopClosing::load(from)? })
    }

    /// Восстановить после сброса. Режим назначит событие старта.
    pub fn remember(&mut self, retained: RetainedControl) {
        (self.mode_selection, self.open_loop) = (retained.mode_selection, retained.open_loop);
    }
}

/// Что режим требует в этом цикле и что сообщает о калибровке.
#[derive(Clone, Copy, Debug, Default)]
struct Demand {
    /// `None`: режим просит отключить мост.
    motor_voltage_request_v: Option<f32>,
    calibration_status: CalibrationStatus,
    new_throttle_profile: Option<ThrottleProfile>,
    new_grip_profile: Option<GripProfile>,
}

/// Общие величины одного цикла.
#[derive(Clone, Copy, Debug)]
pub struct CommonValues {
    /// v.
    velocity_pct_s: f32,
    /// r_max.
    setpoint_lag_max_pct: f32,
    /// v_s: с такой скоростью заслонку закрывает одна пружина. `None`: паспорта ещё нет.
    spring_closing_speed_pct_s: Option<f32>,
    /// U_c: измеренное напряжение сети, а если оно недостоверно, `supply_default_v`.
    supply_v: f32,
    /// U_min и U_max.
    motor_voltage_min_v: f32,
    motor_voltage_max_v: f32,
}

impl CommonValues {
    /// То же для быстрых движений калибровки: v вычислена по её собственному положению, а паспорт временный.
    fn with_own_motion(&self, velocity_pct_s: f32, temporary: &ThrottleProfile) -> Self {
        let (motor_voltage_min_v, motor_voltage_max_v) = voltage_limits(temporary, velocity_pct_s, self.supply_v);
        let spring_closing_speed_pct_s = Some(spring_closing_speed_pct_s(temporary));
        Self { velocity_pct_s, spring_closing_speed_pct_s, motor_voltage_min_v, motor_voltage_max_v, ..*self }
    }

    /// Вход регулятора, который ведёт заслонку к `setpoint_pct`.
    fn controller_inputs(&self, setpoint_pct: f32, position_pct: f32) -> PositionControllerInputs {
        PositionControllerInputs {
            setpoint_pct,
            position_pct,
            velocity_pct_s: self.velocity_pct_s,
            spring_closing_speed_pct_s: self.spring_closing_speed_pct_s,
            supply_v: self.supply_v,
            motor_voltage_min_v: self.motor_voltage_min_v,
            motor_voltage_max_v: self.motor_voltage_max_v,
        }
    }

    /// Принудительное закрытие: наибольший разрешённый ток (CTRL-09). Быстрее, чем закрывает пружина, мотор заслонку не
    /// разгоняет: иначе она бьёт шестерни об упор (CTRL-28).
    fn forced_closing_v(&self) -> f32 {
        let outruns_the_spring = self.spring_closing_speed_pct_s.is_some_and(|spring| self.velocity_pct_s < -spring);
        if outruns_the_spring { 0.0 } else { self.motor_voltage_min_v }
    }

    /// Ограничить напряжение: мост получает только его. Не число границей не заменяют, иначе вместо ошибки мост получил бы
    /// полное напряжение, а защита её не увидела бы (CTRL-04, CTRL-22).
    fn limit_voltage(&self, motor_voltage_request_v: f32) -> f32 {
        if motor_voltage_request_v.is_finite() {
            limit(motor_voltage_request_v, self.motor_voltage_min_v, self.motor_voltage_max_v)
        } else {
            f32::NAN
        }
    }
}

/// v_s: с такой скоростью заслонку закрывает одна пружина, весь ход за измеренное время.
fn spring_closing_speed_pct_s(profile: &ThrottleProfile) -> f32 {
    100.0 / (profile.spring_closing_time_ms * S_PER_MS)
}

/// Границы напряжения мотора: внутри них ток не больше `current_limit_a`, а напряжение не больше сети (CTRL-04).
/// Вращение мотора само создаёт напряжение, поэтому границы зависят от скорости. За ноль они не переходят: если датчик ошибся
/// и скорость ложная, ограничение не должно само двигать заслонку (CTRL-25).
fn voltage_limits(profile: &ThrottleProfile, velocity_pct_s: f32, supply_v: f32) -> (f32, f32) {
    let rotation_v = profile.back_emf * velocity_pct_s;
    let current_v = CURRENT_LIMIT_A * profile.motor_resistance_ohm;
    let min = (rotation_v - current_v).max(-supply_v).min(0.0);
    let max = (rotation_v + current_v).min(supply_v).max(0.0);
    (min, max)
}

/// v: скорость заслонки по положениям последних `velocity_window_ms`. Прошлых положений нет: они равны первому.
#[derive(Clone, Copy, Debug)]
struct Velocity(Option<History<POSITIONS_KEPT>>);

impl Velocity {
    const fn new() -> Self {
        Self(None)
    }

    /// Один цикл: запомнить положение. Ответ: скорость, %/с.
    fn step(&mut self, position_pct: f32) -> f32 {
        let positions = self.0.get_or_insert_with(|| History::filled(position_pct));
        positions.push(position_pct);
        (position_pct - positions.ago(VELOCITY_WINDOW_MS as usize)) / (VELOCITY_WINDOW_MS as f32 * S_PER_MS)
    }
}

/// Последние значения одной величины, новое первым.
#[derive(Clone, Copy, Debug)]
struct History<const SIZE: usize>([f32; SIZE]);

impl<const SIZE: usize> History<SIZE> {
    /// Прошлого нет: считаем, что величина всегда была такой.
    const fn filled(value: f32) -> Self {
        Self([value; SIZE])
    }

    /// Запомнить значение этого цикла, самое старое забыть.
    fn push(&mut self, value: f32) {
        self.0.rotate_right(1);
        if let Some(newest) = self.0.first_mut() {
            *newest = value;
        }
    }

    /// Значение столько циклов назад. Старее не помним: ответ не число.
    fn ago(&self, cycles: usize) -> f32 {
        self.0.get(cycles).copied().unwrap_or(f32::NAN)
    }

    fn highest(&self) -> f32 {
        self.0.iter().copied().fold(f32::NEG_INFINITY, f32::max)
    }

    fn mean(&self) -> f32 {
        self.0.iter().sum::<f32>() / SIZE as f32
    }

    /// Наклон прямой, проведённой по значениям методом наименьших квадратов: на сколько величина растёт за секунду.
    fn slope_per_s(&self) -> f32 {
        let newest = self.ago(0);
        let middle = self.0.len().saturating_sub(1) as f32 / 2.0;
        let (mut products, mut squares) = (0.0, 0.0);
        for (ago, value) in self.0.iter().enumerate() {
            let time = middle - ago as f32;
            products += time * (value - newest);
            squares += time * time;
        }
        products / squares / CYCLE_S
    }
}

/// Задание, которое за цикл приближается к концу движения не больше чем на `farthest_step`. До самого конца оно доходит точно.
fn moved_towards(value: f32, end: f32, farthest_step: f32) -> f32 {
    let left = end - value;
    if left.abs() <= farthest_step { end } else { value + farthest_step.copysign(left) }
}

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
    use crate::safety::live_profile::LIVE_PROFILE;
    use crate::safety::{AxisReading, BridgeStatus, GripZeroStatus, HumanCommand};

    /// Исправный мотоцикл, двигатель неподвижен, сеть 14 В. Оба датчика показывают одно положение.
    pub fn measured(position_pct: f32, start_kind: StartKind) -> Measured<'static> {
        let position = AxisReading {
            main_pct: Some(position_pct),
            backup_pct: Some(position_pct),
            pct: Some(position_pct),
            valid: true,
            measured_now: true,
        };
        Measured {
            position,
            grip: position,
            sensors_ready: true,
            grip_zero_status: GripZeroStatus::Accepted,
            throttle_supply_v: 5.0,
            grip_supply_1_v: 5.0,
            grip_supply_2_v: 5.0,
            supply_v: 14.0,
            supply_valid: true,
            bridge_status: BridgeStatus::Ok,
            engine_rpm: 0.0,
            engine_rpm_valid: true,
            add_request_pct: 0.0,
            request_valid: true,
            start_kind,
            ignition_on: true,
            human_command: HumanCommand::None,
            throttle_profile: &LIVE_PROFILE,
            grip_profile: None,
            throttle_profile_status: ProfileStatus::Ok,
            grip_profile_status: ProfileStatus::Ok,
            throttle_raw_1: 30_000,
            throttle_raw_2: 30_000,
            grip_raw_1: 30_000,
            grip_raw_2: 30_000,
            flow_mark_1: 0,
        }
    }

    /// Общие величины по циклам: v за 6 мс, r_max это текущее задание и 100 прошлых. После события старта прошлого нет.
    /// Напряжение сети недостоверно: берут 12 В.
    #[test]
    fn common_values() {
        let mut control = Control::blank();
        control.handle_events(&measured(50.0, StartKind::Reset));
        let mut last = None;
        for ms in 0..=106 {
            let position = 50.0 + 0.5 * ms as f32;
            let setpoint = if ms == 5 { 70.0 } else { 40.0 };
            let common = control.common_values(&measured(position, StartKind::None), setpoint);
            let velocity = if ms < 6 { 500.0 * ms as f32 / 6.0 } else { 500.0 };
            assert!((common.velocity_pct_s - velocity).abs() < 0.1, "{ms}: {}", common.velocity_pct_s);
            assert_eq!(common.setpoint_lag_max_pct, if (5..=105).contains(&ms) { 70.0 } else { 40.0 }, "{ms}");
            last = Some(common);
        }
        assert_eq!(last.unwrap().supply_v, 14.0);
        control.handle_events(&measured(10.0, StartKind::Reset));
        let unknown_supply = Measured { supply_valid: false, ..measured(10.0, StartKind::None) };
        let common = control.common_values(&unknown_supply, 0.0);
        assert_eq!((common.velocity_pct_s, common.setpoint_lag_max_pct, common.supply_v), (0.0, 0.0, 12.0));
        // старта ещё не было, паспорта и положения нет
        let mut unknown = measured(0.0, StartKind::None);
        unknown.position.pct = None;
        let common = Control::blank().common_values(&unknown, 0.0);
        assert_eq!((common.velocity_pct_s, common.motor_voltage_min_v, common.motor_voltage_max_v), (0.0, -14.0, 14.0));
    }

    /// Таблица событий: зажигание, потерянный паспорт и принятая калибровка обнуляют время закрытия без обратной связи.
    /// Сброс процессора его продолжает (CTRL-11).
    #[test]
    fn events_and_the_open_loop_time() {
        let no_profile = ProfileStatus::Missing;
        for (event, continues) in [
            (measured(50.0, StartKind::None), true),
            (measured(50.0, StartKind::Reset), true),
            (measured(50.0, StartKind::Ignition), false),
            (Measured { grip_profile_status: no_profile, ..measured(50.0, StartKind::Reset) }, false),
            (Measured { human_command: HumanCommand::CalibrateGrip, ..measured(50.0, StartKind::None) }, false),
        ] {
            let mut control = Control::blank();
            for _ in 0..OPEN_LOOP_CLOSING_TIME_MS {
                control.open_loop.step(Some(50.0), None, 1.0, 14.0);
            }
            control.handle_events(&event);
            assert_eq!(control.open_loop.time_is_up(), continues, "{event:?}");
        }
    }

    /// «Отключено»: ни вольта, и просьба отключить мост (CTRL-12).
    #[test]
    fn off_requires_nothing() {
        let setpoint = Setpoint { setpoint_pct: 50.0, flow_mark_2: 0 };
        let output = Control::blank().step(1, &measured(50.0, StartKind::None), &setpoint, &Previous::unknown());
        assert_eq!((output.mode, output.bridge_off_request), (Mode::Off, true));
        assert_eq!((output.motor_voltage_request_v, output.motor_voltage_v), (0.0, 0.0));
    }

    /// CTRL-20. Пока мост отключён, регулятор каждый цикл начинает заново: напряжение только удерживает заслонку, сколько бы
    /// ни просила ручка. Мост включён: ведёт к заданию. После принудительного закрытия снова начинает заново.
    #[test]
    fn controller_starts_again_after_a_break() {
        let mut control = Control::blank();
        let mut request = |position: f32, setpoint_pct: f32, bridge_off_ms: u32, code_31: bool| {
            let mut previous = Previous { bridge_off_ms, ..Previous::unknown() };
            if code_31 {
                previous.fault_codes.add(31);
            }
            let start_kind = if control.setpoints.is_none() { StartKind::Reset } else { StartKind::None };
            let setpoint = Setpoint { setpoint_pct, flow_mark_2: 0 };
            let output = control.step(1, &measured(position, start_kind), &setpoint, &previous);
            (output.mode, output.motor_voltage_request_v)
        };
        let hold_v = LIVE_PROFILE.spring_at(40.0) + LIVE_PROFILE.cogging_at(40.0);
        let holds = |(mode, volts): (Mode, f32)| mode == Mode::Normal && (volts - hold_v).abs() < 0.1;
        for ms in 0..50 {
            assert!(holds(request(40.0, 90.0, 1, false)), "{ms}");
        }
        let led = (0..20).map(|_| request(40.0, 90.0, 0, false).1).last().unwrap();
        assert!(led > hold_v + 5.0, "{led}");
        // код 31, а задание уже 100 мс ноль: принудительное закрытие, затем водитель снова открыл ручку
        for _ in 0..=LAG_WINDOW_MS {
            request(40.0, 0.0, 0, false);
        }
        assert_eq!(request(40.0, 0.0, 0, true).0, Mode::ForcedClosing);
        assert!(holds(request(40.0, 90.0, 0, true)));
    }

    /// Общие величины, когда заслонка движется: по `step_pct` за цикл.
    fn moving(step_pct: f32) -> CommonValues {
        let mut control = Control::blank();
        control.handle_events(&measured(50.0, StartKind::Reset));
        let cycles = (0..8).map(|ms| control.common_values(&measured(50.0 + step_pct * ms as f32, StartKind::None), 0.0));
        cycles.last().unwrap()
    }

    /// CTRL-04: ток не больше 5 А, напряжение не больше сети. На скорости мотор сам создаёт напряжение.
    #[test]
    fn voltage_limits_keep_the_current() {
        for (step_pct, min) in [(0.0, -14.0), (1.5, -10.8), (-1.5, -14.0)] {
            let common = moving(step_pct);
            let limits = (common.motor_voltage_min_v, common.motor_voltage_max_v);
            assert_eq!(limits, voltage_limits(&LIVE_PROFILE, common.velocity_pct_s, 14.0));
            assert!((limits.0 - min).abs() < 0.1, "{step_pct} % за цикл: {limits:?}");
        }
        assert_eq!(voltage_limits(&LIVE_PROFILE, 0.0, 12.0), (-12.0, 12.0));
        for velocity in [1500.0, -1500.0, 2500.0, -2500.0] {
            let (min, max) = voltage_limits(&LIVE_PROFILE, velocity, 14.0);
            let current = |volts: f32| (volts - LIVE_PROFILE.back_emf * velocity) / LIVE_PROFILE.motor_resistance_ohm;
            assert!(current(min) >= -5.001 && current(max) <= 5.001, "{velocity}: {min} {max}");
            assert!(min >= -14.0 && max <= 14.0 && (current(min) < -4.99 || current(max) > 4.99));
        }
    }

    /// CTRL-25. Датчик ошибся, скорость ложная, до ±7000 %/с. Границы не заставляют мотор ни открывать заслонку, ни закрывать.
    #[test]
    fn false_velocity_does_not_push_the_throttle() {
        for velocity in [4000.0, 6700.0, -4000.0, -6700.0] {
            let (min, max) = voltage_limits(&LIVE_PROFILE, velocity, 13.0);
            assert_eq!((min, max), if velocity > 0.0 { (0.0, 13.0) } else { (-13.0, 0.0) }, "{velocity}");
        }
    }

    /// CTRL-09, CTRL-28: застрявшую заслонку мотор закрывает в полную силу. Та, что закрывается быстрее пружины, 909 %/с (весь
    /// ход за 110 мс), не получает ничего. Скорость пружины неизвестна: всегда в полную силу.
    #[test]
    fn forced_closing_does_not_race_the_spring() {
        for (step_pct, expected) in [(0.0, -14.0), (0.904, -14.0), (0.914, 0.0)] {
            let mut common = moving(-step_pct);
            assert_eq!(common.forced_closing_v(), expected, "{step_pct} % за цикл");
            common.spring_closing_speed_pct_s = None;
            assert_eq!(common.forced_closing_v(), -14.0, "{step_pct} % за цикл");
        }
    }

    /// CTRL-22: требуемое напряжение не число или бесконечность. Мост не должен получить границу.
    #[test]
    fn voltage_error_is_not_hidden() {
        let mut control = Control::blank();
        control.handle_events(&measured(50.0, StartKind::Reset));
        let common = control.common_values(&measured(50.0, StartKind::None), 0.0);
        assert_eq!([common.limit_voltage(-15.0), common.limit_voltage(3.0), common.limit_voltage(15.0)], [-14.0, 3.0, 14.0]);
        for error in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert!(common.limit_voltage(error).is_nan(), "{error}");
        }
    }

    /// CTRL-22: не число проходит насквозь, а не число в границе не останавливает программу.
    #[test]
    fn limit_keeps_not_a_number() {
        assert_eq!([limit(5.0, 0.0, 2.0), limit(-5.0, 0.0, 2.0), limit(1.0, 0.0, 2.0)], [2.0, 0.0, 1.0]);
        assert!(limit(f32::NAN, -12.0, 12.0).is_nan());
        assert_eq!(limit(5.0, f32::NAN, f32::NAN), 5.0);
    }
}
