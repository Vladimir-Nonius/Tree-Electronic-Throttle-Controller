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
//! | `profile_tables` | пружина, трение и магниты в любом положении |
mod mode_selection;
mod open_loop_closing;
pub mod position_controller;
mod profile_tables;
mod start_check;

use super::limits::*;
use super::retained::{Reader, Writer};
use super::{ControlOutput, Measured, Mode, Previous, ProfileStatus, Setpoint, StartKind, ThrottleProfile, flow_mark};
use mode_selection::{ModeSelection, Situation};
use open_loop_closing::OpenLoopClosing;
use position_controller::{PositionController, PositionControllerInputs};
use start_check::StartCheck;

/// Секунд в миллисекунде. Время в формулах секунды, а в паспорте и настройках миллисекунды.
const S_PER_MS: f32 = 0.001;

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
    /// Последние положения и задания. После события старта прошлых нет.
    positions: Option<History<POSITIONS_KEPT>>,
    setpoints: Option<History<SETPOINTS_KEPT>>,
}

impl Control {
    /// События старта ещё не было, сохранённого состояния нет.
    pub fn blank() -> Self {
        Self::remembering(ModeSelection::new(), OpenLoopClosing::new())
    }

    fn remembering(mode_selection: ModeSelection, open_loop: OpenLoopClosing) -> Self {
        Self {
            mode_selection,
            start_check: StartCheck::new(),
            open_loop,
            controller: None,
            controller_led: false,
            positions: None,
            setpoints: None,
        }
    }

    /// Один цикл управления.
    pub fn step(&mut self, cycle: u32, measured: &Measured, setpoint: &Setpoint, previous: &Previous) -> ControlOutput {
        self.handle_events(measured);
        let common = self.common_values(measured, setpoint.setpoint_pct);
        let situation = Situation {
            setpoint_pct: setpoint.setpoint_pct,
            setpoint_lag_max_pct: common.setpoint_lag_max_pct,
            start_check_finished: self.start_check.finished(),
            open_loop_time_is_up: self.open_loop.time_is_up(),
        };
        let mode = self.mode_selection.choose(measured, previous, &situation);
        let motor_voltage_request_v = self.run(mode, measured, setpoint.setpoint_pct, &common, previous.bridge_off_ms);
        ControlOutput {
            mode,
            motor_voltage_request_v: motor_voltage_request_v.unwrap_or(0.0),
            motor_voltage_v: motor_voltage_request_v
                .map_or(0.0, |motor_voltage_request_v| common.limit_voltage(motor_voltage_request_v)),
            bridge_off_request: motor_voltage_request_v.is_none(), // CTRL-12
            start_check_result: self.start_check.result,
            gain_at_limit: self.controller.as_ref().is_some_and(PositionController::gain_at_limit),
            flow_mark_3: flow_mark(cycle, 3),
        }
    }

    /// События изменяют память раньше всего остального. Старт и запрос калибровки в одном цикле: сначала старт.
    fn handle_events(&mut self, measured: &Measured) {
        if measured.start_kind != StartKind::None {
            self.start(measured);
        }
        if let Some(calibration) = measured.accepted_calibration() {
            self.mode_selection.start_calibration(calibration);
            self.open_loop = OpenLoopClosing::new();
        }
    }

    /// Событие старта: всё заново. Сброс процессора проверку не повторяет, а закрытие без обратной связи продолжает
    /// (STRT-20, CTRL-11). Регулятор готовят по паспорту, поэтому k_m и g тоже начальные.
    fn start(&mut self, measured: &Measured) {
        let profiles = [measured.throttle_profile_status, measured.grip_profile_status];
        let profiles_exist = !profiles.contains(&ProfileStatus::Missing);
        self.mode_selection.start(measured.start_kind, profiles_exist);
        let continues = measured.start_kind == StartKind::Reset && profiles_exist;
        *self = Self {
            start_check: if continues { StartCheck::already_finished() } else { StartCheck::new() },
            controller: profiles_exist.then(|| PositionController::new(measured.throttle_profile)),
            ..Self::remembering(self.mode_selection, if continues { self.open_loop } else { OpenLoopClosing::new() })
        };
    }

    /// Общие величины: их вычисляют в каждом цикле и в любом режиме.
    fn common_values(&mut self, measured: &Measured, setpoint_pct: f32) -> CommonValues {
        let velocity_pct_s = self.velocity_pct_s(measured.position.pct);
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
            spring_closing_speed_pct_s: measured.spring_reference_ms.map(|time_ms| 100.0 / (time_ms * S_PER_MS)),
            supply_v,
            motor_voltage_min_v,
            motor_voltage_max_v,
        }
    }

    /// v: скорость заслонки. Пока положения нет, она равна нулю.
    fn velocity_pct_s(&mut self, position_pct: Option<f32>) -> f32 {
        let Some(position_pct) = position_pct else { return 0.0 };
        let positions = self.positions.get_or_insert_with(|| History::filled(position_pct));
        positions.push(position_pct);
        (position_pct - positions.ago(VELOCITY_WINDOW_MS as usize)) / (VELOCITY_WINDOW_MS as f32 * S_PER_MS)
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
            Mode::Off => return None,
            Mode::ThrottleCalibration | Mode::GripCalibration => {
                self.mode_selection.finish_calibration(); // самих калибровок ещё нет
                return None;
            }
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
        let inputs = PositionControllerInputs {
            setpoint_pct: lead_to_pct,
            position_pct,
            velocity_pct_s: common.velocity_pct_s,
            spring_closing_speed_pct_s: common.spring_closing_speed_pct_s,
            supply_v: common.supply_v,
            motor_voltage_min_v: common.motor_voltage_min_v,
            motor_voltage_max_v: common.motor_voltage_max_v,
        };
        Some(controller.step(measured.throttle_profile, &inputs, start_again))
    }

    /// Сохранить то, что сброс процессора не должен стереть (STRT-05, CTRL-11, CTRL-21).
    pub fn save(&self, to: &mut Writer) {
        self.mode_selection.save(to);
        self.open_loop.save(to);
    }

    /// Восстановить после сброса. Режим назначит событие старта.
    pub fn load(from: &mut Reader) -> Option<Self> {
        Some(Self::remembering(ModeSelection::load(from)?, OpenLoopClosing::load(from)?))
    }
}

/// Общие величины одного цикла.
#[derive(Clone, Copy, Debug)]
struct CommonValues {
    /// v.
    velocity_pct_s: f32,
    /// r_max.
    setpoint_lag_max_pct: f32,
    /// v_s: с такой скоростью заслонку закрывает одна пружина. `None`: образца износа ещё нет.
    spring_closing_speed_pct_s: Option<f32>,
    /// U_c: измеренное напряжение сети, а если оно недостоверно, `supply_default_v`.
    supply_v: f32,
    /// U_min и U_max.
    motor_voltage_min_v: f32,
    motor_voltage_max_v: f32,
}

impl CommonValues {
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

/// Последние значения одной величины, новое первым.
#[derive(Clone, Copy, Debug)]
struct History<const SIZE: usize>([f32; SIZE]);

impl<const SIZE: usize> History<SIZE> {
    /// Прошлого нет: считаем, что величина всегда была такой.
    fn filled(value: f32) -> Self {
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
            throttle_profile_status: ProfileStatus::Ok,
            grip_profile_status: ProfileStatus::Ok,
            spring_reference_ms: Some(100.0),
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

    /// CTRL-09, CTRL-28: застрявшую заслонку мотор закрывает в полную силу. Та, что закрывается быстрее пружины, 1000 %/с,
    /// не получает ничего. Скорость пружины неизвестна: всегда в полную силу.
    #[test]
    fn forced_closing_does_not_race_the_spring() {
        for (step_pct, expected) in [(0.0, -14.0), (0.995, -14.0), (1.005, 0.0)] {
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
