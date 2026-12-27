//! Управление без регулятора: выбор режима и стартовая проверка.
//!
//! Мостом управление не распоряжается. Оно говорит, куда вести заслонку, или просит отключить мост.
use super::faults::{Fault, MotionFault};
use super::limits::*;
use super::measurement::sensor_supply_ok;
use super::retained::{Reader, Writer};
use super::{
    AxisReading, BridgeStatus, ControlOutput, Measured, Mode, Previous, ProfileStatus, Sensor, Setpoint, StartCheckResult,
    StartKind, flow_mark,
};

/// Управление и его память.
#[derive(Debug)]
pub struct Control {
    mode: Mode,
    start_check: StartCheck,
    /// Сколько уже длится закрытие без обратной связи. Обнуляет его только включение зажигания (CTRL-11).
    open_loop_ms: u32,
}

impl Control {
    /// События старта ещё не было: режим «отключено» (CTRL-15).
    pub fn blank() -> Self {
        Self { mode: Mode::Off, start_check: StartCheck::new(), open_loop_ms: 0 }
    }

    /// Один цикл управления. Действует ровно один режим (CTRL-08).
    pub fn step(&mut self, cycle: u32, measured: &Measured, setpoint: &Setpoint, previous: &Previous) -> ControlOutput {
        if measured.start_kind != StartKind::None {
            self.start(measured);
        }
        if measured.sensors_ready {
            self.mode = self.next_mode(measured, setpoint.setpoint_pct, previous);
        }
        let mode = if measured.sensors_ready { self.mode } else { Mode::Off }; // STRT-21
        let action = self.act(mode, measured, setpoint.setpoint_pct, previous.bridge_off_ms);
        ControlOutput {
            mode,
            target_pct: action.target_pct,
            bridge_off_request: action.bridge_off_request,
            start_check_result: self.start_check.result,
            flow_mark_3: flow_mark(cycle, 3),
        }
    }

    /// Событие старта: проверка после ключа, продолжение после сброса, а без паспорта «отключено» (CTRL-15, STRT-03).
    fn start(&mut self, measured: &Measured) {
        if measured.start_kind == StartKind::Ignition {
            *self = Self::blank();
        }
        let profile_missing =
            measured.throttle_profile_status == ProfileStatus::Missing || measured.grip_profile_status == ProfileStatus::Missing;
        self.mode = match measured.start_kind {
            _ if profile_missing => Mode::Off,
            StartKind::Ignition => Mode::StartCheck,
            StartKind::Reset => Mode::Normal,
            StartKind::None => self.mode,
        };
    }

    /// Режим этого цикла по таблице архитектуры (CTRL-08). Из «отключено» выводит только событие старта.
    fn next_mode(&self, measured: &Measured, setpoint_pct: f32, previous: &Previous) -> Mode {
        if self.mode == Mode::Off || !measured.ignition_on || previous.reaction_level >= 4 {
            return Mode::Off;
        }
        if previous.reaction_level == 3 {
            let finished = self.open_loop_ms >= OPEN_LOOP_CLOSING_TIME_MS;
            return if finished { Mode::Off } else { Mode::OpenLoopClosing };
        }
        if self.mode == Mode::StartCheck && !self.start_check.finished() {
            return Mode::StartCheck;
        }
        if self.must_force_closing(&measured.position, setpoint_pct, previous) { Mode::ForcedClosing } else { Mode::Normal }
    }

    /// Действует код 31, и заслонка открыта больше задания (CTRL-09).
    /// Начинаем с допуска 5 %, заканчиваем у самого задания, иначе режимы сменялись бы каждый цикл.
    fn must_force_closing(&self, throttle: &AxisReading, setpoint_pct: f32, previous: &Previous) -> bool {
        let tolerance = if self.mode == Mode::ForcedClosing { STOP_TOLERANCE_PCT } else { OVERSHOOT_PCT };
        let open_too_far = throttle.every_valid_sensor(|position| position > setpoint_pct + tolerance);
        previous.fault_codes.has(Fault::Motion(MotionFault::OpenTooFar)) && open_too_far
    }

    /// Что делать в этом режиме (CTRL-09, CTRL-10, CTRL-12).
    fn act(&mut self, mode: Mode, measured: &Measured, setpoint_pct: f32, bridge_off_ms: u32) -> Action {
        match mode {
            Mode::Off => Action::BRIDGE_OFF,
            Mode::StartCheck => self.start_check.step(measured, bridge_off_ms),
            Mode::Normal | Mode::ForcedClosing => Action::lead_to(setpoint_pct),
            Mode::OpenLoopClosing => {
                self.open_loop_ms = self.open_loop_ms.saturating_add(1);
                Action::lead_to(0.0)
            }
        }
    }

    /// Сохранить прошедшее время закрытия без обратной связи (STRT-05).
    pub fn save(&self, to: &mut Writer) {
        to.u32(self.open_loop_ms);
    }

    /// Восстановить после сброса. Режим выберет событие старта.
    pub fn load(from: &mut Reader) -> Option<Self> {
        Some(Self { open_loop_ms: from.u32()?, ..Self::blank() })
    }
}

/// Что управление просит у защиты.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Action {
    target_pct: f32,
    bridge_off_request: bool,
}

impl Action {
    const BRIDGE_OFF: Self = Self { target_pct: 0.0, bridge_off_request: true };

    const fn lead_to(target_pct: f32) -> Self {
        Self { target_pct, bridge_off_request: false }
    }
}

// ---------------------------------------------------------------- стартовая проверка

/// Этапы архитектуры по порядку (STRT-17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    /// 1. Прижать к упору «закрыто» и сравнить датчики с паспортом.
    Press,
    /// 2. Попробовать сдвинуть.
    Try,
    /// 3. Открыть до упора.
    Open,
    /// 4. Отключить мост: закрывает пружина.
    SpringClose,
    /// 5. Включить мост на упоре «закрыто».
    Ready,
    Finished,
}

/// Стартовая проверка и её память.
#[derive(Clone, Copy, Debug)]
struct StartCheck {
    stage: Stage,
    /// Время этапа, мс.
    stage_ms: u32,
    /// Время всей проверки без ожидания, мс.
    total_ms: u32,
    failed_tries: u32,
    /// Напряжения не хватило, например водитель нажал стартер. Больше ни о чём не судим (STRT-22, STRT-23).
    supply_dipped: bool,
    /// Положения в начале этапа.
    stage_start: AxisReading,
    /// Где заслонка стояла на упоре «закрыто» после этапа 1.
    closed_pct: f32,
    result: StartCheckResult,
}

impl StartCheck {
    fn new() -> Self {
        Self {
            stage: Stage::Press,
            stage_ms: 0,
            total_ms: 0,
            failed_tries: 0,
            supply_dipped: false,
            stage_start: AxisReading::default(),
            closed_pct: 0.0,
            result: StartCheckResult::default(),
        }
    }

    fn finished(&self) -> bool {
        self.stage == Stage::Finished
    }

    /// Один цикл проверки.
    fn step(&mut self, measured: &Measured, bridge_off_ms: u32) -> Action {
        self.supply_dipped |= supply_dipped(measured);
        if self.must_wait(bridge_off_ms) {
            self.repeat_after_wait();
            return Action::lead_to(0.0);
        }
        if self.stage_ms == 0 {
            self.stage_start = measured.position;
        }
        self.stage_ms = self.stage_ms.saturating_add(1);
        self.total_ms = self.total_ms.saturating_add(1);
        let action = self.action();
        self.run_stage(measured);
        self.stop_when_too_long();
        action
    }

    /// Мост нужен, но отключён: ждём и время не считаем (STRT-07, STRT-14). После просадки не ждём: двигателю нужен воздух.
    fn must_wait(&self, bridge_off_ms: u32) -> bool {
        self.stage != Stage::SpringClose && bridge_off_ms > 0 && !self.supply_dipped
    }

    /// Пока мост был отключён, пружина закрыла заслонку: прерванный этап начинаем заново.
    fn repeat_after_wait(&mut self) {
        match self.stage {
            Stage::Try | Stage::Open => self.go_to(Stage::Try),
            stage => self.go_to(stage),
        }
    }

    fn go_to(&mut self, stage: Stage) {
        self.stage = stage;
        self.stage_ms = 0;
    }

    /// Куда вести заслонку на этом этапе (STRT-17).
    fn action(&self) -> Action {
        match self.stage {
            Stage::Press | Stage::Ready | Stage::Finished => Action::lead_to(0.0),
            Stage::Try | Stage::Open => Action::lead_to(100.0),
            Stage::SpringClose => Action::BRIDGE_OFF,
        }
    }

    fn run_stage(&mut self, measured: &Measured) {
        let engine_stopped = measured.engine_stopped();
        match self.stage {
            Stage::Press | Stage::Try | Stage::Open | Stage::SpringClose if self.supply_dipped => self.go_to(Stage::Ready), // STRT-22
            Stage::Press => self.press(measured),
            Stage::Try | Stage::Open | Stage::SpringClose if !engine_stopped => self.go_to(Stage::Ready), // STRT-08, STRT-09
            Stage::Try => self.try_to_move(&measured.position),
            Stage::Open => self.open(&measured.position),
            Stage::SpringClose => self.spring_close(measured),
            Stage::Ready => self.get_ready(&measured.position),
            Stage::Finished => {}
        }
    }

    /// Этап 1: 100 мс прижимаем, затем сравниваем датчики с паспортом (STRT-10, STRT-17).
    fn press(&mut self, measured: &Measured) {
        let throttle = &measured.position;
        if moved_every_sensor(throttle, &self.stage_start, |change| change > STOP_TOLERANCE_PCT) {
            self.fail_motor(); // просили закрыть, а заслонка открывается
        } else if self.stage_ms >= START_PRESS_MS {
            self.compare_with_profile(throttle);
            self.closed_pct = throttle.pct.unwrap_or(0.0);
            self.go_to(if measured.engine_stopped() { Stage::Try } else { Stage::Ready });
        }
    }

    /// На упоре оба датчика обязаны показывать 0 ± 2 % (STRT-10).
    fn compare_with_profile(&mut self, throttle: &AxisReading) {
        let wrong = |position: f32| position.abs() > STOP_TOLERANCE_PCT;
        match (throttle.main_pct.map(wrong), throttle.backup_pct.map(wrong)) {
            (Some(true), Some(false)) => self.result.faulty_sensor = Some(Sensor::Main),
            (Some(false), Some(true)) => self.result.faulty_sensor = Some(Sensor::Backup),
            (Some(true), _) | (_, Some(true)) => self.result.stops_shifted = true,
            _ => {}
        }
    }

    /// Этап 2: заслонка должна сдвинуться больше чем на 2 % за 100 мс, иначе ещё попытка (STRT-13).
    fn try_to_move(&mut self, throttle: &AxisReading) {
        if moved_every_sensor(throttle, &self.stage_start, |change| change < -STOP_TOLERANCE_PCT) {
            self.fail_motor(); // просили открыть, а заслонка закрывается
        } else if moved_any_sensor(throttle, &self.stage_start, |change| change > STOP_TOLERANCE_PCT) {
            self.go_to(Stage::Open);
        } else if self.stage_ms >= START_TRY_MS {
            self.failed_tries = self.failed_tries.saturating_add(1);
            self.go_to(Stage::Try);
            if self.failed_tries >= START_RETRY_MAX {
                self.fail_motor();
            }
        }
    }

    /// Мотор не управляет заслонкой: проверка окончена, уровень назначит защита (STRT-11).
    fn fail_motor(&mut self) {
        self.result.motor_failed = true;
        self.go_to(Stage::Finished);
    }

    /// Этап 3: за 300 мс до упора «открыто» (STRT-15).
    fn open(&mut self, throttle: &AxisReading) {
        let fully_open = throttle.pct.is_some_and(|position| position >= 100.0 - STOP_TOLERANCE_PCT);
        if !fully_open && self.stage_ms < START_OPEN_TIME_MS {
            return;
        }
        self.result.travel_incomplete |= !fully_open;
        self.go_to(Stage::SpringClose);
    }

    /// Этап 4: пружина закрывает не дольше образца износа плюс 30 % (STRT-18).
    fn spring_close(&mut self, measured: &Measured) {
        let allowed_ms = measured.spring_reference_ms.map(|time| time * (1.0 + SPRING_TIME_TOLERANCE_PCT / 100.0));
        let too_long = allowed_ms.is_some_and(|allowed| self.stage_ms as f32 > allowed);
        let no_reference = allowed_ms.is_none() && self.stage_ms >= START_OPEN_TIME_MS;
        self.result.spring_slow |= too_long;
        if too_long || no_reference || self.is_closed(&measured.position) {
            self.go_to(Stage::Ready);
        }
    }

    /// Этап 5: мост включён, заслонка на упоре. Ждём её не дольше, чем прижимали (STRT-16, STRT-17).
    fn get_ready(&mut self, throttle: &AxisReading) {
        if self.is_closed(throttle) || self.stage_ms >= START_PRESS_MS {
            self.go_to(Stage::Finished);
        }
    }

    fn is_closed(&self, throttle: &AxisReading) -> bool {
        throttle.pct.is_some_and(|position| position <= self.closed_pct + STOP_TOLERANCE_PCT)
    }

    /// Проверку прерывали слишком часто: срок вышел, она не закончена (STRT-07).
    fn stop_when_too_long(&mut self) {
        if self.total_ms >= START_CHECK_TIME_MS && !self.finished() {
            self.result.travel_incomplete |= !self.supply_dipped;
            self.go_to(Stage::Finished);
        }
    }
}

/// Напряжения не хватает мотору, самому мосту или датчикам заслонки: судить по их поведению нельзя (STRT-22).
fn supply_dipped(measured: &Measured) -> bool {
    (measured.supply_valid && measured.supply_v < START_SUPPLY_MIN_V)
        || measured.bridge_status == BridgeStatus::Undervoltage
        || !sensor_supply_ok(measured.throttle_supply_v)
}

/// Перемещение каждого датчика с начала этапа. `None`: датчик недостоверен сейчас или был недостоверен тогда.
fn changes(now: &AxisReading, start: &AxisReading) -> [Option<f32>; 2] {
    let change = |now: Option<f32>, start: Option<f32>| Some(now? - start?);
    [change(now.main_pct, start.main_pct), change(now.backup_pct, start.backup_pct)]
}

/// Условие выполнено хотя бы по одному датчику.
fn moved_any_sensor(now: &AxisReading, start: &AxisReading, condition: impl Fn(f32) -> bool) -> bool {
    changes(now, start).into_iter().flatten().any(condition)
}

/// Условие выполнено по каждому достоверному датчику, и такой датчик есть. Один неверный датчик заслонку не отключит.
fn moved_every_sensor(now: &AxisReading, start: &AxisReading, condition: impl Fn(f32) -> bool) -> bool {
    let [main, backup] = changes(now, start);
    AxisReading { main_pct: main, backup_pct: backup, ..AxisReading::default() }.every_valid_sensor(condition)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(position: f32) -> AxisReading {
        AxisReading { main_pct: Some(position), backup_pct: Some(position), ..AxisReading::default() }
    }

    /// STRT-13, код 56: просили открыть, а заслонка закрывается больше чем на 2 %.
    #[test]
    fn closing_instead_of_opening_fails_the_motor() {
        let mut check = StartCheck { stage: Stage::Try, stage_start: at(10.0), ..StartCheck::new() };
        check.try_to_move(&at(8.1));
        assert!(!check.result.motor_failed && check.stage == Stage::Try);
        check.try_to_move(&at(7.9));
        assert!(check.result.motor_failed && check.finished());
    }
}
