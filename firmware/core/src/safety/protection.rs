//! Защита: безопасно ли это. Только она находит неисправности, назначает уровень реакции и распоряжается мостом.
//!
//! Каждый цикл три шага в одном порядке:
//!
//! 1. обнаружить: [`Observer`] помнит недавнее и отвечает на вопрос каждой строки таблицы;
//! 2. решить: наибольший уровень из действующих и закреплённых кодов;
//! 3. исполнить: включить или отключить мост.
//!
//! Каждую неисправность она ещё и записывает: файл `protection/evidence.rs` даёт число и предел.
mod evidence;

use super::fault_records::{self, FaultRecord, FaultRecords};
use super::faults::{
    BridgeFault, CalibrationFault, Decay, FAULT_COUNT, FAULT_TABLE, Fault, FaultCodes, FaultCounter, GripFault, LinkFault,
    MotionFault, ProgramFault, StartFault, ThrottleFault,
};
use super::limits::*;
use super::measurement::{differ, sensor_supply_ok};
use super::retained::{Reader, Writer, checksum};
use super::{
    AxisReading, BridgeStatus, CalibrationStatus, CommStatus, ControlOutput, GripZeroStatus, Measured, Mode, ProfileStatus,
    SelfTestStatus, Sensor, Setpoint, StartKind, StopProbeResult, extremes, flow_mark,
};

/// Время отключения моста, когда настоящее неизвестно: заведомо «долго» (STRT-06).
pub const BRIDGE_OFF_LONG_MS: u32 = BRIDGE_OFF_MAX_MS + 1;

/// Команда мосту. Поля закрыты: создать её может только этот файл (PROT-09).
/// Копировать команду тоже нельзя, чтобы никто не подал мосту вчерашнюю.
#[derive(Debug)]
pub struct BridgeCommand {
    /// `None`: мост отключён.
    motor_voltage_v: Option<f32>,
    restart: bool,
}

impl BridgeCommand {
    /// Включён ли мост.
    pub fn is_on(&self) -> bool {
        self.motor_voltage_v.is_some()
    }

    /// Напряжение мотора, если мост включён.
    pub fn motor_voltage_v(&self) -> Option<f32> {
        self.motor_voltage_v
    }

    /// Мост отключил себя сам, его нужно включить снова (PROT-12, PROT-19).
    pub fn restart(&self) -> bool {
        self.restart
    }
}

/// Всё, что защита получает за цикл.
#[derive(Clone, Copy, Debug)]
pub struct ProtectionInputs<'a> {
    pub cycle: u32,
    pub measured: &'a Measured<'a>,
    pub setpoint: &'a Setpoint,
    pub control: &'a ControlOutput,
    pub reset_count: u8,
    pub cycle_late_count: u16,
    pub self_test_status: SelfTestStatus,
    pub monitor_question: u8,
    /// Из прошлого цикла: индикация и связь работает после защиты.
    pub comm_status: CommStatus,
}

/// Решение защиты.
#[derive(Debug)]
pub struct Verdict {
    pub bridge_command: BridgeCommand,
    pub reaction_level: u8,
    pub fault_codes: FaultCodes,
    pub bridge_off_ms: u32,
    pub rpm_limit_request: bool,
    pub monitor_answer: Option<u32>,
    pub stop_probe_result: StopProbeResult,
}

/// Защита и её память.
#[derive(Debug)]
pub struct Protection {
    observer: Observer,
    /// Счётчики строк, в том же порядке, что и таблица.
    counters: [FaultCounter; FAULT_COUNT],
    /// Коды, которые действуют до выключения зажигания. Закреплённый уровень вычисляем из них.
    latched_codes: FaultCodes,
    bridge_off_ms: u32,
    bridge_was_on: bool,
    /// Мост в этой поездке ещё не включали: его состояние осталось от прошлой (PROT-19).
    old_bridge_status: bool,
    fault_records: FaultRecords,
    /// Последнее событие старта. Пока его не было, поездки нет и записывать некуда.
    ride_started_by: StartKind,
    /// Время от включения зажигания.
    ride_ms: u32,
}

impl Protection {
    /// Защита без прошлого. Мост считаем отключённым давно (STRT-06).
    pub fn blank() -> Self {
        Self {
            observer: Observer::new(),
            counters: [FaultCounter::new(); FAULT_COUNT],
            latched_codes: FaultCodes::default(),
            bridge_off_ms: BRIDGE_OFF_LONG_MS,
            bridge_was_on: false,
            old_bridge_status: false,
            fault_records: FaultRecords::new(),
            ride_started_by: StartKind::None,
            ride_ms: 0,
        }
    }

    /// Один цикл защиты: обнаружить, решить, исполнить (PROT-01).
    pub fn step(&mut self, inputs: &ProtectionInputs) -> Verdict {
        if inputs.measured.start_kind == StartKind::Ignition {
            *self = Self { old_bridge_status: true, ..Self::blank() }; // PROT-06, PROT-18
        }
        if inputs.measured.start_kind != StartKind::None {
            self.ride_started_by = inputs.measured.start_kind;
        }
        if inputs.measured.accepted_calibration().is_some() {
            self.start_again_for_calibration();
        }
        let reported_status = inputs.measured.bridge_status;
        let bridge_status = if self.old_bridge_status { BridgeStatus::Ok } else { reported_status }; // PROT-19
        let measured = Measured { bridge_status, ..*inputs.measured };
        let inputs = &ProtectionInputs { measured: &measured, ..*inputs };
        self.observer.update(inputs, self.bridge_was_on, self.bridge_off_ms, self.latched_codes);
        let found = self.check_table(inputs);
        if self.stop_probe_result() == StopProbeResult::BothGood {
            self.forget_disagreement();
        }
        let fault_codes = found.codes;
        let reaction_level = fault_codes.highest_level(); // PROT-05
        let bridge_command = command_bridge(inputs, reported_status, reaction_level, found.bridge_inhibited);
        self.count_bridge_off(&bridge_command, bridge_status);
        self.ride_ms = self.ride_ms.saturating_add(1);
        Verdict {
            bridge_command,
            reaction_level,
            fault_codes,
            bridge_off_ms: self.bridge_off_ms,
            rpm_limit_request: rpm_limit_request(reaction_level, inputs.control.mode),
            monitor_answer: all_marks_present(inputs).then(|| {
                let marks = [inputs.measured.flow_mark_1, inputs.setpoint.flow_mark_2, inputs.control.flow_mark_3];
                monitor_answer(inputs.monitor_question, marks)
            }),
            stop_probe_result: self.stop_probe_result(),
        }
    }

    /// Принят запрос калибровки: память заново, закреплённый уровень снят (PROT-06). Остаётся всё, что относится к самому
    /// мосту: пауза перед повторным включением, время, пока он отключён, и прошлое ли у него состояние. Остаются и записи
    /// о неисправностях: поездка та же.
    fn start_again_for_calibration(&mut self) {
        let retry = BridgeRetry { shorts: 0, ..self.observer.retry };
        let observer = Observer { retry, ..Observer::new() };
        self.observer = observer;
        self.counters = [FaultCounter::new(); FAULT_COUNT];
        self.latched_codes = FaultCodes::default();
        self.bridge_was_on = false;
    }

    /// Шаг 1. Проверить каждую строку таблицы, которая действует в этом режиме (PROT-02, PROT-04, PROT-15).
    /// Неисправность началась: записать её вместе с числом (STOR-08, STOR-10).
    fn check_table(&mut self, inputs: &ProtectionInputs) -> Found {
        let mut found = Found { codes: self.latched_codes, bridge_inhibited: false };
        for ((row, counter), slot) in FAULT_TABLE.iter().zip(&mut self.counters).zip(self.fault_records.rows_mut()) {
            if !row.acts_in(inputs.control.mode) {
                continue;
            }
            let bad = self.observer.condition(row.fault, inputs);
            let acted_before = counter.exceeds(row.allowed_ms);
            if !counter.update(bad, row.allowed_ms, row.decay) {
                continue;
            }
            if !acted_before && self.ride_started_by != StartKind::None {
                fault_records::note(slot, || {
                    let evidence = self.observer.evidence(row.fault, inputs);
                    FaultRecord {
                        code: row.code,
                        level: row.level,
                        measured: evidence.measured,
                        limit: evidence.limit,
                        detail: evidence.detail,
                        repeats: 1,
                        time_ms: self.ride_ms,
                        start_kind: self.ride_started_by,
                        grip_pct: inputs.measured.grip.pct,
                        position_pct: inputs.measured.position.pct,
                        engine_rpm: inputs.measured.engine_rpm,
                    }
                });
            }
            found.codes.add(row.code);
            found.bridge_inhibited |= row.inhibits_bridge;
            if row.latched {
                self.latched_codes.add(row.code);
            }
        }
        found
    }

    /// На упоре исправны оба датчика заслонки: снять коды 22 и 38 (PROT-23). Последний цикл проверки ещё идёт,
    /// поэтому в этом цикле код 38 действует, а снят он будет в следующем.
    fn forget_disagreement(&mut self) {
        let disagree = Fault::Throttle(ThrottleFault::SensorsDisagree);
        self.latched_codes.remove(disagree);
        self.latched_codes.remove(Fault::Motion(MotionFault::StopProbeRunning));
        for (_, counter) in FAULT_TABLE.iter().zip(&mut self.counters).filter(|(row, _)| row.fault == disagree) {
            *counter = FaultCounter::new();
        }
    }

    /// Сколько времени мост отключён: нами или сам собой (PROT-17).
    fn count_bridge_off(&mut self, bridge: &BridgeCommand, status: BridgeStatus) {
        let drives = bridge.is_on() && status == BridgeStatus::Ok;
        self.bridge_off_ms = if drives { 0 } else { self.bridge_off_ms.saturating_add(1) };
        self.bridge_was_on = bridge.is_on();
        self.old_bridge_status &= !bridge.is_on();
    }

    /// Закреплённый уровень (PROT-06).
    pub fn latched_level(&self) -> u8 {
        self.latched_codes.highest_level()
    }

    pub fn latched_codes(&self) -> FaultCodes {
        self.latched_codes
    }

    pub fn bridge_off_ms(&self) -> u32 {
        self.bridge_off_ms
    }

    pub fn stop_probe_result(&self) -> StopProbeResult {
        self.observer.stop_probe.result
    }

    pub fn fault_records(&self) -> &FaultRecords {
        &self.fault_records
    }

    /// После сброса в пути поездка та же: слой платы возвращает её записи (STOR-19).
    pub fn restore_fault_records(&mut self, fault_records: FaultRecords) {
        self.fault_records = fault_records;
    }

    /// Сохранить то, что нельзя определить заново (STRT-05).
    pub fn save(&self, to: &mut Writer) {
        for counter in &self.counters {
            counter.save(to);
        }
        self.latched_codes.save(to);
        to.u32(self.bridge_off_ms);
        self.observer.save(to);
        to.bool(self.old_bridge_status);
        to.u32(self.ride_ms);
    }

    /// Восстановить после сброса. Во время сброса мост был отключён, это время прибавляем (STRT-05, STRT-19).
    /// Записи о неисправностях возвращают отдельно: каждый цикл сохранять их все слишком долго.
    pub fn load(from: &mut Reader) -> Option<Self> {
        let mut counters = [FaultCounter::new(); FAULT_COUNT];
        for counter in &mut counters {
            *counter = FaultCounter::load(from)?;
        }
        Some(Self {
            counters,
            latched_codes: FaultCodes::load(from)?,
            bridge_off_ms: from.u32()?.saturating_add(RECOVERY_TIME_MAX_MS),
            observer: Observer::load(from)?,
            bridge_was_on: false,
            old_bridge_status: from.bool()?,
            fault_records: FaultRecords::new(),
            ride_started_by: StartKind::None,
            ride_ms: from.u32()?,
        })
    }
}

/// Что нашла проверка таблицы.
#[derive(Clone, Copy, Debug)]
struct Found {
    codes: FaultCodes,
    bridge_inhibited: bool,
}

/// Шаг 3. Мост включён, только если выполнены все условия (PROT-07, PROT-08). Другого места, где мост включают, нет.
///
/// `reported_status`: что мост говорит сейчас. Если он отключил себя ещё в прошлой поездке, его нужно включить снова.
fn command_bridge(
    inputs: &ProtectionInputs,
    reported_status: BridgeStatus,
    reaction_level: u8,
    bridge_inhibited: bool,
) -> BridgeCommand {
    let motor_voltage_v = inputs.control.motor_voltage_v;
    let allowed = reaction_level < 4 && !bridge_inhibited && motor_voltage_v.is_finite() && !inputs.control.bridge_off_request;
    let switched_itself_off = matches!(reported_status, BridgeStatus::Overheat | BridgeStatus::Short);
    BridgeCommand { motor_voltage_v: allowed.then_some(motor_voltage_v), restart: allowed && switched_itself_off }
}

/// Просьба ограничить обороты: при уровне 4 сразу, при уровне 3 после закрытия заслонки (PROT-13, PROT-14).
fn rpm_limit_request(reaction_level: u8, mode: Mode) -> bool {
    reaction_level >= 4 || (reaction_level == 3 && mode == Mode::Off)
}

/// Ответ аппаратному контролю из вопроса и меток выполнения (CPU-05). Верные метки знает только цикл, в котором выполнены все
/// функции, поэтому ответить за защиту никто другой не может.
pub fn monitor_answer(question: u8, marks: [u32; 3]) -> u32 {
    let mut bytes = [0; 13];
    let mut to = Writer::new(&mut bytes);
    to.u8(question);
    marks.into_iter().for_each(|mark| to.u32(mark));
    checksum(&bytes)
}

// ---------------------------------------------------------------- шаг 1: условия строк

/// Помнит недавнее, чтобы ответить, выполнено ли условие строки.
#[derive(Debug)]
struct Observer {
    /// Задания и положения ручки за последние `lag_window_ms`.
    setpoints: LagWindow,
    grips: LagWindow,
    small_swings: AxisSwings,
    large_swings: AxisSwings,
    retry: BridgeRetry,
    stop_probe: StopProbe,
    late_cycles: LateCycles,
}

impl Observer {
    const fn new() -> Self {
        Self {
            setpoints: LagWindow::new(),
            grips: LagWindow::new(),
            small_swings: AxisSwings::new(OSCILLATION_PCT, OSCILLATION_COUNT, OSCILLATION_WINDOW_MS),
            large_swings: AxisSwings::new(OSCILLATION_MAX_PCT, OSCILLATION_MAX_COUNT, OSCILLATION_MAX_WINDOW_MS),
            retry: BridgeRetry::new(),
            stop_probe: StopProbe::new(),
            late_cycles: LateCycles { seen_count: None, late: false },
        }
    }

    /// Время отключения моста и закреплённые коды взяты из прошлого цикла.
    fn update(&mut self, inputs: &ProtectionInputs, bridge_was_on: bool, bridge_off_ms: u32, latched_codes: FaultCodes) {
        let measured = inputs.measured;
        self.setpoints.push(inputs.setpoint.setpoint_pct);
        self.grips.push(measured.grip.pct.unwrap_or(0.0).max(0.0));
        let bridge_drives = bridge_off_ms == 0;
        self.small_swings.update(inputs, bridge_drives);
        self.large_swings.update(inputs, bridge_drives);
        self.retry.update(measured.bridge_status, bridge_was_on || measured.start_kind == StartKind::Reset);
        self.late_cycles.update(inputs.cycle_late_count);
        if follows_setpoint(inputs.control.mode) {
            let disagree_too_open = self.disagree_too_open(&measured.position);
            self.stop_probe.update(&measured.position, disagree_too_open, only_doubtful_sensor_left(latched_codes));
        }
    }

    /// Датчики заслонки не согласованы, и большее положение больше наибольшего задания (первый повод для проверки на упоре).
    fn disagree_too_open(&self, position: &AxisReading) -> bool {
        let sensors = [position.main_pct, position.backup_pct];
        differ(position.main_pct, position.backup_pct, MISMATCH_SLOW_PCT)
            && sensors.into_iter().flatten().any(|pct| self.too_open(pct))
    }

    /// Положение больше наибольшего задания за окно отставания (PROT-11).
    fn too_open(&self, position_pct: f32) -> bool {
        position_pct > self.setpoints.highest() + OVERSHOOT_PCT
    }

    /// Положение меньше наименьшего задания за окно отставания (PROT-11).
    fn too_closed(&self, position_pct: f32, tolerance_pct: f32) -> bool {
        position_pct < self.setpoints.lowest() - tolerance_pct
    }

    /// Выполнено ли условие неисправности в этом цикле. Каждую группу проверяет своя функция.
    ///
    /// Общей ветки `_` ни здесь, ни в группах нет намеренно: неисправность без условия программа не соберёт.
    fn condition(&self, fault: Fault, inputs: &ProtectionInputs) -> bool {
        match fault {
            Fault::Grip(fault) => grip_condition(fault, inputs.measured),
            Fault::Throttle(fault) => self.throttle_condition(fault, inputs),
            Fault::Motion(fault) => self.motion_condition(fault, inputs),
            Fault::Bridge(fault) => self.bridge_condition(fault, inputs),
            Fault::Start(fault) => start_condition(fault, inputs),
            Fault::Program(fault) => self.program_condition(fault, inputs),
            Fault::Link(fault) => link_condition(fault, inputs),
            Fault::Calibration(fault) => calibration_condition(fault, inputs),
        }
    }

    /// Движение заслонки: слушается ли она задания и само ли задание разумно.
    fn motion_condition(&self, fault: MotionFault, inputs: &ProtectionInputs) -> bool {
        let (grip, position) = (&inputs.measured.grip, &inputs.measured.position);
        match fault {
            MotionFault::OpenTooFar | MotionFault::OpenTooFarTooLong => position.every_valid_sensor(|pct| self.too_open(pct)),
            MotionFault::StopProbeRunning => self.stop_probe.running(),
            MotionFault::StopProbeFailed => self.stop_probe.failed,
            MotionFault::SetpointAboveGrip => {
                grip.valid && inputs.setpoint.setpoint_pct > self.grips.highest() + OPEN_OVER_GRIP_FAULT_PCT
            }
            MotionFault::BelowSetpoint => position.valid && position.pct.is_some_and(|pct| self.too_closed(pct, STUCK_PCT)),
            MotionFault::SmallOscillation => self.small_swings.too_many(position, inputs.cycle),
            MotionFault::LargeOscillation => self.large_swings.too_many(position, inputs.cycle),
            MotionFault::GainAtLimit => inputs.control.gain_at_limit,
        }
    }

    /// Датчики заслонки.
    fn throttle_condition(&self, fault: ThrottleFault, inputs: &ProtectionInputs) -> bool {
        let position = &inputs.measured.position;
        match fault {
            ThrottleFault::OneSensorLost => one_sensor_lost(position),
            ThrottleFault::SensorsDisagree => differ(position.main_pct, position.backup_pct, MISMATCH_SLOW_PCT),
            ThrottleFault::BothSensorsLost => both_sensors_lost(position),
            ThrottleFault::SupplyOutOfRange => !sensor_supply_ok(inputs.measured.throttle_supply_v),
            ThrottleFault::WrongAtStop => inputs.control.start_check_result.faulty_sensor.is_some(),
            ThrottleFault::OnlySensorStuck => {
                one_sensor_lost(position) && position.every_valid_sensor(|pct| self.too_closed(pct, SINGLE_STUCK_PCT))
            }
        }
    }

    /// Мост и напряжение сети.
    fn bridge_condition(&self, fault: BridgeFault, inputs: &ProtectionInputs) -> bool {
        let measured = inputs.measured;
        match fault {
            BridgeFault::Overheat => self.retry.paused_after(BridgeStatus::Overheat),
            BridgeFault::Short => self.retry.paused_after(BridgeStatus::Short),
            BridgeFault::TooManyShorts => self.retry.shorts > BRIDGE_RETRY_MAX,
            BridgeFault::SupplyTooLow => measured.engine_stopped() && measured.supply_valid && measured.supply_v < SUPPLY_MIN_V,
            BridgeFault::SupplyBelowRequest => {
                measured.supply_valid && inputs.control.motor_voltage_request_v.abs() > measured.supply_v
            }
            BridgeFault::Undervoltage => measured.bridge_status == BridgeStatus::Undervoltage,
            BridgeFault::MotorOpen => measured.bridge_status == BridgeStatus::Open,
        }
    }

    /// Процессор и программа.
    fn program_condition(&self, fault: ProgramFault, inputs: &ProtectionInputs) -> bool {
        match fault {
            ProgramFault::Reset => inputs.measured.start_kind == StartKind::Reset,
            ProgramFault::TooManyResets => u32::from(inputs.reset_count) > RESET_COUNT_LIMIT,
            ProgramFault::VoltageNotNumber => !inputs.control.motor_voltage_v.is_finite(),
            ProgramFault::FlowMarkMissing => !all_marks_present(inputs),
            ProgramFault::CycleLate => self.late_cycles.late,
            ProgramFault::ProgramDamaged => inputs.self_test_status == SelfTestStatus::ProgramDamaged,
        }
    }

    /// Сохраняем последнее задание, повторное включение моста и проверку на упоре. Последним заданием после сброса
    /// заполняем всё окно: так частые сбросы не прячут заклинившую заслонку. Ручка своё положение покажет сама.
    fn save(&self, to: &mut Writer) {
        to.f32(self.setpoints.newest());
        self.retry.save(to);
        self.stop_probe.save(to);
    }

    fn load(from: &mut Reader) -> Option<Self> {
        let mut observer = Self::new();
        observer.setpoints.push(from.f32()?);
        observer.retry = BridgeRetry::load(from)?;
        observer.stop_probe = StopProbe::load(from)?;
        Some(observer)
    }
}

/// Ручка газа.
fn grip_condition(fault: GripFault, measured: &Measured) -> bool {
    let grip = &measured.grip;
    match fault {
        GripFault::OneSensorLost => one_sensor_lost(grip),
        GripFault::SensorsDisagree => differ(grip.main_pct, grip.backup_pct, GRIP_MISMATCH_PCT),
        GripFault::BothSensorsLost => both_sensors_lost(grip) && measured.grip_profile_status != ProfileStatus::BothCopiesDamaged,
        GripFault::SupplyOutOfRange => !sensor_supply_ok(measured.grip_supply_1_v) || !sensor_supply_ok(measured.grip_supply_2_v),
        GripFault::OpenAtStart => measured.grip_zero_status == GripZeroStatus::WaitingRelease,
    }
}

/// Паспорт и стартовая проверка.
fn start_condition(fault: StartFault, inputs: &ProtectionInputs) -> bool {
    let (measured, check) = (inputs.measured, &inputs.control.start_check_result);
    match fault {
        StartFault::ProfileMissing => any_profile(measured, ProfileStatus::Missing),
        StartFault::ProfileCopyDamaged => any_profile(measured, ProfileStatus::OneCopyDamaged),
        StartFault::ThrottleProfileLost => measured.throttle_profile_status == ProfileStatus::BothCopiesDamaged,
        StartFault::GripProfileLost => measured.grip_profile_status == ProfileStatus::BothCopiesDamaged,
        StartFault::TravelOrStops => check.travel_incomplete || check.stops_shifted,
        StartFault::MotorFailed => {
            check.motor_failed || matches!(measured.bridge_status, BridgeStatus::Short | BridgeStatus::Open)
        }
        StartFault::SpringSlow => check.spring_slow,
    }
}

/// Связь.
fn link_condition(fault: LinkFault, inputs: &ProtectionInputs) -> bool {
    match fault {
        LinkFault::EcuDataOld => !inputs.measured.request_valid,
        LinkFault::UsbDataLost => inputs.comm_status.usb_lost,
    }
}

/// Калибровка. При оборотах управление прекращает её само, поэтому код 81 означает ошибку управления.
fn calibration_condition(fault: CalibrationFault, inputs: &ProtectionInputs) -> bool {
    match fault {
        CalibrationFault::EngineRunning => !inputs.measured.calibration_allowed(),
        CalibrationFault::ResultRejected => matches!(inputs.control.calibration_status, CalibrationStatus::Rejected(_)),
    }
}

/// Обязана ли заслонка в этом режиме следовать заданию.
fn follows_setpoint(mode: Mode) -> bool {
    matches!(mode, Mode::Normal | Mode::ForcedClosing)
}

/// Недостоверен ровно один датчик оси (коды 11, 21).
fn one_sensor_lost(axis: &AxisReading) -> bool {
    axis.main_pct.is_some() != axis.backup_pct.is_some()
}

/// Недостоверны оба датчика оси (коды 13, 23).
fn both_sensors_lost(axis: &AxisReading) -> bool {
    axis.main_pct.is_none() && axis.backup_pct.is_none()
}

/// Хотя бы один паспорт в этом состоянии (коды 51, 52).
fn any_profile(measured: &Measured, status: ProfileStatus) -> bool {
    measured.throttle_profile_status == status || measured.grip_profile_status == status
}

/// Измерение, формирование задания и управление выполнены в этом цикле (код 64, CPU-04).
fn all_marks_present(inputs: &ProtectionInputs) -> bool {
    inputs.measured.flow_mark_1 == flow_mark(inputs.cycle, 1)
        && inputs.setpoint.flow_mark_2 == flow_mark(inputs.cycle, 2)
        && inputs.control.flow_mark_3 == flow_mark(inputs.cycle, 3)
}

/// Не закончился ли вовремя прошлый цикл: счётчик слоя платы изменился (код 65).
#[derive(Clone, Copy, Debug)]
struct LateCycles {
    /// `None`: счётчика ещё не видели, сравнивать не с чем.
    seen_count: Option<u16>,
    late: bool,
}

impl LateCycles {
    fn update(&mut self, cycle_late_count: u16) {
        self.late = self.seen_count.replace(cycle_late_count).is_some_and(|seen| seen != cycle_late_count);
    }
}

// ---------------------------------------------------------------- окно отставания

/// Сколько значений в окне: текущее и ещё `lag_window_ms` прошлых.
const LAG_WINDOW_SIZE: usize = LAG_WINDOW_MS as usize + 1;

/// Последние значения одной величины (PROT-11).
#[derive(Debug)]
struct LagWindow {
    /// Кольцо: новое значение встаёт на место самого старого.
    values: [f32; LAG_WINDOW_SIZE],
    oldest: usize,
    empty: bool,
    newest: f32,
    /// Крайние значения окна. Спрашивают их несколько раз за цикл, а ищут один.
    lowest: f32,
    highest: f32,
}

impl LagWindow {
    const fn new() -> Self {
        Self { values: [0.0; LAG_WINDOW_SIZE], oldest: 0, empty: true, newest: 0.0, lowest: 0.0, highest: 0.0 }
    }

    /// Добавить значение, самое старое забыть. Первое значение заполняет всё окно: другого прошлого нет.
    fn push(&mut self, value: f32) {
        if self.empty {
            self.values = [value; LAG_WINDOW_SIZE];
            self.empty = false;
        }
        if let Some(oldest) = self.values.get_mut(self.oldest) {
            *oldest = value;
        }
        self.oldest = self.oldest.saturating_add(1) % LAG_WINDOW_SIZE;
        self.newest = value;
        (self.lowest, self.highest) = extremes(&self.values);
    }

    fn newest(&self) -> f32 {
        self.newest
    }

    fn highest(&self) -> f32 {
        self.highest
    }

    fn lowest(&self) -> f32 {
        self.lowest
    }
}

// ---------------------------------------------------------------- колебания

/// Сколько последних изменений направления помним: допустимые и ещё столько же дважды на дрожание самой ручки.
const TURNS_KEPT: usize = OSCILLATION_COUNT as usize * 3;

/// Изменения направления одной величины с заданным размахом (коды 35, 37).
#[derive(Clone, Copy, Debug)]
struct Swings {
    min_swing_pct: f32,
    rising: bool,
    /// Крайнее положение с последнего изменения направления.
    extreme_pct: Option<f32>,
    /// Номера циклов последних изменений направления, новое первым.
    turns: [Option<u32>; TURNS_KEPT],
}

impl Swings {
    const fn new(min_swing_pct: f32) -> Self {
        Self { min_swing_pct, rising: true, extreme_pct: None, turns: [None; TURNS_KEPT] }
    }

    fn update(&mut self, position: f32, cycle: u32) {
        let extreme = self.extreme_pct.unwrap_or(position);
        let went_back = if self.rising { extreme - position } else { position - extreme };
        if went_back > self.min_swing_pct {
            self.rising = !self.rising;
            self.extreme_pct = Some(position);
            self.remember_turn(cycle);
        } else if went_back <= 0.0 {
            self.extreme_pct = Some(position);
        }
    }

    fn remember_turn(&mut self, cycle: u32) {
        self.turns.rotate_right(1);
        if let Some(newest) = self.turns.first_mut() {
            *newest = Some(cycle);
        }
    }

    /// Сколько раз направление изменилось за окно.
    fn turns_in(&self, window_ms: u32, cycle: u32) -> usize {
        // новые стоят первыми: дошли до старого, дальше все ещё старее
        self.turns.iter().flatten().take_while(|turn| cycle.wrapping_sub(**turn) < window_ms).count()
    }
}

/// Колебания по двум датчикам заслонки. Изменения направления задания вычитаем: дрожит рука, а заслонка исправна.
#[derive(Clone, Copy, Debug)]
struct AxisSwings {
    main: Swings,
    backup: Swings,
    setpoint: Swings,
    /// Сколько изменений направления без просьбы задания допустимо за окно.
    allowed_turns: u32,
    window_ms: u32,
}

impl AxisSwings {
    /// Задание считаем с наименьшим размахом: рука у самого порога не должна выглядеть раскачкой.
    const fn new(min_swing_pct: f32, allowed_turns: u32, window_ms: u32) -> Self {
        let still = Swings::new(min_swing_pct);
        Self { main: still, backup: still, setpoint: Swings::new(OSCILLATION_PCT), allowed_turns, window_ms }
    }

    /// Считаем, только пока заслонка обязана следовать заданию. В стартовой проверке она движется без него,
    /// а без моста её закрывает пружина, и она отскакивает от упора.
    /// Принудительное закрытие счёт не обнуляет: крупная раскачка сама его включает.
    fn update(&mut self, inputs: &ProtectionInputs, bridge_drives: bool) {
        if !bridge_drives || !follows_setpoint(inputs.control.mode) {
            *self = Self::new(self.main.min_swing_pct, self.allowed_turns, self.window_ms);
            return;
        }
        self.setpoint.update(inputs.setpoint.setpoint_pct, inputs.cycle);
        if let Some(pct) = inputs.measured.position.main_pct {
            self.main.update(pct, inputs.cycle);
        }
        if let Some(pct) = inputs.measured.position.backup_pct {
            self.backup.update(pct, inputs.cycle);
        }
    }

    /// Условие должно выполниться по каждому достоверному датчику. Заслонка отстаёт, поэтому окно задания длиннее.
    fn too_many(&self, position: &AxisReading, cycle: u32) -> bool {
        let requested = self.setpoint.turns_in(self.window_ms.saturating_add(LAG_WINDOW_MS), cycle);
        let allowed = requested.saturating_add(self.allowed_turns as usize);
        let main_calm = position.main_pct.is_some() && self.main.turns_in(self.window_ms, cycle) <= allowed;
        let backup_calm = position.backup_pct.is_some() && self.backup.turns_in(self.window_ms, cycle) <= allowed;
        !both_sensors_lost(position) && !main_calm && !backup_calm
    }
}

// ---------------------------------------------------------------- повторное включение моста

/// Пауза после того, как мост отключил себя сам, и число замыканий за поездку (PROT-12).
#[derive(Clone, Copy, Debug)]
struct BridgeRetry {
    pause_left_ms: u32,
    cause: BridgeStatus,
    shorts: u32,
}

impl BridgeRetry {
    const fn new() -> Self {
        Self { pause_left_ms: 0, cause: BridgeStatus::Ok, shorts: 0 }
    }

    /// Мост держит своё состояние, пока его не включат снова. Поэтому новым отключением считаем только то,
    /// которое случилось при включённом мосте. Сброс процессора мог случиться от самого замыкания, тогда до сброса
    /// его не видели. Если пауза ещё идёт, это прежнее замыкание (PROT-25).
    fn update(&mut self, status: BridgeStatus, bridge_was_on: bool) {
        let already_known = self.pause_left_ms > 0;
        self.pause_left_ms = self.pause_left_ms.saturating_sub(1);
        let switched_itself_off = matches!(status, BridgeStatus::Overheat | BridgeStatus::Short);
        if already_known || !(bridge_was_on && switched_itself_off) {
            return;
        }
        self.pause_left_ms = BRIDGE_RETRY_PAUSE_MS;
        self.cause = status;
        if status == BridgeStatus::Short {
            self.shorts = self.shorts.saturating_add(1);
        }
    }

    /// Идёт ли пауза после этой причины (коды 41, 42).
    fn paused_after(&self, cause: BridgeStatus) -> bool {
        self.pause_left_ms > 0 && self.cause == cause
    }

    fn save(&self, to: &mut Writer) {
        to.u32(self.pause_left_ms);
        to.bool(self.cause == BridgeStatus::Short);
        to.u32(self.shorts);
    }

    fn load(from: &mut Reader) -> Option<Self> {
        let pause_left_ms = from.u32()?;
        let cause = if from.bool()? { BridgeStatus::Short } else { BridgeStatus::Overheat };
        Some(Self { pause_left_ms, cause, shorts: from.u32()? })
    }
}

// ---------------------------------------------------------------- проверка датчиков на упоре в пути

/// Датчики заслонки были не согласованы, и остался один: он мог ошибаться и раньше (PROT-21).
/// Если неисправный датчик нашла стартовая проверка, оставшийся на упоре уже проверен.
fn only_doubtful_sensor_left(latched_codes: FaultCodes) -> bool {
    let has = |fault| latched_codes.has(Fault::Throttle(fault));
    has(ThrottleFault::SensorsDisagree) && has(ThrottleFault::OneSensorLost) && !has(ThrottleFault::WrongAtStop)
}

/// Мост отключён, заслонку закрывает пружина. На упоре видно, какой датчик ошибается (PROT-20).
#[derive(Clone, Copy, Debug)]
struct StopProbe {
    /// Сколько времени датчики не согласованы, а заслонка открыта больше задания.
    too_open: FaultCounter,
    /// Который цикл проверки идёт. Ноль: проверки нет.
    running_ms: u32,
    /// Ошибившийся датчик исключён до выключения зажигания, поэтому после него второй проверки не бывает.
    result: StopProbeResult,
    /// Сколько раз за поездку на упоре были исправны оба датчика (PROT-24).
    both_good_count: u32,
    /// На упоре не исправен ни один датчик, или исправны оба слишком часто (код 39).
    failed: bool,
}

impl StopProbe {
    const fn new() -> Self {
        Self { too_open: FaultCounter::new(), running_ms: 0, result: StopProbeResult::None, both_good_count: 0, failed: false }
    }

    fn running(&self) -> bool {
        self.running_ms > 0
    }

    fn update(&mut self, position: &AxisReading, disagree_too_open: bool, only_doubtful_left: bool) {
        let too_long = self.too_open.update(disagree_too_open, OVERSHOOT_OFF_TIME_MS, Decay::AtOnce);
        if self.running_ms >= STOP_PROBE_TIME_MS {
            self.finish();
        } else if self.running() || (self.result == StopProbeResult::None && (too_long || only_doubtful_left)) {
            self.running_ms = self.running_ms.saturating_add(1);
        }
        if self.running_ms == STOP_PROBE_TIME_MS {
            self.compare_with_stop(position);
        }
    }

    /// Последний цикл проверки: заслонка уже не отскакивает от упора, а мост ещё отключён (PROT-20).
    /// В следующем цикле измерение уже не верит неисправному датчику, и предел тяги берут по исправному (PROT-22).
    fn compare_with_stop(&mut self, position: &AxisReading) {
        match position.sensors_fit_stop() {
            (false, true) => self.result = StopProbeResult::Faulty(Sensor::Main),
            (true, false) => self.result = StopProbeResult::Faulty(Sensor::Backup),
            (false, false) => self.failed = true,
            (true, true) => {
                self.both_good_count = self.both_good_count.saturating_add(1);
                self.failed = self.both_good_count > STOP_PROBE_MAX;
                self.result = if self.failed { StopProbeResult::None } else { StopProbeResult::BothGood };
            }
        }
    }

    /// Мост снова включают. «Исправны оба» измерение уже учло: новое расхождение начнёт новую проверку.
    fn finish(&mut self) {
        self.running_ms = 0;
        if self.result == StopProbeResult::BothGood {
            self.result = StopProbeResult::None;
        }
    }

    fn save(&self, to: &mut Writer) {
        self.too_open.save(to);
        to.u32(self.running_ms);
        to.u8(match self.result {
            StopProbeResult::None => 0,
            StopProbeResult::Faulty(Sensor::Main) => 1,
            StopProbeResult::Faulty(Sensor::Backup) => 2,
            StopProbeResult::BothGood => 3,
        });
        to.u32(self.both_good_count);
    }

    fn load(from: &mut Reader) -> Option<Self> {
        Some(Self {
            too_open: FaultCounter::load(from)?,
            running_ms: from.u32()?,
            result: match from.u8()? {
                1 => StopProbeResult::Faulty(Sensor::Main),
                2 => StopProbeResult::Faulty(Sensor::Backup),
                3 => StopProbeResult::BothGood,
                _ => StopProbeResult::None,
            },
            both_good_count: from.u32()?,
            failed: false,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// PROT-06: принят запрос калибровки. Замыкания считают заново, а пауза и её причина остаются: мост о запросе не знает.
    #[test]
    fn calibration_restarts_the_count_of_shorts() {
        let mut protection = Protection::blank();
        protection.observer.retry = BridgeRetry { pause_left_ms: 70, cause: BridgeStatus::Short, shorts: 3 };
        protection.start_again_for_calibration();
        let retry = protection.observer.retry;
        assert_eq!((retry.pause_left_ms, retry.cause, retry.shorts), (70, BridgeStatus::Short, 0));
    }
}
