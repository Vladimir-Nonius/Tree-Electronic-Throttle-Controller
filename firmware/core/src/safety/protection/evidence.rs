//! Что записать вместе с кодом: измеренное число, предел и уточнение (STOR-10).
//!
//! Строки те же, что в таблице «Что записывают вместе с кодом», `docs/faults.ru.md`. На поведение защиты этот файл не
//! влияет: число спрашивают один раз, когда код уже действует. Общей ветки `_` нет намеренно, как и в условиях.
use super::*;

/// Число, предел и уточнение.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Evidence {
    pub(super) measured: Option<f32>,
    pub(super) limit: Option<f32>,
    pub(super) detail: u8,
}

impl Evidence {
    /// Код говорит всё сам.
    const NONE: Self = Self { measured: None, limit: None, detail: 0 };

    fn new(measured: f32, limit: f32) -> Self {
        Self { measured: Some(measured), limit: Some(limit), detail: 0 }
    }

    /// Предела у программы нет: решил сам мост.
    fn without_limit(measured: f32) -> Self {
        Self { measured: Some(measured), ..Self::NONE }
    }

    /// Числа нет, есть только уточнение.
    fn only_detail(detail: u8) -> Self {
        Self { detail, ..Self::NONE }
    }
}

impl Observer {
    /// Число и предел для неисправности, которая началась в этом цикле.
    pub(super) fn evidence(&self, fault: Fault, inputs: &ProtectionInputs) -> Evidence {
        match fault {
            Fault::Grip(fault) => grip_evidence(fault, inputs.measured),
            Fault::Throttle(fault) => self.throttle_evidence(fault, inputs),
            Fault::Motion(fault) => self.motion_evidence(fault, inputs),
            Fault::Bridge(fault) => self.bridge_evidence(fault, inputs),
            Fault::Start(fault) => start_evidence(fault, inputs.measured),
            Fault::Program(fault) => program_evidence(fault, inputs),
            Fault::Link(LinkFault::EcuDataOld | LinkFault::UsbDataLost) => Evidence::NONE,
            Fault::Calibration(fault) => calibration_evidence(fault, inputs),
        }
    }

    fn throttle_evidence(&self, fault: ThrottleFault, inputs: &ProtectionInputs) -> Evidence {
        let (measured, position) = (inputs.measured, &inputs.measured.position);
        // калибровка паспорту не верит: основным она временно считает датчик 1 (MEAS-35)
        let calibration = inputs.control.mode == Mode::ThrottleCalibration;
        let main_sensor = if calibration { 1 } else { measured.throttle_profile.main_sensor };
        let supply_v = measured.throttle_supply_v;
        let readings = [(measured.throttle_raw_1, supply_v), (measured.throttle_raw_2, supply_v)];
        match fault {
            ThrottleFault::OneSensorLost | ThrottleFault::BothSensorsLost => lost_sensor(position, main_sensor, readings),
            ThrottleFault::SensorsDisagree => disagreement(position, MISMATCH_SLOW_PCT),
            ThrottleFault::SupplyOutOfRange => wrong_supply(supply_v),
            ThrottleFault::WrongAtStop => match inputs.control.start_check_result.faulty_sensor {
                Some(sensor) => {
                    let (measured, detail) = match sensor {
                        Sensor::Main => (position.main_pct, main_sensor),
                        Sensor::Backup => (position.backup_pct, other_sensor(main_sensor)),
                    };
                    Evidence { measured, limit: Some(STOP_TOLERANCE_PCT), detail }
                }
                None => Evidence::NONE,
            },
            ThrottleFault::OnlySensorStuck => self.too_closed_by(position, SINGLE_STUCK_PCT),
        }
    }

    fn motion_evidence(&self, fault: MotionFault, inputs: &ProtectionInputs) -> Evidence {
        let position = &inputs.measured.position;
        match fault {
            MotionFault::OpenTooFar | MotionFault::OpenTooFarTooLong => {
                let highest = self.setpoints.highest();
                Evidence { measured: smallest(position, |pct| pct - highest), limit: Some(OVERSHOOT_PCT), detail: 0 }
            }
            MotionFault::SetpointAboveGrip => {
                Evidence::new(inputs.setpoint.setpoint_pct - self.grips.highest(), OPEN_OVER_GRIP_FAULT_PCT)
            }
            MotionFault::BelowSetpoint => {
                Evidence { measured: position.pct.map(|pct| self.setpoints.lowest() - pct), limit: Some(STUCK_PCT), detail: 0 }
            }
            MotionFault::SmallOscillation => self.small_swings.evidence(position, inputs.cycle),
            MotionFault::LargeOscillation => self.large_swings.evidence(position, inputs.cycle),
            MotionFault::GainAtLimit | MotionFault::StopProbeRunning => Evidence::NONE,
            MotionFault::StopProbeFailed => self.stop_probe.evidence(position),
        }
    }

    fn bridge_evidence(&self, fault: BridgeFault, inputs: &ProtectionInputs) -> Evidence {
        let supply_v = inputs.measured.supply_v;
        match fault {
            BridgeFault::Overheat | BridgeFault::Short | BridgeFault::Undervoltage | BridgeFault::MotorOpen => {
                Evidence::without_limit(supply_v)
            }
            BridgeFault::TooManyShorts => Evidence::new(self.retry.shorts as f32, BRIDGE_RETRY_MAX as f32),
            BridgeFault::SupplyTooLow => Evidence::new(supply_v, SUPPLY_MIN_V),
            BridgeFault::SupplyBelowRequest => Evidence::new(inputs.control.motor_voltage_request_v.abs(), supply_v),
        }
    }

    /// На сколько заслонка не доходит до наименьшего задания, меньшее из двух датчиков.
    fn too_closed_by(&self, position: &AxisReading, limit_pct: f32) -> Evidence {
        let lowest = self.setpoints.lowest();
        Evidence { measured: smallest(position, |pct| lowest - pct), limit: Some(limit_pct), detail: 0 }
    }
}

impl AxisSwings {
    /// Сколько раз заслонка изменила направление сверх задания, меньшее из двух датчиков.
    fn evidence(&self, position: &AxisReading, cycle: u32) -> Evidence {
        let requested = self.setpoint.turns_in(self.window_ms.saturating_add(LAG_WINDOW_MS), cycle);
        let extra = |swings: &Swings| swings.turns_in(self.window_ms, cycle).saturating_sub(requested) as f32;
        let sensors = AxisReading {
            main_pct: position.main_pct.map(|_| extra(&self.main)),
            backup_pct: position.backup_pct.map(|_| extra(&self.backup)),
            ..AxisReading::default()
        };
        Evidence { measured: smallest(&sensors, |turns| turns), limit: Some(self.allowed_turns as f32), detail: 0 }
    }
}

impl StopProbe {
    /// Либо на упоре ошибаются оба датчика, либо оба слишком часто оказывались исправны.
    fn evidence(&self, position: &AxisReading) -> Evidence {
        if self.both_good_count > STOP_PROBE_MAX {
            return Evidence::new(self.both_good_count as f32, STOP_PROBE_MAX as f32);
        }
        let wrong = |pct: &f32| pct.abs() > STOP_TOLERANCE_PCT;
        let measured = position.main_pct.filter(wrong).or(position.backup_pct.filter(wrong));
        Evidence { measured, limit: Some(STOP_TOLERANCE_PCT), detail: 0 }
    }
}

fn grip_evidence(fault: GripFault, measured: &Measured) -> Evidence {
    let grip = &measured.grip;
    let (supply_1, supply_2) = (measured.grip_supply_1_v, measured.grip_supply_2_v);
    match fault {
        GripFault::OneSensorLost | GripFault::BothSensorsLost => {
            let main_sensor = measured.grip_profile.map_or(1, |profile| profile.main_sensor);
            lost_sensor(grip, main_sensor, [(measured.grip_raw_1, supply_1), (measured.grip_raw_2, supply_2)])
        }
        GripFault::SensorsDisagree => disagreement(grip, GRIP_MISMATCH_PCT),
        GripFault::SupplyOutOfRange if sensor_supply_ok(supply_1) => Evidence { detail: 2, ..wrong_supply(supply_2) },
        GripFault::SupplyOutOfRange => Evidence { detail: 1, ..wrong_supply(supply_1) },
        GripFault::OpenAtStart => Evidence { measured: grip.pct, limit: Some(GRIP_ZERO_TOLERANCE_PCT), detail: 0 },
    }
}

/// Стартовая проверка нашла неисправность в этом же цикле, поэтому заслонка ещё там, где её нашли.
fn start_evidence(fault: StartFault, measured: &Measured) -> Evidence {
    match fault {
        StartFault::ProfileMissing => Evidence::only_detail(which_profile(measured, ProfileStatus::Missing)),
        StartFault::ProfileCopyDamaged => Evidence::only_detail(which_profile(measured, ProfileStatus::OneCopyDamaged)),
        StartFault::ThrottleProfileLost | StartFault::GripProfileLost => Evidence::NONE,
        StartFault::TravelOrStops | StartFault::MotorFailed | StartFault::SpringSlow => {
            Evidence { measured: measured.position.pct, limit: Some(STOP_TOLERANCE_PCT), detail: 0 }
        }
    }
}

fn program_evidence(fault: ProgramFault, inputs: &ProtectionInputs) -> Evidence {
    match fault {
        ProgramFault::TooManyResets => Evidence::new(f32::from(inputs.reset_count), RESET_COUNT_LIMIT as f32),
        ProgramFault::FlowMarkMissing => Evidence::only_detail(function_without_mark(inputs)),
        ProgramFault::Reset | ProgramFault::VoltageNotNumber | ProgramFault::CycleLate | ProgramFault::ProgramDamaged => {
            Evidence::NONE
        }
    }
}

fn calibration_evidence(fault: CalibrationFault, inputs: &ProtectionInputs) -> Evidence {
    match fault {
        CalibrationFault::EngineRunning => Evidence {
            measured: inputs.measured.engine_rpm_valid.then_some(inputs.measured.engine_rpm),
            limit: Some(CALIBRATION_MAX_RPM),
            detail: 0,
        },
        CalibrationFault::ResultRejected => match inputs.control.calibration_status {
            CalibrationStatus::Rejected(rejection) => {
                Evidence { detail: rejection.reason as u8, ..Evidence::new(rejection.measured, rejection.limit) }
            }
            CalibrationStatus::None | CalibrationStatus::Running { .. } | CalibrationStatus::Accepted => Evidence::NONE,
        },
    }
}

/// Показание недостоверного датчика, доля шкалы, и его номер. Недостоверны оба: берём основной.
/// Показание в пределах: датчик исключила проверка, предела нет.
fn lost_sensor(axis: &AxisReading, main_sensor: u8, readings: [(u16, f32); 2]) -> Evidence {
    let detail = if axis.main_pct.is_none() { main_sensor } else { other_sensor(main_sensor) };
    let [reading_1, reading_2] = readings;
    let (corrected, supply_v) = if detail == 2 { reading_2 } else { reading_1 };
    let share = reading_share(corrected, supply_v);
    let limit = [(share < RAW_MIN_SHARE, RAW_MIN_SHARE), (share > RAW_MAX_SHARE, RAW_MAX_SHARE)];
    let limit = limit.into_iter().find_map(|(broken, limit)| broken.then_some(limit));
    Evidence { measured: Some(share), limit, detail }
}

/// Показание без поправки на питание: именно его измерение сравнивает с пределами (MEAS-03).
fn reading_share(corrected: u16, supply_v: f32) -> f32 {
    let correction = if sensor_supply_ok(supply_v) { SENSOR_SUPPLY_NOMINAL_V / supply_v } else { 1.0 };
    f32::from(corrected) / correction / RAW_FULL_SCALE
}

fn other_sensor(sensor: u8) -> u8 {
    if sensor == 2 { 1 } else { 2 }
}

fn disagreement(axis: &AxisReading, limit_pct: f32) -> Evidence {
    let difference = axis.main_pct.zip(axis.backup_pct).map(|(main, backup)| (main - backup).abs());
    Evidence { measured: difference, limit: Some(limit_pct), detail: 0 }
}

fn wrong_supply(supply_v: f32) -> Evidence {
    Evidence::new(supply_v, if supply_v > SENSOR_SUPPLY_MAX_V { SENSOR_SUPPLY_MAX_V } else { SENSOR_SUPPLY_MIN_V })
}

/// Условие нарушено по каждому достоверному датчику, поэтому и меньшее из двух чисел нарушает предел.
fn smallest(axis: &AxisReading, number: impl Fn(f32) -> f32) -> Option<f32> {
    [axis.main_pct, axis.backup_pct].into_iter().flatten().map(number).reduce(f32::min)
}

/// Паспорт в этом состоянии: 1 заслонки, 2 ручки, 3 оба.
fn which_profile(measured: &Measured, status: ProfileStatus) -> u8 {
    u8::from(measured.throttle_profile_status == status) | (u8::from(measured.grip_profile_status == status) << 1)
}

/// Номер первой функции, которая не поставила метку.
fn function_without_mark(inputs: &ProtectionInputs) -> u8 {
    let marks = [(1, inputs.measured.flow_mark_1), (2, inputs.setpoint.flow_mark_2), (3, inputs.control.flow_mark_3)];
    marks
        .into_iter()
        .find(|(function, mark)| *mark != flow_mark(inputs.cycle, u32::from(*function)))
        .map_or(0, |(function, _)| function)
}
