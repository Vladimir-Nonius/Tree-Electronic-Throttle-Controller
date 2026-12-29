//! Безопасность заслонки: измерение, формирование задания, управление, защита (`docs/contract.ru.md`).
//!
//! Раз в миллисекунду главный цикл [`Controller::step`] вызывает функции по порядку:
//!
//! ```text
//! измерение ──► формирование задания ──► управление ──► защита ──► мост
//!     ▲                  ▲                    ▲            │
//!     └──────────────────┴────────────────────┴────────────┘  уровень, коды, время отключения моста: из прошлого цикла
//! ```
//!
//! | файл | дело |
//! |---|---|
//! | `limits` | все числа реестра |
//! | `faults` | таблица неисправностей и счётчик строки |
//! | `measurement` | где заслонка и ручка и можно ли этому верить |
//! | `setpoint` | на сколько открыть заслонку |
//! | `control` | сколько вольт подать на мотор: режим, регулятор, стартовая проверка, обе калибровки |
//! | `protection` | неисправности, уровень реакции, мост |
//! | `fault_records` | записи о неисправностях этой поездки |
//! | `retained` | укладка сохранённого состояния в байты |
//! | `communication` | что узнают компьютер и человек; вызывает его слой платы после команды мосту |
//! | `storage` | паспорта и журнал неисправностей контроллера без питания; вызывает его слой платы |
//! | `board_layer` | правила слоя платы, для которых не нужны выводы и регистры |
//!
//! Команду мосту создаёт только защита (PROT-09). Другой файл собрать её не может, это запрещает компилятор:
//!
//! ```compile_fail,E0451
//! use tetc_core::safety::protection::BridgeCommand;
//! let forged = BridgeCommand { motor_voltage_v: Some(5.0), restart: false };
//! ```
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing,
        clippy::arithmetic_side_effects,
        clippy::unreachable
    )
)]

pub mod board_layer;
pub mod communication;
pub mod control;
pub mod fault_records;
pub mod faults;
pub mod limits;
pub mod measurement;
pub mod protection;
pub mod retained;
pub mod setpoint;
pub mod storage;

#[cfg(test)]
#[path = "../../tests/live_profile/mod.rs"]
mod live_profile;
#[cfg(test)]
mod model_tests;
#[cfg(test)]
#[path = "../../tests/recording/mod.rs"]
mod recording;

use control::Control;
use fault_records::FaultRecords;
use faults::FaultCodes;
use measurement::Measurement;
use protection::{BridgeCommand, Protection, ProtectionInputs};
use retained::{Reader, Writer, checksum};
use setpoint::SetpointGenerator;

// ---------------------------------------------------------------- вход от слоя платы

/// Что мост говорит о себе.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeStatus {
    Ok,
    Overheat,
    Short,
    Open,
    Undervoltage,
}

/// Событие старта, действует один цикл. Первое включение видно по состоянию паспорта `Missing`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StartKind {
    None,
    Ignition,
    Reset,
}

/// Команда человека, действует один цикл. «Стоп» передаёт только слой платы стенда.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HumanCommand {
    None,
    Stop,
    CalibrateThrottle,
    CalibrateGrip,
}

/// Состояние паспорта в энергонезависимой памяти.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileStatus {
    Ok,
    OneCopyDamaged,
    BothCopiesDamaged,
    Missing,
}

/// Что показала проверка программы. Оперативную память и частоту процессора добавит новая плата.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SelfTestStatus {
    Ok,
    /// Контрольная сумма программы неверна.
    ProgramDamaged,
}

/// Показания одного датчика на двух упорах.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorEnds {
    pub closed_raw: u16,
    pub open_raw: u16,
}

impl SensorEnds {
    /// Показания, которые измерила калибровка, до целого.
    fn measured(closed: f32, open: f32) -> Self {
        Self { closed_raw: (closed + 0.5) as u16, open_raw: (open + 0.5) as u16 }
    }

    /// Положение, % хода, по показанию (MEAS-01). Показания датчика могут и убывать.
    pub fn position_pct(&self, reading: f32) -> f32 {
        let closed = f32::from(self.closed_raw);
        (reading - closed) / (f32::from(self.open_raw) - closed) * 100.0
    }
}

/// Паспорт ручки газа.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GripProfile {
    pub sensor_1: SensorEnds,
    pub sensor_2: SensorEnds,
    /// Номер основного датчика, 1 или 2.
    pub main_sensor: u8,
}

/// Точек в таблице пружины: от 0 до 100 % хода через 2,5 %.
pub const TRAVEL_POINTS: usize = 41;
/// Точек в таблице магнитов мотора: на один период.
pub const COGGING_POINTS: usize = 16;

/// Физический паспорт заслонки: всё, что измерила калибровка. Рядом с именем стоит буква из главы «Регулятор».
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrottleProfile {
    pub sensor_1: SensorEnds,
    pub sensor_2: SensorEnds,
    /// Номер основного датчика, 1 или 2.
    pub main_sensor: u8,
    /// x_0: положение покоя, % хода.
    pub rest_pct: f32,
    /// За сколько одна пружина закрывает заслонку со 100 %.
    pub spring_closing_time_ms: f32,
    /// H: сколько вольт уравновешивает пружину.
    pub spring_v: [f32; TRAVEL_POINTS],
    /// F: сколько вольт преодолевает трение, одно на весь ход.
    pub friction_avg_v: f32,
    /// J: инерция, В·с²/%.
    pub inertia: f32,
    /// D: напряжение, которое мотор создаёт при вращении, В·с/%.
    pub back_emf: f32,
    /// B: вязкое трение, В·с/%.
    pub viscosity: f32,
    /// τ: от изменения напряжения до изменения момента.
    pub motor_delay_ms: f32,
    /// λ: период магнитов мотора, % хода. Ноль означает «не измерены».
    pub cogging_period_pct: f32,
    /// C: сколько вольт уравновешивает магниты.
    pub cogging_v: [f32; COGGING_POINTS],
    /// R: сопротивление цепи мотора, Ом.
    pub motor_resistance_ohm: f32,
}

/// Всё, что слой платы передаёт за один цикл. Имена как в реестре.
#[derive(Clone, Copy, Debug)]
pub struct Inputs<'a> {
    pub throttle_raw_1: u16,
    pub throttle_raw_2: u16,
    pub grip_raw_1: u16,
    pub grip_raw_2: u16,
    pub throttle_supply_v: f32,
    pub grip_supply_1_v: f32,
    pub grip_supply_2_v: f32,
    pub supply_v: f32,
    pub bridge_status: BridgeStatus,
    pub engine_rpm: f32,
    /// Возраст данных ЭБУ, мс.
    pub ecu_age_ms: u32,
    pub add_request_pct: f32,
    pub start_kind: StartKind,
    pub ignition_on: bool,
    pub human_command: HumanCommand,
    /// Положение, которое просит компьютер вместо ручки. Передаёт только слой платы стенда (BRD-04).
    pub computer_request_pct: Option<f32>,
    /// Ссылка: копировать больше сотни чисел каждую миллисекунду незачем.
    pub throttle_profile: &'a ThrottleProfile,
    pub grip_profile: Option<GripProfile>,
    pub throttle_profile_status: ProfileStatus,
    pub grip_profile_status: ProfileStatus,
    pub reset_count: u8,
    /// Сколько циклов с запуска процессора не закончились вовремя. После 65 535 счёт идёт с нуля.
    pub cycle_late_count: u16,
    pub self_test_status: SelfTestStatus,
    /// Номер вопроса аппаратного контроля, 0…15.
    pub monitor_question: u8,
}

// ---------------------------------------------------------------- что передают друг другу функции

/// Положение оси, заслонки или ручки, % хода.
///
/// `main_pct` и `backup_pct`: положение по основному и по аварийному датчику. `None` означает «недостоверно в этом цикле».
/// `pct`: положение оси, последнее достоверное. `None` означает, что достоверного положения ещё не было.
/// `valid`: можно ли верить `pct`.
/// `measured_now`: `pct` получено по показанию этого цикла, а не осталось от прошлого.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxisReading {
    pub main_pct: Option<f32>,
    pub backup_pct: Option<f32>,
    pub pct: Option<f32>,
    pub valid: bool,
    pub measured_now: bool,
}

impl AxisReading {
    /// Есть достоверный датчик, и по каждому достоверному датчику условие выполнено (коды 31, 32).
    pub fn every_valid_sensor(&self, condition: impl Fn(f32) -> bool) -> bool {
        match (self.main_pct, self.backup_pct) {
            (Some(main), Some(backup)) => condition(main) && condition(backup),
            (Some(only), None) | (None, Some(only)) => condition(only),
            (None, None) => false,
        }
    }

    /// Заслонка на упоре «закрыто»: соответствуют ли паспорту основной и аварийный датчик. Пропавший не соответствует (PROT-20).
    pub fn sensors_fit_stop(&self) -> (bool, bool) {
        let fits = |sensor: Option<f32>| sensor.is_some_and(|position| position.abs() <= limits::STOP_TOLERANCE_PCT);
        (fits(self.main_pct), fits(self.backup_pct))
    }
}

/// Ноль ручки газа.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GripZeroStatus {
    /// Принят.
    Accepted,
    /// Ручка была вне допуска, ждём отпускания.
    WaitingRelease,
}

/// Выход измерения.
#[derive(Clone, Copy, Debug)]
pub struct Measured<'a> {
    /// Заслонка.
    pub position: AxisReading,
    /// Ручка газа.
    pub grip: AxisReading,
    /// Датчики проснулись после включения зажигания, или ждать их больше не нужно.
    pub sensors_ready: bool,
    pub grip_zero_status: GripZeroStatus,
    pub throttle_supply_v: f32,
    pub grip_supply_1_v: f32,
    pub grip_supply_2_v: f32,
    pub supply_v: f32,
    pub supply_valid: bool,
    pub bridge_status: BridgeStatus,
    pub engine_rpm: f32,
    pub engine_rpm_valid: bool,
    pub add_request_pct: f32,
    pub request_valid: bool,
    pub start_kind: StartKind,
    pub ignition_on: bool,
    pub human_command: HumanCommand,
    pub throttle_profile: &'a ThrottleProfile,
    /// Нужен только записи о неисправности: какой из датчиков ручки основной.
    pub grip_profile: Option<GripProfile>,
    pub throttle_profile_status: ProfileStatus,
    pub grip_profile_status: ProfileStatus,
    /// Показания датчиков заслонки и ручки с поправкой на питание. Нужны калибровкам и записи о неисправности (MEAS-02).
    pub throttle_raw_1: u16,
    pub throttle_raw_2: u16,
    pub grip_raw_1: u16,
    pub grip_raw_2: u16,
    pub flow_mark_1: u32,
}

impl Measured<'_> {
    /// Двигатель точно неподвижен: обороты достоверны и равны нулю (STRT-08, код 44).
    pub fn engine_stopped(&self) -> bool {
        engine_stopped(self.engine_rpm, self.engine_rpm_valid)
    }

    /// Обороты достоверны и почти нулевые: калибровать можно (CAL-02, CAL-10).
    pub fn calibration_allowed(&self) -> bool {
        self.engine_rpm_valid && self.engine_rpm <= limits::CALIBRATION_MAX_RPM
    }

    /// Человек в этом цикле запросил калибровку, и запрос принят. Ответ: её режим. Управление и защита спрашивают одинаково.
    pub fn accepted_calibration(&self) -> Option<Mode> {
        let calibration = match self.human_command {
            HumanCommand::CalibrateThrottle => Mode::ThrottleCalibration,
            HumanCommand::CalibrateGrip => Mode::GripCalibration,
            HumanCommand::None | HumanCommand::Stop => return None,
        };
        self.calibration_allowed().then_some(calibration)
    }
}

/// Напряжение сети, по которому управление считает вольты, а слой платы долю периода ШИМ (BRD-08).
fn supply_in_use(supply_v: f32, supply_valid: bool) -> f32 {
    if supply_valid { supply_v } else { limits::SUPPLY_DEFAULT_V }
}

/// Наименьшее и наибольшее из значений, не число пропускаем.
///
/// Сравнения вместо `f32::min` и `f32::max`: у процессора таких команд нет, на каждое число он вызывал бы функцию.
fn extremes(values: &[f32]) -> (f32, f32) {
    let (mut lowest, mut highest) = (f32::INFINITY, f32::NEG_INFINITY);
    for value in values {
        if *value < lowest {
            lowest = *value;
        }
        if *value > highest {
            highest = *value;
        }
    }
    (lowest, highest)
}

/// Обороты достоверны и равны нулю.
fn engine_stopped(engine_rpm: f32, engine_rpm_valid: bool) -> bool {
    engine_rpm_valid && engine_rpm <= 0.0
}

/// Выход формирования задания.
#[derive(Clone, Copy, Debug)]
pub struct Setpoint {
    pub setpoint_pct: f32,
    pub flow_mark_2: u32,
}

/// Режим управления, один из семи.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Off,
    StartCheck,
    Normal,
    ForcedClosing,
    OpenLoopClosing,
    ThrottleCalibration,
    GripCalibration,
}

/// Один из двух датчиков оси.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sensor {
    Main,
    Backup,
}

/// Результат проверки датчиков заслонки на упоре в пути (PROT-22).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StopProbeResult {
    #[default]
    None,
    /// Этот датчик ошибся. Действует до выключения зажигания.
    Faulty(Sensor),
    /// Ошибка исчезла, исправны оба. Действует один цикл (PROT-23).
    BothGood,
}

/// Что нашла стартовая проверка. Причины, а не уровень реакции (STRT-11).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StartCheckResult {
    /// На упоре один датчик не соответствует паспорту, другой соответствует.
    pub faulty_sensor: Option<Sensor>,
    /// На упоре паспорту не соответствуют оба датчика.
    pub stops_shifted: bool,
    /// Заслонка медленная или движется не на полный ход.
    pub travel_incomplete: bool,
    /// Пружина закрывает заслонку дольше `spring_closing_max_ms`.
    pub spring_slow: bool,
    /// Заслонка не движется или движется в обратную сторону.
    pub motor_failed: bool,
}

/// Ход калибровки. «Принята» и «не принята» действуют один цикл.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum CalibrationStatus {
    #[default]
    None,
    /// Идёт: номер шага калибровки заслонки или этапа калибровки ручки (GCAL-07).
    Running {
        step: u8,
    },
    Accepted,
    Rejected(Rejection),
}

impl CalibrationStatus {
    /// Номер шага, пока калибровка идёт. В остальное время ноль.
    pub fn step(self) -> u8 {
        if let Self::Running { step } = self { step } else { 0 }
    }
}

/// Почему результат калибровки не приняли: причина, измеренное число и предел, который оно нарушило (CAL-15).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rejection {
    pub reason: CalibrationReason,
    pub measured: f32,
    pub limit: f32,
}

/// Причины главы «Калибровка», рядом единица измеренного числа. Номер причины хранит запись о неисправности:
/// изменять номера нельзя, новую причину дописывают в конец.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationReason {
    /// Заслонка не сдвинулась или не дошла до упора, В.
    ThrottleStuck = 1,
    /// Заслонку открывает отрицательное напряжение, В.
    MotorReversed = 2,
    /// Показание датчика вне пределов, доля шкалы.
    SensorOutOfRange = 3,
    /// Показание датчика почти не изменилось, доля шкалы.
    SensorTravelSmall = 4,
    /// Без напряжения заслонка приоткрыта, % хода.
    RestPositionOpen = 5,
    /// Пружина закрывает заслонку слишком долго или слишком быстро, мс.
    SpringTimeWrong = 6,
    /// Мало измеренных точек хода или уравнений. Ноль: уравнений хватило, но решения у них нет.
    NotEnoughData = 7,
    /// Числа первой серии не подтвердились на второй, или трение медленного прохода неровное, В.
    VoltageErrorLarge = 8,
    /// Две серии дали разные числа, доля.
    SeriesDiffer = 9,
    /// Задержка мотора слишком велика, мс.
    MotorDelayLong = 10,
    /// Ручку два раза открыли по-разному, % хода ручки.
    GripOpeningsDiffer = 11,
    /// Напряжение сети низкое или недостоверно, В.
    SupplyLow = 12,
    /// Появились обороты, об/мин.
    EngineTurns = 13,
    /// Обороты недостоверны: ЭБУ не отвечает. Измеренного числа нет, поэтому оно и предел равны нулю.
    EngineUnknown = 14,
    /// Защита нашла неисправность, её код.
    FaultFound = 15,
    /// Вышло время, мс.
    TimeIsUp = 16,
}

/// Выход управления.
#[derive(Clone, Copy, Debug)]
pub struct ControlOutput {
    pub mode: Mode,
    /// Напряжение, которое требует режим, до ограничения.
    pub motor_voltage_request_v: f32,
    /// То же после ограничения. Не число означает ошибку вычислений (CTRL-22).
    pub motor_voltage_v: f32,
    pub bridge_off_request: bool,
    pub start_check_result: StartCheckResult,
    /// Поправка силы мотора дошла до своей границы.
    pub gain_at_limit: bool,
    pub calibration_status: CalibrationStatus,
    /// Новый паспорт в том цикле, в котором калибровка принята.
    pub new_throttle_profile: Option<ThrottleProfile>,
    pub new_grip_profile: Option<GripProfile>,
    pub flow_mark_3: u32,
}

/// Состояние линий связи (IND-04).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CommStatus {
    /// Компьютер подключён, а кадр не поместился в очередь: он не принимает данные.
    pub usb_lost: bool,
}

/// Что функции узнают из прошлого цикла.
#[derive(Clone, Copy, Debug)]
pub struct Previous {
    pub reaction_level: u8,
    pub fault_codes: FaultCodes,
    pub bridge_off_ms: u32,
    pub mode: Mode,
    pub start_check_result: StartCheckResult,
    pub stop_probe_result: StopProbeResult,
    pub comm_status: CommStatus,
}

impl Previous {
    /// Прошлого нет: уровень 0, кодов нет, мост был отключён долго (PROT-18, STRT-06).
    fn unknown() -> Self {
        Self {
            reaction_level: 0,
            fault_codes: FaultCodes::default(),
            bridge_off_ms: protection::BRIDGE_OFF_LONG_MS,
            mode: Mode::Off,
            start_check_result: StartCheckResult::default(),
            stop_probe_result: StopProbeResult::None,
            comm_status: CommStatus::default(),
        }
    }
}

/// Метка выполнения: номер цикла × 4 + номер функции (CPU-04).
pub fn flow_mark(cycle: u32, function: u32) -> u32 {
    cycle.wrapping_mul(4).wrapping_add(function)
}

// ---------------------------------------------------------------- главный цикл

/// Всё, что контроллер отдаёт за один цикл.
#[derive(Debug)]
pub struct Outputs {
    pub cycle: u32,
    pub bridge_command: BridgeCommand,
    pub motor_voltage_request_v: f32,
    pub mode: Mode,
    /// Положение заслонки, которому верит контроллер. `None`: достоверного положения ещё не было.
    pub position_pct: Option<f32>,
    pub setpoint_pct: f32,
    pub reaction_level: u8,
    pub rpm_limit_request: bool,
    /// Ответ аппаратному контролю. `None`: в этом цикле выполнены не все функции.
    pub monitor_answer: Option<u32>,
    pub fault_codes: FaultCodes,
    pub bridge_off_ms: u32,
    pub calibration_status: CalibrationStatus,
    /// Новый паспорт: слой платы сохраняет его, действует он со следующего старта.
    pub new_throttle_profile: Option<ThrottleProfile>,
    pub new_grip_profile: Option<GripProfile>,
}

/// Размер сохранённого состояния, байт.
pub const RETAINED_SIZE: usize = 273;

/// Четыре функции архитектуры. Пятую, индикацию и связь, слой платы вызывает после команды мосту. Состояние каждой видит
/// только она сама.
#[derive(Debug)]
pub struct Controller {
    cycle: u32,
    measurement: Measurement,
    setpoint: SetpointGenerator,
    control: Control,
    protection: Protection,
    previous: Previous,
}

impl Controller {
    /// Новый контроллер. Повреждённое сохранённое состояние не использует (STRT-05, STRT-06).
    pub fn new(retained: Option<&[u8]>) -> Self {
        let mut controller = Self::blank();
        if let Some(bytes) = retained {
            controller.restore(bytes);
        }
        controller
    }

    /// Контроллер без прошлого (STRT-06).
    fn blank() -> Self {
        Self {
            cycle: 0,
            measurement: Measurement::blank(),
            setpoint: SetpointGenerator::blank(),
            control: Control::blank(),
            protection: Protection::blank(),
            previous: Previous::unknown(),
        }
    }

    /// Один цикл управления: функции по порядку, защита один раз и последней (PROT-01).
    pub fn step(&mut self, inputs: &Inputs) -> Outputs {
        self.cycle = self.cycle.wrapping_add(1);
        if inputs.start_kind == StartKind::Ignition {
            self.previous = Previous::unknown();
        }
        let measured = self.measurement.step(self.cycle, inputs, &self.previous);
        let setpoint = self.setpoint.step(self.cycle, &measured, &self.previous);
        let control = self.control.step(self.cycle, &measured, &setpoint, &self.previous);
        let verdict = self.protection.step(&ProtectionInputs {
            cycle: self.cycle,
            measured: &measured,
            setpoint: &setpoint,
            control: &control,
            reset_count: inputs.reset_count,
            cycle_late_count: inputs.cycle_late_count,
            self_test_status: inputs.self_test_status,
            monitor_question: inputs.monitor_question,
            comm_status: self.previous.comm_status,
        });
        self.previous = Previous {
            reaction_level: verdict.reaction_level,
            fault_codes: verdict.fault_codes,
            bridge_off_ms: verdict.bridge_off_ms,
            mode: control.mode,
            start_check_result: control.start_check_result,
            stop_probe_result: verdict.stop_probe_result,
            comm_status: self.previous.comm_status,
        };
        Outputs {
            cycle: self.cycle,
            bridge_command: verdict.bridge_command,
            motor_voltage_request_v: control.motor_voltage_request_v,
            mode: control.mode,
            position_pct: measured.position.pct,
            setpoint_pct: setpoint.setpoint_pct,
            reaction_level: verdict.reaction_level,
            rpm_limit_request: verdict.rpm_limit_request,
            monitor_answer: verdict.monitor_answer,
            fault_codes: verdict.fault_codes,
            bridge_off_ms: verdict.bridge_off_ms,
            calibration_status: control.calibration_status,
            new_throttle_profile: control.new_throttle_profile,
            new_grip_profile: control.new_grip_profile,
        }
    }

    /// Записи о неисправностях этой поездки (STOR-08).
    pub fn fault_records(&self) -> &FaultRecords {
        self.protection.fault_records()
    }

    /// Вернуть записи этой поездки после сброса в пути (STOR-19).
    pub fn restore_fault_records(&mut self, fault_records: FaultRecords) {
        self.protection.restore_fault_records(fault_records);
    }

    /// Состояние линий, которое сообщила индикация и связь. Защита учтёт его в следующем цикле (IND-04).
    pub fn note_comm_status(&mut self, comm_status: CommStatus) {
        self.previous.comm_status = comm_status;
    }

    /// Состояние для памяти, которую сброс не стирает (STRT-05). Последние четыре байта: контрольная сумма.
    pub fn retained(&self) -> [u8; RETAINED_SIZE] {
        let mut bytes = [0; RETAINED_SIZE];
        if let Some((body, sum)) = bytes.split_last_chunk_mut::<4>() {
            self.save(&mut Writer::new(body));
            *sum = checksum(body).to_le_bytes();
        }
        bytes
    }

    fn save(&self, to: &mut Writer) {
        self.measurement.save(to);
        self.setpoint.save(to);
        self.control.save(to);
        self.protection.save(to);
    }

    /// Восстановить состояние, если контрольная сумма верна (STRT-06). Изменяют этот же контроллер: память калибровок велика,
    /// второй контроллер в стеке платы не поместился бы. `None`: состояние повреждено, контроллер прежний.
    fn restore(&mut self, bytes: &[u8]) -> Option<()> {
        let (body, sum) = bytes.split_last_chunk::<4>()?;
        if bytes.len() != RETAINED_SIZE || checksum(body) != u32::from_le_bytes(*sum) {
            return None;
        }
        let from = &mut Reader::new(body);
        let measurement = Measurement::load(from)?;
        let setpoint = SetpointGenerator::load(from)?;
        let control = Control::load(from)?;
        let protection = Protection::load(from)?;
        self.previous = Previous {
            reaction_level: protection.latched_level(),
            fault_codes: protection.latched_codes(),
            bridge_off_ms: protection.bridge_off_ms(),
            mode: Mode::Off,
            start_check_result: StartCheckResult::default(),
            stop_probe_result: protection.stop_probe_result(),
            comm_status: CommStatus::default(),
        };
        (self.measurement, self.setpoint, self.protection) = (measurement, setpoint, protection);
        self.control.remember(control);
        Some(())
    }
}
