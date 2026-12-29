//! Измерение: что происходит на самом деле и можно ли этому верить.
//!
//! Неисправности здесь не назначают. Измерение только решает, достоверно ли значение.
use super::faults::{Decay, FaultCounter};
use super::limits::*;
use super::retained::{Reader, Writer};
use super::{
    AxisReading, GripZeroStatus, Inputs, Measured, Mode, Previous, ProfileStatus, Sensor, SensorEnds, StartKind, StopProbeResult,
    engine_stopped, flow_mark,
};

/// Измерение и его память.
#[derive(Debug)]
pub struct Measurement {
    throttle: Axis,
    grip: Axis,
    grip_zero: GripZero,
    grip_check: GripCheck,
    supplies: SupplyCorrections,
    /// Датчики проснулись, или ждать их больше не нужно.
    sensors_ready: bool,
    /// Сколько времени ждём.
    waited_ms: u32,
    ignition_off_ms: u32,
}

impl Measurement {
    /// Без сохранённого состояния: ноль ручки из паспорта (MEAS-25). Датчики не ждём: питание у них не пропадало.
    pub fn blank() -> Self {
        Self {
            throttle: Axis::new(),
            grip: Axis::new(),
            grip_zero: GripZero::from_profile(),
            grip_check: GripCheck::new(),
            supplies: SupplyCorrections::new(),
            sensors_ready: true,
            waited_ms: 0,
            ignition_off_ms: 0,
        }
    }

    /// Зажигание включили: датчики ждём, верим им снова, ноль ручки определяем заново (MEAS-06, MEAS-13, MEAS-32).
    fn new_ride() -> Self {
        Self { grip_zero: GripZero::not_taken(), sensors_ready: false, ..Self::blank() }
    }

    /// Один цикл измерения.
    pub fn step<'a>(&mut self, cycle: u32, inputs: &Inputs<'a>, previous: &Previous) -> Measured<'a> {
        if inputs.start_kind == StartKind::Ignition {
            *self = Self::new_ride();
        }
        if let Some(sensor) = previous.start_check_result.faulty_sensor {
            self.throttle.exclude(sensor); // MEAS-18
        }
        match previous.stop_probe_result {
            StopProbeResult::None => {}
            StopProbeResult::Faulty(sensor) => self.throttle.exclude(sensor), // MEAS-29
            StopProbeResult::BothGood => self.throttle.forget_disagreement(), // PROT-23
        }
        self.supplies.update(inputs);
        let throttle_positions = throttle_positions(inputs, &self.supplies);
        let grip_positions = grip_positions(inputs, &self.supplies);
        let ecu_fresh = inputs.ecu_age_ms <= CAN_TIMEOUT_MS; // MEAS-16
        let engine_rpm_valid = ecu_fresh && inputs.engine_rpm.is_finite();
        if !self.sensors_ready {
            let engine_turns = engine_rpm_valid && inputs.engine_rpm > 0.0; // MEAS-34
            self.sensors_ready = engine_turns || self.sensors_woke_up(inputs, throttle_positions, grip_positions);
        }
        let (position, grip) = if self.sensors_ready {
            let position = if previous.mode == Mode::ThrottleCalibration {
                position_in_calibration(inputs, &self.supplies)
            } else {
                self.throttle.step(throttle_positions, &THROTTLE_RULES)
            };
            let engine_stopped = engine_stopped(inputs.engine_rpm, engine_rpm_valid);
            let grip = self.measure_grip(cycle, grip_positions, engine_stopped);
            (position, instead_of_grip(inputs.computer_request_pct, grip))
        } else {
            (AxisReading::default(), AxisReading::default())
        };
        Measured {
            position,
            grip,
            sensors_ready: self.sensors_ready,
            grip_zero_status: self.grip_zero.status(),
            throttle_supply_v: inputs.throttle_supply_v,
            grip_supply_1_v: inputs.grip_supply_1_v,
            grip_supply_2_v: inputs.grip_supply_2_v,
            supply_v: inputs.supply_v,
            supply_valid: supply_valid(inputs.supply_v),
            bridge_status: inputs.bridge_status,
            engine_rpm: inputs.engine_rpm,
            engine_rpm_valid,
            add_request_pct: inputs.add_request_pct,
            request_valid: ecu_fresh && inputs.add_request_pct.is_finite(),
            start_kind: inputs.start_kind,
            ignition_on: self.confirm_ignition(inputs.ignition_on),
            human_command: inputs.human_command,
            throttle_profile: inputs.throttle_profile,
            grip_profile: inputs.grip_profile,
            throttle_profile_status: inputs.throttle_profile_status,
            grip_profile_status: inputs.grip_profile_status,
            throttle_raw_1: corrected(inputs.throttle_raw_1, self.supplies.throttle),
            throttle_raw_2: corrected(inputs.throttle_raw_2, self.supplies.throttle),
            grip_raw_1: corrected(inputs.grip_raw_1, self.supplies.grip_1),
            grip_raw_2: corrected(inputs.grip_raw_2, self.supplies.grip_2),
            flow_mark_1: flow_mark(cycle, 1),
        }
    }

    /// Зажигание только что включили, питание датчиков ещё растёт. Ждём, пока о каждом не станет ясно, верить ли ему
    /// (MEAS-32, MEAS-33).
    fn sensors_woke_up(&mut self, inputs: &Inputs, throttle: SensorPair, grip: SensorPair) -> bool {
        self.waited_ms = self.waited_ms.saturating_add(1);
        let throttle_supplies = SensorPair { main: Some(inputs.throttle_supply_v), backup: Some(inputs.throttle_supply_v) };
        let throttle_ready = self.throttle.wake_up(throttle, throttle_supplies, self.waited_ms);
        let grip_ready = self.grip.wake_up(grip, grip_supplies(inputs), self.waited_ms);
        throttle_ready && grip_ready
    }

    /// Положение ручки по двум датчикам, от принятого нуля (MEAS-08, MEAS-13, MEAS-19, MEAS-28, MEAS-31).
    fn measure_grip(&mut self, cycle: u32, positions: SensorPair, engine_stopped: bool) -> AxisReading {
        let rules = if engine_stopped { &GRIP_RULES_ENGINE_STOPPED } else { &GRIP_RULES };
        let from_profile = self.grip.step(positions, rules);
        self.grip_zero.update(&from_profile, self.grip.sensors_agree(&from_profile));
        let reading = self.grip_zero.apply(&from_profile);
        self.check_grip_sensors(cycle, &reading, engine_stopped);
        reading
    }

    /// Исключить датчик ручки, который не прошёл проверку водителя (MEAS-23). Только при неподвижном двигателе:
    /// в пути залипший датчик не отличить от ложных всплесков исправного, и ошибка открыла бы заслонку (MEAS-30).
    fn check_grip_sensors(&mut self, cycle: u32, grip: &AxisReading, engine_stopped: bool) {
        if !engine_stopped {
            self.grip_check = GripCheck::new();
            return;
        }
        if let Some(sensor) = self.grip_check.update(grip, cycle).filter(|_| self.grip.mismatched) {
            self.grip.exclude(sensor);
        }
    }

    /// Зажигание выключено, если сигнала нет дольше `ignition_confirm_ms` (MEAS-27, STRT-02).
    fn confirm_ignition(&mut self, signal_on: bool) -> bool {
        self.ignition_off_ms = if signal_on { 0 } else { self.ignition_off_ms.saturating_add(1) };
        self.ignition_off_ms <= IGNITION_CONFIRM_MS
    }

    /// Сохранить то, что нельзя определить заново (STRT-05).
    pub fn save(&self, to: &mut Writer) {
        self.throttle.save(to);
        self.grip.save(to);
        self.grip_zero.save(to);
        to.bool(self.sensors_ready);
        to.u32(self.ignition_off_ms);
    }

    /// Восстановить после сброса (STRT-05). Проверку ручки водителем, поправки на питание и неоконченное ожидание
    /// датчиков начинаем заново.
    pub fn load(from: &mut Reader) -> Option<Self> {
        Some(Self {
            throttle: Axis::load(from)?,
            grip: Axis::load(from)?,
            grip_zero: GripZero::load(from)?,
            grip_check: GripCheck::new(),
            supplies: SupplyCorrections::new(),
            sensors_ready: from.bool()?,
            waited_ms: 0,
            ignition_off_ms: from.u32()?,
        })
    }
}

/// Положение от компьютера вместо ручки (MEAS-22, MEAS-36). Датчики ручки остаются настоящими: защита проверяет их по-прежнему.
fn instead_of_grip(computer_request_pct: Option<f32>, grip: AxisReading) -> AxisReading {
    let request = computer_request_pct.filter(|request| (0.0..=100.0).contains(request));
    if request.is_some() { AxisReading { pct: request, valid: true, measured_now: true, ..grip } } else { grip }
}

// ---------------------------------------------------------------- положение по одному датчику

/// Положение, % хода, по показанию и двум упорам из паспорта (MEAS-01, MEAS-02, MEAS-03).
fn position_pct(raw: u16, supply_correction: f32, ends: &SensorEnds) -> Option<f32> {
    if !raw_in_range(raw) || ends.closed_raw == ends.open_raw {
        return None; // паспорт без хода: вычислять не по чему
    }
    Some(ends.position_pct(f32::from(raw) * supply_correction))
}

/// Показание в допустимых пределах: ни обрыва, ни замыкания (MEAS-03).
pub fn raw_in_range(raw: u16) -> bool {
    (RAW_MIN_SHARE * RAW_FULL_SCALE..=RAW_MAX_SHARE * RAW_FULL_SCALE).contains(&f32::from(raw))
}

/// Показание, каким оно было бы при питании `sensor_supply_nominal_v` (MEAS-02).
fn corrected(raw: u16, supply_correction: f32) -> u16 {
    (f32::from(raw) * supply_correction + 0.5) as u16
}

/// Упоры калибровки заслонки: вся шкала. Тогда положение датчика это доля шкалы, %.
const WHOLE_SCALE: SensorEnds = SensorEnds { closed_raw: 0, open_raw: u16::MAX };

/// Идёт калибровка заслонки. Прежнему паспорту и прежним выводам о датчиках не верят, проверяют только пределы показания (MEAS-35).
fn position_in_calibration(inputs: &Inputs, supplies: &SupplyCorrections) -> AxisReading {
    let main_pct = position_pct(inputs.throttle_raw_1, supplies.throttle, &WHOLE_SCALE);
    let backup_pct = position_pct(inputs.throttle_raw_2, supplies.throttle, &WHOLE_SCALE);
    let pct = main_pct.or(backup_pct);
    AxisReading { main_pct, backup_pct, pct, valid: pct.is_some(), measured_now: pct.is_some() }
}

/// Поправки на питание датчиков: показание умножают на них (MEAS-02).
#[derive(Clone, Copy, Debug)]
struct SupplyCorrections {
    throttle: f32,
    grip_1: f32,
    grip_2: f32,
}

impl SupplyCorrections {
    /// Исправного питания ещё не было: показание не изменяем.
    const fn new() -> Self {
        Self { throttle: 1.0, grip_1: 1.0, grip_2: 1.0 }
    }

    fn update(&mut self, inputs: &Inputs) {
        self.throttle = supply_correction(inputs.throttle_supply_v, self.throttle);
        self.grip_1 = supply_correction(inputs.grip_supply_1_v, self.grip_1);
        self.grip_2 = supply_correction(inputs.grip_supply_2_v, self.grip_2);
    }
}

/// Измеренному напряжению сети можно верить (MEAS-26).
pub fn supply_valid(supply_v: f32) -> bool {
    (SUPPLY_VALID_MIN_V..=SUPPLY_VALID_MAX_V).contains(&supply_v)
}

/// Питание датчика в пределах (MEAS-17, коды 14 и 24).
pub fn sensor_supply_ok(sensor_supply_v: f32) -> bool {
    (SENSOR_SUPPLY_MIN_V..=SENSOR_SUPPLY_MAX_V).contains(&sensor_supply_v)
}

/// Поправка на питание датчика. Вне пределов остаётся прежняя: на границе положение не прыгает (MEAS-02, MEAS-17).
fn supply_correction(sensor_supply_v: f32, last: f32) -> f32 {
    if sensor_supply_ok(sensor_supply_v) { SENSOR_SUPPLY_NOMINAL_V / sensor_supply_v } else { last }
}

/// Положения заслонки по двум датчикам (MEAS-01).
fn throttle_positions(inputs: &Inputs, supplies: &SupplyCorrections) -> SensorPair {
    let profile = inputs.throttle_profile;
    let position_1 = position_pct(inputs.throttle_raw_1, supplies.throttle, &profile.sensor_1);
    let position_2 = position_pct(inputs.throttle_raw_2, supplies.throttle, &profile.sensor_2);
    main_first(profile.main_sensor, position_1, position_2)
}

/// Питание двух датчиков ручки, В. Без паспорта порядок датчиков не важен: положений всё равно нет.
fn grip_supplies(inputs: &Inputs) -> SensorPair {
    let (supply_1, supply_2) = (Some(inputs.grip_supply_1_v), Some(inputs.grip_supply_2_v));
    match &inputs.grip_profile {
        Some(profile) => main_first(profile.main_sensor, supply_1, supply_2),
        None => SensorPair { main: supply_1, backup: supply_2 },
    }
}

/// Положения ручки по двум датчикам. Без исправного паспорта оба недостоверны (MEAS-19).
fn grip_positions(inputs: &Inputs, supplies: &SupplyCorrections) -> SensorPair {
    let profile_usable = matches!(inputs.grip_profile_status, ProfileStatus::Ok | ProfileStatus::OneCopyDamaged);
    match &inputs.grip_profile {
        Some(profile) if profile_usable => {
            let position_1 = position_pct(inputs.grip_raw_1, supplies.grip_1, &profile.sensor_1);
            let position_2 = position_pct(inputs.grip_raw_2, supplies.grip_2, &profile.sensor_2);
            main_first(profile.main_sensor, position_1, position_2)
        }
        _ => SensorPair { main: None, backup: None },
    }
}

/// Значения двух датчиков оси.
#[derive(Clone, Copy, Debug)]
struct SensorPair {
    main: Option<f32>,
    backup: Option<f32>,
}

/// Расставить датчики 1 и 2 по местам: основной и аварийный. Основной назначил паспорт (MEAS-05).
fn main_first(main_sensor: u8, position_1: Option<f32>, position_2: Option<f32>) -> SensorPair {
    if main_sensor == 2 {
        SensorPair { main: position_2, backup: position_1 }
    } else {
        SensorPair { main: position_1, backup: position_2 }
    }
}

// ---------------------------------------------------------------- пробуждение датчика

/// Сколько времени подряд исправны показание датчика и его питание (MEAS-32).
#[derive(Clone, Copy, Debug)]
struct Waking {
    reading_ms: u32,
    supply_ms: u32,
    /// Датчик проснулся. Помеха, пока ждём остальных, этого не отменяет.
    awake: bool,
}

impl Waking {
    const fn new() -> Self {
        Self { reading_ms: 0, supply_ms: 0, awake: false }
    }

    /// Верить ли датчику: таблица архитектуры «Ожидание датчиков» (MEAS-33). `None`: ещё неизвестно, ждём дальше.
    fn update(&mut self, reading_ok: bool, supply_ok: bool, waited_ms: u32) -> Option<bool> {
        self.reading_ms = if reading_ok { self.reading_ms.saturating_add(1) } else { 0 };
        self.supply_ms = if supply_ok { self.supply_ms.saturating_add(1) } else { 0 };
        let reading_good = self.reading_ms >= SENSOR_READY_TIME_MS;
        self.awake |= reading_good && self.supply_ms >= SENSOR_READY_TIME_MS;
        if self.awake || (reading_good && waited_ms >= SENSOR_READY_MAX_MS) {
            Some(true) // во втором случае плохо только питание, о нём сообщит код 14 или 24
        } else if self.supply_ms >= SENSOR_READY_MAX_MS {
            Some(false)
        } else {
            None // аккумулятор сел: датчик не виноват
        }
    }
}

// ---------------------------------------------------------------- один датчик

/// Достоверность одного датчика.
#[derive(Clone, Copy, Debug)]
struct SensorState {
    /// Датчик не используют до выключения зажигания.
    excluded: bool,
    invalid: FaultCounter,
    last_valid_pct: Option<f32>,
    cycles_since_valid: u32,
    waking: Waking,
}

impl SensorState {
    const fn new() -> Self {
        Self { excluded: false, invalid: FaultCounter::new(), last_valid_pct: None, cycles_since_valid: 0, waking: Waking::new() }
    }

    /// Ясно ли уже, верить ли датчику. Если он так и не проснулся, не использовать его до выключения зажигания.
    fn wake_up(&mut self, reading: Option<f32>, sensor_supply_v: Option<f32>, waited_ms: u32) -> bool {
        let verdict = self.waking.update(reading.is_some(), sensor_supply_v.is_some_and(sensor_supply_ok), waited_ms);
        self.excluded |= verdict == Some(false);
        self.excluded || verdict.is_some()
    }

    /// Положение, если датчик достоверен в этом цикле. Время недостоверности считаем как защита (MEAS-06).
    fn check(&mut self, position: Option<f32>, step_max_pct: Option<f32>) -> Option<f32> {
        self.cycles_since_valid = self.cycles_since_valid.saturating_add(1);
        let believable = position.filter(|value| self.speed_possible(*value, step_max_pct));
        if self.invalid.update(believable.is_none(), SENSOR_FAULT_TIME_MS, Decay::Gradual) {
            self.excluded = true;
        }
        if self.excluded {
            return None;
        }
        if believable.is_some() {
            self.last_valid_pct = believable;
            self.cycles_since_valid = 0;
        }
        believable
    }

    /// Могло ли положение так измениться с последнего достоверного значения (MEAS-04).
    fn speed_possible(&self, position: f32, step_max_pct: Option<f32>) -> bool {
        match (self.last_valid_pct, step_max_pct) {
            (Some(last), Some(step)) => (position - last).abs() <= step * self.cycles_since_valid as f32,
            _ => true,
        }
    }

    fn save(&self, to: &mut Writer) {
        to.bool(self.excluded);
        self.invalid.save(to);
    }

    /// Последнее положение не восстанавливаем: за время сброса заслонка сдвинулась.
    fn load(from: &mut Reader) -> Option<Self> {
        Some(Self { excluded: from.bool()?, invalid: FaultCounter::load(from)?, ..Self::new() })
    }
}

// ---------------------------------------------------------------- два датчика одной оси

/// Какое из двух несогласованных положений безопаснее.
#[derive(Clone, Copy, Debug)]
enum SafeSide {
    Smaller,
    Larger,
}

fn safer(first: f32, second: f32, safe_side: SafeSide) -> f32 {
    match safe_side {
        SafeSide::Smaller => first.min(second), // MEAS-08
        SafeSide::Larger => first.max(second),  // MEAS-09
    }
}

/// Чем ось заслонки отличается от оси ручки.
#[derive(Debug)]
struct AxisRules {
    /// Наибольшее изменение за цикл. У ручки не проверяют.
    step_max_pct: Option<f32>,
    mismatch_pct: f32,
    safe_side: SafeSide,
    doubtful_left: DoubtfulLeft,
}

/// Датчики были не согласованы, и один пропал. Что делать с оставшимся: он мог ошибаться и раньше.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DoubtfulLeft {
    /// Верить: датчик заслонки защита проверит на упоре (PROT-21).
    Use,
    /// Брать, только если он безопаснее прежнего положения: водитель ещё может закончить проверку ручки (MEAS-08, MEAS-31).
    UseIfSafer,
    /// Не верить обоим: датчик ручки в пути проверить нечем (MEAS-31).
    DistrustBoth,
}

const THROTTLE_RULES: AxisRules = AxisRules {
    step_max_pct: Some(POSITION_STEP_MAX_PCT),
    mismatch_pct: MISMATCH_SLOW_PCT,
    safe_side: SafeSide::Larger,
    doubtful_left: DoubtfulLeft::Use,
};
const GRIP_RULES: AxisRules = AxisRules {
    step_max_pct: None,
    mismatch_pct: GRIP_MISMATCH_PCT,
    safe_side: SafeSide::Smaller,
    doubtful_left: DoubtfulLeft::DistrustBoth,
};

const GRIP_RULES_ENGINE_STOPPED: AxisRules = AxisRules { doubtful_left: DoubtfulLeft::UseIfSafer, ..GRIP_RULES };

/// Выбор положения по двум датчикам. Для ручки и заслонки он один, правила в `AxisRules`.
#[derive(Clone, Copy, Debug)]
struct Axis {
    main: SensorState,
    backup: SensorState,
    mismatch: FaultCounter,
    /// Датчики не согласованы, действует до выключения зажигания.
    mismatched: bool,
    /// Неисправный датчик нашла проверка, поэтому другой исправен.
    faulty_found: bool,
    last_valid_pct: Option<f32>,
}

impl Axis {
    const fn new() -> Self {
        Self {
            main: SensorState::new(),
            backup: SensorState::new(),
            mismatch: FaultCounter::new(),
            mismatched: false,
            faulty_found: false,
            last_valid_pct: None,
        }
    }

    /// Больше не использовать датчик до выключения зажигания (MEAS-18, MEAS-23, MEAS-29).
    fn exclude(&mut self, sensor: Sensor) {
        self.faulty_found = true;
        match sensor {
            Sensor::Main => self.main.excluded = true,
            Sensor::Backup => self.backup.excluded = true,
        }
    }

    /// Ясно ли уже про оба датчика, верить ли им (MEAS-32, MEAS-33).
    fn wake_up(&mut self, positions: SensorPair, supplies: SensorPair, waited_ms: u32) -> bool {
        let main_known = self.main.wake_up(positions.main, supplies.main, waited_ms);
        let backup_known = self.backup.wake_up(positions.backup, supplies.backup, waited_ms);
        main_known && backup_known
    }

    /// На упоре исправны оба датчика: снова считать их согласованными (PROT-23).
    fn forget_disagreement(&mut self) {
        (self.mismatched, self.mismatch) = (false, FaultCounter::new());
    }

    /// Проверить датчики и выбрать положение оси (MEAS-05…MEAS-11).
    fn step(&mut self, positions: SensorPair, rules: &AxisRules) -> AxisReading {
        let main = self.main.check(positions.main, rules.step_max_pct);
        let backup = self.backup.check(positions.backup, rules.step_max_pct);
        self.check_agreement(main, backup, rules.mismatch_pct);
        if self.only_doubtful_left() && rules.doubtful_left == DoubtfulLeft::DistrustBoth {
            return self.distrust_both();
        }
        let chosen = self.choose(main, backup, rules);
        self.last_valid_pct = chosen.or(self.last_valid_pct);
        let any_sensor_left = !(self.main.excluded && self.backup.excluded);
        AxisReading {
            main_pct: main,
            backup_pct: backup,
            pct: self.last_valid_pct,
            valid: any_sensor_left && self.last_valid_pct.is_some(),
            measured_now: chosen.is_some(),
        }
    }

    /// Согласованы ли датчики. Время считаем как защита в кодах 12 и 22 (MEAS-08, MEAS-09).
    fn check_agreement(&mut self, main: Option<f32>, backup: Option<f32>, mismatch_pct: f32) {
        let apart = differ(main, backup, mismatch_pct);
        if self.mismatch.update(apart, MISMATCH_TIME_MS, Decay::Gradual) {
            self.mismatched = true;
        }
    }

    /// Датчики были не согласованы, один пропал. Какой из них ошибался, никто не проверил (MEAS-31).
    fn only_doubtful_left(&self) -> bool {
        self.mismatched && !self.faulty_found && (self.main.excluded || self.backup.excluded)
    }

    /// Не верить ни одному датчику до выключения зажигания. Положение остаётся последнее достоверное (MEAS-10, MEAS-31).
    fn distrust_both(&mut self) -> AxisReading {
        (self.main.excluded, self.backup.excluded) = (true, true);
        AxisReading { pct: self.last_valid_pct, ..AxisReading::default() }
    }

    /// Положение в этом цикле. `None`: нужный датчик ненадолго пропал, действует последнее достоверное (MEAS-07).
    /// Датчики разошлись: безопасное положение берём сразу, закрепление здесь ни при чём (MEAS-28).
    fn choose(&self, main: Option<f32>, backup: Option<f32>, rules: &AxisRules) -> Option<f32> {
        if self.only_doubtful_left() && rules.doubtful_left == DoubtfulLeft::UseIfSafer {
            return Some(safer(main.or(backup)?, self.last_valid_pct?, rules.safe_side));
        }
        if self.main.excluded {
            return backup; // MEAS-06
        }
        let apart = self.mismatched || differ(main, backup, rules.mismatch_pct);
        if self.backup.excluded || !apart {
            return main; // MEAS-05
        }
        Some(safer(main?, backup?, rules.safe_side))
    }

    /// Достоверны оба датчика, и они согласованы (MEAS-14).
    fn sensors_agree(&self, reading: &AxisReading) -> bool {
        !self.mismatched && reading.main_pct.is_some() && reading.backup_pct.is_some()
    }

    fn save(&self, to: &mut Writer) {
        self.main.save(to);
        self.backup.save(to);
        self.mismatch.save(to);
        to.bool(self.mismatched);
        to.bool(self.faulty_found);
    }

    fn load(from: &mut Reader) -> Option<Self> {
        Some(Self {
            main: SensorState::load(from)?,
            backup: SensorState::load(from)?,
            mismatch: FaultCounter::load(from)?,
            mismatched: from.bool()?,
            faulty_found: from.bool()?,
            last_valid_pct: None,
        })
    }
}

/// Оба значения есть и отличаются больше допуска (коды 12, 22).
pub fn differ(first: Option<f32>, second: Option<f32>, tolerance_pct: f32) -> bool {
    match (first, second) {
        (Some(first), Some(second)) => (first - second).abs() > tolerance_pct,
        _ => false,
    }
}

// ---------------------------------------------------------------- ноль ручки газа

/// Положение почти не меняется дольше `grip_zero_time_ms` (MEAS-21).
#[derive(Clone, Copy, Debug)]
struct Steady {
    lowest: f32,
    highest: f32,
    lasts_ms: u32,
}

impl Steady {
    const fn new() -> Self {
        Self { lowest: 0.0, highest: 0.0, lasts_ms: 0 }
    }

    fn restart(&mut self) {
        self.lasts_ms = 0;
    }

    fn update(&mut self, position: f32) -> bool {
        if self.lasts_ms == 0 {
            *self = Self { lowest: position, highest: position, lasts_ms: 0 };
        }
        self.lowest = self.lowest.min(position);
        self.highest = self.highest.max(position);
        if self.highest - self.lowest >= GRIP_STABLE_PCT {
            *self = Self { lowest: position, highest: position, lasts_ms: 0 };
        }
        self.lasts_ms = self.lasts_ms.saturating_add(1);
        self.lasts_ms > GRIP_ZERO_TIME_MS
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ZeroState {
    /// Зажигание включили, достоверного положения ещё не было.
    NotTaken,
    /// Ручка была вне допуска, ждём отпускания.
    Waiting,
    Accepted,
}

/// Ноль ручки, один на два датчика. Отсчитывается от паспорта, % хода.
#[derive(Clone, Copy, Debug)]
struct GripZero {
    state: ZeroState,
    zero_pct: f32,
    /// Ноль при включении зажигания. От него считаем наибольший сдвиг в пути (MEAS-20).
    at_ignition_pct: f32,
    /// Наибольшее положение, пока ждём отпускания.
    peak_pct: f32,
    steady: Steady,
}

impl GripZero {
    /// Ноль паспорта (MEAS-25).
    const fn from_profile() -> Self {
        Self { state: ZeroState::Accepted, zero_pct: 0.0, at_ignition_pct: 0.0, peak_pct: 0.0, steady: Steady::new() }
    }

    fn not_taken() -> Self {
        Self { state: ZeroState::NotTaken, ..Self::from_profile() }
    }

    fn status(&self) -> GripZeroStatus {
        match self.state {
            ZeroState::Waiting => GripZeroStatus::WaitingRelease,
            ZeroState::NotTaken | ZeroState::Accepted => GripZeroStatus::Accepted,
        }
    }

    /// Определить или уточнить ноль. Пока положение недостоверно, ноль не изменяем.
    fn update(&mut self, from_profile: &AxisReading, sensors_agree: bool) {
        let Some(position) = from_profile.pct.filter(|_| from_profile.valid) else { return };
        match self.state {
            ZeroState::NotTaken => self.take_at_ignition(position),
            ZeroState::Waiting => self.wait_release(position),
            ZeroState::Accepted => self.follow_down(position, sensors_agree),
        }
    }

    /// Первое достоверное положение после включения зажигания (MEAS-13).
    fn take_at_ignition(&mut self, position: f32) {
        if position > GRIP_ZERO_TOLERANCE_PCT {
            self.state = ZeroState::Waiting;
            self.peak_pct = position;
            return;
        }
        self.state = ZeroState::Accepted;
        self.zero_pct = position.max(-GRIP_ZERO_TOLERANCE_PCT);
        self.at_ignition_pct = self.zero_pct;
    }

    /// Водитель должен отпустить ручку, тогда устойчивое положение станет нулём (MEAS-15).
    fn wait_release(&mut self, position: f32) {
        self.peak_pct = self.peak_pct.max(position);
        let steady = self.steady.update(position);
        if steady && self.peak_pct - position > GRIP_ZERO_TOLERANCE_PCT {
            self.state = ZeroState::Accepted;
            self.zero_pct = position;
            self.steady.restart();
        }
    }

    /// В пути ноль только уменьшаем: отпущенную ручку нельзя отличить от чуть открытой (MEAS-14, MEAS-20).
    fn follow_down(&mut self, position: f32, sensors_agree: bool) {
        if position >= self.zero_pct || !sensors_agree {
            self.steady.restart();
            return;
        }
        if self.steady.update(position) {
            let lowest_allowed = self.at_ignition_pct - GRIP_ZERO_TOLERANCE_PCT;
            self.zero_pct = position.max(lowest_allowed).min(self.zero_pct);
        }
    }

    /// Пересчитать положения от принятого нуля.
    fn apply(&self, from_profile: &AxisReading) -> AxisReading {
        let shift = |position: f32| position - self.zero_pct;
        AxisReading {
            main_pct: from_profile.main_pct.map(shift),
            backup_pct: from_profile.backup_pct.map(shift),
            pct: from_profile.pct.map(shift),
            valid: from_profile.valid,
            measured_now: from_profile.measured_now,
        }
    }

    fn save(&self, to: &mut Writer) {
        to.u8(match self.state {
            ZeroState::NotTaken => 0,
            ZeroState::Waiting => 1,
            ZeroState::Accepted => 2,
        });
        to.f32(self.zero_pct);
        to.f32(self.at_ignition_pct);
        to.f32(self.peak_pct);
    }

    fn load(from: &mut Reader) -> Option<Self> {
        let state = match from.u8()? {
            0 => ZeroState::NotTaken,
            1 => ZeroState::Waiting,
            _ => ZeroState::Accepted,
        };
        Some(Self { state, zero_pct: from.f32()?, at_ignition_pct: from.f32()?, peak_pct: from.f32()?, steady: Steady::new() })
    }
}

// ---------------------------------------------------------------- проверка ручки водителем

/// Водитель при неподвижном двигателе открывает и отпускает ручку. Датчик, который прошёл весь ход, исправен (MEAS-23).
#[derive(Clone, Copy, Debug)]
struct GripCheck {
    main: FullMoves,
    backup: FullMoves,
}

impl GripCheck {
    const fn new() -> Self {
        Self { main: FullMoves::new(), backup: FullMoves::new() }
    }

    /// Датчик, который не движется вместе с ручкой. Ответ приходит в момент, когда ручка отпущена (MEAS-24).
    fn update(&mut self, grip: &AxisReading, cycle: u32) -> Option<Sensor> {
        let main_returned = self.main.update(grip.main_pct, cycle);
        let backup_returned = self.backup.update(grip.backup_pct, cycle);
        let (main_moves, backup_moves) = (self.main.recent(cycle), self.backup.recent(cycle));
        if main_returned && main_moves >= GRIP_STUCK_MOVES && backup_moves == 0 {
            Some(Sensor::Backup)
        } else if backup_returned && backup_moves >= GRIP_STUCK_MOVES && main_moves == 0 {
            Some(Sensor::Main)
        } else {
            None
        }
    }
}

/// Полные движения ручки по одному датчику (MEAS-24).
#[derive(Clone, Copy, Debug)]
struct FullMoves {
    /// Датчик показывал отпущенную ручку: следующее движение начнётся у нуля.
    was_at_zero: bool,
    /// Цикл, в котором началось движение. `None`: движения нет, или его начала не видели.
    started: Option<u32>,
    highest_pct: f32,
    /// Начала последних полных движений, новое первым.
    completed: [Option<u32>; GRIP_STUCK_MOVES as usize],
}

impl FullMoves {
    const fn new() -> Self {
        Self { was_at_zero: false, started: None, highest_pct: 0.0, completed: [None; GRIP_STUCK_MOVES as usize] }
    }

    /// Ответ «да»: в этом цикле закончилось полное движение. Пропавшее показание ничего не изменяет.
    fn update(&mut self, position: Option<f32>, cycle: u32) -> bool {
        let Some(position) = position else { return false };
        if position <= GRIP_ZERO_TOLERANCE_PCT {
            self.was_at_zero = true;
            return self.started.take().is_some_and(|start| self.complete(start, cycle));
        }
        if self.was_at_zero {
            (self.was_at_zero, self.started, self.highest_pct) = (false, Some(cycle), position);
        }
        self.highest_pct = self.highest_pct.max(position);
        false
    }

    /// Ручка вернулась к нулю. Запомнить движение, если оно прошло почти весь ход и не было помехой.
    fn complete(&mut self, start: u32, cycle: u32) -> bool {
        if self.highest_pct < GRIP_STUCK_MOVE_PCT || cycle.wrapping_sub(start) < GRIP_STUCK_MOVE_MS {
            return false;
        }
        self.completed.rotate_right(1);
        if let Some(newest) = self.completed.first_mut() {
            *newest = Some(start);
        }
        true
    }

    /// Сколько полных движений уложилось в `grip_check_time_ms`.
    fn recent(&self, cycle: u32) -> u32 {
        self.completed.iter().flatten().filter(|start| cycle.wrapping_sub(**start) <= GRIP_CHECK_TIME_MS).count() as u32
    }
}

#[cfg(test)]
mod tests {
    use super::super::BridgeStatus;
    use super::*;
    use crate::safety::live_profile::LIVE_PROFILE;
    use crate::safety::{GripProfile, HumanCommand, ThrottleProfile};

    const ENDS: SensorEnds = SensorEnds { closed_raw: 10_000, open_raw: 50_000 };

    fn pair(main: f32, backup: f32) -> SensorPair {
        SensorPair { main: Some(main), backup: Some(backup) }
    }

    fn reading(main: f32, backup: f32) -> AxisReading {
        AxisReading { main_pct: Some(main), backup_pct: Some(backup), pct: Some(main), valid: true, measured_now: true }
    }

    /// Показания 10 000 и 50 000 на упорах: 30 000 это 50 %. Датчик с обратным ходом считается так же.
    #[test]
    fn position_between_stops() {
        assert_eq!(position_pct(30_000, 1.0, &ENDS), Some(50.0));
        let reversed = SensorEnds { closed_raw: 50_000, open_raw: 10_000 };
        assert_eq!(position_pct(40_000, 1.0, &reversed), Some(25.0));
        assert_eq!(position_pct(30_000, 1.0, &SensorEnds { closed_raw: 5, open_raw: 5 }), None);
    }

    /// Питание 4,8 В уменьшило показание до 28 800: поправка возвращает 50 %. Питание 4,0 В вне пределов: поправка прежняя.
    #[test]
    fn position_corrected_by_supply() {
        let correction = supply_correction(4.8, 1.0);
        let corrected = position_pct(28_800, correction, &ENDS).unwrap();
        assert!((corrected - 50.0).abs() < 0.01);
        assert_eq!(supply_correction(4.0, correction), correction);
        assert_eq!(supply_correction(f32::NAN, 1.0), 1.0);
    }

    /// Пределы показания: 2 % и 98 % шкалы, то есть 1311 и 64 224.
    #[test]
    fn raw_limits() {
        assert_eq!(position_pct(1_310, 1.0, &ENDS), None);
        assert!(position_pct(1_311, 1.0, &ENDS).is_some());
        assert!(position_pct(64_224, 1.0, &ENDS).is_some());
        assert_eq!(position_pct(64_225, 1.0, &ENDS), None);
    }

    /// Скачок на 20 % невозможен за 1 и 2 цикла, а за 3 цикла возможен: 3 × 8 = 24 %.
    #[test]
    fn step_limit_grows_with_time() {
        let mut sensor = SensorState::new();
        assert_eq!(sensor.check(Some(10.0), Some(8.0)), Some(10.0));
        assert_eq!(sensor.check(Some(30.0), Some(8.0)), None);
        assert_eq!(sensor.check(Some(30.0), Some(8.0)), None);
        assert_eq!(sensor.check(Some(30.0), Some(8.0)), Some(30.0));
    }

    /// Основной датчик пропал: 10 циклов держим последнее значение, на 11-м берём аварийный и обратно не возвращаемся.
    #[test]
    fn backup_replaces_main() {
        let mut axis = Axis::new();
        axis.step(pair(40.0, 41.0), &THROTTLE_RULES);
        let lost = SensorPair { main: None, backup: Some(41.0) };
        for _ in 0..10 {
            let held = axis.step(lost, &THROTTLE_RULES);
            assert_eq!((held.pct, held.valid, held.main_pct), (Some(40.0), true, None));
        }
        assert_eq!(axis.step(lost, &THROTTLE_RULES).pct, Some(41.0));
        assert_eq!(axis.step(pair(40.0, 41.0), &THROTTLE_RULES).pct, Some(41.0));
    }

    /// Пропали оба: 10 циклов последнее значение достоверно, потом то же число с признаком «недостоверно».
    #[test]
    fn both_lost_keeps_last_position() {
        let mut axis = Axis::new();
        axis.step(pair(40.0, 41.0), &GRIP_RULES);
        let lost = SensorPair { main: None, backup: None };
        for _ in 0..10 {
            assert!(axis.step(lost, &GRIP_RULES).valid);
        }
        let after = axis.step(lost, &GRIP_RULES);
        assert_eq!((after.pct, after.valid), (Some(40.0), false));
    }

    /// Не было ни одного достоверного значения: нуля вместо положения нет.
    #[test]
    fn never_valid_is_not_zero() {
        let mut axis = Axis::new();
        let nothing = axis.step(SensorPair { main: None, backup: None }, &GRIP_RULES);
        assert_eq!((nothing.pct, nothing.valid), (None, false));
    }

    /// Датчики разошлись: у ручки меньшее, у заслонки большее, с первого же цикла (MEAS-28).
    /// Дольше 50 мс: и так до выключения зажигания, даже если они снова сошлись (MEAS-08, MEAS-09).
    #[test]
    fn mismatch_takes_safe_side() {
        let mut grip = Axis::new();
        let mut throttle = Axis::new();
        for _ in 0..50 {
            assert_eq!(grip.step(pair(40.0, 30.0), &GRIP_RULES).pct, Some(30.0));
            assert_eq!(throttle.step(pair(30.0, 40.0), &THROTTLE_RULES).pct, Some(40.0));
        }
        assert_eq!(grip.step(pair(31.0, 30.0), &GRIP_RULES).pct, Some(31.0));
        assert_eq!(throttle.step(pair(37.0, 38.0), &THROTTLE_RULES).pct, Some(37.0));
        grip.step(pair(40.0, 30.0), &GRIP_RULES);
        throttle.step(pair(30.0, 40.0), &THROTTLE_RULES);
        assert_eq!(grip.step(pair(31.0, 30.0), &GRIP_RULES).pct, Some(30.0));
        assert_eq!(throttle.step(pair(37.0, 38.0), &THROTTLE_RULES).pct, Some(38.0));
    }

    /// При включении ручка на 3 %: это ноль. В пути ручка устойчиво на 1 %: через 100 мс ноль 1 %.
    #[test]
    fn zero_taken_at_ignition_and_follows_down() {
        let mut zero = GripZero::not_taken();
        zero.update(&reading(3.0, 3.0), true);
        assert_eq!((zero.zero_pct, zero.status()), (3.0, GripZeroStatus::Accepted));
        for _ in 0..100 {
            zero.update(&reading(1.0, 1.0), true);
        }
        assert_eq!(zero.zero_pct, 3.0);
        zero.update(&reading(1.0, 1.0), true);
        assert_eq!(zero.zero_pct, 1.0);
        for _ in 0..300 {
            zero.update(&reading(-9.0, -9.0), true);
        }
        assert_eq!(zero.zero_pct, -2.0); // не дальше 5 % от нуля при включении
    }

    /// MEAS-13: при включении ручка на 8 % ниже нуля паспорта, это больше допуска. Нулём становится нижний предел.
    #[test]
    fn zero_below_tolerance_is_limited() {
        let mut zero = GripZero::not_taken();
        zero.update(&reading(-8.0, -8.0), true);
        assert_eq!((zero.zero_pct, zero.status()), (-5.0, GripZeroStatus::Accepted));
    }

    /// Датчики не согласованы: ноль в пути не меняем.
    #[test]
    fn zero_needs_agreement() {
        let mut zero = GripZero::from_profile();
        for _ in 0..300 {
            zero.update(&reading(-3.0, 4.0), false);
        }
        assert_eq!(zero.zero_pct, 0.0);
    }

    /// При включении ручка на 8 %. Водитель открыл до 60 % и отпустил: нулём становятся 8 %.
    #[test]
    fn zero_waits_for_release() {
        let mut zero = GripZero::not_taken();
        for _ in 0..300 {
            zero.update(&reading(8.0, 8.0), true);
        }
        assert_eq!(zero.status(), GripZeroStatus::WaitingRelease);
        for _ in 0..300 {
            zero.update(&reading(60.0, 60.0), true);
        }
        assert_eq!(zero.status(), GripZeroStatus::WaitingRelease);
        for _ in 0..101 {
            zero.update(&reading(8.0, 8.0), true);
        }
        assert_eq!((zero.zero_pct, zero.status()), (8.0, GripZeroStatus::Accepted));
    }

    /// Два движения ручки, датчик 1 стоит на нуле. Ответы проверки по циклам, где ручка вернулась.
    fn two_moves(highest: f32, open_ms: u32, pause_ms: u32) -> Option<Sensor> {
        let mut check = GripCheck::new();
        let hand = [(0.0, 10), (highest, open_ms), (0.0, pause_ms), (highest, open_ms), (0.0, 1)];
        let positions = hand.into_iter().flat_map(|(position, time_ms)| (0..time_ms).map(move |_| position));
        positions.zip(1..).filter_map(|(position, cycle)| check.update(&reading(0.0, position), cycle)).next()
    }

    /// MEAS-24: движение до 90 % и не короче 100 мс. Два движения вместе с паузой не дольше 10 с.
    #[test]
    fn full_moves_have_limits() {
        assert_eq!(two_moves(90.0, 100, 200), Some(Sensor::Main));
        assert_eq!(two_moves(89.9, 100, 200), None);
        assert_eq!(two_moves(90.0, 99, 200), None);
        assert_eq!(two_moves(90.0, 100, 9_800), Some(Sensor::Main));
        assert_eq!(two_moves(90.0, 100, 9_801), None);
    }

    /// MEAS-24: проверка началась с открытой ручки. Это движение началось не у нуля и не считается.
    #[test]
    fn move_must_start_at_zero() {
        let mut check = GripCheck::new();
        let mut cycle = 0;
        let mut hold = |position: f32| {
            cycle += 200;
            (cycle - 199..=cycle).filter_map(|now| check.update(&reading(position, 0.0), now)).next()
        };
        assert_eq!((hold(100.0), hold(0.0), hold(100.0), hold(0.0)), (None, None, None, None));
        assert_eq!((hold(100.0), hold(0.0)), (None, Some(Sensor::Backup)));
    }

    /// MEAS-24: после полного движения ручку открыли только до половины. Второе движение не полное.
    #[test]
    fn each_move_must_be_full() {
        let mut moves = FullMoves::new();
        let hand = [(0.0, 10), (100.0, 200), (0.0, 10), (50.0, 200), (0.0, 10)];
        let positions = hand.into_iter().flat_map(|(position, time_ms)| (0..time_ms).map(move |_| position));
        assert_eq!(positions.zip(1..).filter(|(position, cycle)| moves.update(Some(*position), *cycle)).count(), 1);
    }

    /// Ручка открыта, показание пропало на 5 мс. Это одно движение, а не два.
    #[test]
    fn missing_reading_does_not_split_a_move() {
        let mut moves = FullMoves::new();
        let hand = [(Some(0.0), 10), (Some(100.0), 200), (None, 5), (Some(100.0), 200), (Some(0.0), 10)];
        let positions = hand.into_iter().flat_map(|(position, time_ms)| (0..time_ms).map(move |_| position));
        assert_eq!(positions.zip(1..).filter(|(position, cycle)| moves.update(*position, *cycle)).count(), 1);
    }

    /// MEAS-31, MEAS-10: датчики спорили, один пропал. Недостоверно, а число прежнее, меньшее из двух.
    #[test]
    fn doubtful_sensor_does_not_change_position() {
        let mut axis = Axis::new();
        for _ in 0..60 {
            axis.step(pair(40.0, 10.0), &GRIP_RULES);
        }
        let lost = SensorPair { main: Some(40.0), backup: None };
        let after = (0..20).map(|_| axis.step(lost, &GRIP_RULES)).last().unwrap();
        assert_eq!((after.pct, after.valid, after.main_pct), (Some(10.0), false, None));
    }

    /// Сигнала зажигания нет 50 мс: ещё включено. 51 мс: выключено.
    #[test]
    fn ignition_confirmed() {
        let mut measurement = Measurement::blank();
        for _ in 0..50 {
            assert!(measurement.confirm_ignition(false));
        }
        assert!(!measurement.confirm_ignition(false));
        assert!(measurement.confirm_ignition(true));
    }

    /// Включение зажигания, все показания 10 000.
    fn inputs(profile: &ThrottleProfile) -> Inputs<'_> {
        Inputs {
            throttle_raw_1: 10_000,
            throttle_raw_2: 10_000,
            grip_raw_1: 10_000,
            grip_raw_2: 10_000,
            throttle_supply_v: 5.0,
            grip_supply_1_v: 5.0,
            grip_supply_2_v: 5.0,
            supply_v: 13.0,
            bridge_status: BridgeStatus::Ok,
            engine_rpm: 0.0,
            ecu_age_ms: 0,
            add_request_pct: 0.0,
            start_kind: StartKind::Ignition,
            ignition_on: true,
            human_command: HumanCommand::None,
            computer_request_pct: None,
            throttle_profile: profile,
            grip_profile: Some(GripProfile { sensor_1: ENDS, sensor_2: ENDS, main_sensor: 1 }),
            throttle_profile_status: ProfileStatus::Ok,
            grip_profile_status: ProfileStatus::Ok,
            reset_count: 0,
            cycle_late_count: 0,
            self_test_status: crate::safety::SelfTestStatus::Ok,
            monitor_question: 0,
        }
    }

    /// Данные ЭБУ старше 500 мс и обороты, которые не являются числом, недостоверны. Напряжение сети 2,9 В тоже.
    #[test]
    fn ecu_and_supply_validity() {
        let profile = ThrottleProfile { sensor_1: ENDS, sensor_2: ENDS, ..LIVE_PROFILE };
        let mut inputs = Inputs { supply_v: 2.9, ecu_age_ms: 500, ..inputs(&profile) };
        let mut measurement = Measurement::blank();
        let fresh = measurement.step(1, &inputs, &Previous::unknown());
        assert!(fresh.engine_rpm_valid && fresh.request_valid && fresh.engine_stopped() && !fresh.supply_valid);
        inputs.ecu_age_ms = 501;
        let old = measurement.step(2, &inputs, &Previous::unknown());
        assert!(!old.engine_rpm_valid && !old.request_valid && !old.engine_stopped());
        inputs.ecu_age_ms = 0;
        inputs.engine_rpm = f32::NAN;
        assert!(!measurement.step(3, &inputs, &Previous::unknown()).engine_rpm_valid);
    }

    /// MEAS-02. Калибровки получают показания с поправкой: 10 000 · 5,0 / 4,8 = 10 417. Питание вне пределов: поправка прежняя,
    /// а пока её не было, показание не изменяют. У каждого датчика ручки питание своё.
    #[test]
    fn readings_are_corrected_by_supply() {
        let profile = LIVE_PROFILE;
        let mut inputs = Inputs { throttle_supply_v: 4.0, grip_supply_2_v: 4.8, ..inputs(&profile) };
        let mut measurement = Measurement::blank();
        let mut readings = |inputs: &Inputs| {
            let measured = measurement.step(1, inputs, &Previous::unknown());
            [measured.throttle_raw_1, measured.throttle_raw_2, measured.grip_raw_1, measured.grip_raw_2]
        };
        assert_eq!(readings(&inputs), [10_000, 10_000, 10_000, 10_417]);
        inputs.start_kind = StartKind::None;
        (inputs.throttle_supply_v, inputs.grip_supply_1_v) = (4.8, 4.8);
        assert_eq!(readings(&inputs), [10_417; 4]);
        (inputs.throttle_supply_v, inputs.grip_supply_1_v, inputs.grip_supply_2_v) = (5.6, 4.0, 5.0);
        assert_eq!(readings(&inputs), [10_417, 10_417, 10_417, 10_000]);
    }

    /// MEAS-35. Идёт калибровка заслонки, прежний паспорт никуда не годится: у датчиков нет хода. Положение это доля шкалы,
    /// 10 000 / 65 535 = 15,26 %, и скачок на полшкалы датчику прощают. Недостоверно только показание вне 2–98 % шкалы.
    #[test]
    fn position_while_calibrating() {
        let nothing = SensorEnds { closed_raw: 0, open_raw: 0 };
        let profile = ThrottleProfile { sensor_1: nothing, sensor_2: nothing, ..LIVE_PROFILE };
        let mut inputs = Inputs { start_kind: StartKind::None, throttle_raw_2: 40_000, ..inputs(&profile) };
        let mut measurement = Measurement::blank();
        let calibrating = Previous { mode: Mode::ThrottleCalibration, ..Previous::unknown() };
        let mut position = |inputs: &Inputs, previous: &Previous| measurement.step(1, inputs, previous).position;
        for (raw_1, main_pct) in [(10_000, Some(15.259)), (43_000, Some(65.614)), (1_310, None), (64_225, None), (0, None)] {
            inputs.throttle_raw_1 = raw_1;
            let reading = position(&inputs, &calibrating);
            let near = |value: Option<f32>, expected: Option<f32>| match (value, expected) {
                (Some(value), Some(expected)) => (value - expected).abs() < 0.001,
                (value, expected) => value == expected,
            };
            assert!(near(reading.main_pct, main_pct) && near(reading.backup_pct, Some(61.036)), "{raw_1}: {reading:?}");
            assert!(reading.valid && near(reading.pct, main_pct.or(Some(61.036))), "{raw_1}: {reading:?}");
        }
        inputs.throttle_raw_2 = 65_000;
        assert!(!position(&inputs, &calibrating).valid);
        inputs.throttle_raw_1 = 10_000;
        assert!(position(&inputs, &calibrating).valid && !position(&inputs, &Previous::unknown()).valid);
    }
}
