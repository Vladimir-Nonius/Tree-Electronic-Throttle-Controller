//! Защита: безопасно ли это. Только она находит неисправности, назначает уровень реакции и распоряжается мостом.
//!
//! Каждый цикл три шага в одном порядке:
//!
//! 1. обнаружить: [`Observer`] помнит недавнее и отвечает на вопрос каждой строки таблицы;
//! 2. решить: наибольший уровень из действующих и закреплённых кодов;
//! 3. исполнить: включить или отключить мост.
use super::faults::{FAULT_COUNT, FAULT_TABLE, FaultCodes, FaultCounter};
use super::limits::*;
use super::measurement::differ;
use super::retained::{Reader, Writer};
use super::{
    AxisReading, BridgeStatus, ControlOutput, GripZeroStatus, Measured, Mode, ProfileStatus, Setpoint, StartKind, flow_mark,
};

/// Время отключения моста, когда настоящее неизвестно: заведомо «долго» (STRT-06).
pub const BRIDGE_OFF_LONG_MS: u32 = BRIDGE_OFF_MAX_MS + 1;

/// Команда мосту. Поля закрыты: создать её может только этот файл (PROT-09).
/// Копировать команду тоже нельзя, чтобы никто не подал мосту вчерашнюю.
#[derive(Debug)]
pub struct BridgeCommand {
    /// `None`: мост отключён.
    target_pct: Option<f32>,
    restart: bool,
}

impl BridgeCommand {
    /// Включён ли мост.
    pub fn is_on(&self) -> bool {
        self.target_pct.is_some()
    }

    /// Куда вести заслонку, если мост включён.
    pub fn target_pct(&self) -> Option<f32> {
        self.target_pct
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
    pub measured: &'a Measured,
    pub setpoint: &'a Setpoint,
    pub control: &'a ControlOutput,
    pub reset_count: u32,
}

/// Решение защиты.
#[derive(Debug)]
pub struct Verdict {
    pub bridge: BridgeCommand,
    pub reaction_level: u8,
    pub fault_codes: FaultCodes,
    pub bridge_off_ms: u32,
    pub rpm_limit_request: bool,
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
        }
    }

    /// Один цикл защиты: обнаружить, решить, исполнить (PROT-01).
    pub fn step(&mut self, inputs: &ProtectionInputs) -> Verdict {
        if inputs.measured.start_kind == StartKind::Ignition {
            *self = Self::blank(); // PROT-06, PROT-18
        }
        self.observer.update(inputs, self.bridge_was_on);
        let found = self.check_table(inputs);
        let fault_codes = found.codes;
        let reaction_level = fault_codes.highest_level(); // PROT-05
        let bridge = command_bridge(inputs, reaction_level, found.bridge_inhibited);
        self.count_bridge_off(&bridge, bridge_status(inputs.measured));
        Verdict {
            bridge,
            reaction_level,
            fault_codes,
            bridge_off_ms: self.bridge_off_ms,
            rpm_limit_request: rpm_limit_request(reaction_level, inputs.control.mode),
        }
    }

    /// Шаг 1. Проверить каждую строку таблицы, которая действует в этом режиме (PROT-02, PROT-04, PROT-15).
    fn check_table(&mut self, inputs: &ProtectionInputs) -> Found {
        let mut found = Found { codes: self.latched_codes, bridge_inhibited: false };
        for (row, counter) in FAULT_TABLE.iter().zip(&mut self.counters) {
            if !row.acts_in(inputs.control.mode) {
                continue;
            }
            let bad = self.observer.condition(row.code, inputs);
            if !counter.update(bad, row.allowed_ms, row.decay) {
                continue;
            }
            found.codes.add(row.code);
            found.bridge_inhibited |= row.inhibits_bridge;
            if row.latched {
                self.latched_codes.add(row.code);
            }
        }
        found
    }

    /// Сколько времени мост отключён: нами или сам собой (PROT-17).
    fn count_bridge_off(&mut self, bridge: &BridgeCommand, status: BridgeStatus) {
        let drives = bridge.is_on() && status == BridgeStatus::Ok;
        self.bridge_off_ms = if drives { 0 } else { self.bridge_off_ms.saturating_add(1) };
        self.bridge_was_on = bridge.is_on();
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

    /// Сохранить то, что нельзя определить заново (STRT-05).
    pub fn save(&self, to: &mut Writer) {
        for counter in &self.counters {
            counter.save(to);
        }
        self.latched_codes.save(to);
        to.u32(self.bridge_off_ms);
        self.observer.save(to);
    }

    /// Восстановить после сброса. Во время сброса мост был отключён, это время прибавляем (STRT-05, STRT-19).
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
fn command_bridge(inputs: &ProtectionInputs, reaction_level: u8, bridge_inhibited: bool) -> BridgeCommand {
    let target_pct = inputs.control.target_pct;
    let allowed = reaction_level < 4 && !bridge_inhibited && target_pct.is_finite() && !inputs.control.bridge_off_request;
    let switched_itself_off = matches!(inputs.measured.bridge_status, BridgeStatus::Overheat | BridgeStatus::Short);
    BridgeCommand { target_pct: allowed.then_some(target_pct), restart: allowed && switched_itself_off }
}

/// Просьба ограничить обороты: при уровне 4 сразу, при уровне 3 после закрытия заслонки (PROT-13, PROT-14).
fn rpm_limit_request(reaction_level: u8, mode: Mode) -> bool {
    reaction_level >= 4 || (reaction_level == 3 && mode == Mode::Off)
}

/// Состояние моста. В цикле включения зажигания оно осталось от прошлой поездки, его не учитываем (PROT-19).
fn bridge_status(measured: &Measured) -> BridgeStatus {
    if measured.start_kind == StartKind::Ignition { BridgeStatus::Ok } else { measured.bridge_status }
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
}

impl Observer {
    const fn new() -> Self {
        Self {
            setpoints: LagWindow::new(),
            grips: LagWindow::new(),
            small_swings: AxisSwings::new(OSCILLATION_PCT),
            large_swings: AxisSwings::new(OSCILLATION_MAX_PCT),
            retry: BridgeRetry::new(),
        }
    }

    fn update(&mut self, inputs: &ProtectionInputs, bridge_was_on: bool) {
        let measured = inputs.measured;
        self.setpoints.push(inputs.setpoint.setpoint_pct);
        self.grips.push(measured.grip.pct.unwrap_or(0.0).max(0.0));
        self.small_swings.update(&measured.throttle, inputs.setpoint.setpoint_pct, inputs.cycle);
        self.large_swings.update(&measured.throttle, inputs.setpoint.setpoint_pct, inputs.cycle);
        self.retry.update(bridge_status(measured), bridge_was_on);
    }

    /// Выполнено ли условие строки в этом цикле. Порядок как в `docs/faults.ru.md`.
    fn condition(&self, code: u8, inputs: &ProtectionInputs) -> bool {
        let measured = inputs.measured;
        let (grip, throttle) = (&measured.grip, &measured.throttle);
        let start_check = &inputs.control.start_check_result;
        let status = bridge_status(measured);
        match code {
            11 => one_sensor_lost(grip),
            12 => differ(grip.main_pct, grip.backup_pct, GRIP_MISMATCH_PCT),
            13 => both_sensors_lost(grip) && measured.grip_profile_status != ProfileStatus::BothCopiesDamaged,
            14 => sensor_supply_bad(measured.grip_supply_1_v) || sensor_supply_bad(measured.grip_supply_2_v),
            15 => measured.grip_zero_status == GripZeroStatus::WaitingRelease,

            21 => one_sensor_lost(throttle),
            22 => differ(throttle.main_pct, throttle.backup_pct, MISMATCH_SLOW_PCT),
            23 => both_sensors_lost(throttle),
            24 => sensor_supply_bad(measured.throttle_supply_v),
            25 => start_check.faulty_sensor.is_some(),

            31 | 32 => throttle.every_valid_sensor(|position| position > self.setpoints.highest() + OVERSHOOT_PCT),
            33 => grip.valid && inputs.setpoint.setpoint_pct > self.grips.highest() + OPEN_OVER_GRIP_FAULT_PCT,
            34 => throttle.valid && throttle.pct.is_some_and(|position| position < self.setpoints.lowest() - STUCK_PCT),
            35 => self.small_swings.too_many(throttle, inputs.cycle),
            37 => self.large_swings.too_many(throttle, inputs.cycle),

            41 => self.retry.paused_after(BridgeStatus::Overheat),
            42 => self.retry.paused_after(BridgeStatus::Short),
            43 => self.retry.shorts > BRIDGE_RETRY_MAX,
            44 => measured.engine_stopped() && measured.supply_valid && measured.supply_v < SUPPLY_MIN_V,
            46 => status == BridgeStatus::Undervoltage,
            47 => status == BridgeStatus::Open,

            51 => any_profile(measured, ProfileStatus::Missing),
            52 => any_profile(measured, ProfileStatus::OneCopyDamaged),
            53 => measured.throttle_profile_status == ProfileStatus::BothCopiesDamaged,
            54 => measured.grip_profile_status == ProfileStatus::BothCopiesDamaged,
            55 => start_check.travel_incomplete || start_check.stops_shifted,
            57 => start_check.spring_slow,
            56 => start_check.motor_failed || matches!(status, BridgeStatus::Short | BridgeStatus::Open),

            61 => measured.start_kind == StartKind::Reset,
            62 => inputs.reset_count > RESET_COUNT_LIMIT,
            63 => !inputs.control.target_pct.is_finite(),
            64 => !all_marks_present(inputs),

            71 => !measured.request_valid,

            // 36, 45, 65, 66, 72, 81, 82: данных для них ещё нет.
            _ => false,
        }
    }

    /// Сохраняем последнее задание и повторное включение моста. Последним заданием после сброса заполняем всё окно:
    /// так частые сбросы не прячут заклинившую заслонку. Ручка своё положение покажет сама.
    fn save(&self, to: &mut Writer) {
        to.f32(self.setpoints.newest());
        self.retry.save(to);
    }

    fn load(from: &mut Reader) -> Option<Self> {
        let mut observer = Self::new();
        observer.setpoints.push(from.f32()?);
        observer.retry = BridgeRetry::load(from)?;
        Some(observer)
    }
}

/// Недостоверен ровно один датчик оси (коды 11, 21).
fn one_sensor_lost(axis: &AxisReading) -> bool {
    axis.main_pct.is_some() != axis.backup_pct.is_some()
}

/// Недостоверны оба датчика оси (коды 13, 23).
fn both_sensors_lost(axis: &AxisReading) -> bool {
    axis.main_pct.is_none() && axis.backup_pct.is_none()
}

/// Питание датчика вне пределов (коды 14, 24).
fn sensor_supply_bad(supply_v: f32) -> bool {
    !(SENSOR_SUPPLY_MIN_V..=SENSOR_SUPPLY_MAX_V).contains(&supply_v)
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

// ---------------------------------------------------------------- окно отставания

/// Сколько значений в окне: текущее и ещё `lag_window_ms` прошлых.
const LAG_WINDOW_SIZE: usize = LAG_WINDOW_MS as usize + 1;

/// Последние значения одной величины (PROT-11).
#[derive(Debug)]
struct LagWindow {
    /// Новое значение стоит первым.
    values: [f32; LAG_WINDOW_SIZE],
    empty: bool,
}

impl LagWindow {
    const fn new() -> Self {
        Self { values: [0.0; LAG_WINDOW_SIZE], empty: true }
    }

    /// Добавить значение, самое старое забыть. Первое значение заполняет всё окно: другого прошлого нет.
    fn push(&mut self, value: f32) {
        if self.empty {
            self.values = [value; LAG_WINDOW_SIZE];
            self.empty = false;
        }
        self.values.rotate_right(1);
        if let Some(newest) = self.values.first_mut() {
            *newest = value;
        }
    }

    fn newest(&self) -> f32 {
        self.values.first().copied().unwrap_or(0.0)
    }

    fn highest(&self) -> f32 {
        self.values.iter().copied().fold(f32::NEG_INFINITY, f32::max)
    }

    fn lowest(&self) -> f32 {
        self.values.iter().copied().fold(f32::INFINITY, f32::min)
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
    fn turns_in_window(&self, cycle: u32) -> usize {
        self.turns.iter().flatten().filter(|turn| cycle.wrapping_sub(**turn) < OSCILLATION_WINDOW_MS).count()
    }
}

/// Колебания по двум датчикам заслонки. Изменения направления задания вычитаем: дрожит рука, а заслонка исправна.
#[derive(Clone, Copy, Debug)]
struct AxisSwings {
    main: Swings,
    backup: Swings,
    setpoint: Swings,
}

impl AxisSwings {
    const fn new(min_swing_pct: f32) -> Self {
        let still = Swings::new(min_swing_pct);
        Self { main: still, backup: still, setpoint: still }
    }

    fn update(&mut self, throttle: &AxisReading, setpoint_pct: f32, cycle: u32) {
        self.setpoint.update(setpoint_pct, cycle);
        if let Some(position) = throttle.main_pct {
            self.main.update(position, cycle);
        }
        if let Some(position) = throttle.backup_pct {
            self.backup.update(position, cycle);
        }
    }

    /// Условие должно выполниться по каждому достоверному датчику.
    fn too_many(&self, throttle: &AxisReading, cycle: u32) -> bool {
        let allowed = self.setpoint.turns_in_window(cycle).saturating_add(OSCILLATION_COUNT as usize);
        let main_calm = throttle.main_pct.is_some() && self.main.turns_in_window(cycle) <= allowed;
        let backup_calm = throttle.backup_pct.is_some() && self.backup.turns_in_window(cycle) <= allowed;
        !both_sensors_lost(throttle) && !main_calm && !backup_calm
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
    /// которое случилось при включённом мосте.
    fn update(&mut self, status: BridgeStatus, bridge_was_on: bool) {
        self.pause_left_ms = self.pause_left_ms.saturating_sub(1);
        let switched_itself_off = matches!(status, BridgeStatus::Overheat | BridgeStatus::Short);
        if !(bridge_was_on && switched_itself_off) {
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
