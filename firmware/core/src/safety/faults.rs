//! Таблица неисправностей (`docs/faults.ru.md`), счётчик строки и набор кодов.
//!
//! Здесь только данные и счёт. Условия проверяет защита: на каждую группу неисправностей одна функция.
use super::Mode;
use super::limits::*;
use super::retained::{Reader, Writer};

/// Как уменьшается счётчик, когда условие строки не выполнено (PROT-04).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decay {
    /// Сразу до нуля.
    AtOnce,
    /// На 1 за `fault_decay_cycles` исправных циклов.
    Gradual,
    /// Не уменьшается до конца поездки.
    Never,
}
use Decay::{AtOnce, Gradual, Never};

/// Неисправность: группа и что именно случилось. Имена и номера кодов: `docs/faults.ru.md`, «Имена в программе».
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ручка газа.
    Grip(GripFault),
    /// Датчики заслонки.
    Throttle(ThrottleFault),
    /// Движение заслонки.
    Motion(MotionFault),
    /// Мост и сеть.
    Bridge(BridgeFault),
    /// Паспорт и стартовая проверка.
    Start(StartFault),
    /// Процессор и программа.
    Program(ProgramFault),
    /// Связь.
    Link(LinkFault),
    /// Калибровка.
    Calibration(CalibrationFault),
}

/// Ручка газа.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GripFault {
    OneSensorLost,
    SensorsDisagree,
    BothSensorsLost,
    SupplyOutOfRange,
    OpenAtStart,
}

/// Датчики заслонки.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThrottleFault {
    OneSensorLost,
    SensorsDisagree,
    BothSensorsLost,
    SupplyOutOfRange,
    WrongAtStop,
    OnlySensorStuck,
}

/// Движение заслонки.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionFault {
    OpenTooFar,
    OpenTooFarTooLong,
    SetpointAboveGrip,
    BelowSetpoint,
    SmallOscillation,
    GainAtLimit,
    LargeOscillation,
    StopProbeRunning,
    StopProbeFailed,
}

/// Мост и сеть.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeFault {
    Overheat,
    Short,
    TooManyShorts,
    SupplyTooLow,
    SupplyBelowRequest,
    Undervoltage,
    MotorOpen,
}

/// Паспорт и стартовая проверка.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StartFault {
    ProfileMissing,
    ProfileCopyDamaged,
    ThrottleProfileLost,
    GripProfileLost,
    TravelOrStops,
    MotorFailed,
    SpringSlow,
}

/// Процессор и программа.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProgramFault {
    Reset,
    TooManyResets,
    VoltageNotNumber,
    FlowMarkMissing,
    CycleLate,
    ProgramDamaged,
}

/// Связь.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkFault {
    EcuDataOld,
    UsbDataLost,
}

/// Калибровка.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationFault {
    EngineRunning,
    ResultRejected,
}

/// Одна строка таблицы неисправностей.
#[derive(Clone, Copy, Debug)]
pub struct FaultRow {
    /// Номер для человека. Программа пользуется именем.
    pub code: u8,
    pub fault: Fault,
    /// Допустимое время, мс. Ноль означает «сразу».
    pub allowed_ms: u32,
    /// Уровень реакции 0…4.
    pub level: u8,
    /// Уровень и код действуют до выключения зажигания.
    pub latched: bool,
    /// Пока неисправность действует, мост отключён.
    pub inhibits_bridge: bool,
    /// Режимы, в которых строку проверяют.
    modes: u8,
    pub decay: Decay,
}

impl FaultRow {
    /// Действует ли строка в этом режиме (PROT-02).
    pub fn acts_in(&self, mode: Mode) -> bool {
        self.modes & mode_bit(mode) != 0
    }
}

const YES: bool = true;
const NO: bool = false;

// Режимы, буквы документа: С, Ш, П, З, К, Р, О.
const START: u8 = 1;
const NORMAL: u8 = 2;
const FORCED: u8 = 4;
const OPEN_LOOP: u8 = 8;
const CAL_THROTTLE: u8 = 16;
const CAL_GRIP: u8 = 32;
const OFF: u8 = 64;
const ALL: u8 = START | NORMAL | FORCED | OPEN_LOOP | CAL_THROTTLE | CAL_GRIP | OFF;

const fn mode_bit(mode: Mode) -> u8 {
    match mode {
        Mode::Off => OFF,
        Mode::StartCheck => START,
        Mode::Normal => NORMAL,
        Mode::ForcedClosing => FORCED,
        Mode::OpenLoopClosing => OPEN_LOOP,
        Mode::ThrottleCalibration => CAL_THROTTLE,
        Mode::GripCalibration => CAL_GRIP,
    }
}

#[expect(clippy::too_many_arguments, reason = "строка таблицы: графы как в документе")]
const fn row(
    code: u8,
    fault: Fault,
    allowed_ms: u32,
    level: u8,
    latched: bool,
    inhibits_bridge: bool,
    modes: u8,
    decay: Decay,
) -> FaultRow {
    FaultRow { code, fault, allowed_ms, level, latched, inhibits_bridge, modes, decay }
}

/// Число строк таблицы.
pub const FAULT_COUNT: usize = 44;

/// Все проверки защиты. Порядок строк и граф как в документе.
#[rustfmt::skip]
pub const FAULT_TABLE: [FaultRow; FAULT_COUNT] = [
    // код, имя, допустимое время, уровень, закреплён, запрет моста, режимы, счётчик
    // 1. Ручка газа
    row(11, Fault::Grip(GripFault::OneSensorLost), SENSOR_FAULT_TIME_MS, 1, YES, NO, START | NORMAL | FORCED, Gradual),
    row(12, Fault::Grip(GripFault::SensorsDisagree), MISMATCH_TIME_MS, 1, YES, NO, START | NORMAL | FORCED, Gradual),
    row(13, Fault::Grip(GripFault::BothSensorsLost), SENSOR_FAULT_TIME_MS, 2, YES, NO, START | NORMAL | FORCED, Gradual),
    row(14, Fault::Grip(GripFault::SupplyOutOfRange), SENSOR_FAULT_TIME_MS, 1, YES, NO, START | NORMAL | FORCED | CAL_GRIP, Gradual),
    row(15, Fault::Grip(GripFault::OpenAtStart), 0, 1, YES, NO, START, AtOnce),
    // 2. Датчики заслонки
    row(21, Fault::Throttle(ThrottleFault::OneSensorLost), SENSOR_FAULT_TIME_MS, 1, YES, NO, START | NORMAL | FORCED | CAL_THROTTLE, Gradual),
    row(22, Fault::Throttle(ThrottleFault::SensorsDisagree), MISMATCH_TIME_MS, 1, YES, NO, START | NORMAL | FORCED, Gradual),
    row(23, Fault::Throttle(ThrottleFault::BothSensorsLost), SENSOR_FAULT_TIME_MS, 3, YES, NO, START | NORMAL | FORCED | CAL_THROTTLE, Gradual),
    row(24, Fault::Throttle(ThrottleFault::SupplyOutOfRange), SENSOR_FAULT_TIME_MS, 1, YES, NO, START | NORMAL | FORCED | CAL_THROTTLE, Gradual),
    row(25, Fault::Throttle(ThrottleFault::WrongAtStop), 0, 1, YES, NO, START, AtOnce),
    row(26, Fault::Throttle(ThrottleFault::OnlySensorStuck), SINGLE_STUCK_TIME_MS, 3, YES, NO, NORMAL, AtOnce),
    // 3. Движение заслонки. Запрет строки 38 длится stop_probe_time_ms
    row(31, Fault::Motion(MotionFault::OpenTooFar), OVERSHOOT_TIME_MS, 1, YES, NO, NORMAL | FORCED, AtOnce),
    row(32, Fault::Motion(MotionFault::OpenTooFarTooLong), OVERSHOOT_OFF_TIME_MS, 4, YES, NO, NORMAL | FORCED, AtOnce),
    row(38, Fault::Motion(MotionFault::StopProbeRunning), 0, 1, YES, YES, NORMAL | FORCED, AtOnce),
    row(39, Fault::Motion(MotionFault::StopProbeFailed), 0, 4, YES, NO, NORMAL | FORCED, AtOnce),
    row(33, Fault::Motion(MotionFault::SetpointAboveGrip), OVERSHOOT_TIME_MS, 4, YES, NO, NORMAL | FORCED, AtOnce),
    row(34, Fault::Motion(MotionFault::BelowSetpoint), STUCK_TIME_MS, 0, NO, NO, NORMAL, AtOnce),
    row(35, Fault::Motion(MotionFault::SmallOscillation), 0, 0, NO, NO, NORMAL, AtOnce),
    row(37, Fault::Motion(MotionFault::LargeOscillation), 0, 3, YES, NO, NORMAL, AtOnce),
    row(36, Fault::Motion(MotionFault::GainAtLimit), GAIN_LIMIT_TIME_MS, 0, NO, NO, NORMAL, AtOnce),
    // 4. Мост и сеть. Запрет строк 41 и 42 длится bridge_retry_pause_ms
    row(41, Fault::Bridge(BridgeFault::Overheat), 0, 1, YES, YES, ALL, AtOnce),
    row(42, Fault::Bridge(BridgeFault::Short), 0, 0, NO, YES, NORMAL | FORCED | OPEN_LOOP | CAL_THROTTLE, AtOnce),
    row(43, Fault::Bridge(BridgeFault::TooManyShorts), 0, 4, YES, NO, ALL, Never),
    row(44, Fault::Bridge(BridgeFault::SupplyTooLow), SUPPLY_LOW_TIME_MS, 0, NO, NO, START | NORMAL | FORCED | CAL_THROTTLE, AtOnce),
    row(45, Fault::Bridge(BridgeFault::SupplyBelowRequest), SUPPLY_SHORT_TIME_MS, 1, NO, NO, NORMAL, AtOnce),
    row(46, Fault::Bridge(BridgeFault::Undervoltage), 0, 0, NO, NO, ALL, AtOnce),
    row(47, Fault::Bridge(BridgeFault::MotorOpen), SENSOR_FAULT_TIME_MS, 0, NO, NO, NORMAL | FORCED, AtOnce),
    // 5. Паспорт и стартовая проверка
    row(51, Fault::Start(StartFault::ProfileMissing), 0, 0, NO, NO, ALL, AtOnce),
    row(52, Fault::Start(StartFault::ProfileCopyDamaged), 0, 0, NO, NO, ALL, AtOnce),
    row(53, Fault::Start(StartFault::ThrottleProfileLost), 0, 1, YES, NO, ALL, AtOnce),
    row(54, Fault::Start(StartFault::GripProfileLost), 0, 2, YES, NO, ALL, AtOnce),
    row(55, Fault::Start(StartFault::TravelOrStops), 0, 1, YES, NO, START, AtOnce),
    row(57, Fault::Start(StartFault::SpringSlow), 0, 1, YES, NO, START, AtOnce),
    row(56, Fault::Start(StartFault::MotorFailed), 0, 4, YES, NO, START, AtOnce),
    // 6. Процессор и программа
    row(61, Fault::Program(ProgramFault::Reset), 0, 0, NO, NO, ALL, AtOnce),
    row(62, Fault::Program(ProgramFault::TooManyResets), 0, 1, NO, NO, ALL, AtOnce),
    row(63, Fault::Program(ProgramFault::VoltageNotNumber), 0, 4, YES, NO, ALL, AtOnce),
    row(64, Fault::Program(ProgramFault::FlowMarkMissing), 0, 0, NO, NO, ALL, AtOnce),
    row(65, Fault::Program(ProgramFault::CycleLate), 0, 0, NO, NO, ALL, AtOnce),
    row(66, Fault::Program(ProgramFault::ProgramDamaged), 0, 4, YES, NO, ALL, AtOnce),
    // 7. Связь
    row(71, Fault::Link(LinkFault::EcuDataOld), 0, 0, NO, NO, NORMAL, AtOnce),
    row(72, Fault::Link(LinkFault::UsbDataLost), USB_TIMEOUT_MS, 0, NO, NO, ALL, AtOnce),
    // 8. Калибровка
    row(81, Fault::Calibration(CalibrationFault::EngineRunning), 0, 0, NO, YES, CAL_THROTTLE | CAL_GRIP, AtOnce),
    row(82, Fault::Calibration(CalibrationFault::ResultRejected), 0, 0, NO, NO, ALL, AtOnce),
];

/// Счётчик одной неисправности. Измерение и защита считают время одинаково, поэтому счётчик общий (MEAS-06, PROT-03).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FaultCounter {
    count: u32,
    good_cycles: u32,
}

impl FaultCounter {
    /// Неисправности ещё не было.
    pub const fn new() -> Self {
        Self { count: 0, good_cycles: 0 }
    }

    /// Учесть один цикл. Ответ «да»: условие длится дольше допустимого (PROT-03, PROT-04).
    pub fn update(&mut self, bad: bool, allowed_ms: u32, decay: Decay) -> bool {
        if bad {
            self.count = self.count.saturating_add(1).min(allowed_ms.saturating_add(1));
        } else {
            self.decrease(decay);
        }
        self.exceeds(allowed_ms)
    }

    /// Условие уже длится дольше допустимого.
    pub fn exceeds(&self, allowed_ms: u32) -> bool {
        self.count > allowed_ms
    }

    /// Уменьшить счётчик в исправном цикле по правилу строки (PROT-04).
    fn decrease(&mut self, decay: Decay) {
        match decay {
            AtOnce => self.count = 0,
            Gradual => {
                self.good_cycles = self.good_cycles.saturating_add(1);
                if self.good_cycles >= FAULT_DECAY_CYCLES {
                    self.good_cycles = 0;
                    self.count = self.count.saturating_sub(1);
                }
            }
            Never => {}
        }
    }

    /// Сохранить на время сброса (STRT-05).
    pub fn save(&self, to: &mut Writer) {
        to.u16(self.count.min(u32::from(u16::MAX)) as u16);
        to.u8(self.good_cycles as u8); // не больше `fault_decay_cycles`
    }

    /// Восстановить после сброса (STRT-05).
    pub fn load(from: &mut Reader) -> Option<Self> {
        Some(Self { count: from.u16()?.into(), good_cycles: from.u8()?.into() })
    }
}

/// Набор кодов неисправностей: один бит на код.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FaultCodes(u128);

impl FaultCodes {
    /// Добавить код в набор (PROT-15).
    pub fn add(&mut self, code: u8) {
        self.0 |= bit(code);
    }

    /// Убрать неисправность из набора (PROT-23).
    pub fn remove(&mut self, fault: Fault) {
        for row in FAULT_TABLE.iter().filter(|row| row.fault == fault) {
            self.0 &= !bit(row.code);
        }
    }

    /// Есть ли в наборе эта неисправность.
    pub fn has(self, fault: Fault) -> bool {
        self.0 != 0 && FAULT_TABLE.iter().any(|row| row.fault == fault && self.contains(row.code))
    }

    /// Есть ли код в наборе.
    pub fn contains(self, code: u8) -> bool {
        self.0 & bit(code) != 0
    }

    /// Разряд с номером кода равен единице, если код в наборе.
    pub fn bits(self) -> u128 {
        self.0
    }

    /// Все коды по возрастанию.
    pub fn iter(self) -> impl Iterator<Item = u8> {
        (0..128).filter(move |code| self.contains(*code))
    }

    /// Наибольший уровень среди строк с этими кодами (PROT-05).
    pub fn highest_level(self) -> u8 {
        if self.0 == 0 {
            return 0; // обычная езда: таблицу можно не читать
        }
        FAULT_TABLE.iter().filter(|row| self.contains(row.code)).map(|row| row.level).max().unwrap_or(0)
    }

    /// Сохранить на время сброса (STRT-05).
    pub fn save(self, to: &mut Writer) {
        to.u128(self.0);
    }

    /// Восстановить после сброса (STRT-05).
    pub fn load(from: &mut Reader) -> Option<Self> {
        from.u128().map(Self)
    }
}

/// Бит кода. У кода больше 127 бита нет: таких кодов в таблице не бывает.
fn bit(code: u8) -> u128 {
    1u128.checked_shl(u32::from(code)).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Допустимо 10 мс: на 10-м плохом цикле ещё «нет», на 11-м «да», больше 11 счётчик не растёт.
    #[test]
    fn counter_fires_after_allowed_time() {
        let mut counter = FaultCounter::default();
        for _ in 0..10 {
            assert!(!counter.update(true, 10, Gradual));
        }
        assert!(counter.update(true, 10, Gradual));
        for _ in 0..100 {
            counter.update(true, 10, Gradual);
        }
        assert_eq!(counter.count, 11);
    }

    /// Правило «сразу»: один исправный цикл обнуляет. «Никогда»: не меняется.
    #[test]
    fn counter_decay_rules() {
        let mut at_once = FaultCounter { count: 5, good_cycles: 0 };
        at_once.update(false, 10, AtOnce);
        assert_eq!(at_once.count, 0);

        let mut gradual = FaultCounter { count: 5, good_cycles: 0 };
        for _ in 0..20 {
            gradual.update(false, 10, Gradual);
        }
        assert_eq!(gradual.count, 3);

        let mut never = FaultCounter { count: 1, good_cycles: 0 };
        assert!(never.update(false, 0, Never));
    }

    /// Уровень 0 объяснять не нужно, а каждый уровень 2 и выше закреплён (архитектура, «Закреплённый уровень»).
    #[test]
    fn table_is_consistent() {
        for row in &FAULT_TABLE {
            assert!(row.level <= 4);
            assert!(row.level < 2 || row.latched, "код {}", row.code);
            assert!(row.allowed_ms < u32::from(u16::MAX), "счётчик кода {} не поместится в сохранённое состояние", row.code);
        }
        let mut codes: Vec<u8> = FAULT_TABLE.iter().map(|row| row.code).collect();
        codes.sort();
        codes.dedup();
        assert_eq!(codes.len(), FAULT_COUNT);
    }

    #[test]
    fn codes_set() {
        let mut codes = FaultCodes::default();
        assert_eq!(codes.highest_level(), 0);
        codes.add(12);
        codes.add(54);
        assert_eq!(codes.iter().collect::<Vec<_>>(), vec![12, 54]);
        assert_eq!(codes.highest_level(), 2);
    }
}
