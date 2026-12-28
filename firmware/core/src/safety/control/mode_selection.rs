//! Выбор режима: каждый цикл одна таблица назначает ровно один режим (`docs/control.ru.md`, «Выбор режима»).
use super::calibration_checks::fault_found;
use crate::safety::faults::{Fault, FaultCodes, MotionFault};
use crate::safety::limits::*;
use crate::safety::retained::{Reader, Writer};
use crate::safety::{AxisReading, CalibrationReason, HumanCommand, Measured, Mode, Previous, Rejection, StartKind};

/// Память выбора режима. Время закрытия без обратной связи и этап стартовой проверки помнят сами эти режимы.
#[derive(Clone, Copy, Debug)]
pub struct ModeSelection {
    /// Событие старта или принятый запрос калибровки уже были. До них управление отключено (CTRL-15).
    started: bool,
    /// «Отключено, теперь ждёт старта». До события старта здесь то, что сохранил прошлый запуск процессора: сброс
    /// ожидание старта не отменяет (CTRL-21).
    waits_for_start: bool,
    /// Режим калибровки, которая идёт.
    calibration: Option<Mode>,
    /// Почему в этом цикле прервали калибровку. `None`: её не прерывали или остановил человек.
    interruption: Option<Rejection>,
    last_mode: Mode,
}

/// Что выбору режима сообщают остальные части управления.
#[derive(Clone, Copy, Debug)]
pub struct Situation {
    pub setpoint_pct: f32,
    /// r_max: наибольшее недавнее задание.
    pub setpoint_lag_max_pct: f32,
    pub start_check_finished: bool,
    /// Время закрытия без обратной связи вышло.
    pub open_loop_time_is_up: bool,
}

impl ModeSelection {
    /// Процессор запущен, события старта ещё не было.
    pub fn new() -> Self {
        Self { started: false, waits_for_start: false, calibration: None, interruption: None, last_mode: Mode::Off }
    }

    /// Событие старта. Без паспорта заслонки или ручки разрешена только калибровка.
    pub fn start(&mut self, start_kind: StartKind, profiles_exist: bool) {
        let still_waits = start_kind == StartKind::Reset && self.waits_for_start;
        *self = Self { started: true, waits_for_start: !profiles_exist || still_waits, ..Self::new() };
    }

    /// Принят запрос калибровки (CAL-01).
    pub fn start_calibration(&mut self, calibration: Mode) {
        (self.started, self.waits_for_start, self.calibration) = (true, false, Some(calibration));
    }

    /// Калибровка закончилась: чтобы ехать, нужен новый старт.
    pub fn finish_calibration(&mut self) {
        self.wait_for_start();
    }

    /// Режим по первой подходящей строке таблицы (CTRL-08, CTRL-16). Номера строк из главы.
    /// Уровень реакции и коды из прошлого цикла: защита работает после управления.
    pub fn choose(&mut self, measured: &Measured, previous: &Previous, situation: &Situation) -> Mode {
        let (level, codes) = (previous.reaction_level, previous.fault_codes);
        self.interruption = None;
        let mode = if !measured.ignition_on || measured.human_command == HumanCommand::Stop {
            self.wait_for_start() // 1, CTRL-18
        } else if !self.started || self.waits_for_start || !measured.sensors_ready {
            Mode::Off // 2 и 3, STRT-21
        } else if level == 3 && !situation.open_loop_time_is_up {
            self.interrupt_calibration(fault_found(codes));
            Mode::OpenLoopClosing // 5
        } else if level >= 3 {
            self.interrupt_calibration(fault_found(codes));
            self.wait_for_start() // 4 и 6
        } else if self.calibration.is_some() && !measured.calibration_allowed() {
            self.interrupt_calibration(Some(engine_rejection(measured)));
            self.wait_for_start() // 7, CAL-10
        } else if let Some(calibration) = self.calibration {
            calibration // 8
        } else if !situation.start_check_finished {
            Mode::StartCheck // 9
        } else if self.must_force_closing(&measured.position, codes, situation) {
            Mode::ForcedClosing // 10
        } else {
            Mode::Normal // 11
        };
        self.last_mode = mode;
        mode
    }

    /// Калибровку прервали не она сама и не человек: причину называет выбор режима (CAL-15).
    fn interrupt_calibration(&mut self, reason: Option<Rejection>) {
        if self.calibration.take().is_some() {
            self.interruption = reason;
        }
    }

    /// Почему в этом цикле прервали калибровку.
    pub fn interruption(&self) -> Option<Rejection> {
        self.interruption
    }

    /// «Отключено, теперь ждёт старта». До события старта сохранённое значение не изменяют.
    fn wait_for_start(&mut self) -> Mode {
        (self.waits_for_start, self.calibration) = (self.waits_for_start || self.started, None);
        Mode::Off
    }

    /// Условие принудительного закрытия (CTRL-09). Начинают, как защита в коде 31, от наибольшего недавнего задания:
    /// исправная заслонка всегда немного отстаёт. Продолжают почти до самого задания, иначе режимы сменялись бы каждый цикл.
    fn must_force_closing(&self, position: &AxisReading, fault_codes: FaultCodes, situation: &Situation) -> bool {
        let limit_pct = if self.last_mode == Mode::ForcedClosing {
            situation.setpoint_pct + STOP_TOLERANCE_PCT
        } else if fault_codes.has(Fault::Motion(MotionFault::OpenTooFar)) {
            situation.setpoint_lag_max_pct + OVERSHOOT_PCT
        } else {
            return false;
        };
        position.every_valid_sensor(|pct| pct > limit_pct)
    }

    /// Сброс, который прервал калибровку, тоже оставляет управление ждать старта (CTRL-21).
    pub fn save(&self, to: &mut Writer) {
        to.bool(self.waits_for_start || self.calibration.is_some());
    }

    pub fn load(from: &mut Reader) -> Option<Self> {
        Some(Self { waits_for_start: from.bool()?, ..Self::new() })
    }
}

/// Во время калибровки появились обороты (CAL-10). Недостоверным оборотам верить нельзя, поэтому называют не их, а молчание ЭБУ.
fn engine_rejection(measured: &Measured) -> Rejection {
    if measured.engine_rpm_valid {
        Rejection { reason: CalibrationReason::EngineTurns, measured: measured.engine_rpm, limit: CALIBRATION_MAX_RPM }
    } else {
        Rejection { reason: CalibrationReason::EngineUnknown, measured: 0.0, limit: 0.0 }
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::measured;
    use super::*;

    /// Едем, стартовая проверка закончена, задание 20 %, недавно было 30 %.
    fn riding() -> (ModeSelection, Situation) {
        let mut selection = ModeSelection::new();
        selection.start(StartKind::Reset, true);
        let setpoints =
            Situation { setpoint_pct: 20.0, setpoint_lag_max_pct: 30.0, start_check_finished: true, open_loop_time_is_up: false };
        (selection, setpoints)
    }

    /// Строки 1, 4, 6 и 7: «отключено, теперь ждёт старта». Причина длилась один цикл, но сама тяга не возвращается.
    #[test]
    fn one_cycle_is_enough_to_wait_for_start() {
        let calm = measured(20.0, StartKind::None);
        let key_off = Measured { ignition_on: false, ..calm };
        let engine_turns = Measured { engine_rpm: 80.0, ..calm };
        for (row, input, level, calibrates) in
            [(1, key_off, 0, false), (4, calm, 4, false), (6, calm, 3, false), (7, engine_turns, 0, true)]
        {
            let (mut selection, mut situation) = riding();
            assert_eq!(selection.choose(&calm, &Previous::unknown(), &situation), Mode::Normal);
            if calibrates {
                selection.start_calibration(Mode::GripCalibration);
            }
            situation.open_loop_time_is_up = true;
            let previous = Previous { reaction_level: level, ..Previous::unknown() };
            assert_eq!(selection.choose(&input, &previous, &situation), Mode::Off, "строка {row}");
            assert_eq!(selection.choose(&calm, &Previous::unknown(), &situation), Mode::Off, "после строки {row}");
        }
    }

    /// CAL-15. Калибровку прервали строки 4–7: причина названа в том же цикле и больше не повторяется. Кодов несколько: называют
    /// код с наибольшим уровнем. Обороты недостоверны: называют не их число, а молчание ЭБУ. Строка 1 причины не называет,
    /// калибровка без событий продолжается.
    #[test]
    fn interrupted_calibration_has_a_reason() {
        let calm = measured(20.0, StartKind::None);
        let key_off = Measured { ignition_on: false, ..calm };
        let engine_turns = Measured { engine_rpm: 80.0, ..calm };
        let ecu_silent = Measured { engine_rpm_valid: false, ..engine_turns };
        let fault = |code| Some(Rejection { reason: CalibrationReason::FaultFound, measured: code, limit: 0.0 });
        let engine = Some(Rejection { reason: CalibrationReason::EngineTurns, measured: 80.0, limit: 50.0 });
        let unknown = Some(Rejection { reason: CalibrationReason::EngineUnknown, measured: 0.0, limit: 0.0 });
        for (input, level, codes, time_is_up, mode, expected) in [
            (calm, 0, &[][..], false, Mode::ThrottleCalibration, None),
            (key_off, 0, &[], false, Mode::Off, None),
            (calm, 4, &[42, 43], false, Mode::Off, fault(43.0)),
            (calm, 3, &[23, 24], false, Mode::OpenLoopClosing, fault(23.0)),
            (calm, 3, &[23], true, Mode::Off, fault(23.0)),
            (engine_turns, 0, &[], false, Mode::Off, engine),
            (ecu_silent, 0, &[], false, Mode::Off, unknown),
        ] {
            let (mut selection, mut situation) = riding();
            selection.start_calibration(Mode::ThrottleCalibration);
            assert_eq!(selection.choose(&calm, &Previous::unknown(), &situation), Mode::ThrottleCalibration);
            situation.open_loop_time_is_up = time_is_up;
            let mut previous = Previous { reaction_level: level, ..Previous::unknown() };
            codes.iter().for_each(|code| previous.fault_codes.add(*code));
            assert_eq!((selection.choose(&input, &previous, &situation), selection.interruption()), (mode, expected));
            selection.choose(&input, &previous, &situation);
            assert_eq!(selection.interruption(), None);
        }
    }

    /// Строка 10, CTRL-09. С кодом 31 закрытие начинают, когда заслонка выше наибольшего недавнего задания больше чем на 5 %.
    /// Продолжают, пока она выше самого задания больше чем на 2 %. Без кода 31 не начинают.
    #[test]
    fn where_forced_closing_starts_and_ends() {
        for (code_31, closes, position, expected) in [
            (true, false, 34.9, Mode::Normal),
            (true, false, 35.1, Mode::ForcedClosing),
            (false, false, 90.0, Mode::Normal),
            (true, true, 22.1, Mode::ForcedClosing),
            (true, true, 21.9, Mode::Normal),
        ] {
            let (mut selection, situation) = riding();
            let mut previous = Previous::unknown();
            if code_31 {
                previous.fault_codes.add(31);
            }
            if closes {
                assert_eq!(selection.choose(&measured(90.0, StartKind::None), &previous, &situation), Mode::ForcedClosing);
            }
            assert_eq!(selection.choose(&measured(position, StartKind::None), &previous, &situation), expected, "{position}");
        }
    }
}
