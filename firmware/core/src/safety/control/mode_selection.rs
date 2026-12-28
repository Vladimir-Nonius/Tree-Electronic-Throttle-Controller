//! Выбор режима: каждый цикл одна таблица назначает ровно один режим (`docs/control.ru.md`, «Выбор режима»).
use crate::safety::faults::{Fault, FaultCodes, MotionFault};
use crate::safety::limits::*;
use crate::safety::retained::{Reader, Writer};
use crate::safety::{AxisReading, HumanCommand, Measured, Mode, Previous, StartKind};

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
        Self { started: false, waits_for_start: false, calibration: None, last_mode: Mode::Off }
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
        // принятый запрос калибровки снимает закреплённый уровень, но защита сделает это позже в этом же цикле
        let request_accepted = measured.accepted_calibration().is_some();
        let (level, codes) =
            if request_accepted { (0, FaultCodes::default()) } else { (previous.reaction_level, previous.fault_codes) };
        let mode = if !measured.ignition_on || measured.human_command == HumanCommand::Stop {
            self.wait_for_start() // 1, CTRL-18
        } else if !self.started || self.waits_for_start || !measured.sensors_ready {
            Mode::Off // 2 и 3, STRT-21
        } else if level >= 4 {
            self.wait_for_start() // 4
        } else if level == 3 && !situation.open_loop_time_is_up {
            Mode::OpenLoopClosing // 5
        } else if level == 3 {
            self.wait_for_start() // 6
        } else if let Some(calibration) = self.calibration {
            if measured.calibration_allowed() { calibration } else { self.wait_for_start() } // 8 и 7, CAL-10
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
