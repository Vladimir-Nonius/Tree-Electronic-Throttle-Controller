//! Команды стенда: кнопка KEY и компьютер (`docs/communication.ru.md`, «Движение по команде компьютера»).
//!
//! Слой платы мотоцикла берёт отсюда только запросы на чтение и две калибровки (BRD-04, IND-08).
use super::computer_motion::ComputerMotion;
use super::frame::Frame;
use crate::safety::retained::Reader;
use crate::safety::{HumanCommand, Mode, StartKind};

/// Знаки кадров, которые передаёт компьютер.
pub const COMMAND: u8 = b'H';
pub const MOTION: u8 = b'M';

/// Что компьютер просит прочитать. Выполняет это индикация и связь (IND-16).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReadRequest {
    /// Состав кадров, паспорта и неисправности этой поездки.
    Everything,
    /// Журнал неисправностей контроллера.
    FaultLog,
}

#[derive(Debug)]
pub struct BenchCommands {
    motion: ComputerMotion,
    /// Команда, которая ждёт ближайшего цикла.
    human_command: HumanCommand,
    /// Кнопка KEY включает зажигание, «стоп» выключает. Пока оно выключено, компьютер может только читать (IND-15).
    ignition_on: bool,
    program_must_stop: bool,
}

impl BenchCommands {
    /// `ignition_on`: поездка продолжается после сброса.
    pub const fn new(ignition_on: bool) -> Self {
        Self { motion: ComputerMotion::new(), human_command: HumanCommand::None, ignition_on, program_must_stop: false }
    }

    /// Пришёл кадр от компьютера. `mode`: режим прошлого цикла. Незнакомое пропускают.
    pub fn receive(&mut self, frame: &Frame, mode: Mode) -> Option<ReadRequest> {
        let (sign, data) = frame.split()?;
        let mut data = Reader::new(data);
        match sign {
            MOTION if self.ignition_on => self.motion.receive(data.u32()?, core::iter::from_fn(|| data.f32()), mode),
            COMMAND => match data.u8()? {
                1 => self.stop(),
                2 => self.calibrate(HumanCommand::CalibrateThrottle),
                3 => self.calibrate(HumanCommand::CalibrateGrip),
                4 => return Some(ReadRequest::Everything),
                5 => return Some(ReadRequest::FaultLog),
                6 => self.program_must_stop = true,
                _ => {}
            },
            _ => {}
        }
        None
    }

    /// Человек нажал KEY. В режиме «отключено» это включение зажигания, в любом другом «стоп».
    pub fn key_pressed(&mut self, mode: Mode) -> StartKind {
        if mode != Mode::Off {
            self.stop();
            return StartKind::None;
        }
        self.ignition_on = true;
        StartKind::Ignition
    }

    fn stop(&mut self) {
        self.motion.stop();
        (self.human_command, self.ignition_on) = (HumanCommand::Stop, false);
    }

    fn calibrate(&mut self, command: HumanCommand) {
        if self.ignition_on {
            self.human_command = command;
        }
    }

    pub fn ignition_on(&self) -> bool {
        self.ignition_on
    }

    /// Компьютер попросил остановить программу, чтобы проверить watchdog.
    pub fn program_must_stop(&self) -> bool {
        self.program_must_stop
    }

    /// Команда для этого цикла: она действует один цикл.
    pub fn human_command(&mut self) -> HumanCommand {
        core::mem::replace(&mut self.human_command, HumanCommand::None)
    }

    /// Положение, которое просит компьютер в этом цикле.
    pub fn computer_request_pct(&mut self, mode: Mode) -> Option<f32> {
        self.motion.next(mode)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn command(number: u8) -> Frame {
        Frame::new(COMMAND, |to| to.u8(number))
    }

    fn motion(number: u32, positions: &[f32]) -> Frame {
        Frame::new(MOTION, |to| {
            to.u32(number);
            positions.iter().for_each(|position| to.f32(*position));
        })
    }

    /// IND-15. После «стоп», с кнопки или с компьютера, компьютер не движет заслонку и не начинает калибровку, пока человек не
    /// нажмёт KEY. Прочитать он может всегда.
    #[test]
    fn after_stop_only_key_starts() {
        for by_key in [false, true] {
            let mut commands = BenchCommands::new(false);
            commands.receive(&motion(0, &[40.0]), Mode::Normal);
            assert_eq!(
                (commands.computer_request_pct(Mode::Normal), commands.ignition_on()),
                (None, false),
                "KEY ещё не нажимали"
            );
            assert_eq!(commands.key_pressed(Mode::Off), StartKind::Ignition);
            assert!(commands.ignition_on());
            commands.receive(&motion(0, &[10.0, 20.0, 30.0]), Mode::Normal);
            assert_eq!(commands.computer_request_pct(Mode::Normal), Some(10.0));
            if by_key {
                assert_eq!(commands.key_pressed(Mode::Normal), StartKind::None);
            } else {
                commands.receive(&command(1), Mode::Normal);
            }
            assert_eq!((commands.human_command(), commands.human_command()), (HumanCommand::Stop, HumanCommand::None));
            assert!(!commands.ignition_on());
            for number in [2, 3] {
                commands.receive(&command(number), Mode::Off);
                assert_eq!(commands.human_command(), HumanCommand::None);
            }
            for number in [3, 0] {
                commands.receive(&motion(number, &[40.0]), Mode::Normal);
                assert_eq!(commands.computer_request_pct(Mode::Normal), None);
            }
            assert_eq!(commands.receive(&command(5), Mode::Off), Some(ReadRequest::FaultLog));
            assert_eq!(commands.key_pressed(Mode::Off), StartKind::Ignition);
            commands.receive(&command(2), Mode::Normal);
            assert_eq!(commands.human_command(), HumanCommand::CalibrateThrottle);
            commands.receive(&motion(0, &[40.0]), Mode::Normal);
            assert_eq!(commands.computer_request_pct(Mode::Normal), Some(40.0));
        }
    }

    /// Незнакомые и обрезанные кадры ничего не делают.
    #[test]
    fn unknown_frames_do_nothing() {
        let mut commands = BenchCommands::new(true);
        let short = Frame::new(MOTION, |to| to.u16(0));
        for frame in [command(0), command(77), Frame::new(COMMAND, |_| ()), short, Frame::new(b'?', |to| to.u8(1))] {
            assert_eq!(commands.receive(&frame, Mode::Normal), None);
            assert_eq!((commands.human_command(), commands.computer_request_pct(Mode::Normal)), (HumanCommand::None, None));
        }
    }
}
