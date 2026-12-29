//! Компьютер для проверок: читает кадры по их составу, как программа на ноутбуке, и передаёт свои.
use crate::safety::communication::Link;
use crate::safety::communication::bench_commands::{COMMAND, MOTION};
use crate::safety::communication::frame::{Frame, FrameReceiver, WIRE_BYTES};
use crate::safety::limits::USB_QUEUE_FRAMES;
use crate::safety::recording::{Recording, Row};
use std::collections::VecDeque;

pub struct Computer {
    /// Очередь платы: кадры, которые ждут передачи.
    pub queue: VecDeque<Frame>,
    pub connected: bool,
    /// Программа зависла: порт открыт, но его никто не читает.
    pub frozen: bool,
    recording: Recording,
    pub cycles: Vec<Row>,
    /// Остальные кадры по порядку.
    pub others: Vec<(char, Row)>,
    /// Записи журнала кончились.
    pub log_ended: bool,
    /// Кадры от компьютера, которые плата ещё не взяла.
    pub commands: VecDeque<Frame>,
}

impl Link for Computer {
    fn connected(&self) -> bool {
        self.connected
    }

    fn send(&mut self, frame: &Frame) -> bool {
        let fits = self.queue.len() < USB_QUEUE_FRAMES;
        if fits {
            self.queue.push_back(*frame);
        }
        fits
    }
}

impl Computer {
    pub fn new() -> Self {
        Self {
            queue: VecDeque::new(),
            connected: false,
            frozen: false,
            recording: Recording::default(),
            cycles: vec![],
            others: vec![],
            log_ended: false,
            commands: VecDeque::new(),
        }
    }

    /// USB успевает передать десять кадров за миллисекунду.
    pub fn read(&mut self) {
        let count = if self.connected && !self.frozen { self.queue.len().min(10) } else { 0 };
        for frame in self.queue.drain(..count).collect::<Vec<_>>() {
            let (mut wire, mut receiver) = ([0; WIRE_BYTES], FrameReceiver::new());
            let received = frame.pack(&mut wire).iter().filter_map(|byte| receiver.receive(*byte)).last().unwrap();
            let (sign, data) = received.split().unwrap();
            match self.recording.read(char::from(sign), data) {
                None => {}
                Some(('C', row)) => self.cycles.push(row),
                Some(('S', row)) if row.is_empty() => self.log_ended = true,
                Some(other) => self.others.push(other),
            }
        }
    }

    pub fn next_command(&mut self) -> Option<Frame> {
        self.commands.pop_front()
    }

    pub fn command(&mut self, number: u8) {
        self.commands.push_back(Frame::new(COMMAND, |to| to.u8(number)));
    }

    /// Положения с номерами подряд, начиная с `number`: по двадцать в кадре.
    pub fn motion(&mut self, number: u32, positions: &[f32]) {
        for (frame, positions) in (0..).zip(positions.chunks(20)) {
            self.commands.push_back(Frame::new(MOTION, |to| {
                to.u32(number + 20 * frame);
                positions.iter().for_each(|position| to.f32(*position));
            }));
        }
    }

    pub fn last(&self, sign: char) -> &Row {
        &self.others.iter().rev().find(|(found, _)| *found == sign).unwrap().1
    }
}
