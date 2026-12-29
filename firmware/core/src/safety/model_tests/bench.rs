//! Стенд для проверок: вместо выводов и регистров модель заслонки, память и компьютер.
use super::computer::Computer;
use super::*;
use crate::safety::board_layer::bench::{Bench, Sensed};
use crate::safety::board_layer::bridge_duty;
use crate::safety::board_layer::kept::Kept;
use crate::safety::storage::{AREA_PIECES, Area, BLANK, Memory, Piece};

/// Исправная память процессора.
#[derive(Clone)]
pub struct Chip {
    pieces: [Vec<Piece>; 2],
    pub writes: u32,
}

impl Chip {
    pub fn new() -> Self {
        Self { pieces: [vec![BLANK; AREA_PIECES], vec![BLANK; AREA_PIECES]], writes: 0 }
    }
}

impl Memory for Chip {
    fn read(&self, area: Area, piece: usize) -> Option<Piece> {
        self.pieces[usize::from(area == Area::Second)].get(piece).copied()
    }

    fn write(&mut self, area: Area, piece: usize, value: Piece) -> bool {
        self.writes += 1;
        self.pieces[usize::from(area == Area::Second)][piece] = value;
        true
    }

    fn erase(&mut self, area: Area) {
        self.pieces[usize::from(area == Area::Second)].fill(BLANK);
    }
}

/// Стенд: модель заслонки, память, кнопка KEY и компьютер. Порядок вызовов в цикле тот же, что у платы: `board_layer::bench`.
pub struct Board {
    pub bike: Bike,
    pub chip: Chip,
    pub bench: Bench,
    /// Память, которую сброс не стирает.
    pub kept: Kept,
    pub computer: Computer,
}

impl Board {
    pub const PROGRAM_CHECKSUM: u32 = 0x7E7C;

    /// Подали питание, процессор запустился. Зажигание ещё выключено.
    pub fn power_on(mut chip: Chip) -> Self {
        let mut kept = Kept::new();
        let (mut bike, mut controller) = (Bike::parked(), None);
        let bench = Bench::start("проверка", Self::PROGRAM_CHECKSUM, false, &mut chip, &mut kept, &mut controller);
        bike.controller = controller.unwrap();
        Self { bike, chip, bench, kept, computer: Computer::new() }
    }

    /// Процессор сбросился и запустился заново через 15 мс. `by_itself`: это watchdog, а не кнопка RESET.
    pub fn reset(&mut self, by_itself: bool) {
        for _ in 0..15 {
            self.bike.time_ms += 1;
            self.bike.move_throttle(None);
        }
        self.bike.bridge_was_on = false;
        self.start(Self::PROGRAM_CHECKSUM, by_itself);
    }

    /// Процессор запустился, оперативная память осталась. Программа могла быть и другой.
    pub fn start(&mut self, program_checksum: u32, by_itself: bool) {
        let mut controller = None;
        self.bench = Bench::start("проверка", program_checksum, by_itself, &mut self.chip, &mut self.kept, &mut controller);
        self.bike.controller = controller.unwrap();
    }

    pub fn cycle(&mut self, key_pressed: bool) {
        self.bike.before_cycle();
        let writes = self.chip.writes;
        let sensed = Sensed { inputs: self.bike.inputs, key_pressed, cycle_time_us: 123, cycle_jitter_us: 4 };
        let controller = &mut self.bike.controller;
        let supply_v = self.bike.inputs.supply_v;
        let mut duty = None;
        let outputs = self.bench.cycle(controller, &sensed, &mut self.chip, &mut self.kept, &mut self.computer, |command| {
            duty = bridge_duty(command, supply_v);
        });
        // мотор получает ровно те вольты, которые вычислило управление (BRD-08)
        let volts = duty.map(|duty| duty * supply_v);
        let wrong_v = volts.zip(outputs.bridge_command.motor_voltage_v()).map_or(0.0, |(given, asked)| (given - asked).abs());
        assert!(volts.is_some() == outputs.bridge_command.is_on() && wrong_v < 1e-4, "{outputs:?} {volts:?}");
        assert!(self.bench.answer_is_right(&outputs), "{outputs:?}");
        // пишут не больше куска, и только когда моста нет, а режим «отключено» (STOR-05)
        let off = outputs.mode == Mode::Off && !outputs.bridge_command.is_on();
        assert!(self.chip.writes == writes || (off && self.chip.writes == writes + 1), "{outputs:?}");
        self.bike.after_cycle(outputs);
        self.computer.read();
    }

    pub fn run(&mut self, time_ms: u32) {
        for _ in 0..time_ms {
            self.cycle(false);
        }
    }

    /// Человек нажал кнопку KEY: в режиме «отключено» это включение зажигания, в любом другом «стоп».
    pub fn press_key(&mut self) {
        self.cycle(true);
    }

    pub fn saved(&self) -> bool {
        self.bench.all_saved(self.bike.controller.fault_records())
    }

    /// Человек крутит ручку так, как просит калибровка ручки.
    pub fn follow_grip_calibration(&mut self) {
        let step = self.bike.last.calibration_status.step();
        let open = self.bike.last.mode == Mode::GripCalibration && step > 0 && step.is_multiple_of(2);
        let target = if open { 100.0 } else { 0.0 };
        self.bike.grip += (target - self.bike.grip).clamp(-1.0, 1.0);
    }

    /// Человек запускает калибровку с компьютера, 2 заслонки или 3 ручки, и ждёт сообщения «сохранена». Ответ: сколько мс
    /// прошло от «принята» до «сохранена».
    pub fn calibrate(&mut self, command: u8) -> u32 {
        self.computer.command(command);
        self.run(1);
        while self.bike.last.calibration_status != CalibrationStatus::Accepted {
            assert!(matches!(self.bike.last.calibration_status, CalibrationStatus::Running { .. }), "{:?}", self.bike.last);
            self.follow_grip_calibration();
            self.run(1);
        }
        self.bike.grip = 0.0;
        (0..1000).find(|_| self.saved() || (self.run(1), false).1).unwrap()
    }

    pub fn log(&self) -> Vec<(u32, u8, u8, u16)> {
        let faults = self.bench.storage().saved_faults(&self.chip);
        faults.map(|(ignition, record)| (ignition, record.code, record.detail, record.repeats)).collect()
    }

    /// Стенд после стартовой проверки, заслонка следует за ручкой. Компьютер подключён и знает состав кадров.
    pub fn ready() -> Self {
        let mut board = Self::power_on(calibrated());
        board.computer.connected = true;
        board.computer.command(4);
        board.press_key();
        board.run(1400);
        assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Normal, vec![]));
        board
    }
}

/// Память, в которой сохранены обе калибровки этой модели.
pub fn calibrated() -> Chip {
    let mut board = Board::power_on(Chip::new());
    board.press_key();
    board.bike.noise_raw = 10.0;
    board.run(600);
    assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Off, vec![51]));
    // паспорт, оглавление и исходный паспорт: по куску за цикл. В цикле «принята» режим ещё не «отключено»
    assert_eq!(board.calibrate(2), 72 + 8 + 72);
    assert_eq!(board.calibrate(3), 6 + 8);
    assert_eq!(board.log(), [(1, 51, 3, 1)]);
    board.chip
}
