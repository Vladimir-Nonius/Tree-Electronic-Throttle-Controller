//! Слой платы для проверок: память, кнопка KEY, очередь к компьютеру.
//!
//! Порядок вызовов здесь тот, который обязан соблюдать настоящий слой платы (`docs/storage.ru.md`, `docs/communication.ru.md`).
use super::computer::Computer;
use super::*;
use crate::safety::communication::bench_commands::BenchCommands;
use crate::safety::communication::{Communication, Facts};
use crate::safety::faults::FAULT_COUNT;
use crate::safety::storage::{AREA_PIECES, Area, BLANK, KEPT_BYTES, KeptRecord, Memory, Piece, Storage};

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

/// Мотоцикл и слой платы стенда.
pub struct Board {
    pub bike: Bike,
    pub chip: Chip,
    pub storage: Storage,
    /// Память, которую сброс не стирает.
    pub kept: [KeptRecord; FAULT_COUNT],
    pub commands: BenchCommands,
    pub communication: Communication,
    pub computer: Computer,
}

impl Board {
    /// Подали питание, процессор запустился. Зажигание ещё выключено.
    pub fn power_on(mut chip: Chip) -> Self {
        let mut storage = Storage::read(&chip);
        storage.put_in_order(&mut chip);
        Self {
            bike: Bike::parked(),
            chip,
            storage,
            kept: [[0; KEPT_BYTES]; FAULT_COUNT],
            commands: BenchCommands::new(),
            communication: Communication::new("проверка"),
            computer: Computer::new(),
        }
    }

    pub fn give_profiles(&mut self) {
        let inputs = &mut self.bike.inputs;
        inputs.throttle_profile = Box::leak(Box::new(*self.storage.throttle_profile()));
        inputs.throttle_profile_status = self.storage.throttle_profile_status();
        (inputs.grip_profile, inputs.grip_profile_status) = (self.storage.grip_profile(), self.storage.grip_profile_status());
    }

    /// Один цикл: что пришло от компьютера, мотоцикл, хранение, индикация и связь.
    ///
    /// Пишут не больше куска, и только когда моста нет, а режим «отключено» (STOR-05).
    pub fn cycle(&mut self, tick: impl FnOnce(&mut Bike)) {
        let mode = self.bike.last.mode;
        while let Some(frame) = self.computer.next_command() {
            if let Some(request) = self.commands.receive(&frame, mode) {
                self.communication.asked(request);
            }
        }
        self.bike.inputs.human_command = self.commands.human_command();
        self.bike.inputs.computer_request_pct = self.commands.computer_request_pct(mode);
        let writes = self.chip.writes;
        tick(&mut self.bike);
        let (last, records) = (&self.bike.last, self.bike.controller.fault_records());
        self.storage.step(&mut self.chip, last, records, self.bike.inputs.ignition_on);
        let off = last.mode == Mode::Off && !last.bridge_command.is_on();
        assert!(self.chip.writes == writes || (off && self.chip.writes == writes + 1), "{last:?}");
        if let Some((row, bytes)) = self.storage.record_to_keep(records) {
            self.kept[row] = bytes;
        }
        let facts = Facts {
            inputs: &self.bike.used_inputs,
            outputs: last,
            fault_records: records,
            ignition_number: self.storage.ignition_number(),
            all_saved: self.saved(),
            cycle_time_us: 123,
            cycle_jitter_us: 4,
        };
        let saved_fault = |index| self.storage.saved_fault(&self.chip, index);
        let comm_status = self.communication.step(&facts, saved_fault, &mut self.computer);
        self.bike.controller.note_comm_status(comm_status);
        self.computer.read();
    }

    pub fn run(&mut self, time_ms: u32) {
        for _ in 0..time_ms {
            self.cycle(Bike::tick);
        }
    }

    pub fn key_on(&mut self) {
        self.storage.begin_ride();
        self.give_profiles();
        self.cycle(Bike::key_on);
    }

    /// Человек нажал кнопку KEY.
    pub fn press_key(&mut self) {
        if self.commands.key_pressed(self.bike.last.mode) == StartKind::Ignition { self.key_on() } else { self.run(1) }
    }

    pub fn saved(&self) -> bool {
        self.storage.all_saved(self.bike.controller.fault_records(), self.bike.inputs.ignition_on)
    }

    /// Человек крутит ручку так, как просит калибровка ручки.
    pub fn follow_grip_calibration(&mut self) {
        let step = self.bike.last.calibration_status.step();
        let open = self.bike.last.mode == Mode::GripCalibration && step > 0 && step.is_multiple_of(2);
        let target = if open { 100.0 } else { 0.0 };
        self.bike.grip += (target - self.bike.grip).clamp(-1.0, 1.0);
    }

    /// Человек запускает калибровку и ждёт сообщения «сохранена». Ответ: сколько мс прошло от «принята» до «сохранена».
    pub fn calibrate(&mut self, command: HumanCommand) -> u32 {
        self.cycle(|bike| bike.command(command));
        while self.bike.last.calibration_status != CalibrationStatus::Accepted {
            assert!(matches!(self.bike.last.calibration_status, CalibrationStatus::Running { .. }), "{:?}", self.bike.last);
            self.follow_grip_calibration();
            self.cycle(Bike::tick);
        }
        self.bike.grip = 0.0;
        (0..1000).find(|_| self.saved() || (self.cycle(Bike::tick), false).1).unwrap()
    }

    pub fn log(&self) -> Vec<(u32, u8, u8, u16)> {
        let faults = self.storage.saved_faults(&self.chip);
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
    board.key_on();
    board.bike.noise_raw = 10.0;
    board.run(600);
    assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Off, vec![51]));
    // паспорт, оглавление и исходный паспорт: по куску за цикл. В цикле «принята» режим ещё не «отключено»
    assert_eq!(board.calibrate(HumanCommand::CalibrateThrottle), 72 + 8 + 72);
    assert_eq!(board.calibrate(HumanCommand::CalibrateGrip), 6 + 8);
    assert_eq!(board.log(), [(1, 51, 3, 1)]);
    board.chip
}
