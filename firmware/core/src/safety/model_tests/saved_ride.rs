//! Весь путь вместе с хранением: калибровка, выключение питания, стартовая проверка и езда по прочитанному паспорту.
//!
//! Порядок вызовов здесь тот, который обязан соблюдать слой платы (`docs/storage.ru.md`).
use super::*;
use crate::safety::faults::FAULT_COUNT;
use crate::safety::storage::{AREA_PIECES, Area, BLANK, KEPT_BYTES, KeptRecord, Memory, Piece, Storage};

/// Исправная память процессора.
struct Chip {
    pieces: [Vec<Piece>; 2],
    writes: u32,
}

impl Chip {
    fn new() -> Self {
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

/// Мотоцикл и слой платы, который хранит паспорта и записи.
struct Board {
    bike: Bike,
    chip: Chip,
    storage: Storage,
    /// Память, которую сброс не стирает.
    kept: [KeptRecord; FAULT_COUNT],
}

impl Board {
    /// Подали питание, процессор запустился. Зажигание ещё выключено.
    fn power_on(mut chip: Chip) -> Self {
        let mut storage = Storage::read(&chip);
        storage.put_in_order(&mut chip);
        Self { bike: Bike::parked(), chip, storage, kept: [[0; KEPT_BYTES]; FAULT_COUNT] }
    }

    fn give_profiles(&mut self) {
        let inputs = &mut self.bike.inputs;
        inputs.throttle_profile = Box::leak(Box::new(*self.storage.throttle_profile()));
        inputs.throttle_profile_status = self.storage.throttle_profile_status();
        (inputs.grip_profile, inputs.grip_profile_status) = (self.storage.grip_profile(), self.storage.grip_profile_status());
    }

    /// Один цикл: мотоцикл, затем хранение. Пишут не больше куска, и только когда моста нет, а режим «отключено» (STOR-05).
    fn cycle(&mut self, tick: impl FnOnce(&mut Bike)) {
        let writes = self.chip.writes;
        tick(&mut self.bike);
        let (last, records) = (&self.bike.last, self.bike.controller.fault_records());
        self.storage.step(&mut self.chip, last, records, self.bike.inputs.ignition_on);
        let off = last.mode == Mode::Off && !last.bridge_command.is_on();
        assert!(self.chip.writes == writes || (off && self.chip.writes == writes + 1), "{last:?}");
        if let Some((row, bytes)) = self.storage.record_to_keep(records) {
            self.kept[row] = bytes;
        }
    }

    fn run(&mut self, time_ms: u32) {
        for _ in 0..time_ms {
            self.cycle(Bike::tick);
        }
    }

    fn key_on(&mut self) {
        self.storage.begin_ride();
        self.give_profiles();
        self.cycle(Bike::key_on);
    }

    fn saved(&self) -> bool {
        self.storage.all_saved(self.bike.controller.fault_records(), self.bike.inputs.ignition_on)
    }

    /// Человек запускает калибровку и ждёт сообщения «сохранена». Ответ: сколько мс прошло от «принята» до «сохранена».
    fn calibrate(&mut self, command: HumanCommand) -> u32 {
        self.cycle(|bike| bike.command(command));
        while self.bike.last.calibration_status != CalibrationStatus::Accepted {
            let CalibrationStatus::Running { step } = self.bike.last.calibration_status else { panic!("{:?}", self.bike.last) };
            let open_grip = command == HumanCommand::CalibrateGrip && step.is_multiple_of(2);
            let target = if open_grip { 100.0 } else { 0.0 };
            self.bike.grip += (target - self.bike.grip).clamp(-1.0, 1.0);
            self.cycle(Bike::tick);
        }
        self.bike.grip = 0.0;
        (0..1000).find(|_| self.saved() || (self.cycle(Bike::tick), false).1).unwrap()
    }

    fn log(&self) -> Vec<(u32, u8, u8, u16)> {
        let faults = (0..).map_while(|index| self.storage.saved_fault(&self.chip, index));
        faults.map(|(ignition, record)| (ignition, record.code, record.detail, record.repeats)).collect()
    }
}

/// Память, в которой сохранены обе калибровки этой модели.
fn calibrated() -> Chip {
    let mut board = Board::power_on(Chip::new());
    board.key_on();
    board.bike.noise_raw = 10.0;
    board.run(600);
    assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Off, vec![51]));
    // паспорт, оглавление и исходный паспорт: по куску за цикл. В цикле «принята» режим ещё не «отключено»
    assert_eq!(board.calibrate(HumanCommand::CalibrateThrottle), 72 + 6 + 72);
    assert_eq!(board.calibrate(HumanCommand::CalibrateGrip), 6 + 6);
    assert_eq!(board.log(), [(1, 51, 3, 1)]);
    board.chip
}

/// STOR-01, CAL-09. Новая плата: паспортов нет, код 51. Калибруют заслонку и ручку, отключают питание. После включения
/// стартовая проверка проходит без кодов, заслонка следует за ручкой, коды 51…54 не появляются.
#[test]
fn calibrate_switch_off_and_ride() {
    let mut board = Board::power_on(calibrated());
    board.key_on();
    board.run(1200);
    board.bike.inputs.engine_rpm = 3000.0;
    board.run(200);
    assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Normal, vec![]));
    for grip in [40.0, 90.0, 5.0, 60.0] {
        board.bike.grip = grip;
        board.run(400);
        assert!((board.bike.throttle - grip).abs() < 1.0, "{grip} {}", board.bike.throttle);
    }
    assert_eq!((board.log().len(), board.saved()), (1, true));
}

/// STOR-19, STOR-08, STRT-04. Мост два раза сообщил о низком напряжении, между ними процессор сбросился. Мотоцикл едет, запись
/// одна. Зажигание выключили: в журнале обе неисправности, повторы посчитаны.
#[test]
fn reset_in_the_middle_of_a_ride() {
    let mut board = Board::power_on(calibrated());
    board.key_on();
    board.run(1200);
    board.bike.inputs.engine_rpm = 3000.0;
    board.bike.grip = 30.0;
    board.run(400);
    let blink = |board: &mut Board| {
        board.bike.inputs.bridge_status = BridgeStatus::Undervoltage;
        board.run(3);
        board.bike.inputs.bridge_status = BridgeStatus::Ok;
        board.run(50);
    };
    blink(&mut board);
    let writes = board.chip.writes;
    // сброс: из оперативной памяти остаются только сохранённое состояние и записи поездки
    let state = board.bike.controller.retained();
    board.storage = Storage::read(&board.chip);
    board.bike.controller = Controller::new(Some(&state));
    board.bike.controller.restore_fault_records(board.storage.recover_records(&board.kept));
    board.give_profiles();
    board.cycle(|bike| bike.start(StartKind::Reset));
    board.run(100);
    blink(&mut board);
    assert!((board.bike.throttle - 30.0).abs() < 1.0 && board.bike.last.mode == Mode::Normal);
    assert_eq!(board.chip.writes, writes, "в пути не пишут");
    board.bike.inputs.ignition_on = false;
    board.run(400);
    assert!(board.saved());
    assert_eq!(board.log(), [(2, 61, 0, 1), (2, 46, 0, 2), (1, 51, 3, 1)]);
}
