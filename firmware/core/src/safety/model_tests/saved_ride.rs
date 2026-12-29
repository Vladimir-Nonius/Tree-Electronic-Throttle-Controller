//! Весь путь вместе с хранением: калибровка, выключение питания, стартовая проверка и езда по прочитанному паспорту.
//!
//! Слой платы здесь: `bench`.
use super::bench::{Board, calibrated};
use super::*;
use crate::safety::storage::Storage;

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
