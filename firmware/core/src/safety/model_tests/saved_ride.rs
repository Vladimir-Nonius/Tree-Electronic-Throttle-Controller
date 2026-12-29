//! Весь путь вместе с хранением: калибровка, выключение питания, стартовая проверка и езда по прочитанному паспорту.
//!
//! Стенд с моделью заслонки: `bench`.
use super::bench::{Board, calibrated};
use super::*;
use crate::safety::board_layer::bench::BENCH_INPUTS;

/// STOR-01, CAL-09. Новая плата: паспортов нет, код 51. Калибруют заслонку и ручку, отключают питание. После включения
/// стартовая проверка проходит без кодов, заслонка следует за ручкой, коды 51…54 не появляются.
#[test]
fn calibrate_switch_off_and_ride() {
    let mut board = Board::power_on(calibrated());
    board.press_key();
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
    board.press_key();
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
    board.reset(true);
    board.run(1);
    assert_eq!(board.bike.codes(), [61]);
    board.run(100);
    blink(&mut board);
    assert!((board.bike.throttle - 30.0).abs() < 1.0 && board.bike.last.mode == Mode::Normal);
    assert_eq!(board.chip.writes, writes, "в пути не пишут");
    board.press_key();
    board.run(400);
    assert!(board.saved());
    assert_eq!(board.log(), [(2, 61, 0, 1), (2, 46, 0, 2), (1, 51, 3, 1)]);
}

/// Едем с открытой ручкой на стенде.
fn riding(grip: f32) -> Board {
    let mut board = Board::ready();
    board.bike.grip = grip;
    board.run(400);
    assert!((board.bike.throttle - grip).abs() < 1.0);
    board
}

/// STRT-01, STRT-04, STRT-20. Watchdog сбросил процессор: контроллер сам продолжает вести заслонку, событие длится один цикл.
#[test]
fn watchdog_reset_continues_the_ride() {
    let mut board = riding(60.0);
    board.reset(true);
    board.run(1);
    assert_eq!((board.bike.codes(), board.bike.last.bridge_command.is_on()), (vec![61], true));
    board.run(300);
    assert!((board.bike.throttle - 60.0).abs() < 1.0 && board.bike.codes().is_empty());
}

/// Кнопка RESET, другая программа или испорченная память: зажигание выключено, мост отключён. KEY начинает новую поездку.
#[test]
fn other_resets_wait_for_the_key() {
    type Way = (&'static str, fn(&mut Board));
    let ways: [Way; 4] = [
        ("RESET", |board| board.reset(false)),
        ("«стоп», затем watchdog", |board| {
            board.press_key();
            board.run(3);
            board.reset(true);
        }),
        ("память испорчена", |board| {
            board.kept.forget();
            board.reset(true);
        }),
        ("другая программа", |board| board.start(Board::PROGRAM_CHECKSUM + 1, true)),
    ];
    for (how, reset) in ways {
        let mut board = riding(60.0);
        reset(&mut board);
        for _ in 0..500 {
            board.run(1);
            assert_eq!((board.bike.last.mode, board.bike.last.bridge_command.is_on()), (Mode::Off, false), "{how}");
        }
        assert!(board.bike.throttle < 1.0);
        board.bike.grip = 0.0;
        board.press_key();
        board.run(1400);
        assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Normal, vec![]), "{how}");
    }
}

/// Код 62. Сбросы чаще пяти за десять секунд: уровень 1, пока они не прекратятся. Заслонка не закрывается (STRT-04).
#[test]
fn frequent_resets_limit_the_setpoint() {
    let mut board = riding(20.0);
    for number in 1..=6 {
        board.reset(true);
        board.run(500);
        assert_eq!(board.bike.codes(), if number > 5 { vec![62] } else { vec![] }, "{number}");
        assert!((board.bike.throttle - 20.0).abs() < 1.0);
    }
    board.run(10_000);
    assert_eq!(board.bike.codes(), Vec::<u8>::new());
}

/// Коды 65 и 66. Цикл не закончился вовремя: код на один цикл, езда продолжается. Программа повреждена: мост отключён.
#[test]
fn board_reports_about_the_program() {
    let mut board = riding(40.0);
    board.bike.inputs.cycle_late_count = 1;
    board.run(1);
    assert_eq!((board.bike.codes(), board.bike.last.reaction_level), (vec![65], 0));
    board.run(1);
    assert_eq!(board.bike.codes(), Vec::<u8>::new());
    board.bike.inputs.self_test_status = SelfTestStatus::ProgramDamaged;
    board.run(1);
    assert_eq!((board.bike.codes(), board.bike.last.bridge_command.is_on()), (vec![66], false));
}

/// Договор, «Что действует на стенде»: на постоянных значениях стенда калибровка и езда возможны.
#[test]
fn bench_constants_are_enough() {
    let mut board = Board::power_on(calibrated());
    let bike = &mut board.bike.inputs;
    let readings = [bike.throttle_raw_1, bike.throttle_raw_2, bike.grip_raw_1, bike.grip_raw_2];
    *bike = BENCH_INPUTS;
    [bike.throttle_raw_1, bike.throttle_raw_2, bike.grip_raw_1, bike.grip_raw_2] = readings;
    board.bike.noise_raw = 10.0;
    board.press_key();
    board.run(1400);
    assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Normal, vec![]));
    board.calibrate(2);
    board.press_key();
    board.run(1400);
    assert_eq!((board.bike.last.mode, board.bike.codes()), (Mode::Normal, vec![]));
}

/// CPU-06. Компьютер попросил остановить программу: слой платы об этом узнал, а сама поездка не изменилась.
#[test]
fn computer_asks_to_stop_the_program() {
    let mut board = riding(40.0);
    assert!(!board.bench.program_must_stop());
    board.computer.command(6);
    board.run(1);
    assert!(board.bench.program_must_stop() && board.bike.last.bridge_command.is_on());
    board.reset(true);
    assert!(!board.bench.program_must_stop());
}
