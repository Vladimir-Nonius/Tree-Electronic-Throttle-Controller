//! Связь с компьютером вместе с мотоциклом: движение по его команде, «стоп», завис, сообщения человеку, светодиод.
use super::bench::{Board, Chip, calibrated};
use super::*;
use crate::safety::limits::{MORSE_DOT_MS, USB_QUEUE_FRAMES, USB_TIMEOUT_MS};

/// Программа на компьютере: держит на плате запас 200 мс и передаёт дальше по мере расхода.
struct Player {
    positions: Vec<f32>,
    sent: usize,
}

impl Player {
    fn new(positions: Vec<f32>) -> Self {
        Self { positions, sent: 0 }
    }

    /// Один цикл, в котором компьютер жив. `played`: сколько положений плата уже должна была взять.
    fn cycle(&mut self, board: &mut Board, played: usize) {
        while self.sent < self.positions.len().min(played + 200) {
            let next = (self.sent + 20).min(self.positions.len());
            board.computer.motion(self.sent as u32, &self.positions[self.sent..next]);
            self.sent = next;
        }
        board.run(1);
    }
}

fn mode_and_bridge(board: &Board) -> (Mode, bool) {
    (board.bike.last.mode, board.bike.last.bridge_command.is_on())
}

/// MEAS-22. Заслонка идёт за компьютером так же, как за ручкой, которая прошла тот же путь. Кодов нет.
#[test]
fn computer_moves_the_throttle_like_a_hand() {
    let slow = (0..1500).map(|ms| 20.0 + ms as f32 * 0.03);
    let moves: Vec<f32> = slow.chain([70.0; 400]).chain([15.0; 400]).chain([90.0; 300]).chain([0.0; 300]).collect();
    let (mut by_computer, mut by_hand) = (Board::ready(), Board::ready());
    let mut player = Player::new(moves.clone());
    let mut difference = 0.0f32;
    for (played, position) in moves.into_iter().enumerate() {
        player.cycle(&mut by_computer, played);
        by_hand.bike.grip = position;
        by_hand.run(1);
        difference = difference.max((by_computer.bike.throttle - by_hand.bike.throttle).abs());
        assert!(by_computer.bike.codes().is_empty());
    }
    println!("наибольшая разница {difference} % хода"); // показание ручки целое, поэтому до бита не совпадёт
    assert!(difference < 0.1);
}

/// IND-13, IND-14. Компьютер замолчал: завис, отключили кабель или закрыли программу. Через 0,2 с запас кончился, через 0,35
/// заслонка закрыта. Компьютер ожил и передаёт дальше с того же места: заслонка стоит.
#[test]
fn silent_computer_closes_the_throttle() {
    let mut board = Board::ready();
    let mut player = Player::new(vec![60.0; 5000]);
    (0..1000).for_each(|played| player.cycle(&mut board, played));
    assert!((board.bike.throttle - 60.0).abs() < 1.0);
    let mut silent_ms = 0;
    while board.bike.throttle > 1.0 {
        board.run(1);
        silent_ms += 1;
        assert!(silent_ms < 350);
    }
    assert!(silent_ms > 200, "{silent_ms}");
    for played in 1000..3000 {
        player.cycle(&mut board, played);
        assert_eq!(
            (board.bike.last.setpoint_pct, mode_and_bridge(&board), board.bike.codes()),
            (0.0, (Mode::Normal, true), vec![])
        );
    }
}

/// IND-15, CTRL-18. «Стоп» отключает мост в том же цикле. Компьютер продолжает передавать и просит калибровку: ничего не
/// происходит. Человек нажал KEY: после стартовой проверки заслонка следует за ручкой, а не за старым движением.
#[test]
fn stop_is_final() {
    for by_key in [false, true] {
        let mut board = Board::ready();
        let mut player = Player::new(vec![60.0; 5000]);
        (0..500).for_each(|played| player.cycle(&mut board, played));
        if by_key {
            board.press_key();
        } else {
            board.computer.command(1);
            board.run(1);
        }
        for played in 500..1500 {
            assert_eq!(mode_and_bridge(&board), (Mode::Off, false));
            board.computer.command(2);
            player.cycle(&mut board, played);
        }
        assert!(board.bike.throttle < 1.0);
        board.press_key();
        board.run(1400);
        for played in 1500..2500 {
            player.cycle(&mut board, played);
            assert_eq!((mode_and_bridge(&board), board.bike.last.setpoint_pct), ((Mode::Normal, true), 0.0));
        }
    }
}

/// MEAS-36. Не число или положение вне хода: заслонка следует за ручкой.
#[test]
fn wrong_numbers_from_the_computer() {
    let mut board = Board::ready();
    board.bike.grip = 40.0;
    board.run(300);
    for request in [f32::NAN, f32::INFINITY, -0.1, 100.1, 1e9] {
        board.computer.motion(0, &[request; 100]);
        board.run(50);
        assert!((board.bike.last.setpoint_pct - 40.0).abs() < 0.01, "{request}");
        board.run(300);
    }
    assert_eq!((board.bike.codes(), mode_and_bridge(&board)), (vec![], (Mode::Normal, true)));
}

/// IND-02, IND-04, IND-06, IND-17. Компьютер открыл порт и завис: очередь полна, через `usb_timeout_ms` код 72, светодиод
/// передаёт SOS, заслонка по-прежнему следует за ручкой. Ожил: кода нет, светодиод снова показывает мост.
#[test]
fn frozen_computer_gives_code_72() {
    let mut board = Board::ready();
    board.bike.grip = 40.0;
    board.run(300);
    assert!(board.communication.led_on());
    board.computer.frozen = true;
    // очередь заполнилась, следующая строка потеряна, защита узнаёт об этом в следующем цикле
    board.run(USB_QUEUE_FRAMES as u32 + USB_TIMEOUT_MS + 1);
    assert_eq!(board.bike.codes(), Vec::<u8>::new());
    board.run(1);
    assert_eq!((board.bike.codes(), board.bike.last.reaction_level), (vec![72], 0));
    let dot = |board: &mut Board| {
        while !board.bike.last.cycle.is_multiple_of(MORSE_DOT_MS) {
            board.run(1);
        }
        let on = board.communication.led_on();
        board.run(MORSE_DOT_MS / 2);
        assert_eq!(board.communication.led_on(), on);
        board.run(1);
        if on { '#' } else { '_' }
    };
    let shown: String = (0..68).map(|_| dot(&mut board)).collect();
    assert!(shown.contains("_______#_#_#___###_###_###___#_#_#_______"), "{shown}");
    assert!((board.bike.throttle - 40.0).abs() < 1.0);
    board.computer.frozen = false;
    board.run(20);
    assert_eq!((board.bike.codes(), board.communication.led_on()), (vec![], true));
    // порт закрыли: это не неисправность
    board.computer.connected = false;
    board.run(1000);
    assert_eq!(board.bike.codes(), Vec::<u8>::new());
    board.press_key();
    assert!(!board.communication.led_on());
}

/// IND-09, IND-10, IND-16. Новая плата и человек за компьютером: код 51 с числом, калибровка по шагам, причина отказа с числом
/// и пределом, затем «принята», числа паспорта и «сохранена». Журнал неисправностей контроллера передан целиком.
#[test]
fn person_sees_the_calibration() {
    let mut board = Board::power_on(Chip::new());
    board.computer.connected = true;
    board.computer.command(4);
    board.press_key();
    board.bike.noise_raw = 10.0;
    board.run(100);
    assert_eq!((board.computer.last('F').whole("code"), board.computer.last('F').whole("detail")), (51, 3));

    // заслонку заклинило: калибровка не принята, причина 1
    board.bike.jammed = true;
    board.computer.command(2);
    board.run(20_000);
    let result = board.computer.last('R');
    assert_eq!(
        (result.whole("mode"), result.whole("reason")),
        (Mode::ThrottleCalibration as u128, CalibrationReason::ThrottleStuck as u128)
    );
    assert_eq!(result.number("limit"), 6.0);
    assert!(result.number("measured") >= 5.0, "{}", result.number("measured"));
    assert_eq!(board.computer.last('F').whole("code"), 82);

    board.bike.jammed = false;
    board.computer.command(2);
    let (mut steps, mut accepted) = (vec![], None);
    while accepted.is_none() {
        let results = board.computer.others.len();
        board.run(1);
        steps.push(board.computer.cycles.last().unwrap().whole("calibration_status.step"));
        accepted = board.bike.last.new_throttle_profile.map(|profile| (profile, results));
    }
    steps.dedup();
    assert_eq!(steps, [1, 2, 3, 4, 0]);
    board.run(1);
    let (profile, results) = accepted.unwrap();
    let signs: Vec<char> = board.computer.others[results..].iter().map(|(sign, _)| *sign).collect();
    assert_eq!(signs, ['R', 'T']);
    assert_eq!(board.computer.last('R').whole("reason"), 0);
    let told = board.computer.last('T');
    assert_eq!((told.number("inertia"), told.numbers("spring_v")), (profile.inertia, profile.spring_v));
    let saved = |board: &Board| board.computer.cycles.last().unwrap().whole("all_saved");
    assert_eq!(saved(&board), 0);
    board.run(200);
    assert_eq!(saved(&board), 1);

    board.computer.others.clear();
    board.computer.command(5);
    board.run(100);
    let log: Vec<_> =
        board.computer.others.iter().map(|(sign, row)| (*sign, row.whole("ignition_number"), row.whole("code"))).collect();
    assert_eq!((log, board.computer.log_ended), (vec![('S', 1, 82), ('S', 1, 51)], true));
}

/// IND-16. Программу на компьютере закрыли и открыли снова: она заново получает состав, паспорта и неисправности поездки.
#[test]
fn computer_connects_again() {
    let mut board = Board::power_on(calibrated());
    board.press_key();
    board.bike.inputs.bridge_status = BridgeStatus::Undervoltage;
    board.run(1500);
    for _ in 0..2 {
        board.computer = super::computer::Computer::new();
        board.computer.connected = true;
        board.run(5);
        assert!(board.computer.cycles.is_empty(), "без состава строку не прочесть");
        board.computer.command(4);
        board.run(50);
        let signs: Vec<char> = board.computer.others.iter().map(|(sign, _)| *sign).collect();
        assert_eq!(signs, ['T', 'G', 'F']);
        assert_eq!(board.computer.last('F').whole("code"), 46);
        assert!(board.computer.cycles.len() > 10);
    }
}
