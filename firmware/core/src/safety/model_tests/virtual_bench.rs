//! Виртуальный стенд: настоящая программа ведёт модель заслонки. Вместо USB порт, вместо человека строки команд.
//!
//! Нужен программе на ноутбуке: её проверяет `firmware/bench/tools/check_bench.py`, он этот стенд и запускает. Переменные:
//!
//! | имя | что это |
//! |---|---|
//! | `TETC_PORT` | порт вместо USB |
//! | `TETC_HANDS` | откуда читать, что делает человек: `key`, `grip 40`, `jam`, `free` |
//! | `TETC_TRACE` | куда писать, что происходит на самом деле: мс, режим, включён ли мост, задание, положение |
//! | `TETC_BLANK` | если есть, калибровок в памяти нет |
//! | `TETC_SPEED` | во сколько раз время идёт быстрее настоящего |
use super::bench::{Board, Chip, calibrated};
use super::*;
use crate::safety::communication::frame::{Frame, FrameReceiver, WIRE_BYTES};
use std::env;
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
use std::sync::mpsc::{Receiver, SyncSender, channel, sync_channel};
use std::thread::{sleep, spawn};
use std::time::{Duration, Instant};

/// Открыть порт на чтение и на запись. Каждое ждёт в своём потоке, цикл управления не ждёт никого.
fn open_port(path: &str) -> (Receiver<Frame>, SyncSender<Frame>) {
    let (received, frames) = channel();
    let mut port = File::open(path).unwrap();
    spawn(move || {
        let (mut receiver, mut chunk) = (FrameReceiver::new(), [0; 4096]);
        while let Ok(count) = port.read(&mut chunk) {
            for frame in chunk[..count].iter().filter_map(|byte| receiver.receive(*byte)) {
                received.send(frame).unwrap();
            }
        }
    });
    // за один цикл порт забирает до десяти кадров, как USB
    let (to_port, sending) = sync_channel::<Frame>(10);
    let mut port = File::options().write(true).open(path).unwrap();
    spawn(move || sending.iter().try_for_each(|frame| port.write_all(frame.pack(&mut [0; WIRE_BYTES]))));
    (frames, to_port)
}

#[test]
#[ignore = "его запускает firmware/bench/tools/check_bench.py"]
fn virtual_bench() {
    let path = |name| env::var(name).unwrap_or_else(|_| panic!("нет переменной {name}"));
    let (from_computer, to_port) = open_port(&path("TETC_PORT"));
    let (done, hands) = channel();
    let person = BufReader::new(File::open(path("TETC_HANDS")).unwrap());
    spawn(move || person.lines().map_while(Result::ok).try_for_each(|line| done.send(line)));
    let mut trace = BufWriter::new(File::create(path("TETC_TRACE")).unwrap());

    let mut board = Board::power_on(if env::var_os("TETC_BLANK").is_some() { Chip::new() } else { calibrated() });
    (board.computer.connected, board.computer.frozen) = (true, true); // кадры отсюда забирает порт
    board.bike.noise_raw = 10.0;
    let speed: u64 = env::var("TETC_SPEED").map_or(1, |speed| speed.parse().unwrap());
    let start = Instant::now();
    for ms in 1.. {
        for line in hands.try_iter() {
            match line.split_whitespace().collect::<Vec<_>>()[..] {
                ["key"] => board.press_key(),
                ["grip", position] => board.bike.grip = position.parse().unwrap(),
                ["jam"] => board.bike.jammed = true,
                ["free"] => board.bike.jammed = false,
                ["off"] => return,
                _ => panic!("человек так не умеет: {line}"),
            }
        }
        board.computer.commands.extend(from_computer.try_iter());
        match board.bike.last.calibration_status {
            CalibrationStatus::Running { .. } => board.follow_grip_calibration(),
            CalibrationStatus::Accepted | CalibrationStatus::Rejected(_) => board.bike.grip = 0.0,
            CalibrationStatus::None => {}
        }
        board.run(1);
        if board.bench.program_must_stop() {
            board.reset(true); // программа остановилась, сработал watchdog
        }
        while board.computer.queue.front().is_some_and(|frame| to_port.try_send(*frame).is_ok()) {
            board.computer.queue.pop_front();
        }
        let last = &board.bike.last;
        let on = u8::from(last.bridge_command.is_on());
        writeln!(trace, "{ms} {:?} {on} {} {}", last.mode, last.setpoint_pct, board.bike.throttle).unwrap();
        if ms % 20 == 0 {
            trace.flush().unwrap();
        }
        sleep((start + Duration::from_micros(1000 * ms / speed)).saturating_duration_since(Instant::now()));
    }
}
