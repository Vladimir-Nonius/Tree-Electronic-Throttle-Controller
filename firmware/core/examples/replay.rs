//! Повтор записи прогона: программа получает те же входы и вычисляет каждый цикл заново (`docs/communication.ru.md`).
//!
//! ```text
//! cargo run -q --release --example replay -- запись.tetc                     сверить все решения
//! cargo run -q --release --example replay -- запись.tetc имя,имя > путь.csv  и вывести внутренние величины
//! ```
//!
//! Имя это имя поля в программе, например `friction_share`. Берётся первое поле с таким именем в состоянии контроллера.
//! Повтор начинается с включения зажигания. Код 0: все решения совпали до бита.
use std::io::Write;
use std::process::ExitCode;

use tetc_core::safety::communication::frame::FrameReceiver;
use tetc_core::safety::{
    BridgeStatus, CommStatus, Controller, GripProfile, HumanCommand, Inputs, Outputs, ProfileStatus, SelfTestStatus, SensorEnds,
    StartKind, ThrottleProfile,
};

#[path = "../tests/recording/mod.rs"]
mod recording;
use recording::{Recording, Row};

fn main() -> ExitCode {
    let mut arguments = std::env::args().skip(1);
    let path = arguments.next();
    let asked_for_help = path.as_ref().is_some_and(|path| path == "-h" || path == "--help");
    let Some(path) = path.filter(|_| !asked_for_help) else {
        println!("Повтор записи прогона: сверить каждое решение или вывести внутренние величины.");
        println!("  cargo run -q --release --example replay -- запись.tetc [имя,имя]");
        println!("Имя это поле в программе, например friction_share. Код 0: все решения совпали до бита.");
        return if asked_for_help { ExitCode::SUCCESS } else { ExitCode::FAILURE };
    };
    let names: Vec<String> = arguments.next().map(|names| names.split(',').map(String::from).collect()).unwrap_or_default();
    let bytes = std::fs::read(&path).expect("запись не читается");
    let (mut receiver, mut recording) = (FrameReceiver::new(), Recording::default());
    let frames = bytes.iter().filter_map(|byte| receiver.receive(*byte));
    let rows = frames.filter_map(|frame| frame.split().and_then(|(sign, data)| recording.read(char::from(sign), data)));
    let frames: Vec<(char, Row)> = rows.filter(|(_, row)| !row.is_empty()).collect();
    if !names.is_empty() {
        println!("cycle,{}", names.join(","));
    }
    let starts: Vec<usize> =
        (0..frames.len()).filter(|at| frames[*at].0 == 'C' && frames[*at].1.whole("start_kind") != 0).collect();
    let mut all_match = !starts.is_empty();
    if starts.is_empty() {
        eprintln!("в записи не включали зажигание, повторить её нельзя");
    }
    for (number, start) in starts.iter().enumerate() {
        let end = starts.get(number + 1).copied().unwrap_or(frames.len());
        all_match &= replay(&frames[*start..end], &names);
    }
    if all_match { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

/// Одна поездка: от события старта до следующего.
fn replay(frames: &[(char, Row)], names: &[String]) -> bool {
    let first = frames[0].1.whole("cycle");
    if frames[0].1.whole("start_kind") == StartKind::Reset as u128 {
        eprintln!("цикл {first}: сброс в пути, прошлое контроллера неизвестно, повторить нельзя");
        return true;
    }
    let profile = |sign| frames.iter().find(|(found, _)| *found == sign).map(|(_, row)| row);
    let Some(throttle_profile) = profile('T').map(recording::throttle_profile) else {
        eprintln!("цикл {first}: в записи нет паспорта заслонки");
        return false;
    };
    let grip_profile = profile('G').map(recording::grip_profile);
    let mut controller = Controller::new(None);
    let mut output = std::io::stdout().lock();
    let rows = frames.iter().filter(|(sign, _)| *sign == 'C').map(|(_, row)| row);
    let mut count = 0;
    for (row, cycle) in rows.zip(first..) {
        if row.whole("cycle") != cycle {
            eprintln!("цикл {cycle}: строка потеряна, дальше повтор неверен. Совпало циклов: {count}");
            return false;
        }
        controller.note_comm_status(CommStatus { usb_lost: row.whole("comm_status.usb_lost") == 1 });
        let outputs = controller.step(&recording::inputs(row, &throttle_profile, grip_profile));
        if let Some((name, told, decided)) = difference(row, &outputs) {
            eprintln!("цикл {cycle}: {name} в записи {told}, в повторе {decided}. До него совпало циклов: {count}");
            return false;
        }
        if !names.is_empty() {
            let state = format!("{controller:?}");
            let values: Vec<&str> = names.iter().map(|name| field(&state, name)).collect();
            writeln!(output, "{cycle},{}", values.join(",")).expect("вывод закрыт");
        }
        count += 1;
    }
    eprintln!("циклы {first}…{}: повтор совпал до бита, {count} циклов", first + count - 1);
    true
}

/// Первое решение, которое в повторе другое.
fn difference(row: &Row, outputs: &Outputs) -> Option<(&'static str, String, String)> {
    let numbers = [
        ("bridge_command", outputs.bridge_command.motor_voltage_v()),
        ("position_pct", outputs.position_pct),
        ("setpoint_pct", Some(outputs.setpoint_pct)),
    ];
    let wholes = [
        ("mode", outputs.mode as u128),
        ("calibration_status.step", outputs.calibration_status.step().into()),
        ("reaction_level", outputs.reaction_level.into()),
        ("fault_codes", outputs.fault_codes.bits()),
        ("rpm_limit_request", outputs.rpm_limit_request.into()),
    ];
    let numbers = numbers.map(|(name, decided)| (name, row.number(name), decided.unwrap_or(f32::NAN)));
    let number = numbers.into_iter().find(|(_, told, decided)| told.to_bits() != decided.to_bits());
    let whole = wholes.into_iter().find(|(name, decided)| row.whole(name) != *decided);
    number
        .map(|(name, told, decided)| (name, told.to_string(), decided.to_string()))
        .or(whole.map(|(name, decided)| (name, row.whole(name).to_string(), decided.to_string())))
}

/// Значение поля в распечатанном состоянии контроллера.
fn field<'a>(state: &'a str, name: &str) -> &'a str {
    let value = state.match_indices(name).find_map(|(at, _)| {
        let starts = state[..at].chars().next_back().is_none_or(|before| !before.is_alphanumeric() && before != '_');
        state[at + name.len()..].strip_prefix(": ").filter(|_| starts)
    });
    value.map_or("", |value| value.split([',', ' ', '}']).next().unwrap_or(""))
}
