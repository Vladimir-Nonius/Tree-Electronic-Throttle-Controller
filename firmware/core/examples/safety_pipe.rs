//! Проверочная труба: команды по строкам со стандартного входа, на каждую сразу одна строка ответа.
//!
//! | команда | ответ |
//! |---|---|
//! | `new -` или `new <hex>` | `ok` |
//! | `retained` | сохранённое состояние, шестнадцатеричное |
//! | `step` и 23 поля | `motor_voltage_v mode bridge_on setpoint_pct reaction_level rpm_limit_request codes position_pct motor_voltage_request_v` |
//!
//! После 23 полей может стоять команда человека: `none`, `stop`, `calibrate_throttle`, `calibrate_grip`. Без неё `none`.
//!
//! Пока идёт калибровка и в том цикле, в котором она закончилась, у ответа есть десятое поле:
//!
//! | поле | калибровка |
//! |---|---|
//! | `running:2` | идёт шаг или этап 2 |
//! | `rejected:SpringTimeWrong:240:200` | не принята: причина, измеренное число, предел |
//! | `accepted:` и числа через запятую | принята, это новый паспорт |
//!
//! Числа паспорта ручки стоят в том же порядке, что и во входе: закрыто 1, открыто 1, закрыто 2, открыто 2, основной датчик.
//! У паспорта заслонки после этих пяти идут x_0, время закрытия пружиной, 41 точка H, F, J, D, B, τ, λ, 16 точек C и R.
//!
//! Если команду нельзя разобрать, ответ начинается со слова `error`.
use std::io::{BufRead, Write};
use std::str::{FromStr, SplitWhitespace};

use tetc_core::safety::{
    BridgeStatus, CalibrationStatus, Controller, GripProfile, HumanCommand, Inputs, Mode, Outputs, ProfileStatus, SelfTestStatus,
    SensorEnds, StartKind, ThrottleProfile,
};

#[path = "../tests/live_profile/mod.rs"]
mod live_profile;
use live_profile::LIVE_PROFILE;

fn main() {
    let mut controller = Controller::new(None);
    let mut output = std::io::stdout().lock();
    for line in std::io::stdin().lock().lines() {
        let Ok(line) = line else { return };
        let answer = run_command(&mut controller, &line).unwrap_or_else(|reason| format!("error {reason}"));
        if writeln!(output, "{answer}").and_then(|()| output.flush()).is_err() {
            return;
        }
    }
}

fn run_command(controller: &mut Controller, line: &str) -> Result<String, String> {
    let mut fields = line.split_whitespace();
    match fields.next() {
        Some("new") => {
            let retained = match fields.next() {
                Some("-") => None,
                Some(hex) => Some(from_hex(hex)?),
                None => return Err("new: нет состояния".into()),
            };
            *controller = Controller::new(retained.as_deref());
            Ok("ok".into())
        }
        Some("retained") => Ok(controller.retained().iter().map(|byte| format!("{byte:02x}")).collect()),
        Some("step") => {
            let mut throttle_profile = LIVE_PROFILE;
            let mut inputs = parse_inputs(&mut fields, &mut throttle_profile)?;
            if let Some(command) = fields.next() {
                inputs.human_command = human_command(command)?;
            }
            if fields.next().is_some() {
                return Err("step: лишние поля".into());
            }
            Ok(print_outputs(&controller.step(&inputs)))
        }
        _ => Err("неизвестная команда".into()),
    }
}

fn from_hex(hex: &str) -> Result<Vec<u8>, String> {
    let digits: Option<Vec<u32>> = hex.chars().map(|digit| digit.to_digit(16)).collect();
    let digits = digits.ok_or("new: не шестнадцатеричное число")?;
    Ok(digits.chunks(2).map(|pair| pair.iter().fold(0, |byte, digit| byte * 16 + digit) as u8).collect())
}

/// Во входе только упоры датчиков заслонки, остальной физический паспорт из живой сессии.
fn parse_inputs<'a>(fields: &mut SplitWhitespace, throttle_profile: &'a mut ThrottleProfile) -> Result<Inputs<'a>, String> {
    Ok(Inputs {
        throttle_raw_1: raw(fields, "throttle_raw_1")?,
        throttle_raw_2: raw(fields, "throttle_raw_2")?,
        grip_raw_1: raw(fields, "grip_raw_1")?,
        grip_raw_2: raw(fields, "grip_raw_2")?,
        throttle_supply_v: number(fields, "throttle_supply_v")?,
        grip_supply_1_v: number(fields, "grip_supply_1_v")?,
        grip_supply_2_v: number(fields, "grip_supply_2_v")?,
        supply_v: number(fields, "supply_v")?,
        bridge_status: match text(fields, "bridge_status")? {
            "ok" => BridgeStatus::Ok,
            "overheat" => BridgeStatus::Overheat,
            "short" => BridgeStatus::Short,
            "open" => BridgeStatus::Open,
            "undervoltage" => BridgeStatus::Undervoltage,
            other => return Err(format!("bridge_status: {other}")),
        },
        engine_rpm: number(fields, "engine_rpm")?,
        ecu_age_ms: whole(fields, "ecu_age_ms")?,
        add_request_pct: number(fields, "add_request_pct")?,
        start_kind: match text(fields, "start_kind")? {
            "ignition" => StartKind::Ignition,
            "reset" => StartKind::Reset,
            "none" => StartKind::None,
            other => return Err(format!("start_kind: {other}")),
        },
        ignition_on: match text(fields, "ignition_on")? {
            "1" => true,
            "0" => false,
            other => return Err(format!("ignition_on: {other}")),
        },
        human_command: HumanCommand::None,
        computer_request_pct: None,
        throttle_profile: {
            throttle_profile.sensor_1 = SensorEnds { closed_raw: raw(fields, "t_closed_1")?, open_raw: raw(fields, "t_open_1")? };
            throttle_profile.sensor_2 = SensorEnds { closed_raw: raw(fields, "t_closed_2")?, open_raw: raw(fields, "t_open_2")? };
            throttle_profile.main_sensor = number(fields, "t_main")?;
            throttle_profile
        },
        grip_profile: grip_profile(text(fields, "g_profile")?)?,
        throttle_profile_status: profile_status(text(fields, "throttle_profile_status")?)?,
        grip_profile_status: profile_status(text(fields, "grip_profile_status")?)?,
        reset_count: whole(fields, "reset_count")? as u8,
        cycle_late_count: 0,
        self_test_status: SelfTestStatus::Ok,
        monitor_question: 0,
    })
}

fn human_command(field: &str) -> Result<HumanCommand, String> {
    match field {
        "none" => Ok(HumanCommand::None),
        "stop" => Ok(HumanCommand::Stop),
        "calibrate_throttle" => Ok(HumanCommand::CalibrateThrottle),
        "calibrate_grip" => Ok(HumanCommand::CalibrateGrip),
        other => Err(format!("human_command: {other}")),
    }
}

fn text<'a>(fields: &mut SplitWhitespace<'a>, name: &str) -> Result<&'a str, String> {
    fields.next().ok_or_else(|| format!("{name}: поля нет"))
}

fn number<T: FromStr>(fields: &mut SplitWhitespace, name: &str) -> Result<T, String> {
    let field = text(fields, name)?;
    field.parse().map_err(|_| format!("{name}: {field}"))
}

/// Целое число. Дробную запись вроде `12.0` тоже понимаем, лишнее обрезаем по границам.
fn whole(fields: &mut SplitWhitespace, name: &str) -> Result<u32, String> {
    number::<f64>(fields, name).map(|value| value.round() as u32)
}

/// Показание датчика, 0…65 535.
fn raw(fields: &mut SplitWhitespace, name: &str) -> Result<u16, String> {
    number::<f64>(fields, name).map(|value| value.round() as u16)
}

/// Пять чисел через запятую: закрыто 1, открыто 1, закрыто 2, открыто 2, номер основного датчика.
fn grip_profile(field: &str) -> Result<Option<GripProfile>, String> {
    if field == "-" {
        return Ok(None);
    }
    let numbers: Result<Vec<u16>, _> = field.split(',').map(str::parse).collect();
    match numbers.map_err(|_| format!("g_profile: {field}"))?[..] {
        [closed_1, open_1, closed_2, open_2, main] => Ok(Some(GripProfile {
            sensor_1: SensorEnds { closed_raw: closed_1, open_raw: open_1 },
            sensor_2: SensorEnds { closed_raw: closed_2, open_raw: open_2 },
            main_sensor: if main == 2 { 2 } else { 1 },
        })),
        _ => Err(format!("g_profile: {field}")),
    }
}

fn profile_status(field: &str) -> Result<ProfileStatus, String> {
    match field {
        "ok" => Ok(ProfileStatus::Ok),
        "one_copy" => Ok(ProfileStatus::OneCopyDamaged),
        "both_copies" => Ok(ProfileStatus::BothCopiesDamaged),
        "none" => Ok(ProfileStatus::Missing),
        other => Err(format!("profile_status: {other}")),
    }
}

fn print_outputs(outputs: &Outputs) -> String {
    let mode = match outputs.mode {
        Mode::Off => "off",
        Mode::StartCheck => "start_check",
        Mode::Normal => "normal",
        Mode::ForcedClosing => "forced_closing",
        Mode::OpenLoopClosing => "open_loop_closing",
        Mode::ThrottleCalibration => "throttle_calibration",
        Mode::GripCalibration => "grip_calibration",
    };
    let codes: Vec<String> = outputs.fault_codes.iter().map(|code| code.to_string()).collect();
    format!(
        "{:.3} {mode} {} {:.3} {} {} {} {} {:.3}{}",
        outputs.bridge_command.motor_voltage_v().unwrap_or(0.0),
        u8::from(outputs.bridge_command.is_on()),
        outputs.setpoint_pct,
        outputs.reaction_level,
        u8::from(outputs.rpm_limit_request),
        if codes.is_empty() { "-".into() } else { codes.join(",") },
        outputs.position_pct.map_or_else(|| "-".into(), |position| format!("{position:.3}")),
        outputs.motor_voltage_request_v,
        print_calibration(outputs),
    )
}

/// Десятое поле с пробелом перед ним. Калибровки нет: пусто.
fn print_calibration(outputs: &Outputs) -> String {
    match outputs.calibration_status {
        CalibrationStatus::None => String::new(),
        CalibrationStatus::Running { step } => format!(" running:{step}"),
        CalibrationStatus::Rejected(why) => format!(" rejected:{:?}:{}:{}", why.reason, why.measured, why.limit),
        CalibrationStatus::Accepted => {
            let grip = outputs.new_grip_profile.map(|new| sensors(&new.sensor_1, &new.sensor_2, new.main_sensor));
            let numbers = grip.or(outputs.new_throttle_profile.as_ref().map(throttle_numbers)).unwrap_or_default();
            format!(" accepted:{}", numbers.iter().map(f32::to_string).collect::<Vec<_>>().join(","))
        }
    }
}

fn sensors(sensor_1: &SensorEnds, sensor_2: &SensorEnds, main_sensor: u8) -> Vec<f32> {
    [sensor_1.closed_raw, sensor_1.open_raw, sensor_2.closed_raw, sensor_2.open_raw, main_sensor.into()].map(f32::from).to_vec()
}

fn throttle_numbers(new: &ThrottleProfile) -> Vec<f32> {
    let mut numbers = sensors(&new.sensor_1, &new.sensor_2, new.main_sensor);
    numbers.extend([new.rest_pct, new.spring_closing_time_ms]);
    numbers.extend(new.spring_v);
    numbers.extend([new.friction_avg_v, new.inertia, new.back_emf, new.viscosity, new.motor_delay_ms, new.cogging_period_pct]);
    numbers.extend(new.cogging_v);
    numbers.push(new.motor_resistance_ohm);
    numbers
}
