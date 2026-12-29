//! Состав кадров: имя графы из реестра, её тип и откуда берётся число (`docs/communication.ru.md`, «Кадр»).
//!
//! Список один. Из него получается и сам кадр, и описание, которое компьютер получает при подключении, поэтому разойтись они
//! не могут. Добавить графу значит дописать строку здесь: программа на компьютере узнает о ней сама.
//!
//! Чего нет, то не число: отключённый мост, недостоверное положение, отсутствие предела.
use super::Facts;
use crate::safety::fault_records::FaultRecord;
use crate::safety::retained::Writer;
use crate::safety::{CommStatus, GripProfile, Mode, Rejection, ThrottleProfile};

/// Графа кадра: число или несколько чисел подряд.
trait Column {
    fn write(self, to: &mut Writer);
}

macro_rules! number_column {
    ($($number:ident)*) => { $(
        impl Column for $number {
            fn write(self, to: &mut Writer) {
                to.$number(self);
            }
        }
    )* };
}
number_column!(u8 u16 u32 u128 f32);

impl<const COUNT: usize> Column for [f32; COUNT] {
    fn write(self, to: &mut Writer) {
        for value in self {
            to.f32(value);
        }
    }
}

/// Строка описания: знак кадра, имя, тип и, если в графе номер, слова для номеров, начиная с нуля.
macro_rules! columns {
    ($description:ident, $write:ident($($argument:ident: $argument_type:ty),*), $sign:literal {
        $($name:literal: $type:ty $([$words:literal])? = $value:expr;)*
    }) => {
        pub const $description: &str = concat!($($sign, "\t", $name, "\t", stringify!($type), $("\t", $words,)? "\n"),*);

        pub fn $write(to: &mut Writer, $($argument: $argument_type),*) {
            $(<$type as Column>::write($value, to);)*
        }
    };
}

columns!(CYCLE, write_cycle(facts: &Facts, comm_status: CommStatus), "C" {
    "cycle": u32 = facts.outputs.cycle;
    "cycle_time_us": u16 = facts.cycle_time_us;
    "cycle_jitter_us": u16 = facts.cycle_jitter_us;
    "throttle_raw_1": u16 = facts.inputs.throttle_raw_1;
    "throttle_raw_2": u16 = facts.inputs.throttle_raw_2;
    "grip_raw_1": u16 = facts.inputs.grip_raw_1;
    "grip_raw_2": u16 = facts.inputs.grip_raw_2;
    "throttle_supply_v": f32 = facts.inputs.throttle_supply_v;
    "grip_supply_1_v": f32 = facts.inputs.grip_supply_1_v;
    "grip_supply_2_v": f32 = facts.inputs.grip_supply_2_v;
    "supply_v": f32 = facts.inputs.supply_v;
    "bridge_status": u8 ["исправен|перегрев|замыкание|обрыв|низкое напряжение"] = facts.inputs.bridge_status as u8;
    "engine_rpm": f32 = facts.inputs.engine_rpm;
    "ecu_age_ms": u32 = facts.inputs.ecu_age_ms;
    "add_request_pct": f32 = facts.inputs.add_request_pct;
    "start_kind": u8 ["нет события|включение зажигания|сброс в пути"] = facts.inputs.start_kind as u8;
    "ignition_on": u8 ["нет|да"] = u8::from(facts.inputs.ignition_on);
    "human_command": u8 ["нет команды|стоп|калибровка заслонки|калибровка ручки газа"] = facts.inputs.human_command as u8;
    "computer_request_pct": f32 = or_not_number(facts.inputs.computer_request_pct);
    "throttle_profile_status": u8 ["исправен|повреждена одна копия|повреждены обе копии|паспорта нет"] = facts.inputs.throttle_profile_status as u8;
    "grip_profile_status": u8 ["исправен|повреждена одна копия|повреждены обе копии|паспорта нет"] = facts.inputs.grip_profile_status as u8;
    "reset_count": u8 = facts.inputs.reset_count;
    "cycle_late_count": u16 = facts.inputs.cycle_late_count;
    "self_test_status": u8 ["исправна|программа повреждена"] = facts.inputs.self_test_status as u8;
    "monitor_question": u8 = facts.inputs.monitor_question;
    "comm_status.usb_lost": u8 ["нет|да"] = u8::from(comm_status.usb_lost);
    "mode": u8 ["отключено|стартовая проверка|штатный режим|принудительное закрытие|закрытие без обратной связи|калибровка заслонки|калибровка ручки газа"] = facts.outputs.mode as u8;
    "calibration_status.step": u8 = facts.outputs.calibration_status.step();
    "setpoint_pct": f32 = facts.outputs.setpoint_pct;
    "position_pct": f32 = or_not_number(facts.outputs.position_pct);
    "bridge_command": f32 = or_not_number(facts.outputs.bridge_command.motor_voltage_v());
    "reaction_level": u8 = facts.outputs.reaction_level;
    "fault_codes": u128 = facts.outputs.fault_codes.bits();
    "all_saved": u8 ["нет|да"] = u8::from(facts.all_saved);
    "rpm_limit_request": u8 ["нет|да"] = u8::from(facts.outputs.rpm_limit_request);
});

columns!(FAULT, write_fault(ignition_number: u32, record: &FaultRecord), "F" {
    "ignition_number": u32 = ignition_number;
    "code": u8 = record.code;
    "level": u8 = record.level;
    "measured": f32 = or_not_number(record.measured);
    "limit": f32 = or_not_number(record.limit);
    "detail": u8 = record.detail;
    "repeats": u16 = record.repeats;
    "time_ms": u32 = record.time_ms;
    "start_kind": u8 ["нет события|включение зажигания|сброс в пути"] = record.start_kind as u8;
    "grip_pct": f32 = or_not_number(record.grip_pct);
    "position_pct": f32 = or_not_number(record.position_pct);
    "engine_rpm": f32 = record.engine_rpm;
});

columns!(CALIBRATION_RESULT, write_calibration_result(mode: Mode, rejection: Option<Rejection>), "R" {
    "mode": u8 = mode as u8;
    // номер причины из главы «Калибровка», ноль означает «принята»
    "reason": u8 = rejection.map_or(0, |rejection| rejection.reason as u8);
    "measured": f32 = or_not_number(rejection.map(|rejection| rejection.measured));
    "limit": f32 = or_not_number(rejection.map(|rejection| rejection.limit));
});

columns!(THROTTLE_PROFILE, write_throttle_profile(profile: &ThrottleProfile), "T" {
    "closed_raw_1": u16 = profile.sensor_1.closed_raw;
    "open_raw_1": u16 = profile.sensor_1.open_raw;
    "closed_raw_2": u16 = profile.sensor_2.closed_raw;
    "open_raw_2": u16 = profile.sensor_2.open_raw;
    "throttle_main_sensor": u8 = profile.main_sensor;
    "rest_pct": f32 = profile.rest_pct;
    "spring_closing_time_ms": f32 = profile.spring_closing_time_ms;
    "spring_v": [f32; 41] = profile.spring_v;
    "friction_avg_v": f32 = profile.friction_avg_v;
    "inertia": f32 = profile.inertia;
    "back_emf": f32 = profile.back_emf;
    "viscosity": f32 = profile.viscosity;
    "motor_delay_ms": f32 = profile.motor_delay_ms;
    "cogging_period_pct": f32 = profile.cogging_period_pct;
    "cogging_v": [f32; 16] = profile.cogging_v;
    "motor_resistance_ohm": f32 = profile.motor_resistance_ohm;
});

columns!(GRIP_PROFILE, write_grip_profile(profile: &GripProfile), "G" {
    "grip_released_raw_1": u16 = profile.sensor_1.closed_raw;
    "grip_open_raw_1": u16 = profile.sensor_1.open_raw;
    "grip_released_raw_2": u16 = profile.sensor_2.closed_raw;
    "grip_open_raw_2": u16 = profile.sensor_2.open_raw;
    "grip_main_sensor": u8 = profile.main_sensor;
});

/// Состав всех кадров.
pub const COMPOSITION: [&str; 5] = [CYCLE, FAULT, CALIBRATION_RESULT, THROTTLE_PROFILE, GRIP_PROFILE];

fn or_not_number(value: Option<f32>) -> f32 {
    value.unwrap_or(f32::NAN)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::safety::{BridgeStatus, HumanCommand, ProfileStatus, StartKind};

    fn words(name: &str) -> Vec<Vec<&'static str>> {
        let lines = COMPOSITION.iter().flat_map(|text| text.lines()).map(|line| line.split('\t').collect::<Vec<_>>());
        lines.filter(|line| line[1] == name && line.len() == 4).map(|line| line[3].split('|').collect()).collect()
    }

    /// Номер каждого значения указывает на своё слово. Новому значению без слова этот тест не даст собраться.
    #[test]
    fn numbers_match_their_words() {
        let mode = |mode| match mode {
            Mode::Off => "отключено",
            Mode::StartCheck => "стартовая проверка",
            Mode::Normal => "штатный режим",
            Mode::ForcedClosing => "принудительное закрытие",
            Mode::OpenLoopClosing => "закрытие без обратной связи",
            Mode::ThrottleCalibration => "калибровка заслонки",
            Mode::GripCalibration => "калибровка ручки газа",
        };
        let modes = [
            Mode::Off,
            Mode::StartCheck,
            Mode::Normal,
            Mode::ForcedClosing,
            Mode::OpenLoopClosing,
            Mode::ThrottleCalibration,
            Mode::GripCalibration,
        ];
        let start = |kind| match kind {
            StartKind::None => "нет события",
            StartKind::Ignition => "включение зажигания",
            StartKind::Reset => "сброс в пути",
        };
        let command = |command| match command {
            HumanCommand::None => "нет команды",
            HumanCommand::Stop => "стоп",
            HumanCommand::CalibrateThrottle => "калибровка заслонки",
            HumanCommand::CalibrateGrip => "калибровка ручки газа",
        };
        let commands = [HumanCommand::None, HumanCommand::Stop, HumanCommand::CalibrateThrottle, HumanCommand::CalibrateGrip];
        let bridge = |status| match status {
            BridgeStatus::Ok => "исправен",
            BridgeStatus::Overheat => "перегрев",
            BridgeStatus::Short => "замыкание",
            BridgeStatus::Open => "обрыв",
            BridgeStatus::Undervoltage => "низкое напряжение",
        };
        let bridges =
            [BridgeStatus::Ok, BridgeStatus::Overheat, BridgeStatus::Short, BridgeStatus::Open, BridgeStatus::Undervoltage];
        let profile = |status| match status {
            ProfileStatus::Ok => "исправен",
            ProfileStatus::OneCopyDamaged => "повреждена одна копия",
            ProfileStatus::BothCopiesDamaged => "повреждены обе копии",
            ProfileStatus::Missing => "паспорта нет",
        };
        let profiles =
            [ProfileStatus::Ok, ProfileStatus::OneCopyDamaged, ProfileStatus::BothCopiesDamaged, ProfileStatus::Missing];
        let profiles: Vec<_> = profiles.map(|status| (status as usize, profile(status))).into();
        let starts = [StartKind::None, StartKind::Ignition, StartKind::Reset];
        let expected: [(&str, Vec<(usize, &str)>); 6] = [
            ("mode", modes.map(|value| (value as usize, mode(value))).into()),
            ("start_kind", starts.map(|value| (value as usize, start(value))).into()),
            ("human_command", commands.map(|value| (value as usize, command(value))).into()),
            ("bridge_status", bridges.map(|value| (value as usize, bridge(value))).into()),
            ("throttle_profile_status", profiles.clone()),
            ("grip_profile_status", profiles),
        ];
        for (name, expected) in expected {
            let found = words(name);
            assert!(!found.is_empty(), "{name}");
            for words in found {
                assert_eq!(words.into_iter().enumerate().collect::<Vec<_>>(), expected, "{name}");
            }
        }
    }
}
