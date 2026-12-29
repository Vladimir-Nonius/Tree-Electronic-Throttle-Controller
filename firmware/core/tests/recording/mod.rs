//! Чтение записи прогона: состав кадров, графы по именам, входы цикла (`docs/communication.ru.md`).
//!
//! Этим пользуются проверки связи и повтор записи, `examples/replay.rs`.
use super::{
    BridgeStatus, GripProfile, HumanCommand, Inputs, ProfileStatus, SelfTestStatus, SensorEnds, StartKind, ThrottleProfile,
};
use std::collections::BTreeMap;
use std::rc::Rc;

/// Графа: место в данных и сколько в ней байтов.
type Columns = BTreeMap<String, (usize, usize)>;

/// Данные одного кадра.
#[derive(Clone, Debug, Default)]
pub struct Row {
    columns: Rc<Columns>,
    data: Vec<u8>,
}

impl Row {
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    fn bytes(&self, name: &str) -> &[u8] {
        let (at, length) = self.columns.get(name).unwrap_or_else(|| panic!("графы {name} в записи нет"));
        &self.data[*at..at + length]
    }

    pub fn whole(&self, name: &str) -> u128 {
        self.bytes(name).iter().rev().fold(0, |number, byte| number << 8 | u128::from(*byte))
    }

    pub fn number(&self, name: &str) -> f32 {
        f32::from_bits(self.whole(name) as u32)
    }

    pub fn numbers<const COUNT: usize>(&self, name: &str) -> [f32; COUNT] {
        let numbers = self.bytes(name).chunks(4).map(|bytes| f32::from_le_bytes(bytes.try_into().unwrap()));
        numbers.collect::<Vec<_>>().try_into().unwrap()
    }
}

/// Читает кадры по порядку. Состав узнаёт из самой записи.
#[derive(Debug, Default)]
pub struct Recording {
    composition: BTreeMap<char, Rc<Columns>>,
    /// Длинные данные, которые ещё не собраны целиком, и сколько частей уже есть.
    parts: BTreeMap<char, (u8, Vec<u8>)>,
}

impl Recording {
    /// Ответ: знак кадра и его графы. `None`: это состав, часть длинных данных или кадр, о котором ещё ничего не известно.
    pub fn read(&mut self, sign: char, data: &[u8]) -> Option<(char, Row)> {
        let data = if "LTG".contains(sign) { self.join(sign, data)? } else { data.to_vec() };
        if sign == 'L' {
            self.learn(core::str::from_utf8(&data).unwrap());
            return None;
        }
        // записи журнала передают в тех же графах, что и неисправность
        let columns = self.composition.get(if sign == 'S' { &'F' } else { &sign })?;
        let length = columns.values().map(|(at, length)| at + length).max()?;
        assert!(data.len() == length || data.is_empty(), "кадр {sign}: {} байт вместо {length}", data.len());
        Some((sign, Row { columns: columns.clone(), data }))
    }

    fn join(&mut self, sign: char, data: &[u8]) -> Option<Vec<u8>> {
        let [number, count, part @ ..] = data else { return None };
        let (next, whole) = self.parts.entry(sign).or_default();
        if *number == 0 {
            (*next, *whole) = (0, vec![]);
        }
        if number != next {
            return None; // часть потеряна, остальные без неё не нужны
        }
        whole.extend(part);
        *next += 1;
        (*next == *count).then(|| core::mem::take(whole))
    }

    fn learn(&mut self, text: &str) {
        let mut composition: BTreeMap<char, (usize, Columns)> = BTreeMap::new();
        for line in text.lines().map(|line| line.split('\t').collect::<Vec<_>>()).filter(|line| line.len() > 2) {
            let (end, columns) = composition.entry(line[0].parse().unwrap()).or_default();
            let (kind, count) = match line[2].strip_prefix('[') {
                Some(array) => array.trim_end_matches(']').split_once("; ").unwrap(),
                None => (line[2], "1"),
            };
            let length = kind[1..].parse::<usize>().unwrap() / 8 * count.parse::<usize>().unwrap();
            assert!(columns.insert(line[1].into(), (*end, length)).is_none(), "графа {} стоит дважды", line[1]);
            *end += length;
        }
        self.composition = composition.into_iter().map(|(sign, (_, columns))| (sign, Rc::new(columns))).collect();
    }
}

/// Входы одного цикла.
pub fn inputs<'a>(row: &Row, throttle_profile: &'a ThrottleProfile, grip_profile: Option<GripProfile>) -> Inputs<'a> {
    let raw = |name| row.whole(name) as u16;
    let status = |name| match row.whole(name) {
        0 => ProfileStatus::Ok,
        1 => ProfileStatus::OneCopyDamaged,
        2 => ProfileStatus::BothCopiesDamaged,
        _ => ProfileStatus::Missing,
    };
    let request = row.number("computer_request_pct");
    Inputs {
        throttle_raw_1: raw("throttle_raw_1"),
        throttle_raw_2: raw("throttle_raw_2"),
        grip_raw_1: raw("grip_raw_1"),
        grip_raw_2: raw("grip_raw_2"),
        throttle_supply_v: row.number("throttle_supply_v"),
        grip_supply_1_v: row.number("grip_supply_1_v"),
        grip_supply_2_v: row.number("grip_supply_2_v"),
        supply_v: row.number("supply_v"),
        bridge_status: match row.whole("bridge_status") {
            0 => BridgeStatus::Ok,
            1 => BridgeStatus::Overheat,
            2 => BridgeStatus::Short,
            3 => BridgeStatus::Open,
            _ => BridgeStatus::Undervoltage,
        },
        engine_rpm: row.number("engine_rpm"),
        ecu_age_ms: row.whole("ecu_age_ms") as u32,
        add_request_pct: row.number("add_request_pct"),
        start_kind: match row.whole("start_kind") {
            0 => StartKind::None,
            1 => StartKind::Ignition,
            _ => StartKind::Reset,
        },
        ignition_on: row.whole("ignition_on") == 1,
        human_command: match row.whole("human_command") {
            0 => HumanCommand::None,
            1 => HumanCommand::Stop,
            2 => HumanCommand::CalibrateThrottle,
            _ => HumanCommand::CalibrateGrip,
        },
        computer_request_pct: (!request.is_nan()).then_some(request),
        throttle_profile,
        grip_profile,
        throttle_profile_status: status("throttle_profile_status"),
        grip_profile_status: status("grip_profile_status"),
        reset_count: row.whole("reset_count") as u8,
        cycle_late_count: row.whole("cycle_late_count") as u16,
        self_test_status: match row.whole("self_test_status") {
            0 => SelfTestStatus::Ok,
            _ => SelfTestStatus::ProgramDamaged,
        },
        monitor_question: row.whole("monitor_question") as u8,
    }
}

pub fn throttle_profile(row: &Row) -> ThrottleProfile {
    ThrottleProfile {
        sensor_1: sensor(row, "closed_raw_1", "open_raw_1"),
        sensor_2: sensor(row, "closed_raw_2", "open_raw_2"),
        main_sensor: row.whole("throttle_main_sensor") as u8,
        rest_pct: row.number("rest_pct"),
        spring_closing_time_ms: row.number("spring_closing_time_ms"),
        spring_v: row.numbers("spring_v"),
        friction_avg_v: row.number("friction_avg_v"),
        inertia: row.number("inertia"),
        back_emf: row.number("back_emf"),
        viscosity: row.number("viscosity"),
        motor_delay_ms: row.number("motor_delay_ms"),
        cogging_period_pct: row.number("cogging_period_pct"),
        cogging_v: row.numbers("cogging_v"),
        motor_resistance_ohm: row.number("motor_resistance_ohm"),
    }
}

pub fn grip_profile(row: &Row) -> GripProfile {
    GripProfile {
        sensor_1: sensor(row, "grip_released_raw_1", "grip_open_raw_1"),
        sensor_2: sensor(row, "grip_released_raw_2", "grip_open_raw_2"),
        main_sensor: row.whole("grip_main_sensor") as u8,
    }
}

fn sensor(row: &Row, closed: &str, open: &str) -> SensorEnds {
    SensorEnds { closed_raw: row.whole(closed) as u16, open_raw: row.whole(open) as u16 }
}
