//! Расчёт калибровки заслонки на живых записях стенда, без моделей. Движения в них выполняла прежняя программа, а числа
//! считает новая. Ожидаемые числа посчитаны отдельно, на Python и с двойной точностью, по формулам главы «Калибровка».
use std::path::PathBuf;
use tetc_core::safety::control::throttle_calibration::cogging::{Cogging, CoggingFound};
use tetc_core::safety::control::throttle_calibration::free_closing::FreeClosing;
use tetc_core::safety::control::throttle_calibration::motion_equation::{Equations, MotionNumbers, MotionWindow, VoltageCheck};
use tetc_core::safety::control::throttle_calibration::slow_pass::SlowPassSums;
use tetc_core::safety::{COGGING_POINTS, SensorEnds, ThrottleProfile};

mod live_profile;
use live_profile::LIVE_PROFILE;

/// Напряжение сети в этих записях, В.
const SUPPLY_V: f32 = 13.2;

/// Что должно получиться по показаниям одного датчика.
struct Expected {
    sensor: usize,
    ends: SensorEnds,
    /// Шаг 2: F и H в точках хода 0, 10, 20 и 39.
    friction_avg_v: f32,
    spring_v: [f32; 4],
    /// Начало шага 3.
    spring_closing_time_ms: f32,
    temporary_inertia: f32,
    /// Серия 1, серия 2 и обе вместе: число уравнений, J, D + B, k_F, τ и четыре ΔH.
    series: [(u32, f32, f32, f32, f32, [f32; 4]); 3],
    /// Ошибка чисел серии 1 на серии 2.
    error_v: f32,
    /// Шаг 4.
    viscosity: f32,
    cogging_period_pct: f32,
    cogging_v: [f32; COGGING_POINTS],
}

const SENSOR_1: Expected = Expected {
    sensor: 0,
    ends: SensorEnds { closed_raw: 17_874, open_raw: 55_732 },
    friction_avg_v: 0.94675,
    spring_v: [1.41040, 1.86068, 2.06629, 2.55084],
    spring_closing_time_ms: 109.0,
    temporary_inertia: 8.10132e-05,
    series: [
        (1318, 5.88169e-05, 4.838123e-03, 0.84763, 2.5484, [0.0321, 0.0549, 0.1087, 0.0807]),
        (1296, 6.13812e-05, 4.786305e-03, 0.85931, 2.3887, [0.0628, 0.0258, 0.1001, 0.0812]),
        (2614, 6.02262e-05, 4.810621e-03, 0.85402, 2.4601, [0.0477, 0.0404, 0.1044, 0.0823]),
    ],
    error_v: 0.06802,
    viscosity: 7.60340e-04,
    cogging_period_pct: 3.46749,
    cogging_v: [
        0.0410, 0.1470, 0.1369, 0.0765, -0.0087, -0.0601, -0.0734, -0.0490, -0.0140, 0.0042, -0.0049, 0.0069, 0.0052, -0.0720,
        -0.0882, -0.0475,
    ],
};

const SENSOR_2: Expected = Expected {
    sensor: 1,
    ends: SensorEnds { closed_raw: 5_934, open_raw: 53_167 },
    friction_avg_v: 0.94719,
    spring_v: [1.24842, 1.85896, 2.06318, 2.48692],
    spring_closing_time_ms: 109.0,
    temporary_inertia: 8.02237e-05,
    series: [
        (1323, 6.07920e-05, 4.855964e-03, 0.84634, 2.2298, [0.0249, 0.0567, 0.1150, 0.0699]),
        (1296, 6.21210e-05, 4.810973e-03, 0.85429, 2.1423, [0.0621, 0.0290, 0.1075, 0.0569]),
        (2619, 6.15092e-05, 4.83197e-03, 0.85099, 2.1851, [0.0437, 0.0429, 0.1112, 0.0654]),
    ],
    error_v: 0.06661,
    viscosity: 7.20344e-04,
    cogging_period_pct: 3.45679,
    cogging_v: [
        0.0223, 0.1512, 0.1260, 0.0473, -0.0279, -0.0636, -0.0563, -0.0391, 0.0053, -0.0042, 0.0046, 0.0118, -0.0088, -0.0579,
        -0.0650, -0.0456,
    ],
};

/// Все шаги по порядку, по показаниям каждого датчика отдельно. Каждый шаг берёт числа предыдущих.
#[test]
fn record_gives_the_same_numbers_as_python() {
    for expected in [SENSOR_1, SENSOR_2] {
        let mut profile = find_stops(&expected);
        let mut cogging = pass_slowly(&expected, &mut profile);
        let numbers = move_fast(&expected, &profile);
        profile = numbers.applied_to(&profile);
        find_viscosity_and_magnets(&expected, &profile, &mut cogging);
    }
}

/// Шаг 1: упоры и время, за которое пружина закрыла заслонку.
fn find_stops(expected: &Expected) -> ThrottleProfile {
    let (pressed, released) = (phase("упор открыто"), phase("упор закрыто"));
    let mean = |cycles: &[Recorded]| {
        let sum: f64 = cycles.iter().map(|(raw, _)| f64::from(raw[expected.sensor])).sum();
        (sum / cycles.len() as f64).round() as u16
    };
    let ends = SensorEnds { closed_raw: mean(&released[released.len() - 100..]), open_raw: mean(&pressed[pressed.len() - 50..]) };
    assert_eq!(ends, expected.ends);
    let closed = released.iter().position(|(raw, _)| ends.position_pct(raw[expected.sensor]) <= 2.0).unwrap();
    assert_eq!(closed as f32, expected.spring_closing_time_ms);
    ThrottleProfile { rest_pct: 0.0, spring_closing_time_ms: closed as f32, ..LIVE_PROFILE }
}

/// Шаг 2: пружина, трение и суммы для магнитов. Дальше самого высокого места прохода заслонка закрывается.
fn pass_slowly(expected: &Expected, profile: &mut ThrottleProfile) -> Box<Cogging> {
    let positions = phase("петля").into_iter().map(|(raw, volts)| (expected.ends.position_pct(raw[expected.sensor]), volts));
    let pass: Vec<(f32, f32)> = positions.collect();
    let highest = (0..pass.len()).max_by(|a, b| pass[*a].0.total_cmp(&pass[*b].0)).unwrap();
    let (mut sums, mut cogging) = (SlowPassSums::empty(), Box::new(Cogging::empty()));
    for (cycle, (position_pct, volts)) in pass.into_iter().enumerate() {
        if let Some(moving) = sums.add(position_pct, volts, cycle < highest) {
            cogging.add(&moving);
        }
    }
    (profile.spring_v, profile.friction_avg_v) = (sums.spring_v(), sums.friction_avg_v().unwrap());
    assert_near("F", profile.friction_avg_v, expected.friction_avg_v, 0.0002);
    for (point, spring_v) in [0, 10, 20, 39].into_iter().zip(expected.spring_v) {
        assert_near("H", profile.spring_v[point], spring_v, 0.0002);
    }
    cogging
}

/// Шаг 3: инерция временного паспорта, затем две серии быстрых движений.
fn move_fast(expected: &Expected, profile: &ThrottleProfile) -> MotionNumbers {
    let temporary = search(FreeClosing::find_inertia(), profile);
    assert_near("J временная", temporary, expected.temporary_inertia, 0.001 * expected.temporary_inertia);
    let moves = fast_moves();
    // каждая серия начинается с 10 % и туда же возвращается
    let starts: Vec<usize> = (1..moves.len()).filter(|cycle| moves[cycle - 1].0 == 10.0 && moves[*cycle].0 > 10.0).collect();
    let rows = |cycles: &[(f32, Recorded)]| {
        let mut window = MotionWindow::empty();
        let place = |raw: [f32; 2]| expected.ends.position_pct(raw[expected.sensor]);
        let rows = cycles.iter().filter_map(|(_, (raw, volts))| window.add(place(*raw), *volts, SUPPLY_V, false, profile));
        rows.collect::<Vec<_>>()
    };
    let [first, second] = [rows(&moves[starts[0]..starts[1]]), rows(&moves[starts[1]..])];
    let sums = [&first, &second].map(|rows| {
        let mut equations = Equations::empty();
        rows.iter().for_each(|row| equations.add(row));
        equations
    });
    let numbers = [sums[0], sums[1], sums[0].joined(&sums[1])].map(|equations| (equations.count(), equations.solve().unwrap()));
    for ((count, found), (rows, inertia, speed_coef, friction_scale, delay_ms, spring_v)) in numbers.iter().zip(expected.series) {
        assert_eq!(*count, rows);
        assert_near("J", found.inertia, inertia, 0.001 * inertia);
        assert_near("D + B", found.speed_coef, speed_coef, 0.0002 * speed_coef);
        assert_near("k_F", found.friction_scale, friction_scale, 0.0005);
        assert_near("τ", found.motor_delay_ms, delay_ms, 0.003);
        found
            .spring_correction_v
            .into_iter()
            .zip(spring_v)
            .for_each(|(value, spring_v)| assert_near("ΔH", value, spring_v, 0.0003));
    }
    let mut check = VoltageCheck::new(numbers[0].1);
    second.iter().for_each(|row| check.add(row));
    assert_near("ошибка", check.error_v(), expected.error_v, 0.0002);
    numbers[2].1
}

/// Шаг 4. В `profile` уже числа шага 3, вся сумма D + B лежит в D.
fn find_viscosity_and_magnets(expected: &Expected, profile: &ThrottleProfile, cogging: &mut Cogging) {
    let viscosity = search(FreeClosing::find_viscosity(profile.back_emf), profile);
    assert_near("B", viscosity, expected.viscosity, 0.005 * expected.viscosity);
    cogging.start_search(profile.inertia, profile.back_emf);
    let CoggingFound { period_pct, cogging_v } = std::iter::repeat_with(|| cogging.search()).flatten().next().unwrap();
    assert_near("λ", period_pct, expected.cogging_period_pct, 0.0001);
    cogging_v.into_iter().zip(expected.cogging_v).for_each(|(value, volts)| assert_near("C", value, volts, 0.0003));
}

fn search(mut closing: FreeClosing, profile: &ThrottleProfile) -> f32 {
    std::iter::repeat_with(|| closing.step(profile)).flatten().next().unwrap()
}

fn assert_near(name: &str, value: f32, expected: f32, tolerance: f32) {
    assert!((value - expected).abs() <= tolerance, "{name}: {value}, надо {expected} ± {tolerance}");
}

/// Цикл записи: показания датчиков 1 и 2, напряжение мотора, В.
type Recorded = ([f32; 2], f32);

fn path(name: &str) -> PathBuf {
    [env!("CARGO_MANIFEST_DIR"), "../../data/live-2026-12-24", name].iter().collect()
}

/// Одна фаза прежней калибровки. Строка: `c,время,показание 1,показание 2,милливольты`.
fn phase(name: &str) -> Vec<Recorded> {
    let text = std::fs::read_to_string(path("1-cal.txt")).unwrap();
    let from_phase = text.lines().skip_while(|line| *line != format!("# фаза: {name}")).skip(1);
    let number = |field: &str| field.parse::<f32>().unwrap();
    let cycles = from_phase.take_while(|line| line.starts_with("c,")).map(|line| match line.split(',').collect::<Vec<_>>()[..] {
        [_, _, raw_1, raw_2, millivolts] => ([number(raw_1), number(raw_2)], number(millivolts) / 1000.0),
        _ => panic!("{line}"),
    });
    cycles.collect()
}

/// Быстрые движения: задание, % хода, и цикл. Кадр строки: длина, `R` и числа, их порядок в `firmware/bench/docs/potok.md`.
fn fast_moves() -> Vec<(f32, Recorded)> {
    let bytes = std::fs::read(path("2-moves.bin")).unwrap();
    let (mut cycles, mut rest) = (vec![], &bytes[..]);
    while let [low, high, after @ ..] = rest {
        let (frame, next) = after.split_at(usize::from(u16::from_le_bytes([*low, *high])));
        rest = next;
        if frame[0] == b'R' && frame.len() == 97 {
            let word = |place: usize| u32::from_le_bytes(frame[place..place + 4].try_into().unwrap());
            cycles.push((f32::from_bits(word(25)), ([word(17) as f32, word(21) as f32], f32::from_bits(word(61)))));
        }
    }
    cycles
}
