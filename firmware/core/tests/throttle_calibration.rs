//! Расчёт калибровки заслонки на живых записях стенда, без моделей. Движения в них выполняла прежняя программа, а числа
//! считает новая. Ожидаемые числа посчитаны отдельно, на Python и с двойной точностью, по формулам главы «Калибровка».
use std::path::PathBuf;
use tetc_core::safety::control::throttle_calibration::cogging::{Cogging, CoggingFound};
use tetc_core::safety::control::throttle_calibration::free_closing::FreeClosing;
use tetc_core::safety::control::throttle_calibration::motion_equation::{Equations, MotionNumbers, MotionWindow, VoltageCheck};
use tetc_core::safety::control::throttle_calibration::slow_pass::SlowPassSums;
use tetc_core::safety::{COGGING_POINTS, CalibrationReason, SensorEnds, ThrottleProfile};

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
    friction_avg_v: 0.95295,
    spring_v: [1.54436, 1.86068, 2.06629, 2.30196],
    spring_closing_time_ms: 109.0,
    temporary_inertia: 7.59926e-05,
    series: [
        (1309, 5.86258e-05, 4.839655e-03, 0.84125, 2.5814, [0.0366, 0.0725, 0.1136, 0.0772]),
        (1288, 6.14398e-05, 4.786129e-03, 0.85385, 2.3913, [0.0224, 0.0485, 0.1077, 0.0766]),
        (2597, 6.02040e-05, 4.811416e-03, 0.84805, 2.4772, [0.0288, 0.0608, 0.1106, 0.0780]),
    ],
    error_v: 0.06817,
    viscosity: 6.53487e-04,
    cogging_period_pct: 3.46749,
    cogging_v: [
        0.0410, 0.1470, 0.1369, 0.0765, -0.0087, -0.0601, -0.0735, -0.0490, -0.0140, 0.0042, -0.0049, 0.0069, 0.0052, -0.0720,
        -0.0882, -0.0475,
    ],
};

const SENSOR_2: Expected = Expected {
    sensor: 1,
    ends: SensorEnds { closed_raw: 5_934, open_raw: 53_167 },
    friction_avg_v: 0.95364,
    spring_v: [1.54776, 1.85896, 2.06318, 2.30366],
    spring_closing_time_ms: 109.0,
    temporary_inertia: 7.63624e-05,
    series: [
        (1311, 6.11083e-05, 4.856972e-03, 0.83985, 2.2356, [0.0376, 0.0743, 0.1207, 0.0662]),
        (1290, 6.22329e-05, 4.810419e-03, 0.84884, 2.1423, [0.0280, 0.0515, 0.1148, 0.0551]),
        (2601, 6.17590e-05, 4.832752e-03, 0.84473, 2.1890, [0.0324, 0.0631, 0.1177, 0.0616]),
    ],
    error_v: 0.06637,
    viscosity: 6.28979e-04,
    cogging_period_pct: 3.45679,
    cogging_v: [
        0.0224, 0.1511, 0.1261, 0.0473, -0.0278, -0.0636, -0.0563, -0.0391, 0.0054, -0.0042, 0.0045, 0.0118, -0.0088, -0.0580,
        -0.0652, -0.0456,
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

/// Медленный проход: положения с напряжениями и цикл, в котором заслонка была выше всего. Дальше она закрывается.
fn recorded_pass(expected: &Expected) -> (Vec<(f32, f32)>, usize) {
    let positions = phase("петля").into_iter().map(|(raw, volts)| (expected.ends.position_pct(raw[expected.sensor]), volts));
    let pass: Vec<(f32, f32)> = positions.collect();
    let highest = (0..pass.len()).max_by(|a, b| pass[*a].0.total_cmp(&pass[*b].0)).unwrap();
    (pass, highest)
}

/// Шаг 2: пружина, трение и суммы для магнитов.
fn pass_slowly(expected: &Expected, profile: &mut ThrottleProfile) -> Box<Cogging> {
    let (pass, highest) = recorded_pass(expected);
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

/// К той же записи приложена рука: две секунды она помогает открывать, и мотору нужно на 1,5 В меньше. Сначала при открывании, затем
/// при закрывании. Сама запись проверку проходит, с рукой нет. Наибольшее отличие от F тоже посчитал Python.
#[test]
fn hand_on_the_throttle_is_refused() {
    for (expected, opening_v, closing_v) in [(SENSOR_1, 0.75909, 0.71415), (SENSOR_2, 0.75446, 0.71465)] {
        let (pass, highest) = recorded_pass(&expected);
        for (hand_from, unevenness_v) in [(4000, opening_v), (highest + 3000, closing_v)] {
            let mut sums = SlowPassSums::empty();
            for (cycle, (position_pct, volts)) in pass.iter().enumerate() {
                let hand_v = if (hand_from..hand_from + 2000).contains(&cycle) { 1.5 } else { 0.0 };
                sums.add(*position_pct, volts - hand_v, cycle < highest);
            }
            let refused = sums.friction_avg_v().unwrap_err();
            assert_eq!((refused.reason, refused.limit), (CalibrationReason::VoltageErrorLarge, 0.3));
            assert_near("отличие от F", refused.measured, unevenness_v, 0.0003);
        }
    }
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
