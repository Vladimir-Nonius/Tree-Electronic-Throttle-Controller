//! Уравнение движения заслонки и его числа (`docs/calibration.ru.md`, «Шаг 3. Быстрые движения»).
//!
//! ```text
//! U(t − τ) = J·a + (D + B)·v + k_F·F·знак(v) + H(x) + ΔH(x)
//! ```
//!
//! Скорость и ускорение из-за шума разностью не вычислить. Поэтому обе части уравнения умножают на гладкое окно и складывают:
//! [`MotionWindow`] составляет по одному уравнению на цикл. [`Equations`] копит их и решает методом наименьших квадратов.
//! Они видят только положение и напряжение каждого цикла.
use crate::chisla::sqrt;
use crate::safety::ThrottleProfile;
use crate::safety::control::{CYCLE_S, History, S_PER_MS};
use crate::safety::limits::*;

/// W и длина окна, циклов.
const HALF_WINDOW: usize = FAST_WINDOW_MS as usize;
const WINDOW: usize = 2 * HALF_WINDOW + 1;

// Числа главы, которых нет в реестре.

/// Движется ли заслонка, решает наклон положения по девяти циклам.
const SLOPE_CYCLES: usize = 9;
/// Поправку δ ищут около такой задержки мотора, мс: U3(k) = U(k − 3).
const NEAR_DELAY_MS: usize = 3;
/// % хода: в этих точках ищут поправку пружины, уравнения берут только между крайними. Ближе к упорам быстрых движений нет, и
/// поправку там измерить нечем.
const SPRING_NODES_PCT: [f32; 4] = [15.0, 40.0, 65.0, 85.0];
/// Доля числа уравнений: удерживает поправку пружины там, где данных нет.
const SPRING_HOLD: f32 = 0.000_1;

/// Неизвестные по порядку: J, D + B, k_F, δ и четыре ΔH.
const UNKNOWNS: usize = 8;
const SPRING_UNKNOWNS_FROM: usize = 4;
/// Чтобы не терять разряды, неизвестные ищут в таких единицах: все слагаемые уравнения тогда около 1 В.
const INERTIA_UNIT: f32 = 1e-5;
const SPEED_COEF_UNIT: f32 = 1e-3;

/// Сколько циклов помнят: задержка напряжения, само окно и ещё половина наклона. Наклон в последнем цикле окна известен только
/// через четыре цикла.
const CYCLES_KEPT: usize = NEAR_DELAY_MS + WINDOW + SLOPE_CYCLES / 2;

/// Что нужно уравнению от одного цикла.
#[derive(Clone, Copy, Debug)]
struct Cycle {
    position_pct: f32,
    motor_voltage_v: f32,
    /// H(x) из шага 2.
    spring_v: f32,
    /// Напряжение не ограничено и не больше `calibration_duty_max` от сети.
    voltage_usable: bool,
}

/// Одно уравнение: множители при неизвестных и левая часть, В.
#[derive(Clone, Copy, Debug)]
pub struct Equation {
    factors: [f32; UNKNOWNS],
    voltage_v: f32,
}

/// Последние циклы.
#[derive(Clone, Copy, Debug)]
pub struct MotionWindow {
    /// Старые первыми.
    cycles: [Cycle; CYCLES_KEPT],
    recent: History<SLOPE_CYCLES>,
    /// Сколько циклов подряд заслонка движется в одну сторону быстрее `fast_speed_min_pct_s`, и в какую: +1 или −1.
    moving_cycles: usize,
    direction: f32,
}

impl MotionWindow {
    pub const fn empty() -> Self {
        let nothing = Cycle { position_pct: 0.0, motor_voltage_v: 0.0, spring_v: 0.0, voltage_usable: false };
        Self { cycles: [nothing; CYCLES_KEPT], recent: History::filled(0.0), moving_cycles: 0, direction: 0.0 }
    }

    /// Один цикл: положение, поданное напряжение и напряжение сети. `limited`: напряжение обрезала граница.
    /// Ответ: уравнение для цикла в середине окна, если оно годится (CAL-08). H и F берут из `measured`, их нашёл шаг 2.
    pub fn add(
        &mut self,
        position_pct: f32,
        motor_voltage_v: f32,
        supply_v: f32,
        limited: bool,
        measured: &ThrottleProfile,
    ) -> Option<Equation> {
        let voltage_usable = !limited && motor_voltage_v.abs() <= CALIBRATION_DUTY_MAX * supply_v;
        self.cycles.rotate_left(1);
        if let Some(newest) = self.cycles.last_mut() {
            *newest = Cycle { position_pct, motor_voltage_v, spring_v: measured.spring_at(position_pct), voltage_usable };
        }
        self.recent.push(position_pct);
        self.count_moving_cycles();
        (self.moving_cycles >= WINDOW).then(|| self.equation(measured.friction_avg_v)).flatten()
    }

    /// Наклон последних девяти положений это скорость в середине девятки, она же последний цикл окна.
    fn count_moving_cycles(&mut self) {
        let velocity_pct_s = self.recent.slope_per_s();
        let fast = velocity_pct_s.abs() > FAST_SPEED_MIN_PCT_S;
        let same_direction = velocity_pct_s * self.direction > 0.0;
        self.moving_cycles = match (fast, same_direction) {
            (false, _) => 0,
            (true, false) => 1,
            (true, true) => self.moving_cycles.saturating_add(1),
        };
        self.direction = 1.0_f32.copysign(velocity_pct_s);
    }

    /// Умножить обе части на веса и сложить. `None`: напряжение не годится или заслонка у края хода.
    fn equation(&self, friction_v: f32) -> Option<Equation> {
        // U3 главы: циклы, из которых берут напряжение, на три раньше циклов, из которых берут положение
        let positions = self.cycles.iter().skip(NEAR_DELAY_MS).take(WINDOW);
        let voltages = self.cycles.iter().take(WINDOW);
        let weights = WEIGHTS.value.iter().zip(&WEIGHTS.rate).zip(&WEIGHTS.acceleration);
        // положения отсчитывают от середины окна: так не теряют разряды
        let middle_pct = positions.clone().nth(HALF_WINDOW)?.position_pct;
        let (mut shift_pct, mut velocity_pct_s, mut acceleration_pct_s2) = (0.0, 0.0, 0.0);
        let (mut voltage_v, mut voltage_rate_v_s, mut voltages_usable) = (0.0, 0.0, true);
        for ((now, delayed), ((w0, w1), w2)) in positions.zip(voltages).zip(weights) {
            let from_middle_pct = now.position_pct - middle_pct;
            shift_pct += w0 * from_middle_pct;
            velocity_pct_s += w1 * from_middle_pct;
            acceleration_pct_s2 += w2 * from_middle_pct;
            voltage_v += w0 * (delayed.motor_voltage_v - now.spring_v);
            voltage_rate_v_s += w1 * delayed.motor_voltage_v;
            voltages_usable &= delayed.voltage_usable;
        }
        let position_pct = middle_pct + shift_pct;
        let [lowest_node, _, _, highest_node] = SPRING_NODES_PCT;
        if !voltages_usable || !(lowest_node..=highest_node).contains(&position_pct) {
            return None;
        }
        let [node_1, node_2, node_3, node_4] = spring_node_shares(position_pct);
        let factors = [
            acceleration_pct_s2 * INERTIA_UNIT,
            velocity_pct_s * SPEED_COEF_UNIT,
            friction_v.copysign(velocity_pct_s),
            voltage_rate_v_s * S_PER_MS,
            node_1,
            node_2,
            node_3,
            node_4,
        ];
        Some(Equation { factors, voltage_v })
    }
}

/// w0, w1 и w2 главы: сумма с такими весами даёт сглаженную величину, её скорость и её ускорение.
#[derive(Clone, Copy, Debug)]
struct Weights {
    value: [f32; WINDOW],
    rate: [f32; WINDOW],
    acceleration: [f32; WINDOW],
}

/// Веса один раз вычисляет компилятор. Поэтому здесь можно обращаться к ячейкам по номеру: ошибку в номере он не пропустит.
const WEIGHTS: Weights = Weights::new();

#[expect(clippy::indexing_slicing, clippy::arithmetic_side_effects, reason = "вычисляет компилятор")]
impl Weights {
    const fn new() -> Self {
        let (mut value, mut rate, mut acceleration) = ([0.0; WINDOW], [0.0; WINDOW], [0.0; WINDOW]);
        let mut index = 0;
        while index < WINDOW {
            let z = Self::place(index) / (HALF_WINDOW as f32 + 1.0);
            let q = 1.0 - z * z;
            value[index] = q * q * q * q;
            rate[index] = z * q * q * q;
            acceleration[index] = q * q * (7.0 * z * z - 1.0);
            index += 1;
        }
        let mean = Self::sum(&acceleration, 0) / WINDOW as f32;
        index = 0;
        while index < WINDOW {
            acceleration[index] -= mean;
            index += 1;
        }
        Self {
            value: Self::divided(value, Self::sum(&value, 0)),
            rate: Self::divided(rate, Self::sum(&rate, 1)),
            acceleration: Self::divided(acceleration, Self::sum(&acceleration, 2) / 2.0),
        }
    }

    /// j главы.
    const fn place(index: usize) -> f32 {
        index as f32 - HALF_WINDOW as f32
    }

    /// Σ w · (j · dt) в степени `power`.
    const fn sum(weights: &[f32; WINDOW], power: u32) -> f32 {
        let (mut sum, mut index) = (0.0, 0);
        while index < WINDOW {
            let (mut term, mut left) = (weights[index], power);
            while left > 0 {
                term *= Self::place(index) * CYCLE_S;
                left -= 1;
            }
            sum += term;
            index += 1;
        }
        sum
    }

    const fn divided(mut weights: [f32; WINDOW], divisor: f32) -> [f32; WINDOW] {
        let mut index = 0;
        while index < WINDOW {
            weights[index] /= divisor;
            index += 1;
        }
        weights
    }
}

/// Доли четырёх точек, в которых ищут поправку пружины, для этого места хода. Между точками прямая. За крайними поправка по прямой
/// убывает до нуля у упора: сама H там измерена медленным проходом, а чужая поправка её испортила бы.
fn spring_node_shares(position_pct: f32) -> [f32; 4] {
    let [node_1, node_2, node_3, node_4] = SPRING_NODES_PCT;
    let passed = |from: f32, to: f32| ((position_pct - from) / (to - from)).clamp(0.0, 1.0);
    let (rise, first, second) = (passed(0.0, node_1), passed(node_1, node_2), passed(node_2, node_3));
    let (third, fall) = (passed(node_3, node_4), passed(node_4, 100.0));
    [rise - first, first - second, second - third, third - fall]
}

/// Суммы метода наименьших квадратов: сами уравнения хранить не нужно.
#[derive(Clone, Copy, Debug)]
pub struct Equations {
    products: [[f32; UNKNOWNS]; UNKNOWNS],
    right: [f32; UNKNOWNS],
    count: u32,
}

impl Equations {
    pub const fn empty() -> Self {
        Self { products: [[0.0; UNKNOWNS]; UNKNOWNS], right: [0.0; UNKNOWNS], count: 0 }
    }

    pub fn count(&self) -> u32 {
        self.count
    }

    pub fn add(&mut self, equation: &Equation) {
        for ((row, right), factor) in self.products.iter_mut().zip(&mut self.right).zip(equation.factors) {
            row.iter_mut().zip(equation.factors).for_each(|(sum, other)| *sum += factor * other);
            *right += factor * equation.voltage_v;
        }
        self.count = self.count.saturating_add(1);
    }

    /// Уравнения двух серий вместе.
    pub fn joined(&self, other: &Self) -> Self {
        let mut both = *self;
        for (row, other_row) in both.products.iter_mut().zip(&other.products) {
            row.iter_mut().zip(other_row).for_each(|(sum, value)| *sum += value);
        }
        both.right.iter_mut().zip(other.right).for_each(|(sum, value)| *sum += value);
        both.count = self.count.saturating_add(other.count);
        both
    }

    /// Решить систему. `None`: решения нет, или J, D + B, k_F и τ не больше нуля.
    pub fn solve(&self) -> Option<MotionNumbers> {
        let mut table = [[0.0; UNKNOWNS + 1]; UNKNOWNS];
        for (index, (line, (products, right))) in table.iter_mut().zip(self.products.iter().zip(self.right)).enumerate() {
            line.iter_mut().zip(products.iter().copied().chain([right])).for_each(|(cell, value)| *cell = value);
            if index >= SPRING_UNKNOWNS_FROM {
                *line.get_mut(index)? += SPRING_HOLD * self.count as f32;
            }
        }
        let numbers = MotionNumbers::from_unknowns(eliminate(&mut table)?);
        numbers.is_possible().then_some(numbers)
    }
}

/// Исключить неизвестные по одному сверху вниз, затем найти их снизу вверх. Главные множители этой системы всегда больше нуля,
/// поэтому переставлять строки не нужно. `None`: система вырождена.
fn eliminate(table: &mut [[f32; UNKNOWNS + 1]; UNKNOWNS]) -> Option<[f32; UNKNOWNS]> {
    let mut lines = &mut table[..];
    let mut column = 0_usize;
    while let Some((main_line, below)) = lines.split_first_mut() {
        let main_factor = *main_line.get(column)?;
        for line in below.iter_mut() {
            let share = *line.get(column)? / main_factor;
            line.iter_mut().zip(main_line.iter()).skip(column).for_each(|(cell, main)| *cell -= share * main);
        }
        (lines, column) = (below, column.saturating_add(1));
    }
    let mut unknowns = [0.0; UNKNOWNS];
    for (index, line) in table.iter().enumerate().rev() {
        let known: f32 = line.iter().zip(unknowns).skip(index.saturating_add(1)).map(|(factor, value)| factor * value).sum();
        *unknowns.get_mut(index)? = (line.last()? - known) / line.get(index)?;
    }
    unknowns.iter().all(|unknown| unknown.is_finite()).then_some(unknowns)
}

/// Числа уравнения движения.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionNumbers {
    /// J, В·с²/%.
    pub inertia: f32,
    /// D + B, В·с/%.
    pub speed_coef: f32,
    /// k_F: во сколько раз трение в быстром движении отличается от трения медленного прохода.
    pub friction_scale: f32,
    /// τ.
    pub motor_delay_ms: f32,
    /// ΔH в точках 15, 40, 65 и 85 %.
    pub spring_correction_v: [f32; 4],
}

impl MotionNumbers {
    fn from_unknowns(unknowns: [f32; UNKNOWNS]) -> Self {
        let [inertia, speed_coef, friction_scale, delay_correction_ms, dh_1, dh_2, dh_3, dh_4] = unknowns;
        Self {
            inertia: inertia * INERTIA_UNIT,
            speed_coef: speed_coef * SPEED_COEF_UNIT,
            friction_scale,
            motor_delay_ms: NEAR_DELAY_MS as f32 + delay_correction_ms,
            spring_correction_v: [dh_1, dh_2, dh_3, dh_4],
        }
    }

    fn is_possible(&self) -> bool {
        self.inertia > 0.0 && self.speed_coef > 0.0 && self.friction_scale > 0.0 && self.motor_delay_ms > 0.0
    }

    /// J + (D + B) · τ: общее запаздывание.
    pub fn lag(&self) -> f32 {
        self.inertia + self.speed_coef * self.motor_delay_ms * S_PER_MS
    }

    /// Паспорт с этими числами: в `measured` лежат H и F шага 2. D и B ещё не разделены, поэтому D = D + B, а B = 0.
    pub fn applied_to(&self, measured: &ThrottleProfile) -> ThrottleProfile {
        let mut profile = ThrottleProfile {
            friction_avg_v: self.friction_scale * measured.friction_avg_v,
            inertia: self.inertia,
            back_emf: self.speed_coef,
            viscosity: 0.0,
            motor_delay_ms: self.motor_delay_ms,
            ..*measured
        };
        let last_point = profile.spring_v.len().saturating_sub(1) as f32;
        for (point, spring_v) in profile.spring_v.iter_mut().enumerate() {
            let shares = spring_node_shares(point as f32 / last_point * 100.0);
            *spring_v += shares.iter().zip(self.spring_correction_v).map(|(share, volts)| share * volts).sum::<f32>();
        }
        profile
    }

    /// Насколько части уравнения отличаются с этими числами, В.
    fn difference_v(&self, equation: &Equation) -> f32 {
        let [dh_1, dh_2, dh_3, dh_4] = self.spring_correction_v;
        let unknowns = [
            self.inertia / INERTIA_UNIT,
            self.speed_coef / SPEED_COEF_UNIT,
            self.friction_scale,
            self.motor_delay_ms - NEAR_DELAY_MS as f32,
            dh_1,
            dh_2,
            dh_3,
            dh_4,
        ];
        equation.voltage_v - unknowns.iter().zip(equation.factors).map(|(unknown, factor)| unknown * factor).sum::<f32>()
    }
}

/// Проверка чисел на уравнениях, которых они не видели (CAL-05).
#[derive(Clone, Copy, Debug)]
pub struct VoltageCheck {
    numbers: MotionNumbers,
    squares_sum: f32,
    count: u32,
}

impl VoltageCheck {
    pub const fn new(numbers: MotionNumbers) -> Self {
        Self { numbers, squares_sum: 0.0, count: 0 }
    }

    pub const fn numbers(&self) -> &MotionNumbers {
        &self.numbers
    }

    pub fn add(&mut self, equation: &Equation) {
        let difference_v = self.numbers.difference_v(equation);
        self.squares_sum += difference_v * difference_v;
        self.count = self.count.saturating_add(1);
    }

    /// Среднеквадратичная разность частей уравнений, В.
    pub fn error_v(&self) -> f32 {
        sqrt(self.squares_sum / self.count as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::safety::live_profile::LIVE_PROFILE;

    fn assert_near(value: f32, expected: f32, tolerance: f32) {
        assert!((value - expected).abs() <= tolerance, "{value}, надо {expected} ± {tolerance}");
    }

    /// Веса дают значение, скорость и ускорение движения, сглаженного одним и тем же окном. Проверка: волна 10 Гц.
    #[test]
    fn weights_smooth_everything_alike() {
        let turn = core::f64::consts::TAU * 10.0;
        let place_s = |index: usize| (index as f64 - 14.0) / 1000.0;
        let wave = |function: fn(f64) -> f64, scale: f64| {
            core::array::from_fn::<_, WINDOW, _>(|index| (scale * function(turn * place_s(index) + 0.7)) as f32)
        };
        let (position, velocity) = (wave(f64::sin, 1.0), wave(f64::cos, turn));
        let acceleration = wave(f64::sin, -turn * turn);
        let sum = |weights: &[f32; WINDOW], values: [f32; WINDOW]| -> f32 {
            weights.iter().zip(values).map(|(w, value)| w * value).sum()
        };
        assert_near(sum(&WEIGHTS.value, [1.0; WINDOW]), 1.0, 1e-6);
        assert_near(sum(&WEIGHTS.rate, position), sum(&WEIGHTS.value, velocity), 0.002);
        assert_near(sum(&WEIGHTS.acceleration, position), sum(&WEIGHTS.value, acceleration), 0.3);
    }

    /// Сколько уравнений дало движение по 0,2 % за цикл через весь ход. Напряжение 5 В, сеть 12 В.
    fn count_equations(opens: bool, voltage: impl Fn(usize) -> (f32, bool)) -> usize {
        let mut window = MotionWindow::empty();
        let place = |cycle: usize| if opens { 0.1 + 0.2 * cycle as f32 } else { 99.9 - 0.2 * cycle as f32 };
        let equations = (0..500).filter_map(|cycle| {
            let (motor_voltage_v, limited) = voltage(cycle);
            window.add(place(cycle), motor_voltage_v, 12.0, limited, &LIVE_PROFILE)
        });
        equations.count()
    }

    /// Между 15 и 85 % лежат 350 циклов. CAL-08: один цикл с ограниченным напряжением или с напряжением больше 0,6 · 12 = 7,2 В
    /// входит в 29 окон, все эти уравнения не берут.
    #[test]
    fn rows_need_a_usable_voltage() {
        for opens in [true, false] {
            assert_eq!(count_equations(opens, |_| (5.0, false)), 350);
            assert_eq!(count_equations(opens, |cycle| (5.0, cycle == 250)), 350 - 29);
            assert_eq!(count_equations(opens, |cycle| (if cycle == 250 { 7.3 } else { 5.0 }, false)), 350 - 29);
            assert_eq!(count_equations(opens, |cycle| (if cycle == 250 { -7.3 } else { 5.0 }, false)), 350 - 29);
            assert_eq!(count_equations(opens, |_| (7.1, false)), 350);
        }
    }

    /// Всё окно заслонка движется в одну сторону быстрее 60 %/с.
    #[test]
    fn rows_need_a_fast_motion() {
        let count = |path: &mut dyn Iterator<Item = f32>| {
            let mut window = MotionWindow::empty();
            path.filter_map(|position_pct| window.add(position_pct, 2.0, 12.0, false, &LIVE_PROFILE)).count()
        };
        assert_eq!(count(&mut (0..1000).map(|cycle| 20.0 + 0.059 * cycle as f32)), 0);
        assert!(count(&mut (0..1000).map(|cycle| 20.0 + 0.061 * cycle as f32)) > 900);
        // 28 циклов в одну сторону, потом обратно: окну нужно 29 и ещё восемь на наклон
        let there_and_back = |half: i32| (0..2000).map(move |cycle| 40.0 + 0.2 * ((cycle % (2 * half)) - half).abs() as f32);
        assert_eq!(count(&mut there_and_back(28)), 0);
        assert!(count(&mut there_and_back(60)) > 0);
    }

    /// Заслонка разворачивается на полной скорости, 800 %/с, между циклами 100 и 101: стоящих циклов нет совсем. Уравнение цикла k
    /// готово в цикле k + 18. Последнее окно до разворота кончается циклом 100, первое после начинается с 101: середины 86 и 115.
    #[test]
    fn rows_do_not_cross_a_turn() {
        let mut window = MotionWindow::empty();
        for cycle in 0..200 {
            let position_pct = 85.0 - 0.8 * (cycle as f32 - 100.5).abs();
            let row = window.add(position_pct, 2.0, 12.0, false, &LIVE_PROFILE);
            if cycle > 60 {
                assert_eq!(row.is_some(), !(87 + 18..=114 + 18).contains(&cycle), "{cycle}");
            }
        }
    }

    /// Куда и за сколько мс заслонка плавно переходит: так она бывает во всех местах хода с разной скоростью.
    const PATH: [(f32, f32); 10] = [
        (95.0, 300.0),
        (5.0, 700.0),
        (75.0, 130.0),
        (30.0, 200.0),
        (90.0, 180.0),
        (15.0, 150.0),
        (60.0, 420.0),
        (3.0, 160.0),
        (96.0, 220.0),
        (40.0, 300.0),
    ];

    /// Положение, скорость и ускорение. Каждый переход это половина волны косинуса.
    fn motion(mut time_ms: f32) -> (f32, f32, f32) {
        let mut from = 5.0;
        for (to, duration_ms) in PATH {
            if time_ms < duration_ms {
                let (turn, half) = (core::f32::consts::PI / duration_ms, (to - from) / 2.0);
                let (sin, cos) = (turn * time_ms).sin_cos();
                return (from + half * (1.0 - cos), half * turn * sin * 1e3, half * turn * turn * cos * 1e6);
            }
            time_ms -= duration_ms;
            from = to;
        }
        (from, 0.0, 0.0)
    }

    const TRUE_NUMBERS: MotionNumbers = MotionNumbers {
        inertia: 7.0e-5,
        speed_coef: 5.2e-3,
        friction_scale: 0.85,
        motor_delay_ms: 2.4,
        spring_correction_v: [0.06, -0.04, 0.10, 0.02],
    };

    /// Уравнения движения заслонки с числами `TRUE_NUMBERS`: напряжение на τ раньше движения.
    fn synthetic_rows() -> Vec<Equation> {
        let numbers = &TRUE_NUMBERS;
        let voltage = |time_ms: f32| {
            let (x, v, a) = motion(time_ms + numbers.motor_delay_ms);
            let shares = spring_node_shares(x);
            let correction: f32 = shares.iter().zip(numbers.spring_correction_v).map(|(share, volts)| share * volts).sum();
            let friction = numbers.friction_scale * LIVE_PROFILE.friction_avg_v * v.signum();
            numbers.inertia * a + numbers.speed_coef * v + friction + LIVE_PROFILE.spring_at(x) + correction
        };
        let mut window = MotionWindow::empty();
        let rows = (0..2760).filter_map(|ms| {
            let time_ms = ms as f32;
            window.add(motion(time_ms).0, voltage(time_ms), 20.0, false, &LIVE_PROFILE)
        });
        rows.collect()
    }

    fn sums(rows: &[Equation]) -> Equations {
        let mut equations = Equations::empty();
        rows.iter().for_each(|row| equations.add(row));
        equations
    }

    /// CAL-03. Числа, с которыми двигалась заслонка, находятся: и сразу, и по двум частям движения вместе.
    #[test]
    fn known_numbers_are_found() {
        let rows = synthetic_rows();
        let (first, second) = rows.split_at(rows.len() / 2);
        assert!(rows.len() > 1500, "{}", rows.len());
        for found in [sums(&rows).solve().unwrap(), sums(first).joined(&sums(second)).solve().unwrap()] {
            assert_near(found.inertia, TRUE_NUMBERS.inertia, 0.01 * TRUE_NUMBERS.inertia);
            assert_near(found.speed_coef, TRUE_NUMBERS.speed_coef, 0.003 * TRUE_NUMBERS.speed_coef);
            assert_near(found.friction_scale, TRUE_NUMBERS.friction_scale, 0.005);
            assert_near(found.motor_delay_ms, TRUE_NUMBERS.motor_delay_ms, 0.05);
            for (value, expected) in found.spring_correction_v.into_iter().zip(TRUE_NUMBERS.spring_correction_v) {
                assert_near(value, expected, 0.01);
            }
        }
    }

    /// CAL-05. С верными числами части уравнений почти равны. Ошибка трения 0,1 от 0,95 В даёт ровно эту разность.
    #[test]
    fn check_sees_wrong_numbers() {
        let rows = synthetic_rows();
        let error_v = |numbers: MotionNumbers| {
            let mut check = VoltageCheck::new(numbers);
            rows.iter().for_each(|row| check.add(row));
            check.error_v()
        };
        assert_near(error_v(TRUE_NUMBERS), 0.0, 0.01);
        let wrong = MotionNumbers { friction_scale: TRUE_NUMBERS.friction_scale + 0.1, ..TRUE_NUMBERS };
        assert_near(error_v(wrong), 0.1 * LIVE_PROFILE.friction_avg_v, 0.005);
    }

    /// Уравнений нет, все они одинаковы, или инерция получилась отрицательной: решения нет.
    #[test]
    fn impossible_numbers_are_refused() {
        assert_eq!(Equations::empty().solve(), None);
        let rows = synthetic_rows();
        assert_eq!(sums(&[rows[0]; 600]).solve(), None);
        let mirrored: Vec<_> = rows.iter().map(|row| Equation { voltage_v: -row.voltage_v, ..*row }).collect();
        assert_eq!(sums(&mirrored).solve(), None);
    }

    /// CAL-03. Поправки входят в H и F. Точки таблицы 6, 16, 26 и 34 это 15, 40, 65 и 85 % хода. Между ними прямая: в точке 10,
    /// на 25 %, получается 0,06 − 0,10 · 10 / 25, а точки 21 и 30 стоят посередине. У упоров поправки нет, в точках 3 и 37 её
    /// половина.
    #[test]
    fn numbers_go_into_the_profile() {
        let profile = TRUE_NUMBERS.applied_to(&LIVE_PROFILE);
        assert_near(profile.friction_avg_v, 0.85 * LIVE_PROFILE.friction_avg_v, 1e-6);
        assert_eq!((profile.inertia, profile.back_emf, profile.viscosity), (7.0e-5, 5.2e-3, 0.0));
        assert_eq!(profile.motor_delay_ms, 2.4);
        for (point, correction_v) in [
            (0, 0.0),
            (3, 0.03),
            (6, 0.06),
            (10, 0.02),
            (16, -0.04),
            (21, 0.03),
            (26, 0.10),
            (30, 0.06),
            (34, 0.02),
            (37, 0.01),
            (40, 0.0),
        ] {
            assert_near(profile.spring_v[point] - LIVE_PROFILE.spring_v[point], correction_v, 1e-6);
        }
    }

    /// 6,0·10⁻⁵ + 4,8·10⁻³ · 0,0025 = 7,2·10⁻⁵.
    #[test]
    fn lag_of_known_numbers() {
        let numbers = MotionNumbers { inertia: 6.0e-5, speed_coef: 4.8e-3, motor_delay_ms: 2.5, ..TRUE_NUMBERS };
        assert_near(numbers.lag(), 7.2e-5, 1e-9);
    }
}
