//! Магниты мотора: период λ и таблица C(x) по данным медленного прохода (`docs/calibration.ru.md`, «Шаг 4. Вязкое трение и
//! магниты»).
//!
//! Шаг 2 копит напряжение по мелким долям хода. Шаг 4 ищет в нём то, что повторяется: мост в это время отключён, поиск разделён
//! между циклами управления.
use super::slow_pass::MovingCycle;
use crate::chisla::{frac, sincos_turns, sqrt};
use crate::safety::COGGING_POINTS;
use crate::safety::limits::*;

/// Долей хода от `cogging_low_pct` до `cogging_high_pct`.
const BINS: usize = ((COGGING_HIGH_PCT - COGGING_LOW_PCT) / COGGING_BIN_PCT) as usize;

// Числа главы, которых нет в реестре.

/// Циклов меньше: доля хода не измерена.
const BIN_CYCLES_MIN: u32 = 3;
/// % хода: сначала плавную часть напряжения берут по точкам не дальше этого.
const FIRST_REACH_PCT: f32 = 4.0;
/// Частоту ищут от 1/8 до 1 на процент хода, с шагом 1/336, затем 1/3360. Здесь она выражена в долях по 1/3360.
const FREQUENCY_UNIT: f32 = 3360.0;
const FREQUENCY_MIN: u32 = 420;
const FREQUENCY_MAX: u32 = 3360;
const COARSE_STEP: u32 = 10;
/// Сколько волн складывают для одной частоты: n = 1, 2, 3.
const WAVES: usize = 3;
/// % хода: граница нижней и верхней половины.
const MIDDLE_PCT: f32 = 50.0;

/// Сколько долей хода проходит один цикл управления: больше не помещается в `cycle_budget_ms`. На результат не влияет.
const SMOOTH_BINS_PER_CYCLE: usize = 2;
const FOLD_BINS_PER_CYCLE: usize = 28;

/// Что нашёл поиск. Магнитов не видно: период ноль, это не отказ.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoggingFound {
    /// λ.
    pub period_pct: f32,
    /// C.
    pub cogging_v: [f32; COGGING_POINTS],
}

/// Пункты главы по порядку.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    /// 1 и 2. Вычесть движение и плавную часть.
    Smooth,
    /// Посчитать измеренные доли каждой стороны.
    Count,
    /// 3. Перебрать частоты.
    Sweep,
    /// 4. Вычесть плавную часть снова, теперь по точкам не дальше λ.
    SmoothAgain,
    /// 5. Разложить остатки по частям периода.
    Fold,
    /// 6. Сравнить две половины хода: таблица нижней, затем верхней.
    LowerHalf,
    UpperHalf,
    /// 5. Таблица по всему ходу.
    WholeTravel,
}

/// Которая порция долей хода следующая: сначала все порции открывания, затем все порции закрывания.
#[derive(Clone, Copy, Debug)]
struct Cursor {
    /// 0 открывание, 1 закрывание.
    side: usize,
    portion: usize,
}

impl Cursor {
    const START: Self = Self { side: 0, portion: 0 };

    /// Порция готова, у каждой стороны их `portions`. Ответ «да»: пройдены обе стороны.
    fn advance(&mut self, portions: usize) -> bool {
        self.portion = self.portion.saturating_add(1);
        if self.portion >= portions {
            *self = Self { side: self.side.saturating_add(1), portion: 0 };
        }
        let done = self.side > 1;
        if done {
            *self = Self::START;
        }
        done
    }
}

/// Суммы медленного прохода и поиск магнитов.
#[derive(Clone, Copy, Debug)]
pub struct Cogging {
    opening: [Bin; BINS],
    closing: [Bin; BINS],
    /// J и D + B: ими из напряжения вычитают движение.
    inertia: f32,
    speed_coef: f32,
    stage: Stage,
    next: Cursor,
    /// Сколько долей измерено при открывании и при закрывании: на это число делят P.
    measured_bins: [f32; 2],
    /// P нынешней частоты, лучшая P и её частота.
    sweep: Sweep,
    power: f32,
    best_power: f32,
    best_frequency: u32,
    /// Остатки по частям периода.
    lower_half: PeriodSums,
    upper_half: PeriodSums,
    lower_table: [f32; COGGING_POINTS],
}

impl Cogging {
    pub const fn empty() -> Self {
        Self {
            opening: [Bin::EMPTY; BINS],
            closing: [Bin::EMPTY; BINS],
            inertia: 0.0,
            speed_coef: 0.0,
            stage: Stage::Smooth,
            next: Cursor::START,
            measured_bins: [1.0; 2],
            sweep: Sweep::COARSE,
            power: 0.0,
            best_power: 0.0,
            best_frequency: FREQUENCY_MIN,
            lower_half: PeriodSums::EMPTY,
            upper_half: PeriodSums::EMPTY,
            lower_table: [0.0; COGGING_POINTS],
        }
    }

    /// Забыть прежний проход. Сумм много, поэтому их стирают на месте, а не копируют через стек.
    pub fn clear(&mut self) {
        self.opening.fill(Bin::EMPTY);
        self.closing.fill(Bin::EMPTY);
    }

    /// Учесть цикл прохода, в котором заслонка двигалась.
    pub fn add(&mut self, moving: &MovingCycle) {
        let place = (moving.position_pct - COGGING_LOW_PCT) / COGGING_BIN_PCT;
        let side = if moving.opens { &mut self.opening } else { &mut self.closing };
        if let Some(bin) = side.get_mut(place as usize).filter(|_| place >= 0.0) {
            bin.voltage_sum += moving.motor_voltage_v;
            bin.velocity_sum += moving.velocity_pct_s;
            bin.acceleration_sum += moving.acceleration_pct_s2;
            bin.cycles = bin.cycles.saturating_add(1);
        }
    }

    /// Начать поиск: J и D + B уже известны.
    pub fn start_search(&mut self, inertia: f32, speed_coef: f32) {
        (self.inertia, self.speed_coef) = (inertia, speed_coef);
        (self.stage, self.next, self.sweep) = (Stage::Smooth, Cursor::START, Sweep::COARSE);
        (self.power, self.best_power, self.best_frequency) = (0.0, 0.0, FREQUENCY_MIN);
        (self.lower_half, self.upper_half) = (PeriodSums::EMPTY, PeriodSums::EMPTY);
    }

    /// Один цикл поиска. `None`: ещё не закончен.
    pub fn search(&mut self) -> Option<CoggingFound> {
        match self.stage {
            Stage::Smooth => {
                if self.subtract_smooth_part(FIRST_REACH_PCT) {
                    self.stage = Stage::Count;
                }
            }
            Stage::Count => {
                if self.count_measured_bins() {
                    self.stage = Stage::Sweep;
                }
            }
            Stage::Sweep => {
                if self.add_to_power() && !self.next_frequency() {
                    self.stage = Stage::SmoothAgain;
                }
            }
            Stage::SmoothAgain => {
                if self.subtract_smooth_part(self.period_pct()) {
                    self.stage = Stage::Fold;
                }
            }
            Stage::Fold => {
                if self.fold() {
                    self.stage = Stage::LowerHalf;
                }
            }
            Stage::LowerHalf => (self.lower_table, self.stage) = (self.lower_half.table(), Stage::UpperHalf),
            Stage::UpperHalf => {
                // магниты есть, только если на двух половинах хода они похожи
                if correlation(&self.lower_table, &self.upper_half.table()) < COGGING_MATCH_MIN {
                    return Some(CoggingFound { period_pct: 0.0, cogging_v: [0.0; COGGING_POINTS] });
                }
                self.stage = Stage::WholeTravel;
            }
            Stage::WholeTravel => {
                let cogging_v = self.lower_half.joined(&self.upper_half).table();
                return Some(CoggingFound { period_pct: self.period_pct(), cogging_v });
            }
        }
        None
    }

    /// Доли одной стороны.
    fn bins(&self, side: usize) -> &[Bin; BINS] {
        if side == 0 { &self.opening } else { &self.closing }
    }

    /// Остатки порции долей: напряжение без движения и без плавной части. Плавная часть это прямая по точкам той же стороны не
    /// дальше `reach_pct`. Ответ «да»: готовы все доли.
    fn subtract_smooth_part(&mut self, reach_pct: f32) -> bool {
        let Cursor { side, portion } = self.next;
        let first = portion.saturating_mul(SMOOTH_BINS_PER_CYCLE);
        for middle in first..first.saturating_add(SMOOTH_BINS_PER_CYCLE) {
            let residual_v = self.residual(side, middle, reach_pct);
            let bins = if side == 0 { &mut self.opening } else { &mut self.closing };
            if let (Some(bin), Some(residual_v)) = (bins.get_mut(middle), residual_v) {
                bin.residual_v = residual_v;
            }
        }
        self.next.advance(BINS / SMOOTH_BINS_PER_CYCLE)
    }

    /// Остаток одной доли. `None`: доля не измерена.
    fn residual(&self, side: usize, middle: usize, reach_pct: f32) -> Option<f32> {
        let voltage_at_rest = |bin: &Bin| bin.voltage_at_rest(self.inertia, self.speed_coef);
        let bins = self.bins(side);
        let voltage_v = bins.get(middle).and_then(voltage_at_rest)?;
        let reach = (reach_pct / COGGING_BIN_PCT) as usize;
        let first = middle.saturating_sub(reach);
        let last = middle.saturating_add(reach);
        let mut line = Line::EMPTY;
        for (index, near) in bins.iter().enumerate().skip(first).take_while(|(index, _)| *index <= last) {
            if let Some(near_v) = voltage_at_rest(near) {
                line.add(index as f32 - middle as f32, near_v - voltage_v);
            }
        }
        Some(-line.at_zero())
    }

    /// Посчитать измеренные доли одной стороны. Ответ «да»: посчитаны обе.
    fn count_measured_bins(&mut self) -> bool {
        let Cursor { side, .. } = self.next;
        let measured = self.bins(side).iter().filter(|bin| bin.is_measured()).count().max(1);
        if let Some(count) = self.measured_bins.get_mut(side) {
            *count = measured as f32;
        }
        self.next.advance(1)
    }

    /// Прибавить к P нынешней частоты одну волну одной стороны. Ответ «да»: P готова.
    fn add_to_power(&mut self) -> bool {
        let Cursor { side, portion } = self.next;
        let n = portion as f32 + 1.0;
        let turns_per_bin = n * self.sweep.frequency as f32 / FREQUENCY_UNIT * COGGING_BIN_PCT;
        let measured_bins = self.measured_bins.get(side).copied().unwrap_or(1.0);
        self.power += wave_power(self.bins(side), turns_per_bin) / measured_bins;
        self.next.advance(WAVES)
    }

    /// P готова: лучшая ли это частота, и какая следующая. Крупный шаг кончился: мелкий около лучшей. Ответ «нет»: кончился и он.
    fn next_frequency(&mut self) -> bool {
        if self.power > self.best_power {
            (self.best_power, self.best_frequency) = (self.power, self.sweep.frequency);
        }
        self.power = 0.0;
        if self.sweep.next() {
            return true;
        }
        let was_coarse = self.sweep.step == COARSE_STEP;
        self.sweep = Sweep::near(self.best_frequency);
        was_coarse
    }

    /// λ = 1 / f.
    fn period_pct(&self) -> f32 {
        FREQUENCY_UNIT / self.best_frequency as f32
    }

    /// Разложить остатки порции долей по частям периода, отдельно для нижней и верхней половин хода. Ответ «да»: разложены все.
    fn fold(&mut self) -> bool {
        let Cursor { side, portion } = self.next;
        let bins = if side == 0 { &self.opening } else { &self.closing };
        let first = portion.saturating_mul(FOLD_BINS_PER_CYCLE);
        for (index, bin) in bins.iter().enumerate().skip(first).take(FOLD_BINS_PER_CYCLE).filter(|(_, bin)| bin.is_measured()) {
            let place_pct = COGGING_LOW_PCT + (index as f32 + 0.5) * COGGING_BIN_PCT;
            let half = if place_pct < MIDDLE_PCT { &mut self.lower_half } else { &mut self.upper_half };
            half.add(side, frac(place_pct * self.best_frequency as f32 / FREQUENCY_UNIT), bin.residual_v);
        }
        self.next.advance(BINS / FOLD_BINS_PER_CYCLE)
    }
}

/// Одна доля хода и одна сторона.
#[derive(Clone, Copy, Debug)]
struct Bin {
    voltage_sum: f32,
    velocity_sum: f32,
    acceleration_sum: f32,
    cycles: u32,
    /// То, что осталось после вычитания плавной части. У неизмеренной доли ноль.
    residual_v: f32,
}

impl Bin {
    const EMPTY: Self = Self { voltage_sum: 0.0, velocity_sum: 0.0, acceleration_sum: 0.0, cycles: 0, residual_v: 0.0 };

    fn is_measured(&self) -> bool {
        self.cycles >= BIN_CYCLES_MIN
    }

    /// Среднее U − J·ā − (D + B)·v̄. `None`: доля не измерена.
    fn voltage_at_rest(&self, inertia: f32, speed_coef: f32) -> Option<f32> {
        let motion_sum = inertia * self.acceleration_sum + speed_coef * self.velocity_sum;
        self.is_measured().then(|| (self.voltage_sum - motion_sum) / self.cycles as f32)
    }
}

/// Прямая по точкам методом наименьших квадратов.
#[derive(Clone, Copy, Debug)]
struct Line {
    count: f32,
    x: f32,
    y: f32,
    xx: f32,
    xy: f32,
}

impl Line {
    const EMPTY: Self = Self { count: 0.0, x: 0.0, y: 0.0, xx: 0.0, xy: 0.0 };

    fn add(&mut self, x: f32, y: f32) {
        self.count += 1.0;
        self.x += x;
        self.y += y;
        self.xx += x * x;
        self.xy += x * y;
    }

    /// Высота прямой при x = 0. Точка одна: сама эта точка.
    fn at_zero(&self) -> f32 {
        let spread = self.count * self.xx - self.x * self.x;
        if spread > 0.0 { (self.y * self.xx - self.x * self.xy) / spread } else { self.y / self.count }
    }
}

/// Частоты, которые перебирают, в долях по 1/3360.
#[derive(Clone, Copy, Debug)]
struct Sweep {
    frequency: u32,
    step: u32,
    last: u32,
}

impl Sweep {
    const COARSE: Self = Self { frequency: FREQUENCY_MIN, step: COARSE_STEP, last: FREQUENCY_MAX };

    /// Мелкий шаг около лучшей частоты.
    fn near(best: u32) -> Self {
        let first = best.saturating_sub(COARSE_STEP).max(FREQUENCY_MIN);
        Self { frequency: first, step: 1, last: best.saturating_add(COARSE_STEP).min(FREQUENCY_MAX) }
    }

    /// Следующая частота. Ответ «нет»: частоты кончились.
    fn next(&mut self) -> bool {
        self.frequency = self.frequency.saturating_add(self.step);
        self.frequency <= self.last
    }
}

/// | Σ остаток(x) · exp( −2πi · n · f · x ) |² по долям одной стороны. `turns_per_bin`: на столько оборотов волна поворачивается
/// от доли к доле, n · f · `cogging_bin_pct`.
///
/// Доли стоят через равные промежутки, поэтому синус и косинус каждой не нужны: хватает двух последних сумм (способ Гёрцеля).
fn wave_power(bins: &[Bin; BINS], turns_per_bin: f32) -> f32 {
    let (_, cos) = sincos_turns(turns_per_bin);
    let twice_cos = 2.0 * cos;
    let (mut last, mut before_last) = (0.0, 0.0);
    for bin in bins {
        (last, before_last) = (bin.residual_v + twice_cos * last - before_last, last);
    }
    last * last + before_last * before_last - twice_cos * last * before_last
}

/// Остатки, разложенные по частям периода, отдельно для открывания и закрывания: сумма и число долей.
#[derive(Clone, Copy, Debug)]
struct PeriodSums([[(f32, u32); COGGING_POINTS]; 2]);

impl PeriodSums {
    const EMPTY: Self = Self([[(0.0, 0); COGGING_POINTS]; 2]);

    /// `share`: какая доля периода пройдена, от 0 до 1.
    fn add(&mut self, side: usize, share: f32, residual_v: f32) {
        let part = (share * COGGING_POINTS as f32) as usize;
        if let Some((sum, count)) = self.0.get_mut(side).and_then(|side| side.get_mut(part)) {
            *sum += residual_v;
            *count = count.saturating_add(1);
        }
    }

    fn joined(&self, other: &Self) -> Self {
        let mut both = *self;
        for ((sum, count), (other_sum, other_count)) in both.0.iter_mut().flatten().zip(other.0.iter().flatten()) {
            *sum += other_sum;
            *count = count.saturating_add(*other_count);
        }
        both
    }

    /// C: полусумма средних двух сторон без среднего по периоду.
    fn table(&self) -> [f32; COGGING_POINTS] {
        let [opening, closing] = self.0.map(|side| fill_ring(side.map(|(sum, count)| (count > 0).then(|| sum / count as f32))));
        let mut table = opening;
        table.iter_mut().zip(closing).for_each(|(value, closing)| *value = (*value + closing) / 2.0);
        let mean = table.iter().sum::<f32>() / COGGING_POINTS as f32;
        table.map(|value| value - mean)
    }
}

/// В часть периода не попала ни одна доля хода: по прямой между соседними по кругу.
fn fill_ring(parts: [Option<f32>; COGGING_POINTS]) -> [f32; COGGING_POINTS] {
    let at = |part: usize| parts.get(part % COGGING_POINTS).copied().flatten();
    core::array::from_fn(|part| {
        let nearest = |step: usize| {
            let mut places = (0..COGGING_POINTS).map(|steps| (steps, at(part.saturating_add(steps.saturating_mul(step)))));
            places.find_map(|(steps, value)| value.map(|value| (steps as f32, value)))
        };
        match (nearest(COGGING_POINTS - 1), nearest(1)) {
            (Some((before, low)), Some((after, high))) if before > 0.0 => low + (high - low) * before / (before + after),
            (Some((_, value)), _) => value,
            (None, _) => 0.0,
        }
    })
}

/// Насколько похожи две таблицы. Среднее каждой равно нулю. Нечего сравнивать: не похожи.
fn correlation(first: &[f32; COGGING_POINTS], second: &[f32; COGGING_POINTS]) -> f32 {
    let product = |a: &[f32; COGGING_POINTS], b: &[f32; COGGING_POINTS]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f32>();
    let size = sqrt(product(first, first) * product(second, second));
    if size > 0.0 { product(first, second) / size } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f32::consts::TAU;

    /// Настоящий период магнитов в этих проверках, % хода.
    const TRUE_PERIOD_PCT: f32 = 3.47;
    const J: f32 = 6e-5;
    const SPEED_COEF: f32 = 4.8e-3;

    /// Магниты в точке хода, В.
    fn magnets_v(position_pct: f32) -> f32 {
        let turn = TAU * position_pct / TRUE_PERIOD_PCT;
        0.12 * turn.sin() + 0.04 * (2.0 * turn + 1.0).sin()
    }

    /// Проход туда и обратно, 0,01 % за цикл. Пружина 1,2…2,8 В, трение 0,8 В, `extra_v` добавляют к напряжению.
    fn passed(extra_v: impl Fn(f32) -> f32, motion: impl Fn(f32) -> (f32, f32)) -> Box<Cogging> {
        let mut cogging = Box::new(Cogging::empty());
        for opens in [true, false] {
            for cycle in 0..10_000 {
                let position_pct = 0.01 * cycle as f32;
                let (velocity_pct_s, acceleration_pct_s2) = motion(position_pct);
                let spring_v = 1.2 + 0.02 * position_pct - 0.000_04 * position_pct * position_pct;
                let friction_v = if opens { 0.8 } else { -0.8 };
                let motion_v = SPEED_COEF * velocity_pct_s + J * acceleration_pct_s2;
                let motor_voltage_v = spring_v + friction_v + motion_v + extra_v(position_pct);
                cogging.add(&MovingCycle { opens, position_pct, velocity_pct_s, acceleration_pct_s2, motor_voltage_v });
            }
        }
        cogging
    }

    /// Поиск до конца. Он занимает меньше трёх секунд.
    fn found(mut cogging: Box<Cogging>) -> CoggingFound {
        cogging.start_search(J, SPEED_COEF);
        (0..3000).find_map(|_| cogging.search()).unwrap()
    }

    const NOT_SEEN: CoggingFound = CoggingFound { period_pct: 0.0, cogging_v: [0.0; COGGING_POINTS] };

    /// Среднее `magnets_v` по каждой из 16 частей периода, посчитано отдельно.
    const TRUE_COGGING_V: [f32; COGGING_POINTS] = [
        0.0616, 0.0983, 0.1060, 0.0947, 0.0786, 0.0671, 0.0593, 0.0455, 0.0151, -0.0342, -0.0922, -0.1392, -0.1553, -0.1311,
        -0.0731, -0.0010,
    ];

    /// CAL-03. Период находится с точностью 0,2 %, таблица до 0,005 В.
    #[test]
    fn known_magnets_are_found() {
        let result = found(passed(magnets_v, |_| (10.0, 0.0)));
        assert!((result.period_pct / TRUE_PERIOD_PCT - 1.0).abs() < 0.002, "{result:?}");
        for (value, expected) in result.cogging_v.into_iter().zip(TRUE_COGGING_V) {
            assert!((value - expected).abs() < 0.005, "{result:?}");
        }
        assert!(result.cogging_v.iter().sum::<f32>().abs() < 1e-5);
    }

    /// Поиск начинают заново: прежний проход и прежний ответ ему не мешают.
    #[test]
    fn second_search_gives_the_same() {
        let first = found(passed(magnets_v, |_| (10.0, 0.0)));
        let mut used = passed(|position_pct| 0.3 * (TAU * position_pct / 5.0).sin(), |_| (10.0, 0.0));
        used.start_search(J, SPEED_COEF);
        (0..3000).find_map(|_| used.search()).unwrap();
        used.clear();
        let fresh = passed(magnets_v, |_| (10.0, 0.0));
        (used.opening, used.closing) = (fresh.opening, fresh.closing);
        assert_eq!(found(used), first);
    }

    /// Магнитов нет, видны они только на нижней половине хода, или у половин они разные: это не отказ, λ = 0.
    #[test]
    fn different_halves_mean_no_magnets() {
        assert_eq!(found(passed(|_| 0.0, |_| (10.0, 0.0))), NOT_SEEN);
        let lower_only = |position_pct: f32| if position_pct < 50.0 { magnets_v(position_pct) } else { 0.0 };
        assert_eq!(found(passed(lower_only, |_| (10.0, 0.0))), NOT_SEEN);
        let turned = |position_pct: f32| magnets_v(position_pct + if position_pct < 50.0 { 0.0 } else { TRUE_PERIOD_PCT / 2.0 });
        assert_eq!(found(passed(turned, |_| (10.0, 0.0))), NOT_SEEN);
    }

    /// Заслонка двигалась неровно, с повторением через 5 и через 6 % хода. Это движение вычитают, иначе оно сошло бы за магниты.
    #[test]
    fn motion_is_not_magnets() {
        let uneven =
            |position_pct: f32| (10.0 + 6.0 * (TAU * position_pct / 5.0).sin(), 2000.0 * (TAU * position_pct / 6.0).sin());
        assert_eq!(found(passed(|_| 0.0, uneven)).period_pct, 0.0);
        let without_motion = |position_pct: f32| {
            let (velocity_pct_s, acceleration_pct_s2) = uneven(position_pct);
            SPEED_COEF * (velocity_pct_s - 10.0) + J * acceleration_pct_s2
        };
        assert!(found(passed(without_motion, |_| (10.0, 0.0))).period_pct > 0.0);
    }

    /// Доли хода от 8 до 92 %. Доля, в которую попало меньше трёх циклов, не участвует.
    #[test]
    fn unmeasured_bins_are_skipped() {
        let mut cogging = passed(magnets_v, |_| (10.0, 0.0));
        let cycles: u32 = cogging.opening.iter().chain(&cogging.closing).map(|bin| bin.cycles).sum();
        assert!(cycles.abs_diff(2 * 8400) <= 4, "{cycles}");
        for bin in &mut cogging.opening[100..110] {
            *bin = Bin { voltage_sum: 50.0, cycles: 2, ..Bin::EMPTY };
        }
        let result = found(cogging);
        assert!((result.period_pct / TRUE_PERIOD_PCT - 1.0).abs() < 0.002, "{result:?}");
        for (value, expected) in result.cogging_v.into_iter().zip(TRUE_COGGING_V) {
            assert!((value - expected).abs() < 0.005, "{result:?}");
        }
    }

    /// P каждой стороны делят на число её долей. При открывании измерен весь ход, 336 долей, волна 0,04 В с периодом 5 %. При
    /// закрывании только 84 доли, такая же волна 0,1 В с периодом 3 %. P относятся как 336 · 0,04² и 84 · 0,1², вторая больше. Без
    /// деления победила бы первая.
    #[test]
    fn every_side_counts_by_its_length() {
        let mut cogging = Box::new(Cogging::empty());
        let wave = |turn: f32| turn.sin() + 0.5 * (2.0 * turn + 1.0).sin();
        for cycle in 0..10_000 {
            let position_pct = 0.01 * cycle as f32;
            let mut add = |opens, motor_voltage_v| {
                let (velocity_pct_s, acceleration_pct_s2) = (0.0, 0.0);
                cogging.add(&MovingCycle { opens, position_pct, velocity_pct_s, acceleration_pct_s2, motor_voltage_v });
            };
            add(true, 0.04 * wave(TAU * position_pct / 5.0));
            if (40.0..61.0).contains(&position_pct) {
                add(false, 0.1 * wave(TAU * position_pct / 3.0));
            }
        }
        cogging.start_search(0.0, 0.0);
        while cogging.stage != Stage::SmoothAgain {
            assert_eq!(cogging.search(), None);
        }
        assert_eq!(cogging.measured_bins, [336.0, 84.0]);
        assert!((cogging.period_pct() - 3.0).abs() < 0.02, "{}", cogging.period_pct());
    }

    /// Способ Гёрцеля даёт ту же сумму, что и формула главы.
    #[test]
    fn wave_power_equals_the_formula() {
        let mut bins = [Bin::EMPTY; BINS];
        for (index, bin) in bins.iter_mut().enumerate() {
            bin.residual_v = ((index * index * 7 + index * 3) % 101) as f32 / 1000.0 - 0.05;
        }
        for turns_per_bin in [0.031_25_f64, 0.072, 0.249, 0.75] {
            let (mut real, mut imaginary) = (0.0, 0.0);
            for (index, bin) in bins.iter().enumerate() {
                let (sin, cos) = (core::f64::consts::TAU * turns_per_bin * index as f64).sin_cos();
                (real, imaginary) = (real + f64::from(bin.residual_v) * cos, imaginary - f64::from(bin.residual_v) * sin);
            }
            let (expected, power) = (real * real + imaginary * imaginary, f64::from(wave_power(&bins, turns_per_bin as f32)));
            assert!((power - expected).abs() < 1e-3 * expected.max(0.01), "{turns_per_bin}: {power}, надо {expected}");
        }
    }

    /// Часть без данных берут по прямой между соседними по кругу.
    #[test]
    fn empty_parts_are_filled() {
        let mut parts: [Option<f32>; COGGING_POINTS] = core::array::from_fn(|part| Some(part as f32));
        (parts[4], parts[5], parts[15], parts[0]) = (None, None, None, None);
        let filled = fill_ring(parts);
        for (part, expected) in
            [(3, 3.0), (4, 4.0), (5, 5.0), (6, 6.0), (15, 14.0 - 13.0 / 3.0), (0, 14.0 - 26.0 / 3.0), (1, 1.0)]
        {
            assert!((filled[part] - expected).abs() < 1e-5, "часть {part}: {}, надо {expected}", filled[part]);
        }
        let mut alone = [None; COGGING_POINTS];
        alone[7] = Some(0.5);
        assert_eq!(fill_ring(alone), [0.5; COGGING_POINTS]);
        assert_eq!(fill_ring([None; COGGING_POINTS]), [0.0; COGGING_POINTS]);
    }

    #[test]
    fn correlation_of_known_tables() {
        let wave = |shift: f32| core::array::from_fn(|part| (TAU * (part as f32 / 16.0 + shift)).sin());
        for (shift, expected) in [(0.0, 1.0), (0.25, 0.0), (0.5, -1.0), (1.0 / 6.0, 0.5)] {
            assert!((correlation(&wave(0.0), &wave(shift)) - expected).abs() < 1e-4, "{shift}");
        }
        assert_eq!(correlation(&wave(0.0), &[0.0; COGGING_POINTS]), 0.0);
    }
}
