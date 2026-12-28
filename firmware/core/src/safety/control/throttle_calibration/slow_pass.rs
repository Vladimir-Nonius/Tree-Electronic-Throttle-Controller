//! Шаг 2 калибровки заслонки: медленный проход, весь ход туда и обратно (`docs/calibration.ru.md`, «Шаг 2. Медленный проход»).
//!
//! При открывании мотор преодолевает пружину и трение, при закрывании трение ему помогает. Поэтому два напряжения в одной точке
//! хода дают и пружину, и трение. Движение и расчёт разделены: [`SlowPassSums`] видит только положение и напряжение.
use super::Progress;
use super::cogging::Cogging;
use super::temporary_controller::TemporaryController;
use crate::safety::control::History;
use crate::safety::control::calibration_checks::{at_least, at_most};
use crate::safety::limits::*;
use crate::safety::{CalibrationReason, Rejection, TRAVEL_POINTS};

/// Куда ведут заслонку, а в конце прохода что считают. Весь расчёт в один цикл не помещается, мост на это время отключают.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Leg {
    Opening,
    /// Наверху ждут, пока заслонка успокоится.
    Waiting,
    Closing,
    /// Посчитать трение.
    Friction,
    /// Посчитать пружину. Здесь лежит F.
    Spring(f32),
}

/// Движение шага 2.
#[derive(Clone, Copy, Debug)]
pub struct SlowPass {
    leg: Leg,
    waited_ms: u32,
    controller: TemporaryController,
    sums: SlowPassSums,
}

impl SlowPass {
    /// Начать из покоя. `breakaway_voltage_v`: U_0.
    pub const fn new(breakaway_voltage_v: f32, position_pct: f32) -> Self {
        Self {
            leg: Leg::Opening,
            waited_ms: 0,
            controller: TemporaryController::new(breakaway_voltage_v, 0.0, position_pct),
            sums: SlowPassSums::empty(),
        }
    }

    /// Один цикл. Суммы для магнитов копятся в `cogging`: они понадобятся в шаге 4.
    pub fn step(&mut self, position_pct: f32, cogging: &mut Cogging) -> Result<Progress<SpringAndFriction>, Rejection> {
        let end_pct = match self.leg {
            Leg::Opening | Leg::Waiting => SLOW_PASS_HIGH_PCT,
            Leg::Closing => SLOW_PASS_LOW_PCT,
            Leg::Friction => {
                self.leg = Leg::Spring(self.sums.friction_avg_v()?);
                return Ok(Progress::Running(None));
            }
            Leg::Spring(friction_avg_v) => {
                return Ok(Progress::Done(SpringAndFriction { spring_v: self.sums.spring_v(), friction_avg_v }));
            }
        };
        let motor_voltage_v = self.controller.step(end_pct, SLOW_PASS_SPEED_PCT_S, true, position_pct)?;
        if let Some(moving) = self.sums.add(position_pct, motor_voltage_v, self.leg != Leg::Closing) {
            cogging.add(&moving);
        }
        self.leg = self.next_leg(end_pct);
        Ok(Progress::Running(Some(motor_voltage_v)))
    }

    fn next_leg(&mut self, end_pct: f32) -> Leg {
        match self.leg {
            Leg::Opening if self.controller.reached(end_pct) => Leg::Waiting,
            Leg::Waiting => {
                self.waited_ms = self.waited_ms.saturating_add(1);
                if self.waited_ms < CALIBRATION_SETTLE_MS { Leg::Waiting } else { Leg::Closing }
            }
            Leg::Closing if self.controller.reached(end_pct) => Leg::Friction,
            leg => leg,
        }
    }
}

/// Что измерил шаг 2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringAndFriction {
    /// H.
    pub spring_v: [f32; TRAVEL_POINTS],
    /// F.
    pub friction_avg_v: f32,
}

/// Цикл прохода, в котором заслонка движется в нужную сторону: x̄, v̄, ā и U главы.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MovingCycle {
    pub opens: bool,
    pub position_pct: f32,
    pub velocity_pct_s: f32,
    pub acceleration_pct_s2: f32,
    pub motor_voltage_v: f32,
}

/// Числа главы: x̄ это среднее семи положений, а разности берут через 5 и 10 циклов, 0,005 и 0,010 с.
const SMOOTH: usize = 7;
const VELOCITY_SPAN_S: f32 = 0.010;
const ACCELERATION_SPAN_S: f32 = 0.010;
/// Чтобы посчитать цикл k, нужны положения от k − 9 до k + 17: столько циклов ждут первого ответа.
const CYCLES_AHEAD: usize = 17;
const CYCLES_NEEDED: u32 = 27;
/// Столько соседних точек хода вместе сравнивают с F.
const NEIGHBOURS: usize = 3;

/// Расчёт шага 2: копит напряжения по точкам хода, сырых записей не хранит.
#[derive(Clone, Copy, Debug)]
pub struct SlowPassSums {
    cycles: u32,
    positions: History<SMOOTH>,
    /// x̄ последних циклов. Новое из них это x̄(k + 14).
    averages: History<21>,
    voltages: History<{ CYCLES_AHEAD + 1 }>,
    opening: [PointSum; TRAVEL_POINTS],
    closing: [PointSum; TRAVEL_POINTS],
}

impl SlowPassSums {
    pub const fn empty() -> Self {
        Self {
            cycles: 0,
            positions: History::filled(0.0),
            averages: History::filled(0.0),
            voltages: History::filled(0.0),
            opening: [PointSum::EMPTY; TRAVEL_POINTS],
            closing: [PointSum::EMPTY; TRAVEL_POINTS],
        }
    }

    /// Один цикл: положение и напряжение, которое в нём подали. Ответ относится к циклу k, 17 циклов назад: скорость и
    /// ускорение берут на 4 мс позже напряжения, примерно столько запаздывает мотор.
    pub fn add(&mut self, position_pct: f32, motor_voltage_v: f32, opens: bool) -> Option<MovingCycle> {
        self.positions.push(position_pct);
        self.averages.push(self.positions.mean());
        self.voltages.push(motor_voltage_v);
        self.cycles = self.cycles.saturating_add(1);
        if self.cycles < CYCLES_NEEDED {
            return None;
        }
        let average = |after_k: i32| self.averages.ago(14_i32.saturating_sub(after_k) as usize);
        let moving = MovingCycle {
            opens,
            position_pct: average(0),
            velocity_pct_s: (average(9) - average(-1)) / VELOCITY_SPAN_S,
            acceleration_pct_s2: (average(14) - 2.0 * average(4) + average(-6)) / (ACCELERATION_SPAN_S * ACCELERATION_SPAN_S),
            motor_voltage_v: self.voltages.ago(CYCLES_AHEAD),
        };
        let speed_along = if opens { moving.velocity_pct_s } else { -moving.velocity_pct_s };
        if speed_along <= SLOW_PASS_SPEED_MIN_PCT_S {
            return None;
        }
        let side = if opens { &mut self.opening } else { &mut self.closing };
        if let Some(point) = side.get_mut(nearest_point(moving.position_pct)) {
            point.add(moving.motor_voltage_v);
        }
        Some(moving)
    }

    /// F: медиана полуразностей двух сторон (CAL-03). Точек хода мало: заслонка двигалась рывками. Полуразности где-то далеки от
    /// F: заслонки кто-то касался, тогда неверна и пружина.
    pub fn friction_avg_v(&self) -> Result<f32, Rejection> {
        let mut friction_v = [f32::INFINITY; TRAVEL_POINTS];
        let mut measured = 0_u32;
        for ((opening_v, closing_v), friction) in self.points().flatten().zip(&mut friction_v) {
            *friction = (opening_v - closing_v) / 2.0;
            measured = measured.saturating_add(1);
        }
        at_least(measured as f32, SLOW_PASS_POINTS_MIN as f32, CalibrationReason::NotEnoughData)?;
        let friction_avg_v = median(friction_v, measured);
        let unevenness_v = unevenness_v(&friction_v, measured, friction_avg_v);
        at_most(unevenness_v, CALIBRATION_ERROR_MAX_V, CalibrationReason::VoltageErrorLarge)?;
        Ok(friction_avg_v)
    }

    /// H: полусумма двух сторон в каждой точке хода (CAL-03).
    pub fn spring_v(&self) -> [f32; TRAVEL_POINTS] {
        let mut measured = [None; TRAVEL_POINTS];
        for (spring_v, point) in measured.iter_mut().zip(self.points()) {
            *spring_v = point.map(|(opening_v, closing_v)| (opening_v + closing_v) / 2.0);
        }
        fill_gaps(&measured)
    }

    /// U_open и U_close по точкам хода. `None`: точка не измерена.
    fn points(&self) -> impl Iterator<Item = Option<(f32, f32)>> {
        let sides = self.opening.iter().zip(&self.closing).enumerate();
        sides.map(|(point, (opening, closing))| opening.average().zip(closing.average()).filter(|_| passed_whole(point)))
    }
}

/// Ближайшая из 41 точки хода.
fn nearest_point(position_pct: f32) -> usize {
    let last_point = TRAVEL_POINTS.saturating_sub(1);
    (position_pct / 100.0 * last_point as f32 + 0.5).max(0.0) as usize
}

/// Лежит ли весь участок точки между концами прохода. У концов заслонка разворачивается, и трение там ещё не полное: по краю
/// участка пружина и трение получились бы неверными.
fn passed_whole(point: usize) -> bool {
    let last_point = TRAVEL_POINTS.saturating_sub(1) as f32;
    let place_pct = |points: f32| points / last_point * 100.0;
    place_pct(point as f32 - 0.5) >= SLOW_PASS_LOW_PCT && place_pct(point as f32 + 0.5) <= SLOW_PASS_HIGH_PCT
}

/// Напряжения в одной точке хода и в одну сторону.
#[derive(Clone, Copy, Debug)]
struct PointSum {
    voltage_sum: f32,
    cycles: u32,
}

impl PointSum {
    const EMPTY: Self = Self { voltage_sum: 0.0, cycles: 0 };

    fn add(&mut self, motor_voltage_v: f32) {
        self.voltage_sum += motor_voltage_v;
        self.cycles = self.cycles.saturating_add(1);
    }

    /// Среднее. `None`: циклов мало, точка не измерена.
    fn average(&self) -> Option<f32> {
        (self.cycles >= SLOW_PASS_CYCLES_MIN).then(|| self.voltage_sum / self.cycles as f32)
    }
}

/// Неизмеренные точки: по прямой между соседними измеренными, за крайними крайнее значение.
fn fill_gaps(measured: &[Option<f32>; TRAVEL_POINTS]) -> [f32; TRAVEL_POINTS] {
    let mut filled = [0.0; TRAVEL_POINTS];
    let mut last: Option<(usize, f32)> = None;
    for (point, value) in measured.iter().enumerate().filter_map(|(point, value)| value.map(|value| (point, value))) {
        let (from, low) = last.unwrap_or((0, value));
        let points_apart = point.saturating_sub(from);
        let per_point = (value - low) / points_apart.max(1) as f32;
        for (step, cell) in filled.iter_mut().skip(from).take(points_apart).enumerate() {
            *cell = low + per_point * step as f32;
        }
        last = Some((point, value));
    }
    if let Some((from, value)) = last {
        filled.iter_mut().skip(from).for_each(|cell| *cell = value);
    }
    filled
}

/// Насколько трение неровное: наибольшее среднее отличие трёх соседних измеренных точек от F, В. Берут по три: одна точка это
/// четверть секунды прохода. На живой записи она отличается до 0,15 В, а среднее трёх до 0,07 В. `count`: сколько точек
/// измерено, они стоят первыми.
fn unevenness_v(friction_v: &[f32; TRAVEL_POINTS], count: u32, friction_avg_v: f32) -> f32 {
    let difference_v = |point_v: &f32| (point_v - friction_avg_v).abs();
    let neighbours = friction_v.windows(NEIGHBOURS).take((count as usize).saturating_sub(NEIGHBOURS - 1));
    neighbours.map(|points| points.iter().map(difference_v).sum::<f32>() / NEIGHBOURS as f32).fold(0.0, f32::max)
}

/// Медиана первых `count` значений по возрастанию. Их чётное число: среднее двух средних.
fn median(mut values: [f32; TRAVEL_POINTS], count: u32) -> f32 {
    values.sort_unstable_by(f32::total_cmp);
    let at = |place: u32| values.get(place as usize).copied().unwrap_or(f32::NAN);
    (at(count.saturating_sub(1) / 2) + at(count / 2)) / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Пружина для проверок: чуть изогнута, чтобы прямая между точками от неё отличалась.
    fn spring_v(position_pct: f32) -> f32 {
        1.5 + 0.000_2 * position_pct * position_pct
    }

    /// Проход с `from` до `to`, остановка и обратно, 10 % в секунду. Трение 0,8 В. Место `skipped` заслонка проскакивает рывком.
    /// Напряжение опережает движение: перед закрыванием оно уже уменьшилось.
    fn passed(from: f32, to: f32, skipped: core::ops::Range<f32>) -> SlowPassSums {
        let mut sums = SlowPassSums::empty();
        let cycles = ((to - from) * 100.0).round() as i32;
        for cycle in 0..=cycles {
            let position_pct = from + 0.01 * cycle as f32;
            if !skipped.contains(&position_pct) {
                sums.add(position_pct, spring_v(position_pct) + 0.8, true);
            }
        }
        for _ in 0..50 {
            sums.add(to, spring_v(to) - 0.8, true);
        }
        for cycle in 0..=cycles {
            let position_pct = to - 0.01 * cycle as f32;
            sums.add(position_pct, spring_v(position_pct) - 0.8, false);
        }
        sums
    }

    /// CAL-03. H это полусумма, F полуразность. Рывок с 41,25 до 46,25 % оставил без данных точки 42,5 и 45: там прямая между
    /// 40 и 47,5 %. Проход от 1 до 97 % закрыл целиком точки от 2,5 до 95 %, ближе к упорам берут их числа.
    #[test]
    fn spring_and_friction() {
        let sums = passed(1.0, 97.0, 41.25..46.25);
        let (friction_avg_v, found) = (sums.friction_avg_v().unwrap(), sums.spring_v());
        assert!((friction_avg_v - 0.8).abs() < 1e-4, "{friction_avg_v}");
        let chord = |place: f32| spring_v(40.0) + (spring_v(47.5) - spring_v(40.0)) * place;
        for (point, expected) in [
            (0, spring_v(2.5)),
            (1, spring_v(2.5)),
            (16, spring_v(40.0)),
            (17, chord(1.0 / 3.0)),
            (18, chord(2.0 / 3.0)),
            (19, spring_v(47.5)),
            (38, spring_v(95.0)),
            (39, spring_v(95.0)),
            (40, spring_v(95.0)),
        ] {
            let value = found[point];
            assert!((value - expected).abs() < 5e-4, "точка {point}: {value}, надо {expected}");
        }
    }

    /// Глава, пункт 3. Точки 0, 97,5 и 100 % проход видит только с краю. Напряжения там другие, и в H и F они не попадают, сколько
    /// бы циклов ни набралось.
    #[test]
    fn partly_passed_points_are_not_measured() {
        let mut sums = SlowPassSums::empty();
        for point in 0..41 {
            let (spring_v, friction_v) = if [0, 39, 40].contains(&point) { (1.0, 0.3) } else { (2.0, 0.8) };
            for _ in 0..1000 {
                sums.opening[point].add(spring_v + friction_v);
                sums.closing[point].add(spring_v - friction_v);
            }
        }
        let measured: Vec<usize> = sums.points().enumerate().filter_map(|(point, voltages)| voltages.map(|_| point)).collect();
        assert_eq!(measured, (1..=38).collect::<Vec<_>>());
        assert!((sums.friction_avg_v().unwrap() - 0.8).abs() < 1e-4);
        assert!(sums.spring_v().iter().all(|spring_v| (spring_v - 2.0).abs() < 1e-4), "{:?}", sums.spring_v());
    }

    /// Измерены точки 1–38, трение 0,8 В. В точках `pushed` полуразность отличается на `difference_v`.
    fn uneven(pushed: &[(usize, f32)]) -> Result<f32, Rejection> {
        let mut sums = SlowPassSums::empty();
        for point in 1..39 {
            let difference_v = pushed.iter().find(|(pushed, _)| *pushed == point).map_or(0.0, |(_, difference_v)| *difference_v);
            for _ in 0..20 {
                sums.opening[point].add(2.0 + 0.8 + 2.0 * difference_v);
                sums.closing[point].add(2.0 - 0.8);
            }
        }
        sums.friction_avg_v()
    }

    /// Глава, «Не коснулся ли кто-нибудь заслонки»: среднее отличие от F по трём соседним точкам, предел 0,3 В. Одной точке
    /// прощают и 0,75 В, у двух соседних в среднем уже 0,5 В. Отличия берут по модулю: рывки в разные стороны не гасят друг друга.
    #[test]
    fn uneven_friction_is_refused() {
        for (pushed, expected) in [
            (&[][..], None),
            (&[(20, -0.75)], None),
            (&[(38, -0.75)], None),
            (&[(20, 0.75), (23, 0.75)], None),
            (&[(20, -0.75), (21, -0.75)], Some(0.5)),
            (&[(20, 0.75), (22, 0.75)], Some(0.5)),
            (&[(1, 0.75), (2, 0.75), (3, 0.75)], Some(0.75)),
            (&[(36, -0.31), (37, 0.31), (38, -0.31)], Some(0.31)),
            (&[(20, 0.29), (21, 0.29), (22, 0.29), (23, 0.29)], None),
        ] {
            match (uneven(pushed), expected) {
                (Ok(friction_avg_v), None) => assert!((friction_avg_v - 0.8).abs() < 1e-5, "{pushed:?}: {friction_avg_v}"),
                (Err(found), Some(unevenness_v)) => {
                    assert_eq!((found.reason, found.limit), (CalibrationReason::VoltageErrorLarge, 0.3));
                    assert!((found.measured - unevenness_v).abs() < 1e-5, "{pushed:?}: {found:?}");
                }
                (found, _) => panic!("{pushed:?}: {found:?}"),
            }
        }
    }

    /// Точку 21 заслонка проскочила. Соседними считают измеренные точки: 20 и 22 стоят рядом.
    #[test]
    fn unmeasured_point_does_not_separate_neighbours() {
        let mut sums = SlowPassSums::empty();
        for point in (1..39).filter(|point| *point != 21) {
            let pushed_v = if [20, 22].contains(&point) { 1.5 } else { 0.0 };
            for _ in 0..20 {
                sums.opening[point].add(2.8 + pushed_v);
                sums.closing[point].add(1.2);
            }
        }
        assert!((sums.friction_avg_v().unwrap_err().measured - 0.5).abs() < 1e-5);
    }

    /// Прошли только с 10 до 60 %: измерена 21 точка, нужно 30.
    #[test]
    fn too_few_points() {
        let found = passed(10.0, 60.0, 0.0..0.0).friction_avg_v();
        let (reason, measured, limit) = (CalibrationReason::NotEnoughData, 21.0, 30.0);
        assert_eq!(found, Err(Rejection { reason, measured, limit }));
    }

    /// Положение 20 + 5 t + 20 t², %. Цикл k отвечает через 17 циклов: положение и напряжение его собственные, скорость взята
    /// на 4 мс позже, ускорение 40 %/с².
    #[test]
    fn motion_of_one_cycle() {
        let mut sums = SlowPassSums::empty();
        let place = |time_s: f32| 20.0 + 5.0 * time_s + 20.0 * time_s * time_s;
        let answers: Vec<_> = (0..600).map(|cycle| sums.add(place(cycle as f32 / 1000.0), cycle as f32, true)).collect();
        assert_eq!(answers.iter().position(Option::is_some), Some(26));
        let moving = answers[517].unwrap();
        assert_eq!((moving.opens, moving.motor_voltage_v), (true, 500.0));
        assert!((moving.position_pct - place(0.5)).abs() < 1e-3, "{moving:?}");
        assert!((moving.velocity_pct_s - (5.0 + 40.0 * 0.504)).abs() < 0.01, "{moving:?}");
        assert!((moving.acceleration_pct_s2 - 40.0).abs() < 1.0, "{moving:?}");
    }

    /// Берут циклы, в которых заслонка движется в нужную сторону быстрее 3 %/с.
    #[test]
    fn only_moving_cycles_count() {
        for (speed_pct_s, opens, counts) in [
            (3.1, true, true),
            (2.9, true, false),
            (-3.1, false, true),
            (-2.9, false, false),
            (10.0, false, false),
            (-10.0, true, false),
        ] {
            let mut sums = SlowPassSums::empty();
            let last = (0..100).map(|cycle| sums.add(50.0 + speed_pct_s * cycle as f32 / 1000.0, 2.0, opens)).last();
            assert_eq!(last.unwrap().is_some(), counts, "{speed_pct_s} %/с, открывает: {opens}");
        }
    }

    /// Точка хода измерена, если в каждую сторону набралось 20 циклов. Ближайшая точка к 1,2 % это 0, к 1,3 % уже 2,5 %.
    #[test]
    fn a_point_needs_twenty_cycles() {
        let mut point = PointSum::EMPTY;
        (0..19).for_each(|_| point.add(2.0));
        assert_eq!(point.average(), None);
        point.add(4.0);
        assert_eq!(point.average(), Some(2.1));
        assert_eq!([-1.0, 1.2, 1.3, 98.7, 98.8].map(nearest_point), [0, 0, 1, 39, 40]);
    }

    #[test]
    fn median_of_known_values() {
        let first = |known: &[f32]| core::array::from_fn(|index| known.get(index).copied().unwrap_or(f32::INFINITY));
        assert_eq!(median(first(&[3.0, 1.0, 2.0]), 3), 2.0);
        assert_eq!(median(first(&[4.0, 1.0, 3.0, 2.0]), 4), 2.5);
    }

    /// Заслонка точно повторяет задание. 97 % за 9,7 с, ожидание 0,3 с и 96 % обратно за 9,6 с. Мост отключают только на расчёт.
    #[test]
    fn the_whole_pass() {
        let (mut pass, mut cogging) = (SlowPass::new(2.4, 0.0), Box::new(Cogging::empty()));
        let (mut position_pct, mut highest, mut cycles) = (0.0, 0.0_f32, 0);
        while let Progress::Running(motor_voltage_v) = pass.step(position_pct, &mut cogging).unwrap() {
            assert_eq!(motor_voltage_v.is_none(), matches!(pass.leg, Leg::Spring(_)));
            position_pct = pass.controller.setpoint_pct();
            (highest, cycles) = (highest.max(position_pct), cycles + 1);
        }
        assert_eq!((highest, position_pct), (97.0, 1.0));
        assert!((19_598..=19_604).contains(&cycles), "{cycles}");
    }
}
