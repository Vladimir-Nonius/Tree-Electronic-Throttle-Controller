//! Регулятор новой программы против прежнего, отлаженного на стенде (CTRL-19), и за медленным заданием (CTRL-23).
//!
//! В сравнении оба регулятора каждый цикл получают одно и то же положение и задание. Прежний здесь эталон чисел.
mod grusha;
mod live_profile;
mod sudya;

use grusha::Grusha;
use live_profile::LIVE_PROFILE;
use std::path::PathBuf;
use sudya::Vhody;
use tetc_core::Drive;
use tetc_core::nazhim::{NCfg, Nazhim};
use tetc_core::pasport::Passport;
use tetc_core::safety::control::position_controller::{PositionController, PositionControllerInputs};
use tetc_core::safety::limits::{COAST_MS, CURRENT_LIMIT_A, VELOCITY_WINDOW_MS};
use tetc_core::safety::{SensorEnds, ThrottleProfile};
use tetc_core::zapis::ev;

/// Прежнему регулятору тот же паспорт, что и новому: трение одно на весь ход, время выбега одно на все заслонки.
fn with_single_friction(old: Passport) -> Passport {
    Passport { fric_open: [-1.0; _], coast_ms: COAST_MS, ..old }
}

/// Паспорт прежней программы под именами реестра. За сколько заслонку закрывает пружина, он не хранил: измерено тогда же.
fn throttle_profile(old: &Passport) -> ThrottleProfile {
    let ends = |closed: f32, open: f32| SensorEnds { closed_raw: closed.round() as u16, open_raw: open.round() as u16 };
    ThrottleProfile {
        sensor_1: ends(old.map.r1_closed, old.map.r1_open),
        sensor_2: ends(old.map.r2_closed, old.map.r2_open),
        main_sensor: 1,
        rest_pct: old.map.lh,
        spring_closing_time_ms: 110.0,
        spring_v: old.map.hold_open,
        friction_avg_v: old.map.fric,
        inertia: old.dynm.j,
        back_emf: old.dynm.d,
        viscosity: old.dynm.dm,
        motor_delay_ms: old.dynm.dead_ms,
        cogging_period_pct: if old.cog_ok() { old.cog_per } else { 0.0 },
        cogging_v: old.cog_c,
        motor_resistance_ohm: old.r_nom,
    }
}

/// Новый регулятор и то, что ему даёт управление: скорость заслонки и границы напряжения.
struct Control {
    profile: ThrottleProfile,
    controller: PositionController,
    /// Последние положения, новое первым. До первого цикла прошлых нет.
    positions: Option<[f32; VELOCITY_WINDOW_MS as usize + 1]>,
    supply_v: f32,
    current_limit_a: f32,
    /// Уточнять ли силу мотора. Регулятор уточняет её, только если напряжение внутри границ.
    adapts: bool,
}

impl Control {
    fn new(profile: ThrottleProfile, supply_v: f32, current_limit_a: f32, adapts: bool) -> Self {
        Self { controller: PositionController::new(&profile), profile, positions: None, supply_v, current_limit_a, adapts }
    }

    /// Напряжение, которое получит мост.
    fn step(&mut self, setpoint_pct: f32, position_pct: f32) -> f32 {
        let first_cycle = self.positions.is_none();
        let positions = self.positions.get_or_insert([position_pct; _]);
        positions.rotate_right(1);
        positions[0] = position_pct;
        let velocity_pct_s = (position_pct - positions[VELOCITY_WINDOW_MS as usize]) / (VELOCITY_WINDOW_MS as f32 * 1e-3);
        let rotation_v = self.profile.back_emf * velocity_pct_s;
        let current_v = self.current_limit_a * self.profile.motor_resistance_ohm;
        let min = (rotation_v - current_v).max(-self.supply_v).min(0.0);
        let max = (rotation_v + current_v).min(self.supply_v).max(0.0);
        let known_limits = if self.adapts { (min, max) } else { (f32::INFINITY, f32::NEG_INFINITY) };
        let inputs = PositionControllerInputs {
            setpoint_pct,
            position_pct,
            velocity_pct_s,
            spring_closing_speed_pct_s: Some(100.0 / (self.profile.spring_closing_time_ms * 1e-3)),
            supply_v: self.supply_v,
            motor_voltage_min_v: known_limits.0,
            motor_voltage_max_v: known_limits.1,
        };
        self.controller.step(&self.profile, &inputs, first_cycle).clamp(min, max)
    }
}

fn recording(name: &str) -> Vhody {
    sudya::vhody(&[env!("CARGO_MANIFEST_DIR"), "../../data/live-2026-12-24", name].iter().collect::<PathBuf>()).unwrap()
}

/// Паспорт для проверок взят из записи, а не вписан рукой.
#[test]
fn live_profile_is_the_recorded_one() {
    assert_eq!(LIVE_PROFILE, throttle_profile(&recording("8-hand.bin").pasport));
}

const RECORDINGS: [&str; 7] =
    ["2-moves.bin", "3-steps.bin", "4-steps.bin", "5-steps.bin", "6-steps.bin", "7-steps.bin", "8-hand.bin"];

/// Прежние настройки, но сила мотора закреплена.
fn without_adaptation(settings: NCfg) -> NCfg {
    NCfg { m_lo: 1.0, m_hi: 1.0, ..settings }
}

/// Сколько циклов записи изменилось больше чем на 0,01 В и какова наибольшая разница.
fn compare(name: &str, supply_share: f32, current_limit_a: f32, adapts: bool) -> (usize, f32) {
    let run = recording(name);
    let settings = if adapts { run.nastroyki } else { without_adaptation(run.nastroyki) };
    let mut old = Nazhim::new(with_single_friction(run.pasport), settings);
    let mut new = Control::new(throttle_profile(&run.pasport), supply_share * run.bort, current_limit_a, adapts);
    let (mut changed, mut largest) = (0, 0.0f32);
    for [setpoint, raw_1, raw_2] in run.takty {
        let Drive::Volts(old_v) = old.takt(setpoint, raw_1, raw_2, run.bort) else {
            panic!("{name}: прежний отключил мост")
        };
        // задания ещё нет: прежняя программа вела заслонку туда, где она стоит. Меньше нуля задания не бывает (SETP-17)
        let setpoint = if setpoint.is_finite() { setpoint } else { old.mesto() };
        let difference = (new.step(setpoint.clamp(0.0, 100.0), old.mesto()) - old_v).abs();
        changed += usize::from(difference > 0.01);
        largest = largest.max(difference);
    }
    (changed, largest)
}

/// CTRL-19: числа таблицы «Отличия от прежней программы». Сила мотора закреплена, границы прежние: отличаются только x_avg и
/// время наблюдения, а записи, которых они не касаются, совпадают целиком. Все отличия вместе: 48 228 циклов.
#[test]
fn recordings_differ_only_as_intended() {
    let same_limits = RECORDINGS.map(|name| compare(name, 0.95, 6.0, false));
    assert_eq!(same_limits.map(|(changed, _)| changed), [121, 0, 7, 0, 0, 1, 137]);
    for (name, (changed, largest)) in RECORDINGS.iter().zip(same_limits) {
        assert!(changed > 0 || largest < 0.000_01, "{name}: {largest} В");
    }
    let changed = RECORDINGS.map(|name| compare(name, 1.0, CURRENT_LIMIT_A, true).0);
    assert_eq!(changed, [3521, 115, 56, 76, 8966, 6025, 29_469]);
}

/// Простые случайные числа: одинаковые при каждом запуске.
struct Dice(u64);

impl Dice {
    fn between(&mut self, low: f32, high: f32) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        low + (high - low) * ((self.0 >> 40) as f32 / 16_777_216.0)
    }

    fn one_of(&mut self, count: u32) -> bool {
        self.between(0.0, count as f32) < 1.0
    }
}

/// Другая заслонка: иные инерция, задержка и магниты.
fn another_throttle(dice: &mut Dice) -> Passport {
    let mut passport = with_single_friction(grusha::pasport());
    passport.dynm.j *= dice.between(0.6, 1.6);
    passport.dynm.dead_ms = dice.between(1.0, 6.0);
    passport.map.lh = dice.between(-0.05, 0.05);
    passport.cog_per = if dice.one_of(3) { f32::NAN } else { dice.between(2.0, 9.0) };
    passport
}

/// CTRL-19: задание всё время движется или лежит на нуле, поэтому импульсов нет и совпасть обязан каждый цикл.
/// Два миллиона циклов, сила мотора закреплена. Разница это округление. У самого упора регуляторы отличаются намеренно,
/// решение 48: заслонка отскочила или датчик ошибся на 1 %, прежний снова подаёт напряжение, новый нет. Поэтому до 1 % задания
/// не сравниваем, а датчик ошибается, только когда заслонка дальше 5 %.
#[test]
fn moving_setpoint_gives_the_same_voltage() {
    let mut dice = Dice(20_261_227);
    let (mut setpoint, mut target, mut speed, mut hold_ms) = (20.0f32, 20.0f32, 500.0, 0);
    let (mut supply_v, mut offset, mut noise) = (13.2, 0.0, 0.025);
    let (mut cycles, mut compared, mut throttles, mut largest) = (0, 0, 0, 0.0f32);
    while cycles < 2_000_000 {
        let passport = another_throttle(&mut dice);
        let map = passport.map;
        let mut old = Nazhim::new(passport, without_adaptation(NCfg::default()));
        let mut new = Control::new(throttle_profile(&passport), 0.95 * supply_v, 6.0, false);
        let mut throttle = Grusha::new(setpoint);
        throttles += 1;
        // прежний регулятор отключает мост, когда заслонка долго не там. Тогда берём следующую заслонку
        for _ in 0..60_000 {
            if setpoint == target && hold_ms == 0 {
                target = if dice.one_of(4) { 0.0 } else { (setpoint + dice.between(5.0, 95.0)) % 100.0 };
                hold_ms = if target == 0.0 { dice.between(0.0, 400.0) } else { dice.between(0.0, 25.0) } as u32;
                speed = dice.between(4.0, 7.6).exp();
                offset = if dice.one_of(3) { dice.between(-4.0, 4.0) } else { 0.0 };
                noise = dice.between(0.0, 0.2);
                (throttle.f, throttle.fs) = (dice.between(0.5, 1.0), dice.between(1.0, 2.0));
                throttle.k = dice.between(0.6, 1.3);
            }
            let step = speed * 1e-3;
            setpoint += (target - setpoint).clamp(-step, step);
            hold_ms -= u32::from(setpoint == target && hold_ms > 0);
            if setpoint == 0.0 && throttle.x < 5.0 {
                throttle.x *= 0.8; // на упоре импульсов тоже нет, лишь бы заслонка до него дошла
            }
            let error = if target > 0.0 { offset + dice.between(-noise, noise) } else { 0.0 };
            let position = throttle.x + if throttle.x > 5.0 { error } else { 0.0 };
            let code = |closed: f32, open: f32| closed + (open - closed) * position / 100.0;
            let codes = (code(map.r1_closed, map.r1_open), code(map.r2_closed, map.r2_open));
            let Drive::Volts(old_v) = old.takt(setpoint, codes.0, codes.1, supply_v) else { break };
            assert_eq!(old.zhurnal().ev & ev::STUKNUL, 0, "импульс: здесь сравнивать нельзя");
            let difference = (new.step(setpoint, old.mesto()) - old_v).abs();
            if setpoint > 1.0 {
                largest = largest.max(difference);
                compared += 1;
            }
            throttle.takt(old_v, &passport);
            cycles += 1;
        }
        supply_v = dice.between(11.0, 15.0); // при меньшем напряжении новый регулятор закрывает быстрее
    }
    println!("заслонок {throttles}, сравнили циклов {compared}, наибольшая разница {largest} В");
    assert!(throttles > 20 && compared > 1_500_000 && largest < 0.000_1);
}

/// CTRL-23: задание ползёт 0,5…3,9 % хода в секунду вверх и вниз, 10 с. Заслонка отстаёт не больше чем на 1 %.
#[test]
fn slow_setpoint_is_followed() {
    let passport = grusha::pasport();
    for speed in [0.5, 1.0, 2.0, 3.0, 3.9] {
        for (start, direction) in [(5.0, 1.0), (30.0, 1.0), (55.0, 1.0), (45.0, -1.0), (70.0, -1.0), (95.0, -1.0)] {
            let mut control = Control::new(throttle_profile(&passport), 13.2, CURRENT_LIMIT_A, true);
            let mut throttle = Grusha::new(start);
            let mut largest = 0.0f32;
            for ms in 0..11_000 {
                let setpoint = start + direction * speed * (ms as f32 / 1000.0 - 1.0).max(0.0);
                let shown = throttle.x + throttle.shum();
                throttle.takt(control.step(setpoint, shown), &passport);
                largest = largest.max((setpoint - throttle.x).abs());
            }
            assert!(largest <= 1.0, "{speed} %/с от {start} %: отстаёт на {largest} %");
        }
    }
}
