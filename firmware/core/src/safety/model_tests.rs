//! Модель заслонки и проверки договора целиком: контроллер ведёт модель, модель ломают.
//!
//! Качество управления здесь не оценивают. Модель проще настоящей заслонки, она нужна только для неисправностей.
//! Физика заслонки: `throttle_model`.
use super::fault_records::FaultRecords;
use super::live_profile::LIVE_PROFILE;
use super::protection::Verdict;
use super::*;

mod bench;
mod computer;
mod computer_link;
mod fault_log;
mod gaps;
mod grip_calibration;
mod grip_check;
mod modes;
mod replay;
mod saved_ride;
mod saved_state;
mod start_check;
mod start_supply;
mod stop_probe;
mod throttle_calibration;
mod throttle_model;
mod virtual_bench;
mod wake_up;

const ENDS_1: SensorEnds = SensorEnds { closed_raw: 26_000, open_raw: 60_000 };
const ENDS_2: SensorEnds = SensorEnds { closed_raw: 9_000, open_raw: 43_000 };
const PROFILE: ThrottleProfile = ThrottleProfile { sensor_1: ENDS_1, sensor_2: ENDS_2, ..LIVE_PROFILE };
const GRIP_PROFILE: GripProfile = GripProfile { sensor_1: ENDS_1, sensor_2: ENDS_2, main_sensor: 1 };

/// Что случилось с датчиком.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Broken {
    No,
    /// Обрыв: показание ноль.
    Open,
    /// Замыкание: показание на пределе шкалы.
    Short,
    /// Смещение, % хода.
    Offset(f32),
    /// Застыл на этом положении.
    Stuck(f32),
    /// Показывает только эту долю хода.
    Weak(f32),
    /// Две мс из пяти показания нет.
    Blinking,
}

/// Мотоцикл: заслонка, ручка, мост и слой платы.
struct Bike {
    controller: Controller,
    time_ms: u32,
    /// Настоящие положения, % хода.
    throttle: f32,
    grip: f32,
    /// Скорость заслонки, % хода в секунду.
    speed: f32,
    /// Настоящие параметры заслонки под теми же именами, что в паспорте. Паспорт контроллера может быть другим.
    real: ThrottleProfile,
    /// Во сколько раз больше напряжение нужно, чтобы сдвинуть неподвижную заслонку.
    static_friction: f32,
    /// Показания датчиков ручки на упорах.
    grip_ends: [SensorEnds; 2],
    /// Шум всех показаний, единицы АЦП, среднеквадратичный.
    noise_raw: f32,
    dice: Dice,
    /// Напряжения мотора в последних циклах, новое первым: мотор отвечает с задержкой.
    motor_voltages: [f32; 12],
    /// Датчики: основной и аварийный.
    throttle_sensors: [Broken; 2],
    grip_sensors: [Broken; 2],
    jammed: bool,
    /// Рука на заслонке: с такой силой она толкает, В. Плюс открывает.
    hand_v: f32,
    /// Провода мотора перепутаны: он движет заслонку в обратную сторону.
    reversed: bool,
    /// Дальше этого положения заслонка не открывается.
    highest: f32,
    /// Доля скорости, с которой она отскакивает от упора «закрыто» после сильного удара.
    hard_bounce: f32,
    /// Регулятор сам открывает заслонку, пока мост включён.
    pulls_open: bool,
    bridge_was_on: bool,
    inputs: Inputs<'static>,
    last: Outputs,
}

impl Bike {
    /// Стоящий мотоцикл с выключенным зажиганием.
    fn parked() -> Self {
        let inputs = Inputs {
            throttle_raw_1: 0,
            throttle_raw_2: 0,
            grip_raw_1: 0,
            grip_raw_2: 0,
            throttle_supply_v: 5.0,
            grip_supply_1_v: 5.0,
            grip_supply_2_v: 5.0,
            supply_v: 13.0,
            bridge_status: BridgeStatus::Ok,
            engine_rpm: 0.0,
            ecu_age_ms: 0,
            add_request_pct: 0.0,
            start_kind: StartKind::None,
            ignition_on: false,
            human_command: HumanCommand::None,
            computer_request_pct: None,
            throttle_profile: &PROFILE,
            grip_profile: Some(GRIP_PROFILE),
            throttle_profile_status: ProfileStatus::Ok,
            grip_profile_status: ProfileStatus::Ok,
            reset_count: 0,
            cycle_late_count: 0,
            self_test_status: SelfTestStatus::Ok,
            monitor_question: 0,
        };
        let mut bike = Self {
            controller: Controller::new(None),
            time_ms: 0,
            throttle: 0.0,
            grip: 0.0,
            speed: 0.0,
            real: throttle_model::KEIHIN,
            static_friction: throttle_model::STATIC_FRICTION,
            grip_ends: [ENDS_1, ENDS_2],
            noise_raw: 0.0,
            dice: Dice(20_261_228),
            motor_voltages: [0.0; 12],
            throttle_sensors: [Broken::No; 2],
            grip_sensors: [Broken::No; 2],
            jammed: false,
            hand_v: 0.0,
            reversed: false,
            highest: 100.0,
            hard_bounce: throttle_model::HARD_BOUNCE,
            pulls_open: false,
            bridge_was_on: false,
            inputs,
            last: Controller::new(None).step(&inputs),
        };
        bike.run(5);
        bike
    }

    /// Мотоцикл после успешной стартовой проверки, двигатель работает.
    fn riding() -> Self {
        let mut bike = Self::parked();
        bike.key_on();
        bike.run(1200);
        bike.inputs.engine_rpm = 3000.0;
        bike.run(200);
        assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![]));
        bike
    }

    /// Едем с открытой ручкой.
    fn riding_at(grip: f32) -> Self {
        let mut bike = Self::riding();
        bike.grip = grip;
        bike.run(300);
        assert!((bike.throttle - grip).abs() < 1.0);
        bike
    }

    fn key_on(&mut self) {
        self.inputs.ignition_on = true;
        self.start(StartKind::Ignition);
    }

    /// Включить зажигание и дождаться, пока датчики проснутся и начнётся стартовая проверка.
    fn key_on_and_wake(&mut self) {
        self.key_on();
        self.wait(20, |bike| bike.last.mode == Mode::StartCheck);
    }

    fn start(&mut self, kind: StartKind) {
        self.inputs.start_kind = kind;
        self.tick();
        self.inputs.start_kind = StartKind::None;
    }

    /// Человек дал команду, она действует один цикл.
    fn command(&mut self, command: HumanCommand) {
        self.inputs.human_command = command;
        self.tick();
        self.inputs.human_command = HumanCommand::None;
    }

    /// Сброс процессора: 15 мс без программы, мост отключён.
    fn reset(&mut self, keep_state: bool) {
        let state = self.controller.retained();
        for _ in 0..15 {
            self.time_ms += 1;
            self.move_throttle(None);
        }
        self.bridge_was_on = false;
        self.controller = Controller::new(keep_state.then_some(&state[..]));
        self.start(StartKind::Reset);
    }

    fn run(&mut self, time_ms: u32) {
        for _ in 0..time_ms {
            self.tick();
        }
    }

    fn tick(&mut self) {
        self.before_cycle();
        let outputs = self.controller.step(&self.inputs);
        self.after_cycle(outputs);
    }

    /// Прошла миллисекунда: датчики показывают новое.
    fn before_cycle(&mut self) {
        self.time_ms += 1;
        self.read_sensors();
    }

    /// Контроллер решил: проверить решение и подвинуть заслонку.
    fn after_cycle(&mut self, outputs: Outputs) {
        self.last = outputs;
        self.check_always();
        let is_on = self.last.bridge_command.is_on();
        if is_on && !self.bridge_was_on && self.last.bridge_command.restart() {
            self.inputs.bridge_status = BridgeStatus::Ok;
        }
        self.bridge_was_on = is_on;
        let command_v = self.last.bridge_command.motor_voltage_v().filter(|_| self.inputs.bridge_status == BridgeStatus::Ok);
        self.move_throttle(command_v.map(|volts| self.motor_receives(volts)));
    }

    fn read_sensors(&mut self) {
        let sag = self.inputs.throttle_supply_v / 5.0;
        self.inputs.throttle_raw_1 = self.reading(self.throttle, self.real.sensor_1, self.throttle_sensors[0], sag);
        self.inputs.throttle_raw_2 = self.reading(self.throttle, self.real.sensor_2, self.throttle_sensors[1], sag);
        let (sag_1, sag_2) = (self.inputs.grip_supply_1_v / 5.0, self.inputs.grip_supply_2_v / 5.0);
        // `grip` это сколько просит рука: свободный ход ручки она выбирает сама. Калибровка меряет ручку без него
        let free_play = self.grip > 0.0 && self.last.mode != Mode::GripCalibration;
        let turned = if free_play { self.grip + limits::GRIP_ZERO_MARGIN_PCT } else { self.grip };
        self.inputs.grip_raw_1 = self.reading(turned, self.grip_ends[0], self.grip_sensors[0], sag_1);
        self.inputs.grip_raw_2 = self.reading(turned, self.grip_ends[1], self.grip_sensors[1], sag_2);
    }

    /// Показание одного датчика: положение, поломка, шум и питание.
    fn reading(&mut self, position: f32, ends: SensorEnds, broken: Broken, share_of_nominal: f32) -> u16 {
        let blink = self.time_ms % 5 < 2;
        let clean = f32::from(raw(position, &ends, broken, blink));
        let noise = if self.noise_raw > 0.0 { self.noise_raw * self.dice.normal() } else { 0.0 };
        ((clean + noise) * share_of_nominal).round() as u16
    }

    /// Что обязано быть верно в каждом цикле, что бы ни сломалось.
    fn check_always(&self) {
        let last = &self.last;
        if let Some(volts) = last.bridge_command.motor_voltage_v() {
            assert!(last.reaction_level < 4 && last.mode != Mode::Off, "{last:?}");
            let supply_v = self.controller_supply_v();
            assert!(volts.abs() <= supply_v, "{last:?}"); // CTRL-04
            let slows_the_spring = (0.0..=0.121 * supply_v).contains(&volts);
            assert!(last.mode != Mode::OpenLoopClosing || slows_the_spring, "{last:?}"); // CTRL-24
        }
        assert!((0.0..=95.0).contains(&last.setpoint_pct));
        assert_eq!(last.reaction_level, last.fault_codes.highest_level());
        assert_eq!(last.rpm_limit_request, last.reaction_level == 4 || (last.reaction_level == 3 && last.mode == Mode::Off));
    }

    fn codes(&self) -> Vec<u8> {
        self.last.fault_codes.iter().collect()
    }

    fn found(&self) -> Found {
        Found { codes: self.codes(), records: self.controller.fault_records().clone() }
    }

    /// Сколько мс прошло, пока условие не выполнилось.
    fn wait(&mut self, limit_ms: u32, done: impl Fn(&Self) -> bool) -> u32 {
        for passed in 1..=limit_ms {
            self.tick();
            if done(self) {
                return passed;
            }
        }
        panic!("не дождались за {limit_ms} мс: заслонка {}, {:?}", self.throttle, self.last);
    }
}

fn raw(position: f32, ends: &SensorEnds, broken: Broken, blink: bool) -> u16 {
    let shown = match broken {
        Broken::Open => return 0,
        Broken::Blinking if blink => return 0,
        Broken::Short => return 65_520,
        Broken::Offset(offset) => position + offset,
        Broken::Stuck(place) => place,
        Broken::Weak(share) => position * share,
        Broken::No | Broken::Blinking => position,
    };
    let span = f32::from(ends.open_raw) - f32::from(ends.closed_raw);
    (f32::from(ends.closed_raw) + span * shown / 100.0).round() as u16
}

/// Простые случайные числа: одинаковые при каждом запуске.
#[derive(Clone, Copy, Debug)]
struct Dice(u64);

impl Dice {
    fn next(&mut self, count: u32) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 32) as u32 % count
    }

    fn percent(&mut self) -> f32 {
        self.next(1001) as f32 / 10.0
    }

    /// Нормальное распределение, среднеквадратичное отклонение 1: сумма двенадцати равномерных.
    fn normal(&mut self) -> f32 {
        (0..12).map(|_| self.next(1000) as f32 / 1000.0).sum::<f32>() - 5.994
    }
}

// ---------------------------------------------------------------- включение и обычная езда

/// STRT-07, STRT-16, STRT-17: исправная заслонка проходит пять этапов быстрее 1200 мс, кодов нет.
#[test]
fn healthy_start_check() {
    let mut bike = Bike::parked();
    bike.key_on_and_wake();
    assert!(bike.last.bridge_command.is_on());
    let mut highest = 0.0f32;
    let mut off_ms = 0;
    let mut check_ms = 1;
    while bike.last.mode == Mode::StartCheck {
        bike.tick();
        check_ms += 1;
        highest = highest.max(bike.throttle);
        off_ms += u32::from(!bike.last.bridge_command.is_on());
    }
    assert!(check_ms < 1200, "{check_ms}");
    assert!(highest > 98.0);
    assert!((100..143).contains(&off_ms), "{off_ms}");
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![]));
    // проверка заканчивается при первом касании упора. В начале штатного режима заслонка открыта на 2,8 %, отскакивает до
    // 7,8 % и ложится через 130 мс
    bike.run(150);
    for _ in 0..300 {
        bike.tick();
        assert!(bike.throttle < 2.0 && bike.codes().is_empty());
    }
}

/// STRT-08: обороты есть, их нет или данные ЭБУ старые. Открывать можно только при нуле.
#[test]
fn start_check_with_engine_running() {
    for (rpm, age) in [(1500.0, 0), (0.0, 10_000)] {
        let mut bike = Bike::parked();
        (bike.inputs.engine_rpm, bike.inputs.ecu_age_ms) = (rpm, age);
        bike.key_on();
        bike.wait(25, |bike| bike.last.mode == Mode::StartCheck);
        let mut highest = 0.0f32;
        while bike.last.mode == Mode::StartCheck {
            highest = highest.max(bike.throttle);
            bike.tick();
        }
        assert_eq!((highest, bike.last.mode), (0.0, Mode::Normal));
    }
}

/// STRT-09: двигатель запустился, пока проверка открывала заслонку. Она закрывает её и заканчивается.
#[test]
fn engine_starts_during_check() {
    let mut bike = Bike::parked();
    bike.key_on();
    bike.wait(300, |bike| bike.throttle > 50.0);
    bike.inputs.engine_rpm = 900.0;
    bike.wait(150, |bike| bike.last.mode == Mode::Normal);
    assert!(bike.throttle < 5.0);
    assert_eq!(bike.codes(), vec![]);
}

/// Рука не бывает быстрее, % хода за цикл. По записи 24.12.2026: открывает до 2600 % хода в секунду, а брошенная ручка
/// закрывается до 6800.
const FASTEST_OPENING: f32 = 2.6;
const FASTEST_RELEASE: f32 = 6.8;

/// Восемь минут резкой ручки: новая цель, 0, 100 % или случайная, раз в 60–340 мс, а в чётных поездках раз в 700–980 мс.
fn harsh_ride(ride: u64) {
    let mut bike = Bike::riding();
    let mut dice = Dice(ride + 1);
    let shortest_ms = if ride.is_multiple_of(2) { 700 } else { 60 };
    while bike.time_ms < 8 * 60_000 {
        let target = [0.0, 100.0, dice.percent(), dice.percent()][dice.next(4) as usize];
        for _ in 0..shortest_ms + dice.next(280) {
            bike.grip += (target - bike.grip).clamp(-FASTEST_RELEASE, FASTEST_OPENING);
            bike.tick();
            let clean = bike.last.bridge_command.is_on() && bike.last.fault_codes == FaultCodes::default();
            assert!(clean, "поездка {ride}, {} с: {:?}", bike.time_ms / 1000, bike.codes());
            assert!((bike.last.setpoint_pct - bike.grip.min(95.0)).abs() < 0.01);
        }
    }
}

/// Договор: исправную заслонку не закрывать. 12 поездок, ни одного кода, мост ни разу не отключён.
/// Без правила CTRL-26 поправка силы мотора здесь растёт, и действует код 37.
#[test]
fn harsh_riding_is_clean() {
    for rides in [0..6, 6..12] {
        std::thread::scope(|threads| {
            rides.for_each(|ride| drop(threads.spawn(move || harsh_ride(ride))));
        });
    }
}

/// SETP-08, SETP-18: ключ повернули с открытой ручкой. Тяги нет, пока ручку не отпустят. Код 15, уровень 1.
#[test]
fn key_on_with_open_grip() {
    let mut bike = Bike::parked();
    bike.grip = 60.0;
    bike.key_on();
    bike.wait(1200, |bike| bike.last.mode == Mode::Normal);
    bike.run(1000);
    assert!(bike.throttle < 3.0);
    assert_eq!(bike.codes(), vec![15]);
    bike.grip = 0.0;
    bike.run(200);
    bike.grip = 20.0;
    bike.run(200);
    assert!((bike.throttle - 20.0).abs() < 1.0);
}

/// Зажигание пропало на 50 мс: едем. Дольше: «отключено» (STRT-02, MEAS-27).
#[test]
fn ignition_blink_and_key_off() {
    let mut bike = Bike::riding_at(50.0);
    bike.inputs.ignition_on = false;
    bike.run(50);
    assert_eq!(bike.last.mode, Mode::Normal);
    bike.tick();
    assert_eq!((bike.last.mode, bike.last.bridge_command.is_on()), (Mode::Off, false));
}

/// Паспорта нет: «отключено», код 51.
#[test]
fn no_profile_means_off() {
    let mut bike = Bike::parked();
    bike.inputs.grip_profile = None;
    bike.inputs.grip_profile_status = ProfileStatus::Missing;
    bike.key_on();
    bike.run(100);
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Off, vec![51]));
}

// ---------------------------------------------------------------- датчики

/// Все виды поломки одного датчика.
const SENSOR_FAILURES: [Broken; 6] =
    [Broken::Open, Broken::Short, Broken::Offset(20.0), Broken::Offset(-20.0), Broken::Stuck(40.0), Broken::Blinking];

/// Датчик врёт: показывает возможное, но неверное положение.
fn lies(sensor: &Broken) -> bool {
    matches!(sensor, Broken::Stuck(_) | Broken::Offset(_) | Broken::Weak(_))
}

/// Договор: отказал один датчик, любой из четырёх, любым способом. Мотоцикл едет, предел 30 %.
/// Мост отключают, только если врёт датчик заслонки: один раз, на время проверки на упоре.
#[test]
fn one_sensor_lost_means_limp() {
    for broken in SENSOR_FAILURES {
        for sensor in 0..4 {
            let mut bike = Bike::riding_at(40.0);
            match sensor {
                0 | 1 => bike.throttle_sensors[sensor] = broken,
                _ => bike.grip_sensors[sensor - 2] = broken,
            }
            let mut off_ms = 0;
            for (grip, time_ms) in [(40.0, 100), (70.0, 3000), (0.0, 1000), (70.0, 500)] {
                bike.grip = grip;
                for _ in 0..time_ms {
                    bike.tick();
                    off_ms += u32::from(!bike.last.bridge_command.is_on());
                }
            }
            let probe_allowed = sensor < 2 && lies(&broken);
            assert!(off_ms == 0 || (probe_allowed && off_ms == limits::STOP_PROBE_TIME_MS), "{broken:?} {sensor} {off_ms}");
            assert_eq!(bike.last.reaction_level, 1, "{broken:?} {sensor} {:?}", bike.codes());
            assert!((bike.throttle - 30.0).abs() < 1.0, "{broken:?} {sensor} {}", bike.throttle);
        }
    }
}

/// Договор: отказали оба датчика ручки. Плавно до 15 % и не выше, потом ключ и ползучий режим.
#[test]
fn both_grip_sensors_lost() {
    let mut bike = Bike::riding_at(80.0);
    bike.grip_sensors = [Broken::Open; 2];
    bike.run(20);
    assert_eq!((bike.last.reaction_level, bike.codes()), (2, vec![13]));
    let before = bike.last.setpoint_pct;
    bike.run(100);
    assert!((before - bike.last.setpoint_pct - 12.5).abs() < 0.1); // 100 % за 800 мс
    bike.run(1000);
    assert_eq!(bike.last.setpoint_pct, 15.0);
    assert!(bike.last.bridge_command.is_on());

    bike.inputs.ignition_on = false;
    bike.inputs.engine_rpm = 0.0;
    bike.run(500);
    bike.key_on();
    bike.run(2000);
    assert_eq!((bike.last.setpoint_pct, bike.last.reaction_level), (0.0, 2));
    bike.inputs.engine_rpm = 1400.0;
    bike.run(1000);
    assert!((bike.last.setpoint_pct - 7.5).abs() < 0.1);
    bike.run(1100);
    assert_eq!(bike.last.setpoint_pct, 15.0);
}

/// Договор: отказали оба датчика заслонки. Закрыть за 600 мс, затем отключить мост и просить ограничить обороты.
#[test]
fn both_throttle_sensors_lost() {
    let mut bike = Bike::riding_at(80.0);
    bike.throttle_sensors = [Broken::Open; 2];
    let detected = bike.wait(20, |bike| bike.last.reaction_level == 3);
    assert_eq!(detected, 11);
    assert!(!bike.last.rpm_limit_request);
    let closing = bike.wait(700, |bike| bike.last.mode == Mode::Off);
    assert_eq!(closing, 601);
    assert!(bike.last.rpm_limit_request && !bike.last.bridge_command.is_on());
    bike.run(5000);
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Off, vec![23]));
}

/// CTRL-11: сброс посреди закрытия без обратной связи продолжает его с прежнего времени.
#[test]
fn reset_during_open_loop_closing() {
    let mut bike = Bike::riding_at(80.0);
    bike.throttle_sensors = [Broken::Open; 2];
    bike.run(311);
    bike.reset(true);
    assert_eq!(bike.last.mode, Mode::OpenLoopClosing);
    let rest = bike.wait(700, |bike| bike.last.mode == Mode::Off);
    assert_eq!(rest, 300);
    bike.reset(true);
    assert_eq!(bike.last.mode, Mode::Off);
}

/// Код 25, MEAS-18: до включения датчик заслонки сместился. Проверка на упоре находит, какой именно.
#[test]
fn shifted_sensor_found_at_stop() {
    let mut bike = Bike::parked();
    bike.throttle_sensors[0] = Broken::Offset(10.0);
    bike.key_on();
    bike.wait(1200, |bike| bike.last.mode == Mode::Normal);
    assert!(bike.codes().contains(&25) && bike.last.reaction_level == 1);
    bike.run(60); // тягу возвращает ручка, отпущенная дольше 50 мс (SETP-21)
    bike.grip = 20.0;
    bike.run(300);
    assert!((bike.throttle - 20.0).abs() < 1.0);
}

/// Датчик заслонки или ручки сломался в любой момент стартовой проверки. Она укладывается в срок, уровень не выше 1.
#[test]
fn one_sensor_lost_during_check() {
    for broken in SENSOR_FAILURES {
        for sensor in 0..4 {
            for moment in (0..320).step_by(7) {
                let mut bike = Bike::parked();
                bike.key_on();
                bike.run(moment);
                match sensor {
                    0 | 1 => bike.throttle_sensors[sensor] = broken,
                    _ => bike.grip_sensors[sensor - 2] = broken,
                }
                bike.wait(1200 - moment, |bike| bike.last.mode == Mode::Normal);
                bike.run(200);
                assert!(bike.last.bridge_command.is_on() && bike.last.reaction_level <= 1, "{broken:?} {sensor} {moment}");
            }
        }
    }
}

// ---------------------------------------------------------------- заслонка не слушается

/// Договор: заслонку заклинило на 0,2 с. До 100 мс поверх окна не вмешиваемся, движение продолжается.
///
/// Освободившись, она бьёт об упор сильнее, чем при падении, и отскакивает. Здесь после удара остаётся 0,48 скорости, как после
/// падений с 61 и 85 %. С 0,68 отскоки принимают за раскачку, код 37, и тяги нет до выключения зажигания. После падения со
/// 100 % в записи было 0,88. Какой упор на самом деле, покажет строка 13 списка для стенда.
#[test]
fn short_jam_is_survived() {
    for start in (20..=95).step_by(5) {
        let mut bike = Bike::riding_at(start as f32);
        bike.hard_bounce = throttle_model::BOUNCE;
        bike.jammed = true;
        bike.grip = 0.0;
        bike.run(200);
        assert_eq!(bike.codes(), vec![]);
        bike.run(20);
        assert_eq!((bike.last.mode, bike.last.reaction_level), (Mode::ForcedClosing, 1));
        bike.jammed = false;
        bike.run(150);
        assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![31]), "{start}");
        bike.grip = 60.0;
        bike.run(300);
        assert!((bike.throttle - 30.0).abs() < 1.0, "{start} {}", bike.throttle);
    }
}

/// Договор: заклинило насовсем. Через 100 + 300 мс мост отключён, ЭБУ просят ограничить обороты.
#[test]
fn permanent_jam_switches_off() {
    let mut bike = Bike::riding_at(80.0);
    bike.jammed = true;
    bike.grip = 0.0;
    let off = bike.wait(600, |bike| !bike.last.bridge_command.is_on());
    assert!((400..=405).contains(&off), "{off}");
    assert_eq!((bike.last.reaction_level, bike.last.rpm_limit_request), (4, true));
}

/// Договор: регулятор сам открывает заслонку. Мост отключён не позже 400 мс после выхода за 5 %, пружина закрывает.
#[test]
fn runaway_controller_is_switched_off() {
    let mut bike = Bike::riding_at(20.0);
    bike.pulls_open = true;
    bike.wait(420, |bike| !bike.last.bridge_command.is_on());
    bike.run(300);
    assert_eq!((bike.throttle, bike.last.reaction_level), (0.0, 4));
}

/// Заслонку заклинило до включения: код 56, уровень 4. То же при замыкании и обрыве провода.
#[test]
fn start_check_finds_dead_motor() {
    for status in [BridgeStatus::Ok, BridgeStatus::Short, BridgeStatus::Open] {
        let mut bike = Bike::parked();
        bike.jammed = true;
        bike.key_on();
        bike.inputs.bridge_status = status;
        bike.wait(500, |bike| bike.last.reaction_level == 4);
        assert_eq!(bike.codes(), vec![56]);
        assert!(!bike.last.bridge_command.is_on());
    }
}

/// Код 37: заслонка качается 20 Гц с размахом 10 %. Закрыть без обратной связи.
#[test]
fn oscillation_closes_throttle() {
    let mut bike = Bike::riding_at(40.0);
    bike.jammed = true; // положение задаём сами
    for ms in 0..600u32 {
        bike.throttle = if ms / 25 % 2 == 0 { 35.0 } else { 42.0 };
        bike.tick();
    }
    assert_eq!((bike.last.reaction_level, bike.last.mode), (3, Mode::OpenLoopClosing));
    assert!(bike.codes().contains(&37));
}

/// Договор: раскачка больше 3,5 % без просьбы водителя это авария, от 2 до 25 раз в секунду. Меньше 3,5 % не закрываем.
#[test]
fn slow_oscillation_closes_throttle() {
    for half_period_ms in [20, 40, 80, 160, 240] {
        for (swing, level) in [(3.2, 0), (4.0, 3), (30.0, 3)] {
            let mut bike = Bike::riding_at(50.0);
            bike.jammed = true; // положение задаём сами
            for ms in 0..1300u32 {
                let up = (ms / half_period_ms).is_multiple_of(2);
                bike.throttle = if up { 50.0 - swing / 2.0 } else { 50.0 + swing / 2.0 };
                bike.tick();
            }
            assert_eq!(bike.last.reaction_level, level, "{half_period_ms} мс, размах {swing}: {:?}", bike.codes());
        }
    }
}

/// Договор: на неровной дороге ручка дрожит вместе с рукой 15…30 раз в секунду. Заслонка исправна, газ не закрываем.
#[test]
fn shaking_hand_is_not_oscillation() {
    for half_period_ms in 17..=33 {
        let mut bike = Bike::riding_at(40.0);
        bike.jammed = true; // положение задаём сами: заслонка повторяет ручку на 19 мс позже
        for ms in 100..3000u32 {
            let shaken = |ms: u32| if (ms / half_period_ms).is_multiple_of(2) { 37.0 } else { 43.0 };
            (bike.grip, bike.throttle) = (shaken(ms), shaken(ms - 19));
            bike.tick();
        }
        assert_eq!((bike.last.reaction_level, bike.codes()), (0, vec![]), "{half_period_ms} мс");
    }
}

// ---------------------------------------------------------------- мост и напряжение

/// Договор: перегрев. Мост включается снова через 500 мс сколько угодно раз, тягу возвращает водитель.
#[test]
fn overheat_is_retried_forever() {
    let mut bike = Bike::riding_at(25.0);
    for _ in 0..10 {
        bike.inputs.bridge_status = BridgeStatus::Overheat;
        bike.tick();
        assert!(!bike.last.bridge_command.is_on());
        assert_eq!(bike.wait(600, |bike| bike.last.bridge_command.is_on()), 500);
        bike.run(300);
        assert_eq!((bike.throttle, bike.last.reaction_level), (0.0, 1));
        bike.grip = 0.0;
        bike.run(100);
        bike.grip = 25.0;
        bike.run(300);
        assert!((bike.throttle - 25.0).abs() < 1.0);
    }
    assert_eq!(bike.codes(), vec![41]);
}

/// Договор: замыкание. Три попытки, четвёртое замыкание отключает мост до выключения зажигания.
#[test]
fn short_circuit_has_three_retries() {
    let mut bike = Bike::riding_at(25.0);
    for _ in 0..3 {
        bike.inputs.bridge_status = BridgeStatus::Short;
        bike.tick();
        assert_eq!((bike.codes(), bike.last.reaction_level), (vec![42], 0));
        bike.wait(600, |bike| bike.last.bridge_command.is_on());
        bike.run(50);
    }
    bike.inputs.bridge_status = BridgeStatus::Short;
    bike.tick();
    assert_eq!(bike.last.reaction_level, 4);
    bike.run(2000);
    assert_eq!((bike.last.bridge_command.is_on(), bike.codes()), (false, vec![43]));

    // PROT-19: новое включение зажигания снимает всё.
    bike.inputs.ignition_on = false;
    bike.run(100);
    bike.inputs.engine_rpm = 0.0;
    bike.grip = 0.0;
    bike.key_on();
    bike.run(1200);
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![]));
}

/// Перегрев посреди стартовой проверки: она ждёт паузу и заканчивается успешно.
#[test]
fn overheat_during_check() {
    let mut bike = Bike::parked();
    bike.key_on();
    bike.wait(300, |bike| bike.throttle > 50.0);
    bike.inputs.bridge_status = BridgeStatus::Overheat;
    bike.wait(1700, |bike| bike.last.mode == Mode::Normal);
    assert_eq!(bike.codes(), vec![41]);
}

/// Договор: просадка питания датчиков назначает только уровень 1.
#[test]
fn sensor_supply_sag_is_limp() {
    let mut bike = Bike::riding_at(40.0);
    bike.inputs.throttle_supply_v = 4.2;
    bike.run(500);
    assert!(bike.codes().contains(&24));
    assert_eq!((bike.last.reaction_level, bike.last.setpoint_pct), (1, 30.0));
    assert!(bike.last.bridge_command.is_on());
}

/// MEAS-02: питание датчиков прыгает через границу 4,5 В. Уровень 1, заслонку не закрываем.
#[test]
fn sensor_supply_at_the_limit_is_limp() {
    let mut bike = Bike::riding_at(28.0);
    for ms in 0..3000 {
        bike.inputs.throttle_supply_v = if ms / 3 % 2 == 0 { 4.45 } else { 4.55 };
        bike.tick();
        assert!(bike.last.bridge_command.is_on() && bike.last.reaction_level <= 1, "{ms} {:?}", bike.codes());
    }
    assert!(bike.codes().contains(&24));
}

// ---------------------------------------------------------------- сброс и связь

/// STRT-04, SETP-09: сброс с сохранённым состоянием. Газ возвращается сразу, сколько бы сбросов ни было.
#[test]
fn reset_keeps_riding() {
    let mut bike = Bike::riding_at(60.0);
    for _ in 0..20 {
        bike.reset(true);
        assert!(bike.last.bridge_command.is_on());
        assert_eq!(bike.last.mode, Mode::Normal);
        assert!((bike.last.setpoint_pct - 60.0).abs() < 0.01);
        bike.run(100);
        assert!(bike.throttle > 58.0);
    }
    assert_eq!(bike.codes(), vec![]);
}

/// STRT-04: сброс в любой момент стартовой проверки или резкого закрытия исправную заслонку не отключает.
#[test]
fn reset_at_any_moment_is_harmless() {
    for keep_state in [true, false] {
        for moment in 0..320 {
            let mut check = Bike::parked();
            check.key_on();
            check.run(moment);
            check.reset(keep_state);
            check.run(500);
            assert_eq!((check.last.mode, check.codes()), (Mode::Normal, vec![]), "проверка, {moment} мс");

            let mut closing = Bike::riding_at(95.0);
            closing.grip = 0.0;
            closing.run(moment);
            closing.reset(keep_state);
            closing.run(500);
            assert_eq!((closing.last.mode, closing.codes()), (Mode::Normal, vec![]), "закрытие, {moment} мс");
        }
    }
}

/// STRT-06: состояние потеряно или повреждено. Мост включён, но выше нынешнего положения только после отпускания ручки.
#[test]
fn reset_without_state() {
    let mut bike = Bike::riding_at(60.0);
    bike.reset(false);
    assert!(bike.last.bridge_command.is_on());
    let held = bike.last.setpoint_pct;
    assert!((50.0..59.0).contains(&held), "{held}");
    bike.run(500);
    assert_eq!(bike.last.setpoint_pct, held);
    bike.grip = 0.0;
    bike.run(100);
    bike.grip = 60.0;
    bike.run(300);
    assert!((bike.throttle - 60.0).abs() < 1.0);
}

/// SETP-20: состояние потеряно, основной датчик ручки мёртв. Пока ручку не измерили, она не считается отпущенной.
/// Допуск 2 %: столько модель закрывает заслонку в цикле сброса, пока ручка ещё не измерена и задание равно нулю.
#[test]
fn unmeasured_grip_is_not_released() {
    let mut bike = Bike::riding_at(25.0);
    bike.grip_sensors[0] = Broken::Open;
    bike.run(100);
    bike.reset(false);
    let held = bike.throttle;
    bike.run(1000);
    assert!(bike.throttle <= held + 2.01, "{held} -> {}", bike.throttle);
    bike.grip = 0.0;
    bike.run(200);
    bike.grip = 25.0;
    bike.run(300);
    assert!((bike.throttle - 25.0).abs() < 1.0);
}

/// Закреплённые уровни переживают сброс: 1, 2 и 4.
#[test]
fn reset_keeps_latched_level() {
    let mut limp = Bike::riding_at(60.0);
    limp.grip_sensors[0] = Broken::Open;
    limp.run(1000);
    limp.reset(true);
    assert_eq!((limp.last.setpoint_pct, limp.last.reaction_level), (30.0, 1));

    let mut closing = Bike::riding_at(60.0);
    closing.grip_sensors = [Broken::Open; 2];
    closing.run(100);
    let before = closing.last.setpoint_pct;
    closing.reset(true);
    assert_eq!(closing.last.reaction_level, 2);
    assert!((before - closing.last.setpoint_pct).abs() < 0.2);

    let mut off = Bike::riding_at(60.0);
    off.jammed = true;
    off.grip = 0.0;
    off.run(500);
    off.reset(true);
    assert_eq!((off.last.mode, off.last.reaction_level, off.last.rpm_limit_request), (Mode::Off, 4, true));
}

/// Заслонку заклинило, а процессор сбрасывается каждые 50 мс. Счётчики сохранены, мост всё равно отключат.
#[test]
fn jam_is_found_through_resets() {
    let mut bike = Bike::riding_at(80.0);
    bike.jammed = true;
    bike.grip = 0.0;
    for _ in 0..12 {
        bike.run(50);
        bike.reset(true);
    }
    assert_eq!(bike.last.reaction_level, 4);
}

/// Состояние занимает ровно свой размер, а повреждённое не используется: контроллер остаётся прежним.
#[test]
fn retained_state_is_checked() {
    let bike = Bike::riding_at(40.0);
    let mut room = [0; 2 * RETAINED_SIZE];
    let mut to = Writer::new(&mut room);
    bike.controller.save(&mut to);
    assert_eq!(2 * RETAINED_SIZE - to.free_bytes() + 4, RETAINED_SIZE, "ни лишнего, ни обрезанного");

    let mut state = bike.controller.retained();
    assert!(Controller::new(None).restore(&state).is_some());
    state[100] ^= 1;
    let mut fresh = Controller::new(None);
    let before = fresh.retained();
    for damaged in [&state[..], &state[..50], &[]] {
        assert_eq!((fresh.restore(damaged), fresh.retained()), (None, before));
    }
}

/// SETP-10, SETP-11, код 71: ЭБУ молчит. Задание плавно до 10 %, ручка работает. Связь вернулась: снова ноль.
#[test]
fn ecu_link_lost() {
    let mut bike = Bike::riding();
    bike.inputs.add_request_pct = 4.0;
    bike.run(100);
    assert_eq!(bike.last.setpoint_pct, 4.0);
    for age in 0..2600 {
        bike.inputs.ecu_age_ms = age;
        let before = bike.last.setpoint_pct;
        bike.tick();
        assert!((bike.last.setpoint_pct - before).abs() < 0.01);
    }
    assert!((bike.last.setpoint_pct - 10.0).abs() < 0.01);
    assert_eq!((bike.last.reaction_level, bike.codes()), (0, vec![71]));
    bike.grip = 50.0;
    bike.run(300);
    assert!((bike.throttle - 50.0).abs() < 1.0);
    bike.grip = 0.0;
    bike.inputs.ecu_age_ms = 0;
    bike.inputs.add_request_pct = 0.0;
    bike.run(2100);
    assert_eq!((bike.last.setpoint_pct, bike.codes()), (0.0, vec![]));
}

/// Вызвать защиту отдельно с готовыми выходами задания и управления: настоящие функции таких ошибок не делают.
fn protection_alone(bike: &mut Bike, setpoint_pct: f32, motor_voltage_v: f32, mark_shift: u32) -> Verdict {
    protection_with(bike, setpoint_pct, |control| {
        (control.motor_voltage_v, control.flow_mark_3) = (motor_voltage_v, control.flow_mark_3 + mark_shift);
    })
}

/// То же, но выход управления изменяют как угодно.
fn protection_with(bike: &mut Bike, setpoint_pct: f32, change: impl Fn(&mut ControlOutput)) -> Verdict {
    bike.controller.cycle += 1;
    let cycle = bike.controller.cycle;
    let measured = bike.controller.measurement.step(cycle, &bike.inputs, &Previous::unknown());
    let mut control = ControlOutput {
        mode: Mode::Normal,
        motor_voltage_request_v: 0.0,
        motor_voltage_v: 0.0,
        bridge_off_request: false,
        start_check_result: StartCheckResult::default(),
        gain_at_limit: false,
        calibration_status: CalibrationStatus::None,
        new_throttle_profile: None,
        new_grip_profile: None,
        flow_mark_3: flow_mark(cycle, 3),
    };
    change(&mut control);
    let setpoint = Setpoint { setpoint_pct, flow_mark_2: flow_mark(cycle, 2) };
    let inputs = ProtectionInputs {
        cycle,
        measured: &measured,
        setpoint: &setpoint,
        control: &control,
        reset_count: 0,
        cycle_late_count: 0,
        self_test_status: SelfTestStatus::Ok,
        monitor_question: 0,
        comm_status: CommStatus::default(),
    };
    bike.controller.protection.step(&inputs)
}

/// Код 33: ошибка в самом задании, 100 мс терпим. Код 63: вместо числа NaN, мост отключён сразу.
#[test]
fn wrong_setpoint_and_nan_switch_off() {
    let mut bike = Bike::riding();
    for _ in 0..100 {
        assert!(protection_alone(&mut bike, 12.5, 12.5, 0).bridge_command.is_on());
    }
    let verdict = protection_alone(&mut bike, 12.5, 12.5, 0);
    assert!(!verdict.bridge_command.is_on() && verdict.fault_codes.contains(33));

    let mut bike = Bike::riding();
    let verdict = protection_alone(&mut bike, 0.0, f32::NAN, 0);
    assert!(!verdict.bridge_command.is_on() && verdict.fault_codes.contains(63));
}

/// Коды, которые действуют в конце, и записи за всю поездку.
struct Found {
    codes: Vec<u8>,
    records: FaultRecords,
}

/// Код, измеренное число, предел, уточнение и что нашла защита.
type Expected = (u8, Option<f32>, Option<f32>, u8, Found);

/// Сломать на ходу, подождать и посмотреть, что нашла защита.
fn found_after(grip: f32, wait_ms: u32, break_it: impl Fn(&mut Bike)) -> Found {
    let mut bike = Bike::riding_at(grip);
    break_it(&mut bike);
    bike.run(wait_ms);
    bike.found()
}

/// Сломать до включения зажигания и посмотреть, что защита нашла за стартовую проверку.
fn found_at_start(break_it: impl Fn(&mut Bike)) -> Found {
    let mut bike = Bike::parked();
    break_it(&mut bike);
    bike.key_on();
    bike.run(1300);
    bike.found()
}

/// Неисправность не остаётся: спрашиваем защиту отдельно много циклов подряд.
fn found_alone(cycles: u32, setpoint_pct: f32, change: impl Fn(&mut ControlOutput)) -> Found {
    let mut bike = Bike::riding();
    let codes = (0..cycles).map(|_| protection_with(&mut bike, setpoint_pct, &change).fault_codes).last();
    Found { codes: codes.unwrap().iter().collect(), records: bike.controller.fault_records().clone() }
}

/// Заслонка сама качается между 40 % и 40 % + размах, 20 раз в секунду.
fn found_shaking(swing_pct: f32) -> Found {
    let mut bike = Bike::riding_at(40.0);
    bike.jammed = true;
    for ms in 0..600u32 {
        bike.throttle = if (ms / 25).is_multiple_of(2) { 40.0 } else { 40.0 + swing_pct };
        bike.tick();
    }
    bike.found()
}

/// Каждый код можно вызвать, и рядом с ним стоят верные число, предел и уточнение: STOR-10, таблица «Что записывают вместе
/// с кодом». У кодов из NO_DATA_YET условия ещё нет: появится источник данных, код уйдёт из списка.
#[test]
fn every_code_can_be_triggered() {
    const NO_DATA_YET: [u8; 3] = [65, 66, 72];
    let after_reset = || {
        let mut bike = Bike::riding_at(40.0);
        bike.reset(true);
        bike.found()
    };
    let shorts = || {
        let mut bike = Bike::riding_at(20.0);
        for _ in 0..4 {
            bike.inputs.bridge_status = BridgeStatus::Short;
            bike.run(600);
        }
        bike.found()
    };
    let calibration_failed = || {
        let mut bike = Bike::parked();
        bike.key_on_and_wake();
        bike.command(HumanCommand::CalibrateGrip);
        bike.grip_sensors[0] = Broken::Open;
        bike.tick();
        bike.found()
    };
    let last_sensor_stuck = || {
        let mut bike = Bike::riding_at(20.0);
        bike.throttle_sensors[0] = Broken::Open;
        bike.run(50);
        bike.throttle_sensors[1] = Broken::Stuck(20.0);
        bike.grip = 29.0;
        bike.run(400);
        bike.found()
    };
    // исправное управление при оборотах само прекращает калибровку: код 81 ловит неисправное
    let calibration_with_engine_running = || found_alone(1, 0.0, |control| control.mode = Mode::GripCalibration);
    let jam = |bike: &mut Bike, grip: f32| (bike.jammed, bike.grip) = (true, grip);
    const NO: Option<f32> = None;
    #[rustfmt::skip]
    let seen: Vec<Expected> = vec![
        // код, измеренное число, предел, уточнение, как вызвать
        (11, Some(0.0), Some(0.02), 1, found_after(40.0, 50, |bike| bike.grip_sensors[0] = Broken::Open)),
        (12, Some(20.0), Some(5.0), 0, found_after(40.0, 100, |bike| bike.grip_sensors[1] = Broken::Offset(20.0))),
        (13, Some(0.0), Some(0.02), 1, found_after(40.0, 50, |bike| bike.grip_sensors = [Broken::Open; 2])),
        (14, Some(4.0), Some(4.5), 2, found_after(40.0, 50, |bike| bike.inputs.grip_supply_2_v = 4.0)),
        (15, Some(30.0), Some(5.0), 0, found_at_start(|bike| bike.grip = 30.0)),
        (21, Some(0.9998), Some(0.98), 2, found_after(40.0, 50, |bike| bike.throttle_sensors[1] = Broken::Short)),
        (22, Some(20.0), Some(2.0), 0, found_after(40.0, 100, |bike| bike.throttle_sensors[1] = Broken::Offset(-20.0))),
        (23, Some(0.0), Some(0.02), 1, found_after(40.0, 50, |bike| bike.throttle_sensors = [Broken::Open; 2])),
        (24, Some(5.6), Some(5.5), 0, found_after(40.0, 50, |bike| bike.inputs.throttle_supply_v = 5.6)),
        (25, Some(10.0), Some(2.0), 2, found_at_start(|bike| bike.throttle_sensors[1] = Broken::Offset(10.0))),
        (26, Some(9.0), Some(1.0), 0, last_sensor_stuck()),
        (38, NO, NO, 0, found_after(40.0, 400, |bike| bike.throttle_sensors[0] = Broken::Stuck(60.0))),
        (39, Some(30.0), Some(2.0), 0, found_after(30.0, 700, |bike| (bike.throttle_sensors[1], bike.jammed) = (Broken::Stuck(60.0), true))),
        (31, Some(60.0), Some(5.0), 0, found_after(60.0, 250, |bike| jam(bike, 0.0))),
        (32, Some(60.0), Some(5.0), 0, found_after(60.0, 450, |bike| jam(bike, 0.0))),
        (33, Some(12.5), Some(12.0), 0, found_alone(101, 12.5, |_| {})),
        (34, Some(40.0), Some(5.0), 0, found_after(20.0, 700, |bike| jam(bike, 60.0))),
        (35, Some(15.0), Some(14.0), 0, found_shaking(2.0)),
        (36, NO, NO, 0, found_alone(1100, 0.0, |control| control.gain_at_limit = true)),
        (37, Some(4.0), Some(3.0), 0, found_shaking(5.0)),
        (41, Some(13.0), NO, 0, found_after(20.0, 50, |bike| bike.inputs.bridge_status = BridgeStatus::Overheat)),
        (42, Some(13.0), NO, 0, found_after(20.0, 50, |bike| bike.inputs.bridge_status = BridgeStatus::Short)),
        (43, Some(4.0), Some(3.0), 0, shorts()),
        (44, Some(5.0), Some(6.0), 0, found_after(20.0, 10_050, |bike| (bike.inputs.engine_rpm, bike.inputs.supply_v) = (0.0, 5.0))),
        (45, Some(13.1), Some(13.0), 0, found_alone(1100, 0.0, |control| control.motor_voltage_request_v = -13.1)),
        (46, Some(13.0), NO, 0, found_after(20.0, 1, |bike| bike.inputs.bridge_status = BridgeStatus::Undervoltage)),
        (47, Some(13.0), NO, 0, found_after(20.0, 50, |bike| bike.inputs.bridge_status = BridgeStatus::Open)),
        (51, NO, NO, 1, found_at_start(|bike| bike.inputs.throttle_profile_status = ProfileStatus::Missing)),
        (52, NO, NO, 2, found_after(20.0, 1, |bike| bike.inputs.grip_profile_status = ProfileStatus::OneCopyDamaged)),
        (53, NO, NO, 0, found_after(20.0, 1, |bike| bike.inputs.throttle_profile_status = ProfileStatus::BothCopiesDamaged)),
        (54, NO, NO, 0, found_after(20.0, 1, |bike| bike.inputs.grip_profile_status = ProfileStatus::BothCopiesDamaged)),
        (55, Some(10.0), Some(2.0), 0, found_at_start(|bike| bike.throttle_sensors = [Broken::Offset(10.0); 2])),
        (56, Some(0.0), Some(2.0), 0, found_at_start(|bike| bike.jammed = true)),
        (57, Some(23.8), Some(2.0), 0, found_at_start(|bike| bike.weaken_the_spring(0.55))),
        (61, NO, NO, 0, after_reset()),
        (62, Some(6.0), Some(5.0), 0, found_after(20.0, 1, |bike| bike.inputs.reset_count = 6)),
        (63, NO, NO, 0, found_alone(1, 0.0, |control| control.motor_voltage_v = f32::NAN)),
        (64, NO, NO, 3, found_alone(1, 0.0, |control| control.flow_mark_3 += 1)),
        (71, NO, NO, 0, found_after(20.0, 1, |bike| bike.inputs.ecu_age_ms = 501)),
        (81, Some(3000.0), Some(50.0), 0, calibration_with_engine_running()),
        (82, Some(0.0), Some(0.02), 3, calibration_failed()),
    ];
    let mut wrong = vec![];
    for (code, measured, limit, detail, found) in &seen {
        assert!(found.codes.contains(code), "код {code} не появился: {:?}", found.codes);
        let record = found.records.iter().find(|record| record.code == *code).unwrap();
        let close = |one: Option<f32>, two: Option<f32>| match (one, two) {
            (Some(one), Some(two)) => (one - two).abs() <= 0.02 * two.abs().max(1.0),
            (one, two) => one == two,
        };
        if !close(record.measured, *measured) || !close(record.limit, *limit) || record.detail != *detail {
            wrong.push(format!("код {code}: ждали {measured:?}, {limit:?}, {detail}; записано {record:?}"));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
    let mut covered: Vec<u8> = seen.iter().map(|row| row.0).chain(NO_DATA_YET).collect();
    let mut table: Vec<u8> = faults::FAULT_TABLE.iter().map(|row| row.code).collect();
    covered.sort_unstable();
    table.sort_unstable();
    assert_eq!(covered, table);
}

// ---------------------------------------------------------------- случайные поломки

/// 2000 поездок с одной или двумя случайными поломками. Договор проверяем сам, не заглядывая в коды:
/// заслонка не остаётся открытой больше, чем просит водитель, а при одной поломке датчика мотоцикл едет.
#[test]
fn random_failures_obey_contract() {
    let mut dice = Dice(20_261_227);
    for ride in 0..2000 {
        let mut bike = Bike::riding();
        let first = break_something(&mut bike, &mut dice);
        let second = (dice.next(2) == 0).then(|| break_something(&mut bike, &mut dice));
        // Одного случая документы не обещают распознать: врут оба датчика одной оси. Есть и второй, очень редкий, здесь его нет:
        // один датчик заслонки пропал, а оставшийся смещён или застыл ближе 1 % к заданию.
        let not_promised = bike.grip_sensors.iter().all(lies) || bike.throttle_sensors.iter().all(lies);
        let mut too_open_ms = 0;
        for _ in 0..8 {
            bike.grip = if dice.next(2) == 0 { 0.0 } else { dice.percent() };
            for _ in 0..100 + dice.next(900) {
                if dice.next(3000) == 0 {
                    let keep_state = dice.next(4) != 0;
                    bike.reset(keep_state);
                    // память потеряна: сколько заслонка уже открыта, контроллер знать не может и ищет неисправность заново
                    too_open_ms = if keep_state { too_open_ms } else { 0 };
                }
                bike.tick();
                let too_open = bike.throttle > bike.grip.max(limits::CRAWL_POSITION_PCT) + 12.0 + 5.0;
                too_open_ms = if too_open { too_open_ms + 1 } else { 0 };
                if too_open_ms > 1100 && !not_promised {
                    assert!(
                        bike.jammed && !bike.last.bridge_command.is_on(),
                        "поездка {ride}: {first} {second:?} {:?}",
                        bike.last
                    );
                }
            }
        }
        if first < 4 && second.is_none() {
            bike.grip = 0.0;
            bike.run(1000); // проверка на упоре, если она была, закончилась
            bike.grip = 60.0;
            bike.run(500);
            assert!(first > 1 || bike.throttle > 24.0, "поездка {ride}: {:?} {}", bike.throttle_sensors, bike.throttle);
            // Смещённый датчик ручки у края хода выходит за пределы показания. Он спорил, потом пропал: ползучий режим (MEAS-31).
            let lied_then_lost = bike.codes().contains(&12) && bike.codes().contains(&13);
            assert!(
                bike.last.reaction_level <= 1 + u8::from(lied_then_lost) && bike.last.bridge_command.is_on(),
                "поездка {ride}: {first} {:?} {:?} {:?}",
                bike.throttle_sensors,
                bike.grip_sensors,
                bike.last
            );
        }
    }
}

/// Сломать случайное место. Ответ: номер места, 0…3 это датчики.
fn break_something(bike: &mut Bike, dice: &mut Dice) -> usize {
    let broken = match dice.next(5) {
        0 => Broken::Open,
        1 => Broken::Short,
        2 => Broken::Offset(dice.percent() / 2.0 - 25.0),
        3 => Broken::Stuck(dice.percent()),
        _ => Broken::Blinking,
    };
    let place = dice.next(7) as usize;
    match place {
        0 | 1 => bike.throttle_sensors[place] = broken,
        2 | 3 => bike.grip_sensors[place - 2] = broken,
        4 => bike.jammed = true,
        5 => bike.pulls_open = true,
        _ => bike.inputs.bridge_status = BridgeStatus::Overheat,
    }
    place
}
