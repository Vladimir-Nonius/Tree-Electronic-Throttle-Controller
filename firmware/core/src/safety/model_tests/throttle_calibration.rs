//! Калибровка заслонки на модели: от команды человека до нового паспорта и езды с ним (`docs/calibration.ru.md`).
//!
//! Модель держит напряжение весь цикл, поэтому задержка мотора в ней на полцикла больше, чем `real.motor_delay_ms`.
use super::*;
use CalibrationReason::*;

/// Что случилось с мотоциклом.
type Event = fn(&mut Bike);

/// Чем закончилась калибровка.
struct Finished {
    status: CalibrationStatus,
    profile: Option<ThrottleProfile>,
    /// На каком шаге и через сколько мс.
    step: u8,
    time_ms: u32,
}

/// Стоящий мотоцикл с шумящими датчиками. `change` подставляет заслонку, затем человек запускает калибровку.
fn calibrating(change: impl FnOnce(&mut Bike)) -> Bike {
    let mut bike = Bike::parked();
    bike.noise_raw = 10.0;
    change(&mut bike);
    bike.key_on();
    bike.command(HumanCommand::CalibrateThrottle);
    // без паспорта ответа датчиков ждут до 500 мс
    bike.wait(600, |bike| bike.last.mode == Mode::ThrottleCalibration);
    bike
}

/// До конца калибровки. `each_cycle` может что-нибудь изменить: ему дают номер шага и время в нём.
fn finish(bike: &mut Bike, mut each_cycle: impl FnMut(&mut Bike, u8, u32)) -> Finished {
    let (mut step, mut step_ms) = (1, 0);
    for time_ms in 1..=60_001 {
        each_cycle(bike, step, step_ms);
        bike.tick();
        let (status, profile) = (bike.last.calibration_status, bike.last.new_throttle_profile);
        assert_eq!(profile.is_some(), status == CalibrationStatus::Accepted); // CAL-06
        let CalibrationStatus::Running { step: now } = status else {
            assert!(!bike.last.bridge_command.is_on());
            return Finished { status, profile, step, time_ms };
        };
        assert!(now == step || now == step + 1, "после шага {step} шаг {now}"); // GCAL-07
        (step, step_ms) = if now == step { (step, step_ms + 1) } else { (now, 0) };
        let motor_voltage_v = bike.last.bridge_command.motor_voltage_v();
        // CAL-13: пока временного паспорта нет, не больше 6 В. На расчёте шага 4 мост отключён
        assert!(step > 2 || motor_voltage_v.is_none_or(|volts| volts.abs() <= 6.0), "{:?}", bike.last);
        assert!(step < 4 || motor_voltage_v.is_none(), "{:?}", bike.last);
    }
    panic!("калибровка не закончилась: {:?}", bike.last);
}

fn undisturbed(_: &mut Bike, _: u8, _: u32) {}

/// За сколько мс пружина закрывает эту заслонку со 100 до 2 %, если её просто отпустить.
fn closing_time_ms(real: &ThrottleProfile) -> f32 {
    let mut bike = Bike::parked();
    (bike.real, bike.throttle) = (*real, 100.0);
    let closed = (1..).find(|_| {
        bike.move_throttle(None);
        bike.throttle <= 2.0
    });
    closed.unwrap() as f32
}

fn assert_near(name: &str, value: f32, expected: f32, tolerance: f32) {
    assert!((value - expected).abs() <= tolerance, "{name}: {value}, надо {expected} ± {tolerance}");
}

/// CAL-03, CAL-07, CAL-12, GCAL-07. Заслонка стенда с убывающим датчиком 2: каждое число паспорта рядом с настоящим. Ход датчика 2
/// больше, а шумят они одинаково, поэтому основной он. Кодов нет, шаги идут по порядку.
#[test]
fn every_parameter_is_measured() {
    let mut bike = calibrating(|bike| bike.real.sensor_2 = SensorEnds { closed_raw: 62_000, open_raw: 8_000 });
    let real = bike.real;
    let done = finish(&mut bike, |bike, _, _| assert_eq!(bike.codes(), vec![]));
    assert_eq!((done.status, done.step), (CalibrationStatus::Accepted, 4));
    assert!((30_000..45_000).contains(&done.time_ms), "{}", done.time_ms);
    let profile = done.profile.unwrap();
    for (measured, real) in [(profile.sensor_1, real.sensor_1), (profile.sensor_2, real.sensor_2)] {
        assert!(
            measured.closed_raw.abs_diff(real.closed_raw) <= 5 && measured.open_raw.abs_diff(real.open_raw) <= 5,
            "{measured:?}"
        );
    }
    assert_eq!((profile.main_sensor, profile.motor_resistance_ohm), (2, 3.5));
    assert_near("x_0", profile.rest_pct, 0.0, 0.02);
    assert_near("время закрытия", profile.spring_closing_time_ms, closing_time_ms(&real), 1.0);
    // магниты добавляют к точкам пружины до 0,05 В: доля хода в 2,5 % короче их периода. Ближе к упору «открыто» берут число точки
    // 38, а сама пружина там слабеет ещё на 0,075 В
    for (point, (value, expected)) in profile.spring_v.into_iter().zip(real.spring_v).enumerate() {
        let tolerance = if point > 38 { 0.08 + 0.075 } else { 0.08 };
        assert_near(&format!("H, точка {point}"), value, expected, tolerance);
    }
    assert_near("F", profile.friction_avg_v, real.friction_avg_v, 0.03 * real.friction_avg_v);
    assert_near("J", profile.inertia, real.inertia, 0.03 * real.inertia);
    assert_near("D + B", profile.back_emf + profile.viscosity, real.back_emf + real.viscosity, 0.005 * real.back_emf);
    assert_near("B", profile.viscosity, real.viscosity, 0.15 * real.viscosity);
    assert_near("τ", profile.motor_delay_ms, real.motor_delay_ms + 0.5, 0.15);
    assert_near("λ", profile.cogging_period_pct, real.cogging_period_pct, 0.002 * real.cogging_period_pct);
    for (part, (value, expected)) in profile.cogging_v.into_iter().zip(real.cogging_v).enumerate() {
        assert_near(&format!("C, часть {part}"), value, expected, 0.03);
    }
    // «принята» действует один цикл, затем управление ждёт старта
    bike.tick();
    assert_eq!(
        (bike.last.mode, bike.last.calibration_status, bike.last.new_throttle_profile),
        (Mode::Off, CalibrationStatus::None, None)
    );
}

/// CAL-03. Двадцать четыре разные заслонки: инерция от половины до двойной, трение, пружина, задержка мотора, магниты, шум и
/// датчик с убывающим сигналом. Калибровка не знает, какая перед ней.
#[test]
fn different_throttles_are_measured() {
    let mut dice = Dice(20_261_229);
    let mut between = |low: f32, high: f32| low + (high - low) * dice.next(1001) as f32 / 1000.0;
    for throttle in 0..24 {
        let mut bike = calibrating(|bike| {
            bike.real.inertia *= between(-1.0, 1.0).exp2();
            bike.real.friction_avg_v = between(0.4, 1.1);
            bike.weaken_the_spring(between(0.9, 1.2));
            bike.real.motor_delay_ms = between(0.5, 5.0);
            bike.real.viscosity = between(0.000_1, 0.001_2);
            bike.real.back_emf = between(0.003, 0.006);
            let magnets = between(0.7, 1.5);
            bike.real.cogging_v = bike.real.cogging_v.map(|volts| volts * magnets);
            bike.real.cogging_period_pct = between(1.5, 7.0);
            bike.static_friction = between(1.0, 1.3);
            bike.noise_raw = between(3.0, 25.0);
            if throttle % 2 == 0 {
                bike.real.sensor_1 = SensorEnds { closed_raw: 60_000, open_raw: 20_000 };
            }
            bike.dice = Dice(throttle + 1);
        });
        let real = bike.real;
        let done = finish(&mut bike, undisturbed);
        let Some(profile) = done.profile else { panic!("заслонка {throttle}: {:?}, {real:?}", done.status) };
        let near =
            |name, value, expected, tolerance| assert_near(&format!("заслонка {throttle}, {name}"), value, expected, tolerance);
        near("J", profile.inertia, real.inertia, 0.07 * real.inertia);
        let speed_coef = real.back_emf + real.viscosity;
        near("D + B", profile.back_emf + profile.viscosity, speed_coef, 0.015 * speed_coef);
        near("τ", profile.motor_delay_ms, real.motor_delay_ms + 0.5, 0.4);
        near("B", profile.viscosity, real.viscosity, 0.000_2);
        near("F", profile.friction_avg_v, real.friction_avg_v, 0.04 * real.friction_avg_v);
        near("H(50)", profile.spring_at(50.0), real.spring_at(50.0), 0.12);
        near("λ", profile.cogging_period_pct, real.cogging_period_pct, 0.004 * real.cogging_period_pct);
        near("время закрытия", profile.spring_closing_time_ms, closing_time_ms(&real), 2.0);
    }
}

/// CAL-07. После шага 1 положение вычисляют только по основному датчику. Здесь другой датчик с шага 2 показывает 0,8 хода, а
/// числа получаются прежние. Основным стал тот, у кого ход больше.
#[test]
fn position_comes_from_the_main_sensor() {
    let (wide, narrow) =
        (SensorEnds { closed_raw: 6_000, open_raw: 60_000 }, SensorEnds { closed_raw: 50_000, open_raw: 20_000 });
    for (main_sensor, sensor_1, sensor_2) in [(1, wide, narrow), (2, narrow, wide)] {
        let mut bike = calibrating(|bike| (bike.real.sensor_1, bike.real.sensor_2) = (sensor_1, sensor_2));
        let real = bike.real;
        let other = if main_sensor == 1 { 1 } else { 0 };
        let done = finish(&mut bike, |bike, step, _| {
            bike.throttle_sensors[other] = if step > 1 { Broken::Weak(0.8) } else { Broken::No }
        });
        let profile = done.profile.unwrap();
        assert_eq!(profile.main_sensor, main_sensor);
        assert_near("J", profile.inertia, real.inertia, 0.03 * real.inertia);
        assert_near("D + B", profile.back_emf + profile.viscosity, real.back_emf + real.viscosity, 0.005 * real.back_emf);
    }
}

/// Глава обещает: инерция от половины до двойной, задержка от 1 до 5 мс, и в быстрых движениях заслонка не касается упора
/// «открыто», хотя временный паспорт ошибается почти вдвое.
#[test]
fn fast_moves_do_not_touch_the_stop() {
    for inertia in [0.5, 1.0, 2.0] {
        for motor_delay_ms in [1.0, 2.5, 5.0] {
            let mut bike =
                calibrating(|bike| (bike.real.inertia, bike.real.motor_delay_ms) = (inertia * bike.real.inertia, motor_delay_ms));
            let mut highest = 0.0_f32;
            let done = finish(&mut bike, |bike, step, _| highest = if step == 3 { highest.max(bike.throttle) } else { highest });
            assert!(highest < 99.0, "J × {inertia}, τ {motor_delay_ms}: {highest}");
            assert_eq!(done.status, CalibrationStatus::Accepted);
        }
    }
}

/// CAL-04. Три калибровки подряд: J отличается от среднего не больше чем на 3 %, D + B на 1,5 %. На стенде это ещё проверят.
#[test]
fn three_calibrations_agree() {
    let profiles = [1, 2, 3].map(|seed| finish(&mut calibrating(|bike| bike.dice = Dice(seed)), undisturbed).profile.unwrap());
    let spread = |value: fn(&ThrottleProfile) -> f32| {
        let mean = profiles.iter().map(value).sum::<f32>() / 3.0;
        profiles.iter().map(|profile| (value(profile) / mean - 1.0).abs()).fold(0.0, f32::max)
    };
    assert!(spread(|profile| profile.inertia) < 0.03 && spread(|profile| profile.back_emf + profile.viscosity) < 0.015);
}

/// CAL-15. Чем закончилась калибровка: причина, измеренное число и предел.
fn refusal(change: impl FnOnce(&mut Bike), each_cycle: impl FnMut(&mut Bike, u8, u32)) -> (Rejection, u8) {
    let done = finish(&mut calibrating(change), each_cycle);
    match done.status {
        CalibrationStatus::Rejected(rejection) => (rejection, done.step),
        other => panic!("{other:?}"),
    }
}

fn assert_refused(refused: (Rejection, u8), reason: CalibrationReason, measured: f32, tolerance: f32, limit: f32, step: u8) {
    let (rejection, last_step) = refused;
    assert_eq!((rejection.reason, rejection.limit, last_step), (reason, limit, step), "{rejection:?}");
    assert_near(&format!("{reason:?}"), rejection.measured, measured, tolerance);
}

/// Шаг 1, неисправная заслонка или датчик. Напряжение трогания: трение покоя 1,3 · 0,795 В, пружина 1,61 В и магниты 0,04 В.
#[test]
fn faulty_throttle_is_refused_in_step_1() {
    let quiet = undisturbed;
    assert_refused(refusal(|bike| bike.jammed = true, quiet), ThrottleStuck, 6.0, 0.001, 6.0, 1);
    // дальше 15 % не открывается: до упора заслонка не дошла
    assert_refused(refusal(|bike| bike.highest = 15.0, quiet), ThrottleStuck, 6.0, 0.05, 6.0, 1);
    // CAL-18
    assert_refused(refusal(|bike| bike.reversed = true, quiet), MotorReversed, -2.68, 0.05, 0.0, 1);
    // CAL-17: 14 000 / 65 535
    let small = SensorEnds { closed_raw: 26_000, open_raw: 40_000 };
    assert_refused(refusal(|bike| bike.real.sensor_1 = small, quiet), SensorTravelSmall, 0.2136, 0.0005, 0.3, 1);
    // CAL-11
    let opened_at_rest = |bike: &mut Bike| (bike.real.rest_pct, bike.throttle) = (6.0, 6.0);
    assert_refused(refusal(opened_at_rest, quiet), RestPositionOpen, 6.0, 0.05, 2.0, 1);
    // CAL-12: слабая пружина закрывает дольше 200 мс, сильная и лёгкая заслонка быстрее 50 мс, залипающую пружина не закроет
    let weak = |bike: &mut Bike| bike.weaken_the_spring(0.55);
    let mut real = throttle_model::KEIHIN;
    real.spring_v = real.spring_v.map(|volts| volts * 0.55);
    assert_refused(refusal(weak, quiet), SpringTimeWrong, closing_time_ms(&real), 2.0, 200.0, 1);
    let light = |bike: &mut Bike| {
        bike.weaken_the_spring(1.5);
        (bike.real.inertia, bike.real.viscosity) = (1.2e-5, 0.000_1);
        real = bike.real;
    };
    let refused = refusal(light, quiet);
    assert_refused(refused, SpringTimeWrong, closing_time_ms(&real), 1.0, 50.0, 1);
    assert_refused(refusal(|bike| bike.static_friction = 3.0, quiet), SpringTimeWrong, 1000.0, 0.0, 200.0, 1);
}

/// Обрыв и замыкание датчика на любом шаге: результат не принимают сразу.
#[test]
fn sensor_out_of_range_is_refused() {
    for (broken, share, limit) in [(Broken::Open, 0.0, 0.02), (Broken::Short, 0.999_8, 0.98)] {
        for bad_step in 1..=4 {
            let mut broken_ms = 0;
            let refused = refusal(
                |_| {},
                |bike, step, ms| {
                    if (step, ms) == (bad_step, 90) {
                        bike.throttle_sensors[usize::from(step % 2)] = broken;
                        broken_ms = bike.time_ms;
                    }
                    assert!(broken_ms == 0 || bike.time_ms == broken_ms, "{broken:?}, шаг {bad_step}");
                },
            );
            assert_refused(refused, SensorOutOfRange, share, 0.001, limit, bad_step);
        }
    }
}

/// Заслонке помешали в шагах 2 и 3.
#[test]
fn disturbed_motion_is_refused() {
    let jammed_in = |bad_step: u8| move |bike: &mut Bike, step, ms| bike.jammed = (step, ms) >= (bad_step, 3000);
    assert_refused(refusal(|_| {}, jammed_in(2)), ThrottleStuck, 6.0, 0.05, 6.0, 2);
    // держат посреди первой серии и до конца: уравнений не хватило
    let (rejection, step) = refusal(|_| {}, |bike, step, ms| bike.jammed = step == 3 && ms >= 1500);
    assert_eq!((rejection.reason, rejection.limit, step), (NotEnoughData, 500.0, 3));
    assert!((1.0..500.0).contains(&rejection.measured), "{rejection:?}");
    // трение покоя почти впятеро больше трения движения: заслонка движется рывками, задание её всё время ждёт (CAL-14)
    let sticky = |bike: &mut Bike| (bike.real.friction_avg_v, bike.static_friction) = (0.3, 4.7);
    assert_refused(refusal(sticky, undisturbed), TimeIsUp, 60_001.0, 0.0, 60_000.0, 2);
}

/// Глава, «Не коснулся ли кто-нибудь заслонки». Рука две секунды толкает заслонку в медленном проходе, 1,5 В, в любую сторону.
/// Полуразность там отличается от F на половину этого, 0,75 В, и пружина в паспорте ошиблась бы так же. Проход идёт 9,7 с вверх,
/// 0,3 с стоит и 9,6 с вниз.
#[test]
fn hand_in_the_slow_pass_is_refused() {
    for hand_v in [1.5, -1.5] {
        for from_ms in [500, 3000, 7500, 11_000, 14_000, 17_500] {
            let refused = refusal(
                |_| {},
                |bike, step, ms| {
                    bike.hand_v = if step == 2 && (from_ms..from_ms + 2000).contains(&ms) { hand_v } else { 0.0 };
                },
            );
            assert_refused(refused, VoltageErrorLarge, 0.75, 0.03, 0.3, 2);
        }
    }
}

/// Глава, «Шаг 3. Быстрые движения»: почему крайние точки ΔH это 15 и 85 %, а у упоров её нет. Слабую руку, 0,5 В, проверка
/// неровного трения не видит: полуразность меняется на 0,25 В при пределе 0,3. Рука две секунды толкает заслонку у нижнего упора,
/// при открывании или при закрывании, и паспорт принимают. Пружина в нём ошибается не больше, чем толкала рука. Мотоцикл проходит
/// стартовую проверку, и отпущенная заслонка закрывается.
///
/// Точки ближе к упорам, где уравнений нет, дали бы ошибку 0,67 В. Поправка, продолженная до упора без изменения, дала бы сразу
/// после старта ложные коды 31 и 37.
#[test]
fn weak_hand_does_not_keep_the_throttle_open() {
    for hand_v in [0.5, -0.5] {
        for from_ms in [1000, 1700, 16_700, 17_500] {
            let mut bike = calibrating(|_| {});
            let done = finish(&mut bike, |bike, step, ms| {
                bike.hand_v = if step == 2 && (from_ms..from_ms + 2000).contains(&ms) { hand_v } else { 0.0 };
            });
            let hand = format!("рука {hand_v} В с {from_ms} мс");
            let Some(profile) = done.profile else { panic!("{hand}: {:?}", done.status) };
            for (point, (value, real)) in profile.spring_v.into_iter().zip(bike.real.spring_v).enumerate().take(36) {
                assert_near(&format!("{hand}, H, точка {point}"), value, real, hand_v.abs());
            }
            bike.inputs.throttle_profile = Box::leak(Box::new(profile));
            start_the_engine(&mut bike);
            for grip in [20.0, 60.0, 95.0] {
                bike.grip = grip;
                bike.run(500);
                bike.grip = 0.0;
                bike.run(1000);
                // до `closed_release_pct`, 0,6 %, регулятор считает, что заслонка на упоре. Ещё 0,05 % это шум датчика. Столько
                // же остаётся и у исправной заслонки с настоящими числами в паспорте
                assert!(bike.throttle <= limits::CLOSED_RELEASE_PCT + 0.05, "{hand}, ручка {grip}: {}", bike.throttle);
                assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![]), "{hand}, ручка {grip}");
            }
        }
    }
}

/// CAL-05. Первая серия закончилась, и заслонка изменилась. Через 3,7 с от начала шага 3 задание стоит и ждёт второй серии.
#[test]
fn second_series_checks_the_first() {
    let after_first_series = |change: Event| {
        refusal(
            |_| {},
            move |bike: &mut Bike, step, ms| {
                if (step, ms) == (3, 3700) {
                    change(bike);
                }
            },
        )
    };
    // кто-то прижал вал: трение на 0,4 В больше, ошибка напряжения такая же
    assert_refused(after_first_series(|bike| bike.real.friction_avg_v += 0.4), VoltageErrorLarge, 0.4, 0.02, 0.3, 3);
    // J в 1,2 раза больше. Запаздывание: 6,03 + 4,83 · 0,295 = 7,45 и 8,66 ·10⁻⁵
    assert_refused(after_first_series(|bike| bike.real.inertia *= 1.2), SeriesDiffer, 1.0 - 7.45 / 8.66, 0.01, 0.12, 3);
    // D в 1,12 раза больше: D + B стало 5,33 вместо 4,83 ·10⁻³
    assert_refused(after_first_series(|bike| bike.real.back_emf *= 1.12), SeriesDiffer, 1.0 - 4.83 / 5.33, 0.005, 0.08, 3);
}

/// Задержка мотора 7 мс, в модели 7,5. Каждая серия её подтверждает, но с такой регулятор работать не может.
#[test]
fn long_motor_delay_is_refused() {
    let (rejection, step) = refusal(|bike| bike.real.motor_delay_ms = 7.0, undisturbed);
    assert_eq!((rejection.reason, rejection.limit, step), (MotorDelayLong, 6.0, 3));
    assert!((6.5..7.7).contains(&rejection.measured), "{rejection:?}");
}

/// CAL-20. Сеть просела ниже 10 В, или её измерение недостоверно: ниже 3 В и выше 20 В. Предел назван тот, который нарушен.
#[test]
fn low_supply_is_refused() {
    for (supply_v, limit, bad_step) in [(9.9, 10.0, 1), (9.9, 10.0, 4), (2.9, 10.0, 2), (20.1, 20.0, 3)] {
        let refused = refusal(|_| {}, |bike, step, _| bike.inputs.supply_v = if step == bad_step { supply_v } else { 13.0 });
        assert_refused(refused, SupplyLow, supply_v, 0.0, limit, bad_step);
    }
    assert_eq!(finish(&mut calibrating(|bike| bike.inputs.supply_v = 10.1), undisturbed).status, CalibrationStatus::Accepted);
}

/// CAL-16. Защита назначила уровень 1, запретила мост, или мосту не хватает напряжения. О мосте она судит, только пока он
/// включён, а в шаге 4 он отключён. Питание датчиков здесь падает скачком на 12 %, вместе с ним прыгает положение. В шаге 2
/// временный регулятор потребует больше 6 В раньше, чем защита назначит код 24, поэтому этого шага в списке нет.
#[test]
fn faults_stop_the_calibration() {
    let faults: [(f32, &[u8], Event); 5] = [
        (24.0, &[1, 3, 4], |bike| bike.inputs.throttle_supply_v = 4.4),
        (41.0, &[1, 2, 3], |bike| bike.inputs.bridge_status = BridgeStatus::Overheat),
        (42.0, &[1, 2, 3], |bike| bike.inputs.bridge_status = BridgeStatus::Short),
        (46.0, &[1, 2, 3], |bike| bike.inputs.bridge_status = BridgeStatus::Undervoltage),
        (62.0, &[1, 2, 3, 4], |bike| bike.inputs.reset_count = 6),
    ];
    for (code, steps, break_it) in faults {
        for bad_step in steps {
            let mut waits = 0;
            let refused = refusal(
                |_| {},
                |bike, step, ms| {
                    if step == *bad_step && ms >= 1000 {
                        break_it(bike);
                        waits += 1;
                    }
                },
            );
            assert_refused(refused, FaultFound, code, 0.0, 0.0, *bad_step);
            // управление видит код в следующем цикле. Питание датчиков защита проверяет 10 мс
            assert!(waits <= if code == 24.0 { 12 } else { 2 }, "код {code}, шаг {bad_step}: {waits}");
        }
    }
}

/// CAL-16. Коды 51–54 означают, что паспорта нет или он повреждён: калибровка его и заменяет.
#[test]
fn lost_profile_does_not_stop_the_calibration() {
    use ProfileStatus::*;
    for (throttle, grip, codes) in [
        (Missing, Missing, vec![51]),
        (OneCopyDamaged, Ok, vec![52]),
        (BothCopiesDamaged, Ok, vec![53]),
        (Ok, BothCopiesDamaged, vec![54]),
    ] {
        let mut bike =
            calibrating(|bike| (bike.inputs.throttle_profile_status, bike.inputs.grip_profile_status) = (throttle, grip));
        let done = finish(&mut bike, |bike, _, _| assert_eq!(bike.codes(), codes));
        assert_eq!(done.status, CalibrationStatus::Accepted, "{throttle:?} {grip:?}");
    }
}

/// CAL-10, CAL-15, код 82. Калибровку прервал выбор режима: мост отключён в том же цикле. Человек сказал «стоп» или выключил
/// зажигание: причины нет. Дальше управление ждёт старта, и ехать можно с прежним паспортом (CAL-06).
#[test]
fn mode_selection_interrupts_the_calibration() {
    let engine_turns = CalibrationStatus::Rejected(Rejection { reason: EngineTurns, measured: 51.0, limit: 50.0 });
    let engine_unknown = CalibrationStatus::Rejected(Rejection { reason: EngineUnknown, measured: 0.0, limit: 0.0 });
    let events: [(CalibrationStatus, u32, Event); 5] = [
        (engine_turns, 1, |bike| bike.inputs.engine_rpm = 51.0),
        (engine_unknown, 1, |bike| bike.inputs.ecu_age_ms = 501),
        (engine_unknown, 1, |bike| bike.inputs.engine_rpm = f32::NAN),
        (CalibrationStatus::None, 1, |bike| bike.inputs.human_command = HumanCommand::Stop),
        (CalibrationStatus::None, 51, |bike| bike.inputs.ignition_on = false),
    ];
    for (expected, wait_ms, happen) in events {
        for (bad_step, moment_ms) in [(1, 1000), (1, 2500), (2, 6000), (3, 1000), (4, 200)] {
            let mut bike = calibrating(|_| {});
            bike.wait(40_000, |bike| bike.last.calibration_status == CalibrationStatus::Running { step: bad_step });
            bike.run(moment_ms);
            happen(&mut bike);
            assert_eq!(bike.wait(wait_ms, |bike| bike.last.mode == Mode::Off), wait_ms);
            assert_eq!((bike.last.calibration_status, bike.last.bridge_command.is_on()), (expected, false), "шаг {bad_step}");
            assert_eq!(bike.codes().contains(&82), expected != CalibrationStatus::None);
            bike.inputs.human_command = HumanCommand::None;
            bike.tick();
            assert_eq!((bike.last.mode, bike.last.calibration_status), (Mode::Off, CalibrationStatus::None));
            assert!(!bike.codes().contains(&82));
            (bike.inputs.engine_rpm, bike.inputs.ecu_age_ms) = (0.0, 0);
            bike.run(300);
            bike.key_on();
            bike.wait(1300, |bike| bike.last.mode == Mode::Normal);
            assert_eq!(bike.codes(), vec![]);
        }
    }
}

/// CAL-15, код 82: «не принята» действует один цикл, и управление ждёт старта.
#[test]
fn refusal_lasts_one_cycle() {
    let mut bike = calibrating(|bike| bike.jammed = true);
    let done = finish(&mut bike, undisturbed);
    assert!(matches!(done.status, CalibrationStatus::Rejected(_)));
    assert_eq!((bike.last.mode, bike.codes(), bike.last.reaction_level), (Mode::ThrottleCalibration, vec![82], 0));
    for _ in 0..1500 {
        bike.tick();
        assert_eq!((bike.last.mode, bike.last.calibration_status, bike.codes()), (Mode::Off, CalibrationStatus::None, vec![]));
    }
}

/// CAL-19. Прежний паспорт может быть любым: от чужой заслонки, пустым, из чисел, которые не числа. Без шума датчиков результат
/// совпадает до последнего разряда. То же после прежней калибровки, законченной или прерванной.
#[test]
fn the_past_does_not_matter() {
    let quiet = |bike: &mut Bike| bike.noise_raw = 0.0;
    let mut bike = calibrating(quiet);
    let expected = finish(&mut bike, undisturbed).profile;
    assert!(expected.is_some());
    let nothing = SensorEnds { closed_raw: 0, open_raw: 0 };
    let alien = ThrottleProfile {
        sensor_1: ENDS_2,
        sensor_2: ENDS_1,
        main_sensor: 2,
        back_emf: 0.02,
        motor_resistance_ohm: 0.5,
        ..PROFILE
    };
    let empty = ThrottleProfile {
        sensor_1: nothing,
        sensor_2: nothing,
        spring_v: [f32::NAN; 41],
        inertia: 0.0,
        back_emf: f32::NAN,
        ..PROFILE
    };
    for old in [alien, empty] {
        let mut bike = calibrating(|bike| (bike.noise_raw, bike.inputs.throttle_profile) = (0.0, Box::leak(Box::new(old))));
        assert_eq!(finish(&mut bike, undisturbed).profile, expected);
    }
    for stop_at_step in [None, Some(2), Some(3), Some(4)] {
        if let Some(step) = stop_at_step {
            bike.command(HumanCommand::CalibrateThrottle);
            bike.wait(40_000, |bike| bike.last.calibration_status == CalibrationStatus::Running { step });
            bike.run(500);
            bike.command(HumanCommand::Stop);
            bike.run(1000);
        }
        bike.command(HumanCommand::CalibrateThrottle);
        assert_eq!(finish(&mut bike, undisturbed).profile, expected, "{stop_at_step:?}");
    }
}

/// MEAS-02. Питание датчиков 4,8 В уменьшает показания, а паспорт получается для 5,0 В.
#[test]
fn ends_do_not_depend_on_the_sensor_supply() {
    let mut bike = calibrating(|bike| bike.inputs.throttle_supply_v = 4.8);
    let profile = finish(&mut bike, undisturbed).profile.unwrap();
    for (measured, real) in [(profile.sensor_1, ENDS_1), (profile.sensor_2, ENDS_2)] {
        assert!(
            measured.closed_raw.abs_diff(real.closed_raw) <= 5 && measured.open_raw.abs_diff(real.open_raw) <= 5,
            "{measured:?}"
        );
    }
}

/// Включить зажигание. Стартовая проверка проходит с новым паспортом весь ход, кодов нет, затем человек запускает двигатель.
fn start_the_engine(bike: &mut Bike) {
    bike.key_on_and_wake();
    let check_ms = bike.wait(1200, |bike| bike.last.mode == Mode::Normal);
    assert!(check_ms > 300 && bike.codes().is_empty(), "{check_ms} мс, {:?}", bike.codes());
    bike.inputs.engine_rpm = 3000.0;
    bike.run(300);
}

/// Первое включение, паспортов нет. Человек калибрует заслонку, затем ручку, снова включает зажигание. Стартовая проверка
/// проходит с новыми паспортами весь ход, и мотоцикл едет: заслонка идёт за ручкой, кодов нет.
#[test]
fn from_the_first_start_to_the_road() {
    let empty = ThrottleProfile { sensor_1: SensorEnds { closed_raw: 0, open_raw: 0 }, sensor_2: ENDS_1, ..PROFILE };
    let mut bike = Bike::parked();
    bike.noise_raw = 10.0;
    bike.real.sensor_2 = SensorEnds { closed_raw: 62_000, open_raw: 8_000 };
    bike.real.inertia *= 1.4;
    bike.weaken_the_spring(1.15);
    bike.grip_ends = [SensorEnds { closed_raw: 55_000, open_raw: 15_000 }, ENDS_2];
    bike.inputs.throttle_profile = Box::leak(Box::new(empty));
    bike.inputs.grip_profile = None;
    (bike.inputs.throttle_profile_status, bike.inputs.grip_profile_status) = (ProfileStatus::Missing, ProfileStatus::Missing);
    bike.key_on();
    bike.run(2000);
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Off, vec![51])); // CAL-01: сама она не начинается

    bike.command(HumanCommand::CalibrateThrottle);
    let throttle_profile = finish(&mut bike, undisturbed).profile.unwrap();
    bike.inputs.throttle_profile = Box::leak(Box::new(throttle_profile));
    bike.inputs.throttle_profile_status = ProfileStatus::Ok;
    bike.run(500);
    bike.command(HumanCommand::CalibrateGrip);
    bike.inputs.grip_profile = grip_calibration::open_grip_twice(&mut bike);
    bike.inputs.grip_profile_status = ProfileStatus::Ok;
    bike.grip = 0.0;
    bike.run(500);
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Off, vec![])); // без нового старта не едем

    start_the_engine(&mut bike);
    for grip in [30.0, 90.0, 10.0, 60.0, 95.0, 45.0] {
        bike.grip = grip;
        bike.run(500);
        assert_near("заслонка", bike.throttle, grip, 1.0);
        assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![]));
    }
}
