//! STRT-05: каждое поле сохранённого состояния переживает сброс. На поле одна проверка.
use super::*;

/// Ручка погнута и отпущенной показывает 9,6 %: рука в модели уже выбрала свободный ход 1,6. Ноль встал ещё на 1,6 % выше и
/// переживает сброс (MEAS-15).
#[test]
fn grip_zero() {
    let mut bike = Bike::parked();
    bike.grip = 8.0;
    bike.key_on();
    bike.run(1200);
    bike.grip = 60.0;
    bike.run(100);
    bike.grip = 8.0;
    bike.run(300);
    assert_eq!(bike.last.setpoint_pct, 0.0);
    bike.reset(true);
    bike.grip = 28.0;
    bike.run(10);
    assert!((bike.last.setpoint_pct - 18.4).abs() < 0.01, "{}", bike.last.setpoint_pct);
}

/// Ждём отпускания погнутой ручки, водитель уже открывал её до 60 %. После сброса её положение всё равно принимают (MEAS-15).
#[test]
fn waiting_for_grip_release() {
    let mut bike = Bike::parked();
    bike.grip = 8.0;
    bike.key_on();
    bike.run(1200);
    bike.grip = 60.0;
    bike.run(100);
    bike.grip = 8.0;
    bike.reset(true);
    bike.run(300);
    bike.grip = 28.0;
    bike.run(300);
    assert!((bike.throttle - 18.4).abs() < 1.0, "{}", bike.throttle);
}

/// Исключённый датчик заслонки «ожил» и врёт. После сброса ему по-прежнему не верят (MEAS-06).
#[test]
fn excluded_sensor() {
    for sensor in 0..2 {
        let mut bike = Bike::riding_at(20.0);
        bike.throttle_sensors[sensor] = Broken::Open;
        bike.run(100);
        bike.throttle_sensors[sensor] = Broken::Offset(15.0);
        bike.run(100); // счётчик недостоверности уменьшился, остался только сам запрет
        bike.reset(true);
        bike.run(200);
        assert!((bike.throttle - 20.0).abs() < 1.0, "{sensor} {}", bike.throttle);
        assert_eq!(bike.codes(), vec![21]);
    }
}

/// Датчик заслонки пропал за 6 мс до сброса. Счёт продолжается: аварийный берут через 11 мс, а не через 17 (MEAS-06).
#[test]
fn time_without_sensor() {
    let mut bike = Bike::riding_at(20.0);
    bike.throttle_sensors[0] = Broken::Open;
    bike.run(6);
    bike.reset(true);
    assert_eq!(bike.last.position_pct, None);
    assert_eq!(bike.wait(20, |bike| bike.last.position_pct.is_some()), 4);
}

/// Датчики ручки разошлись за 40 мс до сброса и на 11 мс после: вместе больше 50 мс, расхождение закреплено (MEAS-08).
#[test]
fn time_of_disagreement() {
    let mut bike = Bike::riding_at(20.0);
    bike.grip_sensors[0] = Broken::Offset(8.0);
    bike.run(40);
    bike.reset(true);
    bike.run(10);
    bike.grip_sensors[0] = Broken::Offset(4.0);
    bike.run(10);
    assert!((bike.last.setpoint_pct - 20.0).abs() < 0.01, "{}", bike.last.setpoint_pct);
}

/// Датчики были не согласованы, потом почти сошлись. Безопасное положение берут и после сброса (MEAS-08, MEAS-09).
#[test]
fn sensors_disagreed() {
    let mut bike = Bike::riding_at(20.0);
    bike.grip_sensors[0] = Broken::Offset(8.0);
    bike.throttle_sensors[0] = Broken::Offset(-4.0);
    bike.run(100);
    assert_eq!(bike.codes(), vec![12, 22]);
    bike.grip_sensors[0] = Broken::Offset(4.0);
    bike.throttle_sensors[0] = Broken::Offset(-1.5);
    bike.run(100); // счётчик расхождения уменьшился, осталось только само закрепление
    bike.reset(true);
    bike.run(200);
    assert!((bike.last.setpoint_pct - 20.0).abs() < 0.01, "{}", bike.last.setpoint_pct);
    assert!((bike.throttle - 20.0).abs() < 0.1, "{}", bike.throttle);
}

/// Пауза моста: 200 мс прошло до сброса, 300 мс осталось. Причина тоже сохранена (PROT-12).
#[test]
fn bridge_pause() {
    for (status, code) in [(BridgeStatus::Overheat, 41), (BridgeStatus::Short, 42)] {
        let mut bike = Bike::riding_at(25.0);
        bike.inputs.bridge_status = status;
        bike.run(200);
        bike.reset(true);
        assert_eq!((bike.last.bridge_command.is_on(), bike.codes()), (false, vec![61, code].into_iter().rev().collect()));
        assert_eq!(bike.wait(400, |bike| bike.last.bridge_command.is_on()), 300);
    }
}

/// Три замыкания до сброса, четвёртое после: уровень 4 (код 43).
#[test]
fn number_of_shorts() {
    let mut bike = Bike::riding_at(25.0);
    for _ in 0..3 {
        bike.inputs.bridge_status = BridgeStatus::Short;
        bike.run(600);
    }
    bike.reset(true);
    bike.run(100);
    assert_eq!(bike.last.reaction_level, 0);
    bike.inputs.bridge_status = BridgeStatus::Short;
    bike.tick();
    assert_eq!(bike.last.reaction_level, 4);
}

/// Ползучий режим: задание дошло до 7,5 %, после сброса продолжает до 15 % (SETP-13).
#[test]
fn crawling() {
    let mut bike = Bike::parked();
    bike.grip_sensors = [Broken::Open; 2];
    bike.key_on();
    bike.run(1200);
    bike.inputs.engine_rpm = 1400.0;
    bike.run(1000);
    bike.reset(true);
    assert!((bike.last.setpoint_pct - 7.5).abs() < 0.1, "{}", bike.last.setpoint_pct);
    bike.run(1100);
    assert_eq!(bike.last.setpoint_pct, 15.0);
}

/// Предел возврата тяги: мост был отключён, ручку не отпускали. Сброс тягу не возвращает (SETP-08).
#[test]
fn thrust_limit() {
    let mut bike = Bike::riding_at(25.0);
    bike.inputs.bridge_status = BridgeStatus::Overheat;
    bike.run(700);
    bike.reset(true);
    bike.run(500);
    assert_eq!((bike.last.bridge_command.is_on(), bike.throttle), (true, 0.0));
}

/// Предел снятого уровня 1 действует, пока водитель не уменьшит запрос. И после сброса тоже (SETP-07).
#[test]
fn removed_level_limit() {
    let mut bike = Bike::riding_at(60.0);
    bike.inputs.reset_count = 6;
    bike.run(1000);
    bike.inputs.reset_count = 0;
    bike.run(100);
    assert_eq!((bike.last.reaction_level, bike.last.setpoint_pct), (0, 30.0));
    bike.reset(true);
    bike.run(100);
    assert_eq!((bike.last.reaction_level, bike.last.setpoint_pct), (0, 30.0));
}

/// Уровень 1 назначен в последнем цикле перед сбросом. Задание уменьшается плавно от прежних 60 %, а не скачком (SETP-15).
#[test]
fn last_setpoint() {
    let mut bike = Bike::riding_at(60.0);
    bike.grip_sensors[0] = Broken::Open;
    bike.wait(20, |bike| bike.last.reaction_level == 1);
    bike.reset(true);
    assert!(bike.last.setpoint_pct > 59.0, "{}", bike.last.setpoint_pct);
}

/// Уровень 2 уже действовал: сброс не начинает плавное закрытие заново с меньшего задания (SETP-04).
#[test]
fn level_before_reset() {
    let mut bike = Bike::riding_at(3.0);
    bike.inputs.add_request_pct = 10.0;
    bike.run(100);
    bike.grip_sensors = [Broken::Open; 2];
    bike.run(100);
    assert!((bike.last.setpoint_pct - 13.0).abs() < 0.01 && bike.last.reaction_level == 2);
    bike.inputs.add_request_pct = 0.0;
    bike.run(10);
    bike.reset(true);
    bike.inputs.add_request_pct = 10.0;
    bike.run(10);
    assert!((bike.last.setpoint_pct - 13.0).abs() < 0.01, "{}", bike.last.setpoint_pct);
}

/// Наименьшее задание без связи: 5 % через 1 с, сброс, ещё через 1 с 10 % (SETP-10).
#[test]
fn smallest_setpoint_without_ecu() {
    let mut bike = Bike::riding();
    bike.inputs.ecu_age_ms = 1000;
    bike.run(1000);
    bike.reset(true);
    assert!((bike.last.setpoint_pct - 5.0).abs() < 0.02, "{}", bike.last.setpoint_pct);
    bike.run(1000);
    assert!((bike.last.setpoint_pct - 10.0).abs() < 0.02, "{}", bike.last.setpoint_pct);
}

/// Последняя добавка ЭБУ 4 %: связь пропала вместе со сбросом, наименьшее задание начинается с 4 % (SETP-10).
#[test]
fn last_addition() {
    let mut bike = Bike::riding();
    bike.inputs.add_request_pct = 4.0;
    bike.run(100);
    bike.inputs.ecu_age_ms = 1000;
    bike.reset(true);
    assert!((bike.last.setpoint_pct - 4.0).abs() < 0.02, "{}", bike.last.setpoint_pct);
}

/// Зажигания нет 40 мс, сброс, ещё 10 мс нет: на 51-м цикле «отключено» (MEAS-27).
#[test]
fn ignition_off_time() {
    let mut bike = Bike::riding_at(20.0);
    bike.inputs.ignition_on = false;
    bike.run(40);
    bike.reset(true);
    assert_eq!(bike.last.mode, Mode::Normal);
    assert_eq!(bike.wait(20, |bike| bike.last.mode == Mode::Off), 10);
}

/// STRT-19: мост был отключён 35 мс, сброс прибавляет 20 мс. Вместе больше 50 мс: тягу возвращает водитель.
#[test]
fn reset_time_is_added() {
    let mut bike = Bike::riding_at(60.0);
    bike.inputs.bridge_status = BridgeStatus::Open;
    bike.run(35);
    bike.inputs.bridge_status = BridgeStatus::Ok;
    bike.reset(true);
    bike.run(300);
    assert!(bike.last.setpoint_pct < 55.0, "{}", bike.last.setpoint_pct);
}

/// Ручку бросили в момент сброса. Прежнее задание помнят, поэтому заслонке дают всё окно отставания: 100 мс и ещё 100 (PROT-11).
#[test]
fn last_setpoint_in_lag_window() {
    let mut bike = Bike::riding_at(80.0);
    (bike.jammed, bike.grip) = (true, 0.0);
    bike.reset(true);
    assert_eq!(bike.wait(300, |bike| bike.codes().contains(&31)), 200);
}

/// Датчики не согласованы, заслонка открыта больше задания, сброс каждые 50 мс. Проверку на упоре всё равно начинают.
#[test]
fn time_before_stop_probe() {
    let mut bike = Bike::riding_at(40.0);
    bike.throttle_sensors[0] = Broken::Stuck(60.0);
    for _ in 0..7 {
        bike.run(50);
        bike.reset(true);
    }
    assert!(bike.codes().contains(&38), "{:?}", bike.codes());
}

/// Сброс в любой момент проверки на упоре: она продолжается, датчик найден, тягу возвращает водитель.
#[test]
fn stop_probe() {
    for moment in 1..320 {
        let mut bike = Bike::riding_at(40.0);
        bike.throttle_sensors[0] = Broken::Stuck(60.0);
        bike.wait(400, |bike| !bike.last.bridge_command.is_on());
        bike.run(moment);
        bike.reset(true);
        let mut off_ms = u32::from(!bike.last.bridge_command.is_on());
        for _ in 0..1000 {
            bike.tick();
            off_ms += u32::from(!bike.last.bridge_command.is_on());
            assert!(moment < 200 || bike.throttle < 5.0, "{moment}");
        }
        assert_eq!(moment + off_ms, limits::STOP_PROBE_TIME_MS.max(moment + 1) - 1, "{moment}");
        assert_eq!((bike.throttle, bike.codes()), (0.0, vec![21, 22, 38]), "{moment}");
        bike.grip = 0.0;
        bike.run(100);
        bike.grip = 20.0;
        bike.run(300);
        assert!((bike.throttle - 20.0).abs() < 1.0, "{moment}");
    }
}

/// Сброс в любой момент проверки, на упоре исправны оба датчика. Коды сняты, тягу возвращает водитель, предела 30 % нет (PROT-23).
#[test]
fn stop_probe_with_both_sensors_good() {
    for moment in 1..320 {
        let mut bike = Bike::riding_at(40.0);
        bike.throttle_sensors[0] = Broken::Stuck(60.0);
        bike.wait(400, |bike| !bike.last.bridge_command.is_on());
        bike.throttle_sensors[0] = Broken::No;
        bike.run(moment);
        bike.reset(true);
        bike.run(400);
        assert_eq!((bike.codes(), bike.throttle), (vec![], 0.0), "{moment}");
        bike.throttle_sensors[1] = Broken::Offset(1.5); // в пределах допуска: датчики согласованы, верим основному
        bike.grip = 0.0;
        bike.run(100);
        bike.grip = 60.0;
        bike.run(300);
        assert!((bike.throttle - 60.0).abs() < 0.1, "{moment} {}", bike.throttle);
    }
}

/// PROT-25, повтор испытателя: замыкание просаживает питание, процессор сбрасывается раньше, чем увидит его.
/// Каждое считается. Три включения, затем уровень 4.
#[test]
fn short_that_resets_the_processor_is_counted() {
    let mut bike = Bike::riding_at(25.0);
    let mut restarts = 0;
    bike.inputs.bridge_status = BridgeStatus::Short;
    bike.reset(true);
    for _ in 0..10_000 {
        bike.tick();
        if bike.last.bridge_command.is_on() {
            restarts += 1;
            bike.inputs.bridge_status = BridgeStatus::Short;
            bike.reset(true);
        }
    }
    assert_eq!((restarts, bike.last.reaction_level), (3, 4));
    assert!(bike.codes().contains(&43));
}

/// PROT-25: то же, но сохранённое состояние каждый раз теряется. Считать нечем, но пауза 500 мс действует.
#[test]
fn short_with_lost_state_still_waits() {
    let mut bike = Bike::riding_at(25.0);
    bike.inputs.bridge_status = BridgeStatus::Short;
    bike.reset(false);
    assert_eq!((bike.last.bridge_command.is_on(), bike.codes()), (false, vec![42, 61]));
    assert_eq!(bike.wait(600, |bike| bike.last.bridge_command.is_on()), 500);
}

/// PROT-25: одно замыкание, а сбросов во время паузы много, и в последнем её цикле тоже. Замыкание одно.
#[test]
fn one_short_is_not_counted_twice() {
    for moment in 495..=505 {
        let mut bike = Bike::riding_at(25.0);
        for _ in 0..3 {
            bike.inputs.bridge_status = BridgeStatus::Short;
            for _ in 0..4 {
                bike.run(20);
                bike.reset(true);
            }
            bike.run(moment - 84);
            bike.reset(true);
            bike.run(600);
            assert_eq!((bike.last.bridge_command.is_on(), bike.last.reaction_level), (true, 0), "{moment}");
        }
        bike.inputs.bridge_status = BridgeStatus::Short;
        bike.tick();
        assert_eq!(bike.last.reaction_level, 4, "{moment}");
    }
}
