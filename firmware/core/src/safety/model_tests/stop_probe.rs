//! Проверка датчиков заслонки на упоре в пути: коды 26, 38, 39, PROT-20…PROT-22, MEAS-29.
use super::*;

const PROBE_MS: u32 = limits::STOP_PROBE_TIME_MS;

/// Едем на 40 %, один датчик застыл на 60 %. Дождаться, пока начнётся проверка на упоре.
fn probe_started(sensor: usize) -> Bike {
    let mut bike = Bike::riding_at(40.0);
    bike.throttle_sensors[sensor] = Broken::Stuck(60.0);
    let started = bike.wait(400, |bike| !bike.last.bridge_command.is_on());
    // MEAS-04: скачок с 40 до 60 % становится возможным через 3 цикла, затем 300 мс допустимых (код 38).
    assert_eq!((started, bike.last.reaction_level), (303, 1));
    bike
}

/// PROT-20, PROT-22, MEAS-29: мост отключён ровно 300 мс, датчик найден. Ручку держат открытой: тяга сама не возвращается.
#[test]
fn faulty_sensor_is_found_and_thrust_waits_for_driver() {
    for sensor in 0..2 {
        let mut bike = probe_started(sensor);
        assert!(bike.codes().contains(&38));
        assert_eq!(bike.wait(400, |bike| bike.last.bridge_command.is_on()), PROBE_MS);
        for _ in 0..2000 {
            assert_eq!(bike.throttle, 0.0);
            bike.tick();
        }
        assert_eq!((bike.codes(), bike.last.position_pct), (vec![21, 22, 38], Some(0.0)));
        bike.grip = 0.0;
        bike.run(60);
        bike.grip = 25.0;
        bike.run(300);
        assert!((bike.throttle - 25.0).abs() < 1.0);
    }
}

/// Код 39: заслонка не на упоре, паспорту не соответствует ни один датчик. Мост не включается.
#[test]
fn probe_of_jammed_throttle_fails() {
    let mut bike = probe_started(0);
    bike.jammed = true;
    bike.throttle = 30.0;
    for _ in 0..3000 {
        bike.tick();
        assert!(!bike.last.bridge_command.is_on());
    }
    assert_eq!((bike.last.reaction_level, bike.last.rpm_limit_request), (4, true));
    assert!(bike.codes().contains(&39));
}

/// Код 39: во время проверки датчик исправился, паспорту соответствуют оба. Кто ошибался, неизвестно.
#[test]
fn probe_with_both_sensors_right_fails() {
    let mut bike = probe_started(0);
    bike.run(100);
    bike.throttle_sensors[0] = Broken::No;
    bike.run(1000);
    assert_eq!((bike.last.bridge_command.is_on(), bike.last.reaction_level), (false, 4));
    assert!(bike.codes().contains(&39));
}

/// PROT-21, дыра испытателя: один датчик застыл внизу, затем исправный оборвался. Заслонка не открывается, код 39.
#[test]
fn doubtful_sensor_is_probed_when_other_is_lost() {
    let mut bike = Bike::riding_at(20.0);
    bike.throttle_sensors[0] = Broken::Stuck(5.0);
    bike.run(100);
    assert_eq!((bike.codes(), bike.last.position_pct), (vec![22], Some(20.0)));
    bike.throttle_sensors[1] = Broken::Open;
    assert_eq!(bike.wait(20, |bike| !bike.last.bridge_command.is_on()), 12);
    for _ in 0..2000 {
        bike.tick();
        assert!(bike.throttle < 23.0 && !bike.last.bridge_command.is_on());
    }
    assert!(bike.codes().contains(&39));
}

/// PROT-21: оборвался как раз неисправный датчик. Оставшийся на упоре показывает ноль, мотоцикл едет.
#[test]
fn good_sensor_passes_the_probe() {
    let mut bike = Bike::riding_at(20.0);
    bike.throttle_sensors[0] = Broken::Offset(10.0);
    bike.run(100);
    bike.throttle_sensors[0] = Broken::Open;
    bike.wait(20, |bike| !bike.last.bridge_command.is_on());
    assert_eq!(bike.wait(400, |bike| bike.last.bridge_command.is_on()), PROBE_MS);
    bike.grip = 0.0;
    bike.run(100);
    bike.grip = 25.0;
    bike.run(300);
    assert!((bike.throttle - 25.0).abs() < 1.0);
    assert_eq!((bike.codes(), bike.last.reaction_level), (vec![21, 22, 38], 1));
}

/// PROT-20: заслонка падает почти с полного хода и через 150 мс ещё отскакивает. Сравнивают, когда она уже лежит.
#[test]
fn probe_waits_for_the_bounce() {
    let mut bike = Bike::riding_at(95.0);
    bike.throttle_sensors[0] = Broken::Offset(-7.0);
    bike.wait(60, |bike| bike.codes().contains(&22));
    bike.throttle_sensors[0] = Broken::Open;
    bike.wait(20, |bike| !bike.last.bridge_command.is_on());
    assert!(bike.throttle > 85.0);
    bike.run(150);
    assert!(bike.throttle > 5.0, "{}", bike.throttle);
    bike.run(1000);
    assert_eq!((bike.last.bridge_command.is_on(), bike.codes()), (true, vec![21, 22, 38]));
}

/// PROT-21: неисправный датчик нашла стартовая проверка (код 25). Оставшийся уже проверен, мост в пути не отключают.
#[test]
fn sensor_checked_at_start_is_not_probed_again() {
    let mut bike = Bike::parked();
    bike.throttle_sensors[1] = Broken::Offset(10.0);
    bike.key_on();
    bike.wait(1200, |bike| bike.last.mode == Mode::Normal);
    for _ in 0..1000 {
        bike.tick();
        assert!(bike.last.bridge_command.is_on());
    }
    assert_eq!(bike.codes(), vec![21, 22, 25]);
}

/// Код 26: остался один датчик, и он застыл. Окно 100 мс, затем 200 мс допустимых, закрытие без обратной связи.
#[test]
fn only_sensor_stuck_closes_throttle() {
    let mut bike = Bike::riding_at(20.0);
    bike.throttle_sensors[0] = Broken::Open;
    bike.run(100);
    bike.throttle_sensors[1] = Broken::Stuck(20.0);
    bike.grip = 29.0;
    let closing = bike.wait(400, |bike| bike.last.reaction_level == 3);
    assert_eq!((closing, bike.codes()), (301, vec![21, 26]));
    bike.wait(700, |bike| bike.last.mode == Mode::Off);
    bike.run(300);
    assert_eq!(bike.throttle, 0.0);
}

/// Код 26: датчик застыл на 20 %, ручка 23 %. Ошибка мала, но регулятор не перестаёт открывать заслонку.
/// Модель успевает открыть её полностью. Договор: 100 мс окна, 200 мс допустимых и 600 мс закрытия.
#[test]
fn only_sensor_stuck_near_setpoint() {
    let mut bike = Bike::riding_at(20.0);
    bike.throttle_sensors[0] = Broken::Open;
    bike.run(100);
    bike.throttle_sensors[1] = Broken::Stuck(20.0);
    bike.grip = 23.0;
    let (mut too_open_ms, mut found_ms) = (0, 0);
    for ms in 1..=1500 {
        bike.tick();
        too_open_ms += u32::from(bike.throttle > bike.grip + limits::OVERSHOOT_PCT);
        found_ms = if bike.last.reaction_level == 3 && found_ms == 0 { ms } else { found_ms };
    }
    assert!(too_open_ms <= 900, "{too_open_ms}");
    assert_eq!((found_ms, bike.throttle, bike.last.mode), (301, 0.0, Mode::Off));
}

/// Мост отключился сам, заслонка упала и отскочила до 13 %. Это не раскачка (коды 35, 37), когда бы мост ни включился.
#[test]
fn bounce_from_the_stop_is_not_oscillation() {
    for off_ms in 60..300 {
        let mut bike = Bike::riding_at(95.0);
        bike.inputs.bridge_status = BridgeStatus::Open;
        bike.run(off_ms);
        bike.inputs.bridge_status = BridgeStatus::Ok;
        for grip in [95.0, 0.0, 95.0] {
            bike.grip = grip;
            for _ in 0..150 {
                bike.tick();
                assert!(!bike.codes().contains(&35) && !bike.codes().contains(&37), "{off_ms} {:?}", bike.codes());
            }
        }
        assert_eq!((bike.last.reaction_level, bike.codes()), (0, vec![]), "{off_ms}");
        assert!((bike.throttle - 95.0).abs() < 1.0);
    }
}

/// Водитель дважды бросил ручку, и оба раза мост отключился сам. Отскоков больше, чем движений ручки, но это не раскачка.
#[test]
fn two_bounces_are_not_oscillation() {
    let mut bike = Bike::riding_at(95.0);
    for _ in 0..2 {
        bike.grip = 0.0;
        bike.inputs.bridge_status = BridgeStatus::Open;
        bike.run(230);
        bike.inputs.bridge_status = BridgeStatus::Ok;
        bike.run(60);
        bike.grip = 95.0;
        bike.run(100);
    }
    assert_eq!((bike.last.reaction_level, bike.codes()), (0, vec![]));
    assert!(bike.throttle > 90.0);
}
