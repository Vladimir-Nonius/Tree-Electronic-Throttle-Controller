//! Стартовая проверка: что она обязана найти и сколько ждать.
use super::*;

/// Код 56: провода мотора перепутаны. Прижимая к упору, такой мотор тянет заслонку от него, но слабее пружины.
/// Открыть её он не может: прижатие и три попытки по 100 мс, затем уровень 4. Сама заслонка ни разу не открылась.
#[test]
fn reversed_motor_never_opens_the_throttle() {
    let mut bike = Bike::parked();
    bike.throttle = 10.0;
    bike.reversed = true;
    bike.key_on_and_wake();
    let found = bike.wait(450, |bike| {
        assert!(bike.throttle <= 10.0, "{}", bike.throttle);
        bike.last.reaction_level == 4
    });
    assert_eq!((found, bike.codes()), (400, vec![56]));
}

/// STRT-13: три попытки по 100 мс после прижатия. Заслонка освободилась после второй: неисправности нет.
#[test]
fn three_tries_to_move() {
    let mut dead = Bike::parked();
    dead.jammed = true;
    dead.key_on_and_wake();
    assert_eq!(dead.wait(500, |bike| bike.last.reaction_level == 4), 400);

    let mut freed = Bike::parked();
    freed.jammed = true;
    freed.key_on_and_wake();
    freed.run(350);
    freed.jammed = false;
    freed.wait(1200, |bike| bike.last.mode == Mode::Normal);
    assert_eq!(freed.codes(), vec![]);
}

/// STRT-15, код 55: заслонка открывается только до 80 %. Ждём 300 мс, уровень 1.
#[test]
fn incomplete_travel_is_limp() {
    let mut bike = Bike::parked();
    bike.highest = 80.0;
    bike.key_on();
    bike.wait(200, |bike| bike.throttle > 5.0);
    let waited = bike.wait(400, |bike| !bike.last.bridge_command.is_on());
    assert!((298..=302).contains(&waited), "{waited}");
    bike.wait(300, |bike| bike.last.mode == Mode::Normal);
    assert_eq!((bike.last.reaction_level, bike.codes()), (1, vec![55]));
}

/// STRT-07: мост перегревается при каждой попытке открыть. Время без ожидания ограничено 1200 мс, затем код 55.
#[test]
fn whole_check_is_limited() {
    let mut bike = Bike::parked();
    bike.key_on_and_wake();
    let mut working_ms = 1;
    while bike.last.mode == Mode::StartCheck {
        if bike.throttle > 50.0 && bike.bridge_was_on {
            bike.inputs.bridge_status = BridgeStatus::Overheat;
        }
        bike.tick();
        working_ms += u32::from(bike.last.bridge_command.is_on());
        assert!(working_ms < 1300);
    }
    assert!(working_ms >= 1200, "{working_ms}");
    assert_eq!(bike.codes(), vec![41, 55]);
}

/// MEAS-18: проверка нашла неисправный датчик, любой из двух. Едем по другому, заслонка там, где просит водитель.
#[test]
fn faulty_sensor_is_not_used_after_check() {
    for sensor in 0..2 {
        let mut bike = Bike::parked();
        bike.throttle_sensors[sensor] = Broken::Offset(10.0);
        bike.key_on();
        bike.wait(1200, |bike| bike.last.mode == Mode::Normal);
        bike.run(60);
        bike.grip = 20.0;
        bike.run(300);
        assert!((bike.throttle - 20.0).abs() < 1.0, "{sensor} {}", bike.throttle);
    }
}

/// STRT-10: достоверен один датчик, и он не соответствует паспорту. Результат как для двух: код 55.
#[test]
fn single_wrong_sensor_at_stop() {
    let codes = found_at_start(|bike| bike.throttle_sensors = [Broken::Open, Broken::Offset(10.0)]).codes;
    assert!(codes.contains(&55) && !codes.contains(&25), "{codes:?}");
}

/// STRT-14: мост перегрелся посреди прижатия. После ожидания прижимаем заново все 100 мс.
/// Ещё цикл уходит на ожидание: о включении моста управление узнаёт в следующем.
#[test]
fn pressing_is_repeated_after_wait() {
    let mut bike = Bike::parked();
    bike.key_on_and_wake();
    bike.run(50);
    bike.inputs.bridge_status = BridgeStatus::Overheat;
    bike.tick();
    bike.wait(600, |bike| bike.last.bridge_command.is_on());
    let pressed = bike.wait(200, |bike| bike.last.motor_voltage_request_v > 0.0);
    assert_eq!(pressed, 102);
}

/// STRT-14: мост перегрелся посреди открытия, за время ожидания заслонку заклинило.
/// Начинаем с попытки сдвинуть, поэтому это код 56, а не «медленная заслонка».
#[test]
fn opening_restarts_from_a_try() {
    let mut bike = Bike::parked();
    bike.key_on();
    bike.wait(300, |bike| bike.throttle > 50.0);
    bike.inputs.bridge_status = BridgeStatus::Overheat;
    bike.run(400);
    bike.jammed = true;
    bike.wait(600, |bike| bike.last.reaction_level == 4);
    assert_eq!(bike.codes(), vec![41, 56]);
}
