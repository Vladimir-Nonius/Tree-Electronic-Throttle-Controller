//! Напряжение сети при пуске: STRT-22, STRT-23, код 44, решение 34.
use super::*;

/// Водитель нажал стартер в любой момент стартовой проверки: сеть просела до 5,5 или 8 В на 30…600 мс.
/// Кодов нет, штатный режим начинается не позже чем через 0,25 с, мост не отключают, заслонка следует за ручкой.
#[test]
fn starter_during_the_check() {
    for supply_v in [5.5, 8.0] {
        for dip_ms in [30, 100, 300, 600] {
            for moment in (0..380).step_by(5) {
                let mut bike = Bike::parked();
                bike.key_on_and_wake();
                bike.run(moment);
                bike.inputs.supply_v = supply_v;
                let what = format!("{supply_v} В, {dip_ms} мс, момент {moment}");
                let mut normal_ms = 0;
                for ms in 1..=dip_ms.max(250) {
                    if ms == dip_ms {
                        bike.inputs.supply_v = 13.0;
                    }
                    bike.tick();
                    assert!(bike.last.reaction_level == 0 && bike.codes().is_empty(), "{what} {:?}", bike.codes());
                    normal_ms += u32::from(bike.last.mode == Mode::Normal);
                }
                assert!(normal_ms > 0, "{what} {:?}", bike.last.mode);
                (bike.inputs.supply_v, bike.inputs.engine_rpm) = (13.0, 1400.0);
                bike.run(300);
                bike.grip = 40.0;
                bike.run(400);
                assert!((bike.throttle - 40.0).abs() < 1.0 && bike.codes().is_empty(), "{what} {}", bike.throttle);
            }
        }
    }
}

/// STRT-22: напряжения не хватило самому мосту, он отключил себя. Проверку заканчивают и его не ждут.
#[test]
fn bridge_undervoltage_ends_the_check() {
    for moment in (0..380).step_by(5) {
        let mut bike = Bike::parked();
        bike.key_on_and_wake();
        bike.run(moment);
        bike.inputs.bridge_status = BridgeStatus::Undervoltage;
        bike.wait(250, |bike| bike.last.mode == Mode::Normal);
        bike.run(300);
        assert_eq!((bike.codes(), bike.last.reaction_level), (vec![46], 0), "{moment}");
    }
}

/// STRT-22: 9,9 В заканчивает проверку, 10 В нет. Недостоверное напряжение 2,9 В тоже нет.
#[test]
fn only_real_dip_ends_the_check() {
    for (supply_v, ends) in [(9.9, true), (10.0, false), (2.9, false)] {
        let mut bike = Bike::parked();
        bike.key_on_and_wake();
        bike.inputs.supply_v = supply_v;
        bike.tick();
        bike.inputs.supply_v = 13.0;
        let mut highest = 0.0f32;
        while bike.last.mode == Mode::StartCheck {
            bike.tick();
            highest = highest.max(bike.throttle);
        }
        assert_eq!(highest < 1.0, ends, "{supply_v} {highest}");
    }
}

/// STRT-23: заслонку заклинило, и в это же время сеть просела. О моторе не судим.
#[test]
fn dip_hides_the_motor_verdict() {
    let mut bike = Bike::parked();
    bike.jammed = true;
    bike.key_on_and_wake();
    bike.run(250); // идёт вторая попытка сдвинуть
    bike.inputs.supply_v = 8.0;
    bike.run(1500);
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![]));
}

/// STRT-23: проверку прерывал перегрев, её срок почти вышел, и на 1 мс просела сеть. Срок кончается уже после просадки:
/// о неполном ходе не сообщают.
#[test]
fn dip_at_the_end_of_time() {
    let mut bike = Bike::parked();
    bike.key_on_and_wake();
    let mut working_ms = 0;
    while working_ms < 1150 {
        if bike.throttle > 50.0 && bike.bridge_was_on {
            bike.inputs.bridge_status = BridgeStatus::Overheat;
        }
        bike.tick();
        working_ms += u32::from(bike.last.bridge_command.is_on());
    }
    bike.wait(1000, |bike| bike.throttle > 20.0);
    (bike.jammed, bike.inputs.supply_v) = (true, 8.0);
    bike.tick();
    bike.inputs.supply_v = 13.0;
    bike.wait(200, |bike| bike.last.mode == Mode::Normal);
    assert_eq!(bike.codes(), vec![41]);
}

/// STRT-23: датчик заслонки смещён, но сеть просела. Стартовая проверка о датчиках не судит, его найдёт проверка в пути.
#[test]
fn dip_hides_the_sensor_verdict() {
    let mut bike = Bike::parked();
    bike.throttle_sensors[1] = Broken::Offset(10.0);
    bike.key_on_and_wake();
    bike.inputs.supply_v = 8.0;
    bike.wait(250, |bike| bike.last.mode == Mode::Normal);
    bike.run(1000);
    assert_eq!(bike.codes(), vec![21, 22, 38]);
}

/// Питание датчиков заслонки низкое с самого ключа, оба датчика исправны. Без поправки они смещены по-разному, и один
/// может попасть в допуск упора, а другой нет. Никого не обвиняют: уровень не выше 1, действует код 24.
#[test]
fn low_sensor_supply_blames_nobody() {
    for supply_v in [4.6, 4.49, 4.45, 4.4, 4.2, 4.0, 3.5] {
        let mut bike = Bike::parked();
        bike.inputs.throttle_supply_v = supply_v;
        bike.key_on();
        for ms in 0..5000 {
            bike.tick();
            let wrong = bike.codes().into_iter().find(|code| [21, 23, 25, 39, 55, 56, 57].contains(code));
            assert!(bike.last.reaction_level <= 1 && wrong.is_none(), "{supply_v} В, {ms} мс: {:?}", bike.codes());
        }
        assert_eq!((bike.last.mode, bike.last.bridge_command.is_on()), (Mode::Normal, true));
        assert_eq!(bike.codes().contains(&24), supply_v < 4.5, "{supply_v}");
    }
}

/// Питание датчиков заслонки просело посреди проверки и вернулось. Никого не обвиняют и тогда.
#[test]
fn sensor_supply_dip_during_the_check() {
    for moment in (0..380).step_by(5) {
        let mut bike = Bike::parked();
        bike.key_on_and_wake();
        bike.run(moment);
        bike.inputs.throttle_supply_v = 4.0;
        bike.run(30);
        bike.inputs.throttle_supply_v = 5.0;
        bike.run(1200);
        let wrong = bike.codes().into_iter().find(|code| [21, 25, 39, 55, 56, 57].contains(code));
        assert!(bike.last.reaction_level <= 1 && wrong.is_none(), "{moment} мс: {:?}", bike.codes());
    }
}

/// Случай владельца: забыл выключить свет. Ключ при 5 В, 60 с, кикстартер, напряжение выросло до 13 В. Газ работает полностью.
#[test]
fn flat_battery_and_kickstart() {
    for sensor_supply_v in [4.7, 3.0, 0.1] {
        let mut bike = Bike::parked();
        let set_supplies = |bike: &mut Bike, supply_v: f32, sensors_v: f32| {
            (bike.inputs.supply_v, bike.inputs.throttle_supply_v) = (supply_v, sensors_v);
            (bike.inputs.grip_supply_1_v, bike.inputs.grip_supply_2_v) = (sensors_v, sensors_v);
        };
        set_supplies(&mut bike, 5.0, sensor_supply_v);
        bike.key_on();
        bike.run(60_000);
        assert_eq!(bike.last.reaction_level, if sensor_supply_v == 3.0 { 1 } else { 0 }, "{sensor_supply_v}");
        set_supplies(&mut bike, 13.0, 5.0);
        bike.inputs.engine_rpm = 900.0;
        bike.run(500);
        bike.grip = 80.0;
        bike.run(500);
        let expected = if sensor_supply_v == 3.0 { 30.0 } else { 80.0 };
        assert!((bike.throttle - expected).abs() < 1.0, "{sensor_supply_v} В: {} {:?}", bike.throttle, bike.codes());
    }
}

/// Код 44 при севшем аккумуляторе только записывают, через 10 с. Мост включён, уровень 0.
#[test]
fn flat_battery_is_only_recorded() {
    let mut bike = Bike::parked();
    bike.inputs.supply_v = 5.0;
    bike.key_on();
    bike.run(9_000);
    assert_eq!((bike.last.mode, bike.codes()), (Mode::Normal, vec![]));
    bike.run(5_000);
    assert_eq!((bike.last.bridge_command.is_on(), bike.last.reaction_level, bike.codes()), (true, 0, vec![44]));
}
