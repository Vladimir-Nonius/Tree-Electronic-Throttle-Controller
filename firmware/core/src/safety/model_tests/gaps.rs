//! Места, которые испытатель портил, а проверки молчали: окна, пределы, условия отдельных кодов.
use super::*;

/// Код 33: ручку бросили с 50 % до нуля, а задание осталось. Окно 100 мс, затем 100 мс допустимых.
#[test]
fn setpoint_above_grip_uses_lag_window() {
    let mut bike = Bike::riding_at(50.0);
    (bike.inputs.grip_raw_1, bike.inputs.grip_raw_2) = (ENDS_1.closed_raw, ENDS_2.closed_raw);
    let found = (1..400).find(|_| protection_alone(&mut bike, 50.0, 50.0, 0).fault_codes.contains(33));
    assert_eq!(found, Some(201));
}

/// Код 34: заслонку заклинило на 20 %, ручка 60 %. Окно 100 мс, затем 500 мс допустимых.
#[test]
fn below_setpoint_uses_lag_window() {
    let mut bike = Bike::riding_at(20.0);
    (bike.jammed, bike.grip) = (true, 60.0);
    assert_eq!(bike.wait(700, |bike| bike.codes().contains(&34)), 601);
    assert_eq!((bike.last.reaction_level, bike.last.bridge_command.is_on()), (0, true));
}

/// Код 44: только при достоверных нулевых оборотах и достоверном напряжении меньше 6 В, дольше 10 с. Мост не отключает.
#[test]
fn supply_too_low_needs_every_condition() {
    // напряжение, обороты, возраст данных ЭБУ, есть ли код
    for (supply_v, rpm, age, found) in
        [(5.9, 0.0, 0, true), (6.0, 0.0, 0, false), (2.9, 0.0, 0, false), (5.9, 1.0, 0, false), (5.9, 0.0, 501, false)]
    {
        let mut bike = Bike::riding_at(20.0);
        (bike.inputs.supply_v, bike.inputs.engine_rpm, bike.inputs.ecu_age_ms) = (supply_v, rpm, age);
        bike.run(10_000);
        assert!(!bike.codes().contains(&44));
        bike.tick();
        assert_eq!(bike.codes().contains(&44), found, "{supply_v} {rpm} {age}");
        assert!(bike.last.bridge_command.is_on() && bike.last.reaction_level == 0);
        bike.inputs.supply_v = 12.0;
        bike.tick();
        assert!(!bike.codes().contains(&44));
    }
}

/// SETP-14: ЭБУ просит добавку 50 %, а действует 10 %. Отрицательная добавка заслонку не прикрывает.
#[test]
fn ecu_addition_is_limited() {
    let mut bike = Bike::riding_at(20.0);
    for (addition, setpoint) in [(50.0, 30.0), (4.0, 24.0), (-5.0, 20.0)] {
        bike.inputs.add_request_pct = addition;
        bike.run(10);
        assert!((bike.last.setpoint_pct - setpoint).abs() < 0.01, "{addition} {}", bike.last.setpoint_pct);
    }
}

/// SETP-10: ЭБУ просил добавку 50 % и замолчал. Наименьшее задание начинается с разрешённых 10 % и на них остаётся.
#[test]
fn too_large_last_addition() {
    let mut bike = Bike::riding();
    bike.inputs.add_request_pct = 50.0;
    bike.run(100);
    bike.inputs.ecu_age_ms = 1000;
    for _ in 0..3000 {
        bike.tick();
        assert!((bike.last.setpoint_pct - 10.0).abs() < 0.01, "{}", bike.last.setpoint_pct);
    }
}

/// PROT-17: мост сообщил об обрыве или о низком напряжении на 60 мс. Время считается отключением, тягу возвращает водитель.
#[test]
fn open_motor_counts_as_bridge_off() {
    for status in [BridgeStatus::Open, BridgeStatus::Undervoltage] {
        let mut bike = Bike::riding_at(60.0);
        bike.inputs.bridge_status = status;
        bike.run(60);
        assert_eq!(bike.last.bridge_off_ms, 60);
        bike.inputs.bridge_status = BridgeStatus::Ok;
        bike.run(500);
        assert!(bike.throttle < 40.0, "{status:?} {}", bike.throttle);
    }
}

/// CTRL-09: принудительное закрытие продолжается до задания + 2 %, а не до + 5 %.
#[test]
fn forced_closing_ends_near_setpoint() {
    let mut bike = Bike::riding_at(80.0);
    (bike.jammed, bike.grip) = (true, 20.0);
    bike.wait(300, |bike| bike.last.mode == Mode::ForcedClosing);
    bike.jammed = false;
    bike.run(5); // заслонка пошла вниз
    let mut before = bike.throttle;
    while bike.last.mode == Mode::ForcedClosing {
        before = bike.throttle;
        bike.tick();
    }
    assert!((20.0..=22.0).contains(&before), "{before}");
}

/// Коды 13 и 54: паспорта ручки нет, поэтому оба датчика недостоверны. Причина одна, код один.
#[test]
fn lost_grip_profile_is_one_fault() {
    let codes = found_after(20.0, 100, |bike| bike.inputs.grip_profile_status = ProfileStatus::BothCopiesDamaged).codes;
    assert_eq!(codes, vec![54]);
}

/// MEAS-02: у каждого датчика ручки своё питание и своя поправка. Просадка до 4,6 В положение не изменяет.
#[test]
fn each_grip_sensor_has_its_own_supply() {
    for (supply_1, supply_2) in [(4.6, 5.0), (5.0, 4.6)] {
        let mut bike = Bike::riding_at(60.0);
        (bike.inputs.grip_supply_1_v, bike.inputs.grip_supply_2_v) = (supply_1, supply_2);
        bike.run(300);
        assert_eq!(bike.codes(), vec![], "{supply_1} {supply_2}");
        assert!((bike.last.setpoint_pct - 60.0).abs() < 0.1, "{}", bike.last.setpoint_pct);
    }
}

/// SETP-20: ручка отпущена 45 мс, затем 8 мс оба датчика молчат. Прежний ноль не продолжает отпускание, тяги нет.
#[test]
fn unmeasured_grip_does_not_prolong_release() {
    let mut bike = Bike::riding_at(60.0);
    bike.reset(false);
    bike.run(100);
    bike.grip = 0.0;
    bike.run(45);
    bike.grip_sensors = [Broken::Open; 2];
    bike.run(8);
    (bike.grip, bike.grip_sensors) = (60.0, [Broken::No; 2]);
    let held = bike.throttle;
    bike.run(500);
    assert!(bike.throttle < 59.0 && bike.last.setpoint_pct < 59.0, "{held} -> {}", bike.throttle);
}

/// SETP-21: после отключения моста ручка на 40 мс показала ноль. Это ещё не отпускание, тяга не возвращается.
#[test]
fn short_release_does_not_return_thrust() {
    let mut bike = Bike::riding_at(60.0);
    bike.reset(false);
    bike.run(100);
    let held = bike.throttle;
    bike.grip = 0.0;
    bike.run(40);
    bike.grip = 60.0;
    bike.run(500);
    assert!((bike.throttle - held).abs() < 1.0, "{held} -> {}", bike.throttle);
}
