//! Датчики ручки газа: проверка водителем и спор, в котором один датчик пропал (MEAS-23, MEAS-24, MEAS-30, MEAS-31).
use super::*;

/// Водитель остановился, заглушил двигатель, выключил и включил зажигание. Стартовая проверка закончена.
fn stopped_with(sensor: usize, broken: Broken) -> Bike {
    let mut bike = Bike::riding();
    bike.grip_sensors[sensor] = broken;
    bike.inputs.engine_rpm = 0.0;
    bike.inputs.ignition_on = false;
    bike.run(100);
    bike.key_on();
    bike.run(1300);
    assert_eq!(bike.last.mode, Mode::Normal);
    bike
}

/// Открыть ручку до упора и отпустить.
fn full_move(bike: &mut Bike) {
    bike.grip = 100.0;
    bike.run(300);
    bike.grip = 0.0;
    bike.run(300);
}

/// Исключён ли ровно один датчик ручки.
fn sensor_excluded(bike: &Bike) -> bool {
    bike.codes().contains(&11)
}

/// Двигатель работает: заслонка следует за ручкой, но не выше 30 %.
fn assert_limp(bike: &mut Bike) {
    bike.inputs.engine_rpm = 3000.0;
    for (grip, throttle) in [(25.0, 25.0), (70.0, 30.0), (0.0, 0.0)] {
        bike.grip = grip;
        bike.run(500);
        assert!((bike.throttle - throttle).abs() < 1.0, "{:?} {}", bike.grip_sensors, bike.throttle);
    }
    assert_eq!(bike.last.reaction_level, 1, "{:?} {:?}", bike.grip_sensors, bike.codes());
}

/// Залип на нуле, залип приоткрытым, показывает десятую часть хода. Два полных движения находят неисправный датчик,
/// и мотоцикл едет до 30 %. Сброс процессора результат не отменяет.
#[test]
fn driver_finds_the_faulty_sensor() {
    for broken in [Broken::Stuck(0.0), Broken::Stuck(40.0), Broken::Weak(0.1)] {
        for sensor in 0..2 {
            let mut bike = stopped_with(sensor, broken);
            full_move(&mut bike);
            assert!(!sensor_excluded(&bike), "{broken:?} {sensor}");
            full_move(&mut bike);
            assert_eq!((bike.codes(), bike.last.reaction_level), (vec![11, 12], 1), "{broken:?} {sensor}");
            bike.reset(true);
            assert_limp(&mut bike);
        }
    }
}

/// Датчик у нуля шумит на 0,8 %. Раньше шум больше 0,5 % считался движением, и проверка не заканчивалась никогда.
#[test]
fn noisy_sensor_at_zero_is_found() {
    for sensor in 0..2 {
        let mut bike = stopped_with(sensor, Broken::Stuck(0.0));
        for ms in 0..1300u32 {
            bike.grip = if ms % 600 < 300 { 100.0 } else { 0.0 };
            bike.grip_sensors[sensor] = Broken::Stuck(if ms.is_multiple_of(2) { 0.8 } else { 0.0 });
            bike.tick();
        }
        assert!(sensor_excluded(&bike));
    }
}

/// Ручка отпущена, датчик дважды показывает ложное движение и застывает на 40 %.
fn false_moves(bike: &mut Bike, sensor: usize, highest: f32) {
    for shown in [highest, 0.0, highest, 0.0, 40.0] {
        bike.grip_sensors[sensor] = Broken::Stuck(shown);
        bike.run(200);
    }
}

/// Дыра испытателя: два ложных движения в пути. Исправный датчик не исключают, заслонка закрыта (MEAS-30).
#[test]
fn false_moves_on_the_road_do_not_open_throttle() {
    for sensor in 0..2 {
        let mut bike = Bike::riding();
        false_moves(&mut bike, sensor, 100.0);
        bike.run(2000);
        assert_eq!(bike.codes(), vec![12]);
        assert!(bike.throttle < 0.01, "{}", bike.throttle);
    }
}

/// То же на стоящем двигателе, но ложные движения не доходят до 90 %: это не полный ход (MEAS-24).
#[test]
fn partial_false_moves_do_not_count() {
    for sensor in 0..2 {
        let mut bike = stopped_with(sensor, Broken::No);
        false_moves(&mut bike, sensor, 80.0);
        bike.inputs.engine_rpm = 3000.0;
        bike.run(2000);
        assert_eq!(bike.codes(), vec![12]);
        assert!(bike.throttle < 0.01, "{}", bike.throttle);
    }
}

/// Полный ход прошли оба датчика. Они спорят, но кто неисправен, проверка не показала.
#[test]
fn both_sensors_moving_prove_nothing() {
    let mut bike = stopped_with(1, Broken::Weak(0.93));
    for _ in 0..3 {
        full_move(&mut bike);
    }
    assert_eq!(bike.codes(), vec![12]);
}

/// Двигатель запустили посреди проверки, или обороты стали неизвестны: прежнее движение не считается (MEAS-30).
#[test]
fn engine_start_restarts_the_check() {
    for (rpm, age) in [(1400.0, 0), (0.0, 501)] {
        let mut bike = stopped_with(0, Broken::Stuck(0.0));
        full_move(&mut bike);
        (bike.inputs.engine_rpm, bike.inputs.ecu_age_ms) = (rpm, age);
        bike.tick();
        (bike.inputs.engine_rpm, bike.inputs.ecu_age_ms) = (0.0, 0);
        bike.run(10); // счёт начинается у нуля
        full_move(&mut bike);
        assert!(!sensor_excluded(&bike), "{rpm} {age}");
        full_move(&mut bike);
        assert!(sensor_excluded(&bike), "{rpm} {age}");
    }
}

/// Одно движение сейчас, второе через 11 с. Они не уложились в 10 с. Третье сразу за вторым укладывается (MEAS-24).
#[test]
fn slow_moves_do_not_count() {
    let mut bike = stopped_with(0, Broken::Stuck(0.0));
    full_move(&mut bike);
    bike.run(10_400);
    full_move(&mut bike);
    assert!(!sensor_excluded(&bike));
    full_move(&mut bike);
    assert!(sensor_excluded(&bike));
}

/// MEAS-31: датчики спорят, исправный оборвался, рука отпущена. Оставшийся показывает то 40, то 100 %, заслонка закрыта.
#[test]
fn doubtful_sensor_is_not_trusted_on_the_road() {
    for sensor in 0..2 {
        let mut bike = Bike::riding();
        bike.grip_sensors[sensor] = Broken::Stuck(40.0);
        bike.run(100);
        bike.grip_sensors[1 - sensor] = Broken::Open;
        for ms in 0..3000 {
            if ms == 1000 {
                bike.reset(true);
                bike.grip_sensors[sensor] = Broken::Stuck(100.0);
            }
            bike.tick();
            assert!(bike.throttle < 0.01, "{sensor} {ms} {}", bike.throttle);
        }
        assert_eq!((bike.codes(), bike.last.reaction_level), (vec![12, 13], 2));
    }
}

/// MEAS-31, цена решения 31: датчик смещён и у края хода уходит за пределы. В пути плавно до ползучих 15 %,
/// без скачка к оставшемуся. После ключа его исключают, и мотоцикл едет до 30 %.
#[test]
fn shifted_sensor_means_crawl_until_key() {
    let mut bike = Bike::riding_at(60.0);
    bike.grip_sensors[1] = Broken::Offset(-24.0);
    bike.run(1000);
    assert_eq!((bike.codes(), bike.last.setpoint_pct), (vec![12], 30.0));
    bike.grip = 0.0;
    for _ in 0..1000 {
        let before = bike.last.setpoint_pct;
        bike.tick();
        assert!(bike.last.setpoint_pct <= before, "{before} -> {}", bike.last.setpoint_pct);
    }
    assert_eq!((bike.codes(), bike.last.reaction_level), (vec![12, 13], 2));

    bike.inputs.engine_rpm = 0.0;
    bike.inputs.ignition_on = false;
    bike.run(100);
    bike.key_on();
    bike.run(1300);
    assert_eq!(bike.codes(), vec![11]);
    assert_limp(&mut bike);
}

/// MEAS-31 при неподвижном двигателе: датчик смещён и у открытого упора уходит за пределы. Движения он не совершил,
/// проверка продолжается и исключает его.
#[test]
fn sensor_that_leaves_the_range_is_found() {
    for (sensor, offset) in [(0, 20.0), (1, -24.0)] {
        let mut bike = stopped_with(sensor, Broken::No);
        bike.grip_sensors[sensor] = Broken::Offset(offset);
        for _ in 0..3 {
            full_move(&mut bike);
            assert!(bike.last.reaction_level <= 1, "{:?}", bike.codes());
        }
        assert_limp(&mut bike);
    }
}

/// MEAS-31: на стоящем двигателе датчики спорили, один оборвался. Проверку не закончили и запустили двигатель.
/// Оставшемуся не верят, а пока двигатель стоял, он заслонку не открывал: рука отпущена.
#[test]
fn unfinished_check_ends_with_engine_start() {
    for sensor in 0..2 {
        let mut bike = stopped_with(sensor, Broken::No);
        bike.grip_sensors[sensor] = Broken::Stuck(40.0);
        bike.run(100);
        bike.grip_sensors[1 - sensor] = Broken::Open;
        for ms in 0..4000 {
            if ms == 2000 {
                assert_eq!(bike.last.reaction_level, 1);
                bike.inputs.engine_rpm = 1400.0;
            }
            bike.tick();
            assert!(bike.throttle < 0.01, "{sensor} {ms} {}", bike.throttle);
        }
        assert_eq!((bike.codes().contains(&13), bike.last.reaction_level), (true, 2));
    }
}

/// Датчики не спорили, один оборвался. Оставшемуся верят, как и раньше: 30 % (MEAS-06).
#[test]
fn undoubted_sensor_is_trusted() {
    for sensor in 0..2 {
        let mut bike = Bike::riding();
        bike.grip_sensors[sensor] = Broken::Open;
        bike.run(500);
        assert_eq!(bike.codes(), vec![11]);
        assert_limp(&mut bike);
    }
}

/// Живой стенд, 29.12.2026: по ручке ударили на закрытие. Датчики показали на 0,28 и 0,1 % меньше и вернулись. Прежняя программа
/// приняла просадку за новый ноль и держала заслонку приоткрытой до выключения зажигания (MEAS-20). То же для дрейфа датчиков:
/// запас 1,6 % закрывает его, дальше отпущенная ручка чуть открывает заслонку.
#[test]
fn released_grip_keeps_the_throttle_closed() {
    for (slammed, drifted, open_pct) in
        [([-0.28, -0.1], [0.0, 0.0], 0.0), ([-3.0, -3.0], [1.5, 1.5], 0.0), ([0.0, 0.0], [2.6, 2.6], 1.0)]
    {
        for main in [0, 1] {
            let mut bike = Bike::riding_at(30.0);
            bike.grip = 0.0;
            bike.run(400);
            bike.grip_sensors = [slammed[main], slammed[1 - main]].map(Broken::Offset);
            bike.run(6000);
            bike.grip_sensors = drifted.map(Broken::Offset);
            bike.run(1000);
            assert!((bike.last.setpoint_pct - open_pct).abs() < 0.02, "{slammed:?} {drifted:?} {}", bike.last.setpoint_pct);
            assert!((bike.throttle - open_pct).abs() < 0.3 && bike.codes().is_empty(), "{slammed:?} {}", bike.throttle);
            let motor_voltage_v = bike.last.bridge_command.motor_voltage_v();
            assert!(open_pct > 0.0 || motor_voltage_v == Some(0.0), "{slammed:?} {motor_voltage_v:?}");
        }
    }
}
