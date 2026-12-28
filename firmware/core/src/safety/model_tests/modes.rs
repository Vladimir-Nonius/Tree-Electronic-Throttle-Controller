//! Выбор режима: события, строки таблицы и память управления (`docs/control.ru.md`, «Выбор режима»).
use super::*;

impl Bike {
    /// Человек дал команду, она действует один цикл.
    fn command(&mut self, command: HumanCommand) {
        self.inputs.human_command = command;
        self.tick();
        self.inputs.human_command = HumanCommand::None;
    }

    fn state(&self) -> (Mode, bool) {
        (self.last.mode, self.last.bridge_command.is_on())
    }

    /// Стоящий мотоцикл, двигатель не работает, заслонка следует за ручкой.
    fn standing_at(grip: f32) -> Self {
        let mut bike = Self::riding_at(grip);
        bike.inputs.engine_rpm = 0.0;
        bike.tick();
        bike
    }
}

const OFF: (Mode, bool) = (Mode::Off, false);
const NORMAL: (Mode, bool) = (Mode::Normal, true);

/// Строки 1 и 2, CTRL-18. «Стоп» отключает мост, и ничто, кроме нового старта, его не включает: ни время, ни ручка.
#[test]
fn stop_waits_for_a_new_start() {
    let mut bike = Bike::standing_at(40.0);
    bike.command(HumanCommand::Stop);
    assert_eq!((bike.state(), bike.last.motor_voltage_request_v), (OFF, 0.0));
    for grip in [40.0, 0.0, 60.0] {
        bike.grip = grip;
        bike.run(500);
        assert_eq!((bike.state(), bike.throttle, bike.codes()), (OFF, 0.0, vec![]));
    }
    bike.grip = 0.0;
    bike.key_on();
    bike.wait(1300, |bike| bike.state() == NORMAL);
}

/// «Стоп» в том же цикле, что и включение зажигания: действует первая строка таблицы.
#[test]
fn stop_beats_the_start_event() {
    let mut bike = Bike::parked();
    bike.inputs.ignition_on = true;
    bike.inputs.start_kind = StartKind::Ignition;
    bike.command(HumanCommand::Stop);
    bike.inputs.start_kind = StartKind::None;
    bike.run(1500);
    assert_eq!(bike.state(), OFF);
}

/// CTRL-21: сброс процессора не отменяет «стоп». А если сохранённое состояние потеряно, помнить нечего.
#[test]
fn reset_does_not_cancel_the_stop() {
    for (keep_state, expected) in [(true, OFF), (false, NORMAL)] {
        let mut bike = Bike::standing_at(40.0);
        bike.command(HumanCommand::Stop);
        bike.run(300);
        for _ in 0..3 {
            bike.reset(keep_state);
        }
        bike.run(300);
        assert_eq!(bike.state(), expected);
    }
}

/// Строка 4 и сброс: уровень 4 закреплён, управление ждёт старта. Зажигание его снимает.
#[test]
fn level_four_waits_for_a_new_start() {
    let mut bike = Bike::riding_at(80.0);
    (bike.jammed, bike.grip) = (true, 0.0);
    bike.wait(500, |bike| bike.last.reaction_level == 4);
    bike.jammed = false;
    bike.run(300);
    bike.reset(true);
    assert_eq!((bike.state(), bike.last.reaction_level), (OFF, 4));
    bike.inputs.engine_rpm = 0.0;
    bike.key_on();
    bike.wait(1300, |bike| bike.state() == NORMAL);
    assert_eq!(bike.codes(), vec![]);
}

/// Событие «паспорта нет»: любого из двух и при любом старте. Мост отключён, код 51.
/// Повреждены обе копии: это другое состояние, управление работает.
#[test]
fn start_without_a_profile() {
    for (throttle, grip, works) in [
        (ProfileStatus::Missing, ProfileStatus::Ok, false),
        (ProfileStatus::Ok, ProfileStatus::Missing, false),
        (ProfileStatus::BothCopiesDamaged, ProfileStatus::Ok, true),
    ] {
        for start in [StartKind::Ignition, StartKind::Reset] {
            let mut bike = Bike::parked();
            bike.inputs.ignition_on = true;
            (bike.inputs.throttle_profile_status, bike.inputs.grip_profile_status) = (throttle, grip);
            bike.start(start);
            bike.run(1500);
            assert_eq!(bike.state(), if works { NORMAL } else { OFF }, "{throttle:?} {grip:?} {start:?}");
            assert_eq!(bike.codes().contains(&51), !works);
        }
    }
}

/// Паспорт пропал в пути: управление продолжает с прежними числами.
#[test]
fn profile_lost_while_riding() {
    let mut bike = Bike::riding_at(40.0);
    bike.inputs.throttle_profile_status = ProfileStatus::Missing;
    bike.grip = 60.0;
    bike.run(400);
    assert_eq!((bike.state(), bike.codes()), (NORMAL, vec![51]));
    assert!((bike.throttle - 60.0).abs() < 1.0);
}

/// Строка 8 и PROT-06: запрос калибровки снимает уровень 4. Самих калибровок ещё нет, их режим длится один цикл,
/// просит отключить мост и оставляет управление ждать старта.
#[test]
fn accepted_calibration_clears_the_level() {
    for (command, mode) in
        [(HumanCommand::CalibrateThrottle, Mode::ThrottleCalibration), (HumanCommand::CalibrateGrip, Mode::GripCalibration)]
    {
        let mut bike = Bike::standing_at(80.0);
        (bike.jammed, bike.grip) = (true, 0.0);
        bike.wait(500, |bike| bike.last.reaction_level == 4);
        bike.command(command);
        assert_eq!((bike.state(), bike.last.reaction_level, bike.codes()), ((mode, false), 0, vec![]));
        bike.run(500);
        assert_eq!((bike.state(), bike.last.reaction_level, bike.codes()), (OFF, 0, vec![]));
    }
}

/// CAL-02: запрос при 51 об/мин или без данных ЭБУ не принят и ничего не изменяет. При 50 об/мин принят.
#[test]
fn calibration_needs_a_stopped_engine() {
    for (rpm, age, accepted) in [(50.0, 0, true), (51.0, 0, false), (0.0, 501, false)] {
        let mut bike = Bike::riding_at(40.0);
        (bike.inputs.engine_rpm, bike.inputs.ecu_age_ms) = (rpm, age);
        bike.command(HumanCommand::CalibrateThrottle);
        let expected = if accepted { (Mode::ThrottleCalibration, false) } else { NORMAL };
        assert_eq!(bike.state(), expected, "{rpm} {age}");
        // уровень 4 непринятый запрос тоже не снимает
        let mut bike = Bike::riding_at(80.0);
        (bike.jammed, bike.grip) = (true, 0.0);
        bike.wait(500, |bike| bike.last.reaction_level == 4);
        (bike.inputs.engine_rpm, bike.inputs.ecu_age_ms) = (rpm, age);
        bike.command(HumanCommand::CalibrateThrottle);
        assert_eq!(bike.last.reaction_level, if accepted { 0 } else { 4 }, "{rpm} {age}");
    }
}

/// Калибровку запросили, пока датчики просыпаются: она ждёт (строка 3), затем начинается (строка 8).
/// Если за это время появились обороты, её прекращают (строка 7, CAL-10). Сброс тоже: управление ждёт старта (CTRL-21).
#[test]
fn calibration_waits_for_the_sensors() {
    let requested = || {
        let mut bike = Bike::parked();
        bike.key_on();
        bike.command(HumanCommand::CalibrateThrottle);
        bike.run(5);
        assert_eq!(bike.state(), OFF);
        bike
    };
    let mut bike = requested();
    bike.wait(20, |bike| bike.last.mode == Mode::ThrottleCalibration);
    bike.run(1500);
    assert_eq!(bike.state(), OFF);

    let mut bike = requested();
    bike.inputs.engine_rpm = 80.0;
    for _ in 0..1500 {
        bike.tick();
        assert_eq!(bike.state(), OFF);
    }

    let mut bike = requested();
    bike.reset(true);
    bike.run(1500);
    assert_eq!(bike.state(), OFF);
}

/// PROT-06: запрос калибровки не отменяет паузу после перегрева и не обнуляет время без моста.
#[test]
fn calibration_keeps_the_bridge_pause() {
    let mut bike = Bike::standing_at(20.0);
    bike.inputs.bridge_status = BridgeStatus::Overheat;
    bike.run(200);
    bike.command(HumanCommand::CalibrateThrottle);
    assert_eq!((bike.last.bridge_off_ms, bike.codes()), (201, vec![41]));
    // новый старт паузу отменяет, это прежнее правило PROT-19
    bike.grip = 0.0;
    bike.key_on();
    bike.wait(1300, |bike| bike.state() == NORMAL);
}

/// Строки 10 и 11, CTRL-09: код 31 уже действует, водитель за 40 мс отпускает ручку с 30 % до нуля. Исправная заслонка
/// немного отстаёт, но принудительное закрытие не включается: её сравнивают с наибольшим недавним заданием.
#[test]
fn healthy_throttle_is_not_forced_closed() {
    let mut bike = Bike::riding_at(30.0);
    (bike.jammed, bike.grip) = (true, 0.0);
    bike.wait(300, |bike| bike.codes().contains(&31));
    (bike.jammed, bike.grip) = (false, 30.0);
    for _ in 0..20 {
        bike.grip = 30.0;
        bike.run(300);
        for ms in 1..=300 {
            bike.grip = (30.0 - 0.75 * ms as f32).max(0.0);
            bike.tick();
            assert_eq!(bike.last.mode, Mode::Normal, "{ms} мс, заслонка {}", bike.throttle);
        }
    }
}

/// STRT-06 и «Начало работы»: состояние потеряно, датчики заслонки молчат с первого цикла. Режим штатный, но вести некуда:
/// управление просит отключить мост. Уровень 3 на 11-м цикле, закрывать без x_s тоже нечем, время идёт.
#[test]
fn reset_without_state_and_sensors() {
    let mut bike = Bike::riding_at(40.0);
    bike.throttle_sensors = [Broken::Open; 2];
    bike.reset(false);
    assert_eq!((bike.last.mode, bike.last.bridge_command.is_on()), (Mode::Normal, false));
    assert_eq!((bike.last.motor_voltage_request_v, bike.last.position_pct), (0.0, None));
    assert_eq!(bike.wait(20, |bike| bike.last.reaction_level == 3), 10);
    let closing = bike.wait(700, |bike| {
        assert!(!bike.last.bridge_command.is_on());
        bike.last.mode == Mode::Off
    });
    assert_eq!(closing, 601);
}

/// CTRL-11: сброс посреди закрытия без обратной связи. Датчики мертвы, положения нет, но x_s и время сохранены:
/// напряжение продолжает уменьшаться с того же места.
#[test]
fn open_loop_closing_continues_after_reset() {
    let mut bike = Bike::riding_at(40.0);
    bike.throttle_sensors = [Broken::Open; 2];
    bike.wait(20, |bike| bike.last.mode == Mode::OpenLoopClosing);
    let first = bike.last.motor_voltage_request_v;
    bike.run(239);
    let before = bike.last.motor_voltage_request_v;
    bike.reset(true);
    let after = bike.last.motor_voltage_request_v;
    assert_eq!((bike.state(), bike.last.position_pct), ((Mode::OpenLoopClosing, true), None));
    assert!(before > after && before - after < 0.01, "{before} {after}");
    assert!((after - LIVE_PROFILE.spring_at(40.0) * (1.0 - 240.0 / 600.0)).abs() < 0.02, "{first} {after}");
}

/// CTRL-10: датчики заслонки пропали, мотор замедляет пружину. Одна пружина закрыла бы заслонку за 0,05–0,10 с, а так сначала
/// её держит трение, она трогается через 0,32–0,40 с. С 90 % мост отключают, когда она ещё на 41 %, дальше закрывает пружина.
#[test]
fn open_loop_closing_slows_the_spring() {
    for (start, closed_ms) in [(20.0, 545), (40.0, 625), (60.0, 641), (90.0, 663)] {
        let mut bike = Bike::riding_at(start);
        bike.throttle_sensors = [Broken::Open; 2];
        bike.wait(20, |bike| bike.last.mode == Mode::OpenLoopClosing);
        let closed = bike.wait(800, |bike| {
            assert!(bike.throttle < start + 0.5, "{start} %: {}", bike.throttle);
            bike.throttle < 1.0
        });
        assert!(closed.abs_diff(closed_ms) <= 20, "с {start} %: {closed} мс");
    }
}

/// Что нашла стартовая проверка, управление помнит до включения зажигания. Сброс это стирает, но код уже закреплён.
#[test]
fn start_check_result_is_kept_until_ignition() {
    let travel_incomplete = |bike: &Bike| bike.controller.previous.start_check_result.travel_incomplete;
    let mut bike = Bike::parked();
    bike.highest = 80.0;
    bike.key_on();
    bike.wait(1300, |bike| bike.state() == NORMAL);
    bike.run(1000);
    assert_eq!((travel_incomplete(&bike), bike.codes()), (true, vec![55]));
    bike.reset(true);
    bike.run(100);
    assert_eq!((travel_incomplete(&bike), bike.codes()), (false, vec![55]));
    bike.highest = 100.0;
    bike.key_on();
    bike.wait(1300, |bike| bike.state() == NORMAL);
    assert_eq!((travel_incomplete(&bike), bike.codes()), (false, vec![]));
}

/// Один датчик заслонки вдруг показывает на 25…45 % больше. Скорость получается ложной, но мотор сам заслонку не открывает.
#[test]
fn sensor_jump_does_not_open_the_throttle() {
    for grip in [0.0, 20.0, 40.0] {
        for jump in [25.0, 30.0, 35.0, 38.0, 41.0, 45.0] {
            for sensor in 0..2 {
                let mut bike = Bike::riding_at(grip);
                bike.throttle_sensors[sensor] = Broken::Offset(jump);
                for _ in 0..100 {
                    bike.tick();
                    assert!(bike.throttle < grip + 1.0, "{grip} +{jump}: {}", bike.throttle);
                }
            }
        }
    }
}

/// CTRL-15, CTRL-21: пока события старта нет, управление отключено, а сохранённое ожидание старта не изменяется. Второй сброс
/// случился раньше этого события: мотоцикл едет дальше, а «стоп» остаётся «стопом».
#[test]
fn two_resets_in_a_row() {
    for (stopped, expected) in [(false, NORMAL), (true, OFF)] {
        let mut bike = Bike::standing_at(40.0);
        if stopped {
            bike.command(HumanCommand::Stop);
        }
        let state = bike.controller.retained();
        bike.controller = Controller::new(Some(&state[..]));
        bike.bridge_was_on = false;
        for _ in 0..30 {
            bike.tick();
            assert_eq!(bike.state(), OFF);
        }
        bike.reset(true);
        assert_eq!(bike.state(), expected);
    }
}

/// PROT-19, PROT-06: мосту не хватало напряжения ещё в прошлой поездке. Зажигание включили и в том же цикле запросили калибровку.
/// Прежнее состояние моста неисправностью не считают.
#[test]
fn old_bridge_status_with_ignition_and_calibration() {
    let mut bike = Bike::parked();
    bike.inputs.bridge_status = BridgeStatus::Undervoltage;
    bike.inputs.ignition_on = true;
    bike.inputs.start_kind = StartKind::Ignition;
    bike.command(HumanCommand::CalibrateThrottle);
    bike.inputs.start_kind = StartKind::None;
    for _ in 0..100 {
        assert_eq!(bike.codes(), vec![]);
        bike.tick();
    }
}
