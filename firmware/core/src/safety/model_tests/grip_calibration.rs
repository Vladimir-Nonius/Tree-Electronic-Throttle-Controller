//! Калибровка ручки газа: человек открывает и отпускает ручку, датчики шумят (`docs/calibration.ru.md`, «Калибровка ручки газа»).
use super::*;

const ACCEPTED: CalibrationStatus = CalibrationStatus::Accepted;

fn rejected(status: CalibrationStatus) -> Rejection {
    match status {
        CalibrationStatus::Rejected(rejection) => rejection,
        other => panic!("{other:?}"),
    }
}

/// Стоящий мотоцикл с шумящими датчиками. Человек запустил калибровку ручки. Датчик 2 убывает, и ход у него больше.
fn calibrating() -> Bike {
    let mut bike = Bike::parked();
    bike.noise_raw = 10.0;
    bike.grip_ends = [ENDS_1, SensorEnds { closed_raw: 62_000, open_raw: 8_000 }];
    bike.key_on_and_wake();
    bike.command(HumanCommand::CalibrateGrip);
    assert_eq!(bike.last.calibration_status, CalibrationStatus::Running { step: 1 });
    bike
}

/// Человек выполняет этапы, пока калибровка не закончится. `hand`: где он держит ручку, % хода, по номеру этапа и времени в нём.
/// Быстрее 1 % за цикл рука не движется. Ответ: чем закончилось, паспорт и сколько мс длился каждый этап.
fn finish(
    bike: &mut Bike,
    mut hand: impl FnMut(&mut Bike, u8, u32) -> f32,
) -> (CalibrationStatus, Option<GripProfile>, Vec<u32>) {
    let mut stages_ms = vec![0];
    for _ in 0..=60_001 {
        let CalibrationStatus::Running { step } = bike.last.calibration_status else {
            assert_eq!(bike.last.mode, Mode::GripCalibration);
            return (bike.last.calibration_status, bike.last.new_grip_profile, stages_ms);
        };
        assert!(usize::from(step) == stages_ms.len() || usize::from(step) == stages_ms.len() + 1, "этап {step}");
        stages_ms.resize(step.into(), 0);
        let stage_ms = stages_ms.last_mut().unwrap();
        *stage_ms += 1;
        let target = hand(bike, step, *stage_ms);
        bike.grip += (target - bike.grip).clamp(-1.0, 1.0);
        bike.tick();
        assert_eq!((bike.last.bridge_command.is_on(), bike.last.motor_voltage_request_v), (false, 0.0)); // GCAL-01
        assert!(bike.last.new_grip_profile.is_none() || bike.last.calibration_status == ACCEPTED);
    }
    panic!("калибровка не закончилась: {:?}", bike.last);
}

/// На этапах 2 и 4 ручка открыта, на 1 и 3 отпущена.
fn open_twice(stage: u8, open_pct: f32) -> f32 {
    if stage.is_multiple_of(2) { open_pct } else { 0.0 }
}

/// Калибровка уже запущена, человек дважды открывает ручку до упора. Ответ: новый паспорт.
pub fn open_grip_twice(bike: &mut Bike) -> Option<GripProfile> {
    finish(bike, |_, stage, _| open_twice(stage, 100.0)).1
}

/// GCAL-01, GCAL-02, GCAL-04, GCAL-07. Четыре этапа по порядку, показания на упорах до 5 единиц из 65 535. Основным стал датчик 2:
/// шумят датчики одинаково, а ход у него в полтора раза больше. Прежний паспорт не нужен, напряжение сети тоже. На этапах 1, 2
/// и 4 ручку держат секунду, а этап 3 заканчивается первым же средним за 100 мс после того, как её отпустили.
#[test]
fn two_openings_give_the_profile() {
    let mut bike = calibrating();
    bike.inputs.supply_v = 5.0;
    (bike.inputs.grip_profile, bike.inputs.grip_profile_status) = (None, ProfileStatus::Missing);
    let (status, profile, stages_ms) = finish(&mut bike, |_, stage, _| open_twice(stage, 100.0));
    assert_eq!((status, stages_ms.len()), (ACCEPTED, 4));
    assert!(stages_ms[2] <= 301 && [0, 1, 3].iter().all(|stage| (1000..=1210).contains(&stages_ms[*stage])), "{stages_ms:?}");
    let profile = profile.unwrap();
    for (measured, real) in [(profile.sensor_1, bike.grip_ends[0]), (profile.sensor_2, bike.grip_ends[1])] {
        assert!(
            measured.closed_raw.abs_diff(real.closed_raw) <= 5 && measured.open_raw.abs_diff(real.open_raw) <= 5,
            "{measured:?}"
        );
    }
    assert_eq!(profile.main_sensor, 2);
    // «принята» действует один цикл, затем управление ждёт старта
    bike.tick();
    assert_eq!(
        (bike.last.mode, bike.last.calibration_status, bike.last.new_grip_profile),
        (Mode::Off, CalibrationStatus::None, None)
    );
}

/// GCAL-02, GCAL-06. Пока ручка движется или остановилась ненадолго, калибровка ждёт. Человек 0,6 с держит ручку на 60 %, затем
/// десять секунд открывает её до упора. За секунду ручка может сдвинуться на 2 % хода, при такой скорости это последние полсекунды
/// движения. Поэтому этап заканчивается через 0,5–0,7 с после остановки, а «открыто» получается не дальше 0,3 % от упора.
#[test]
fn moving_grip_is_not_averaged() {
    let mut bike = calibrating();
    let (status, profile, stages_ms) = finish(&mut bike, |_, stage, ms| match (stage, ms) {
        (2, 0..660) => 60.0,
        (2, _) => (60.0 + 0.004 * (ms - 660) as f32).min(100.0),
        _ => open_twice(stage, 100.0),
    });
    assert_eq!(status, ACCEPTED);
    let open_pct = ENDS_1.position_pct(profile.unwrap().sensor_1.open_raw.into());
    assert!((99.7..=100.0).contains(&open_pct), "{open_pct}");
    let still_ms = stages_ms[1] - 10_660;
    assert!((500..=700).contains(&still_ms), "{still_ms}");
}

/// На записи рука, прижатая к упору, гуляет на 0,5–0,8 % хода. Это ещё неподвижная ручка.
#[test]
fn trembling_hand_is_accepted() {
    for tremble_pct in [0.5, 0.8] {
        let mut bike = calibrating();
        let hand = |bike: &mut Bike, stage: u8, _| {
            let (slow, fast) = (bike.time_ms as f32 / 480.0, bike.time_ms as f32 / 21.0);
            open_twice(stage, 100.0 - tremble_pct * (0.5 + 0.35 * slow.sin() + 0.15 * fast.sin()))
        };
        let (status, profile, _) = finish(&mut bike, hand);
        assert_eq!(status, ACCEPTED, "{tremble_pct}");
        let open_pct = ENDS_1.position_pct(profile.unwrap().sensor_1.open_raw.into());
        assert!((open_pct - (100.0 - tremble_pct / 2.0)).abs() < 0.3, "{tremble_pct}: {open_pct}");
    }
}

/// GCAL-05. Второй раз открыли до 97,9 %: разница 2,1 от хода 98,95, это 2,12 %. До 98,2 % можно: 1,8 от 99,1 это 1,82 %, а в
/// паспорт идёт среднее, 99,1 %.
#[test]
fn openings_must_match() {
    let second_opening = |open_pct: f32| {
        let hand = move |_: &mut Bike, stage: u8, _| if stage == 4 { open_pct } else { open_twice(stage, 100.0) };
        finish(&mut calibrating(), hand)
    };
    let rejection = rejected(second_opening(97.9).0);
    assert_eq!((rejection.reason, rejection.limit), (CalibrationReason::GripOpeningsDiffer, 2.0));
    assert!((rejection.measured - 2.122).abs() < 0.05, "{rejection:?}");
    let (status, profile, _) = second_opening(98.2);
    let open_pct = ENDS_1.position_pct(profile.unwrap().sensor_1.open_raw.into());
    assert!(status == ACCEPTED && (open_pct - 99.1).abs() < 0.03, "{status:?} {open_pct}");
}

/// GCAL-03. На этапе 2 или 4 датчик 1 показал только пятую часть хода, 34 000 / 65 535 · 0,2 = 0,1038 шкалы, или датчик 2 седьмую,
/// 54 000 / 65 535 · 0,15 = 0,1236. Нужно 0,15. Мало изменились оба: ручку просто не открыли, калибровка ждёт, пока не выйдет
/// время (CAL-14).
#[test]
fn sensor_that_hardly_moves() {
    for (bad_stage, sensor, weak, share) in [(2, 0, 0.2, 0.1038), (4, 0, 0.2, 0.1038), (2, 1, 0.15, 0.1236), (4, 1, 0.15, 0.1236)]
    {
        let mut bike = calibrating();
        let (status, profile, _) = finish(&mut bike, |bike, stage, _| {
            bike.grip_sensors[sensor] = if stage == bad_stage { Broken::Weak(weak) } else { Broken::No };
            open_twice(stage, 100.0)
        });
        let rejection = rejected(status);
        assert_eq!((rejection.reason, rejection.limit), (CalibrationReason::SensorTravelSmall, 0.15));
        assert!((rejection.measured - share).abs() < 0.001 && profile.is_none(), "{rejection:?}");
    }
    let (status, _, _) = finish(&mut calibrating(), |_, stage, _| open_twice(stage, 15.0));
    let time_is_up = Rejection { reason: CalibrationReason::TimeIsUp, measured: 60_001.0, limit: 60_000.0 };
    assert_eq!(status, CalibrationStatus::Rejected(time_is_up));
}

/// GCAL-03. Обрыв или замыкание на любом этапе: результат не принимают сразу.
#[test]
fn sensor_out_of_range() {
    for (broken, share, limit) in [(Broken::Open, 0.0, 0.02), (Broken::Short, 0.999_8, 0.98)] {
        for bad_stage in 1..=4 {
            let mut bike = calibrating();
            let (status, _, stages_ms) = finish(&mut bike, |bike, stage, ms| {
                bike.grip_sensors[usize::from(stage % 2)] = if (stage, ms) == (bad_stage, 40) { broken } else { Broken::No };
                open_twice(stage, 100.0)
            });
            let rejection = rejected(status);
            assert_eq!((rejection.reason, rejection.limit), (CalibrationReason::SensorOutOfRange, limit));
            assert!((rejection.measured - share).abs() < 1e-3, "{rejection:?}");
            assert_eq!((stages_ms.len(), stages_ms.last()), (usize::from(bad_stage), Some(&40)));
        }
    }
}

/// Человек начал с приоткрытой ручки, на 30 %. Отпущенная до конца, она уходит от «отпущена» дальше на 30 % шкалы, поэтому
/// вернуться не может. Неверный паспорт не появится: время выйдет.
#[test]
fn start_with_an_open_grip() {
    let mut bike = calibrating();
    bike.grip = 30.0;
    let (status, profile, stages_ms) = finish(&mut bike, |_, stage, _| if stage == 1 { 30.0 } else { open_twice(stage, 100.0) });
    assert_eq!((rejected(status).reason, profile, stages_ms.len()), (CalibrationReason::TimeIsUp, None, 3));
}

/// Этап 3: «отпущена» с допуском 5 % хода, и вернуться обязаны оба датчика. Один застрял: калибровка ждёт.
#[test]
fn released_within_tolerance() {
    for (left_pct, stuck_sensor, stages) in [(4.8, None, 4), (5.3, None, 3), (0.0, Some(0), 3), (0.0, Some(1), 3)] {
        let mut bike = calibrating();
        let (_, _, stages_ms) = finish(&mut bike, |bike, stage, _| {
            if let Some(sensor) = stuck_sensor {
                bike.grip_sensors[sensor] = if stage == 3 { Broken::Stuck(100.0) } else { Broken::No };
            }
            if stage == 3 { left_pct } else { open_twice(stage, 100.0) }
        });
        assert_eq!(stages_ms.len(), stages, "{left_pct} {stuck_sensor:?}");
    }
}

/// CAL-16, код 14: питание датчика ручки пропало. Защита ждёт 10 мс, затем результат не принимают.
#[test]
fn sensor_supply_lost() {
    let mut bike = calibrating();
    let (status, _, stages_ms) = finish(&mut bike, |bike, stage, _| {
        if stage == 2 {
            bike.inputs.grip_supply_1_v = 4.4;
        }
        open_twice(stage, 100.0)
    });
    let rejection = Rejection { reason: CalibrationReason::FaultFound, measured: 14.0, limit: 0.0 };
    assert_eq!((status, stages_ms.len()), (CalibrationStatus::Rejected(rejection), 2));
    assert!((10..15).contains(&stages_ms[1]), "{stages_ms:?}");
}

/// MEAS-02. Питание 4,8 В уменьшает показания датчиков, а паспорт получается тот же, что и при 5,0 В.
#[test]
fn profile_does_not_depend_on_the_supply() {
    let mut bike = calibrating();
    (bike.inputs.grip_supply_1_v, bike.inputs.grip_supply_2_v) = (4.8, 5.2);
    let (_, profile, _) = finish(&mut bike, |_, stage, _| open_twice(stage, 100.0));
    let profile = profile.unwrap();
    for (measured, real) in [(profile.sensor_1, bike.grip_ends[0]), (profile.sensor_2, bike.grip_ends[1])] {
        assert!(
            measured.closed_raw.abs_diff(real.closed_raw) <= 5 && measured.open_raw.abs_diff(real.open_raw) <= 5,
            "{measured:?}"
        );
    }
}

/// Калибровку прервали на этапе 3 и запустили снова: она начинает с этапа 1 и ничего не помнит. Ручка теперь другая.
#[test]
fn second_calibration_starts_again() {
    let mut bike = calibrating();
    bike.run(1100);
    bike.grip = 100.0;
    bike.wait(1300, |bike| bike.last.calibration_status == CalibrationStatus::Running { step: 3 });
    bike.command(HumanCommand::Stop);
    (bike.grip, bike.grip_ends) = (0.0, [ENDS_2, ENDS_1]);
    bike.command(HumanCommand::CalibrateGrip);
    let (_, profile, stages_ms) = finish(&mut bike, |_, stage, _| open_twice(stage, 100.0));
    assert!(stages_ms[0] >= 999, "{stages_ms:?}");
    assert!(profile.unwrap().sensor_1.closed_raw.abs_diff(ENDS_2.closed_raw) <= 5, "{profile:?}");
}

/// CAL-10, CAL-15. Появились обороты или замолчал ЭБУ: причину называет выбор режима. Остановил человек: причины нет.
#[test]
fn calibration_is_interrupted() {
    let interrupted = |change: fn(&mut Bike)| {
        let mut bike = calibrating();
        bike.run(500);
        change(&mut bike);
        bike.tick();
        let first = bike.last.calibration_status;
        bike.inputs.engine_rpm = 0.0;
        bike.inputs.ecu_age_ms = 0;
        bike.run(10);
        assert_eq!((bike.last.mode, bike.last.calibration_status), (Mode::Off, CalibrationStatus::None));
        first
    };
    let engine_turns =
        |measured| CalibrationStatus::Rejected(Rejection { reason: CalibrationReason::EngineTurns, measured, limit: 50.0 });
    assert_eq!(interrupted(|bike| bike.inputs.engine_rpm = 80.0), engine_turns(80.0));
    let engine_unknown = Rejection { reason: CalibrationReason::EngineUnknown, measured: 0.0, limit: 0.0 };
    assert_eq!(interrupted(|bike| bike.inputs.ecu_age_ms = 501), CalibrationStatus::Rejected(engine_unknown));
    assert_eq!(interrupted(|bike| bike.inputs.human_command = HumanCommand::Stop), CalibrationStatus::None);
}
