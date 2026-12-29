//! Записи о неисправностях поездки: одна на код, числа от первого раза (STOR-08, STOR-10, STOR-13, STOR-19).
use super::*;
use crate::safety::fault_records::FaultRecord;

fn record(bike: &Bike, code: u8) -> FaultRecord {
    *bike.controller.fault_records().iter().find(|record| record.code == code).unwrap()
}

/// Мост пять раз сообщил о низком напряжении. Запись одна, повторов пять, числа и время от первого раза.
#[test]
fn repeats_are_counted_in_one_record() {
    let mut bike = Bike::riding_at(20.0);
    let ride_ms = bike.time_ms;
    for time in 0..5u8 {
        bike.inputs.supply_v = 9.0 - f32::from(time);
        bike.inputs.bridge_status = BridgeStatus::Undervoltage;
        bike.run(10); // держится десять циклов: это всё ещё один раз
        bike.inputs.bridge_status = BridgeStatus::Ok;
        bike.run(10);
    }
    let found = record(&bike, 46);
    assert_eq!(bike.controller.fault_records().iter().count(), 1);
    assert_eq!((found.repeats, found.measured, found.start_kind), (5, Some(9.0), StartKind::Ignition));
    // модель стояла 5 циклов до включения зажигания, а в самом цикле включения время равно нулю
    assert_eq!(found.time_ms, ride_ms + 1 - 6);
    assert!((found.grip_pct.unwrap() - 20.0).abs() < 0.1 && (found.position_pct.unwrap() - 20.0).abs() < 1.0);
    assert_eq!(found.engine_rpm, 3000.0);
}

/// Новое включение зажигания: записи прежней поездки не остаются, время идёт заново.
#[test]
fn new_ride_starts_empty() {
    let mut bike = Bike::riding();
    bike.inputs.reset_count = 6;
    bike.run(10);
    assert_eq!(record(&bike, 62).repeats, 1);
    (bike.inputs.reset_count, bike.inputs.engine_rpm) = (0, 0.0);
    bike.key_on();
    assert_eq!(bike.controller.fault_records().iter().count(), 0);
    bike.inputs.reset_count = 6;
    bike.tick();
    assert_eq!(record(&bike, 62).time_ms, 1);
}

/// Процессор запущен, а зажигание ещё не включали. Поездки нет, записывать некуда. Потом код записан сразу.
#[test]
fn nothing_is_recorded_before_the_first_start() {
    let mut bike = Bike::parked();
    bike.inputs.throttle_profile_status = ProfileStatus::Missing;
    bike.run(50);
    assert_eq!((bike.codes(), bike.controller.fault_records().iter().count()), (vec![51], 0));
    bike.key_on();
    assert_eq!((record(&bike, 51).time_ms, record(&bike, 51).detail), (0, 1));
}

/// Сброс в пути. Записи вернули, время продолжается, а новые помечены сбросом.
#[test]
fn records_survive_a_reset() {
    let mut bike = Bike::riding_at(20.0);
    bike.inputs.ecu_age_ms = 501;
    bike.tick();
    bike.inputs.ecu_age_ms = 0;
    bike.run(100);
    let (before, saved) = (record(&bike, 71), bike.controller.fault_records().clone());
    let state = bike.controller.retained();
    bike.controller = Controller::new(Some(&state));
    bike.controller.restore_fault_records(saved);
    bike.start(StartKind::Reset);
    assert_eq!(record(&bike, 71), before);
    let reset = record(&bike, 61);
    assert_eq!((reset.start_kind, reset.time_ms), (StartKind::Reset, before.time_ms + 101));
    // код 71 появился снова: повтор той же записи, а не новая
    bike.inputs.ecu_age_ms = 501;
    bike.tick();
    assert_eq!(record(&bike, 71), FaultRecord { repeats: 2, ..before });
}

/// Калибровка снимает закреплённый уровень, но поездка та же, и записи остаются (PROT-06).
#[test]
fn calibration_keeps_the_records() {
    let mut bike = Bike::parked();
    bike.key_on_and_wake();
    bike.inputs.reset_count = 6;
    bike.tick();
    bike.inputs.reset_count = 0;
    bike.command(HumanCommand::CalibrateGrip);
    bike.run(10);
    assert_eq!((bike.last.mode, record(&bike, 62).repeats), (Mode::GripCalibration, 1));
}
