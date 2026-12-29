//! Повтор: чистый контроллер получает входы из записи прогона и отвечает то же самое (IND-11).
//!
//! Входы берут из кадров, которые увидел компьютер, поэтому забытый в записи вход здесь виден сразу.
use super::bench::{Board, calibrated};
use super::*;
use crate::safety::recording::{grip_profile, inputs, throttle_profile};

impl Board {
    /// Случайная поездка: рука, движение от компьютера, помехи, поломки. Ответ: все решения контроллера.
    fn random_ride(&mut self, time_ms: u32) -> Vec<String> {
        let mut decisions = vec![];
        for _ in 0..time_ms {
            let bike = &mut self.bike;
            if bike.dice.next(250) == 0 {
                bike.grip = bike.dice.percent();
            }
            if bike.dice.next(700) == 0 {
                let kinds =
                    [Broken::No, Broken::Open, Broken::Offset(7.0), Broken::Stuck(30.0), Broken::Blinking, Broken::Weak(0.8)];
                let (which, how) = (bike.dice.next(4) as usize, kinds[bike.dice.next(6) as usize]);
                if which < 2 { bike.throttle_sensors[which] = how } else { bike.grip_sensors[which - 2] = how }
            }
            if bike.dice.next(900) == 0 {
                bike.jammed = !bike.jammed && bike.dice.next(3) == 0;
                bike.inputs.supply_v = [13.0, 9.0, 5.0, 14.4][bike.dice.next(4) as usize];
                bike.inputs.engine_rpm = [0.0, 0.0, 3000.0][bike.dice.next(3) as usize];
                bike.inputs.ecu_age_ms = [0, 0, 0, 900][bike.dice.next(4) as usize];
                bike.inputs.reset_count = [0, 0, 7][bike.dice.next(3) as usize];
            }
            if bike.dice.next(300) == 0 {
                self.computer.motion(0, &vec![bike.dice.percent(); 220]);
            }
            if bike.dice.next(1500) == 0 {
                self.computer.command(1 + bike.dice.next(3) as u8);
            }
            self.run(1);
            decisions.push(self.decisions());
        }
        decisions
    }

    fn decisions(&self) -> String {
        decisions(&self.bike.last)
    }
}

/// Все решения, кроме номера цикла и ответа watchdog, который из него вычисляют: у повтора номера свои.
fn decisions(outputs: &Outputs) -> String {
    let all = format!("{outputs:?}");
    let (first, rest) = all.split_once("monitor_answer: ").unwrap();
    [first.split_once(", ").unwrap().1, rest.split_once(", ").unwrap().1].concat()
}

/// IND-11. Запись начинается с включения зажигания. Прошлая поездка и прошлые калибровки на повтор не влияют.
#[test]
fn replay_from_the_recording_is_exact() {
    let chip = calibrated();
    for ride in 0..25 {
        let mut board = Board::power_on(chip.clone());
        board.computer.connected = true;
        board.computer.command(4);
        board.bike.dice = Dice(97 + ride);
        board.bike.noise_raw = 12.0;
        board.press_key();
        board.random_ride(5000);
        (board.bike.throttle_sensors, board.bike.grip_sensors, board.bike.jammed) = ([Broken::No; 2], [Broken::No; 2], false);
        if board.bike.last.mode != Mode::Off {
            board.press_key();
        }
        board.computer.cycles.clear();
        board.press_key();
        let mut expected = vec![board.decisions()];
        // паспорт передают сразу за строкой, в которой включили зажигание
        expected.extend(board.random_ride(4));
        let throttle_profile = throttle_profile(board.computer.last('T'));
        let grip_profile = grip_profile(board.computer.last('G'));
        expected.extend(board.random_ride(6000));
        assert_eq!(board.computer.cycles.len(), expected.len(), "строка на каждый цикл");
        let mut controller = Controller::new(None);
        for (at, (row, expected)) in board.computer.cycles.iter().zip(&expected).enumerate() {
            controller.note_comm_status(CommStatus { usb_lost: row.whole("comm_status.usb_lost") == 1 });
            let outputs = controller.step(&inputs(row, &throttle_profile, Some(grip_profile)));
            assert_eq!(&decisions(&outputs), expected, "поездка {ride}, цикл {at}");
            let same = |told: f32, decided: Option<f32>| told.to_bits() == decided.unwrap_or(f32::NAN).to_bits();
            assert!(same(row.number("bridge_command"), outputs.bridge_command.motor_voltage_v()));
            assert!(same(row.number("position_pct"), outputs.position_pct));
            assert!(same(row.number("setpoint_pct"), Some(outputs.setpoint_pct)));
            let told = ["mode", "reaction_level", "fault_codes", "calibration_status.step", "rpm_limit_request"]
                .map(|name| row.whole(name));
            let decided = [
                outputs.mode as u128,
                outputs.reaction_level.into(),
                outputs.fault_codes.bits(),
                outputs.calibration_status.step().into(),
                outputs.rpm_limit_request.into(),
            ];
            assert_eq!(told, decided);
        }
    }
}
