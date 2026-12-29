//! Стенд: почему процессор запустился и что происходит в каждом цикле (`docs/bench.ru.md`).
//!
//! Программа платы передаёт сюда показания и подаёт команду на мост. Всё остальное, что можно сделать без регистров, делает
//! этот файл. Им же пользуются проверки на компьютере, поэтому порядок вызовов у платы и у проверок один.
use super::kept::{Kept, Ride};
use crate::safety::communication::bench_commands::BenchCommands;
use crate::safety::communication::{Communication, Facts, Link};
use crate::safety::fault_records::FaultRecords;
use crate::safety::limits::{BENCH_SUPPLY_V, SENSOR_SUPPLY_NOMINAL_V};
use crate::safety::protection::{BridgeCommand, monitor_answer};
use crate::safety::storage::{Memory, NO_THROTTLE_PROFILE, Storage};
use crate::safety::{
    BridgeStatus, Controller, HumanCommand, Inputs, Mode, Outputs, ProfileStatus, SelfTestStatus, StartKind, ThrottleProfile,
    flow_mark,
};

/// Вопросов аппаратного контроля столько же, сколько у TLF35585 новой платы.
const QUESTIONS: u8 = 16;

/// Входы цикла вместо того, чего на стенде нет (договор, «Что действует на стенде»). Показания подставляет программа платы,
/// события, команды и паспорта [`Bench::cycle`].
pub const BENCH_INPUTS: Inputs<'static> = Inputs {
    throttle_raw_1: 0,
    throttle_raw_2: 0,
    grip_raw_1: 0,
    grip_raw_2: 0,
    throttle_supply_v: SENSOR_SUPPLY_NOMINAL_V,
    grip_supply_1_v: SENSOR_SUPPLY_NOMINAL_V,
    grip_supply_2_v: SENSOR_SUPPLY_NOMINAL_V,
    supply_v: BENCH_SUPPLY_V,
    bridge_status: BridgeStatus::Ok,
    engine_rpm: 0.0,
    ecu_age_ms: 0,
    add_request_pct: 0.0,
    start_kind: StartKind::None,
    ignition_on: false,
    human_command: HumanCommand::None,
    computer_request_pct: None,
    throttle_profile: &NO_THROTTLE_PROFILE,
    grip_profile: None,
    throttle_profile_status: ProfileStatus::Missing,
    grip_profile_status: ProfileStatus::Missing,
    reset_count: 0,
    cycle_late_count: 0,
    self_test_status: SelfTestStatus::Ok,
    monitor_question: 0,
};

/// Что аппаратура сообщает к началу цикла.
#[derive(Clone, Copy, Debug)]
pub struct Sensed<'a> {
    pub inputs: Inputs<'a>,
    pub key_pressed: bool,
    /// Сколько длились вычисления прошлого цикла и на сколько позже срока начался этот.
    pub cycle_time_us: u16,
    pub cycle_jitter_us: u16,
}

#[derive(Debug)]
pub struct Bench {
    storage: Storage,
    commands: BenchCommands,
    communication: Communication,
    ride: Ride,
    /// Событие, о котором узнает ближайший цикл (STRT-01).
    start_kind: StartKind,
    /// Режим прошлого цикла.
    mode: Mode,
    /// Паспорт этой поездки. Копия: пока идёт цикл, хранение может записывать новый.
    throttle_profile: ThrottleProfile,
    monitor_question: u8,
}

impl Bench {
    /// Процессор запустился. `by_itself`: его сбросил watchdog или сама программа, а не человек и не питание.
    ///
    /// Контроллер создают сразу там, где он останется: он занимает 25 КБ, и лишняя копия не поместилась бы в стек платы.
    pub fn start(
        program_version: &'static str,
        program_checksum: u32,
        by_itself: bool,
        memory: &mut impl Memory,
        kept: &mut Kept,
        controller: &mut Option<Controller>,
    ) -> Self {
        let interrupted = if by_itself { kept.interrupted_ride(program_checksum) } else { None };
        let mut storage = Storage::read(memory);
        let controller = controller.insert(Controller::new(interrupted.map(|(_, state)| state)));
        let mut ride = interrupted.map_or(Ride::new(program_checksum), |(ride, _)| ride);
        if ride.ignition_on {
            ride.note_reset();
            controller.restore_fault_records(storage.recover_records(kept.records()));
        } else {
            storage.put_in_order(memory);
            kept.forget();
        }
        Self {
            throttle_profile: *storage.throttle_profile(),
            storage,
            commands: BenchCommands::new(ride.ignition_on),
            communication: Communication::new(program_version),
            start_kind: if ride.ignition_on { StartKind::Reset } else { StartKind::None },
            ride,
            mode: Mode::Off,
            monitor_question: 0,
        }
    }

    /// Один цикл. `command_bridge` подаёт команду на мост: до хранения и связи.
    pub fn cycle(
        &mut self,
        controller: &mut Controller,
        sensed: &Sensed,
        memory: &mut impl Memory,
        kept: &mut Kept,
        link: &mut impl Link,
        command_bridge: impl FnOnce(&BridgeCommand),
    ) -> Outputs {
        while let Some(frame) = link.receive() {
            if let Some(request) = self.commands.receive(&frame, self.mode) {
                self.communication.asked(request);
            }
        }
        let mut start_kind = core::mem::replace(&mut self.start_kind, StartKind::None);
        if sensed.key_pressed && self.commands.key_pressed(self.mode) == StartKind::Ignition {
            start_kind = StartKind::Ignition;
            self.storage.begin_ride();
            self.throttle_profile = *self.storage.throttle_profile();
        }
        self.ride.tick();
        self.ride.ignition_on = self.commands.ignition_on();
        self.monitor_question = self.monitor_question.wrapping_add(1) % QUESTIONS;
        let inputs = Inputs {
            start_kind,
            ignition_on: self.ride.ignition_on,
            human_command: self.commands.human_command(),
            computer_request_pct: self.commands.computer_request_pct(self.mode),
            throttle_profile: &self.throttle_profile,
            grip_profile: self.storage.grip_profile(),
            throttle_profile_status: self.storage.throttle_profile_status(),
            grip_profile_status: self.storage.grip_profile_status(),
            reset_count: self.ride.reset_count(),
            monitor_question: self.monitor_question,
            ..sensed.inputs
        };
        let outputs = controller.step(&inputs);
        command_bridge(&outputs.bridge_command);
        self.mode = outputs.mode;
        let fault_records = controller.fault_records();
        self.storage.step(memory, &outputs, fault_records, inputs.ignition_on);
        if let Some((row, record)) = self.storage.record_to_keep(fault_records) {
            kept.save_record(row, record);
        }
        kept.save_ride(&self.ride, &controller.retained());
        let facts = Facts {
            inputs: &inputs,
            outputs: &outputs,
            fault_records,
            ignition_number: self.storage.ignition_number(),
            all_saved: self.all_saved(fault_records),
            cycle_time_us: sensed.cycle_time_us,
            cycle_jitter_us: sensed.cycle_jitter_us,
        };
        let comm_status = self.communication.step(&facts, |index| self.storage.saved_fault(memory, index), link);
        controller.note_comm_status(comm_status);
        outputs
    }

    /// Всё, что нужно сохранить, записано и прочитано обратно (IND-10).
    pub fn all_saved(&self, fault_records: &FaultRecords) -> bool {
        self.storage.all_saved(fault_records, self.ride.ignition_on)
    }

    /// Светодиод платы.
    pub fn led_on(&self) -> bool {
        self.communication.led_on()
    }

    /// Верно ли защита ответила на вопрос этого цикла. Только тогда watchdog перезапускают (CPU-08).
    pub fn answer_is_right(&self, outputs: &Outputs) -> bool {
        let marks = [1, 2, 3].map(|function| flow_mark(outputs.cycle, function));
        outputs.monitor_answer == Some(monitor_answer(self.monitor_question, marks))
    }

    /// Компьютер просит остановить программу: так проверяют watchdog.
    pub fn program_must_stop(&self) -> bool {
        self.commands.program_must_stop()
    }

    pub fn storage(&self) -> &Storage {
        &self.storage
    }
}
