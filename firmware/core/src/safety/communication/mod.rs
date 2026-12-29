//! Индикация и связь: кто должен знать, что происходит (`docs/communication.ru.md`).
//!
//! На движение заслонки функция не влияет. Вызывает её слой платы, когда команда мосту уже выполнена. Контроллер передаёт
//! только числа, слова к ним подбирает программа на компьютере.
//!
//! | файл | дело |
//! |---|---|
//! | этот | что передать в этом цикле, светодиод, состояние линий |
//! | `composition` | какие графы в каком кадре |
//! | `frame` | кадр в байтах, контрольная сумма |
//! | `bench_commands` | кнопка KEY и команды компьютера |
//! | `computer_motion` | движение по команде компьютера |
pub mod bench_commands;
pub mod composition;
mod computer_motion;
pub mod frame;

use super::fault_records::{FaultRecord, FaultRecords};
use super::faults::{FAULT_COUNT, Fault, LinkFault};
use super::limits::MORSE_DOT_MS;
use super::retained::Writer;
use super::{CalibrationStatus, CommStatus, Inputs, Mode, Outputs, Rejection, StartKind};
use bench_commands::ReadRequest;
use composition::{COMPOSITION, write_calibration_result, write_cycle, write_fault, write_grip_profile, write_throttle_profile};
use frame::{FRAME_BYTES, Frame, Sign};

/// Всё, что известно о цикле, когда он закончился.
#[derive(Clone, Copy, Debug)]
pub struct Facts<'a> {
    pub inputs: &'a Inputs<'a>,
    pub outputs: &'a Outputs,
    pub fault_records: &'a FaultRecords,
    pub ignition_number: u32,
    /// Всё, что нужно сохранить, записано и прочитано обратно.
    pub all_saved: bool,
    /// Сколько длились вычисления прошлого цикла и на сколько позже срока начался этот.
    pub cycle_time_us: u16,
    pub cycle_jitter_us: u16,
}

/// Что нужно от платы: две очереди кадров, к компьютеру и от него.
pub trait Link {
    /// Программа на компьютере открыла порт.
    fn connected(&self) -> bool;
    /// Поставить кадр в очередь, не ждать. Ответ: поместился ли.
    fn send(&mut self, frame: &Frame) -> bool;
    /// Следующий кадр от компьютера, если он пришёл.
    fn receive(&mut self) -> Option<Frame>;
}

/// Данные длиннее кадра передают частями: номер части, сколько их всего, затем сами данные.
const PART_BYTES: usize = FRAME_BYTES - 3;
/// Наибольший паспорт, байт. Размер проверяет тест.
const PROFILE_BYTES: usize = 280;

/// Сигнал SOS, один знак длится одну точку. Тире втрое длиннее точки, между буквами три паузы, в конце семь.
const SOS: &[u8; SOS_DOTS] = b"#_#_#___###_###_###___#_#_#_______";
const SOS_DOTS: usize = 34;

#[derive(Debug)]
pub struct Communication {
    /// Версия программы: ею подписана каждая запись.
    program_version: &'static str,
    /// Состояние линий в прошлом цикле: в этом его учла защита.
    comm_status: CommStatus,
    led_on: bool,
    /// Какую часть состава передать следующей. `None`: состав не просили.
    next_composition_part: Option<usize>,
    /// Сколько повторов каждой неисправности компьютер уже знает, по строкам таблицы. Ноль: о неисправности он не знает.
    told_repeats: [u16; FAULT_COUNT],
    /// Результат калибровки, который ещё не поместился в очередь: режим и причина отказа.
    untold_result: Option<(Mode, Option<Rejection>)>,
    /// Какую запись журнала передать следующей: 0 это последняя. `None`: журнал не просили.
    next_saved_fault: Option<usize>,
}

impl Communication {
    pub const fn new(program_version: &'static str) -> Self {
        Self {
            program_version,
            comm_status: CommStatus { usb_lost: false },
            led_on: false,
            next_composition_part: None,
            told_repeats: [0; FAULT_COUNT],
            untold_result: None,
            next_saved_fault: None,
        }
    }

    /// Компьютер просит прочитать (IND-16).
    pub fn asked(&mut self, request: ReadRequest) {
        match request {
            ReadRequest::Everything => self.next_composition_part = Some(0),
            ReadRequest::FaultLog => self.next_saved_fault = Some(0),
        }
    }

    /// Один цикл. `saved_fault` читает запись журнала неисправностей контроллера, как `Storage::saved_fault`.
    ///
    /// Цикл никого не ждёт: что не поместилось в очередь, то потеряно или повторится в следующем цикле (IND-02).
    pub fn step(
        &mut self,
        facts: &Facts,
        saved_fault: impl Fn(usize) -> Option<Option<(u32, FaultRecord)>>,
        link: &mut impl Link,
    ) -> CommStatus {
        if facts.inputs.start_kind == StartKind::Ignition {
            self.told_repeats = [0; FAULT_COUNT];
        }
        self.untold_result = calibration_result(facts.outputs).or(self.untold_result);
        let usb_lost = link.connected() && !self.tell(facts, saved_fault, link);
        self.comm_status = CommStatus { usb_lost };
        self.led_on = led_on(facts.outputs);
        self.comm_status
    }

    /// Светодиод платы: горит, пока мост включён, а при ошибке USB передаёт SOS (IND-06, IND-17).
    pub fn led_on(&self) -> bool {
        self.led_on
    }

    /// Рассказать компьютеру об этом цикле (IND-07). Ответ: поместилась ли строка цикла.
    fn tell(
        &mut self,
        facts: &Facts,
        saved_fault: impl Fn(usize) -> Option<Option<(u32, FaultRecord)>>,
        link: &mut impl Link,
    ) -> bool {
        let row_fits = link.send(&Frame::new(Sign::Cycle as u8, |to| write_cycle(to, facts, self.comm_status)));
        let composition_told = self.tell_composition(link);
        if composition_told {
            self.told_repeats = [0; FAULT_COUNT]; // раньше компьютер прочесть неисправность не мог
        }
        if composition_told || facts.inputs.start_kind == StartKind::Ignition {
            send_profile(link, Sign::ThrottleProfile, |to| write_throttle_profile(to, facts.inputs.throttle_profile));
            if let Some(profile) = &facts.inputs.grip_profile {
                send_profile(link, Sign::GripProfile, |to| write_grip_profile(to, profile));
            }
        }
        self.tell_calibration_result(facts.outputs, link);
        self.tell_new_fault(facts, link);
        self.tell_saved_fault(saved_fault, link);
        row_fits
    }

    /// Состав кадров, одна часть за цикл. Не поместилась: ещё раз в следующем. Ответ: передана последняя часть.
    fn tell_composition(&mut self, link: &mut impl Link) -> bool {
        let Some(number) = self.next_composition_part else { return false };
        let program = ["program\t", self.program_version, "\n"];
        let mut parts = program.iter().chain(&COMPOSITION).flat_map(|text| text.as_bytes().chunks(PART_BYTES));
        let count = parts.clone().count();
        if parts.nth(number).is_some_and(|part| send_part(link, Sign::Composition, number, count, part)) {
            self.next_composition_part = Some(number.saturating_add(1)).filter(|next| *next < count);
        }
        self.next_composition_part.is_none()
    }

    /// Чем закончилась калибровка (IND-09). Принята: следом идёт новый паспорт.
    fn tell_calibration_result(&mut self, outputs: &Outputs, link: &mut impl Link) {
        let Some((mode, rejection)) = self.untold_result else { return };
        if link.send(&Frame::new(Sign::CalibrationResult as u8, |to| write_calibration_result(to, mode, rejection))) {
            self.untold_result = None;
        }
        if let Some(profile) = &outputs.new_throttle_profile {
            send_profile(link, Sign::ThrottleProfile, |to| write_throttle_profile(to, profile));
        }
        if let Some(profile) = &outputs.new_grip_profile {
            send_profile(link, Sign::GripProfile, |to| write_grip_profile(to, profile));
        }
    }

    /// Неисправность, о которой компьютер ещё не знает: не больше одной за цикл.
    fn tell_new_fault(&mut self, facts: &Facts, link: &mut impl Link) {
        let mut rows = facts.fault_records.rows().iter().zip(&mut self.told_repeats);
        let untold =
            rows.find_map(|(record, told)| record.as_ref().filter(|record| record.repeats != *told).map(|record| (record, told)));
        if let Some((record, told)) = untold
            && link.send(&Frame::new(Sign::Fault as u8, |to| write_fault(to, facts.ignition_number, record)))
        {
            *told = record.repeats;
        }
    }

    /// Следующая запись журнала неисправностей контроллера. Кадр без данных означает, что записи кончились.
    fn tell_saved_fault(&mut self, saved_fault: impl Fn(usize) -> Option<Option<(u32, FaultRecord)>>, link: &mut impl Link) {
        let Some(index) = self.next_saved_fault else { return };
        let saved = saved_fault(index);
        let sent = match &saved {
            Some(Some((ignition_number, record))) => {
                link.send(&Frame::new(Sign::SavedFault as u8, |to| write_fault(to, *ignition_number, record)))
            }
            Some(None) => true, // эта запись не читается, её пропускают
            None => link.send(&Frame::new(Sign::SavedFault as u8, |_| ())),
        };
        if sent {
            self.next_saved_fault = saved.map(|_| index.saturating_add(1));
        }
    }
}

/// Калибровка закончилась в этом цикле: её режим и причина отказа, если она не принята.
fn calibration_result(outputs: &Outputs) -> Option<(Mode, Option<Rejection>)> {
    match outputs.calibration_status {
        CalibrationStatus::None | CalibrationStatus::Running { .. } => None,
        CalibrationStatus::Accepted => Some((outputs.mode, None)),
        CalibrationStatus::Rejected(rejection) => Some((outputs.mode, Some(rejection))),
    }
}

/// Паспорт передают целиком в одном цикле. Не поместился: придёт со следующим запросом состава.
fn send_profile(link: &mut impl Link, sign: Sign, write: impl FnOnce(&mut Writer)) {
    let mut bytes = [0; PROFILE_BYTES];
    let mut to = Writer::new(&mut bytes);
    write(&mut to);
    let length = PROFILE_BYTES.saturating_sub(to.free_bytes());
    let parts = bytes.get(..length).unwrap_or(&[]).chunks(PART_BYTES);
    let count = parts.len();
    for (number, part) in parts.enumerate() {
        send_part(link, sign, number, count, part);
    }
}

fn send_part(link: &mut impl Link, sign: Sign, number: usize, count: usize, part: &[u8]) -> bool {
    link.send(&Frame::new(sign as u8, |to| {
        to.u8(number as u8);
        to.u8(count as u8);
        to.bytes(part);
    }))
}

fn led_on(outputs: &Outputs) -> bool {
    if outputs.fault_codes.has(Fault::Link(LinkFault::UsbDataLost)) { sos(outputs.cycle) } else { outputs.bridge_command.is_on() }
}

/// Горит ли светодиод в этом цикле, если он передаёт SOS (IND-06).
fn sos(cycle: u32) -> bool {
    let dots = (cycle / MORSE_DOT_MS) as usize;
    SOS.get(dots % SOS_DOTS) == Some(&b'#')
}
