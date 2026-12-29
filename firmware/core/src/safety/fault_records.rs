//! Записи о неисправностях этой поездки (`docs/storage.ru.md`, «Журнал неисправностей контроллера»).
//!
//! На каждую строку таблицы неисправностей приходится не больше одной записи, поэтому место кончиться не может.
//! Записи составляет защита, а сохраняет их слой платы.
use super::StartKind;
use super::faults::{FAULT_COUNT, FAULT_TABLE};

/// Одна запись (STOR-10, STOR-13). Числа взяты в первом цикле, в котором код действует.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaultRecord {
    pub code: u8,
    /// Уровень реакции, который назначает код.
    pub level: u8,
    /// Измеренное число. `None`: оно ничего не добавляет к коду.
    pub measured: Option<f32>,
    /// Предел, который число нарушило.
    pub limit: Option<f32>,
    /// Уточнение: номер датчика, паспорт или причина. Ноль: уточнять нечего.
    pub detail: u8,
    /// Сколько раз неисправность появлялась за поездку.
    pub repeats: u16,
    /// Время от включения зажигания.
    pub time_ms: u32,
    /// Каким событием старта начался этот отрезок поездки.
    pub start_kind: StartKind,
    pub grip_pct: Option<f32>,
    pub position_pct: Option<f32>,
    pub engine_rpm: f32,
}

/// Все записи поездки в порядке строк таблицы неисправностей.
#[derive(Clone, Debug, PartialEq)]
pub struct FaultRecords {
    rows: [Option<FaultRecord>; FAULT_COUNT],
}

impl FaultRecords {
    pub const fn new() -> Self {
        Self { rows: [None; FAULT_COUNT] }
    }

    /// Строки таблицы по порядку. `None`: этой неисправности в поездке не было.
    pub fn rows(&self) -> &[Option<FaultRecord>; FAULT_COUNT] {
        &self.rows
    }

    pub(super) fn rows_mut(&mut self) -> &mut [Option<FaultRecord>; FAULT_COUNT] {
        &mut self.rows
    }

    /// Вернуть запись на место своей строки после сброса в пути (STOR-19). Незнакомый код пропускаем.
    pub fn restore(&mut self, record: FaultRecord) {
        for (_, slot) in FAULT_TABLE.iter().zip(&mut self.rows).filter(|(row, _)| row.code == record.code) {
            *slot = Some(record);
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = &FaultRecord> {
        self.rows.iter().flatten()
    }
}

impl Default for FaultRecords {
    fn default() -> Self {
        Self::new()
    }
}

/// Неисправность началась: составить первую запись или посчитать повтор (STOR-08). Числа остаются от первого раза.
pub(super) fn note(slot: &mut Option<FaultRecord>, first: impl FnOnce() -> FaultRecord) {
    match slot {
        Some(record) => record.repeats = record.repeats.saturating_add(1),
        None => *slot = Some(first()),
    }
}
