//! Правила слоя платы, для которых не нужны ни выводы, ни регистры (`docs/bench.ru.md`).
//!
//! Программу слоя платы для каждой платы пишут заново, а эти правила остаются. Здесь их проверяет компьютер.
//!
//! | файл | дело |
//! |---|---|
//! | этот | какую часть периода ШИМ тянуть мотор |
//! | `samples` | показание датчика из отсчётов за цикл |
//! | `key` | отличить нажатие кнопки KEY от дребезга |
//! | `kept` | память, которую сброс не стирает |
//! | `bench` | стенд: почему процессор запустился и что происходит в каждом цикле |
pub mod bench;
pub mod kept;
pub mod key;
pub mod samples;

use super::measurement::supply_valid;
use super::protection::BridgeCommand;
use super::supply_in_use;

/// Какую часть периода ШИМ тянуть мотор: плюс открывает заслонку, минус закрывает (BRD-08). `None`: мост отключён.
pub fn bridge_duty(command: &BridgeCommand, supply_v: f32) -> Option<f32> {
    command.motor_voltage_v().map(|volts| (volts / supply_in_use(supply_v, supply_valid(supply_v))).clamp(-1.0, 1.0))
}
