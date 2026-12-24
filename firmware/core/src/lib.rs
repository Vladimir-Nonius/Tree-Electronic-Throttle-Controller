//! Ядро TETC: логика заслонки без железа (no_std). Тот же код идёт в контроллер и проверяется `cargo test` на компьютере.
//!
//! - `nazhim`   регулятор «нажим и стук»: docs/regulator.ru.md
//! - `hody`     калибровка ходом, числа находятся сами: docs/calibration.ru.md
//! - `zaslonka` датчики, карта заслонки (упоры, пружина, трение) и прежний регулятор, с которым сравнивали

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

pub mod hody;
pub mod nazhim;
pub mod zaslonka;
