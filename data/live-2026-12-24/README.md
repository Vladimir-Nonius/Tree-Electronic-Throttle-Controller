# Живая сессия стенда, 24.12.2026, прошивка v0.1

Одна сессия подряд. Всё, что делал и видел контроллер, на каждой миллисекунде.

| файл | что происходит |
|---|---|
| `1-cal.txt` | медленная калибровка: коды двух датчиков и поданные милливольты, в конце паспорт заслонки |
| `2-moves.bin` | калибровка ходом: две дюжины быстрых ходов |
| `3…7-steps.bin` | ступеньки и плавный ход по команде |
| `8-hand.bin` | рука, 35 секунд |

Это эталон. `cd firmware/core && cargo test --release` проезжает всю сессию через код на компьютере и сверяет с контроллером каждый такт: 142 820 тактов, отличий ноль, бит в бит. Свои записи: `cargo run --release --example sverka -- файлы`.

Формат `.bin`: длина кадра (2 байта) и кадр. `H` начало, `P` паспорт и настройки, `R` такт, `E` конец. Раскладка строки такта: [firmware/bench/docs/potok.md](../../firmware/bench/docs/potok.md), в таблицу переводит `firmware/bench/tools/potok.py`.

*One bench session of v0.1, every millisecond. `cargo test` replays it through the firmware logic on a PC and compares each tick with what the controller computed: zero differences, bit for bit.*
