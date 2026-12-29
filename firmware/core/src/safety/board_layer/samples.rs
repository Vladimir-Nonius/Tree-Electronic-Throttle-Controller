//! Показание датчика из отсчётов за цикл (BRD-09, `docs/bench.ru.md`, «Одна миллисекунда»).
//!
//! Датчики опрашивают блоками: несколько отсчётов одного датчика подряд, затем другого. Если их чередовать, заряд одного
//! датчика внутри АЦП переходит на другой, и шум втрое больше, это измерено 14.12.2026.
use crate::safety::limits::SAMPLES_PER_CYCLE;

/// Датчики в том порядке, в котором их опрашивают: заслонка 1 и 2, ручка 1 и 2.
pub const SENSORS: usize = 4;
/// Сколько отсчётов одного датчика снимают подряд.
pub const BLOCK: usize = 4;
/// Сколько раз за цикл опрашивают все датчики.
pub const PASSES: usize = SAMPLES_PER_CYCLE / BLOCK;
/// Отсчётов за один проход и за весь цикл.
pub const PASS_SAMPLES: usize = SENSORS * BLOCK;
pub const ALL_SAMPLES: usize = PASSES * PASS_SAMPLES;
/// Первые отсчёты блока не берут: в них остаток заряда прежнего датчика.
const SKIPPED: usize = 2;
const USED: usize = PASSES * (BLOCK - SKIPPED);
/// В сумму входит половина взятых отсчётов. Шестнадцать отсчётов по 12 бит дали бы почти всю шкалу показания, 65 535.
const SCALE: u16 = 16 / (USED as u16 / 2);

/// Показания четырёх датчиков, каждое 0…65 520. Отсчёты по 12 бит лежат в том порядке, в котором их снимали.
pub fn readings(samples: &[u16; ALL_SAMPLES]) -> [u16; SENSORS] {
    core::array::from_fn(|sensor| {
        let blocks = samples.chunks(BLOCK).skip(sensor).step_by(SENSORS);
        let mut used = [0; USED];
        for (slot, sample) in used.iter_mut().zip(blocks.flat_map(|block| block.iter().skip(SKIPPED))) {
            *slot = *sample;
        }
        middle(used)
    })
}

/// Сумма середины: четверть самых больших и четверть самых малых отсчётов отброшены.
fn middle(mut samples: [u16; USED]) -> u16 {
    samples.sort_unstable();
    let used = samples.get(USED / 4..USED - USED / 4).unwrap_or(&[]);
    let sum: u16 = used.iter().fold(0, |sum, sample| sum.saturating_add(*sample));
    sum.saturating_mul(SCALE)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Отсчёт номер `at` этого датчика: место в общем списке.
    fn place(sensor: usize, pass: usize, at: usize) -> usize {
        pass * PASS_SAMPLES + sensor * BLOCK + at
    }

    fn filled(value: impl Fn(usize, usize, usize) -> u16) -> [u16; ALL_SAMPLES] {
        let mut samples = [0; ALL_SAMPLES];
        for (sensor, pass, at) in (0..SENSORS).flat_map(|s| (0..PASSES).flat_map(move |p| (0..BLOCK).map(move |a| (s, p, a)))) {
            samples[place(sensor, pass, at)] = value(sensor, pass, at);
        }
        samples
    }

    /// Каждый датчик получает свои отсчёты, шкала полная.
    #[test]
    fn every_sensor_gets_its_own() {
        let levels = [0, 1000, 2000, 4095];
        assert_eq!(readings(&filled(|sensor, _, _| levels[sensor])), [0, 16_000, 32_000, 65_520]);
    }

    /// Первые отсчёты блока не влияют, какими бы они ни были.
    #[test]
    fn first_samples_of_a_block_are_ignored() {
        for wrong in [0, 4095] {
            let samples = filled(|sensor, _, at| if at < SKIPPED { wrong } else { 500 * (sensor as u16 + 1) });
            assert_eq!(readings(&samples), [8000, 16_000, 24_000, 32_000]);
        }
    }

    /// Искра испортила два блока датчика целиком, это четверть отсчётов: показание прежнее. Три блока уже слишком много.
    #[test]
    fn spark_is_rejected() {
        for first in 0..PASSES - 1 {
            for wrong in [0, 4095] {
                let samples = filled(|_, pass, _| if (first..first + 2).contains(&pass) { wrong } else { 1000 });
                assert_eq!(readings(&samples), [16_000; SENSORS]);
            }
        }
        assert_ne!(readings(&filled(|_, pass, _| if pass < 3 { 4095 } else { 1000 })), [16_000; SENSORS]);
    }

    /// Любой порядок отсчётов даёт сумму середины.
    #[test]
    fn order_does_not_matter() {
        let mut seed = 1u32;
        for _ in 0..2000 {
            let samples = core::array::from_fn(|_| {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (seed >> 7) as u16 % [4, 60, 4096][(seed >> 28) as usize % 3]
            });
            let mut sorted = samples;
            sorted.sort();
            assert_eq!(middle(samples), 2 * sorted[4..12].iter().sum::<u16>());
        }
    }

    /// Доли отсчёта не теряются: половина отсчётов на единицу больше.
    #[test]
    fn fractions_survive() {
        assert_eq!(readings(&filled(|_, pass, _| 1000 + (pass % 2) as u16)), [16_008; SENSORS]);
    }
}
