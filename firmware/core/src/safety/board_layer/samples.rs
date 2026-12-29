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

/// Кольцо на два цикла: пока процессор читает один, аппаратура пишет другой. Здесь только счёт мест, сами отсчёты у платы.
#[derive(Clone, Copy, Debug)]
pub struct Ring {
    /// До какого места отсчёты были готовы в прошлый раз. `None`: опрос начали посреди периода, и кольцо ещё не заполнено.
    ready: Option<usize>,
}

/// Что нашлось в кольце.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Found {
    /// Отсчёты последнего цикла начинаются с этого места.
    From(usize),
    /// Опрос только что запустили, полного цикла ещё нет.
    TooEarly,
    /// С прошлого раза не пришло ничего: опрос остановился.
    Nothing,
}

impl Ring {
    pub const SIZE: usize = 2 * ALL_SAMPLES;

    /// Опрос начинается вместе с периодом ШИМ, поэтому первый же цикл получит всё.
    pub const fn started_with_the_period() -> Self {
        Self { ready: Some(0) }
    }

    pub const fn started_in_the_middle() -> Self {
        Self { ready: None }
    }

    /// `written`: сколько отсчётов этого оборота уже записано. `turned`: с прошлого раза кольцо прошло середину или конец.
    ///
    /// Опоздавший цикл забирает больше проходов, и следующему остаётся меньше восьми новых. Это не поломка: хватит и одного,
    /// остальные берут из прошлых (так опоздание не выглядит обрывом датчика).
    pub fn take(&mut self, written: usize, turned: bool) -> Found {
        let ready = written.saturating_sub(written % PASS_SAMPLES) % Self::SIZE; // начатый проход не берём
        match self.ready.replace(ready) {
            None => Found::TooEarly,
            // место то же: либо не пришло ничего, либо цикл опоздал ровно на миллисекунду и кольцо обернулось
            Some(before) if before == ready && !turned => Found::Nothing,
            Some(_) => Found::From(ready.saturating_add(Self::SIZE - ALL_SAMPLES) % Self::SIZE),
        }
    }
}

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

    /// Аппаратура делает проход каждые 125 мкс. Циклы начинаются в эти моменты, мкс. Ответ: какой проход оказался последним.
    fn last_passes(cycles_us: &[usize], stopped_us: usize) -> Vec<Option<usize>> {
        let (mut ring, mut seen) = (Ring::started_with_the_period(), 0);
        let mut last = |now_us: usize| {
            let passes = (now_us.min(stopped_us) + 20) / 125; // последний проход периода заканчивается за 19 мкс до его конца
            let written = passes * PASS_SAMPLES;
            let turned = written / ALL_SAMPLES > seen / ALL_SAMPLES;
            seen = written;
            match ring.take(written % Ring::SIZE, turned) {
                Found::From(first) => {
                    assert_eq!((first + ALL_SAMPLES) % Ring::SIZE, written % Ring::SIZE);
                    Some(passes)
                }
                Found::TooEarly | Found::Nothing => None,
            }
        };
        cycles_us.iter().map(|now_us| last(*now_us)).collect()
    }

    /// Цикл опоздал на 0,3, на 1 и на 2 мс: ни он, ни следующий за ним не принимают это за остановку опроса.
    #[test]
    fn late_cycle_is_not_a_lost_sensor() {
        for late_us in (0..=3000).step_by(50) {
            let mut starts = vec![1000, 2000, 3000 + late_us];
            let next = (3000 + late_us) / 1000 + 1;
            starts.extend((next..next + 4).map(|ms| ms * 1000));
            let passes = last_passes(&starts, usize::MAX - 20);
            let expected: Vec<_> = starts.iter().map(|start| Some((start + 20) / 125)).collect();
            assert_eq!(passes, expected, "{late_us}");
        }
    }

    /// Опрос остановился: следующий же полный цикл без новых отсчётов это видит.
    #[test]
    fn stopped_hardware_is_noticed() {
        let starts: Vec<_> = (1..=8).map(|ms| ms * 1000).collect();
        for stopped_us in [2990, 3000, 3300, 3700] {
            let passes = last_passes(&starts, stopped_us);
            assert!(passes[..3].iter().all(Option::is_some) && passes[4..].iter().all(Option::is_none), "{passes:?}");
        }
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
