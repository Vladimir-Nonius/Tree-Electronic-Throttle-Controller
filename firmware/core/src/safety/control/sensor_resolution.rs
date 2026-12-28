//! Среднее и шум показаний, разрешение датчиков оси. По разрешению выбирают основной датчик, одинаково для заслонки и
//! ручки (CAL-07, GCAL-04).
use crate::chisla::sqrt;

/// Показания одного датчика за несколько циклов подряд. Суммы целые, поэтому точные.
#[derive(Clone, Copy, Debug)]
pub struct ReadingAverage {
    count: u32,
    sum: u32,
    sum_of_squares: u64,
}

impl ReadingAverage {
    pub const fn new() -> Self {
        Self { count: 0, sum: 0, sum_of_squares: 0 }
    }

    pub fn add(&mut self, raw: u16) {
        let raw = u32::from(raw);
        self.count = self.count.saturating_add(1);
        self.sum = self.sum.saturating_add(raw);
        self.sum_of_squares = self.sum_of_squares.saturating_add(u64::from(raw.saturating_mul(raw)));
    }

    pub fn count(&self) -> u32 {
        self.count
    }

    /// Вместе с показаниями другого промежутка.
    pub fn joined(&self, other: &Self) -> Self {
        Self {
            count: self.count.saturating_add(other.count),
            sum: self.sum.saturating_add(other.sum),
            sum_of_squares: self.sum_of_squares.saturating_add(other.sum_of_squares),
        }
    }

    pub fn mean(&self) -> f32 {
        self.sum as f32 / self.count as f32
    }

    /// Шум: среднеквадратичное отклонение.
    pub fn noise(&self) -> f32 {
        let (count, sum) = (u64::from(self.count), u64::from(self.sum));
        let deviation = count.saturating_mul(self.sum_of_squares).saturating_sub(sum.saturating_mul(sum));
        sqrt(deviation as f32) / self.count as f32
    }
}

/// Показания двух датчиков оси, 1 и 2.
#[derive(Clone, Copy, Debug)]
pub struct AxisAverage([ReadingAverage; 2]);

impl AxisAverage {
    pub const fn new() -> Self {
        Self([ReadingAverage::new(); 2])
    }

    pub fn add(&mut self, raw: [u16; 2]) {
        self.0.iter_mut().zip(raw).for_each(|(sensor, raw)| sensor.add(raw));
    }

    pub fn count(&self) -> u32 {
        self.0[0].count()
    }

    pub fn joined(&self, other: &Self) -> Self {
        Self([self.0[0].joined(&other.0[0]), self.0[1].joined(&other.0[1])])
    }

    pub fn means(&self) -> [f32; 2] {
        self.0.map(|sensor| sensor.mean())
    }

    pub fn noises(&self) -> [f32; 2] {
        self.0.map(|sensor| sensor.noise())
    }
}

/// На сколько отличаются показания каждого датчика, в любую сторону: датчик может и убывать.
pub fn distances(first: [f32; 2], second: [f32; 2]) -> [f32; 2] {
    [(first[0] - second[0]).abs(), (first[1] - second[1]).abs()]
}

/// Номер основного датчика, 1 или 2: у него больше разрешение, то есть размах показаний, делённый на шум. При равных это
/// датчик 1 (CAL-07, GCAL-04).
pub fn main_sensor(travels: [f32; 2], noises: [f32; 2]) -> u8 {
    let (resolution_1, resolution_2) = (travels[0] / noises[0], travels[1] / noises[1]);
    if resolution_2 > resolution_1 { 2 } else { 1 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 100 показаний 30 000 ± 3, поровну: среднее 30 000, шум 3. Большое среднее шума не прячет.
    #[test]
    fn mean_and_noise() {
        let mut half = AxisAverage::new();
        (0..50).for_each(|cycle| half.add(if cycle % 2 == 0 { [30_003, 60_010] } else { [29_997, 60_000] }));
        let whole = half.joined(&half);
        assert_eq!((whole.count(), whole.means()), (100, [30_000.0, 60_005.0]));
        assert!((whole.noises()[0] - 3.0).abs() < 1e-3 && (whole.noises()[1] - 5.0).abs() < 1e-3, "{:?}", whole.noises());
    }

    /// CAL-07: у второго датчика размах больше, но шумит он ещё сильнее. При равных разрешениях, в том числе совсем без
    /// шума, основной датчик 1.
    #[test]
    fn sensor_with_the_better_resolution() {
        for (travels, noises, expected) in [
            ([30_000.0, 40_000.0], [10.0, 14.0], 1),
            ([30_000.0, 40_000.0], [10.0, 13.0], 2),
            ([30_000.0, 30_000.0], [10.0, 10.0], 1),
            ([30_000.0, 40_000.0], [0.0, 0.0], 1),
        ] {
            assert_eq!(main_sensor(travels, noises), expected, "{travels:?} {noises:?}");
        }
    }
}
