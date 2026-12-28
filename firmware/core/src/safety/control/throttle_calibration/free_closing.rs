//! Свободное закрытие по формуле: сколько времени пружина закрывает заслонку с такими инерцией и вязким трением
//! (`docs/calibration.ru.md`, «Время закрытия по формуле»).
//!
//! Время растёт вместе с инерцией J и вместе с вязким трением B. Поэтому одно неизвестное находят по измеренному времени,
//! делением пополам: J для временного паспорта, B для готового.
use crate::chisla::sqrt;
use crate::safety::ThrottleProfile;
use crate::safety::limits::*;

// Числа главы, которых нет в реестре.

/// h: шаг расчёта, с, и сколько таких шагов в миллисекунде.
const STEP_S: f32 = 0.000_25;
const STEPS_PER_MS: f32 = 4.0;
/// Сколько раз отрезок делят пополам.
const HALVINGS: u32 = 24;
/// В·с²/%: в этих границах ищут J.
const INERTIA_MIN: f32 = 0.000_001;
const INERTIA_MAX: f32 = 0.01;
/// Доля D + B: больше B не бывает.
const VISCOSITY_MAX_SHARE: f32 = 0.3;

/// Сколько шагов расчёта делает один цикл управления: больше не помещается в `cycle_budget_ms`. На результат не влияет.
const STEPS_PER_CYCLE: u32 = 64;

/// Что ищут.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unknown {
    /// J при B = 0.
    Inertia,
    /// B при известной J.
    Viscosity,
}

/// Поиск, разделённый между циклами.
#[derive(Clone, Copy, Debug)]
pub struct FreeClosing {
    unknown: Unknown,
    low: f32,
    high: f32,
    halvings_left: u32,
    // Закрытие, которое сейчас считают: неизвестное равно середине отрезка.
    middle: f32,
    position_pct: f32,
    velocity_pct_s: f32,
    steps: u32,
}

impl FreeClosing {
    /// Искать J, считая B = 0.
    pub fn find_inertia() -> Self {
        Self::between(Unknown::Inertia, INERTIA_MIN, INERTIA_MAX)
    }

    /// Искать B. Она не меньше нуля и не больше 0,3 · (D + B).
    pub fn find_viscosity(speed_coef: f32) -> Self {
        Self::between(Unknown::Viscosity, 0.0, VISCOSITY_MAX_SHARE * speed_coef)
    }

    /// Середина отрезка: для J геометрическая, для B обычная.
    fn between(unknown: Unknown, low: f32, high: f32) -> Self {
        let middle = match unknown {
            Unknown::Inertia => sqrt(low * high),
            Unknown::Viscosity => (low + high) / 2.0,
        };
        Self { unknown, low, high, halvings_left: HALVINGS, middle, position_pct: 100.0, velocity_pct_s: 0.0, steps: 0 }
    }

    /// Один цикл поиска. Из паспорта берут пружину, трение, инерцию и измеренное время. `None`: ещё не закончен. Ответ отдают
    /// отдельным циклом: начало следующего шага тоже требует времени.
    pub fn step(&mut self, profile: &ThrottleProfile) -> Option<f32> {
        if self.halvings_left == 0 {
            return Some(self.middle);
        }
        for _ in 0..STEPS_PER_CYCLE {
            self.close_a_little(profile);
            let time_is_up = self.steps as f32 >= profile.spring_closing_time_ms * STEPS_PER_MS;
            if time_is_up || self.position_pct <= STOP_TOLERANCE_PCT {
                self.halve(time_is_up);
                if self.halvings_left == 0 {
                    break;
                }
            }
        }
        None
    }

    /// Один шаг h.
    fn close_a_little(&mut self, profile: &ThrottleProfile) {
        let (inertia, viscosity) = match self.unknown {
            Unknown::Inertia => (self.middle, 0.0),
            Unknown::Viscosity => (profile.inertia, self.middle),
        };
        let push_v = profile.friction_avg_v - profile.spring_at(self.position_pct) - viscosity * self.velocity_pct_s;
        self.velocity_pct_s += push_v / inertia * STEP_S;
        self.position_pct += self.velocity_pct_s * STEP_S;
        self.steps = self.steps.saturating_add(1);
    }

    /// Закрытие посчитано. Заняло не меньше измеренного: неизвестное меньше середины. Быстрее: больше.
    fn halve(&mut self, not_faster: bool) {
        let (low, high) = if not_faster { (self.low, self.middle) } else { (self.middle, self.high) };
        let halvings_left = self.halvings_left.saturating_sub(1);
        *self = Self { halvings_left, ..Self::between(self.unknown, low, high) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::safety::TRAVEL_POINTS;
    use crate::safety::live_profile::LIVE_PROFILE;

    /// Пружина 2 В на всём ходе и трение 0,8 В: заслонку закрывают 1,2 В. Такое закрытие считается и без шагов, формулой.
    fn constant_push(spring_closing_time_ms: f32) -> ThrottleProfile {
        ThrottleProfile {
            spring_v: [2.0; TRAVEL_POINTS],
            friction_avg_v: 0.8,
            inertia: 6e-5,
            spring_closing_time_ms,
            ..LIVE_PROFILE
        }
    }

    /// Ответ поиска и сколько циклов он занял.
    fn find(mut search: FreeClosing, profile: &ThrottleProfile) -> (f32, u32) {
        (1..).find_map(|cycle| search.step(profile).map(|value| (value, cycle))).unwrap()
    }

    /// Без вязкого трения путь 98 % равен 1,2 / J · t² / 2. Время 99 мс даёт J = 6,0·10⁻⁵, время 140 мс даёт 12,0·10⁻⁵.
    #[test]
    fn inertia_from_the_closing_time() {
        for time_ms in [55.0, 99.0, 140.0, 200.0] {
            let expected = 1.2 * (time_ms / 1000.0_f32).powi(2) / (2.0 * 98.0);
            let (inertia, cycles) = find(FreeClosing::find_inertia(), &constant_push(time_ms));
            assert!((inertia / expected - 1.0).abs() < 0.01, "{time_ms} мс: {inertia}, надо {expected}");
            assert!(cycles < 300, "{cycles}");
        }
    }

    /// С вязким трением x(t) = 100 − ( 1,2 / B · t − 1,2 · J / B² · (1 − exp( −B · t / J )) ). Времена до 2 % посчитаны отдельно.
    #[test]
    fn viscosity_from_the_closing_time() {
        for (time_ms, expected) in [(111.19, 0.000_4), (122.30, 0.000_7), (135.38, 0.001)] {
            let (viscosity, _) = find(FreeClosing::find_viscosity(0.005), &constant_push(time_ms));
            assert!((viscosity - expected).abs() < 0.000_02, "{time_ms} мс: {viscosity}, надо {expected}");
        }
    }

    /// Закрылась быстрее, чем могла бы и без вязкого трения: B = 0. Намного медленнее: B не больше 0,3 · (D + B).
    #[test]
    fn viscosity_stays_within_its_limits() {
        for (time_ms, expected) in [(90.0, 0.0), (200.0, 0.001_5)] {
            let (viscosity, _) = find(FreeClosing::find_viscosity(0.005), &constant_push(time_ms));
            assert!((viscosity - expected).abs() < 1e-8, "{time_ms} мс: {viscosity}, надо {expected}");
        }
    }
}
