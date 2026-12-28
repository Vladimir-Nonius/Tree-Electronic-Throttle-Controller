//! Значения из таблиц физического паспорта (`docs/regulator.ru.md`, раздел «Подготовка»).
use super::limit;
use crate::chisla::frac;
use crate::safety::{COGGING_POINTS, TRAVEL_POINTS, ThrottleProfile};

/// Номер последней точки таблицы пружины.
const LAST_TRAVEL_POINT: f32 = TRAVEL_POINTS as f32 - 1.0;
/// Расстояние между точками, % хода.
const TRAVEL_STEP_PCT: f32 = 100.0 / LAST_TRAVEL_POINT;

impl ThrottleProfile {
    /// H(x): сколько вольт уравновешивает пружину. За упором «закрыто» её нет.
    pub fn spring_at(&self, position_pct: f32) -> f32 {
        if position_pct < self.rest_pct {
            return 0.0;
        }
        between_points(&self.spring_v, limit(position_pct / TRAVEL_STEP_PCT, 0.0, LAST_TRAVEL_POINT))
    }

    /// U_h: наибольшая по ходу H и трение. Столько вольт хватит удержать заслонку в любом положении.
    pub fn holding_max_v(&self) -> f32 {
        let points = (0..TRAVEL_POINTS).map(|point| point as f32 * TRAVEL_STEP_PCT);
        points.map(|position| self.spring_at(position)).fold(0.0, f32::max) + self.friction_avg_v
    }

    /// C(x): сколько вольт уравновешивает магниты. Таблица описывает один период, точка стоит в середине своей доли.
    /// Если магниты не измерены, период ноль, и вызывать эту функцию нельзя.
    pub fn cogging_at(&self, position_pct: f32) -> f32 {
        let points = COGGING_POINTS as f32;
        let place = frac(position_pct / self.cogging_period_pct) * points - 0.5;
        between_points(&self.cogging_v, if place < 0.0 { place + points } else { place })
    }
}

/// Значение между двумя соседними точками, по прямой. После последней точки идёт первая.
fn between_points(table: &[f32], place: f32) -> f32 {
    let index = place as usize;
    let point = |index: usize| table.get(index).or(table.first()).copied().unwrap_or(0.0);
    let (from, to) = (point(index), point(index.saturating_add(1)));
    from + (to - from) * (place - index as f32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::safety::live_profile::LIVE_PROFILE;

    /// Точка i таблиц равна i, магниты имеют период 4 %.
    fn profile() -> ThrottleProfile {
        ThrottleProfile {
            rest_pct: 1.4,
            spring_v: core::array::from_fn(|point| point as f32),
            friction_avg_v: 0.8,
            cogging_period_pct: 4.0,
            cogging_v: core::array::from_fn(|point| point as f32),
            ..LIVE_PROFILE
        }
    }

    /// H: между точками прямая, за краями крайнее значение, закрытее положения покоя ноль.
    #[test]
    fn spring() {
        for (position, expected) in [(1.39, 0.0), (1.4, 0.56), (5.0, 2.0), (6.0, 2.4), (100.0, 40.0), (103.0, 40.0)] {
            assert!((profile().spring_at(position) - expected).abs() < 1e-5, "{position}");
        }
    }

    /// U_h: пружина сильнее всего посередине, 7 В, и трение 0,8 В. Точка 0 закрытее положения покоя: её 9 В не считают.
    #[test]
    fn holding_max() {
        let spring_v = core::array::from_fn(|point| if point == 0 { 9.0 } else { 7.0 - (point as f32 - 20.0).abs() / 10.0 });
        assert!((ThrottleProfile { spring_v, ..profile() }.holding_max_v() - 7.8).abs() < 1e-6);
    }

    /// C: точка 3 стоит в середине своей доли, 0,875 %. Между точками 15 и 0 тоже прямая.
    #[test]
    fn cogging() {
        for (position, expected) in [(0.875, 3.0), (20.875, 3.0), (1.0, 3.5), (4.0, 7.5), (0.0, 7.5)] {
            assert!((profile().cogging_at(position) - expected).abs() < 1e-3, "{position}");
        }
    }
}
