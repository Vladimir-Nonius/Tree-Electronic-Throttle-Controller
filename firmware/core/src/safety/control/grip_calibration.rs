//! Калибровка ручки газа: показания двух датчиков в двух положениях, отпущена и открыта до упора (`docs/calibration.ru.md`,
//! «Калибровка ручки газа»).
//!
//! Кнопка не нужна: человек видит номер этапа и открывает ручку дважды. Мост всё время отключён (GCAL-01).
use super::calibration_checks::{CalibrationStep, Timer, at_most, check_faults, check_range, scale_share};
use super::sensor_resolution::{AxisAverage, distances, main_sensor};
use crate::safety::faults::FaultCodes;
use crate::safety::limits::*;
use crate::safety::{CalibrationReason, GripProfile, Measured, Rejection, SensorEnds};

/// Этапы главы.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    /// 1. Ручка отпущена.
    Released,
    /// 2. Открыта до упора.
    Opened,
    /// 3. Снова отпущена.
    ReleasedAgain,
    /// 4. Снова открыта до упора.
    OpenedAgain,
}

impl Stage {
    fn number(self) -> u8 {
        match self {
            Self::Released => 1,
            Self::Opened => 2,
            Self::ReleasedAgain => 3,
            Self::OpenedAgain => 4,
        }
    }
}

/// Калибровка ручки газа и её память. Пары чисел относятся к датчикам 1 и 2.
#[derive(Clone, Copy, Debug)]
pub struct GripCalibration {
    timer: Timer,
    stage: Stage,
    hold: Hold,
    released: [f32; 2],
    released_noise: [f32; 2],
    /// Первое открывание.
    opened: [f32; 2],
}

impl GripCalibration {
    pub const fn new() -> Self {
        Self {
            timer: Timer::new(),
            stage: Stage::Released,
            hold: Hold::new(),
            released: [0.0; 2],
            released_noise: [0.0; 2],
            opened: [0.0; 2],
        }
    }

    /// Один цикл. Причин отказа несколько: называют первую по этому порядку (CAL-14, CAL-16, GCAL-03).
    pub fn step(&mut self, measured: &Measured, fault_codes: FaultCodes) -> Result<CalibrationStep<GripProfile>, Rejection> {
        check_faults(fault_codes)?;
        let raw = [measured.grip_raw_1, measured.grip_raw_2];
        check_range(raw)?;
        self.timer.step()?;
        let step = self.stage.number(); // GCAL-07
        if self.hold.add(raw) {
            match self.stage {
                Stage::Released => self.look_at_released(),
                Stage::Opened => self.look_at_opened()?,
                Stage::ReleasedAgain => self.look_at_return(),
                Stage::OpenedAgain => {
                    if let Some(opened) = self.opening()? {
                        return self.compare_openings(opened).map(CalibrationStep::Accepted);
                    }
                }
            }
        }
        Ok(CalibrationStep::Running { step, motor_voltage_request_v: None })
    }

    fn go_to(&mut self, stage: Stage) {
        (self.stage, self.hold) = (stage, Hold::new());
    }

    /// Этап 1. Хода ещё никто не знает, поэтому неподвижность судят по наименьшему допустимому. Шум берут только отсюда:
    /// открытую ручку держит рука, и она дрожит.
    fn look_at_released(&mut self) {
        let smallest_travel = GRIP_TRAVEL_MIN_SHARE * RAW_FULL_SCALE;
        let Some(whole) = self.hold.whole() else { return };
        if self.hold.spreads().into_iter().all(|spread| is_still(spread, smallest_travel)) {
            (self.released, self.released_noise) = (whole.means(), whole.noises());
            self.go_to(Stage::Opened);
        }
    }

    /// Этап 2.
    fn look_at_opened(&mut self) -> Result<(), Rejection> {
        if let Some(opened) = self.opening()? {
            self.opened = opened;
            self.go_to(Stage::ReleasedAgain);
        }
        Ok(())
    }

    /// Этап 3. Показания вернулись. Расстояние считают в обе стороны: если человек начал с приоткрытой ручки, она уйдёт дальше,
    /// и калибровка не должна этого принять.
    fn look_at_return(&mut self) {
        let left = distances(self.hold.last_means(), self.released);
        let travels = distances(self.opened, self.released);
        let near = |(left, travel): (f32, f32)| left <= GRIP_ZERO_TOLERANCE_PCT / 100.0 * travel;
        if left.into_iter().zip(travels).all(near) {
            self.go_to(Stage::OpenedAgain);
        }
    }

    /// Этапы 2 и 4: ручка открыта и неподвижна, вот её показания. `None`: ещё ждём (GCAL-02, GCAL-06).
    /// Один датчик это показывает, а другой почти не изменился: он неисправен (GCAL-03).
    fn opening(&self) -> Result<Option<[f32; 2]>, Rejection> {
        let Some(whole) = self.hold.whole() else { return Ok(None) };
        let travels = distances(whole.means(), self.released);
        let [spread_1, spread_2] = self.hold.spreads();
        let far = travels.map(|travel| scale_share(travel) >= GRIP_TRAVEL_MIN_SHARE);
        let open = [far[0] && is_still(spread_1, travels[0]), far[1] && is_still(spread_2, travels[1])];
        let small_travel = match (open, far) {
            ([true, true], _) => return Ok(Some(whole.means())),
            ([true, _], [_, false]) => travels[1],
            ([_, true], [false, _]) => travels[0],
            _ => return Ok(None),
        };
        let (reason, limit) = (CalibrationReason::SensorTravelSmall, GRIP_TRAVEL_MIN_SHARE);
        Err(Rejection { reason, measured: scale_share(small_travel), limit })
    }

    /// Два открывания обязаны совпасть, иначе хотя бы одно было не до упора (GCAL-05). В паспорт идёт их среднее.
    fn compare_openings(&self, second: [f32; 2]) -> Result<GripProfile, Rejection> {
        let open = [(self.opened[0] + second[0]) / 2.0, (self.opened[1] + second[1]) / 2.0];
        let travels = distances(open, self.released);
        let [apart_1, apart_2] = distances(self.opened, second);
        let worst_pct = (apart_1 / travels[0]).max(apart_2 / travels[1]) * 100.0;
        at_most(worst_pct, GRIP_OPEN_MATCH_PCT, CalibrationReason::GripOpeningsDiffer)?;
        Ok(GripProfile {
            sensor_1: SensorEnds::measured(self.released[0], open[0]),
            sensor_2: SensorEnds::measured(self.released[1], open[1]),
            main_sensor: main_sensor(travels, self.released_noise),
        })
    }
}

/// Средние показания отличаются не больше чем на `grip_open_match_pct` хода.
fn is_still(spread: f32, travel: f32) -> bool {
    spread <= GRIP_OPEN_MATCH_PCT / 100.0 * travel
}

/// Сколько средних помещается в `grip_hold_time_ms`.
const AVERAGES_KEPT: usize = (GRIP_HOLD_TIME_MS / CALIBRATION_AVERAGE_MS) as usize;

/// Показания за последние `grip_hold_time_ms`: по одному среднему за каждые `calibration_average_ms`.
#[derive(Clone, Copy, Debug)]
struct Hold {
    current: AxisAverage,
    /// Готовые средние, новое первым.
    averages: [Option<AxisAverage>; AVERAGES_KEPT],
}

impl Hold {
    const fn new() -> Self {
        Self { current: AxisAverage::new(), averages: [None; AVERAGES_KEPT] }
    }

    /// Ещё один цикл. Ответ «да»: готово очередное среднее.
    fn add(&mut self, raw: [u16; 2]) -> bool {
        self.current.add(raw);
        if self.current.count() < CALIBRATION_AVERAGE_MS {
            return false;
        }
        self.averages.rotate_right(1);
        if let Some(newest) = self.averages.first_mut() {
            *newest = Some(core::mem::replace(&mut self.current, AxisAverage::new()));
        }
        true
    }

    /// Все показания вместе. `None`: ждали ещё меньше, чем нужно.
    fn whole(&self) -> Option<AxisAverage> {
        self.averages.iter().try_fold(AxisAverage::new(), |sum, average| Some(sum.joined(average.as_ref()?)))
    }

    /// Размах средних каждого датчика.
    fn spreads(&self) -> [f32; 2] {
        let means = || self.averages.iter().flatten().map(AxisAverage::means);
        let spread = |sensor: fn([f32; 2]) -> f32| {
            means().map(sensor).fold(f32::NEG_INFINITY, f32::max) - means().map(sensor).fold(f32::INFINITY, f32::min)
        };
        [spread(|means| means[0]), spread(|means| means[1])]
    }

    /// Последнее готовое среднее.
    fn last_means(&self) -> [f32; 2] {
        self.averages.iter().flatten().next().map_or([f32::NAN; 2], AxisAverage::means)
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::measured;
    use super::*;
    use crate::safety::StartKind;

    /// GCAL-04. Ход датчиков 30 000 и 40 000, отпущенная ручка шумит на 3 и 5 единиц: разрешение 10 000 и 8 000, основной
    /// датчик 1. Открытую ручку держит рука, и здесь датчик 1 шумит на 200 единиц: это на выбор не влияет. Человек отвечает на
    /// новый номер этапа через 50 мс.
    #[test]
    fn noise_is_taken_from_the_released_grip() {
        let mut calibration = GripCalibration::new();
        let (mut stage, mut stage_from) = (1, 0);
        for cycle in 0..60_000 {
            let sign = if cycle % 2 == 0 { 1 } else { -1 };
            let around = |raw: i32, noise: i32| (raw + sign * noise) as u16;
            let opened = (stage % 2 == 0) == (cycle > stage_from + 50);
            let (grip_raw_1, grip_raw_2) =
                if opened { (around(50_000, 200), around(55_000, 5)) } else { (around(20_000, 3), around(15_000, 5)) };
            let readings = Measured { grip_raw_1, grip_raw_2, ..measured(0.0, StartKind::None) };
            match calibration.step(&readings, FaultCodes::default()).unwrap() {
                CalibrationStep::Running { step, motor_voltage_request_v } => {
                    assert_eq!(motor_voltage_request_v, None);
                    if step != stage {
                        (stage, stage_from) = (step, cycle);
                    }
                }
                CalibrationStep::Accepted(profile) => {
                    let sensor_1 = SensorEnds { closed_raw: 20_000, open_raw: 50_000 };
                    let sensor_2 = SensorEnds { closed_raw: 15_000, open_raw: 55_000 };
                    assert_eq!(profile, GripProfile { sensor_1, sensor_2, main_sensor: 1 });
                    return;
                }
            }
        }
        panic!("этап {stage}");
    }
}
