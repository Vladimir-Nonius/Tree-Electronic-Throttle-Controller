//! Шаг 1 калибровки заслонки: упоры и пружина (`docs/calibration.ru.md`, «Шаг 1. Упоры и пружина»).
//!
//! Строки таблицы идут по порядку, на каждую одна функция. Хода ещё никто не знает: до упоров положение считают от покоя.
use super::Progress;
use super::temporary_controller::TemporaryController;
use crate::safety::control::calibration_checks::{at_least, at_most, scale_share};
use crate::safety::control::sensor_resolution::{AxisAverage, distances, main_sensor};
use crate::safety::control::{History, S_PER_MS};
use crate::safety::limits::*;
use crate::safety::{CalibrationReason, Rejection, SensorEnds};

// Числа главы, которых нет в реестре.

/// циклы: в строке 2 показание это среднее за столько.
const SHORT_AVERAGE: usize = 8;
/// % хода: ближе к покою заслонка могла остановиться и сама.
const FAR_FROM_REST_PCT: f32 = 20.0;
/// % хода: задание строки 3 до упора не доходит никогда.
const BEYOND_THE_STOP_PCT: f32 = 1000.0;
/// мс: дольше в строке 5 заслонку не ждут.
const CLOSING_WAIT_MS: u32 = 1000;
/// мс: за столько в строке 7 нарастает напряжение.
const PRESS_RISE_MS: u32 = 100;

/// Когда готово среднее строк 1, 6 и 7.
const AVERAGE_READY_MS: u32 = CALIBRATION_SETTLE_MS + CALIBRATION_AVERAGE_MS;

/// Строки таблицы.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Row {
    /// 1. Мост отключён: показания в покое.
    Rest,
    /// 2. Напряжение растёт, пока заслонка не сдвинется.
    FirstMove,
    /// 3. Временный регулятор открывает заслонку до упора.
    Approach,
    /// 4. Прижать сильнее: упор ли это.
    PressOpen,
    /// 5. Мост отключён: заслонку закрывает пружина.
    SpringCloses,
    /// 6. Мост отключён: снова показания в покое.
    RestAgain,
    /// 7. Мотор прижимает к упору «закрыто».
    PressClosed,
}

/// Что нашёл шаг 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StopsFound {
    pub sensor_1: SensorEnds,
    pub sensor_2: SensorEnds,
    pub main_sensor: u8,
    /// x_0.
    pub rest_pct: f32,
    pub spring_closing_time_ms: f32,
    /// U_0: при таком напряжении заслонка сдвинулась.
    pub breakaway_voltage_v: f32,
}

/// Шаг 1 и его память. Пары чисел относятся к датчикам 1 и 2.
#[derive(Clone, Copy, Debug)]
pub struct Stops {
    row: Row,
    /// Который цикл строки идёт.
    row_ms: u32,
    recent: [History<SHORT_AVERAGE>; 2],
    average: AxisAverage,
    rest: [f32; 2],
    rest_noise: [f32; 2],
    /// Каким знаком пробуют сдвинуть заслонку: сначала плюс, затем минус.
    motor_direction: f32,
    breakaway_voltage_v: f32,
    controller: TemporaryController,
    place: PositionAverage,
    /// Среднее положение прошлых `calibration_average_ms`.
    last_place_pct: Option<f32>,
    press_voltage_v: f32,
    open: [f32; 2],
    open_noise: [f32; 2],
    spring_closing_time_ms: f32,
    rest_again: [f32; 2],
}

impl Stops {
    pub const fn new() -> Self {
        Self {
            row: Row::Rest,
            row_ms: 0,
            recent: [History::filled(0.0); 2],
            average: AxisAverage::new(),
            rest: [0.0; 2],
            rest_noise: [0.0; 2],
            motor_direction: 1.0,
            breakaway_voltage_v: 0.0,
            controller: TemporaryController::new(0.0, 0.0, 0.0),
            place: PositionAverage::new(),
            last_place_pct: None,
            press_voltage_v: 0.0,
            open: [0.0; 2],
            open_noise: [0.0; 2],
            spring_closing_time_ms: 0.0,
            rest_again: [0.0; 2],
        }
    }

    /// Один цикл по показаниям датчиков 1 и 2.
    pub fn step(&mut self, raw: [u16; 2]) -> Result<Progress<StopsFound>, Rejection> {
        self.row_ms = self.row_ms.saturating_add(1);
        self.recent.iter_mut().zip(raw).for_each(|(recent, raw)| recent.push(f32::from(raw)));
        let motor_voltage_request_v = match self.row {
            Row::Rest => self.rest(raw),
            Row::FirstMove => Some(self.first_move(raw)?),
            Row::Approach => Some(self.approach(raw)?),
            Row::PressOpen => Some(self.press_open(raw)),
            Row::SpringCloses => self.spring_closes(raw)?,
            Row::RestAgain => self.rest_again(raw),
            Row::PressClosed => return self.press_closed(raw),
        };
        Ok(Progress::Running(motor_voltage_request_v))
    }

    fn go_to(&mut self, row: Row) {
        (self.row, self.row_ms, self.average) = (row, 0, AxisAverage::new());
        (self.place, self.last_place_pct) = (PositionAverage::new(), None);
    }

    /// Подождать `calibration_settle_ms`, затем усреднять `calibration_average_ms`. Ответ «да»: среднее готово.
    fn settle_and_average(&mut self, raw: [u16; 2]) -> bool {
        if self.row_ms > CALIBRATION_SETTLE_MS {
            self.average.add(raw);
        }
        self.row_ms >= AVERAGE_READY_MS
    }

    /// Строка 1.
    fn rest(&mut self, raw: [u16; 2]) -> Option<f32> {
        if self.settle_and_average(raw) {
            (self.rest, self.rest_noise) = (self.average.means(), self.average.noises());
            self.go_to(Row::FirstMove);
        }
        None
    }

    /// Строка 2. Плюс не сдвинул заслонку: пробуют минус. Сдвинул минус: провода мотора перепутаны (CAL-18).
    fn first_move(&mut self, raw: [u16; 2]) -> Result<f32, Rejection> {
        let risen_v = (CALIBRATION_RAMP_V_S * S_PER_MS * self.row_ms as f32).min(CALIBRATION_VOLTAGE_MAX_V);
        let motor_voltage_v = risen_v * self.motor_direction;
        let changes = distances(self.recent.map(|recent| recent.mean()), self.rest);
        if changes.into_iter().any(|change| scale_share(change) >= CALIBRATION_MOVE_SHARE) {
            at_least(motor_voltage_v, 0.0, CalibrationReason::MotorReversed)?;
            self.breakaway_voltage_v = motor_voltage_v;
            let position_pct = self.position_from_rest(raw.map(f32::from));
            self.controller = TemporaryController::new(motor_voltage_v, motor_voltage_v, position_pct);
            self.go_to(Row::Approach);
        } else if risen_v >= CALIBRATION_VOLTAGE_MAX_V {
            if self.motor_direction < 0.0 {
                let (measured, limit) = (risen_v, CALIBRATION_VOLTAGE_MAX_V);
                return Err(Rejection { reason: CalibrationReason::ThrottleStuck, measured, limit });
            }
            self.motor_direction = -1.0;
            self.go_to(Row::FirstMove);
        }
        Ok(motor_voltage_v)
    }

    /// Строка 3. Дальше 20 % хода задание не отстаёт от заслонки, а напряжение копится не спеша: иначе она остановилась бы на
    /// трении, и упор нашёлся бы не там.
    fn approach(&mut self, raw: [u16; 2]) -> Result<f32, Rejection> {
        let position_pct = self.position_from_rest(raw.map(f32::from));
        let far = position_pct > FAR_FROM_REST_PCT;
        if far {
            self.controller.keep_up_with(position_pct);
        }
        let motor_voltage_v = self.controller.step(BEYOND_THE_STOP_PCT, STOP_APPROACH_PCT_S, !far, position_pct)?;
        self.place.add(position_pct);
        if self.place.count >= CALIBRATION_AVERAGE_MS {
            let place_pct = self.place.take();
            if place_pct > FAR_FROM_REST_PCT && self.last_place_pct.is_some_and(|last| stands(place_pct, last)) {
                self.press_voltage_v = STOP_PRESS_RATIO * motor_voltage_v;
                at_most(self.press_voltage_v, CALIBRATION_VOLTAGE_MAX_V, CalibrationReason::ThrottleStuck)?;
                self.go_to(Row::PressOpen);
            }
            self.last_place_pct = Some(place_pct);
        }
        Ok(motor_voltage_v)
    }

    /// Строка 4. Показания берут за вторую половину времени. Заслонка сдвинулась: это был не упор, ищут дальше.
    fn press_open(&mut self, raw: [u16; 2]) -> f32 {
        if self.row_ms > CALIBRATION_AVERAGE_MS / 2 {
            self.average.add(raw);
            self.place.add(self.position_from_rest(raw.map(f32::from)));
        }
        if self.row_ms >= CALIBRATION_AVERAGE_MS {
            let pressed_pct = self.place.take();
            if self.last_place_pct.is_some_and(|last| stands(pressed_pct, last)) {
                (self.open, self.open_noise) = (self.average.means(), self.average.noises());
                self.go_to(Row::SpringCloses);
            } else {
                self.go_to(Row::Approach);
            }
        }
        self.press_voltage_v
    }

    /// Строка 5. Мост отключили в первом цикле строки, от него и считают время (CAL-12).
    fn spring_closes(&mut self, raw: [u16; 2]) -> Result<Option<f32>, Rejection> {
        let time_ms = self.row_ms.saturating_sub(1);
        let closed = self.position_on_known_travel(raw.map(f32::from)) <= STOP_TOLERANCE_PCT;
        if closed || time_ms >= CLOSING_WAIT_MS {
            self.spring_closing_time_ms = time_ms as f32;
            at_least(self.spring_closing_time_ms, SPRING_CLOSING_MIN_MS as f32, CalibrationReason::SpringTimeWrong)?;
            at_most(self.spring_closing_time_ms, SPRING_CLOSING_MAX_MS as f32, CalibrationReason::SpringTimeWrong)?;
            self.go_to(Row::RestAgain);
        }
        Ok(None)
    }

    /// Строка 6.
    fn rest_again(&mut self, raw: [u16; 2]) -> Option<f32> {
        if self.settle_and_average(raw) {
            self.rest_again = self.average.means();
            self.go_to(Row::PressClosed);
        }
        None
    }

    /// Строка 7. Она отличает упор от положения, в котором заслонку удерживает пружина.
    fn press_closed(&mut self, raw: [u16; 2]) -> Result<Progress<StopsFound>, Rejection> {
        if self.settle_and_average(raw) {
            return self.compare_stops(self.average.means()).map(Progress::Done);
        }
        let press_v = (CLOSED_PRESS_RATIO * self.breakaway_voltage_v).min(CALIBRATION_VOLTAGE_MAX_V);
        let risen_share = (self.row_ms as f32 / PRESS_RISE_MS as f32).min(1.0);
        Ok(Progress::Running(Some(-press_v * risen_share)))
    }

    /// Оба упора измерены: ход каждого датчика, основной датчик и положение покоя (CAL-07, CAL-11, CAL-17).
    fn compare_stops(&self, closed: [f32; 2]) -> Result<StopsFound, Rejection> {
        let [travel_1, travel_2] = distances(self.open, closed);
        let smallest = scale_share(travel_1.min(travel_2));
        at_least(smallest, THROTTLE_TRAVEL_MIN_SHARE, CalibrationReason::SensorTravelSmall)?;
        let sensor_1 = SensorEnds::measured(closed[0], self.open[0]);
        let sensor_2 = SensorEnds::measured(closed[1], self.open[1]);
        let noises = [self.rest_noise[0].max(self.open_noise[0]), self.rest_noise[1].max(self.open_noise[1])];
        let main_sensor = main_sensor([travel_1, travel_2], noises);
        let rest_pct = match main_sensor {
            2 => sensor_2.position_pct(self.rest_again[1]),
            _ => sensor_1.position_pct(self.rest_again[0]),
        };
        at_most(rest_pct, STOP_TOLERANCE_PCT, CalibrationReason::RestPositionOpen)?;
        Ok(StopsFound {
            sensor_1,
            sensor_2,
            main_sensor,
            rest_pct,
            spring_closing_time_ms: self.spring_closing_time_ms,
            breakaway_voltage_v: self.breakaway_voltage_v,
        })
    }

    /// Временная шкала до упоров: % хода от покоя, по датчику, который изменился больше.
    fn position_from_rest(&self, reading: [f32; 2]) -> f32 {
        let [change_1, change_2] = distances(reading, self.rest);
        scale_share(change_1.max(change_2)) / CALIBRATION_SPAN_SHARE * 100.0
    }

    /// То же после строки 4: ход уже известен, берут датчик, у которого он больше.
    fn position_on_known_travel(&self, reading: [f32; 2]) -> f32 {
        let [travel_1, travel_2] = distances(self.open, self.rest);
        let share = |reading: f32, rest: f32, open: f32| (reading - rest) / (open - rest) * 100.0;
        if travel_2 > travel_1 {
            share(reading[1], self.rest[1], self.open[1])
        } else {
            share(reading[0], self.rest[0], self.open[0])
        }
    }
}

/// Два средних положения подряд: заслонка стоит.
fn stands(place_pct: f32, last_pct: f32) -> bool {
    (place_pct - last_pct).abs() < STOP_STILL_PCT
}

/// Среднее положение за несколько циклов.
#[derive(Clone, Copy, Debug)]
struct PositionAverage {
    count: u32,
    sum_pct: f32,
}

impl PositionAverage {
    const fn new() -> Self {
        Self { count: 0, sum_pct: 0.0 }
    }

    fn add(&mut self, position_pct: f32) {
        self.count = self.count.saturating_add(1);
        self.sum_pct += position_pct;
    }

    /// Среднее готово, следующее начинается с нуля.
    fn take(&mut self) -> f32 {
        let average = self.sum_pct / self.count as f32;
        *self = Self::new();
        average
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Покой: датчик 1 показывает 10 000, датчик 2 убывает и показывает 50 000. Упор «открыто»: 50 000 и 14 000.
    const REST: [u16; 2] = [10_000, 50_000];
    const OPEN: [u16; 2] = [50_000, 14_000];

    /// Показания, когда заслонка открыта на `share` хода.
    fn raw(share: f32) -> [u16; 2] {
        [0, 1].map(|sensor| (f32::from(REST[sensor]) + share * (f32::from(OPEN[sensor]) - f32::from(REST[sensor]))) as u16)
    }

    /// Шаг 1 после строки 1: показания в покое уже измерены.
    fn after_rest() -> Stops {
        let mut stops = Stops::new();
        for cycle in 1..=400 {
            assert_eq!((stops.row, stops.step(REST).unwrap()), (Row::Rest, Progress::Running(None)), "{cycle}");
        }
        assert_eq!((stops.row, stops.rest), (Row::FirstMove, [10_000.0, 50_000.0]));
        stops
    }

    fn rejection(reason: CalibrationReason, measured: f32, limit: f32) -> Rejection {
        Rejection { reason, measured, limit }
    }

    /// Строка 1: показания берут за последние 100 мс из 400. Заслонка упала и отскакивает: первые 300 мс не считают.
    #[test]
    fn rest_is_measured_after_the_bounce() {
        let mut stops = Stops::new();
        for _ in 0..300 {
            stops.step(raw(0.3)).unwrap();
        }
        for cycle in 0..100 {
            stops.step(if cycle % 2 == 0 { [10_010, 50_020] } else { [9_990, 49_980] }).unwrap();
        }
        assert_eq!((stops.row, stops.rest, stops.rest_noise), (Row::FirstMove, [10_000.0, 50_000.0], [10.0, 20.0]));
    }

    /// Строка 2. Напряжение растёт 2 В в секунду. На 1000-м цикле заслонка сдвинулась: показание датчика 2 меньше на 400,
    /// нужно 197. Среднее восьми доходит туда за 4 цикла: U_0 = 2,006 В. Строка 3 продолжает с него же, без провала.
    #[test]
    fn breakaway_voltage() {
        let mut stops = after_rest();
        for _ in 1..1000 {
            stops.step(REST).unwrap();
        }
        while stops.row == Row::FirstMove {
            stops.step([10_000, 49_600]).unwrap();
        }
        assert_eq!(stops.row, Row::Approach);
        assert!((stops.breakaway_voltage_v - 2.006).abs() < 1e-4, "{}", stops.breakaway_voltage_v);
        let Progress::Running(Some(volts)) = stops.step([10_000, 49_600]).unwrap() else { panic!() };
        assert!((volts - 2.006).abs() < 0.1, "{volts}");
    }

    /// CAL-18. Плюс 6 В заслонку не сдвинул, а минус сдвинул через 1 с: провода мотора перепутаны. Не сдвинул и он: застряла.
    #[test]
    fn reversed_motor_and_stuck_throttle() {
        for (moves_at, expected) in [
            (Some(4000), rejection(CalibrationReason::MotorReversed, -2.006, 0.0)),
            (None, rejection(CalibrationReason::ThrottleStuck, 6.0, 6.0)),
        ] {
            let mut stops = after_rest();
            let (mut cycle, mut highest, mut lowest) = (0, 0.0_f32, 0.0_f32);
            let found = loop {
                cycle += 1;
                let moved = moves_at.is_some_and(|moves_at| cycle >= moves_at);
                match stops.step(if moved { [10_000, 49_600] } else { REST }) {
                    Ok(Progress::Running(Some(volts))) => (highest, lowest) = (highest.max(volts), lowest.min(volts)),
                    Ok(progress) => panic!("{progress:?}"),
                    Err(rejection) => break rejection,
                }
            };
            assert_eq!((found.reason, found.limit), (expected.reason, expected.limit));
            assert!((found.measured - expected.measured).abs() < 1e-3, "{found:?}");
            assert_eq!(highest, 6.0);
            assert!(lowest >= -6.0);
        }
    }

    /// Показания, когда заслонка на `position_pct` временной шкалы. Датчик 2 здесь не движется.
    fn raw_from_rest(position_pct: f32) -> [u16; 2] {
        [(10_000.0 + position_pct / 100.0 * CALIBRATION_SPAN_SHARE * RAW_FULL_SCALE).round() as u16, 50_000]
    }

    /// Строка 3. Заслонка ушла вперёд задания. Дальше 20 % хода задание её догоняет и идёт дальше, 0,02 % за цикл. До 20 % оно
    /// ждёт, пока заслонка вернётся.
    #[test]
    fn setpoint_keeps_up_with_the_throttle() {
        for (setpoint_pct, position_pct, expected) in [(30.0, 50.0, 50.02), (10.0, 15.0, 10.0), (50.5, 50.0, 50.52)] {
            let mut stops = after_rest();
            (stops.row, stops.controller) = (Row::Approach, TemporaryController::new(2.0, 2.0, setpoint_pct));
            stops.step(raw_from_rest(position_pct)).unwrap();
            let setpoint_pct = stops.controller.setpoint_pct();
            assert!((setpoint_pct - expected).abs() < 0.002, "{position_pct} %: {setpoint_pct}, надо {expected}");
        }
    }

    /// Строка 3. Заслонка стоит на 50 % хода временной шкалы: два средних подряд совпали, пора прижать в 1,15 раза сильнее.
    /// Стоит на 15 %: это ещё не упор. Ползёт на 0,2 % за 100 мс: не остановилась, на 0,1 %: остановилась.
    #[test]
    fn where_the_throttle_has_stopped() {
        for (start_pct, per_average_pct, expected) in
            [(50.0, 0.0, Row::PressOpen), (15.0, 0.0, Row::Approach), (50.0, 0.2, Row::Approach), (50.0, 0.1, Row::PressOpen)]
        {
            let mut stops = after_rest();
            (stops.breakaway_voltage_v, stops.row, stops.row_ms) = (2.0, Row::Approach, 0);
            stops.controller = TemporaryController::new(2.0, 2.0, start_pct);
            let mut last_v = 0.0;
            for cycle in 0..200 {
                let position_pct = start_pct + per_average_pct * cycle as f32 / 100.0;
                let Progress::Running(Some(volts)) = stops.step(raw_from_rest(position_pct)).unwrap() else { panic!("{cycle}") };
                last_v = volts;
            }
            assert_eq!(stops.row, expected, "{start_pct} % и {per_average_pct} %");
            assert!(expected != Row::PressOpen || (stops.press_voltage_v - 1.15 * last_v).abs() < 1e-5);
        }
    }

    /// Заслонка стоит, I = 5,3 В, K = 0,125 В/%. За 200 мс задание ушло на 1 %, I выросло на 4 · 0,125 · 0,175 %·с. Прижать нужно
    /// с силой 1,15 · (5,3875 + 0,125) = 6,34 В: столько до паспорта нельзя (CAL-13).
    #[test]
    fn pressing_is_limited_too() {
        let mut stops = after_rest();
        (stops.row, stops.row_ms, stops.controller) = (Row::Approach, 0, TemporaryController::new(1.0, 5.3, 50.0));
        let found = (0..200).find_map(|_| stops.step(raw_from_rest(50.0)).err()).unwrap();
        assert_eq!((found.reason, found.limit), (CalibrationReason::ThrottleStuck, 6.0));
        assert!((found.measured - 6.34).abs() < 0.01, "{found:?}");
    }

    /// Строка 4. Прижали сильнее. Заслонка осталась на месте: упор, показания взяты за последние 50 мс. Сдвинулась на 0,2 %:
    /// ищем дальше.
    #[test]
    fn a_stop_does_not_move() {
        for (moved_pct, expected) in [(0.0, Row::SpringCloses), (0.1, Row::SpringCloses), (0.2, Row::Approach)] {
            let mut stops = after_rest();
            (stops.row, stops.row_ms, stops.press_voltage_v) = (Row::PressOpen, 0, 3.45);
            stops.last_place_pct = Some(stops.position_from_rest(raw_from_rest(97.0).map(f32::from)));
            for cycle in 0..100 {
                let pct = if cycle < 50 { 90.0 } else { 97.0 + moved_pct };
                assert_eq!(stops.step(raw_from_rest(pct)).unwrap(), Progress::Running(Some(3.45)));
            }
            assert_eq!(stops.row, expected, "{moved_pct}");
            assert!(expected != Row::SpringCloses || stops.open == raw_from_rest(97.0 + moved_pct).map(f32::from));
        }
    }

    /// Строка 5, CAL-12: от отключения моста до 2 % хода, ход считают от покоя. Можно от 50 до 200 мс.
    #[test]
    fn spring_closing_time() {
        for (closes_ms, expected) in [
            (110, Ok(110.0)),
            (50, Ok(50.0)),
            (200, Ok(200.0)),
            (49, Err(rejection(CalibrationReason::SpringTimeWrong, 49.0, 50.0))),
            (201, Err(rejection(CalibrationReason::SpringTimeWrong, 201.0, 200.0))),
            (5000, Err(rejection(CalibrationReason::SpringTimeWrong, 1000.0, 200.0))),
        ] {
            let mut stops = after_rest();
            (stops.row, stops.row_ms, stops.open) = (Row::SpringCloses, 0, OPEN.map(f32::from));
            // в цикле 0 мост отключают, показание этого цикла ещё старое
            let found = (0..2000).find_map(|time_ms| {
                let progress = stops.step(raw(if time_ms < closes_ms { 0.021 } else { 0.019 }));
                (stops.row == Row::RestAgain).then_some(Ok(stops.spring_closing_time_ms)).or(progress.err().map(Err))
            });
            assert_eq!(found, Some(expected), "{closes_ms} мс");
        }
    }

    /// Строка 5: положение по датчику с большим ходом. Другой почти не изменился и застрял открытым, ему здесь не верят.
    #[test]
    fn closing_is_judged_by_the_wider_sensor() {
        for stuck in [0, 1] {
            let mut stops = after_rest();
            (stops.row, stops.row_ms, stops.open) = (Row::SpringCloses, 0, OPEN.map(f32::from));
            stops.open[stuck] = f32::from(REST[stuck]) + 1000.0;
            let reading = |share: f32| {
                let mut reading = raw(share);
                reading[stuck] = REST[stuck] + 1000;
                reading
            };
            let closed = (0..400).position(|time_ms| {
                stops.step(reading(if time_ms < 110 { 0.5 } else { 0.0 })).unwrap();
                stops.row == Row::RestAgain
            });
            assert_eq!(closed, Some(110), "датчик {}", stuck + 1);
        }
    }

    /// Строка 7. К упору «закрыто» прижимают в 1,5 раза сильнее напряжения трогания, оно нарастает за 100 мс. Больше 6 В нельзя.
    #[test]
    fn pressing_to_the_closed_stop() {
        for (breakaway_voltage_v, press_v) in [(2.0, -3.0), (4.5, -6.0)] {
            let mut stops = after_rest();
            (stops.row, stops.row_ms, stops.open) = (Row::PressClosed, 0, OPEN.map(f32::from));
            (stops.rest_again, stops.breakaway_voltage_v) = (REST.map(f32::from), breakaway_voltage_v);
            for cycle in 1..400 {
                let Progress::Running(Some(volts)) = stops.step(REST).unwrap() else { panic!("{cycle}") };
                let expected = press_v * (cycle as f32 / 100.0).min(1.0);
                assert!((volts - expected).abs() < 1e-4, "{cycle}: {volts}, надо {expected}");
            }
            assert!(matches!(stops.step(REST), Ok(Progress::Done(_))));
        }
    }

    /// Шаг 1 до конца: упоры `closed` и `OPEN`, покой `rest`, шум датчиков.
    fn compare(rest: [f32; 2], closed: [f32; 2], open: [f32; 2], noise: [f32; 2]) -> Result<StopsFound, Rejection> {
        let stops = Stops { rest_again: rest, open, rest_noise: [1.0; 2], open_noise: noise, ..Stops::new() };
        stops.compare_stops(closed)
    }

    /// CAL-07, CAL-11, CAL-17. Ход датчиков 0,61 и 0,55 шкалы. Основной тот, у кого он больше относительно шума, по нему и
    /// положение покоя. Покой на 1,9 % можно, на 2,1 % нельзя.
    #[test]
    fn both_stops_are_known() {
        let (closed, open) = (REST.map(f32::from), OPEN.map(f32::from));
        for (noise, main_sensor, rest, rest_pct) in [
            ([10.0, 10.0], 1, [10_760.0, 50_000.0], 1.9),
            ([12.0, 10.0], 2, [10_000.0, 49_316.0], 1.9),
            ([0.5, 0.5], 1, [10_000.0, 50_000.0], 0.0),
        ] {
            let found = compare(rest, closed, open, noise).unwrap();
            assert_eq!(found.main_sensor, main_sensor);
            assert!((found.rest_pct - rest_pct).abs() < 1e-3, "{found:?}");
            let ends = [found.sensor_1, found.sensor_2].map(|ends| [ends.closed_raw, ends.open_raw]);
            assert_eq!(ends, [[10_000, 50_000], [50_000, 14_000]]);
        }
        let found = compare([10_840.0, 50_000.0], closed, open, [10.0; 2]).unwrap_err();
        assert_eq!((found.reason, found.limit), (CalibrationReason::RestPositionOpen, 2.0));
        assert!((found.measured - 2.1).abs() < 1e-3);
        // датчик 2 прошёл 0,29 шкалы вместо 0,3
        let found = compare(closed, closed, [50_000.0, 50_000.0 - 0.29 * 65_535.0], [10.0; 2]).unwrap_err();
        assert_eq!((found.reason, found.limit), (CalibrationReason::SensorTravelSmall, 0.3));
        assert!((found.measured - 0.29).abs() < 1e-5);
    }
}
