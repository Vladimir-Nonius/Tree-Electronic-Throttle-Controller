//! Стартовая проверка: пять этапов архитектуры (`docs/architecture.ru.md`, «Этапы стартовой проверки»).
//!
//! Она решает, куда регулятор ведёт заслонку, и запоминает причину неудачи. Уровень реакции назначает защита.
use crate::safety::limits::*;
use crate::safety::measurement::sensor_supply_ok;
use crate::safety::{AxisReading, BridgeStatus, Measured, Sensor, StartCheckResult};

/// Этапы архитектуры по порядку (STRT-17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stage {
    /// 1. Прижать к упору «закрыто» и сравнить датчики с паспортом.
    Press,
    /// 2. Попробовать сдвинуть.
    Try,
    /// 3. Открыть до упора.
    Open,
    /// 4. Отключить мост: закрывает пружина.
    SpringClose,
    /// 5. Включить мост на упоре «закрыто».
    Ready,
    Finished,
}

/// Стартовая проверка и её память.
#[derive(Clone, Copy, Debug)]
pub struct StartCheck {
    stage: Stage,
    /// Время этапа, мс.
    stage_ms: u32,
    /// Время всей проверки без ожидания, мс.
    total_ms: u32,
    failed_tries: u32,
    /// Напряжения не хватило, например водитель нажал стартер. Больше ни о чём не судим (STRT-22, STRT-23).
    supply_dipped: bool,
    /// Положения в начале этапа.
    stage_start: AxisReading,
    /// Где заслонка стояла на упоре «закрыто» после этапа 1.
    closed_pct: f32,
    pub result: StartCheckResult,
}

impl StartCheck {
    pub fn new() -> Self {
        Self {
            stage: Stage::Press,
            stage_ms: 0,
            total_ms: 0,
            failed_tries: 0,
            supply_dipped: false,
            stage_start: AxisReading::default(),
            closed_pct: 0.0,
            result: StartCheckResult::default(),
        }
    }

    /// После сброса процессора проверку не повторяют (STRT-20).
    pub fn already_finished() -> Self {
        Self { stage: Stage::Finished, ..Self::new() }
    }

    pub fn finished(&self) -> bool {
        self.stage == Stage::Finished
    }

    /// Один цикл проверки. Ответ: куда вести заслонку, % хода. `None`: мост нужно отключить.
    pub fn step(&mut self, measured: &Measured, bridge_off_ms: u32) -> Option<f32> {
        self.supply_dipped |= supply_dipped(measured);
        if self.must_wait(bridge_off_ms) {
            self.repeat_after_wait();
            return Some(0.0);
        }
        if self.stage_ms == 0 {
            self.stage_start = measured.position;
        }
        self.stage_ms = self.stage_ms.saturating_add(1);
        self.total_ms = self.total_ms.saturating_add(1);
        let lead_to_pct = self.where_to_lead();
        self.run_stage(measured);
        self.stop_when_too_long();
        lead_to_pct
    }

    /// Мост нужен, но отключён: ждём и время не считаем (STRT-07, STRT-14). После просадки не ждём: двигателю нужен воздух.
    fn must_wait(&self, bridge_off_ms: u32) -> bool {
        self.stage != Stage::SpringClose && bridge_off_ms > 0 && !self.supply_dipped
    }

    /// Пока мост был отключён, пружина закрыла заслонку: прерванный этап начинаем заново.
    fn repeat_after_wait(&mut self) {
        match self.stage {
            Stage::Try | Stage::Open => self.go_to(Stage::Try),
            stage => self.go_to(stage),
        }
    }

    fn go_to(&mut self, stage: Stage) {
        self.stage = stage;
        self.stage_ms = 0;
    }

    /// Куда вести заслонку на этом этапе (STRT-17).
    fn where_to_lead(&self) -> Option<f32> {
        match self.stage {
            Stage::Press | Stage::Ready | Stage::Finished => Some(0.0),
            Stage::Try | Stage::Open => Some(100.0),
            Stage::SpringClose => None,
        }
    }

    fn run_stage(&mut self, measured: &Measured) {
        let engine_stopped = measured.engine_stopped();
        match self.stage {
            Stage::Press | Stage::Try | Stage::Open | Stage::SpringClose if self.supply_dipped => self.go_to(Stage::Ready), // STRT-22
            Stage::Press => self.press(measured),
            Stage::Try | Stage::Open | Stage::SpringClose if !engine_stopped => self.go_to(Stage::Ready), // STRT-08, STRT-09
            Stage::Try => self.try_to_move(&measured.position),
            Stage::Open => self.open(&measured.position),
            Stage::SpringClose => self.spring_close(measured),
            Stage::Ready => self.get_ready(&measured.position),
            Stage::Finished => {}
        }
    }

    /// Этап 1: 100 мс прижимаем, затем сравниваем датчики с паспортом (STRT-10, STRT-17).
    fn press(&mut self, measured: &Measured) {
        let throttle = &measured.position;
        if moved_every_sensor(throttle, &self.stage_start, |change| change > STOP_TOLERANCE_PCT) {
            self.fail_motor(); // просили закрыть, а заслонка открывается
        } else if self.stage_ms >= START_PRESS_MS {
            self.compare_with_profile(throttle);
            self.closed_pct = throttle.pct.unwrap_or(0.0);
            self.go_to(if measured.engine_stopped() { Stage::Try } else { Stage::Ready });
        }
    }

    /// На упоре оба датчика обязаны показывать 0 ± 2 % (STRT-10).
    fn compare_with_profile(&mut self, throttle: &AxisReading) {
        let wrong = |position: f32| position.abs() > STOP_TOLERANCE_PCT;
        match (throttle.main_pct.map(wrong), throttle.backup_pct.map(wrong)) {
            (Some(true), Some(false)) => self.result.faulty_sensor = Some(Sensor::Main),
            (Some(false), Some(true)) => self.result.faulty_sensor = Some(Sensor::Backup),
            (Some(true), _) | (_, Some(true)) => self.result.stops_shifted = true,
            _ => {}
        }
    }

    /// Этап 2: заслонка должна сдвинуться больше чем на 2 % за 100 мс, иначе ещё попытка (STRT-13).
    fn try_to_move(&mut self, throttle: &AxisReading) {
        if moved_every_sensor(throttle, &self.stage_start, |change| change < -STOP_TOLERANCE_PCT) {
            self.fail_motor(); // просили открыть, а заслонка закрывается
        } else if moved_any_sensor(throttle, &self.stage_start, |change| change > STOP_TOLERANCE_PCT) {
            self.go_to(Stage::Open);
        } else if self.stage_ms >= START_TRY_MS {
            self.failed_tries = self.failed_tries.saturating_add(1);
            self.go_to(Stage::Try);
            if self.failed_tries >= START_RETRY_MAX {
                self.fail_motor();
            }
        }
    }

    /// Мотор не управляет заслонкой: проверка окончена, уровень назначит защита (STRT-11).
    fn fail_motor(&mut self) {
        self.result.motor_failed = true;
        self.go_to(Stage::Finished);
    }

    /// Этап 3: за 300 мс до упора «открыто» (STRT-15).
    fn open(&mut self, throttle: &AxisReading) {
        let fully_open = throttle.pct.is_some_and(|position| position >= 100.0 - STOP_TOLERANCE_PCT);
        if !fully_open && self.stage_ms < START_OPEN_TIME_MS {
            return;
        }
        self.result.travel_incomplete |= !fully_open;
        self.go_to(Stage::SpringClose);
    }

    /// Этап 4: пружина закрывает не дольше образца износа плюс 30 % (STRT-18).
    fn spring_close(&mut self, measured: &Measured) {
        let allowed_ms = measured.spring_reference_ms.map(|time| time * (1.0 + SPRING_TIME_TOLERANCE_PCT / 100.0));
        let too_long = allowed_ms.is_some_and(|allowed| self.stage_ms as f32 > allowed);
        let no_reference = allowed_ms.is_none() && self.stage_ms >= START_OPEN_TIME_MS;
        self.result.spring_slow |= too_long;
        if too_long || no_reference || self.is_closed(&measured.position) {
            self.go_to(Stage::Ready);
        }
    }

    /// Этап 5: мост включён, заслонка на упоре. Ждём её не дольше, чем прижимали (STRT-16, STRT-17).
    fn get_ready(&mut self, throttle: &AxisReading) {
        if self.is_closed(throttle) || self.stage_ms >= START_PRESS_MS {
            self.go_to(Stage::Finished);
        }
    }

    fn is_closed(&self, throttle: &AxisReading) -> bool {
        throttle.pct.is_some_and(|position| position <= self.closed_pct + STOP_TOLERANCE_PCT)
    }

    /// Проверку прерывали слишком часто: срок вышел, она не закончена (STRT-07).
    fn stop_when_too_long(&mut self) {
        if self.total_ms >= START_CHECK_TIME_MS && !self.finished() {
            self.result.travel_incomplete |= !self.supply_dipped;
            self.go_to(Stage::Finished);
        }
    }
}

/// Напряжения не хватает мотору, самому мосту или датчикам заслонки: судить по их поведению нельзя (STRT-22).
fn supply_dipped(measured: &Measured) -> bool {
    (measured.supply_valid && measured.supply_v < START_SUPPLY_MIN_V)
        || measured.bridge_status == BridgeStatus::Undervoltage
        || !sensor_supply_ok(measured.throttle_supply_v)
}

/// Перемещение каждого датчика с начала этапа. `None`: датчик недостоверен сейчас или был недостоверен тогда.
fn changes(now: &AxisReading, start: &AxisReading) -> [Option<f32>; 2] {
    let change = |now: Option<f32>, start: Option<f32>| Some(now? - start?);
    [change(now.main_pct, start.main_pct), change(now.backup_pct, start.backup_pct)]
}

/// Условие выполнено хотя бы по одному датчику.
fn moved_any_sensor(now: &AxisReading, start: &AxisReading, condition: impl Fn(f32) -> bool) -> bool {
    changes(now, start).into_iter().flatten().any(condition)
}

/// Условие выполнено по каждому достоверному датчику, и такой датчик есть. Один неверный датчик заслонку не отключит.
fn moved_every_sensor(now: &AxisReading, start: &AxisReading, condition: impl Fn(f32) -> bool) -> bool {
    let [main, backup] = changes(now, start);
    AxisReading { main_pct: main, backup_pct: backup, ..AxisReading::default() }.every_valid_sensor(condition)
}

#[cfg(test)]
mod tests {
    use super::super::tests::measured;
    use super::*;
    use crate::safety::StartKind;

    fn at(position: f32) -> AxisReading {
        AxisReading { main_pct: Some(position), backup_pct: Some(position), ..AxisReading::default() }
    }

    /// Код 56: просили закрыть, а заслонка открывается больше чем на 2 %. Находим сразу, не дожидаясь попыток.
    #[test]
    fn opening_instead_of_closing_fails_the_motor() {
        for (position, failed) in [(11.9, false), (12.1, true)] {
            let mut check = StartCheck { stage_start: at(10.0), stage_ms: 1, ..StartCheck::new() };
            check.press(&measured(position, StartKind::None));
            assert_eq!((check.result.motor_failed, check.finished()), (failed, failed), "{position}");
        }
    }

    /// STRT-13, код 56: просили открыть, а заслонка закрывается больше чем на 2 %. Открылась больше чем на 2 %: следующий этап.
    #[test]
    fn a_try_ends_when_the_throttle_moves() {
        for (position, stage, failed) in
            [(7.9, Stage::Finished, true), (8.1, Stage::Try, false), (11.9, Stage::Try, false), (12.1, Stage::Open, false)]
        {
            let mut check = StartCheck { stage_start: at(10.0), ..at_stage(Stage::Try, 1) };
            check.try_to_move(&at(position));
            assert_eq!((check.stage, check.result.motor_failed), (stage, failed), "{position}");
        }
    }

    fn at_stage(stage: Stage, stage_ms: u32) -> StartCheck {
        StartCheck { stage, stage_ms, ..StartCheck::new() }
    }

    /// STRT-17: этапы 1 и 5 прижимают, 2 и 3 открывают, на четвёртом мост отключён.
    #[test]
    fn where_each_stage_leads() {
        let stages = [Stage::Press, Stage::Try, Stage::Open, Stage::SpringClose, Stage::Ready];
        let leads = stages.map(|stage| at_stage(stage, 1).where_to_lead());
        assert_eq!(leads, [Some(0.0), Some(100.0), Some(100.0), None, Some(0.0)]);
    }

    /// STRT-10: на упоре каждый датчик показывает 0 ± 2 %. Неверен один: виноват он. Оба или единственный: сместились упоры.
    #[test]
    fn sensors_at_the_closed_stop() {
        for (main_pct, backup_pct, faulty_sensor, stops_shifted) in [
            (Some(1.9), Some(-1.9), None, false),
            (Some(2.1), Some(0.0), Some(Sensor::Main), false),
            (Some(0.0), Some(-2.1), Some(Sensor::Backup), false),
            (Some(-2.1), Some(2.1), None, true),
            (None, Some(2.1), None, true),
            (Some(-2.1), None, None, true),
            (None, None, None, false),
        ] {
            let mut check = StartCheck::new();
            check.compare_with_profile(&AxisReading { main_pct, backup_pct, ..AxisReading::default() });
            let found = (check.result.faulty_sensor, check.result.stops_shifted);
            assert_eq!(found, (faulty_sensor, stops_shifted), "{main_pct:?} {backup_pct:?}");
        }
    }

    /// STRT-08: прижали, а двигатель уже вращается: открывать нельзя ни на один цикл. Где заслонка стояла, помним: от этого
    /// места отсчитывают «закрылась».
    #[test]
    fn what_follows_the_pressing() {
        for (engine_rpm, stage) in [(0.0, Stage::Try), (1.0, Stage::Ready)] {
            let mut check = StartCheck { stage_start: at(1.5), ..at_stage(Stage::Press, START_PRESS_MS) };
            check.press(&Measured { engine_rpm, ..measured(1.5, StartKind::None) });
            assert_eq!(check.stage, stage);
            let closed = [3.4, 3.6].map(|position| check.is_closed(&measured(position, StartKind::None).position));
            assert_eq!(closed, [true, false]);
        }
    }

    /// STRT-15: полный ход это не меньше 98 % за 300 мс.
    #[test]
    fn full_travel_in_time() {
        for (position, stage_ms, stage, incomplete) in [
            (Some(98.1), 10, Stage::SpringClose, false),
            (Some(97.9), 299, Stage::Open, false),
            (Some(97.9), 300, Stage::SpringClose, true),
            (None, 300, Stage::SpringClose, true),
        ] {
            let mut check = at_stage(Stage::Open, stage_ms);
            check.open(&AxisReading { pct: position, ..AxisReading::default() });
            assert_eq!((check.stage, check.result.travel_incomplete), (stage, incomplete), "{position:?} {stage_ms} мс");
        }
    }

    /// STRT-18: образец 100 мс и ещё 30 %. Образца нет: ждём 300 мс и пружину не судим.
    #[test]
    fn spring_time_against_the_reference() {
        for (spring_reference_ms, stage_ms, position, stage, slow) in [
            (Some(100.0), 130, 50.0, Stage::SpringClose, false),
            (Some(100.0), 131, 50.0, Stage::Ready, true),
            (Some(100.0), 60, 1.0, Stage::Ready, false),
            (None, 299, 50.0, Stage::SpringClose, false),
            (None, 300, 50.0, Stage::Ready, false),
        ] {
            let mut check = at_stage(Stage::SpringClose, stage_ms);
            check.spring_close(&Measured { spring_reference_ms, ..measured(position, StartKind::None) });
            let found = (check.stage, check.result.spring_slow);
            assert_eq!(found, (stage, slow), "{spring_reference_ms:?} {stage_ms} мс");
        }
    }

    /// Этап 5 заканчивается, когда заслонка закрыта или прошло 100 мс. Положение неизвестно: это не «закрыта».
    #[test]
    fn when_the_check_is_over() {
        for (position, stage_ms, finished) in
            [(Some(1.0), 1, true), (Some(50.0), 99, false), (Some(50.0), 100, true), (None, 99, false)]
        {
            let mut check = at_stage(Stage::Ready, stage_ms);
            check.get_ready(&AxisReading { pct: position, ..AxisReading::default() });
            assert_eq!(check.finished(), finished, "{position:?} {stage_ms} мс");
        }
    }

    /// STRT-07: вся проверка не дольше 1200 мс. Не успела: полный ход не проверен. После просадки сети это не неисправность.
    #[test]
    fn the_whole_check_has_a_deadline() {
        for (total_ms, supply_dipped, finished, incomplete) in
            [(1199, false, false, false), (1200, false, true, true), (1200, true, true, false)]
        {
            let mut check = StartCheck { total_ms, supply_dipped, ..at_stage(Stage::Open, 1) };
            check.stop_when_too_long();
            assert_eq!((check.finished(), check.result.travel_incomplete), (finished, incomplete), "{total_ms} мс");
        }
    }

    /// STRT-23: этап 3 закончился при исправной сети, затем водитель нажал стартер, а заслонка так и не закрылась. Неполный ход
    /// нашли до просадки: он остаётся. Ход был полный: просадка ничего не добавляет. Проверка заканчивается сама, через
    /// 100 мс этапа 5, или раньше выходит её срок, 1200 мс.
    #[test]
    fn a_supply_dip_keeps_what_was_found() {
        for (position_pct, travel_incomplete) in [(80.0, true), (98.1, false)] {
            for (total_ms, ends_ms) in [(500, 602), (1150, 1200)] {
                let mut check = StartCheck { total_ms, ..at_stage(Stage::Open, START_OPEN_TIME_MS - 1) };
                check.step(&measured(position_pct, StartKind::None), 0);
                let found = StartCheckResult { travel_incomplete, ..StartCheckResult::default() };
                assert_eq!((check.stage, check.result), (Stage::SpringClose, found));
                let dipped = Measured { supply_v: 8.0, ..measured(position_pct, StartKind::None) };
                while !check.finished() {
                    check.step(&dipped, 0);
                }
                assert_eq!((check.total_ms, check.result), (ends_ms, found), "{position_pct} %");
            }
        }
    }
}
