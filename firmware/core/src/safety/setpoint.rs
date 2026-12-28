//! Формирование задания: на сколько процентов открыть заслонку.
//!
//! ```text
//! запрос  = большее из ( положение ручки + добавка ЭБУ, наименьшее задание )
//! задание = меньшее из ( запрос, положение ручки + 10 %, предел уровня реакции, предел после отключения моста )
//! ```
//!
//! Предел может только уменьшить задание.
use super::faults::{Decay, FaultCounter};
use super::limits::*;
use super::retained::{Reader, Writer};
use super::{Measured, Previous, Setpoint, StartKind, flow_mark};

/// Наибольшее уменьшение предела за цикл, % хода (SETP-15).
const CLOSING_STEP_PCT: f32 = 100.0 / CLOSING_TIME_MS as f32;
/// Увеличение ползучего положения за цикл, % хода (SETP-13).
const CRAWL_STEP_PCT: f32 = CRAWL_POSITION_PCT / NO_CAN_RISE_MS as f32;

/// Формирование задания и его память.
#[derive(Debug)]
pub struct SetpointGenerator {
    /// Основной запрос: положение ручки, последнее достоверное.
    main_request_pct: f32,
    setpoint_pct: f32,
    level_limit: LevelLimit,
    bridge_limit: BridgeLimit,
    ecu_floor: EcuFloor,
    crawl: Crawl,
}

impl SetpointGenerator {
    /// Без сохранённого состояния: просить нечего, ползучий режим не разрешён.
    pub fn blank() -> Self {
        Self {
            main_request_pct: 0.0,
            setpoint_pct: 0.0,
            level_limit: LevelLimit { limit_pct: None, last_level: 0 },
            bridge_limit: BridgeLimit::new(None),
            ecu_floor: EcuFloor::new(),
            crawl: Crawl { grip_never_valid: false, crawl_setpoint_pct: 0.0 },
        }
    }

    /// Зажигание включили: достоверной ручки в этой поездке ещё не было (SETP-13).
    fn new_ride() -> Self {
        Self { crawl: Crawl { grip_never_valid: true, crawl_setpoint_pct: 0.0 }, ..Self::blank() }
    }

    /// Один цикл формирования задания (SETP-01).
    pub fn step(&mut self, cycle: u32, measured: &Measured, previous: &Previous) -> Setpoint {
        if measured.start_kind == StartKind::Ignition {
            *self = Self::new_ride();
        }
        self.update_main_request(measured);
        let request = self.request(measured);
        let limited = self.apply_limits(request, measured, previous);
        let crawling = self.crawl.update(measured);
        self.setpoint_pct = crawling.unwrap_or(limited).clamp(0.0, SETPOINT_MAX_PCT); // SETP-17
        Setpoint { setpoint_pct: self.setpoint_pct, flow_mark_2: flow_mark(cycle, 2) }
    }

    /// Основной запрос: положение ручки, а пока оно недостоверно, прежний запрос (SETP-02).
    /// Ручка не бывает отпущена больше, чем полностью, поэтому меньше нуля не бывает и запрос.
    fn update_main_request(&mut self, measured: &Measured) {
        if let Some(position) = measured.grip.pct.filter(|_| measured.grip.valid) {
            self.main_request_pct = position.max(0.0);
        }
    }

    /// Запрос: ручка с добавкой ЭБУ, но не меньше наименьшего задания (SETP-01, SETP-12, SETP-14).
    fn request(&mut self, measured: &Measured) -> f32 {
        let addition = if measured.request_valid { measured.add_request_pct.clamp(0.0, OPEN_OVER_GRIP_MAX_PCT) } else { 0.0 };
        let floor = self.ecu_floor.update(measured.request_valid, addition);
        (self.main_request_pct + addition).max(floor).min(self.main_request_pct + OPEN_OVER_GRIP_MAX_PCT)
    }

    /// Применить пределы: действует наименьший (SETP-03…SETP-09).
    fn apply_limits(&mut self, request: f32, measured: &Measured, previous: &Previous) -> f32 {
        let level_limit = self.level_limit.update(previous.reaction_level, self.setpoint_pct, self.main_request_pct);
        let position = measured.position.pct.filter(|_| measured.position.valid);
        let grip_now = measured.grip.measured_now.then_some(self.main_request_pct);
        let bridge_limit = self.bridge_limit.update(previous.bridge_off_ms, position, grip_now);
        request.min(level_limit.unwrap_or(SETPOINT_MAX_PCT)).min(bridge_limit.unwrap_or(SETPOINT_MAX_PCT))
    }

    /// Сохранить то, что нельзя определить заново (STRT-05).
    pub fn save(&self, to: &mut Writer) {
        to.f32(self.main_request_pct);
        to.f32(self.setpoint_pct);
        to.optional_f32(self.level_limit.limit_pct);
        to.u8(self.level_limit.last_level);
        to.optional_f32(self.bridge_limit.limit_pct);
        self.ecu_floor.save(to);
        to.bool(self.crawl.grip_never_valid);
        to.f32(self.crawl.crawl_setpoint_pct);
    }

    /// Восстановить после сброса (STRT-05).
    pub fn load(from: &mut Reader) -> Option<Self> {
        Some(Self {
            main_request_pct: from.f32()?,
            setpoint_pct: from.f32()?,
            level_limit: LevelLimit { limit_pct: from.optional_f32()?, last_level: from.u8()? },
            bridge_limit: BridgeLimit::new(from.optional_f32()?),
            ecu_floor: EcuFloor::load(from)?,
            crawl: Crawl { grip_never_valid: from.bool()?, crawl_setpoint_pct: from.f32()? },
        })
    }
}

// ---------------------------------------------------------------- предел уровня реакции

/// Предел, который назначает уровень реакции.
#[derive(Clone, Copy, Debug)]
struct LevelLimit {
    /// `None`: предела нет.
    limit_pct: Option<f32>,
    last_level: u8,
}

impl LevelLimit {
    fn update(&mut self, reaction_level: u8, setpoint_pct: f32, main_request_pct: f32) -> Option<f32> {
        self.limit_pct = match reaction_level {
            0 => self.keep_until_request_drops(main_request_pct),
            1 => Some(self.limp(setpoint_pct)),
            _ => Some(self.controlled_closing(setpoint_pct)),
        };
        self.last_level = reaction_level;
        self.limit_pct
    }

    /// Предел сняли. Он действует, пока запрос не станет меньше него: задание не возрастает само (SETP-07).
    fn keep_until_request_drops(&self, main_request_pct: f32) -> Option<f32> {
        self.limit_pct.filter(|limit| main_request_pct >= *limit)
    }

    /// Уровень 1: плавно до ограниченного режима (SETP-03, SETP-15).
    fn limp(&self, setpoint_pct: f32) -> f32 {
        let from = self.limit_pct.unwrap_or(setpoint_pct);
        (from - CLOSING_STEP_PCT).max(LIMP_SETPOINT_MAX_PCT)
    }

    /// Уровень 2 и выше: от текущего задания плавно до ползучего положения (SETP-04, SETP-15).
    /// Если задание уже меньше ползучего, предел остаётся на нём и не возрастает (SETP-06).
    fn controlled_closing(&self, setpoint_pct: f32) -> f32 {
        let from = match self.limit_pct {
            Some(limit) if self.last_level >= 2 => limit,
            _ => setpoint_pct,
        };
        if from <= CRAWL_POSITION_PCT { from } else { (from - CLOSING_STEP_PCT).max(CRAWL_POSITION_PCT) }
    }
}

// ---------------------------------------------------------------- возврат тяги после отключения моста

/// Предел «не выше, чем заслонка стояла в момент включения моста».
#[derive(Clone, Copy, Debug)]
struct BridgeLimit {
    /// `None`: предела нет.
    limit_pct: Option<f32>,
    /// Сколько времени водитель уже просит не больше предела. Сброс процессора начинает счёт заново.
    released: FaultCounter,
}

impl BridgeLimit {
    const fn new(limit_pct: Option<f32>) -> Self {
        Self { limit_pct, released: FaultCounter::new() }
    }

    /// Пока мост отключён дольше 50 мс, предел следует за заслонкой. Мост включили: предел застыл (SETP-08, SETP-09).
    /// Снимает его только водитель: уменьшает запрос до предела или отпускает ручку (SETP-18), и дольше 50 мс без перерыва:
    /// одно ошибочное показание тягу не вернёт (SETP-21).
    /// `grip_now`: запрос по показанию этого цикла. Нет показания, значит неизвестно, отпущена ли ручка (SETP-20).
    fn update(&mut self, bridge_off_ms: u32, position: Option<f32>, grip_now: Option<f32>) -> Option<f32> {
        if bridge_off_ms > BRIDGE_OFF_MAX_MS {
            *self = Self::new(Some(position.unwrap_or(0.0).max(0.0)));
        } else if let Some(limit) = self.limit_pct {
            let released_now = grip_now.is_some_and(|request| request <= limit.max(GRIP_ZERO_TOLERANCE_PCT));
            if self.released.update(released_now, GRIP_RELEASE_TIME_MS, Decay::AtOnce) {
                *self = Self::new(None);
            }
        }
        self.limit_pct
    }
}

// ---------------------------------------------------------------- наименьшее задание без связи с ЭБУ

/// Наименьшее задание. Со связью ноль, без связи плавно возрастает, чтобы двигатель не заглох.
#[derive(Clone, Copy, Debug)]
struct EcuFloor {
    floor_pct: f32,
    /// Изменение за цикл, % хода.
    step_pct: f32,
    link_ok: bool,
    last_addition_pct: f32,
}

impl EcuFloor {
    const fn new() -> Self {
        Self { floor_pct: 0.0, step_pct: 0.0, link_ok: true, last_addition_pct: 0.0 }
    }

    fn update(&mut self, link_ok: bool, addition_pct: f32) -> f32 {
        if self.link_ok && !link_ok {
            self.start_rise();
        }
        if !self.link_ok && link_ok {
            self.start_fall();
        }
        self.link_ok = link_ok;
        if link_ok {
            self.last_addition_pct = addition_pct;
        }
        self.floor_pct = (self.floor_pct + self.step_pct).clamp(0.0, NO_CAN_SETPOINT_MIN_PCT);
        self.floor_pct
    }

    /// Связь потеряна: за 2 с от последней добавки до 10 % (SETP-10).
    fn start_rise(&mut self) {
        self.floor_pct = self.floor_pct.max(self.last_addition_pct);
        self.step_pct = (NO_CAN_SETPOINT_MIN_PCT - self.floor_pct) / NO_CAN_RISE_MS as f32;
    }

    /// Связь восстановлена: за то же время до нуля (SETP-11).
    fn start_fall(&mut self) {
        self.step_pct = -self.floor_pct / NO_CAN_RISE_MS as f32;
    }

    fn save(&self, to: &mut Writer) {
        to.f32(self.floor_pct);
        to.f32(self.step_pct);
        to.bool(self.link_ok);
        to.f32(self.last_addition_pct);
    }

    fn load(from: &mut Reader) -> Option<Self> {
        Some(Self { floor_pct: from.f32()?, step_pct: from.f32()?, link_ok: from.bool()?, last_addition_pct: from.f32()? })
    }
}

// ---------------------------------------------------------------- ползучий режим

/// Ручка не работает с самого включения зажигания: доехать можно на ползучем положении.
#[derive(Clone, Copy, Debug)]
struct Crawl {
    grip_never_valid: bool,
    crawl_setpoint_pct: f32,
}

impl Crawl {
    /// Двигатель запущен: плавно открыть до ползучего положения. Остальные пределы не действуют (SETP-13).
    /// `None`: ползучий режим не начат.
    fn update(&mut self, measured: &Measured) -> Option<f32> {
        if measured.grip.valid {
            *self = Self { grip_never_valid: false, crawl_setpoint_pct: 0.0 };
        }
        let engine_running = measured.engine_rpm_valid && measured.engine_rpm > ENGINE_RUNNING_RPM;
        if self.grip_never_valid && engine_running {
            self.crawl_setpoint_pct = (self.crawl_setpoint_pct + CRAWL_STEP_PCT).min(CRAWL_POSITION_PCT);
        }
        (self.crawl_setpoint_pct > 0.0).then_some(self.crawl_setpoint_pct)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Уровень 1 при задании 80 %: за 800 мс весь ход, значит 50 % за 400 мс. Предел останавливается на 30 %.
    #[test]
    fn limp_limit_moves_smoothly() {
        let mut limit = LevelLimit { limit_pct: None, last_level: 0 };
        assert_eq!(limit.update(1, 80.0, 80.0), Some(79.875));
        for _ in 1..400 {
            limit.update(1, 80.0, 80.0);
        }
        assert_eq!(limit.update(1, 80.0, 80.0), Some(30.0));
        assert_eq!(limit.update(1, 10.0, 10.0), Some(30.0));
    }

    /// Уровень снят, ручка на 60 %: предел 30 % держится. Ручка на 29 %: предела нет.
    #[test]
    fn removed_limit_waits_for_driver() {
        let mut limit = LevelLimit { limit_pct: Some(30.0), last_level: 1 };
        assert_eq!(limit.update(0, 30.0, 60.0), Some(30.0));
        assert_eq!(limit.update(0, 30.0, 29.0), None);
        assert_eq!(limit.update(0, 29.0, 60.0), None);
    }

    /// Уровень 2: от 40 % до ползучих 15 % и не выше. От 7 % остаётся 7 %.
    #[test]
    fn controlled_closing_never_rises() {
        let mut limit = LevelLimit { limit_pct: None, last_level: 0 };
        assert_eq!(limit.update(2, 40.0, 40.0), Some(39.875));
        for _ in 0..1000 {
            limit.update(2, 40.0, 40.0);
        }
        assert_eq!(limit.update(2, 40.0, 40.0), Some(15.0));

        let mut closed = LevelLimit { limit_pct: Some(30.0), last_level: 1 };
        assert_eq!(closed.update(2, 7.0, 7.0), Some(7.0));
        assert_eq!(closed.update(2, 15.0, 7.0), Some(7.0));
    }

    /// Держать ручку на месте. Ответ: предел в последнем цикле.
    fn hold(limit: &mut BridgeLimit, grip_now: Option<f32>, time_ms: u32) -> Option<f32> {
        (0..time_ms).map(|_| limit.update(0, Some(18.0), grip_now)).last().unwrap()
    }

    /// Мост отключён 51 мс: предел следует за заслонкой 40 → 20 %. Включили: 20 % до отпускания ручки.
    #[test]
    fn thrust_returns_only_by_driver() {
        let mut limit = BridgeLimit::new(None);
        assert_eq!(limit.update(50, Some(40.0), Some(60.0)), None);
        assert_eq!(limit.update(51, Some(40.0), Some(60.0)), Some(40.0));
        assert_eq!(limit.update(52, Some(20.0), Some(60.0)), Some(20.0));
        assert_eq!(limit.update(0, Some(18.0), Some(60.0)), Some(20.0));
        assert_eq!(hold(&mut limit, None, 200), Some(20.0)); // показания ручки нет: предел остаётся
        assert_eq!(hold(&mut limit, Some(20.0), 51), None);
        assert_eq!(hold(&mut limit, Some(60.0), 1), None);
    }

    /// SETP-21: ручка отпущена 50 мс, и одно показание этому противоречит или его нет. Счёт начинается заново.
    #[test]
    fn release_must_last_without_a_break() {
        for interruption in [Some(60.0), None] {
            let mut limit = BridgeLimit::new(Some(20.0));
            assert_eq!(hold(&mut limit, Some(0.0), 50), Some(20.0));
            assert_eq!(hold(&mut limit, interruption, 1), Some(20.0));
            assert_eq!(hold(&mut limit, Some(0.0), 50), Some(20.0));
            assert_eq!(hold(&mut limit, Some(0.0), 1), None);
        }
        // Мост снова отключали: прежние 50 мс не считаются.
        let mut limit = BridgeLimit::new(Some(20.0));
        hold(&mut limit, Some(0.0), 50);
        limit.update(BRIDGE_OFF_MAX_MS + 1, Some(10.0), Some(0.0));
        assert_eq!(hold(&mut limit, Some(0.0), 50), Some(10.0));
    }

    /// Заслонка закрылась до 0 %: предел 0 %, снимает его ручка не больше 5 %. Нет положения: предел тоже 0 %.
    #[test]
    fn closed_throttle_limit_released_at_tolerance() {
        let mut limit = BridgeLimit::new(None);
        assert_eq!(limit.update(500, None, Some(60.0)), Some(0.0));
        assert_eq!(hold(&mut limit, Some(5.1), 200), Some(0.0));
        assert_eq!(hold(&mut limit, Some(5.0), 51), None);
    }

    /// Последняя добавка 4 %, связь пропала: через 1 с 7 %, через 2 с 10 %. Вернулась: через 1 с 5 %, через 2 с 0 %.
    #[test]
    fn ecu_floor_rises_and_falls() {
        let near = |value: f32, expected: f32| (value - expected).abs() < 0.02;
        let mut floor = EcuFloor::new();
        assert_eq!(floor.update(true, 4.0), 0.0);
        let mut run = |link_ok: bool, time_ms: u32| (0..time_ms).map(|_| floor.update(link_ok, 0.0)).last().unwrap();
        assert!(near(run(false, 1000), 7.0));
        assert!(near(run(false, 1000), 10.0));
        assert!(near(run(false, 5000), 10.0));
        assert!(near(run(true, 1000), 5.0));
        assert!(near(run(true, 1001), 0.0));
    }
}
