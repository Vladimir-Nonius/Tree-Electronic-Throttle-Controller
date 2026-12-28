//! Регулятор: сколько вольт подать на мотор, чтобы заслонка пришла туда, куда требует задание.
//!
//! Формулы, причины и числа: `docs/regulator.ru.md`. Шаг главы это одна функция, порядок шагов в [`PositionController::step`].
//! Рядом с именем величины стоит её буква из главы. Плюс открывает заслонку, минус закрывает.
use super::{S_PER_MS, limit};
use crate::chisla::sqrt;
use crate::safety::limits::*;
use crate::safety::{TRAVEL_POINTS, ThrottleProfile};

/// dt: период цикла, с.
const CYCLE_S: f32 = CYCLE_PERIOD_MS as f32 * S_PER_MS;

/// Что регулятор получает в каждом цикле, кроме физического паспорта.
#[derive(Clone, Copy, Debug)]
pub struct PositionControllerInputs {
    /// r: куда вести заслонку. В штатном режиме задание, в стартовой проверке 0 или 100 %.
    pub setpoint_pct: f32,
    /// x: положение заслонки.
    pub position_pct: f32,
    /// v: скорость заслонки.
    pub velocity_pct_s: f32,
    /// U_c: напряжение сети.
    pub supply_v: f32,
    /// U_min и U_max: границы напряжения мотора.
    pub motor_voltage_min_v: f32,
    pub motor_voltage_max_v: f32,
}

/// Состояние регулятора, `position_controller_state`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    /// Задание движется: ведём заслонку непрерывно.
    Tracking,
    /// Задание неподвижно: исправляем ошибку короткими импульсами.
    ImpulsePositioning,
    /// Задание и заслонка у упора «закрыто»: заслонку удерживает пружина.
    AtStop,
}

/// Регулятор и его память.
#[derive(Clone, Copy, Debug)]
pub struct PositionController {
    // Подготовка: вычислено по паспорту в цикле события старта, в пути не изменяется.
    /// K_p: коэффициент обратной связи, В/%.
    position_gain: f32,
    /// T: на сколько вперёд смотрит ошибка с упреждением.
    lookahead_ms: f32,
    /// U_h: столько вольт хватит удержать заслонку в любом положении.
    holding_max_v: f32,
    /// τ: задержка мотора.
    motor_delay_ms: f32,
    /// k_m: поправка силы мотора. Сохраняется, когда регулятор начинает заново.
    motor_gain: f32,
    // Память шагов 1, 3, 4 и 5. Начинается заново вместе с регулятором.
    filter: SetpointFilter,
    travel: Travel,
    friction: Friction,
    /// H_a прошлого цикла.
    spring_comp_v: f32,
}

impl PositionController {
    /// Цикл события старта: k_m = 1, g по паспорту.
    pub fn new(profile: &ThrottleProfile) -> Self {
        let motor_time_ms = profile.inertia / (profile.back_emf + profile.viscosity) / S_PER_MS;
        let motor_delay_ms = limit(profile.motor_delay_ms, 0.0, MOTOR_DELAY_MAX_MS);
        Self {
            position_gain: profile.inertia * (POSITION_BANDWIDTH_RAD_S * POSITION_BANDWIDTH_RAD_S),
            lookahead_ms: limit(LOOKAHEAD_SHARE * motor_time_ms, LOOKAHEAD_MIN_MS, LOOKAHEAD_MAX_MS),
            holding_max_v: holding_max_v(profile),
            motor_delay_ms,
            motor_gain: 1.0,
            filter: SetpointFilter::standing_at(0.0),
            travel: Travel::standing_at(0.0),
            friction: Friction::new(profile, motor_delay_ms),
            spring_comp_v: 0.0,
        }
    }

    /// Поправка силы мотора дошла до своей границы (CTRL-14).
    pub fn gain_at_limit(&self) -> bool {
        self.motor_gain <= MOTOR_GAIN_MIN || self.motor_gain >= MOTOR_GAIN_MAX
    }

    /// Один цикл: шесть шагов по порядку. Ответ: `motor_voltage_request_v`, ещё не ограниченное (CTRL-19).
    ///
    /// `start_again`: перед этим циклом регулятор не вёл заслонку (CTRL-20).
    pub fn step(&mut self, profile: &ThrottleProfile, inputs: &PositionControllerInputs, start_again: bool) -> f32 {
        if start_again {
            self.start_again(inputs.position_pct);
        }
        let setpoint = self.smooth_setpoint(profile, inputs);
        let error = self.position_error(&setpoint, inputs);
        let state = self.travel.choose_state(&setpoint, inputs.position_pct, profile.rest_pct);
        let friction_share = self.friction.overcome(state, self.travel.travel_direction, &setpoint, &error, inputs);
        let voltage = self.motor_voltage(profile, state, &setpoint, &error, friction_share, inputs);
        self.adapt_motor_gain(profile, &setpoint, &error, friction_share, &voltage, inputs);
        voltage.request_v
    }

    /// Начать с действительного положения заслонки, поэтому рывка нет (CTRL-03). k_m и g сохраняются.
    fn start_again(&mut self, position_pct: f32) {
        let setpoint_pct = limit(position_pct, 0.0, 100.0);
        self.filter = SetpointFilter::standing_at(setpoint_pct);
        self.travel = Travel::standing_at(setpoint_pct);
        self.friction.start_again(position_pct);
        self.spring_comp_v = 0.0;
    }

    /// Шаг 1. Сгладить задание: где заслонка должна быть сейчас и с какой скоростью двигаться.
    fn smooth_setpoint(&mut self, profile: &ThrottleProfile, inputs: &PositionControllerInputs) -> SmoothSetpoint {
        let spare_v = inputs.supply_v - self.motor_gain * self.holding_max_v;
        let volts_per_speed = profile.back_emf + self.motor_gain * profile.viscosity;
        let rate_limit_pct_s = limit(SPEED_SHARE * spare_v / volts_per_speed, SETPOINT_RATE_MIN, SETPOINT_RATE_MAX);
        self.filter.step(inputs.setpoint_pct, rate_limit_pct_s, self.motor_delay_ms)
    }

    /// Шаг 2. Вычислить ошибку: насколько заслонка отличается от задания, на которое она уже успела ответить.
    fn position_error(&self, setpoint: &SmoothSetpoint, inputs: &PositionControllerInputs) -> PositionError {
        let pct = setpoint.delayed_pct - inputs.position_pct;
        let error_rate_pct_s = setpoint.delayed_rate_pct_s - inputs.velocity_pct_s;
        PositionError { pct, pred_pct: pct + error_rate_pct_s * self.lookahead_ms * S_PER_MS }
    }

    /// Шаг 5. Вычислить напряжение: сложить всё, что мотор должен преодолеть.
    fn motor_voltage(
        &mut self,
        profile: &ThrottleProfile,
        state: State,
        setpoint: &SmoothSetpoint,
        error: &PositionError,
        friction_share: f32,
        inputs: &PositionControllerInputs,
    ) -> Voltage {
        let at_stop = state == State::AtStop;
        self.spring_comp_v = if at_stop {
            self.spring_comp_v - limit(self.spring_comp_v, -CLOSED_DECAY_V, CLOSED_DECAY_V)
        } else {
            profile.spring_at(setpoint.filt_pct)
        };
        let cogging_comp_v = if at_stop { 0.0 } else { self.cogging_comp_v(profile, inputs) };
        let motion_v = profile.inertia * setpoint.accel_pct_s2
            + profile.viscosity * setpoint.rate_pct_s
            + self.spring_comp_v
            + cogging_comp_v;
        let correction_v =
            if at_stop { 0.0 } else { profile.friction_at(setpoint.filt_pct) * friction_share + self.position_gain * error.pct };
        let request_v = self.motor_gain * (motion_v + correction_v) + profile.back_emf * setpoint.rate_pct_s;
        Voltage { motion_v, request_v }
    }

    /// C_a: магниты мотора там, где заслонка окажется через время задержки. На большой скорости их не компенсируют.
    fn cogging_comp_v(&self, profile: &ThrottleProfile, inputs: &PositionControllerInputs) -> f32 {
        let delay_s = self.motor_delay_ms * S_PER_MS;
        let fade_speed = limit(profile.cogging_period_pct * COGGING_PHASE_SHARE / delay_s, COGGING_SPEED_MIN, COGGING_SPEED_MAX);
        let ahead_pct = limit(inputs.position_pct + inputs.velocity_pct_s * delay_s, 0.0, 100.0);
        profile.cogging_at(ahead_pct) * limit(2.0 - inputs.velocity_pct_s.abs() / fade_speed, 0.0, 1.0)
    }

    /// Шаг 6. Уточнить силу мотора: обратная связь в движении всё время добавляет напряжение, значит, мотор ослаб (CTRL-06).
    fn adapt_motor_gain(
        &mut self,
        profile: &ThrottleProfile,
        setpoint: &SmoothSetpoint,
        error: &PositionError,
        friction_share: f32,
        voltage: &Voltage,
        inputs: &PositionControllerInputs,
    ) {
        let within_limits = (inputs.motor_voltage_min_v..=inputs.motor_voltage_max_v).contains(&voltage.request_v);
        let moves = setpoint.rate_pct_s.abs() > ADAPT_SPEED_MIN;
        let far_from_stops = setpoint.filt_pct > ADAPT_POS_MIN && setpoint.filt_pct < ADAPT_POS_MAX;
        if !(within_limits && moves && far_from_stops && error.pct.abs() < ADAPT_ERROR_MAX) {
            return;
        }
        let friction_v = profile.friction_at(setpoint.filt_pct);
        let direction = sign(setpoint.rate_pct_s);
        let expected_v = voltage.motion_v + friction_v * direction;
        let added_v = self.motor_gain * (friction_v * (friction_share - direction) + self.position_gain * error.pct);
        let weight = expected_v / (expected_v * expected_v + ADAPT_VOLTAGE_V * ADAPT_VOLTAGE_V);
        let gain = self.motor_gain + CYCLE_S / ADAPT_TIME_S * added_v * weight;
        self.motor_gain = limit(gain, MOTOR_GAIN_MIN, MOTOR_GAIN_MAX);
    }
}

/// U_h: наибольшая по ходу сумма H и F.
fn holding_max_v(profile: &ThrottleProfile) -> f32 {
    let step_pct = 100.0 / (TRAVEL_POINTS as f32 - 1.0);
    let points = (0..TRAVEL_POINTS).map(|index| index as f32 * step_pct);
    points.map(|position| profile.spring_at(position) + profile.friction_at(position)).fold(0.0, f32::max)
}

/// «знак» документа: −1, 0 или +1.
fn sign(value: f32) -> f32 {
    if value > 0.0 {
        1.0
    } else if value < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// Напряжение, выход шага 5.
#[derive(Clone, Copy, Debug)]
struct Voltage {
    /// P: напряжение движения без трения.
    motion_v: f32,
    /// `motor_voltage_request_v`.
    request_v: f32,
}

/// Ошибка положения, выход шага 2.
#[derive(Clone, Copy, Debug)]
struct PositionError {
    /// e.
    pct: f32,
    /// e_p: какой ошибка станет через время T, если ничего не менять.
    pred_pct: f32,
}

// ---------------------------------------------------------------- шаг 1: сглаженное задание

/// Сглаженное задание, выход шага 1.
#[derive(Clone, Copy, Debug)]
struct SmoothSetpoint {
    /// r_f.
    filt_pct: f32,
    /// v_r.
    rate_pct_s: f32,
    /// a_r.
    accel_pct_s2: f32,
    /// r_d: r_f, каким оно было на задержку мотора раньше.
    delayed_pct: f32,
    /// v_d: его скорость.
    delayed_rate_pct_s: f32,
}

/// Длина одного скользящего среднего, циклов.
const FILTER_SIZE: usize = FILTER_WINDOW_MS as usize;

/// Память шага 1.
#[derive(Clone, Copy, Debug)]
struct SetpointFilter {
    /// r1: задание после ограничения скорости.
    setpoint_limited_pct: f32,
    /// Окна трёх средних. Текущее значение стоит в ячейке `newest`.
    windows: [[f32; FILTER_SIZE]; 3],
    newest: usize,
    setpoint_filt_pct: f32,
    setpoint_rate_pct_s: f32,
    delayed: DelayLine,
    delayed_rate: DelayLine,
}

impl SetpointFilter {
    fn standing_at(setpoint_pct: f32) -> Self {
        Self {
            setpoint_limited_pct: setpoint_pct,
            windows: [[setpoint_pct; FILTER_SIZE]; 3],
            newest: 0,
            setpoint_filt_pct: setpoint_pct,
            setpoint_rate_pct_s: 0.0,
            delayed: DelayLine::filled(setpoint_pct),
            delayed_rate: DelayLine::filled(0.0),
        }
    }

    fn step(&mut self, setpoint_pct: f32, rate_limit_pct_s: f32, motor_delay_ms: f32) -> SmoothSetpoint {
        let step_pct = rate_limit_pct_s * CYCLE_S;
        self.setpoint_limited_pct += limit(setpoint_pct - self.setpoint_limited_pct, -step_pct, step_pct);
        let filt_pct = self.average_three_times();
        let rate_pct_s = (filt_pct - self.setpoint_filt_pct) / CYCLE_S;
        let accel_pct_s2 = (rate_pct_s - self.setpoint_rate_pct_s) / CYCLE_S;
        (self.setpoint_filt_pct, self.setpoint_rate_pct_s) = (filt_pct, rate_pct_s);
        SmoothSetpoint {
            filt_pct,
            rate_pct_s,
            accel_pct_s2,
            delayed_pct: self.delayed.step(filt_pct, motor_delay_ms),
            delayed_rate_pct_s: self.delayed_rate.step(rate_pct_s, motor_delay_ms),
        }
    }

    /// Каждое среднее усредняет выход предыдущего.
    fn average_three_times(&mut self) -> f32 {
        self.newest = self.newest.wrapping_add(1) % FILTER_SIZE;
        let mut value = self.setpoint_limited_pct;
        for window in &mut self.windows {
            if let Some(cell) = window.get_mut(self.newest) {
                *cell = value;
            }
            value = window.iter().sum::<f32>() / FILTER_SIZE as f32;
        }
        value
    }
}

/// Сколько значений помнит линия задержки: текущее и столько прошлых, чтобы хватило и на дробную часть наибольшей задержки.
const DELAY_SIZE: usize = MOTOR_DELAY_MAX_MS as usize + 2;

/// Последние значения одной величины, новое первым.
#[derive(Clone, Copy, Debug)]
struct DelayLine([f32; DELAY_SIZE]);

impl DelayLine {
    fn filled(value: f32) -> Self {
        Self([value; DELAY_SIZE])
    }

    /// Запомнить значение и вернуть то, каким оно было `delay_ms` назад. Между соседними циклами берут прямую.
    fn step(&mut self, value: f32, delay_ms: f32) -> f32 {
        self.0.rotate_right(1);
        if let Some(newest) = self.0.first_mut() {
            *newest = value;
        }
        let whole = delay_ms as usize;
        let rest = delay_ms - whole as f32;
        let ago = |cycles: usize| self.0.get(cycles).copied().unwrap_or(value);
        ago(whole) * (1.0 - rest) + ago(whole.saturating_add(1)) * rest
    }
}

// ---------------------------------------------------------------- шаг 3: состояние

/// Куда движется задание. Память шага 3.
#[derive(Clone, Copy, Debug)]
struct Travel {
    /// d: +1 задание открывает заслонку, −1 закрывает, 0 неподвижно.
    travel_direction: f32,
    /// «Точка»: место, около которого задание стоит, или самое дальнее место, до которого оно дошло.
    setpoint_anchor_pct: f32,
    /// Сколько циклов подряд задание движется медленно.
    slow_cycles: u32,
}

impl Travel {
    fn standing_at(setpoint_pct: f32) -> Self {
        Self { travel_direction: 0.0, setpoint_anchor_pct: setpoint_pct, slow_cycles: 0 }
    }

    /// Шаг 3. Выбрать состояние: задание движется, стоит или заслонка на упоре.
    fn choose_state(&mut self, setpoint: &SmoothSetpoint, position_pct: f32, rest_pct: f32) -> State {
        if self.travel_direction == 0.0 {
            self.look_for_start(setpoint);
        } else {
            self.look_for_turn_or_stop(setpoint);
        }
        if self.travel_direction != 0.0 {
            State::Tracking
        } else if setpoint.filt_pct <= rest_pct + CLOSED_ZONE_PCT && position_pct <= rest_pct + CLOSED_RELEASE_PCT {
            State::AtStop
        } else {
            State::ImpulsePositioning
        }
    }

    /// Задание стоит. Точка медленно идёт за ним, поэтому дрожание ручки движением не считают.
    fn look_for_start(&mut self, setpoint: &SmoothSetpoint) {
        let step_pct = STOP_SPEED_PCT_S * CYCLE_S;
        self.setpoint_anchor_pct += limit(setpoint.filt_pct - self.setpoint_anchor_pct, -step_pct, step_pct);
        let offset_pct = setpoint.filt_pct - self.setpoint_anchor_pct;
        if setpoint.rate_pct_s.abs() > MOVE_SPEED_PCT_S {
            self.go(sign(setpoint.rate_pct_s), setpoint.filt_pct);
        } else if offset_pct.abs() > MOVE_THRESHOLD_PCT {
            self.go(sign(offset_pct), setpoint.filt_pct);
        }
    }

    /// Задание движется. Точка остаётся на самом дальнем месте: от него считают путь назад.
    fn look_for_turn_or_stop(&mut self, setpoint: &SmoothSetpoint) {
        let direction = self.travel_direction;
        if (setpoint.filt_pct - self.setpoint_anchor_pct) * direction > 0.0 {
            self.setpoint_anchor_pct = setpoint.filt_pct;
        }
        let way_back_pct = (self.setpoint_anchor_pct - setpoint.filt_pct) * direction;
        if way_back_pct > MOVE_THRESHOLD_PCT || setpoint.rate_pct_s * direction < -MOVE_SPEED_PCT_S {
            self.go(-direction, setpoint.filt_pct);
        }
        let slow = setpoint.rate_pct_s.abs() < STOP_SPEED_PCT_S && setpoint.delayed_rate_pct_s.abs() < STOP_SPEED_PCT_S;
        self.slow_cycles = if slow { self.slow_cycles.saturating_add(1) } else { 0 };
        if self.slow_cycles >= 2 {
            *self = Self::standing_at(setpoint.filt_pct);
        }
    }

    /// Движение началось или повернуло: медленные циклы считают с нуля.
    fn go(&mut self, direction: f32, setpoint_pct: f32) {
        *self = Self { travel_direction: direction, setpoint_anchor_pct: setpoint_pct, slow_cycles: 0 };
    }
}

// ---------------------------------------------------------------- шаг 4: трение

/// Память шага 4.
#[derive(Clone, Copy, Debug)]
struct Friction {
    /// Состояние в прошлом цикле.
    last_state: State,
    /// v_slow: сглаженная скорость заслонки.
    velocity_avg_pct_s: f32,
    /// vd_slow: сглаженная скорость r_d.
    setpoint_rate_avg_pct_s: f32,
    /// q: растёт, пока ошибка сохраняет знак.
    integral_share: f32,
    /// b: растёт, пока задание движется, а заслонка стоит.
    breakaway_share: f32,
    observation: Observation,
    impulse: Impulse,
    /// g: сохраняется, когда регулятор начинает заново.
    impulse_gain: ImpulseGain,
    /// Сколько времени заслонка ещё движется без напряжения, вместе с задержкой мотора.
    coasting_time_ms: f32,
}

impl Friction {
    fn new(profile: &ThrottleProfile, motor_delay_ms: f32) -> Self {
        let coast_ms = profile.coast_ms.map_or(COAST_DEFAULT_MS, |measured| measured.min(COAST_MAX_MS));
        Self {
            last_state: State::ImpulsePositioning,
            velocity_avg_pct_s: 0.0,
            setpoint_rate_avg_pct_s: 0.0,
            integral_share: 0.0,
            breakaway_share: 0.0,
            observation: Observation::new(0.0),
            impulse: Impulse::default(),
            impulse_gain: ImpulseGain::new(profile),
            coasting_time_ms: coast_ms + motor_delay_ms,
        }
    }

    fn start_again(&mut self, position_pct: f32) {
        self.last_state = State::ImpulsePositioning;
        (self.velocity_avg_pct_s, self.setpoint_rate_avg_pct_s) = (0.0, 0.0);
        self.observation = Observation::new(position_pct);
        self.forget();
    }

    /// Накопление, добавку на срыв и все импульсы забыть, наблюдение начать с первого цикла. g не изменяется.
    fn forget(&mut self) {
        (self.integral_share, self.breakaway_share) = (0.0, 0.0);
        self.observation.count_from_one();
        self.impulse = Impulse::default();
    }

    /// Шаг 4. Преодолеть трение. Ответ s: какую долю трения добавить.
    fn overcome(
        &mut self,
        state: State,
        travel_direction: f32,
        setpoint: &SmoothSetpoint,
        error: &PositionError,
        inputs: &PositionControllerInputs,
    ) -> f32 {
        self.average(state, setpoint, error, inputs);
        let last_state = core::mem::replace(&mut self.last_state, state);
        match state {
            State::AtStop => {
                self.forget();
                0.0
            }
            State::Tracking => {
                if last_state != State::Tracking {
                    self.forget();
                    self.observation.position_error_avg_pct = error.pct;
                }
                self.track(travel_direction, setpoint.rate_pct_s, error)
            }
            State::ImpulsePositioning => {
                if last_state == State::Tracking {
                    self.forget();
                    self.observation.position_avg_pct = inputs.position_pct;
                }
                self.position_by_impulses(error.pct, inputs.position_pct)
            }
        }
    }

    /// Усреднение, в любом состоянии.
    fn average(&mut self, state: State, setpoint: &SmoothSetpoint, error: &PositionError, inputs: &PositionControllerInputs) {
        self.velocity_avg_pct_s += (inputs.velocity_pct_s - self.velocity_avg_pct_s) / VELOCITY_FILTER;
        self.setpoint_rate_avg_pct_s += (setpoint.delayed_rate_pct_s - self.setpoint_rate_avg_pct_s) / RATE_FILTER;
        if state == State::Tracking {
            let error_avg_pct = &mut self.observation.position_error_avg_pct;
            *error_avg_pct += (error.pred_pct - *error_avg_pct) / ERROR_FILTER;
        } else {
            self.observation.step(error.pct, inputs.position_pct, setpoint.delayed_pct, self.setpoint_rate_avg_pct_s);
        }
    }

    /// Слежение: трение по направлению движения, ошибка, накопление и добавка на срыв.
    fn track(&mut self, direction: f32, setpoint_rate_pct_s: f32, error: &PositionError) -> f32 {
        let error_avg_pct = self.observation.position_error_avg_pct;
        if error_avg_pct * self.integral_share <= 0.0 {
            self.integral_share = 0.0;
        }
        if error_avg_pct.abs() > INTEGRAL_START_SHARE * HOLD_TOLERANCE_PCT {
            let step = INTEGRAL_RATE * CYCLE_S * limit(error_avg_pct / ERROR_SCALE_PCT, -1.0, 1.0);
            self.integral_share = limit(self.integral_share + step, -INTEGRAL_MAX, INTEGRAL_MAX);
        }
        let (velocity_along, error_along) = (self.velocity_avg_pct_s * direction, error.pct * direction);
        if velocity_along < BREAKAWAY_SPEED_ON && error_along > HOLD_TOLERANCE_PCT {
            self.breakaway_share = (self.breakaway_share + BREAKAWAY_RATE * CYCLE_S).min(1.0);
        } else if velocity_along > BREAKAWAY_SPEED_OFF || error_along <= 0.0 {
            self.breakaway_share = 0.0;
        }
        // задание чуть отступило: трение не переворачиваем, а просто не добавляем
        let rate_along = if setpoint_rate_pct_s * direction <= 0.0 { 0.0 } else { setpoint_rate_pct_s };
        FRICTION_COMP * limit(rate_along / FRICTION_FULL_SPEED_PCT_S, -1.0, 1.0)
            + limit(error.pred_pct / ERROR_SCALE_PCT, -1.0, 1.0)
            + self.integral_share
            + self.breakaway_share * direction
    }

    /// Импульсная доводка: действует первая строка таблицы, условие которой выполнено. Номера строк из главы.
    fn position_by_impulses(&mut self, error_pct: f32, position_pct: f32) -> f32 {
        self.impulse.count_cycle();
        // 1. импульс не закончен
        if self.impulse.left_ms > 0 {
            self.observation.start_again(error_pct, position_pct);
            return self.impulse.push();
        }
        // 2. ожидание не закончено
        if self.impulse.settle_left_ms > 0 {
            self.impulse.settle_left_ms = self.impulse.settle_left_ms.saturating_sub(1);
            self.observation.start_again(error_pct, position_pct);
            return 0.0;
        }
        // 3. заслонка ещё движется
        if self.velocity_avg_pct_s.abs() > COAST_SPEED_PCT_S {
            self.observation.start_again(error_pct, position_pct);
            return self.coast(error_pct);
        }
        // 4. наблюдали мало
        if !self.observation.is_long_enough() {
            return 0.0;
        }
        if self.impulse.measure_pending {
            self.measure_impulse();
        }
        // 5. ошибка в допуске
        if self.observation.position_error_avg_pct.abs() <= self.tolerance_pct() {
            if self.observation.average_length >= OBSERVE_MAX_MS as f32 {
                (self.impulse.count, self.impulse.pause_number) = (0, 0);
            }
            return 0.0;
        }
        // 6. пауза не закончена
        if self.impulse.pause_left_ms > 0 {
            return 0.0;
        }
        // 7. новый импульс
        self.start_impulse();
        self.observation.start_again(error_pct, position_pct);
        self.impulse.push()
    }

    /// Выбег: помогаем движению, только если заслонка сама не дойдёт до задания.
    fn coast(&self, error_pct: f32) -> f32 {
        let direction = sign(self.velocity_avg_pct_s);
        let coasting_pct = self.velocity_avg_pct_s * self.coasting_time_ms * S_PER_MS;
        if (error_pct - coasting_pct) * direction > 0.0 { direction * FRICTION_COMP } else { 0.0 }
    }

    /// Допуск ошибки. После многих импульсов подряд и после долгого покоя он больше: иначе заслонка дёргалась бы около задания.
    fn tolerance_pct(&self) -> f32 {
        let relax = match self.impulse.count {
            ..RELAX_AFTER_1 => 1.0,
            RELAX_AFTER_1..RELAX_AFTER_2 => 2.0,
            _ => 4.0,
        };
        let mut tolerance_pct = HOLD_TOLERANCE_PCT * relax;
        if self.impulse.idle_ms > SLEEP_DELAY_MS {
            tolerance_pct = tolerance_pct.max(WAKE_THRESHOLD_PCT);
        }
        let ripple_pct = self.observation.setpoint_ripple_pct();
        if ripple_pct > RIPPLE_THRESHOLD_PCT { tolerance_pct + ripple_pct / 2.0 } else { tolerance_pct }
    }

    /// Новый импульс: путь растёт как квадрат длины, поэтому длина это корень.
    fn start_impulse(&mut self) {
        let error_avg_pct = self.observation.position_error_avg_pct;
        let direction = sign(error_avg_pct);
        let length = limit(sqrt(error_avg_pct.abs() / *self.impulse_gain.of(direction)), 1.0, IMPULSE_MAX_MS);
        let length_ms = (length + 0.5) as u32;
        self.impulse = Impulse {
            left_ms: length_ms,
            length_ms,
            direction,
            start_pct: self.observation.position_avg_pct,
            count: self.impulse.count.saturating_add(1),
            idle_ms: 0,
            ..self.impulse
        };
    }

    /// Измерить импульс: по перемещению уточнить g. Заслонка несколько раз подряд не сдвинулась: пауза (CTRL-07).
    fn measure_impulse(&mut self) {
        let impulse = &mut self.impulse;
        impulse.measure_pending = false;
        let moved_pct = (self.observation.position_avg_pct - impulse.start_pct) * impulse.direction;
        let length_ms = impulse.length_ms as f32;
        if moved_pct > IMPULSE_MOVE_MIN_PCT {
            self.impulse_gain.learn(impulse.direction, moved_pct / (length_ms * length_ms));
            impulse.failures = 0;
        } else {
            self.impulse_gain.decay(impulse.direction);
            impulse.failures = impulse.failures.saturating_add(1);
        }
        if impulse.failures >= IMPULSE_RETRIES {
            impulse.start_pause();
        }
    }
}

/// Наблюдение за заслонкой, пока задание неподвижно. Среднюю ошибку ведёт и слежение.
#[derive(Clone, Copy, Debug)]
struct Observation {
    /// M: сколько циклов длится наблюдение.
    observe_ms: u32,
    /// N: по скольким из них усредняют. Бывает дробным.
    average_length: f32,
    /// e_avg.
    position_error_avg_pct: f32,
    /// x_avg.
    position_avg_pct: f32,
    /// Наименьшее и наибольшее r_d за время наблюдения.
    setpoint_min_pct: f32,
    setpoint_max_pct: f32,
}

impl Observation {
    fn new(position_pct: f32) -> Self {
        Self {
            observe_ms: 1,
            average_length: 1.0,
            position_error_avg_pct: 0.0,
            position_avg_pct: position_pct,
            setpoint_min_pct: 0.0,
            setpoint_max_pct: 0.0,
        }
    }

    /// Наблюдать заново: этот цикл первый.
    fn start_again(&mut self, error_pct: f32, position_pct: f32) {
        self.count_from_one();
        (self.position_error_avg_pct, self.position_avg_pct) = (error_pct, position_pct);
    }

    fn count_from_one(&mut self) {
        (self.observe_ms, self.average_length) = (1, 1.0);
    }

    /// Ещё один цикл наблюдения. Когда задание медленно изменяется, длинное среднее отставало бы, поэтому его длина ограничена.
    fn step(&mut self, error_pct: f32, position_pct: f32, setpoint_delayed_pct: f32, setpoint_rate_avg_pct_s: f32) {
        self.observe_ms = self.observe_ms.saturating_add(1);
        let longest = (HOLD_TOLERANCE_PCT / (setpoint_rate_avg_pct_s.abs() * CYCLE_S)).max(OBSERVE_MIN_MS as f32);
        self.average_length = (self.average_length + 1.0).min(OBSERVE_MAX_MS as f32).min(longest);
        self.position_error_avg_pct += (error_pct - self.position_error_avg_pct) / self.average_length;
        self.position_avg_pct += (position_pct - self.position_avg_pct) / self.average_length;
        if self.observe_ms <= 2 {
            (self.setpoint_min_pct, self.setpoint_max_pct) = (setpoint_delayed_pct, setpoint_delayed_pct);
        }
        self.setpoint_min_pct = self.setpoint_min_pct.min(setpoint_delayed_pct);
        self.setpoint_max_pct = self.setpoint_max_pct.max(setpoint_delayed_pct);
    }

    /// Размах задания за время наблюдения.
    fn setpoint_ripple_pct(&self) -> f32 {
        self.setpoint_max_pct - self.setpoint_min_pct
    }

    /// Хватит ли наблюдения, чтобы судить об ошибке. Если задание дрожит, наблюдают дольше.
    ///
    /// Время считают по `observe_ms`, а не по `average_length`: при медленном задании длину среднего урезают, наблюдение
    /// не закончилось бы никогда, и заслонка не пошла бы за заданием (CTRL-23).
    fn is_long_enough(&self) -> bool {
        let ripples = self.setpoint_ripple_pct() > RIPPLE_THRESHOLD_PCT;
        self.observe_ms >= if ripples { RIPPLE_OBSERVE_MS } else { IMPULSE_OBSERVE_MS }
    }
}

/// Импульсы: всё, что отменяет действие главы «импульсы отменить». `impulse.left_ms` это `impulse_left_ms`, остальные так же.
#[derive(Clone, Copy, Debug, Default)]
struct Impulse {
    /// Сколько циклов осталось импульсу, ожиданию после него и паузе.
    left_ms: u32,
    settle_left_ms: u32,
    pause_left_ms: u32,
    /// Импульс закончился, а перемещение ещё не измерено.
    measure_pending: bool,
    /// Последний импульс: направление, длина n и среднее положение перед ним.
    direction: f32,
    length_ms: u32,
    start_pct: f32,
    /// Импульсов подряд, из них подряд не сдвинувших заслонку, и пауз подряд.
    count: u32,
    failures: u32,
    pause_number: u32,
    /// Сколько времени импульсов не было.
    idle_ms: u32,
}

impl Impulse {
    /// Прошёл ещё один цикл импульсной доводки.
    fn count_cycle(&mut self) {
        self.idle_ms = self.idle_ms.saturating_add(1);
        self.pause_left_ms = self.pause_left_ms.saturating_sub(1);
    }

    /// Один цикл импульса. После последнего начинается ожидание, затем перемещение измеряют.
    fn push(&mut self) -> f32 {
        self.left_ms = self.left_ms.saturating_sub(1);
        if self.left_ms == 0 {
            (self.settle_left_ms, self.measure_pending) = (IMPULSE_SETTLE_MS, true);
        }
        self.direction * IMPULSE_FORCE
    }

    /// Пауза: первая, вторая, затем каждый раз третья. Мотор не греется, если заслонка не движется.
    fn start_pause(&mut self) {
        let [first, second, third] = IMPULSE_PAUSE_MS;
        self.pause_number = self.pause_number.saturating_add(1);
        self.pause_left_ms = match self.pause_number {
            1 => first,
            2 => second,
            _ => third,
        };
        self.failures = 0;
    }
}

/// g: путь заслонки от импульса, делённый на квадрат его длины, %/мс². Для открытия и закрытия отдельно.
#[derive(Clone, Copy, Debug)]
struct ImpulseGain {
    /// Начальное g, по паспорту.
    initial: f32,
    opening: f32,
    closing: f32,
}

impl ImpulseGain {
    /// Импульс разгоняет заслонку, трение движения тормозит.
    fn new(profile: &ThrottleProfile) -> Self {
        let acceleration = (IMPULSE_FORCE - IMPULSE_FRICTION) * profile.friction_avg_v / profile.inertia;
        let braking = IMPULSE_FRICTION * profile.friction_avg_v / profile.inertia;
        let initial = 0.5 * acceleration * (1.0 + acceleration / braking) * (S_PER_MS * S_PER_MS);
        Self { initial, opening: initial, closing: initial }
    }

    fn of(&mut self, direction: f32) -> &mut f32 {
        if direction < 0.0 { &mut self.closing } else { &mut self.opening }
    }

    /// Заслонка сдвинулась: сделать шаг к измеренному значению.
    fn learn(&mut self, direction: f32, measured: f32) {
        let gain = *self.of(direction);
        self.set(direction, gain + IMPULSE_LEARN * (measured - gain));
    }

    /// Заслонка не сдвинулась: следующий импульс нужен длиннее.
    fn decay(&mut self, direction: f32) {
        let gain = *self.of(direction);
        self.set(direction, gain * IMPULSE_DECAY);
    }

    fn set(&mut self, direction: f32, gain: f32) {
        *self.of(direction) = limit(gain, IMPULSE_GAIN_MIN * self.initial, IMPULSE_GAIN_MAX * self.initial);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::safety::live_profile::LIVE_PROFILE;

    /// Вход одного цикла: сеть 12 В, ток не мешает.
    fn at(setpoint_pct: f32, position_pct: f32, velocity_pct_s: f32) -> PositionControllerInputs {
        let (motor_voltage_min_v, motor_voltage_max_v) = (-12.0, 12.0);
        PositionControllerInputs {
            setpoint_pct,
            position_pct,
            velocity_pct_s,
            supply_v: 12.0,
            motor_voltage_min_v,
            motor_voltage_max_v,
        }
    }

    /// Заслонка стоит на 50 %.
    fn friction() -> Friction {
        let mut friction = Friction::new(&LIVE_PROFILE, LIVE_PROFILE.motor_delay_ms);
        friction.start_again(50.0);
        friction
    }

    /// Один цикл импульсной доводки: задание неподвижно, r_d равно `delayed_pct`.
    fn positioning(friction: &mut Friction, error_pct: f32, position_pct: f32, velocity_pct_s: f32, delayed_pct: f32) -> f32 {
        let setpoint =
            SmoothSetpoint { filt_pct: 50.0, rate_pct_s: 0.0, accel_pct_s2: 0.0, delayed_pct, delayed_rate_pct_s: 0.0 };
        let error = PositionError { pct: error_pct, pred_pct: error_pct };
        friction.overcome(State::ImpulsePositioning, 0.0, &setpoint, &error, &at(50.0, position_pct, velocity_pct_s))
    }

    /// Строки 1, 2, 4, 6 и 7, CTRL-07. Заслонка стоит в 0,5 % от задания и не сдвигается.
    /// До импульса 14 циклов наблюдения, между импульсами 12 ожидания и 14 наблюдения. Каждый следующий импульс длиннее:
    /// g уменьшается в 0,7 раза. После шести без толку паузы 300, 1000, 3000 и снова 3000 мс.
    #[test]
    fn stuck_throttle_gets_longer_impulses_and_pauses() {
        for sign in [1.0, -1.0] {
            let mut friction = friction();
            let (mut gaps, mut lengths, mut last) = (vec![], vec![], 0.0);
            for _ in 0..9000 {
                let share = positioning(&mut friction, 0.5 * sign, 50.0, 0.0, 50.0);
                assert!(share == 0.0 || share == IMPULSE_FORCE * sign);
                let list = if share == 0.0 { &mut gaps } else { &mut lengths };
                if last != share || list.is_empty() {
                    list.push(0);
                }
                *list.last_mut().unwrap() += 1;
                last = share;
            }
            assert_eq!(lengths[..8], [6, 8, 9, 11, 13, 14, 14, 14]);
            assert_eq!(gaps[..8], [14, 26, 26, 26, 26, 26, 326, 26]);
            assert_eq!((gaps[12], gaps[18], gaps[24]), (1026, 3026, 3026));
        }
    }

    /// Импульс длиной один цикл: он же последний. Ожидание начинается со следующего, 12 циклов, затем импульс измеряют.
    #[test]
    fn one_cycle_impulse() {
        let mut friction = friction();
        friction.impulse_gain.opening *= 4.0;
        let first = (1..50).find(|_| positioning(&mut friction, 0.06, 50.0, 0.0, 50.0) != 0.0);
        assert_eq!((first, friction.impulse.length_ms, friction.impulse.settle_left_ms), (Some(15), 1, 12));
        for settle_left_ms in (0..12).rev() {
            assert_eq!(positioning(&mut friction, 0.06, 50.0, 0.0, 50.0), 0.0);
            assert_eq!((friction.impulse.settle_left_ms, friction.impulse.measure_pending), (settle_left_ms, true));
        }
    }

    /// Шаг 3. Каждый случай: место и скорость сглаженного задания по циклам и направление после последнего.
    #[test]
    fn travel_direction() {
        let cases: [(&[(f32, f32)], f32); 11] = [
            (&[(50.0, 40.0)], 0.0),
            (&[(50.0, 41.0)], 1.0),
            (&[(50.0, -41.0)], -1.0),
            // место ушло быстрее 4 %/с: точка отстала на 0,346, а затем на 0,356 %
            (&[(50.35, 0.0)], 0.0),
            (&[(50.36, 0.0)], 1.0),
            (&[(49.64, 0.0)], -1.0),
            // назад с самого дальнего места на 0,3 и на 0,4 %, затем быстро назад
            (&[(50.0, 100.0), (51.0, 100.0), (50.7, -30.0)], 1.0),
            (&[(50.0, 100.0), (51.0, 100.0), (50.6, -30.0)], -1.0),
            (&[(50.0, 100.0), (51.0, 100.0), (50.9, -41.0)], -1.0),
            // остановка: два медленных цикла подряд
            (&[(50.0, 100.0), (50.1, 3.9), (50.1, 5.0), (50.1, 3.9)], 1.0),
            (&[(50.0, 100.0), (50.1, 3.9), (50.1, 3.9)], 0.0),
        ];
        for (cycles, expected) in cases {
            let mut travel = Travel::standing_at(50.0);
            for (filt_pct, rate_pct_s) in cycles.iter().copied() {
                let (delayed_pct, delayed_rate_pct_s) = (filt_pct, rate_pct_s);
                let setpoint = SmoothSetpoint { filt_pct, rate_pct_s, accel_pct_s2: 0.0, delayed_pct, delayed_rate_pct_s };
                travel.choose_state(&setpoint, 50.0, 0.0);
            }
            assert_eq!(travel.travel_direction, expected, "{cycles:?}");
        }
    }

    /// Шаг 3: задание стоит на 0,05 %. Заслонка до 0,6 % на упоре, дальше импульсная доводка. То же для задания у 0,1 %.
    #[test]
    fn at_stop_only_near_the_stop() {
        for (filt_pct, position_pct, expected) in
            [(0.05, 0.5, State::AtStop), (0.05, 0.7, State::ImpulsePositioning), (0.11, 0.5, State::ImpulsePositioning)]
        {
            let (delayed_pct, delayed_rate_pct_s) = (filt_pct, 0.0);
            let setpoint = SmoothSetpoint { filt_pct, rate_pct_s: 0.0, accel_pct_s2: 0.0, delayed_pct, delayed_rate_pct_s };
            assert_eq!(Travel::standing_at(filt_pct).choose_state(&setpoint, position_pct, 0.0), expected);
        }
    }

    /// Измерить импульс: 6 циклов, 0,36 % хода, значит 0,01 %/мс². Новое g ближе к нему на 0,4 разницы.
    /// Не дальше 0,1 и 4 начальных. Другое направление не изменяется. Перемещение до 0,02 % это «не сдвинулась».
    #[test]
    fn impulse_is_measured() {
        let initial = friction().impulse_gain.initial;
        assert!((initial - 0.011_871).abs() < 1e-6, "{initial}");
        for (moved_pct, expected, failures) in [
            (0.36, initial + 0.4 * (0.01 - initial), 0),
            (0.021, initial + 0.4 * (0.021 / 36.0 - initial), 0),
            (0.019, initial * 0.7, 3),
            (30.0, initial * 4.0, 0),
        ] {
            let mut friction = friction();
            friction.impulse = Impulse { direction: -1.0, length_ms: 6, start_pct: 50.0, failures: 2, ..Impulse::default() };
            friction.observation.position_avg_pct = 50.0 - moved_pct;
            friction.measure_impulse();
            let gain = friction.impulse_gain;
            assert!((gain.closing - expected).abs() < 1e-6, "{moved_pct}: {} {expected}", gain.closing);
            assert_eq!((gain.opening, friction.impulse.failures), (initial, failures));
            friction.impulse_gain.closing = 0.0;
            friction.measure_impulse();
            assert!(friction.impulse_gain.closing >= initial * 0.1);
        }
    }

    /// Длина импульса: корень из ошибки, делённой на g, от 1 до 14, половину округляют вверх. Время без импульса начинается заново.
    #[test]
    fn impulse_length() {
        for (root, length_ms) in [(0.2, 1), (1.49, 1), (1.51, 2), (13.4, 13), (13.6, 14), (40.0, 14)] {
            let mut friction = friction();
            friction.observation.position_error_avg_pct = friction.impulse_gain.initial * root * root;
            friction.impulse.idle_ms = 500;
            friction.start_impulse();
            assert_eq!((friction.impulse.length_ms, friction.impulse.idle_ms, friction.impulse.count), (length_ms, 0, 1));
        }
    }

    /// Строка 3: заслонка движется 100 %/с и без напряжения пройдёт ещё 0,59 %. Не хватает: помогаем. Хватает: нет.
    /// Ровно 6 %/с это уже «стоит».
    #[test]
    fn coasting_throttle_is_helped_only_if_it_falls_short() {
        for (velocity, error, expected) in [
            (100.0, 0.60, 0.9),
            (100.0, 0.59, 0.0),
            (-100.0, -0.60, -0.9),
            (-100.0, -0.59, 0.0),
            (6.0, 5.0, 0.0),
            (6.1, 5.0, 0.9),
        ] {
            let mut friction = friction();
            friction.velocity_avg_pct_s = velocity;
            assert_eq!(positioning(&mut friction, error, 50.0, velocity, 50.0), expected, "{velocity} {error}");
        }
    }

    /// Строка 4: задание дрожит на 0,06 %, наблюдаем 48 циклов вместо 16. Дрожит на 0,04 %: 16.
    #[test]
    fn shaking_setpoint_is_observed_longer() {
        for (ripple, first_impulse) in [(0.06, 47), (0.04, 15)] {
            let mut friction = friction();
            let cycle = (1..100).find(|cycle| {
                let delayed_pct = 50.0 + if cycle % 2 == 0 { ripple } else { 0.0 };
                positioning(&mut friction, 1.0, 50.0, 0.0, delayed_pct) != 0.0
            });
            assert_eq!(cycle, Some(first_impulse), "{ripple}");
        }
    }

    /// Строка 5, допуск: удваивается после 6 импульсов подряд, после 12 ещё раз, через 300 мс без импульсов не меньше 0,12 %,
    /// при дрожании больше на половину размаха.
    #[test]
    fn tolerance() {
        for (count, idle_ms, ripple, expected) in [
            (5, 300, 0.05, 0.05),
            (6, 300, 0.0, 0.10),
            (11, 0, 0.0, 0.10),
            (12, 0, 0.0, 0.20),
            (0, 301, 0.0, 0.12),
            (12, 301, 0.0, 0.20),
            (0, 0, 0.06, 0.08),
        ] {
            let mut friction = friction();
            (friction.impulse.count, friction.impulse.idle_ms) = (count, idle_ms);
            friction.observation.setpoint_max_pct = ripple;
            assert!((friction.tolerance_pct() - expected).abs() < 1e-6, "{count} {idle_ms} {ripple}");
        }
    }

    /// Строка 5: ошибка в допуске 64 цикла, импульсы и паузы считают заново. На один цикл раньше ещё нет.
    #[test]
    fn long_rest_forgets_impulses_and_pauses() {
        let mut friction = friction();
        (friction.impulse.count, friction.impulse.pause_number) = (20, 3);
        for _ in 0..62 {
            assert_eq!(positioning(&mut friction, 0.04, 50.0, 0.0, 50.0), 0.0);
        }
        assert_eq!((friction.impulse.count, friction.impulse.pause_number), (20, 3));
        positioning(&mut friction, 0.04, 50.0, 0.0, 50.0);
        assert_eq!((friction.impulse.count, friction.impulse.pause_number), (0, 0));
    }

    /// CTRL-05: первый цикл после слежения. Усреднение уже выполнено, затем среднее положение равно действительному.
    #[test]
    fn first_cycle_after_tracking() {
        let mut friction = friction();
        friction.last_state = State::Tracking;
        (friction.integral_share, friction.breakaway_share) = (0.5, 0.5);
        (friction.observation.position_error_avg_pct, friction.observation.position_avg_pct) = (0.4, 12.0);
        assert_eq!(positioning(&mut friction, 0.2, 50.0, 0.0, 50.0), 0.0);
        let seen = friction.observation;
        assert_eq!((seen.observe_ms, seen.average_length, seen.position_avg_pct), (1, 1.0, 50.0));
        assert!((seen.position_error_avg_pct - 0.3).abs() < 1e-6);
        assert_eq!((friction.integral_share, friction.breakaway_share), (0.0, 0.0));
    }

    /// CTRL-03, CTRL-20: мост включили, заслонка на 40 %, а задание 100 %. Регулятор ведёт себя как новый, только k_m и g
    /// остались. Первое напряжение лишь удерживает заслонку на месте, поэтому рывка нет.
    #[test]
    fn starts_again_from_the_real_position() {
        let mut used = PositionController::new(&LIVE_PROFILE);
        for ms in 0..2000 {
            let setpoint_pct = if ms < 1000 { 70.0 } else { 20.0 };
            used.step(&LIVE_PROFILE, &at(setpoint_pct, 45.0 + 0.4 * (ms % 7) as f32, 12.0), ms == 0);
        }
        used.motor_gain = 1.3;
        used.friction.impulse_gain.opening *= 1.5;
        let mut fresh = PositionController::new(&LIVE_PROFILE);
        fresh.motor_gain = used.motor_gain;
        fresh.friction.impulse_gain = used.friction.impulse_gain;
        for ms in 0..300 {
            let inputs = at(100.0, 40.0 + 0.1 * ms as f32, 5.0);
            let request_v = used.step(&LIVE_PROFILE, &inputs, ms == 0);
            assert_eq!(request_v, fresh.step(&LIVE_PROFILE, &inputs, ms == 0), "{ms} мс");
            if ms == 0 {
                let hold_v = 1.3 * (LIVE_PROFILE.spring_at(40.0) + LIVE_PROFILE.cogging_at(40.0));
                assert!((request_v - hold_v).abs() < 0.1, "{request_v} {hold_v}");
            }
        }
    }

    /// CTRL-01: задание растёт 500 %/с. Заслонку сравнивают с заданием, каким оно было 16,5 мс и задержку мотора назад.
    #[test]
    fn smoothed_setpoint_delay() {
        let mut filter = SetpointFilter::standing_at(0.0);
        let delayed = (1..=100).map(|ms| filter.step(0.5 * ms as f32, 1300.0, 2.4).delayed_pct).last().unwrap();
        assert!(((50.0 - delayed) / 0.5 - 18.9).abs() < 0.01, "{delayed}");
    }

    /// CTRL-06, CTRL-14: поправка не выходит за свои границы, и на границе есть признак.
    #[test]
    fn motor_gain_stays_within_limits() {
        for (error_pct, gain) in [(2.0, MOTOR_GAIN_MAX), (-2.0, MOTOR_GAIN_MIN)] {
            let mut controller = PositionController::new(&LIVE_PROFILE);
            let setpoint = SmoothSetpoint {
                filt_pct: 50.0,
                rate_pct_s: 100.0,
                accel_pct_s2: 0.0,
                delayed_pct: 50.0,
                delayed_rate_pct_s: 100.0,
            };
            let (error, voltage) = (PositionError { pct: error_pct, pred_pct: 0.0 }, Voltage { motion_v: 2.0, request_v: 3.0 });
            assert!(!controller.gain_at_limit());
            for _ in 0..60_000 {
                controller.adapt_motor_gain(&LIVE_PROFILE, &setpoint, &error, 1.0, &voltage, &at(50.0, 50.0, 100.0));
            }
            assert_eq!((controller.motor_gain, controller.gain_at_limit()), (gain, true));
        }
    }

    /// CTRL-22: не число в положении, скорости, задании или паспорте доходит до напряжения. Защита отключит мост, код 63.
    #[test]
    fn not_a_number_reaches_the_voltage() {
        let request = |profile: &ThrottleProfile, inputs: PositionControllerInputs| {
            let mut controller = PositionController::new(profile);
            controller.step(profile, &at(60.0, 50.0, 0.0), true);
            controller.step(profile, &inputs, false)
        };
        assert!(request(&LIVE_PROFILE, at(60.0, 50.0, 10.0)).is_finite());
        for inputs in [at(f32::NAN, 50.0, 10.0), at(60.0, f32::NAN, 10.0), at(60.0, 50.0, f32::NAN)] {
            assert!(request(&LIVE_PROFILE, inputs).is_nan(), "{inputs:?}");
        }
        let spoil: [fn(&mut ThrottleProfile); 8] = [
            |profile| profile.spring_v = [f32::NAN; TRAVEL_POINTS],
            |profile| profile.cogging_v = [f32::NAN; crate::safety::COGGING_POINTS],
            |profile| profile.cogging_period_pct = f32::NAN,
            |profile| profile.inertia = f32::NAN,
            |profile| profile.back_emf = f32::NAN,
            |profile| profile.viscosity = f32::NAN,
            |profile| profile.motor_delay_ms = f32::NAN,
            |profile| (profile.friction_avg_v, profile.friction_v) = (f32::NAN, [0.0; TRAVEL_POINTS]),
        ];
        for (index, spoil) in spoil.iter().enumerate() {
            let mut profile = LIVE_PROFILE;
            spoil(&mut profile);
            assert!(request(&profile, at(60.0, 50.0, 10.0)).is_nan(), "число паспорта {index}");
        }
    }
}
