//! Модель заслонки: её двигают вольты. По умолчанию заслонка живая, проверки калибровки подставляют другую.
//!
//! Сверено с записями 24.12.2026: три падения без мотора и 30 быстрых движений по записанным вольтам, ошибка 0,6 % хода.
use super::*;

/// Чтобы сдвинуть неподвижную заслонку, нужно больше, чем для движения: около 1 В против 0,8 В, решение 1.
pub const STATIC_FRICTION: f32 = 1.3;
/// Вязкое трение, В·с/%. Быстрые движения калибровки измеряют только сумму D + B, а вязкость видна по падению без мотора.
/// Подобрано по нему, сумма осталась как в паспорте.
const VISCOSITY: f32 = 0.000_66;
/// Заслонка стенда.
pub const KEIHIN: ThrottleProfile =
    ThrottleProfile { viscosity: VISCOSITY, back_emf: PROFILE.back_emf + PROFILE.viscosity - VISCOSITY, ..PROFILE };
/// Заслонку, которая в покое приоткрыта, ниже положения покоя открывает вторая пружина, В.
const OPENING_SPRING_V: f32 = 1.6;
/// С какой долей скорости заслонка отскакивает от упора «закрыто». В записи три падения: с 61 и 85 % это 0,48, со 100 % 0,88.
/// Почему со 100 % больше, неизвестно. Мотор бьёт ещё сильнее, а насколько упруг упор тогда, не измеряли.
pub const BOUNCE: f32 = 0.48;
pub const HARD_BOUNCE: f32 = 0.88;
/// С такой скорости удар считаем сильным: между ударами после падений с 85 и со 100 %, %/с.
const HARD_HIT_PCT_S: f32 = 1290.0;
/// Шаг расчёта, с. В одной миллисекунде их десять.
const STEPS: usize = 10;
const STEP_S: f32 = 0.001 / STEPS as f32;
/// Медленнее этого заслонка стоит, %/с.
const STANDS_PCT_S: f32 = 1.0;

impl Bike {
    /// Какое напряжение получит мотор. Слой платы делит команду на то же напряжение сети, что и управление (BRD-08),
    /// а мост умножает на настоящее.
    pub fn motor_receives(&self, command_v: f32) -> f32 {
        let supply_v = self.inputs.supply_v;
        if self.pulls_open && self.last.mode != Mode::OpenLoopClosing {
            return supply_v;
        }
        let duty = command_v / self.controller_supply_v();
        supply_v * duty.clamp(-1.0, 1.0) * if self.reversed { -1.0 } else { 1.0 }
    }

    /// U_c: измеренное напряжение сети, а если оно недостоверно, принятое.
    pub fn controller_supply_v(&self) -> f32 {
        let valid = (limits::SUPPLY_VALID_MIN_V..=limits::SUPPLY_VALID_MAX_V).contains(&self.inputs.supply_v);
        if valid { self.inputs.supply_v } else { limits::SUPPLY_DEFAULT_V }
    }

    /// Пружина ослабла: осталась такая доля её силы.
    pub fn weaken_the_spring(&mut self, share: f32) {
        self.real.spring_v = self.real.spring_v.map(|volts| volts * share);
    }

    /// Заслонка движется одну миллисекунду. `None`: мост отключён, мотор не помогает и не тормозит.
    pub fn move_throttle(&mut self, motor_v: Option<f32>) {
        self.motor_voltages.rotate_right(1);
        self.motor_voltages[0] = motor_v.unwrap_or(0.0);
        if self.jammed {
            self.speed = 0.0;
            return;
        }
        for step in 0..STEPS {
            let cycles_ago = (self.real.motor_delay_ms - step as f32 / STEPS as f32).ceil() as usize;
            let motor = motor_v.map_or(0.0, |_| self.motor_voltages[cycles_ago] - self.real.back_emf * self.speed);
            self.accelerate(motor + self.hand_v - self.spring_v() - self.magnets_v() - self.real.viscosity * self.speed);
        }
    }

    /// Пружина закрывает заслонку до положения покоя. Дальше её нет, а у приоткрытой заслонки вторая пружина тянет назад.
    fn spring_v(&self) -> f32 {
        if self.throttle < self.real.rest_pct { -OPENING_SPRING_V } else { self.real.spring_at(self.throttle) }
    }

    fn magnets_v(&self) -> f32 {
        if self.real.cogging_period_pct == 0.0 { 0.0 } else { self.real.cogging_at(self.throttle) }
    }

    /// Силы, кроме трения, складываются в `push_v`. Трение не пускает неподвижную заслонку и тормозит движущуюся.
    fn accelerate(&mut self, push_v: f32) {
        let friction_v = self.real.friction_avg_v;
        let at_closed_stop = self.throttle <= 0.0 && push_v < 0.0;
        if self.speed.abs() < STANDS_PCT_S && (push_v.abs() <= friction_v * self.static_friction || at_closed_stop) {
            self.speed = 0.0;
            return;
        }
        let direction = if self.speed.abs() < STANDS_PCT_S { push_v.signum() } else { self.speed.signum() };
        let before = self.speed;
        self.speed += (push_v - friction_v * direction) / self.real.inertia * STEP_S;
        if before * self.speed < 0.0 {
            self.speed = 0.0; // остановилась, дальше решает трение покоя
        }
        self.throttle += self.speed * STEP_S;
        if self.throttle < 0.0 {
            let bounce = if self.speed.abs() > HARD_HIT_PCT_S { self.hard_bounce } else { BOUNCE };
            (self.throttle, self.speed) = (0.0, -bounce * self.speed);
        } else if self.throttle > self.highest {
            (self.throttle, self.speed) = (self.highest, 0.0);
        }
    }
}

/// Модель падает так же, как настоящая заслонка: время удара и высота отскока после трёх падений из записи.
#[test]
fn falls_like_the_real_throttle() {
    for (from, hit_ms, bounce_pct) in [(100.0, 107, 13.7), (85.1, 103, 4.2), (60.9, 91, 2.9)] {
        let mut bike = Bike::parked();
        bike.throttle = from;
        let mut places = (0..300).map(|_| {
            bike.move_throttle(None);
            bike.throttle
        });
        let hit = places.by_ref().position(|place| place < 1.0).unwrap() + 1;
        let highest = places.skip(2).fold(0.0, f32::max);
        println!("с {from} %: удар через {hit} мс, отскок до {highest} %");
        assert!(hit.abs_diff(hit_ms) <= 5 && (highest - bounce_pct).abs() < 1.0);
    }
}
