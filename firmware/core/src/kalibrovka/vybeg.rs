//! Шаг 5. Выбег: сколько едет после того, как силу сняли.

use super::tolchok::TOLCHOK_S;
use super::{Kalibrovka, PEREEZD, Ph, st};
use crate::pasport::warn;
use crate::{DT, Drive};

//
// Мелким ходом управляет трение: подали, сорвалась, сняли, встала. Сняли у самой точки, а она всё равно проедет примерно
// скорость × 3 мс: сила спадает с задержкой. Меряем это прямо: у 30 % растим силу до срыва, через `COAST_CUT` пути снимаем и
// смотрим, сколько ехала накатом. Пробы вверх и вниз по очереди. Время до остановки t (медиана) -> `coast_ms` = t/2:
// при равномерном торможении путь = v·t/2.

/// Проб; путь до снятия трения по пробам, % (вверх, вниз, …): разная длина разгона — разная скорость.
pub const COAST_N: usize = 6;
const COAST_CUT: [f32; COAST_N] = [0.2, 0.2, 0.5, 0.5, 1.0, 1.0];
/// Начало подачи трения — доля F; рост, В/с; не сорвалась за столько мс — проба пропала.
const COAST_F0: f32 = 0.5;
const COAST_RAMP: f32 = 20.0;
const COAST_PUSH_MS: u32 = 150;
/// Тронулась (дальше этого от старта, %) — трение больше не растёт: снимать столько же, сколько снимает регулятор
/// (росла бы до самого снятия, вышло бы 1,2–1,5 В сверх пружины вместо 0,7–0,9, и выбег 4–8 мс вместо 3: он зависит и от того,
/// СКОЛЬКО сняли).
const COAST_MOVED: f32 = 0.1;
/// Встала: новый наибольший путь не появлялся столько мс; дольше `COAST_RUN_MS` — конец пробы.
const COAST_STILL_MS: u32 = 30;
const COAST_RUN_MS: u32 = 200;
/// Проба в счёт: скорость в миг снятия не меньше, %/с.
const COAST_V_MIN: f32 = 10.0;

/// Выбег: откуда проба; поданное; положение и скорость в миг снятия; наибольший путь после и когда;
/// итог — выбег / скорость, мс.
#[derive(Clone, Copy, Debug)]
pub struct VybegSt {
    pub p0: f32,
    pub u: f32,
    pub cut_p: f32,
    pub cut_v: f32,
    pub top: f32,
    pub top_k: u32,
    pub stop_t: f32,
    pub ms: f32,
}

impl VybegSt {
    pub const fn new() -> Self {
        VybegSt { p0: 0.0, u: 0.0, cut_p: 0.0, cut_v: 0.0, top: 0.0, top_k: 0, stop_t: f32::NAN, ms: f32::NAN }
    }
}

impl Kalibrovka {
    pub(super) fn vybeg(&mut self, p: f32, lim: f32) -> Drive {
        let i = usize::from(self.exp);
        let dir = if i % 2 == 0 { 1.0 } else { -1.0 };
        match self.sub {
            st::GO | st::HOLD => {
                let (u, done) = self.approach(TOLCHOK_S, PEREEZD, 300, p, lim);
                if !done {
                    return Drive::Volts(u);
                }
                let p0 = self.held.p;
                self.vybeg.p0 = p0;
                self.vybeg.u = self.map.hold(p0) + dir * COAST_F0 * self.fric_at(p0);
                (self.sub, self.k) = (st::COAST_PUSH, 0);
                Drive::Volts(self.vybeg.u)
            }
            st::COAST_PUSH => {
                self.k += 1;
                let cut = COAST_CUT.get(i).copied().unwrap_or(0.5);
                if (p - self.vybeg.p0) * dir >= cut {
                    // положение сейчас и скорость — прямой МНК по 5 мс (одиночный отсчёт шумит)
                    let v = self.ring.slope(5);
                    self.vybeg.cut_p = self.ring.mean(5) + v * 2.0 * DT;
                    self.vybeg.cut_v = v * dir;
                    (self.vybeg.top, self.vybeg.top_k, self.vybeg.stop_t) = (0.0, 0, f32::NAN);
                    (self.sub, self.k) = (st::COAST_RUN, 0);
                    return Drive::Volts(self.map.hold(p));
                }
                if self.k > COAST_PUSH_MS {
                    return self.vybeg_dalshe(f32::NAN, f32::NAN, f32::NAN);
                }
                if (p - self.vybeg.p0) * dir < COAST_MOVED {
                    self.vybeg.u += dir * COAST_RAMP * DT;
                }
                Drive::Volts(self.vybeg.u)
            }
            _ => {
                self.k += 1;
                let s = (self.ring.mean(5) - self.vybeg.cut_p) * dir;
                if s > self.vybeg.top {
                    (self.vybeg.top, self.vybeg.top_k) = (s, self.k);
                }
                // встала: скорость по ходу (наклон за 5 мс — про миг 2 мс назад) дошла до нуля
                if self.vybeg.stop_t.is_nan() && self.ring.slope(5) * dir <= 0.0 {
                    self.vybeg.stop_t = self.k.saturating_sub(2) as f32;
                }
                if self.k > self.vybeg.top_k + COAST_STILL_MS || self.k > COAST_RUN_MS {
                    return self.vybeg_dalshe(self.vybeg.cut_v, self.vybeg.top, self.vybeg.stop_t);
                }
                Drive::Volts(self.map.hold(self.vybeg.cut_p))
            }
        }
    }

    /// Проба кончилась (скорость, выбег, время до остановки; NaN — не сорвалась): записать, следующая или итог.
    ///
    /// Итог — по ВРЕМЕНИ до остановки, не по выбегу/скорости (трение снимается в разгоне сразу после
    /// срыва, наклон за 5 мс отстаёт от настоящей скорости в 1.5–2 раза; время до остановки ровное, 4–7 мс, вверх и
    /// вниз). Торможение равномерное: путь = v·t/2 -> `coast_ms` = t/2 (регулятор по записям: 2.4 вверх, 3.0 вниз).
    fn vybeg_dalshe(&mut self, v: f32, s: f32, t: f32) -> Drive {
        let i = usize::from(self.exp);
        if let (Some(a), Some(b), Some(c)) =
            (self.rep.coast_v.get_mut(i), self.rep.coast_s.get_mut(i), self.rep.coast_t.get_mut(i))
        {
            (*a, *b, *c) = (v, s, t);
        }
        self.exp += 1;
        (self.sub, self.k) = (st::GO, 0);
        self.reg.fresh = true;
        if usize::from(self.exp) < COAST_N {
            return Drive::Volts(self.map.hold(self.p_last));
        }
        let mut r = [f32::MAX; COAST_N];
        let mut n = 0usize;
        for (&v, &t) in self.rep.coast_v.iter().zip(&self.rep.coast_t) {
            if v >= COAST_V_MIN
                && t.is_finite()
                && let Some(x) = r.get_mut(n)
            {
                *x = 0.5 * t;
                n += 1;
            }
        }
        if n >= 3 {
            let r = r.get_mut(..n).unwrap_or(&mut []);
            r.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
            self.vybeg.ms = r.get(n / 2).copied().unwrap_or(f32::NAN);
        } else {
            self.vybeg.ms = f32::NAN;
            self.warn |= warn::COAST_NONE;
        }
        self.go(Ph::Tolchok);
        Drive::Volts(self.map.hold(self.p_last))
    }
}
