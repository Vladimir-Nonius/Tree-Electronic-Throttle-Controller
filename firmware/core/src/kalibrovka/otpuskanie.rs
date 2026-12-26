//! Шаг 8. Отпускание: с каким запасом пружина сильнее трения. Проверка безопасности: мотор обесточен, закроется ли сама.

use super::upory::K_UPORU;
use super::{Beda, Kalibrovka, Ph, st};
use crate::chisla::{cbrt, clamp, sgn};
use crate::{DT, Drive};

/// Где отпускаем, % хода над покоем. Сперва стоим столько мс: залипание растёт со стоянкой. Запас пружины меньше такой доли: отказ.
const REL_POINTS: [f32; 2] = [2.5, 8.0];
const STOYAT_MS: u32 = 2000;
const ZAPAS_MIN: f32 = 0.1;

/// Отпускание: номер точки; положение и замороженное напряжение; цель медленного спуска; напряжение, при котором
/// тронулась; наименьший запас пружины.
#[derive(Clone, Copy, Debug)]
pub struct OtpuskanieSt {
    pub i: u8,
    pub p_a: f32,
    pub u_frozen: f32,
    pub u_slow: f32,
    pub u_break: f32,
    pub margin: f32,
}

impl OtpuskanieSt {
    pub const fn new() -> Self {
        OtpuskanieSt { i: 0, p_a: 0.0, u_frozen: 0.0, u_slow: 0.0, u_break: f32::NAN, margin: 1.0 }
    }
}

impl Kalibrovka {
    pub(super) fn otpuskanie(&mut self, p: f32, lim: f32) -> Drive {
        let lh = self.map.lh;
        let pts = [lh + REL_POINTS[0], lh + REL_POINTS[1]];
        let Some(&goal) = pts.get(self.otpuskanie.i as usize) else {
            return self.magnity_nachat();
        };
        let toward = sgn(lh - goal);
        let thr = (3.0 * self.rep.noise_pct).max(0.2);
        let moved = (self.ring.mean(4) - self.otpuskanie.p_a) * toward > thr;
        match self.sub {
            st::GO | st::HOLD => {
                let (u, done) = self.approach(goal, K_UPORU, 600, p, lim);
                if done {
                    self.otpuskanie.p_a = self.held.p;
                    self.otpuskanie.u_frozen = self.held.u;
                    self.otpuskanie.u_break = f32::NAN;
                    (self.sub, self.k) = (st::REL_STAND, 0);
                    return Drive::Volts(self.otpuskanie.u_frozen);
                }
                Drive::Volts(u)
            }
            st::REL_STAND => {
                // стоит на замороженном напряжении ≥ 2 с (залипание растёт со стоянкой)
                self.k += 1;
                if moved {
                    self.otpuskanie.u_break = self.otpuskanie.u_frozen;
                    (self.sub, self.k) = (st::REL_OFF, 0);
                    return Drive::Off;
                }
                if self.k >= STOYAT_MS {
                    // быстро — до H ∓ 0.9·F (раньше трения покоя не тронется: оно не меньше трения скольжения),
                    // дальше медленно
                    let h = self.map.hold(self.otpuskanie.p_a);
                    let s = sgn(h);
                    self.otpuskanie.u_slow = h - s * 0.9 * self.fric_at(self.otpuskanie.p_a);
                    if self.otpuskanie.u_slow * s > self.otpuskanie.u_frozen * s {
                        self.otpuskanie.u_slow = self.otpuskanie.u_frozen;
                    }
                    (self.sub, self.k) = (st::REL_FAST, 0);
                }
                Drive::Volts(self.otpuskanie.u_frozen)
            }
            st::REL_FAST => {
                self.k += 1;
                let u = self.otpuskanie.u_frozen + (self.otpuskanie.u_slow - self.otpuskanie.u_frozen) * self.k as f32 / 100.0;
                if moved {
                    self.otpuskanie.u_break = u;
                    (self.sub, self.k) = (st::REL_OFF, 0);
                    return Drive::Off;
                }
                if self.k >= 100 {
                    (self.sub, self.k) = (st::REL_SLOW, 0);
                }
                Drive::Volts(u)
            }
            st::REL_SLOW => {
                self.k += 1;
                let h = self.map.hold(self.otpuskanie.p_a);
                let s = sgn(h);
                let r = 0.3 * h.abs(); // В/с: от H до нуля за ~3 с
                let u = self.otpuskanie.u_slow - s * r * self.k as f32 * DT;
                if moved {
                    // заслонка трогается по кубу (сила растёт с наклоном r): тронулась раньше обнаружения на
                    // ∛(6·J′·сдвиг/r) + запаздывание среднего 4 отсчётов
                    let d = ((self.ring.mean(4) - self.otpuskanie.p_a) * toward).max(0.0);
                    let t_on = cbrt(6.0 * self.dynm.j * d / r.max(1e-3)) + 1.5 * DT;
                    self.otpuskanie.u_break = u + s * r * t_on;
                    (self.sub, self.k) = (st::REL_OFF, 0);
                    return Drive::Off;
                }
                if u * s <= 0.0 {
                    (self.sub, self.k) = (st::REL_OFF, 0);
                    return Drive::Off;
                }
                Drive::Volts(u)
            }
            _ => {
                // мост выкл.: пружина обязана вернуть на упор (в покой)
                self.k += 1;
                if self.k < 400 {
                    return Drive::Off;
                }
                let at = self.otpuskanie.i;
                if (self.ring.mean(20) - lh).abs() > 1.0 {
                    return self.fail(Beda::SpringReturn { at });
                }
                let h = self.map.hold(self.otpuskanie.p_a);
                let m = if self.otpuskanie.u_break.is_nan() || h.abs() < 0.05 {
                    0.0
                } else {
                    clamp(self.otpuskanie.u_break / h, 0.0, 1.0)
                };
                if let Some(x) = self.rep.margins.get_mut(at as usize) {
                    *x = m;
                }
                self.otpuskanie.margin = self.otpuskanie.margin.min(m);
                if m < ZAPAS_MIN {
                    return self.fail(Beda::SpringMargin { at });
                }
                self.otpuskanie.i += 1;
                self.reg.integ = 0.0;
                self.go(Ph::Otpuskanie);
                Drive::Off
            }
        }
    }
}
