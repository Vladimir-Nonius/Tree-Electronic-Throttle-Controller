//! Шаг 1. Покой и полярность: живы ли датчики, шумят ли, туда ли подключён мотор.

use super::{Beda, Kalibrovka, Kolco, Ph};
use crate::chisla::sqrt;
use crate::datchiki::FULL;
use crate::{DT, Drive, Most};

/// Покой: первые мс не считаем (датчики и фильтры устаканиваются), всего мс.
const REST_SKIP_MS: u32 = 100;
const REST_MS: u32 = 300;
/// Борт ниже: не начинаем, В.
const VBAT_MIN: f32 = 9.0;
/// Вольты при поиске трогания растут на столько, В/с.
const RAMP: f32 = 2.0;

/// Покой: суммы отклонений и квадратов от первого отсчёта окна (СКО без потери точности на больших кодах).
#[derive(Clone, Copy, Debug)]
pub struct PokoySt {
    pub first1: f32,
    pub first2: f32,
    pub sum1: f32,
    pub sum2: f32,
    pub sq1: f32,
    pub sq2: f32,
    pub n: u32,
}

impl PokoySt {
    pub const fn new() -> Self {
        PokoySt { first1: 0.0, first2: 0.0, sum1: 0.0, sum2: 0.0, sq1: 0.0, sq2: 0.0, n: 0 }
    }
}

impl Kalibrovka {
    pub(super) fn pokoy(&mut self, r1: f32, r2: f32, most: Most) -> Drive {
        let t = self.t;
        if t == REST_SKIP_MS + 1 {
            (self.pokoy.first1, self.pokoy.first2) = (r1, r2);
        }
        if t > REST_SKIP_MS {
            // СКО — от первого отсчёта окна (без потери точности на больших кодах)
            let (d1, d2) = (r1 - self.pokoy.first1, r2 - self.pokoy.first2);
            self.pokoy.sum1 += d1;
            self.pokoy.sum2 += d2;
            self.pokoy.sq1 += d1 * d1;
            self.pokoy.sq2 += d2 * d2;
            self.pokoy.n += 1;
        }
        if t < REST_MS {
            return Drive::Off;
        }
        if most == Most::Obryv {
            return self.fail(Beda::MotorOpen);
        }
        let n = self.pokoy.n.max(1) as f32;
        let (m1, m2) = (self.pokoy.sum1 / n, self.pokoy.sum2 / n);
        self.lh1 = self.pokoy.first1 + m1;
        self.lh2 = self.pokoy.first2 + m2;
        self.rep.noise = [sqrt(self.pokoy.sq1 / n - m1 * m1), sqrt(self.pokoy.sq2 / n - m2 * m2)];
        let vb = self.vb_sum / self.vb_n.max(1) as f32;
        if vb < VBAT_MIN {
            return self.fail(Beda::VbatLow);
        }
        let c = self.cfg;
        let mid = 0.5 * c.vref / c.kdiv;
        self.dir1 = if c.tps1_closed_v < mid { 1.0 } else { -1.0 };
        self.dir2 = if c.tps2_closed_v < mid { 1.0 } else { -1.0 };
        let span = c.span_v * c.kdiv / c.vref * FULL;
        (self.span1, self.span2) = (span, span);
        // покой — у закрытия: окно «закрыто» шире на четверть размаха
        let wide = c.window_v + 0.25 * c.span_v;
        let checks = [(1, self.lh1, c.tps1_closed_v, self.rep.noise[0]), (2, self.lh2, c.tps2_closed_v, self.rep.noise[1])];
        for (w, raw, cv, noise) in checks {
            if (self.volts(raw) - cv).abs() > wide {
                return self.fail(Beda::SensorWindow { which: w });
            }
            if noise > 0.01 * FULL {
                return self.fail(Beda::SensorNoise { which: w });
            }
        }
        self.ring = Kolco::new(); // в кольце — сырые коды покоя, в черновых % они бессмысленны
        self.go(Ph::Polyarnost);
        Drive::Off
    }
}

// ===== 2.2 Полярность и трогание =====================================================================================

/// Вниз от покоя давим не сильнее стольких троганий вверх: не поехала, значит, лежит на упоре.
const DN_STOP_K: f32 = 1.5;

impl Kalibrovka {
    pub(super) fn polyarnost(&mut self, r1: f32, r2: f32, lim: f32) -> Drive {
        let m = self.ring.mean(8);
        match self.sub {
            0 | 2 => {
                let up = self.sub == 0;
                let s = if up { 1.0 } else { -1.0 };
                let u = s * RAMP * self.k as f32 * DT;
                self.k += 1;
                if m * s < -0.5 {
                    return self.fail(Beda::Polarity);
                }
                if m * s > 0.5 {
                    // второй датчик обязан поехать туда же хотя бы на половину
                    if self.pos2(r2) * s < 0.25 {
                        return self.fail(Beda::SensorMismatch { at: 0 });
                    }
                    if up {
                        self.rep.u_up = u;
                    } else {
                        self.rep.u_dn = u;
                    }
                    self.sub += 1;
                    self.k = 0;
                    return Drive::Off;
                }
                if !up && u.abs() >= (DN_STOP_K * self.rep.u_up).min(0.98 * lim) {
                    // вниз не едет: лежит на упоре. Шкалу регулятора берём от трогания вверх
                    self.na_upore = true;
                    self.rep.u_dn = -self.rep.u_up;
                    self.sub += 1;
                    self.k = 0;
                    return Drive::Off;
                }
                if u.abs() >= 0.98 * lim {
                    return self.fail(Beda::NoMotion { up });
                }
                Drive::Volts(u)
            }
            _ => {
                // мост выкл.: пружина вернула в покой; коды покоя заново — средним последних 100 мс
                self.k += 1;
                if self.k == 1 {
                    (self.pokoy.sum1, self.pokoy.sum2, self.pokoy.n) = (0.0, 0.0, 0);
                }
                if self.k > 200 {
                    self.pokoy.sum1 += r1;
                    self.pokoy.sum2 += r2;
                    self.pokoy.n += 1;
                }
                if self.k >= 300 {
                    let n = self.pokoy.n.max(1) as f32;
                    (self.lh1, self.lh2) = (self.pokoy.sum1 / n, self.pokoy.sum2 / n);
                    self.ring = Kolco::new();
                    self.sub += 1;
                    self.k = 0;
                    if self.sub >= 4 {
                        // шкала регулятора — от напряжений трогания: всё в вольтах растёт с R/K вместе с J′,
                        // поэтому собственная частота регулятора от нагрева почти не меняется
                        let s = 0.5 * (self.rep.u_up - self.rep.u_dn);
                        self.reg.kp = s / 8.0;
                        self.reg.ki = 4.0 * self.reg.kp;
                        self.reg.kd = 0.012 * self.reg.kp;
                        self.upory.open = true;
                        self.go(Ph::Upory);
                    }
                }
                Drive::Off
            }
        }
    }
}
