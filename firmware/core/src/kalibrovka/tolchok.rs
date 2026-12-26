//! Шаг 6. Толчок с 30 %: задержка мотора. Начерно: точную найдут ходы (`hody`).

use super::vozvraty::{Sums, rk4};
use super::{Beda, Kalibrovka, PADAET_MS, PEREEZD, Ph, st};
use crate::chisla::clamp;
use crate::pasport::warn;
use crate::{DT, Drive};

/// Откуда толкаем, % хода; на сколько вольт сильнее пружины с трением; сколько мс. Собственное время мотора разошлось с возвратами
/// больше такой доли: предупредить.
pub const TOLCHOK_S: f32 = 30.0;
const TOLCHOK_V: f32 = 1.5;
const TOLCHOK_MS: u32 = 60;
const TAU_RAZNICA: f32 = 0.6;

/// Толчок: отсчётов (до 60 мс + запас).
const N_KICK: usize = 128;

/// Перебор мёртвого времени: 0..8 мс шагом 0.25 мс.
const DEAD_N: usize = 33;

const DEAD_STEP: f32 = 0.25;

/// Толчок: кривая, её длина, напряжение толчка; ошибка по каждому мёртвому времени перебора и индекс перебора;
/// мс, когда вернулась к покою (+0.5 %).
#[derive(Clone, Copy, Debug)]
pub struct TolchokSt {
    /// Напряжение удержания перед толчком — начало модели тока, В.
    pub u_hold: f32,
    pub y: [f32; N_KICK],
    pub n: usize,
    pub u: f32,
    pub sse: [f32; DEAD_N],
    pub di: usize,
    pub crossed: u32,
}

impl TolchokSt {
    pub const fn new() -> Self {
        TolchokSt { u_hold: 0.0, y: [0.0; N_KICK], n: 0, u: 0.0, sse: [f32::MAX; DEAD_N], di: 0, crossed: 0 }
    }
}

impl Kalibrovka {
    /// Модель толчка с запаздыванием мотора `dead`, мс: напряжение «в силе» идёт от удержания к толчку первым
    /// порядком с постоянной `dead` (ток L/R: чистая задержка врала на 1–2 мс — время, за которое ток от удержания
    /// дорастает до трогания, зависит от того, на какой ветви петли стояло удержание). Сумма квадратов невязки.
    fn tolchok_sse(&self, dead: f32) -> f32 {
        const SUB: u32 = 4;
        let h = DT / SUB as f32;
        let (j, dd, uk) = (self.dynm.j, self.dd, self.tolchok.u);
        // неявный Эйлер: устойчив при любом dead, при dead = 0 — сразу толчок
        let a = h / (dead * 1e-3 + h);
        let mut u = self.tolchok.u_hold;
        let y = self.tolchok.y.get(..self.tolchok.n).unwrap_or(&[]);
        let (mut p, mut v) = (y.first().copied().unwrap_or(0.0), 0.0f32);
        let mut se = 0.0;
        for &yk in y.iter().skip(1) {
            for _ in 0..SUB {
                u += a * (uk - u);
                let net = u - self.map.hold(p) - self.fric_at(p);
                if v <= 0.0 && net <= 0.0 {
                    v = 0.0;
                    continue;
                }
                let acc = |q: f32, w: f32| (u - self.map.hold(q) - self.fric_at(q) - dd * w) / j;
                (p, v) = rk4(p, v, h, &acc);
            }
            se += (p - yk) * (p - yk);
        }
        se
    }

    /// τ толчка: J′ и D′ вместе линейным МНК (двойной интеграл) по кривой после мёртвого времени.
    fn tolchok_tau(&self) -> f32 {
        let n0 = (self.dynm.dead_ms + 0.999) as usize;
        let y = self.tolchok.y.get(n0..self.tolchok.n).unwrap_or(&[]);
        let u = self.tolchok.u;
        // j·X1 + D·I1 = ∬(u − H − F): та же форма, что у возврата, с «H» = H + F − u
        let s = Sums::of(y, DT, f32::NEG_INFINITY, |p| self.map.hold(p) + self.fric_at(p) - u);
        let det = s.s11 * s.s22 - s.s12 * s.s12;
        if s.n < 5 || det <= 0.0 {
            return f32::NAN;
        }
        let j = (s.s1h * s.s22 - s.s2h * s.s12) / det;
        let d = (s.s11 * s.s2h - s.s12 * s.s1h) / det;
        if d > 0.0 { j / d } else { f32::NAN }
    }

    pub(super) fn tolchok(&mut self, p: f32, lim: f32) -> Drive {
        match self.sub {
            st::GO | st::HOLD => {
                let (u, done) = self.approach(TOLCHOK_S, PEREEZD, 600, p, lim);
                if !done {
                    return Drive::Volts(u);
                }
                let y0 = self.held.p;
                self.tolchok.u = self.map.hold(y0) + self.fric_at(y0) + TOLCHOK_V;
                self.tolchok.u_hold = self.held.u; // удержание перед толчком — начало модели тока
                self.tolchok.y = [0.0; N_KICK];
                if let Some(x) = self.tolchok.y.get_mut(0) {
                    *x = y0;
                }
                self.tolchok.n = 1;
                self.sub = st::KICK_PUSH;
                self.k = 0;
                Drive::Volts(self.tolchok.u)
            }
            st::KICK_PUSH => {
                self.k += 1;
                if let Some(x) = self.tolchok.y.get_mut(self.tolchok.n) {
                    *x = p;
                    self.tolchok.n += 1;
                }
                if self.k >= TOLCHOK_MS.min(N_KICK as u32 - 1) {
                    (self.sub, self.k, self.tolchok.di, self.tolchok.crossed) = (st::KICK_BRAKE, 0, 0, 0);
                    return Drive::Volts(0.0);
                }
                Drive::Volts(self.tolchok.u)
            }
            _ => {
                // торможение назад к покою; пока тормозит — по одной пробе мёртвого времени за такт
                self.k += 1;
                if self.tolchok.di < DEAD_N {
                    let v = self.tolchok_sse(self.tolchok.di as f32 * DEAD_STEP);
                    if let Some(x) = self.tolchok.sse.get_mut(self.tolchok.di) {
                        *x = v;
                    }
                    self.tolchok.di += 1;
                    if self.tolchok.di == DEAD_N && !self.dead_pick() {
                        return self.fail(Beda::DynNoFit { what: 3 });
                    }
                }
                if self.tolchok.crossed == 0 && p <= self.map.lh + 0.5 {
                    self.tolchok.crossed = self.k;
                }
                if self.tolchok.crossed == 0 && self.k > PADAET_MS.1 * 3 {
                    return self.fail(Beda::ReturnSlow { from: TOLCHOK_S as u8 });
                }
                if self.tolchok.di >= DEAD_N && self.tolchok.crossed > 0 && self.k > self.tolchok.crossed + 300 {
                    let tk = self.tolchok_tau();
                    let tr = self.dynm.j / self.dd;
                    self.rep.tau_kick = tk * 1e3;
                    self.rep.tau_ret = tr * 1e3;
                    let dev = (tk / tr - 1.0).abs();
                    if dev.is_nan() || dev > TAU_RAZNICA {
                        self.warn |= warn::KICK_TAU;
                    }
                    self.go(Ph::Lyuft);
                    return Drive::Off;
                }
                Drive::Volts(0.0)
            }
        }
    }

    /// Мёртвое время: лучшая проба перебора, уточнённая параболой по соседям. Упёрлось в край — не сходится (false).
    fn dead_pick(&mut self) -> bool {
        let (mut bi, mut bv) = (0usize, f32::MAX);
        for (i, &v) in self.tolchok.sse.iter().enumerate() {
            if v < bv {
                (bi, bv) = (i, v);
            }
        }
        if bi + 1 >= DEAD_N || !bv.is_finite() {
            return false;
        }
        let mut x = bi as f32;
        if bi > 0
            && let (Some(&a), Some(&c)) = (self.tolchok.sse.get(bi - 1), self.tolchok.sse.get(bi + 1))
        {
            let den = a - 2.0 * bv + c;
            if den > 0.0 {
                x += clamp(0.5 * (a - c) / den, -0.5, 0.5);
            }
        }
        self.dynm.dead_ms = x * DEAD_STEP;
        true
    }
}
