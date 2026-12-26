//! Шаг 7. Люфт редуктора. Регулятор его не читает.

use super::vozvraty::rk4;
use super::{Kalibrovka, Ph, st};
use crate::pasport::warn;
use crate::{DT, Drive};

/// Доля трения мотора в общем: до зубьев он трётся только сам. Не меряется, вписана.
const DOLYA_MOTORA: f32 = 0.45;

/// Доли напряжения трогания у покоя для мерного импульса люфта (от меньшего).
const LASH_AMPS: [f32; 7] = [0.6, 0.7, 0.8, 0.9, 1.0, 1.15, 1.3];

/// Предел зазора в модели люфта, % хода.
const LASH_MAX: f32 = 30.0;

/// Люфт: пауза после посадки, мс; ждём трогания от импульса, мс; подбор модели после возврата, мс; пауза перед
/// повтором с большим импульсом, мс.
const LASH_WAIT_MS: u32 = 150;

const LASH_PULSE_MS: u32 = 80;

const LASH_MODEL_MS: u32 = 400;

const LASH_MISS_MS: u32 = 300;

/// Люфт: чем кончилось.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LashWhy {
    /// Ещё не мерили.
    NotYet,
    /// Измерен.
    Ok,
    /// Посадка мотора импульсом вниз сдвинула заслонку — порог трогания ниже ожидаемого.
    SeatMoved,
    /// Ни один мерный импульс не сдвинул заслонку.
    NoMove,
    /// Тронулась раньше, чем мотор мог пройти хоть какой-то зазор (модель не сходится).
    TooEarly,
    /// Задержка больше, чем у модели с предельным зазором.
    TooBig,
}

/// Поиск люфта: по одной модели за такт.
#[derive(Clone, Copy, Debug)]
pub struct Bis {
    pub stage: u8,
    pub lo: f32,
    pub hi: f32,
    pub it: u8,
    pub g_lo: f32,
}

/// Люфт: опорное положение, порог сдвига, задержка трогания, амплитуда импульса, поиск модели; итог, % хода.
#[derive(Clone, Copy, Debug)]
pub struct LyuftSt {
    pub p_ref: f32,
    pub delta: f32,
    pub td: f32,
    pub amp: f32,
    pub bis: Bis,
    pub pct: f32,
}

impl LyuftSt {
    pub const fn new() -> Self {
        LyuftSt {
            p_ref: 0.0,
            delta: 0.3,
            td: 0.0,
            amp: 0.0,
            bis: Bis { stage: 0, lo: 0.0, hi: LASH_MAX, it: 0, g_lo: 0.0 },
            pct: f32::NAN,
        }
    }
}

/// Модель люфта: мотор из покоя (после мёртвого времени `dead`, мс) толкает напряжением u сквозь зазор `gap`, %;
/// до зубьев — только своё трение fm; после — вместе с заслонкой против `hf` (H + F у покоя). Возвращает мс, на которой
/// сдвиг заслонки (среднее 4 последних отсчётов, как у прошивки) достиг `delta`. Не достиг за 300 мс: мотор дошёл
/// до зубьев, но толчка мало (u ниже H + F, зазор мал для разгона) — 0 («зазор мал»); не дошёл — f32::MAX. Так
/// задержка не убывает с ростом зазора — годится для бисекции.
#[allow(clippy::too_many_arguments)]
fn lyuft_td(gap: f32, u: f32, j: f32, dd: f32, fm: f32, hf: f32, dead: f32, delta: f32) -> f32 {
    const SUB: u32 = 4;
    let h = DT / SUB as f32;
    let (mut x, mut v) = (0.0f32, 0.0f32);
    let mut last = [0.0f32; 4];
    for k in 1..=300u32 {
        for s in 0..SUB {
            let t_ms = (k - 1) as f32 + s as f32 / SUB as f32;
            if t_ms < dead {
                continue;
            }
            let joint = x >= gap;
            let load = if joint { hf } else { fm };
            if v <= 0.0 && u <= load {
                v = 0.0; // не трогается: трение держит
                continue;
            }
            let acc = |_: f32, w: f32| (u - load - dd * w) / j;
            (x, v) = rk4(x, v, h, &acc);
            if v < 0.0 {
                v = 0.0;
            }
        }
        let d = (x - gap).max(0.0);
        last = [last[1], last[2], last[3], d];
        if k >= 4 && (last[0] + last[1] + last[2] + last[3]) / 4.0 >= delta {
            return k as f32;
        }
    }
    if x >= gap { 0.0 } else { f32::MAX }
}

impl Kalibrovka {
    pub(super) fn lyuft(&mut self, lim: f32) -> Drive {
        let m = self.map;
        let f = m.fric;
        match self.sub {
            st::LASH_REST => {
                // покой; порог «сдвинулась» — от шума основного датчика (среднее 4 отсчётов)
                self.k += 1;
                if self.k < 300 {
                    return Drive::Off;
                }
                self.lyuft.p_ref = self.ring.mean(20);
                self.lyuft.delta = (3.0 * self.rep.noise_pct).max(0.3);
                (self.sub, self.k) = (st::LASH_SEAT, 0);
                Drive::Off
            }
            st::LASH_SEAT => {
                // посадка: мотор к зубьям «закрывающей» стороны, ниже порога трогания заслонки вниз; напряжение плавно
                // (150 мс), чтобы мотор не разгонялся через зазор. Удар зубьев всё равно может сдвинуть заслонку на
                // доли % (её держит трение) — это не беда: мост выкл. — пружина вернёт её в покой вместе с мотором.
                // Беда — если посадка сдвинула её как трогание (уехала на 2 % и дальше)
                self.k += 1;
                let seat = -0.5 * (-m.hold(m.lh - 0.01) + f);
                if self.k < 250 {
                    return Drive::Volts(seat * (self.k as f32 / 150.0).min(1.0));
                }
                if (self.ring.mean(8) - self.lyuft.p_ref).abs() > 2.0 {
                    self.lyuft_konec(LashWhy::SeatMoved);
                    return Drive::Off;
                }
                (self.sub, self.k) = (st::LASH_WAIT, 0);
                Drive::Off
            }
            st::LASH_WAIT => {
                self.k += 1;
                if self.k < LASH_WAIT_MS {
                    return Drive::Off;
                }
                self.lyuft.p_ref = self.ring.mean(20);
                let base = m.hold(m.lh + 0.01) + f;
                self.lyuft.amp = LASH_AMPS.get(self.rep.lash_tries as usize).copied().unwrap_or(1.0) * base;
                self.lyuft.amp = self.lyuft.amp.min(lim);
                (self.sub, self.k) = (st::LASH_PULSE, 0);
                Drive::Volts(self.lyuft.amp)
            }
            st::LASH_PULSE => {
                self.k += 1;
                if self.ring.mean(4) - self.lyuft.p_ref >= self.lyuft.delta {
                    self.lyuft.td = self.k as f32;
                    self.rep.lash_td_ms = self.k;
                    self.rep.lash_u = self.lyuft.amp;
                    self.lyuft.bis = Bis { stage: 0, lo: 0.0, hi: LASH_MAX, it: 0, g_lo: 0.0 };
                    (self.sub, self.k) = (st::LASH_MODEL, 0);
                    return Drive::Off;
                }
                if self.k >= LASH_PULSE_MS {
                    (self.sub, self.k) = (st::LASH_MISS, 0);
                    return Drive::Off;
                }
                Drive::Volts(self.lyuft.amp)
            }
            st::LASH_MODEL => {
                // пружина вернула; по одной модели за такт
                self.k += 1;
                if self.rep.lash_why == LashWhy::NotYet {
                    self.lyuft_shag();
                }
                if self.k >= LASH_MODEL_MS && self.rep.lash_why != LashWhy::NotYet {
                    self.rep.lash_tries = self.rep.lash_tries.saturating_add(1);
                    self.lyuft_konec(self.rep.lash_why);
                }
                Drive::Off
            }
            _ => {
                self.k += 1;
                if self.k >= LASH_MISS_MS {
                    self.rep.lash_tries = self.rep.lash_tries.saturating_add(1);
                    if self.rep.lash_tries as usize >= LASH_AMPS.len() {
                        self.lyuft_konec(LashWhy::NoMove);
                    } else {
                        (self.sub, self.k) = (st::LASH_SEAT, 0);
                    }
                }
                Drive::Off
            }
        }
    }

    /// Задержка троганья по модели для зазора g, мс.
    fn lyuft_model(&self, g: f32) -> f32 {
        let m = self.map;
        let f = m.fric;
        let hf = m.hold(m.lh + 0.01) + f;
        lyuft_td(g, self.lyuft.amp, self.dynm.j, self.dd, DOLYA_MOTORA * f, hf, self.dynm.dead_ms, self.lyuft.delta)
    }

    /// Шаг поиска зазора: границы, потом две бисекции — наименьший зазор с задержкой ≥ измеренной и ≥ измеренной + 1
    /// мс; люфт — середина между ними.
    fn lyuft_shag(&mut self) {
        let b = self.lyuft.bis;
        match b.stage {
            0 => {
                if self.lyuft_model(0.0) > self.lyuft.td + 0.5 {
                    self.rep.lash_why = LashWhy::TooEarly;
                } else {
                    self.lyuft.bis.stage = 1;
                }
            }
            1 => {
                if self.lyuft_model(LASH_MAX) < self.lyuft.td {
                    self.rep.lash_why = LashWhy::TooBig;
                } else {
                    self.lyuft.bis = Bis { stage: 2, lo: 0.0, hi: LASH_MAX, it: 0, g_lo: 0.0 };
                }
            }
            _ => {
                let goal = if b.stage == 2 { self.lyuft.td } else { self.lyuft.td + 1.0 };
                let mid = 0.5 * (b.lo + b.hi);
                if self.lyuft_model(mid) >= goal {
                    self.lyuft.bis.hi = mid;
                } else {
                    self.lyuft.bis.lo = mid;
                }
                self.lyuft.bis.it += 1;
                if self.lyuft.bis.it >= 20 {
                    if b.stage == 2 {
                        self.lyuft.bis = Bis { stage: 3, lo: 0.0, hi: LASH_MAX, it: 0, g_lo: self.lyuft.bis.hi };
                    } else {
                        self.lyuft.pct = 0.5 * (b.g_lo + self.lyuft.bis.hi);
                        self.rep.lash_why = LashWhy::Ok;
                    }
                }
            }
        }
    }

    fn lyuft_konec(&mut self, why: LashWhy) {
        self.rep.lash_why = why;
        if why != LashWhy::Ok {
            self.lyuft.pct = f32::NAN;
            self.warn |= warn::LASH_UNKNOWN;
        }
        self.reg.integ = 0.0;
        self.go(Ph::Otpuskanie);
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    #[test]
    fn bolshe_zazor_pozzhe_tronulas() {
        // больше зазор — позже трогается
        let (u, j, dd, fm, hf) = (2.0, 1.19e-4, 6.16e-3, 0.5, 2.57);
        let mut prev = 0.0;
        for g in [0.0, 1.0, 2.35, 5.0, 9.4] {
            let t = lyuft_td(g, u, j, dd, fm, hf, 1.0, 0.3);
            assert!(t >= prev && t < 200.0, "зазор {g}: {t} мс");
            prev = t;
        }
    }
}
