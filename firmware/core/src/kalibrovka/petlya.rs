//! Шаг 3. Петля 1 -> 97 -> 1 %: пружина H и трение F по ячейкам.

use super::{Beda, Kalibrovka, PACE_LOOP, PEREEZD, Ph, U_POKOYA};
use crate::Drive;
use crate::pasport::{NB, STEP};

/// Концы петли, % хода, и скорость прохода, %/с.
const NIZ: f32 = 1.0;
const VERH: f32 = 97.0;
const PROHOD: f32 = 10.0;

/// Ветка петли по ячейкам: сумма напряжений, скоростей, число точек.
#[derive(Clone, Copy, Debug)]
pub struct Branch {
    pub su: [f32; NB],
    pub sv: [f32; NB],
    pub n: [u16; NB],
}

impl Branch {
    pub const fn new() -> Self {
        Branch { su: [0.0; NB], sv: [0.0; NB], n: [0; NB] }
    }

    fn add(&mut self, p: f32, u: f32, v: f32) {
        let i = (p / STEP + 0.5).clamp(0.0, (NB - 1) as f32) as usize;
        if let (Some(su), Some(sv), Some(n)) = (self.su.get_mut(i), self.sv.get_mut(i), self.n.get_mut(i)) {
            *su += u;
            *sv += v;
            *n = n.saturating_add(1);
        }
    }

    /// (среднее напряжение, средняя скорость) ячейки, если точек ≥ 3.
    fn mean(&self, i: usize) -> Option<(f32, f32)> {
        match (self.su.get(i), self.sv.get(i), self.n.get(i)) {
            (Some(&su), Some(&sv), Some(&n)) if n >= 3 => Some((su / n as f32, sv / n as f32)),
            _ => None,
        }
    }

    fn total(&self) -> u32 {
        self.n.iter().map(|&n| n as u32).sum()
    }
}

/// Петля: накопители по веткам (вверх / вниз), трение по ячейкам, мс «катится» подряд.
#[derive(Clone, Copy, Debug)]
pub struct PetlyaSt {
    pub roll: u32,
    pub up_open: Branch,
    pub dn_open: Branch,
    pub fric_open: [f32; NB],
}

impl PetlyaSt {
    pub const fn new() -> Self {
        PetlyaSt { roll: 0, up_open: Branch::new(), dn_open: Branch::new(), fric_open: [-1.0; NB] }
    }
}

/// Пустые ячейки (NaN): внутри — линейно; за краями — продолжение прямой по двум крайним ячейкам на 3 ячейки,
/// дальше — постоянное (пружина у краёв линейная).
fn fill(t: &mut [f32; NB]) {
    const EXTRA: usize = 3;
    let valid: [bool; NB] = core::array::from_fn(|i| t.get(i).is_some_and(|x| !x.is_nan()));
    let Some(first) = valid.iter().position(|&v| v) else {
        *t = [0.0; NB];
        return;
    };
    let last = valid.iter().rposition(|&v| v).unwrap_or(first);
    let g = |t: &[f32; NB], i: usize| t.get(i).copied().unwrap_or(0.0);
    let second = (first + 1..=last).find(|&k| valid.get(k).copied().unwrap_or(false));
    let before_last = (first..last).rev().find(|&k| valid.get(k).copied().unwrap_or(false));
    let s_lo = second.map_or(0.0, |k| (g(t, k) - g(t, first)) / (k - first) as f32);
    let s_hi = before_last.map_or(0.0, |k| (g(t, last) - g(t, k)) / (last - k) as f32);
    let (fv, lv) = (g(t, first), g(t, last));
    let mut prev = first;
    for i in 0..NB {
        let v = if i < first {
            fv - s_lo * (first - i).min(EXTRA) as f32
        } else if i > last {
            lv + s_hi * (i - last).min(EXTRA) as f32
        } else if valid.get(i).copied().unwrap_or(false) {
            prev = i;
            continue;
        } else {
            let next = (i..=last).find(|&k| valid.get(k).copied().unwrap_or(false)).unwrap_or(last);
            let (a, b) = (g(t, prev), g(t, next));
            a + (b - a) * (i - prev) as f32 / (next - prev).max(1) as f32
        };
        if let Some(x) = t.get_mut(i) {
            *x = v;
        }
    }
}

impl Kalibrovka {
    pub(super) fn petlya(&mut self, p: f32, lim: f32) -> Drive {
        let (goal, rate, dir) = match self.sub {
            0 => (NIZ, PEREEZD, 0.0),
            1 => (VERH, PROHOD, 1.0),
            _ => (NIZ, PROHOD, -1.0),
        };
        if self.reg.fresh {
            // с упора «закрыто» — прижатой (половина трогания вниз): к началу ветки подъедет снизу, уже на верхней
            // ветви петли, без срыва с залипания на старте
            self.reg.integ = 0.5 * self.rep.u_dn;
        }
        let (u, arrived, moved) = self.track(goal, rate, p, lim, PACE_LOOP, true);
        if self.k > 0 {
            // приехала: 200 мс постоять, потом следующая ветка
            self.k += 1;
            if self.k > 200 {
                self.sub += 1;
                self.k = 0;
                self.petlya.roll = 0;
                self.kopilka.restart();
                if self.sub > 2 {
                    if let Err(f) = self.build(0.0) {
                        return self.fail(f);
                    }
                    self.go(Ph::Vozvraty);
                }
            }
            return Drive::Volts(u);
        }
        if dir != 0.0 {
            self.kopilka.push(p, u, dir, self.map.lh);
        }
        if dir != 0.0 {
            let v = self.ring.slope(32);
            let rolling =
                moved && (self.reg.target - p).abs() < 1.0 && v * dir >= 0.3 * rate && (p - self.map.lh).abs() > U_POKOYA;
            self.petlya.roll = if rolling { self.petlya.roll + 1 } else { 0 };
            // катится она только выше покоя (дальше полосы U_POKOYA от него)
            if self.petlya.roll > 100 {
                let b = if dir > 0.0 { &mut self.petlya.up_open } else { &mut self.petlya.dn_open };
                b.add(p, u, v);
            }
        }
        if arrived {
            self.k = 1;
        }
        if self.t > 60_000 {
            return self.fail(Beda::NoMotion { up: dir > 0.0 });
        }
        Drive::Volts(u)
    }

    /// Петля -> таблицы H и F при известной (d + dm) `dd`: ветки разошлись ещё на dd·v — вычесть.
    pub(super) fn build(&mut self, dd: f32) -> Result<(), Beda> {
        let lh = self.map.lh;
        let mut ho = [f32::NAN; NB];
        self.petlya.fric_open = [-1.0; NB];
        // 1. ячейки с обеими ветками: середина — H, полуширина — F (обе без скоростной добавки)
        for i in 0..NB {
            let c = i as f32 * STEP;
            if let (true, Some((ua, va)), Some((ub, vb))) =
                (c >= lh + U_POKOYA, self.petlya.up_open.mean(i), self.petlya.dn_open.mean(i))
                && let (Some(x), Some(f)) = (ho.get_mut(i), self.petlya.fric_open.get_mut(i))
            {
                *x = 0.5 * (ua + ub) - dd * 0.5 * (va + vb);
                *f = (0.5 * (ua - ub) - dd * 0.5 * (va - vb)).max(0.0);
            }
        }
        // одна ветка (концы прохода, края полосы у покоя) — не берём: у разворота ветка недописана и смещена (ячейка
        // 97.5 % одной веткой давала наклон вниз и −13 % при продолжении к 100 %); пробелы и края — продолжением
        // пружины по ячейкам с обеими ветками
        let n_o = self.petlya.fric_open.iter().filter(|f| **f >= 0.0).count();
        if n_o < 3 {
            return Err(Beda::SweepNoData { open: true });
        }
        // покой высоко над низом петли — у заслонки limp-home посередине (две пружины): этот файл не для неё
        if lh - U_POKOYA > NIZ + STEP {
            return Err(Beda::SweepNoData { open: false });
        }
        // F у покоя — две первые ячейки с данными (нагрузка шестерён там меньше всего); это и
        // `map.fric`, и трение возвратов
        let (mut fs, mut vs, mut nf) = (0.0, 0.0, 0);
        for i in 0..NB {
            if let (Some(&f), Some((_, va)), Some((_, vb))) =
                (self.petlya.fric_open.get(i), self.petlya.up_open.mean(i), self.petlya.dn_open.mean(i))
                && f >= 0.0
                && nf < 2
            {
                fs += f;
                vs += 0.5 * (va - vb);
                nf += 1;
            }
        }
        let nf = nf.max(1) as f32;
        self.map.fric = fs / nf;
        if dd == 0.0 {
            self.rep.f_ret_raw = fs / nf;
            self.rep.v_ret = vs / nf;
        }
        fill(&mut ho);
        self.map.hold_open = ho;
        self.rep.loop_pts = [self.petlya.up_open.total(), self.petlya.dn_open.total()];
        Ok(())
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    #[test]
    fn pustye_yacheyki() {
        let mut t = [f32::NAN; NB];
        t[3] = 1.0;
        t[7] = 3.0;
        fill(&mut t);
        assert!((t[5] - 2.0).abs() < 1e-6);
        assert!((t[0] - (-0.5)).abs() < 1e-6);
    }
}
