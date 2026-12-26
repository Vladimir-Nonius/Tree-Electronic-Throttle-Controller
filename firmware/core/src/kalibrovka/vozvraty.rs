//! Шаг 4. Возвраты с 84 и 60 %: инерция J, ЭДС D, вязкость Dm. Начерно: точные числа найдут ходы (`hody`).

use super::{Beda, Kalibrovka, Kolco, PADAET_MS, PEREEZD, Ph, U_POKOYA, st};
use crate::chisla::sqrt;
use crate::pasport::{Dyn, warn};
use crate::{DT, Drive};

/// С каких высот бросаем, % хода: главная и для сверки. Инерция с них разошлась больше такой доли: предупредить.
const VERH: f32 = 84.0;
const SERED: f32 = 60.0;
const J_RAZNICA: f32 = 0.2;

/// Кривые возвратов: выключенный мост (~0.2 с) и торможение (~1 с), отсчёты; длиннее — прорежаются вдвое.
const N_OFF: usize = 512;

const N_BRAKE: usize = 1024;

/// Кривая опыта: y[0] — положение в миг переключения, y[i] — через i·step мс; при переполнении прорежается вдвое.
#[derive(Clone, Copy, Debug)]
pub struct Curve<const N: usize> {
    pub y: [f32; N],
    pub n: usize,
    pub step: u32,
}

impl<const N: usize> Curve<N> {
    pub const fn new() -> Self {
        Curve { y: [0.0; N], n: 0, step: 1 }
    }

    fn start(&mut self, y0: f32) {
        self.n = 0;
        self.step = 1;
        self.store(y0);
    }

    fn store(&mut self, p: f32) {
        if let Some(x) = self.y.get_mut(self.n) {
            *x = p;
            self.n += 1;
        }
    }

    /// Отсчёт через t мс после переключения (t = 1, 2, …).
    fn push(&mut self, t: u32, p: f32) {
        if !t.is_multiple_of(self.step.max(1)) {
            return;
        }
        if self.n >= N {
            let half = self.n.div_ceil(2);
            for i in 0..half {
                let v = self.y.get(2 * i).copied().unwrap_or(0.0);
                if let Some(x) = self.y.get_mut(i) {
                    *x = v;
                }
            }
            self.n = half;
            self.step = self.step.saturating_mul(2);
            if !t.is_multiple_of(self.step.max(1)) {
                return;
            }
        }
        self.store(p);
    }

    fn data(&self) -> &[f32] {
        self.y.get(..self.n).unwrap_or(&[])
    }

    fn h(&self) -> f32 {
        self.step as f32 * DT
    }
}

/// Суммы нормальных уравнений возврата по дважды проинтегрированному уравнению. Столбцы: X1 = y − y0,
/// I1 = ∫(y − y0)dt, T2 = t²/2, GH = −∬H(y)dt². Уравнение возврата j·a + c·v = −(H − F) после двойного
/// интегрирования (старт из покоя): j·X1 + c·I1 = GH + F·T2.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sums {
    pub s11: f32,
    pub s12: f32,
    pub s13: f32,
    pub s1h: f32,
    pub s22: f32,
    pub s23: f32,
    pub s2h: f32,
    pub s33: f32,
    pub s3h: f32,
    pub n: u32,
}

impl Sums {
    /// По кривой y (шаг h, с) до первого отсчёта не выше `lim`; `hold` — H(p), В.
    pub fn of(y: &[f32], h: f32, lim: f32, hold: impl Fn(f32) -> f32) -> Self {
        let mut s = Sums::default();
        let Some(&y0) = y.first() else { return s };
        let (mut x_prev, mut i1, mut g_prev, mut g1, mut gh) = (0.0f32, 0.0f32, -hold(y0), 0.0f32, 0.0f32);
        for (k, &yk) in y.iter().enumerate().skip(1) {
            if yk <= lim {
                break;
            }
            let t = k as f32 * h;
            let x = yk - y0;
            i1 += 0.5 * (x_prev + x) * h;
            let g = -hold(yk);
            let g1_new = g1 + 0.5 * (g_prev + g) * h;
            gh += 0.5 * (g1 + g1_new) * h;
            g1 = g1_new;
            g_prev = g;
            x_prev = x;
            let t2 = 0.5 * t * t;
            s.s11 += x * x;
            s.s12 += x * i1;
            s.s13 += x * t2;
            s.s1h += x * gh;
            s.s22 += i1 * i1;
            s.s23 += i1 * t2;
            s.s2h += i1 * gh;
            s.s33 += t2 * t2;
            s.s3h += t2 * gh;
            s.n += 1;
        }
        s
    }

    /// j и c вместе (мост выкл.: c = Dм) при трении F. None — вырождено. c < 0 — упёрлось в границу: c = 0, только j.
    fn j_c(&self, f: f32) -> Option<(f32, f32, bool)> {
        let (b1, b2) = (self.s1h + f * self.s13, self.s2h + f * self.s23);
        let det = self.s11 * self.s22 - self.s12 * self.s12;
        if self.n >= 5 && det > 1e-12 * self.s11 * self.s22 {
            let j = (b1 * self.s22 - b2 * self.s12) / det;
            let c = (self.s11 * b2 - self.s12 * b1) / det;
            if c >= 0.0 {
                return Some((j, c, false));
            }
        }
        (self.n >= 3 && self.s11 > 0.0).then(|| (b1 / self.s11, 0.0, true))
    }

    /// c при известном j (торможение: c = D′ + Dм).
    fn c_of(&self, j: f32, f: f32) -> Option<f32> {
        (self.n >= 3 && self.s22 > 0.0).then(|| (self.s2h + f * self.s23 - j * self.s12) / self.s22)
    }
}

/// Шаг RK4 для p'' = acc(p, v).
pub(super) fn rk4(p: f32, v: f32, h: f32, acc: &impl Fn(f32, f32) -> f32) -> (f32, f32) {
    let (k1x, k1v) = (v, acc(p, v));
    let (k2x, k2v) = (v + 0.5 * h * k1v, acc(p + 0.5 * h * k1x, v + 0.5 * h * k1v));
    let (k3x, k3v) = (v + 0.5 * h * k2v, acc(p + 0.5 * h * k2x, v + 0.5 * h * k2v));
    let (k4x, k4v) = (v + h * k3v, acc(p + h * k3x, v + h * k3v));
    (p + h / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x), v + h / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v))
}

/// Возвраты: кривые (мост выкл. с высоты и со средины, торможение), их длительности, высота, проскок покоя.
#[derive(Clone, Copy, Debug)]
pub struct VozvratySt {
    pub off_hi: Curve<N_OFF>,
    pub off_mid: Curve<N_OFF>,
    pub brake: Curve<N_BRAKE>,
    pub off_ms: u32,
    pub brake_ms: u32,
    pub from: f32,
    pub overshoot: f32,
}

impl VozvratySt {
    pub const fn new() -> Self {
        VozvratySt {
            off_hi: Curve::new(),
            off_mid: Curve::new(),
            brake: Curve::new(),
            off_ms: 0,
            brake_ms: 0,
            from: 0.0,
            overshoot: 0.0,
        }
    }
}

impl Kalibrovka {
    pub(super) fn vozvraty(&mut self, p: f32, lim: f32) -> Drive {
        let (h, brake) = match self.exp {
            0 => (VERH, false),
            1 => (SERED, false),
            _ => (VERH, true),
        };
        let act = if brake { Drive::Volts(0.0) } else { Drive::Off };
        match self.sub {
            st::GO | st::HOLD => {
                let (u, done) = self.approach(h, PEREEZD, 600, p, lim);
                if !done {
                    return Drive::Volts(u);
                }
                let y0 = self.held.p;
                match self.exp {
                    0 => self.vozvraty.off_hi.start(y0),
                    1 => self.vozvraty.off_mid.start(y0),
                    _ => self.vozvraty.brake.start(y0),
                }
                self.sub = st::RET_FALL;
                self.k = 0;
                act
            }
            st::RET_FALL => {
                self.k += 1;
                let k = self.k;
                match self.exp {
                    0 => self.vozvraty.off_hi.push(k, p),
                    1 => self.vozvraty.off_mid.push(k, p),
                    _ => self.vozvraty.brake.push(k, p),
                }
                if p <= self.map.lh {
                    // дошла до упора: придержать
                    match self.exp {
                        0 => self.vozvraty.off_ms = k,
                        1 => self.rep.ret_mid_ms = k,
                        _ => self.vozvraty.brake_ms = k,
                    }
                    self.sub = st::RET_STOP;
                    self.k = 0;
                    return Drive::Volts(0.0);
                }
                // рамка — только мосту выкл.; торможению — лишь общий предел
                if (!brake && k > PADAET_MS.1) || k > 10 * PADAET_MS.1 {
                    return self.fail(Beda::ReturnSlow { from: h as u8 });
                }
                act
            }
            _ => {
                self.k += 1;
                if self.k >= 600 {
                    self.exp += 1;
                    self.sub = st::GO;
                    self.k = 0;
                    self.reg.fresh = true;
                    self.reg.integ = 0.0;
                    self.ring = Kolco::new();
                    if self.exp > 2 {
                        if let Err(f) = self.fit_dyn() {
                            return self.fail(f);
                        }
                        self.go(Ph::Vybeg);
                    }
                    return Drive::Off;
                }
                Drive::Volts(0.0)
            }
        }
    }

    /// J′ и Dм (мост выкл.), D′ + Dм (торможение); F возвратов — у покоя минус скоростная добавка петли
    /// (d + dm)·v — итерациями. Потом таблицы заново, проскок и СКО модели.
    fn fit_dyn(&mut self) -> Result<(), Beda> {
        let lim = self.map.lh + U_POKOYA;
        let map = self.map;
        let hold = |p: f32| map.hold(p);
        let s_off = Sums::of(self.vozvraty.off_hi.data(), self.vozvraty.off_hi.h(), lim, hold);
        let s_mid = Sums::of(self.vozvraty.off_mid.data(), self.vozvraty.off_mid.h(), lim, hold);
        let s_brk = Sums::of(self.vozvraty.brake.data(), self.vozvraty.brake.h(), lim, hold);
        let (f0, w) = (self.rep.f_ret_raw, self.rep.v_ret);
        let (mut j, mut dm, mut dd, mut bound) = (0.0, 0.0, 0.0, false);
        for _ in 0..8 {
            let f = (f0 - dd * w).max(0.0);
            (j, dm, bound) = s_off.j_c(f).ok_or(Beda::DynNoFit { what: 1 })?;
            dd = s_brk.c_of(j, f).ok_or(Beda::DynNoFit { what: 2 })?;
        }
        let f = (f0 - dd * w).max(0.0);
        // рамки здравого смысла: τ = J′/(D′ + Dм) от 2 до 300 мс; D′ + Dм > Dм
        if !(j > 0.0 && j.is_finite()) {
            return Err(Beda::DynNoFit { what: 1 });
        }
        if !(dd > dm && dd.is_finite()) || !(0.002..0.3).contains(&(j / dd)) {
            return Err(Beda::DynNoFit { what: 2 });
        }
        self.rep.dm_bound = bound;
        if bound {
            self.warn |= warn::DM_BOUND;
        }
        self.rep.j_mid = s_mid.j_c(f).map_or(f32::NAN, |x| x.0);
        let dev = (self.rep.j_mid / j - 1.0).abs();
        if dev.is_nan() || dev > J_RAZNICA {
            self.warn |= warn::J_REPEAT;
        }
        if self.vozvraty.off_ms > PADAET_MS.0 {
            self.warn |= warn::SLOW_RETURN;
        }
        self.dynm = Dyn { j, d: dd - dm, dm, dead_ms: 0.0 };
        self.dd = dd;
        self.vozvraty.from = self.vozvraty.off_hi.data().first().copied().unwrap_or(0.0);
        self.build(dd)?;
        // СКО модели против кривой выключенного моста и проскок — интегрированием подобранной модели
        let map = self.map;
        let acc = |p: f32, v: f32| (-map.hold(p) + f - dm * v) / j;
        let (y, hstep) = (self.vozvraty.off_hi.data(), self.vozvraty.off_hi.h());
        let (mut p, mut v) = (y.first().copied().unwrap_or(0.0), 0.0);
        let (mut se, mut n) = (0.0, 0u32);
        for &yk in y.iter().skip(1) {
            if yk <= lim {
                break;
            }
            for _ in 0..2 {
                (p, v) = rk4(p, v, 0.5 * hstep, &acc);
            }
            se += (p - yk) * (p - yk);
            n += 1;
        }
        self.rep.rms_off = sqrt(se / n.max(1) as f32);
        let (mut p, mut v) = (self.vozvraty.from, 0.0f32);
        let mut lo = p;
        for _ in 0..6000 {
            (p, v) = rk4(p, v, 0.5 * DT, &acc);
            lo = lo.min(p);
            if p <= 0.0 || (v >= 0.0 && p < map.lh) {
                break;
            }
        }
        self.vozvraty.overshoot = (map.lh - lo.max(0.0)).max(0.0);
        Ok(())
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    /// Синтетическая заслонка в вольтах: H(p) = h0 + k·(p − lh) выше LH.
    fn h_lin(p: f32) -> f32 {
        1.5 + 0.005 * (p - 9.0)
    }

    /// Кривая возврата из покоя: j·a + c·v = −(H(p) − F), шаг 1 мс, до LH; плюс детерминированный «шум» ±amp.
    fn curve(y0: f32, j: f32, c: f32, f: f32, amp: f32) -> ([f32; 2048], usize) {
        let mut y = [0.0f32; 2048];
        let (mut p, mut v) = (y0, 0.0f32);
        y[0] = y0;
        let acc = |q: f32, w: f32| (-(h_lin(q) - f) - c * w) / j;
        let mut n = 1;
        while n < 2048 && p > 9.0 {
            for _ in 0..10 {
                (p, v) = rk4(p, v, 1e-4, &acc);
            }
            y[n] = p + amp * (((n * 7919) % 13) as f32 / 6.0 - 1.0);
            n += 1;
        }
        (y, n)
    }

    #[test]
    fn inertsiya_i_vyazkost_po_padeniyu() {
        // dve5 при 20 °C: J′ 1.19e-4 В·с²/%, Dм 4.9e-4 В·с/%, F 1.07 В
        let (j, dm, f) = (1.19e-4, 4.9e-4, 1.07);
        let (y, n) = curve(84.0, j, dm, f, 0.07);
        let s = Sums::of(&y[..n], DT, 10.5, h_lin);
        let (jf, cf, bound) = s.j_c(f).expect("подбор");
        assert!(!bound);
        assert!((jf / j - 1.0).abs() < 0.03, "J′ {jf}");
        assert!((cf / dm - 1.0).abs() < 0.5, "Dм {cf}");
    }

    #[test]
    fn eds_po_tormozheniyu() {
        let (j, dd, f) = (1.19e-4, 6.16e-3, 1.07);
        let (y, n) = curve(84.0, j, dd, f, 0.07);
        assert!(n > 500, "торможение медленное: {n} мс");
        let s = Sums::of(&y[..n], DT, 10.5, h_lin);
        let df = s.c_of(j, f).expect("подбор");
        assert!((df / dd - 1.0).abs() < 0.02, "D′ + Dм {df}");
    }

    #[test]
    fn skorostnaya_dobavka_petli() {
        // петля видит F + dd·v; итерации «J′/Dм — D′ — F» сходятся к правде
        let (j, dm, dd, f, vs) = (1.19e-4, 4.9e-4, 6.16e-3, 1.07, 10.0);
        let (yo, no) = curve(84.0, j, dm, f, 0.05);
        let (yb, nb) = curve(84.0, j, dd, f, 0.05);
        let so = Sums::of(&yo[..no], DT, 10.5, h_lin);
        let sb = Sums::of(&yb[..nb], DT, 10.5, h_lin);
        let f_loop = f + dd * vs;
        let (mut jj, mut d) = (0.0, 0.0);
        for _ in 0..8 {
            let ff = f_loop - d * vs;
            jj = so.j_c(ff).expect("J′").0;
            d = sb.c_of(jj, ff).expect("D′");
        }
        assert!((jj / j - 1.0).abs() < 0.03, "J′ {jj}");
        assert!((d / dd - 1.0).abs() < 0.03, "D′ + Dм {d}");
    }

    #[test]
    fn vyazkost_ne_byvaet_otricatelnoy() {
        // Dм = 0 в правде; шум может дать отрицательное — тогда Dм = 0 и J′ один
        let (j, f) = (1.19e-4, 1.07);
        let (y, n) = curve(84.0, j, 0.0, f, 0.1);
        let s = Sums::of(&y[..n], DT, 10.5, h_lin);
        let (jf, cf, _) = s.j_c(f).expect("подбор");
        assert!(cf >= 0.0);
        assert!((jf / j - 1.0).abs() < 0.05, "J′ {jf}");
    }

    #[test]
    fn dlinnaya_krivaya_prorezhivaetsya() {
        let mut c: Curve<8> = Curve::new();
        c.start(0.0);
        for t in 1..=20u32 {
            c.push(t, t as f32);
        }
        // шаг вырос до 4 мс: отсчёты 0, 4, 8, 12, 16, 20
        assert_eq!(c.step, 4);
        assert_eq!(c.data(), &[0.0, 4.0, 8.0, 12.0, 16.0, 20.0]);
    }
}
