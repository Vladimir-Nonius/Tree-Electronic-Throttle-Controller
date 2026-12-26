//! Шаг 9. Магниты мотора: карта по кругу периода из точек петли. Своего движения нет, мост выключен.

use super::{Kalibrovka, Ph, U_POKOYA};
use crate::Drive;
use crate::chisla::{clamp, frac, sincos_turns, sqrt};
use crate::pasport::{NCOG, warn};

/// Карта когинга из петли (шаг 4 копит, после отпускания — подбор): корзины петли — шаг, от и до, % хода
/// (концы петли — разгон и разворот — не берём); корзин; отсчётов в корзине для точки не меньше.
const COG_BIN: f32 = 0.25;

const COG_X0: f32 = 8.0;

const COG_X1: f32 = 92.0;

const COG_NBIN: usize = 336;

const COG_MIN_N: u16 = 3;

/// Карта когинга: период ищем в этих пределах, % хода; окно гладкой части до поиска периода, % хода.
const COG_P_MIN: f32 = 1.0;

const COG_P_MAX: f32 = 8.0;

const COG_W1: f32 = 8.0;

/// Карта годна: пик спектра выше среднего по всем кандидатам во столько раз И карты нижней и верхней половин хода
/// сходятся (корреляция) не хуже этого.
const COG_RATIO: f32 = 15.0;

const COG_RHO: f32 = 0.6;

/// Подбор карты на такт (мост выкл., такт не растягивать): точек на гладкую часть (каждая — проход по всем точкам
/// своего направления) / точек на спектр.
const COG_BL_OPS: usize = 1500;

const COG_SCAN_OPS: usize = 300;

/// Карта когинга: чем кончилась.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CogWhy {
    /// Не было (выключена) или ещё идёт.
    NotYet,
    /// Карта есть.
    Ok,
    /// Мало точек (корзин) или ход короче 20 %.
    Short,
    /// Периода нет: пик спектра не выше шума.
    NoPeriod,
    /// Карты нижней и верхней половин хода не сошлись.
    Mismatch,
}

/// Точка карты когинга (корзина петли): положение, 0.01 % хода; напряжение без J·a и (d + dm)·v, мВ.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CogPt {
    x: u16,
    u: i16,
}

impl CogPt {
    fn x(&self) -> f32 {
        f32::from(self.x) * 0.01
    }
    fn u(&self) -> f32 {
        f32::from(self.u) * 1e-3
    }
}

/// Остаток «нет» (у точки мало соседей для гладкой части).
const RES_NONE: i16 = i16::MIN;

/// Кольцо петли для карты когинга, тактов.
const CA_RING: usize = 32;

/// Петля -> корзины для карты. Как у сервоприводов: магниты меряем под регулятором места, а не срывами, иначе меряется вершина
/// горки впереди. Кольцо мест и вольт; суммы по корзинам [вверх, вниз]: вольты, скорость, разгон, число.
#[derive(Clone, Copy, Debug)]
pub struct Kopilka {
    pub p: [f32; CA_RING],
    pub u: [f32; CA_RING],
    pub i: usize,
    pub n: usize,
    pub su: [[f32; COG_NBIN]; 2],
    pub sv: [[f32; COG_NBIN]; 2],
    pub sa: [[f32; COG_NBIN]; 2],
    pub cnt: [[u16; COG_NBIN]; 2],
}

impl Kopilka {
    pub const fn new() -> Self {
        Kopilka {
            p: [0.0; CA_RING],
            u: [0.0; CA_RING],
            i: 0,
            n: 0,
            su: [[0.0; COG_NBIN]; 2],
            sv: [[0.0; COG_NBIN]; 2],
            sa: [[0.0; COG_NBIN]; 2],
            cnt: [[0; COG_NBIN]; 2],
        }
    }

    /// Новая ветка петли: кольцо заново (производные не через разворот и стоянку).
    pub fn restart(&mut self) {
        self.n = 0;
    }

    /// k-й с конца (0 — последний): (положение, напряжение).
    fn back(&self, k: usize) -> (f32, f32) {
        let j = (self.i + CA_RING - 1 - k % CA_RING) % CA_RING;
        (self.p.get(j).copied().unwrap_or(0.0), self.u.get(j).copied().unwrap_or(0.0))
    }

    /// Такт ветки петли: положение и напряжение этого такта, направление ветки (+1 вверх, −1 вниз). Считается отсчёт k
    /// 17 тактов назад: положение — среднее 7 (k ± 3); скорость и ускорение — в k + 4 (напряжение k двигает заслонку
    /// через задержку; сдвиг 0–5 мс на карту почти не влияет), разностями сглаженного положения
    /// через 5 мс. В корзину — если едет по ветке быстрее 3 %/с, внутри 8–92 % и не у покоя (дальше 2.5 %).
    pub fn push(&mut self, p: f32, u: f32, dir: f32, lh: f32) {
        if let (Some(a), Some(b)) = (self.p.get_mut(self.i), self.u.get_mut(self.i)) {
            *a = p;
            *b = u;
        }
        self.i = (self.i + 1) % CA_RING;
        self.n = (self.n + 1).min(CA_RING);
        if self.n < 27 {
            return;
        }
        // P[k + q] = back(17 − q), q ∈ [−9, 17]; сглаженное Ps(m) — среднее P[k + m − 3 ..= k + m + 3]
        let ps = |m: i32| -> f32 { (0..7).map(|t| self.back((17 - (m - 3 + t)).max(0) as usize).0).sum::<f32>() / 7.0 };
        let x = ps(0);
        let v = (ps(9) - ps(-1)) / 0.010;
        let a = (ps(14) - 2.0 * ps(4) + ps(-6)) / 1e-4;
        let uk = self.back(17).1;
        if v * dir <= 3.0 || !(COG_X0..COG_X1).contains(&x) || (x - lh).abs() <= U_POKOYA + 1.0 {
            return;
        }
        let b = ((x - COG_X0) / COG_BIN) as usize;
        let d = usize::from(dir < 0.0);
        if let (Some(su), Some(sv), Some(sa), Some(n)) = (
            self.su.get_mut(d).and_then(|t| t.get_mut(b)),
            self.sv.get_mut(d).and_then(|t| t.get_mut(b)),
            self.sa.get_mut(d).and_then(|t| t.get_mut(b)),
            self.cnt.get_mut(d).and_then(|t| t.get_mut(b)),
        ) && *n < u16::MAX
        {
            *su += uk;
            *sv += v;
            *sa += a;
            *n += 1;
        }
    }

    /// Корзины -> точки карты (по возрастанию положения): центр корзины, среднее напряжение без J·a и dd·v. Деление на
    /// половины хода (для проверки сходства) — по 50 %.
    fn points(&self, j: f32, dd: f32, out: &mut MagnitySt) {
        for d in 0..2u8 {
            let di = usize::from(d);
            let (su, sv, sa, cn) = (self.su.get(di), self.sv.get(di), self.sa.get(di), self.cnt.get(di));
            let (Some(su), Some(sv), Some(sa), Some(cn)) = (su, sv, sa, cn) else {
                continue;
            };
            let mut lower = 0usize;
            for b in 0..COG_NBIN {
                let n = cn.get(b).copied().unwrap_or(0);
                if n < COG_MIN_N {
                    continue;
                }
                let k = f32::from(n);
                let (u, v, a) = (
                    su.get(b).copied().unwrap_or(0.0) / k,
                    sv.get(b).copied().unwrap_or(0.0) / k,
                    sa.get(b).copied().unwrap_or(0.0) / k,
                );
                let x = COG_X0 + (b as f32 + 0.5) * COG_BIN;
                if out.push(d == 0, x, u - j * a - dd * v) && x < 50.0 {
                    lower += 1;
                }
            }
            if let Some(s) = out.split.get_mut(di) {
                *s = lower;
            }
        }
    }
}

/// Карта когинга: точки вверх / вниз и их остатки; подбор (по тактам).
#[derive(Clone, Copy, Debug)]
pub struct MagnitySt {
    /// Точек каждого направления (вверх, вниз) в нижней половине хода (< 50 %) — до этого индекса.
    pub split: [usize; 2],
    pub up: [CogPt; COG_NBIN],
    pub dn: [CogPt; COG_NBIN],
    pub n: [usize; 2],
    /// Остатки после гладкой части, мВ (`RES_NONE` — нет).
    pub ru: [i16; COG_NBIN],
    pub rd: [i16; COG_NBIN],
    /// Подбор: ступень, курсор (направление, точка); окно гладкой части, %; кандидат частоты и шаг, 1/%;
    /// суммы гармоник [направление][гармоника][re, im]; лучший (мощность, частота); сумма и число кандидатов; предел.
    pub fs: u8,
    pub dir: u8,
    pub cur: usize,
    pub w: f32,
    pub f: f32,
    pub df: f32,
    pub acc: [[[f32; 2]; 3]; 2],
    pub nv: [f32; 2],
    pub best: (f32, f32),
    pub sum: f32,
    pub cnt: u32,
    pub f_end: f32,
    /// Итог: период, % (NaN — нет), магниты и трение по периоду, В.
    pub per: f32,
    pub c: [f32; NCOG],
    pub fr: [f32; NCOG],
}

impl MagnitySt {
    pub const fn new() -> Self {
        MagnitySt {
            split: [0; 2],
            up: [CogPt { x: 0, u: 0 }; COG_NBIN],
            dn: [CogPt { x: 0, u: 0 }; COG_NBIN],
            n: [0; 2],
            ru: [RES_NONE; COG_NBIN],
            rd: [RES_NONE; COG_NBIN],
            fs: 0,
            dir: 0,
            cur: 0,
            w: COG_W1,
            f: 0.0,
            df: 0.0,
            acc: [[[0.0; 2]; 3]; 2],
            nv: [0.0; 2],
            best: (0.0, 0.0),
            sum: 0.0,
            cnt: 0,
            f_end: 0.0,
            per: f32::NAN,
            c: [0.0; NCOG],
            fr: [0.0; NCOG],
        }
    }

    /// Точек направления (0 — вверх, 1 — вниз).
    fn count(&self, dir: u8) -> usize {
        self.n.get(usize::from(dir.min(1))).copied().unwrap_or(0)
    }

    /// Точки направления (0 — вверх, 1 — вниз) и их остатки.
    fn pts(&self, dir: u8) -> (&[CogPt], &[i16]) {
        let n = self.count(dir);
        let (p, r) = if dir == 0 { (&self.up, &self.ru) } else { (&self.dn, &self.rd) };
        (p.get(..n).unwrap_or(&[]), r.get(..n).unwrap_or(&[]))
    }

    /// Записать точку. -> записана (место было).
    fn push(&mut self, up: bool, x: f32, u: f32) -> bool {
        let dir = if up { 0u8 } else { 1 };
        let n = self.count(dir);
        let q = CogPt { x: clamp(x * 100.0, 0.0, 65_535.0) as u16, u: clamp(u * 1000.0, -32_767.0, 32_767.0) as i16 };
        let arr = if up { &mut self.up } else { &mut self.dn };
        let Some(s) = arr.get_mut(n) else {
            return false;
        };
        *s = q;
        if let Some(c) = self.n.get_mut(usize::from(dir)) {
            *c = n + 1;
        }
        true
    }

    /// Остаток точки `i` направления `dir`.
    fn set_res(&mut self, dir: u8, i: usize, r: i16) {
        let arr = if dir == 0 { &mut self.ru } else { &mut self.rd };
        if let Some(x) = arr.get_mut(i) {
            *x = r;
        }
    }

    /// Ход, покрытый точками, %.
    fn data_span(&self) -> f32 {
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for d in 0..2u8 {
            for q in self.pts(d).0 {
                lo = lo.min(q.x());
                hi = hi.max(q.x());
            }
        }
        (hi - lo).max(0.0)
    }

    /// Хватает на карту: по 64 точки каждого направления и ход не меньше 20 %.
    fn enough(&self) -> bool {
        self.count(0) >= 64 && self.count(1) >= 64 && self.data_span() >= 20.0
    }
}

/// Гладкая часть (пружина ± трение) в точке `i`: прямая МНК по точкам своего направления в окне ±w/2; соседей меньше
/// 4 — None.
fn gladkaya(pts: &[CogPt], i: usize, w: f32) -> Option<f32> {
    let xi = pts.get(i)?.x();
    let (mut n, mut sd, mut su, mut sdd, mut sdu) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
    for q in pts {
        let d = q.x() - xi;
        if d.abs() <= 0.5 * w {
            let u = q.u();
            n += 1.0;
            sd += d;
            su += u;
            sdd += d * d;
            sdu += d * u;
        }
    }
    if n < 4.0 {
        return None;
    }
    let det = n * sdd - sd * sd;
    Some(if det > 1e-6 * n * n { (su * sdd - sd * sdu) / det } else { su / n })
}

/// Пустые ячейки круга — линейно между ближайшими непустыми (по кругу); все пустые — нули.
fn fill_ring(v: &mut [f32; NCOG], cnt: &[u32; NCOG]) {
    let have = |k: usize| cnt.get(k % NCOG).copied().unwrap_or(0) > 0;
    if !(0..NCOG).any(have) {
        *v = [0.0; NCOG];
        return;
    }
    let src = *v;
    for b in 0..NCOG {
        if have(b) {
            continue;
        }
        let (mut l, mut r) = (1usize, 1usize);
        while !have(b + NCOG - l) {
            l += 1;
        }
        while !have(b + r) {
            r += 1;
        }
        let a = src.get((b + NCOG - l) % NCOG).copied().unwrap_or(0.0);
        let c = src.get((b + r) % NCOG).copied().unwrap_or(0.0);
        if let Some(x) = v.get_mut(b) {
            *x = a + (c - a) * l as f32 / (l + r) as f32;
        }
    }
}

/// Без средней.
fn demean(v: &mut [f32; NCOG]) {
    let m = v.iter().sum::<f32>() / NCOG as f32;
    for x in v.iter_mut() {
        *x -= m;
    }
}

/// Размах.
fn span(v: &[f32]) -> f32 {
    v.iter().fold(f32::MIN, |a, &b| a.max(b)) - v.iter().fold(f32::MAX, |a, &b| a.min(b))
}

impl Kalibrovka {
    /// После отпускания (J′, D′ уже есть): корзины петли -> точки (напряжение без J·a и (d + dm)·v); подбор — по
    /// тактам, мост выключен.
    pub(super) fn magnity_nachat(&mut self) -> Drive {
        self.reg.integ = 0.0;
        self.go(Ph::Magnity);
        let j = if self.dynm.j.is_finite() { self.dynm.j } else { 0.0 };
        let dd = self.dynm.d + self.dynm.dm;
        let dd = if dd.is_finite() { dd } else { 0.0 };
        self.magnity = MagnitySt::new();
        self.kopilka.points(j, dd, &mut self.magnity);
        self.rep.cog_n = [self.magnity.count(0) as u32, self.magnity.count(1) as u32];
        if !self.magnity.enough() {
            return self.magnity_konec(CogWhy::Short);
        }
        Drive::Off
    }

    /// Подбор карты по тактам: 0 — гладкая часть в окне 8 %; 1 — поиск периода по спектру (гармоники 1–3 обоих
    /// направлений: у кандидата P/2 нет первой, у 2P — второй и третьей); 2 — уточнение; 3 — гладкая часть в окне ровно
    /// 2 периода (волна когинга в ней гасится); 4 — свёртка по периоду, карта, проверки.
    pub(super) fn magnity(&mut self) -> Drive {
        match self.magnity.fs {
            0 | 3 => {
                if self.magnity_gladkaya() {
                    if self.magnity.fs == 0 {
                        let l = self.magnity.data_span().max(1.0);
                        let cg = &mut self.magnity;
                        cg.df = 1.0 / (4.0 * l);
                        cg.f = 1.0 / COG_P_MAX;
                        cg.f_end = 1.0 / COG_P_MIN;
                        (cg.best, cg.sum, cg.cnt) = ((0.0, 0.0), 0.0, 0);
                        (cg.acc, cg.nv, cg.dir, cg.cur, cg.fs) = ([[[0.0; 2]; 3]; 2], [0.0; 2], 0, 0, 1);
                    } else {
                        self.magnity.fs = 4;
                    }
                }
                Drive::Off
            }
            1 | 2 => {
                self.magnity_poisk();
                Drive::Off
            }
            _ => self.magnity_forma(),
        }
    }

    /// Гладкая часть по тактам: остаток каждой точки — от прямой МНК по своим в окне `w`. -> готово.
    fn magnity_gladkaya(&mut self) -> bool {
        let mut ops = 0usize;
        while ops < COG_BL_OPS {
            let dir = self.magnity.dir;
            let n = self.magnity.count(dir);
            if self.magnity.cur < n {
                let i = self.magnity.cur;
                let (pts, _) = self.magnity.pts(dir);
                let r = match (gladkaya(pts, i, self.magnity.w), pts.get(i)) {
                    (Some(b), Some(q)) => clamp((q.u() - b) * 1000.0, -32_767.0, 32_767.0) as i16,
                    _ => RES_NONE,
                };
                self.magnity.set_res(dir, i, r);
                self.magnity.cur += 1;
                ops += n.max(1);
            } else if dir == 0 {
                (self.magnity.dir, self.magnity.cur) = (1, 0);
            } else {
                (self.magnity.dir, self.magnity.cur) = (0, 0);
                return true;
            }
        }
        false
    }

    /// Спектр по тактам: кандидат частоты f — суммы гармоник остатков; мощность — Σ|S_h|²/n по направлениям.
    fn magnity_poisk(&mut self) {
        let mut ops = 0usize;
        while ops < COG_SCAN_OPS {
            let dir = self.magnity.dir;
            let (pts, res) = self.magnity.pts(dir);
            let cur = self.magnity.cur;
            if cur < pts.len() {
                let (q, r) = (pts.get(cur).copied().unwrap_or_default(), res.get(cur).copied().unwrap_or(RES_NONE));
                if r != RES_NONE {
                    let rv = f32::from(r) * 1e-3;
                    let (s1, c1) = sincos_turns(self.magnity.f * q.x());
                    let (c2, s2) = (c1 * c1 - s1 * s1, 2.0 * s1 * c1);
                    let (c3, s3) = (c2 * c1 - s2 * s1, s2 * c1 + c2 * s1);
                    if let Some(a) = self.magnity.acc.get_mut(usize::from(dir)) {
                        for (h, (cc, ss)) in a.iter_mut().zip([(c1, s1), (c2, s2), (c3, s3)]) {
                            h[0] += rv * cc;
                            h[1] += rv * ss;
                        }
                    }
                    if let Some(n) = self.magnity.nv.get_mut(usize::from(dir)) {
                        *n += 1.0;
                    }
                }
                self.magnity.cur += 1;
                ops += 1;
            } else if dir == 0 {
                (self.magnity.dir, self.magnity.cur) = (1, 0);
            } else {
                // кандидат готов
                let cg = &mut self.magnity;
                let mut score = 0.0;
                for (a, n) in cg.acc.iter().zip(cg.nv) {
                    score += a.iter().map(|h| h[0] * h[0] + h[1] * h[1]).sum::<f32>() / n.max(1.0);
                }
                if cg.fs == 1 {
                    cg.sum += score;
                    cg.cnt += 1;
                }
                if score > cg.best.0 {
                    cg.best = (score, cg.f);
                }
                (cg.acc, cg.nv, cg.dir, cg.cur) = ([[[0.0; 2]; 3]; 2], [0.0; 2], 0, 0);
                cg.f += cg.df;
                if cg.f > cg.f_end + 1e-9 {
                    if cg.fs == 1 {
                        // уточнение: ±шаг вокруг лучшего, шаг /8
                        cg.f = cg.best.1 - cg.df;
                        cg.f_end = cg.best.1 + cg.df;
                        cg.df /= 8.0;
                        cg.fs = 2;
                    } else {
                        cg.w = 2.0 / cg.best.1.max(1e-3);
                        cg.fs = 3;
                    }
                }
                return;
            }
        }
    }

    /// Свёртка остатков по найденному периоду (16 ячеек): вверх Ru = C + ΔF, вниз Rd = C − ΔF -> магниты C =
    /// (Ru + Rd)/2 и трение по периоду ΔF = (Ru − Rd)/2, без средних. Проверки: пик спектра против среднего; карта
    /// нижней половины хода против верхней (корреляция 32 чисел C и ΔF; живьём 0,83–0,96).
    fn magnity_forma(&mut self) -> Drive {
        let f = self.magnity.best.1;
        // [направление][половина хода] -> суммы и числа по ячейкам
        let mut sm = [[[0.0f32; NCOG]; 2]; 2];
        let mut cn = [[[0u32; NCOG]; 2]; 2];
        for dir in 0..2u8 {
            let split = self.magnity.split.get(usize::from(dir)).copied().unwrap_or(0);
            let (pts, res) = self.magnity.pts(dir);
            for (i, (q, &r)) in pts.iter().zip(res).enumerate() {
                if r == RES_NONE {
                    continue;
                }
                let b = ((frac(f * q.x()) * NCOG as f32) as usize).min(NCOG - 1);
                let half = usize::from(i >= split);
                if let (Some(s), Some(c)) = (
                    sm.get_mut(usize::from(dir)).and_then(|x| x.get_mut(half)).and_then(|x| x.get_mut(b)),
                    cn.get_mut(usize::from(dir)).and_then(|x| x.get_mut(half)).and_then(|x| x.get_mut(b)),
                ) {
                    *s += f32::from(r) * 1e-3;
                    *c += 1;
                }
            }
        }
        // средние по ячейкам: половина 0, 1 и обе вместе
        let mean = |dir: usize, which: Option<usize>| -> [f32; NCOG] {
            let mut v = [0.0f32; NCOG];
            let mut c = [0u32; NCOG];
            for half in 0..2 {
                if which.is_some_and(|w| w != half) {
                    continue;
                }
                if let (Some(s), Some(n)) = (sm.get(dir).and_then(|x| x.get(half)), cn.get(dir).and_then(|x| x.get(half))) {
                    for b in 0..NCOG {
                        if let (Some(vb), Some(cb), Some(sb), Some(nb)) = (v.get_mut(b), c.get_mut(b), s.get(b), n.get(b)) {
                            *vb += sb;
                            *cb += nb;
                        }
                    }
                }
            }
            for (vb, &cb) in v.iter_mut().zip(c.iter()) {
                if cb > 0 {
                    *vb /= cb as f32;
                }
            }
            fill_ring(&mut v, &c);
            v
        };
        let split_cf = |ru: [f32; NCOG], rd: [f32; NCOG]| -> ([f32; NCOG], [f32; NCOG]) {
            let mut c = [0.0f32; NCOG];
            let mut d = [0.0f32; NCOG];
            for b in 0..NCOG {
                let (a, e) = (ru.get(b).copied().unwrap_or(0.0), rd.get(b).copied().unwrap_or(0.0));
                if let (Some(cb), Some(db)) = (c.get_mut(b), d.get_mut(b)) {
                    *cb = 0.5 * (a + e);
                    *db = 0.5 * (a - e);
                }
            }
            demean(&mut c);
            demean(&mut d);
            (c, d)
        };
        let (cc, ff) = split_cf(mean(0, None), mean(1, None));
        let (c0, f0) = split_cf(mean(0, Some(0)), mean(1, Some(0)));
        let (c1, f1) = split_cf(mean(0, Some(1)), mean(1, Some(1)));
        // сходство половин хода: корреляция векторов (C, ΔF) нижней и верхней
        let (mut sab, mut saa, mut sbb) = (0.0f32, 0.0f32, 0.0f32);
        for (a, b) in c0.iter().chain(f0.iter()).zip(c1.iter().chain(f1.iter())) {
            sab += a * b;
            saa += a * a;
            sbb += b * b;
        }
        let rho = if saa > 1e-9 && sbb > 1e-9 { sab / sqrt(saa * sbb) } else { f32::NAN };
        let ratio = if self.magnity.cnt > 0 && self.magnity.sum > 0.0 {
            self.magnity.best.0 / (self.magnity.sum / self.magnity.cnt as f32)
        } else {
            0.0
        };
        self.rep.cog_per_raw = if f > 0.0 { 1.0 / f } else { f32::NAN };
        self.rep.cog_ratio = ratio;
        self.rep.cog_rho = rho;
        self.rep.cog_pp = [span(&cc), span(&ff)];
        self.magnity.c = cc;
        self.magnity.fr = ff;
        // NaN (нет данных) — тоже «не годна»
        let why = if ratio.is_nan() || ratio < COG_RATIO {
            CogWhy::NoPeriod
        } else if rho.is_nan() || rho < COG_RHO {
            CogWhy::Mismatch
        } else {
            self.magnity.per = 1.0 / f;
            CogWhy::Ok
        };
        self.magnity_konec(why)
    }

    fn magnity_konec(&mut self, why: CogWhy) -> Drive {
        self.rep.cog_why = why;
        if why != CogWhy::Ok {
            self.magnity.per = f32::NAN;
            self.warn |= warn::COG_NONE;
        }
        self.finish()
    }
}

#[cfg(test)]
mod proverki {
    use super::*;
    use crate::DT;
    use crate::kalibrovka::Nastroyki;
    use crate::pasport::Dyn;

    /// Волна когинга для синтетики: период 3.45 %, две гармоники.
    fn cog_wave(x: f32, sh: f32) -> f32 {
        let per = 3.45f32;
        let (s, _) = sincos_turns(x / per + sh);
        let (s2, _) = sincos_turns(2.0 * (x / per + sh) + 0.11);
        s + 0.5 * s2
    }

    /// Псевдослучайное в [−0.5, 0.5).
    fn nz(k: &mut u32) -> f32 {
        *k = k.wrapping_mul(1_103_515_245).wrapping_add(12_345);
        ((*k >> 8) % 1000) as f32 / 1000.0 - 0.5
    }

    /// Подбор на синтетических точках (как корзины петли): волна периода 3.45 % (магниты + трение по периоду) и шум
    /// — находит период, форму и сходство половин хода.
    #[test]
    fn nahodit_podsunutyy_period() {
        let mut c = Kalibrovka::new(Nastroyki::default());
        let mut k = 0u32;
        for up in [true, false] {
            let mut x = COG_X0 + 0.5 * COG_BIN;
            let mut lower = 0;
            while x < COG_X1 {
                let h = 1.4 + 0.01 * x;
                let (cc, ff) = (0.1 * cog_wave(x, 0.0), 0.08 * cog_wave(x, 0.25));
                let s = if up { 1.0 } else { -1.0 };
                assert!(c.magnity.push(up, x, h + s * 0.85 + cc + s * ff + 0.06 * nz(&mut k)));
                if x < 50.0 {
                    lower += 1;
                }
                x += COG_BIN;
            }
            c.magnity.split[usize::from(!up)] = lower;
        }
        c.ph = Ph::Magnity;
        for _ in 0..20_000 {
            if c.ph != Ph::Magnity {
                break;
            }
            let _ = c.magnity();
        }
        let r = *c.report();
        assert_eq!(r.cog_why, CogWhy::Ok, "{r:?}");
        assert!((c.magnity.per - 3.45).abs() < 0.02, "период {}", c.magnity.per);
        assert!(r.cog_rho > 0.9 && r.cog_ratio > 15.0, "{r:?}");
        // размах магнитов: 0.1·(волна размахом ~2.6) ≈ 0.26 В; трение ≈ 0.21 В
        assert!((r.cog_pp[0] - 0.26).abs() < 0.06 && (r.cog_pp[1] - 0.21).abs() < 0.06, "{:?}", r.cog_pp);
    }

    /// Копилка петли на синтетическом проходе: ветка вверх и вниз по 10 %/с со скоростью, качающейся с ДРУГИМ периодом
    /// (2.7 %), напряжение = пружина ± трение + волна когинга + J·a + dd·v, шум датчика. Карта — период когинга 3.45
    /// (не 2.7: скорость и разгон вычтены), размах как у волны.
    #[test]
    fn period_iz_petli_a_ne_ot_skorosti() {
        let mut c = Kalibrovka::new(Nastroyki::default());
        c.dynm = Dyn { j: 6.0e-5, d: 0.0039, dm: 0.0004, dead_ms: 4.0 };
        let dd = c.dynm.d + c.dynm.dm;
        let mut k = 0u32;
        for dir in [1.0f32, -1.0] {
            c.kopilka.restart();
            let mut x = if dir > 0.0 { 3.0f32 } else { 97.0 };
            let vel = |x: f32| 10.0 * (1.0 + 0.6 * sincos_turns(x / 2.7).0);
            while (dir > 0.0 && x < 97.0) || (dir < 0.0 && x > 3.0) {
                let v = vel(x) * dir;
                // a = v·dv/dx (по ходу), dv/dx — разностью
                let a = v * (vel(x + 0.01) - vel(x - 0.01)) / 0.02 * dir;
                let u =
                    1.4 + 0.01 * x + dir * 0.85 + 0.1 * cog_wave(x, 0.0) + dir * 0.08 * cog_wave(x, 0.25) + c.dynm.j * a + dd * v;
                c.kopilka.push(x + 0.04 * nz(&mut k), u, dir, 0.0);
                x += v * DT;
            }
        }
        let _ = c.magnity_nachat();
        for _ in 0..20_000 {
            if c.ph != Ph::Magnity {
                break;
            }
            let _ = c.magnity();
        }
        let r = *c.report();
        assert_eq!(r.cog_why, CogWhy::Ok, "{r:?}");
        assert!((c.magnity.per - 3.45).abs() < 0.03, "период {}", c.magnity.per);
        assert!((r.cog_pp[0] - 0.26).abs() < 0.07 && (r.cog_pp[1] - 0.21).abs() < 0.07, "{:?}", r.cog_pp);
    }
}
