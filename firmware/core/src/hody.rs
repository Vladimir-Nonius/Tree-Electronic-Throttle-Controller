//! Калибровка ходом: инерция, ЭДС, задержка, трение и поправка пружины из быстрых ходов, одним уравнением. Подробно:
//! `docs/calibration.ru.md`.
//!
//! ```text
//! что подали q мс назад = инерция + ЭДС и вязкость + трение    + пружина
//!        u(t − q)       =  J·a    +      c·v       + κ·F(x)·s  + H(x) + ΔH(x)
//! ```
//! Зачем. Медленная калибровка ищет инерцию, роняя заслонку с выключенным мостом: сила там пружина минус трение, около вольта, и
//! ошибка пружины в 0,2 В становится пятой частью инерции. А задержку ищет потом, уже по этой инерции. За 21 калибровку одной и той
//! же заслонки инерция гуляла на ±12 %, задержка от 0 до 6,4 мс. Здесь мотор работает в полную силу, 5–8 В, и та же ошибка почти
//! ничего не весит: инерция сходится до ±2 %, ЭДС до ±0,4 %.
//!
//! Чего данные не знают: J и q порознь видны хуже, чем вместе. Запаздывание одно, J + c·q, и делить его на «тяжело» и «поздно»
//! помогают только резкие места хода. Поэтому пара всегда из одного уравнения и по отдельности не правится.
//!
//! Как: калибровщик сам «крутит ручку», дюжина разных ходов за 3 с, а рулит тот же регулятор, что и потом. Заходов два. Числа
//! первого проверяются на ходах второго, которых они не видели. Не сошлись: паспорт остаётся прежним.
//!
//! Производных от шумного датчика нет: они перекинуты на гладкое окно ±14 мс (интегрирование по частям). От медленной калибровки
//! нужны карта датчиков, пружина и трение по местам и грубые числа для первого захода.

use crate::chisla::sqrt;
use crate::nazhim::{NCfg, Nazhim};
use crate::pasport::{Passport, STEP};
use crate::storozh::Otkaz;
use crate::zapis::Zhurnal;
use crate::{DT, Drive};

/// Полуокно, мс; окно; короткий наклон «едет ли», ± мс; длина памяти.
const W: usize = 14;
const L: usize = 2 * W + 1;
const SK: usize = 4;
const N: usize = L + SK;
/// Вокруг какой задержки считаем поправку, мс (подбор линейный: q = Q0 + δ).
const Q0: usize = 3;
/// Неизвестных: J, c, κ, δq и поправка пружины в узлах.
const NP: usize = 8;
const UZLY: [f32; 4] = [4.0, 30.0, 60.0, 93.0];
/// Медленнее этого не считаем, %/с: у остановки трение другое.
const V_MIN: f32 = 60.0;
/// Сильнее этой доли борта не считаем: на 9–12 В мост стенда уже не даёт того, что просят, и инерция выходит на 15 % больше.
const U_MAX: f32 = 0.68;

/// Ходы захода: куда, % хода, и с какой скоростью ведёт «рука», %/с. Разные скорости отделяют трение от ЭДС, разные места — пружину.
const PODEZD: (f32, f32) = (10.0, 100.0);
const HODY: [(f32, f32); 12] = [
    (75.0, 800.0),
    (30.0, 300.0),
    (90.0, 500.0),
    (15.0, 800.0),
    (60.0, 150.0),
    (25.0, 500.0),
    (88.0, 800.0),
    (45.0, 150.0),
    (80.0, 600.0),
    (20.0, 800.0),
    (70.0, 400.0),
    (10.0, 600.0),
];
/// Стоянка после хода и перед первым, мс.
const STOYAT: u16 = 110;
const STOYAT0: u16 = 400;

/// Рамки: строк в заходе; ошибка на чужих ходах, В; насколько могут разойтись два захода — запаздывание и c, доли.
const STROK_MIN: u32 = 500;
const OSHIBKA_MAX: f32 = 0.30;
const RAZN_S: f32 = 0.12;
const RAZN_C: f32 = 0.08;

/// Суммы уравнения: хранить ходы не надо.
#[derive(Clone, Copy, Debug)]
struct Summy {
    a: [[f32; NP]; NP],
    b: [f32; NP],
    yy: f32,
    n: u32,
}

impl Summy {
    const fn new() -> Self {
        Summy { a: [[0.0; NP]; NP], b: [0.0; NP], yy: 0.0, n: 0 }
    }

    fn stroka(&mut self, x: &[f32; NP], y: f32) {
        for (i, (ra, rb)) in self.a.iter_mut().zip(self.b.iter_mut()).enumerate() {
            let xi = x.get(i).copied().unwrap_or(0.0);
            for (c, xj) in ra.iter_mut().zip(x) {
                *c += xi * xj;
            }
            *rb += xi * y;
        }
        self.yy += y * y;
        self.n += 1;
    }

    fn plus(&self, o: &Summy) -> Summy {
        let mut s = *self;
        for (ra, rb) in s.a.iter_mut().zip(&o.a) {
            for (x, y) in ra.iter_mut().zip(rb) {
                *x += y;
            }
        }
        for (x, y) in s.b.iter_mut().zip(&o.b) {
            *x += y;
        }
        s.yy += o.yy;
        s.n += o.n;
        s
    }

    /// Решить (Гаусс с выбором строки). Поправке пружины — слабая привязка к нулю: край хода без данных не должен улететь.
    fn reshit(&self) -> Option<[f32; NP]> {
        if self.n == 0 {
            return None;
        }
        let mut m = [[0.0f32; NP + 1]; NP];
        for (i, r) in m.iter_mut().enumerate() {
            for (c, a) in r.iter_mut().zip(self.a.get(i)?) {
                *c = *a;
            }
            *r.get_mut(NP)? = *self.b.get(i)?;
            if i >= 4 {
                *r.get_mut(i)? += 1e-4 * self.n as f32;
            }
        }
        for i in 0..NP {
            let mut p = i;
            for r in i + 1..NP {
                if m.get(r)?.get(i)?.abs() > m.get(p)?.get(i)?.abs() {
                    p = r;
                }
            }
            m.swap(i, p);
            let piv = *m.get(i)?;
            let d = *piv.get(i)?;
            if !d.is_finite() || d.abs() < 1e-9 {
                return None;
            }
            for (r, row) in m.iter_mut().enumerate() {
                if r != i {
                    let k = *row.get(i)? / d;
                    for (c, q) in row.iter_mut().zip(&piv) {
                        *c -= k * q;
                    }
                }
            }
        }
        let mut b = [0.0f32; NP];
        for (i, x) in b.iter_mut().enumerate() {
            *x = *m.get(i)?.get(NP)? / *m.get(i)?.get(i)?;
        }
        b.iter().all(|x| x.is_finite()).then_some(b)
    }

    /// На сколько вольт в среднем врут числа `b` на этих ходах (СКО). Свои ходы или чужие — решает тот, кто зовёт.
    fn oshibka(&self, b: &[f32; NP]) -> f32 {
        let mut q = self.yy;
        for (ra, (bi, xi)) in self.a.iter().zip(self.b.iter().zip(b)) {
            let s: f32 = ra.iter().zip(b).map(|(a, x)| a * x).sum();
            q += xi * (s - 2.0 * bi);
        }
        sqrt((q / self.n.max(1) as f32).max(0.0))
    }
}

/// Числа из ходов (и обратно в единицы паспорта).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chisla {
    /// Инерция, В·с²/%; ЭДС с вязкостью, В·с/%; задержка, мс; во сколько раз трение другое, чем в петле.
    pub j: f32,
    pub c: f32,
    pub q_ms: f32,
    pub kf: f32,
    /// Поправка пружины в узлах 4, 30, 60, 93 %, В.
    pub dh: [f32; 4],
}

impl Chisla {
    fn iz(b: &[f32; NP]) -> Self {
        let [j, c, kf, dq, h0, h1, h2, h3] = *b;
        Chisla { j: j * 1e-5, c: c * 1e-3, q_ms: Q0 as f32 + dq, kf, dh: [h0, h1, h2, h3] }
    }

    fn v(&self) -> [f32; NP] {
        let [h0, h1, h2, h3] = self.dh;
        [self.j * 1e5, self.c * 1e3, self.kf, self.q_ms - Q0 as f32, h0, h1, h2, h3]
    }

    /// То, что в паспорте сейчас.
    fn pasporta(p: &Passport) -> Self {
        Chisla { j: p.dynm.j, c: p.dynm.d + p.dynm.dm, q_ms: p.dynm.dead_ms, kf: 1.0, dh: [0.0; 4] }
    }

    /// Запаздывание целиком, J + c·q: его ходы видят лучше всего.
    pub fn vmeste(&self) -> f32 {
        self.j + self.c * self.q_ms * 1e-3
    }

    /// Рамки здравого смысла: заслонки бывают разные, а отрицательной инерции не бывает.
    fn zdravo(&self) -> bool {
        self.j > 5e-6
            && self.j < 1e-3
            && self.c > 5e-4
            && self.c < 5e-2
            && (0.3..=7.0).contains(&self.q_ms)
            && (0.4..=1.8).contains(&self.kf)
            && self.dh.iter().all(|h| h.abs() <= 1.2)
    }

    /// Вписать в паспорт. Делить c на ЭДС и механическую вязкость ходы не умеют — вязкость прежняя, она мала.
    fn v_pasport(&self, p: &Passport) -> Passport {
        let mut r = *p;
        r.dynm.j = self.j;
        r.dynm.dm = p.dynm.dm.clamp(0.0, 0.3 * self.c);
        r.dynm.d = self.c - r.dynm.dm;
        r.dynm.dead_ms = self.q_ms;
        r.map.fric *= self.kf;
        for f in r.fric_open.iter_mut().filter(|f| **f >= 0.0) {
            *f *= self.kf;
        }
        for (i, h) in r.map.hold_open.iter_mut().enumerate() {
            let w = uzly(i as f32 * STEP);
            *h = (*h + w.iter().zip(&self.dh).map(|(a, b)| a * b).sum::<f32>()).max(0.0);
        }
        r
    }
}

/// Доли узлов пружины в месте `x`: ломаная, за крайними — постоянно.
fn uzly(x: f32) -> [f32; 4] {
    let [a, b, c, d] = UZLY;
    let t = |lo: f32, hi: f32| ((x - lo) / (hi - lo)).clamp(0.0, 1.0);
    if x < b {
        [1.0 - t(a, b), t(a, b), 0.0, 0.0]
    } else if x < c {
        [0.0, 1.0 - t(b, c), t(b, c), 0.0]
    } else {
        [0.0, 0.0, 1.0 - t(c, d), t(c, d)]
    }
}

/// Подбор: такт за тактом (положение, поданные вольты) -> суммы уравнения.
#[derive(Clone, Copy, Debug)]
struct Podbor {
    /// От старого к новому: положение; вольты Q0 назад; они же минус пружина паспорта; трение паспорта.
    th: [f32; N],
    ud: [f32; N],
    y: [f32; N],
    f: [f32; N],
    up: [f32; Q0],
    /// Тактов в памяти; едет в одну сторону подряд, тактов; куда.
    est: usize,
    run: usize,
    sg: f32,
    /// Окно: само, его производная, вторая.
    k0: [f32; L],
    k1: [f32; L],
    k2: [f32; L],
    s: Summy,
}

fn v_konec<const M: usize>(a: &mut [f32; M], x: f32) {
    a.rotate_left(1);
    if let Some(z) = a.last_mut() {
        *z = x;
    }
}

fn svertka(k: &[f32; L], a: &[f32; N], a0: f32) -> f32 {
    k.iter().zip(a).map(|(k, x)| k * (x - a0)).sum()
}

impl Podbor {
    fn new() -> Self {
        let (mut k0, mut k1, mut k2) = ([0.0f32; L], [0.0f32; L], [0.0f32; L]);
        let ms = |i: usize| i as f32 - W as f32;
        for i in 0..L {
            let z = ms(i) / (W as f32 + 1.0);
            let q = 1.0 - z * z;
            if let (Some(a), Some(b), Some(c)) = (k0.get_mut(i), k1.get_mut(i), k2.get_mut(i)) {
                (*a, *b, *c) = (q * q * q * q, z * q * q * q, q * q * (7.0 * z * z - 1.0));
            }
        }
        // точно на постоянной, прямой и параболе: дискретное окно само по себе чуть врёт
        let n0: f32 = k0.iter().sum();
        let n1: f32 = k1.iter().enumerate().map(|(i, k)| k * ms(i) * DT).sum();
        let m2: f32 = k2.iter().sum::<f32>() / L as f32;
        k2.iter_mut().for_each(|k| *k -= m2);
        let n2: f32 = k2.iter().enumerate().map(|(i, k)| 0.5 * k * ms(i) * ms(i) * DT * DT).sum();
        k0.iter_mut().for_each(|k| *k /= n0);
        k1.iter_mut().for_each(|k| *k /= n1);
        k2.iter_mut().for_each(|k| *k /= n2);
        let o = [0.0; N];
        Podbor { th: o, ud: o, y: o, f: o, up: [0.0; Q0], est: 0, run: 0, sg: 0.0, k0, k1, k2, s: Summy::new() }
    }

    /// Такт: где заслонка и что на этом такте подали.
    fn takt(&mut self, p: &Passport, th: f32, u: f32, u_max: f32) {
        let ud = self.up.first().copied().unwrap_or(0.0);
        v_konec(&mut self.up, u);
        v_konec(&mut self.th, th);
        v_konec(&mut self.ud, ud);
        v_konec(&mut self.y, ud - p.hold(th));
        v_konec(&mut self.f, p.fric(th));
        if self.est < N + Q0 {
            self.est += 1;
            return;
        }
        // едет ли: наклон последних 2·SK + 1 отсчётов
        let mut nakl = 0.0;
        for (i, x) in self.th.iter().skip(N - 2 * SK - 1).enumerate() {
            nakl += (i as f32 - SK as f32) * (x - th);
        }
        let v = nakl / (60.0 * DT); // 60 = 2·(1 + 4 + 9 + 16)
        let sg = if v > V_MIN {
            1.0
        } else if v < -V_MIN {
            -1.0
        } else {
            0.0
        };
        self.run = if sg != 0.0 && sg == self.sg { self.run + 1 } else { usize::from(sg != 0.0) };
        self.sg = sg;
        if self.run < L || self.ud.iter().take(L).any(|u| u.abs() > u_max) {
            return;
        }
        // окно — первые L отсчётов памяти: про них уже известно, что все едут в одну сторону
        let c = self.th.get(W).copied().unwrap_or(th);
        let x = c + svertka(&self.k0, &self.th, c);
        if !(UZLY[0]..=UZLY[3]).contains(&x) {
            return;
        }
        let v = svertka(&self.k1, &self.th, c);
        let a = svertka(&self.k2, &self.th, c);
        let du = svertka(&self.k1, &self.ud, 0.0);
        let f = svertka(&self.k0, &self.f, 0.0);
        let [h0, h1, h2, h3] = uzly(x);
        let r = [a * 1e-5, v * 1e-3, f * sg, du * 1e-3, h0, h1, h2, h3];
        let y = svertka(&self.k0, &self.y, 0.0);
        if y.is_finite() && r.iter().all(|x| x.is_finite()) {
            self.s.stroka(&r, y);
        }
    }
}

/// Почему числа не приняты (паспорт тогда прежний).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Beda {
    /// Сторож регулятора: датчик, застряла, качается…
    Otkaz(Otkaz),
    /// Заслонка почти не ехала: строк в заходе.
    Malo(u32),
    /// Числа вне здравого смысла.
    NeZdravo(Chisla),
    /// Два захода дали разное.
    Raznoe(Chisla, Chisla),
    /// На чужих ходах числа врут больше рамки, В.
    Vrut(f32),
}

/// Что вышло: числа обоих заходов и общие; ошибка подачи на ходах второго захода, В: с прежними числами и с числами первого.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Otchet {
    pub zahod1: Chisla,
    pub zahod2: Chisla,
    pub itog: Chisla,
    pub bylo: f32,
    pub stalo: f32,
    pub strok: u32,
}

/// Калибровка ходом. Вызовы — как у регулятора; кончилась — `itog()`.
#[derive(Clone, Debug)]
pub struct Hody {
    pp0: Passport,
    cfg: NCfg,
    reg: Nazhim,
    pod: Podbor,
    s1: Summy,
    c1: Option<Chisla>,
    /// Ход по счёту (0 — подъезд); куда сейчас показывает «рука»; стоять ещё, мс.
    k: usize,
    tg: f32,
    st: u16,
    itog: Option<Result<(Passport, Otchet), Beda>>,
}

impl Hody {
    pub fn new(pp: Passport, cfg: NCfg) -> Self {
        Hody {
            pp0: pp,
            cfg,
            reg: Nazhim::new(pp, cfg),
            pod: Podbor::new(),
            s1: Summy::new(),
            c1: None,
            k: 0,
            tg: f32::NAN,
            st: STOYAT0,
            itog: None,
        }
    }

    /// Новый паспорт и отчёт или почему не вышло. None — ещё едем.
    pub fn itog(&self) -> Option<&Result<(Passport, Otchet), Beda>> {
        self.itog.as_ref()
    }

    /// С чем начинали.
    pub fn pasport(&self) -> &Passport {
        &self.pp0
    }

    pub fn cfg(&self) -> &NCfg {
        &self.cfg
    }

    pub fn zhurnal(&self) -> Zhurnal {
        self.reg.zhurnal()
    }

    pub fn mesto(&self) -> f32 {
        self.reg.mesto()
    }

    pub fn otkaz(&self) -> Option<Otkaz> {
        self.reg.otkaz()
    }

    /// Куда показывает «рука», % хода.
    pub fn ruka(&self) -> f32 {
        self.tg
    }

    /// Такт 1 мс: коды датчиков, бортсеть -> что делать мосту. Кончилась — мост выключен.
    pub fn takt(&mut self, raw1: f32, raw2: f32, vbat: f32) -> Drive {
        if self.itog.is_some() {
            return Drive::Off;
        }
        let stoit = self.vesti();
        let dr = self.reg.takt(self.tg, raw1, raw2, vbat);
        if let Some(o) = self.reg.otkaz() {
            self.itog = Some(Err(Beda::Otkaz(o)));
            return Drive::Off;
        }
        let th = self.reg.mesto();
        if !self.tg.is_finite() {
            self.tg = th; // рука начинает оттуда, где заслонка стоит
        }
        self.pod.takt(&self.pp0, th, dr.u(), U_MAX * vbat);
        if stoit {
            self.k += 1;
            self.st = STOYAT;
            if self.k > HODY.len() {
                self.konec();
            }
        }
        dr
    }

    /// Вести «руку»: до места с заданной скоростью, потом стоять. -> постояли, пора дальше.
    fn vesti(&mut self) -> bool {
        if !self.tg.is_finite() {
            return false;
        }
        let (x, v) = if self.k == 0 { PODEZD } else { HODY.get(self.k - 1).copied().unwrap_or(PODEZD) };
        let d = x - self.tg;
        if d.abs() > v * DT {
            self.tg += if d > 0.0 { v * DT } else { -v * DT };
            return false;
        }
        self.tg = x;
        self.st = self.st.saturating_sub(1);
        self.st == 0
    }

    /// Заход кончился.
    fn konec(&mut self) {
        let s = self.pod.s;
        let c = match self.schitat(&s) {
            Ok(c) => c,
            Err(b) => {
                self.itog = Some(Err(b));
                return;
            }
        };
        let Some(c1) = self.c1 else {
            // второй заход — уже на новых числах; заслонка стоит, рывка нет
            (self.c1, self.s1) = (Some(c), s);
            self.pod.s = Summy::new();
            self.reg = Nazhim::new(c.v_pasport(&self.pp0), self.cfg);
            self.k = 1;
            return;
        };
        let (bylo, stalo) = (s.oshibka(&Chisla::pasporta(&self.pp0).v()), s.oshibka(&c1.v()));
        let razn = |a: f32, b: f32| (a / b - 1.0).abs();
        self.itog = Some(if razn(c1.vmeste(), c.vmeste()) > RAZN_S || razn(c1.c, c.c) > RAZN_C {
            Err(Beda::Raznoe(c1, c))
        } else if stalo > OSHIBKA_MAX {
            Err(Beda::Vrut(stalo))
        } else {
            let vse = self.s1.plus(&s);
            self.schitat(&vse)
                .map(|itog| (itog.v_pasport(&self.pp0), Otchet { zahod1: c1, zahod2: c, itog, bylo, stalo, strok: vse.n }))
        });
    }

    fn schitat(&self, s: &Summy) -> Result<Chisla, Beda> {
        if s.n < STROK_MIN {
            return Err(Beda::Malo(s.n));
        }
        let c = Chisla::iz(&s.reshit().ok_or(Beda::Malo(s.n))?);
        if c.zdravo() { Ok(c) } else { Err(Beda::NeZdravo(c)) }
    }
}

/// Только подбор, без ходов: по готовой записи (положение, вольты). Для проверки на живых записях рукой.
pub fn po_zapisi(p: &Passport, zapis: impl Iterator<Item = (f32, f32)>, vbat: f32) -> Option<(Chisla, f32, u32)> {
    let mut d = Podbor::new();
    for (th, u) in zapis {
        d.takt(p, th, u, U_MAX * vbat);
    }
    let b = d.s.reshit()?;
    Some((Chisla::iz(&b), d.s.oshibka(&b), d.s.n))
}
