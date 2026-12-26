//! Регулятор «нажим и стук»: рука -> путь -> вольты. Математика целиком: `docs/regulator.ru.md`.
//!
//! ```text
//! путь:    x = рука, три средних подряд                         без дрожи и рывков, скорость и разгон гладкие (`put`)
//! вольты:  u = m·(J·a + Dm·v + H(x) + F(x)·s) + D·v             природа наоборот: что нужно, чтобы ехать именно так
//! нажим:   s = трение по ходу пути + ошибка/e0 + накопленное    едем; встала раньше пути, добавка на срыв, сорвалась, снята
//! стук:    s = ±A на n мс, n ~ √ошибки                          стоим: стукнул, посмотрел, стукнул слабее, как токарь деталь
//!                                                               по индикатору; дошла, и ноль сверх пружины: держит трение
//! ```
//! Стук потому, что сдвинуть заслонку стоит около вольта, а катится она уже на 0,65: плавный дожим срывает её сразу на 0,3–0,7 %.
//! Длину стука учит сама заслонка: сколько прошла от прошлого.

use crate::chisla::{pos, sgn, sqrt};
use crate::datchiki::Sverka;
use crate::pasport::{NB, Passport, STEP};
use crate::put::{Kuda, N_D, Nazad, Put};
use crate::storozh::{Otkaz, Storozh};
use crate::zapis::{Zhurnal, ev, fl};
use crate::{DT, Drive};

/// Скорость заслонки: разность за столько мс.
const N_OM: usize = 6;
/// Предел накопленного нажима, долей F.
const Q_MAX: f32 = 1.5;
/// Трение хода в расчёте первой длины стука, долей F.
const KT: f32 = 0.9;
/// Выше этой доли борта не просим.
const DOLYA_BORTA: f32 = 0.95;
/// Борт, если замер негодный, В.
const BORT: f32 = 12.0;

/// Настройки: то, что можно крутить в опыте. `px` это «пиксель», % хода: одна мерка точности на весь ход.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NCfg {
    /// Одно среднее пути, мс.
    pub n_ms: u16,
    /// Ошибка, при которой связь даёт целое трение, % хода; рост накопленного, F в секунду.
    pub e0: f32,
    pub rq: f32,
    /// Трение по ходу пути, долей F: на ходу; у самой остановки; скорость, %/с, ниже которой оно растёт (Штрибек).
    pub kv: f32,
    pub kst: f32,
    pub vst: f32,
    /// Добавка на срыв на ходу, F в секунду: заслонка стоит, а путь ушёл.
    pub rs: f32,
    /// Доля возможностей мотора на скорость пути; предел тока, А (по формуле: датчика тока нет).
    pub eta: f32,
    pub i_lim: f32,
    /// Учёба «силы мотора» m, с; её пределы.
    pub uch_s: f32,
    pub m_lo: f32,
    pub m_hi: f32,
    /// Точность, % хода. Встала точно и рука давно, `davno` мс, не двигалась: будить стук только при уходе на `prosn`, иначе он
    /// бегает за дрожью ручки и датчика.
    pub px: f32,
    pub prosn: f32,
    pub davno: u16,
    /// Наибольшая выдержка: столько мс усредняем ошибку стоя.
    pub vyd: f32,
    /// Стук: сила, долей F (выше залипания, живое 0,7–1,5 F); после него ждать, мс; смотреть, мс; без толку подряд до паузы.
    pub st_a: f32,
    pub st_w: u8,
    pub st_s: u8,
    pub st_max: u8,
}

impl Default for NCfg {
    /// Выбрано рукой вслепую 23–24.12. Усиление F/e0 взято по запасу устойчивости: при e0 2,5 запас по фазе около 45°, при 0,5 его
    /// нет вовсе. Подпорка kv чуть меньше настоящего трения: с 0,7 заслонка вставала на 0,6 % раньше места и прыгала, больше
    /// самого трения нельзя, 1,15 раскачало до отказа.
    fn default() -> Self {
        NCfg {
            n_ms: 12,
            e0: 2.5,
            rq: 20.0,
            kv: 0.9,
            kst: 0.9,
            vst: 10.0,
            rs: 20.0,
            eta: 0.7,
            i_lim: 6.0,
            uch_s: 1.0,
            m_lo: 0.7,
            m_hi: 1.8,
            px: 0.05,
            prosn: 0.12,
            davno: 300,
            vyd: 64.0,
            st_a: 1.8,
            st_w: 12,
            st_s: 16,
            st_max: 6,
        }
    }
}

impl NCfg {
    /// Настройки словами, для кадра `P`.
    pub const SLOV: usize = 20;

    pub fn v_slova(&self) -> [u32; Self::SLOV] {
        let NCfg {
            n_ms,
            e0,
            rq,
            kv,
            kst,
            vst,
            rs,
            eta,
            i_lim,
            uch_s,
            m_lo,
            m_hi,
            px,
            prosn,
            davno,
            vyd,
            st_a,
            st_w,
            st_s,
            st_max,
        } = *self;
        let f = f32::to_bits;
        [
            n_ms.into(),
            f(e0),
            f(rq),
            f(kv),
            f(kst),
            f(vst),
            f(rs),
            f(eta),
            f(i_lim),
            f(uch_s),
            f(m_lo),
            f(m_hi),
            f(px),
            f(prosn),
            davno.into(),
            f(vyd),
            f(st_a),
            st_w.into(),
            st_s.into(),
            st_max.into(),
        ]
    }

    pub fn iz_slov(w: &[u32; Self::SLOV]) -> Self {
        let f = f32::from_bits;
        let [n_ms, e0, rq, kv, kst, vst, rs, eta, i_lim, uch_s, m_lo, m_hi, px, prosn, davno, vyd, st_a, st_w, st_s, st_max] = *w;
        NCfg {
            n_ms: n_ms as u16,
            e0: f(e0),
            rq: f(rq),
            kv: f(kv),
            kst: f(kst),
            vst: f(vst),
            rs: f(rs),
            eta: f(eta),
            i_lim: f(i_lim),
            uch_s: f(uch_s),
            m_lo: f(m_lo),
            m_hi: f(m_hi),
            px: f(px),
            prosn: f(prosn),
            davno: davno as u16,
            vyd: f(vyd),
            st_a: f(st_a),
            st_w: st_w as u8,
            st_s: st_s as u8,
            st_max: st_max as u8,
        }
    }
}

fn sat(x: f32) -> f32 {
    x.clamp(-1.0, 1.0)
}

/// Стук в покое.
#[derive(Clone, Copy, Debug, Default)]
struct Stuk {
    /// Идёт, мс осталось; ждём после него, мс; длина последнего, мс; его сторона; место до него; ждёт замера.
    t: u8,
    w: u8,
    n: u8,
    dir: f32,
    x0: f32,
    izm: bool,
    /// Сколько проходит за n² мс², вверх и вниз, %/мс²: учится. И первая догадка.
    g: [f32; 2],
    g0: f32,
    /// Стуков подряд; из них без толку.
    podr: u8,
    pust: u8,
    /// Края пути за время взгляда: рябит ли рука.
    xlo: f32,
    xhi: f32,
    /// Стоим тихо, ни хода, ни стука, мс.
    tiho: u16,
    /// Не идёт: ждать ещё, мс; таких неудач подряд.
    pauza: u16,
    neud: u8,
}

#[derive(Clone, Debug)]
pub struct Nazhim {
    cfg: NCfg,
    pp: Passport,
    dat: Sverka,
    mesto: f32,
    put: Put,
    kuda: Kuda,
    /// Задержка мотора, мс; взгляд вперёд на выбег, с; больше этого держать и тереться не бывает, В; связь J·40², В/%.
    dead: f32,
    tw: f32,
    hf_max: f32,
    kp: f32,
    /// Место и скорость пути, какими они были задержку назад.
    hx: Nazad,
    hv: Nazad,
    /// Последние места заслонки, для скорости.
    th: [f32; N_OM],
    th_i: usize,
    /// Скорость заслонки, сглаженная на ~4 мс; скорость пути на ~32 мс (рябь ручки в ней гаснет).
    os: f32,
    vs: f32,
    /// Ошибка и место после выдержки; длина выдержки, мс.
    es: f32,
    ts: f32,
    vyd: f32,
    /// Нажим: идёт; сторона; накоплено; добавка на срыв.
    na: bool,
    dir: f32,
    q: f32,
    r: f32,
    st: Stuk,
    /// Сколько едет после снятия силы: задержка и выбег, с.
    tst: f32,
    /// Поданная пружина, В: на упоре плавно уходит в ноль.
    h: f32,
    /// Сила мотора: во сколько раз больше вольт надо сейчас, чем при калибровке (нагрев, борт).
    m: f32,
    storozh: Storozh,
    init: bool,
    cel: f32,
    otkaz: Option<Otkaz>,
    zh: Zhurnal,
}

impl Nazhim {
    pub fn new(pp: Passport, cfg: NCfg) -> Self {
        let (dy, mp) = (pp.dynm, &pp.map);
        let mut hf_max = 0.0f32;
        for i in 0..NB {
            let p = i as f32 * STEP;
            let x = pp.hold(p).abs() + pp.fric(p).max(0.0);
            if x.is_finite() {
                hf_max = hf_max.max(x);
            }
        }
        let ok = pos(dy.j)
            && pos(dy.d)
            && dy.dm.is_finite()
            && dy.dm >= 0.0
            && (mp.r1_open - mp.r1_closed).abs() > 1.0
            && (mp.r2_open - mp.r2_closed).abs() > 1.0
            && mp.lh.is_finite()
            && pos(mp.fric)
            && pos(pp.r_nom)
            && pos(hf_max);
        // собственное время мотора, мс: на три четверти его и смотрим вперёд
        let tau = if ok { dy.j / (dy.d + dy.dm) * 1e3 } else { 16.0 };
        // стук: разгон силой st_a против трения хода, потом выбег: путь ~ g·n²
        let (a1, a2) = if ok { ((cfg.st_a - KT) * mp.fric / dy.j, KT * mp.fric / dy.j) } else { (1.0, 1.0) };
        let g0 = 0.5 * a1 * (1.0 + a1 / a2) * 1e-6;
        let vyb = if pos(pp.coast_ms) { pp.coast_ms.min(8.0) } else { 3.0 };
        let dead = if dy.dead_ms.is_finite() { dy.dead_ms } else { 0.0 };
        Nazhim {
            cfg,
            pp,
            dat: Sverka::new(),
            mesto: f32::NAN,
            put: Put::new(usize::from(cfg.n_ms), 0.0),
            kuda: Kuda::default(),
            dead: dead.clamp(0.0, N_D as f32 - 1.5),
            tw: (0.75 * tau).clamp(8.0, 24.0) * 1e-3,
            hf_max,
            kp: if ok { dy.j * 1600.0 } else { 0.0 },
            hx: Nazad::new(0.0),
            hv: Nazad::new(0.0),
            th: [0.0; N_OM],
            th_i: 0,
            os: 0.0,
            vs: 0.0,
            es: 0.0,
            ts: 0.0,
            vyd: 1.0,
            na: false,
            dir: 1.0,
            q: 0.0,
            r: 0.0,
            st: Stuk { g: [g0; 2], g0, ..Stuk::default() },
            tst: (vyb + dead.clamp(0.0, 6.0)) * 1e-3,
            h: 0.0,
            m: 1.0,
            storozh: Storozh::default(),
            init: false,
            cel: 0.0,
            otkaz: if ok { None } else { Some(Otkaz::Pasport) },
            zh: Zhurnal { m: 1.0, ..Zhurnal::default() },
        }
    }

    pub fn otkaz(&self) -> Option<Otkaz> {
        self.otkaz
    }

    /// Из чего собран.
    pub fn pasport(&self) -> &Passport {
        &self.pp
    }

    pub fn cfg(&self) -> &NCfg {
        &self.cfg
    }

    /// Где заслонка, % хода (после сверки дорожек); до первого такта не число.
    pub fn mesto(&self) -> f32 {
        self.mesto
    }

    pub fn zhurnal(&self) -> Zhurnal {
        self.zh
    }

    fn vyklyuchit(&mut self, o: Otkaz) -> Drive {
        self.otkaz = Some(o);
        self.zh.ev |= ev::OTKAZ;
        Drive::Off
    }

    /// Такт: рука, % хода, сырая; коды датчиков 1 и 2; борт, В -> что делать мосту.
    pub fn takt(&mut self, ruka: f32, raw1: f32, raw2: f32, vbat: f32) -> Drive {
        self.zh.ev = 0;
        if self.otkaz.is_some() {
            return Drive::Off;
        }
        let s = self.dat.takt(&self.pp.map, raw1, raw2);
        let th = s.p;
        self.mesto = th;
        if let Some(o) = s.otkaz {
            return self.vyklyuchit(o);
        }
        if ruka.is_finite() {
            self.cel = ruka.clamp(0.0, 100.0);
        }
        if !self.init {
            // начинаем с того места, где заслонка стоит: без рывка
            let x = th.clamp(0.0, 100.0);
            if !ruka.is_finite() {
                self.cel = x;
            }
            self.put = Put::new(usize::from(self.cfg.n_ms), x);
            self.kuda = Kuda::new(x);
            (self.hx, self.hv) = (Nazad::new(x), Nazad::new(0.0));
            self.th = [th; N_OM];
            self.init = true;
        }
        let (c, dy) = (self.cfg, self.pp.dynm);
        let u_net = DOLYA_BORTA * if pos(vbat) { vbat } else { BORT };

        // 1. ПУТЬ. Заслонка отвечает через задержку мотора: сравниваем её с тем, что просили тогда
        let v_max = (c.eta * (u_net - self.m * self.hf_max) / (dy.d + self.m * dy.dm)).clamp(200.0, 2000.0);
        self.put.takt(self.cel, v_max);
        let Put { x, v, a, .. } = self.put;
        let (xd, vd) = (self.hx.takt(x, self.dead), self.hv.takt(v, self.dead));
        let old = self.th.get(self.th_i).copied().unwrap_or(th);
        if let Some(q) = self.th.get_mut(self.th_i) {
            *q = th;
        }
        self.th_i = (self.th_i + 1) % N_OM;
        let om = (th - old) / (N_OM as f32 * DT);
        self.os += (om - self.os) / 4.0;
        self.vs += (vd - self.vs) / 32.0;
        let e = xd - th;
        // куда ошибка придёт сама, если ничего не менять
        let e_vp = e + (vd - om) * self.tw;
        self.kuda.takt(x, v, vd);
        let stoim = self.kuda.stoim();
        let upor = stoim && x <= self.pp.map.lh + 0.1 && th <= self.pp.map.lh + 0.6;

        // 2. ВЫДЕРЖКА: стоим, смотрим дольше (смаз не больше пикселя); едем, коротко
        if stoim {
            self.vyd = (self.vyd + 1.0).min(c.vyd).min((c.px / (self.vs.abs() * DT + 1e-9)).max(16.0));
            self.es += (e - self.es) / self.vyd;
            self.ts += (th - self.ts) / self.vyd;
        } else {
            self.es += (e_vp - self.es) / 8.0;
        }

        // 3. НАЖИМ на ходу, СТУК в покое
        let s = if upor {
            self.zabyt_stuk();
            self.na = false;
            0.0
        } else if stoim {
            self.stuk(e, xd)
        } else {
            self.nazhim(e, e_vp, v)
        };

        // 4. ВОЛЬТЫ. На упоре держать нечего, пружина прижимает сама
        if upor {
            self.h -= self.h.clamp(-0.05, 0.05);
        } else {
            self.h = self.pp.hold(x);
        }
        // магниты: по настоящему месту с упреждением на задержку, на быстром ходу гаснут
        let mag = if self.pp.cog_ok() && !upor {
            let v1 = (self.pp.cog_per / (8.0 * (self.dead * DT).max(1e-3))).clamp(50.0, 400.0);
            self.pp.cog((th + om * self.dead * DT).clamp(0.0, 100.0)) * (2.0 - om.abs() / v1).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let f = self.pp.fric(x);
        let p = dy.j * a + dy.dm * v + self.h + mag;
        let u_ff = self.m * (p + f * s) + dy.d * v;
        let u_fb = if upor { 0.0 } else { self.m * self.kp * e };
        let raw = u_ff + u_fb;
        // пределы: ток по формуле и борт
        let w = c.i_lim * self.pp.r_nom;
        let (lo, hi) = ((dy.d * om - w).max(-u_net), (dy.d * om + w).min(u_net));
        let u = if lo <= hi { raw.max(lo).min(hi) } else { raw.max(-u_net).min(u_net) };
        if !u.is_finite() || !raw.is_finite() {
            return self.vyklyuchit(Otkaz::NeChislo);
        }

        // 5. УЧЁБА: на ходу жмём больше, чем просит трение, значит, мотор слабее, чем мы думали
        if u == raw && v.abs() > 30.0 && x > 6.0 && x < 90.0 && e.abs() < 3.0 {
            let pp = p + f * sgn(v);
            let r = f * (s - sgn(v)) * self.m + u_fb;
            self.m = (self.m + DT / c.uch_s * r * pp / (pp * pp + 1.0)).clamp(c.m_lo, c.m_hi);
        }

        // 6. ЖУРНАЛ и СТОРОЖ
        let flagi = [
            (stoim, fl::STOIM),
            (!stoim, fl::EDEM),
            (self.st.t > 0, fl::STUK),
            (self.na && self.dir > 0.0, fl::ZHMYOM_VVERH),
            (self.na && self.dir < 0.0, fl::ZHMYOM_VNIZ),
            (upor, fl::NA_UPORE),
            (u != raw, fl::OBREZAN),
        ];
        self.zh = Zhurnal {
            put: x,
            put_q: xd,
            v: vd,
            vidit: xd - self.es,
            om,
            u_ff,
            u_fb,
            u_q: self.m * f * (self.dir * self.q + sgn(v) * self.r),
            u_mag: mag,
            s,
            m: self.m,
            fl: flagi.iter().fold(0, |w, &(q, b)| if q { w | b } else { w }),
            ev: self.zh.ev,
        };
        if let Some(o) = self.storozh.takt(xd, th) {
            return self.vyklyuchit(o);
        }
        Drive::Volts(u)
    }

    /// Путь поехал или стоим на упоре: стук забыть, выученную длину оставить.
    fn zabyt_stuk(&mut self) {
        self.st = Stuk { g: self.st.g, g0: self.st.g0, ..Stuk::default() };
        (self.vyd, self.q, self.r) = (1.0, 0.0, 0.0);
    }

    /// Смотреть заново: ошибка с этого такта.
    fn zanovo(&mut self, e: f32) {
        (self.vyd, self.es) = (1.0, e);
    }

    /// Едем: трение по ходу пути, связь с запасом по фазе, накопленное. Заслонка встала, а путь ушёл: добавка на срыв;
    /// покатилась: добавку снять. -> доля трения s.
    fn nazhim(&mut self, e: f32, e_vp: f32, v: f32) -> f32 {
        let c = self.cfg;
        let d = self.kuda.d;
        if !self.na {
            self.zabyt_stuk();
            self.na = true;
            self.dir = d;
            self.es = e;
        }
        if self.es * self.dir <= 0.0 {
            self.q = 0.0;
            self.dir = sgn(self.es);
        }
        if self.es.abs() > 0.5 * c.px {
            self.q = (self.q + c.rq * DT * sat(self.es.abs() / c.e0)).min(Q_MAX);
        }
        if self.os * d < 4.0 && e * d > c.px {
            self.r = (self.r + c.rs * DT).min(1.0);
        } else if self.os * d > 8.0 || e * d <= 0.0 {
            self.r = 0.0;
        }
        // рука чуть отступила, в пределах дрожи: трение не переворачивать, просто не толкать
        let vt = if v * d <= 0.0 { 0.0 } else { v };
        self.tren(v) * sat(vt / 2.0) + sat(e_vp / c.e0) + self.dir * self.q + d * self.r
    }

    /// Трение хода при скорости `v`, долей F: у остановки своё.
    fn tren(&self, v: f32) -> f32 {
        let c = self.cfg;
        let q = 1.0 / (1.0 + (v / c.vst) * (v / c.vst));
        c.kv + (c.kst - c.kv) * q * q
    }

    /// Стоим: катится, довести до места с учётом выбега; встала не там, стукнуть, подождать, посмотреть, стукнуть слабее.
    fn stuk(&mut self, e: f32, xd: f32) -> f32 {
        let c = self.cfg;
        if self.na {
            // путь только что встал
            (self.na, self.q, self.r) = (false, 0.0, 0.0);
            self.vyd = 1.0;
        }
        self.st.pauza = self.st.pauza.saturating_sub(1);
        self.st.tiho = self.st.tiho.saturating_add(1);
        if self.st.t > 0 {
            self.st.t -= 1;
            self.zanovo(e);
            if self.st.t == 0 {
                (self.st.w, self.st.izm) = (c.st_w, true);
            }
            return self.st.dir * c.st_a;
        }
        if self.st.w > 0 {
            self.st.w -= 1;
            self.zanovo(e);
            return 0.0;
        }
        if self.os.abs() > 6.0 {
            // ещё катится: толкать по ходу, пока с выбегом не дотягивает
            self.zanovo(e);
            let d = sgn(self.os);
            return if (e - self.os * self.tst) * d > 0.0 { d * self.tren(self.os) } else { 0.0 };
        }
        if self.vyd <= 2.0 {
            (self.st.xlo, self.st.xhi) = (xd, xd);
        }
        (self.st.xlo, self.st.xhi) = (self.st.xlo.min(xd), self.st.xhi.max(xd));
        // рука рябит: смотреть дольше (за 48 мс рябь 20–50 Гц усредняется) и за ней не стучать
        let ryab = self.st.xhi - self.st.xlo;
        if (ryab > 0.05 && self.vyd < 48.0) || self.vyd < f32::from(c.st_s) {
            return 0.0;
        }
        if self.st.izm {
            self.zamerit_stuk();
        }
        // много стуков подряд: довольствоваться вдвое, вчетверо меньшей точностью, а не дёргаться вокруг места
        let dop = match self.st.podr {
            0..=5 => 1.0,
            6..=11 => 2.0,
            _ => 4.0,
        };
        // встала и давно тихо: просыпаться только на настоящий уход, а бить потом всё равно в самое место
        let px = if self.st.tiho > c.davno { c.prosn.max(c.px * dop) } else { c.px * dop };
        if self.es.abs() <= px + if ryab > 0.05 { 0.5 * ryab } else { 0.0 } {
            if self.vyd >= c.vyd {
                (self.st.podr, self.st.neud) = (0, 0);
            }
            return 0.0;
        }
        if self.st.pauza > 0 {
            return 0.0;
        }
        let d = sgn(self.es);
        let g = self.st.g.get(usize::from(d < 0.0)).copied().unwrap_or(self.st.g0);
        let n = (sqrt(self.es.abs() / g.max(1e-6)).clamp(1.0, 14.0) + 0.5) as u8;
        self.st = Stuk { t: n - 1, w: 0, n, dir: d, x0: self.ts, podr: self.st.podr.saturating_add(1), tiho: 0, ..self.st };
        if n == 1 {
            (self.st.w, self.st.izm) = (c.st_w, true);
        }
        self.zh.ev |= ev::STUKNUL;
        self.zanovo(e);
        d * c.st_a
    }

    /// Сколько прошла от прошлого стука: столько и ждать от следующего. Не идёт вовсе: ждать, а не греть мотор.
    fn zamerit_stuk(&mut self) {
        let st = &mut self.st;
        st.izm = false;
        let d = (self.ts - st.x0) * st.dir;
        let n2 = f32::from(st.n) * f32::from(st.n);
        if let Some(g) = st.g.get_mut(usize::from(st.dir < 0.0)) {
            *g = if d > 0.02 { *g + 0.4 * (d / n2 - *g) } else { *g * 0.7 };
            *g = g.clamp(0.1 * st.g0, 4.0 * st.g0);
        }
        st.pust = if d > 0.02 { 0 } else { st.pust.saturating_add(1) };
        if st.pust >= self.cfg.st_max {
            st.pauza = match st.neud {
                0 => 300,
                1 => 1000,
                _ => 3000,
            };
            st.neud = st.neud.saturating_add(1);
            st.pust = 0;
            self.zh.ev |= ev::NE_IDYOT;
        }
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    #[test]
    fn nastroyki_slovami_tuda_i_obratno() {
        let c = NCfg { e0: 1.25, davno: 77, st_max: 9, ..NCfg::default() };
        assert_eq!(NCfg::iz_slov(&c.v_slova()), c);
    }
}
