//! Судья: живая запись стенда проезжает через код на компьютере, и каждый такт сверяется с тем, что тогда посчитала плата.
//!
//! Модели заслонки тут нет: коды датчиков и ручки записаны, задержки моста уже внутри них. Те же входы обязаны дать те же
//! вольты бит в бит. Разошлось хоть на такт, значит, поведение изменилось.
#![allow(dead_code)]
use dbw_core::hody::Hody;
use dbw_core::nazhim::{NCfg, Nazhim};
use dbw_core::zaslonka::{CalIn, Calib2, Config2, Diag, Drive, Dyn, Map, Passport};
use std::path::Path;

/// Что сделать со входами записи: ничего или испортить по-своему (число задаёт, что, где и надолго ли). Сверять с платой тогда не
/// с чем, зато отпечаток двух версий кода обязан совпасть и в отказах.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Vhod {
    KakBylo,
    Portit(u64),
}

struct Porcha {
    vid: u64,
    s: usize,
    dlina: usize,
    rng: u64,
    zam: Option<(f32, f32)>,
}

impl Porcha {
    fn new(v: Vhod, dlina_zapisi: usize) -> Option<Self> {
        let Vhod::Portit(n) = v else { return None };
        let mut p = Porcha { vid: n % 10, s: 0, dlina: 0, rng: 0x9e37_79b9_7f4a_7c15 ^ (n + 1).wrapping_mul(0x2545_f491_4f6c_dd1d), zam: None };
        let (a, b) = (p.sluch(), p.sluch());
        p.s = 200 + (a * (dlina_zapisi.saturating_sub(400)) as f32) as usize;
        p.dlina = if n % 3 == 0 { usize::MAX / 2 } else { 1 + (b * 120.0) as usize };
        Some(p)
    }

    fn sluch(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        (self.rng >> 40) as f32 / 16_777_216.0
    }

    /// Такт `k`: коды датчиков 1 и 2, ручка (% хода), борт. Код датчика 1 идёт вверх на ~380 за 1 % хода, датчика 2 на ~470.
    fn takt(&mut self, k: usize, a: &mut f32, b: &mut f32, ruka: &mut f32, vb: &mut f32) {
        if self.vid == 0 {
            // шум датчиков всю запись: другие числа, те же дороги
            *a += (self.sluch() * 60.0 - 30.0).trunc();
            *b += (self.sluch() * 60.0 - 30.0).trunc();
            return;
        }
        if !(self.s..self.s.saturating_add(self.dlina)).contains(&k) {
            self.zam = None;
            return;
        }
        let volna = if (k / 20) % 2 == 0 { 1.0 } else { -1.0 };
        match self.vid {
            1 => *a = 0.0,
            2 => *b = 65_535.0,
            3 => *a += 4000.0,
            4 => (*a, *b) = (*a + 3800.0, *b + 4700.0),
            5 => (*a, *b) = *self.zam.get_or_insert((*a, *b)),
            6 => (*a, *b) = (*a + 380.0 * volna, *b + 470.0 * volna),
            7 => *ruka = f32::NAN,
            8 => *vb = [0.05, 40.0, f32::NAN, 7.0][k % 4],
            _ => *b -= 1500.0,
        }
    }
}

/// Отпечаток: всё, что код посчитал, одним числом (FNV-1a).
fn otpechatok(h: &mut u64, w: u32) {
    for b in w.to_le_bytes() {
        *h = (*h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3);
    }
}

/// Что вышло: тактов, из них не как у платы, первый такой; отпечаток; чем кончилось.
#[derive(Debug, Default)]
pub struct Itog {
    pub chto: &'static str,
    pub taktov: usize,
    pub otlichiy: usize,
    pub pervoe: Option<usize>,
    pub sled: u64,
    pub konec: String,
    /// Паспорт, с которым ехали, и новый, если запись его дала.
    pub vzyal: Option<Vec<u32>>,
    pub dal: Option<Vec<u32>>,
}

impl Itog {
    fn takt(&mut self, k: usize, tak: bool) {
        self.taktov += 1;
        if !tak {
            self.otlichiy += 1;
            self.pervoe.get_or_insert(k);
        }
    }
}

/// Паспорт числами по порядку полей: так его пишет плата в кадр P, так же он идёт в тексте.
pub fn slova(p: &Passport) -> Vec<u32> {
    let m = &p.map;
    let mut v: Vec<f32> = vec![m.r1_closed, m.r1_open, m.r2_closed, m.r2_open, m.lh];
    v.extend(m.hold_open);
    v.push(m.fric);
    v.extend(p.fric_open);
    v.extend([p.dynm.j, p.dynm.d, p.dynm.dm, p.dynm.dead_ms, p.lash_pct]);
    let mut w: Vec<u32> = v.iter().map(|x| x.to_bits()).collect();
    w.extend([p.ret_off_ms, p.ret_brake_ms]);
    w.extend([p.ret_from_pct, p.ret_overshoot_pct, p.stop_u[0], p.stop_u[1], p.spring_margin, p.r_nom, p.vbat_cal].map(f32::to_bits));
    w.push(p.warn.into());
    w.push(p.cog_per.to_bits());
    w.extend(p.cog_c.map(f32::to_bits));
    w.extend(p.cog_f.map(f32::to_bits));
    w.push(p.coast_ms.to_bits());
    w
}

const SLOV: usize = 137;

fn iz_slov(w: &[u32]) -> Passport {
    let f = |i: usize| f32::from_bits(w[i]);
    let a41 = |i: usize| core::array::from_fn(|k| f(i + k));
    let a16 = |i: usize| core::array::from_fn(|k| f(i + k));
    Passport {
        map: Map { r1_closed: f(0), r1_open: f(1), r2_closed: f(2), r2_open: f(3), lh: f(4), hold_open: a41(5), fric: f(46) },
        fric_open: a41(47),
        dynm: Dyn { j: f(88), d: f(89), dm: f(90), dead_ms: f(91) },
        lash_pct: f(92),
        ret_off_ms: w[93],
        ret_brake_ms: w[94],
        ret_from_pct: f(95),
        ret_overshoot_pct: f(96),
        stop_u: [f(97), f(98)],
        spring_margin: f(99),
        r_nom: f(100),
        vbat_cal: f(101),
        warn: w[102] as u16,
        cog_per: f(103),
        cog_c: a16(104),
        cog_f: a16(120),
        coast_ms: f(136),
    }
}

/// Запись прогона: `.bin` от broker.py. Кадры: H (режим), P (из чего собран регулятор), R (такт), E (конец).
struct Zapis {
    rezhim: u8,
    p: Vec<u32>,
    r: Vec<Takt>,
}

/// Строка записи: код ручки, коды датчиков; цель и вольты; журнал (точка, путь, скорость, место, ошибка, вольты по частям, m, флаги).
struct Takt {
    aps: u32,
    r1: u32,
    r2: u32,
    t: u32,
    u: u32,
    ostalnoe: [u32; 13],
}

fn chitat(f: &Path) -> Result<Zapis, String> {
    let d = std::fs::read(f).map_err(|e| e.to_string())?;
    let u = |p: &[u8], i: usize| u32::from_le_bytes(p[i..i + 4].try_into().unwrap());
    let (mut z, mut i, mut nn) = (Zapis { rezhim: 255, p: vec![], r: vec![] }, 0, 0);
    while i + 2 <= d.len() {
        let n = u16::from_le_bytes([d[i], d[i + 1]]) as usize;
        let Some(p) = d.get(i + 2..i + 2 + n) else { break };
        i += 2 + n;
        match p.first() {
            Some(b'H') => z.rezhim = p[2],
            Some(b'P') => z.p.extend(p[3..].chunks(4).map(|c| u(c, 0))),
            Some(b'R') if n == 97 => {
                if u(p, 1) != nn {
                    return Err(format!("потеряна строка {nn}: повторить нельзя"));
                }
                nn += 1;
                // f32 после трёх кодов: t, to, r, x, v, th, th2, ta, om, u, uff, ufb, fin, cog, sfr, m; потом fl, ev
                let g = |k: usize| u(p, 25 + 4 * k);
                let ostalnoe = [g(1), g(2), g(4), g(5), g(7), g(8), g(10), g(11), g(12), g(13), g(14), g(15), g(16)];
                z.r.push(Takt { aps: u(p, 13), r1: u(p, 17), r2: u(p, 21), t: g(0), u: g(9), ostalnoe });
            }
            _ => {}
        }
    }
    if z.p.len() < 2 + SLOV + 3 { Err("нет кадра P: повторить нельзя".into()) } else { Ok(z) }
}

enum Reg {
    N(Box<Nazhim>),
    H(Box<Hody>),
}

/// Прогон (газ, ступеньки, ходы калибровки) по записи.
pub fn progon(f: &Path, vhod: Vhod, podmena: fn(&mut NCfg)) -> Result<Itog, String> {
    let z = chitat(f)?;
    let vb = f32::from_bits(z.p[1]);
    let w = &z.p[2..2 + SLOV];
    let pp = iz_slov(w);
    // за паспортом едут настройки: кто рулит (слово), предел тока, доля мотора
    let mut nc = NCfg { n_ms: 12, eta: f32::from_bits(z.p[2 + SLOV + 2]), ..NCfg::default() };
    podmena(&mut nc);
    let (chto, mut reg) = match z.rezhim {
        14 => ("ходы", Reg::H(Box::new(Hody::new(pp, nc)))),
        11 => ("рука", Reg::N(Box::new(Nazhim::new(pp, nc)))),
        12 | 13 => ("ступеньки", Reg::N(Box::new(Nazhim::new(pp, nc)))),
        r => return Err(format!("режим {r}: этим кодом не рулили")),
    };
    let mut it = Itog { chto, vzyal: Some(w.to_vec()), ..Itog::default() };
    let mut porcha = Porcha::new(vhod, z.r.len());
    for (k, r) in z.r.iter().enumerate() {
        let (mut a, mut b, mut t, mut vb) = (r.r1 as f32, r.r2 as f32, f32::from_bits(r.t), vb);
        if let Some(p) = porcha.as_mut() {
            p.takt(k, &mut a, &mut b, &mut t, &mut vb);
        }
        let (d, j, th) = match &mut reg {
            Reg::N(v) => (v.step(t, a, b, vb), v.journal(), v.seen()),
            Reg::H(v) => {
                t = v.ruka();
                (v.step(a, b, vb), v.journal(), v.seen())
            }
        };
        let u = if let Drive::Volts(u) = d { u } else { 0.0 };
        let o = [j.to, j.r_ref, j.v_ref, th, j.theta_avg, j.omega, j.u_ff, j.u_fb, j.fin, j.cog, j.sfr, j.m].map(f32::to_bits);
        let zhurnal = o == r.ostalnoe[..12] && j.fl == r.ostalnoe[12];
        for w in o.into_iter().chain([u.to_bits(), if d == Drive::Off { 1 } else { 0 }, j.fl, j.ev]) {
            otpechatok(&mut it.sled, w);
        }
        it.takt(k, u.to_bits() == r.u && zhurnal && (t.to_bits() == r.t || t.is_nan()));
    }
    it.konec = match &reg {
        Reg::N(v) => v.fault().map_or("ехал".into(), |f| format!("отказ {}", f.name())),
        Reg::H(v) => match v.itog() {
            Some(Ok((p, o))) => {
                it.dal = Some(slova(p));
                format!("J {:.2}e-5, задержка {:.2} мс", o.itog.j * 1e5, o.itog.q_ms)
            }
            Some(Err(b)) => format!("не вышло: {b:?}"),
            None => "прервано".into(),
        },
    };
    Ok(it)
}

/// Настройки калибровки этого стенда.
pub const R_NOM: f32 = 3.5;
fn nastroyki() -> Config2 {
    Config2 { r_nom: R_NOM, i_lim: 3.75, u_frac: 0.76, u_extra: 1.0, kdiv: 0.664, vref: 3.3, tps1_closed_v: 1.35, tps2_closed_v: 0.45, window_v: 0.3, span_v: 2.87, ..Config2::default() }
}

/// Медленные калибровки из текста платы (brk.log): строки `c,мс,код1,код2,милливольты`, в конце паспорт.
pub fn kalibrovki(tekst: &str, vhod: Vhod, r_nom: f32) -> Vec<Itog> {
    let mut vse = vec![];
    let mut c: Option<Calib2> = None;
    let mut it = Itog::default();
    let mut porcha = None;
    for l in tekst.lines() {
        if l.contains("ЗНАКОМСТВО") {
            c = Some(Calib2::new(Config2 { r_nom, ..nastroyki() }));
            porcha = Porcha::new(vhod, 55_000);
            it = Itog { chto: "калибровка", konec: "прервана".into(), ..Itog::default() };
        }
        let Some(cal) = c.as_mut() else { continue };
        if let Some(s) = l.strip_prefix("c,") {
            let v: Vec<i64> = s.split(',').filter_map(|x| x.parse().ok()).collect();
            let &[_, r1, r2, mv] = &v[..] else { continue };
            let (mut a, mut b, mut t, mut vb) = (r1 as f32, r2 as f32, 0.0, 13.2);
            let k = it.taktov;
            if let Some(p) = porcha.as_mut() {
                p.takt(k, &mut a, &mut b, &mut t, &mut vb);
            }
            let d = cal.tick(&CalIn { raw1: a as u16, raw2: b as u16, vbat: vb, diag: Diag::Ok });
            let u = if let Drive::Volts(u) = d { u } else { 0.0 };
            otpechatok(&mut it.sled, u.to_bits());
            otpechatok(&mut it.sled, if d == Drive::Off { 1 } else { 0 });
            it.takt(k, i64::from((u * 1000.0) as i32) == mv);
        } else if let Some(s) = l.strip_prefix("# ПАСПОРТ: ") {
            let plata: Vec<f64> = s.split([' ', ',', '{', '}', '[', ']', ':']).filter_map(|x| x.parse().ok()).collect();
            it.dal = match cal.result() {
                Some(Ok(p)) => Some(slova(&p)),
                _ => None,
            };
            // в тексте кратчайшая запись, из которой f32 восстанавливается точно; целые стоят в словах 93, 94 и 102
            let nash = it.dal.clone().unwrap_or_default();
            nash.iter().for_each(|&w| otpechatok(&mut it.sled, w));
            let tak = nash.len() == plata.len()
                && nash.iter().zip(&plata).enumerate().all(|(i, (&w, &x))| match i {
                    93 | 94 | 102 => f64::from(w) == x,
                    _ => f32::from_bits(w) == x as f32 || (x.is_nan() && f32::from_bits(w).is_nan()),
                });
            it.konec = match cal.result() {
                _ if tak => "паспорт тот же".into(),
                Some(Err(f)) => format!("отказ {f:?}"),
                r => format!("ПАСПОРТ ДРУГОЙ ({})", if r.is_some() { "числа" } else { "не кончила" }),
            };
            if !tak {
                it.otlichiy += 1;
            }
        } else if l.starts_with("# ОТКАЗ") {
            it.konec = format!("отказ платы {}, наш {:?}", &l["# ОТКАЗ: ".len()..], cal.result().map(|r| r.err()));
        } else if l.starts_with("# конец знакомства") {
            vse.push(std::mem::take(&mut it));
            c = None;
        }
    }
    vse
}
