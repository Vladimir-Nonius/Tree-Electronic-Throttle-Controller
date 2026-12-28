//! Судья: живая запись стенда проезжает через код на компьютере, и каждый такт сверяется с тем, что тогда посчитала плата.
//!
//! Модели заслонки тут нет: коды датчиков и ручки записаны, задержки моста уже внутри них. Те же входы обязаны дать те же
//! вольты бит в бит. Разошлось хоть на такт, значит, поведение изменилось.
#![allow(dead_code)]
use std::path::Path;
use tetc_core::hody::{Beda, Hody};
use tetc_core::kalibrovka::{Kalibrovka, Nastroyki};
use tetc_core::nazhim::{NCfg, Nazhim};
use tetc_core::pasport::{Passport, SLOV};
use tetc_core::voditel::{Cel, Voditel};
use tetc_core::zapis::{P_SLOV, Zhurnal, rezhim};
use tetc_core::{Drive, Most, Zamer};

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
        let mut p = Porcha {
            vid: n % 10,
            s: 0,
            dlina: 0,
            rng: 0x9e37_79b9_7f4a_7c15 ^ (n + 1).wrapping_mul(0x2545_f491_4f6c_dd1d),
            zam: None,
        };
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
        let volna = if (k / 20).is_multiple_of(2) { 1.0 } else { -1.0 };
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
    /// Паспорт, с которым ехали, и новый, если запись его дала: словами.
    pub vzyal: Option<Vec<u32>>,
    pub dal: Option<Vec<u32>>,
    /// Что велели мосту, такт за тактом.
    pub velel: Vec<Drive>,
}

impl Itog {
    fn takt(&mut self, d: Drive, zh: Option<(f32, Zhurnal)>, tak: bool) {
        if let Some((mesto, z)) = zh {
            let w = [z.put, z.put_q, z.v, mesto, z.vidit, z.om, z.u_ff, z.u_fb, z.u_q, z.u_mag, z.s, z.m];
            w.iter().for_each(|x| otpechatok(&mut self.sled, x.to_bits()));
        }
        otpechatok(&mut self.sled, d.u().to_bits());
        otpechatok(&mut self.sled, u32::from(d == Drive::Off));
        if let Some((_, z)) = zh {
            otpechatok(&mut self.sled, z.fl);
            otpechatok(&mut self.sled, z.ev);
        }
        self.velel.push(d);
        if !tak {
            self.otlichiy += 1;
            self.pervoe.get_or_insert(self.taktov);
        }
        self.taktov += 1;
    }
}

/// Строка записи, как её прислала плата: числа битами.
struct Takt {
    z: Zamer,
    cel: u32,
    u: u32,
    /// Журнал и место: put, put_q, v, место, vidit, om, u_ff, u_fb, u_q, u_mag, s, m, fl, ev.
    zh: [u32; 14],
}

/// Запись прогона: `.bin` от broker.py.
struct Zapis {
    versiya: u8,
    rezhim: u8,
    /// Из чего собран регулятор: до первой строки. Что нашла калибровка: после последней.
    p: Vec<u32>,
    p_konec: Vec<u32>,
    r: Vec<Takt>,
}

fn chitat(f: &Path) -> Result<Zapis, String> {
    let d = std::fs::read(f).map_err(|e| e.to_string())?;
    let u = |p: &[u8], i: usize| u32::from_le_bytes(p[i..i + 4].try_into().unwrap());
    let h = |p: &[u8], i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
    let (mut z, mut i) = (Zapis { versiya: 0, rezhim: 255, p: vec![], p_konec: vec![], r: vec![] }, 0);
    while i + 2 <= d.len() {
        let n = usize::from(h(&d, i));
        let Some(p) = d.get(i + 2..i + 2 + n) else { break };
        i += 2 + n;
        match p.first() {
            Some(b'H') => (z.versiya, z.rezhim) = (p[1], p[2]),
            Some(b'P') => if z.r.is_empty() { &mut z.p } else { &mut z.p_konec }.extend(p[3..].chunks(4).map(|c| u(c, 0))),
            Some(b'R') if n == 97 => {
                if u(p, 1) as usize != z.r.len() {
                    return Err(format!("потеряна строка {}: повторить нельзя", z.r.len()));
                }
                // t, to, r, x, v, th, th2, ta, om, u, uff, ufb, fin, cog, sfr, m, fl, ev
                let g = |k: usize| u(p, 25 + 4 * k);
                let (aps1, mut aps2) = (u(p, 13) as u16, h(p, 11));
                if z.versiya == 2 && aps2 == 1000 {
                    aps2 = 2 * aps1; // до вечера 23.12 тут стояла частота ШИМ, а вторую дорожку ручки не писали: она вдвое выше
                }
                let zamer = Zamer { tps1: u(p, 17) as u16, tps2: u(p, 21) as u16, aps1, aps2, vbat: 0.0, most: Most::Zdorov };
                z.r.push(Takt { z: zamer, cel: g(0), u: g(9), zh: [1, 2, 4, 5, 7, 8, 10, 11, 12, 13, 14, 15, 16, 17].map(g) });
            }
            _ => {}
        }
    }
    if z.r.is_empty() { Err("строк нет".into()) } else { Ok(z) }
}

/// Коды записи: TPS1, TPS2, APS1, APS2.
pub fn kody(f: &Path) -> Result<Vec<[u16; 4]>, String> {
    Ok(chitat(f)?.r.iter().map(|r| [r.z.tps1, r.z.tps2, r.z.aps1, r.z.aps2]).collect())
}

fn pasport(w: &[u32]) -> Result<Passport, String> {
    let w = w.get(2..2 + SLOV).ok_or("нет кадра P: повторить нельзя")?;
    Ok(Passport::iz_slov(w.try_into().unwrap()))
}

fn nastroyki(z: &Zapis) -> Result<NCfg, String> {
    Ok(match z.versiya {
        2 => NCfg { eta: f32::from_bits(z.p[2 + SLOV + 2]), ..NCfg::default() },
        _ => NCfg::iz_slov(z.p.get(2 + SLOV..P_SLOV).ok_or("короткий кадр P")?.try_into().unwrap()),
    })
}

/// Прогон глазами регулятора: из чего собран, борт и такт за тактом куда просили, % хода, и коды датчиков заслонки 1 и 2.
pub struct Vhody {
    pub pasport: Passport,
    pub nastroyki: NCfg,
    pub bort: f32,
    pub takty: Vec<[f32; 3]>,
}

pub fn vhody(f: &Path) -> Result<Vhody, String> {
    let z = chitat(f)?;
    let takty = z.r.iter().map(|r| [f32::from_bits(r.cel), r.z.tps1.into(), r.z.tps2.into()]).collect();
    Ok(Vhody { pasport: pasport(&z.p)?, nastroyki: nastroyki(&z)?, bort: f32::from_bits(z.p[1]), takty })
}

/// Прогон по записи: рука, ступеньки, ходы, а в новых записях и медленная калибровка.
pub fn progon(f: &Path, vhod: Vhod, podmena: fn(&mut NCfg)) -> Result<Itog, String> {
    let z = chitat(f)?;
    if z.rezhim == rezhim::KALIBROVKA {
        return Ok(kalibrovka_po_zapisi(&z));
    }
    let pp = pasport(&z.p)?;
    let vb = f32::from_bits(z.p[1]);
    let mut nc = nastroyki(&z)?;
    podmena(&mut nc);
    let cel = |k: usize| f32::from_bits(z.r.get(k).map_or(0, |r| r.cel));
    let (chto, mut v) = match z.rezhim {
        rezhim::HODY => ("ходы", Voditel::Hody(Hody::new(pp, nc))),
        rezhim::RUKA | rezhim::ZAPIS => ("рука", Voditel::reg(pp, nc, Cel::Ruchka)),
        rezhim::STUPENKI => ("ступеньки", Voditel::reg(pp, nc, Cel::Stupenki(cel(0), cel(3000)))),
        rezhim::PLAVNO => ("ступеньки", Voditel::reg(pp, nc, Cel::Plavno(cel(0), cel(4000)))),
        r => return Err(format!("режим {r}: этим кодом не рулили")),
    };
    let mut it = Itog { chto, vzyal: Some(pp.v_slova().to_vec()), ..Itog::default() };
    if vhod != Vhod::KakBylo {
        return Ok(isporchennyy(&z, vhod, vb, it, v));
    }
    for r in &z.r {
        let t = v.takt(&Zamer { vbat: vb, ..r.z });
        let zh = v.zhurnal();
        let nash = [zh.put, zh.put_q, zh.v, v.mesto(), zh.vidit, zh.om, zh.u_ff, zh.u_fb, zh.u_q, zh.u_mag, zh.s, zh.m]
            .map(f32::to_bits);
        let cel_ta = t.cel.to_bits() == r.cel || t.cel.is_nan() && f32::from_bits(r.cel).is_nan();
        it.takt(
            t.drive,
            Some((v.mesto(), zh)),
            cel_ta && t.drive.u().to_bits() == r.u && nash == r.zh[..12] && zh.fl == r.zh[12] && zh.ev == r.zh[13],
        );
    }
    zakonchit(&mut it, &v);
    sverit_konec(&mut it, &z.p_konec);
    Ok(it)
}

fn zakonchit(it: &mut Itog, v: &Voditel) {
    it.konec = match v {
        Voditel::Kalibrovka(c) => match c.itog() {
            Some(Ok(p)) => {
                it.dal = Some(p.v_slova().to_vec());
                "паспорт есть".into()
            }
            Some(Err(b)) => format!("отказ {b:?}"),
            None => "прервана".into(),
        },
        Voditel::Hody(h) => match h.itog() {
            Some(Ok((p, o))) => {
                it.dal = Some(p.v_slova().to_vec());
                format!("J {:.2}e-5, задержка {:.2} мс", o.itog.j * 1e5, o.itog.q_ms)
            }
            Some(Err(Beda::Otkaz(o))) => format!("не вышло: Otkaz({})", o.name()),
            Some(Err(b)) => format!("не вышло: {b:?}"),
            None => "прервано".into(),
        },
        Voditel::Reg(n, ..) => n.otkaz().map_or("ехал".into(), |f| format!("отказ {}", f.name())),
    };
}

/// Плата прислала найденный паспорт: он обязан быть тем же.
fn sverit_konec(it: &mut Itog, p: &[u32]) {
    if let Some(w) = p.get(2..2 + SLOV)
        && it.dal.as_deref() != Some(w)
    {
        it.otlichiy += 1;
        it.konec += ", ПАСПОРТ ДРУГОЙ";
    }
}

/// Порченые входы: прямо в регулятор, как их можно испортить только на бумаге (рука «не число», борт 0,05 В).
fn isporchennyy(z: &Zapis, vhod: Vhod, vb: f32, mut it: Itog, mut v: Voditel) -> Itog {
    let mut porcha = Porcha::new(vhod, z.r.len()).unwrap();
    for (k, r) in z.r.iter().enumerate() {
        let (mut a, mut b, mut t, mut vb) = (f32::from(r.z.tps1), f32::from(r.z.tps2), f32::from_bits(r.cel), vb);
        porcha.takt(k, &mut a, &mut b, &mut t, &mut vb);
        let d = match &mut v {
            Voditel::Reg(n, ..) => Nazhim::takt(n, t, a, b, vb),
            Voditel::Hody(h) => h.takt(a, b, vb),
            Voditel::Kalibrovka(_) => unreachable!(),
        };
        it.takt(d, Some((v.mesto(), v.zhurnal())), true);
    }
    zakonchit(&mut it, &v);
    it
}

fn kalibrovka_po_zapisi(z: &Zapis) -> Itog {
    let mut v = Voditel::Kalibrovka(Kalibrovka::new(Nastroyki::STEND));
    let mut it = Itog { chto: "калибровка", ..Itog::default() };
    let vb = z.p.get(1).map_or(13.2, |w| f32::from_bits(*w));
    for r in &z.r {
        let t = v.takt(&Zamer { vbat: vb, ..r.z });
        it.takt(t.drive, None, t.drive.u().to_bits() == r.u);
    }
    zakonchit(&mut it, &v);
    sverit_konec(&mut it, &z.p_konec);
    it
}

pub const R_NOM: f32 = 3.5;

/// Медленные калибровки до v0.2 плата писала текстом (brk.log): строки `c,мс,код1,код2,милливольты`, в конце паспорт.
pub fn kalibrovki(tekst: &str, vhod: Vhod, r_nom: f32) -> Vec<Itog> {
    let mut vse = vec![];
    let mut c: Option<Kalibrovka> = None;
    let mut it = Itog::default();
    let mut porcha = None;
    for l in tekst.lines() {
        if l.contains("ЗНАКОМСТВО") {
            c = Some(Kalibrovka::new(Nastroyki { r_nom, ..Nastroyki::STEND }));
            porcha = Porcha::new(vhod, 55_000);
            it = Itog { chto: "калибровка", konec: "прервана".into(), ..Itog::default() };
        }
        let Some(cal) = c.as_mut() else { continue };
        if let Some(s) = l.strip_prefix("c,") {
            let v: Vec<i64> = s.split(',').filter_map(|x| x.parse().ok()).collect();
            let &[_, r1, r2, mv] = &v[..] else { continue };
            let (mut a, mut b, mut t, mut vb) = (r1 as f32, r2 as f32, 0.0, 13.2);
            if let Some(p) = porcha.as_mut() {
                p.takt(it.taktov, &mut a, &mut b, &mut t, &mut vb);
            }
            let d = cal.takt(&Zamer { tps1: a as u16, tps2: b as u16, aps1: 0, aps2: 0, vbat: vb, most: Most::Zdorov });
            it.takt(d, None, i64::from((d.u() * 1000.0) as i32) == mv);
        } else if let Some(s) = l.strip_prefix("# ПАСПОРТ: ") {
            let plata: Vec<f64> = s.split([' ', ',', '{', '}', '[', ']', ':']).filter_map(|x| x.parse().ok()).collect();
            it.dal = match cal.itog() {
                Some(Ok(p)) => Some(p.v_slova().to_vec()),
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
            it.konec = match cal.itog() {
                _ if tak => "паспорт тот же".into(),
                Some(Err(f)) => format!("отказ {f:?}"),
                r => format!("ПАСПОРТ ДРУГОЙ ({})", if r.is_some() { "числа" } else { "не кончила" }),
            };
            if !tak {
                it.otlichiy += 1;
            }
        } else if l.starts_with("# ОТКАЗ") {
            it.konec = format!("отказ платы {}, наш {:?}", &l["# ОТКАЗ: ".len()..], cal.itog().map(|r| r.err()));
        } else if l.starts_with("# конец знакомства") {
            vse.push(std::mem::take(&mut it));
            c = None;
        }
    }
    vse
}
