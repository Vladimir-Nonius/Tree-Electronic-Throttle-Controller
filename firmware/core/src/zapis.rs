//! Запись: такт глазами того, кто вёл, и кадры, которыми плата шлёт его компьютеру. Раскладка: `firmware/bench/docs/potok.md`.
//!
//! Плата шлёт свои числа как есть, биты в биты, поэтому любой прогон можно повторить на компьютере и сверить каждый такт
//! (`tests/zhivye.rs`). Прогон: `H` начало, `P` из чего собран регулятор, `R` на каждый такт, `P` что нашла калибровка, `E` конец.

use crate::nazhim::NCfg;
use crate::pasport::{Passport, SLOV};

/// Что происходило в этом такте, биты `Zhurnal::ev`. Старые записи читаются теми же битами.
pub mod ev {
    /// Стукнул.
    pub const STUKNUL: u32 = 1 << 11;
    /// Стучит, а она не идёт: пауза.
    pub const NE_IDYOT: u32 = 1 << 18;
    /// Отказ, мост выключен.
    pub const OTKAZ: u32 = 1 << 25;
}

/// Чем занят регулятор, биты `Zhurnal::fl`.
pub mod fl {
    pub const STOIM: u32 = 1 << 0 | 1 << 15;
    pub const EDEM: u32 = 1 << 1;
    /// Идёт стук.
    pub const STUK: u32 = 1 << 7;
    /// Нажим копится вверх, вниз.
    pub const ZHMYOM_VVERH: u32 = 1 << 9;
    pub const ZHMYOM_VNIZ: u32 = 1 << 10;
    /// Лежим на упоре «закрыто», держать нечего.
    pub const NA_UPORE: u32 = 1 << 14;
    /// Вольты упёрлись в предел.
    pub const OBREZAN: u32 = 1 << 18;
}

/// Такт глазами регулятора. В скобках столбец `tools/potok.py`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Zhurnal {
    /// Путь сейчас, % хода (to). Он же задержку мотора назад, с ним и сравниваем заслонку (r, x), и его скорость, %/с (v).
    pub put: f32,
    pub put_q: f32,
    pub v: f32,
    /// Где заслонка, если верить ошибке после выдержки (ta); её скорость, %/с (om).
    pub vidit: f32,
    pub om: f32,
    /// Вольты по частям: подача (uff), связь (ufb), накопленный нажим (fin), магниты (cog).
    pub u_ff: f32,
    pub u_fb: f32,
    pub u_q: f32,
    pub u_mag: f32,
    /// Доля трения s (sfr); сила мотора (m).
    pub s: f32,
    pub m: f32,
    pub fl: u32,
    pub ev: u32,
}

/// Строка такта: `R` и 96 байт.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stroka {
    /// Такт прогона; строк потеряно перед этой; мкс на замер и на счёт.
    pub n: u32,
    pub lost: u16,
    pub t_zamer: u16,
    pub t_schet: u16,
    /// Коды: ручка 1 и 2, датчики 1 и 2.
    pub aps1: u16,
    pub aps2: u16,
    pub tps1: u16,
    pub tps2: u16,
    /// Куда просят; где заслонка по сверке и по одной второй дорожке, % хода; поданные вольты.
    pub cel: f32,
    pub mesto: f32,
    pub mesto2: f32,
    pub u: f32,
    pub zh: Zhurnal,
}

/// Кто вёл прогон: байт кадра `H`.
pub mod rezhim {
    pub const RUKA: u8 = 11;
    pub const STUPENKI: u8 = 12;
    pub const PLAVNO: u8 = 13;
    pub const HODY: u8 = 14;
    pub const KALIBROVKA: u8 = 15;
    /// Ручку крутит запись живой руки.
    pub const ZAPIS: u8 = 16;
}

/// Чем кончилось: байт кадра `E`.
pub mod konec {
    pub const GOTOVO: u8 = 0;
    pub const KNOPKA: u8 = 1;
    pub const KLAVISHA: u8 = 2;
    pub const RUCHKA: u8 = 3;
    pub const OTKAZ: u8 = 4;
}

/// Версия раскладки: 2 была у v0.1. В 3-й за паспортом едут настройки нового регулятора, а паспорт бывает и в конце прогона.
pub const VERSIYA: u8 = 3;

/// Слов в кадре `P` целиком: версия, борт, паспорт, настройки. Едет частями, чтобы влезать в кадр.
pub const P_SLOV: usize = 2 + SLOV + NCfg::SLOV;
pub const P_CHAST: usize = 23;
pub const P_CHASTEY: u8 = P_SLOV.div_ceil(P_CHAST) as u8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kadr {
    Nachalo { kto: u8 },
    Slova { chast: u8, n: u8, w: [u32; P_CHAST] },
    Takt(Stroka),
    Konec { chem: u8, strok: u32, poteryano: u32 },
}

/// Из чего собран регулятор: части кадра `P` по порядку.
pub fn slova(vbat: f32, p: &Passport, c: &NCfg) -> impl Iterator<Item = Kadr> {
    let mut w = [0u32; P_SLOV];
    let vse = [u32::from(VERSIYA), vbat.to_bits()].into_iter().chain(p.v_slova()).chain(c.v_slova());
    w.iter_mut().zip(vse).for_each(|(a, b)| *a = b);
    (0..P_CHASTEY).map(move |k| {
        let mut o = [0u32; P_CHAST];
        let kusok = w.chunks(P_CHAST).nth(usize::from(k)).unwrap_or(&[]);
        o.iter_mut().zip(kusok).for_each(|(a, b)| *a = *b);
        Kadr::Slova { chast: k, n: kusok.len() as u8, w: o }
    })
}

/// Наибольший кадр на проводе: ноль, код COBS, 97 байт строки, 2 байта CRC, ноль; с запасом.
pub const KADR_MAX: usize = 104;

/// Буфер, в который складываем байты; не влезло, `n` всё равно растёт, и такой кадр не уйдёт.
struct Bayty {
    b: [u8; KADR_MAX],
    n: usize,
}

impl Bayty {
    fn put(&mut self, s: &[u8]) {
        if let Some(d) = self.b.get_mut(self.n..self.n + s.len()) {
            d.copy_from_slice(s);
        }
        self.n += s.len();
    }

    fn vse(&self) -> &[u8] {
        self.b.get(..self.n).unwrap_or(&[])
    }
}

impl Kadr {
    /// Байты кадра, как их видит компьютер: буква и числа младшим байтом вперёд.
    fn bayty(&self) -> Bayty {
        let mut o = Bayty { b: [0; KADR_MAX], n: 0 };
        match *self {
            Kadr::Nachalo { kto } => o.put(&[b'H', VERSIYA, kto]),
            Kadr::Slova { chast, n, w } => {
                o.put(&[b'P', chast, P_CHASTEY]);
                w.iter().take(usize::from(n)).for_each(|x| o.put(&x.to_le_bytes()));
            }
            Kadr::Konec { chem, strok, poteryano } => {
                o.put(&[b'E', chem]);
                o.put(&strok.to_le_bytes());
                o.put(&poteryano.to_le_bytes());
            }
            Kadr::Takt(r) => {
                let z = r.zh;
                o.put(b"R");
                o.put(&r.n.to_le_bytes());
                [r.lost, r.t_zamer, r.t_schet, r.aps2].iter().for_each(|x| o.put(&x.to_le_bytes()));
                [r.aps1, r.tps1, r.tps2].iter().for_each(|x| o.put(&u32::from(*x).to_le_bytes()));
                [
                    r.cel, z.put, z.put_q, z.put_q, z.v, r.mesto, r.mesto2, z.vidit, z.om, r.u, z.u_ff, z.u_fb, z.u_q, z.u_mag,
                    z.s, z.m,
                ]
                .iter()
                .for_each(|x| o.put(&x.to_le_bytes()));
                o.put(&z.fl.to_le_bytes());
                o.put(&z.ev.to_le_bytes());
            }
        }
        o
    }

    /// Кадр на провод: ноль, COBS(байты и CRC-16), ноль. Внутри нулей нет, поэтому кадры не путаются с текстом. -> длина; 0: не
    /// влез.
    pub fn na_provod(&self, out: &mut [u8]) -> usize {
        let mut o = self.bayty();
        let crc = crc16(o.vse());
        o.put(&crc.to_be_bytes());
        cobs(o.vse(), out)
    }
}

/// CRC-16/CCITT-FALSE; на компьютере `binascii.crc_hqx(данные, 0xFFFF)`.
fn crc16(d: &[u8]) -> u16 {
    d.iter().fold(0xFFFF, |c, &b| (c << 8) ^ CRC_T.get(usize::from((c >> 8) as u8 ^ b)).copied().unwrap_or(0))
}

const CRC_T: [u16; 256] = {
    let mut t = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = (i as u16) << 8;
        let mut k = 0;
        while k < 8 {
            c = if c & 0x8000 != 0 { (c << 1) ^ 0x1021 } else { c << 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
};

/// COBS с нулями по краям; кадры короче 254 байт, поэтому длинных кусков не бывает. -> длина; 0: не влез.
fn cobs(src: &[u8], out: &mut [u8]) -> usize {
    let n = src.len() + 3;
    let Some(o) = out.get_mut(..n).filter(|_| (1..254).contains(&src.len())) else { return 0 };
    o.fill(0);
    let (mut kod, mut dlina) = (1, 1u8);
    for (i, &b) in src.iter().enumerate() {
        if b == 0 {
            if let Some(c) = o.get_mut(kod) {
                *c = dlina;
            }
            (kod, dlina) = (i + 2, 1);
        } else {
            if let Some(c) = o.get_mut(i + 2) {
                *c = b;
            }
            dlina += 1;
        }
    }
    if let Some(c) = o.get_mut(kod) {
        *c = dlina;
    }
    n
}

#[cfg(test)]
mod proverki {
    use super::*;

    fn razobrat(o: &[u8]) -> Vec<u8> {
        assert!(o[0] == 0 && o[o.len() - 1] == 0 && !o[1..o.len() - 1].contains(&0), "нули только по краям: {o:?}");
        let (mut i, mut d) = (1, vec![]);
        while i < o.len() - 1 {
            let n = usize::from(o[i]);
            d.extend(&o[i + 1..i + n]);
            i += n;
            if i < o.len() - 1 {
                d.push(0);
            }
        }
        d
    }

    #[test]
    fn crc_kak_u_vseh() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn na_provod_i_obratno() {
        let s = Stroka {
            n: 256,
            tps1: 17_876,
            u: -1.5,
            cel: 0.0,
            zh: Zhurnal { m: 1.0, ev: ev::OTKAZ, ..Zhurnal::default() },
            ..Stroka::default()
        };
        let mut kadry = vec![Kadr::Nachalo { kto: 0 }, Kadr::Takt(s), Kadr::Konec { chem: 0, strok: 9000, poteryano: 0 }];
        kadry.extend(slova(13.2, &Passport::blank(), &NCfg::default()));
        for k in kadry {
            let mut o = [0xAA; KADR_MAX];
            let n = k.na_provod(&mut o);
            let d = razobrat(&o[..n]);
            let (telo, crc) = d.split_at(d.len() - 2);
            assert_eq!(telo, k.bayty().vse());
            assert_eq!(crc, crc16(telo).to_be_bytes());
        }
        assert_eq!(Kadr::Takt(s).bayty().n, 97, "строка такта для tools/potok.py");
    }
}
