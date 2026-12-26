//! Кто ведёт заслонку в этом прогоне. Прогон на всё один: начали, такт за тактом, кончили; а ведёт либо калибровка, либо ходы,
//! либо регулятор за ручкой или за командой.

use crate::hody::Hody;
use crate::kalibrovka::Kalibrovka;
use crate::nazhim::{NCfg, Nazhim};
use crate::pasport::Passport;
use crate::ruchka::ruchka;
use crate::storozh::Otkaz;
use crate::zapis::{Zhurnal, rezhim};
use crate::{Drive, Zamer};

/// Откуда регулятор берёт, куда ехать.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cel {
    /// Ручка газа.
    Ruchka,
    /// Ступеньки: A 3 с, B 3 с, A 3 с, % хода.
    Stupenki(f32, f32),
    /// Плавно: A 1 с, к B за 3 с, B 1 с, обратно за 3 с, A 1 с.
    Plavno(f32, f32),
}

/// Ступеньки и плавный ход длятся столько, мс.
const DLINA: u32 = 9000;

impl Cel {
    /// Куда ехать на такте `k`; команда кончилась: None.
    fn takt(self, k: u32, z: &Zamer) -> Option<Result<f32, Otkaz>> {
        if self != Cel::Ruchka && k >= DLINA {
            return None;
        }
        Some(match self {
            Cel::Ruchka => ruchka(z.aps1, z.aps2),
            Cel::Stupenki(a, b) => Ok(if (3000..6000).contains(&k) { b } else { a }),
            Cel::Plavno(a, b) => Ok(match k {
                0..1000 => a,
                1000..4000 => a + (b - a) * (k - 1000) as f32 / 3000.0,
                4000..5000 => b,
                5000..8000 => b + (a - b) * (k - 5000) as f32 / 3000.0,
                _ => a,
            }),
        })
    }
}

#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug)]
pub enum Voditel {
    Kalibrovka(Kalibrovka),
    Hody(Hody),
    Reg(Nazhim, Cel, u32),
}

/// Что вышло за такт.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Takt {
    pub drive: Drive,
    /// Куда просили, % хода; калибровка ни за чем не идёт: не число.
    pub cel: f32,
    /// Прогон кончился: сам или отказом. Что нашла калибровка, спросить у неё.
    pub konec: Option<Result<(), Otkaz>>,
}

impl Voditel {
    pub fn reg(pp: Passport, cfg: NCfg, cel: Cel) -> Self {
        Voditel::Reg(Nazhim::new(pp, cfg), cel, 0)
    }

    /// Байт для кадра `H`.
    pub fn rezhim(&self) -> u8 {
        match self {
            Voditel::Kalibrovka(_) => rezhim::KALIBROVKA,
            Voditel::Hody(_) => rezhim::HODY,
            Voditel::Reg(_, Cel::Ruchka, _) => rezhim::RUKA,
            Voditel::Reg(_, Cel::Stupenki(..), _) => rezhim::STUPENKI,
            Voditel::Reg(_, Cel::Plavno(..), _) => rezhim::PLAVNO,
        }
    }

    /// Такт 1 мс: что намерили -> что делать мосту.
    pub fn takt(&mut self, z: &Zamer) -> Takt {
        let (r1, r2) = (f32::from(z.tps1), f32::from(z.tps2));
        match self {
            Voditel::Kalibrovka(c) => {
                let drive = c.takt(z);
                Takt { drive, cel: f32::NAN, konec: c.itog().map(|r| r.map(drop).map_err(|_| Otkaz::Kalibrovka)) }
            }
            Voditel::Hody(h) => {
                let cel = h.ruka();
                let drive = h.takt(r1, r2, z.vbat);
                let nakonec = |r: &Result<_, _>| if r.is_ok() { Ok(()) } else { Err(Otkaz::Kalibrovka) };
                Takt { drive, cel, konec: h.otkaz().map(Err).or(h.itog().map(nakonec)) }
            }
            Voditel::Reg(n, cel, k) => {
                let cel = match cel.takt(*k, z) {
                    Some(Ok(x)) => x,
                    Some(Err(o)) => return Takt { drive: Drive::Off, cel: f32::NAN, konec: Some(Err(o)) },
                    None => return Takt { drive: Drive::Off, cel: f32::NAN, konec: Some(Ok(())) },
                };
                *k = k.saturating_add(1);
                let drive = n.takt(cel, r1, r2, z.vbat);
                Takt { drive, cel, konec: n.otkaz().map(Err) }
            }
        }
    }

    /// Где заслонка, % хода.
    pub fn mesto(&self) -> f32 {
        match self {
            Voditel::Kalibrovka(c) => c.mesto(),
            Voditel::Hody(h) => h.mesto(),
            Voditel::Reg(n, ..) => n.mesto(),
        }
    }

    pub fn zhurnal(&self) -> Zhurnal {
        match self {
            Voditel::Kalibrovka(_) => Zhurnal::default(),
            Voditel::Hody(h) => h.zhurnal(),
            Voditel::Reg(n, ..) => n.zhurnal(),
        }
    }
}
