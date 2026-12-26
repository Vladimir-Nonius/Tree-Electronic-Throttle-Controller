//! Ручка газа: две дорожки -> куда просят, % хода заслонки.
//!
//! Рука идёт в регулятор СЫРОЙ: без фильтра и без люфта. Дрожь убирает путь (`put`), и задержка у него известна.

use crate::storozh::Otkaz;

/// Дорожка 1 на ноге, мВ: ручка отпущена и открыта до упора (замер 13.12, ручка KTM 690, делитель 9,1к/18к). Дорожка 2 вдвое выше.
const ZAKR: f32 = 335.0;
const OTKR: f32 = 1507.0;
/// Что просит отпущенная и что открытая до упора, % хода.
const OT: f32 = 5.0;
const HOD: f32 = 90.0;
/// Дорожка 1 бывает только здесь, мВ.
const OKNO: core::ops::RangeInclusive<u32> = 150..=2000;

/// Коды дорожек -> куда просят или отказ.
pub fn ruchka(aps1: u16, aps2: u16) -> Result<f32, Otkaz> {
    let mv = |k: u16| u32::from(k) * 3300 / 65_520;
    let (m1, m2) = (mv(aps1), mv(aps2));
    if !OKNO.contains(&m1) || m2.abs_diff(2 * m1) > m1 / 5 + 60 {
        return Err(Otkaz::Ruchka);
    }
    let x = ((f32::from(aps1) * 3300.0 / 65_520.0 - ZAKR) / (OTKR - ZAKR)).clamp(0.0, 1.0);
    Ok(OT + x * HOD)
}

#[cfg(test)]
mod proverki {
    use super::*;

    fn kod(mv: f32) -> u16 {
        (mv / 3300.0 * 65_520.0) as u16
    }

    #[test]
    fn kraya_i_seredina() {
        for (mv, nado) in [(335.0, 5.0), (921.0, 50.0), (1507.0, 95.0), (300.0, 5.0), (1550.0, 95.0)] {
            let x = ruchka(kod(mv), kod(2.0 * mv)).unwrap();
            assert!((x - nado).abs() < 0.02, "{mv} мВ: {x}");
        }
    }

    #[test]
    fn otkazy() {
        // обрыв первой, обрыв второй, замыкание на питание, вторая уехала
        for (a, b) in [(0.0, 1800.0), (900.0, 0.0), (3200.0, 3200.0), (900.0, 2100.0)] {
            assert_eq!(ruchka(kod(a), kod(b)), Err(Otkaz::Ruchka), "{a} и {b} мВ");
        }
    }
}
