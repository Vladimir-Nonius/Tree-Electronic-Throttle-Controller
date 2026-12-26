//! Датчики заслонки: две дорожки -> одно место, % хода, или отказ.
//!
//! Рулит первая дорожка, вторая проверяет. Такт против физики пропускаем и держим прошлое хорошее место. Спор дольше 3 мс решаем
//! в пользу того, кто показывает «более открыто»: регулятор станет прикрывать, а это безопасная сторона. Разошлись на 50 мс
//! или код вылез из окна: отказ.

use crate::pasport::Map;
use crate::storozh::Otkaz;

/// Полная шкала АЦП, код.
pub const FULL: f32 = 65_535.0;

/// Окно кода, доля шкалы: дальше обрыв (0 В) или замыкание на питание. Исправный датчик 0,5…4,5 В через делитель занимает
/// 10…88 % шкалы.
pub const OKNO: (f32, f32) = (0.02, 0.98);

/// Скачок за такт больше этого невозможен, % хода. Быстрее 1,83 % за такт живая заслонка не ездила ни разу.
pub const MAX_STEP: f32 = 8.0;

/// Расхождение дорожек на одном такте, с которого такт сомнителен, % хода: вдесятеро выше честной разницы дорожек.
pub const TOL_FAST: f32 = 5.0;

/// Сомнительных тактов подряд, которые пропускаем: дребезг короче до регулятора не доходит, а дольше держать старое нельзя,
/// заслонка успевает уйти.
pub const DOUBT_N: u8 = 3;

/// Медленная сверка: среднее расхождение за группу больше `TOL`, % хода, и так `GROUPS_N` групп подряд, 50 мс: отказ.
pub const TOL: f32 = 2.0;
pub const GROUP_MS: u16 = 10;
pub const GROUPS_N: u8 = 5;

/// Как получилось место на этом такте.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kak {
    /// Дорожки согласны, скачка нет: место по первой.
    Soglasny,
    /// Такт сомнительный: место прошлое хорошее.
    Propusk,
    /// Спор затянулся: место у того, кто показывает более открыто.
    Spor,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mesto {
    /// Место заслонки для регулятора, % хода.
    pub p: f32,
    pub kak: Kak,
    pub otkaz: Option<Otkaz>,
}

/// Код в окне? Записано так, чтобы «не число» тоже было не в окне.
pub fn v_okne(raw: f32) -> bool {
    raw >= OKNO.0 * FULL && raw <= OKNO.1 * FULL
}

#[derive(Clone, Copy, Debug)]
pub struct Sverka {
    good: f32,
    init: bool,
    bad: u8,
    g_n: u16,
    g_sum: f32,
    g_bad: u8,
}

impl Sverka {
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        Sverka { good: 0.0, init: false, bad: 0, g_n: 0, g_sum: 0.0, g_bad: 0 }
    }

    /// Такт: коды дорожек 1 и 2 и карта упоров -> место или отказ.
    pub fn takt(&mut self, map: &Map, raw1: f32, raw2: f32) -> Mesto {
        let (p1, p2) = (map.pct1(raw1), map.pct2(raw2));
        if !(v_okne(raw1) && v_okne(raw2)) || !p1.is_finite() || !p2.is_finite() {
            return Mesto { p: self.good, kak: Kak::Propusk, otkaz: Some(Otkaz::Obryv) };
        }
        // медленная сверка: среднее разности за группу
        let mut otkaz = None;
        self.g_sum += p1 - p2;
        self.g_n = self.g_n.saturating_add(1);
        if self.g_n >= GROUP_MS {
            let mean = self.g_sum / f32::from(self.g_n);
            self.g_bad = if mean.abs() > TOL { self.g_bad.saturating_add(1) } else { 0 };
            self.g_n = 0;
            self.g_sum = 0.0;
            if self.g_bad >= GROUPS_N {
                otkaz = Some(Otkaz::Raznoboy);
            }
        }
        // быстрая сверка и отсечка невозможного
        let jump = self.init && (p1 - self.good).abs() > MAX_STEP;
        let split = (p1 - p2).abs() > TOL_FAST;
        let kak = if !jump && !split {
            self.good = p1;
            self.bad = 0;
            Kak::Soglasny
        } else {
            self.bad = self.bad.saturating_add(1);
            if self.bad > DOUBT_N || !self.init {
                // на первом такте держать нечего: сразу «более открыто»
                self.good = p1.max(p2);
                Kak::Spor
            } else {
                Kak::Propusk
            }
        };
        self.init = true;
        Mesto { p: self.good, kak, otkaz }
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    /// Карта: обе дорожки 10 000 (закрыто) … 60 000 (открыто), 500 кодов на % хода.
    fn map() -> Map {
        Map { r1_closed: 10_000.0, r1_open: 60_000.0, r2_closed: 10_000.0, r2_open: 60_000.0, ..Map::blank() }
    }

    fn raw(p: f32) -> f32 {
        10_000.0 + 500.0 * p
    }

    #[test]
    fn soglasny_vedyot_pervaya() {
        let mut s = Sverka::new();
        for k in 0..20 {
            let p = 8.0 + 0.1 * k as f32;
            let r = s.takt(&map(), raw(p), raw(p + 0.3));
            assert_eq!((r.kak, r.otkaz), (Kak::Soglasny, None));
            assert!((r.p - p).abs() < 1e-3);
        }
    }

    #[test]
    fn korotkiy_spor_propuskaem() {
        let mut s = Sverka::new();
        for _ in 0..10 {
            s.takt(&map(), raw(8.5), raw(8.5));
        }
        for _ in 0..DOUBT_N {
            let r = s.takt(&map(), raw(8.5 - 6.8), raw(8.5));
            assert_eq!(r.kak, Kak::Propusk);
            assert!((r.p - 8.5).abs() < 1e-3);
        }
        assert_eq!(s.takt(&map(), raw(8.5), raw(8.5)).kak, Kak::Soglasny);
    }

    #[test]
    fn dolgiy_spor_verim_bolee_otkrytomu() {
        for (a, b) in [(10.0, 20.0), (20.0, 10.0)] {
            let mut s = Sverka::new();
            for _ in 0..10 {
                s.takt(&map(), raw(10.0), raw(10.0));
            }
            let mut r = s.takt(&map(), raw(a), raw(b));
            for _ in 0..DOUBT_N {
                r = s.takt(&map(), raw(a), raw(b));
            }
            assert_eq!(r.kak, Kak::Spor);
            assert!((r.p - 20.0).abs() < 1e-3, "{a}/{b}: {}", r.p);
        }
    }

    #[test]
    fn pryzhok_obeih_sperva_propusk_potom_verim() {
        let mut s = Sverka::new();
        for _ in 0..10 {
            s.takt(&map(), raw(10.0), raw(10.0));
        }
        let p = 10.0 + MAX_STEP + 1.0;
        let mut r = s.takt(&map(), raw(p), raw(p));
        assert_eq!(r.kak, Kak::Propusk);
        for _ in 0..DOUBT_N {
            r = s.takt(&map(), raw(p), raw(p));
        }
        assert_eq!(r.kak, Kak::Spor);
        assert_eq!(s.takt(&map(), raw(p + 0.2), raw(p + 0.2)).kak, Kak::Soglasny);
    }

    #[test]
    fn vne_okna_otkaz_srazu() {
        let mut s = Sverka::new();
        s.takt(&map(), raw(8.0), raw(8.0));
        for (a, b) in [(0.0, raw(8.0)), (raw(8.0), 65_535.0), (f32::NAN, raw(8.0))] {
            assert_eq!(s.takt(&map(), a, b).otkaz, Some(Otkaz::Obryv));
        }
        assert_eq!(s.takt(&map(), raw(8.0), raw(8.0)).otkaz, None);
    }

    #[test]
    fn razoshlis_na_50_ms() {
        // 3 % врозь: быстрая сверка молчит, медленная отказывает на 50-м такте, не раньше
        let mut s = Sverka::new();
        for k in 1..=50u32 {
            let r = s.takt(&map(), raw(20.0), raw(23.0));
            assert_eq!(r.kak, Kak::Soglasny);
            assert_eq!(r.otkaz, (k == 50).then_some(Otkaz::Raznoboy), "такт {k}");
        }
        // 40 мс врозь, потом согласны: отказа нет
        let mut s = Sverka::new();
        for k in 0..200 {
            let d = if k < 40 { 3.0 } else { 0.0 };
            assert_eq!(s.takt(&map(), raw(20.0), raw(20.0 + d)).otkaz, None);
        }
    }
}
