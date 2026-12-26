//! Паспорт заслонки: договор между калибровкой и регулятором. Калибровка пишет сюда то, что ИЗМЕРИЛА, регулятор всё остальное
//! считает сам: настроек регулятора здесь нет.
//!
//! Заслонка в вольтах: **u = J·a + (D + Dm)·v + H(p) ± F(p)**, где p место, % хода, v и a скорость и разгон, u вольты на мотор.
//! H это пружина, F трение. Всё намерено при температуре и борте калибровки, поправку на ходу учит регулятор («сила мотора» m).
//!
//! Заслонка с одной пружиной: в покое лежит на упоре «закрыто». Место покоя зовётся `lh` (от заслонок, которые в покое
//! приоткрыты, limp home), у этой оно около нуля.

use crate::chisla::{clamp, frac, pos};

/// Таблица по ходу: 41 ячейка через 2,5 %, ячейка i стоит в месте i·STEP.
pub const NB: usize = 41;
pub const STEP: f32 = 100.0 / (NB as f32 - 1.0);

/// Ячеек карты магнитов на один период.
pub const NCOG: usize = 16;

/// Значение таблицы в месте `p`: между ячейками прямая, за краями крайние.
fn interp(t: &[f32; NB], p: f32) -> f32 {
    let at = |i: usize| t.get(i).copied().unwrap_or(0.0);
    let x = (p / STEP).clamp(0.0, (NB - 1) as f32);
    let i = x as usize;
    let f = x - i as f32;
    at(i) + (at(i + 1) - at(i)) * f
}

/// Упоры, пружина, среднее трение.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Map {
    /// Коды дорожек на упорах.
    pub r1_closed: f32,
    pub r1_open: f32,
    pub r2_closed: f32,
    pub r2_open: f32,
    /// Место покоя, % хода.
    pub lh: f32,
    /// H: сколько вольт держат заслонку в месте i·STEP.
    pub hold_open: [f32; NB],
    /// F среднее у покоя, В.
    pub fric: f32,
}

impl Map {
    pub const fn blank() -> Self {
        Map { r1_closed: 0.0, r1_open: 1.0, r2_closed: 0.0, r2_open: 1.0, lh: 0.0, hold_open: [0.0; NB], fric: 0.0 }
    }

    /// Место по дорожке 1, % хода.
    pub fn pct1(&self, raw: f32) -> f32 {
        (raw - self.r1_closed) / (self.r1_open - self.r1_closed) * 100.0
    }

    /// Место по дорожке 2, % хода.
    pub fn pct2(&self, raw: f32) -> f32 {
        (raw - self.r2_closed) / (self.r2_open - self.r2_closed) * 100.0
    }

    /// H в месте `p`; за упором «закрыто» пружины нет.
    pub fn hold(&self, p: f32) -> f32 {
        if p >= self.lh { interp(&self.hold_open, p) } else { 0.0 }
    }
}

/// Динамика в вольтах.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dyn {
    /// J: инерция, В·с²/%.
    pub j: f32,
    /// D: ЭДС, В·с/%. Dm: вязкость механики, она мала.
    pub d: f32,
    pub dm: f32,
    /// Задержка от вольт до силы, мс.
    pub dead_ms: f32,
}

impl Dyn {
    pub const fn blank() -> Self {
        Dyn { j: 0.0, d: 0.0, dm: 0.0, dead_ms: 0.0 }
    }
}

/// Предупреждения калибровки, биты `Passport::warn`: заслонка рабочая, но посмотреть стоит.
pub mod warn {
    /// Падает на пружине дольше секунды.
    pub const SLOW_RETURN: u16 = 1;
    /// Инерция с двух высот не сошлась.
    pub const J_REPEAT: u16 = 2;
    /// Толчок и падение дают разную динамику.
    pub const KICK_TAU: u16 = 4;
    /// Люфт не измерен.
    pub const LASH_UNKNOWN: u16 = 8;
    /// Дорожки расходятся больше половины допуска.
    pub const SENSOR_SPLIT: u16 = 16;
    /// Пружина слабовата против трения.
    pub const LOW_MARGIN: u16 = 32;
    /// Вязкость вышла нулевой: подобрана одна инерция.
    pub const DM_BOUND: u16 = 64;
    /// Карты магнитов нет.
    pub const COG_NONE: u16 = 4096;
    /// Выбег не измерен.
    pub const COAST_NONE: u16 = 8192;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Passport {
    pub map: Map,
    /// F по местам, В; меньше нуля: данных нет, берём среднее.
    pub fric_open: [f32; NB],
    pub dynm: Dyn,
    /// Люфт, % хода; не число: не измерен.
    pub lash_pct: f32,
    /// Возврат с высоты `ret_from_pct`, мс: мост выключен; мотор закорочен. И проскок покоя, % хода.
    pub ret_off_ms: u32,
    pub ret_brake_ms: u32,
    pub ret_from_pct: f32,
    pub ret_overshoot_pct: f32,
    /// Чем прижимали к упорам «открыто» и «закрыто», В.
    pub stop_u: [f32; 2],
    /// Запас пружины над трением, доля.
    pub spring_margin: f32,
    /// Сопротивление цепи мотора, Ом: вписано, а не измерено.
    pub r_nom: f32,
    /// Борт во время калибровки, В.
    pub vbat_cal: f32,
    pub warn: u16,
    /// Магниты мотора: период, % хода (не число: карты нет); по ячейкам периода: добавка к H и добавка к F, В, без средних.
    pub cog_per: f32,
    pub cog_c: [f32; NCOG],
    pub cog_f: [f32; NCOG],
    /// Выбег: сняли трение, и заслонка едет ещё скорость × столько мс; не число: не измерен.
    pub coast_ms: f32,
}

/// Слов в паспорте.
pub const SLOV: usize = 137;

impl Passport {
    pub const fn blank() -> Self {
        Passport {
            map: Map::blank(),
            fric_open: [-1.0; NB],
            dynm: Dyn::blank(),
            lash_pct: f32::NAN,
            ret_off_ms: 0,
            ret_brake_ms: 0,
            ret_from_pct: 0.0,
            ret_overshoot_pct: 0.0,
            stop_u: [0.0; 2],
            spring_margin: 0.0,
            r_nom: 0.0,
            vbat_cal: 0.0,
            warn: 0,
            cog_per: f32::NAN,
            cog_c: [0.0; NCOG],
            cog_f: [0.0; NCOG],
            coast_ms: f32::NAN,
        }
    }

    /// H в месте `p`, В.
    pub fn hold(&self, p: f32) -> f32 {
        self.map.hold(p)
    }

    /// F в месте `p`, В: по ячейке, а где данных нет и за упором, среднее.
    pub fn fric(&self, p: f32) -> f32 {
        if p < self.map.lh {
            return self.map.fric;
        }
        fric_yach(&self.fric_open, p).unwrap_or(self.map.fric)
    }

    pub fn cog_ok(&self) -> bool {
        pos(self.cog_per)
    }

    /// Магниты в месте `p`, добавка к H, В: по кругу периода, между ячейками прямая. Середина ячейки b стоит в (b + 0,5)/16
    /// периода. Карты нет: ноль.
    pub fn cog(&self, p: f32) -> f32 {
        if !self.cog_ok() || !p.is_finite() {
            return 0.0;
        }
        let x = frac(p / self.cog_per) * NCOG as f32 - 0.5;
        let x = if x < 0.0 { x + NCOG as f32 } else { x };
        let i = (x as usize).min(NCOG - 1);
        let f = x - i as f32;
        let at = |k: usize| self.cog_c.get(k % NCOG).copied().unwrap_or(0.0);
        at(i) + (at(i + 1) - at(i)) * f
    }

    /// Все числа паспорта по порядку, словами: `f` может слово прочитать, а может подменить. Порядок один на запись и на чтение,
    /// забыть поле не даст компилятор.
    fn obhod(&mut self, f: &mut impl FnMut(&mut u32)) {
        let Passport {
            map: Map { r1_closed, r1_open, r2_closed, r2_open, lh, hold_open, fric },
            fric_open,
            dynm: Dyn { j, d, dm, dead_ms },
            lash_pct,
            ret_off_ms,
            ret_brake_ms,
            ret_from_pct,
            ret_overshoot_pct,
            stop_u: [stop_o, stop_c],
            spring_margin,
            r_nom,
            vbat_cal,
            warn,
            cog_per,
            cog_c,
            cog_f,
            coast_ms,
        } = self;
        fn x(v: &mut f32, f: &mut impl FnMut(&mut u32)) {
            let mut w = v.to_bits();
            f(&mut w);
            *v = f32::from_bits(w);
        }
        [r1_closed, r1_open, r2_closed, r2_open, lh].into_iter().for_each(|v| x(v, f));
        hold_open.iter_mut().for_each(|v| x(v, f));
        x(fric, f);
        fric_open.iter_mut().for_each(|v| x(v, f));
        [j, d, dm, dead_ms, lash_pct].into_iter().for_each(|v| x(v, f));
        f(ret_off_ms);
        f(ret_brake_ms);
        [ret_from_pct, ret_overshoot_pct, stop_o, stop_c, spring_margin, r_nom, vbat_cal].into_iter().for_each(|v| x(v, f));
        let mut w = u32::from(*warn);
        f(&mut w);
        *warn = w as u16;
        x(cog_per, f);
        cog_c.iter_mut().for_each(|v| x(v, f));
        cog_f.iter_mut().for_each(|v| x(v, f));
        x(coast_ms, f);
    }

    pub fn v_slova(&self) -> [u32; SLOV] {
        let mut o = [0; SLOV];
        let mut i = o.iter_mut();
        Passport { ..*self }.obhod(&mut |w| {
            if let Some(c) = i.next() {
                *c = *w;
            }
        });
        o
    }

    pub fn iz_slov(w: &[u32; SLOV]) -> Self {
        let (mut p, mut i) = (Passport::blank(), w.iter());
        p.obhod(&mut |c| *c = i.next().copied().unwrap_or(0));
        p
    }
}

/// F в ячейке места `p`, если там есть данные.
pub fn fric_yach(t: &[f32; NB], p: f32) -> Option<f32> {
    let i = clamp(p / STEP + 0.5, 0.0, (NB - 1) as f32) as usize;
    t.get(i).copied().filter(|f| *f >= 0.0)
}

#[cfg(test)]
mod proverki {
    use super::*;

    #[test]
    fn magnity_po_krugu() {
        let mut p = Passport::blank();
        assert_eq!(p.cog(10.0), 0.0);
        p.cog_per = 4.0;
        p.cog_c = core::array::from_fn(|b| b as f32);
        // середина ячейки 3: (3,5 / 16)·4 = 0,875 %, и ещё пять периодов
        assert!((p.cog(20.875) - 3.0).abs() < 1e-4);
        // между серединами 15 и 0, через конец периода: полпути
        assert!((p.cog(4.0 * 15.5 / 16.0 + 4.0 * 0.5 / 16.0) - 7.5).abs() < 1e-3);
    }

    #[test]
    fn trenie_yacheyka_ili_srednee() {
        let mut p = Passport::blank();
        (p.map.fric, p.map.lh) = (0.85, 0.01);
        assert_eq!(p.fric(50.0), 0.85);
        p.fric_open[20] = 1.3;
        assert_eq!(p.fric(50.0), 1.3);
        p.fric_open[0] = 2.0;
        assert_eq!(p.fric(0.0), 0.85, "за упором среднее");
        assert_eq!(p.fric(0.5), 2.0, "выше покоя ячейка");
    }

    /// Туда и обратно без потерь, и слов ровно столько, сколько обещано.
    #[test]
    fn slovami_tuda_i_obratno() {
        let w: [u32; SLOV] = core::array::from_fn(|i| if i == 102 { 4097 } else { (i as f32 * 1.25 + 0.5).to_bits() });
        assert_eq!(Passport::iz_slov(&w).v_slova(), w);
        let mut n = 0;
        Passport::blank().obhod(&mut |_| n += 1);
        assert_eq!(n, SLOV);
    }
}
