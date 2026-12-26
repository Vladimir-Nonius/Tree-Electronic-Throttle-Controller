//! Шаг 2. Упоры: карта датчиков.

use super::{Beda, Kalibrovka, Kolco, PACE, PACE_LOOP, PEREEZD, Ph, RAZNOBOY, st};
use crate::Drive;
use crate::chisla::{clamp, sgn};
use crate::datchiki::FULL;

/// Подъезд к упору, %/с.
pub const K_UPORU: f32 = 20.0;
/// Место усредняем блоками, мс; «стоит»: соседние блоки отличаются меньше, %; столько блоков подряд.
const STOP_BLK_MS: u32 = 50;
const STOP_STILL: f32 = 0.1;
const STOP_SETTLED_N: u8 = 2;
/// Проверка: прижать во столько раз сильнее на столько мс. Сдвинулась больше, %: не упор, ищем дальше, не больше стольких раз.
const STOP_TEST_K: f32 = 1.15;
const STOP_TEST_MS: u32 = 100;
const STOP_TEST_MOVE: f32 = 0.15;
const STOP_TRIES: u8 = 5;
/// Дольше не ищем, мс.
const STOP_MAX_MS: u32 = 20_000;
/// Покой не дальше этого от места, откуда вниз не поехала, % хода: иначе это не упор.
const LH_STOP_PCT: f32 = 1.5;

#[derive(Clone, Copy, Debug)]
pub struct UporySt {
    /// Ищем «открыто» (иначе «закрыто»).
    pub open: bool,
    /// Блок 50 мс: сумма положения, кодов 1 и 2, число тактов.
    pub blk: (f32, f32, f32, u32),
    /// Среднее прошлого блока, %; блоков «стоит» подряд; повторов проверки +15 %.
    pub prev: f32,
    pub settled: u8,
    pub tries: u8,
    /// Положение, где упор признан до проверки, %; напряжение проверки (+15 %), В.
    pub at: f32,
    pub u_test: f32,
    /// Коды датчиков и положение на упоре «открыто».
    pub open_codes: (f32, f32),
    pub p_open: f32,
}

impl UporySt {
    pub const fn new() -> Self {
        UporySt {
            open: true,
            blk: (0.0, 0.0, 0.0, 0),
            prev: f32::NAN,
            settled: 0,
            tries: 0,
            at: 0.0,
            u_test: 0.0,
            open_codes: (0.0, 0.0),
            p_open: 0.0,
        }
    }
}

impl Kalibrovka {
    pub(super) fn upory(&mut self, p: f32, r1: f32, r2: f32, lim: f32) -> Drive {
        let dir = if self.upory.open { 1.0 } else { -1.0 };
        // «закрыто» там, где заслонку держит сама пружина: мотором в упор не давим. 600 мс на возврат и отскок, потом среднее
        // за 100 мс
        if !self.upory.open && self.na_upore {
            self.k += 1;
            if self.k > 600 {
                self.upory.blk.0 += p;
                self.upory.blk.1 += r1;
                self.upory.blk.2 += r2;
                self.upory.blk.3 += 1;
            }
            if self.k < 700 {
                return Drive::Off;
            }
            let n = self.upory.blk.3.max(1) as f32;
            let (m, c1, c2) = (self.upory.blk.0 / n, self.upory.blk.1 / n, self.upory.blk.2 / n);
            self.upory.blk = (0.0, 0.0, 0.0, 0);
            if m.abs() > LH_STOP_PCT {
                // не вернулась туда, откуда вниз не ехала: это был не упор
                return self.fail(Beda::NoMotion { up: false });
            }
            self.upory.at = m;
            self.rep.stop_u[1] = 0.0;
            return self.finish_map(c1, c2);
        }
        if self.sub == st::STOP_SEEK {
            let rate = if !self.upory.open && p > 0.25 * self.upory.p_open { PEREEZD } else { K_UPORU };
            // далеко от покоя вольты растут плавно: ускоренный интеграл у упора за 150 мс добегал до предела. И задание не отстаёт
            // от заслонки: иначе напор спадёт, она встанет на трении посреди хода, и «упор» найдётся на 2–3 % раньше настоящего
            let far_now = if self.upory.open { p > 20.0 } else { p < -1.0 };
            if far_now && !self.reg.fresh && (p - self.reg.target) * dir > 0.0 {
                self.reg.target = p;
            }
            // вниз мотором ищет только заслонка, у которой покой выше упора (наша так не ходит): напор не больше 1,25 трогания
            // вниз, а упор признаём от 1,1: меньшим напором её на трении и не сдвинуть
            let (pace, boost) = if !far_now {
                (PACE, true)
            } else if self.upory.open {
                (PACE_LOOP, false)
            } else {
                (PACE, true)
            };
            let (mut u, _, _) = self.track(dir * 1000.0, rate, p, lim, pace, boost);
            let push_max = 1.25 * self.rep.u_dn.abs();
            if far_now && !self.upory.open && u.abs() > push_max {
                u = push_max * sgn(u);
                self.reg.integ = clamp(self.reg.integ, -push_max, push_max);
            }
            let pushed = self.upory.open || u.abs() >= 1.1 * self.rep.u_dn.abs();
            self.upory.blk.0 += p;
            self.upory.blk.1 += r1;
            self.upory.blk.2 += r2;
            self.upory.blk.3 += 1;
            if self.upory.blk.3 >= STOP_BLK_MS {
                let m = self.upory.blk.0 / STOP_BLK_MS as f32;
                // у покоя она стоит просто потому, что вольты ещё не набрались: упор только вдали от него
                let far = if self.upory.open { m > 20.0 } else { m < -1.0 };
                let still = (m - self.upory.prev).abs() < STOP_STILL;
                self.upory.settled = if far && still && pushed { self.upory.settled.saturating_add(1) } else { 0 };
                self.upory.prev = m;
                self.upory.blk = (0.0, 0.0, 0.0, 0);
                if self.upory.settled >= STOP_SETTLED_N {
                    // прижать сильнее. Упёрлись в предел вольт, проверить нечем: мотор не дожимает, а равновесие с пружиной от упора
                    // не отличить
                    let u_test = (STOP_TEST_K * u.abs()).min(lim);
                    if u_test < 1.05 * u.abs() {
                        return self.fail(Beda::StopNotSettled { open: self.upory.open });
                    }
                    self.upory.at = m;
                    self.upory.u_test = u_test * sgn(u);
                    self.sub = st::STOP_TEST;
                    self.k = 0;
                    return Drive::Volts(self.upory.u_test);
                }
            }
            if self.t > STOP_MAX_MS {
                return self.fail(Beda::NoMotion { up: self.upory.open });
            }
            return Drive::Volts(u);
        }
        // прижали: на упоре показание не сдвинется
        self.k += 1;
        if self.k > STOP_TEST_MS - STOP_BLK_MS {
            self.upory.blk.0 += p;
            self.upory.blk.1 += r1;
            self.upory.blk.2 += r2;
            self.upory.blk.3 += 1;
        }
        if self.k < STOP_TEST_MS {
            return Drive::Volts(self.upory.u_test);
        }
        let n = self.upory.blk.3.max(1) as f32;
        let (m, c1, c2) = (self.upory.blk.0 / n, self.upory.blk.1 / n, self.upory.blk.2 / n);
        self.upory.blk = (0.0, 0.0, 0.0, 0);
        self.upory.settled = 0;
        self.upory.prev = f32::NAN;
        if (m - self.upory.at).abs() > STOP_TEST_MOVE {
            self.upory.tries = self.upory.tries.saturating_add(1);
            if self.upory.tries > STOP_TRIES {
                return self.fail(Beda::StopNotSettled { open: self.upory.open });
            }
            self.sub = st::STOP_SEEK;
            return Drive::Volts(self.upory.u_test);
        }
        self.upory.tries = 0;
        self.reg.integ = 0.0;
        if self.upory.open {
            self.rep.stop_u[0] = self.upory.u_test;
            self.upory.open_codes = (c1, c2);
            self.upory.p_open = m;
            self.upory.open = false;
            self.go(Ph::Upory);
            return Drive::Volts(0.0);
        }
        self.rep.stop_u[1] = self.upory.u_test;
        self.finish_map(c1, c2)
    }

    /// Оба упора есть: карта датчиков, проверки, дальше петля.
    fn finish_map(&mut self, c1: f32, c2: f32) -> Drive {
        let (o1, o2) = self.upory.open_codes;
        if (o1 - c1).abs() < 0.3 * FULL || (o2 - c2).abs() < 0.3 * FULL {
            return self.fail(Beda::TravelShort);
        }
        let w = self.cfg.window_v;
        if (self.volts(c1) - self.cfg.tps1_closed_v).abs() > w {
            return self.fail(Beda::SensorWindow { which: 1 });
        }
        if (self.volts(c2) - self.cfg.tps2_closed_v).abs() > w {
            return self.fail(Beda::SensorWindow { which: 2 });
        }
        self.map.r1_closed = c1;
        self.map.r1_open = o1;
        self.map.r2_closed = c2;
        self.map.r2_open = o2;
        self.map.lh = self.map.pct1(self.lh1);
        // у встречных дорожек постоянна сумма, у параллельных разность
        let (v1c, v1o, v2c, v2o) = (self.volts(c1), self.volts(o1), self.volts(c2), self.volts(o2));
        self.rep.law_v = if self.dir1 * self.dir2 < 0.0 { (v1o + v2o) - (v1c + v2c) } else { (v2o - v1o) - (v2c - v1c) };
        self.rep.split_lh = self.map.lh - self.map.pct2(self.lh2);
        self.split = self.rep.split_lh;
        if self.rep.split_lh.abs() > RAZNOBOY {
            return self.fail(Beda::SensorMismatch { at: clamp(self.map.lh, 0.0, 100.0) as u8 });
        }
        self.rep.noise_pct = self.rep.noise[0] / (o1 - c1).abs().max(1.0) * 100.0;
        self.mapped = true;
        self.ring = Kolco::new();
        self.go(Ph::Petlya);
        Drive::Volts(0.0)
    }
}

#[cfg(test)]
mod proverki {
    use super::*;
    use crate::kalibrovka::Nastroyki;
    use crate::pasport::Passport;
    use crate::{Most, Zamer};

    /// Заслонка в вольтах для фазы «упор открыто» в черновой шкале (% от LH): пружина H(x) = h0 + k·x, сухое трение
    /// F, упор в `top`; j·a + c·v = u − H − трение.
    struct StopToy {
        x: f32,
        v: f32,
        h0: f32,
        k: f32,
        f: f32,
        top: f32,
    }

    impl StopToy {
        fn run(&mut self, d: Drive) {
            let u = match d {
                Drive::Volts(u) => u,
                Drive::Off => 0.0,
            };
            let (j, c) = (1.2e-4, 6e-3);
            for _ in 0..10 {
                let drive = u - (self.h0 + self.k * self.x) - c * self.v;
                if self.v.abs() < 0.5 && drive.abs() <= self.f {
                    self.v = 0.0;
                    continue;
                }
                let fr = if self.v.abs() >= 0.5 { self.f * sgn(self.v) } else { self.f * sgn(drive) };
                self.v += (drive - fr) / j * 1e-4;
                self.x += self.v * 1e-4;
                if self.x >= self.top {
                    (self.x, self.v) = (self.top, self.v.min(0.0));
                }
                if self.x < 0.0 {
                    (self.x, self.v) = (0.0, self.v.max(0.0));
                }
            }
        }
    }

    /// Знакомство с фазы «упор открыто» (черновая шкала, LH = 0) до признания упора или отказа; потолок — `u_frac`·13.5.
    fn stop_phase(toy: &mut StopToy, u_frac: f32) -> (Option<Result<Passport, Beda>>, &'static str, f32) {
        let cfg = Nastroyki { u_frac, ..Nastroyki::default() };
        let mut c = Kalibrovka::new(cfg);
        c.ph = Ph::Upory;
        c.upory.open = true;
        (c.lh1, c.lh2, c.dir1, c.dir2) = (6000.0, 6000.0, 1.0, 1.0);
        let span = cfg.span_v * cfg.kdiv / cfg.vref * FULL;
        (c.span1, c.span2) = (span, span);
        c.rep.u_up = toy.h0 + toy.f;
        c.rep.u_dn = -(toy.h0 + toy.f);
        let s = 0.5 * (c.rep.u_up - c.rep.u_dn);
        (c.reg.kp, c.reg.ki, c.reg.kd) = (s / 8.0, 0.5 * s, 0.012 * s / 8.0);
        for _ in 0..25_000 {
            let raw = (6000.0 + toy.x / 100.0 * span) as u16;
            let d = c.takt(&Zamer { tps1: raw, tps2: raw, aps1: 0, aps2: 0, vbat: 13.5, most: Most::Zdorov });
            if c.itog().is_some() || c.phase() != "упор открыто" {
                return (c.itog(), c.phase(), c.rep.stop_u[0]);
            }
            toy.run(d);
        }
        (c.itog(), c.phase(), c.rep.stop_u[0])
    }

    /// Настоящий упор, до которого нужно 3.68 В: при потолке 0.3·13.5 = 4.05 В проверить «+15 %» нечем — отказ
    /// StopNotSettled (отрицательный: «упора» посреди хода не бывает); при потолке 0.75·13.5 (норма беты, но не выше
    /// i_lim·r_nom + u_extra = 9.7 В) — упор признан. Равновесие с пружиной посреди хода (мотор не дожимает) — отказ
    /// при любом потолке (stop_down удалён: «−15 %» его не отличал при трении больше ~0.08·H).
    #[test]
    fn upor_ne_putat_s_ravnovesiem() {
        let real = || StopToy { x: 0.0, v: 0.0, h0: 2.0, k: 0.012, f: 0.6, top: 90.0 };
        let (r, _, _) = stop_phase(&mut real(), 0.3);
        assert!(matches!(r, Some(Err(Beda::StopNotSettled { open: true }))), "{r:?}");
        let mut t = real();
        let (r, ph, _) = stop_phase(&mut t, 0.75);
        assert!(r.is_none() && ph == "упор закрыто", "{r:?} {ph}");
        assert!((t.x - 90.0).abs() < 1e-3);
        // сильная пружина: потолок 0.3·13.5 держит равновесие на (4.05 − 0.05 − 3.0)/0.02 = 50 % — не упор
        let mut t = StopToy { x: 0.0, v: 0.0, h0: 3.0, k: 0.02, f: 0.05, top: 90.0 };
        let (r, _, _) = stop_phase(&mut t, 0.3);
        assert!(matches!(r, Some(Err(Beda::StopNotSettled { open: true }))), "{r:?}");
        assert!(t.x < 80.0, "заслонка не доходила до упора: {}", t.x);
    }
}
