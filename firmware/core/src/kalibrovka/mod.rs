//! Медленная калибровка, «знакомство»: ~70 с, учит заслонку с нуля и выдаёт паспорт. Дальше её числа уточняют быстрые ходы (`hody`).
//!
//! Знает только коды двух датчиков, борт и диагноз моста; тока не знает. Шаги идут по порядку, файл на шаг:
//!
//! | шаг | что делает | что узнаёт |
//! |---|---|---|
//! | `pokoy` | мост выключен, 0,3 с; потом вольты растут до первого сдвига | коды покоя, шум, та ли полярность |
//! | `upory` | доехать до «открыто», прижать на 15 % сильнее: не сдвинулась, значит, упор. «Закрыто» там, куда вернёт пружина | карта датчиков |
//! | `petlya` | 1 -> 97 -> 1 % на 10 %/с | середина ветвей: пружина H, полуширина: трение F |
//! | `vozvraty` | бросить с 84 и 60 % с выключенным мостом, с 84 % с закороченным мотором | J, D, Dm, начерно |
//! | `vybeg` | сорвать и снять силу, шесть раз | сколько едет накатом |
//! | `tolchok` | толкнуть с 30 % | задержка, начерно |
//! | `lyuft` | коротко толкнуть с покоя | люфт редуктора |
//! | `otpuskanie` | постоять 2 с на 2,5 и 8 %, плавно отпустить | с каким запасом пружина сильнее трения. Безопасность |
//! | `magnity` | стоя, по записи петли | карта магнитов мотора |
//!
//! Любой отказ и конец: мост выключен. Напряжение не выше доли борта и предела тока. Тяжёлый счёт идёт по куску за такт, пока мост
//! отдыхает: такт не растягивается.

mod lyuft;
mod magnity;
mod otpuskanie;
mod petlya;
mod pokoy;
mod tolchok;
mod upory;
mod vozvraty;
mod vybeg;

use crate::chisla::{clamp, sgn};
use crate::datchiki::{FULL, v_okne};
use crate::pasport::{Dyn, Map, Passport, fric_yach, warn};
use crate::{DT, Drive, Most, Zamer};
pub use lyuft::LashWhy;
use lyuft::LyuftSt;
pub use magnity::CogWhy;
use magnity::{Kopilka, MagnitySt};
use otpuskanie::OtpuskanieSt;
use petlya::PetlyaSt;
use pokoy::PokoySt;
use tolchok::TolchokSt;
use upory::UporySt;
use vozvraty::VozvratySt;
use vybeg::{COAST_N, VybegSt};

/// Полоса у покоя, где петлю не пишем, % хода.
const U_POKOYA: f32 = 1.5;
/// Дорожки разошлись больше, % хода: отказ.
const RAZNOBOY: f32 = 4.0;
/// Дольше калибровка не идёт, мс.
const T_MAX_MS: u32 = 120_000;
/// Переезды между опытами, %/с.
const PEREEZD: f32 = 40.0;
/// Столько падать на пружине с выключенным мостом много, мс: предупредить; отказать.
const PADAET_MS: (u32, u32) = (1000, 3000);

/// Задание ждёт заслонку, если она отстала больше, % хода: в переездах; в петле (там меньше, чтобы после срыва она не проскочила
/// ячейки у покоя, где их и так мало).
const PACE: f32 = 3.0;
const PACE_LOOP: f32 = 1.0;

/// Чем эта заслонка и этот стенд отличаются от других. Остальное калибровка меряет сама.
#[derive(Clone, Copy, Debug)]
pub struct Nastroyki {
    /// Сопротивление цепи мотора, Ом: идёт в паспорт и в предел вольт.
    pub r_nom: f32,
    /// Не толкать сильнее стольких ампер; запас к i_lim·r_nom, В, на горячую обмотку; и не выше этой доли борта.
    pub i_lim: f32,
    pub u_extra: f32,
    pub u_frac: f32,
    /// Делитель датчика и опора АЦП, В.
    pub kdiv: f32,
    pub vref: f32,
    /// Датчики на упоре «закрыто», В, и допуск. По ним же видно, в какую сторону датчик растёт.
    pub tps1_closed_v: f32,
    pub tps2_closed_v: f32,
    pub window_v: f32,
    /// Размах датчика на весь ход, В: только черновая шкала до упоров, ошибка на четверть не мешает.
    pub span_v: f32,
}

impl Default for Nastroyki {
    /// Стенд: заслонка Keihin от KTM 690, мост TA6586, датчики через делитель 9,1к/18к, АЦП от 3,3 В (замеры 9–13.12).
    fn default() -> Self {
        Nastroyki {
            r_nom: 3.5,
            i_lim: 3.75,
            u_extra: 1.0,
            u_frac: 0.76,
            kdiv: 0.664,
            vref: 3.3,
            tps1_closed_v: 1.35,
            tps2_closed_v: 0.45,
            window_v: 0.3,
            span_v: 2.87,
        }
    }
}

/// Что именно не так.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Beda {
    /// Датчик 1 или 2 у края шкалы: обрыв или замыкание.
    SensorRange {
        which: u8,
    },
    /// Датчик в покое не там, где должен быть.
    SensorWindow {
        which: u8,
    },
    /// Датчик шумит.
    SensorNoise {
        which: u8,
    },
    /// Дорожки разошлись или едут не вместе; место, %.
    SensorMismatch {
        at: u8,
    },
    VbatLow,
    /// Мост говорит: перегруз; мотор не подключён.
    MotorShort,
    MotorOpen,
    /// Толкнули вверх, поехала вниз: поменять провода мотора.
    Polarity,
    /// Не трогается или не доезжает; `up`: вверх.
    NoMotion {
        up: bool,
    },
    /// Упор не устоялся: мотор не дожимает или показание ползёт.
    StopNotSettled {
        open: bool,
    },
    /// Датчик почти не меняется на весь ход.
    TravelShort,
    /// `true`: петля не дала данных; `false`: покой высоко, у заслонки две пружины (limp home), она не для этой калибровки.
    SweepNoData {
        open: bool,
    },
    /// Пружина не вернула с этой высоты, %.
    ReturnSlow {
        from: u8,
    },
    /// Динамика не сошлась: 1 инерция, 2 ЭДС, 3 задержка.
    DynNoFit {
        what: u8,
    },
    /// Пружина слаба против трения; точка 0 или 1.
    SpringMargin {
        at: u8,
    },
    /// Отпустили, а на упор не вернулась.
    SpringReturn {
        at: u8,
    },
    Timeout,
}

/// Отчёт для человека; регулятору не нужен.
#[derive(Clone, Copy, Debug)]
pub struct Otchet {
    /// Шум датчиков в покое, СКО: коды; первого в % хода.
    pub noise: [f32; 2],
    pub noise_pct: f32,
    /// Вольты трогания у покоя, вверх и вниз (вниз не едет: записано «минус вверх»).
    pub u_up: f32,
    pub u_dn: f32,
    /// Вольты, на которых признали упоры «открыто» и «закрыто».
    pub stop_u: [f32; 2],
    /// Закон двух дорожек между упорами, В: у встречных сумма, у параллельных разность.
    pub law_v: f32,
    /// Расхождение дорожек, % хода: в покое; наибольшее.
    pub split_lh: f32,
    pub split_max: f32,
    /// Точек петли вверх и вниз.
    pub loop_pts: [u32; 2],
    /// F у покоя до вычета скоростной добавки, В, и скорость, на которой мерили, %/с.
    pub f_ret_raw: f32,
    pub v_ret: f32,
    /// Инерция со второй высоты; её возврат, мс; СКО подобранной кривой возврата, % хода; вязкость вышла нулевой.
    pub j_mid: f32,
    pub ret_mid_ms: u32,
    pub rms_off: f32,
    pub dm_bound: bool,
    /// Собственное время мотора по толчку и по возвратам, мс.
    pub tau_kick: f32,
    pub tau_ret: f32,
    /// Люфт: чем кончилось, вольты, через сколько тронулась, попыток.
    pub lash_why: LashWhy,
    pub lash_u: f32,
    pub lash_td_ms: u32,
    pub lash_tries: u8,
    /// Запас пружины в двух точках.
    pub margins: [f32; 2],
    /// Магниты: точек вверх и вниз, чем кончилось, период, пик спектра к среднему, сходство половин хода, размах, В.
    pub cog_n: [u32; 2],
    pub cog_why: CogWhy,
    pub cog_per_raw: f32,
    pub cog_ratio: f32,
    pub cog_rho: f32,
    pub cog_pp: [f32; 2],
    /// Выбег по пробам: скорость, %/с; путь, %; время до остановки, мс.
    pub coast_v: [f32; COAST_N],
    pub coast_s: [f32; COAST_N],
    pub coast_t: [f32; COAST_N],
    pub ms: u32,
}

impl Otchet {
    const fn blank() -> Self {
        Otchet {
            noise: [0.0; 2],
            noise_pct: 0.0,
            u_up: 0.0,
            u_dn: 0.0,
            stop_u: [0.0; 2],
            law_v: 0.0,
            split_lh: 0.0,
            split_max: 0.0,
            loop_pts: [0; 2],
            f_ret_raw: 0.0,
            v_ret: 0.0,
            j_mid: 0.0,
            ret_mid_ms: 0,
            rms_off: f32::NAN,
            dm_bound: false,
            tau_kick: f32::NAN,
            tau_ret: f32::NAN,
            lash_why: LashWhy::NotYet,
            lash_u: 0.0,
            lash_td_ms: 0,
            lash_tries: 0,
            margins: [f32::NAN; 2],
            cog_n: [0; 2],
            cog_why: CogWhy::NotYet,
            cog_per_raw: f32::NAN,
            cog_ratio: 0.0,
            cog_rho: f32::NAN,
            cog_pp: [0.0; 2],
            coast_v: [f32::NAN; COAST_N],
            coast_s: [f32::NAN; COAST_N],
            coast_t: [f32::NAN; COAST_N],
            ms: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Ph {
    Pokoy,
    Polyarnost,
    Upory,
    Petlya,
    Vozvraty,
    Vybeg,
    Tolchok,
    Lyuft,
    Otpuskanie,
    Magnity,
    Gotovo,
    Otkaz,
}

/// Ступени внутри шага (`Kalibrovka::sub`). У полярности это номер пробы, у петли номер ветки.
mod st {
    /// Едем к месту опыта; стоим и усредняем: общие для возвратов, выбега, толчка и отпускания.
    pub const GO: u8 = 0;
    pub const HOLD: u8 = 1;
    /// Упоры: ползём; прижали сильнее и смотрим.
    pub const STOP_SEEK: u8 = 0;
    pub const STOP_TEST: u8 = 1;
    /// Возвраты: падает; доехала, тормозим.
    pub const RET_FALL: u8 = 2;
    pub const RET_STOP: u8 = 3;
    /// Толчок: толкаем; тормозим и считаем.
    pub const KICK_PUSH: u8 = 2;
    pub const KICK_BRAKE: u8 = 3;
    /// Выбег: сила растёт до срыва; сняли, едет сама.
    pub const COAST_PUSH: u8 = 2;
    pub const COAST_RUN: u8 = 3;
    /// Люфт: покой; прижать зубья вниз; пауза; толчок вверх; считаем; не тронулась, повтор сильнее.
    pub const LASH_REST: u8 = 0;
    pub const LASH_SEAT: u8 = 1;
    pub const LASH_WAIT: u8 = 2;
    pub const LASH_PULSE: u8 = 3;
    pub const LASH_MODEL: u8 = 4;
    pub const LASH_MISS: u8 = 5;
    /// Отпускание: стоим; быстро почти до срыва; медленно к нулю; мост выключен.
    pub const REL_STAND: u8 = 2;
    pub const REL_FAST: u8 = 3;
    pub const REL_SLOW: u8 = 4;
    pub const REL_OFF: u8 = 5;
}

/// Кольцо последних мест, тактов: наклон по 32 мс при живом шуме 0,075 % ошибается на ~1,5 %/с.
const KOLCO: usize = 32;

/// Кольцо последних положений: среднее и наклон МНК.
#[derive(Clone, Copy, Debug)]
struct Kolco {
    y: [f32; KOLCO],
    i: usize,
    n: usize,
}

impl Kolco {
    pub const fn new() -> Self {
        Kolco { y: [0.0; KOLCO], i: 0, n: 0 }
    }

    fn push(&mut self, p: f32) {
        if let Some(x) = self.y.get_mut(self.i) {
            *x = p;
        }
        self.i = (self.i + 1) % KOLCO;
        self.n = (self.n + 1).min(KOLCO);
    }

    /// k-й с конца (0 — последний).
    fn back(&self, k: usize) -> f32 {
        self.y.get((self.i + KOLCO - 1 - k % KOLCO) % KOLCO).copied().unwrap_or(0.0)
    }

    /// Среднее последних m.
    fn mean(&self, m: usize) -> f32 {
        let m = m.min(self.n).max(1);
        (0..m).map(|k| self.back(k)).sum::<f32>() / m as f32
    }

    /// Наклон МНК по последним m, %/с.
    fn slope(&self, m: usize) -> f32 {
        let m = m.min(self.n);
        if m < 3 {
            return 0.0;
        }
        let c = (m - 1) as f32 / 2.0;
        let ybar = self.mean(m);
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for k in 0..m {
            let x = c - k as f32; // отсчёт k назад — время −k
            sxy += x * (self.back(k) - ybar);
            sxx += x * x;
        }
        sxy / sxx / DT
    }
}

#[derive(Clone, Debug)]
pub struct Kalibrovka {
    cfg: Nastroyki,
    ph: Ph,
    /// Мс в шаге; мс всего; ступень шага, её счётчик, номер опыта.
    t: u32,
    t_all: u32,
    sub: u8,
    k: u32,
    exp: u8,
    beda: Option<Beda>,
    warn: u16,
    rep: Otchet,
    /// Что уже знаем: борт; коды покоя, направления и размахи дорожек (черновая шкала); вниз от покоя не едет, значит, лежит на
    /// упоре; карта.
    vb_sum: f32,
    vb_n: u32,
    lh1: f32,
    lh2: f32,
    dir1: f32,
    dir2: f32,
    span1: f32,
    span2: f32,
    na_upore: bool,
    mapped: bool,
    map: Map,
    /// Последние места; сглаженное расхождение дорожек; динамика; D + Dm вместе.
    ring: Kolco,
    split: f32,
    dynm: Dyn,
    dd: f32,
    reg: Reg,
    held: Held,
    p_last: f32,
    /// У каждого шага своё.
    pokoy: PokoySt,
    upory: UporySt,
    petlya: PetlyaSt,
    vozvraty: VozvratySt,
    vybeg: VybegSt,
    tolchok: TolchokSt,
    lyuft: LyuftSt,
    otpuskanie: OtpuskanieSt,
    kopilka: Kopilka,
    magnity: MagnitySt,
}

impl Kalibrovka {
    pub fn new(cfg: Nastroyki) -> Self {
        Kalibrovka {
            cfg,
            ph: Ph::Pokoy,
            t: 0,
            t_all: 0,
            sub: 0,
            k: 0,
            exp: 0,
            beda: None,
            warn: 0,
            rep: Otchet::blank(),
            vb_sum: 0.0,
            vb_n: 0,
            lh1: 0.0,
            lh2: 0.0,
            dir1: 1.0,
            dir2: 1.0,
            span1: 1.0,
            span2: 1.0,
            na_upore: false,
            mapped: false,
            map: Map::blank(),
            ring: Kolco::new(),
            split: 0.0,
            dynm: Dyn::blank(),
            dd: 0.0,
            reg: Reg { target: 0.0, fresh: true, kp: 0.0, ki: 0.0, kd: 0.0, integ: 0.0 },
            held: Held { p: 0.0, u: 0.0 },
            p_last: f32::NAN,
            pokoy: PokoySt::new(),
            upory: UporySt::new(),
            petlya: PetlyaSt::new(),
            vozvraty: VozvratySt::new(),
            vybeg: VybegSt::new(),
            tolchok: TolchokSt::new(),
            lyuft: LyuftSt::new(),
            otpuskanie: OtpuskanieSt::new(),
            kopilka: Kopilka::new(),
            magnity: MagnitySt::new(),
        }
    }

    /// Имя фазы (для журнала и картинок).
    pub fn phase(&self) -> &'static str {
        match self.ph {
            Ph::Pokoy => "покой",
            Ph::Polyarnost => "полярность",
            Ph::Upory if self.upory.open => "упор открыто",
            Ph::Upory => "упор закрыто",
            Ph::Petlya => "петля",
            Ph::Vozvraty => "возвраты",
            Ph::Vybeg => "выбег",
            Ph::Tolchok => "толчок",
            Ph::Lyuft => "люфт",
            Ph::Otpuskanie => "отпускание",
            Ph::Magnity => "карта когинга",
            Ph::Gotovo => "готово",
            Ph::Otkaz => "отказ",
        }
    }

    /// Где заслонка, % хода; до упоров начерно, от покоя.
    pub fn mesto(&self) -> f32 {
        self.p_last
    }

    /// Кончилась: паспорт или что именно не так. None: ещё идёт.
    pub fn itog(&self) -> Option<Result<Passport, Beda>> {
        match self.ph {
            Ph::Otkaz => Some(Err(self.beda.unwrap_or(Beda::Timeout))),
            Ph::Gotovo => Some(Ok(self.passport())),
            _ => None,
        }
    }

    /// Отчёт для журнала (шум, напряжения трогания, качество подборов, люфт — почему).
    pub fn report(&self) -> &Otchet {
        &self.rep
    }

    fn go(&mut self, ph: Ph) {
        self.ph = ph;
        self.t = 0;
        self.sub = 0;
        self.k = 0;
        self.exp = 0;
        self.reg.fresh = true;
    }

    fn fail(&mut self, f: Beda) -> Drive {
        self.beda = Some(f);
        self.ph = Ph::Otkaz;
        self.rep.ms = self.t_all;
        Drive::Off
    }

    fn volts(&self, raw: f32) -> f32 {
        raw / FULL * self.cfg.vref / self.cfg.kdiv
    }

    /// Положение по основному датчику: после упоров — % хода по карте; до — черновое от покоя по ожидаемому размаху.
    fn pos1(&self, r1: f32) -> f32 {
        if self.mapped { self.map.pct1(r1) } else { (r1 - self.lh1) * self.dir1 / self.span1 * 100.0 }
    }

    fn pos2(&self, r2: f32) -> f32 {
        if self.mapped { self.map.pct2(r2) } else { (r2 - self.lh2) * self.dir2 / self.span2 * 100.0 }
    }

    /// Предел напряжения на мотор, В.
    fn cap(&self, vbat: f32) -> f32 {
        (self.cfg.u_frac * vbat).min(self.cfg.i_lim * self.cfg.r_nom + self.cfg.u_extra).max(0.0)
    }

    /// Трение (полуширина петли) в положении p, В: ячейка или среднее, ниже покоя — среднее (как `Passport::fric`).
    fn fric_at(&self, p: f32) -> f32 {
        if p < self.map.lh {
            return self.map.fric;
        }
        fric_yach(&self.petlya.fric_open, p).unwrap_or(self.map.fric)
    }

    /// Один такт 1 мс.
    pub fn takt(&mut self, z: &Zamer) -> Drive {
        if matches!(self.ph, Ph::Gotovo | Ph::Otkaz) {
            return Drive::Off;
        }
        if z.most == Most::Peregruz {
            return self.fail(Beda::MotorShort);
        }
        let (r1, r2) = (f32::from(z.tps1), f32::from(z.tps2));
        for (w, r) in [(1, r1), (2, r2)] {
            if !v_okne(r) {
                return self.fail(Beda::SensorRange { which: w });
            }
        }
        self.t = self.t.saturating_add(1);
        self.t_all = self.t_all.saturating_add(1);
        self.vb_sum += z.vbat;
        self.vb_n = self.vb_n.saturating_add(1);
        if self.t_all > T_MAX_MS {
            return self.fail(Beda::Timeout);
        }
        let p = self.pos1(r1);
        self.ring.push(p);
        self.p_last = p;
        if self.mapped {
            // сглаженная разность дорожек (~20 мс): одиночный шумный отсчёт не отказ
            self.split += 0.05 * (p - self.pos2(r2) - self.split);
            self.rep.split_max = self.rep.split_max.max(self.split.abs());
            if self.split.abs() > RAZNOBOY {
                return self.fail(Beda::SensorMismatch { at: clamp(p, 0.0, 100.0) as u8 });
            }
        }
        let lim = self.cap(z.vbat);
        let d = match self.ph {
            Ph::Pokoy => self.pokoy(r1, r2, z.most),
            Ph::Polyarnost => self.polyarnost(r1, r2, lim),
            Ph::Upory => self.upory(p, r1, r2, lim),
            Ph::Petlya => self.petlya(p, lim),
            Ph::Vozvraty => self.vozvraty(p, lim),
            Ph::Vybeg => self.vybeg(p, lim),
            Ph::Tolchok => self.tolchok(p, lim),
            Ph::Lyuft => self.lyuft(lim),
            Ph::Otpuskanie => self.otpuskanie(p, lim),
            Ph::Magnity => self.magnity(),
            Ph::Gotovo | Ph::Otkaz => Drive::Off,
        };
        match d {
            Drive::Volts(u) if !matches!(self.ph, Ph::Gotovo | Ph::Otkaz) => Drive::Volts(clamp(u, -lim, lim)),
            _ => Drive::Off,
        }
    }
}

/// Свой ПИ(Д)-регулятор положения знакомства (паспорта ещё нет — v3 нечем вести): ползущее задание, коэффициенты по
/// напряжениям трогания, интеграл.
#[derive(Clone, Copy, Debug)]
struct Reg {
    target: f32,
    /// Задание ещё не подтянуто к заслонке в этом шаге.
    fresh: bool,
    kp: f32,
    ki: f32,
    kd: f32,
    integ: f32,
}

/// Удержание перед опытом (`approach`): где стоит, % хода, и каким напряжением держится, В.
#[derive(Clone, Copy, Debug)]
struct Held {
    p: f32,
    u: f32,
}

impl Kalibrovka {
    /// Задание едет к `goal` со скоростью `rate`, %/с, пока заслонка успевает (отстала меньше `pace`); ПИ по
    /// положению с демпфером по скорости (ПИ скорости в интегральной форме); `boost` — разрешить быстрый интеграл,
    /// когда заслонка стоит. -> (u, приехала, задание сдвинулось).
    #[allow(clippy::too_many_arguments)]
    fn track(&mut self, goal: f32, rate: f32, p: f32, lim: f32, pace: f32, boost: bool) -> (f32, bool, bool) {
        if self.reg.fresh {
            self.reg.target = p;
            self.reg.fresh = false;
        }
        let step = rate * DT;
        let gap = goal - self.reg.target;
        let (mut moved, mut r) = (false, 0.0);
        if (self.reg.target - p).abs() < pace {
            if gap.abs() <= step {
                self.reg.target = goal;
            } else {
                self.reg.target += step * sgn(gap);
                moved = true;
                r = rate * sgn(gap);
            }
        }
        let e = self.reg.target - p;
        let v = self.ring.slope(8);
        // стоит или упёрлась: интеграл быстрее, иначе вольты догоняются секундами
        let boost = if boost && e.abs() > 0.7 * pace { 4.0 } else { 1.0 };
        self.reg.integ = clamp(self.reg.integ + self.reg.ki * boost * e * DT, -lim, lim);
        let u = clamp(self.reg.integ + self.reg.kp * e + self.reg.kd * (r - v), -lim, lim);
        let at_goal = (self.reg.target - goal).abs() < 1e-6;
        (u, at_goal && (goal - p).abs() < 0.5, moved)
    }

    /// Переезд к `goal` и удержание `hold_ms` (подфазы 0 и 1). Копит среднее положения за последние 20 мс и
    /// напряжения — за последние 100 мс. -> (u, удержание кончилось).
    fn approach(&mut self, goal: f32, rate: f32, hold_ms: u32, p: f32, lim: f32) -> (f32, bool) {
        let (u, arrived, _) = self.track(goal, rate, p, lim, PACE, true);
        if self.sub == st::GO {
            self.k += 1;
            if arrived {
                (self.sub, self.k, self.held.p, self.held.u) = (st::HOLD, 0, 0.0, 0.0);
            }
            return (u, false);
        }
        self.k += 1;
        if self.k + 20 > hold_ms {
            self.held.p += p / 20.0;
        }
        if self.k + 100 > hold_ms {
            self.held.u += u / 100.0;
        }
        (u, self.k >= hold_ms)
    }
}

impl Kalibrovka {
    fn passport(&self) -> Passport {
        Passport {
            map: self.map,
            fric_open: self.petlya.fric_open,
            dynm: self.dynm,
            lash_pct: self.lyuft.pct,
            ret_off_ms: self.vozvraty.off_ms,
            ret_brake_ms: self.vozvraty.brake_ms,
            ret_from_pct: self.vozvraty.from,
            ret_overshoot_pct: self.vozvraty.overshoot,
            stop_u: self.rep.stop_u,
            spring_margin: self.otpuskanie.margin,
            r_nom: self.cfg.r_nom,
            vbat_cal: self.vb_sum / self.vb_n.max(1) as f32,
            warn: self.warn,
            cog_per: self.magnity.per,
            cog_c: self.magnity.c,
            cog_f: self.magnity.fr,
            coast_ms: self.vybeg.ms,
        }
    }

    fn finish(&mut self) -> Drive {
        if self.otpuskanie.margin < 0.25 {
            self.warn |= warn::LOW_MARGIN;
        }
        if self.rep.split_max > 0.5 * RAZNOBOY {
            self.warn |= warn::SENSOR_SPLIT;
        }
        self.rep.ms = self.t_all;
        self.ph = Ph::Gotovo;
        Drive::Off
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    /// Знакомство живёт в ОЗУ МК (F411 стола — 128 КБ, вместе с регулятором и буферами записи): с картой когинга
    /// (корзины петли, точки и остатки) — не больше 28 КБ.
    #[test]
    fn vlezaet_v_pamyat() {
        let n = core::mem::size_of::<Kalibrovka>();
        eprintln!("Kalibrovka: {n} байт");
        assert!(n < 28 * 1024, "{n}");
    }

    #[test]
    fn naklon_i_srednee() {
        let mut r = Kolco::new();
        for k in 0..40 {
            r.push(5.0 + 0.01 * k as f32); // 10 %/с
        }
        assert!((r.slope(32) - 10.0).abs() < 1e-2);
        assert!((r.mean(4) - (5.0 + 0.01 * 37.5)).abs() < 1e-4);
    }

    #[test]
    fn peregruz_mosta_srazu_otkaz() {
        let mut c = Kalibrovka::new(Nastroyki::default());
        let z = Zamer { tps1: 10_000, tps2: 50_000, aps1: 0, aps2: 0, vbat: 13.5, most: Most::Peregruz };
        assert_eq!(c.takt(&z), Drive::Off);
        assert!(matches!(c.itog(), Some(Err(Beda::MotorShort))));
    }
}
