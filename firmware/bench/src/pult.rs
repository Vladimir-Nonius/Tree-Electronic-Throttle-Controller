//! Пульт: ждёт кнопку или команду и ведёт прогон. Прогон на всё один: калибровка, ходы, ручка, ступеньки.
//!
//! Само ничего не едет: после включения стенд стоит, пока человек не попросит. Любая клавиша и кнопка KEY в прогоне: стоп.
//! Калибровка живёт до выключения питания.

use crate::svyaz::Svyaz;
use crate::zhelezo::Zhelezo;
use core::fmt::Write as _;
use cortex_m::peripheral::DWT;
use embassy_time::{Duration, Instant, Ticker};
use heapless::String;
use tetc_core::Drive;
use tetc_core::datchiki::v_okne;
use tetc_core::hody::Hody;
use tetc_core::kalibrovka::{Kalibrovka, Nastroyki};
use tetc_core::knopka::{Knopka, Nazhatie};
use tetc_core::nazhim::{NCfg, Nazhim};
use tetc_core::pasport::Passport;
use tetc_core::ruchka::ruchka;
use tetc_core::storozh::Otkaz;
use tetc_core::voditel::{Cel, Voditel};
use tetc_core::zapis::{self, Kadr, Stroka, konec, rezhim};

/// Борт, В: стенд его не меряет. Команда `vbat`.
const BORT: f32 = 13.2;
/// Ходы не вышли, а ехать просят: задержка мотора, мс, вписана руками, медленная калибровка её толком не знает.
const ZADERZHKA: f32 = 4.6;
/// Тактов в микросекунде: ядро 96 МГц.
const MGC: u32 = 96;

/// Живая рука 24.12, 35 с: коды дорожки 1, по два байта на миллисекунду.
static RUKA: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/ruka.bin"));

const POMOSCH: [&str; 2] = [
    concat!(
        "\r\nTETC ",
        env!("TETC_VERSIYA"),
        ", стенд заслонки\r\n\
         cal       калибровка, ~70 с, заслонку не трогать\r\n\
         gas       рулит ручка; любая клавиша: стоп\r\n\
         ruka      рулит запись живой руки, 35 с, заслонку не трогать\r\n\
         hold A B  ступеньки A, B, A, % хода; ramp A B плавно\r\n\
         hody      ещё раз быстрые ходы калибровки\r\n\
         x         стоп\r\n\
         s         что видят датчики; log N: N раз в секунду, log 0 хватит\r\n\
         vbat 132  борт 13,2 В, стенд его не меряет\r\n\
         Кнопка KEY: калибровка, ручка, стоп. Держать 3 с: калибровка заново.\r\n"
    ),
    concat!(
        "\r\nTETC ",
        env!("TETC_VERSIYA"),
        ", throttle bench\r\n\
         cal       calibrate, ~70 s, leave the throttle alone\r\n\
         gas       throttle follows the grip; any key stops\r\n\
         ruka      replay of a recorded hand, 35 s, leave the throttle alone\r\n\
         hold A B  steps A, B, A, % of travel; ramp A B smoothly\r\n\
         hody      the quick calibration moves again\r\n\
         x         stop\r\n\
         s         what the sensors see; log N: N times a second, log 0 stops\r\n\
         vbat 132  supply is 13.2 V, the bench does not measure it\r\n\
         KEY button: calibrate, ride, stop. Hold 3 s to calibrate again.\r\n"
    ),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Komanda {
    Pomosch,
    NePonyal,
    Stop,
    Kalibrovka,
    Hody,
    Ruchka,
    Zapis,
    Stupenki(f32, f32),
    Plavno(f32, f32),
    Datchiki,
    /// Раз в сколько тактов простоя показывать датчики; 0: хватит.
    Log(u32),
    Bort(f32),
}

impl Komanda {
    pub fn razobrat(s: &str) -> Self {
        let mut it = s.split_whitespace();
        let slovo = it.next().unwrap_or("");
        let mut chislo = || it.next().map(|x| x.parse::<u32>().unwrap_or(u32::MAX));
        let hod = |x: u32| (x <= 95).then_some(x as f32);
        match (slovo, chislo(), chislo(), chislo()) {
            ("help" | "h" | "?", None, ..) => Komanda::Pomosch,
            ("x", None, ..) => Komanda::Stop,
            ("cal", None, ..) => Komanda::Kalibrovka,
            ("hody", None, ..) => Komanda::Hody,
            ("gas", None | Some(0), None, _) => Komanda::Ruchka,
            ("ruka", None, ..) => Komanda::Zapis,
            ("s", None, ..) => Komanda::Datchiki,
            ("log", Some(n @ 0..=100), None, _) => Komanda::Log(100u32.checked_div(n).unwrap_or(0)),
            ("vbat", Some(n @ 90..=150), None, _) => Komanda::Bort(n as f32 / 10.0),
            ("hold" | "ramp", Some(a), Some(b), None) => match (hod(a), hod(b)) {
                (Some(a), Some(b)) if slovo == "hold" => Komanda::Stupenki(a, b),
                (Some(a), Some(b)) => Komanda::Plavno(a, b),
                _ => Komanda::NePonyal,
            },
            _ => Komanda::NePonyal,
        }
    }
}

struct Pult<'a> {
    zh: &'a mut Zhelezo,
    sv: &'a Svyaz,
    vbat: f32,
    /// Что нашла медленная калибровка; он же с числами из ходов.
    pasport: Option<Passport>,
    hodovoy: Option<Passport>,
}

pub async fn pult(zh: &mut Zhelezo, sv: &Svyaz) {
    // счётчик тактов ядра: сколько съедают замер и счёт
    if let Some(mut c) = cortex_m::Peripherals::take() {
        c.DCB.enable_trace();
        c.DWT.enable_cycle_counter();
    }
    let mut p = Pult { zh, sv, vbat: BORT, pasport: None, hodovoy: None };
    // кто ведёт: 28 КБ, место одно на все прогоны
    let mut v = const { Voditel::Kalibrovka(Kalibrovka::new(Nastroyki::STEND)) };
    let mut sleduyuschaya = None;
    loop {
        let k = match sleduyuschaya.take() {
            Some(k) => k,
            None => p.prostoy().await,
        };
        sleduyuschaya = p.ispolnit(k, &mut v).await;
    }
}

impl Pult<'_> {
    /// Стоим: мост выключен, ждём кнопку или команду.
    async fn prostoy(&mut self) -> Komanda {
        let mut knopka = Knopka::default();
        let mut tik = Ticker::every(Duration::from_millis(10));
        let (mut n, mut log, mut plohie) = (0u32, 0u32, false);
        loop {
            tik.next().await;
            n = n.wrapping_add(1);
            let ms = Instant::now().as_millis();
            // редко мигает: ждёт калибровки; горит: готов
            self.zh.svet(self.pasport.is_some() || ms % 1000 < 100);
            match knopka.prostoy(self.zh.knopka(), ms) {
                Nazhatie::Raz if self.pasport.is_some() => {
                    self.sv.skazat("[KEY] рулит ручка\r\n").await;
                    return Komanda::Ruchka;
                }
                Nazhatie::Raz | Nazhatie::Dolgo => {
                    self.sv.skazat("[KEY] калибровка, заслонку не трогать\r\n").await;
                    return Komanda::Kalibrovka;
                }
                Nazhatie::Net => {}
            }
            match self.sv.komanda() {
                None => {}
                Some(Komanda::Log(k)) => log = k,
                Some(Komanda::Datchiki) => self.datchiki().await,
                Some(k) => return k,
            }
            if log > 0 && n.is_multiple_of(log) {
                self.datchiki().await;
            }
            let z = self.zh.zamer(false, self.vbat);
            let teper = !v_okne(f32::from(z.tps1)) || !v_okne(f32::from(z.tps2));
            if teper && !plohie {
                self.sv.skazat("! датчик заслонки молчит: разъём?\r\n").await;
            }
            plohie = teper;
        }
    }

    /// Коды как есть и место, если карта уже известна.
    async fn datchiki(&mut self) {
        let z = self.zh.zamer(true, self.vbat);
        let mut o: String<200> = String::new();
        let _ = write!(o, "заслонка {} {}", z.tps1, z.tps2);
        if let Some(p) = &self.pasport {
            let _ = write!(o, " ({:.2} % и {:.2} %)", p.map.pct1(z.tps1.into()), p.map.pct2(z.tps2.into()));
        }
        let _ = write!(o, ", ручка {} {}", z.aps1, z.aps2);
        let _ = match ruchka(z.aps1, z.aps2) {
            Ok(x) => write!(o, " (просит {x:.2} %)\r\n"),
            Err(_) => write!(o, " (дорожки не согласны)\r\n"),
        };
        self.sv.skazat(&o).await;
    }

    /// Команда -> что дальше само: после удачной калибровки сразу ходы.
    async fn ispolnit(&mut self, k: Komanda, v: &mut Voditel) -> Option<Komanda> {
        let cel = match k {
            Komanda::Pomosch => {
                for t in POMOSCH {
                    self.sv.skazat(t).await;
                }
                return None;
            }
            Komanda::Stop => {
                self.sv.skazat("мотор выключен\r\n").await;
                return None;
            }
            Komanda::Bort(v) => {
                self.vbat = v;
                let mut o: String<40> = String::new();
                let _ = write!(o, "борт {v:.1} В\r\n");
                self.sv.skazat(&o).await;
                return None;
            }
            Komanda::NePonyal | Komanda::Log(_) | Komanda::Datchiki => {
                self.sv.skazat("? (help)\r\n").await;
                return None;
            }
            Komanda::Kalibrovka | Komanda::Hody | Komanda::Ruchka | Komanda::Zapis => Cel::Ruchka,
            Komanda::Stupenki(a, b) => Cel::Stupenki(a, b),
            Komanda::Plavno(a, b) => Cel::Plavno(a, b),
        };
        let slova = match (k, self.pasport, self.dlya_gaza()) {
            (Komanda::Kalibrovka, ..) => {
                *v = const { Voditel::Kalibrovka(Kalibrovka::new(Nastroyki::STEND)) };
                "калибровка, ~70 с, заслонку не трогать"
            }
            (Komanda::Hody, Some(p), _) => {
                *v = Voditel::Hody(Hody::new(p, NCfg::default()));
                "ходы, 6 с, заслонку не трогать"
            }
            (_, _, Some(p)) => {
                *v = Voditel::Reg(Nazhim::new(p, NCfg::default()), cel, 0);
                match k {
                    Komanda::Zapis => "рулит запись живой руки, 35 с, заслонку не трогать",
                    Komanda::Ruchka => "рулит ручка, 5…95 %",
                    _ => "едем по команде, 9 с, заслонку не трогать",
                }
            }
            _ => {
                self.sv.skazat("нет паспорта: сначала cal\r\n").await;
                return None;
            }
        };
        self.sv.skazat("# ПРОГОН ").await;
        self.sv.skazat(slova).await;
        self.sv.skazat(concat!(". Стоп: любая клавиша или KEY. TETC ", env!("TETC_VERSIYA"), "\r\n")).await;
        self.progon(v, k == Komanda::Zapis).await;
        self.itog(v).await;
        (k == Komanda::Kalibrovka && nashla(v).is_some()).then_some(Komanda::Hody)
    }

    /// Паспорт для газа: с числами из ходов; нет их, по медленной калибровке.
    fn dlya_gaza(&self) -> Option<Passport> {
        self.hodovoy.or(self.pasport.map(|mut p| {
            p.dynm.dead_ms = ZADERZHKA;
            p
        }))
    }

    /// Прогон: такт за тактом, пока ведущий не кончил или человек не сказал «стоп».
    async fn progon(&mut self, v: &mut Voditel, iz_zapisi: bool) {
        let sv = self.sv;
        let (pp, cfg) = match &*v {
            Voditel::Kalibrovka(_) => (Passport::blank(), NCfg::default()),
            Voditel::Hody(h) => (*h.pasport(), *h.cfg()),
            Voditel::Reg(n, ..) => (*n.pasport(), *n.cfg()),
        };
        sv.kadr(Kadr::Nachalo { kto: if iz_zapisi { rezhim::ZAPIS } else { v.rezhim() } });
        zapis::slova(self.vbat, &pp, &cfg).for_each(|k| {
            sv.kadr(k);
        });
        let s_ruchkoy = matches!(v, Voditel::Reg(_, Cel::Ruchka, _));
        let chastota = if matches!(v, Voditel::Reg(..)) { 250 } else { 50 };
        let mut ruka = RUKA.as_chunks().0.iter().map(|b| u16::from_le_bytes(*b));
        let mut knopka = Knopka::default();
        let (mut poteryano, mut vsego_poteryano, mut strok, mut pozdno) = (0u16, 0u32, 0u32, 0u32);
        let (mut t_zamer, mut t_schet) = (0u32, 0u32);
        let mut proshlyy = Instant::now();
        sv.klavisha();
        let mut tik = Ticker::every(Duration::from_millis(1));
        let mut n = 0u32;
        let (chem, slovo) = loop {
            tik.next().await;
            if n.is_multiple_of(chastota) {
                self.zh.mignut();
            }
            let t = Instant::now();
            if knopka.stop(self.zh.knopka(), t.as_millis()) {
                break (konec::KNOPKA, "кнопка KEY");
            }
            if sv.klavisha() {
                break (konec::KLAVISHA, "остановлено с клавиатуры");
            }
            if n > 0 && t - proshlyy > Duration::from_micros(1500) {
                pozdno += 1;
            }
            proshlyy = t;

            let c0 = DWT::cycle_count();
            let mut z = self.zh.zamer(s_ruchkoy, self.vbat);
            if iz_zapisi {
                match ruka.next() {
                    Some(a) => (z.aps1, z.aps2) = (a, 2 * a),
                    None => break (konec::GOTOVO, "готово"),
                }
            }
            let c1 = DWT::cycle_count();
            let takt = v.takt(&z);
            self.zh.most(takt.drive, self.vbat);
            let c2 = DWT::cycle_count();

            let (a, b) = (c1.wrapping_sub(c0) / MGC, c2.wrapping_sub(c1) / MGC);
            (t_zamer, t_schet) = (t_zamer.max(a), t_schet.max(b));
            let s = Stroka {
                n,
                lost: poteryano,
                t_zamer: a.min(65_535) as u16,
                t_schet: b.min(65_535) as u16,
                aps1: z.aps1,
                aps2: z.aps2,
                tps1: z.tps1,
                tps2: z.tps2,
                cel: takt.cel,
                mesto: v.mesto(),
                mesto2: pp.map.pct2(z.tps2.into()),
                u: takt.drive.u(),
                zh: v.zhurnal(),
            };
            if sv.kadr(Kadr::Takt(s)) {
                (poteryano, strok) = (0, strok + 1);
            } else {
                (poteryano, vsego_poteryano) = (poteryano.saturating_add(1), vsego_poteryano + 1);
            }
            n = n.wrapping_add(1);
            match takt.konec {
                None => {}
                Some(Ok(())) => break (konec::GOTOVO, "готово"),
                Some(Err(Otkaz::Ruchka)) => break (konec::RUCHKA, Otkaz::Ruchka.name()),
                Some(Err(o)) => break (konec::OTKAZ, o.name()),
            }
        };
        self.zh.most(Drive::Off, self.vbat);
        self.zh.svet(true);
        // что нашла калибровка, тоже в запись: повтор на компьютере сверит и паспорт
        if let Some(p) = nashla(v) {
            zapis::slova(self.vbat, &p, &cfg).for_each(|k| {
                sv.kadr(k);
            });
        }
        sv.kadr(Kadr::Konec { chem, strok, poteryano: vsego_poteryano });
        let mut o: String<300> = String::new();
        let _ = write!(
            o,
            "# КОНЕЦ {slovo}: тактов {n}, опоздавших {pozdno}, замер до {t_zamer} мкс, счёт до {t_schet} мкс, строк {strok}, потеряно {vsego_poteryano}\r\n"
        );
        sv.skazat(&o).await;
    }

    /// Что нашла калибровка: запомнить и рассказать.
    async fn itog(&mut self, v: &Voditel) {
        let mut o: String<1536> = String::new();
        match v {
            Voditel::Reg(..) => return,
            Voditel::Kalibrovka(c) => {
                match c.itog() {
                    Some(Ok(p)) => {
                        (self.pasport, self.hodovoy) = (Some(p), None);
                        let (m, d) = (&p.map, &p.dynm);
                        let _ = write!(
                            o,
                            "# ПАСПОРТ: упоры {:.0}…{:.0} и {:.0}…{:.0}, пружина {:.2} В у покоя и {:.2} В на 50 %, трение {:.2} В, запас пружины {:.2}, магниты {:.2} %, начерно J {:.2}e-5, D+Dm {:.2}e-3, задержка {:.2} мс, выбег {:.2} мс, замечания {:#b}\r\n",
                            m.r1_closed,
                            m.r1_open,
                            m.r2_closed,
                            m.r2_open,
                            p.hold(5.0),
                            p.hold(50.0),
                            m.fric,
                            p.spring_margin,
                            p.cog_per,
                            d.j * 1e5,
                            (d.d + d.dm) * 1e3,
                            d.dead_ms,
                            p.coast_ms,
                            p.warn
                        );
                    }
                    Some(Err(b)) => {
                        let _ = write!(o, "# ОТКАЗ КАЛИБРОВКИ: {b:?}\r\n");
                    }
                    None => {
                        let _ = write!(o, "# КАЛИБРОВКА ПРЕРВАНА на шаге «{}»\r\n", c.shag());
                    }
                }
                self.sv.skazat(&o).await;
                o.clear();
                let _ = write!(o, "# {:?}\r\n", c.otchet());
            }
            Voditel::Hody(h) => match h.itog() {
                Some(Ok((p, r))) => {
                    self.hodovoy = Some(*p);
                    for (imya, x) in [("заход 1", r.zahod1), ("заход 2", r.zahod2), ("ИТОГ", r.itog)] {
                        let [a, b, c, d] = x.dh;
                        let _ = write!(
                            o,
                            "# ХОДЫ {imya}: J {:.2}e-5, D+Dm {:.2}e-3, задержка {:.2} мс, вместе {:.2}e-5, трение x{:.3}, пружина {a:+.2} {b:+.2} {c:+.2} {d:+.2} В\r\n",
                            x.j * 1e5,
                            x.c * 1e3,
                            x.q_ms,
                            x.vmeste() * 1e5,
                            x.kf
                        );
                    }
                    let _ = write!(
                        o,
                        "# ХОДЫ: подача врала на {:.3} В, теперь на {:.3} В (по ходам, которых числа не видели), строк {}\r\n# ЧИСЛА ИЗ ХОДОВ ПРИНЯТЫ\r\n",
                        r.bylo, r.stalo, r.strok
                    );
                }
                b => {
                    let _ = write!(
                        o,
                        "# ХОДЫ НЕ ВЫШЛИ: {:?}. Газ пойдёт по медленной калибровке, задержка {ZADERZHKA} мс вписана руками\r\n",
                        b.map(|b| b.err())
                    );
                }
            },
        }
        self.sv.skazat(&o).await;
    }
}

/// Паспорт, который дал прогон.
fn nashla(v: &Voditel) -> Option<Passport> {
    match v {
        Voditel::Kalibrovka(c) => c.itog()?.ok(),
        Voditel::Hody(h) => h.itog()?.as_ref().ok().map(|x| x.0),
        Voditel::Reg(..) => None,
    }
}
