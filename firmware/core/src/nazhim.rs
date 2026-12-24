//! Проба 3 «нажим» (23.12.2026) — регулятор заслонки из трёх формул. Для СТОЛА, рядом со старым (`zaslonka::V3`), старый
//! не тронут. Откуда взялось: `docs/proverka/plavno/README.md` и `…/plavno/tretya/README.md` (ветка keihin).
//!
//! ```text
//! путь:    x = рука, три средних подряд по ¾τ           (τ = J/(D + Dm) — собственное время мотора)
//! вольты:  u = m·(J·a + Dm·v + H(x) + F(x)·s) + D·v     (природа наоборот)
//! нажим:   s = kv·направление пути + ошибка/e0 + q      (едем; встала раньше пути — добавка на срыв, сорвалась — снята)
//! стук:    s = ±A на n мс, n ~ √ошибки                  (стоим: стукнул — посмотрел — стукнул слабее, как деталь по
//!                                                        индикатору; дошла — 0 В сверх пружины, держит трение)
//! ```
//! Стук появился после первых живых ходов 23.12: сдвинуть заслонку стоит ~1 В, а катится она на ~0.65 В — плавный дожим
//! срывает её сразу на 0.3–0.7 %. Длину стука учит сама заслонка: сколько прошла от прошлого.
//!
//! Вокруг трёх формул — защиты, те же, что у старого, и три новые (они ниже, в `Ohrana`):
//! 1. датчики: та же сверка двух дорожек (`zaslonka::Sense`), обрыв, расхождение — мост выключить;
//! 2. сторож: «убегает» / «застряла» — те же пороги (5 % дольше 200 / 500 мс);
//! 3. пределы: 0.95 борта, окно тока, m в [0.7; 1.8];
//! 4. НОВОЕ «не идёт»: столько стуков подряд, а она не сдвинулась, — ждать 0.3 / 1 / 3 с (не греть мотор);
//! 5. НОВОЕ «качается»: ошибка ходит туда-сюда чаще ~14 раз в секунду и заметно — мост выключить (связь жёстче старой);
//! 6. НОВОЕ: не число на выходе — мост выключить.

use crate::zaslonka::{Drive, Fault, Journal, NB, Passport, PlanOut, STEP, Sense, Sensed, ev, fl};

const DT: f32 = 1e-3;
/// Наибольшее окно одного среднего, мс.
const N_MAX: usize = 32;
/// Память пути на мёртвое время, мс.
const N_D: usize = 8;
/// Скорость заслонки — разность за столько мс.
const N_OM: usize = 6;
/// Предел роста нажима, долей F.
const Q_MAX: f32 = 1.5;
/// Трение хода в расчёте удара, долей F.
const KT: f32 = 0.9;
/// Мест, где длина удара учится отдельно (по 12.5 % хода): карта пружины врёт в разных местах по-разному.
const N_G: usize = 9;

/// Настройки. `px` — «пиксель», % хода: одна мерка точности на весь ход.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NCfg {
    /// Ошибка, при которой нажим — целое трение, % хода; рост нажима, F в секунду; доля трения «по ходу пути».
    pub e0: f32,
    pub rq: f32,
    pub kv: f32,
    /// Взгляд вперёд (выбег), мс; одно среднее пути, мс. 0 — ¾τ из паспорта.
    pub tw_ms: f32,
    pub n_ms: u16,
    pub px: f32,
    /// Встала точно (`px`) и рука давно не двигалась (`davno`, мс) — будить стук только при таком уходе, % хода: иначе он
    /// бегает за дрожью ручки и датчика. 0 — всегда `px`.
    pub prosn: f32,
    pub davno: u16,
    /// Наибольшая выдержка (среднее ошибки стоя), мс.
    pub vyd: f32,
    /// Путь медленнее этого — стоим, %/с (выше шума ручки: у пути он ~1 %/с).
    pub v_st: f32,
    /// Дрожь ручки, которую не считать движением, % хода (0 — считать всё, как в 14:39); быстрее `v_b`, %/с, — точно едем.
    pub drozh: f32,
    pub v_b: f32,
    /// Учёба m, с (0 — не учится).
    pub uch_s: f32,
    /// Доля возможностей мотора на скорость пути; предел тока, А (по модели, датчика нет).
    pub eta: f32,
    pub i_lim: f32,
    pub m_lo: f32,
    pub m_hi: f32,
    /// Сторож — как у `V3Cfg`.
    pub run_e: f32,
    pub run_ms: u16,
    pub stuck_e: f32,
    pub stuck_ms: u16,
    /// Трение у самой остановки, долей F, и скорость, ниже которой оно растёт, %/с (Штрибек): быстро — kv, медленно — kst.
    pub kst: f32,
    pub vst: f32,
    /// Пока рука ещё ползёт (путь за время взгляда ушёл больше `polz`), из-за ошибки меньше `zhd` не стучать — ждать, но
    /// не дольше `zhd_ms`: один стук в конце вместо нескольких вдогонку.
    pub polz: f32,
    pub zhd: f32,
    pub zhd_ms: u8,
    /// Точный удар: остаток длины — силой, и длина учится по местам (нет — целые мс и одно число на сторону, как в первой
    /// живой прошивке 14:39).
    pub toch: bool,
    /// Стук целит в такую долю ошибки: чуть недобить лучше, чем стучать обратно.
    pub cel: f32,
    /// Добавка на срыв на ходу: рост, F в секунду (заслонка стоит, а путь ушёл).
    pub rs: f32,
    /// Стук: сила, долей F (выше залипания: живое 0.7–1.5 F); ждать после стука, мс; смотреть, мс; стуков без толку до паузы.
    pub st_a: f32,
    pub st_w: u8,
    pub st_s: u8,
    pub st_max: u8,
    /// «Качается»: размах, который считаем разворотом ошибки, % хода; столько разворотов за полсекунды — отказ. На живых
    /// записях 16.12 (старый код, частые подгазовки) — до 9; качка связи — 20–28 Гц, то есть 20 и больше.
    pub kach: f32,
    pub kach_n: u8,
    pub primary: u8,
}

impl Default for NCfg {
    /// «Первый» вариант 23.12 14:39 (его выбрала рука Володи), глухой к дрожи ручки, с подпоркой ровно по трению: 0.82 В при F
    /// паспорта 0.88 — это 0.93, берём чуть меньше. С 0.7 заслонка вставала на 0.6 % раньше места и прыгала (1.1 видимого прыжка на
    /// ход), с 0.9 — 0.17 % и 0.28 (рука, 97 ходов). Больше трения нельзя: 1.15 от моргающей ручки раскачало до отказа.
    ///
    /// Усиление связи F/e0 — по запасу устойчивости, а не по красоте расчёта: при e0 0.5 запас по фазе −47° (держалось
    /// только на трении модели), при 2.5 — около 45° (J 7.0e-5, мёртвое 4.6 мс) и усиление можно поднять вдвое.
    fn default() -> Self {
        NCfg {
            e0: 2.5,
            rq: 20.0,
            kv: 0.9,
            tw_ms: 0.0,
            n_ms: 0,
            px: 0.05,
            prosn: 0.12,
            davno: 300,
            vyd: 64.0,
            v_st: 4.0,
            drozh: 0.35,
            v_b: 40.0,
            uch_s: 1.0,
            eta: 0.7,
            i_lim: 6.0,
            m_lo: 0.7,
            m_hi: 1.8,
            run_e: 5.0,
            run_ms: 200,
            stuck_e: 5.0,
            stuck_ms: 500,
            kst: 0.9,
            vst: 10.0,
            polz: 0.01,
            zhd: 0.0,
            zhd_ms: 200,
            toch: false,
            cel: 1.0,
            rs: 20.0,
            st_a: 1.8,
            st_w: 12,
            st_s: 16,
            st_max: 6,
            kach: 0.4,
            kach_n: 14,
            primary: 1,
        }
    }
}

impl NCfg {
    /// Как в первой живой прошивке со стуком (23.12, 14:39): дрожь ручки принимает за движение.
    pub fn pervaya() -> Self {
        NCfg { drozh: 0.0, prosn: 0.0, kv: 0.7, kst: 0.7, ..NCfg::default() }
    }
}

/// Отказ (защёлка до нового прогона): реакция одна — мост выключить, пружина закроет.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Otkaz {
    /// Те же, что у старого регулятора.
    Zas(Fault),
    /// Заслонка качается вокруг пути.
    Kachaet,
    /// Счёт дал не число.
    NeChislo,
}

impl Otkaz {
    pub fn name(self) -> &'static str {
        match self {
            Otkaz::Zas(f) => f.name(),
            Otkaz::Kachaet => "Kachaet",
            Otkaz::NeChislo => "NeChislo",
        }
    }
}

/// Место хода для таблицы ударов.
fn mesto(x: f32) -> usize {
    ((x / 12.5 + 0.5).clamp(0.0, (N_G - 1) as f32)) as usize
}

fn sat(x: f32) -> f32 {
    x.clamp(-1.0, 1.0)
}

fn sgn(x: f32) -> f32 {
    if x < 0.0 { -1.0 } else { 1.0 }
}

/// Путь: рука -> три средних подряд. Ядро положительное: проскочить руку путь не может; рывок ограничен.
#[derive(Clone, Copy, Debug)]
struct Put {
    raw: f32,
    b: [[f32; N_MAX]; 3],
    i: usize,
    n: usize,
    x: f32,
    v: f32,
    a: f32,
}

impl Put {
    fn new(n: usize, x: f32) -> Self {
        Put { raw: x, b: [[x; N_MAX]; 3], i: 0, n: n.clamp(4, N_MAX), x, v: 0.0, a: 0.0 }
    }

    fn step(&mut self, ruka: f32, v_max: f32) {
        // быстрее мотора не бывает; заодно одиночный выброс ручки сдвинет путь на сотые доли процента
        self.raw += (ruka - self.raw).clamp(-v_max * DT, v_max * DT);
        self.i = (self.i + 1) % self.n;
        let mut x = self.raw;
        for b in self.b.iter_mut() {
            if let Some(c) = b.get_mut(self.i) {
                *c = x;
            }
            x = b.iter().take(self.n).sum::<f32>() / self.n as f32;
        }
        let v = (x - self.x) / DT;
        self.a = (v - self.v) / DT;
        (self.x, self.v) = (x, v);
    }
}

/// Кольцо «что просили q мс назад» (q дробное, меньше N_D − 1).
#[derive(Clone, Copy, Debug)]
struct Nazad {
    b: [f32; N_D],
    i: usize,
}

impl Nazad {
    fn new(x: f32) -> Self {
        Nazad { b: [x; N_D], i: 0 }
    }

    fn step(&mut self, x: f32, q: f32) -> f32 {
        self.i = (self.i + 1) % N_D;
        if let Some(c) = self.b.get_mut(self.i) {
            *c = x;
        }
        let k = q as usize;
        let f = q - k as f32;
        let at = |j: usize| self.b.get((self.i + N_D - j) % N_D).copied().unwrap_or(x);
        at(k) * (1.0 - f) + at(k + 1) * f
    }
}

/// Куда едет рука: −1, 0, +1. Дрожь сигнала (наводка, моргнувший контакт) — не движение: пока путь ходит вокруг места в
/// пределах `drozh` и не быстрее `v_b`, рука стоит. Нужно только для решений (трение, стук) — сам путь повторяет ручку без
/// люфта. 23.12: на верхних 75–95 % хода ручка стола моргала на 0.5 %, рябь пути 0.15 % читалась как «туда-обратно», трение
/// меняло знак (±1 В) 24 раза в секунду, заслонка качалась, сторож выключил мост.
#[derive(Clone, Copy, Debug, Default)]
struct Kuda {
    d: f32,
    /// Едем — дальняя точка по ходу; стоим — место стоянки.
    yak: f32,
    /// Едем медленнее `v_st`, мс.
    tih: u8,
}

impl Kuda {
    fn step(&mut self, x: f32, v: f32, vd: f32, c: &NCfg) {
        if self.d == 0.0 {
            // место стоянки ползёт за рукой не быстрее v_st
            self.yak += (x - self.yak).clamp(-c.v_st * DT, c.v_st * DT);
            if (x - self.yak).abs() > c.drozh || v.abs() > c.v_b {
                self.d = if v.abs() > c.v_b { sgn(v) } else { sgn(x - self.yak) };
                (self.yak, self.tih) = (x, 0);
            }
            return;
        }
        if (x - self.yak) * self.d > 0.0 {
            self.yak = x;
        }
        if (self.yak - x) * self.d > c.drozh || v * self.d < -c.v_b {
            (self.d, self.yak, self.tih) = (-self.d, x, 0);
        }
        self.tih = if v.abs() < c.v_st && vd.abs() < c.v_st { self.tih.saturating_add(1) } else { 0 };
        if self.tih >= 2 {
            (self.d, self.yak) = (0.0, x);
        }
    }
}

/// Счётчики защит.
#[derive(Clone, Copy, Debug, Default)]
struct Ohrana {
    run_t: u16,
    stuck_t: u16,
    /// Не идёт: ждать ещё, мс; неудач подряд.
    pauza: u16,
    neud: u8,
    /// «Качается»: сумма ошибки за 8 мс; крайняя точка нынешнего размаха и его сторона; разворотов за окно; мс в окне.
    k_sum: f32,
    k_n: u16,
    k_ext: f32,
    k_up: bool,
    k_raz: u8,
    k_t: u16,
}

/// Стук в покое.
#[derive(Clone, Copy, Debug, Default)]
struct Stuk {
    /// Идёт, мс осталось; ждём после него, мс; длина и сторона последнего; место до него; ждёт замера.
    t: u8,
    w: u8,
    n: u8,
    dir: f32,
    x0: f32,
    izm: bool,
    /// Сколько проходит за n² мс², вверх и вниз, %/мс² — учится.
    g: [[f32; N_G]; 2],
    g0: f32,
    /// Стуков подряд; из них без толку. Путь в начале взгляда; ждём, пока рука доползёт, мс.
    podr: u8,
    pust: u8,
    xv: f32,
    xlo: f32,
    xhi: f32,
    zd: u8,
    /// Стоим тихо (ни хода, ни стука), мс.
    tiho: u16,
    /// Сила этого удара, долей F, и во сколько раз он дальше, чем силой `st_a`.
    a: f32,
    r2: f32,
}

/// Регулятор. Вызовы — как у `zaslonka::V3`: `step`, `journal`, `seen`, `fault`.
#[derive(Clone, Debug)]
pub struct Nazhim {
    pub sense: Sense,
    cfg: NCfg,
    pp: Passport,
    n: usize,
    tw: f32,
    dead: f32,
    hf_max: f32,
    kp: f32,
    put: Put,
    kuda: Kuda,
    hx: Nazad,
    hv: Nazad,
    th: [f32; N_OM],
    th_i: usize,
    /// Скорость, сглаженная на ~4 мс; ошибка и место после выдержки; длина выдержки, мс.
    os: f32,
    /// Скорость пути, сглаженная на ~32 мс (рябь ручки в ней гаснет): по ней — длина выдержки.
    vs: f32,
    es: f32,
    ts: f32,
    vyd: f32,
    /// Нажим на ходу: идёт; сторона; накоплено; добавка на срыв; у упора «закрыто» — поданное удержание, В.
    na: bool,
    dir: f32,
    q: f32,
    r: f32,
    st: Stuk,
    /// Выбег после снятия: мёртвое + выбег из паспорта, с.
    tst: f32,
    h_up: f32,
    m: f32,
    oh: Ohrana,
    init: bool,
    tg: f32,
    fault: Option<Otkaz>,
    last: Option<Sensed>,
    jr: Journal,
}

impl Nazhim {
    pub fn new(pp: Passport, cfg: NCfg) -> Self {
        let dy = pp.dynm;
        let mp = &pp.map;
        let pos = |x: f32| x.is_finite() && x > 0.0;
        let mut hf_max = 0.0f32;
        for i in 0..NB {
            let p = i as f32 * STEP;
            let x = pp.hold(p).abs() + pp.fric(p).max(0.0);
            if x.is_finite() {
                hf_max = hf_max.max(x);
            }
        }
        let ok = pos(dy.j)
            && pos(dy.d)
            && dy.dm.is_finite()
            && dy.dm >= 0.0
            && (mp.r1_open - mp.r1_closed).abs() > 1.0
            && (mp.r2_open - mp.r2_closed).abs() > 1.0
            && mp.lh.is_finite()
            && pos(mp.fric)
            && pos(pp.r_nom)
            && pos(hf_max);
        let tau = if ok { dy.j / (dy.d + dy.dm) * 1e3 } else { 16.0 };
        let t = (0.75 * tau).clamp(8.0, 24.0);
        let n = if cfg.n_ms > 0 { cfg.n_ms as usize } else { (t + 0.5) as usize };
        let mut sense = Sense::new();
        sense.primary = cfg.primary;
        // стук: разгон силой A·F против трения хода (~0.75 F), потом выбег — путь ~ g·n²
        let (a1, a2) = if ok { ((cfg.st_a - KT) * mp.fric / dy.j, KT * mp.fric / dy.j) } else { (1.0, 1.0) };
        let g0 = 0.5 * a1 * (1.0 + a1 / a2) * 1e-6;
        let vyb = if pos(pp.coast_ms) { pp.coast_ms.min(8.0) } else { 3.0 };
        Nazhim {
            sense,
            cfg,
            pp,
            n,
            tw: if cfg.tw_ms > 0.0 { cfg.tw_ms } else { t } * 1e-3,
            dead: if dy.dead_ms.is_finite() { dy.dead_ms.clamp(0.0, N_D as f32 - 1.5) } else { 0.0 },
            hf_max,
            kp: if ok { dy.j * 1600.0 } else { 0.0 }, // как у старого: J·40²
            put: Put::new(n, 0.0),
            kuda: Kuda::default(),
            hx: Nazad::new(0.0),
            hv: Nazad::new(0.0),
            th: [0.0; N_OM],
            th_i: 0,
            os: 0.0,
            vs: 0.0,
            es: 0.0,
            ts: 0.0,
            vyd: 1.0,
            na: false,
            dir: 1.0,
            q: 0.0,
            r: 0.0,
            st: Stuk { g: [[g0; N_G]; 2], g0, ..Stuk::default() },
            tst: (vyb + if dy.dead_ms.is_finite() { dy.dead_ms.clamp(0.0, 6.0) } else { 0.0 }) * 1e-3,
            h_up: 0.0,
            m: 1.0,
            oh: Ohrana::default(),
            init: false,
            tg: 0.0,
            fault: if ok { None } else { Some(Otkaz::Zas(Fault::Passport)) },
            last: None,
            jr: Journal { m: 1.0, boost: 1.0, frame_est: f32::NAN, n: n as f32, ..Journal::default() },
        }
    }

    pub fn fault(&self) -> Option<Otkaz> {
        self.fault
    }

    /// Вход регулятора на прошлом такте (после сверки датчиков), % хода.
    pub fn seen(&self) -> f32 {
        self.last.map_or(f32::NAN, |s| s.p)
    }

    pub fn journal(&self) -> Journal {
        self.jr
    }

    pub fn m(&self) -> f32 {
        self.m
    }

    /// Одно среднее пути, мс (взгляд вперёд — столько же, если не задан).
    pub fn n(&self) -> usize {
        self.n
    }

    fn trip(&mut self, f: Otkaz) -> Drive {
        self.fault = Some(f);
        if let Otkaz::Zas(z) = f {
            self.jr.event = Some(z);
        }
        self.jr.ev |= ev::FAULT;
        self.jr.u = 0.0;
        Drive::Off
    }

    /// Такт 1 мс: рука (% хода, СЫРАЯ — без фильтра и гистерезиса), коды датчиков 1 и 2, бортсеть -> что делать мосту.
    pub fn step(&mut self, ruka: f32, raw1: f32, raw2: f32, vbat: f32) -> Drive {
        self.jr.ev = 0;
        if self.fault.is_some() {
            return Drive::Off;
        }
        let s = self.sense.step(&self.pp.map, raw1, raw2);
        self.last = Some(s);
        if let Some(f) = s.fault {
            return self.trip(Otkaz::Zas(Fault::of(f)));
        }
        let th = s.p;
        if ruka.is_finite() {
            self.tg = ruka.clamp(0.0, 100.0);
        }
        if !self.init {
            // начинаем с того места, где заслонка стоит: без рывка
            let x = th.clamp(0.0, 100.0);
            if !ruka.is_finite() {
                self.tg = x;
            }
            self.put = Put::new(self.n, x);
            self.kuda = Kuda { yak: x, ..Kuda::default() };
            (self.hx, self.hv) = (Nazad::new(x), Nazad::new(0.0));
            self.th = [th; N_OM];
            self.init = true;
        }
        let (c, dy) = (self.cfg, self.pp.dynm);
        let vbat = if vbat.is_finite() && vbat > 0.0 { vbat } else { 12.0 };
        let u_net = 0.95 * vbat;

        // 1. ПУТЬ
        let v_max = (c.eta * (u_net - self.m * self.hf_max) / (dy.d + self.m * dy.dm)).clamp(200.0, 2000.0);
        self.put.step(self.tg, v_max);
        let (x, v, a) = (self.put.x, self.put.v, self.put.a);
        // заслонка отвечает через мёртвое время: сравниваем её с тем, что просили тогда
        let (xd, vd) = (self.hx.step(x, self.dead), self.hv.step(v, self.dead));
        let old = self.th.get(self.th_i).copied().unwrap_or(th);
        if let Some(q) = self.th.get_mut(self.th_i) {
            *q = th;
        }
        self.th_i = (self.th_i + 1) % N_OM;
        let om = (th - old) / (N_OM as f32 * DT);
        self.os += (om - self.os) / 4.0;
        let e = xd - th;
        let ev_ = e + (vd - om) * self.tw;
        self.vs += (vd - self.vs) / 32.0;
        self.kuda.step(x, v, vd, &c);
        let stoim = if c.drozh > 0.0 { self.kuda.d == 0.0 } else { v.abs() < c.v_st && vd.abs() < c.v_st };
        let upor = stoim && x <= self.pp.map.lh + 0.1 && th <= self.pp.map.lh + 0.6;

        // 2. ВЫДЕРЖКА: стоим — смотрим дольше (смаз не больше пикселя), едем — коротко
        if stoim {
            let vv = if c.drozh > 0.0 { self.vs } else { vd };
            self.vyd = (self.vyd + 1.0).min(c.vyd).min((c.px / (vv.abs() * DT + 1e-9)).max(16.0));
            self.es += (e - self.es) / self.vyd;
            self.ts += (th - self.ts) / self.vyd;
        } else {
            self.es += (ev_ - self.es) / 8.0;
        }

        // 3. НАЖИМ на ходу, СТУК в покое
        let s = if upor {
            self.pokoy();
            self.na = false;
            0.0
        } else if stoim {
            self.stuk(e, xd)
        } else {
            self.nazhim(e, ev_, v)
        };

        // 4. ВОЛЬТЫ
        let h = if upor {
            // стоим на упоре «закрыто»: держать нечего, пружина прижимает сама
            self.h_up -= self.h_up.clamp(-0.05, 0.05);
            self.h_up
        } else {
            self.h_up = self.pp.hold(x);
            self.h_up
        };
        // магниты — по настоящему месту с упреждением на мёртвое время; на быстром ходу гаснут (как у старого)
        let mag = if self.pp.cog_ok() && !upor {
            let v1 = (self.pp.cog_per / (8.0 * (self.dead * DT).max(1e-3))).clamp(50.0, 400.0);
            self.pp.cog((th + om * self.dead * DT).clamp(0.0, 100.0)).0 * (2.0 - om.abs() / v1).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let f = self.pp.fric(x);
        let p = dy.j * a + dy.dm * v + h + mag;
        let u_ff = self.m * (p + f * s) + dy.d * v;
        let u_fb = if upor { 0.0 } else { self.m * self.kp * e };
        let raw = u_ff + u_fb;
        // пределы — как у старого: окно тока по модели и бортсеть
        let w = c.i_lim * self.pp.r_nom;
        let (lo, hi) = ((dy.d * om - w).max(-u_net), (dy.d * om + w).min(u_net));
        let u = if lo <= hi { raw.max(lo).min(hi) } else { raw.max(-u_net).min(u_net) };
        if !u.is_finite() || !raw.is_finite() {
            return self.trip(Otkaz::NeChislo);
        }
        let clipped = u != raw;

        // 5. УЧЁБА: на ходу жмём больше, чем просит трение, — мотор слабее, чем мы думали (нагрев, борт)
        if c.uch_s > 0.0 && !clipped && v.abs() > 30.0 && x > 6.0 && x < 90.0 && e.abs() < 3.0 {
            let pp = p + f * sgn(v);
            let r = f * (s - sgn(v)) * self.m + u_fb;
            self.m = (self.m + DT / c.uch_s * r * pp / (pp * pp + 1.0)).clamp(c.m_lo, c.m_hi);
        }

        self.zhurnal(x, v, a, xd, vd, om, s, f, h, mag, u_ff, u_fb, u, clipped, stoim, upor, v_max, u_net);
        if let Some(o) = self.storozh(xd, th) {
            return self.trip(o);
        }
        Drive::Volts(u)
    }

    /// Стук забыть (путь поехал или стоим на упоре): выученную длину оставить.
    fn pokoy(&mut self) {
        let g = self.st.g;
        self.st = Stuk { g, g0: self.st.g0, ..Stuk::default() };
        (self.vyd, self.q, self.r) = (1.0, 0.0, 0.0);
        (self.oh.pauza, self.oh.neud) = (0, 0);
    }

    /// Едем: трение по ходу пути, связь с запасом по фазе, накопленное. Заслонка встала, а путь ушёл — добавка на срыв;
    /// покатилась — добавку снять. -> доля трения s.
    fn nazhim(&mut self, e: f32, ev_: f32, v: f32) -> f32 {
        let c = self.cfg;
        if !self.na {
            self.pokoy();
            self.na = true;
            self.dir = self.hod(v);
            self.es = e;
        }
        if self.es * self.dir <= 0.0 {
            self.q = 0.0;
            self.dir = sgn(self.es);
        }
        if self.es.abs() > 0.5 * c.px {
            self.q = (self.q + c.rq * DT * sat(self.es.abs() / c.e0)).min(Q_MAX);
        }
        let d = self.hod(v);
        if self.os * d < 4.0 && e * d > c.px {
            self.r = (self.r + c.rs * DT).min(1.0);
        } else if self.os * d > 8.0 || e * d <= 0.0 {
            self.r = 0.0;
        }
        // рука чуть отступила (в пределах дрожи) — трение не переворачивать, просто не толкать
        let vt = if c.drozh > 0.0 && v * d <= 0.0 { 0.0 } else { v };
        self.tren(v) * sat(vt / 2.0) + sat(ev_ / c.e0) + self.dir * self.q + d * self.r
    }

    /// Сторона хода.
    fn hod(&self, v: f32) -> f32 {
        if self.cfg.drozh > 0.0 && self.kuda.d != 0.0 { self.kuda.d } else { sgn(v) }
    }

    /// Трение хода при скорости `v`, долей F: у остановки растёт почти до залипания.
    fn tren(&self, v: f32) -> f32 {
        let c = self.cfg;
        let q = 1.0 / (1.0 + (v / c.vst) * (v / c.vst));
        c.kv + (c.kst - c.kv) * q * q
    }

    /// Стоим: катится — довести до места с учётом выбега; встала не там — стукнуть, подождать, посмотреть, стукнуть слабее.
    fn stuk(&mut self, e: f32, xd: f32) -> f32 {
        let c = self.cfg;
        if self.na {
            // путь только что встал
            (self.na, self.q, self.r) = (false, 0.0, 0.0);
            self.vyd = 1.0;
        }
        self.oh.pauza = self.oh.pauza.saturating_sub(1);
        self.st.tiho = self.st.tiho.saturating_add(1);
        if self.st.t > 0 {
            self.st.t -= 1;
            (self.vyd, self.es) = (1.0, e);
            if self.st.t == 0 {
                (self.st.w, self.st.izm) = (c.st_w, true);
            }
            return self.st.dir * self.st.a;
        }
        if self.st.w > 0 {
            self.st.w -= 1;
            (self.vyd, self.es) = (1.0, e);
            return 0.0;
        }
        if self.os.abs() > 6.0 {
            // ещё катится: толкать по ходу, пока с выбегом не дотягивает
            (self.vyd, self.es) = (1.0, e);
            let d = sgn(self.os);
            return if (e - self.os * self.tst) * d > 0.0 { d * self.tren(self.os) } else { 0.0 };
        }
        self.st.zd = self.st.zd.saturating_add(1);
        if self.vyd <= 2.0 {
            (self.st.xv, self.st.xlo, self.st.xhi) = (xd, xd, xd);
        }
        (self.st.xlo, self.st.xhi) = (self.st.xlo.min(xd), self.st.xhi.max(xd));
        // ручка рябит — смотреть дольше (за 48 мс рябь 20–50 Гц усредняется) и не стучать за ней
        let ryab = if c.drozh > 0.0 { self.st.xhi - self.st.xlo } else { 0.0 };
        if ryab > 0.05 && self.vyd < 48.0 {
            return 0.0;
        }
        if self.vyd < f32::from(c.st_s) {
            return 0.0;
        }
        let i = usize::from(self.st.dir < 0.0);
        if self.st.izm {
            // сколько прошла от прошлого стука -> длина следующего
            self.st.izm = false;
            let d = (self.ts - self.st.x0) * self.st.dir;
            let n2 = f32::from(self.st.n) * f32::from(self.st.n) * self.st.r2;
            let mest = if c.toch { mesto(self.st.x0) } else { 0 };
            let g0 = self.st.g0;
            if let Some(g) = self.st.g.get_mut(i).and_then(|t| t.get_mut(mest)) {
                *g = if d > 0.02 { *g + 0.4 * (d / n2 - *g) } else { *g * 0.7 };
                *g = g.clamp(0.1 * g0, 4.0 * g0);
            }
            self.st.pust = if d > 0.02 { 0 } else { self.st.pust.saturating_add(1) };
            if self.st.pust >= c.st_max {
                self.oh.pauza = match self.oh.neud {
                    0 => 300,
                    1 => 1000,
                    _ => 3000,
                };
                self.oh.neud = self.oh.neud.saturating_add(1);
                self.st.pust = 0;
                self.jr.ev |= ev::FIN_GIVEUP;
            }
        }
        // много стуков подряд — довольствоваться вдвое, вчетверо меньшей точностью, а не дёргаться вокруг места
        let dop = match self.st.podr {
            0..=5 => 1.0,
            6..=11 => 2.0,
            _ => 4.0,
        };
        // встала и давно тихо — просыпаться только на настоящий уход, а бить потом всё равно в самое место
        let px = if c.prosn > 0.0 && self.st.tiho > c.davno { c.prosn.max(c.px * dop) } else { c.px * dop };
        if self.es.abs() <= px + if ryab > 0.05 { 0.5 * ryab } else { 0.0 } {
            if self.vyd >= c.vyd {
                (self.st.podr, self.oh.neud) = (0, 0);
            }
            return 0.0;
        }
        if self.oh.pauza > 0 {
            return 0.0;
        }
        if (xd - self.st.xv).abs() > c.polz && self.es.abs() < c.zhd && self.st.zd < c.zhd_ms {
            // рука ещё ползёт: посмотреть заново
            (self.vyd, self.es) = (1.0, e);
            return 0.0;
        }
        let d = sgn(self.es);
        let g = self.st.g.get(usize::from(d < 0.0)).and_then(|t| t.get(if c.toch { mesto(self.ts) } else { 0 })).copied().unwrap_or(self.st.g0);
        // путь удара ~ g·n²·(A − k)·A: целые мс — вниз, остаток добираем силой (целыми мс вышло бы 0.07 или 0.13, а надо 0.10)
        let nn = crate::zaslonka::sqrt(c.cel * self.es.abs() / g.max(1e-6)).clamp(1.0, 14.0);
        let n = if c.toch { nn } else { nn + 0.5 } as u8;
        let r = if c.toch { nn / f32::from(n) } else { 1.0 };
        let a = 0.5 * (KT + crate::zaslonka::sqrt(KT * KT + 4.0 * r * r * c.st_a * (c.st_a - KT)));
        self.st = Stuk { a, r2: r * r, t: n - 1, w: 0, n, dir: d, x0: self.ts, podr: self.st.podr.saturating_add(1), zd: 0, tiho: 0, ..self.st };
        if n == 1 {
            (self.st.w, self.st.izm) = (c.st_w, true);
        }
        self.jr.corrections = self.jr.corrections.saturating_add(1);
        self.jr.ev |= ev::MICRO_START;
        (self.vyd, self.es) = (1.0, e);
        d * a
    }

    /// Сторож: «убегает» / «застряла» — как у старого; «качается» — частые развороты ошибки.
    fn storozh(&mut self, xd: f32, th: f32) -> Option<Otkaz> {
        let c = self.cfg;
        let o = &mut self.oh;
        o.run_t = if th - xd > c.run_e { o.run_t.saturating_add(1) } else { 0 };
        o.stuck_t = if xd - th > c.stuck_e { o.stuck_t.saturating_add(1) } else { 0 };
        if o.run_t > c.run_ms {
            return Some(Otkaz::Zas(Fault::RunAway));
        }
        if o.stuck_t > c.stuck_ms {
            return Some(Otkaz::Zas(Fault::Stuck));
        }
        o.k_sum += xd - th;
        o.k_n += 1;
        if o.k_n >= 8 {
            let e8 = o.k_sum / 8.0;
            (o.k_sum, o.k_n) = (0.0, 0);
            let back = if o.k_up { o.k_ext - e8 } else { e8 - o.k_ext };
            if back > c.kach {
                (o.k_up, o.k_ext) = (!o.k_up, e8);
                o.k_raz = o.k_raz.saturating_add(1);
            } else if back < 0.0 {
                o.k_ext = e8;
            }
            if o.k_raz >= c.kach_n {
                return Some(Otkaz::Kachaet);
            }
            o.k_t += 8;
            if o.k_t >= 512 {
                (o.k_t, o.k_raz) = (0, 0);
            }
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    fn zhurnal(
        &mut self,
        x: f32,
        v: f32,
        a: f32,
        xd: f32,
        vd: f32,
        om: f32,
        s: f32,
        f: f32,
        h: f32,
        mag: f32,
        u_ff: f32,
        u_fb: f32,
        u: f32,
        clipped: bool,
        stoim: bool,
        upor: bool,
        v_max: f32,
        u_net: f32,
    ) {
        let (m, dy, na) = (self.m, self.pp.dynm, self.na);
        let j = &mut self.jr;
        (j.r_ref, j.v_ref) = (xd, vd);
        j.plan = PlanOut { x: xd, v: vd, a, on_ref: stoim && !na };
        (j.u_ff, j.u_fb, j.u, j.clipped, j.m, j.omega) = (u_ff, u_fb, u, clipped, m, om);
        (j.v_max, j.u_net, j.theta_avg) = (v_max, u_net, xd - self.es);
        (j.to, j.rest, j.sfr) = (x, stoim && self.st.t == 0, s);
        (j.fin_on, j.fin) = (self.st.t > 0, m * f * (self.dir * self.q + sgn(v) * self.r));
        (j.u_h, j.u_fr, j.u_dyn, j.u_mag) = (m * h, m * f * s, m * (dy.j * a + dy.dm * v) + dy.d * v, m * mag);
        j.cog = mag;
        j.fl = [
            (stoim && !na, fl::REST),
            (!stoim, fl::MOVING),
            (self.st.t > 0, fl::MICRO),
            (na && self.dir > 0.0, fl::FIN_UP),
            (na && self.dir < 0.0, fl::FIN_DN),
            (upor, fl::LH_REST),
            (stoim, fl::STILL),
            (clipped, fl::CLIPPED),
        ]
        .iter()
        .fold(0, |w, &(q, b)| if q { w | b } else { w });
    }
}
