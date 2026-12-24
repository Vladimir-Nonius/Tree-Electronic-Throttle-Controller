//! Стол заслонки — прошивка-пульт (docs/tz.md), ред. 2: датчики + мост со сторожем.
//!
//! Подключение (стенд TETC: заслонка и ручка KTM 690, датчики Холла от 5 В через делители 9.1к / 18к):
//!   заслонка X36: 1, 2 — мотор; 3 — земля; 4 (TPS1) -> PA1; 5 — +5 В; 6 (TPS2) -> PA2
//!   ручка X35: 1 (APS1) -> PA3; 4 (APS2) -> PA5; 2, 5 — земля; 3, 6 — +5 В
//!   мост TA6586: PB7 (TIM4 CH2) — вход, который открывает; PB8 (TIM4 CH3) — который закрывает; оба открытым стоком, подтянуты
//!   к 5 В. Мотор не в ту сторону — калибровка скажет Polarity: поменять провода мотора.
//!
//! Мост TA6586: оба входа L — свободен («открыто»); оба H — тормоз; один H — едет в его сторону.
//! ШИМ: ведущий вход H всегда, второй H в паузе -> чередуем «едем» и «тормоз»; не выше 1 кГц, мост греется.
//!
//! Сторож пульта (всё — «открыто»):
//!   1. скважность f/b не больше 30 %; больше — только `pulse`, не дольше 200 мс;
//!   2. 1 с без команд при включённом моторе;
//!   3. датчик заслонки вне [2 %, 98 %] шкалы;
//!   4. при старте — «открыто», и само ничего не едет: ждём KEY или команду.
//! В калибровке и под регулятором сторожат они сами (`zaslonka.rs`, `nazhim.rs`).

#![no_std]
#![no_main]

use core::cell::{Cell, RefCell};
use core::fmt::Write as _;

use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::pipe::Pipe;
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::gpio::{Input, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::{Config, bind_interrupts, peripherals};
use embassy_time::{Duration, Instant, Ticker};
use embassy_usb::Builder;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use heapless::{String, Vec};
// 15.12: ядро — один файл DBW_CODE_DEV/core/src/zaslonka.rs (калибровка, регулятор v3, паспорт, повтор на компе)
use dbw_core::zaslonka::{self as zas, CalIn, Calib2, Config2, Diag, Drive, Passport, V3, V3Cfg};
// 23.12, проба 3: регулятор «нажим» рядом со старым (`proba 3` / `proba 0`, вслепую — `slep 1`)
use dbw_core::nazhim::{NCfg, Nazhim};
// 24.12: калибровка ходом — инерция, ЭДС, задержка, трение и пружина из быстрых ходов (сама после `cal`, или `hody`)
use dbw_core::hody::Hody;

/// Кто рулит в прогоне: старый регулятор, проба 3 или она же в руках калибровки ходом (ручку «крутит» калибровка). Вызовы одинаковые.
#[allow(clippy::large_enum_variant)]
enum Reg {
    Star(V3),
    Naz(Nazhim),
    Hod(Hody),
}

impl Reg {
    fn step(&mut self, t: f32, r1: f32, r2: f32, vbat: f32) -> Drive {
        match self {
            Reg::Star(v) => v.step(t, r1, r2, vbat),
            Reg::Naz(v) => v.step(t, r1, r2, vbat),
            Reg::Hod(v) => v.step(r1, r2, vbat),
        }
    }
    fn journal(&self) -> zas::Journal {
        match self {
            Reg::Star(v) => v.journal(),
            Reg::Naz(v) => v.journal(),
            Reg::Hod(v) => v.journal(),
        }
    }
    fn seen(&self) -> f32 {
        match self {
            Reg::Star(v) => v.seen(),
            Reg::Naz(v) => v.seen(),
            Reg::Hod(v) => v.seen(),
        }
    }
    fn fault(&self) -> Option<&'static str> {
        match self {
            Reg::Star(v) => v.fault().map(|f| f.name()),
            Reg::Naz(v) => v.fault().map(|f| f.name()),
            Reg::Hod(v) => v.fault().map(|f| f.name()),
        }
    }
}

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

const OVERSAMPLE: u32 = 8;
/// 13.12 Keihin 690: наименьшее R мотора из замеров (3.5–5.6 Ом) — предохранитель тока (`r_nom` знакомства; регулятор
/// берёт R цепи из паспорта).
const R_KEIHIN: f32 = 3.5;
/// Числа пробы 3, вписанные руками 23.12 (J 1e-7, мёртвое 0.1 мс, D + Dm 1e-4) — теперь только для сравнения: `proba 5`, `slep 3`.
const RUKAMI: (u32, u32, u32) = (640, 25, 49);
/// 13.12: ноги моста поменяны местами (команда `inv`): «вперёд» = PB8.
static INV: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// 13.12 дрожь (дизер): амплитуда, мВ (0 — выкл.), и полупериод, мс; счётчик вызовов `apply_volts` (раз в такт).
/// 4 кГц показал: настоящее трение грязной Keihin 0.8 В, а 200 Гц «трясли» её и прятали трение до 0.53 — дрожь делаем
/// явной и отдельной от несущей. Знак момента дрожь не меняет и в среднем ноль: амплитуда ≤ |команды|.
static DITH_MV: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Полный период дрожи, мс (тактов): k = P/2 тактов вверх с амплитудой a·(P−k)/k, P−k тактов вниз с a — среднее 0
/// и при нечётном P (5 мс = ровно период 200 Гц: ω в v3 — разность за 5 мс, такая дрожь для неё невидима — гипотеза).
static DITH_HALF: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(8);
static DITH_N: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// 13.12: ШИМ «привод ↔ тормоз» (медленный спад: в паузе мотор закорочен) вместо «привод ↔ свободно» (команда `pm 1/0`).
static SLOW: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(true); // 13.12: по умолчанию тормоз
const MAX_DUTY: u32 = 30; // % для f/b
const MAX_PULSE_MS: u32 = 200;
const CMD_TIMEOUT_MS: u64 = 1000;
/// 16.12: рабочие настройки стола — при включении, сами (как набирались руками после каждой прошивки).
const BOOT_CMDS: [&str; 16] = [
    "vbat 132", "hz 1000", "hz2 0", "pm 1", "dith 0 8", "dead 46", "fil 40", "hys 15", "cogmap 1", "fva 8", "art 1",
    "adc 0", "pot 1", "vtrk 20", "q 10", "sk 20",
];
const TPS_MIN10: u32 = 20; // 2.0 %
const TPS_MAX10: u32 = 980; // 98.0 %
const SUM_MID10: u32 = 994; // 99.4 %
const SUM_TOL10: u32 = 30; // ±3.0 %

/// 14.12 ночь, АЦП по триггеру ШИМ (`adc 1`; docs/f411.md §8): буфер DMA2 потока 0 — TPS1, TPS2 через один ×8.
const SCAN_N: usize = 16;
/// Кольцо DMA: пачка — первые 16, размазанный замер (`adc 2`) — 2 × `SCAN_WIN` (до 80 пар).
const SCAN_MAX: usize = 160;
static SCAN_BUF: [core::sync::atomic::AtomicU16; SCAN_MAX] = [const { core::sync::atomic::AtomicU16::new(0) }; SCAN_MAX];
/// Режим АЦП: 0 — чтение по одному (embassy `blocking_read`, как было), 1 — пачка по триггеру ШИМ, 2 — размазанный.
static SCAN_MODE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// `adc 2`: окно, пар TPS1/TPS2 (пара ~13 мкс: 38 — ~0.5 мс); длина кольца сейчас; отброшено отсчётов.
static SCAN_WIN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(38);
static SCAN_LEN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(SCAN_N as u32);
static SCAN_REJ: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// `adc 2`: отсчёт дальше этого от среднего окна (12 бит) — выброс, не берём (~1 % хода; шум отсчёта ~2–5).
const SPREAD_TH: u32 = 24;
/// Точка замера в периоде ШИМ, % (`adcph`).
static SCAN_PH: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(70);
/// Счётчики скана с начала прогона: несвежих чтений, буфер в середине записи, переполнений (перезапуск скана).
static SCAN_STALE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static SCAN_MID: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static SCAN_OVR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Open,
    Brake,
    Fwd(u32),
    Back(u32),
}

impl Mode {
    fn tag(self) -> (&'static str, u32) {
        match self {
            Mode::Open => ("o", 0),
            Mode::Brake => ("k", 0),
            Mode::Fwd(d) => ("f", d),
            Mode::Back(d) => ("b", d),
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Cmd {
    None,
    Single,
    Help,
    HelpVse,
    Bad,
    Set(Mode),
    Pulse(Mode, u32),
    Hz(u32),
    Calib,
    /// 24.12: калибровка ходом (6 с быстрых ходов). `cal` запускает её сам.
    Hody,
    Reg,
    Track(u32, u32),
    Gains(u32, u32, u32, u32),
    Ulim(u32),
    Vbat(u32),
    /// 13.12: регулятор v3 по паспорту последнего `cal`: A % 3 с -> B % 3 с -> A % 3 с.
    Hold(u32, u32),
    /// 13.12: ручка газа -> v3 на S секунд (ХХ 5 %).
    Gas(u32),
    /// 13.12: «искусственная рука»: A 1 с, плавно к B за 3 с, B 1 с, плавно к A за 3 с, A 1 с.
    Ramp(u32, u32),
    Eta(u32),
    Dbig(u32),
    Dith(u32, u32),
    Hys(u32),
    Fil(u32),
    Dead(u32),
    /// 13.12 вечер: частота покоя и подстроек (ходы покоя, микроходы); большие ходы — на `hz`. 0 — одна частота.
    /// Второе — зона, %: частота покоя только пока точка удержания ниже (0 — везде).
    Hz2(u32, u32),
    /// 14.12: S-разгон v3 — сглаживание плана, мс (`plan_smooth_ms`; 0 — выкл.).
    Sk(u32),
    /// 14.12: карта когинга в знакомстве (из петли, время то же): 1 — да, 0 — нет.
    Cogmap(u32),
    /// 14.12 вечер, fin v2: скорость подхода, %/с (`fin_va`; 0 — v1, как было).
    Fva(u32),
    /// fin v2: доля добавки на срыве, % (`fin_cut`).
    Fcut(u32),
    /// Темп добавки, F в секунду (`fin_ramp`).
    Framp(u32),
    /// Доводка вниз: порог и конец (не ближе к цели), 0.01 % (`fin_dn_db`, `fin_dn_done`).
    Fdn(u32, u32),
    /// Доводка вверх: порог и конец, 0.01 % (`fin_db`, `fin_done`; конец < 0 — целиться выше цели).
    Fup(u32, i32),
    /// 14.12 ночь: ART — кэш и предвыборка флеша (1 — вкл, 0 — выкл, как оставляет embassy).
    Art(u32),
    /// АЦП: 1 — скан по триггеру ШИМ + DMA, 0 — чтение по одному (как было).
    Adc(u32),
    /// Точка замера скана в периоде ШИМ, %.
    Adcph(u32),
    /// `adc 2`: окно размазанного замера, пар TPS1/TPS2.
    Adcwin(u32),
    /// Поток 1 мс по USB (docs/potok.md): 1 — вкл, 0 — выкл.
    Pot(u32),
    /// 14.12 ночь, ручки карты конца хода (docs/konec-hoda.md, нестыковки 1–2): порог слежения окна, 0.1 %/с
    /// (`v_trk`, умолч. 2.0 %/с); квант команды в пороге правила 2, 0.01 % (`q_lsb`, умолч. 0.1 % — квант CAN MS3,
    /// у руки кванта нет).
    Vtrk(u32),
    Q(u32),
    /// 23.12: кто рулит в hold/gas/ramp: 0 — старый, 3 — проба 3 (ручка сырая, без fil/hys), 4 — она же, как прошита в 14:39.
    Proba(u32),
    /// 23.12: вслепую — каждый `gas` (и KEY) сам выбирает, парами в случайном порядке; кто был — `otkr`. 1 — старый и
    /// проба 3; 2 — проба 3 нынешняя и 14:39.
    Slep(u32),
    Otkr,
    /// 23.12: усиление пробы 3: e0 (0.01 %), рост нажима (F/с), доля трения по пути (%).
    Naz(u32, u32, u32),
    /// 23.12: пара чисел для пробы 3 по живым ходам: J (1e-7), мёртвое (0.1 мс), D + Dm (1e-4); 0 0 0 — из паспорта.
    Para(u32, u32, u32),
    /// 23.12: одно среднее пути пробы 3, мс (0 — ¾τ).
    Put(u32),
    /// 23.12: проверка ручки, N с, мотор выключен: моргания по обеим дорожкам.
    Ruchka(u32),
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::*;
        config.rcc.hse = Some(Hse { freq: Hertz(25_000_000), mode: HseMode::Oscillator });
        config.rcc.pll_src = PllSource::HSE;
        config.rcc.pll = Some(Pll {
            prediv: PllPreDiv::DIV25,
            mul: PllMul::MUL192,
            divp: Some(PllPDiv::DIV2),
            divq: Some(PllQDiv::DIV4),
            divr: None,
        });
        config.rcc.ahb_pre = AHBPrescaler::DIV1;
        config.rcc.apb1_pre = APBPrescaler::DIV2;
        config.rcc.apb2_pre = APBPrescaler::DIV1;
        config.rcc.sys = Sysclk::PLL1_P;
        config.rcc.mux.clk48sel = mux::Clk48sel::PLL1_Q;
    }
    let p = embassy_stm32::init(config);

    // Мост: ШИМ на TIM4, скважности 0 -> L,L («открыто») с первого такта.
    let mut pwm = SimplePwm::new(
        p.TIM4,
        None,
        // 09.12: мост распаян на PB7 (-> FI, нога 2) и PB8 (-> BI, нога 1), а не на PB6/PB7 из ТЗ.
        Some(PwmPin::new(p.PB7, OutputType::OpenDrain)), // TIM4 CH2; 13.12 v3: открытый сток + подтяжки к 5 В
        Some(PwmPin::new(p.PB8, OutputType::OpenDrain)), // TIM4 CH3
        None,
        Hertz(4000),
        CountingMode::EdgeAlignedUp,
    );
    pwm.ch2().set_duty_cycle_fully_off();
    pwm.ch3().set_duty_cycle_fully_off();
    pwm.ch2().enable();
    pwm.ch3().enable();
    // Решение владельца 09.12: этот TA6586 — не выше 1 кГц. Старт как в проверенной версии (4 кГц при нулевой
    // скважности — на ногах ровный ноль), затем сразу 1 кГц, как рабочая команда `hz 1000`.
    // 13.12 ночь: старт на 1 кГц — на 200 Гц мост берёт скважность раз в 5 мс и подменяет толчки v3 (прыжки у ХХ)
    pwm.set_frequency(Hertz(1000));
    let mut pwm_hz: u32 = 1000;
    // ПИД положения для `trk`: kp — 0.01 В/%, ki — 0.1 В/(%·с), ff — 0.1 В (постоянная подпорка против пружины),
    // kd — 0.001 В/(%/с) (демпфер по скорости)
    let (mut g_kp, mut g_ki, mut g_ff, mut g_kd): (u32, u32, u32, u32) = (10, 10, 30, 10);
    let mut v_eta: u32 = 70; // 13.12: как V3Cfg по умолчанию (в модели с R Keihin перелёт < 1 %)
    let mut v_hys: u32 = 0; // 13.12: гистерезис ручки, 0.01 %
    let mut v_fil: u32 = 10; // 13.12: фильтр ручки, мс
    let mut v_dbig: u32 = 100; // 13.12: порог «большой цели» окна покоя v3, 0.01 % (`dbig N`) // 13.12: v3 eta, % (`eta N`)
    let mut v_dead10: u32 = 0; // 13.12: мёртвое время для v3, 0.1 мс; 0 — из паспорта (`dead N`)
    let mut v_hz2: u32 = 0; // 13.12 вечер: частота покоя (`hz2 N`), 0 — выкл.
    let mut v_hz2z: u32 = 0; // 13.12 вечер: зона частоты покоя, % (`hz2 N Z`): выше — покой на `hz`; 0 — везде
    // 14.12: S-разгон v3, сглаживание плана, мс (`sk N`); 15.12 по умолчанию — как в zaslonka.rs (рабочая настройка)
    let mut v_sk: u32 = u32::from(V3Cfg::default().plan_smooth_ms);
    let mut v_cogmap: u32 = 1; // 14.12: карта когинга в знакомстве (`cogmap 0/1`); владелец: «в калибровку»
    // 14.12 вечер, fin v2 «подход на малой подаче» (по умолчанию — как V3Cfg): скорость подхода %/с (0 — v1), доля
    // добавки на срыве %, темп добавки F/с, доводка вниз — порог и конец, 0.01 %
    let d3 = V3Cfg::default();
    let mut v_vtrk: u32 = (d3.v_trk * 10.0 + 0.5) as u32; // 14.12 ночь: `vtrk N`, 0.1 %/с
    let mut v_q: u32 = (d3.q_lsb * 100.0 + 0.5) as u32; // `q N`, 0.01 %
    let mut v_fva: u32 = d3.fin_va as u32;
    let mut v_fcut: u32 = (d3.fin_cut * 100.0) as u32;
    let mut v_framp: u32 = d3.fin_ramp as u32;
    let mut v_fdn: (u32, u32) = ((d3.fin_dn_db * 100.0 + 0.5) as u32, (d3.fin_dn_done * 100.0 + 0.5) as u32);
    let mut v_fup: (u32, i32) = ((d3.fin_db * 100.0 + 0.5) as u32, (d3.fin_done * 100.0 + 0.5) as i32);
    let mut v_art: u32 = 0; // 14.12 ночь: ART (`art 0/1`); при старте — как оставляет embassy (выкл.)
    let mut v_pot: u32 = 1; // 14.12 ночь: поток 1 мс по USB (`pot 0/1`; docs/potok.md)
    // 23.12 проба 3: кто рулит; вслепую; что было в слепых прогонах (3 — новый, 0 — старый); усиление (e0, rq, kv)
    let n0 = NCfg::default();
    let mut v_proba: u32 = 3; // 24.12: после включения рулит новый
    let mut v_slep: u32 = 0;
    let mut slep_log: Vec<u8, 40> = Vec::new();
    let mut v_naz: (u32, u32, u32) = ((n0.e0 * 100.0 + 0.5) as u32, n0.rq as u32, (n0.kv * 100.0 + 0.5) as u32);
    let mut v_para: (u32, u32, u32) = (0, 0, 0); // 24.12: 0 — из калибровки; руками (23.12, рука, 47 ходов) были RUKAMI
    let mut v_put: u32 = 12;
    let mut g_ulim: u32 = 55; // потолок регулятора `trk`, 0.1 В (09.12: выше ~6 В мост бросает тянуть)
    let mut vbat_mv: u32 = 13_310; // аккумулятор; уточнить командой `vbat 12.4` (в 0.1 В: vbat 124)

    let mut led = Output::new(p.PC13, Level::High, Speed::Low);
    // 14.12 вечер: кнопка KEY Black Pill (PA0 -> земля при нажатии): газ рукой без компьютера (Володя у стола)
    let key = Input::new(p.PA0, Pull::Up);
    let mut adc = Adc::new(p.ADC1);
    let mut tps1 = p.PA1;
    let mut tps2 = p.PA2;
    let mut aps1 = p.PA3;
    let mut aps2 = p.PA5;

    let mut ep_out_buffer = [0u8; 256];
    let mut usb_cfg = usb::Config::default();
    usb_cfg.vbus_detection = false;
    let driver = Driver::new_fs(p.USB_OTG_FS, Irqs, p.PA12, p.PA11, &mut ep_out_buffer, usb_cfg);

    let mut config = embassy_usb::Config::new(0x0483, 0x5740);
    config.manufacturer = Some("ktm-bench");
    config.product = Some("ETB bench F411");
    config.serial_number = Some("bench-0");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    let mut config_descriptor = [0; 256];
    let mut bos_descriptor = [0; 256];
    let mut control_buf = [0; 64];
    let mut state = State::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buf,
    );
    let class = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();
    let (mut tx, mut rx) = class.split();
    // 14.12 ночь, поток 1 мс (docs/potok.md): строки тактов и метки прогона — очередь (без ожидания), текст — труба;
    // писатель USB один (`usb_out`): кадры не перемешаются с текстом
    let rows: Channel<NoopRawMutex, Item, ROWS_N> = Channel::new();
    let text: Pipe<NoopRawMutex, TEXT_N> = Pipe::new();

    // 16.12: плата работает и без компа (питание 5 В): управление (`control`) крутится всегда, связь с компом (`link`)
    // — отдельно. Без компа текст и кадры потока уходят в никуда — управление USB не ждёт.
    let log_hz: Cell<u32> = Cell::new(0);
    let cmd: Cell<Cmd> = Cell::new(Cmd::Help);
    let echo: RefCell<Vec<u8, 128>> = RefCell::new(Vec::new());
    let any_key: Cell<bool> = Cell::new(false); // любая принятая клавиша — стоп знакомства
    let linked: Cell<bool> = Cell::new(false); // комп на связи (порт открыт)

    let link = async {
        let mut tb = [0u8; 63];
        loop {
            let drain = async {
                loop {
                    let _ = select(rows.receive(), text.read(&mut tb)).await;
                }
            };
            select(tx.wait_connection(), drain).await;
            linked.set(true);
            rows.clear();
            text.clear();

            let reader = async {
                let mut buf = [0u8; 64];
                let mut line: String<32> = String::new();
                loop {
                    let Ok(n) = rx.read_packet(&mut buf).await else { return };
                    if n > 0 {
                        any_key.set(true);
                    }
                    let mut e = echo.borrow_mut();
                    for &b in &buf[..n] {
                        match b {
                            b'\r' | b'\n' => {
                                let _ = e.extend_from_slice(b"\r\n");
                                if !line.is_empty() {
                                    parse(line.trim(), &log_hz, &cmd);
                                    line.clear();
                                }
                            }
                            // x — мгновенно: стоп потока И мотор в «открыто».
                            b'x' if line.is_empty() => {
                                log_hz.set(0);
                                cmd.set(Cmd::Set(Mode::Open));
                                let _ = e.extend_from_slice(b"x\r\n");
                            }
                            0x08 | 0x7f => {
                                if line.pop().is_some() {
                                    let _ = e.extend_from_slice(b"\x08 \x08");
                                }
                            }
                            0x20..=0x7e => {
                                if line.push(b as char).is_ok() {
                                    let _ = e.push(b);
                                }
                            }
                            _ => {}
                        }
                    }
                }
            };

            // 14.12 ночь: единственный писатель USB — кадры потока первыми (порядок H, строки, E сохраняется), текст —
            // между кадрами; пачка кадров — меньше пакетов. Ошибка записи — связь пропала: сессия кончается, мотор «открыто»
            let usb_out = async {
                let mut fb = [0u8; 4 * FRAME_MAX];
                let mut tb = [0u8; 63];
                loop {
                    match select(rows.receive(), text.read(&mut tb)).await {
                        Either::First(it) => {
                            let mut len = frame(&it, &mut fb);
                            while len + FRAME_MAX <= fb.len() {
                                let Ok(it) = rows.try_receive() else { break };
                                len += fb.get_mut(len..).map_or(0, |b| frame(&it, b));
                            }
                            for ch in fb[..len].chunks(63) {
                                if tx.write_packet(ch).await.is_err() {
                                    return;
                                }
                            }
                        }
                        Either::Second(n) => {
                            if tx.write_packet(&tb[..n]).await.is_err() {
                                return;
                            }
                        }
                    }
                }
            };

            select(reader, usb_out).await;
            linked.set(false);
        }
    };

    let control = async {
        loop {
            let writer = async {
                let mut cur_hz = u32::MAX;
                let mut ticker = Ticker::every(Duration::from_millis(10));
                let mut out: String<512> = String::new();
                let mut mode = Mode::Open;
                let mut last_cmd = Instant::now();
                let mut pulse_end: Option<Instant> = None;
                let mut fault_reported = false;
                let mut pp_last: Option<Passport> = None; // 13.12: паспорт последнего удачного `cal` (до сброса)
                let mut pp_hod: Option<Passport> = None; // 24.12: он же с числами из ходов — для пробы 3 (старому — прежний: его D и F притёрты)
                let mut kb = Knopka::default(); // кнопка KEY в простое
                // 16.12: рабочие настройки при включении (по одной команде за такт)
                let mut boot_i = 0usize;
                loop {
                    let hz = log_hz.get();
                    if hz != cur_hz {
                        cur_hz = hz;
                        let period = if hz > 0 { 1_000_000 / hz as u64 } else { 10_000 };
                        ticker = Ticker::every(Duration::from_micros(period));
                        if hz > 0 && say(&text,"t_ms,raw1,raw2,tps1,tps2,sum,mode,duty\r\n").await.is_err() {
                            return;
                        }
                    }
                    ticker.next().await;
                    out.clear();

                    // эхо набранного
                    {
                        let mut e = echo.borrow_mut();
                        for &b in e.iter() {
                            let _ = out.push(b as char);
                        }
                        e.clear();
                    }

                    // датчики — каждый такт (сторожу нужны всегда)
                    let (r1, r2) = if scan_on() {
                        let sc = scan_read();
                        (sc.t1 / 16, sc.t2 / 16)
                    } else {
                        (read_avg(&mut adc, &mut tps1), read_avg(&mut adc, &mut tps2))
                    };
                    let p1 = pct10(r1);
                    let p2 = pct10(r2);
                    let sum = p1 + p2;
                    // 13.12 Keihin: датчики параллельные — сумма не постоянна, проверяем только обрыв/КЗ
                    let _ = (sum, SUM_MID10, SUM_TOL10);
                    let sensors_ok = (TPS_MIN10..=TPS_MAX10).contains(&p1) && (TPS_MIN10..=TPS_MAX10).contains(&p2);

                    // 16.12: при включении — рабочие настройки стола, те же команды, что набирались руками (через тот же
                    // разбор). 24.12: само ничего не едет — заслонка стоит, пока человек не нажал KEY или не дал команду
                    if let Some(line) = BOOT_CMDS.get(boot_i) {
                        if cmd.get() == Cmd::None {
                            parse(line, &log_hz, &cmd);
                            boot_i += 1;
                        }
                    }
                    // 24.12 (Володя): KEY — калибровка, ещё раз — рулит ручка (стоп — тоже KEY, внутри прогона); держать 3 с —
                    // калибровка заново
                    let ms = Instant::now().as_millis();
                    let nazh = kb.poll(key.is_low(), ms);
                    if boot_i >= BOOT_CMDS.len() && cmd.get() == Cmd::None {
                        match nazh {
                            Nazh::Raz if pp_last.is_some() => {
                                cmd.set(Cmd::Gas(0));
                                let _ = out.push_str("[KEY] рулит ручка\r\n");
                            }
                            Nazh::Raz | Nazh::Dolgo => {
                                cmd.set(Cmd::Calib);
                                let _ = out.push_str("[KEY] калибровка, заслонку не трогать\r\n");
                            }
                            Nazh::Net => {}
                        }
                    }
                    // светодиод: редко мигает — ждёт калибровки, горит — готов; калибровка — часто, рулит ручка — ровно
                    if pp_last.is_some() || ms % 1000 < 100 {
                        led.set_low();
                    } else {
                        led.set_high();
                    }
                    // команда
                    let c = cmd.replace(Cmd::None);
                    let mut want: Option<Mode> = None;
                    match c {
                        Cmd::None | Cmd::Single => {}
                        Cmd::Help => {
                            for t in HELP {
                                let _ = say(&text, t).await;
                            }
                        }
                        Cmd::HelpVse => {
                            let _ = out.push_str(
                                "\r\nСтол заслонки F411. s | log N | f N, b N (<=30%) | o | k | x=стоп всего\r\n\
                                 pulse f|b N ms (<=200мс) | hz N | cal = знакомство | vbat 133\r\n\
                                 KEY на плате: газ рукой (gas 0) / стоп | доводка: fva, fcut, framp, fup A B, fdn A B | sk N | art 0/1, adc 0/1/2, adcph N, adcwin N | pot 0/1 — поток 1 мс (+ кадр P для повтора на компе) | vtrk N (0.1 %/с), q N (0.01 %)\r\n\
",
                            );
                            let _ = say(&text, &out).await;
                            out.clear();
                            let _ = out.push_str("ПРОБА 3: proba 3 / proba 0 (старый) | proba 4 как в 14:39 | slep 1 / 2 / 3 вслепую (старый / 14:39 / числа руками), otkr — кто был | naz E0 RQ KV (0.01 %, F/с, %) | para J DEAD C (1e-7, 0.1 мс, 1e-4; 0 0 0 — паспорт) | put N | ruchka N\r\n");
                        }
                        Cmd::Bad => {
                            let _ = out.push_str("? (help)\r\n");
                        }
                        Cmd::Set(m) => {
                            want = Some(m);
                            pulse_end = None;
                        }
                        Cmd::Pulse(m, ms) => {
                            want = Some(m);
                            pulse_end = Some(Instant::now() + Duration::from_millis(ms as u64));
                        }
                        Cmd::Hz(f) => {
                            pwm_hz = f;
                            pwm.set_frequency(Hertz(f));
                            apply(&mut pwm, mode); // пересчитать скважность под новый период
                            if scan_on() {
                                scan_phase(); // точки замера — в отсчётах таймера, за новым периодом
                            }
                            let _ = write!(out, "hz {}\r\n", f);
                        }
                        Cmd::Reg => {
                            // диагностика: реальные уровни ног и регистры TIM4 (только чтение)
                            let gb = embassy_stm32::pac::GPIOB;
                            let t4 = embassy_stm32::pac::TIM4;
                            let idr = gb.idr().read().0;
                            let _ = write!(
                                out,
                                "PB6 {} PB7(FI) {} PB8(BI) {} | MODER {:08x} AFRL {:08x} AFRH {:08x}\r\n",
                                (idr >> 6) & 1, (idr >> 7) & 1, (idr >> 8) & 1,
                                gb.moder().read().0, gb.afr(0).read().0, gb.afr(1).read().0
                            );
                            let _ = write!(
                                out,
                                "TIM4 CR1 {:x} CCER {:x} CCMR1 {:x} CCMR2 {:x} PSC {} ARR {} CNT {} CCR2 {} CCR3 {}\r\n",
                                t4.cr1().read().0, t4.ccer().read().0, t4.ccmr_output(0).read().0, t4.ccmr_output(1).read().0,
                                t4.psc().read(), t4.arr().read().0, t4.cnt().read().0, t4.ccr(1).read().0, t4.ccr(2).read().0
                            );
                            // 14.12 ночь: скан АЦП (ADC1, DMA2 поток 0, TIM4 CH1/CH4) и ART
                            let a1 = embassy_stm32::pac::ADC1;
                            let s0 = embassy_stm32::pac::DMA2.st(0);
                            let _ = write!(
                                out,
                                "ADC SR {:x} CR1 {:x} CR2 {:x} SQR1 {:x} JSQR {:x} | DMA2 S0 CR {:x} NDTR {} LISR {:x} | TIM4 CCR1 {} CCR4 {} | FLASH ACR {:x}\r\n",
                                a1.sr().read().0, a1.cr1().read().0, a1.cr2().read().0, a1.sqr1().read().0, a1.jsqr().read().0,
                                s0.cr().read().0, s0.ndtr().read().ndt(), embassy_stm32::pac::DMA2.isr(0).read().0,
                                t4.ccr(0).read().0, t4.ccr(3).read().0, embassy_stm32::pac::FLASH.acr().read().0
                            );
                        }
                        Cmd::Ulim(n) => {
                            g_ulim = n;
                            let _ = write!(out, "ulim {}.{} В\r\n", n / 10, n % 10);
                        }
                        Cmd::Gains(kp, ki, ff, kd) => {
                            (g_kp, g_ki, g_ff, g_kd) = (kp, ki, ff, kd);
                            let _ = write!(out, "g kp {} ki {} ff {} kd {}\r\n", kp, ki, ff, kd);
                        }
                        Cmd::Track(a, b) => {
                            // ступеньки A -> B -> A по 1 с, ПИ 1 кГц, журнал каждый такт: t, задание, положение, U (мВ)
                            let (kp, ki, ff, kd) = (g_kp as f32 * 0.01, g_ki as f32 * 0.1, g_ff as f32 * 0.1, g_kd as f32 * 0.001);
                            let vbat = vbat_mv as f32 / 1000.0;
                            let _ = write!(out, "TRK {} -> {} -> {} %, kp {} ki {} ff {} kd {} ulim {}\r\nt,set,pos,u_mV\r\n", a, b, a, kp, ki, ff, kd, g_ulim);
                            if say(&text,&out).await.is_err() {
                                break;
                            }
                            out.clear();
                            any_key.set(false);
                            scan_begin();
                            let mut tk = Ticker::every(Duration::from_millis(1));
                            let mut integ: f32 = 0.0;
                            let mut pos_prev: f32 = -1.0;
                            let mut vel: f32 = 0.0; // %/с, сглаженная ~20 мс
                            let (mut n, mut sq, mut emax, mut nst): (u32, f32, f32, u32) = (0, 0.0, 0.0, 0);
                            let mut stop: Option<&str> = None;
                            for k in 0..3000u32 {
                                tk.next().await;
                                if any_key.get() {
                                    stop = Some("клавиша");
                                    break;
                                }
                                let (r1, r2) = tps16(&mut adc, &mut tps1, &mut tps2);
                                let (p1, p2) = (r1 * 1000 / 65_520, r2 * 1000 / 65_520);
                                if !(TPS_MIN10..=TPS_MAX10).contains(&p1) || !(TPS_MIN10..=TPS_MAX10).contains(&p2) {
                                    stop = Some("датчики");
                                    break;
                                }
                                // положение, % хода: 0 — упор «закрыто» (TPS1 90.5 %), 100 — «открыто» (6.7 %)
                                let pos = (905.0 - p1 as f32) / 838.0 * 100.0;
                                let set = if (1000..2000).contains(&k) { b } else { a } as f32;
                                if pos_prev < 0.0 {
                                    pos_prev = pos;
                                }
                                vel += 0.05 * ((pos - pos_prev) * 1000.0 - vel);
                                pos_prev = pos;
                                let e = set - pos;
                                // ff — постоянно «против пружины» (тянет к покою всегда в одну сторону), kd — тормоз по скорости
                                let mut u = ff + kp * e + integ - kd * vel;
                                let ul = g_ulim as f32 * 0.1;
                                if u > ul { u = ul } else if u < -ul { u = -ul }
                                if u.abs() < ul {
                                    integ += ki * e * 0.001; // антинасыщение: копим, только пока не упёрлись
                                }
                                apply_volts(&mut pwm, u, vbat);
                                // статистика: последние 0.5 с каждой ступеньки (после установления)
                                if k % 1000 >= 500 {
                                    nst += 1;
                                    sq += e * e;
                                    if e.abs() > emax { emax = e.abs(); }
                                }
                                n += 1;
                                let _ = write!(out, "{},{},{},{}\r\n", k, set as u32, (pos * 10.0) as i32, (u * 1000.0) as i32);
                                if out.len() > 400 {
                                    if say(&text,&out).await.is_err() {
                                        stop = Some("USB");
                                        break;
                                    }
                                    out.clear();
                                }
                            }
                            apply(&mut pwm, Mode::Open);
                            mode = Mode::Open;
                            let _ = say(&text,&out).await;
                            out.clear();
                            let rms = if nst > 0 { sqrt_f(sq / nst as f32) } else { 0.0 };
                            if let Some(r) = stop {
                                let _ = write!(out, "# TRK СТОП: {}\r\n", r);
                            }
                            let _ = write!(out, "# TRK итог: тактов {}, ошибка на полках (2-я половина секунды): СКО {}.{:02} %, макс {}.{:02} %\r\n",
                                n, rms as u32, ((rms * 100.0) as u32) % 100, emax as u32, ((emax * 100.0) as u32) % 100);
                            last_cmd = Instant::now();
                        }
                        Cmd::Vbat(mv) => {
                            vbat_mv = mv;
                            let _ = write!(out, "vbat {} мВ\r\n", mv);
                        }
                        Cmd::Eta(n) => {
                            v_eta = n;
                            let _ = write!(out, "v3 eta {} %\r\n", n);
                        }
                        Cmd::Hys(n) => {
                            v_hys = n;
                            let _ = write!(out, "ручка: гистерезис {}.{:02} %\r\n", n / 100, n % 100);
                        }
                        Cmd::Fil(n) => {
                            v_fil = n;
                            let _ = write!(out, "ручка: фильтр {} мс\r\n", n);
                        }
                        Cmd::Dith(a, h) => {
                            DITH_MV.store(a * 100, core::sync::atomic::Ordering::Relaxed);
                            DITH_HALF.store(h, core::sync::atomic::Ordering::Relaxed);
                            let _ = write!(out, "дрожь {}.{} В, период {} мс ({} Гц): вверх {} мс, вниз {} мс\r\n", a / 10, a % 10, h, 1000 / h, h / 2, h - h / 2);
                        }
                        Cmd::Dbig(n) => {
                            v_dbig = n;
                            let _ = write!(out, "v3 d_big {}.{:02} %\r\n", n / 100, n % 100);
                        }
                        Cmd::Dead(n) => {
                            v_dead10 = n;
                            let _ = write!(out, "v3 мёртвое {}.{} мс (0 = паспорт)\r\n", n / 10, n % 10);
                        }
                        Cmd::Hz2(n, z) => {
                            v_hz2 = n;
                            v_hz2z = z;
                            let _ = write!(out, "две частоты: большие ходы {} Гц, покой и подстройки {} Гц (0 = выкл), зона ниже {} % (0 = везде)\r\n", pwm_hz, n, z);
                        }
                        Cmd::Sk(n) => {
                            v_sk = n;
                            let _ = write!(out, "v3 S-разгон: сглаживание плана {} мс (0 = выкл, как было)\r\n", n);
                        }
                        Cmd::Cogmap(n) => {
                            v_cogmap = n;
                            let _ = write!(out, "карта когинга в знакомстве (из петли): {} (1 = да, 0 = нет)\r\n", n);
                        }
                        Cmd::Fva(n) => {
                            v_fva = n;
                            let _ = write!(out, "доводка: скорость подхода {} %/с (0 = v1, толчками)\r\n", n);
                        }
                        Cmd::Fcut(n) => {
                            v_fcut = n;
                            let _ = write!(out, "доводка v2: на срыве добавка x {} %\r\n", n);
                        }
                        Cmd::Framp(n) => {
                            v_framp = n;
                            let _ = write!(out, "доводка: темп добавки {} F/с\r\n", n);
                        }
                        Cmd::Vtrk(n) => {
                            v_vtrk = n;
                            let _ = write!(out, "v3 слежение окна: цель быстрее {}.{} %/с (умолч. 2.0) — точка = цель каждый такт\r\n", n / 10, n % 10);
                        }
                        Cmd::Q(n) => {
                            v_q = n;
                            let _ = write!(out, "v3 правило 2 (ход покоя вниз): порог r_down + {}.{:02} % (умолч. 0.10 — квант CAN MS3)\r\n", n / 100, n % 100);
                        }
                        Cmd::Proba(n) => {
                            v_proba = n;
                            v_slep = 0;
                            let _ = write!(out, "рулит {}; вслепую выкл\r\n", match n { 3 => "ПРОБА 3 (ручка сырая)", 4 => "ПРОБА 3, как в 14:39", 5 => "ПРОБА 3, числа руками", _ => "старый v3" });
                        }
                        Cmd::Slep(n) => {
                            v_slep = n;
                            slep_log.clear();
                            let _ = write!(out, "вслепую: {} (gas и KEY сами выбирают, парами; ответы — otkr)\r\n", n);
                        }
                        Cmd::Otkr => {
                            let _ = out.push_str("вслепую было:");
                            for (i, q) in slep_log.iter().enumerate() {
                                let _ = write!(out, " {}={}", i + 1, match *q { 3 => "новый", 4 => "новый-14:39", 5 => "числа-руками", _ => "старый" });
                            }
                            let _ = out.push_str("\r\n");
                        }
                        Cmd::Naz(a, b, c) => {
                            v_naz = (a, b, c);
                            let _ = write!(out, "проба 3: e0 {}.{:02} %, рост {} F/с, по пути {} %\r\n", a / 100, a % 100, b, c);
                        }
                        Cmd::Para(a, b, c) => {
                            v_para = (a, b, c);
                            let _ = write!(out, "проба 3: J {}e-7, мёртвое {}.{} мс, D+Dm {}e-4 (0 — паспорт)\r\n", a, b / 10, b % 10, c);
                        }
                        Cmd::Ruchka(n) => {
                            // мотор выключен; базовая линия — среднее за ~32 мс; моргание — отскок дальше 0.25 % от неё
                            mode = Mode::Open;
                            apply(&mut pwm, mode);
                            let _ = write!(out, "РУЧКА: {} с, мотор выключен. Крути и шевели провод.\r\n", n);
                            let _ = say(&text, &out).await;
                            out.clear();
                            let mut tk = Ticker::every(Duration::from_millis(1));
                            let (mut b, mut mor, mut oba, mut hu) = ([-1.0f32; 2], [0u32; 2], 0u32, [0.0f32; 2]);
                            let (mut zona, mut lo, mut hi) = ([0u32; 5], f32::MAX, f32::MIN);
                            for k in 0..n * 1000 {
                                tk.next().await;
                                if k % 250 == 0 {
                                    led.toggle();
                                }
                                let a1 = read_sum4x4(&mut adc, &mut aps1) as f32 * 3300.0 / 65_520.0;
                                let a2 = read_sum4x4(&mut adc, &mut aps2) as f32 * 3300.0 / 65_520.0;
                                // обе — в % хода первой дорожки (вторая — вдвое круче)
                                let x = [(a1 - 335.0) / 11.72, (a2 - 670.0) / 23.44];
                                let mut m = [false; 2];
                                for i in 0..2 {
                                    if b[i] < -0.5 {
                                        b[i] = x[i];
                                    }
                                    let d = x[i] - b[i];
                                    b[i] += d / 32.0;
                                    // быстрый поворот — не моргание: у него уходит и линия
                                    m[i] = d < -0.25 && d > -3.0;
                                    if m[i] {
                                        mor[i] += 1;
                                        hu[i] = hu[i].max(-d);
                                    }
                                }
                                if m[0] && m[1] {
                                    oba += 1;
                                }
                                if m[0] || m[1] {
                                    let z = (x[0] / 20.0).clamp(0.0, 4.0) as usize;
                                    zona[z] += 1;
                                }
                                lo = lo.min(x[0]);
                                hi = hi.max(x[0]);
                            }
                            led.set_low();
                            let _ = write!(out, "# РУЧКА: ход {:.0}..{:.0} %; мс ниже своей линии: дорожка 1 — {}, дорожка 2 — {}, обе сразу — {}; глубже всего {:.2} и {:.2} %; по местам 0-20-40-60-80-100: {} {} {} {} {}\r\n", lo, hi, mor[0], mor[1], oba, hu[0], hu[1], zona[0], zona[1], zona[2], zona[3], zona[4]);
                            last_cmd = Instant::now();
                        }
                        Cmd::Put(n) => {
                            v_put = n;
                            let _ = write!(out, "проба 3: путь 3x{} мс (0 — по паспорту)\r\n", n);
                        }
                        Cmd::Pot(n) => {
                            v_pot = n;
                            let _ = write!(out, "поток 1 мс по USB (кадры -> broker -> logs/potok): {} (1 = вкл, 0 = выкл)\r\n", n);
                        }
                        Cmd::Art(n) => {
                            v_art = n;
                            art_set(n == 1);
                            let _ = write!(out, "ART (кэш и предвыборка флеша): {} (1 = вкл, 0 = выкл, как оставляет embassy)\r\n", n);
                        }
                        Cmd::Adc(n) => {
                            use core::sync::atomic::Ordering::Relaxed;
                            if n >= 1 {
                                SCAN_MODE.store(n, Relaxed);
                                scan_start(n);
                                let ok = scan_sync();
                                if !ok {
                                    // снимок в момент сбоя (до остановки): был ли фронт сравнения TIM4 (SR: бит 1 — CH1, бит 4 — CH4),
                                    // стартовал ли АЦП (SR: бит 4 STRT, бит 5 OVR), сколько передач DMA (NDTR < 16)
                                    let (a1, s0, t4) = (embassy_stm32::pac::ADC1, embassy_stm32::pac::DMA2.st(0), embassy_stm32::pac::TIM4);
                                    let _ = write!(
                                        out,
                                        "сбой скана: ADC SR {:x} CR2 {:x} | DMA2 S0 CR {:x} NDTR {} LISR {:x} | TIM4 SR {:x} CCER {:x} CCR4 {} CNT {}\r\n",
                                        a1.sr().read().0, a1.cr2().read().0, s0.cr().read().0, s0.ndtr().read().ndt(),
                                        embassy_stm32::pac::DMA2.isr(0).read().0, t4.sr().read().0, t4.ccer().read().0,
                                        t4.ccr(3).read().0, t4.cnt().read().0
                                    );
                                    scan_stop();
                                    SCAN_MODE.store(0, Relaxed);
                                }
                                let _ = write!(out, "АЦП: {} -> DMA2: {}\r\n", if n == 2 { "размазанный замер (непрерывный скан)" } else { "пачка по TIM4 CH4" }, if ok { "идёт" } else { "НЕ ИДЁТ — назад на чтение по одному (reg — регистры)" });
                            } else {
                                scan_stop();
                                SCAN_MODE.store(0, Relaxed);
                                let _ = write!(out, "АЦП: чтение по одному (как было)\r\n");
                            }
                        }
                        Cmd::Adcwin(n) => {
                            use core::sync::atomic::Ordering::Relaxed;
                            SCAN_WIN.store(n, Relaxed);
                            if SCAN_MODE.load(Relaxed) == 2 {
                                scan_start(2);
                            }
                            let _ = write!(out, "АЦП размазанный: окно {} пар (~{} мкс)\r\n", n, n * 13);
                        }
                        Cmd::Adcph(n) => {
                            use core::sync::atomic::Ordering::Relaxed;
                            SCAN_PH.store(n, Relaxed);
                            if scan_on() {
                                scan_phase();
                            }
                            let _ = write!(out, "АЦП: точка замера {} % периода ШИМ\r\n", n);
                        }
                        Cmd::Fup(a, b) => {
                            v_fup = (a, b);
                            let _ = write!(out, "доводка вверх: порог {}.{:02} %, конец {} сотых % (минус — выше цели)\r\n", a / 100, a % 100, b);
                        }
                        Cmd::Fdn(a, b) => {
                            v_fdn = (a, b);
                            let _ = write!(out, "доводка вниз: порог {}.{:02} %, конец не ближе {}.{:02} % над целью\r\n", a / 100, a % 100, b / 100, b % 100);
                        }
                        Cmd::Hold(..) | Cmd::Gas(..) | Cmd::Ramp(..) | Cmd::Hody => match pp_last {
                            None => {
                                let _ = write!(out, "нет паспорта: сначала cal\r\n");
                            }
                            Some(pp) => {
                                mode = Mode::Open;
                                apply(&mut pwm, mode);
                                let (a, b, total, gas) = match c {
                                    Cmd::Hold(a, b) => (a, b, 9000u32, false),
                                    Cmd::Gas(n) => (5, 95, if n == 0 { u32::MAX } else { n * 1000 }, true),
                                    Cmd::Ramp(a, b) => (a, b, 9000u32, false),
                                    Cmd::Hody => (0, 0, 20_000u32, false),
                                    _ => (0, 0, 0, false),
                                };
                                // шаг записи, мс; без предела (`gas 0`) — 20 мс, запись по кругу: последние 1800 строк (36 с)
                                let endless = total == u32::MAX;
                                let hod = matches!(c, Cmd::Hody);
                                // 23.12: кто рулит этот прогон; вслепую — пары в случайном порядке (младшие биты часов в миг
                                // нажатия), второй в паре — другой
                                let kto: u32 = if v_slep > 0 && gas {
                                    let t = Instant::now().as_ticks();
                                    let drug: u8 = match v_slep { 2 => 4, 3 => 5, _ => 0 };
                                    let q = match slep_log.last() {
                                        Some(&q) if slep_log.len() % 2 == 1 => if q == 3 { drug } else { 3 },
                                        _ if (t ^ (t >> 5) ^ (t >> 11)) & 1 == 1 => 3,
                                        _ => drug,
                                    };
                                    if slep_log.is_full() {
                                        slep_log.clear();
                                    }
                                    let _ = slep_log.push(q);
                                    u32::from(q)
                                } else if hod {
                                    3
                                } else {
                                    v_proba
                                };
                                let nov = kto >= 3;
                                let para = match kto { 4 => (705, 25, 53), 5 => RUKAMI, _ if hod => (0, 0, 0), _ => v_para };
                                // числа из ходов — если есть и руками не перебиты
                                let svoi = nov && !hod && para.0 == 0 && pp_hod.is_some();
                                if v_slep > 0 && gas {
                                    let _ = write!(out, "ВСЛЕПУЮ, прогон {}\r\n", slep_log.len());
                                } else if kto == 4 {
                                    let _ = write!(out, "ПРОБА 3 как в 14:39, put {}, ручка сырая\r\n", v_put);
                                } else if hod {
                                    let _ = out.push_str("ХОДЫ: 6 с быстрых ходов 10..90 %, заслонку не трогать. Любая клавиша или KEY = стоп.\r\n");
                                } else if nov {
                                    let _ = write!(out, "ПРОБА 3: naz {} {} {}, числа {} {} {} {}, put {}, ручка сырая\r\n", v_naz.0, v_naz.1, v_naz.2, if svoi { "из ходов" } else if para.0 > 0 { "руками" } else { "из cal" }, para.0, para.1, para.2, v_put);
                                }
                                let _ = say(&text, &out).await;
                                out.clear();
                                let div = if endless { 20 } else { total.div_ceil(1800).div_ceil(5) * 5 };
                                if gas {
                                    if endless {
                                        let _ = write!(out, "GAS v3: ручка -> 5..95 %, БЕЗ ПРЕДЕЛА (запись — последние 36 с), zaslonka.rs, eta {} %, мёртвое {}.{} мс, sk {} мс, доводка (fva {} fcut {} framp {} fup {}/{} fdn {}/{}), vtrk {} q {}, поток {}. Любая клавиша или KEY = стоп.\r\n", v_eta, v_dead10 / 10, v_dead10 % 10, v_sk, v_fva, v_fcut, v_framp, v_fup.0, v_fup.1, v_fdn.0, v_fdn.1, v_vtrk, v_q, v_pot);
                                    } else {
                                        let _ = write!(out, "GAS v3: ручка -> 5..95 %, {} с, eta {} %, мёртвое {}.{} мс. Любая клавиша = стоп.\r\n", total / 1000, v_eta, v_dead10 / 10, v_dead10 % 10);
                                    }
                                } else if !hod {
                                    let _ = write!(out, "HOLD v3: {} -> {} -> {} %, по 3 с, zaslonka.rs, eta {} %, мёртвое {}.{} мс, vbat {} мВ, sk {}, поток {}. Любая клавиша = стоп.\r\n", a, b, a, v_eta, v_dead10 / 10, v_dead10 % 10, vbat_mv, v_sk, v_pot);
                                }
                                if say(&text,&out).await.is_err() {
                                    break;
                                }
                                out.clear();
                                let vbat = vbat_mv as f32 / 1000.0;
                                let mut vcfg = V3Cfg::default();
                                vcfg.eta = v_eta as f32 / 100.0;
                                vcfg.d_big = v_dbig as f32 / 100.0;
                                vcfg.v_trk = v_vtrk as f32 / 10.0;
                                vcfg.q_lsb = v_q as f32 / 100.0;
                                vcfg.plan_smooth_ms = v_sk as u16;
                                vcfg.fin_va = v_fva as f32;
                                vcfg.fin_cut = v_fcut as f32 / 100.0;
                                vcfg.fin_ramp = v_framp as f32;
                                vcfg.fin_dn_db = v_fdn.0 as f32 / 100.0;
                                vcfg.fin_dn_done = v_fdn.1 as f32 / 100.0;
                                vcfg.fin_db = v_fup.0 as f32 / 100.0;
                                vcfg.fin_done = v_fup.1 as f32 / 100.0;
                                let mut tg_h: f32 = -1.0; // цель после гистерезиса
                                let mut pp = if svoi { pp_hod.unwrap_or(pp) } else { pp };
                                if v_dead10 > 0 && !svoi && !hod {
                                    pp.dynm.dead_ms = v_dead10 as f32 / 10.0;
                                }
                                if nov && para.0 > 0 {
                                    // пара J и мёртвого — вместе, из одного подбора: по отдельности они врут
                                    pp.dynm.j = para.0 as f32 * 1e-7;
                                    pp.dynm.dead_ms = para.1 as f32 / 10.0;
                                    pp.dynm.d = para.2 as f32 * 1e-4 - pp.dynm.dm;
                                }
                                let mut v = if nov {
                                    let (e0, rq, kv) = (v_naz.0 as f32 / 100.0, v_naz.1 as f32, v_naz.2 as f32 / 100.0);
                                    let nc = if kto == 4 { NCfg::pervaya() } else { NCfg { e0, rq, kv, ..NCfg::default() } };
                                    let nc = NCfg { n_ms: v_put as u16, eta: vcfg.eta, ..nc };
                                    if hod { Reg::Hod(Hody::new(pp, nc)) } else { Reg::Naz(Nazhim::new(pp, nc)) }
                                } else {
                                    Reg::Star(V3::new(pp, vcfg))
                                };
                                scan_begin(); // 14.12 ночь: скан — тикер в фазе с ШИМ
                                let mut tk = Ticker::every(Duration::from_millis(1));
                                // каждые 5 мс: цель, положение ×100, напряжение ×100
                                // цель, точка удержания окна, план, положение, напряжение — ×100
                                // + частота ШИМ на этом такте, Гц; + положение по ВТОРОМУ датчику (сырой TPS2 по паспорту) —
                                // 13.12 вечер: срывы у ХХ — движение (видят оба) или датчик
                                // 14.12 вечер: + доводка — идёт (0/1) и добавка со знаком хода, В ×100
                                let mut rec: Vec<(i16, i16, i16, i16, i16, i16, i16, i16, i16), 1800> = Vec::new();
                                let mut n_rows: u32 = 0; // строк записано всего (по кругу — больше длины записи)
                                // 13.12 вечер, две частоты (`hz2`): большой ход (точка удержания сдвинулась НЕ ходом
                                // покоя: правило 0, слежение, посадка) — `hz`; покой, ходы покоя и микроходы — `hz2`
                                let mut f_now = pwm_hz;
                                let mut big_mv = true;
                                let mut to_prev = f32::NAN;
                                let mut corr_prev = 0u32;
                                let mut at_ms = 0u32;
                                let mut n_sw = 0u32;
                                // 13.12: такт по счётчику ядра — сколько едят АЦП (+ручка) и v3, наибольшее за прогон
                                let mut cp = unsafe { cortex_m::Peripherals::steal() };
                                cp.DCB.enable_trace();
                                cp.DWT.enable_cycle_counter();
                                let (mut cyc_adc, mut cyc_v3) = (0u32, 0u32);
                                let mut aps_f: f32 = -1.0; // ручка после фильтра, доля хода 0..1
                                let mut stop: Option<&str> = None;
                                let mut late: u32 = 0;
                                let mut t_prev = Instant::now();
                                any_key.set(false);
                                let mut kr = Key::default(); // KEY: стоп (сначала отпустить — та, что запустила)
                                // 14.12 ночь, поток 1 мс (docs/potok.md): метка начала, строка на каждом такте (в очередь без
                                // ожидания; не влезла — счётчик потерь уйдёт со следующей), метка конца
                                let pot = v_pot != 0;
                                let (mut p_lost, mut p_lost_all, mut p_rows) = (0u16, 0u32, 0u32);
                                let mut p_parts = 0u8; // 15.12: частей кадра P ушло в очередь (из POVTOR_PARTS)
                                if pot {
                                    // 23.12: +10 — рулит проба 3, +20 — она же, как в 14:39, +30 — с числами, вписанными руками
                                    let mode = if gas { 1 } else if hod { 4 } else if matches!(c, Cmd::Ramp(..)) { 3 } else { 2 } + match kto { 3 => 10, 4 => 20, 5 => 30, _ => 0 };
                                    let _ = rows.try_send(Item::Start { mode });
                                    // 15.12 логгер «кто спорит» (docs/povtor.md): кадр P — из чего собран регулятор
                                    // (бортсеть, паспорт с правками стола, настройки), частями по P_PART слов: комп
                                    // повторит прогон тем же zaslonka.rs и сверит каждый такт бит в бит
                                    let mut w = [0u32; zas::POVTOR_WORDS];
                                    zas::povtor_out(&pp, &vcfg, vbat, &mut w);
                                    for (k, ch) in w.chunks(P_PART).enumerate() {
                                        let mut ws = [0u32; P_PART];
                                        for (d, s) in ws.iter_mut().zip(ch) {
                                            *d = *s;
                                        }
                                        let it = Item::Words { part: k as u8, all: POVTOR_PARTS, cnt: ch.len() as u8, w: ws };
                                        if rows.try_send(it).is_ok() {
                                            p_parts += 1;
                                        }
                                    }
                                }
                                for k in 0..total {
                                    tk.next().await;
                                    if k % if hod { 50 } else { 250 } == 0 {
                                        led.toggle(); // мигает, пока идёт прогон (видно от стола)
                                    }
                                    if kr.poll(key.is_low(), 1) {
                                        stop = Some("кнопка KEY");
                                        break;
                                    }
                                    let c0 = cortex_m::peripheral::DWT::cycle_count();
                                    // 14.12 ночь: скан — один раз на такт (TPS и ручка из одного периода ШИМ)
                                    let sc = if scan_on() { Some(scan_read()) } else { None };
                                    let t_now = Instant::now();
                                    if k > 0 && t_now - t_prev > Duration::from_micros(1500) {
                                        late += 1;
                                    }
                                    t_prev = t_now;
                                    if any_key.get() {
                                        cmd.set(Cmd::None);
                                        stop = Some("остановлено с клавиатуры");
                                        break;
                                    }
                                    let mut aps_raw = 0u32; // поток: ручка сырая (сумма отсчётов APS1)
                                    let mut aps2_raw = 0u32; // 23.12: и вторая дорожка — в поле hz, когда рулит проба 3
                                    let tg = if gas {
                                        // ручка: APS1 0.335 -> 1.507 В на ноге (замер 13.12), APS2 = 2·APS1
                                        // 13.12: ручка — 4 выборки (её всё равно сглаживает фильтр), чтобы такт влез в 1 мс
                                        let (c1, c2) = match sc {
                                            Some(s) => (s.a1, s.a2),
                                            None => (read_sum4x4(&mut adc, &mut aps1), read_sum4x4(&mut adc, &mut aps2)),
                                        };
                                        aps_raw = c1;
                                        aps2_raw = c2;
                                        let (m1, m2) = (c1 * 3300 / 65_520, c2 * 3300 / 65_520);
                                        if !(150..=2000).contains(&m1) || m2.abs_diff(2 * m1) > m1 / 5 + 60 {
                                            stop = Some("ручка: APS1/APS2 не согласны");
                                            break;
                                        }
                                        // 13.12: дробная цель (целые % давали лесенку) + фильтр 10 мс
                                        let x = ((c1 as f32 * 3300.0 / 65_520.0 - 335.0) / (1507.0 - 335.0)).clamp(0.0, 1.0);
                                        aps_f = if aps_f < 0.0 { x } else { aps_f + (x - aps_f) / v_fil as f32 };
                                        let t = 5.0 + aps_f * 90.0;
                                        let h = v_hys as f32 / 100.0;
                                        if tg_h < 0.0 || t > tg_h + h {
                                            tg_h = t - h;
                                        } else if t < tg_h - h {
                                            tg_h = t + h;
                                        }
                                        // проба 3 берёт сырую ручку: шум убирает её собственный путь, без люфта и задержки фильтра
                                        if nov { (5.0 + x * 90.0).clamp(5.0, 95.0) } else { tg_h.clamp(5.0, 95.0) }
                                    } else if matches!(c, Cmd::Ramp(..)) {
                                        let (af, bf) = (a as f32, b as f32);
                                        match k {
                                            0..1000 => af,
                                            1000..4000 => af + (bf - af) * (k - 1000) as f32 / 3000.0,
                                            4000..5000 => bf,
                                            5000..8000 => bf + (af - bf) * (k - 5000) as f32 / 3000.0,
                                            _ => af,
                                        }
                                    } else if let Reg::Hod(h) = &v {
                                        h.ruka()
                                    } else if k < 3000 {
                                        a as f32
                                    } else if k < 6000 {
                                        b as f32
                                    } else {
                                        a as f32
                                    };
                                    let (r1, r2) = match sc {
                                        Some(s) => (s.t1, s.t2),
                                        None => (read_sum16(&mut adc, &mut tps1), read_sum16(&mut adc, &mut tps2)),
                                    };
                                    let c1 = cortex_m::peripheral::DWT::cycle_count();
                                    let dr = v.step(tg, r1 as f32, r2 as f32, vbat);
                                    let j = v.journal();
                                    let want = if v_hz2 > 0 {
                                        let corr = j.corrections != corr_prev;
                                        if corr {
                                            big_mv = false; // ход покоя / микроход — подстройка
                                        } else if to_prev.is_nan() || (j.to - to_prev).abs() > 1e-4 {
                                            big_mv = true;
                                            at_ms = 0;
                                        }
                                        if big_mv {
                                            // план встал в точке удержания 20 мс (или v3 уже в покое) — ход кончился
                                            at_ms = if (j.plan.x - j.to).abs() < 0.1 && j.plan.v.abs() < 5.0 { at_ms + 1 } else { 0 };
                                            if at_ms >= 20 || j.rest {
                                                big_mv = false;
                                            }
                                        }
                                        to_prev = j.to;
                                        corr_prev = j.corrections;
                                        // 13.12 вечер: «молоточек» 200 Гц хорош у ХХ, а в середине хода (мягкая пружина,
                                        // удержание выше — удары тока сильнее) срывает заслонку: дёргается на 4–5 % —
                                        // частота покоя только в зоне ХХ (идея Володи «в зоне ХХ»)
                                        let in_zone = v_hz2z == 0 || j.to < v_hz2z as f32;
                                        if big_mv || !in_zone { pwm_hz } else { v_hz2 }
                                    } else {
                                        pwm_hz
                                    };
                                    // смена частоты без рывка: PSC/ARR и скважности (всё с предзагрузкой) уходят в
                                    // таймер одним событием обновления; UDIS — чтобы оно не случилось между ними
                                    // (иначе один период — новый ARR со старой скважностью: «тормоз» ноги FI = 80 %)
                                    let sw = want != f_now;
                                    let t4 = embassy_stm32::pac::TIM4;
                                    if sw {
                                        t4.cr1().modify(|w| w.set_udis(true));
                                        pwm.set_frequency(Hertz(want));
                                        if scan_on() {
                                            scan_phase();
                                        }
                                        f_now = want;
                                        n_sw += 1;
                                    }
                                    let u = match dr {
                                        Drive::Off => {
                                            apply(&mut pwm, Mode::Open);
                                            0.0
                                        }
                                        Drive::Volts(u) => {
                                            apply_volts(&mut pwm, u, vbat);
                                            u
                                        }
                                    };
                                    if sw {
                                        t4.cr1().modify(|w| w.set_udis(false));
                                    }
                                    let c2 = cortex_m::peripheral::DWT::cycle_count();
                                    cyc_adc = cyc_adc.max(c1.wrapping_sub(c0));
                                    cyc_v3 = cyc_v3.max(c2.wrapping_sub(c1));
                                    if pot {
                                        let row = Row {
                                            n: k,
                                            lost: p_lost,
                                            adc_us: (c1.wrapping_sub(c0) / 96).min(65_535) as u16,
                                            v3_us: (c2.wrapping_sub(c1) / 96).min(65_535) as u16,
                                            hz: if nov && gas { aps2_raw } else { f_now }.min(65_535) as u16,
                                            aps: aps_raw,
                                            r1,
                                            r2,
                                            t: tg,
                                            to: j.to,
                                            r: j.r_ref,
                                            x: j.plan.x,
                                            v: j.plan.v,
                                            th: v.seen(),
                                            th2: (r2 as f32 - pp.map.r2_closed) / (pp.map.r2_open - pp.map.r2_closed) * 100.0,
                                            ta: j.theta_avg,
                                            om: j.omega,
                                            u,
                                            uff: j.u_ff,
                                            ufb: j.u_fb,
                                            fin: j.fin,
                                            cog: j.cog,
                                            sfr: j.sfr,
                                            m: j.m,
                                            fl: j.fl,
                                            ev: j.ev,
                                        };
                                        if rows.try_send(Item::Row(row)).is_ok() {
                                            p_lost = 0;
                                            p_rows += 1;
                                        } else {
                                            p_lost = p_lost.saturating_add(1);
                                            p_lost_all += 1;
                                        }
                                    }
                                    if let Some(f) = v.fault() {
                                        stop = Some(f);
                                        break;
                                    }
                                    if matches!(&v, Reg::Hod(h) if h.itog().is_some()) {
                                        break;
                                    }
                                    if k % div == 0 {
                                        let pos = v.seen();
                                        let pos = if pos.is_finite() { (pos * 100.0) as i16 } else { i16::MIN };
                                        let p2 = (r2 as f32 - pp.map.r2_closed) / (pp.map.r2_open - pp.map.r2_closed) * 100.0;
                                        let row = ((tg * 100.0) as i16, (j.to * 100.0) as i16, (j.plan.x * 100.0) as i16, pos, (u * 100.0) as i16, f_now as i16, (p2 * 100.0) as i16, i16::from(j.fin_on), (j.fin * 100.0) as i16);
                                        if rec.is_full() {
                                            // по кругу: затираем самую старую строку
                                            let at = n_rows as usize % rec.capacity();
                                            if let Some(slot) = rec.get_mut(at) {
                                                *slot = row;
                                            }
                                        } else {
                                            let _ = rec.push(row);
                                        }
                                        n_rows = n_rows.wrapping_add(1);
                                    }
                                }
                                apply(&mut pwm, Mode::Open);
                                mode = Mode::Open;
                                led.set_low();
                                if f_now != pwm_hz {
                                    pwm.set_frequency(Hertz(pwm_hz));
                                    apply(&mut pwm, mode);
                                    if scan_on() {
                                        scan_phase();
                                    }
                                }
                                if pot {
                                    let why = match stop {
                                        None => 0,
                                        Some(s) if s.starts_with("кнопка") => 1,
                                        Some(s) if s.starts_with("остановлено") => 2,
                                        Some(s) if s.starts_with("ручка") => 3,
                                        Some(_) => 4,
                                    };
                                    let _ = rows.try_send(Item::End { why, rows: p_rows, lost: p_lost_all });
                                }
                                let mut big: String<1024> = String::new();
                                let _ = write!(big, "# HOLD {}, опоздавших тактов {}, такт: АЦП макс {} мкс, v3 макс {} мкс, частоты {}/{} Гц (зона < {} %), переключений {}, sk {}, fva {}, fcut {}, framp {}, fup {}/{}, fdn {}/{}, {}, поток {} строк, потеряно {}, кадр P {}/{}\r\nt_ms,target,to,plan,pos,u,hz,pos2,fon,fe\r\n", stop.unwrap_or("готово"), late, cyc_adc / 96, cyc_v3 / 96, pwm_hz, v_hz2, v_hz2z, n_sw, v_sk, v_fva, v_fcut, v_framp, v_fup.0, v_fup.1, v_fdn.0, v_fdn.1, ScanTag(v_art), p_rows, p_lost_all, p_parts, POVTOR_PARTS);
                                let _ = a;
                                // по порядку времени: после круга — с самой старой строки; t_ms — от начала прогона
                                let len = rec.len();
                                let start = if n_rows as usize > len { n_rows as usize % len.max(1) } else { 0 };
                                let first = n_rows.saturating_sub(len as u32);
                                for (i, (tg, to, pl, pos, u, hz, p2, fon, fe)) in rec.iter().cycle().skip(start).take(len).enumerate() {
                                    if big.len() > 900 {
                                        if say(&text,&big).await.is_err() {
                                            break;
                                        }
                                        big.clear();
                                    }
                                    let f = |x: i16| x as f32 / 100.0;
                                    let _ = write!(big, "{},{:.2},{:.2},{:.2},{:.2},{:.2},{},{:.2},{},{:.2}\r\n", (first + i as u32) * div, f(*tg), f(*to), f(*pl), f(*pos), f(*u), hz, f(*p2), fon, f(*fe));
                                }
                                let _ = big.push_str("# конец HOLD\r\n");
                                let _ = say(&text,&big).await;
                                if let Reg::Hod(h) = &v {
                                    big.clear();
                                    match h.itog() {
                                        Some(Ok((p, o))) => {
                                            pp_hod = Some(*p);
                                            for (n, x) in [("заход 1", o.zahod1), ("заход 2", o.zahod2), ("ИТОГ", o.itog)] {
                                                let _ = write!(big, "# ХОДЫ {}: J {:.2}e-5, D+Dm {:.2}e-3, задержка {:.2} мс, вместе {:.2}e-5, трение x{:.3}, пружина {:+.2} {:+.2} {:+.2} {:+.2} В\r\n", n, x.j * 1e5, x.c * 1e3, x.q_ms, x.vmeste() * 1e5, x.kf, x.dh[0], x.dh[1], x.dh[2], x.dh[3]);
                                                let _ = say(&text, &big).await;
                                                big.clear();
                                            }
                                            let _ = write!(big, "# ХОДЫ: подача врала на {:.3} В, теперь на {:.3} В (по ходам, которых числа не видели), строк {}\r\n# ЧИСЛА ИЗ ХОДОВ ПРИНЯТЫ\r\n", o.bylo, o.stalo, o.strok);
                                        }
                                        Some(Err(b)) => {
                                            let _ = write!(big, "# ХОДЫ НЕ ВЫШЛИ: {:?}. Рулим по числам cal.\r\n", b);
                                        }
                                        None => {
                                            let _ = big.push_str("# ХОДЫ ПРЕРВАНЫ. Рулим по числам cal.\r\n");
                                        }
                                    }
                                    let _ = big.push_str("# конец ходов\r\n");
                                    let _ = say(&text, &big).await;
                                }
                                last_cmd = Instant::now();
                            }
                        },
                        Cmd::Calib => {
                            mode = Mode::Open;
                            apply(&mut pwm, mode);
                            let _ = write!(out, "ЗНАКОМСТВО (dbw-core calib2), vbat {} мВ. Любая клавиша = стоп.\r\n", vbat_mv);
                            let _ = out.push_str("c,t_ms,raw1_16,raw2_16,u_mV\r\n");
                            if say(&text,&out).await.is_err() {
                                break;
                            }
                            out.clear();
                            let vbat = vbat_mv as f32 / 1000.0;
                            let mut cal = Calib2::new(cal_config(v_cogmap != 0));
                            scan_begin();
                            let mut tk = Ticker::every(Duration::from_millis(1));
                            let mut last_ph = "";
                            let mut n: u32 = 0;
                            let mut stop: Option<&str> = None;
                            let mut late: u32 = 0; // тактов позже 1.5 мс (USB задержал)
                            let mut t_prev = Instant::now();
                            any_key.set(false);
                            let mut kc = Key::default(); // 14.12: KEY = стоп знакомства
                            loop {
                                tk.next().await;
                                let t_now = Instant::now();
                                if n > 0 && t_now - t_prev > Duration::from_micros(1500) {
                                    late += 1;
                                }
                                t_prev = t_now;
                                if n % 50 == 0 {
                                    led.toggle();
                                }
                                if any_key.get() {
                                    cmd.set(Cmd::None);
                                    stop = Some("остановлено с клавиатуры");
                                }
                                if kc.poll(key.is_low(), 1) {
                                    stop = Some("кнопка KEY");
                                }
                                let (r1, r2) = tps16(&mut adc, &mut tps1, &mut tps2);
                                let (p1, p2) = (r1 * 1000 / 65_520, r2 * 1000 / 65_520);
                                // 09.12, решение владельца: на первых тестах сторож — минимум. Сумму дорожек
                                // в знакомстве не проверяем (у calib2 своя проверка расхождения), только обрыв.
                                if !(TPS_MIN10..=TPS_MAX10).contains(&p1) || !(TPS_MIN10..=TPS_MAX10).contains(&p2) {
                                    stop = Some("сторож стола: датчики");
                                }
                                if stop.is_some() {
                                    break;
                                }
                                let inp = CalIn { raw1: r1 as u16, raw2: r2 as u16, vbat, diag: Diag::Ok };
                                let u = match cal.tick(&inp) {
                                    Drive::Off => {
                                        apply(&mut pwm, Mode::Open);
                                        0.0
                                    }
                                    Drive::Volts(v) => {
                                        apply_volts(&mut pwm, v, vbat);
                                        v
                                    }
                                };
                                let ph = cal.phase();
                                if ph != last_ph {
                                    last_ph = ph;
                                    let _ = write!(out, "# фаза: {}\r\n", ph);
                                }
                                let _ = write!(out, "c,{},{},{},{}\r\n", Instant::now().as_millis(), r1, r2, (u * 1000.0) as i32);
                                n += 1;
                                if n % 8 == 0 || out.len() > 400 {
                                    if say(&text,&out).await.is_err() {
                                        stop = Some("USB");
                                    }
                                    out.clear();
                                }
                                if cal.result().is_some() {
                                    break;
                                }
                            }
                            apply(&mut pwm, Mode::Open);
                            mode = Mode::Open;
                            let _ = say(&text,&out).await;
                            out.clear();
                            let mut big: String<8192> = String::new();
                            if let Some(r) = stop {
                                let _ = write!(big, "\r\n# СТОП: {} (фаза {})\r\n", r, cal.phase());
                            }
                            match cal.result() {
                                Some(Ok(pp)) => {
                                    pp_last = Some(pp);
                                    pp_hod = None;
                                    cmd.set(Cmd::Hody); // 24.12: числа — ходом, сразу следом
                                    let _ = write!(big, "\r\n# ПАСПОРТ: {:?}\r\n", pp);
                                }
                                Some(Err(f)) => {
                                    let _ = write!(big, "\r\n# ОТКАЗ: {:?}\r\n", f);
                                }
                                None => {}
                            }
                            let _ = write!(big, "# тактов: {}, опоздавших > 1.5 мс: {}, {}\r\n", n, late, ScanTag(v_art));
                            let _ = write!(big, "# ОТЧЁТ: {:?}\r\n# конец знакомства\r\n", cal.report());
                            let _ = say(&text,&big).await;
                            // 14.12 карта когинга: точки (корзины петли: направление, половина хода, положение 0.01 %,
                            // напряжение без J·a и dd·v, мВ) — для разбора на компьютере (tools/greben.py)
                            let (cu, cd, split) = cal.cog_pts();
                            if !cu.is_empty() || !cd.is_empty() {
                                out.clear();
                                let _ = write!(out, "# КАРТА КОГИНГА: точек вверх {}, вниз {}, в нижней половине {}/{}\r\ng,dir,pass,x_cpct,u_mV\r\n", cu.len(), cd.len(), split[0], split[1]);
                                for (dir, pts, sp) in [(1i8, cu, split[0]), (-1i8, cd, split[1])] {
                                    for (i, q) in pts.iter().enumerate() {
                                        let _ = write!(out, "g,{},{},{},{}\r\n", dir, u8::from(i >= sp), q.x, q.u);
                                        if out.len() > 400 {
                                            let _ = say(&text,&out).await;
                                            out.clear();
                                        }
                                    }
                                }
                                let _ = out.push_str("# конец карты\r\n");
                                let _ = say(&text,&out).await;
                                out.clear();
                            }
                            last_cmd = Instant::now();
                        }
                    }
                    if c != Cmd::None {
                        last_cmd = Instant::now();
                        kb = Knopka::default(); // нажатие, которым остановили прогон, — не новое: сперва отпустить
                    }

                    if let Some(m) = want {
                        if m != Mode::Open && m != Mode::Brake && !sensors_ok {
                            let _ = out.push_str("СТОРОЖ: датчики вне нормы, мотор не включаю\r\n");
                            mode = Mode::Open;
                            pulse_end = None;
                        } else {
                            mode = m;
                            fault_reported = false;
                        }
                        apply(&mut pwm, mode);
                        let (t, d) = mode.tag();
                        let _ = write!(out, "ok {} {}\r\n", t, d);
                    }

                    // сторож
                    if mode != Mode::Open {
                        let reason = if !sensors_ok {
                            Some("датчики")
                        } else if pulse_end.is_some_and(|e| Instant::now() >= e) {
                            Some("pulse окончен")
                        } else if pulse_end.is_none()
                            && Instant::now() - last_cmd > Duration::from_millis(CMD_TIMEOUT_MS)
                        {
                            Some("1 с без команд")
                        } else {
                            None
                        };
                        if let Some(r) = reason {
                            mode = Mode::Open;
                            pulse_end = None;
                            apply(&mut pwm, mode);
                            let _ = write!(out, "-> o ({})\r\n", r);
                        }
                    }
                    if !sensors_ok && !fault_reported {
                        fault_reported = true;
                        let _ = write!(out, "! датчики: tps1 {} tps2 {} сумма {} (‰)\r\n", p1, p2, sum);
                    } else if sensors_ok {
                        fault_reported = false;
                    }

                    let (t, d) = mode.tag();
                    if c == Cmd::Single {
                        let _ = write!(
                            out,
                            "TPS1 {}.{}% ({})  TPS2 {}.{}% ({})  сумма {}.{}%  мотор {} {}  {} Гц, АЦП {}, поток {}\r\n",
                            p1 / 10, p1 % 10, r1, p2 / 10, p2 % 10, r2, sum / 10, sum % 10, t, d, pwm_hz,
                            ["чтение", "пачка", "размазан"][SCAN_MODE.load(core::sync::atomic::Ordering::Relaxed).min(2) as usize],
                            v_pot
                        );
                    }
                    if cur_hz > 0 {
                        let _ = write!(
                            out,
                            "{},{},{},{}.{},{}.{},{}.{},{},{}\r\n",
                            Instant::now().as_millis(), r1, r2,
                            p1 / 10, p1 % 10, p2 / 10, p2 % 10, sum / 10, sum % 10, t, d
                        );
                    }
                    if !out.is_empty() && say(&text,&out).await.is_err() {
                        break;
                    }
                }
                apply(&mut pwm, Mode::Open);
            };
            writer.await;
        }
    };

    join3(usb.run(), control, link).await;
}

/// Выставить выходы моста под режим.
fn apply(pwm: &mut SimplePwm<'_, peripherals::TIM4>, mode: Mode) {
    let max = pwm.max_duty_cycle();
    let (fi, bi) = match mode {
        Mode::Open => (0, 0),
        // H,H — тормоз (09.12 «толчок» был от перепутанных ног, не от чипа)
        Mode::Brake => (max, max),
        // 09.12: этот TA6586 не тянет переход H,L -> H,H (привод ↔ тормоз молчит даже на 56 %).
        // Поэтому «привод ↔ свободно»: «вперёд» d % — FI = H на d %, BI = 0.
        Mode::Fwd(d) => (max * d / 100, 0),
        Mode::Back(d) => (0, max * d / 100),
    };
    // медленный спад: ведущая нога постоянно H, вторая — L только на время «привода», остальное H (тормоз H,H)
    let (fi, bi) = if SLOW.load(core::sync::atomic::Ordering::Relaxed) && (fi == 0) != (bi == 0) {
        if fi > 0 { (max, max - fi) } else { (max - bi, max) }
    } else {
        (fi, bi)
    };
    let (fi, bi) = if INV.load(core::sync::atomic::Ordering::Relaxed) { (bi, fi) } else { (fi, bi) };
    pwm.ch2().set_duty_cycle(fi); // PB7
    pwm.ch3().set_duty_cycle(bi); // PB8 
}

fn parse(line: &str, log_hz: &Cell<u32>, cmd: &Cell<Cmd>) {
    let mut it = line.split_whitespace();
    let a = it.next();
    let b = it.next().map(|s| s.parse::<u32>());
    let c = it.next();
    let r = match (a, b, c) {
        (Some("s"), None, None) => Cmd::Single,
        (Some("?" | "h" | "help"), None, None) => Cmd::Help,
        (Some("??"), None, None) | (Some("help"), Some(Err(_)), None) => Cmd::HelpVse,
        (Some("o"), None, None) => Cmd::Set(Mode::Open),
        (Some("k"), None, None) => Cmd::Set(Mode::Brake),
        (Some("f"), Some(Ok(n)), None) if n <= MAX_DUTY => Cmd::Set(Mode::Fwd(n)),
        (Some("b"), Some(Ok(n)), None) if n <= MAX_DUTY => Cmd::Set(Mode::Back(n)),
        (Some("hz"), Some(Ok(n)), None) if (100..=6000).contains(&n) => Cmd::Hz(n), // 13.12: Володя — предел моста 4–6 кГц
        (Some("hz2"), Some(Ok(n)), z) if n == 0 || (100..=6000).contains(&n) => match z.map(|z| z.parse::<u32>()) {
            None => Cmd::Hz2(n, 0),
            Some(Ok(z)) if z <= 95 => Cmd::Hz2(n, z),
            _ => Cmd::Bad,
        },
        (Some("sk"), Some(Ok(n)), None) if n <= 64 => Cmd::Sk(n),
        (Some("cogmap"), Some(Ok(n)), None) if n <= 1 => Cmd::Cogmap(n),
        (Some("fva"), Some(Ok(n)), None) if n <= 50 => Cmd::Fva(n),
        (Some("fcut"), Some(Ok(n)), None) if n <= 100 => Cmd::Fcut(n),
        (Some("framp"), Some(Ok(n)), None) if (1..=200).contains(&n) => Cmd::Framp(n),
        (Some("art"), Some(Ok(n)), None) if n <= 1 => Cmd::Art(n),
        (Some("adc"), Some(Ok(n)), None) if n <= 2 => Cmd::Adc(n),
        (Some("adcwin"), Some(Ok(n)), None) if (8..=80).contains(&n) => Cmd::Adcwin(n),
        (Some("adcph"), Some(Ok(n)), None) if (10..=95).contains(&n) => Cmd::Adcph(n),
        (Some("pot"), Some(Ok(n)), None) if n <= 1 => Cmd::Pot(n),
        (Some("vtrk"), Some(Ok(n)), None) if (1..=100).contains(&n) => Cmd::Vtrk(n),
        (Some("q"), Some(Ok(n)), None) if n <= 50 => Cmd::Q(n),
        (Some("proba"), Some(Ok(n)), None) if n == 0 || (3..=5).contains(&n) => Cmd::Proba(n),
        (Some("slep"), Some(Ok(n)), None) if n <= 3 => Cmd::Slep(n),
        (Some("otkr"), None, None) => Cmd::Otkr,
        (Some("para"), Some(Ok(a)), Some(b)) => match (b.parse::<u32>(), it.next().map(|z| z.parse::<u32>())) {
            (Ok(0), Some(Ok(0))) if a == 0 => Cmd::Para(0, 0, 0),
            (Ok(b), Some(Ok(c))) if (400..=1200).contains(&a) && b <= 60 && (30..=80).contains(&c) => Cmd::Para(a, b, c),
            _ => Cmd::Bad,
        },
        (Some("ruchka"), Some(Ok(n)), None) if (1..=60).contains(&n) => Cmd::Ruchka(n),
        (Some("put"), Some(Ok(n)), None) if n == 0 || (8..=24).contains(&n) => Cmd::Put(n),
        (Some("naz"), Some(Ok(a)), Some(b)) => match (b.parse::<u32>(), it.next().map(|z| z.parse::<u32>())) {
            // e0 меньше 1.5 % не даём: запас по фазе падает ниже ~30°
            (Ok(b), Some(Ok(c))) if (150..=600).contains(&a) && (2..=40).contains(&b) && c <= 100 => Cmd::Naz(a, b, c),
            _ => Cmd::Bad,
        },
        (Some("fup"), Some(Ok(a)), Some(b)) => match b.parse::<i32>() {
            Ok(b) if (1..=100).contains(&a) && (-50..=50).contains(&b) => Cmd::Fup(a, b),
            _ => Cmd::Bad,
        },
        (Some("fdn"), Some(Ok(a)), Some(b)) => match b.parse::<u32>() {
            Ok(b) if (1..=100).contains(&a) && b <= 100 => Cmd::Fdn(a, b),
            _ => Cmd::Bad,
        },
        (Some("cal"), None, None) => Cmd::Calib,
        (Some("hody"), None, None) => Cmd::Hody,
        // 14.12: `gas 0` — ручной режим без предела времени (до клавиши), в записи — последние ~36 с
        (Some("gas"), Some(Ok(n)), None) if n <= 30 => Cmd::Gas(n),
        (Some("eta"), Some(Ok(n)), None) if (10..=100).contains(&n) => Cmd::Eta(n),
        (Some("dbig"), Some(Ok(n)), None) if (1..=500).contains(&n) => Cmd::Dbig(n),
        (Some("dith"), Some(Ok(a)), Some(h)) => match h.parse::<u32>() {
            Ok(h) if a <= 40 && (2..=20).contains(&h) => Cmd::Dith(a, h),
            _ => Cmd::Bad,
        },
        (Some("hys"), Some(Ok(n)), None) if n <= 200 => Cmd::Hys(n),
        (Some("fil"), Some(Ok(n)), None) if (1..=100).contains(&n) => Cmd::Fil(n),
        (Some("dead"), Some(Ok(n)), None) if n <= 100 => Cmd::Dead(n),
        (Some("ramp"), Some(Ok(a)), Some(b)) => match b.parse::<u32>() {
            Ok(b) if (5..=95).contains(&a) && (5..=95).contains(&b) => Cmd::Ramp(a, b),
            _ => Cmd::Bad,
        },
        (Some("hold"), Some(Ok(a)), Some(b)) => match b.parse::<u32>() {
            Ok(b) if a <= 95 && b <= 95 => Cmd::Hold(a, b),
            _ => Cmd::Bad,
        },
        (Some("pm"), Some(Ok(n)), None) if n <= 1 => {
            SLOW.store(n == 1, core::sync::atomic::Ordering::Relaxed);
            Cmd::Single
        }
        (Some("inv"), None, None) => {
            // 13.12: поменять ноги местами («плюс» = PB8), если v3 распаян наоборот
            INV.store(!INV.load(core::sync::atomic::Ordering::Relaxed), core::sync::atomic::Ordering::Relaxed);
            Cmd::Single
        }
        (Some("reg"), None, None) => Cmd::Reg,
        (Some("trk"), Some(Ok(a)), Some(b)) => match b.parse::<u32>() {
            Ok(b) if a <= 95 && b <= 95 && a >= 5 && b >= 5 => Cmd::Track(a, b),
            _ => Cmd::Bad,
        },
        (Some("g"), _, _) => parse_gains(line),
        (Some("ulim"), Some(Ok(n)), None) if (10..=100).contains(&n) => Cmd::Ulim(n),
        (Some("vbat"), Some(Ok(n)), None) if (90..=150).contains(&n) => Cmd::Vbat(n * 100),
        (Some("log"), Some(Ok(n)), None) if n <= 1000 => {
            log_hz.set(n);
            return;
        }
        (Some("pulse"), _, _) => parse_pulse(line),
        _ => Cmd::Bad,
    };
    cmd.set(r);
}

/// pulse f|b N ms
fn parse_pulse(line: &str) -> Cmd {
    let mut it = line.split_whitespace().skip(1);
    let dir = it.next();
    let n = it.next().and_then(|s| s.parse::<u32>().ok());
    let ms = it.next().and_then(|s| s.parse::<u32>().ok());
    match (dir, n, ms, it.next()) {
        (Some("f"), Some(n), Some(ms), None) if n <= 100 && ms <= MAX_PULSE_MS => Cmd::Pulse(Mode::Fwd(n), ms),
        (Some("b"), Some(n), Some(ms), None) if n <= 100 && ms <= MAX_PULSE_MS => Cmd::Pulse(Mode::Back(n), ms),
        _ => Cmd::Bad,
    }
}

fn read_avg<P: embassy_stm32::adc::AdcChannel<peripherals::ADC1>>(
    adc: &mut Adc<'_, peripherals::ADC1>,
    pin: &mut P,
) -> u32 {
    let mut sum = 0u32;
    for _ in 0..OVERSAMPLE {
        sum += adc.blocking_read(pin, SampleTime::CYCLES112) as u32;
    }
    sum / OVERSAMPLE
}

/// Доля хода в десятых процента: 0..1000.
fn pct10(raw: u32) -> u32 {
    raw * 1000 / 4095
}

/// 14.12 ночь: текст платы — в трубу к писателю USB (`usb_out`), он шлёт его между кадрами потока. `Err` не бывает:
/// пропала связь — `usb_out` кончает сессию сам (оставлено ради прежних вызовов `.is_err()`).
async fn say(text: &Pipe<NoopRawMutex, TEXT_N>, s: &str) -> Result<(), ()> {
    text.write_all(s.as_bytes()).await;
    Ok(())
}

/// Поток 1 мс (docs/potok.md): очередь строк — 128 мс запаса; труба текста.
const ROWS_N: usize = 128;
const TEXT_N: usize = 1024;
/// Версия раскладки кадров (tools/potok.py разбирает по ней). 2 (15.12): + кадр P в начале прогона (docs/povtor.md);
/// строка R — та же, что в 1.
const FMT_VER: u8 = 2;
/// Кадр P: слов в части (3 + 23·4 = 95 байт — не больше строки R, влезает в FRAME_MAX) и частей на весь кадр.
const P_PART: usize = 23;
const POVTOR_PARTS: u8 = zas::POVTOR_WORDS.div_ceil(P_PART) as u8;
/// Наибольший кадр: 0x00 + COBS(97 байт строки + 2 CRC, +1 код) + 0x00.
const FRAME_MAX: usize = 104;

/// Строка такта: числа как есть в прошивке (перевод в читаемое — на компе, tools/potok.py).
#[derive(Clone, Copy)]
struct Row {
    /// Такт прогона; потеряно строк перед этой; время АЦП (+ручка) и v3 (+мост) в этом такте, мкс; частота ШИМ.
    n: u32,
    lost: u16,
    adc_us: u16,
    v3_us: u16,
    hz: u16,
    /// Сырые суммы отсчётов: ручка (APS1, 0 вне газа), TPS1, TPS2 — как подаются в v3.
    aps: u32,
    r1: u32,
    r2: u32,
    /// Цель, точка окна, опорная, план (положение, скорость), θ, θ по TPS2, θ̄, ω — %, %/с.
    t: f32,
    to: f32,
    r: f32,
    x: f32,
    v: f32,
    th: f32,
    th2: f32,
    ta: f32,
    om: f32,
    /// Поданное, подача, связь, доводка, когинг — В; знак трения; сила мотора m.
    u: f32,
    uff: f32,
    ufb: f32,
    fin: f32,
    cog: f32,
    sfr: f32,
    m: f32,
    /// Флаги и события v3 (`dbw_core::zaslonka::fl`, `ev`).
    fl: u32,
    ev: u32,
}

/// Короткая помощь: то, что нужно каждому. Остальное — `??`.
const HELP: [&str; 2] = [
    "\r\nTETC v0.1, стенд заслонки\r\n\
     cal     калибровка, ~70 с, заслонку не трогать\r\n\
     gas 0   рулит ручка; любая клавиша - стоп\r\n\
     x       стоп, мотор выключен\r\n\
     s       где заслонка\r\n\
     log N   датчики N раз в секунду, log 0 - хватит\r\n\
     ??      все команды, для настройки\r\n\
     Кнопка KEY: калибровка, ручка, стоп. Держать 3 с - калибровка заново.\r\n",
    "\r\nTETC v0.1, throttle bench\r\n\
     cal     calibrate, ~70 s, leave the throttle alone\r\n\
     gas 0   throttle follows the grip; any key stops\r\n\
     x       stop, motor off\r\n\
     s       where the throttle is\r\n\
     log N   sensors N times a second, log 0 stops\r\n\
     ??      all tuning commands (in Russian)\r\n\
     KEY button: calibrate, ride, stop. Hold 3 s to calibrate again.\r\n",
];

/// Что идёт в поток: начало прогона (режим 1 газ, 2 hold, 3 ramp), строка, конец (причина 0 готово, 1 KEY,
/// 2 клавиатура, 3 ручка, 4 сторож; строк отправлено, потеряно).
#[derive(Clone, Copy)]
enum Item {
    Start { mode: u8 },
    /// 15.12 кадр P (docs/povtor.md): часть `part` из `all`, слов `cnt`.
    Words { part: u8, all: u8, cnt: u8, w: [u32; P_PART] },
    Row(Row),
    End { why: u8, rows: u32, lost: u32 },
}

/// CRC-16/CCITT-FALSE (0x1021, начало 0xFFFF) — на компе `binascii.crc_hqx(данные, 0xFFFF)`.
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

fn crc16(d: &[u8]) -> u16 {
    d.iter().fold(0xFFFF, |c, &b| (c << 8) ^ CRC_T[usize::from((c >> 8) as u8 ^ b)])
}

/// Кадр: 0x00, COBS(данные ‖ CRC16 старшим байтом вперёд), 0x00 — внутри нулей нет, текст (UTF-8 без нулей) и кадры не
/// путаются. Длина кадра в `out` (0 — не влез).
fn frame(it: &Item, out: &mut [u8]) -> usize {
    let mut p = [0u8; FRAME_MAX];
    let mut n = 0usize;
    match *it {
        Item::Start { mode } => put(&mut p, &mut n, &[b'H', FMT_VER, mode]),
        Item::Words { part, all, cnt, w } => {
            put(&mut p, &mut n, &[b'P', part, all]);
            for x in w.iter().take(usize::from(cnt)) {
                put(&mut p, &mut n, &x.to_le_bytes());
            }
        }
        Item::End { why, rows, lost } => {
            put(&mut p, &mut n, &[b'E', why]);
            put(&mut p, &mut n, &rows.to_le_bytes());
            put(&mut p, &mut n, &lost.to_le_bytes());
        }
        Item::Row(r) => {
            put(&mut p, &mut n, b"R");
            put(&mut p, &mut n, &r.n.to_le_bytes());
            for x in [r.lost, r.adc_us, r.v3_us, r.hz] {
                put(&mut p, &mut n, &x.to_le_bytes());
            }
            for x in [r.aps, r.r1, r.r2] {
                put(&mut p, &mut n, &x.to_le_bytes());
            }
            for x in [r.t, r.to, r.r, r.x, r.v, r.th, r.th2, r.ta, r.om, r.u, r.uff, r.ufb, r.fin, r.cog, r.sfr, r.m] {
                put(&mut p, &mut n, &x.to_le_bytes());
            }
            put(&mut p, &mut n, &r.fl.to_le_bytes());
            put(&mut p, &mut n, &r.ev.to_le_bytes());
        }
    }
    let crc = crc16(p.get(..n).unwrap_or(&[]));
    put(&mut p, &mut n, &crc.to_be_bytes());
    cobs(p.get(..n).unwrap_or(&[]), out)
}

/// Байты `s` в `p` с места `n` (не влезло — пропуск; `n` растёт всё равно, `cobs` такой кадр не возьмёт).
fn put(p: &mut [u8], n: &mut usize, s: &[u8]) {
    if let Some(d) = p.get_mut(*n..*n + s.len()) {
        d.copy_from_slice(s);
    }
    *n += s.len();
}

/// COBS с нулями по краям: 0x00, код, данные…, 0x00. Длина в `out` (0 — не влез).
fn cobs(src: &[u8], out: &mut [u8]) -> usize {
    if src.is_empty() || out.len() < src.len() + src.len() / 254 + 3 {
        return 0;
    }
    out[0] = 0;
    let (mut ci, mut o, mut code) = (1usize, 2usize, 1u8);
    for &b in src {
        if b == 0 {
            out[ci] = code;
            ci = o;
            o += 1;
            code = 1;
        } else {
            out[o] = b;
            o += 1;
            code += 1;
            if code == 0xFF {
                out[ci] = code;
                ci = o;
                o += 1;
                code = 1;
            }
        }
    }
    out[ci] = code;
    out[o] = 0;
    o + 1
}

/// Паника: мост сразу в L,L (FI, BI — выходы в ноль), потом перезагрузка.
/// После сброса ноги — входы, TA6586 тянет их к нулю сам, прошивка стартует в «открыто».
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    let gpiob = embassy_stm32::pac::GPIOB;
    gpiob.bsrr().write(|w| {
        w.set_br(6, true);
        w.set_br(7, true);
        w.set_br(8, true);
    });
    gpiob.moder().modify(|w| {
        w.set_moder(6, embassy_stm32::pac::gpio::vals::Moder::OUTPUT);
        w.set_moder(7, embassy_stm32::pac::gpio::vals::Moder::OUTPUT);
        w.set_moder(8, embassy_stm32::pac::gpio::vals::Moder::OUTPUT);
    });
    cortex_m::peripheral::SCB::sys_reset();
}

/// Предел скважности при знакомстве (ток ограничен ещё и в cal_config через i_lim·r_nom).
const CAL_MAX_FRAC: f32 = 0.80; // 09.12: поднято владельцем (предел знакомства 10 В)

/// Настройки знакомства под стол: TA6586, датчики от 3.3 В без делителя, замеры 09.12.
fn cal_config(cog_map: bool) -> Config2 {
    let mut c = Config2::default();
    c.cog_map = cog_map; // 14.12: карта когинга из петли (время знакомства то же)
    c.r_nom = R_KEIHIN;
    c.i_lim = 3.75; // 09.12 владелец: до 10 В (3.75·2.4 + 1); TA6586 5 А тип.
    c.u_frac = 0.76; // 0.76·13.31 = 10.1 В — чтобы предел задавал ток, а не бортсеть
    c.u_extra = 1.0;
    c.kdiv = 0.664; // 13.12 v3: нога/датчик = 18/(9.1+18)
    c.vref = 3.3;
    c.tps1_closed_v = 1.35; // 13.12 Keihin, датчик (на ноге 0.901 В)
    c.tps2_closed_v = 0.45; // на ноге 0.297 В
    c.window_v = 0.3;
    c.span_v = 2.87; // 13.12: TPS1 1.35 -> 4.22 В
    c
}

/// Напряжение на мотор через ШИМ «привод ↔ тормоз». v > 0 — «вперёд» (открытие, проверено 09.12), 0 — тормоз.
fn apply_volts(pwm: &mut SimplePwm<'_, peripherals::TIM4>, v: f32, vbat: f32) {
    // 13.12 дрожь: ±A поверх команды, прямоугольник с полупериодом DITH_HALF тактов; знак не меняется (обрезка на 0)
    let v = {
        use core::sync::atomic::Ordering::Relaxed;
        let n = DITH_N.fetch_add(1, Relaxed);
        let a = DITH_MV.load(Relaxed) as f32 / 1000.0;
        if v == 0.0 || a == 0.0 {
            v
        } else {
            // амплитуда не больше |v|: полупериоды v ± min(A, |v|) — среднее ровно v и знак не меняется (обрезка на 0
            // давала смещение вверх при |v| < A: v3 тормозит к нулю — дрожь подкидывала; перелёт 3.5–4 %, 13.12)
            let a = a.min(v.abs());
            let p = DITH_HALF.load(Relaxed).max(2);
            let k = p / 2;
            if n % p < k {
                v + v.signum() * a * (p - k) as f32 / k as f32
            } else {
                v - v.signum() * a
            }
        }
    };
    let max = pwm.max_duty_cycle();
    let mut frac = v.abs() / vbat;
    if frac > CAL_MAX_FRAC {
        frac = CAL_MAX_FRAC;
    }
    let drive = (max as f32 * frac) as u32;
    // привод ↔ свободно (как в apply). Ровно 0 В -> постоянный тормоз H,H (как у TLE9201; на столе держит честно).
    let (fi, bi) = if v == 0.0 {
        (max, max)
    } else if v > 0.0 {
        (drive, 0)
    } else {
        (0, drive)
    };
    let (fi, bi) = if v != 0.0 && SLOW.load(core::sync::atomic::Ordering::Relaxed) {
        if v > 0.0 { (max, max - drive) } else { (max - drive, max) }
    } else {
        (fi, bi)
    };
    let (fi, bi) = if INV.load(core::sync::atomic::Ordering::Relaxed) { (bi, fi) } else { (fi, bi) };
    pwm.ch2().set_duty_cycle(fi); // PB7
    pwm.ch3().set_duty_cycle(bi); // PB8 
}

/// 13.12: 4 выборки ×4 — тот же масштаб 16 бит, что у `read_sum16`, вчетверо быстрее (для ручки).
fn read_sum4x4<P: embassy_stm32::adc::AdcChannel<peripherals::ADC1>>(
    adc: &mut Adc<'_, peripherals::ADC1>,
    pin: &mut P,
) -> u32 {
    let mut sum = 0u32;
    for _ in 0..4 {
        sum += adc.blocking_read(pin, SampleTime::CYCLES28) as u32;
    }
    sum * 4
}

/// Сумма 16 выборок 12 бит = код 16 бит (0..65520), как ждёт dbw-core. 13.12: выборка 28 тактов (было 112 —
/// 592 мкс на 2 канала по счётчику ядра; делитель ~6 кОм, 28 тактов с запасом).
fn read_sum16<P: embassy_stm32::adc::AdcChannel<peripherals::ADC1>>(
    adc: &mut Adc<'_, peripherals::ADC1>,
    pin: &mut P,
) -> u32 {
    let mut sum = 0u32;
    for _ in 0..16 {
        sum += adc.blocking_read(pin, SampleTime::CYCLES28) as u32;
    }
    sum
}

/// g kp ki ff kd  (kp — 0.01 В/%, ki — 0.1 В/(%·с), ff — 0.1 В, kd — 0.001 В/(%/с))
fn parse_gains(line: &str) -> Cmd {
    let mut it = line.split_whitespace().skip(1).map(|x| x.parse::<u32>());
    match (it.next(), it.next(), it.next(), it.next()) {
        (Some(Ok(kp)), Some(Ok(ki)), Some(Ok(ff)), Some(Ok(kd))) if kp <= 500 && ki <= 500 && ff <= 60 && kd <= 200 => {
            Cmd::Gains(kp, ki, ff, kd)
        }
        _ => Cmd::Bad,
    }
}

/// 14.12 ночь: ART — предвыборка и кэши флеша (`art 1`): сначала сброс кэшей (пока выключены), потом включить;
/// `art 0` — всё выключено (так оставляет embassy-stm32 0.6: `FLASH.acr().write(latency)`). docs/f411.md §1, RM0383 §3.8.1.
fn art_set(on: bool) {
    let acr = embassy_stm32::pac::FLASH.acr();
    acr.modify(|w| {
        w.set_prften(false);
        w.set_icen(false);
        w.set_dcen(false);
    });
    if on {
        acr.modify(|w| {
            w.set_icrst(true);
            w.set_dcrst(true);
        });
        acr.modify(|w| {
            w.set_icrst(false);
            w.set_dcrst(false);
        });
        acr.modify(|w| {
            w.set_prften(true);
            w.set_icen(true);
            w.set_dcen(true);
        });
    }
}

/// 14.12 ночь: скан АЦП (docs/f411.md §8; RM0383 табл. 28, 42, 43). Режимы: `adc 1` — пачка по триггеру ШИМ, `adc 2` —
/// размазанный замер. Общее: DMA2 поток 0 канал 0 по кругу в `SCAN_BUF`; ручка — вставная группа APS1 (PA3, вход 3),
/// APS2 (PA5, вход 5) ×2 фронтом TIM4_CH1 (JEXTSEL 0110) -> JDR1..4; TIM4 CH1/CH4 — PWM2 (фронт OCxREF при CNT = CCRx),
/// CCxE = 1 (стол 14.12: без него событие канала до АЦП не доходит; ноги PB6/PB9 — входы без AF, на них не выходит).
/// 1: обычная группа TPS1 (PA1, вход 1) / TPS2 (PA2, вход 2) через один ×8, 28 тактов, фронтом TIM4_CH4 (EXTSEL 1001).
///    Стол 14.12: такт ровный, большие ходы почти идеальны, НО шум ×2–3 и от фазы не зависит — пачка 27 мкс не усредняет
///    посторонний шум (входы без конденсаторов, нарочно).
/// 2: обычная группа TPS1, TPS2 непрерывно (CONT), 144 такта (пара ~13 мкс), кольцо `SCAN_WIN` пар — на такте среднее
///    за окно без выбросов (`SPREAD_TH`); такт — в фазе с ШИМ по флагу сравнения CH4.
fn scan_start(mode: u32) {
    use core::sync::atomic::Ordering::Relaxed;
    use embassy_stm32::pac;
    use pac::adc::vals as av;
    use pac::dma::vals as dv;
    scan_stop();
    let n = if mode == 2 { 2 * SCAN_WIN.load(Relaxed).clamp(8, (SCAN_MAX / 2) as u32) as usize } else { SCAN_N };
    SCAN_LEN.store(n as u32, Relaxed);
    pac::RCC.ahb1enr().modify(|w| w.set_dma2en(true));
    pac::GPIOA.moder().modify(|w| {
        for pin in [1usize, 2, 3, 5] {
            w.set_moder(pin, pac::gpio::vals::Moder::ANALOG);
        }
    });
    // DMA2 поток 0: АЦП1 DR -> SCAN_BUF, n полуслов по кругу
    let dma = pac::DMA2;
    let st = dma.st(0);
    dma.ifcr(0).write(|w| {
        w.set_tcif(0, true);
        w.set_htif(0, true);
        w.set_teif(0, true);
        w.set_dmeif(0, true);
        w.set_feif(0, true);
    });
    st.par().write_value(pac::ADC1.dr().as_ptr() as u32);
    st.m0ar().write_value(SCAN_BUF.as_ptr() as u32);
    st.ndtr().write(|w| w.set_ndt(n as u16));
    st.fcr().write(|w| w.set_dmdis(dv::Dmdis::ENABLED));
    st.cr().write(|w| {
        w.set_chsel(0);
        w.set_dir(dv::Dir::PERIPHERAL_TO_MEMORY);
        w.set_circ(true);
        w.set_minc(true);
        w.set_psize(dv::Size::BITS16);
        w.set_msize(dv::Size::BITS16);
        w.set_pl(dv::Pl::HIGH);
    });
    st.cr().modify(|w| w.set_en(true));
    // АЦП1: последовательности и времена выборки
    let adc = pac::ADC1;
    adc.cr1().write(|w| {
        w.set_scan(true);
        w.set_res(av::Res::BITS12);
    });
    let t_tps = if mode == 2 { av::SampleTime::CYCLES144 } else { av::SampleTime::CYCLES28 };
    adc.smpr2().modify(|w| {
        w.set_smp(1, t_tps);
        w.set_smp(2, t_tps);
        w.set_smp(3, av::SampleTime::CYCLES28);
        w.set_smp(5, av::SampleTime::CYCLES28);
    });
    if mode == 2 {
        // SQ1 = TPS1, SQ2 = TPS2, длина 2 — по кругу, чётные места кольца — TPS1
        adc.sqr3().write(|w| {
            w.set_sq(0, 1);
            w.set_sq(1, 2);
        });
        adc.sqr2().write(|_| {});
        adc.sqr1().write(|w| w.set_l(1));
    } else {
        // SQ1..SQ16: 1, 2, 1, 2, … (чётные места — TPS1, нечётные — TPS2)
        let ch = |i: usize| if i % 2 == 0 { 1u8 } else { 2u8 };
        adc.sqr3().write(|w| {
            for k in 0..6 {
                w.set_sq(k, ch(k));
            }
        });
        adc.sqr2().write(|w| {
            for k in 0..6 {
                w.set_sq(k, ch(6 + k));
            }
        });
        adc.sqr1().write(|w| {
            w.set_l((SCAN_N - 1) as u8);
            for k in 0..4 {
                w.set_sq(k, ch(12 + k));
            }
        });
    }
    adc.jsqr().write(|w| {
        w.set_jl(3);
        w.set_jsq(0, 3);
        w.set_jsq(1, 5);
        w.set_jsq(2, 3);
        w.set_jsq(3, 5);
    });
    adc.sr().write(|_| {});
    // включить АЦП с DMA (кольцо), потом — запуск фронтами TIM4 (после t_STAB ≤ 3 мкс)
    adc.cr2().write(|w| {
        w.set_adon(true);
        w.set_cont(mode == 2);
        w.set_dma(true);
        w.set_dds(av::Dds::CONTINUOUS);
        w.set_eocs(av::Eocs::EACH_SEQUENCE);
        w.set_align(av::Align::RIGHT);
    });
    cortex_m::asm::delay(1000);
    adc.cr2().modify(|w| {
        if mode == 1 {
            w.set_extsel(0b1001); // TIM4_CH4
            w.set_exten(av::Exten::RISING_EDGE);
        }
        w.set_jextsel(0b0110); // TIM4_CH1
        w.set_jexten(av::Exten::RISING_EDGE);
    });
    // TIM4 CH4 (CCMR2, место 1) и CH1 (CCMR1, место 0) — PWM2, предзагрузка; CH2/CH3 (ШИМ моста) не трогаем
    let t = pac::TIM4;
    t.ccmr_output(1).modify(|w| {
        w.set_ccs(1, pac::timer::vals::CcmrOutputCcs::OUTPUT);
        w.set_ocm(1, pac::timer::vals::Ocm::PWM_MODE2);
        w.set_ocpe(1, true);
    });
    t.ccmr_output(0).modify(|w| {
        w.set_ccs(0, pac::timer::vals::CcmrOutputCcs::OUTPUT);
        w.set_ocm(0, pac::timer::vals::Ocm::PWM_MODE2);
        w.set_ocpe(0, true);
    });
    t.ccer().modify(|w| {
        w.set_cce(0, true);
        w.set_cce(3, true);
    });
    // флаги сравнения CH1/CH4 — с нуля: по ним видно, были ли фронты (снимок при сбое `adc`), и по CH4 — фаза такта
    t.sr().modify(|w| {
        w.set_ccif(0, false);
        w.set_ccif(3, false);
    });
    scan_phase();
    if mode == 2 {
        adc.cr2().modify(|w| w.set_swstart(true)); // непрерывный скан пошёл
    }
}

/// Точки замера: CH4 — `SCAN_PH` % периода ШИМ (пачка; в размазанном — фаза такта); CH1 (ручка) — на 30 мкс позже.
fn scan_phase() {
    let t = embassy_stm32::pac::TIM4;
    let arr = u32::from(t.arr().read().arr());
    let psc = u32::from(t.psc().read());
    let per = arr + 1;
    let ph = SCAN_PH.load(core::sync::atomic::Ordering::Relaxed).clamp(10, 95);
    let c4 = (per * ph / 100).clamp(1, arr);
    let f_cnt = 96_000_000 / (psc + 1); // TIM4: APB1 48 МГц ×2
    let c1 = (c4 + f_cnt / 33_333).min(arr);
    t.ccr(3).write(|w| w.set_ccr(c4 as u16));
    t.ccr(0).write(|w| w.set_ccr(c1 as u16));
}

/// Стоп скана: непрерывность, запуск фронтами и DMA выключить, режим скана снять — дальше чтение по одному (embassy)
/// работает как было (оно само выставляет SQ1 и длину 1).
fn scan_stop() {
    use embassy_stm32::pac;
    let adc = pac::ADC1;
    adc.cr2().modify(|w| {
        w.set_cont(false);
        w.set_exten(pac::adc::vals::Exten::DISABLED);
        w.set_jexten(pac::adc::vals::Exten::DISABLED);
        w.set_dma(false);
        w.set_dds(pac::adc::vals::Dds::SINGLE);
    });
    adc.cr1().modify(|w| w.set_scan(false));
    pac::TIM4.ccer().modify(|w| {
        w.set_cce(0, false);
        w.set_cce(3, false);
    });
    let st = pac::DMA2.st(0);
    st.cr().modify(|w| w.set_en(false));
    let t0 = Instant::now();
    while st.cr().read().en() && Instant::now() - t0 < Duration::from_millis(2) {}
}

/// Скан на такте: TPS1, TPS2 — в шкале «сумма 16 отсчётов», как `read_sum16`; ручка APS1, APS2 — та же шкала
/// (2 × 8), как `read_sum4x4`.
#[derive(Clone, Copy)]
struct Scan {
    t1: u32,
    t2: u32,
    a1: u32,
    a2: u32,
}

/// Прочитать скан. Переполнение АЦП — перезапуск (иначе TPS1/TPS2 могли бы поменяться местами в кольце). Пачка:
/// счётчики «несвежий» (скан не обновился с прошлого опроса) и «в записи». Размазанный: среднее окна, затем среднее
/// без отсчётов дальше `SPREAD_TH` от него (счётчик отброшенных).
fn scan_read() -> Scan {
    use core::sync::atomic::Ordering::Relaxed;
    use embassy_stm32::pac;
    let mode = SCAN_MODE.load(Relaxed);
    let dma = pac::DMA2;
    let adc = pac::ADC1;
    if adc.sr().read().ovr() {
        SCAN_OVR.fetch_add(1, Relaxed);
        scan_start(mode);
    }
    let j = |n: usize| u32::from(adc.jdr(n).read().jdata());
    let (a1, a2) = ((j(0) + j(2)) * 8, (j(1) + j(3)) * 8);
    let at = |i: usize| u32::from(SCAN_BUF.get(i).map_or(0, |x| x.load(Relaxed)));
    if mode == 2 {
        let m = (SCAN_LEN.load(Relaxed) as usize / 2).max(1);
        let (mut s1, mut s2) = (0u32, 0u32);
        for i in 0..m {
            s1 += at(2 * i);
            s2 += at(2 * i + 1);
        }
        let (c1, c2) = (s1 / m as u32, s2 / m as u32);
        let (mut k1, mut k2, mut n1, mut n2) = (0u32, 0u32, 0u32, 0u32);
        for i in 0..m {
            let (x, y) = (at(2 * i), at(2 * i + 1));
            if x.abs_diff(c1) <= SPREAD_TH {
                k1 += x;
                n1 += 1;
            }
            if y.abs_diff(c2) <= SPREAD_TH {
                k2 += y;
                n2 += 1;
            }
        }
        SCAN_REJ.fetch_add(2 * m as u32 - n1 - n2, Relaxed);
        let t1 = if n1 > 0 { (k1 * 16 + n1 / 2) / n1 } else { c1 * 16 };
        let t2 = if n2 > 0 { (k2 * 16 + n2 / 2) / n2 } else { c2 * 16 };
        return Scan { t1, t2, a1, a2 };
    }
    if dma.isr(0).read().tcif(0) {
        dma.ifcr(0).write(|w| w.set_tcif(0, true));
    } else {
        SCAN_STALE.fetch_add(1, Relaxed);
    }
    if dma.st(0).ndtr().read().ndt() != SCAN_N as u16 {
        SCAN_MID.fetch_add(1, Relaxed);
    }
    let (mut t1, mut t2) = (0u32, 0u32);
    for i in 0..SCAN_N / 2 {
        t1 += at(2 * i);
        t2 += at(2 * i + 1);
    }
    Scan { t1: t1 * 2, t2: t2 * 2, a1, a2 }
}

/// Перед прогоном: синхронизация и счётчики с нуля — тикер 1 мс, созданный сразу после, идёт в фазе с ШИМ (время
/// embassy — 1 МГц от той же частоты, что TIM4): расчёт и скважность успевают до конца периода. Пачка — дождаться
/// свежего скана; размазанный — фронта сравнения CH4 и убедиться, что DMA пишет. false — скан не идёт.
fn scan_sync() -> bool {
    use core::sync::atomic::Ordering::Relaxed;
    use embassy_stm32::pac;
    let dma = pac::DMA2;
    let t0 = Instant::now();
    let late = || Instant::now() - t0 > Duration::from_millis(3);
    if SCAN_MODE.load(Relaxed) == 2 {
        let n0 = dma.st(0).ndtr().read().ndt();
        cortex_m::asm::delay(20_000); // ~0.2 мс: за это время непрерывный скан делает ~30 преобразований
        if dma.st(0).ndtr().read().ndt() == n0 {
            return false;
        }
        let t = pac::TIM4;
        t.sr().modify(|w| w.set_ccif(3, false));
        while !t.sr().read().ccif(3) {
            if late() {
                return false;
            }
        }
    } else {
        dma.ifcr(0).write(|w| w.set_tcif(0, true));
        while !dma.isr(0).read().tcif(0) {
            if late() {
                return false;
            }
        }
        dma.ifcr(0).write(|w| w.set_tcif(0, true));
    }
    SCAN_STALE.store(0, Relaxed);
    SCAN_MID.store(0, Relaxed);
    SCAN_OVR.store(0, Relaxed);
    SCAN_REJ.store(0, Relaxed);
    true
}

/// Скан включён (пачка или размазанный).
fn scan_on() -> bool {
    SCAN_MODE.load(core::sync::atomic::Ordering::Relaxed) != 0
}

/// Начало прогона: при скане — синхронизация; скан не идёт — назад на чтение по одному.
fn scan_begin() {
    use core::sync::atomic::Ordering::Relaxed;
    if scan_on() && !scan_sync() {
        scan_stop();
        SCAN_MODE.store(0, Relaxed);
    }
}

/// TPS1, TPS2 (шкала «сумма 16 отсчётов»): по скану (`adc 1/2`) или чтением по одному (как было).
fn tps16<P1, P2>(adc: &mut Adc<'_, peripherals::ADC1>, p1: &mut P1, p2: &mut P2) -> (u32, u32)
where
    P1: embassy_stm32::adc::AdcChannel<peripherals::ADC1>,
    P2: embassy_stm32::adc::AdcChannel<peripherals::ADC1>,
{
    if scan_on() {
        let s = scan_read();
        (s.t1, s.t2)
    } else {
        (read_sum16(adc, p1), read_sum16(adc, p2))
    }
}

/// Режим АЦП и счётчики скана — в заголовок записи.
struct ScanTag(u32);

impl core::fmt::Display for ScanTag {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        use core::sync::atomic::Ordering::Relaxed;
        match SCAN_MODE.load(Relaxed) {
            0 => write!(f, "art {}, АЦП чтение", self.0),
            1 => write!(
                f,
                "art {}, АЦП пачка {} % (несвежих {}, в записи {}, переполн. {})",
                self.0,
                SCAN_PH.load(Relaxed),
                SCAN_STALE.load(Relaxed),
                SCAN_MID.load(Relaxed),
                SCAN_OVR.load(Relaxed)
            ),
            _ => write!(
                f,
                "art {}, АЦП размазан {} пар, фаза {} % (отброшено {}, переполн. {})",
                self.0,
                SCAN_LEN.load(Relaxed) / 2,
                SCAN_PH.load(Relaxed),
                SCAN_REJ.load(Relaxed),
                SCAN_OVR.load(Relaxed)
            ),
        }
    }
}

/// 14.12 вечер: кнопка KEY (PA0, к земле). Нажатие — только после отпускания (держать ≥ 20 мс): та же кнопка,
/// что запустила, не остановит сразу, и удержание не перезапустит.
#[derive(Default)]
struct Key {
    low_ms: u32,
    armed: bool,
}

impl Key {
    fn poll(&mut self, low: bool, dt_ms: u32) -> bool {
        if !low {
            self.low_ms = 0;
            self.armed = true;
            return false;
        }
        self.low_ms = self.low_ms.saturating_add(dt_ms);
        if self.armed && self.low_ms >= 20 {
            self.armed = false;
            return true;
        }
        false
    }
}

/// Нажатие KEY в простое.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Nazh {
    Net,
    Raz,
    Dolgo,
}

/// 24.12: KEY в простое. Нажал и отпустил — `Raz` (по отпусканию); держит 3 с — `Dolgo`, не дожидаясь отпускания. Нажатое ещё до
/// нас (им остановили прогон) не считается, пока не отпустят. Время — по часам, мс, а не по числу тактов: после прогона
/// простой проскакивает накопленные такты пачкой, и обычное нажатие сходило за трёхсекундное (поймал Володя, 24.12).
#[derive(Default)]
struct Knopka {
    s: Option<u64>,
    armed: bool,
    dolgo: bool,
}

impl Knopka {
    fn poll(&mut self, low: bool, ms: u64) -> Nazh {
        let derzhit = self.s.map_or(0, |s| ms.saturating_sub(s));
        if low {
            self.s.get_or_insert(ms);
            if self.armed && !self.dolgo && derzhit >= 3000 {
                self.dolgo = true;
                return Nazh::Dolgo;
            }
            return Nazh::Net;
        }
        let raz = self.armed && !self.dolgo && derzhit >= 20;
        *self = Knopka { s: None, armed: true, dolgo: false };
        if raz { Nazh::Raz } else { Nazh::Net }
    }
}

/// Корень без libm (Ньютон).
fn sqrt_f(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    let mut g = if x > 1.0 { x } else { 1.0 };
    for _ in 0..20 {
        g = 0.5 * (g + x / g);
    }
    g
}
