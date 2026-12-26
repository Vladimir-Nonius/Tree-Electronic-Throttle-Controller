//! Железо стенда: ноги, датчики, мост.
//!
//! | нога | куда |
//! |---|---|
//! | PA1, PA2 | датчики заслонки 1 и 2 (разъём X36, контакты 4 и 6), через делители 9,1к/18к от 5 В |
//! | PA3, PA5 | датчики ручки 1 и 2 (X35, контакты 1 и 4), через такие же |
//! | PB7, PB8 | мост TA6586, входы FI и BI: открытый сток, подтяжки к 5 В |
//! | PA0 | кнопка KEY к земле |
//! | PC13 | светодиод, горит нулём |
//!
//! Входы моста: оба внизу, мотор свободен; оба вверху, закорочен и тормозит; вверху один, едет в его сторону.

use embassy_stm32::adc::{Adc, AdcChannel, SampleTime};
use embassy_stm32::gpio::{Input, Level, Output, OutputType, Pull, Speed};
use embassy_stm32::peripherals::{ADC1, PA0, PA1, PA2, PA3, PA5, PB7, PB8, PC13, TIM4};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::CountingMode;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::{Peri, pac};
use tetc_core::{Drive, Most, Zamer};

/// ШИМ, Гц. TA6586 на 4 кГц греется до 120 °C.
const SHIM: Hertz = Hertz(1000);
/// Больше этой доли борта мост не даёт: предел калибровки, он же на газу.
const DOLYA_MAX: f32 = 0.80;

pub struct Zhelezo {
    shim: SimplePwm<'static, TIM4>,
    adc: Adc<'static, ADC1>,
    tps: (Peri<'static, PA1>, Peri<'static, PA2>),
    aps: (Peri<'static, PA3>, Peri<'static, PA5>),
    svet: Output<'static>,
    knopka: Input<'static>,
}

impl Zhelezo {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        tim: Peri<'static, TIM4>,
        fi: Peri<'static, PB7>,
        bi: Peri<'static, PB8>,
        adc: Peri<'static, ADC1>,
        tps: (Peri<'static, PA1>, Peri<'static, PA2>),
        aps: (Peri<'static, PA3>, Peri<'static, PA5>),
        svet: Peri<'static, PC13>,
        knopka: Peri<'static, PA0>,
    ) -> Self {
        let (fi, bi) = (PwmPin::new(fi, OutputType::OpenDrain), PwmPin::new(bi, OutputType::OpenDrain));
        // скважность ноль с первого такта; так, через 4 кГц при нуле, стенд и включался всегда: на ногах ровный ноль
        let mut shim = SimplePwm::new(tim, None, Some(fi), Some(bi), None, Hertz(4000), CountingMode::EdgeAlignedUp);
        shim.ch2().set_duty_cycle_fully_off();
        shim.ch3().set_duty_cycle_fully_off();
        shim.ch2().enable();
        shim.ch3().enable();
        shim.set_frequency(SHIM);
        kesh_flesha();
        Zhelezo {
            shim,
            adc: Adc::new(adc),
            tps,
            aps,
            svet: Output::new(svet, Level::High, Speed::Low),
            knopka: Input::new(knopka, Pull::Up),
        }
    }

    /// Замер такта: сперва ручка (если нужна), потом датчики заслонки, чтобы их возраст к моменту счёта был всегда один. ~0,45 мс.
    pub fn zamer(&mut self, s_ruchkoy: bool, vbat: f32) -> Zamer {
        let a = &mut self.adc;
        let (aps1, aps2) = if s_ruchkoy { (4 * summa(a, &mut self.aps.0, 4), 4 * summa(a, &mut self.aps.1, 4)) } else { (0, 0) };
        let (tps1, tps2) = (summa(a, &mut self.tps.0, 16), summa(a, &mut self.tps.1, 16));
        Zamer { tps1, tps2, aps1, aps2, vbat, most: Most::Zdorov }
    }

    /// Вольты -> ШИМ. Нужный вход вверху всегда, второй внизу только пока едем: в паузе мотор закорочен, а не брошен.
    pub fn most(&mut self, d: Drive, vbat: f32) {
        let max = self.shim.max_duty_cycle();
        let (fi, bi) = match d {
            Drive::Off => (0, 0),
            Drive::Volts(u) => {
                let edem = (max as f32 * (u.abs() / vbat).min(DOLYA_MAX)) as u32;
                if u > 0.0 { (max, max - edem) } else { (max - edem, max) }
            }
        };
        self.shim.ch2().set_duty_cycle(fi);
        self.shim.ch3().set_duty_cycle(bi);
    }

    pub fn svet(&mut self, gorit: bool) {
        self.svet.set_level(if gorit { Level::Low } else { Level::High });
    }

    pub fn mignut(&mut self) {
        self.svet.toggle();
    }

    pub fn knopka(&self) -> bool {
        self.knopka.is_low()
    }
}

/// Сумма `n` отсчётов по 12 бит. Шестнадцать дают код 0…65 520, как ждёт ядро.
fn summa(adc: &mut Adc<'_, ADC1>, noga: &mut impl AdcChannel<ADC1>, n: u16) -> u16 {
    (0..n).map(|_| adc.blocking_read(noga, SampleTime::CYCLES28)).sum()
}

/// Кэш и предвыборка флеша: embassy оставляет их выключенными. Сброс, потом включить (RM0383 §3.8.1).
fn kesh_flesha() {
    let acr = pac::FLASH.acr();
    acr.modify(|w| {
        w.set_prften(false);
        w.set_icen(false);
        w.set_dcen(false);
    });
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

/// Паника: входы моста сразу в ноль, потом сброс. После сброса ноги становятся входами, TA6586 тянет их к нулю сам.
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    let b = pac::GPIOB;
    b.bsrr().write(|w| {
        w.set_br(7, true);
        w.set_br(8, true);
    });
    b.moder().modify(|w| {
        w.set_moder(7, pac::gpio::vals::Moder::OUTPUT);
        w.set_moder(8, pac::gpio::vals::Moder::OUTPUT);
    });
    cortex_m::peripheral::SCB::sys_reset();
}
