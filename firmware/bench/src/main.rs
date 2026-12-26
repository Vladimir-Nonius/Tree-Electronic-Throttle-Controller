//! Прошивка стенда TETC: Black Pill F411, мост TA6586, заслонка и ручка KTM 690. Вся логика в ядре (`firmware/core`), здесь только
//! железо и разговор с человеком и компьютером.
//!
//! | файл | дело |
//! |---|---|
//! | `main` | часы, USB, запуск |
//! | `zhelezo` | датчики, мост, светодиод, кнопка: ноги и провода описаны там |
//! | `svyaz` | USB: команды внутрь, слова и кадры записи наружу |
//! | `pult` | что делать: ждать, калибровать, ехать. Такт 1 мс тоже там |
#![no_std]
#![no_main]

mod pult;
mod svyaz;
mod zhelezo;

use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::{bind_interrupts, peripherals};
use embassy_usb::Builder;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

/// Часы: кварц 25 МГц -> ядро 96 МГц, USB 48 МГц.
fn chasy() -> embassy_stm32::Config {
    use embassy_stm32::rcc::*;
    let mut c = embassy_stm32::Config::default();
    c.rcc.hse = Some(Hse { freq: embassy_stm32::time::Hertz(25_000_000), mode: HseMode::Oscillator });
    c.rcc.pll_src = PllSource::HSE;
    c.rcc.pll = Some(Pll {
        prediv: PllPreDiv::DIV25,
        mul: PllMul::MUL192,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV4),
        divr: None,
    });
    c.rcc.ahb_pre = AHBPrescaler::DIV1;
    c.rcc.apb1_pre = APBPrescaler::DIV2;
    c.rcc.apb2_pre = APBPrescaler::DIV1;
    c.rcc.sys = Sysclk::PLL1_P;
    c.rcc.mux.clk48sel = mux::Clk48sel::PLL1_Q;
    c
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(chasy());
    // мост первым делом: ноги в «свободен» раньше всего остального
    let mut zh = zhelezo::Zhelezo::new(p.TIM4, p.PB7, p.PB8, p.ADC1, (p.PA1, p.PA2), (p.PA3, p.PA5), p.PC13, p.PA0);

    let mut ep_out = [0u8; 256];
    let mut usb_cfg = usb::Config::default();
    usb_cfg.vbus_detection = false;
    let driver = Driver::new_fs(p.USB_OTG_FS, Irqs, p.PA12, p.PA11, &mut ep_out, usb_cfg);
    let mut c = embassy_usb::Config::new(0x0483, 0x5740);
    c.manufacturer = Some("TETC");
    c.product = Some("TETC bench F411");
    c.serial_number = Some("bench-0");
    c.max_power = 100;
    c.max_packet_size_0 = 64;
    let (mut opisanie, mut bos, mut control) = ([0; 256], [0; 256], [0; 64]);
    let mut state = State::new();
    let mut b = Builder::new(driver, c, &mut opisanie, &mut bos, &mut [], &mut control);
    let (tx, rx) = CdcAcmClass::new(&mut b, &mut state, 64).split();
    let mut usb = b.build();

    let sv = svyaz::Svyaz::new();
    join3(usb.run(), sv.raznosit(tx, rx), pult::pult(&mut zh, &sv)).await;
}
