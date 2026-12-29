//! Слой платы стенда: Black Pill F411 и мост TA6586 (`docs/bench.ru.md`).
//!
//! Здесь только выводы и регистры. Что и в каком порядке делать за цикл, решает ядро, `safety::board_layer::bench`.
//!
//! | файл | дело |
//! |---|---|
//! | этот | запуск, цикл управления, собственная ошибка программы |
//! | `sensors` | датчики: таймер TIM3, АЦП, DMA |
//! | `bridge` | мост: таймер TIM4, он же запускает цикл |
//! | `flash` | энергонезависимая память |
//! | `program` | контрольная сумма программы, причина сброса, память, которую сброс не стирает |
//! | `usb` | связь с компьютером |
#![no_std]
#![no_main]

mod bridge;
mod flash;
mod program;
mod sensors;
mod usb;

use core::cell::RefCell;

use bridge::Bridge;
use cortex_m::peripheral::SCB;
use cortex_m_rt::exception;
use critical_section::Mutex;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_stm32::{Peri, Peripherals, peripherals};
use flash::FlashMemory;
use program::ProgramCheck;
use sensors::Sensors;
use tetc_core::safety::board_layer::bench::{BENCH_INPUTS, Bench, Sensed};
use tetc_core::safety::board_layer::bridge_duty;
use tetc_core::safety::board_layer::kept::Kept;
use tetc_core::safety::board_layer::key::KeyButton;
use tetc_core::safety::limits::{CYCLE_PERIOD_MS, WATCHDOG_TIMEOUT_MS};
use tetc_core::safety::{Controller, Inputs};
use usb::UsbLink;

const CYCLE_US: u32 = CYCLE_PERIOD_MS * 1000;

/// Кварц 25 МГц, такт процессора 96 МГц, USB 48 МГц.
fn clocks() -> embassy_stm32::Config {
    use embassy_stm32::rcc::*;
    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse { freq: embassy_stm32::time::Hertz(25_000_000), mode: HseMode::Oscillator });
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
    config
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let (otg, dp, dm) = start(embassy_stm32::init(clocks()));
    usb::run(otg, dp, dm).await
}

type UsbParts = (Peri<'static, peripherals::USB_OTG_FS>, Peri<'static, peripherals::PA12>, Peri<'static, peripherals::PA11>);

/// Запуск процессора: от свободного мотора до первого цикла управления (`docs/bench.ru.md`, «Запуск процессора»).
#[inline(never)]
fn start(p: Peripherals) -> UsbParts {
    let mut bridge = Bridge::new(p.TIM4, (p.PB7, p.PB8));
    // светодиод горит нулём. До первого цикла он горит: длина вспышки это время запуска
    let led = Output::new(p.PC13, Level::Low, Speed::Low);
    let mut flash = FlashMemory::new(p.FLASH);
    let program = ProgramCheck::new(p.CRC);
    let kept = program::kept();
    let by_itself = program::reset_by_itself();
    // `singleton!` отвечает `None` только при втором вызове, а запуск один
    let Some(controller) = cortex_m::singleton!(: Option<Controller> = None) else { own_error() };
    let Some(bench) = cortex_m::singleton!(: Bench = Bench::start(
        env!("TETC_VERSION"),
        ProgramCheck::checksum(),
        by_itself,
        &mut flash,
        kept,
        controller,
    )) else {
        own_error()
    };
    let Some(controller) = controller else { own_error() };
    let sensors = Sensors::new((p.ADC1, p.DMA2_CH0, p.TIM3), (p.PA1, p.PA2, p.PA3, p.PA5));
    let key_contact = Input::new(p.PA0, Pull::Up);
    let mut watchdog = IndependentWatchdog::new(p.IWDG, WATCHDOG_TIMEOUT_MS * 1000);
    bridge.start();
    watchdog.unleash();
    watchdog.pet();
    let cycle = cortex_m::singleton!(: ControlCycle = ControlCycle {
        controller,
        bench,
        kept,
        bridge,
        sensors,
        flash,
        program,
        key: KeyButton::new(),
        key_contact,
        led,
        watchdog,
        cycle_time_us: 0,
        cycle_late_count: 0,
    });
    critical_section::with(|token| *CONTROL_CYCLE.borrow_ref_mut(token) = cycle);
    // цикл управления прерывает всё остальное, USB ждёт
    interrupt::OTG_FS.set_priority(Priority::P6);
    interrupt::TIM4.set_priority(Priority::P0);
    // SAFETY: прерыванию всё готово
    unsafe { interrupt::TIM4.enable() };
    (p.USB_OTG_FS, p.PA12, p.PA11)
}

/// Всё, чем владеет цикл управления.
struct ControlCycle {
    controller: &'static mut Controller,
    bench: &'static mut Bench,
    kept: &'static mut Kept,
    bridge: Bridge,
    sensors: Sensors,
    flash: FlashMemory,
    program: ProgramCheck,
    key: KeyButton,
    key_contact: Input<'static>,
    led: Output<'static>,
    watchdog: IndependentWatchdog<'static, peripherals::IWDG>,
    /// Сколько длились вычисления прошлого цикла. Дольше 2 мс: целых миллисекунд не хватает.
    cycle_time_us: u16,
    cycle_late_count: u16,
}

/// Пока цикл выполняется, здесь пусто: он забирает своё и возвращает в конце.
static CONTROL_CYCLE: Mutex<RefCell<Option<&'static mut ControlCycle>>> = Mutex::new(RefCell::new(None));

/// Начался период ШИМ (TIME-01, TIME-03).
#[embassy_stm32::interrupt]
fn TIM4() {
    if let Some(cycle) = critical_section::with(|token| CONTROL_CYCLE.borrow_ref_mut(token).take()) {
        cycle.run();
        critical_section::with(|token| *CONTROL_CYCLE.borrow_ref_mut(token) = Some(cycle));
    }
}

impl ControlCycle {
    fn run(&mut self) {
        let started_us = self.bridge.time_us();
        self.bridge.acknowledge();
        let [throttle_raw_1, throttle_raw_2, grip_raw_1, grip_raw_2] = self.sensors.take();
        let sensed = Sensed {
            inputs: Inputs {
                throttle_raw_1,
                throttle_raw_2,
                grip_raw_1,
                grip_raw_2,
                cycle_late_count: self.cycle_late_count,
                self_test_status: self.program.part(),
                ..BENCH_INPUTS
            },
            key_pressed: self.key.pressed(self.key_contact.is_low()),
            cycle_time_us: self.cycle_time_us,
            cycle_jitter_us: started_us as u16,
        };
        let bridge = &mut self.bridge;
        let outputs = self.bench.cycle(self.controller, &sensed, &mut self.flash, self.kept, &mut UsbLink, |command| {
            bridge.execute(bridge_duty(command, sensed.inputs.supply_v));
        });
        self.led.set_level(if self.bench.led_on() { Level::Low } else { Level::High });
        while self.bench.program_must_stop() {
            cortex_m::asm::nop(); // проверка watchdog: дальше процессор сбросит он
        }
        if self.bench.answer_is_right(&outputs) {
            self.watchdog.pet();
        }
        // сначала флаг, потом счётчик: период, который кончился между ними, выдаст себя тем, что время пошло назад
        let late = self.bridge.period_is_over();
        let finished_us = self.bridge.time_us();
        let late = late || finished_us <= started_us;
        self.cycle_time_us = (finished_us + if late { CYCLE_US } else { 0 } - started_us) as u16;
        self.cycle_late_count = self.cycle_late_count.wrapping_add(u16::from(late));
    }
}

/// Собственная ошибка программы (CPU-11): мотор свободен, процессор начинает сначала.
extern "C" fn own_error() -> ! {
    cortex_m::interrupt::disable();
    bridge::force_off();
    SCB::sys_reset()
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    own_error()
}

/// Сюда же попадает переполненный стек. Записать в него уже ничего нельзя, поэтому первым делом его начинают заново.
#[unsafe(naked)]
#[unsafe(no_mangle)]
unsafe extern "C" fn HardFault() -> ! {
    core::arch::naked_asm!("ldr r0, =_stack_start", "msr msp, r0", "b {own_error}", own_error = sym own_error)
}

/// Прерывание, которого никто не ждал.
#[exception]
unsafe fn DefaultHandler(_: i16) -> ! {
    own_error()
}
