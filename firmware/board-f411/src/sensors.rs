//! Датчики заслонки и ручки: таймер TIM3 запускает АЦП, DMA складывает отсчёты в память, процессор не участвует (TIME-06).
//!
//! ```text
//! TIM4, период ШИМ 1000 мкс  ──пуск──►  TIM3, каждые 125 мкс  ──►  АЦП1: 16 отсчётов подряд, 104 мкс  ──►  DMA2, поток 0
//! ```
//!
//! | вывод | канал АЦП | датчик |
//! |---|---|---|
//! | PA1, PA2 | 1, 2 | заслонка 1 и 2 |
//! | PA3, PA5 | 3, 5 | ручка 1 и 2 |
//!
//! За один запуск АЦП снимает по четыре отсчёта каждого датчика подряд. Почему не по очереди, объясняет `board_layer::samples`.
//! RM0383: §11 АЦП, таблица 42 (источник запуска), §9 DMA, таблица 28 (каналы), §13.3.15 и таблица 53 (связь таймеров).
use core::sync::atomic::{AtomicU16, Ordering};

use cortex_m::asm;
use embassy_stm32::pac::adc::vals::{Dds, Exten, SampleTime};
use embassy_stm32::pac::adccommon::vals::Adcpre;
use embassy_stm32::pac::dma::vals::{Dir, Pl, Size};
use embassy_stm32::pac::gpio::vals::{Moder, Pupdr};
use embassy_stm32::pac::timer::vals::{Mms, Sms, Ts};
use embassy_stm32::pac::{ADC1, ADC1_COMMON, DMA2, GPIOA, RCC, TIM3};
use embassy_stm32::{Peri, peripherals};
use tetc_core::safety::board_layer::samples::{ALL_SAMPLES, BLOCK, PASS_SAMPLES, PASSES, SENSORS, readings};

/// Канал АЦП каждого датчика, он же номер вывода порта A.
const CHANNELS: [u8; SENSORS] = [1, 2, 3, 5];
/// Поток DMA2, который обслуживает АЦП1.
const STREAM: usize = 0;
/// TIM3 получает 96 МГц. Отсчётов между двумя запусками АЦП.
const PASS_TICKS: u16 = (96_000 / PASSES) as u16;
/// Первый запуск АЦП через 2 мкс после начала периода: тогда последний заканчивается за 19 мкс до его конца.
const FIRST_PASS_TICKS: u16 = 2 * 96;

/// Кольцо на два цикла: пока процессор читает один, DMA пишет другой.
const RING: usize = 2 * ALL_SAMPLES;
static SAMPLES: [AtomicU16; RING] = [const { AtomicU16::new(0) }; RING];

pub struct Sensors {
    /// До какого места кольца отсчёты были готовы в прошлом цикле. `None`: опрос только что запустили.
    ready: Option<usize>,
}

impl Sensors {
    #[allow(clippy::type_complexity)]
    pub fn new(
        _parts: (Peri<'static, peripherals::ADC1>, Peri<'static, peripherals::DMA2_CH0>, Peri<'static, peripherals::TIM3>),
        _pins: (
            Peri<'static, peripherals::PA1>,
            Peri<'static, peripherals::PA2>,
            Peri<'static, peripherals::PA3>,
            Peri<'static, peripherals::PA5>,
        ),
    ) -> Self {
        RCC.ahb1enr().modify(|w| {
            w.set_gpioaen(true);
            w.set_dma2en(true);
        });
        RCC.apb1enr().modify(|w| w.set_tim3en(true));
        RCC.apb2enr().modify(|w| w.set_adc1en(true));
        RCC.apb2enr().read(); // узел отвечает через два такта после включения
        for pin in CHANNELS.map(usize::from) {
            GPIOA.pupdr().modify(|w| w.set_pupdr(pin, Pupdr::FLOATING));
            GPIOA.moder().modify(|w| w.set_moder(pin, Moder::ANALOG));
        }
        ADC1_COMMON.ccr().modify(|w| w.set_adcpre(Adcpre::DIV4)); // 96 / 4 = 24 МГц, не больше 36

        // TIM3 стоит и ждёт пуска TIM4 (ITR3). Источник выбирают раньше режима: иначе таймер увидит ложный пуск
        TIM3.psc().write_value(0);
        TIM3.arr().write(|w| w.set_arr(PASS_TICKS - 1));
        TIM3.egr().write(|w| w.set_ug(true));
        TIM3.cnt().write(|w| w.set_cnt(PASS_TICKS - FIRST_PASS_TICKS));
        TIM3.cr2().write(|w| w.set_mms(Mms::UPDATE));
        TIM3.smcr().write(|w| w.set_ts(Ts::ITR3));
        TIM3.smcr().modify(|w| w.set_sms(Sms::TRIGGER_MODE));

        let mut sensors = Self { ready: None };
        sensors.restart();
        sensors.ready = Some(0); // опрос начнётся вместе с периодом, поэтому первый же цикл получит полные показания
        sensors
    }

    /// Запустить опрос с чистого листа: так же требует описание процессора, если отсчёт потерян (§11.8.1).
    fn restart(&mut self) {
        self.ready = None;
        ADC1.cr2().write(|_| {}); // выключен, запуска от таймера нет
        let stream = DMA2.st(STREAM);
        stream.cr().modify(|w| w.set_en(false));
        while stream.cr().read().en() {} // поток закончит начатую передачу, это доли микросекунды
        DMA2.ifcr(STREAM / 4).write(|w| {
            w.set_tcif(STREAM % 4, true);
            w.set_htif(STREAM % 4, true);
            w.set_teif(STREAM % 4, true);
            w.set_dmeif(STREAM % 4, true);
            w.set_feif(STREAM % 4, true);
        });
        stream.par().write_value(ADC1.dr().as_ptr() as u32);
        stream.m0ar().write_value(SAMPLES.as_ptr() as u32);
        stream.ndtr().write(|w| w.set_ndt(RING as u16));
        stream.cr().write(|w| {
            w.set_chsel(0); // запросы АЦП1
            w.set_dir(Dir::PERIPHERAL_TO_MEMORY);
            w.set_circ(true);
            w.set_minc(true);
            w.set_psize(Size::BITS16);
            w.set_msize(Size::BITS16);
            w.set_pl(Pl::VERY_HIGH);
        });
        stream.cr().modify(|w| w.set_en(true));

        ADC1.sr().write(|_| {}); // нули снимают все флаги, и потерю отсчёта тоже
        ADC1.cr1().write(|w| w.set_scan(true));
        for channel in CHANNELS {
            ADC1.smpr2().modify(|w| w.set_smp(usize::from(channel), SampleTime::CYCLES144)); // 6 мкс и ещё 0,5 на счёт
        }
        let sensor_at = |at: usize| CHANNELS[at / BLOCK];
        ADC1.sqr3().write(|w| (0..6).for_each(|at| w.set_sq(at, sensor_at(at))));
        ADC1.sqr2().write(|w| (0..6).for_each(|at| w.set_sq(at, sensor_at(6 + at))));
        ADC1.sqr1().write(|w| {
            (0..4).for_each(|at| w.set_sq(at, sensor_at(12 + at)));
            w.set_l(PASS_SAMPLES as u8 - 1);
        });
        ADC1.cr2().write(|w| w.set_adon(true));
        asm::delay(3 * 96); // АЦП готов через 3 мкс, DS10314, таблица 65
        ADC1.cr2().write(|w| {
            w.set_adon(true);
            w.set_dma(true);
            w.set_dds(Dds::CONTINUOUS);
            w.set_extsel(0b1000); // TIM3_TRGO
            w.set_exten(Exten::RISING_EDGE);
        });
    }

    /// Показания четырёх датчиков за прошедшую миллисекунду.
    ///
    /// Нет новых отсчётов, значит, прежние повторять нельзя: датчик выглядел бы застывшим. Ответ тогда 0, это обрыв, и опрос
    /// запускают заново. Он готов через цикл.
    pub fn take(&mut self) -> [u16; SENSORS] {
        let written = RING - usize::from(DMA2.st(STREAM).ndtr().read().ndt());
        let ready = written / PASS_SAMPLES * PASS_SAMPLES % RING; // начатый проход не берём
        let before = self.ready.replace(ready);
        let healthy = DMA2.st(STREAM).cr().read().en() && !ADC1.sr().read().ovr();
        let fresh = before.map(|before| (ready + RING - before) % RING);
        match fresh {
            Some(ALL_SAMPLES..) if healthy => {
                let first = (ready + RING - ALL_SAMPLES) % RING;
                readings(&core::array::from_fn(|at| SAMPLES[(first + at) % RING].load(Ordering::Relaxed)))
            }
            None if healthy => [0; SENSORS],
            _ => {
                self.restart();
                [0; SENSORS]
            }
        }
    }
}
