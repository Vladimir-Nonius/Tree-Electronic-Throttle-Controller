//! Мост TA6586: таймер TIM4, выводы PB7 (вход FI) и PB8 (вход BI). Тот же таймер запускает цикл управления (TIME-03).
//!
//! | FI | BI | мотор |
//! |---|---|---|
//! | 0 | 0 | свободен |
//! | 1 | 0 | открывает заслонку |
//! | 0 | 1 | закрывает |
//! | 1 | 1 | закорочен, тормозит |
//!
//! На стенде входы притянуты к 5 В, поэтому выводы работают открытым стоком: процессор только притягивает вход к нулю.
//! RM0383: §13 таймеры TIM2…TIM5, §8 выводы. DS10314, таблица 9: TIM4 это альтернативная функция AF2.
use embassy_stm32::pac::gpio::vals::{Moder, Ospeedr, Ot, Pupdr};
use embassy_stm32::pac::timer::vals::{Mms, Ocm};
use embassy_stm32::pac::{GPIOB, RCC, TIM4};
use embassy_stm32::peripherals;
use embassy_stm32::{Peri, pac};
use tetc_core::safety::limits::PWM_FREQUENCY_HZ;

const FI: usize = 7;
const BI: usize = 8;
/// Каналы таймера, счёт с нуля: PB7 это TIM4_CH2, PB8 это TIM4_CH3.
const FI_CHANNEL: usize = 1;
const BI_CHANNEL: usize = 2;

/// Таймер получает 96 МГц: шина APB1 работает на 48, а таймерам её частоту удваивают. Делитель 2 даёт 48 отсчётов в микросекунде.
const TICKS_PER_US: u32 = 48;
/// Отсчётов в периоде ШИМ.
pub const PERIOD: u32 = TICKS_PER_US * 1_000_000 / PWM_FREQUENCY_HZ;

pub struct Bridge(());

impl Bridge {
    /// Мотор свободен с первого мгновения: сначала выводы держат ноль сами, и только готовому таймеру их отдают.
    pub fn new(
        _timer: Peri<'static, peripherals::TIM4>,
        _pins: (Peri<'static, peripherals::PB7>, Peri<'static, peripherals::PB8>),
    ) -> Self {
        RCC.ahb1enr().modify(|w| w.set_gpioben(true));
        RCC.apb1enr().modify(|w| w.set_tim4en(true));
        RCC.apb1enr().read(); // узел отвечает через два такта после включения
        for pin in [FI, BI] {
            GPIOB.otyper().modify(|w| w.set_ot(pin, Ot::OPEN_DRAIN));
            GPIOB.pupdr().modify(|w| w.set_pupdr(pin, Pupdr::FLOATING));
            GPIOB.ospeedr().modify(|w| w.set_ospeedr(pin, Ospeedr::LOW_SPEED));
        }
        force_off();

        TIM4.psc().write_value(1);
        TIM4.arr().write(|w| w.set_arr((PERIOD - 1) as u16));
        TIM4.cr1().write(|w| w.set_arpe(true));
        // пуск этого таймера запускает TIM3, который ведёт опрос датчиков
        TIM4.cr2().write(|w| w.set_mms(Mms::ENABLE));
        let mut bridge = Self(());
        for channel in [FI_CHANNEL, BI_CHANNEL] {
            // вторая форма ШИМ: от начала периода до CCR на выводе 0, затем 1. Новое значение CCR ждёт начала периода (TIME-04)
            TIM4.ccmr_output(channel / 2).modify(|w| {
                w.set_ocm(channel % 2, Ocm::PWM_MODE2);
                w.set_ocpe(channel % 2, true);
            });
        }
        bridge.execute(None);
        TIM4.egr().write(|w| w.set_ug(true)); // записанное вступает в силу сейчас, а не через период
        TIM4.sr().write(|w| w.set_uif(false));
        TIM4.ccer().write(|w| {
            w.set_cce(FI_CHANNEL, true);
            w.set_cce(BI_CHANNEL, true);
        });
        GPIOB.afr(FI / 8).modify(|w| w.set_afr(FI % 8, 2));
        GPIOB.afr(BI / 8).modify(|w| w.set_afr(BI % 8, 2));
        for pin in [FI, BI] {
            GPIOB.moder().modify(|w| w.set_moder(pin, Moder::ALTERNATE));
        }
        bridge
    }

    /// Пустить таймер. Дальше он сам запускает цикл управления раз в период.
    pub fn start(&mut self) {
        TIM4.dier().write(|w| w.set_uie(true));
        TIM4.cr1().modify(|w| w.set_cen(true));
    }

    /// Подать напряжение долей периода: плюс открывает, минус закрывает. `None`: оба входа в нуле, мотор свободен (BRD-05).
    ///
    /// Тянет мотор начало периода, остаток он закорочен. Вступает в силу с начала следующего периода.
    pub fn execute(&mut self, duty: Option<f32>) {
        let low_ticks = |share: f32| ((share.clamp(0.0, 1.0) * PERIOD as f32) as u32).min(PERIOD) as u16;
        // сколько отсчётов от начала периода каждый вход стоит в нуле. Весь период это `PERIOD`: счётчик до него не доходит
        let (fi, bi) = match duty {
            None => (PERIOD as u16, PERIOD as u16),
            Some(duty) => (low_ticks(-duty), low_ticks(duty)),
        };
        // оба входа меняются в одном и том же периоде, даже если он кончается прямо сейчас
        TIM4.cr1().modify(|w| w.set_udis(true));
        TIM4.ccr(FI_CHANNEL).write(|w| w.set_ccr(fi));
        TIM4.ccr(BI_CHANNEL).write(|w| w.set_ccr(bi));
        TIM4.cr1().modify(|w| w.set_udis(false));
    }

    /// Цикл начался: снять флаг, по которому таймер вызвал прерывание.
    pub fn acknowledge(&mut self) {
        TIM4.sr().write(|w| {
            *w = pac::timer::regs::SrGp16(u32::MAX); // остальные флаги единицей не изменить
            w.set_uif(false);
        });
    }

    /// Сколько микросекунд идёт период.
    pub fn time_us(&self) -> u32 {
        u32::from(TIM4.cnt().read().cnt()) / TICKS_PER_US
    }

    /// Начался следующий период, а цикл ещё не закончился.
    pub fn period_is_over(&self) -> bool {
        TIM4.sr().read().uif()
    }
}

/// Оба входа моста в ноль, сразу и в обход таймера: мотор свободен.
pub fn force_off() {
    GPIOB.bsrr().write(|w| {
        w.set_br(FI, true);
        w.set_br(BI, true);
    });
    GPIOB.moder().modify(|w| {
        w.set_moder(FI, Moder::OUTPUT);
        w.set_moder(BI, Moder::OUTPUT);
    });
}
