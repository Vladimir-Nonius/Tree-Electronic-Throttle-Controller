//! Что программа знает о себе: цела ли она, почему запустилась и что осталось в памяти от прошлого запуска.
//!
//! Длину и контрольную сумму вписывает `flash.sh` в два слова таблицы прерываний, которые процессору не нужны. Сумму считает
//! узел CRC процессора: RM0383 §4. Причины сброса: §6.3.18.
use core::mem::MaybeUninit;

use embassy_stm32::pac::{CRC, RCC};
use embassy_stm32::{Peri, peripherals};
use tetc_core::safety::SelfTestStatus;
use tetc_core::safety::board_layer::kept::Kept;
use tetc_core::safety::limits::PROGRAM_CHECK_TIME_S;

const START: usize = 0x0800_0000;
/// Больше программа быть не может: дальше лежат области хранения.
const WORDS_MAX: usize = 256 * 1024 / 4;
/// Свободные слова таблицы прерываний: длина программы в словах и её контрольная сумма.
const LENGTH_WORD: usize = 8;
const CHECKSUM_WORD: usize = 9;
/// Сколько слов проверять за цикл, чтобы вся программа проверялась вдвое быстрее `program_check_time_s`.
const PART_WORDS: usize = 2 * WORDS_MAX / (PROGRAM_CHECK_TIME_S as usize * 1000) + 1;

fn word(number: usize) -> u32 {
    // SAFETY: номер меньше WORDS_MAX, это память программы
    unsafe { ((START + number * 4) as *const u32).read_volatile() }
}

/// Проверка программы по контрольной сумме: целиком при запуске, затем частями без остановки (CPU-01, CPU-10).
pub struct ProgramCheck {
    /// Следующее слово.
    next: usize,
    status: SelfTestStatus,
}

impl ProgramCheck {
    pub fn new(_crc: Peri<'static, peripherals::CRC>) -> Self {
        RCC.ahb1enr().modify(|w| w.set_crcen(true));
        RCC.ahb1enr().read(); // узел отвечает через два такта после включения
        CRC.cr().write(|w| w.set_reset(true));
        let mut check = Self { next: 0, status: SelfTestStatus::Ok };
        check.step(WORDS_MAX);
        check
    }

    /// Контрольная сумма, вписанная в программу. По ней программу узнают.
    pub fn checksum() -> u32 {
        word(CHECKSUM_WORD)
    }

    /// Часть проверки, одна за цикл. Один раз найденная ошибка остаётся до сброса.
    pub fn part(&mut self) -> SelfTestStatus {
        self.step(PART_WORDS);
        self.status
    }

    fn step(&mut self, count: usize) {
        let length = word(LENGTH_WORD) as usize;
        if !(CHECKSUM_WORD + 1..=WORDS_MAX).contains(&length) {
            self.status = SelfTestStatus::ProgramDamaged; // длина не вписана или испорчена
            return;
        }
        let end = length.min(self.next + count);
        for number in self.next..end {
            // сами вписанные слова в сумму не входят
            CRC.dr().write_value(if matches!(number, LENGTH_WORD | CHECKSUM_WORD) { 0 } else { word(number) });
        }
        self.next = end;
        if end == length {
            if CRC.dr().read() != Self::checksum() {
                self.status = SelfTestStatus::ProgramDamaged;
            }
            CRC.cr().write(|w| w.set_reset(true));
            self.next = 0;
        }
    }
}

/// Процессор сбросили watchdog или сама программа, а не питание и не кнопка RESET. Спросить можно один раз: ответ стирается.
pub fn reset_by_itself() -> bool {
    let flags = RCC.csr().read();
    RCC.csr().modify(|w| w.set_rmvf(true));
    let power = flags.porrstf() || flags.borrstf();
    !power && (flags.wdgrstf() || flags.wwdgrstf() || flags.sftrstf())
}

/// Память, которую запуск не очищает.
#[unsafe(link_section = ".uninit.KEPT")]
static mut KEPT: MaybeUninit<Kept> = MaybeUninit::uninit();

/// Что осталось от прошлого запуска. Вызывают один раз.
pub fn kept() -> &'static mut Kept {
    // black_box: компилятор не должен считать содержимое неизвестным и выбрасывать чтение
    let place = core::hint::black_box(&raw mut KEPT).cast::<Kept>();
    // SAFETY: `Kept` состоит из одних байтов, для него годится любое содержимое; ссылка одна, вызов один
    unsafe { &mut *place }
}
