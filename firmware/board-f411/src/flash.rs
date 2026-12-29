//! Энергонезависимая память: сектора 6 и 7 по 128 КБ, в каждом одна область хранения (`docs/storage.ru.md`).
//!
//! Пока память пишет или стирает, процессор стоит: программа лежит в ней же. Кусок занимает 32 мкс, не больше 200, стирание
//! сектора 1 с, не больше 2. RM0383: §3.6 запись и стирание, §3.5.2 кэш. DS10314, таблица 45.
use embassy_stm32::pac::FLASH;
use embassy_stm32::pac::flash::vals::Psize;
use embassy_stm32::{Peri, peripherals};
use tetc_core::safety::limits::STORAGE_AREA_BYTES;
use tetc_core::safety::storage::{AREA_PIECES, Area, BLANK, Memory, PIECE_BYTES, Piece};

const SECTOR_BYTES: usize = 128 * 1024;
const FIRST_SECTOR: u8 = 6;
const FIRST_ADDRESS: usize = 0x0804_0000;
const _: () = assert!(STORAGE_AREA_BYTES <= SECTOR_BYTES);

fn number(area: Area) -> usize {
    match area {
        Area::First => 0,
        Area::Second => 1,
    }
}

fn address(area: Area, piece: usize) -> *mut u32 {
    (FIRST_ADDRESS + number(area) * SECTOR_BYTES + piece * PIECE_BYTES) as *mut u32
}

pub struct FlashMemory(());

impl FlashMemory {
    pub fn new(_flash: Peri<'static, peripherals::FLASH>) -> Self {
        enable_caches();
        Self(())
    }

    /// Снять замок, выполнить `work`, дождаться конца и снова запереть. Ответ: ошибок не было.
    fn unlocked(&mut self, work: impl FnOnce()) -> bool {
        while FLASH.sr().read().bsy() {}
        FLASH.sr().modify(|_| {}); // единица снимает флаг: прошлые ошибки больше не нужны
        // загрузчик мог оставить память открытой, а лишний ключ закрыл бы её до сброса
        if FLASH.cr().read().lock() {
            FLASH.keyr().write_value(0x4567_0123);
            FLASH.keyr().write_value(0xCDEF_89AB);
        }
        work();
        while FLASH.sr().read().bsy() {}
        let status = FLASH.sr().read();
        FLASH.cr().write(|w| w.set_lock(true)); // заодно снимает разрешения писать и стирать
        !(status.pgserr() || status.pgperr() || status.pgaerr() || status.wrperr() || status.operr())
    }
}

impl Memory for FlashMemory {
    /// Этот процессор не умеет сообщать о повреждённом куске, поэтому «прочитать нельзя» не отвечает никогда.
    fn read(&self, area: Area, piece: usize) -> Option<Piece> {
        if piece >= AREA_PIECES {
            return None;
        }
        let at = address(area, piece);
        // SAFETY: адрес внутри сектора 6 или 7 и кратен 8, программы там нет (memory.x)
        let words = unsafe { [at.read_volatile(), at.add(1).read_volatile()] };
        let mut value = [0; PIECE_BYTES];
        for (bytes, word) in value.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            *bytes = word.to_le_bytes();
        }
        Some(value)
    }

    fn write(&mut self, area: Area, piece: usize, value: Piece) -> bool {
        if self.read(area, piece) != Some(BLANK) {
            return false;
        }
        let at = address(area, piece);
        let written = self.unlocked(|| {
            FLASH.cr().write(|w| {
                w.set_pg(true);
                w.set_psize(Psize::PSIZE32); // по 4 байта: питание процессора 3,3 В, а нужно не меньше 2,7
            });
            for (place, bytes) in value.as_chunks::<4>().0.iter().enumerate() {
                // SAFETY: кусок чистый, адрес внутри области
                unsafe { at.add(place).write_volatile(u32::from_le_bytes(*bytes)) };
                cortex_m::asm::dsb();
                while FLASH.sr().read().bsy() {}
            }
        });
        enable_caches(); // иначе прочитали бы не память, а её копию в кэше
        written && self.read(area, piece) == Some(value)
    }

    fn erase(&mut self, area: Area) {
        self.unlocked(|| {
            FLASH.cr().write(|w| {
                w.set_ser(true);
                w.set_snb(FIRST_SECTOR + number(area) as u8);
                w.set_psize(Psize::PSIZE32);
            });
            FLASH.cr().modify(|w| w.set_strt(true));
            cortex_m::asm::dsb();
        });
        enable_caches();
    }
}

/// Очистить и включить кэш команд, кэш данных и предвыборку. После стирания кэш хранит прежнее (§3.5.2), а очищают его только
/// выключенным.
fn enable_caches() {
    let acr = FLASH.acr();
    acr.modify(|w| {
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
