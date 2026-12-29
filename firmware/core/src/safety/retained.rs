//! Запись и чтение сохранённого состояния: байты по порядку и контрольная сумма (STRT-05).
//!
//! Что именно сохранять, решает каждая функция сама. Здесь только укладка чисел в байты.

/// Пишет числа в готовый массив байтов. Лишние байты отбрасывает: размер проверяет тест.
pub struct Writer<'a> {
    free: &'a mut [u8],
}

impl<'a> Writer<'a> {
    pub fn new(bytes: &'a mut [u8]) -> Self {
        Self { free: bytes }
    }

    /// Одно число. Его длина известна компилятору, поэтому запись занимает несколько команд: чисел за цикл больше двухсот.
    #[inline]
    fn number<const SIZE: usize>(&mut self, value: [u8; SIZE]) {
        self.free = match core::mem::take(&mut self.free).split_first_chunk_mut() {
            Some((place, rest)) => {
                *place = value;
                rest
            }
            None => &mut [],
        };
    }

    pub fn bytes(&mut self, values: &[u8]) {
        let count = values.len().min(self.free.len());
        let (place, rest) = core::mem::take(&mut self.free).split_at_mut(count);
        place.copy_from_slice(values.get(..count).unwrap_or(&[]));
        self.free = rest;
    }

    pub fn bool(&mut self, value: bool) {
        self.number([u8::from(value)]);
    }

    pub fn u8(&mut self, value: u8) {
        self.number([value]);
    }

    pub fn u16(&mut self, value: u16) {
        self.number(value.to_le_bytes());
    }

    pub fn u32(&mut self, value: u32) {
        self.number(value.to_le_bytes());
    }

    pub fn u128(&mut self, value: u128) {
        self.number(value.to_le_bytes());
    }

    pub fn f32(&mut self, value: f32) {
        self.number(value.to_le_bytes());
    }

    /// Число, которого может не быть: признак и само число.
    pub fn optional_f32(&mut self, value: Option<f32>) {
        self.bool(value.is_some());
        self.f32(value.unwrap_or(0.0));
    }

    /// Сколько байтов осталось свободно.
    pub fn free_bytes(&self) -> usize {
        self.free.len()
    }
}

/// Читает числа в том же порядке. Если байты кончились, отвечает `None`.
pub struct Reader<'a> {
    rest: core::slice::Iter<'a, u8>,
}

impl<'a> Reader<'a> {
    pub fn new(bytes: &'a [u8]) -> Self {
        Self { rest: bytes.iter() }
    }

    fn bytes<const N: usize>(&mut self) -> Option<[u8; N]> {
        let mut values = [0; N];
        for value in &mut values {
            *value = *self.rest.next()?;
        }
        Some(values)
    }

    pub fn bool(&mut self) -> Option<bool> {
        self.u8().map(|value| value != 0)
    }

    pub fn u8(&mut self) -> Option<u8> {
        self.rest.next().copied()
    }

    pub fn u16(&mut self) -> Option<u16> {
        self.bytes().map(u16::from_le_bytes)
    }

    pub fn u32(&mut self) -> Option<u32> {
        self.bytes().map(u32::from_le_bytes)
    }

    pub fn u128(&mut self) -> Option<u128> {
        self.bytes().map(u128::from_le_bytes)
    }

    pub fn f32(&mut self) -> Option<f32> {
        self.bytes().map(f32::from_le_bytes)
    }

    pub fn optional_f32(&mut self) -> Option<Option<f32>> {
        let present = self.bool()?;
        let value = self.f32()?;
        Some(present.then_some(value))
    }
}

/// Контрольная сумма CRC-32 (STRT-05, STOR-01). Считает по байту: после сброса в пути нужно успеть прочитать всю память.
pub fn checksum(bytes: &[u8]) -> u32 {
    let remainder = |byte: u32| REMAINDERS.get((byte & 0xFF) as usize).copied().unwrap_or(0);
    !bytes.iter().fold(u32::MAX, |sum, byte| (sum >> 8) ^ remainder(sum ^ u32::from(*byte)))
}

/// Остатки от деления одного байта на многочлен CRC-32.
#[expect(clippy::indexing_slicing, reason = "таблицу вычисляет компилятор")]
const REMAINDERS: [u32; 256] = {
    let mut table = [0; 256];
    let mut byte = 0;
    while byte < table.len() {
        let mut remainder = byte as u32;
        let mut bit = 0;
        while bit < 8 {
            remainder = if remainder & 1 == 0 { remainder >> 1 } else { (remainder >> 1) ^ 0xEDB8_8320 };
            bit += 1;
        }
        table[byte] = remainder;
        byte += 1;
    }
    table
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_survive() {
        let mut bytes = [0; 33];
        let mut to = Writer::new(&mut bytes);
        to.bool(true);
        to.u32(70_000);
        to.f32(-2.5);
        to.optional_f32(None);
        to.u128(1 << 82);
        to.u8(7);
        to.u16(40_000);
        assert_eq!(to.free_bytes(), 0);
        let mut from = Reader::new(&bytes);
        assert_eq!(from.bool(), Some(true));
        assert_eq!(from.u32(), Some(70_000));
        assert_eq!(from.f32(), Some(-2.5));
        assert_eq!(from.optional_f32(), Some(None));
        assert_eq!(from.u128(), Some(1 << 82));
        assert_eq!(from.u8(), Some(7));
        assert_eq!(from.u16(), Some(40_000));
        assert_eq!(from.u8(), None);
    }

    /// Общеизвестная проверка CRC-32: строка «123456789» даёт CBF43926.
    #[test]
    fn checksum_matches_standard() {
        assert_eq!(checksum(b"123456789"), 0xCBF4_3926);
    }
}
