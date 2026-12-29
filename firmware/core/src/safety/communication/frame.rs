//! Кадр: знак, данные и контрольная сумма CRC-32 (`docs/communication.ru.md`, «Кадр»).
//!
//! На проводе кадр стоит между двумя нулями, а внутри него нулей нет: на месте каждого нуля стоит расстояние до следующего
//! (COBS). Поэтому после любой помехи следующий кадр находится сам.
use crate::safety::retained::{Writer, checksum};

/// Знак и данные вместе.
pub const FRAME_BYTES: usize = 96;
const SUM_BYTES: usize = 4;
/// Кадр на проводе: ещё контрольная сумма, первое расстояние и два нуля.
pub const WIRE_BYTES: usize = FRAME_BYTES + SUM_BYTES + 3;

/// Знаки кадров, которые передаёт контроллер.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Sign {
    /// Состав: версия программы, имена и типы граф.
    Composition = b'L',
    /// Строка цикла.
    Cycle = b'C',
    ThrottleProfile = b'T',
    GripProfile = b'G',
    CalibrationResult = b'R',
    /// Неисправность этой поездки.
    Fault = b'F',
    /// Запись журнала неисправностей контроллера.
    SavedFault = b'S',
}

/// Один кадр, ещё не упакованный.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    bytes: [u8; FRAME_BYTES],
    length: u8,
}

impl Frame {
    /// Составить кадр. Лишние данные отбрасывает: размер проверяет тест.
    pub fn new(sign: u8, write_data: impl FnOnce(&mut Writer)) -> Self {
        let mut bytes = [0; FRAME_BYTES];
        let mut to = Writer::new(&mut bytes);
        to.u8(sign);
        write_data(&mut to);
        let free = to.free_bytes();
        Self { bytes, length: FRAME_BYTES.saturating_sub(free) as u8 }
    }

    fn content(&self) -> &[u8] {
        self.bytes.get(..usize::from(self.length)).unwrap_or(&[])
    }

    /// Знак и данные.
    pub fn split(&self) -> Option<(u8, &[u8])> {
        self.content().split_first().map(|(sign, data)| (*sign, data))
    }

    /// Упаковать для провода. Ответ: занятая часть буфера.
    pub fn pack<'a>(&self, wire: &'a mut [u8; WIRE_BYTES]) -> &'a [u8] {
        let mut whole = [0; FRAME_BYTES + SUM_BYTES];
        let mut to = Writer::new(&mut whole);
        to.bytes(self.content());
        to.u32(checksum(self.content()));
        let free = to.free_bytes();
        let mut to = Writer::new(wire);
        to.u8(0);
        for block in used(&whole, free).split(|byte| *byte == 0) {
            to.u8(block.len().saturating_add(1) as u8);
            to.bytes(block);
        }
        to.u8(0);
        let free = to.free_bytes();
        used(wire, free)
    }

    /// Распаковать то, что стояло между нулями (IND-12). `None`: кадр повреждён.
    fn unpack(mut packed: &[u8]) -> Option<Self> {
        let mut whole = [0; FRAME_BYTES + SUM_BYTES];
        let mut to = Writer::new(&mut whole);
        while let Some((distance, rest)) = packed.split_first() {
            let (block, rest) = rest.split_at_checked(usize::from(*distance).checked_sub(1)?)?;
            to.bytes(block);
            if !rest.is_empty() {
                to.u8(0);
            }
            packed = rest;
        }
        let free = to.free_bytes();
        let (content, sum) = used(&whole, free).split_last_chunk()?;
        let (sign, data) = content.split_first()?;
        (checksum(content) == u32::from_le_bytes(*sum)).then(|| Self::new(*sign, |to| to.bytes(data)))
    }
}

/// Занятая часть буфера, в котором осталось свободно столько байтов.
fn used(bytes: &[u8], free: usize) -> &[u8] {
    bytes.get(..bytes.len().saturating_sub(free)).unwrap_or(&[])
}

/// Собирает кадры из байтов, которые пришли по проводу.
#[derive(Debug)]
pub struct FrameReceiver {
    packed: [u8; WIRE_BYTES],
    count: usize,
}

impl FrameReceiver {
    pub const fn new() -> Self {
        Self { packed: [0; WIRE_BYTES], count: 0 }
    }

    /// Следующий байт. Ответ: кадр, если он закончился этим байтом и цел.
    pub fn receive(&mut self, byte: u8) -> Option<Frame> {
        if byte != 0 {
            // лишним байтам места нет, но их считают: такой кадр слишком длинный, и его не распакуют
            if let Some(slot) = self.packed.get_mut(self.count) {
                *slot = byte;
            }
            self.count = self.count.saturating_add(1);
            return None;
        }
        let count = core::mem::take(&mut self.count);
        Frame::unpack(self.packed.get(..count)?)
    }
}

impl Default for FrameReceiver {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(data: &[u8]) -> Frame {
        Frame::new(b'M', |to| to.bytes(data))
    }

    fn receive(bytes: &[u8]) -> Vec<Vec<u8>> {
        let mut receiver = FrameReceiver::new();
        bytes.iter().filter_map(|byte| receiver.receive(*byte)).map(|frame| frame.content().to_vec()).collect()
    }

    /// Любой длины и с любыми нулями кадр доходит целым, а на проводе нули стоят только по краям.
    #[test]
    fn every_length_survives() {
        for length in 0..FRAME_BYTES {
            for data in [vec![0; length], vec![0xFF; length], (0..length).map(|at| (at % 3) as u8).collect::<Vec<_>>()] {
                let mut wire = [0xAA; WIRE_BYTES];
                let packed = frame(&data).pack(&mut wire);
                assert!(packed[0] == 0 && packed[packed.len() - 1] == 0 && !packed[1..packed.len() - 1].contains(&0));
                assert_eq!(receive(packed), [[b"M", &data[..]].concat()]);
            }
        }
    }

    /// IND-12. Испорчен любой байт на любое значение: кадр отброшен, а следующий за ним цел.
    #[test]
    fn damaged_frame_is_dropped() {
        let (mut wire, mut next) = ([0; WIRE_BYTES], [0; WIRE_BYTES]);
        let good = frame(&[7, 0, 0, 200, 1, 0]).pack(&mut wire).to_vec();
        let next = frame(&[42]).pack(&mut next);
        for at in 0..good.len() {
            for change in 1..=255 {
                let mut bad = good.clone();
                bad[at] ^= change;
                let inside = at > 0 && at < good.len() - 1;
                let received = receive(&[&bad, next].concat());
                assert!(received.contains(&b"M*".to_vec()), "{at} {change}");
                assert!(!inside || received.len() == 1, "{at} {change} {received:?}");
            }
        }
    }

    /// Мусор любой длины перед кадром ему не мешает.
    #[test]
    fn garbage_before_a_frame() {
        let mut wire = [0; WIRE_BYTES];
        let good = frame(&[1, 2, 3]).pack(&mut wire);
        for length in 0..300 {
            let garbage: Vec<u8> = (0..length).map(|at: usize| (at * 37 % 251) as u8).collect();
            assert_eq!(receive(&[&garbage, good].concat()), [vec![b'M', 1, 2, 3]], "{length}");
        }
    }
}
