//! Движение по команде компьютера: он передаёт положения вперёд, по одному на каждый цикл (`docs/communication.ru.md`).
//!
//! Очередь кончилась, и команда больше не действует. Поэтому отдельного срока нет, а отключённый кабель, зависший компьютер и
//! закрытая программа заканчиваются одинаково.
use crate::safety::Mode;
use crate::safety::limits::COMPUTER_QUEUE_MS;

#[derive(Debug)]
pub struct ComputerMotion {
    /// Кольцо: очередь начинается с места `first`.
    positions: [f32; COMPUTER_QUEUE_MS],
    first: usize,
    count: usize,
    /// Номер положения, которое должно прийти следующим. `None`: движения нет.
    expected_number: Option<u32>,
}

impl ComputerMotion {
    pub const fn new() -> Self {
        Self { positions: [0.0; COMPUTER_QUEUE_MS], first: 0, count: 0, expected_number: None }
    }

    /// Пришли положения с номерами подряд, начиная с `number`. Номер ноль начинает новое движение, но только в штатном режиме
    /// (IND-14). Любой другой номер, кроме ожидаемого, означает опоздание или потерянный кадр: такие положения не берут.
    pub fn receive(&mut self, number: u32, positions: impl Iterator<Item = f32>, mode: Mode) {
        if number == 0 && mode == Mode::Normal {
            *self = Self { expected_number: Some(0), ..Self::new() };
        }
        if self.expected_number != Some(number) {
            return;
        }
        for (number, position) in (number..).zip(positions) {
            // места нет: номера собьются, и движение закончится вместе с очередью
            let free = (self.count < COMPUTER_QUEUE_MS).then(|| self.place(self.count));
            let Some(slot) = free.and_then(|place| self.positions.get_mut(place)) else { return };
            *slot = position;
            self.count = self.count.saturating_add(1);
            self.expected_number = number.checked_add(1);
        }
    }

    /// Положение для этого цикла (IND-13). `mode`: режим прошлого цикла.
    pub fn next(&mut self, mode: Mode) -> Option<f32> {
        if self.count == 0 || mode == Mode::Off {
            self.stop();
            return None;
        }
        let position = self.positions.get(self.first).copied();
        (self.first, self.count) = (self.place(1), self.count.saturating_sub(1));
        position
    }

    /// Закончить движение. Продолжение, которое ещё в пути, уже не примут.
    pub fn stop(&mut self) {
        (self.count, self.expected_number) = (0, None);
    }

    fn place(&self, offset: usize) -> usize {
        self.first.saturating_add(offset).checked_rem(COMPUTER_QUEUE_MS).unwrap_or(0)
    }
}

impl Default for ComputerMotion {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BLOCK: u32 = 20;

    /// Кадр движения: положения равны своим номерам.
    fn send(motion: &mut ComputerMotion, number: u32) {
        motion.receive(number, (number..number + BLOCK).map(|position| position as f32), Mode::Normal);
    }

    fn started(blocks: u32) -> ComputerMotion {
        let mut motion = ComputerMotion::new();
        (0..blocks).for_each(|block| send(&mut motion, block * BLOCK));
        motion
    }

    /// IND-13. Компьютер подаёт вовремя: каждый цикл получает своё положение, хоть кольцо и повернулось много раз.
    #[test]
    fn positions_come_one_per_cycle() {
        let mut motion = started(10);
        for cycle in 0..5000 {
            if cycle % BLOCK == 0 {
                send(&mut motion, 200 + cycle);
            }
            assert_eq!(motion.next(Mode::Normal), Some(cycle as f32));
        }
    }

    /// IND-13, IND-14. Компьютер замолчал: очередь доиграна, движение кончено, опоздавшее продолжение не принято.
    #[test]
    fn silence_ends_the_motion() {
        let mut motion = started(10);
        assert_eq!((0..).take_while(|_| motion.next(Mode::Normal).is_some()).count(), 200);
        send(&mut motion, 200);
        assert_eq!(motion.next(Mode::Normal), None);
        send(&mut motion, 0);
        assert_eq!(motion.next(Mode::Normal), Some(0.0), "новое движение начинается с нуля");
    }

    /// Кадр потерян: всё, что после него, не принято. Очередь доиграна, и движение кончено.
    #[test]
    fn lost_frame_ends_the_motion() {
        let mut motion = started(3);
        (4..10).for_each(|block| send(&mut motion, block * BLOCK));
        assert_eq!((0..).take_while(|_| motion.next(Mode::Normal).is_some()).count(), 60);
    }

    /// Очередь не больше `computer_queue_ms`, сколько бы ни прислали.
    #[test]
    fn queue_is_limited() {
        let mut motion = started(100);
        assert_eq!((0..).take_while(|_| motion.next(Mode::Normal).is_some()).count(), COMPUTER_QUEUE_MS);
    }

    /// IND-14. Начать можно только в штатном режиме, «отключено» заканчивает движение.
    #[test]
    fn starts_only_in_normal_mode() {
        for mode in [Mode::Off, Mode::StartCheck, Mode::ThrottleCalibration, Mode::ForcedClosing] {
            let mut motion = ComputerMotion::new();
            motion.receive(0, [50.0].into_iter(), mode);
            assert_eq!(motion.next(Mode::Normal), None, "{mode:?}");
        }
        let mut motion = started(10);
        assert_eq!(motion.next(Mode::ForcedClosing), Some(0.0), "защита закрывает заслонку, а движение идёт");
        assert_eq!(motion.next(Mode::Off), None);
        assert_eq!(motion.next(Mode::Normal), None);
    }
}
