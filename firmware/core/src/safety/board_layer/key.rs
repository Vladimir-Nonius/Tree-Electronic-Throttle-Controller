//! Кнопка KEY: нажатие или дребезг (`docs/bench.ru.md`, «Кнопка KEY»).
use crate::safety::limits::KEY_PRESS_MS;

#[derive(Clone, Copy, Debug)]
pub struct KeyButton {
    /// Сколько циклов подряд кнопка в этом положении.
    steady_ms: u32,
    down: bool,
    /// Кнопка побыла отпущенной, следующее нажатие засчитают. При запуске «нет»: зажатую до него не считают.
    ready: bool,
}

impl KeyButton {
    pub const fn new() -> Self {
        Self { steady_ms: 0, down: false, ready: false }
    }

    /// Раз в цикл. `down`: контакт сейчас замкнут. Ответ «да» один раз за нажатие.
    pub fn pressed(&mut self, down: bool) -> bool {
        self.steady_ms = if down == self.down { self.steady_ms.saturating_add(1) } else { 1 };
        self.down = down;
        if self.steady_ms < KEY_PRESS_MS {
            return false;
        }
        let pressed = down && self.ready;
        self.ready = !down;
        pressed
    }
}

impl Default for KeyButton {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Контакт замкнут в эти промежутки, мс. Ответ: когда засчитано нажатие.
    fn presses(down: impl Fn(u32) -> bool) -> Vec<u32> {
        let mut key = KeyButton::new();
        (1..=2000).filter(|ms| key.pressed(down(*ms))).collect()
    }

    #[test]
    fn one_press_counts_once() {
        assert_eq!(presses(|ms| (101..=1500).contains(&ms)), [120]);
        assert_eq!(presses(|ms| (101..=200).contains(&ms) || (301..=400).contains(&ms)), [120, 320]);
        assert_eq!(presses(|ms| (101..=119).contains(&ms)), [], "на миллисекунду короче");
    }

    /// Дребезг при нажатии и при отпускании, помеха посреди удержания.
    #[test]
    fn bounce_is_not_a_press() {
        assert_eq!(presses(|ms| (101..=400).contains(&ms) && !(ms < 110 && ms % 3 == 0)), [128]);
        assert_eq!(presses(|ms| (101..=400).contains(&ms) || (ms > 400 && ms < 415 && ms % 2 == 0)), [120]);
        assert_eq!(presses(|ms| (101..=400).contains(&ms) && ms != 250), [120]);
        assert_eq!(presses(|ms| ms % 25 < 10), [], "короткие помехи подряд");
    }

    /// Кнопку держали ещё до запуска процессора.
    #[test]
    fn held_before_the_start_does_not_count() {
        assert_eq!(presses(|ms| ms <= 500 || (601..=700).contains(&ms)), [620]);
        assert_eq!(presses(|_| true), []);
    }
}
