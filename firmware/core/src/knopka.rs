//! Кнопка: одна на всё. Время здесь по часам, а не по числу тактов: после прогона накопленные такты проскакивают пачкой, и обычное
//! нажатие сходило за трёхсекундное (поймал Володя, 24.12).

/// Дребезг короче, мс; «держит» дольше, мс.
const DREBEZG: u64 = 20;
const DOLGO: u64 = 3000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Nazhatie {
    Net,
    /// Нажал и отпустил: говорим по отпусканию.
    Raz,
    /// Держит три секунды: говорим сразу, отпускания не ждём.
    Dolgo,
}

/// Нажатое ещё до нас не считается, пока не отпустят: та же кнопка, что запустила прогон, его не остановит, и та, что остановила,
/// не запустит новый.
#[derive(Clone, Copy, Debug, Default)]
pub struct Knopka {
    s: Option<u64>,
    otpuskali: bool,
    dolgo: bool,
}

impl Knopka {
    /// Стоим и ждём: что сделал человек.
    pub fn prostoy(&mut self, nazhata: bool, ms: u64) -> Nazhatie {
        let derzhit = self.s.map_or(0, |s| ms.saturating_sub(s));
        if nazhata {
            self.s.get_or_insert(ms);
            if self.otpuskali && !self.dolgo && derzhit >= DOLGO {
                self.dolgo = true;
                return Nazhatie::Dolgo;
            }
            return Nazhatie::Net;
        }
        let raz = self.otpuskali && !self.dolgo && derzhit >= DREBEZG;
        *self = Knopka { s: None, otpuskali: true, dolgo: false };
        if raz { Nazhatie::Raz } else { Nazhatie::Net }
    }

    /// Едем: пора ли стоп. Отпускания не ждём.
    pub fn stop(&mut self, nazhata: bool, ms: u64) -> bool {
        if !nazhata {
            *self = Knopka { s: None, otpuskali: true, dolgo: false };
            return false;
        }
        self.otpuskali && ms.saturating_sub(*self.s.get_or_insert(ms)) >= DREBEZG
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    /// Нажата в эти промежутки, мс -> что услышали и когда.
    fn prostoy(nazh: &[(u64, u64)], shag: u64) -> Vec<(u64, Nazhatie)> {
        let mut k = Knopka::default();
        (0..12_000)
            .step_by(shag as usize)
            .map(|t| (t, k.prostoy(nazh.iter().any(|&(a, b)| (a..b).contains(&t)), t)))
            .filter(|x| x.1 != Nazhatie::Net)
            .collect()
    }

    #[test]
    fn raz_i_dolgo() {
        assert_eq!(prostoy(&[(1000, 1150)], 10), [(1150, Nazhatie::Raz)]);
        assert_eq!(prostoy(&[(1000, 6000)], 10), [(4000, Nazhatie::Dolgo)], "один раз и без ожидания отпускания");
        assert_eq!(prostoy(&[(1000, 1010)], 10), [], "дребезг");
        assert_eq!(prostoy(&[(0, 5000), (6000, 6100)], 10), [(6100, Nazhatie::Raz)], "зажатая до нас не считается");
    }

    #[test]
    fn stop_v_progone() {
        let mut k = Knopka::default();
        // ею же и запустили: ещё 100 мс держат, потом отпустили, потом жмут стоп
        let t = (0..1000u64).find(|&t| k.stop(!(100..500).contains(&t), t));
        assert_eq!(t, Some(520));
    }
}
