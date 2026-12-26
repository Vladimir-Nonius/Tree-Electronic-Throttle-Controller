//! Путь: куда и как быстро ехать заслонке, чтобы прийти за рукой без дрожи и рывков. И рядом решение «едем или стоим».

use crate::DT;
use crate::chisla::sgn;

/// Наибольшее окно одного среднего, мс.
const N_MAX: usize = 32;
/// Память на задержку мотора, мс.
pub const N_D: usize = 8;

/// Рука -> три средних подряд. Проскочить руку путь не может, рывок ограничен, а скорость и разгон у него гладкие: их и просит
/// формула вольт.
#[derive(Clone, Copy, Debug)]
pub struct Put {
    raw: f32,
    b: [[f32; N_MAX]; 3],
    i: usize,
    n: usize,
    /// Место, % хода; скорость, %/с; разгон, %/с².
    pub x: f32,
    pub v: f32,
    pub a: f32,
}

impl Put {
    /// `n` мс одно среднее; начинаем стоя в `x`.
    pub fn new(n: usize, x: f32) -> Self {
        Put { raw: x, b: [[x; N_MAX]; 3], i: 0, n: n.clamp(4, N_MAX), x, v: 0.0, a: 0.0 }
    }

    pub fn takt(&mut self, ruka: f32, v_max: f32) {
        // быстрее мотора не бывает; заодно одиночный выброс ручки сдвинет путь на сотые доли процента
        self.raw += (ruka - self.raw).clamp(-v_max * DT, v_max * DT);
        self.i = (self.i + 1) % self.n;
        let mut x = self.raw;
        for b in self.b.iter_mut() {
            if let Some(c) = b.get_mut(self.i) {
                *c = x;
            }
            x = b.iter().take(self.n).sum::<f32>() / self.n as f32;
        }
        let v = (x - self.x) / DT;
        self.a = (v - self.v) / DT;
        (self.x, self.v) = (x, v);
    }
}

/// Что было `q` мс назад (дробное, меньше N_D − 1).
#[derive(Clone, Copy, Debug)]
pub struct Nazad {
    b: [f32; N_D],
    i: usize,
}

impl Nazad {
    pub fn new(x: f32) -> Self {
        Nazad { b: [x; N_D], i: 0 }
    }

    pub fn takt(&mut self, x: f32, q: f32) -> f32 {
        self.i = (self.i + 1) % N_D;
        if let Some(c) = self.b.get_mut(self.i) {
            *c = x;
        }
        let k = q as usize;
        let f = q - k as f32;
        let at = |j: usize| self.b.get((self.i + N_D - j) % N_D).copied().unwrap_or(x);
        at(k) * (1.0 - f) + at(k + 1) * f
    }
}

/// Дрожь ручки, которую не считать движением, % хода.
const DROZH: f32 = 0.35;
/// Быстрее этого, %/с, точно едем; медленнее `V_ST` стоим.
const V_B: f32 = 40.0;
const V_ST: f32 = 4.0;

/// Куда едет рука: −1, 0, +1. Пока путь ходит вокруг места в пределах `DROZH` и не быстрее `V_B`, рука стоит. Нужно только для
/// решений (трение, стук): сам путь повторяет ручку без люфта.
///
/// Урок 23.12: контакт ручки моргал на 0,5 %, рябь пути 0,15 % читалась как «туда-обратно», трение меняло знак (±1 В) 24 раза в
/// секунду, заслонка раскачалась, и сторож выключил мост.
#[derive(Clone, Copy, Debug, Default)]
pub struct Kuda {
    /// 0 стоим, ±1 сторона хода.
    pub d: f32,
    /// Едем: дальняя точка по ходу. Стоим: место стоянки.
    yak: f32,
    /// Едем медленнее `V_ST`, мс.
    tih: u8,
}

impl Kuda {
    pub fn new(x: f32) -> Self {
        Kuda { yak: x, ..Kuda::default() }
    }

    /// Путь: место и скорость сейчас, скорость задержку назад.
    pub fn takt(&mut self, x: f32, v: f32, vd: f32) {
        if self.d == 0.0 {
            // место стоянки ползёт за рукой не быстрее V_ST
            self.yak += (x - self.yak).clamp(-V_ST * DT, V_ST * DT);
            if (x - self.yak).abs() > DROZH || v.abs() > V_B {
                self.d = if v.abs() > V_B { sgn(v) } else { sgn(x - self.yak) };
                (self.yak, self.tih) = (x, 0);
            }
            return;
        }
        if (x - self.yak) * self.d > 0.0 {
            self.yak = x;
        }
        if (self.yak - x) * self.d > DROZH || v * self.d < -V_B {
            (self.d, self.yak, self.tih) = (-self.d, x, 0);
        }
        self.tih = if v.abs() < V_ST && vd.abs() < V_ST { self.tih.saturating_add(1) } else { 0 };
        if self.tih >= 2 {
            (self.d, self.yak) = (0.0, x);
        }
    }

    pub fn stoim(&self) -> bool {
        self.d == 0.0
    }
}
