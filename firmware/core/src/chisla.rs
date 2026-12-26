//! Числа без libm: в `core` у f32 нет ни корня, ни синуса. Ничего не паникует: негодное на входе даёт ноль.

/// Число годное и больше нуля (NaN, ∞, 0 и отрицательное — «нет данных»).
pub fn pos(x: f32) -> bool {
    x.is_finite() && x > 0.0
}

/// Квадратный корень: начальное приближение по битам + 4 шага Ньютона (относительная ошибка < 1e-6 на всей шкале).
/// Не число, ноль и отрицательное -> 0; бесконечность -> она же.
pub fn sqrt(x: f32) -> f32 {
    if x.is_nan() || x <= 0.0 {
        return 0.0;
    }
    if x.is_infinite() {
        return x;
    }
    let mut y = f32::from_bits((x.to_bits() >> 1) + 0x1fbd_1df5);
    for _ in 0..4 {
        y = 0.5 * (y + x / y);
    }
    y
}

/// Кубический корень (Ньютон сверху), x ≥ 0; не число и x ≤ 0 -> 0.
pub fn cbrt(x: f32) -> f32 {
    if x <= 0.0 || x.is_nan() {
        return 0.0;
    }
    let mut r = if x > 1.0 { x } else { 1.0 };
    for _ in 0..60 {
        r -= (r * r * r - x) / (3.0 * r * r);
    }
    r
}

/// x в [lo, hi] без паники (у `f32::clamp` — assert на пределы).
pub fn clamp(x: f32, lo: f32, hi: f32) -> f32 {
    x.max(lo).min(hi)
}

/// Знак, ноль — плюс: −1 или +1.
pub fn sgn(x: f32) -> f32 {
    if x < 0.0 { -1.0 } else { 1.0 }
}

/// Целая часть вниз (для |x| < 2³¹; не число -> 0).
pub fn floor(x: f32) -> f32 {
    let t = x as i64 as f32;
    if t > x { t - 1.0 } else { t }
}

/// Дробная часть, [0, 1).
pub fn frac(x: f32) -> f32 {
    let f = x - floor(x);
    if f >= 1.0 { 0.0 } else { f }
}

/// sin и cos угла 2π·t (t — в оборотах): четверть оборота по знаку и ряды Тейлора на [0, π/2) — ошибка < 1e-5.
pub fn sincos_turns(t: f32) -> (f32, f32) {
    let t = frac(t);
    let q = ((t * 4.0) as u32).min(3);
    let x = (t - q as f32 * 0.25) * core::f32::consts::TAU;
    let x2 = x * x;
    let s = x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0))));
    let c = 1.0 - x2 / 2.0 * (1.0 - x2 / 12.0 * (1.0 - x2 / 30.0 * (1.0 - x2 / 56.0 * (1.0 - x2 / 90.0))));
    match q {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}

#[cfg(test)]
mod proverki {
    use super::*;

    #[test]
    fn sqrt_matches_std() {
        for &x in &[1e-9f32, 1e-4, 0.5, 1.0, 2.0, 3.7, 1234.5, 6.0e7, 3.0e30] {
            let (a, b) = (sqrt(x), x.sqrt());
            assert!((a / b - 1.0).abs() < 1e-6, "{x}: {a} {b}");
        }
        assert_eq!(sqrt(0.0), 0.0);
        assert_eq!(sqrt(-1.0), 0.0);
        assert_eq!(sqrt(f32::NAN), 0.0);
    }

    #[test]
    fn cbrt_and_sign() {
        for &x in &[1e-6f32, 0.3, 1.0, 8.0, 1000.0] {
            assert!((cbrt(x) / x.cbrt() - 1.0).abs() < 1e-5, "{x}");
        }
        assert_eq!((sgn(0.0), sgn(-2.0), sgn(3.0)), (1.0, -1.0, 1.0));
        assert_eq!(clamp(5.0, 0.0, 1.0), 1.0);
    }

    #[test]
    fn floor_frac_sincos() {
        assert_eq!((floor(2.7), floor(-2.3), floor(-3.0), floor(0.0)), (2.0, -3.0, -3.0, 0.0));
        assert!((frac(-0.25) - 0.75).abs() < 1e-6 && (frac(3.5) - 0.5).abs() < 1e-6);
        for k in -400..400 {
            let t = k as f32 * 0.0137 + 0.001;
            let (s, c) = sincos_turns(t);
            let a = t as f64 * std::f64::consts::TAU;
            assert!((s as f64 - a.sin()).abs() < 2e-5 && (c as f64 - a.cos()).abs() < 2e-5, "{t}: {s} {c}");
        }
    }
}
