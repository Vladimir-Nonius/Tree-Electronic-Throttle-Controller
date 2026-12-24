//! Проба 3 («нажим и стук») на заслонке с живыми числами 23.12: отказы, моргающая ручка, заклинивание. Модель простая и в
//! трении не судья — тесты только «не сломать»: мост выключается, когда должен, и не раскачивает то, что стоит.
use dbw_core::nazhim::{NCfg, Nazhim, Otkaz};
use dbw_core::zaslonka::*;

mod stol;
use stol::{Zasl, pasport};

/// Что вышло: отказ и его миг; дальше всего выше / ниже пути; размах заслонки за последние 2 с; СКО тока после `t0`, А.
struct Itog {
    otkaz: Option<(Otkaz, usize)>,
    vyshe: f32,
    nizhe: f32,
    razmah: f32,
    tok: f32,
    konec: f32,
}

/// Прогон: рука по времени; `lom` правит показания (% хода), руку и заслонку после `t0`, мс.
fn progon(c: NCfg, ms: usize, t0: usize, ruka: impl Fn(usize) -> f32, mut lom: impl FnMut(usize, &mut f32, &mut f32, &mut f32, &mut Zasl)) -> Itog {
    let p = pasport();
    let mut r = Nazhim::new(p, c);
    let mut z = Zasl::new(ruka(0));
    let mut it = Itog { otkaz: None, vyshe: 0.0, nizhe: 0.0, razmah: 0.0, tok: 0.0, konec: 0.0 };
    let (mut lo, mut hi, mut i2, mut n) = (f32::MAX, f32::MIN, 0.0f32, 0u32);
    for k in 0..ms {
        let (mut a, mut b, mut rk) = (z.x + z.shum(), z.x + z.shum(), ruka(k));
        if k >= t0 {
            lom(k, &mut a, &mut b, &mut rk, &mut z);
        }
        let kod = |x: f32, c: f32, o: f32| if x < -50.0 { 0.0 } else { c + (o - c) * x / 100.0 };
        let u = match r.step(rk, kod(a, p.map.r1_closed, p.map.r1_open), kod(b, p.map.r2_closed, p.map.r2_open), 13.2) {
            Drive::Volts(u) => u,
            Drive::Off => {
                it.otkaz.get_or_insert((r.fault().unwrap(), k));
                0.0
            }
        };
        assert!(u.is_finite() && u.abs() <= 12.6);
        if k >= t0 && it.otkaz.is_none() {
            let e = z.x - r.journal().plan.x;
            it.vyshe = it.vyshe.max(e);
            it.nizhe = it.nizhe.max(-e);
            i2 += (u / 3.5).powi(2);
            n += 1;
        }
        z.takt(u, &p);
        if k + 2000 >= ms {
            lo = lo.min(z.x);
            hi = hi.max(z.x);
        }
    }
    it.razmah = hi - lo;
    it.tok = (i2 / n.max(1) as f32).sqrt();
    it.konec = z.x;
    it
}

/// 30 % -> 70 % за 150 мс в 1.0 с; обратно на 20 % в 2.5 с.
fn hod(k: usize) -> f32 {
    let t = k as f32 * 1e-3;
    30.0 + 40.0 * ((t - 1.0) / 0.15).clamp(0.0, 1.0) - 50.0 * ((t - 2.5) / 0.15).clamp(0.0, 1.0)
}

fn nichego(_: usize, _: &mut f32, _: &mut f32, _: &mut f32, _: &mut Zasl) {}

#[test]
fn obychnyy_hod_bez_otkazov() {
    for c in [NCfg::default(), NCfg::pervaya()] {
        let i = progon(c, 4500, 0, hod, nichego);
        assert!(i.otkaz.is_none(), "{:?}", i.otkaz);
        assert!((i.konec - 20.0).abs() < 0.12, "встала на {}", i.konec);
    }
}

/// Обрыв любого датчика — мост выключен тем же тактом.
#[test]
fn obryv_datchika() {
    let i = progon(NCfg::default(), 2500, 2000, hod, |_, a, _, _, _| *a = -100.0);
    assert_eq!(i.otkaz, Some((Otkaz::Zas(Fault::SensorRange), 2000)));
    let i = progon(NCfg::default(), 2500, 2000, hod, |_, _, b, _, _| *b = -100.0);
    assert_eq!(i.otkaz, Some((Otkaz::Zas(Fault::SensorRange), 2000)));
}

/// Датчик 1 застыл на открытии: мост выключен за 70 мс, выше пути — не дальше 5 %.
#[test]
fn datchik_zastyl() {
    let mut z = f32::NAN;
    let i = progon(NCfg::default(), 2000, 1070, hod, move |_, a, _, _, _| {
        if z.is_nan() {
            z = *a;
        }
        *a = z;
    });
    let (o, k) = i.otkaz.expect("должен отказать");
    assert_eq!(o, Otkaz::Zas(Fault::SensorMismatch));
    assert!(k < 1140 && i.vyshe < 5.0, "{k} мс, выше на {}", i.vyshe);
}

/// Заклинило на открытии / мотор отвалился — «застряла» за 0.55 с; руки тянут открыть — «убегает» за 0.25 с.
#[test]
fn zaklinilo_otvalilsya_ubegaet() {
    let i = progon(NCfg::default(), 2400, 1070, hod, |_, _, _, _, z| z.klin = true);
    assert!(matches!(i.otkaz, Some((Otkaz::Zas(Fault::Stuck), k)) if k < 1620), "{:?}", i.otkaz);
    let i = progon(NCfg::default(), 2500, 1900, hod, |_, _, _, _, z| z.k = 0.0);
    assert!(matches!(i.otkaz, Some((Otkaz::Zas(Fault::Stuck), k)) if k < 2450), "{:?}", i.otkaz);
    let i = progon(NCfg::default(), 2400, 2000, hod, |_, _, _, _, z| z.sila = 6.0);
    assert!(matches!(i.otkaz, Some((Otkaz::Zas(Fault::RunAway), k)) if k < 2250), "{:?}", i.otkaz);
}

/// Заклинило на месте, а рука ушла на 2 %: стучать без конца нельзя — паузы, мотор не греется.
#[test]
fn zaklinilo_ryadom() {
    let i = progon(NCfg::default(), 12_000, 2000, |_| 40.0, |_, _, _, r, z| {
        z.klin = true;
        *r = 42.0;
    });
    assert!(i.otkaz.is_none());
    assert!(i.tok < 0.75, "ток {} А при удержании ~0.57", i.tok);
}

/// Моргание ручки, как на столе 23.12: провал на 0.7 % на 8 мс каждые 41 мс (контакт у полного поворота).
fn morganie(k: usize) -> f32 {
    77.9 - if k > 500 && k % 41 < 8 { 0.7 } else { 0.0 }
}

/// Стол трясёт — заслонка сдвигается легче, чем стоя в тишине.
fn legkaya(_: usize, _: &mut f32, _: &mut f32, _: &mut f32, z: &mut Zasl) {
    (z.f, z.fs) = (0.6, 0.72);
}

/// Ручка моргает — заслонка стоит, и в тишине, и на тряске.
#[test]
fn ruchka_morgaet() {
    for (n, i) in [("тишина", progon(NCfg::default(), 6000, 0, morganie, nichego)), ("тряска", progon(NCfg::default(), 6000, 0, morganie, legkaya))] {
        assert!(i.otkaz.is_none(), "{n}: {:?}", i.otkaz);
        assert!(i.razmah < 0.12, "{n}: ходит на {} %", i.razmah);
        assert!((i.konec - 77.8).abs() < 0.25, "{n}: стоит на {}", i.konec);
    }
}

/// Тот же опыт ловит беду: «тихий» вариант (подпорка трения сильнее трения, дрожь принимает за движение) от такой ручки ходит.
#[test]
fn opyt_s_morganiem_chuvstvitelen() {
    let i = progon(NCfg { kv: 0.9, kst: 1.15, drozh: 0.0, ..NCfg::default() }, 6000, 0, morganie, legkaya);
    assert!(i.otkaz.is_some() || i.razmah > 0.2, "не качнулась: {} %", i.razmah);
}

/// Наводка 50 Гц на ручке, ±0.3 %; одиночные выбросы ±40 % на 1 мс.
#[test]
fn navodka_i_vybrosy() {
    let i = progon(NCfg::default(), 6000, 0, |k| 50.0 + 0.3 * (k as f32 * 0.05 * std::f32::consts::TAU).sin(), nichego);
    assert!(i.otkaz.is_none() && i.razmah < 0.12, "ходит на {} %", i.razmah);
    let i = progon(NCfg::default(), 6000, 0, |k| if k % 500 == 499 { 90.0 } else { 50.0 }, nichego);
    assert!(i.otkaz.is_none() && i.razmah < 0.3, "ходит на {} %", i.razmah);
}

/// Глухота к дрожи — не глухота к руке: сдвиг на 0.3 % доезжает.
#[test]
fn malenkiy_sdvig_doezzhaet() {
    let i = progon(NCfg::default(), 2500, 0, |k| if k < 1000 { 40.0 } else { 40.3 }, nichego);
    assert!((i.konec - 40.3).abs() < 0.1, "встала на {}", i.konec);
}

#[test]
fn ne_chislo_ot_ruchki() {
    let i = progon(NCfg::default(), 3000, 2000, |_| 40.0, |_, _, _, r, _| *r = f32::NAN);
    assert!(i.otkaz.is_none() && (i.konec - 40.0).abs() < 0.12);
}

#[test]
fn negodnyy_pasport() {
    let mut p = pasport();
    p.dynm.j = 0.0;
    let mut r = Nazhim::new(p, NCfg::default());
    assert_eq!(r.fault(), Some(Otkaz::Zas(Fault::Passport)));
    assert!(matches!(r.step(50.0, 20_000.0, 10_000.0, 13.2), Drive::Off));
}

/// Таблица размахов — посмотреть глазами: cargo test … -- --ignored --nocapture
#[test]
#[ignore]
fn tablica_morganiya() {
    let t = NCfg { kv: 0.9, kst: 1.15, drozh: 0.0, ..NCfg::default() };
    let f = NCfg { kv: 0.7, kst: 0.7, prosn: 0.0, ..NCfg::default() };
    for (n, c) in [("первый 14:39", NCfg::pervaya()), ("исправленный", f), ("испр. + подпорка .9", NCfg { kv: 0.9, ..f }), ("то же, kst .9", NCfg { kv: 0.9, kst: 0.9, ..NCfg::default() }), ("тихий", t)] {
        for (m, f, fs) in [("тишина", 0.82f32, 1.08f32), ("тряска", 0.6, 0.72), ("сильная тряска", 0.4, 0.45)] {
            let i = progon(c, 6000, 0, morganie, move |_, _, _, _, z| (z.f, z.fs) = (f, fs));
            println!("{n:<20} {m:<15} размах {:.2} %, отказ {:?}", i.razmah, i.otkaz);
        }
    }
}
