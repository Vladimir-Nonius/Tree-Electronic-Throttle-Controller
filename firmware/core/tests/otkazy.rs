//! Отказы: датчик, ручка, заклинивание, мотор, чужая сила. Живьём их ещё не ломали, поэтому пока бьём по груше. Появятся живые
//! записи поломок, эти проверки переедут на них.
mod grusha;
use grusha::{Grusha, pasport};
use tetc_core::Drive;
use tetc_core::hody::{Beda, Hody, Otchet};
use tetc_core::nazhim::{NCfg, Nazhim};
use tetc_core::pasport::Passport;
use tetc_core::storozh::Otkaz;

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
fn progon(
    ms: usize,
    t0: usize,
    ruka: impl Fn(usize) -> f32,
    mut lom: impl FnMut(usize, &mut f32, &mut f32, &mut f32, &mut Grusha),
) -> Itog {
    let p = pasport();
    let mut r = Nazhim::new(p, NCfg::default());
    let mut z = Grusha::new(ruka(0));
    let mut it = Itog { otkaz: None, vyshe: 0.0, nizhe: 0.0, razmah: 0.0, tok: 0.0, konec: 0.0 };
    let (mut lo, mut hi, mut i2, mut n) = (f32::MAX, f32::MIN, 0.0f32, 0u32);
    for k in 0..ms {
        let (mut a, mut b, mut rk) = (z.x + z.shum(), z.x + z.shum(), ruka(k));
        if k >= t0 {
            lom(k, &mut a, &mut b, &mut rk, &mut z);
        }
        let kod = |x: f32, c: f32, o: f32| if x < -50.0 { 0.0 } else { c + (o - c) * x / 100.0 };
        let u = match r.takt(rk, kod(a, p.map.r1_closed, p.map.r1_open), kod(b, p.map.r2_closed, p.map.r2_open), 13.2) {
            Drive::Volts(u) => u,
            Drive::Off => {
                it.otkaz.get_or_insert((r.otkaz().unwrap(), k));
                0.0
            }
        };
        assert!(u.is_finite() && u.abs() <= 12.6);
        if k >= t0 && it.otkaz.is_none() {
            let e = z.x - r.zhurnal().put_q;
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

fn nichego(_: usize, _: &mut f32, _: &mut f32, _: &mut f32, _: &mut Grusha) {}

#[test]
fn obychnyy_hod_bez_otkazov() {
    let i = progon(4500, 0, hod, nichego);
    assert!(i.otkaz.is_none(), "{:?}", i.otkaz);
    assert!((i.konec - 20.0).abs() < 0.12, "встала на {}", i.konec);
}

/// Обрыв любого датчика — мост выключен тем же тактом.
#[test]
fn obryv_datchika() {
    let i = progon(2500, 2000, hod, |_, a, _, _, _| *a = -100.0);
    assert_eq!(i.otkaz, Some((Otkaz::Obryv, 2000)));
    let i = progon(2500, 2000, hod, |_, _, b, _, _| *b = -100.0);
    assert_eq!(i.otkaz, Some((Otkaz::Obryv, 2000)));
}

/// Датчик 1 застыл на открытии: мост выключен за 70 мс, выше пути — не дальше 5 %.
#[test]
fn datchik_zastyl() {
    let mut z = f32::NAN;
    let i = progon(2000, 1070, hod, move |_, a, _, _, _| {
        if z.is_nan() {
            z = *a;
        }
        *a = z;
    });
    let (o, k) = i.otkaz.expect("должен отказать");
    assert_eq!(o, Otkaz::Raznoboy);
    assert!(k < 1140 && i.vyshe < 5.0, "{k} мс, выше на {}", i.vyshe);
}

/// Заклинило на открытии / мотор отвалился — «застряла» за 0.55 с; руки тянут открыть — «убегает» за 0.25 с.
#[test]
fn zaklinilo_otvalilsya_ubegaet() {
    let i = progon(2400, 1070, hod, |_, _, _, _, z| z.klin = true);
    assert!(matches!(i.otkaz, Some((Otkaz::Zastryala, k)) if k < 1620), "{:?}", i.otkaz);
    let i = progon(2500, 1900, hod, |_, _, _, _, z| z.k = 0.0);
    assert!(matches!(i.otkaz, Some((Otkaz::Zastryala, k)) if k < 2450), "{:?}", i.otkaz);
    let i = progon(2400, 2000, hod, |_, _, _, _, z| z.sila = 6.0);
    assert!(matches!(i.otkaz, Some((Otkaz::Ubegaet, k)) if k < 2250), "{:?}", i.otkaz);
}

/// Заклинило на месте, а рука ушла на 2 %: стучать без конца нельзя — паузы, мотор не греется.
#[test]
fn zaklinilo_ryadom() {
    let i = progon(
        12_000,
        2000,
        |_| 40.0,
        |_, _, _, r, z| {
            z.klin = true;
            *r = 42.0;
        },
    );
    assert!(i.otkaz.is_none());
    assert!(i.tok < 0.75, "ток {} А при удержании ~0.57", i.tok);
}

/// Моргание ручки, как на столе 23.12: провал на 0.7 % на 8 мс каждые 41 мс (контакт у полного поворота).
fn morganie(k: usize) -> f32 {
    77.9 - if k > 500 && k % 41 < 8 { 0.7 } else { 0.0 }
}

/// Стол трясёт — заслонка сдвигается легче, чем стоя в тишине.
fn legkaya(_: usize, _: &mut f32, _: &mut f32, _: &mut f32, z: &mut Grusha) {
    (z.f, z.fs) = (0.6, 0.72);
}

/// Ручка моргает — заслонка стоит, и в тишине, и на тряске.
#[test]
fn ruchka_morgaet() {
    for (n, i) in [("тишина", progon(6000, 0, morganie, nichego)), ("тряска", progon(6000, 0, morganie, legkaya))] {
        assert!(i.otkaz.is_none(), "{n}: {:?}", i.otkaz);
        assert!(i.razmah < 0.12, "{n}: ходит на {} %", i.razmah);
        assert!((i.konec - 77.8).abs() < 0.25, "{n}: стоит на {}", i.konec);
    }
}

/// Наводка 50 Гц на ручке, ±0.3 %; одиночные выбросы ±40 % на 1 мс.
#[test]
fn navodka_i_vybrosy() {
    let i = progon(6000, 0, |k| 50.0 + 0.3 * (k as f32 * 0.05 * std::f32::consts::TAU).sin(), nichego);
    assert!(i.otkaz.is_none() && i.razmah < 0.12, "ходит на {} %", i.razmah);
    let i = progon(6000, 0, |k| if k % 500 == 499 { 90.0 } else { 50.0 }, nichego);
    assert!(i.otkaz.is_none() && i.razmah < 0.3, "ходит на {} %", i.razmah);
}

/// Глухота к дрожи — не глухота к руке: сдвиг на 0.3 % доезжает.
#[test]
fn malenkiy_sdvig_doezzhaet() {
    let i = progon(2500, 0, |k| if k < 1000 { 40.0 } else { 40.3 }, nichego);
    assert!((i.konec - 40.3).abs() < 0.1, "встала на {}", i.konec);
}

#[test]
fn ne_chislo_ot_ruchki() {
    let i = progon(3000, 2000, |_| 40.0, |_, _, _, r, _| *r = f32::NAN);
    assert!(i.otkaz.is_none() && (i.konec - 40.0).abs() < 0.12);
}

#[test]
fn negodnyy_pasport() {
    let mut p = pasport();
    p.dynm.j = 0.0;
    let mut r = Nazhim::new(p, NCfg::default());
    assert_eq!(r.otkaz(), Some(Otkaz::Pasport));
    assert!(matches!(r.takt(50.0, 20_000.0, 10_000.0, 13.2), Drive::Off));
}

fn okolo(chto: &str, x: f32, nado: f32, dolya: f32) {
    assert!((x / nado - 1.0).abs() <= dolya, "{chto}: {x:e}, надо {nado:e} ± {:.0} %", dolya * 100.0);
}

/// Калибровка ходом: чем кончилась, сколько шла, докуда каталась.
struct ItogH {
    r: Result<(Passport, Otchet), Beda>,
    ms: usize,
    lo: f32,
    hi: f32,
}

/// Прогон калибровки: паспорт `p` у калибровщика, правда — в `z`; `lom` портит заслонку и показания по ходу дела.
fn kalibrovka(p: Passport, mut z: Grusha, mut lom: impl FnMut(usize, &mut f32, &mut f32, &mut Grusha)) -> ItogH {
    let pravda = pasport();
    let mut h = Hody::new(p, NCfg::default());
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for k in 0..30_000 {
        let (mut a, mut b) = (z.x + z.shum(), z.x + z.shum());
        lom(k, &mut a, &mut b, &mut z);
        let kod = |x: f32, c: f32, o: f32| if x < -50.0 { 0.0 } else { c + (o - c) * x / 100.0 };
        let m = &pravda.map;
        let d = h.takt(kod(a, m.r1_closed, m.r1_open), kod(b, m.r2_closed, m.r2_open), 13.2);
        let u = if let Drive::Volts(u) = d { u } else { 0.0 };
        assert!(u.is_finite() && u.abs() <= 12.6);
        if let Some(r) = h.itog() {
            for _ in 0..50 {
                assert_eq!(h.clone().takt(20_000.0, 20_000.0, 13.2), Drive::Off, "кончил — мост выключен");
            }
            return ItogH { r: *r, ms: k, lo, hi };
        }
        z.takt(u, &pravda);
        lo = lo.min(z.x);
        hi = hi.max(z.x);
    }
    panic!("калибровка не кончилась за 30 с");
}

fn krivoy(j: f32, d: f32, dead: f32) -> Passport {
    let mut p = pasport();
    (p.dynm.j, p.dynm.d, p.dynm.dead_ms) = (j, d, dead);
    p
}

/// Подсунули кривой паспорт — вернул правду. Правда у заслонок разная, паспорта — настоящие крайние из 21 калибровки и D вдвое меньше
/// (так её намеряет старое знакомство на TLE9201: закоротить мотор он не умеет).
#[test]
fn krivoy_pasport_vylechivaetsya() {
    // (J, c, мёртвое, трение, добавка пружины)
    let pravda = [(5.8e-5, 0.0049, 2.8, 0.82, 0.0), (9.0e-5, 0.0060, 1.5, 0.70, 0.20), (4.5e-5, 0.0041, 4.2, 0.95, -0.15)];
    let pasporta = [
        ("как у старого 33", 9.11e-5, 4.36e-3, 0.0),
        ("как у старого 23", 5.67e-5, 3.52e-3, 5.2),
        ("TLE9201", 7.0e-5, 1.8e-3, 3.0),
    ];
    for (j, c, dead, f, dh) in pravda {
        for (imya, pj, pd, pq) in pasporta {
            let mut z = Grusha::new(0.0);
            (z.j, z.c, z.dead, z.f, z.fs, z.dh) = (j, c, dead, f, f * 1.3, dh);
            let i = kalibrovka(krivoy(pj, pd, pq), z, |_, _, _, _| {});
            let (p, o) = i.r.unwrap_or_else(|b| panic!("{imya}: {b:?}"));
            let q = dead + 0.5; // ШИМ держит вольты весь такт: в среднем ещё полтакта
            println!(
                "{imya:17} J {:.2} (надо {:.2})  c {:.2} ({:.2})  задержка {:.2} ({q:.2})  вместе {:.2} ({:.2})  подача {:.2} -> {:.2} В  {} мс, ход {:.0}..{:.0}",
                o.itog.j * 1e5,
                j * 1e5,
                o.itog.c * 1e3,
                c * 1e3,
                o.itog.q_ms,
                o.itog.vmeste() * 1e5,
                (j + c * q * 1e-3) * 1e5,
                o.bylo,
                o.stalo,
                i.ms,
                i.lo,
                i.hi
            );
            okolo("J + c·q", o.itog.vmeste(), j + c * q * 1e-3, 0.05);
            okolo("c", o.itog.c, c, 0.04);
            okolo("J", o.itog.j, j, 0.10);
            assert!(o.stalo < o.bylo && o.stalo < 0.2, "подача: было {:.3}, стало {:.3}", o.bylo, o.stalo);
            assert!((p.hold(50.0) - pasport().hold(50.0) - dh).abs() < 0.08, "пружина {}", p.hold(50.0) - pasport().hold(50.0));
            assert!(i.hi < 97.0 && i.ms < 9000, "у упора {:.1} %, {} мс", i.hi, i.ms);
            // что нашёл, то и вписано: вязкость не потеряна и не посчитана дважды, трение — и среднее, и по местам
            okolo("D + Dm в паспорте", p.dynm.d + p.dynm.dm, o.itog.c, 1e-4);
            assert!(p.dynm.j == o.itog.j && p.dynm.dead_ms == o.itog.q_ms);
            okolo("трение", p.map.fric, pasport().map.fric * o.itog.kf, 1e-4);
            okolo("трение по местам", p.fric(12.5), pasport().fric(12.5) * o.itog.kf, 1e-4);
            assert!(Nazhim::new(p, NCfg::default()).otkaz().is_none());
        }
    }
}

/// Отказы: честный «не вышло», паспорта нет, мост выключен.
#[test]
fn hody_otkazy() {
    let z = || Grusha::new(0.0);
    let zas = |r: &ItogH, o: Otkaz| assert!(matches!(r.r, Err(Beda::Otkaz(x)) if x == o), "{:?}", r.r);
    // заклинило посреди ходов
    zas(&kalibrovka(pasport(), z(), |k, _, _, z| z.klin = k > 2000), Otkaz::Zastryala);
    // мотор отвалился
    zas(
        &kalibrovka(pasport(), z(), |k, _, _, z| {
            if k > 1500 {
                z.k = 0.0
            }
        }),
        Otkaz::Zastryala,
    );
    // обрыв датчика
    zas(
        &kalibrovka(pasport(), z(), |k, a, _, _| {
            if k > 3000 {
                *a = -100.0
            }
        }),
        Otkaz::Obryv,
    );
    // дорожки разъехались
    let r = kalibrovka(pasport(), z(), |k, _, b, _| {
        if k > 2500 {
            *b += 12.0
        }
    });
    assert!(matches!(r.r, Err(Beda::Otkaz(_))), "{:?}", r.r);
    // негодный паспорт
    let r = kalibrovka(Passport::blank(), z(), |_, _, _, _| {});
    assert!(matches!(r.r, Err(Beda::Otkaz(_))), "{:?}", r.r);
}

/// Между заходами заслонка изменилась (кто-то взялся рукой) — заходы не сошлись, числа не взяты. Порознь: ЭДС и инерция.
#[test]
fn zahody_ne_soshlis() {
    for (imya, dc, dj) in [("ЭДС", 0.0016, 0.0), ("инерция", 0.0, 3.0e-5)] {
        let r = kalibrovka(pasport(), Grusha::new(0.0), |k, _, _, z| {
            if k == 3300 {
                (z.c, z.j) = (z.c + dc, z.j + dj);
            }
        });
        println!("{imya}: {:?}", r.r);
        assert!(matches!(r.r, Err(Beda::Raznoe(..))), "{imya}: {:?}", r.r);
    }
}
