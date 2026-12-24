//! Калибровка ходом. Первая проверка — на живой записи рукой, она и есть судья. Остальные — на расчётной заслонке, в трении она
//! неправдива: проверяют только арифметику (что подсунули, то и нашёл), края хода и отказы.
use dbw_core::hody::{Beda, Hody, Otchet, po_zapisi};
use dbw_core::nazhim::{NCfg, Nazhim, Otkaz};
use dbw_core::zaslonka::*;

mod stol;
use stol::{Zasl, pasport};

fn cfg() -> NCfg {
    NCfg { n_ms: 12, ..NCfg::default() }
}

fn okolo(chto: &str, x: f32, nado: f32, dolya: f32) {
    assert!((x / nado - 1.0).abs() <= dolya, "{chto}: {x:e}, надо {nado:e} ± {:.0} %", dolya * 100.0);
}

/// Живая рука 23.12, 6 с. Эталон — отдельный расчёт на Python (numpy, двойная точность) по всей той же записи; здесь — кусок.
#[test]
fn na_zhivoy_zapisi() {
    let t = include_str!("stol/ruka-2026-12-23-15-51.txt");
    let mut l = t.lines().skip(1);
    let v: Vec<f32> = l.next().unwrap().split_whitespace().map(|x| x.parse().unwrap()).collect();
    let mut p = Passport::blank();
    p.map.hold_open.copy_from_slice(&v[..41]);
    p.fric_open.copy_from_slice(&v[41..82]);
    (p.map.fric, p.map.lh) = (v[82], v[83]);
    let z = l.map(|s| {
        let (a, b) = s.split_once(' ').unwrap();
        (a.parse::<f32>().unwrap() / 100.0, b.parse::<f32>().unwrap() / 1000.0)
    });
    let (c, osh, n) = po_zapisi(&p, z, 13.2).unwrap();
    println!("живая рука: {c:?}, ошибка {osh:.3} В, строк {n}");
    okolo("J", c.j, 6.2e-5, 0.04);
    okolo("c", c.c, 4.85e-3, 0.02);
    okolo("J + c·q", c.vmeste(), 7.6e-5, 0.03);
    assert!((c.q_ms - 2.9).abs() < 0.4, "задержка {}", c.q_ms);
    okolo("трение", c.kf, 1.0, 0.05);
    assert!(osh < 0.10 && n > 700);
}

struct Itog {
    r: Result<(Passport, Otchet), Beda>,
    ms: usize,
    lo: f32,
    hi: f32,
}

/// Прогон калибровки: паспорт `p` у калибровщика, правда — в `z`; `lom` портит заслонку и показания по ходу дела.
fn progon(p: Passport, mut z: Zasl, mut lom: impl FnMut(usize, &mut f32, &mut f32, &mut Zasl)) -> Itog {
    let pravda = pasport();
    let mut h = Hody::new(p, cfg());
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for k in 0..30_000 {
        let (mut a, mut b) = (z.x + z.shum(), z.x + z.shum());
        lom(k, &mut a, &mut b, &mut z);
        let kod = |x: f32, c: f32, o: f32| if x < -50.0 { 0.0 } else { c + (o - c) * x / 100.0 };
        let m = &pravda.map;
        let d = h.step(kod(a, m.r1_closed, m.r1_open), kod(b, m.r2_closed, m.r2_open), 13.2);
        let u = if let Drive::Volts(u) = d { u } else { 0.0 };
        assert!(u.is_finite() && u.abs() <= 12.6);
        if let Some(r) = h.itog() {
            for _ in 0..50 {
                assert_eq!(h.clone().step(20_000.0, 20_000.0, 13.2), Drive::Off, "кончил — мост выключен");
            }
            return Itog { r: *r, ms: k, lo, hi };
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
    let pasporta = [("как у старого 33", 9.11e-5, 4.36e-3, 0.0), ("как у старого 23", 5.67e-5, 3.52e-3, 5.2), ("TLE9201", 7.0e-5, 1.8e-3, 3.0)];
    for (j, c, dead, f, dh) in pravda {
        for (imya, pj, pd, pq) in pasporta {
            let mut z = Zasl::new(0.0);
            (z.j, z.c, z.dead, z.f, z.fs, z.dh) = (j, c, dead, f, f * 1.3, dh);
            let i = progon(krivoy(pj, pd, pq), z, |_, _, _, _| {});
            let (p, o) = i.r.unwrap_or_else(|b| panic!("{imya}: {b:?}"));
            let q = dead + 0.5; // ШИМ держит вольты весь такт: в среднем ещё полтакта
            println!(
                "{imya:17} J {:.2} (надо {:.2})  c {:.2} ({:.2})  задержка {:.2} ({q:.2})  вместе {:.2} ({:.2})  подача {:.2} -> {:.2} В  {} мс, ход {:.0}..{:.0}",
                o.itog.j * 1e5, j * 1e5, o.itog.c * 1e3, c * 1e3, o.itog.q_ms, o.itog.vmeste() * 1e5, (j + c * q * 1e-3) * 1e5, o.bylo, o.stalo, i.ms, i.lo, i.hi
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
            assert!(Nazhim::new(p, cfg()).fault().is_none());
        }
    }
}

/// Отказы: честный «не вышло», паспорта нет, мост выключен.
#[test]
fn otkazy() {
    let z = || Zasl::new(0.0);
    let zas = |r: &Itog, f: Fault| assert!(matches!(r.r, Err(Beda::Otkaz(Otkaz::Zas(x))) if x == f), "{:?}", r.r);
    // заклинило посреди ходов
    zas(&progon(pasport(), z(), |k, _, _, z| z.klin = k > 2000), Fault::Stuck);
    // мотор отвалился
    zas(&progon(pasport(), z(), |k, _, _, z| if k > 1500 { z.k = 0.0 }), Fault::Stuck);
    // обрыв датчика
    zas(&progon(pasport(), z(), |k, a, _, _| if k > 3000 { *a = -100.0 }), Fault::SensorRange);
    // дорожки разъехались
    let r = progon(pasport(), z(), |k, _, b, _| if k > 2500 { *b += 12.0 });
    assert!(matches!(r.r, Err(Beda::Otkaz(_))), "{:?}", r.r);
    // негодный паспорт
    let r = progon(Passport::blank(), z(), |_, _, _, _| {});
    assert!(matches!(r.r, Err(Beda::Otkaz(_))), "{:?}", r.r);
}

/// Между заходами заслонка изменилась (кто-то взялся рукой) — заходы не сошлись, числа не взяты. Порознь: ЭДС и инерция.
#[test]
fn zahody_ne_soshlis() {
    for (imya, dc, dj) in [("ЭДС", 0.0016, 0.0), ("инерция", 0.0, 3.0e-5)] {
        let r = progon(pasport(), Zasl::new(0.0), |k, _, _, z| {
            if k == 3300 {
                (z.c, z.j) = (z.c + dc, z.j + dj);
            }
        });
        println!("{imya}: {:?}", r.r);
        assert!(matches!(r.r, Err(Beda::Raznoe(..))), "{imya}: {:?}", r.r);
    }
}
