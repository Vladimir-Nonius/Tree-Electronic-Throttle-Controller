//! Эталон: одна живая сессия стенда 24.12.2026 на прошивке v0.1, от первого шевеления калибровки до руки. Володя её одобрил, она и
//! есть «как должно быть». Меняешь поведение нарочно: эти проверки обязаны упасть, и тогда эталон переписывают вместе с правкой.
mod sudya;
use std::path::PathBuf;
use sudya::{Itog, R_NOM, Vhod};
use tetc_core::hody::po_zapisi;
use tetc_core::pasport::Passport;

fn put(imya: &str) -> PathBuf {
    [env!("CARGO_MANIFEST_DIR"), "../../data/live-2026-12-24", imya].iter().collect()
}

fn cal(r_nom: f32) -> Itog {
    let t = std::fs::read_to_string(put("1-cal.txt")).unwrap();
    sudya::kalibrovki(&t, Vhod::KakBylo, r_nom).pop().expect("калибровка в записи есть")
}

const PROGONY: [&str; 7] =
    ["2-moves.bin", "3-steps.bin", "4-steps.bin", "5-steps.bin", "6-steps.bin", "7-steps.bin", "8-hand.bin"];

/// Те же коды датчиков и та же ручка: те же вольты на каждом такте, бит в бит.
#[test]
fn takt_v_takt_kak_plata() {
    let c = cal(R_NOM);
    assert_eq!((c.taktov, c.otlichiy, c.konec.as_str()), (56_679, 0, "паспорт тот же"));
    for f in PROGONY {
        let i = sudya::progon(&put(f), Vhod::KakBylo, |_| {}).unwrap();
        assert_eq!(i.otlichiy, 0, "{f}: {i:?}");
    }
}

/// Цепочка целиком: что нашла калибровка, с тем поехали ходы; что нашли ходы, с тем едет газ.
#[test]
fn pasport_ne_teryaetsya_po_doroge() {
    let c = cal(R_NOM);
    let h = sudya::progon(&put("2-moves.bin"), Vhod::KakBylo, |_| {}).unwrap();
    assert_eq!(c.dal, h.vzyal, "калибровка -> ходы");
    for f in &PROGONY[1..] {
        assert_eq!(h.dal, sudya::progon(&put(f), Vhod::KakBylo, |_| {}).unwrap().vzyal, "ходы -> {f}");
    }
}

/// Судья не слепой: сдвинули одно число на сотую долю процента, и он это видит.
#[test]
fn sudya_ne_slepoy() {
    for f in ["2-moves.bin", "3-steps.bin", "8-hand.bin"] {
        let i = sudya::progon(&put(f), Vhod::KakBylo, |c| c.kv *= 1.0001).unwrap();
        assert!(i.otlichiy > i.taktov / 100, "{f}: заметил {} из {}", i.otlichiy, i.taktov);
    }
    assert_ne!(cal(R_NOM * 1.0001).konec, "паспорт тот же");
}

fn okolo(chto: &str, x: f32, nado: f32, dolya: f32) {
    assert!((x / nado - 1.0).abs() <= dolya, "{chto}: {x:e}, надо {nado:e} ± {:.0} %", dolya * 100.0);
}

/// Живая рука 23.12, 6 с. Эталон — отдельный расчёт на Python (numpy, двойная точность) по всей той же записи; здесь — кусок.
#[test]
fn chisla_iz_zhivoy_ruki_kak_u_postoronnego_scheta() {
    let t = include_str!("sudya/ruka-2026-12-23-15-51.txt");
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
