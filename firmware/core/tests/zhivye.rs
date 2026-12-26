//! Эталон: одна живая сессия стенда 24.12.2026 на прошивке v0.1, от первого шевеления калибровки до руки. Володя её одобрил, она и
//! есть «как должно быть». Меняешь поведение нарочно: эти проверки обязаны упасть, и тогда эталон переписывают вместе с правкой.
mod sudya;
use std::path::PathBuf;
use sudya::{Itog, R_NOM, Vhod};

fn put(imya: &str) -> PathBuf {
    [env!("CARGO_MANIFEST_DIR"), "../../data/live-2026-12-24", imya].iter().collect()
}

fn cal(r_nom: f32) -> Itog {
    let t = std::fs::read_to_string(put("1-cal.txt")).unwrap();
    sudya::kalibrovki(&t, Vhod::KakBylo, r_nom).pop().expect("калибровка в записи есть")
}

const PROGONY: [&str; 7] = ["2-moves.bin", "3-steps.bin", "4-steps.bin", "5-steps.bin", "6-steps.bin", "7-steps.bin", "8-hand.bin"];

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
