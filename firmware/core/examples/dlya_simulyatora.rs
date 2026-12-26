//! Живая сессия для симулятора платы (`firmware/bench/sim`): что показывали датчики и ручка на каждом такте и что код велел мосту.
//! По 12 байт на такт: коды TPS1, TPS2, APS1, APS2 по два байта и вольты (f32; не число: мост выключен).
#[path = "../tests/sudya/mod.rs"]
mod sudya;
use std::{fs, path::Path};
use sudya::{R_NOM, Vhod};
use tetc_core::Drive;

fn main() {
    let kuda = std::env::args().nth(1).expect("куда писать");
    let d = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/live-2026-12-24"));
    for f in ["1-cal.txt", "2-moves.bin", "8-hand.bin"] {
        let (kody, it) = if f.ends_with(".txt") {
            let t = fs::read_to_string(d.join(f)).unwrap();
            let kody: Vec<[u16; 4]> = t
                .lines()
                .filter_map(|l| l.strip_prefix("c,"))
                .filter_map(|l| {
                    let v: Vec<u16> = l.split(',').skip(1).take(2).filter_map(|x| x.parse().ok()).collect();
                    (v.len() == 2).then(|| [v[0], v[1], 0, 0])
                })
                .collect();
            (kody, sudya::kalibrovki(&t, Vhod::KakBylo, R_NOM).pop().unwrap())
        } else {
            (sudya::kody(&d.join(f)).unwrap(), sudya::progon(&d.join(f), Vhod::KakBylo, |_| {}).unwrap())
        };
        assert!(it.otlichiy == 0 && it.velel.len() == kody.len(), "{f}");
        let mut o = vec![];
        for (k, v) in kody.iter().zip(&it.velel) {
            k.iter().for_each(|x| o.extend(x.to_le_bytes()));
            o.extend(if let Drive::Volts(u) = v { *u } else { f32::NAN }.to_le_bytes());
        }
        fs::write(Path::new(&kuda).join(f).with_extension("sim"), o).unwrap();
        println!("{f}: {} тактов", kody.len());
    }
}
