//! При сборке: версия из git, чтобы стенд сам говорил, какой код в нём работает; и запись живой руки, которой он умеет крутить
//! «ручку» (команда `ruka`): коды дорожки 1 из эталона `data/live-2026-12-24/8-hand.bin`.
use std::{env, fs, path::PathBuf, process::Command};

fn main() {
    let git = |a: &[&str]| {
        Command::new("git")
            .args(a)
            .output()
            .ok()
            .filter(|o| o.status.success())
            .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_owned())
    };
    let hesh = git(&["rev-parse", "--short=7", "HEAD"]).unwrap_or_else(|| "без git".into());
    let gryaz = git(&["status", "--porcelain", "--", "..", "../../data"]).is_some_and(|s| !s.is_empty());
    println!(
        "cargo::rustc-env=TETC_VERSIYA={} {hesh}{}",
        env::var("CARGO_PKG_VERSION").unwrap(),
        if gryaz { "+правки" } else { "" }
    );
    for f in ["../../.git/HEAD", "../../.git/index", "../core/src", "src", "build.rs"] {
        println!("cargo::rerun-if-changed={f}");
    }

    let zapis = "../../data/live-2026-12-24/8-hand.bin";
    println!("cargo::rerun-if-changed={zapis}");
    let d = fs::read(zapis).expect("запись руки");
    let (mut i, mut kody) = (0, vec![]);
    while i + 2 <= d.len() {
        let n = usize::from(u16::from_le_bytes([d[i], d[i + 1]]));
        let p = &d[i + 2..(i + 2 + n).min(d.len())];
        if p.first() == Some(&b'R') {
            kody.extend(&p[13..15]); // код дорожки 1 меньше 65 536
        }
        i += 2 + n;
    }
    assert!(kody.len() > 60_000, "запись руки короче 30 с: {} мс", kody.len() / 2);
    fs::write(PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("ruka.bin"), kody).unwrap();
}
