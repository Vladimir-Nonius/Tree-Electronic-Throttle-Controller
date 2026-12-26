//! Сверить код с платой на любых живых записях: `cargo run --release --example sverka -- папка/*.bin brk.log`.
//! Без имён проезжает эталон `data/live-2026-12-24`. `--portit N`: ещё и N раз каждую с порчеными входами; вывод двух версий
//! кода сравнить обычным `diff` (последний столбец: отпечаток всего, что код посчитал).
#[path = "../tests/sudya/mod.rs"]
mod sudya;
use std::{fmt::Write as _, path::PathBuf};
use sudya::Vhod;

fn main() {
    let mut fs: Vec<PathBuf> = vec![];
    let mut portit = 0;
    let mut a = std::env::args_os().skip(1);
    while let Some(x) = a.next() {
        if x == "--portit" {
            portit = a.next().and_then(|n| n.to_str()?.parse().ok()).expect("--portit N");
        } else {
            fs.push(x.into());
        }
    }
    if fs.is_empty() {
        let d = concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/live-2026-12-24");
        fs = std::fs::read_dir(d)
            .unwrap()
            .map(|f| f.unwrap().path())
            .filter(|f| f.extension().is_some_and(|e| e == "bin" || e == "txt"))
            .collect();
        fs.sort();
    }
    // записи независимы: по одной на ядро процессора
    let next = std::sync::atomic::AtomicUsize::new(0);
    let gotovo = std::sync::Mutex::new(vec![]);
    std::thread::scope(|s| {
        for _ in 0..std::thread::available_parallelism().map_or(4, |n| n.get().min(8)) {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(f) = fs.get(i) else { return };
                    let r = odna(f, portit);
                    gotovo.lock().unwrap().push((i, r));
                }
            });
        }
    });
    let mut g = gotovo.into_inner().unwrap();
    g.sort_by_key(|x| x.0);
    let (mut n, mut taktov, mut plohih) = (0, 0, 0);
    for (_, (tekst, a, b, c)) in g {
        print!("{tekst}");
        (n, taktov, plohih) = (n + a, taktov + b, plohih + c);
    }
    println!("\nзаписей {n}, тактов {taktov}, записей с отличиями от платы {plohih}");
}

fn odna(f: &std::path::Path, portit: u64) -> (String, usize, usize, usize) {
    let imya = f.file_name().unwrap().to_string_lossy().into_owned();
    let bin = f.extension().is_some_and(|e| e == "bin");
    let tekst = if bin { String::new() } else { String::from_utf8_lossy(&std::fs::read(f).unwrap()).into_owned() };
    let mut o = (String::new(), 0, 0, 0);
    for v in std::iter::once(Vhod::KakBylo).chain((0..portit).map(Vhod::Portit)) {
        let r = if bin { sudya::progon(f, v, |_| {}).map(|x| vec![x]) } else { Ok(sudya::kalibrovki(&tekst, v, sudya::R_NOM)) };
        match r {
            Err(e) if v == Vhod::KakBylo => {
                let _ = writeln!(o.0, "{imya:28} {e}");
            }
            Err(_) => {}
            Ok(q) => {
                for i in q {
                    if let Vhod::Portit(n) = v {
                        let _ = writeln!(o.0, "{imya:28} {:10} порча {n:3}  {}  {:016x}", i.chto, i.konec, i.sled);
                        continue;
                    }
                    let _ = writeln!(
                        o.0,
                        "{imya:28} {:10} тактов {:6}, не как у платы {:6}{}  {}  {:016x}",
                        i.chto,
                        i.taktov,
                        i.otlichiy,
                        i.pervoe.map_or(String::new(), |k| format!(" (первый {k})")),
                        i.konec,
                        i.sled
                    );
                    (o.1, o.2, o.3) = (o.1 + 1, o.2 + i.taktov, o.3 + usize::from(i.otlichiy > 0));
                }
            }
        }
    }
    o
}
