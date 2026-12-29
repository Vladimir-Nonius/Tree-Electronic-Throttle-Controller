//! При сборке: версия из git, чтобы каждая запись прогона говорила, какая программа её сделала; и карта памяти для компоновщика.
use std::{env, fs, path::PathBuf, process::Command};

fn git(arguments: &[&str]) -> Option<String> {
    let output = Command::new("git").args(arguments).output().ok().filter(|output| output.status.success())?;
    Some(String::from_utf8_lossy(&output.stdout).trim().to_owned())
}

fn main() {
    let commit = git(&["rev-parse", "--short=7", "HEAD"]).unwrap_or_else(|| "без git".into());
    let changed = git(&["status", "--porcelain", "--", "..", "../../data"]).is_some_and(|files| !files.is_empty());
    let version = env::var("CARGO_PKG_VERSION").unwrap();
    println!("cargo::rustc-env=TETC_VERSION={version} {commit}{}", if changed { "+правки" } else { "" });

    let folder = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy("memory.x", folder.join("memory.x")).unwrap();
    println!("cargo::rustc-link-search={}", folder.display());
    let git_folder = git(&["rev-parse", "--git-dir"]).unwrap_or_default();
    for file in ["memory.x", "build.rs", "src", "../core/src", &format!("{git_folder}/HEAD"), &format!("{git_folder}/index")] {
        println!("cargo::rerun-if-changed={file}");
    }
}
