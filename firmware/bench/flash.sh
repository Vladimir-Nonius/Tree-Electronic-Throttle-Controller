#!/usr/bin/env bash
# Собрать и залить в Black Pill по USB (DFU). Сначала: зажать BOOT0, нажать и отпустить NRST, отпустить BOOT0.
# flash.sh -n: только собрать, без платы.
set -euo pipefail
cd "$(dirname "$0")"
cargo build --release --locked
OC=$(find ~/.rustup/toolchains/1.100.1*/lib/rustlib -name llvm-objcopy | head -1)
"$OC" -O binary target/thumbv7em-none-eabihf/release/tetc-bench tetc-bench.bin
ls -l tetc-bench.bin
[ "${1:-}" = -n ] || dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D tetc-bench.bin
