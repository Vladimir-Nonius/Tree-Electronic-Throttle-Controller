#!/usr/bin/env bash
# Сборка и прошивка Black Pill через USB DFU.
# Перед запуском: зажать BOOT0, нажать и отпустить NRST, отпустить BOOT0.
set -euo pipefail
cd "$(dirname "$0")"
cargo build --release
OC=$(find ~/.rustup/toolchains/1.100.1*/lib/rustlib -name llvm-objcopy | head -1)
"$OC" -O binary target/thumbv7em-none-eabihf/release/bench-f411 bench-f411.bin
dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D bench-f411.bin
