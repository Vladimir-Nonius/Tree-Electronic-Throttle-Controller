#!/usr/bin/env bash
# Собрать программу и загрузить её в Black Pill по USB. Плату сначала вынуть из стенда: с обвязкой загрузчик может не проснуться.
# Затем зажать BOOT0, нажать и отпустить NRST, отпустить BOOT0.
# flash.sh -n: только собрать и проверить, без платы.
set -euo pipefail
cd "$(dirname "$0")"
cargo build -q --release --locked
elf=target/thumbv7em-none-eabihf/release/tetc-board-f411
tools=$(dirname "$(find ~/.rustup/toolchains/1.100.1*/lib/rustlib -name llvm-objcopy | head -1)")
python3 -I stack_check.py "$elf" "$tools"
"$tools/llvm-objcopy" -O binary "$elf" target/tetc-board-f411.bin
python3 -I checksum.py target/tetc-board-f411.bin
[ "${1:-}" = -n ] || dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D target/tetc-board-f411.bin
