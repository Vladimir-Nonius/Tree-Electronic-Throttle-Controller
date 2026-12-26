#!/usr/bin/env bash
# Команда плате и ждать конца прогона: progon.sh "hold 30 35" [сколько секунд ждать]. broker.py должен работать.
cd "$(dirname "$0")"; A=$(stat -c %s brk.log); printf '%s\n' "$1" > cmd.fifo
for _ in $(seq 1 "${2:-14}"); do sleep 1; tail -c +"$A" brk.log | grep -a -q '^# КОНЕЦ\|нет паспорта\|? (help' && break; done
sleep 0.4; tail -c +"$A" brk.log | tr -d '\r' | grep -a '^# ПРОГОН\|^# КОНЕЦ\|нет паспорта\|? (help' | cut -c1-260
