#!/usr/bin/env bash
# калибровка целиком (cal + ходы) N раз подряд: числа должны выходить сами и одинаковые. Перед запуском: РУКИ ОТ ЗАСЛОНКИ.
# Запуск: tools/kalib.sh [N]     (broker.py должен работать)     Код 9 — человек нажал «стоп»: всё, что следом, отменить (через &&, не через ;)
cd "$(dirname "$0")"
A=$(stat -c %s brk.log); printf 's\n' > cmd.fifo; sleep 0.6
L=$(tail -c +"$A" brk.log | tr -d '\r' | grep -a -o 'TPS1.*мотор o' | tail -1); echo "датчики: $L"
R1=$(echo "$L" | sed -E 's/.*TPS1 [0-9.]+% \(([0-9]+)\).*/\1/'); R2=$(echo "$L" | sed -E 's/.*TPS2 [0-9.]+% \(([0-9]+)\).*/\1/')
if ! [ "${R1:-0}" -gt 1080 ] || ! [ "${R1:-0}" -lt 1150 ] || ! [ "${R2:-0}" -gt 330 ] || ! [ "${R2:-0}" -lt 420 ]; then echo "датчики не в покое: разъём? мотор не включаю"; exit 2; fi
for n in $(seq 1 "${1:-1}"); do
  A=$(stat -c %s brk.log); printf 'cal\n' > cmd.fifo
  for _ in $(seq 1 120); do sleep 1; T=$(tail -c +"$A" brk.log | grep -a -E '^# (СТОП|ОТКАЗ|конец ходов)'); [ -n "$T" ] && break; done; sleep 0.3
  tail -c +"$A" brk.log | tr -d '\r' | grep -a '^# ПАСПОРТ\|^# СТОП\|^# ОТКАЗ' | grep -a -o 'dynm: Dyn {[^}]*}\|ОТКАЗ.*\|СТОП.*' | sed "s/^/$n: старое знакомство: /"
  tail -c +"$A" brk.log | tr -d '\r' | grep -a -o '^# HOLD [^,]*, опоздавших тактов [0-9]*, такт: АЦП макс [0-9]* мкс, v3 макс [0-9]* мкс' | sed "s/^# HOLD/$n: ходы/"
  tail -c +"$A" brk.log | tr -d '\r' | grep -a '^# ХОДЫ\|^# ЧИСЛА' | sed "s/^# /$n: /"
  tail -c +"$A" brk.log | grep -a -q '^# СТОП: кнопка KEY\|^# HOLD кнопка KEY' && { echo "СТОП: человек нажал KEY. Дальше сами не едем."; exit 9; }
  tail -c +"$A" brk.log | grep -a -q '^# ПАСПОРТ' || { echo "паспорта нет, стоп"; exit 3; }
  tail -c +"$A" brk.log | grep -a -q 'ЧИСЛА ИЗ ХОДОВ ПРИНЯТЫ' || { echo "числа из ходов не приняты, стоп"; exit 5; }
done
