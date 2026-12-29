#!/usr/bin/env python3
# coding: utf-8
"""Хватит ли стека. Глубину считают по готовой программе: кадр каждой функции и самый глубокий вызов под ней.

    python3 -I stack_check.py программа.elf папка-с-llvm-objdump      код 0: хватает с запасом

Вызовов по адресу из переменной расчёт не видит, поэтому требует запас `SPARE`. Рекурсии в программе быть не должно.
"""
import re, subprocess, sys

SPARE = 8 * 1024
program, tools = sys.argv[1:]


def tool(name, *arguments):
    return subprocess.run([f'{tools}/{name}', *arguments, program], capture_output=True, text=True, check=True).stdout


frames, calls, name = {}, {}, None
for line in tool('llvm-objdump', '-d', '--no-show-raw-insn', '-C').split('\n'):
    if start := re.match(r'^[0-9a-f]+ <(.+)>:$', line):
        name = start[1]
        frames.setdefault(name, 0)
        calls.setdefault(name, set())
    elif name and (command := re.match(r'^\s*[0-9a-f]+:\s+(\S+)\s*([^@]*)', line)):
        action, arguments = command[1], command[2].strip()
        if action.startswith(('push', 'vpush', 'stmdb')) and (registers := re.search(r'\{(.*?)\}', arguments)):
            size = 8 if action.startswith('vpush') and 'd' in registers[1] else 4
            for part in registers[1].split(','):
                pair = re.match(r'\s*\w(\d+)-\w(\d+)', part)
                frames[name] += size * (int(pair[2]) - int(pair[1]) + 1 if pair else 1)
        elif action.startswith('sub') and (size := re.match(r'sp,(?: sp,)? #(\S+)', arguments)):
            frames[name] += int(size[1], 0)
        elif target := re.search(r'<(.+?)>$', arguments):
            if action.startswith('b') and '+0x' not in target[1] and target[1] != name:
                calls[name].add(target[1])


def deepest(function, above=()):
    if function in above:
        sys.exit(f'рекурсия: {function}')
    if function not in known:
        below = max((deepest(called, above + (function,)) for called in calls.get(function, ())), default=(0, ()))
        known[function] = (frames.get(function, 0) + below[0], (function,) + below[1])
    return known[function]


known = {}
sys.setrecursionlimit(10_000)
room = int(next(line.split()[0] for line in tool('llvm-nm').split('\n') if line.endswith(' _stack_start')), 16) - 0x2000_0000
starting = deepest('tetc_board_f411::start')
# в работе: USB, поверх него прерывание USB, поверх него цикл управления. Прерывание сохраняет регистры, до 108 байт
usb = max((deepest(function) for function in frames if 'usb::run' in function), default=(0, ()))
working = usb[0] + deepest('OTG_FS')[0] + deepest('TIM4')[0] + 2 * 108
print(f'стек: при запуске {starting[0]}, в работе {working} из {room} байт')
if not usb[0] or min(room - starting[0], room - working) < SPARE:
    sys.exit('стека мало: ' + ' > '.join(f'{frames.get(f, 0)} {f}' for f in starting[1]))
