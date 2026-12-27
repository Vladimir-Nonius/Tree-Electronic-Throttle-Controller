#!/usr/bin/env python3
# coding: utf-8
"""Программа безопасности (firmware/core/src/safety) против документов. Код 0: совпало.

1. Числа limits.rs: имя и значение как в реестре.
2. Поля структур, которые переходят между функциями, есть в реестре. Точка стоит на месте подчёркивания: position.main_pct это position_main_pct.
3. Таблица неисправностей: каждая графа и имя каждого кода как в faults.ru.md.
4. В условиях неисправностей нет общей ветки «_ =>»: неисправность без условия программа не соберёт.
Смысл имени машина не проверяет: одно имя с двумя значениями ищет человек по описаниям реестра.
"""
import os, re, sys

TUT = os.path.dirname(os.path.abspath(__file__))
KOD = os.path.join(TUT, '..', 'firmware', 'core', 'src', 'safety')
VREMENNYE = {'target_pct'}  # на этом месте появится motor_voltage_v, когда будет регулятор
beda = []


def doc(f):
    return open(os.path.join(TUT, f), encoding='utf-8').read()


def kod(f):
    s = open(os.path.join(KOD, f), encoding='utf-8').read().split('#[cfg(test)]\nmod tests')[0]
    return re.sub(r'//.*', '', s)


def tablica(t):
    return [[c.strip() for c in l.strip().strip('|').split('|')] for l in t.split('\n') if l.startswith('|')]


reestr = doc('variables.ru.md')
imena = set(re.findall(r'`([a-z][a-z0-9_]*)`', reestr)) | {x.replace('.', '_') for x in re.findall(r'`([a-z_]+\.[a-z_]+)`', reestr)}
znacheniya = {}
for c in tablica(reestr):
    n = re.findall(r'`(\w+)`', c[0])
    if n and len(c) >= 3:
        z = re.split(r'; ', c[1].replace('**', ''))
        znacheniya.update(zip(n, z if len(z) == len(n) else [c[1]] * len(n)))

# 1. числа
konstanty = re.findall(r'pub const (\w+): ([^=]+)= ([^;]+);', kod('limits.rs'))
if len(konstanty) < 100:
    beda.append(f'limits.rs: нашлось только {len(konstanty)} чисел, проверка сломана')
for n, _, v in konstanty:
    m = n.lower()
    if m not in imena:
        beda.append(f'limits.rs: {n} нет в реестре')
        continue
    z, v = znacheniya.get(m, ''), v.replace('_', '')
    chisla = [float(x.replace(',', '.')) for x in re.findall(r'\d+(?:,\d+)?', re.sub(r'(?<=\d)[  \u202f](?=\d{3}(?!\d))', '', re.sub(r'`[^`]*`', '', z)))]
    if re.fullmatch(r'[\d.]+', v):
        nado = [float(v)]
    else:
        nado = [float(x) for x in re.findall(r'(?<![A-Z_\d])\d+(?:\.\d+)?', v)]
    if z.startswith('не измерено'):
        continue  # в программе временное число
    if not all(any(abs(x - y) < 1e-9 for y in chisla) for x in nado):
        beda.append(f'limits.rs: {n} = {v}, в реестре «{z}»')

# 2. поля структур
CHASTI = {'AxisReading': ('position', 'grip')}
for f in ('mod.rs', 'protection.rs'):
    for s, telo in re.findall(r'pub struct (\w+)(?:<[^>]*>)? \{(.*?)\n\}', kod(f), re.S):
        for p in re.findall(r'^\s*pub (\w+):', telo, re.M):
            polnye = [f'{o}_{p}' for o in CHASTI.get(s, ())]
            if s == 'ProtectionInputs' and p in ('cycle', 'measured', 'setpoint', 'control'):
                continue  # выходы других функций целиком
            if p not in imena and p not in VREMENNYE and not (polnye and all(x in imena for x in polnye)):
                beda.append(f'{f}: {s}.{p} нет в реестре')

# 3. таблица неисправностей
t = doc('faults.ru.md')
gde = {c[0]: c for c in tablica(t.split('## Как вызвать')[0]) if len(c) == 8 and re.fullmatch(r'\d\d', c[0])}
imya = {k: (c[0].strip('`'), n) for c in tablica(t.split('## Имена в программе')[1].split('\n## ')[0]) if len(c) == 3
        for k, n in re.findall(r'(\d\d) `(\w+)`', c[2])}
BUKVY = {'START': 'С', 'NORMAL': 'Ш', 'FORCED': 'П', 'OPEN_LOOP': 'З', 'CAL_THROTTLE': 'К', 'CAL_GRIP': 'Р', 'ALL': 'все'}
SCHET = {'AtOnce': 'сразу', 'Gradual': 'постепенно', 'Never': 'никогда'}
stroki = {}
for r in re.findall(r'\n    row\((\d\d.*)\),', kod('faults.rs')):
    k, im, vremya, ur, zak, zap, rezh, sch = [x.strip() for x in r.split(',')]
    d = stroki[k] = gde.get(k)
    if d is None:
        beda.append(f'faults.rs: кода {k} нет в таблице')
        continue
    m = re.fullmatch(r'Fault::(\w+)\((\w+)Fault::(\w+)\)', im)
    para = [('имя', (m[1], m[3]), imya.get(k)), ('время', 'сразу' if vremya == '0' else f'`{vremya.lower()}`', d[2]), ('уровень', ur, d[3]),
            ('закреплён', {'YES': 'да', 'NO': 'нет'}[zak], d[4]), ('запрет моста', {'YES': 'да', 'NO': 'нет'}[zap], d[5].split(',')[0]),
            ('режимы', {BUKVY[x.strip()] for x in rezh.split('|')}, set(d[6].split())), ('счётчик', SCHET[sch], d[7])]
    beda += [f'faults.rs: код {k}, {g}: в программе {a}, в таблице {b}' for g, a, b in para if a != b]
beda += [f'faults.rs: нет строки кода {k}' for k in gde if k not in stroki]
beda += [f'faults.ru.md: у кода {k} нет имени' for k in gde if k not in imya]

# 4. общая ветка
usloviya = re.findall(r'fn (\w*condition)\(.*?\n(?:    )?\}', kod('protection.rs'), re.S)
for m in re.finditer(r'fn (\w*condition)\(.*?\n(?:    )?\}\n', kod('protection.rs'), re.S):
    if re.search(r'\n\s*_ =>', m[0]):
        beda.append(f'protection.rs: в {m[1]} общая ветка «_ =>»')
if len(usloviya) != 9:
    beda.append(f'protection.rs: функций с условиями {len(usloviya)}, а должно быть 9: общая и восемь групп')
sys.exit('\n'.join(beda) or 0)
