#!/usr/bin/env python3
# coding: utf-8
"""Программа безопасности (firmware/core/src/safety) против документов. Код 0: совпало.

1. Числа limits.rs: имя и значение как в реестре. И обратно: каждое решённое число реестра есть в limits.rs.
2. Поля структур, которые переходят между функциями, есть в реестре. Точка стоит на месте подчёркивания: position.main_pct это position_main_pct.
3. Таблица неисправностей: каждая графа и имя каждого кода как в faults.ru.md.
4. В условиях неисправностей нет общей ветки «_ =>»: неисправность без условия программа не соберёт.
5. Каждое число limits.rs программа использует. Исключение: числа, которых ждёт ещё не написанная часть, список ZHDUT_CHISLA.
6. Каждая функция читает всё, что архитектура записала в её вход, и ничего больше. Исключение: список ZHDUT_VHOD.
Часть написали, а она осталась в списке ожидания: это тоже ошибка.
Смысл имени машина не проверяет: одно имя с двумя значениями ищет человек по описаниям реестра.
"""
import os, re, sys

TUT = os.path.dirname(os.path.abspath(__file__))
KOD = os.path.join(TUT, '..', 'firmware', 'core', 'src', 'safety')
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

shapka = []
for l in reestr.split('\n'):
    if not l.startswith('|'):
        shapka = []
        continue
    c = [x.strip() for x in l.strip().strip('|').split('|')]
    if not shapka:
        shapka = c
    elif shapka[:2] == ['имя', 'значение'] and '**удалить' not in l and not c[1].startswith('не измерено'):
        beda += [f'реестр: число {n} решено, в limits.rs его нет' for n in re.findall(r'`(\w+)`', c[0]) if n.upper() not in {k for k, _, _ in konstanty}]

# 2. поля структур
CHASTI = {'AxisReading': ('position', 'grip')}
for f in ('mod.rs', 'protection.rs'):
    for s, telo in re.findall(r'pub struct (\w+)(?:<[^>]*>)? \{(.*?)\n\}', kod(f), re.S):
        for p in re.findall(r'^\s*pub (\w+):', telo, re.M):
            polnye = [f'{o}_{p}' for o in CHASTI.get(s, ())]
            if s == 'ProtectionInputs' and p in ('cycle', 'measured', 'setpoint', 'control'):
                continue  # выходы других функций целиком
            if p not in imena and not (polnye and all(x in imena for x in polnye)):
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

# 5. числа, которыми никто не пользуется
ZHDUT_CHISLA = {
    'калибровка заслонки': 'CALIBRATION_ERROR_MAX_V LAG_MISMATCH_MAX SPEED_COEF_MISMATCH_MAX MOTOR_DELAY_DEFAULT_MS MOTOR_TIME_DEFAULT_MS',
    'калибровка ручки газа': 'GRIP_TRAVEL_MIN_SHARE',
    'слой платы': 'ADC_REFERENCE_V SENSOR_DIVIDER SENSOR_SPAN_V CLOSED_1_V CLOSED_2_V CLOSED_WINDOW_V PWM_FREQUENCY_HZ CYCLE_BUDGET_MS '
                  'CYCLE_JITTER_MAX_US CLOCK_TOLERANCE_PCT PROGRAM_CHECK_TIME_S RESET_WINDOW_S WATCHDOG_TIMEOUT_MS',
    'индикация и связь': 'CAN_PERIOD_MS FAULT_LOG_SIZE MORSE_DOT_MS',
}
zhdut = {n for s in ZHDUT_CHISLA.values() for n in s.split()}
fayly = [os.path.relpath(os.path.join(d, f), KOD) for d, _, ff in os.walk(KOD) for f in ff if f.endswith('.rs') and f != 'model_tests.rs' and 'model_tests' not in d]
vse = '\n'.join(kod(f) for f in fayly)
for n, _, _ in konstanty:
    raz = len(re.findall(r'\b' + n + r'\b', vse))
    if raz == 1 and n not in zhdut:
        beda.append(f'limits.rs: {n} никто не использует')
    if raz > 1 and n in zhdut:
        beda.append(f'names_check.py: {n} уже используют, убрать из ZHDUT_CHISLA')
beda += [f'names_check.py: {n} нет в limits.rs, убрать из ZHDUT_CHISLA' for n in sorted(zhdut - {k for k, _, _ in konstanty})]

# 6. что читает каждая функция
ZHDUT_VHOD = {
    ('измерение', 'external_request_pct'): 'круиз-контроль', ('формирование задания', 'external_request_pct'): 'круиз-контроль',
    ('измерение', 'limit_request_pct'): 'противобуксовочная система', ('формирование задания', 'limit_request_pct'): 'противобуксовочная система',
    ('управление', 'throttle_raw_1'): 'калибровка заслонки', ('управление', 'throttle_raw_2'): 'калибровка заслонки',
    ('управление', 'grip_raw_1'): 'калибровка ручки газа', ('управление', 'grip_raw_2'): 'калибровка ручки газа',
    ('защита', 'comm_status'): 'индикация и связь', ('защита', 'cycle_late_count'): 'слой платы',
    ('защита', 'monitor_question'): 'слой платы', ('защита', 'self_test_status'): 'слой платы',
}
FUNKTSII = {'измерение': 'measurement', 'формирование задания': 'setpoint', 'управление': 'control', 'защита': 'protection'}
PRIZNAK = {f'{o}_{d}_valid': f'{o}_{d}_pct' for o in ('position', 'grip') for d in ('main', 'backup')}  # недостоверный датчик: значения нет
vhod = {c[0]: (set(re.findall(r'`(\w+)`', c[1])), set(re.findall(r'`(\w+)`', c[2])))
        for c in tablica(doc('architecture.ru.md').split('### Переменные между функциями')[1].split('\n##')[0]) if c[0] in FUNKTSII}
signaly = set().union(*(a | b for a, b in vhod.values()))


def chitaet(s):
    """Имена сигналов в записях вида a.b, где сигнал называется b или a_b."""
    r = set()
    for a, b in re.findall(r'(?=\b(\w+)\.(\w+)\b)', s):
        r |= {n for n in (b, f'{a}_{b}') if n in signaly}
    return r


# методы Measured и AxisReading читают поля сами
metody = {}
for tip in ('Measured', 'AxisReading'):
    telo = re.search(r'\nimpl ' + tip + r'(?:<[^>]*>)? \{(.*?)\n\}', kod('mod.rs'), re.S)
    if not telo:
        beda.append(f'mod.rs: не нашлось методов {tip}, проверка сломана')
    for m, s in re.findall(r'pub fn (\w+)\(&self.*?\{(.*?)\n    \}', telo[1] if telo else '', re.S):
        metody[m] = set(re.findall(r'self\.(\w+)', s))
for _ in metody:  # метод зовёт другой метод
    metody = {m: p | set().union(*(metody[x] for x in p & metody.keys())) for m, p in metody.items()}
for f, imya_f in FUNKTSII.items():
    svoi = [x for x in fayly if x.split(os.sep)[0].removesuffix('.rs') in (imya_f, 'modes' if f == 'управление' else imya_f)]
    s = '\n'.join(kod(x) for x in svoi)
    r = chitaet(s) | ({'cycle'} if re.search(r'\bcycle\b', s) else set())
    for a, m in re.findall(r'(?=\b(\w+)\.(\w+)\()', s):
        r |= {n for p in metody.get(m, ()) for n in (p, f'{a}_{p}') if n in signaly}
    r |= {p for p, z in PRIZNAK.items() if z in r}
    zhdut_f = {n for g, n in ZHDUT_VHOD if g == f}
    beda += [f'{f}: читает {n}, а в архитектуре такого входа нет' for n in sorted(r - vhod[f][0] - vhod[f][1])]
    beda += [f'{f}: вход {n} есть в архитектуре, программа его не читает' for n in sorted(vhod[f][0] - r - zhdut_f)]
    beda += [f'names_check.py: {f} уже читает {n}, убрать из ZHDUT_VHOD' for n in sorted(zhdut_f & r)]
sys.exit('\n'.join(beda) or 0)
