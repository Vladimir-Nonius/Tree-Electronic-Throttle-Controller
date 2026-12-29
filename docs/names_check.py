#!/usr/bin/env python3
# coding: utf-8
"""Программа безопасности (firmware/core/src/safety) против документов. Код 0: совпало.

1. Числа limits.rs: имя и значение как в реестре. И обратно: каждое решённое число реестра есть в limits.rs.
2. Поля структур, которые переходят между функциями, есть в реестре. Точка стоит на месте подчёркивания: position.main_pct это position_main_pct.
3. Таблица неисправностей: каждая графа и имя каждого кода как в faults.ru.md.
4. В условиях неисправностей нет общей ветки «_ =>»: неисправность без условия программа не соберёт.
5. Каждое число limits.rs использует ядро или программа платы. Исключение: числа, которых ждёт ещё не написанная часть, список ZHDUT_CHISLA.
6. Каждая функция читает всё, что архитектура записала в её вход, и ничего больше. Исключение: скобки в таблице архитектуры.
7. Каждая функция отдаёт всё, что архитектура записала в её выход, и ничего больше. Из прошлого цикла приходит то, что вычисляют позже.
8. Каждый сигнал реестра есть в программе.
9. Имя числа реестра программа не даёт переменной.
10. Запись прогона: имена граф из реестра, в строке цикла есть каждый вход, знаки кадров как в главе «Индикация и связь».
    Программа на ноутбуке читает только те графы, которые есть.
Часть написали, а она осталась среди ожидающих: это тоже ошибка.
Смысл имени машина не проверяет: одно имя с двумя значениями ищет человек по описаниям реестра.
"""
import os, re, sys

TUT = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
sys.path.insert(0, TUT)
from architecture_check import FUNKTSII, PLATA, cherez_izmerenie, prochitat_svyazi, vhod_vyhod

KOD = os.path.join(TUT, '..', 'firmware', 'core', 'src', 'safety')
beda = []


def doc(f):
    return open(os.path.join(TUT, f), encoding='utf-8').read()


def kod(f):
    s = open(os.path.join(KOD, f), encoding='utf-8').read().split('#[cfg(test)]\nmod tests {')[0]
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

# 3а. причины отказа калибровки: номер и имя
v_glave = {(c[0], c[2].strip('`')) for c in tablica(doc('calibration.ru.md')) if len(c) == 6 and c[0].isdigit() and c[2].startswith('`')}
v_programme = {(n, i) for i, n in re.findall(r'(\w+) = (\d+),', re.search(r'enum CalibrationReason \{(.*?)\n\}', kod('mod.rs'), re.S)[1])}
beda += [f'причина калибровки {n} {i}: есть только в {"главе" if (n, i) in v_glave else "программе"}' for n, i in sorted(v_glave ^ v_programme)]

# 4. общая ветка
usloviya = re.findall(r'fn (\w*condition)\(.*?\n(?:    )?\}', kod('protection.rs'), re.S)
for m in re.finditer(r'fn (\w*condition)\(.*?\n(?:    )?\}\n', kod('protection.rs'), re.S):
    if re.search(r'\n\s*_ =>', m[0]):
        beda.append(f'protection.rs: в {m[1]} общая ветка «_ =>»')
if len(usloviya) != 9:
    beda.append(f'protection.rs: функций с условиями {len(usloviya)}, а должно быть 9: общая и восемь групп')

# 5. числа, которыми никто не пользуется
ZHDUT_CHISLA = {
    'измеряют на стенде': 'CYCLE_BUDGET_MS CYCLE_JITTER_MAX_US',
    'новая плата': 'CLOCK_TOLERANCE_PCT',
    'обмен по CAN': 'CAN_PERIOD_MS',
}
zhdut = {n for s in ZHDUT_CHISLA.values() for n in s.split()}
PLATY = os.path.join(TUT, '..', 'firmware')
plata = '\n'.join(open(os.path.join(d, f), encoding='utf-8').read() for p in os.listdir(PLATY) if p.startswith('board-')
                  for d, _, ff in os.walk(os.path.join(PLATY, p, 'src')) for f in ff if f.endswith('.rs'))
if 'ControlCycle' not in plata:
    beda.append('программа платы не прочиталась, проверка сломана')
fayly = [os.path.relpath(os.path.join(d, f), KOD) for d, _, ff in os.walk(KOD) for f in ff if f.endswith('.rs') and f not in ('model_tests.rs', 'tests.rs') and 'model_tests' not in d]
vse = '\n'.join(kod(f) for f in fayly)
for n, _, _ in konstanty:
    raz = len(re.findall(r'\b' + n + r'\b', vse)) + len(re.findall(r'\b' + n + r'\b', plata))
    if raz == 1 and n not in zhdut:
        beda.append(f'limits.rs: {n} никто не использует')
    if raz > 1 and n in zhdut:
        beda.append(f'names_check.py: {n} уже используют, убрать из ZHDUT_CHISLA')
beda += [f'names_check.py: {n} нет в limits.rs, убрать из ZHDUT_CHISLA' for n in sorted(zhdut - {k for k, _, _ in konstanty})]

# 6. что читает каждая функция. Скобки в таблице архитектуры: эту переменную функция пока не читает
svyazi = prochitat_svyazi(beda)
zhdut_vhod = {(f, n) for n, s in svyazi.items() for f in s.berut if f in s.zhdut}
FAYLY = {'измерение': 'measurement', 'формирование задания': 'setpoint', 'управление': 'control', 'защита': 'protection'}
PRIZNAK = {f'{o}_{d}_valid': f'{o}_{d}_pct' for o in ('position', 'grip') for d in ('main', 'backup')}  # недостоверный датчик: значения нет
vhod = vhod_vyhod(svyazi)


def chitaet(s):
    """Имена сигналов в записях вида a.b, где сигнал называется b или a_b."""
    r = set()
    for a, b in re.findall(r'(?=\b(\w+)\.(\w+)\b)', s):
        r |= {n for n in (b, f'{a}_{b}') if n in svyazi}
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
for f, imya_f in FAYLY.items():
    s = '\n'.join(kod(x) for x in fayly if x.split(os.sep)[0].removesuffix('.rs') == imya_f)
    r = chitaet(s) | ({'cycle'} if re.search(r'\bcycle\b', s) else set())
    for a, m in re.findall(r'(?=\b(\w+)\.(\w+)\()', s):
        r |= {n for p in metody.get(m, ()) for n in (p, f'{a}_{p}') if n in svyazi}
    r |= {p for p, z in PRIZNAK.items() if z in r}
    zhdut_f = {n for g, n in zhdut_vhod if g == f}
    beda += [f'{f}: читает {n}, а в архитектуре такого входа нет' for n in sorted(r - vhod[f][0] - vhod[f][1])]
    beda += [f'{f}: вход {n} есть в архитектуре, программа его не читает' for n in sorted(vhod[f][0] - r - zhdut_f)]
    beda += [f'архитектура: {f} уже читает {n}, снять скобки' for n in sorted(zhdut_f & r)]

# пятая функция получает все входы и решения, поэтому лишнего у неё не бывает
s = '\n'.join(kod(x) for x in fayly if x.split(os.sep)[0] == 'communication')
beda += [f'индикация и связь: вход {n} есть в архитектуре, программа его не читает' for n in sorted(vhod['индикация и связь'][0] - chitaet(s))]

# 7. что отдаёт каждая функция: поля её структуры. Поэтому и в программе у переменной один хозяин
VYHOD = {PLATA: ('mod.rs', 'Inputs'), 'измерение': ('mod.rs', 'Measured'), 'формирование задания': ('mod.rs', 'Setpoint'),
         'управление': ('mod.rs', 'ControlOutput'), 'защита': ('protection.rs', 'Verdict')}


def polya(f, s):
    return dict(re.findall(r'^\s*(?:pub )?(\w+): (.+?),?$', re.search(r'struct ' + s + r'(?:<[^>]*>)? \{(.*?)\n\}', kod(f), re.S)[1], re.M))


OSI, chasti = ('position', 'grip'), polya('mod.rs', 'AxisReading')
obshchie = {f'{o}_{c}' for c in chasti for o in OSI if any(f'{x}_{c}' in svyazi for x in OSI)}  # часть есть у обеих осей, нужна бывает одной
# два килобайта каждый цикл не копируют: записи читают методом
METODOM = {'защита': 'fault_records'}
lishnie = set()
for f, (fayl, struktura) in VYHOD.items():
    est = {METODOM[f]} if f in METODOM and f'pub fn {METODOM[f]}(&self)' in kod(fayl) else set()
    for p, tip in polya(fayl, struktura).items():
        est |= {f'{p}_{c}' for c in chasti} if tip == 'AxisReading' else {p}
    est |= {n for n, z in PRIZNAK.items() if z in est}
    if f == PLATA:  # часть слой платы отдаёт сразу пятой функции
        est |= polya('communication/mod.rs', 'Facts').keys() - {'inputs', 'outputs', 'fault_records', 'ignition_number'}
    svoi = {n for n, s in svyazi.items() if s.khozyain == f or f == 'измерение' and cherez_izmerenie(s)}
    nado = {n for n in svoi if f not in svyazi[n].zhdut and set(svyazi[n].berut) - svyazi[n].zhdut - {f}}
    beda += [f'{f}: должно передавать {n}, в {struktura} этого нет' for n in sorted(nado - est)]
    beda += [f'архитектура: {f} уже передаёт {n}, снять скобки' for n in sorted(est & svoi - nado)]
    lishnie |= {(f, n) for n in est - svoi - obshchie}
# из прошлого цикла приходит то, что вычисляет функция, которая работает позже
pozzhe = lambda s, f: f in FUNKTSII and s.khozyain in FUNKTSII and f not in s.zhdut and FUNKTSII.index(f) < FUNKTSII.index(s.khozyain)
nado, est = {n for n, s in svyazi.items() if any(pozzhe(s, f) for f in s.berut)}, set(polya('mod.rs', 'Previous'))
beda += [f'mod.rs: в Previous {"нет" if n in nado else "лишнее"} {n}' for n in sorted(nado ^ est)]

# 8. каждый сигнал реестра есть в программе: своим именем, через точку или как тип
zmeya = lambda s: re.sub(r'(?<!^)(?=[A-Z])', '_', s).lower()
est = set(re.findall(r'\b[a-z_]\w*\b', vse)) | {f'{a}_{b}' for a, b in re.findall(r'(?=\b(\w+)\.(\w+)\b)', vse)} | PRIZNAK.keys()
for tip, telo in re.findall(r'\b(?:struct|enum) (\w+)(?:<[^>]*>)? \{(.*?)\n\}', vse, re.S):
    est |= {zmeya(tip)} | {f'{zmeya(tip)}_{p}' for p in re.findall(r'^\s*(?:pub )?(\w+):', telo, re.M)}
signaly = [(n, c) for c in tablica(reestr.split('## Сигналы')[1].split('\n## ')[0]) if len(c) == 5 for n in re.findall(r'`(\w+)`', c[1])]
if len(signaly) < 90:
    beda.append(f'реестр: прочитано только {len(signaly)} сигналов, проверка сломана')
for n, c in signaly:
    s = svyazi.get(n)
    zhdyot = s and (s.khozyain in s.zhdut or set(s.berut) <= s.zhdut)
    if n not in est and not zhdyot and '**удалить' not in c[2]:
        lishnie.add(('реестр', n))

# 9. имя числа строчными буквами означало бы в программе другую величину
beda += [f'{n.lower()}: так в реестре называется число, а в программе это переменная' for n, _, _ in konstanty if re.search(r'\b' + n.lower() + r'\b', vse)]

# 10. запись прогона
kadry = {k: re.findall(r'"([\w.]+)": ', telo) for k, telo in re.findall(r'columns!\((\w+), .*?\{(.*?)\n\}\);', kod('communication/composition.rs'), re.S)}
if len(kadry) != 5 or len(kadry['CYCLE']) < 30:
    beda.append('composition.rs: графы не прочитались, проверка сломана')
beda += [f'composition.rs: графы {g} нет в реестре' for k in kadry.values() for g in k if set(g.split('.')) - imena]
beda += [f'composition.rs: входа {n} нет в строке цикла, повтор будет неверен' for n in polya('mod.rs', 'Inputs') if n not in kadry['CYCLE'] + ['throttle_profile', 'grip_profile']]
for f in ('bench.py', 'record.py'):
    t = open(os.path.join(TUT, '..', 'firmware', 'bench', 'tools', f), encoding='utf-8').read()
    beda += [f'{f}: графы {g} в кадрах нет' for g in sorted(set(re.findall(r"(?:row|last)\[[\"']([\w.]+)[\"']\]", t)) - set().union(*kadry.values()))]
v_glave = set(re.findall(r'^\| (?:контроллер|компьютер) \| [^|]* \| `(\w)` \|', doc('communication.ru.md'), re.M))
v_programme = set(re.findall(r"= b'(\w)'", kod('communication/frame.rs') + kod('communication/bench_commands.rs')))
beda += [f'знак кадра {z}: есть только в {"главе" if z in v_glave else "программе"}' for z in sorted(v_glave ^ v_programme)]

beda += [f'{f}: {n} нет в {"программе" if f == "реестр" else "архитектуре"}' for f, n in sorted(lishnie)]
sys.exit('\n'.join(beda) or 0)
