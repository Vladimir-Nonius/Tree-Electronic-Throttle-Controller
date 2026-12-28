#!/usr/bin/env python3
# coding: utf-8
"""Архитектура, требования и реестр говорят об одном и том же. Код 0: совпало.

1. Вход и выход каждой функции: таблица архитектуры «Переменные между функциями» и раздел этой функции в требованиях.
2. Графа реестра «вычисляет → использует» называет те же функции, что таблица архитектуры.
3. В реестре каждое имя описано в одной строке, и символ означает одну величину.
"""
import os, re, sys

TUT = os.path.dirname(os.path.abspath(__file__))
FUNKTSII = ('измерение', 'формирование задания', 'управление', 'защита', 'индикация и связь')
beda = []


def doc(f):
    return open(os.path.join(TUT, f), encoding='utf-8').read()


def yacheyki(l):
    return [c.strip() for c in l.strip().strip('|').split('|')]


def imena(s):
    return set(re.findall(r'`([a-z][a-z0-9_]*)`', s))


# архитектура: функция -> (вход, выход)
kusok = doc('architecture.ru.md').split('### Переменные между функциями')[1].split('\n##')[0]
arh = {c[0]: (imena(c[1]), imena(c[2])) for c in map(yacheyki, re.findall(r'^\|.*', kusok, re.M)) if c[0] in FUNKTSII}
beda += [f'architecture.ru.md: в таблице нет функции «{f}»' for f in FUNKTSII if f not in arh]

# требования: раздел функции, таблицы «Вход» и «Выход», имя стоит в последней графе
treb = {f: (set(), set()) for f in FUNKTSII}
razdel = gde = None
for l in doc('requirements.ru.md').split('\n'):
    if l.startswith('## '):
        razdel, gde = re.sub(r'^## (\d+\. )?', '', l).strip().lower(), None
    m = re.match(r'(?:#+ |\*\*)(Вход|Выход)', l)
    if m:
        gde = m[1] == 'Выход'
    elif l.startswith('|') and gde is not None and razdel in treb:
        treb[razdel][gde].update(imena(yacheyki(l)[-1]))
    elif re.match(r'#+ |\*\*', l):
        gde = None
for f in arh:
    for i, chto in enumerate(('вход', 'выход')):
        beda += [f'{f}, {chto}: {n} есть в архитектуре, в требованиях нет' for n in sorted(arh[f][i] - treb[f][i])]
        beda += [f'{f}, {chto}: {n} есть в требованиях, в архитектуре нет' for n in sorted(treb[f][i] - arh[f][i])]

# реестр. Слой платы это не функция, его не сверяют
reestr, opisano, simvoly, shapka = {}, {}, {}, []
for l in doc('variables.ru.md').split('\n'):
    if not l.startswith('|'):
        shapka = []
        continue
    c = yacheyki(l)
    if not shapka:
        shapka = c
    elif 'имя' in shapka and not re.fullmatch(r'[|:\- ]+', l):
        stroka = dict(zip(shapka, c))
        for n in imena(stroka['имя']):
            opisano.setdefault(n, []).append(stroka['имя'])
            if 'вычисляет → использует' in stroka:
                reestr[n] = stroka['вычисляет → использует']
        for s in filter(None, re.split(r', ', stroka.get('символ', ''))):
            simvoly.setdefault(s, []).append(stroka['имя'])
beda += [f'реестр: {n} описано {len(v)} раза' for n, v in opisano.items() if len(v) > 1]
beda += [f'реестр: символ {s} означает {" и ".join(v)}' for s, v in simvoly.items() if len(v) > 1]
if len(reestr) < 60 or len(opisano) < 250:
    beda.append(f'реестр прочитан не весь: сигналов {len(reestr)}, имён {len(opisano)}')
for n in sorted(set().union(*(a | b for a, b in arh.values()))):
    if n not in reestr:
        beda.append(f'{n}: в реестре нет графы «вычисляет → использует»')
        continue
    ukazany = {f for f in FUNKTSII if f.split(' и ')[0] in reestr[n].lower()}
    nuzhny = {f for f in arh if n in arh[f][0] | arh[f][1]}
    if ukazany - {'индикация и связь'} != nuzhny - {'индикация и связь'}:
        beda.append(f'{n}: в реестре «{reestr[n]}», а по архитектуре: {", ".join(f for f in FUNKTSII if f in nuzhny)}')
sys.exit('\n'.join(beda) or 0)
