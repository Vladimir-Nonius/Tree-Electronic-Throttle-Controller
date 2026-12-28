#!/usr/bin/env python3
# coding: utf-8
"""Архитектура, схема «Путь сигнала», требования и реестр говорят об одном и том же. Код 0: совпало.

Главная здесь таблица архитектуры «Переменные между функциями». С ней сверяют остальное:
1. Каждая переменная стоит в одной строке, и вычисляет её кто-то один.
2. Требования: вход и выход каждой функции, графы «от кого» и «кому».
3. Реестр: графа «вычисляет → использует». Каждое имя описано в одной строке, и символ означает одну величину.
4. Схема: на каждой стрелке стоят слова тех переменных, которые по ней идут, и никакие другие.
"""
import collections, os, re, sys

TUT = os.path.dirname(os.path.abspath(__file__))
FUNKTSII = ('измерение', 'формирование задания', 'управление', 'защита', 'индикация и связь')
PLATA, TSIKL = 'слой платы', 'главный цикл'
# slovo: как переменная названа на схеме. zhdut: кто из них этого ещё не делает. chego: какой части программы для этого не хватает
Svyaz = collections.namedtuple('Svyaz', 'slovo khozyain berut zhdut chego')


def doc(f):
    return open(os.path.join(TUT, f), encoding='utf-8').read()


def yacheyki(l):
    return [c.strip() for c in l.strip().strip('|').split('|')]


def imena(s):
    return re.findall(r'`([a-z][a-z0-9_]*)`', s)


def spisok(s):
    """«защита, индикация» -> {'защита', 'индикация и связь'}: в требованиях и реестре пятую функцию называют коротко."""
    return {'индикация и связь' if x.strip() == 'индикация' else x.strip() for x in s.split(',')}


def prochitat_svyazi(beda):
    """Таблица архитектуры: имя переменной -> Svyaz."""
    r, slovo = {}, ''
    kusok = doc('architecture.ru.md').split('### Переменные между функциями')[1].split('\n##')[0]
    for c in map(yacheyki, re.findall(r'^\|.*', kusok, re.M)):
        if len(c) != 5 or not imena(c[1]):
            continue
        slovo = c[0] or slovo
        kto = [c[2]] + c[3].split(', ')
        zhdut = {x.strip('()') for x in kto if x.startswith('(')}
        khozyain, *berut = [x.strip('()') for x in kto]
        chuzhie = [x for x in [khozyain] + berut if x not in FUNKTSII + (PLATA, TSIKL)]
        if chuzhie:
            sys.exit(f'архитектура, таблица переменных, {c[1]}: такой функции нет: {", ".join(chuzhie)}')
        if bool(zhdut) != bool(c[4]):
            beda.append(f'архитектура: {c[1]}: скобки и последняя графа бывают только вместе')
        for n in imena(c[1]):
            if n in r:
                beda.append(f'архитектура: {n} стоит в двух строках')
            r[n] = Svyaz(slovo, khozyain, berut, zhdut, c[4])
    if len(r) < 60:
        beda.append(f'архитектура: прочитано только {len(r)} переменных, проверка сломана')
    return r


def cherez_izmerenie(s):
    """Слой платы отдаёт данные измерению, остальные получают их уже от него."""
    return s.khozyain == PLATA and 'измерение' in s.berut and len(s.berut) > 1


def ot_kogo(s, f):
    return 'измерение' if cherez_izmerenie(s) and f != 'измерение' else s.khozyain


def vhod_vyhod(svyazi):
    """Кто -> (что получает, что отдаёт). Данные слоя платы измерение и получает, и передаёт дальше."""
    r = {f: (set(), set()) for f in FUNKTSII + (PLATA, TSIKL)}
    for n, s in svyazi.items():
        r[s.khozyain][1].add(n)
        for f in s.berut:
            r[f][0].add(n)
            r[ot_kogo(s, f)][1].add(n)
    return r


def sverit_trebovaniya(svyazi, beda):
    nado = vhod_vyhod(svyazi)
    est = {f: (set(), set()) for f in FUNKTSII + (PLATA,)}
    f = grafa = None
    for l in doc('requirements.ru.md').split('\n'):
        if l.startswith('## '):
            f, grafa = re.sub(r'^## (\d+\. )?', '', l).strip().lower(), None
        elif m := re.match(r'\*\*(Вход|Выход)\*\*', l):
            grafa = int(m[1] == 'Выход')
        elif re.match(r'#+ |\*\*', l):
            grafa = None
        elif l.startswith('|') and grafa is not None and f in est:
            c = yacheyki(l)
            for n in imena(c[-1]):
                est[f][grafa].add(n)
                if n not in svyazi:
                    continue
                s = svyazi[n]
                kto = {x for x in s.berut if x != f and ot_kogo(s, x) == f} if grafa else {ot_kogo(s, f)}
                if spisok(c[0]) != kto:
                    beda.append(f'требования, {f}, {n}: {"кому" if grafa else "от кого"} «{c[0]}», а по архитектуре: {", ".join(sorted(kto))}')
    for f in est:
        for i, chto in enumerate(('вход', 'выход')):
            beda += [f'требования, {f}: {chto} {n} есть в архитектуре, здесь его нет' for n in sorted(nado[f][i] - est[f][i])]
            beda += [f'требования, {f}: {chto}а {n} в архитектуре нет' for n in sorted(est[f][i] - nado[f][i])]


def sverit_reestr(svyazi, beda):
    put, opisano, simvoly, shapka = {}, {}, {}, []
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
                opisano.setdefault(n, []).append(l)
                if 'вычисляет → использует' in stroka:
                    put[n] = [spisok(x) for x in stroka['вычисляет → использует'].split('→')]
            for s in filter(None, stroka.get('символ', '').split(', ')):
                simvoly.setdefault(s, []).append(stroka['имя'])
    beda += [f'реестр: {n} описано {len(v)} раза' for n, v in opisano.items() if len(v) > 1]
    beda += [f'реестр: символ {s} означает {" и ".join(v)}' for s, v in simvoly.items() if len(v) > 1]
    if len(put) < 90 or len(opisano) < 250:
        beda.append(f'реестр прочитан не весь: сигналов {len(put)}, имён {len(opisano)}')
    for n, s in svyazi.items():
        nado = [{s.khozyain}] + ([{'измерение'}, set(s.berut) - {'измерение'}] if cherez_izmerenie(s) else [set(s.berut)])
        if put.get(n) != nado:
            est, dolzhno = (' → '.join(', '.join(sorted(x)) for x in p) for p in (put.get(n, []), nado))
            beda.append(f'реестр, {n}: «{est}», а по архитектуре «{dolzhno}»')
    for n in put.keys() - svyazi.keys():
        if len(set().union(*put[n]) & set(FUNKTSII + (PLATA, TSIKL))) > 1:
            beda.append(f'архитектура: {n} по реестру переходит между функциями, а в таблице её нет')


def sverit_shemu(svyazi, beda):
    est, nado = collections.defaultdict(set), collections.defaultdict(set)
    for _, atr, telo in re.findall(r'<(\w+)([^>]*data-put=[^>]*)>(.*?)</\1>', doc('signal-path-ru.svg'), re.S):
        if 'class="s' in atr:
            telo = f'<text class="s">{telo}</text>'
        # слово может продолжаться на следующей строке, поэтому строки одного класса сначала склеивают
        tekst = ','.join(' '.join(re.findall(r'class="' + k + r'[ "][^>]*>([^<]*)', telo)) for k in 'zs')
        slova = {re.sub(r'\s+', ' ', x).strip().lower() for x in tekst.split(',')} - {'', '%', 'в'}
        for strelka in re.search(r'data-put="([^"]+)"', atr)[1].split('; '):
            est[strelka] |= slova
    for s in svyazi.values():
        for f in s.berut if s.khozyain != TSIKL else ():  # номер цикла получают все, на схеме его нет
            nado[f'{ot_kogo(s, f)} → {f}'].add(s.slovo.lower())
    for k in sorted(est.keys() | nado.keys()):
        beda += [f'схема, {k}: нет слова «{x}»' for x in sorted(nado[k] - est[k])]
        beda += [f'схема, {k}: слово «{x}» лишнее' for x in sorted(est[k] - nado[k])]


if __name__ == '__main__':
    beda = []
    svyazi = prochitat_svyazi(beda)
    for sverka in (sverit_trebovaniya, sverit_reestr, sverit_shemu):
        sverka(svyazi, beda)
    sys.exit('\n'.join(beda) or 0)
