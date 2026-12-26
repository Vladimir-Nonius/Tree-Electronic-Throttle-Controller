#!/usr/bin/env python3
# coding: utf-8
"""Реестр переменных против программы, в обе стороны. Код 0: совпало.

Программа -> реестр: каждая настройка, параметр паспорта, сигнал и константа обязаны быть в docs/variables.ru.md.
Реестр -> программа: каждое нынешнее имя из реестра обязано существовать. Значения настроек сравниваются; если решено одно, а в
программе пока другое, нынешнее число стоит рядом с нынешним именем.
"""
import glob, os, re, sys

TUT = os.path.dirname(os.path.abspath(__file__))
KOD = os.path.join(TUT, '..', 'firmware')
REESTR = open(os.path.join(TUT, 'variables.ru.md'), encoding='utf-8').read()
# размеры буферов и длина стендовой команды: снаружи не видны
SLUZHEBNYE = {'SLOV', 'N_MAX', 'N_D', 'DLINA'}
# сигналы, которые в реестре стоят под составным именем
SOSTAVNYE = {'put', 'v', 'vidit', 'ev', 'map', 'dynm', 'r1_open', 'r2_closed'}


def kod(f):
    return open(os.path.join(KOD, f), encoding='utf-8').read().split('#[cfg(test)]')[0]


def est(imya, tekst):
    return re.search(r'(?<!\w)' + re.escape(imya) + r'(?!\w)', tekst)


beda = []
for f, s in (('nazhim', 'NCfg'), ('pasport', 'Map'), ('pasport', 'Dyn'), ('pasport', 'Passport'), ('lib', 'Zamer'), ('zapis', 'Zhurnal')):
    telo = re.search(r'pub struct ' + s + r' \{(.*?)\n\}', kod(f'core/src/{f}.rs'), re.S)[1]
    beda += [f'{s}.{p} нет в реестре' for p in re.findall(r'^\s*(?:pub )?(\w+):', telo, re.M) if p not in SOSTAVNYE and not est(p, REESTR)]
for f in ('nazhim', 'put', 'datchiki', 'storozh', 'ruchka', 'voditel', 'lib'):
    beda += [f'{f}.rs: {n} нет в реестре' for n in re.findall(r'^\s*(?:pub )?const (\w+):', kod(f'core/src/{f}.rs'), re.M)
             if n not in SLUZHEBNYE and not est(n, REESTR)]

vse = '\n'.join(open(f, encoding='utf-8').read() for m in ('core/src/**/*.rs', 'bench/src/*.rs', 'bench/tools/potok.py')
                for f in glob.glob(os.path.join(KOD, m), recursive=True))
nastroyki = dict(re.findall(r'^\s+(\w+): ([\d.]+),$', re.search(r'fn default\(\) -> Self \{(.*?)\n    \}', kod('core/src/nazhim.rs'), re.S)[1], re.M))
for l in REESTR.split('\n'):
    c = [x.strip() for x in l.strip('|').split('|')]
    if not l.startswith('|') or len(c) < 4 or '`' not in c[-1]:
        continue
    seychas = re.findall(r'`([A-Za-z_]\w*)`', c[-1])
    beda += [f'{n} есть в реестре, в программе нет' for n in seychas if not est(n, vse)]
    if len(c) == 4 and all(n in nastroyki for n in seychas):
        # число рядом с нынешним именем: решено одно, а в программе пока другое
        poka = re.findall(r'`\w+` (\d+(?:,\d+)?)', c[-1])
        chisla = [float(x.replace(',', '.')) for x in poka or re.findall(r'\d+(?:,\d+)?', c[1])]
        beda += [f'{n}: в программе {nastroyki[n]}, в реестре {x}' for n, x in zip(seychas, chisla) if float(nastroyki[n]) != x]
sys.exit('\n'.join(beda) or 0)
