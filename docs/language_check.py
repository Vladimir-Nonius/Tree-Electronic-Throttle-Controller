#!/usr/bin/env python3
# coding: utf-8
"""Язык документов: правила 1, 2, 3, 6 и 10 словаря. Код 0: нарушений нет.

1. Прежние слова из столбца «раньше» в документах не встречаются. Обычные слова русского языка перечислены в OBYCHNYE.
2. Слово «журнал» стоит с полным названием.
3. Предложение не длиннее 20 слов.
6. Таблица «переменные между функциями» совпадает с реестром. Символ и имя в любой таблице «символ, имя» такие же, как в реестре; каждое `имя_с_единицей` в тексте есть в реестре.
10. Слово «закрытие» стоит с полным названием, на схемах тоже.
"""
import os, re, sys

TUT = os.path.dirname(os.path.abspath(__file__))
DOKUMENTY = ['contract', 'plan', 'architecture', 'glossary', 'variables', 'control', 'regulator', 'calibration', 'faults', 'requirements', 'decisions', '../PRAVILA']
SHEMY = ['signal-path-ru.svg', 'architecture-ru.svg', 'control-ru.svg', 'regulator-ru.svg']
SLOV = 20
# «закрытие» само по себе: не «плавное…», не «…без обратной связи», не «время закрытия», не пара «для открытия и закрытия», не слово в кавычках
ZAKRYTIE = re.compile(r'(?<!«)(?<!плавное )(?<!плавного )(?<!плавном )(?<!принудительное )(?<!принудительного )(?<!принудительном )(?<!свободное )(?<!время )(?<!открытия и )'
                      r'(?<!открытие или на )(?<!открытии и при )(?<!ток на )закрыти\w*(?!\w)(?! без обратной связи)', re.I)
# прежние слова, у которых есть обычное значение: машина не отличит, смотрит человек
OBYCHNYE = {'блок', 'код', 'ход', 'путь', 'место', 'ошибка', 'мотор', 'пружина', 'ручка', 'рука', 'вольты', 'газ', 'паспорт', 'отказ',
            'журнал', 'эталон', 'сверка', 'первый паспорт', 'проверяет', 'показывает', 'никто', 'лог', 'стол'}
# основа слова: по ней ловятся все падежи
OSNOVY = {'мозг': r'мозг(?!ово)', 'борт': r'борт(?!ов)', 'железо': 'желез', 'цель': r'цел(?:ь|и|ью|ей)(?!\w)', 'меряет': 'меря', 'просит': r'просящ',
          'ведёт': r'ведущ', 'служба ошибок': 'служб', 'калитка': 'калитк', 'диагностика': 'диагност', 'диспетчер неисправностей': 'диспетчер', 'разрешение моста': 'разрешени[а-я]* моста', 'учёба': 'уч[её]б', 'можно верить': 'можно верить', 'беда': r'бед(?:а|ы|е|у|ой)(?!\w)',
          'код ошибки': 'код[а-я]* ошиб', 'ступень': 'ступен', 'журнал ошибок': 'журнал[а-я]* ошиб', 'молчит': 'молчит', 'зашкалило': 'зашкал',
          'нажим': r'нажим(?!а)', 'едем': r'едем(?!\w)', 'стук': r'стук', 'стоим': r'стоим(?!\w)', 'хромаем': 'хрома', 'мягкая посадка': 'посадк',
          'посадка вслепую': 'вслепую', 'знакомство': 'знакомств', 'вписано рукой': None, 'такт': r'такт\w{0,3}(?!\w)(?! процессора)',
          'мёртвое время': 'м[её]ртв', 'вочдог': 'вочдог', 'сторож': r'сторож(?!ев)', 'склад': r'склад(?:е|а|у|ом)?(?!\w)', 'судья': r'судь[яеию](?!\w)',
          'груша': 'груш', 'что болело': 'болел', 'писатель': 'писател', 'ломатель': 'ломател', 'скважность': 'скважност'}
# где прежнее слово стоит законно
MOZHNO = {'decisions': {'вслепую', 'диагност', 'диспетчер', 'разрешени[а-я]* моста'}, '../PRAVILA': {'вслепую', 'ступен'}}


def chitat(f):
    return open(os.path.join(TUT, f), encoding='utf-8').read()


def stroki_tablic(t):
    return [[c.strip() for c in l.strip().strip('|').split('|')] for l in t.split('\n') if l.startswith('|')]


beda = []
slovar, reestr = chitat('glossary.ru.md'), chitat('variables.ru.md')
for c in stroki_tablic(slovar):
    if len(c) == 4 and c[3] not in ('', 'раньше', '---'):
        beda += [f'словарь: прежнее слово «{w}» никто не ловит' for w in c[3].split(', ') if w not in OBYCHNYE and w not in OSNOVY]

imena, pary = set(re.findall(r'`([a-z][a-z0-9_]*)`', reestr)), {}
for c in stroki_tablic(reestr):
    if len(c) >= 4 and '`' in c[1] and c[0] and '`' not in c[0]:
        for s, n in zip(c[0].split(', '), re.findall(r'`(\w+)`', c[1])):
            s = re.sub(r'\(x\)', '', s)
            if pary.setdefault(s, n) != n:
                beda.append(f'реестр: символ {s} обозначает и {pary[s]}, и {n}')

for d in DOKUMENTY:
    t = chitat(d + ('.md' if d.startswith('..') else '.ru.md'))
    proza = re.sub(r'```.*?```', '', t, flags=re.S)
    if d == 'glossary':
        proza = '\n'.join(l.rstrip().rstrip('|').rpartition('|')[0] if l.startswith('|') and l.count('|') == 5 else l for l in proza.split('\n'))
    if d == 'variables':  # последний столбец: нынешние имена программы
        proza = '\n'.join(l.rstrip().rstrip('|').rpartition('|')[0] if l.startswith('|') else l for l in proza.split('\n'))
    chisto = re.sub(r'`[^`]*`', '`', re.sub(r'\]\([^)]*\)', ']', proza))
    for w, r in OSNOVY.items():
        for m in re.finditer(r'(?<!\w)' + r, chisto, re.I) if r else ():
            if r not in MOZHNO.get(d, ()) and m[0].lower() not in MOZHNO.get(d, ()):
                beda.append(f'{d}: прежнее слово «{w}»: …{chisto[max(0, m.start() - 25):m.end() + 25]}…'.replace('\n', ' '))
    if d != 'decisions':  # старые решения не переписывают
        beda += [f'{d}: закрытие без полного названия: …{chisto[max(0, m.start() - 30):m.end() + 25]}…'.replace('\n', ' ') for m in ZAKRYTIE.finditer(chisto)]
    # правило 2: название всегда полное; само слово в кавычках можно
    beda += [f'{d}: журнал без полного названия: {m[0]}' for m in re.finditer(r'(?<!«)журнал\w*(?!\w)\]?(?!\]| технических решений| неисправностей контроллера).{0,25}', chisto, re.I)]
    for kusok in re.split(r'\n\s*\n|\n(?=[|\-#]|\d+\. )|\|', chisto):
        for p in re.split(r'(?<=[.!?:])\s+', re.sub(r'[*\[\]]', '', kusok.replace('\n', ' '))):
            n = len(re.findall(r'[А-Яа-яЁё]+(?:-[А-Яа-яЁё]+)*', p))
            if n > SLOV:
                beda.append(f'{d}: {n} слов: {p[:90]}…')
    if d in ('contract', 'architecture', 'control', 'regulator', 'calibration', 'faults', 'requirements', 'plan'):
        beda += [f'{d}: `{n}` нет в реестре' for n in sorted(set(re.findall(r'`([a-z][a-z0-9]*_[a-z0-9_]+)`', t)) - imena)]
        for c in stroki_tablic(t):
            if len(c) == 3 and re.fullmatch(r'`\w+`', c[1]) and pary.get(c[0]) != c[1].strip('`'):
                beda.append(f'{d}: {c[0]} это {c[1]}, а в реестре {pary.get(c[0])}')
# «переменные между функциями» против столбца «вычисляет → использует» реестра
svyazi, FUNKCII = {}, {'слой платы', 'измерение', 'формирование задания', 'управление', 'защита', 'индикация'}
KTO = FUNKCII | {'главный цикл'}  # он только считает циклы, своих таблиц у него нет
for c in stroki_tablic(reestr):
    if len(c) == 5 and '→' in c[3]:
        cep = [set(re.split(r',\s*', x.strip())) for x in c[3].split('→')]
        if len(set().union(*cep)) < 2 or not set().union(*cep) <= KTO:
            continue  # переменная внутри одной функции
        for n in re.findall(r'`(\w+)`', c[1]):
            svyazi[n] = (set().union(*cep[1:]), set().union(*cep[:-1]))  # кто получает, кто отдаёт
for c in stroki_tablic(chitat('architecture.ru.md').split('### Переменные между функциями')[1].split('\n### ')[0]):
    f = c[0].replace('индикация и связь', 'индикация')
    if f in ('функция', '---'):
        continue
    for kuda, spisok, chto in ((0, c[1], 'получает'), (1, c[2], 'отдаёт')):
        est = set(re.findall(r'`(\w+)`', spisok))
        nado = {n for n, k in svyazi.items() if f in k[kuda]}
        beda += [f'architecture: {f} {chto} `{n}`, в реестре этого нет' for n in sorted(est - nado)]
        beda += [f'architecture: по реестру {f} {chto} `{n}`, в таблице этого нет' for n in sorted(nado - est)]
kody = re.findall(r'^\| (\d\d) \|', chitat('faults.ru.md').split('## Как вызвать')[0], re.M)
beda += [f'faults: код {k} встречается дважды' for k in sorted({k for k in kody if kody.count(k) > 1})]
nomera = re.findall(r'^\| ([A-Z]+-\d\d) \| (.*?) \| ', chitat('requirements.ru.md'), re.M)
beda += [f'requirements: номер {k} встречается дважды' for k in sorted({k for k, _ in nomera if [n for n, _ in nomera].count(k) > 1})]
beda += [f'requirements: {k} не требование: нет «должен» или «должна»' for k, t in nomera if not re.search(r'долж(?:ен|на|но|ны)', t)]
# вход и выход каждой функции в требованиях совпадают с реестром
for f, (vhod, vyhod) in {f: ({n for n, k in svyazi.items() if f in k[0]}, {n for n, k in svyazi.items() if f in k[1]}) for f in FUNKCII}.items():
    zag = {'индикация': 'Индикация и связь'}.get(f, f[0].upper() + f[1:])
    razdel = re.split(r'^## \d\. ' + zag + r'$', chitat('requirements.ru.md'), flags=re.M)[1].split('\n## ')[0]
    est_vhod, est_vyhod = (set(re.findall(r'`(\w+)`', ' '.join(c[2] for c in stroki_tablic(k) if len(c) == 3)))
                           for k in (razdel.split('**Вход**')[1].split('**Выход**')[0], razdel.split('**Выход**')[1].split('**Задачи**')[0]))
    beda += [f'requirements: {f}, вход не как в реестре: {n}' for n in sorted(vhod ^ est_vhod)]
    beda += [f'requirements: {f}, выход не как в реестре: {n}' for n in sorted(vyhod ^ est_vyhod)]
novye = reestr[reestr.index('## Пределы, назначенные'):reestr.index('## Числа платы')]
ispolzuyut = chitat('requirements.ru.md') + chitat('faults.ru.md')
beda += [f'requirements: число {n} назначено, но ни одно требование его не использует'
         for l in re.findall(r'^\| (`.*?) \|', novye, re.M) for n in re.findall(r'`(\w+)`', l) if f'`{n}`' not in ispolzuyut]
# числа договора: «100 мс (`имя`)» обязано совпасть с реестром
chislo = {}
for c in stroki_tablic(reestr):
    if len(c) == 4 and '`' in c[0]:
        for n, z in zip(re.findall(r'`(\w+)`', c[0]), re.split(r'; | и ', c[1])):
            if re.fullmatch(r'\d+(?:,\d+)?', z):
                chislo[n] = z
for z, n in re.findall(r'(\d+(?:,\d+)?) (?:мс|%|В|попытки) \(`(\w+)`\)', chitat('contract.ru.md')):
    if chislo.get(n) != z:
        beda.append(f'contract: {n} в договоре {z}, в реестре {chislo.get(n)}')
# каждая неисправность, которая закрывает заслонку, стоит в договоре
v_dogovore = set(re.findall(r'(?<!\d)[1-8]\d(?!\d)', ' '.join(c[3] for c in stroki_tablic(chitat('contract.ru.md')) if len(c) == 4) + ' 56'))
for c in stroki_tablic(chitat('faults.ru.md').split('## Как вызвать')[0]):
    if len(c) == 8 and re.fullmatch(r'\d\d', c[0]) and c[3][0] in '234' and c[0] not in v_dogovore:
        beda.append(f'contract: код {c[0]} закрывает заслонку, а в договоре его нет')
for f in SHEMY:
    t = re.sub(r'<[^>]*>', ' ', chitat(f))
    beda += [f'{f}: прежнее слово «{w}»' for w, r in OSNOVY.items() if r and re.search(r'(?<!\w)' + r, t, re.I)]
    beda += [f'{f}: закрытие без полного названия' for _ in ZAKRYTIE.finditer(re.sub(r'\s+', ' ', t))]
sys.exit('\n'.join(beda) or 0)
