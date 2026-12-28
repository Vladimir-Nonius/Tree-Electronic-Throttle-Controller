#!/usr/bin/env python3
# coding: utf-8
"""Ссылки в документах ведут туда, куда обещают: файл есть, и раздел в нём есть. Код 0: все живые.

python3 -I docs/links_check.py список.txt      в списке имена файлов от корня репозитория, по одному на строку
"""
import os, re, sys


def yakor(s):
    """Якорь заголовка, как его делает GitHub. Так же поступает docs/pdf.py."""
    s = re.sub(r'[`*~]', '', re.sub(r'\[([^\]]*)\]\([^)]*\)', r'\1', s)).strip().lower()
    return re.sub(r'[^\w\- ]', '', s).replace(' ', '-')


def chitat(f):
    return open(f, encoding='utf-8').read()


beda = []
for f in chitat(sys.argv[1]).split('\n'):
    if not f.endswith('.md') or not os.path.exists(f):
        continue
    for a in re.findall(r'\]\(([^)\s]+)\)', chitat(f)):
        if '://' in a:
            continue
        kuda, _, razdel = a.partition('#')
        p = os.path.join(os.path.dirname(f), kuda) if kuda else f
        if not os.path.exists(p):
            beda.append(f'{f}: {a}: такого файла нет')
        elif razdel and razdel not in {yakor(z) for z in re.findall(r'^#+ (.*)', re.sub(r'```.*?```', '', chitat(p), flags=re.S), re.M)}:
            beda.append(f'{f}: {a}: такого раздела нет')
sys.exit('\n'.join(beda) or 0)
