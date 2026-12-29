#!/usr/bin/env python3
# coding: utf-8
"""Запись прогона: кадры контроллера и их состав (docs/communication.ru.md).

    python3 -I record.py запись.tetc          сводка
    python3 -I record.py запись.tetc --csv    и таблица рядом с записью

Файл записи это сами кадры, какими они пришли по проводу. Имена и типы граф лежат внутри него, поэтому здесь их нет.
Внутренние величины регулятора вычисляет повтор: firmware/core/examples/replay.rs.
"""
import collections, math, struct, sys, zlib

TYPES = {'u8': 'B', 'u16': 'H', 'u32': 'I', 'u128': '16s', 'f32': 'f'}
LONG = 'LTG'  # эти данные длиннее кадра, их передают частями


def pack(sign, data):
    """Кадр для провода: знак, данные, CRC-32, без нулей внутри (COBS)."""
    whole = sign.encode() + data
    whole += struct.pack('<I', zlib.crc32(whole))
    return b'\0' + b''.join(bytes([len(block) + 1]) + block for block in whole.split(b'\0')) + b'\0'


def unpack(packed):
    """То, что стояло между нулями -> (знак, данные). None: кадр повреждён."""
    whole, at = bytearray(), 0
    while at < len(packed):
        step = packed[at]
        if at + step > len(packed):
            return None
        whole += packed[at + 1:at + step]
        at += step
        if at < len(packed):
            whole.append(0)
    if len(whole) < 5 or zlib.crc32(whole[:-4]) != int.from_bytes(whole[-4:], 'little'):
        return None
    return chr(whole[0]), bytes(whole[1:-4])


class Recording:
    """Читает кадры по порядку. Пока состав не пришёл, строку прочесть нельзя."""

    def __init__(self):
        self.rest = b''         # начало кадра, конец которого ещё не пришёл
        self.damaged = 0
        self.program = None     # версия программы контроллера
        self.words = {}         # графа с номером -> слова
        self.columns = {}       # знак -> [(имя, сколько чисел)]
        self.layout = {}        # знак -> struct
        self.parts = {}

    def feed(self, chunk):
        """Байты с провода -> [(знак, графы по именам, сам кадр)]. Составу и записи журнала без данных отвечает пустой словарь."""
        *packed, self.rest = (self.rest + chunk).split(b'\0')
        ready = []
        for frame in filter(None, packed):
            whole = unpack(frame)
            if whole is None:
                self.damaged += 1
                continue
            row = self.read(*whole)
            ready.append((whole[0], row, b'\0' + frame + b'\0'))
        return ready

    def read(self, sign, data):
        if sign in LONG:
            number, count = data[0], data[1]
            parts = self.parts[sign] = [] if number == 0 else self.parts.get(sign, [])
            if number == len(parts):  # часть потеряна, остальные без неё не нужны
                parts.append(data[2:])
            if len(parts) < count:
                return None
            data = b''.join(self.parts.pop(sign))
        if sign == 'L':
            self.learn(data.decode())
            return {}
        kind = 'F' if sign == 'S' else sign  # записи журнала передают в тех же графах, что и неисправность
        if kind not in self.layout or not data:
            return {} if sign == 'S' else None
        if len(data) != self.layout[kind].size:
            self.damaged += 1
            return None
        numbers, row = iter(self.layout[kind].unpack(data)), {}
        for name, count in self.columns[kind]:
            row[name] = next(numbers) if count == 1 else [next(numbers) for _ in range(count)]
        if 'fault_codes' in row:
            bits = int.from_bytes(row['fault_codes'], 'little')
            row['fault_codes'] = tuple(code for code in range(128) if bits >> code & 1)
        return row

    def learn(self, text):
        layout = collections.defaultdict(lambda: '<')
        self.columns = collections.defaultdict(list)
        for line in text.splitlines():
            sign, name, *rest = line.split('\t')
            if sign == 'program':
                self.program = name
                continue
            number, _, count = rest[0].strip('[]').partition('; ')
            self.columns[sign].append((name, int(count or 1)))
            layout[sign] += count + TYPES[number]
            if len(rest) > 1:
                self.words[name] = rest[1].split('|')
        self.layout = {sign: struct.Struct(form) for sign, form in layout.items()}

    def word(self, row, name):
        """Слово для номера, который стоит в графе."""
        return self.words[name][row[name]]


def shown(value):
    """Число для человека: без лишних знаков, запятая вместо точки. Нет числа: пусто."""
    if isinstance(value, float):
        return '' if math.isnan(value) else f'{value:.4g}'.replace('.', ',')
    return str(value)


def summary(path, csv=False):
    """Сводка по записи -> нашлись ли в ней строки."""
    recording = Recording()
    with open(path, 'rb') as file:
        frames = recording.feed(file.read())
    rows = [row for sign, row, _ in frames if sign == 'C' and row]
    print(f'{path}: программа {recording.program}, строк {len(rows)}, повреждённых кадров {recording.damaged}')
    if not rows:
        return False
    lost = sum(b['cycle'] - a['cycle'] - 1 for a, b in zip(rows, rows[1:]) if b['cycle'] > a['cycle'])
    print(f'  циклы {rows[0]["cycle"]}…{rows[-1]["cycle"]}, потеряно строк {lost}')
    print(f'  самый долгий цикл {max(r["cycle_time_us"] for r in rows)} мкс, наибольшее опоздание {max(r["cycle_jitter_us"] for r in rows)} мкс')
    modes = collections.Counter(recording.word(r, 'mode') for r in rows)
    print('  режимы: ' + ', '.join(f'{mode} {count / 1000:.1f} с' for mode, count in modes.items()))
    print('  коды: ' + (', '.join(map(str, sorted({code for r in rows for code in r['fault_codes']}))) or 'нет'))
    if csv:
        out = path.removesuffix('.tetc') + '.csv'
        with open(out, 'w', encoding='utf-8') as file:
            file.write(';'.join(rows[0]) + '\n')
            for row in rows:
                cells = (recording.word(row, name) if name in recording.words else ' '.join(map(str, value)) if name == 'fault_codes' else shown(value)
                         for name, value in row.items())
                file.write(';'.join(cells) + '\n')
        print(f'  таблица: {out}')
    return True


if __name__ == '__main__':
    paths = [a for a in sys.argv[1:] if not a.startswith('-')]
    asked = bool({'-h', '--help'} & set(sys.argv))
    if not paths or asked:
        print(__doc__)
        sys.exit(0 if asked else 1)
    sys.exit(0 if all([summary(path, '--csv' in sys.argv) for path in paths]) else 1)
