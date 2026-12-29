#!/usr/bin/env python3
# coding: utf-8
"""Вписать в программу её длину и контрольную сумму, чтобы контроллер мог проверить себя сам.

    python3 -I checksum.py программа.bin

Место для них это слова 8 и 9 таблицы прерываний: процессору они не нужны. Читает их `src/program.rs`. Сумму считают так же, как
узел CRC процессора: многочлен 0x04C11DB7, слова по 32 бита старшим битом вперёд, в начале 0xFFFFFFFF, в конце без инверсии.
"""
import struct, sys

LENGTH_WORD, CHECKSUM_WORD, WORDS_MAX = 8, 9, 256 * 1024 // 4

TABLE = []
for byte in range(256):
    rest = byte << 24
    for _ in range(8):
        rest = (rest << 1 ^ (0x04C11DB7 if rest & 0x80000000 else 0)) & 0xFFFFFFFF
    TABLE.append(rest)


def checksum(words):
    total = 0xFFFFFFFF
    for byte in struct.pack(f'>{len(words)}I', *words):
        total = (total << 8 & 0xFFFFFFFF) ^ TABLE[total >> 24 ^ byte]
    return total


def main(path):
    program = open(path, 'rb').read()
    program += b'\xff' * (-len(program) % 4)
    words = list(struct.unpack(f'<{len(program) // 4}I', program))
    if words[LENGTH_WORD] or words[CHECKSUM_WORD]:
        sys.exit(f'{path}: слова {LENGTH_WORD} и {CHECKSUM_WORD} уже заняты')
    if len(words) > WORDS_MAX:
        sys.exit(f'{path}: {len(program)} байт, а места для программы 256 КБ')
    total = checksum(words)
    words[LENGTH_WORD], words[CHECKSUM_WORD] = len(words), total
    open(path, 'wb').write(struct.pack(f'<{len(words)}I', *words))
    print(f'{path}: {len(program)} байт из {WORDS_MAX * 4}, контрольная сумма {total:08x}')


assert checksum([0]) == 0xC704DD7B  # столько даёт узел CRC на слово 0 сразу после сброса
main(sys.argv[1])
