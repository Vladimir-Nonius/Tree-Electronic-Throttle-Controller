#!/usr/bin/env python3
"""Та же ли кривая? Одну и ту же записанную руку (команда `ruka`) проехали несколько раз и сравниваем с одобренной записью.

Бит в бит живая заслонка не повторится: мост берёт вольты раз в миллисекунду, и такт попадает в его период как придётся. Поэтому
вокруг кривой коридор: миллисекунда вперёд и назад. Сколько прогон всё-таки вылезает из коридора соседнего, это шум самой заслонки;
одобренная запись обязана отличаться от новых прогонов не сильнее, чем они друг от друга.

Запуск: tools/krivaya.py прогон1.bin прогон2.bin прогон3.bin     (эталон data/live-2026-12-24/8-hand.bin берётся сам)
        tools/krivaya.py -e эталон.bin прогон1.bin прогон2.bin   (свой эталон)
Лучше три прогона, и между ними калибровка: её разброс тоже часть шума.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
import potok

ZAPAS = 1.25  # эталон снят в другой день, на другой температуре: столько прощаем сверх шума
KORIDOR = 1  # мс: период ШИМ
I = potok.I


def zapis(f):
    r = potok.read(f)[2]
    return [x[I['t']] for x in r], [x[I['th']] for x in r], sum(x[I['ev']] >> 11 & 1 for x in r) / (len(r) / 1000)


def dolya(v, d):
    return sorted(v)[min(len(v) - 1, int(d * len(v)))]


def raznica(a, b):
    """-> на сколько мс `b` позже; вылезает из коридора вокруг `a`, % хода: 95 % времени не больше; 99 %; худшее"""
    n = min(len(a), len(b))
    luchshiy = None
    for s in range(-30, 31):  # десятые доли миллисекунды
        k, f = divmod(s, 10)
        f /= 10
        q = sum((a[i] - (b[i + k] * (1 - f) + b[i + k + 1] * f)) ** 2 for i in range(10, n - 10, 3))
        if luchshiy is None or q < luchshiy[0]:
            luchshiy = (q, s / 10)
    k = [a[max(0, i - KORIDOR):i + KORIDOR + 1] for i in range(n)]
    d = [max(min(o) - y, y - max(o), 0) for o, y in zip(k, b)]
    return luchshiy[1], dolya(d, 0.95), dolya(d, 0.99), max(d)


def main():
    a = sys.argv[1:]
    et = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'data', 'live-2026-12-24', '8-hand.bin')
    if a[:1] == ['-e']:
        et, a = a[1], a[2:]
    if len(a) < 2:
        sys.exit(__doc__)
    e, v = zapis(et), [zapis(f) for f in a]
    for f, x in zip(a, v):
        n = min(len(x[0]), len(e[0]))
        if any(abs(p - q) > 1e-3 for p, q in zip(x[0][:n], e[0][:n])):
            sys.exit(f'{f}: рука не та, что в эталоне. Сравнивать можно только команду `ruka` (или одинаковые ступеньки)')
    print(f'{"":18} сдвиг, мс | мимо коридора, % хода: 95 % времени | 99 % | худшее | стуков/с')
    shum = []
    for i in range(len(v)):
        for j in range(i + 1, len(v)):
            r = raznica(v[i][1], v[j][1])
            shum.append(r)
            print(f'{f"новые {i + 1} и {j + 1}":18} {r[0]:+9.1f} | {r[1]:35.2f} | {r[2]:4.2f} | {r[3]:6.2f} |')
    ryad = []
    for i, x in enumerate(v):
        r = raznica(e[1], x[1])
        ryad.append(r)
        print(f'{f"эталон и новый {i + 1}":18} {r[0]:+9.1f} | {r[1]:35.2f} | {r[2]:4.2f} | {r[3]:6.2f} | {e[2]:.2f} и {x[2]:.2f}')
    predel = [ZAPAS * max(r[k] for r in shum) for k in (1, 2)]
    sdvig, *itog = [sorted(r[k] for r in ryad)[len(ryad) // 2] for k in (0, 1, 2)]
    ok = itog[0] <= predel[0] and itog[1] <= predel[1] and abs(sdvig) <= KORIDOR
    print(f'\nможно (шум x{ZAPAS}): {predel[0]:.2f} и {predel[1]:.2f} %, сдвиг до {KORIDOR} мс; вышло {itog[0]:.2f} и {itog[1]:.2f} %, {sdvig:+.1f} мс')
    print('ТА ЖЕ КРИВАЯ' if ok else 'КРИВАЯ ДРУГАЯ')
    sys.exit(not ok)


if __name__ == '__main__':
    main()
