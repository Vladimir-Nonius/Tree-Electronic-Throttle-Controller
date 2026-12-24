# Поток 1 мс (docs/potok.md): logs/potok/*.bin (от broker.py) -> CSV рядом (читаемый) + сводка + эпизоды конца хода.
# Запуск: python3 -I tools/potok.py [файлы.bin] [-e]     без файлов — последний; -e — эпизоды «висит у точки»: кто действовал.
# Сводка проверяет поток: номера тактов подряд, пропуски = счётчику потерь платы, строк в секунду по часам компа.
# Формат 2 (15.12): + кадр P в начале прогона — паспорт и настройки для повтора на компе (docs/povtor.md, tools/spor.py);
# строка R та же, что в формате 1.
import glob
import os
import struct
import sys

ROW = struct.Struct('<cIHHHHIII16fII')  # 97 байт, как пишет прошивка (FMT_VER 1)
COLS = ['t_ms', 'lost', 'adc_us', 'v3_us', 'hz', 'aps', 'r1', 'r2', 't', 'to', 'r', 'x', 'v', 'th', 'th2', 'ta', 'om',
        'u', 'uff', 'ufb', 'fin', 'cog', 'sfr', 'm', 'fl', 'ev']
EV = ['RULE0', 'TRK_ON', 'TRK_OFF', 'RULE1', 'RULE2', 'REQ', 'CHECK_OK', 'CHECK_FAIL', 'LAND', 'DONE', 'REST',
      'MICRO_START', 'MICRO_MOVED', 'MICRO_END', 'MICRO_FAIL', 'FIN_LATCH', 'FIN_ON', 'FIN_DONE', 'FIN_GIVEUP', 'FIN_CUT',
      'FIN_OFF', 'KICK_ON', 'KICK_OFF', 'M_EVENT', 'M_REJECT', 'FAULT']
FL = ['REST', 'MOVING', 'REST_MOVE', 'SMALL', 'PENDING', 'TRK', 'LANDING', 'MICRO', 'FIN_ON', 'FIN_UP', 'FIN_DN',
      'FIN_HELD', 'FIN_OVER', 'KICK', 'LH_REST', 'STILL', 'ON_REF', 'SOFT', 'CLIPPED', 'SIGN']
MODE = {1: 'газ рукой', 2: 'hold', 3: 'ramp', 14: 'ходы калибровки'}
WHY = {0: 'готово', 1: 'кнопка KEY', 2: 'клавиатура', 3: 'ручка', 4: 'сторож'}
I = {c: k for k, c in enumerate(COLS)}


def bits(x, names):
    return '|'.join(n for k, n in enumerate(names) if x >> k & 1)


def read(path):
    data = open(path, 'rb').read()
    head = end = None
    rows, times, ctx, bad = [], [], b'', 0
    i = 0
    while i + 2 <= len(data):
        (n,) = struct.unpack_from('<H', data, i)
        p = data[i + 2:i + 2 + n]
        i += 2 + n
        if len(p) < n:
            break
        k = p[:1]
        if k == b'R':
            if len(p) == ROW.size:
                rows.append(ROW.unpack(p)[1:])
            else:
                bad += 1
        elif k == b't':
            times.append((len(rows), struct.unpack('<d', p[1:9])[0]))
        elif k == b'x':
            ctx = p[1:]
        elif k == b'H':
            head = (p[1], p[2])
        elif k == b'E':
            end = (p[1],) + struct.unpack('<II', p[2:10])
    return head, end, rows, times, ctx, bad


def p_parts(path):
    """Кадр P (формат 2): (частей пришло, частей всего) — для повтора на компе нужны все."""
    data, i, got, all_ = open(path, 'rb').read(), 0, 0, 0
    while i + 2 <= len(data):
        (n,) = struct.unpack_from('<H', data, i)
        if data[i + 2:i + 3] == b'P' and n >= 3:
            got, all_ = got + 1, data[i + 4]
        i += 2 + n
    return got, all_


def summary(path, head, end, rows, times, ctx, bad):
    print(f'== {os.path.basename(path)}')
    last = [l for l in ctx.decode('utf-8', 'replace').splitlines() if l.startswith(('GAS', 'HOLD', 'RAMP'))]
    if last:
        print('  ' + last[-1][:200])
    print(f'  режим: {MODE.get(head[1], head[1]) if head else "нет кадра H"} (формат {head[0] if head else "?"});'
          f' конец: {WHY.get(end[0], end[0]) + f", плата: строк {end[1]}, потеряно {end[2]}" if end else "нет кадра E"}')
    got, all_ = p_parts(path)
    if head and head[0] >= 2:
        print(f'  кадр P (повтор на компе): частей {got} из {all_}' + ('' if got == all_ and got else ' — ПОВТОРИТЬ НЕЛЬЗЯ'))
    if not rows:
        print('  строк нет')
        return
    gaps = sum(max(0, rows[k][0] - rows[k - 1][0] - 1) for k in range(1, len(rows)))
    back = sum(1 for k in range(1, len(rows)) if rows[k][0] <= rows[k - 1][0])
    lost = sum(r[1] for r in rows)
    rate = ''
    if len(times) >= 2 and times[-1][1] > times[0][1]:
        rate = f', {(times[-1][0] - times[0][0]) / (times[-1][1] - times[0][1]):.1f} строк/с по часам компа'
    print(f'  строк {len(rows)} (такты {rows[0][0]}..{rows[-1][0]}); пропусков {gaps}, по счётчику платы {lost}'
          f'{" — СХОДИТСЯ" if gaps == lost else " — НЕ СХОДИТСЯ"}; назад {back}; битых строк {bad}{rate}')
    a, v = [r[I['adc_us']] for r in rows], [r[I['v3_us']] for r in rows]
    tot = [x + y for x, y in zip(a, v)]
    print(f'  такт: АЦП макс {max(a)} мкс, v3 макс {max(v)} мкс, АЦП+v3 макс {max(tot)} мкс, дольше 1000 мкс: {sum(t > 1000 for t in tot)}')
    cnt = {}
    for r in rows:
        for k, n in enumerate(EV):
            if r[I['ev']] >> k & 1:
                cnt[n] = cnt.get(n, 0) + 1
    print('  события: ' + ', '.join(f'{n} {c}' for n, c in sorted(cnt.items(), key=lambda x: -x[1])))


def to_csv(path, rows):
    out = path[:-4] + '.csv'
    with open(out, 'w') as f:
        f.write(','.join(COLS) + '\n')
        for r in rows:
            f.write(','.join([str(x) for x in r[:8]] + [f'{x:.3f}' for x in r[8:24]] + [bits(r[24], FL), bits(r[25], EV)]) + '\n')
    print(f'  CSV: {out}')


def episodes(rows):
    """Висит у точки дальше 0.3 % дольше 100 мс (рука почти стоит, точка не менялась): события за 300 мс до и до конца."""
    k, n = 300, len(rows)
    found = 0
    while k < n:
        r = rows[k]
        e = r[I['th']] - r[I['to']]
        steady = abs(r[I['t']] - rows[k - 200][I['t']]) < 0.6 and abs(r[I['to']] - rows[k - 1][I['to']]) < 0.01
        if abs(e) > 0.3 and steady:
            s = k
            while k < n and abs(rows[k][I['th']] - rows[k][I['to']]) > 0.3 and abs(rows[k][I['to']] - rows[k - 1][I['to']]) < 0.01:
                k += 1
            if k - s >= 100:
                found += 1
                end = min(k, n - 1)
                print(f'\n-- {rows[s][0]} мс: точка {rows[s][I["to"]]:.2f}, рука {rows[s][I["t"]]:.2f}, {"выше" if e > 0 else "ниже"} на {abs(e):.2f} %, '
                      f'{k - s} мс; конец: точка {rows[end][I["to"]] - rows[end - 1][I["to"]]:+.2f}, рука за эпизод {rows[end][I["t"]] - rows[s][I["t"]]:+.2f}')
                for q in range(max(0, s - 300), min(n, k + 200)):
                    if rows[q][I['ev']]:
                        print(f'   {rows[q][0] - rows[s][0]:+5d} мс  {bits(rows[q][I["ev"]], EV):<28} u {rows[q][I["u"]]:+.2f} '
                              f'(ff {rows[q][I["uff"]]:+.2f} fb {rows[q][I["ufb"]]:+.2f} fin {rows[q][I["fin"]]:+.2f}) '
                              f'θ−to {rows[q][I["th"]] - rows[q][I["to"]]:+.2f}  [{bits(rows[q][I["fl"]], FL)}]')
        k += 1
    print(f'\nэпизодов: {found}')


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('-')]
    files = args or sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'logs', 'potok', '*.bin')))[-1:]
    for p in files:
        head, end, rows, times, ctx, bad = read(p)
        summary(p, head, end, rows, times, ctx, bad)
        if rows:
            to_csv(p, rows)
            if '-e' in sys.argv:
                episodes(rows)
