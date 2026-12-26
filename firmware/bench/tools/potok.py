# Запись 1 мс (docs/potok.md): logs/potok/*.bin от broker.py -> сводка и CSV рядом.
# Запуск: python3 -I tools/potok.py [файлы.bin]     без файлов последний.
# Сводка проверяет саму запись: номера тактов подряд, пропуски сходятся со счётчиком платы, 1000 строк в секунду по часам компьютера.
import glob, os, struct, sys

ROW = struct.Struct('<cIHHHHIII16fII')  # 97 байт: tetc_core::zapis::Stroka
COLS = ['t_ms', 'lost', 'adc_us', 'reg_us', 'aps2', 'aps', 'r1', 'r2', 't', 'to', 'r', 'x', 'v', 'th', 'th2', 'ta', 'om',
        'u', 'uff', 'ufb', 'fin', 'cog', 'sfr', 'm', 'fl', 'ev']
I = {c: k for k, c in enumerate(COLS)}
# имена битов: tetc_core::zapis::{ev, fl}; остальные биты бывают только в записях до v0.1
EV = {11: 'СТУКНУЛ', 18: 'НЕ ИДЁТ', 25: 'ОТКАЗ'}
FL = {0: 'стоим', 1: 'едем', 7: 'стук', 9: 'жмём вверх', 10: 'жмём вниз', 14: 'на упоре', 18: 'предел вольт'}
MODE = {11: 'рука', 12: 'ступеньки', 13: 'плавно', 14: 'ходы калибровки', 15: 'калибровка', 16: 'запись руки'}
WHY = {0: 'готово', 1: 'кнопка KEY', 2: 'клавиатура', 3: 'ручка', 4: 'отказ'}


def kadry(path):
    data, i = open(path, 'rb').read(), 0
    while i + 2 <= len(data):
        (n,) = struct.unpack_from('<H', data, i)
        p = data[i + 2:i + 2 + n]
        i += 2 + n
        if len(p) == n:
            yield p


def bits(x, names):
    return '|'.join(n for k, n in names.items() if x >> k & 1)


def read(path):
    """-> (версия, режим), (чем кончилось, строк, потеряно), строки, время компьютера, слова платы до прогона, битых строк"""
    head = end = None
    rows, times, ctx, bad = [], [], b'', 0
    for p in kadry(path):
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


def pasport(path, konec=False):
    """Паспорт, с которым ехали (`konec`: который нашла калибровка), и борт. Порядок слов: tetc_core::pasport."""
    w, byli = b'', False
    for p in kadry(path):
        byli |= p[:1] == b'R'
        if p[:1] == b'P' and byli == konec:
            w += p[3:]
    if len(w) < 4 * 139:
        return None
    f = struct.unpack('<%df' % (len(w) // 4), w)
    return dict(vbat=f[1], upory=f[2:6], lh=f[6], hold_open=f[7:48], fric=f[48], fric_open=f[49:90], j=f[90], d=f[91], dm=f[92], dead_ms=f[93])


def summary(path, head, end, rows, times, ctx, bad):
    print(f'== {os.path.basename(path)}')
    last = [l for l in ctx.decode('utf-8', 'replace').splitlines() if 'ПРОГОН' in l]
    if last:
        print('  ' + last[-1][:200])
    print(f'  {MODE.get(head[1], f"режим {head[1]}") if head else "начала нет"}; конец: '
          + (WHY.get(end[0], str(end[0])) + f', плата послала {end[1]} строк, потеряла {end[2]}' if end else 'оборвана'))
    if not rows:
        print('  строк нет')
        return
    gaps = sum(max(0, b[0] - a[0] - 1) for a, b in zip(rows, rows[1:]))
    lost = sum(r[1] for r in rows)
    rate = ''
    if len(times) >= 2 and times[-1][1] > times[0][1]:
        rate = f', {(times[-1][0] - times[0][0]) / (times[-1][1] - times[0][1]):.1f} строк/с по часам компьютера'
    print(f'  строк {len(rows)}, пропусков {gaps}, по счётчику платы {lost}{"" if gaps == lost else " НЕ СХОДИТСЯ"}, битых {bad}{rate}')
    a, v = [r[I['adc_us']] for r in rows], [r[I['reg_us']] for r in rows]
    print(f'  такт: замер до {max(a)} мкс, счёт до {max(v)}, вместе до {max(x + y for x, y in zip(a, v))} из 1000')
    print('  события: ' + (', '.join(f'{n} {c}' for k, n in EV.items() if (c := sum(r[I['ev']] >> k & 1 for r in rows))) or 'нет'))


def to_csv(path, rows):
    out = path[:-4] + '.csv'
    with open(out, 'w') as f:
        f.write(','.join(COLS) + '\n')
        for r in rows:
            f.write(','.join([str(x) for x in r[:8]] + [f'{x:.3f}' for x in r[8:24]] + [bits(r[24], FL), bits(r[25], EV)]) + '\n')
    print(f'  CSV: {out}')


if __name__ == '__main__':
    files = sys.argv[1:] or sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'logs', 'potok', '*.bin')))[-1:]
    for p in files:
        head, end, rows, times, ctx, bad = read(p)
        summary(p, head, end, rows, times, ctx, bad)
        if rows:
            to_csv(p, rows)
