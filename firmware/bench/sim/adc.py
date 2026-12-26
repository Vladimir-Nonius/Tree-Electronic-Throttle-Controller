# coding: utf-8
# Подставной АЦП: на каждом такте прогона показывает прошивке коды из живой записи; между прогонами заслонка лежит, ручка отпущена.
# Слово по смещению 0x300 пишет крючок на `zapis::slova`: прогон начался (или калибровка кончилась и шлёт паспорт).
if request.IsInit:
    import struct
    progony = []
    for f in @@files:
        d = open(f, 'rb').read()
        progony.append([struct.unpack_from('<4H', d, i) for i in range(0, len(d), 12)])
    pokoy = (17876, 5933, 6640, 13280)
    m, sch = {}, {1: 0, 2: 0, 3: 0, 5: 0}
    nomer, stroka, idet = -1, 0, False
elif request.IsWrite:
    m[request.Offset] = request.Value
    if request.Offset == 0x300:
        if idet and nomer < len(progony) - 1 and stroka >= len(progony[nomer]):
            idet = False
        else:
            nomer, stroka, idet, sch = nomer + 1, 0, True, {1: 0, 2: 0, 3: 0, 5: 0}
elif request.IsRead:
    o = request.Offset
    if o == 0x4C:
        k = m.get(0x34, 0) & 31
        if k in sch:
            r = progony[nomer][min(stroka, len(progony[nomer]) - 1)] if idet and nomer < len(progony) else pokoy
            # 16 отсчётов заслонки в сумме дают код; 4 отсчёта ручки дают четверть кода
            c, n = {1: (r[0], 16), 2: (r[1], 16), 3: (r[2] // 4, 4), 5: (r[3] // 4, 4)}[k]
            i = sch[k]
            sch[k] = (i + 1) % n
            request.Value = c // n + (1 if i < c % n else 0)
            if k == 2 and i == 15:
                stroka += 1
        else:
            request.Value = 2000
    else:
        request.Value = 0x12 if o == 0 else m.get(o, 0)
