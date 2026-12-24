# График для людей: рука и заслонка. Сверху несколько секунд газа, снизу один ход под лупой с задержкой.
# Запуск: kicad-py tools/grafik.py запись.bin куда.png ru|en [с какой секунды] [сколько]
import os, sys
import cairo, numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H); sys.dont_write_bytecode = True
import potok
f, out, yaz = sys.argv[1:4]; t0 = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0; dl = float(sys.argv[5]) if len(sys.argv) > 5 else 6.0
A = np.array(potok.read(f)[2], float); I = potok.I; T, TH = A[:, I['t']], A[:, I['th']]; a = int(t0 * 1000); n = int(dl * 1000); t, th = T[a:a + n], TH[a:a + n]
sm = np.convolve(np.pad(t, (4, 4), 'edge'), np.ones(9) / 9, 'valid'); v = np.gradient(np.convolve(np.pad(t, (12, 12), 'edge'), np.ones(25) / 25, 'valid')) * 1e3
# ход под лупу: большой, но не быстрее мотора
hod = [k for k in range(200, n - 400) if abs(v[k]) == np.abs(v[max(0, k - 150):k + 150]).max() and 450 < abs(v[k]) < 1000 and abs(t[k + 150] - t[k - 150]) > 40]
c = max(hod, key=lambda k: abs(t[k + 150] - t[k - 150])); z0, z1 = c - 130, c + 170; mid = (t[c - 150] + t[c + 150]) / 2; sg = np.sign(v[c])
kr = lambda y: next(k + (mid - y[k]) / (y[k + 1] - y[k]) for k in range(c - 150, c + 200) if (y[k] - mid) * sg <= 0 < (y[k + 1] - mid) * sg)
k1, k2 = kr(sm), kr(np.convolve(np.pad(th, (2, 2), 'edge'), np.ones(5) / 5, 'valid')); zad = k2 - k1
L = {'ru': ('Рука крутит ручку, заслонка идёт за ней', 'Стенд TETC: STM32F411, мост TA6586, заслонка KTM 690. Запись каждую миллисекунду, %s', 'ручка', 'заслонка', 'открытие, %', 'секунды', 'миллисекунды', 'Тот же газ под лупой: заслонка позади руки на %d мс'),
     'en': ('A hand turns the grip, the throttle follows', 'TETC bench: STM32F411, TA6586 toy bridge, KTM 690 throttle body. Logged every millisecond, %s', 'grip', 'throttle', 'opening, %', 'seconds', 'milliseconds', 'The same ride up close: the throttle is %d ms behind the hand')}[yaz]
S = 2; W, HH = 1200, 800; sf = cairo.ImageSurface(cairo.FORMAT_RGB24, W * S, HH * S); g = cairo.Context(sf); g.scale(S, S)
hexx = lambda h: tuple(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)); INK, INK2, SET, FON = '#191919', '#666666', '#e6e6e6', '#ffffff'; RUCHKA, ZASL = '#f47230', '#257de0'
g.set_source_rgb(*hexx(FON)); g.paint()


def txt(x, y, s, z=16, col=INK, an=0, b=False):
    g.select_font_face('Noto Sans', cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD if b else cairo.FONT_WEIGHT_NORMAL); g.set_font_size(z); w = g.text_extents(s)[4]
    g.set_source_rgb(*hexx(col)); g.move_to(x - w * an, y); g.show_text(s); return w


def lin(P, col, w=2.0):
    g.set_source_rgb(*hexx(col)); g.set_line_width(w); g.set_line_join(cairo.LINE_JOIN_ROUND); g.set_line_cap(cairo.LINE_CAP_ROUND)
    for i, (x, y) in enumerate(P):
        (g.line_to if i else g.move_to)(x, y)
    g.stroke()


def pole(x0, y0, w, h, i0, i1, tik, podpis, shag, imya):
    X = lambda k: x0 + (k - i0) / (i1 - i0) * w; Y = lambda q: y0 + h - q / 100 * h
    for q in (0, 25, 50, 75, 100):
        lin([(x0, Y(q)), (x0 + w, Y(q))], SET, 1); txt(x0 - 10, Y(q) + 5, str(q), 14, INK2, 1)
    for k in tik:
        txt(X(k), y0 + h + 22, podpis(k), 14, INK2, .5)
    txt(x0 + w, y0 + h + 42, imya, 14, INK2, 1)
    for y, col in ((sm, RUCHKA), (th, ZASL)):
        lin([(X(k), Y(y[k])) for k in range(i0, i1, shag)], col)
    return X, Y


txt(70, 42, L[0], 26, INK, 0, True); txt(70, 68, L[1] % '.'.join(os.path.basename(f)[:10].split('-')[::-1]), 15, INK2)
x = 70
for nm, col in ((L[2], RUCHKA), (L[3], ZASL)):
    lin([(x, 95), (x + 26, 95)], col, 3); x += 34 + txt(x + 34, 100, nm, 16) + 26
txt(W - 30, 100, L[4], 14, INK2, 1)
pole(70, 120, W - 100, 270, 0, n - 1, range(0, n, 1000), lambda k: str(k // 1000), 2, L[5])
txt(70, 478, L[7] % round(zad), 19, INK, 0, True)
X, Y = pole(70, 500, W - 100, 230, z0, z1, range(z0, z1 + 1, 50), lambda k: str(k - z0), 1, L[6])
y = Y(mid); lin([(X(k1), y), (X(k2), y)], INK, 1.5)
for q in (k1, k2):
    lin([(X(q), y - 6), (X(q), y + 6)], INK, 1.5)
txt(X(max(k1, k2)) + 12, y + (18 if sg > 0 else -8), '%d %s' % (round(zad), 'мс' if yaz == 'ru' else 'ms'), 17, INK, 0, True)
sf.write_to_png(out); print('%s: ход %.0f -> %.0f %%, до %.0f %%/с, задержка %.1f мс' % (out, t[c - 150], t[c + 150], abs(v[c]), zad))
