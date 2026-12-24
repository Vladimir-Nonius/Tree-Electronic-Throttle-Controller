# Сверка калибровки ходом с платой: те же числа другим путём (numpy, двойная точность) из потока 1 мс. Плата сама себя не проверяет.
# Запуск: kicad-py tools/sverka_hody.py [файлы.bin]   без файлов — последние «ходы калибровки»; можно дать и записи рукой.
# Паспорт (пружина и трение) — последний «# ПАСПОРТ» журнала перед этой записью не ищем: берём последний, файлы — от него же.
import glob, os, re, sys
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H); sys.dont_write_bytecode = True
import potok
I, W, Q0, UZ = potok.I, 14, 3, np.array([4, 30, 60, 93.0])


def pasport():
    t = open(H + '/brk.log', 'rb').read().decode('utf8', 'replace'); p = t[t.rindex('# ПАСПОРТ:'):]
    a = lambda n: np.array([float(x) for x in re.search(n + r': \[([^\]]*)\]', p).group(1).split(',')])
    g = lambda n: float(re.search(r'\b' + n + r': (-?[\d.e-]+)', p).group(1))
    f = a('fric_open'); return a('hold_open'), np.where(f >= 0, f, g('fric')), g('lh'), (g('j'), g('d') + g('dm'), 1.0, g('dead_ms'))


def okno():
    k = np.arange(-W, W + 1); z = k / (W + 1.0); q = 1 - z * z
    a, b, c = q**4, z * q**3, q * q * (7 * z * z - 1); c = c - c.mean()
    return a / a.sum(), b / (b * k).sum() * 1e3, c / (0.5 * c * k * k).sum() * 1e6


def sv(x, k):
    return np.convolve(x, k[::-1], 'same')


def stroki(th, u, pp, vb=13.2):
    hold, fr, lh, _ = pp; k0, k1, k2 = okno(); n = len(th)
    ud = np.r_[np.zeros(Q0), u[:-Q0]]; x, v, a = sv(th, k0), sv(th, k1), sv(th, k2)
    y = sv(ud - np.where(th >= lh, np.interp(th, np.arange(41) * 2.5, hold), 0), k0)
    f = sv(fr[np.clip((th / 2.5 + 0.5).astype(int), 0, 40)], k0) * np.sign(v)
    vs = sv(th, np.arange(-4, 5) / 60.0) * 1e3; mv = np.where(np.abs(vs) > 60, np.sign(vs), 0); L = np.zeros(n, int)
    for s in (1, -1):
        z = (mv == s).astype(int); c = np.cumsum(z); L = np.maximum(L, c - np.maximum.accumulate(np.where(z == 0, c, 0)))
    ok = np.zeros(n, bool); ok[np.where(L >= 2 * W + 1)[0] - W] = True
    um = np.maximum.reduce([np.roll(np.abs(ud), j) for j in range(-W, W + 1)])
    ok &= (um <= 0.68 * vb) & (x >= UZ[0]) & (x <= UZ[-1]); ok[:60] = False; ok[-40:] = False
    B = np.array([np.interp(x, UZ, np.eye(4)[i]) for i in range(4)]).T
    return np.c_[a * 1e-5, v * 1e-3, f, sv(ud, k1) * 1e-3, B][ok], y[ok]


def main():
    F = sys.argv[1:]
    if not F:
        F = [f for f in sorted(glob.glob(H + '/../logs/potok/*.bin'))[-30:] if (potok.read(f)[0] or (0, 0))[1] == 14]
        if not F:
            sys.exit('ходов калибровки в logs/potok нет')
    pp = pasport(); j, c, k, q = pp[3]; b0 = np.array([j * 1e5, c * 1e3, k, q - Q0, 0, 0, 0, 0])
    print('старое знакомство: J %.2f  c %.2f  задержка %.2f  вместе %.2f' % (j * 1e5, c * 1e3, q, (j + c * q * 1e-3) * 1e5))
    for f in F:
        A = np.array(potok.read(f)[2], float); X, Y = stroki(A[:, I['th']], A[:, I['u']], pp)
        b = np.linalg.lstsq(X, Y, rcond=None)[0]; e = lambda b: np.sqrt(((Y - X @ b) ** 2).mean()); qq = Q0 + b[3]
        print('%s: J %.2f  c %.2f  задержка %.2f  вместе %.2f  трение x%.3f  пружина %s В | подача врёт: было %.3f, стало %.3f В | строк %d, тактов %d' % (
            os.path.basename(f)[:-4], b[0], b[1], qq, b[0] + b[1] * qq * 0.1, b[2], ' '.join('%+.2f' % x for x in b[4:]), e(b0), e(b), len(Y), len(A)))


main()
