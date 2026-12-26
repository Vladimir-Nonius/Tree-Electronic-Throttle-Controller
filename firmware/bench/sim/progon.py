#!/usr/bin/env python3
"""Прошивка стенда целиком, без платы: симулятор Renode показывает ей живую сессию 24.12 (калибровка, ходы, рука).

Скважности на входах моста обязаны быть те же, что велел код на компьютере, а он сверен с живой платой бит в бит. Заодно меряет стек.
Запуск: sim/progon.py [прошивка.elf]. Нужен renode в PATH. Идёт около трёх минут.
"""
import glob, os, re, struct, subprocess, sys, tempfile, time

D = os.path.dirname(os.path.abspath(__file__))
ELF = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else D + '/../target/thumbv7em-none-eabihf/release/tetc-bench'
T = tempfile.mkdtemp(prefix='tetc-sim-')
NM = glob.glob(os.path.expanduser('~/.rustup/toolchains/1.100.1*/lib/rustlib/*/bin/llvm-nm'))[0]
FAYLY = ['1-cal', '2-moves', '8-hand']
VBAT, DOLYA_MAX = 13.2, 0.80


def f32(x):
    return struct.unpack('<f', struct.pack('<f', x))[0]


def skvazhnosti(u, mx):
    """Как `Zhelezo::most`, в той же точности f32."""
    if u != u:
        return 0, 0
    edem = int(f32(f32(mx) * min(f32(abs(u) / f32(VBAT)), f32(DOLYA_MAX))))
    return (mx, mx - edem) if u > 0 else (mx - edem, mx)


subprocess.run(['cargo', 'run', '-q', '--release', '--offline', '--example', 'dlya_simulyatora', '--', T], cwd=D + '/../../core', check=True)
sym = {l.split(None, 2)[2]: int(l.split()[0], 16) for l in subprocess.run([NM, '-C', ELF], capture_output=True, text=True).stdout.splitlines() if re.match('[0-9a-f]{8} ', l)}
nachalo = next(a for n, a in sym.items() if n.startswith('tetc_core::zapis::slova') or n.startswith('<tetc_core::zapis::slova')) & ~1
for f in ('adc.py', 'most.py', 'usb.py', 'plata.repl'):
    s = open(D + '/' + f).read().replace('@@files', repr([f'{T}/{x}.sim' for x in FAYLY])).replace('@@out', T + '/most.txt').replace('@@stek', str(sym['_stack_start'] - 0x20000000))
    open(T + '/' + f, 'w').write(re.sub('@@(\\w+\\.py)', T + r'/\1', s))
nazhat = 'gpioPortA OnGPIO 0 false\nemulation RunFor "0.1"\ngpioPortA OnGPIO 0 true\n'
dl = [os.path.getsize(f'{T}/{x}.sim') // 12 for x in FAYLY]
open(T + '/progon.resc', 'w').write(f'''using sysbus
mach create "stend"
machine LoadPlatformDescription @{T}/plata.repl
cpu PerformanceInMips 96
sysbus LoadELF @{ELF}
cpu AddHook 0x{nachalo:08x} "self.Bus.WriteDoubleWord(0x40012300, 1); self.Bus.WriteDoubleWord(0x40000B00, 1)"
logLevel 3
gpioPortA OnGPIO 0 true
emulation RunFor "0.5"
{nazhat}emulation RunFor "{(dl[0] + dl[1]) / 1000 + 2:.1f}"
{nazhat}emulation RunFor "{dl[2] / 1000 + 1:.1f}"
{nazhat}emulation RunFor "0.2"
sysbus ReadDoubleWord 0x40000BF0
quit
''')
t = time.time()
o = subprocess.run(['nice', '-n', '10', 'renode', '--disable-gui', '--console', '--plain', '-e', f'include @{T}/progon.resc'], capture_output=True, text=True).stdout
open(T + '/renode.log', 'w').write(o)
stek = open(T + '/most.txt.stek', 'rb').read()
print(f'симулятор {time.time() - t:.0f} с; стек доходил до {len(stek) - next(i for i, b in enumerate(stek) if b)} байт из {len(stek)}; журнал {T}')
progony, tek = [], None
for l in open(T + '/most.txt'):
    if l.startswith('progon'):
        tek = []
        progony.append((int(l.split()[1]), tek))
    elif tek is not None:
        tek.append(tuple(map(int, l.split())))
# у калибровок крючок срабатывает и в конце, когда шлют найденный паспорт: такие куски короткие
progony = [p for p in progony if len(p[1]) > 1000]
vse = 0
for x, (mx, p) in zip(FAYLY, progony):
    d = open(f'{T}/{x}.sim', 'rb').read()
    nado = [skvazhnosti(struct.unpack_from('<f', d, i + 8)[0], mx) for i in range(0, len(d), 12)]
    raz = [k for k, (a, b) in enumerate(zip(nado, p)) if a != b]
    print(f'{x:8} тактов {len(nado):6}, прошивка подала {len(p):6}, не тех {len(raz)}' + (f'; первый {raz[0]}: надо {nado[raz[0]]}, подала {p[raz[0]]}' if raz else ''))
    vse += len(raz) + max(0, len(nado) - len(p))
if len(progony) != len(FAYLY):
    print('прогонов', len(progony), 'вместо', len(FAYLY)); vse += 1
print('ТО ЖЕ, ЧТО НА ЖИВОЙ ПЛАТЕ' if vse == 0 else 'РАЗНИЦА')
sys.exit(vse != 0)
