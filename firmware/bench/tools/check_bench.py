#!/usr/bin/env python3
# coding: utf-8
"""Проверка связи без стенда: программа на ноутбуке и виртуальный стенд, а кабель между ними портят (docs/communication.ru.md).

    python3 -I firmware/bench/tools/check_bench.py

Виртуальный стенд это настоящая программа контроллера с моделью заслонки: firmware/core/src/safety/model_tests/virtual_bench.rs.
Идёт около 25 с. Код 0: всё как обещает глава.
"""
import glob, json, os, pty, random, select, signal, subprocess, sys, tempfile, threading, time, tty

HERE = os.path.dirname(os.path.abspath(__file__))
CORE = os.path.join(HERE, '..', '..', 'core')


class Cable:
    """Провод между портом стенда и портом ноутбука. Кто не читает, того он ждёт, как и USB."""

    def __init__(self, link):
        self.link = link
        self.board, self.board_end = pty.openpty()
        tty.setraw(self.board_end)
        self.laptop = None
        self.garbage = {}  # откуда -> в среднем один испорченный байт на столько
        self.lock = threading.Lock()
        self.plug()
        threading.Thread(target=self.carry, daemon=True).start()

    def plug(self):
        with self.lock:
            self.laptop, self.laptop_end = pty.openpty()
            tty.setraw(self.laptop_end)
            os.set_blocking(self.laptop, False)
            os.symlink(os.ttyname(self.laptop_end), self.link)

    def unplug(self):
        with self.lock:
            os.unlink(self.link)
            os.close(self.laptop_end)
            os.close(self.laptop)
            self.laptop = None

    def spoil(self, chunk, source):
        every = self.garbage.get(source)
        return bytes(random.randrange(256) if every and random.randrange(every) == 0 else byte for byte in chunk) if every else chunk

    def carry(self):
        waiting = b''
        while True:
            with self.lock:
                if self.laptop is None:
                    waiting = b''
                    select.select([self.board], [], [], 0.001)[0] and os.read(self.board, 4096)  # провод в воздухе
                    continue
                ends = [self.laptop] + ([] if waiting else [self.board])
                ready = select.select(ends, [self.laptop] if waiting else [], [], 0.002)
                if self.laptop in ready[0]:
                    try:
                        os.write(self.board, self.spoil(os.read(self.laptop, 4096), 'laptop'))
                    except OSError:
                        pass  # программа на ноутбуке закрыта
                if self.board in ready[0]:
                    waiting = self.spoil(os.read(self.board, 4096), 'board')
                if waiting:
                    try:
                        waiting = waiting[os.write(self.laptop, waiting):]
                    except OSError:
                        pass


class Rig:
    """Виртуальный стенд, ноутбук и человек."""
    started = []  # всё, что запустили: проверка могла упасть посередине

    def __init__(self, binary, folder, **environment):
        self.folder, self.binary = folder, binary
        self.cable = Cable(os.path.join(folder, 'port'))
        os.mkfifo(os.path.join(folder, 'hands'))
        environment |= {'TETC_PORT': os.ttyname(self.cable.board_end), 'TETC_HANDS': os.path.join(folder, 'hands'), 'TETC_TRACE': os.path.join(folder, 'trace')}
        self.board = subprocess.Popen([binary, '--ignored', '--exact', 'safety::model_tests::virtual_bench::virtual_bench', '--nocapture'],
                                      env=environment, stdout=subprocess.DEVNULL, stderr=open(os.path.join(folder, 'board.txt'), 'w'))
        self.started.append(self.board)
        self.hands = open(os.path.join(folder, 'hands'), 'w', buffering=1)
        self.lines, self.seen = [], 0
        self.start_laptop()

    def start_laptop(self):
        self.laptop = subprocess.Popen([sys.executable, '-I', os.path.join(HERE, 'bench.py'), self.cable.link, os.path.join(self.folder, 'logs')],
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.started.append(self.laptop)
        threading.Thread(target=lambda out: self.lines.extend(iter(out.readline, '')), args=[self.laptop.stdout], daemon=True).start()

    def type(self, line):
        self.laptop.stdin.write(line + '\n')

    def do(self, action):
        self.hands.write(action + '\n')

    def wait(self, text, seconds=3.0):
        """Дождаться новых слов программы. Возвращает строку, в которой они стоят."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            while self.seen < len(self.lines):
                self.seen += 1
                if text in self.lines[self.seen - 1]:
                    return self.lines[self.seen - 1]
            if self.board.poll() is not None:
                break
            time.sleep(0.01)
        raise AssertionError(f'не дождались «{text}». Последнее:\n' + ''.join(self.lines[-15:]) + open(os.path.join(self.folder, 'board.txt')).read()[-2000:])

    def trace(self, since=0, tail=600_000):
        """Что было на самом деле: мс, режим, включён ли мост, задание, положение. Читает только конец, `tail` байт."""
        with open(os.path.join(self.folder, 'trace'), 'rb') as file:
            file.seek(max(0, os.path.getsize(file.name) - tail))
            rows = [line.split() for line in file.read().decode().split('\n')[1:-1]]
        return [(int(ms), mode, on == '1', float(setpoint), float(throttle)) for ms, mode, on, setpoint, throttle in rows if int(ms) >= since]

    def last(self):
        return self.trace(tail=300)[-1]

    def now(self):
        return self.last()[0]

    def ready(self):
        self.wait('режим: штатный режим')
        time.sleep(0.2)  # после стартовой проверки тяга возвращается, когда ручка побыла отпущенной grip_release_time_ms

    def moving(self, place):
        self.type(f'go {place}')
        end = time.monotonic() + 2
        while abs(self.last()[4] - place) > 1:
            assert time.monotonic() < end, f'заслонка не пришла на {place} %:\n' + ''.join(self.lines[-10:])
            time.sleep(0.02)
        time.sleep(0.3)

    def closed_after(self, since, limit_ms):
        """Через сколько мс после `since` заслонка закрыта. Дальше она не открывалась."""
        time.sleep(1.5)
        rows = self.trace(since)
        last_open = max((ms for ms, _, _, _, throttle in rows if throttle > 1.5), default=since)
        assert last_open - since <= limit_ms, f'заслонка закрылась только через {last_open - since} мс'
        assert rows[-1][0] - last_open > 700, 'заслонка снова открылась'
        return last_open - since

    def end(self):
        self.do('off')
        self.laptop.terminate()
        self.laptop.wait(5)
        self.board.wait(5)
        assert 'Traceback' not in ''.join(self.lines), ''.join(self.lines)


def broken_link(binary, folder, report):
    """Завис ноутбук, отключили кабель, закрыли программу, помехи, «стоп»."""
    rig = Rig(binary, folder)
    rig.wait('программа контроллера')
    rig.do('key')
    rig.ready()

    rig.moving(60)
    since = rig.now()
    rig.laptop.send_signal(signal.SIGSTOP)
    report(f'ноутбук завис: заслонка закрыта через {rig.closed_after(since, 450)} мс')
    rig.laptop.send_signal(signal.SIGCONT)
    rig.wait('ДВИЖЕНИЕ ПРЕРВАНО')
    rig.wait('компьютер подключён, но не принимает данные')
    rig.wait('больше не действуют коды: 72')
    report('ноутбук ожил: движение само не возобновилось, код 72 записан и снят')

    rig.moving(60)
    since = rig.now()
    rig.cable.unplug()
    report(f'кабель отключили: заслонка закрыта через {rig.closed_after(since, 450)} мс')
    rig.wait('контроллер отключён')
    rig.cable.plug()
    rig.wait('программа контроллера')
    rig.ready()

    rig.moving(60)
    since = rig.now()
    rig.laptop.kill()
    report(f'программу закрыли: заслонка закрыта через {rig.closed_after(since, 450)} мс')
    rig.start_laptop()
    rig.wait('программа контроллера')
    rig.ready()

    rig.moving(60)
    since = rig.now()
    rig.type('')
    rig.wait('режим: отключено')
    time.sleep(0.05)
    off = next(ms for ms, mode, on, _, _ in rig.trace(since) if mode == 'Off' and not on)
    report(f'«стоп» с ноутбука: мост отключён через {off - since} мс вместе с задержкой этой проверки')
    rig.type('go 30')
    rig.wait('контроллер не начал движение')
    rig.type('cal')
    rig.wait('контроллер не начал: калибровка заслонки')
    since = rig.now()
    rig.do('key')
    rig.ready()
    rig.moving(30)
    rig.do('key')
    rig.wait('режим: отключено')
    time.sleep(1)
    assert all(mode == 'Off' for _, mode, *_ in rig.trace(rig.now() - 500))
    report('после «стоп» ноутбук ничего не начал, пока человек не нажал KEY')

    rig.do('key')
    rig.ready()
    since = rig.now()
    rig.cable.garbage = {'laptop': 400, 'board': 4000}
    for _ in range(6):
        rig.type('hold 20 50')
        time.sleep(1)
    rig.cable.garbage = {}
    rows = rig.trace(since)
    wrong = [row for row in rows if row[3] > 0.5 and row[3] not in (20.0, 50.0)]  # меньше 0,5 % это шум отпущенной ручки
    assert not wrong and {row[1] for row in rows} <= {'Normal'}, wrong[:3]
    assert any(row[3] == 20.0 for row in rows), 'помехи не пропустили ни одного движения, проверка сломана'
    report('помехи в кабеле: заслонка получала только верные положения')
    rig.closed_after(rig.now(), 450)

    since = rig.now()
    rig.type('freeze')
    rig.wait('код 61')
    assert {row[1] for row in rig.trace(since)} == {'Normal'}
    report('программа контроллера остановилась: watchdog сбросил процессор, езда продолжается')

    rig.type('log')
    line = rig.wait('в журнале неисправностей контроллера записей')
    assert int(line.split()[-1]) >= 1, line
    rig.end()
    files = sorted(glob.glob(folder + '/logs/*.tetc'))
    answer = subprocess.run([sys.executable, '-I', os.path.join(HERE, 'record.py'), *files], capture_output=True, text=True)
    assert answer.returncode == 0, answer.stdout + answer.stderr
    report(f'записей {len(files)}, все читаются')


def calibration(binary, folder, report):
    """Новая плата глазами человека: обе калибровки, отказ, «сохранена», езда, повтор записи."""
    rig = Rig(binary, folder, TETC_BLANK='1', TETC_SPEED='3')
    rig.wait('программа контроллера')
    rig.do('key')
    rig.wait('код 51')
    rig.type('grip')
    rig.wait('шаг 4', 15)
    rig.wait('калибровка ручки газа принята', 10)
    rig.wait('КАЛИБРОВКА СОХРАНЕНА')
    rig.do('jam')
    rig.type('cal')
    rig.wait('НЕ ПРИНЯТА: заслонка не сдвинулась', 10)
    rig.do('free')
    rig.type('cal')
    rig.wait('калибровка заслонки принята', 60)
    rig.wait('инерция')
    rig.wait('КАЛИБРОВКА СОХРАНЕНА')
    report('обе калибровки и отказ видны словами, «сохранена» пришла')
    rig.do('key')
    rig.ready()
    rig.type('ramp 10 70')
    rig.wait('движение закончено', 12)
    rig.end()
    last = sorted(glob.glob(folder + '/logs/*.tetc'))[-1]
    answer = subprocess.run(['cargo', 'run', '-q', '--release', '--locked', '--example', 'replay', '--', last], cwd=CORE, capture_output=True, text=True)
    assert answer.returncode == 0, answer.stderr
    report(f'повтор записи: {answer.stderr.strip()}')


def build():
    """Проверки ядра вместе с виртуальным стендом: путь к собранному файлу."""
    command = ['cargo', 'test', '--release', '--locked', '--lib', '--no-run', '--message-format=json']
    lines = subprocess.run(command, cwd=CORE, check=True, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True).stdout.splitlines()
    subprocess.run(['cargo', 'build', '-q', '--release', '--locked', '--example', 'replay'], cwd=CORE, check=True)
    return next(message['executable'] for message in map(json.loads, lines) if message.get('executable'))


if __name__ == '__main__':
    if len(sys.argv) > 1:
        print(__doc__)
        sys.exit()
    binary, failures = build(), []
    with tempfile.TemporaryDirectory() as folder:
        def run(scenario):
            place = os.path.join(folder, scenario.__name__)
            os.mkdir(place)
            try:
                scenario(binary, place, lambda text: print('да  ', text, flush=True))
            except (AssertionError, StopIteration, OSError, subprocess.SubprocessError) as failure:
                failures.append(scenario.__name__)
                print(f'НЕТ  {scenario.__doc__}\n{failure!r}', flush=True)
        threads = [threading.Thread(target=run, args=[scenario]) for scenario in (broken_link, calibration)]
        [thread.start() for thread in threads]
        [thread.join() for thread in threads]
        [process.kill() for process in Rig.started if process.poll() is None]
    sys.exit(1 if failures else 0)
