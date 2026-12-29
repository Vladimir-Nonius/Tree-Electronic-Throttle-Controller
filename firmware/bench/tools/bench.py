#!/usr/bin/env python3
# coding: utf-8
"""Стенд на ноутбуке: записывает прогон, говорит словами, передаёт команды (docs/communication.ru.md).

    python3 -I firmware/bench/tools/bench.py [порт [папка для записей]]

Порт находит сама, это последний /dev/ttyACM*. Запись лежит в firmware/bench/logs, каждое включение зажигания начинает новый
файл. Контроллер передаёт только числа. Слова к ним программа берёт из документов: условия неисправностей, причины отказа,
названия шагов.
"""
import glob, os, re, select, signal, struct, sys, termios, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..', '..')
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
from record import Recording, pack, shown

HELP = """KEY на плате: включить зажигание. На ходу и во время калибровки это «стоп»
команды:
  Enter        стоп: мост отключён, зажигание выключено. Дальше заслонка двинется, только когда человек нажмёт KEY
  grip         калибровка ручки газа
  cal          калибровка заслонки, около 40 с, заслонку не трогать
  go A         держать A % хода, пока не придёт другая команда
  hold A B     A 3 с, B 3 с, A 3 с
  ramp A B     от A к B за 3 с и обратно
  hand         запись живой руки 24.12.2026, 35 с
  log          журнал неисправностей контроллера
  freeze       остановить программу контроллера: watchdog обязан его сбросить
  help         эти строки"""
STOP, CALIBRATE_THROTTLE, CALIBRATE_GRIP, EVERYTHING, FAULT_LOG, FREEZE = 1, 2, 3, 4, 5, 6
RESULT_REJECTED = 82  # об этом уже сказал кадр «результат»
AHEAD, BLOCK = 200, 20  # мс: сколько движения держать на плате вперёд и сколько его в одном кадре


# ---------------------------------------------------------------- слова из документов

def capital(text):
    return text[:1].upper() + text[1:]


class Words:
    def __init__(self):
        registry = self.document('variables')
        self.values = {}
        for cells in self.tables(registry):
            names = re.findall(r'`(\w+)`', cells[0])
            values = re.split(r'; | и ', cells[1]) if len(cells) == 4 else []
            self.values.update(zip(names, values if len(values) == len(names) else [cells[1]] * len(names) if len(cells) == 4 else []))
        del self.values['profile_version']  # это не предел: «другой 1» человеку ничего не скажет
        faults = self.document('faults')
        self.faults, self.evidence, condition = {}, {}, ''
        for part in re.split(r'\n## ', faults.split('\n## Что записывают')[0]):
            title = re.sub(r'^\d+\. ', '', part.split('\n')[0]).lower()
            for code, text, *_ in (c for c in self.tables(part) if len(c) == 8 and c[0].isdigit()):
                condition = condition if text == 'то же' else self.with_values(text)
                self.faults[int(code)] = f'{title}: {condition}'
        for codes, measured, limit, detail in (c for c in self.tables(faults.split('\n## Что записывают')[1]) if len(c) == 4):
            self.evidence.update({int(code): (measured, detail) for code in re.findall(r'\d\d', codes)})
        calibration = self.document('calibration')
        self.reasons = {int(c[0]): (c[1], c[3], c[5]) for c in self.tables(calibration) if len(c) == 6 and c[0].isdigit()}
        self.steps = {'калибровка заслонки': dict(re.findall(r'^### Шаг (\d)\. (.+)', calibration, re.M))}
        grip = calibration.split('\n## Калибровка ручки газа')[1].split('\n## ')[0]
        self.steps['калибровка ручки газа'] = {c[0]: c[1] for c in self.tables(grip) if c[0].isdigit()}

    @staticmethod
    def document(name):
        with open(os.path.join(ROOT, 'docs', name + '.ru.md'), encoding='utf-8') as file:
            return file.read()

    @staticmethod
    def tables(text):
        return [[c.strip() for c in line.strip().strip('|').split('|')] for line in text.split('\n') if line.startswith('|')]

    def with_values(self, text):
        """Имя числа заменить его значением."""
        return re.sub(r'`(\w+)`', lambda name: self.values.get(name[1], name[0]), text)

    def fault(self, row):
        code, (measured, detail) = row['code'], self.evidence.get(row['code'], ('нет', ''))
        text = f'код {code}, уровень {row["level"]}. {capital(self.faults.get(code, "такого кода в документах нет"))}'
        if shown(row['measured']):
            text += f'\n          {measured}: {shown(row["measured"])}'
            text += f', предел {shown(row["limit"])}' if shown(row['limit']) else ''
        if row['detail']:
            text += f'\n          {detail or "уточнение"}: {row["detail"]}'
        place = ', '.join(f'{name} {row[key]:.1f} %' for name, key in (('ручка', 'grip_pct'), ('заслонка', 'position_pct')) if shown(row[key]))
        return text + f'\n          {row["time_ms"] / 1000:.3f} с от включения, {place or "положения неизвестны"}, обороты {shown(row["engine_rpm"])}'

    def rejection(self, row):
        text, measured, check = self.reasons.get(row['reason'], (f'причина {row["reason"]}', '', ''))
        return f'{text}. {capital(measured)}: {shown(row["measured"])}, предел {shown(row["limit"])}' + (f'. Проверить: {check}' if check else '')


# ---------------------------------------------------------------- движение

def hold(a, b):
    yield from [a] * 3000 + [b] * 3000 + [a] * 3000


def ramp(a, b):
    yield from [a] * 1000 + [a + (b - a) * ms / 3000 for ms in range(3000)] + [b] * 1000 + [b + (a - b) * ms / 3000 for ms in range(3000)] + [a] * 1000


def go(a):
    while True:
        yield a


def hand():
    """Куда просила рука в эталонной записи прежней программы."""
    with open(os.path.join(ROOT, 'data', 'live-2026-12-24', '8-hand.bin'), 'rb') as file:
        data, at = file.read(), 0
    while at + 2 < len(data):
        size = struct.unpack_from('<H', data, at)[0]
        if data[at + 2:at + 3] == b'R':
            yield struct.unpack_from('<f', data, at + 2 + 25)[0]
        at += 2 + size


class Motion:
    """Положения по одному на цикл. На плате держит запас, и кончается этот запас без нас сам."""

    def __init__(self, positions):
        self.positions = positions
        self.sent = 0
        self.exhausted = False
        self.first_cycle = None
        self.limited_cycles = 0
        self.born = time.monotonic()

    def feed(self, cycle):
        """Кадры, которых не хватает до запаса."""
        played = 0 if self.first_cycle is None else cycle - self.first_cycle + 1
        frames = b''
        while not self.exhausted and self.sent - played <= AHEAD - BLOCK:
            block = [position for _, position in zip(range(BLOCK), self.positions)]
            self.exhausted = len(block) < BLOCK
            if block:
                frames += pack('M', struct.pack(f'<I{len(block)}f', self.sent, *block))
                self.sent += len(block)
        return frames


# ---------------------------------------------------------------- разговор с контроллером

class Bench:
    def __init__(self, port=None, folder=os.path.join(HERE, '..', 'logs')):
        self.port, self.folder, self.fd = port, folder, None
        self.words = Words()
        self.typed = b''
        self.forget()

    def forget(self):
        """Связи нет: всё, что знали о контроллере, больше не верно."""
        self.recording, self.out, self.file, self.head = Recording(), b'', None, []
        self.row = self.motion = None
        self.asked = self.told_codes_at = 0.0
        self.told_codes, self.repeats = set(), {}
        self.accepted = self.unsaved_since = self.expected = None
        self.log_count = self.lost = 0

    @staticmethod
    def say(text):
        print(f'{time.strftime("%H:%M:%S")}  {text}', flush=True)

    # ---- порт

    def connect(self):
        port = self.port or max(glob.glob('/dev/ttyACM*'), default=None)
        if port is None:
            return
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError:
            return
        mode = termios.tcgetattr(fd)
        mode[0] = mode[1] = mode[3] = 0
        mode[2] |= termios.CLOCAL | termios.CREAD
        termios.tcsetattr(fd, termios.TCSANOW, mode)
        self.fd = fd
        self.say(f'порт {port} открыт')

    def disconnect(self):
        self.say('контроллер отключён')
        os.close(self.fd)
        self.fd = None
        self.forget()

    def command(self, number):
        self.out += pack('H', bytes([number]))

    def run(self):
        while True:
            if self.fd is None:
                self.connect()
            readable, writable, _ = select.select([0] + [self.fd] * (self.fd is not None), [self.fd] * bool(self.out), [], 0.05)
            if self.fd in readable:
                try:
                    chunk = os.read(self.fd, 65536)
                except OSError:
                    chunk = b''
                if not chunk:
                    self.disconnect()
                    continue
                for frame in self.recording.feed(chunk):
                    self.take(*frame)
            if self.fd in writable:
                self.out = self.out[os.write(self.fd, self.out):]
            if 0 in readable:
                chunk = os.read(0, 4096)
                if not chunk:
                    return  # ввод закрыт
                *lines, self.typed = (self.typed + chunk).split(b'\n')
                for line in lines:
                    self.obey(line.decode(errors='replace').split())
            if self.fd is not None:
                self.look_around()

    def close(self):
        """Перед выходом всегда «стоп»."""
        if self.fd is not None:
            os.set_blocking(self.fd, True)
            os.write(self.fd, pack('H', bytes([STOP])))
            os.close(self.fd)

    # ---- запись

    def start_file(self):
        os.makedirs(self.folder, exist_ok=True)
        name = os.path.join(self.folder, time.strftime('%Y-%m-%d_%H-%M-%S') + '.tetc')
        if self.file:
            self.file.close()
        self.file = open(name, 'ab')
        self.file.write(b''.join(self.head))
        self.say(f'запись {os.path.relpath(name)}')

    # ---- кадры

    def take(self, sign, row, frame):
        if sign == 'L':
            self.head.append(frame)
            if row is not None:
                self.say(f'программа контроллера {self.recording.program}')
                self.start_file()
            return
        if self.file is None:
            return  # состав ещё не пришёл
        if sign == 'C' and row and row['start_kind']:
            self.say(self.recording.word(row, 'start_kind'))
            self.start_file()
        self.file.write(frame)
        if row is not None:
            {'C': self.cycle, 'F': self.fault, 'S': self.saved_fault, 'R': self.result, 'T': self.throttle_profile, 'G': self.grip_profile}[sign](row)

    def cycle(self, row):
        last, self.row = self.row, row
        self.lost += max(0, row['cycle'] - last['cycle'] - 1) if last else 0
        mode = self.recording.word(row, 'mode')
        if last is None or self.mode_words(row) != self.mode_words(last):
            self.say(f'режим: {self.mode_words(row)}')
        step = row['calibration_status.step']
        if step and (last is None or step != last['calibration_status.step']):
            self.say(f'  шаг {step}: {self.words.steps.get(mode, {}).get(str(step), "")}')
        if self.unsaved_since and row['all_saved']:
            self.say('КАЛИБРОВКА СОХРАНЕНА. Действует со следующего включения зажигания')
            self.unsaved_since = None
        if self.motion:
            moves = row['computer_request_pct'] == row['computer_request_pct']
            if moves and self.motion.first_cycle is None:
                self.motion.first_cycle = row['cycle']
            if moves or self.motion.first_cycle is None:
                self.out += self.motion.feed(row['cycle'])
                self.motion.limited_cycles += moves and row['setpoint_pct'] < row['computer_request_pct'] - 1
                if self.motion.limited_cycles == 300:
                    self.say(f'действует предел: задание {shown(row["setpoint_pct"])} % вместо {shown(row["computer_request_pct"])} %')
            else:
                whole = self.motion.exhausted and row['cycle'] - self.motion.first_cycle == self.motion.sent
                self.say('движение закончено' if whole else 'ДВИЖЕНИЕ ПРЕРВАНО')
                self.motion = None

    def fault(self, row):
        if row['code'] == RESULT_REJECTED:
            return
        if 'действует один цикл' not in self.words.faults.get(row['code'], ''):
            self.told_codes.add(row['code'])
        if row['repeats'] == 1:
            self.say(self.words.fault(row))
        else:
            self.repeats[row['code']] = row['repeats']

    def saved_fault(self, row):
        if row:
            self.log_count += 1
            print(f'  включение {row["ignition_number"]}, повторов {row["repeats"]}: {self.words.fault(row)}', flush=True)
        else:
            self.say(f'в журнале неисправностей контроллера записей: {self.log_count}')
            self.log_count = 0

    def result(self, row):
        name = self.recording.words['mode'][row['mode']]
        if row['reason']:
            self.say(f'{name} НЕ ПРИНЯТА: {self.words.rejection(row)}')
        else:
            self.say(f'{name} принята')
            self.accepted, self.unsaved_since = row['mode'], time.monotonic()

    def throttle_profile(self, row):
        if self.accepted is not None:
            self.accepted = None
            print(f'          инерция {shown(row["inertia"] * 1e5)}·10⁻⁵, ЭДС и вязкое трение {shown((row["back_emf"] + row["viscosity"]) * 1e3)}·10⁻³, '
                  f'задержка мотора {shown(row["motor_delay_ms"])} мс, трение {shown(row["friction_avg_v"])} В,\n'
                  f'          пружина закрывает за {shown(row["spring_closing_time_ms"])} мс, основной датчик {row["throttle_main_sensor"]}', flush=True)

    def grip_profile(self, row):
        if self.accepted is not None:
            self.accepted = None
            ends = [f'{row[f"grip_released_raw_{n}"]}…{row[f"grip_open_raw_{n}"]}' for n in (1, 2)]
            print(f'          датчик 1: {ends[0]}, датчик 2: {ends[1]}, основной {row["grip_main_sensor"]}', flush=True)

    # ---- время

    def look_around(self):
        """То, что происходит не по кадру, а по времени."""
        now = time.monotonic()
        if self.file is None and now - self.asked > 0.5:
            self.asked, self.head = now, []
            self.command(EVERYTHING)
        if self.unsaved_since and now - self.unsaved_since > 2:
            self.say('КАЛИБРОВКА НЕ СОХРАНЕНА: выключить и включить питание, повторить калибровку')
            self.unsaved_since = None
        if self.motion and self.motion.first_cycle is None and now - self.motion.born > 0.5:
            self.say(f'контроллер не начал движение. {self.why_not()}')
            self.motion = None
        if self.expected and now - self.expected[1] > 0.5:
            if self.row and self.recording.word(self.row, 'mode') != self.expected[0]:
                self.say(f'контроллер не начал: {self.expected[0]}. {self.why_not()}')
            self.expected = None
        if self.row and now - self.told_codes_at > 0.5:
            self.file.flush()
            if self.lost:
                self.say(f'потеряно строк записи: {self.lost}')
                self.lost = 0
            self.told_codes_at, gone = now, sorted(self.told_codes.difference(self.row['fault_codes']))
            if gone:
                self.say(f'больше не действуют коды: {", ".join(map(str, gone))}')
                self.told_codes.difference_update(gone)
            for code, repeats in self.repeats.items():
                self.say(f'код {code} повторился, всего раз: {repeats}')
            self.repeats = {}

    def mode_words(self, row):
        """Режим «отключено» бывает и до зажигания, и после калибровки. Человеку нужно знать, нажимать ли KEY."""
        mode = self.recording.word(row, 'mode')
        if mode != 'отключено':
            return mode
        return f'{mode}, зажигание ' + ('включено' if self.recording.word(row, 'ignition_on') == 'да' else 'выключено: нажмите KEY')

    def why_not(self):
        return f'Режим: {self.mode_words(self.row) if self.row else "неизвестен"}'

    # ---- человек

    def obey(self, line):
        name, *numbers = line or ['x']
        try:
            numbers = [float(number.replace(',', '.')) for number in numbers]
        except ValueError:
            name = 'help'
        moves = {('go', 1): go, ('hold', 2): hold, ('ramp', 2): ramp, ('hand', 0): hand}
        if name in ('x', 'stop', 'стоп'):
            self.motion = None
            self.out = b''
            self.command(STOP)
            self.say('СТОП')
        elif self.fd is None or self.row is None:
            self.say('контроллер не отвечает')
        elif (name, len(numbers)) in moves and all(0 <= number <= 95 for number in numbers):
            self.motion = Motion(iter(moves[name, len(numbers)](*numbers)))
            self.out += self.motion.feed(0)
        elif name in ('cal', 'grip') and not numbers:
            self.motion = None
            self.command(CALIBRATE_THROTTLE if name == 'cal' else CALIBRATE_GRIP)
            self.expected = ('калибровка заслонки' if name == 'cal' else 'калибровка ручки газа', time.monotonic())
        elif name == 'log' and not numbers:
            self.command(FAULT_LOG)
        elif name == 'freeze' and not numbers:
            self.command(FREEZE)
        else:
            print(HELP, flush=True)


if __name__ == '__main__':
    if len(sys.argv) > 3 or {'-h', '--help'} & set(sys.argv):
        print(__doc__ + '\n' + HELP)
        sys.exit()
    bench = Bench(*sys.argv[1:])
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    print(HELP, flush=True)
    try:
        bench.run()
    except KeyboardInterrupt:
        pass
    finally:
        bench.close()
