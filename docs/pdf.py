#!/usr/bin/env python3
# coding: utf-8
"""Книжка для человека: бумаги проекта одним PDF. Правим только .md, PDF печатается отсюда.

    python3 -I docs/pdf.py [куда.pdf [бумага.md …]]      без имён бумаг: вся книжка

Печатает Firefox без окна, со своим временным профилем; в сеть он при этом не ходит. Понимает ровно ту разметку, что есть в бумагах:
заголовки, абзацы, списки, таблицы, код, картинки, ссылки. Встретит незнакомое, скажет, где.
"""
import base64, html, json, os, re, shutil, socket, subprocess, sys, tempfile, time

TUT = os.path.dirname(os.path.abspath(__file__))
# Части книжки и главы по порядку: якорь, файл, о чём.
CHASTI = [
    ('Начать отсюда', [
        ('overview', 'overview.ru.md', 'что это, как работает, что готово, где что лежит'),
    ]),
    ('Читать по порядку', [
        ('contract', 'contract.ru.md', 'что главнее всего: кто что обязан защите'),
        ('architecture', 'architecture.ru.md', 'из каких частей состоит программа'),
        ('control', 'control.ru.md', 'какой режим действует и какое напряжение подать'),
        ('regulator', 'regulator.ru.md', 'как регулятор ведёт заслонку за заданием'),
        ('calibration', 'calibration.ru.md', 'как контроллер сам измеряет параметры заслонки'),
        ('storage', 'storage.ru.md', 'что контроллер помнит без питания и как он это бережёт'),
        ('communication', 'communication.ru.md', 'что контроллер рассказывает и какие команды принимает'),
        ('bench', 'bench.ru.md', 'что к чему подключено и что происходит за одну миллисекунду'),
    ]),
    ('Заглядывать с вопросом', [
        ('glossary', 'glossary.ru.md', 'одно слово, одно значение'),
        ('variables', 'variables.ru.md', 'все имена, символы и числа'),
        ('faults', 'faults.ru.md', 'что проверяет защита и что она делает'),
        ('requirements', 'requirements.ru.md', 'что обязан делать контроллер, по номерам'),
        ('decisions', 'decisions.ru.md', 'проблема, варианты, решение, проверка'),
        ('plan', 'plan.ru.md', 'что сделано и что дальше'),
        ('pravila', '../PRAVILA.md', 'порядок внесения изменений в проект'),
    ]),
]


def glavy():
    return [g for _, chast in CHASTI for g in chast]

STIL = """
@page { size: A4; margin: 0 }
* { box-sizing: border-box }
body { font: 10pt/1.46 'Droid Sans', 'Noto Sans', 'Liberation Sans', sans-serif; color: #1f2933; margin: 0 }
.list { width: 210mm; height: 297mm; padding: 17mm 18mm 0; position: relative; break-after: page; overflow: hidden }
.telo { height: 260mm; overflow: hidden }
.niz { position: absolute; left: 18mm; right: 18mm; bottom: 9mm; display: flex; justify-content: space-between; font-size: 8pt; color: #7a8794 }
h1, h2, h3 { color: #14263a; line-height: 1.25 }
h1 { font-size: 23pt; margin: 0 0 4mm } h2 { font-size: 13.5pt; margin: 6mm 0 1.8mm } h3 { font-size: 11.5pt; margin: 5mm 0 1.5mm }
.telo > :first-child { margin-top: 0 }
p, ul, ol, table, pre { margin: 0 0 3mm } li { margin: 0 0 1mm } ul, ol { padding-left: 6mm }
a { color: #1c5f9e; text-decoration: none }
code { font: 0.9em 'Liberation Mono', monospace; background: #f1f4f7; padding: 0 1mm; border-radius: 1mm }
pre { background: #f1f4f7; padding: 3mm; border-radius: 1.5mm; white-space: pre-wrap } pre code { background: none; padding: 0; font-size: 8.8pt }
table { border-collapse: collapse; width: 100%; font-size: 9.2pt; line-height: 1.38 }
th { text-align: left; background: #e8eff6; border-bottom: 0.4mm solid #5b7da3 }
th, td { padding: 1.5mm 2.2mm; vertical-align: top } td { border-bottom: 0.2mm solid #d5dde5 }
img { max-width: 100%; max-height: 215mm; display: block; margin: 1mm auto 3mm }
.oblozhka { padding-top: 36mm } .oblozhka h1 { font-size: 34pt; margin-bottom: 2mm } .oblozhka p { font-size: 13pt; color: #51606e }
.oblozhka table { margin-top: 16mm; font-size: 11pt } .oblozhka .otkuda { margin-top: 12mm; font-size: 9pt; color: #7a8794 }
"""

# Раскладка по листам. Заголовок не остаётся внизу один, таблицу и список рвём, только если пустого места вышло бы много.
RASKLADKA = """
const niz = arguments[0], vlez = t => t.scrollHeight <= t.clientHeight + 1;
let nomer = 1;
const novyy = () => {
  const l = document.body.appendChild(document.createElement('div')), t = l.appendChild(document.createElement('div'));
  l.className = 'list'; t.className = 'telo'; t.dataset.nomer = ++nomer;
  l.insertAdjacentHTML('beforeend', `<div class="niz"><span>${niz}</span><span>${nomer}</span></div>`);
  return t;
};
const zagolovok = e => e && (/^H\\d$/.test(e.tagName) || (e.tagName === 'P' && e.children.length === 1 && e.firstChild.tagName === 'B' && e.firstChild === e.lastChild));
for (const glava of [...document.querySelectorAll('section')]) {
  let t = novyy();
  for (let blok of [...glava.children]) {
    t.append(blok);
    while (!vlez(t)) {
      const odin = t.children.length === 1;
      blok.remove();
      const est = t.clientHeight - [...t.children].reduce((n, e) => Math.max(n, e.offsetTop + e.offsetHeight - t.offsetTop), 0);
      const stroki = b => b.tagName === 'TABLE' ? b.tBodies[0] : /^[UO]L$/.test(b.tagName) ? b : null;
      if (stroki(blok) && stroki(blok).children.length > (odin ? 3 : 5) && (odin || est > 0.3 * t.clientHeight)) {
        const dalshe = blok.cloneNode(true), n = stroki(blok).children.length;
        stroki(dalshe).replaceChildren();
        t.append(blok);
        while (!vlez(t) && stroki(blok).children.length > 2) stroki(dalshe).prepend(stroki(blok).lastElementChild);
        if (stroki(dalshe).children.length === 1) stroki(dalshe).prepend(stroki(blok).lastElementChild);  // одну строку не переносят
        if (blok.tagName === 'OL') dalshe.start = blok.start + stroki(blok).children.length;
        if (vlez(t) && stroki(dalshe).children.length > 1) { t = novyy(); t.append(blok = dalshe); continue; }
        stroki(blok).append(...stroki(dalshe).children);
        blok.remove();
      }
      if (odin) return 'не влезает на лист: ' + blok.textContent.slice(0, 60);
      const s_soboy = [blok];
      while (zagolovok(t.lastElementChild) || (zagolovok(t.lastElementChild?.previousElementSibling) && t.lastElementChild.offsetHeight < 70 && t.children.length > 2))
        s_soboy.unshift(t.lastElementChild), t.lastElementChild.remove();
      t = novyy();
      t.append(...s_soboy);
    }
  }
  document.querySelector(`[data-glava="${glava.id}"]`).textContent = [...document.querySelectorAll('.telo')].find(x => x.querySelector(`#${glava.dataset.yakor}`)).dataset.nomer;
  glava.remove();
}
return nomer;
"""


def yakor(s):
    """Якорь заголовка, как его делает GitHub."""
    s = re.sub(r'[`*~]', '', re.sub(r'\[([^\]]*)\]\([^)]*\)', r'\1', s)).strip().lower()
    return re.sub(r'[^\w\- ]', '', s).replace(' ', '-')


def stroka(s, glava, papka):
    """Внутри строки: код, картинки, ссылки, жирный, зачёркнутый."""
    kod = []
    s = re.sub(r'`([^`]+)`', lambda m: kod.append(m[1]) or f'\0{len(kod) - 1}\0', s)
    s = html.escape(s, quote=False)

    def ssylka(m):
        tekst, kuda = m[1], m[2]
        if kuda.startswith('#'):
            return f'<a href="#{glava}-{kuda[1:]}">{tekst}</a>'
        if '://' in kuda:
            return f'<a href="{html.escape(kuda)}">{tekst}</a>'
        fayl, _, mesto = kuda.partition('#')
        for imya, f, _ in glavy():
            if os.path.normpath(os.path.join(papka, fayl)) == os.path.normpath(os.path.join(TUT, f)):
                return f'<a href="#{imya}{"-" + mesto if mesto else ""}">{tekst}</a>'
        return tekst

    s = re.sub(r'!\[([^\]]*)\]\(([^)]+)\)', lambda m: f'<img alt="{m[1]}" src="file://{os.path.join(papka, m[2])}">', s)
    s = re.sub(r'\[([^\]]*)\]\(([^)]+)\)', ssylka, s)
    s = re.sub(r'\*\*(.+?)\*\*', r'<b>\1</b>', s)
    s = re.sub(r'(?<![\w*])\*(?!\s)([^*]+?)\*(?![\w*])', r'<i>\1</i>', s)
    s = re.sub(r'~~(.+?)~~', r'<s>\1</s>', s)
    return re.sub('\0(\\d+)\0', lambda m: f'<code>{html.escape(kod[int(m[1])], quote=False)}</code>', s)


def v_html(tekst, glava, papka):
    """Разметка -> HTML. Блок за блоком."""
    v, st, i = [], tekst.split('\n'), 0
    inl = lambda s: stroka(s, glava, papka)
    yacheyki = lambda s: [c.strip() for c in re.split(r'(?<!\\)\|', s.strip().strip('|'))]
    spisok = re.compile(r'(\s*)([-*]|\d+\.)\s+(.*)')
    while i < len(st):
        s = st[i]
        if not s.strip():
            i += 1
        elif s.startswith('```'):
            k = next(j for j in range(i + 1, len(st)) if st[j].startswith('```'))
            v.append('<pre><code>' + html.escape('\n'.join(st[i + 1:k])) + '</code></pre>')
            i = k + 1
        elif s.startswith('    '):
            k = i
            while k < len(st) and (st[k].startswith('    ')):
                k += 1
            v.append('<pre><code>' + html.escape('\n'.join(x[4:] for x in st[i:k])) + '</code></pre>')
            i = k
        elif m := re.match(r'(#{1,3}) (.*)', s):
            n = len(m[1])
            v.append(f'<h{n} id="{glava if n == 1 else glava + "-" + yakor(m[2])}">{inl(m[2])}</h{n}>')
            i += 1
        elif s.lstrip().startswith('|') and i + 1 < len(st) and re.fullmatch(r'[\s|:-]+', st[i + 1]):
            v.append('<table><thead><tr>' + ''.join(f'<th>{inl(c)}</th>' for c in yacheyki(s)) + '</tr></thead><tbody>')
            i += 2
            while i < len(st) and st[i].lstrip().startswith('|'):
                v.append('<tr>' + ''.join(f'<td>{inl(c)}</td>' for c in yacheyki(st[i])) + '</tr>')
                i += 1
            v.append('</tbody></table>')
        elif m := spisok.match(s):
            tag, pervyy = ('ol', int(m[2][:-1])) if m[2][-1] == '.' else ('ul', 1)
            v.append(f'<ol start="{pervyy}">' if tag == 'ol' else '<ul>')
            while i < len(st) and (m := spisok.match(st[i])):
                p = [m[3]]
                i += 1
                while i < len(st) and st[i].startswith('  ') and not spisok.match(st[i]) and st[i].strip():
                    p.append(st[i].strip())
                    i += 1
                v.append(f'<li>{inl(" ".join(p))}</li>')
            v.append(f'</{tag}>')
        elif s[0] in '>|<' or re.match(r'#{4,}', s):
            sys.exit(f'{glava}: такой разметки не знаю: {s[:80]}')
        else:
            p = []
            while i < len(st) and st[i].strip() and not re.match(r'(#{1,6} |```|\||\s*([-*]|\d+\.)\s)', st[i]):
                p.append(st[i].strip())
                i += 1
            v.append(f'<p>{inl(" ".join(p))}</p>')
    return '\n'.join(v)


def knizhka():
    git = lambda *a: subprocess.run(['git', '-C', TUT, *a], capture_output=True, text=True).stdout.strip()
    versiya = f"{git('rev-parse', '--abbrev-ref', 'HEAD')} {git('describe', '--always', '--dirty=, есть правки не в git')}"
    kogda = time.strftime('%d.%m.%Y')
    soderzhanie = ''
    for chast, spisok in CHASTI:
        soderzhanie += f'<tr><th colspan="3">{chast}</th></tr>' if chast else ''
        for y, f, o in spisok:
            imya = html.escape(open(os.path.join(TUT, f), encoding='utf-8').readline()[2:].strip())
            soderzhanie += f'<tr><td><b><a href="#{y}">{imya}</a></b></td><td>{o}</td><td data-glava="g-{y}"></td></tr>'
    telo = [f'<div class="list"><div class="oblozhka"><h1>TETC</h1><p>Архитектура электронного газа</p><table><tbody>{soderzhanie}</tbody></table>'
            f'<p class="otkuda">Напечатано {kogda} из {versiya}. Правится не здесь, а в файлах .md в папке docs.</p></div></div>']
    for y, f, _ in glavy():
        p = os.path.normpath(os.path.join(TUT, f))
        telo.append(f'<section id="g-{y}" data-yakor="{y}">{v_html(open(p, encoding="utf-8").read(), y, os.path.dirname(p))}</section>')
    return (f'<!doctype html><html lang="ru"><meta charset="utf-8"><title>TETC</title>'
            f'<style>{STIL}</style><body>{"".join(telo)}</body></html>'), f'TETC, {versiya}, {kogda}'


class Firefox:
    """Печатник: Firefox без окна, разговор по Marionette (длина:JSON через свой порт на этой машине)."""

    def __init__(self, papka):
        prof = os.path.join(papka, 'profil')
        os.mkdir(prof)
        nastroyki = {'marionette.port': 0, 'network.proxy.type': 1, 'network.proxy.http': '127.0.0.1', 'network.proxy.http_port': 9,
                     'network.proxy.ssl': '127.0.0.1', 'network.proxy.ssl_port': 9, 'datareporting.policy.dataSubmissionEnabled': False,
                     'toolkit.telemetry.enabled': False, 'browser.shell.checkDefaultBrowser': False, 'app.update.enabled': False}
        with open(os.path.join(prof, 'user.js'), 'w') as f:
            f.writelines(f'user_pref({json.dumps(k)}, {json.dumps(z)});\n' for k, z in nastroyki.items())
        self.p = subprocess.Popen(['firefox', '--headless', '--no-remote', '--marionette', '--profile', prof],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        port, konec = os.path.join(prof, 'MarionetteActivePort'), time.time() + 40
        while not (os.path.exists(port) and open(port).read().strip()):
            if time.time() > konec or self.p.poll() is not None:
                sys.exit('Firefox не проснулся')
            time.sleep(0.1)
        self.s = socket.create_connection(('127.0.0.1', int(open(port).read())), 40)
        self.n = 0
        self.kadr()
        self('WebDriver:NewSession', {})

    def kadr(self):
        d = b''
        while not d.endswith(b':'):
            d += self.s.recv(1)
        n, d = int(d[:-1]), b''
        while len(d) < n:
            d += self.s.recv(min(1 << 16, n - len(d)))
        return json.loads(d)

    def __call__(self, imya, chto):
        self.n += 1
        d = json.dumps([0, self.n, imya, chto]).encode()
        self.s.sendall(str(len(d)).encode() + b':' + d)
        _, _, beda, itog = self.kadr()
        if beda:
            sys.exit(f'{imya}: {beda.get("message")}')
        return itog


def main():
    kuda = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(TUT, 'TETC.pdf'))
    if len(sys.argv) > 2:
        CHASTI[:] = [('', [(f'b{i}', os.path.abspath(f), '') for i, f in enumerate(sys.argv[2:])])]
    papka = tempfile.mkdtemp(prefix='tetc-pdf-')
    ff = None
    try:
        list_html = os.path.join(papka, 'kniga.html')
        kniga, niz = knizhka()
        open(list_html, 'w', encoding='utf-8').write(kniga)
        ff = Firefox(papka)
        ff('WebDriver:Navigate', {'url': 'file://' + list_html})
        bez = ff('WebDriver:ExecuteScript', {'script': 'return [...document.images].filter(i => !i.naturalWidth).map(i => i.src)', 'args': []})['value']
        if bez:
            sys.exit(f'картинок нет: {bez}')
        listov = ff('WebDriver:ExecuteScript', {'script': RASKLADKA, 'args': [niz]})['value']
        if not isinstance(listov, int):
            sys.exit(listov)
        pdf = ff('WebDriver:Print', {'background': True, 'shrinkToFit': False, 'page': {'width': 21.0, 'height': 29.7},
                                     'margin': {'top': 0, 'bottom': 0, 'left': 0, 'right': 0}})['value']
        open(kuda, 'wb').write(base64.b64decode(pdf))
        print(f'{kuda}: листов {listov}, {os.path.getsize(kuda) // 1024} КБ')
    finally:
        if ff:
            ff.p.terminate()
            ff.p.wait(10)
        shutil.rmtree(papka, ignore_errors=True)


main()
