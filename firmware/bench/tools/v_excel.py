# Запись 1 мс (logs/potok/*.bin) -> Excel: время, куда просила ручка, где заслонка. Для людей и для ИИ, без формул и украшений.
# Запуск: kicad-py tools/v_excel.py запись.bin куда.xlsx [с какой секунды] [сколько секунд]
import os, sys, zipfile
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H); sys.dont_write_bytecode = True
import potok
f, out = sys.argv[1:3]; t0 = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0; dl = float(sys.argv[4]) if len(sys.argv) > 4 else 1e9
A = np.array(potok.read(f)[2], float); I = potok.I; a, b = int(t0 * 1000), int(min(len(A), (t0 + dl) * 1000)); A = A[a:b]
kol = [('время, мс / time, ms', A[:, I['t_ms']] - A[0, I['t_ms']], 0), ('ручка, % / grip, %', A[:, I['t']], 2), ('заслонка, % / throttle, %', A[:, I['th']], 2)]
esc = lambda s: s.replace('&', '&amp;').replace('<', '&lt;')
R = ['<row r="1">' + ''.join('<c r="%s1" t="inlineStr" s="1"><is><t>%s</t></is></c>' % ('ABC'[i], esc(k[0])) for i, k in enumerate(kol)) + '</row>']
for n in range(len(A)):
    R.append('<row r="%d">' % (n + 2) + ''.join('<c r="%s%d"><v>%.*f</v></c>' % ('ABC'[i], n + 2, k[2], k[1][n]) for i, k in enumerate(kol)) + '</row>')
M = 'http://schemas.openxmlformats.org/spreadsheetml/2006/main'; X = '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>\n'; P = 'http://schemas.openxmlformats.org/package/2006/'; O = 'http://schemas.openxmlformats.org/officeDocument/2006/relationships'
D = {
    '[Content_Types].xml': X + '<Types xmlns="%scontent-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/><Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/><Override PartName="/xl/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/></Types>' % P,
    '_rels/.rels': X + '<Relationships xmlns="%srelationships"><Relationship Id="r1" Type="%s/officeDocument" Target="xl/workbook.xml"/></Relationships>' % (P, O),
    'xl/workbook.xml': X + '<workbook xmlns="%s" xmlns:r="%s"><sheets><sheet name="gas" sheetId="1" r:id="r1"/></sheets></workbook>' % (M, O),
    'xl/_rels/workbook.xml.rels': X + '<Relationships xmlns="%srelationships"><Relationship Id="r1" Type="%s/worksheet" Target="worksheets/sheet1.xml"/><Relationship Id="r2" Type="%s/styles" Target="styles.xml"/></Relationships>' % (P, O, O),
    'xl/styles.xml': X + '<styleSheet xmlns="%s"><fonts count="2"><font><sz val="11"/><name val="Calibri"/></font><font><b/><sz val="11"/><name val="Calibri"/></font></fonts><fills count="2"><fill><patternFill patternType="none"/></fill><fill><patternFill patternType="gray125"/></fill></fills><borders count="1"><border/></borders><cellStyleXfs count="1"><xf/></cellStyleXfs><cellXfs count="2"><xf fontId="0" xfId="0"/><xf fontId="1" xfId="0" applyFont="1"/></cellXfs></styleSheet>' % M,
    'xl/worksheets/sheet1.xml': X + '<worksheet xmlns="%s"><sheetViews><sheetView workbookViewId="0"><pane ySplit="1" topLeftCell="A2" activePane="bottomLeft" state="frozen"/></sheetView></sheetViews><cols><col min="1" max="3" width="26" customWidth="1"/></cols><sheetData>%s</sheetData></worksheet>' % (M, ''.join(R)),
}
with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as z:
    for n, t in D.items():
        z.writestr(n, t)
print('%s: строк %d, %.1f с, %d КБ' % (out, len(A), len(A) / 1000, os.path.getsize(out) // 1024))
