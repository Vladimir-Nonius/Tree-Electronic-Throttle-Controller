# coding: utf-8
# Подставной таймер моста: записывает каждую пару скважностей (CCR2, CCR3). Чтение по 0x3F0 сбрасывает всё в файл, и туда же снимок
# памяти под стеком: по нему видно, как глубоко он доходил.
if request.IsInit:
    m, pary = {}, []
elif request.IsWrite:
    o = request.Offset
    m[o] = request.Value
    if o == 0x3C:
        pary.append('%d %d' % (m.get(0x38, 0), request.Value))
    elif o == 0x300:
        pary.append('progon %d' % (m.get(0x2C, 0) + 1))
elif request.IsRead:
    if request.Offset == 0x3F0:
        f = open('@@out', 'w')
        f.write('\n'.join(pary) + '\n')
        f.close()
        f = open('@@out.stek', 'wb')
        f.write(bytes(bytearray(self.GetMachine().SystemBus.ReadBytes(0x20000000, @@stek))))
        f.close()
        request.Value = len(pary)
    else:
        request.Value = m.get(request.Offset, 0)
