# coding: utf-8
# USB нет: компьютер не подключён, прошивке этого достаточно.
if request.IsInit:
    m = {}
elif request.IsWrite:
    m[request.Offset] = request.Value
elif request.IsRead:
    o = request.Offset
    request.Value = 0x80000000 if o == 0x10 else 0x1200 if o == 0x3C else 0 if o == 0x14 else m.get(o, 0)
