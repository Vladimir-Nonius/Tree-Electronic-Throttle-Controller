# Держит /dev/ttyACM0 открытым: всё из платы -> brk.log; строки из cmd.fifo -> в плату.
# 14.12 ночь, поток 1 мс (docs/potok.md): кадры 0x00 COBS(данные ‖ CRC16) 0x00 -> logs/potok/<время>.bin
# (записи: длина u16 LE + данные; кадр H открывает файл, E закрывает; перед строками — текст платы до прогона 'x',
# раз в секунду — время компа 't'); всё вне кадров — текст, в brk.log как раньше.
import os,time,termios,select,sys,glob,binascii,struct
d=os.path.dirname(os.path.abspath(__file__))
pot_dir=os.path.join(os.path.dirname(d),'logs','potok')
os.makedirs(pot_dir,exist_ok=True)
fifo=os.path.join(d,'cmd.fifo')
if not os.path.exists(fifo): os.mkfifo(fifo)
log=open(os.path.join(d,'brk.log'),'ab',buffering=0)
fd=None
cf=os.open(fifo,os.O_RDWR|os.O_NONBLOCK)
buf=b''

in_fr=False; fr=bytearray(); binf=None; t_sec=0; ctx=bytearray(); bad=0

def text(b):
    if b:
        log.write(b); ctx.extend(b)
        if len(ctx)>8192: del ctx[:-4096]

def cobs_dec(b):
    out=bytearray(); i=0; n=len(b)
    while i<n:
        c=b[i]
        if c==0 or i+c>n: raise ValueError('cobs')
        out+=b[i+1:i+c]; i+=c
        if c!=0xFF and i<n: out.append(0)
    return bytes(out)

def rec(p):
    binf.write(struct.pack('<H',len(p))+p)

def bin_close():
    global binf
    if binf: binf.close(); binf=None

def bin_open(tag):
    global binf,t_sec
    bin_close()
    name=time.strftime('%Y-%m-%d_%H-%M-%S')+tag+'.bin'
    binf=open(os.path.join(pot_dir,name),'wb',buffering=65536)
    log.write(('\n[broker: поток -> logs/potok/'+name+']\n').encode())
    rec(b'x'+bytes(ctx[-4096:]))
    t_sec=0

def on_frame(p):
    global t_sec
    k=p[:1]
    if k==b'H': bin_open('')
    elif binf is None: bin_open('-bez-H')
    now=time.time()
    if int(now)!=t_sec:
        t_sec=int(now); rec(b't'+struct.pack('<d',now)); binf.flush()
    rec(p)
    if k==b'E': bin_close()

def frame_done(b):
    global bad
    try:
        p=cobs_dec(b)
        if len(p)>=3 and binascii.crc_hqx(p[:-2],0xFFFF)==int.from_bytes(p[-2:],'big'):
            on_frame(p[:-2]); return
    except ValueError: pass
    try: b.decode('utf-8'); text(b)          # рассинхрон на тексте — текст не терять
    except UnicodeDecodeError:
        bad+=1; log.write(('\n[broker: битый кадр %d]\n'%bad).encode())

def feed(data):
    global in_fr,fr
    i=0; n=len(data)
    while i<n:
        j=data.find(b'\x00',i)
        if not in_fr:
            if j<0: text(data[i:]); return
            text(data[i:j]); in_fr=True; fr=bytearray(); i=j+1
        else:
            if j<0:
                fr+=data[i:]
                if len(fr)>4096: frame_done(bytes(fr)); in_fr=False   # конца нет — не кадр
                return
            fr+=data[i:j]; i=j+1
            if fr: frame_done(bytes(fr)); in_fr=False
            # пусто (0x00 0x00): конец одного кадра и начало следующего — остаёмся в кадре

if __name__=='__main__':
  while True:
    if fd is None:
        try:
            dev=(sorted(glob.glob('/dev/ttyACM*')) or ['/dev/ttyACM0'])[-1]
            fd=os.open(dev,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
            a=termios.tcgetattr(fd); a[0]=0;a[1]=0;a[3]=0;a[2]|=termios.CLOCAL|termios.CREAD
            termios.tcsetattr(fd,termios.TCSANOW,a); log.write(b'\n[broker: port open]\n')
        except OSError: time.sleep(0.5); continue
    r,_,_=select.select([fd,cf],[],[],0.5)
    try:
        if fd in r:
            data=os.read(fd,65536)
            if data: feed(data)
            else: raise OSError('eof')
        if cf in r:
            buf+=os.read(cf,4096)
            while b'\n' in buf:
                line,buf=buf.split(b'\n',1)
                for _ in range(100):
                    try: os.write(fd,line.rstrip(b'\r')+b'\r'); break
                    except BlockingIOError: time.sleep(0.05)
                log.write(b'\n[>> '+line+b']\n')
    except OSError:
        log.write(b'\n[broker: port lost]\n'); os.close(fd); fd=None; in_fr=False; bin_close(); time.sleep(1)
