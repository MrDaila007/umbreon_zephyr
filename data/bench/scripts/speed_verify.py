import serial, time, statistics as st, csv
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.005)
buf=b''; lines=[]; t0=time.time()
def send(c): s.write((c+'\n').encode()); s.flush()
def pump():
    global buf
    buf += s.read(4096)
    while b'\n' in buf:
        l,buf=buf.split(b'\n',1); l=l.decode('latin1').strip()
        if l.startswith('$'): lines.append((time.time()-t0, l))
def hold(cmd, sec, every=0.12):
    end=time.time()+sec
    while time.time()<end:
        send(cmd); nxt=time.time()+every
        while time.time()<nxt: pump()
def wait(sec):
    end=time.time()+sec
    while time.time()<end: pump()
try:
    send('$STOP'); wait(0.4); send('$DBG:0'); wait(0.2)
    # ---- part 2: closed loop PID ----
    send('$DBG:1'); wait(0.2); send('$DRVEN'); wait(0.3)
    mark2=len(lines); steps=(1.0,); seg=[]
    for v in steps:
        a=len(lines); hold(f'$DRV:0,{v}', 3.0); send('$PID'); wait(0.1); seg.append((v,a,len(lines)))
    hold('$DRV:0,0', 0.3); send('$DRVOFF'); wait(0.3); send('$STOP'); wait(0.3); send('$BBOX'); wait(2.5)
finally:
    send('$DRVOFF'); wait(0.2); send('$STOP'); wait(0.3); send('$DBG:0'); wait(0.3); send('$PWR'); wait(0.4)
d1=[(t,l) for t,l in lines if l.startswith('$D1:')]
with open('/tmp/umb-bench/speed_verify_d1.csv','w') as f:
    w=csv.writer(f); w.writerow(['t','ms','mode','phase','steer','esc','spd_f','spd_i','target','p','i','d','yaw','turns','tick_us','drops'])
    for t,l in d1: w.writerow([f'{t:.3f}']+l[4:].split(','))
print('\n== CLOSED LOOP PID ($D1, last 2 s of each step) ==')
print('target  n  esc mean/min/max     spd_filt mean sd     spd_inst mean sd   min..max')
for v,a,b in seg:
    rows=[l[4:].split(',') for t,l in lines[a:b] if l.startswith('$D1:')]
    rows=rows[len(rows)//2:]
    if not rows: print(v,'no D1'); continue
    esc=[int(r[4]) for r in rows]; sf=[float(r[5]) for r in rows]; si=[float(r[6]) for r in rows]
    print(f'{v:4.1f}  {len(rows):3d}  {st.mean(esc):6.0f} {min(esc):5d} {max(esc):5d}    {st.mean(sf):5.2f} {st.pstdev(sf):4.2f}        {st.mean(si):5.2f} {st.pstdev(si):4.2f}  {min(si):4.2f}..{max(si):4.2f}')
print('\nevents:'); [print(f'  {t:5.1f} {l}') for t,l in lines if l.startswith(('$EV','$NAK','$PWR'))]
print('D1 rows saved:', len(d1))
print([l for t,l in lines if l.startswith('$PID')])
bb=[l for t,l in lines if l.startswith('$BB:') and l.split(',')[4]!='1500']
print('BB non-neutral:', len(bb), 'spd cm/s values:', [int(x.split(',')[5]) for x in bb][-12:])
print('D1 sample:', [l for t,l in lines if l.startswith('$D1:')][-15:-12])
