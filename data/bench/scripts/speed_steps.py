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
    # ---- part 1: open loop raw ESC ----
    mark1=len(lines)
    for us in (1560,1590,1620,1650):
        hold(f'$ESC:{us}', 2.0)
    send('$STOP'); wait(1.0)
    send('$BBOX'); wait(2.5)
    bb=[l for _,l in lines[mark1:] if l.startswith('$BB:')]
    print('== OPEN LOOP (black box, 80 ms ticks) ==')
    print('esc_us  n   spd_cm/s mean  min  max  stdev')
    for us in (1560,1590,1620,1650):
        v=[int(x.split(',')[5]) for x in bb if x.split(',')[4]==str(us)]
        v=v[4:] if len(v)>8 else v  # skip spin-up ticks
        if v: print(f'{us}   {len(v):3d}   {st.mean(v):7.0f} {min(v):5d} {max(v):5d} {st.pstdev(v):6.1f}')
    # ---- part 2: closed loop PID ----
    send('$DBG:1'); wait(0.2); send('$DRVEN'); wait(0.3)
    mark2=len(lines); steps=(0.5,1.0,1.5,2.0,1.0,0.5); seg=[]
    for v in steps:
        a=len(lines); hold(f'$DRV:0,{v}', 3.5); seg.append((v,a,len(lines)))
    hold('$DRV:0,0', 1.0)
finally:
    send('$DRVOFF'); wait(0.2); send('$STOP'); wait(0.3); send('$DBG:0'); wait(0.3); send('$PWR'); wait(0.4)
d1=[(t,l) for t,l in lines if l.startswith('$D1:')]
with open('/tmp/umb-bench/speed_steps_d1.csv','w') as f:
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
