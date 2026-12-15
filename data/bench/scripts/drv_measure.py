#!/usr/bin/env python3
"""Manual drive at a fixed speed for N s over UART0, capture $D1 PID trace. Wheels must be up."""
import serial, time, sys, statistics
spd = float(sys.argv[1]); dur = float(sys.argv[2]); out = sys.argv[3]
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.02)
def w(c): s.write((c + '\n').encode())
buf = b''
try:
    w('$DBG:1'); time.sleep(0.2); w('$DRVEN'); time.sleep(0.3)
    t0 = time.time(); nxt = t0
    while time.time() - t0 < dur:
        if time.time() >= nxt: w(f'$DRV:0,{spd}'); nxt += 0.2
        buf += s.read(4096)
finally:
    w('$DRV:0,0'); w('$DRVOFF'); w('$STOP'); time.sleep(0.3); buf += s.read(8192); w('$DBG:0')
open(out, 'wb').write(buf)
rows = []
for l in buf.decode('latin1').splitlines():
    if l.startswith('$D1:'):
        f = l[4:].split(',')
        if len(f) >= 15 and f[1] == 'MANUAL':
            rows.append(dict(t=int(f[0]), esc=int(f[4]), inst=float(f[5]), cnt=float(f[6]), ref=float(f[7]), p=float(f[8]), i=float(f[9])))
print('drv D1 rows', len(rows))
r = [x for x in rows if x['t'] - rows[0]['t'] > 1500] if rows else []
if r:
    esc = [x['esc'] for x in r]
    print('steady rows', len(r), 'esc min/max/stdev', min(esc), max(esc), round(statistics.pstdev(esc), 1))
    print('inst speed min/max', min(x['inst'] for x in r), max(x['inst'] for x in r), ' count speed min/max', min(x['cnt'] for x in r), max(x['cnt'] for x in r))
    print('esc changes >10us between ticks:', sum(abs(a['esc'] - b['esc']) > 10 for a, b in zip(r, r[1:])), 'of', len(r) - 1)
    print('sample:', [(x['esc'], x['inst'], round(x['ref'] - x['p'] / 30, 2)) for x in r[:12]])
