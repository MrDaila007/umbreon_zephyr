#!/usr/bin/env python3
"""UMB-40 floor speed steps over WiFi WS. Straight line ($DRV steer 0). Stops on front obstacle < STOP_MM."""
import websocket, time, sys, statistics
STEPS = [(float(sys.argv[2]), float(sys.argv[3]))] if len(sys.argv) > 3 else [(0.3, 3.0), (0.5, 2.0), (0.8, 1.5)]
STOP_MM = 1000
out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/umb-bench/floor_steps.txt'
ws = websocket.create_connection('ws://192.168.4.1:81/', timeout=8); ws.settimeout(0.05)
log = []; reason = 'done'; driving = True
def send(c): ws.send(c)
def pump():
    global reason
    try: m = ws.recv()
    except Exception: return None
    for l in (m if isinstance(m, str) else m.decode('latin1')).splitlines():
        log.append(f'{time.time():.3f} {l}')
        f = l.split(',')
        if len(f) == 12 and f[0].isdigit():          # RUN CSV: ms,s0..s5,steer,spd,target,yaw,hdg
            front = [int(f[2]), int(f[5])]           # idx 1 = front-right, idx 4 = front-left (mm)
            valid = [d for d in front if 0 < d < 8000]
            if driving and valid and min(valid) < STOP_MM: reason = f'obstacle {min(valid)} mm'; return 'stop'
        if driving and l.startswith(('$STS:STOP', '$NAK')): reason = l; return 'stop'
    return None
try:
    send('$DBG:1'); time.sleep(0.2); send('$DRVEN'); time.sleep(0.3)
    for spd, dur in STEPS:
        log.append(f'{time.time():.3f} #STEP {spd}')
        t0 = time.time(); nxt = t0
        while time.time() - t0 < dur:
            if time.time() >= nxt: send(f'$DRV:0,{spd}'); nxt += 0.2
            if pump() == 'stop': raise StopIteration
except StopIteration:
    pass
finally:
    driving = False
    for c in ('$DRV:0,0', '$DRVOFF', '$STOP'): send(c)
    end = time.time() + 1.0
    while time.time() < end: pump()
    send('$DBG:0'); ws.close()
open(out, 'w').write('\n'.join(log))
print('stop reason:', reason)
cur = None; per = {}
for l in log:
    t, _, msg = l.partition(' ')
    if msg.startswith('#STEP'): cur = float(msg.split()[1]); continue
    if cur is not None and msg.startswith('$D1:'):
        f = msg[4:].split(',')
        if len(f) >= 15 and f[1] == 'MANUAL': per.setdefault(cur, []).append((int(f[4]), float(f[5])))
for spd, rows in per.items():
    r = rows[len(rows) // 3:]                       # skip the first third (transition)
    if len(r) < 3: print(spd, 'too few rows', len(rows)); continue
    esc = [x[0] for x in r]; v = [x[1] for x in r]
    print(f'target {spd}: rows {len(r)} speed mean {statistics.mean(v):.2f} min {min(v):.2f} max {max(v):.2f} | '
          f'esc {min(esc)}..{max(esc)} stdev {statistics.pstdev(esc):.1f} jumps>10us {sum(abs(a-b)>10 for a,b in zip(esc,esc[1:]))}/{len(esc)-1}')
