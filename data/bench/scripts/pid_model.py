# Count-based speed as car_pid_control() sees it: ENH=2, WDM=0.06, LMS=80 ms, wheel at a steady true speed.
import math
holes, diam, dt = 2, 0.06, 0.080
step = math.pi*diam/holes                     # metres per pulse
for v in (0.2, 0.3, 0.5, 1.0, 2.0):
    pos, cnt_prev, filt, seq = 0.0, 0, 0.0, []
    since_pulse = 0.0
    for k in range(25):
        pos += v*dt; cnt = int(pos/step); d = cnt-cnt_prev; cnt_prev = cnt
        since_pulse = 0.0 if d else since_pulse+dt
        raw = d/holes*math.pi*diam/dt
        filt = 0.7*raw+0.3*filt
        if since_pulse > 0.5: filt = 0.0
        seq.append(filt)
    floor = sum(f < 0.12 for f in seq)
    print(f"true {v:.1f} m/s: pulses/tick {v*dt/step:.2f}, measured min {min(seq):.2f} max {max(seq):.2f}, ticks under 0.12 (ESC forced to MSP floor): {floor}/25")
