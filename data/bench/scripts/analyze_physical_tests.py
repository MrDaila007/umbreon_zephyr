#!/usr/bin/env python3
"""Recompute the tables in docs/robot/Physical tests.md from data/bench/ raw files.

Usage: python3 analyze_physical_tests.py {wheelsup|drv|floor|idle|coast|all}
Reads only files under data/bench/ (relative to this script). No device access.
D1 line: $D1:ms,mode,phase,steer,esc_us,spd_ctrl,spd_count,target,p,i,d,yaw,turns,tick_us,drops
"""
import csv, gzip, os, re, statistics as st, sys

B = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + '/'
PULSE_M = 3.14159265 * 0.06 / 2      # metres per tacho pulse (WDM 0.06, ENH 2)


def d1_rows(lines):
    out = []
    for l in lines:
        i = l.find('$D1:')
        if i < 0:
            continue
        f = l[i + 4:].strip().split(',')
        if len(f) < 15:
            continue
        try:
            out.append(dict(ms=int(f[0]), mode=f[1], esc=int(f[4]), sc=float(f[5]), si=float(f[6]),
                            tgt=float(f[7]), i=float(f[9]), tick=int(f[13]), drops=int(f[14])))
        except ValueError:
            pass
    return out


def d1_txt(path):
    return d1_rows(open(B + path, errors='replace').read().splitlines())


def d1_csv(path):
    out = []
    for r in csv.DictReader(open(B + path)):
        out.append(dict(ms=int(r['ms']), mode=r['mode'], esc=int(r['esc']), sc=float(r['spd_f']),
                        si=float(r['spd_i']), tgt=float(r['target']), i=float(r['i']),
                        tick=int(r['tick_us']), drops=int(r['drops'])))
    return out


def csv12(path):
    """80 ms/400 ms run CSV: ms,s0..s5,steer,speed,target,yaw,heading (after a PC timestamp)."""
    out = []
    for l in open(B + path, errors='replace'):
        p = l.rstrip('\n').split(' ', 1)
        f = (p[1] if len(p) > 1 else p[0]).split(',')
        if len(f) == 12 and f[0].isdigit():
            out.append(dict(ms=int(f[0]), s=[int(x) for x in f[1:7]], spd=float(f[8])))
    return out


def events(path):
    return [(int(m.group(1)), m.group(2), m.group(3).strip())
            for m in (re.search(r'\$EV:(\d+),(\w+),?(.*)', l) for l in open(B + path, errors='replace')) if m]


def plateau(rows, vkey='sc', minlen=4, vspread=0.04, espread=3):
    """Longest windows (>= minlen rows) with small speed and ESC spread; non-overlapping."""
    res, i = [], 0
    while i < len(rows):
        j = i
        while j + 1 < len(rows):
            w = rows[i:j + 2]
            v = [x[vkey] for x in w]
            e = [x['esc'] for x in w]
            if max(v) - min(v) > vspread or max(e) - min(e) > espread or min(v) < 0.1:
                break
            j += 1
        if j - i + 1 >= minlen:
            w = rows[i:j + 1]
            res.append((w[0]['ms'], w[-1]['ms'], len(w), st.mean(x['esc'] for x in w), st.mean(x[vkey] for x in w)))
            i = j + 1
        else:
            i += 1
    return res


def step_metrics(rows, t0, t1, vkey):
    """rows: D1 rows of one step; times relative to t0 ms."""
    w = [x for x in rows if t0 <= x['ms'] < t1]
    if not w:
        return None
    base = w[0]['ms']
    v = [x[vkey] for x in w]
    pk = max(v)
    tpk = next(x['ms'] - base for x in w if x[vkey] == pk)
    fp = next((x['ms'] - base for x in w if x[vkey] > 0), None)
    fm = next((x['ms'] - base for x in w if x[vkey] >= 0.10), None)
    late = [x for x in w if x['ms'] >= w[-1]['ms'] - 2000]
    esc = [x['esc'] for x in late]
    sv = [x[vkey] for x in late]
    return dict(n=len(w), tgt=max(x['tgt'] for x in w), fp=fp, fm=fm, peak=pk, tpk=tpk, vend=w[-1][vkey], eend=w[-1]['esc'],
                emean=st.mean(esc), esd=st.pstdev(esc), emin=min(esc), emax=max(esc),
                vmean=st.mean(sv), vmin=min(sv), vmax=max(sv))


def wheelsup():
    plan = [('speed_steps_d1.csv', [0.5, 1.0, 1.5, 2.0, 1.0, 0.5], 3500),
            ('speed_low_d1.csv', [0.6, 0.3, 0.2], 4000),
            ('speed_verify_d1.csv', [1.0], 3000)]
    for f, tg, dur in plan:
        r = d1_csv(f)
        t0 = r[0]['ms']
        # one of the two speed columns is 0.00 in every row; the other one is the live speed
        vk = 'si' if sum(x['si'] for x in r) > sum(x['sc'] for x in r) else 'sc'
        print('==', f, 'rows', len(r), 'span ms', r[-1]['ms'] - t0, 'live speed column:', 'spd_i' if vk == 'si' else 'spd_f')
        for k, t in enumerate(tg):
            m = step_metrics(r, t0 + k * dur, t0 + (k + 1) * dur, vk)
            if m:
                print(f" step{k + 1} tgt {t}: n={m['n']} first>0 {m['fp']} first>=0.10 {m['fm']} peak {m['peak']:.2f}@{m['tpk']} "
                      f"end v {m['vend']:.2f} esc_end {m['eend']} | last2s esc mean {m['emean']:.1f} sd {m['esd']:.1f} "
                      f"[{m['emin']}..{m['emax']}] v mean {m['vmean']:.2f} [{m['vmin']:.2f}..{m['vmax']:.2f}]")
        ticks = [x['tick'] for x in r[1:]]
        print(' tick_us median', st.median(ticks), 'min', min(ticks), 'max', max(ticks), 'dt ms median',
              st.median(b['ms'] - a['ms'] for a, b in zip(r, r[1:])))


def drv():
    files = ['drv_before.txt', 'drv_after.txt', 'drv_after2_0.15.txt', 'drv_after2_0.3.txt', 'drv_after2_0.5.txt',
             'drv_after3_0.3.txt', 'drv_after3_0.5.txt', 'drv_final.txt', 'drv_2018.txt']
    for f in files:
        r = [x for x in d1_txt(f) if x['mode'] == 'MANUAL']
        t0 = r[0]['ms']
        s = [x for x in r if x['ms'] - t0 > 1500]
        e = [x['esc'] for x in s]
        print(f"{f}: rows {len(r)} span {r[-1]['ms'] - t0} tgt {max(x['tgt'] for x in r)} steady {len(s)} "
              f"esc {min(e)}..{max(e)} mean {st.mean(e):.1f} sd {st.pstdev(e):.1f} jumps>10 {sum(abs(a - b) > 10 for a, b in zip(e, e[1:]))}/{len(e) - 1} "
              f"v mean {st.mean(x['sc'] for x in s):.2f} [{min(x['sc'] for x in s):.2f}..{max(x['sc'] for x in s):.2f}] "
              f"tick med {st.median(x['tick'] for x in r):.0f}")


FLOOR = [('floor_steps_1.txt', '2.0.16/17', '1550/18/300', [(0.3, 3000), (0.5, 2000), (0.8, 1500)]),
         ('floor_s030.txt', '2.0.16/17', '1550/18/300', [(0.3, 0)]), ('floor_s050.txt', '2.0.16/17', '1550/18/300', [(0.5, 0)]),
         ('floor_s080.txt', '2.0.16/17', '1550/18/300', [(0.8, 0)]),
         ('floor2_s030.txt', '2.0.19', '1550/18/300', [(0.3, 0)]), ('floor2_s050.txt', '2.0.19', '1550/18/300', [(0.5, 0)]),
         ('floor2_s080.txt', '2.0.19', '1550/18/300', [(0.8, 0)]),
         ('floor3_s030.txt', '2.0.19', '1545/18/300', [(0.3, 0)]), ('floor3_s050.txt', '2.0.19', '1545/18/300', [(0.5, 0)]),
         ('floor4_s030.txt', '2.0.19', '1535/25/400', [(0.3, 0)]), ('floor4_s050.txt', '2.0.19', '1535/25/400', [(0.5, 0)]),
         ('floor4b_s050.txt', '2.0.19', '1535/25/400', [(0.5, 0)]), ('floor4_s080.txt', '2.0.19', '1535/25/400', [(0.8, 0)]),
         ('floor4b_s080.txt', '2.0.19', '1535/25/400', [(0.8, 0)])]


def floor():
    for f, fw, cfg, steps in FLOOR:
        r = d1_txt(f)
        ev = events(f)
        stop = next((e[0] for e in ev if e[1] == 'STOP'), None)
        print('==', f, 'FW', fw, 'MSP/KOP/KOM', cfg, 'D1 rows', len(r))
        if not r:
            c = csv12(f)
            print('  no D1 rows; first CSV rows front s1/s4:', [(x['s'][1], x['s'][4]) for x in c[:6]])
            continue
        t0 = r[0]['ms']
        c = [x for x in csv12(f) if t0 <= x['ms'] <= (stop or 10 ** 12)]
        cp = next(((x['ms'] - t0, x['spd'], round(x['spd'] / 0.7 / (PULSE_M / 0.4), 1)) for x in c if x['spd'] > 0), None)
        run = (stop or r[-1]['ms']) - t0
        t_edge, off = [], 0
        for tg, dur in steps:
            t_edge.append((tg, t0 + off, t0 + off + dur if dur else 10 ** 12))
            off += dur
        for tg, a, b in t_edge:
            m = step_metrics(r, a, b, 'sc')
            if not m:
                continue
            base = [x for x in r if a <= x['ms'] < b]
            mv = [x for x in base if x['sc'] >= 0.10]
            esc_mv = [x['esc'] for x in mv]
            print(f"  tgt {tg}: run {run} ms, first>0 {m['fp']}, first>=0.10 {m['fm']}, CSV first pulse (<= ms, speed, pulses) {cp}, "
                  f"peak {m['peak']:.2f}@{m['tpk']}, end v {m['vend']:.2f} esc_end {m['eend']}, "
                  f"esc while v>=0.10: {min(esc_mv) if esc_mv else None}..{max(esc_mv) if esc_mv else None} sd {st.pstdev(esc_mv) if len(esc_mv) > 1 else float('nan'):.1f}")
            for p in plateau(base):
                print(f"    plateau {p[0] - t0}-{p[1] - t0} ms n={p[2]} esc {p[3]:.1f} v {p[4]:.2f}")
        pre = [x for x in csv12(f) if x['ms'] <= (stop or 10 ** 12)][-1:]
        if pre:
            print('  last CSV row before STOP: ms', pre[0]['ms'] - t0, 'front s1/s4', pre[0]['s'][1], pre[0]['s'][4])
        print('  events', [(e[0] - t0, e[1], e[2]) for e in ev])


ROW = re.compile(r'^(\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+\.\d\d),(-?\d+\.\d),(-?\d+\.\d),(-?\d+\.\d)$')


def read_log(path):
    txt = gzip.open(B + path, 'rb').read().decode('latin1')
    txt = re.sub(r'\x1b\[[0-9;]*m', '', txt).replace('\x00', '')
    return [l.strip() for l in re.split(r'[\r\n]+', txt) if l.strip()]


def idle_rows(lines):
    out, seg, last = [], 0, None
    for l in lines:
        m = ROW.match(l)
        if m:
            v = [int(x) for x in m.groups()[:8]]
            if last is not None and v[0] < last:
                seg += 1
            last = v[0]
            out.append((seg, v))
    return out


def healthy(rows, gap_after=4000, boot_skip=12000):
    """Drop 12 s after every reboot and 4 s after every gap > 300 ms (sensor re-init)."""
    res, prev, skip = [], None, -1
    for seg, v in rows:
        if prev is not None and prev[0] != seg:
            skip = boot_skip
        elif prev is not None and v[0] - prev[1][0] > 300:
            skip = v[0] + gap_after
        if v[0] >= skip:
            res.append((seg, v))
        prev = (seg, v)
    return res


def idle():
    files = ['idle_watch.bin.gz', 'idle_watch_umb44.bin.gz', 'idle_watch_umb44_r2.bin.gz', 'idle_watch_umb44_2019.bin.gz']
    for f in files:
        L = read_log(f)
        rows = idle_rows(L)
        segs = []
        for sg in sorted(set(s for s, v in rows)):
            r = [v for s, v in rows if s == sg]
            segs.append((r[0][0], r[-1][0], len(r)))
        print('==', f, 'csv rows', len(rows), 'segments (first ms, last ms, rows)', segs)
        print(' WDT boots', sum(1 for l in L if l.startswith('$BOOT:SNS') and 'RST=WDT' in l),
              'POR boots', sum(1 for l in L if l.startswith('$BOOT:SNS') and 'RST=POR' in l))
        gaps = [(a[1][0], b[1][0] - a[1][0]) for (a, b) in zip(rows, rows[1:]) if a[0] == b[0] and b[1][0] - a[1][0] > 300]
        print(' CSV gaps > 300 ms (start ms, length ms):', gaps)
        pairs, cur = [], None
        for l in L:
            m = re.match(r'\$EV:(\d+),SNS_REC,state=(start|end),?(.*)', l)
            if m and m.group(2) == 'start':
                cur = int(m.group(1))
            elif m and cur is not None:
                pairs.append((cur, int(m.group(1)) - cur, m.group(3)))
                cur = None
        ok1 = [(a, d) for a, d, r in pairs if 'ok=1' in r]
        ok0 = [d for a, d, r in pairs if 'ok=0' in r]
        print(' recovery ok=1 (start ms, duration ms):', ok1, '| ok=0 attempts:', len(ok0),
              (min(ok0), st.median(ok0), max(ok0)) if ok0 else '')
        rs = re.findall(r'VL53L0X\[(\d)\] restart OK \(count=\d+\) restart_ms=(\d+) cfg_ms=(\d+)', ' '.join(L))
        if rs:
            by = {}
            for k, a, b in rs:
                by.setdefault(k, []).append(int(a))
            print(' restart_ms per sensor:', {k: sorted(v) for k, v in sorted(by.items())}, 'cfg_ms', sorted(int(x[2]) for x in rs))
        h = healthy(rows)
        for sg in sorted(set(s for s, v in h)):
            r = [v for s, v in h if s == sg]
            if len(r) < 3000:
                continue
            parts = []
            for k in range(6):
                x = [v[1 + k] for v in r]
                ok = [a for a in x if a < 8000]
                if len(ok) < 100:
                    parts.append('s%d none (%.1f%% 9999)' % (k, 100 - 100 * len(ok) / len(x)))
                    continue
                parts.append('s%d mean %.1f sd %.1f min %d max %d 9999 %.2f%%' % (k, st.mean(ok), st.pstdev(ok), min(ok), max(ok), 100 - 100 * len(ok) / len(x)))
            print(' segment', sg, 'healthy rows', len(r), '\n   ' + '\n   '.join(parts))


def coast():
    """Reconstruct pulses after STOP from the CSV count EMA (alpha 0.7): raw = (f - 0.3 f_prev) / 0.7."""
    for f, fw, cfg, steps in FLOOR:
        r = d1_txt(f)
        stop = next((e[0] for e in events(f) if e[1] == 'STOP'), None)
        if not r or stop is None or r[-1]['sc'] < 0.1:
            continue
        c = [x for x in csv12(f) if x['ms'] > stop]
        last_pulse, n = None, 0
        for a, b in zip(c, c[1:]):
            raw = (b['spd'] - 0.3 * a['spd']) / 0.7
            k = round(max(raw, 0) * (b['ms'] - a['ms']) / 1000 / PULSE_M)
            if k >= 1:
                n += k
                last_pulse = b['ms'] - stop
        print(f"{f}: v before STOP {r[-1]['sc']:.2f} m/s, pulses seen after first CSV row {n}, last pulse {last_pulse} ms after STOP")


if __name__ == '__main__':
    what = sys.argv[1] if len(sys.argv) > 1 else 'all'
    for name, fn in (('wheelsup', wheelsup), ('drv', drv), ('floor', floor), ('idle', idle), ('coast', coast)):
        if what in (name, 'all'):
            fn()
