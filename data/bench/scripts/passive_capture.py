#!/usr/bin/env python3
"""Passive UART logger: host-timestamps each line. Sends only read-only
$GET/$SNS/$SNSPROF once at start and once at end. Usage: passive_capture.py SECONDS OUT [PORT]"""
import sys, time, serial
dur = float(sys.argv[1]); out = open(sys.argv[2], 'a', buffering=1)
port = sys.argv[3] if len(sys.argv) > 3 else '/dev/ttyACM0'
s = serial.Serial(port, 115200, timeout=0.2)
buf = b''
def pump():
    global buf
    b = s.read(4096)
    if not b: return
    buf += b
    while b'\n' in buf:
        line, buf = buf.split(b'\n', 1)
        out.write('%.3f %s\n' % (time.time(), line.rstrip(b'\r').decode('latin1')))
def query(tag):
    for c in (b'$GET\n', b'$SNS\n', b'$SNSPROF\n'):
        out.write('%.3f #HOST-QUERY-%s %s\n' % (time.time(), tag, c.strip().decode()))
        s.write(c)
        t = time.time() + 1.5
        while time.time() < t: pump()
end = time.time() + dur
out.write('%.3f #START\n' % time.time())
query('START')
while time.time() < end: pump()
query('END')
out.write('%.3f #END\n' % time.time())
