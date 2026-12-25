#!/usr/bin/env python3
"""For tools/test_jobs_drone.js: a stand-in for the ESP32 behind a pseudo-terminal (telemetry out, the last knobs in), the bridge, with a
list of programs of the test's own, and the page's line to it. JSON lines both ways.
in:  {"tel": [floats]} what the telemetry says from now on; {"page": base64} a message of the page's; {"line": 0} the page leaves
out: {"pty": name, "port": the bridge's}; {"k": [the knobs the ESP32 has]} 20 a second; {"page": base64}; {"text": {…}}"""
import base64, json, os, struct, sys, threading, time, tty, zlib
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, '..', 'runner', 'ground'), HERE]
import wifi_bridge as W
from test_wifi_bridge import ws_connect, send
lab, command, programs = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
W.Jobs.PROGRAMS = [programs]
lock = threading.Lock(); S = {'tel': [], 'k': None}

def say(**m):
    with lock: sys.stdout.write(json.dumps(m) + '\n'); sys.stdout.flush()

master, slave = os.openpty(); tty.setraw(master); tty.setraw(slave)

def frame(kind, p):
    b = bytes([kind]) + struct.pack('<I', len(p)) + p; return b'DF' + b + struct.pack('<I', zlib.crc32(b))

def esp_tells():
    t0 = time.time(); n = 0
    while True:
        time.sleep(0.01); n += 1; v = list(S['tel'])
        if v: v[0] = n; v[1] = time.time() - t0; os.write(master, frame(0x8B, struct.pack(f'<{len(v)}f', *v)))
        if n % 5 == 0 and S['k'] is not None: say(k=S['k'])

def esp_hears():
    b = b''
    while True:
        b += os.read(master, 4096)
        while True:
            i = b.find(b'DF')
            if i < 0: b = b[-1:]; break
            b = b[i:]
            if len(b) < 7: break
            n = struct.unpack('<I', b[3:7])[0]
            if n > 70000: b = b[2:]; continue
            if len(b) < n + 11: break
            if zlib.crc32(b[2:7 + n]) != struct.unpack('<I', b[7 + n:11 + n])[0]: b = b[2:]; continue
            if b[2] == 16 and n > 4: S['k'] = list(struct.unpack(f'<{(n - 4) // 4}f', b[11:7 + n]))
            b = b[11 + n:]

def page_hears(s):
    b = b''; s.settimeout(None)
    def need(n):
        nonlocal b
        while len(b) < n:
            d = s.recv(65536)
            if not d: raise OSError
            b += d
    try:
        while True:
            need(2); op, n, at = b[0] & 15, b[1] & 127, 2
            if n == 126: need(4); n = struct.unpack('>H', b[2:4])[0]; at = 4
            elif n == 127: need(10); n = struct.unpack('>Q', b[2:10])[0]; at = 10
            need(at + n); d, b = b[at:at + n], b[at + n:]
            if op == 2 and d[:1] in (b'j', b'i'): say(page=base64.b64encode(d).decode())
            elif op == 1: say(text=json.loads(d))
    except OSError: pass

B = W.Bridge('127.0.0.1', 0, ['http://localhost:1', 'http://localhost:8767'], log=lambda m: print(m, file=sys.stderr), lab_port=lab, command_port=command); threading.Thread(target=B.serve_forever, daemon=True).start()
for f in (esp_tells, esp_hears): threading.Thread(target=f, daemon=True).start()
say(pty=os.ttyname(slave), port=B.port); line = None
for l in sys.stdin:
    m = json.loads(l)
    if 'tel' in m: S['tel'] = m['tel']
    if m.get('line') == 1: line, st = ws_connect(B.port, 'http://localhost:1', '/lab'); assert ' 101 ' in st, st; threading.Thread(target=page_hears, args=(line,), daemon=True).start()
    if m.get('line') == 0 and line: line.close(); line = None
    if 'page' in m and line:
        try: send(line, 2, base64.b64decode(m['page']))
        except OSError: pass
B.close()
