#!/usr/bin/env python3
"""The drone's link, whole: the bridge (runner/ground/wifi_bridge.py) as the page sees it, the link program at both ends
(runner/link/dfb_link.c) and a stand-in for dfb_pi, over each carrier: Wi-Fi (UDP on this computer), a serial line and
ExpressLRS (pseudo-terminals; between them what the radio does: the frames it passes on, its rate, its losses), an ESP32
radio on USB (the same, speaking its side of runner/link/esp32), MQTT (a small broker). On each: the knobs arrive and
keep coming, telemetry comes back as it was, commands are answered, a program's pieces arrive whole, and the drone hears
no knobs once the page has gone. Then two at once: the first one cut and back. And the live map with its cameras' pictures over a
long-range radio, far more than it carries: Stop, the sticks and a goal come as if they weren't there.
    python3 tools/test_link.py [wifi serial elrs espnow mqtt two map jobs]"""
import collections, json, os, pty, random, select, socket, struct, subprocess, sys, tempfile, termios, threading, time, tty
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, '..', 'runner', 'ground'), HERE]
import wifi_bridge as W
from test_wifi_bridge import ws_connect, send
EXE = os.path.join(HERE, '..', 'runner', 'link', 'dfb_link')

def udp():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('127.0.0.1', 0)); s.settimeout(0.2); return s
def free_port():
    s = udp(); p = s.getsockname()[1]; s.close(); return p
TEL = [1.5 * k + (0.25 if k % 3 else 0) for k in range(60)]

class Pi:
    """dfb_pi: its lab port and its command port."""
    def __init__(self):
        self.lab, self.cmd = udp(), udp(); self.at = None; self.knobs = collections.deque(maxlen=20000); self.ctl = []; self.pieces = {}; self.hello = 0; self.from_ = set(); self.on = True; self.said = 0; self.layers = {}; self.lines = []; self.look = 0; self.map = None; self.every = 0.025; self.jobs = []
        for f in (self.hear, self.answer, self.tell): threading.Thread(target=f, daemon=True).start()
    def hear(self):
        while self.on:
            try: b, a = self.lab.recvfrom(4096)
            except OSError: continue
            self.from_.add(a)
            if b[0] == 0x68: self.at, self.hello = a, time.time(); self.lab.sendto(b'i\x01\0\0' + struct.pack('<4I', 1024, 65536, 921600, 127), a)
            elif b[0] == 0x66 and b[1] == 16: self.knobs.append((time.time(), struct.unpack(f'<I{(len(b) - 8) // 4}f', b[4:])))
            elif b[0] == 0x66 and b[1] == 17: self.ctl.append(struct.unpack('<I', b[4:8])[0])
            elif b[0] == 0x70: self.pieces[struct.unpack('<I', b[12:16])[0]] = b[16:]
            elif b[0] == 0x76: self.look = time.time() + 3
            elif b[0] == 0x6A: self.jobs.append(b)
            elif b[0] == 0x67: self.lab.sendto(b'm\0\0\0' + b[4:12] + bytes([sum(1 << k for k in range(8) if k * 1024 in self.pieces)]), a)
    def answer(self):
        while self.on:
            try: b, a = self.cmd.recvfrom(4096)
            except OSError: continue
            if b.startswith(b'space map '): w = b.split(); self.layers.setdefault(int(w[3]), []).append(int(w[4])); continue   # (no answer: pi/space_in.h)
            if b.startswith(b'space '): self.lines.append((time.time(), b.decode().strip())); continue
            self.cmd.sendto(b'ok: ' + b, a)
    def tell(self):
        n = 0
        while self.on:
            time.sleep(self.every)
            if not self.at or time.time() - self.hello > 3: continue
            n += 1; ms = int(time.time() * 1000) & 0xFFFFFFFF; tel = struct.pack(f'<{len(TEL)}f', n * 0.025, *[v + (n % 7) * 0.5 if k % 5 == 0 else v for k, v in enumerate(TEL[1:])])
            out = [(0x8B, tel)]
            if n % 3 == 0 and time.time() < self.look:          # two cameras' pictures, compressed (runner/pi/cam_live.h)
                for cam, k in ((0, 2), (2, 2)):
                    for i in range(k): self.lab.sendto(b'V' + bytes([i, k, cam]) + struct.pack('<2I', ms, n) + bytes([n & 255]) * (1360 if i < k - 1 else 900), self.at)
            if n % 40 == 0: self.said += 1; out += [(0x8C, b'log line %d' % self.said), (0x81, b'event %d' % self.said)]
            self.lab.sendto(b'b' + bytes([len(out)]) + b'\0\0' + b''.join(struct.pack('<BBHI', t, 0, len(p), ms) + p + b'\0' * (-len(p) % 4) for t, p in out), self.at)
    def stop(self): self.on = False

class Page:
    def __init__(self, port, path='/lab'):
        self.port = port; self.s, st = ws_connect(port, 'http://localhost:1' if path == '/lab' else None, path); assert ' 101 ' in st, st
        self.tel = []; self.rec = []; self.reply = []; self.jobs = []; self.pics = {}; self.links = None; self.info = 0; self.have = None; self.k = [0.0] * 12; self.seq = 0; self.up = True; self.last = {}; self.lock = threading.Lock(); self.page = None
        for f in (self.hear, self.fly) if path == '/lab' else (self.hear,): threading.Thread(target=f, daemon=True).start()
    def send(self, op, b):
        with self.lock: send(self.s, op, b)
    def text(self, **m): self.send(1, json.dumps(m).encode())
    def fly(self):
        n = 0
        while self.up:
            if n % 20 == 0: self.hi()
            self.seq += 1; n += 1
            try: self.send(2, b'f\x10\0\0' + struct.pack(f'<I{len(self.k)}f', self.seq, *self.k))
            except OSError: return
            time.sleep(0.05)
    def hi(self): self.send(2, b'h\x01\0\0')
    def hear(self):
        b = b''
        while self.up:
            try: d = self.s.recv(65536)
            except socket.timeout: continue
            except OSError: return
            if not d: return
            b += d
            while len(b) >= 2:
                n, at = b[1] & 127, 2
                if n == 126:
                    if len(b) < 4: break
                    n, at = struct.unpack('!H', b[2:4])[0], 4
                if len(b) < at + n: break
                op, m, b = b[0] & 15, b[at:at + n], b[at + n:]; self.got(op, m)
    def got(self, op, m):
        if op == 2 and m[:1] == b'j': self.jobs.append(m); return
        if op == 1:
            j = json.loads(m); self.links = j.get('links', self.links); self.page = j.get('page', self.page)
            if 'reply' in j: self.reply.append(j['reply'])
        elif op == 2 and m[0] == 0x69: self.info += 1
        elif op == 2 and m[0] == 0x6d: self.have = m[12]
        elif op == 2 and m[0] == 0x56: self.pics.setdefault((m[3], struct.unpack('<I', m[8:12])[0]), set()).add(m[1]); self.pics[m[3]] = m[2]
        elif op == 2 and m[0] == 0x62:
            at = 4
            for _ in range(m[1]):
                t, _, n, ms = struct.unpack('<BBHI', m[at:at + 8]); p = m[at + 8:at + 8 + n]; at += 8 + n + (-n % 4)
                if t == 0x8B: self.tel.append((time.time(), struct.unpack(f'<{n // 4}f', p)))
                else: self.rec.append((t, p))
    def close(self): self.up = False; self.s.close()

def wait(f, secs):
    end = time.time() + secs
    while time.time() < end:
        if f(): return True
        time.sleep(0.02)
    return False

# ── what is between the two ends ──
def raw_pty():
    m, s = pty.openpty(); tty.setraw(s); tty.setraw(m); os.set_blocking(m, False); return m, os.ttyname(s), s
def crc8(b):
    c = 0
    for x in b:
        c ^= x
        for _ in range(8): c = (c << 1 ^ 0xD5) & 255 if c & 128 else c << 1
    return c
def cobs(p):
    out, run = bytearray(b'\0'), bytearray()
    for i, x in enumerate(p):
        if x: run.append(x)
        if not x or len(run) == 254: out += bytes([len(run) + 1]) + run; run = bytearray()
    return bytes(out + bytes([len(run) + 1]) + run + b'\0')
def uncobs(f):
    out, i = bytearray(), 0
    while i < len(f):
        c = f[i]; out += f[i + 1:i + c]; i += c
        if c < 255 and i < len(f): out.append(0)
    return bytes(out)

class Between:
    """Two pseudo-terminals, and a thread that moves what they say as the radio would."""
    def __init__(self, kind, rate, loss=0.0):
        self.kind, self.rate, self.loss, self.cut, self.on = kind, rate, loss, False, True; self.R = random.Random(5)
        self.module = {1: ('Packet Rate', '50(-117dBm);150(-112dBm);250(-108dBm);F500(-104dBm)', 0), 2: ('Telem Ratio', 'Off;1:128;1:64;1:32;1:16;1:8;1:4;1:2', 1), 3: ('TX Power', None, 0), 4: ('Max Power', '10;25;50;100', 3)}; self.writes = []
        self.g, self.gname, self._a = raw_pty(); self.d, self.dname, self._b = raw_pty(); self.rc = 0; self.bad = []; self.cfg = {}
        threading.Thread(target=self.run, daemon=True).start()
    def put(self, fd, b):
        try: os.write(fd, b)
        except BlockingIOError: pass
        except OSError: self.on = False
    def run(self):
        q = {self.g: collections.deque(), self.d: collections.deque()}; buf = {self.g: b'', self.d: b''}; other = {self.g: self.d, self.d: self.g}; room = {self.g: 0.0, self.d: 0.0}; last = time.time(); stats = 0
        while self.on:
            try: r, _, _ = select.select([self.g, self.d], [], [], 0.002)
            except OSError: return
            for fd in r:
                try: buf[fd] += os.read(fd, 4096)
                except OSError: continue
                buf[fd] = getattr(self, self.kind)(fd, buf[fd], q[fd])
            t = time.time(); dt, last = t - last, t
            for fd in q:                                        # at the radio's rate, some of it lost
                up = fd == self.g; rate = self.rate[0 if up else 1]; room[fd] = min(room[fd] + rate * dt, max(rate * 0.02, 260))
                while q[fd] and room[fd] >= len(q[fd][0]):
                    b = q[fd].popleft(); room[fd] -= len(b)
                    if not self.cut and self.R.random() >= self.loss: self.put(other[fd], b)
            if self.kind == 'elrs' and t - stats > 0.1:
                stats = t; lq = 0 if self.cut else 97; p = bytes([60, 60, lq, 10, 0, 5, 3, 60, lq, 10])
                for fd, to in ((self.g, 0xEA), (self.d, 0xC8)): self.put(fd, bytes([to, 12, 0x14]) + p + bytes([crc8(b'\x14' + p)]))
    def serial(self, fd, b, q):
        for i in range(0, len(b), 32): q.append(b[i:i + 32])
        return b''
    def elrs(self, fd, b, q):
        """The module takes frames to 0xEE: the sticks go to the receiver at once, the rest only if type and address say so."""
        while len(b) >= 2:
            n = b[1] + 2
            if b[0] not in (0xEE, 0xC8) or n < 5 or n > 64: self.bad.append(b[:8]); return b''
            if len(b) < n: break
            f, b = b[:n], b[n:]
            if crc8(f[2:-1]) != f[-1]: self.bad.append(f); continue
            up = fd == self.g
            if f[2] == 0x16:
                self.rc += 1
                if not self.cut and self.R.random() >= self.loss: self.put(self.d, b'\xc8' + f[1:])
            elif f[2] in (0x2C, 0x2D) and f[3:5] == b'\xee\xea' and up:      # its own settings (ExpressLRS lua.cpp)
                if f[2] == 0x2D: self.writes.append((self.module[f[5]][0], f[6])); continue
                if f[5] not in self.module: continue
                name, opts, v = self.module[f[5]]; d = b'\0' + (b'\x0b' + name.encode() + b'\0\xff\0' if opts is None else b'\x09' + name.encode() + b'\0' + opts.encode() + b'\0' + bytes([v, 0, opts.count(';'), 0]) + b'\0')
                k = f[6]; e = b'\x2b\xea\xee' + bytes([f[5], (len(d) + 24) // 25 - k - 1]) + d[k * 25:k * 25 + 25]; self.put(self.g, b'\xea' + bytes([len(e) + 1]) + e + bytes([crc8(e)]))
            elif f[2] >= 0x28 and f[3] == (0xC8 if up else 0xEA):
                if len(q) < 4: q.append((b'\xc8' if up else b'\xea') + f[1:])   # (its own queue is short)
            else: self.bad.append(f)
        return b
    def esp(self, fd, b, q):
        """runner/link/esp32: its settings said back, a packet over the air."""
        *frames, rest = b.split(b'\0')
        for f in filter(None, frames):
            p = uncobs(f)
            if p[:1] == b'C': self.cfg[fd] = p[1:]; self.put(fd, cobs(b'K' + p[1:]))
            elif p[:1] == b'T' and len(self.cfg) == 2 and len(q) < 16: q.append(cobs(b'R\xc8' + p[1:]))
        return rest
    def stop(self): self.on = False; time.sleep(0.02); [os.close(x) for x in (self.g, self.d, self._a, self._b)]

class Broker(threading.Thread):
    """MQTT 3.1.1, as little as the link needs."""
    def __init__(self):
        super().__init__(daemon=True); self.l = socket.create_server(('127.0.0.1', 0)); self.port = self.l.getsockname()[1]; self.subs = []; self.lock = threading.Lock(); self.start()
    def run(self):
        while True:
            c, _ = self.l.accept(); threading.Thread(target=self.serve, args=(c,), daemon=True).start()
    def serve(self, c):
        f = c.makefile('rb')
        try:
            while True:
                h = f.read(1)
                if not h: return
                n = m = 0
                while True:
                    d = f.read(1)[0]; n |= (d & 127) << m; m += 7
                    if not d & 128: break
                p = f.read(n); t = h[0] >> 4
                if t == 1: c.sendall(b'\x20\x02\0\0')
                elif t == 8:
                    with self.lock: self.subs.append((p[4:4 + struct.unpack('!H', p[2:4])[0]], c))
                    c.sendall(b'\x90\x03' + p[:2] + b'\0')
                elif t == 12: c.sendall(b'\xd0\0')
                elif t == 3:
                    k = 2 + struct.unpack('!H', p[:2])[0]; ln = bytearray(); x = len(p)
                    while True:
                        ln.append(x % 128 | (128 if x > 127 else 0)); x //= 128
                        if not x: break
                    with self.lock:
                        for topic, s in self.subs:
                            if topic == p[2:k]:
                                try: s.sendall(b'\x30' + bytes(ln) + p)
                                except OSError: pass
        except OSError: pass

fails = 0
def check(ok, what):
    global fails
    if not ok: fails += 1
    print(('  ok   ' if ok else '  FAIL ') + what, flush=True)

def flight(name, gline, dline, tel_hz, gap, slow=1, wifi_port=None, during=None, bt=None):
    """One flight over these links. tel_hz: telemetry to expect at least; gap: the longest the knobs may be away [s]."""
    print(name); pi = Pi(); T = tempfile.mkdtemp(); port = wifi_port or free_port(); txt = os.path.join(T, 'links.txt'); open(txt, 'w').write('bind=a phrase\n' + dline)
    log = open(os.path.join(T, 'log'), 'w+'); say = lambda s: log.closed or log.write(s + '\n')
    air = subprocess.Popen([EXE, 'air', txt, '--lab', '127.0.0.1:%d' % pi.lab.getsockname()[1], '--commands', '127.0.0.1:%d' % pi.cmd.getsockname()[1], '--port', str(port)], stderr=log)
    B = W.Bridge('127.0.0.1', 0, log=say, lab_port=pi.lab.getsockname()[1], command_port=pi.cmd.getsockname()[1], link_port=port)
    threading.Thread(target=B.serve_forever, daemon=True).start(); p = None
    try:
        p = Page(B.port); p.text(links='bind=a phrase\n' + gline)
        check(wait(lambda: p.info and p.tel and p.links and p.links['use'], 8 * slow), f'the page hears the drone, over {p.links and p.links["use"]}')
        time.sleep(1.5 * slow); n0 = len(p.tel); t0 = time.time(); pi.knobs.clear()
        for k in range(int(20 * 3 * slow)): p.k[0] = k * 0.01; p.k[3] = -k; time.sleep(0.05)
        end = time.time(); want = tuple(struct.unpack('<12f', struct.pack('<12f', *p.k)))
        check(wait(lambda: pi.knobs and pi.knobs[-1][1][1:] == want, 2 * slow), 'the sticks end where the page has them')
        t = [a for a, _ in list(pi.knobs) if a <= end]; worst = max([b - a for a, b in zip(t, t[1:])] + [0 if t else 99])
        seqs = [k[0] for _, k in list(pi.knobs)]
        check(len(t) > 45 * slow and worst < 0.4 and seqs == sorted(seqs), f'knob frames at dfb_pi: {len(t) / (end - t0):.0f} a second, {worst * 1000:.0f} ms apart at most')
        distinct = [a for (a, k), (_, j) in zip(list(pi.knobs)[1:], list(pi.knobs)) if k[1:] != j[1:]]; stuck = max([b - a for a, b in zip(distinct, distinct[1:])] + [0 if distinct else 99])
        check(stuck < gap, f'a moving stick moves there too, {stuck * 1000:.0f} ms apart at most')
        hz = (len(p.tel) - n0) / (time.time() - t0); f = p.tel[-1][1] if p.tel else ()
        check(hz >= tel_hz and len(f) == 60 and all(abs(f[k] - (TEL[k] + (round(f[0] / 0.025) % 7) * 0.5 * ((k - 1) % 5 == 0))) < 0.03 for k in range(1, 60)), f'telemetry {hz:.1f} a second, as it was said')
        p.text(command='status'); check(wait(lambda: 'ok: status' in p.reply, 2 * slow), 'a command is answered')
        p.send(2, b'f\x11\0\0' + struct.pack('<I', 2)); check(wait(lambda: pi.ctl == [2], 2 * slow), 'a control frame arrives, once')
        if during: during(p, pi)
        img = random.Random(1).randbytes(2500)
        for o in range(0, len(img), 1024): p.send(2, b'p\0\0\0' + struct.pack('<3I', 7, len(img), o) + img[o:o + 1024])
        def ask():                                              # (as the page does: what is missing, until nothing is)
            p.send(2, b'g\0\0\0' + struct.pack('<2I', 7, len(img))); return wait(lambda: p.have == 7, slow)
        check(any(ask() for _ in range(10 * slow)) and b''.join(pi.pieces[k] for k in sorted(pi.pieces)) == img, 'a program of 2.5 KB arrives whole')
        check(wait(lambda: any(t == 0x8C for t, _ in p.rec) and sum(t == 0x81 for t, _ in p.rec) > 2, 4 * slow), 'the program\'s lines and events come')
        t0 = time.time(); p.close(); p = None; time.sleep(1.2); n = [a for a, _ in list(pi.knobs) if a > t0 + 0.9]
        check(not n, f'the page gone: the knobs stop within {max([a for a, _ in list(pi.knobs)] + [0]) - t0:.2f} s')
        if pi.map:
            k = len(pi.map.tel); m = pi.map; m.text(command='space goal none'); check(wait(lambda: pi.lines[-1][1] == 'space goal none', 2) and wait(lambda: len(m.tel) > k + 10, 4) and m.page == 0, 'the map program knows, and stays on the line without it')
        if bt: check(not bt.bad, 'the radio is sent only what it passes on' + (f' ({bt.bad[:2]})' if bt.bad else ''))
        p = Page(B.port); p.text(links='bind=a phrase\n' + gline); was = len(pi.from_); n = len(pi.knobs)
        check(wait(lambda: p.tel and len(pi.knobs) > n and len(pi.from_) > was, 8 * slow), 'and again: a new page is a new caller for dfb_pi')
    finally:
        if fails: log.flush(); log.seek(0); print(log.read()[-1500:])
        if p: p.close()
        if pi.map: pi.map.close()
        pi.stop(); B.close(); air.terminate(); air.wait(); log.close()

def beside_the_map(p, pi):
    """What Navigation adds, by the map program on the page's line (survey/live_drone.py): 13 layers of 280 bytes four times a second, and
    two cameras' pictures down. It stays on the line when the page goes (flight): the knobs stop all the same."""
    on, no, said = [True], [0], {}; pi.every = 0.1; m = pi.map = Page(p.port, '/map')
    def lines():
        while on[0]:
            for k in range(-3, 10): no[0] += 1; said[k] = no[0]; m.text(command=f'space map 15 {k} {no[0]} 7 ' + 'x' * 250)
            m.text(command='space body 0.30 0.10 1 2 3 4 5'); m.send(2, b'v\x04\x80\0\1'); time.sleep(0.25)
    th = threading.Thread(target=lines); th.start(); time.sleep(2); pi.knobs.clear(); pi.layers.clear(); m.pics.clear(); n0 = len(p.tel); t0 = time.time(); worst = goal = 0
    for k in range(8):
        n = len(pi.ctl); t = time.time(); p.send(2, b'f\x11\0\0' + struct.pack('<I', 1)); wait(lambda: len(pi.ctl) > n, 2); worst = max(worst, time.time() - t)
        t = time.time(); line = f'space goal {k}.00 1.00'; m.text(command=line); wait(lambda: any(l == line for _, l in pi.lines), 2); goal = max(goal, time.time() - t); p.k[0] = k; time.sleep(0.5)
    dt = time.time() - t0; t = [a for a, _ in list(pi.knobs)]; gap = max(b - a for a, b in zip(t, t[1:])); on[0] = False; th.join()
    check(worst < 0.45, f'Stop beside the live map: {worst * 1000:.0f} ms at most'); check(goal < 0.45, f'where to go: {goal * 1000:.0f} ms at most'); check(gap < 0.4, f'the knobs beside it: {gap * 1000:.0f} ms apart at most')
    check(len(p.tel) - n0 > 7 * dt and len(m.tel) > 7 * dt, f'telemetry beside it: {(len(p.tel) - n0) / dt:.0f} a second, to the page and the map program'); got = sum(map(len, pi.layers.values())) / dt
    whole = {c: sum(len(v) == m.pics[c] for k, v in list(m.pics.items()) if isinstance(k, tuple) and k[0] == c) / dt for c in (0, 2)}
    check(got > 8 and all(v == sorted(v) for v in pi.layers.values()), f'the map: {got:.0f} lines a second, never an older one after a newer'); check(min(whole.values()) > 1, f'pictures: {whole[0]:.1f} and {whole[2]:.1f} whole ones a second')
    check(wait(lambda: all(pi.layers.get(k, [0])[-1] == v for k, v in said.items()), 5), 'the newest of each layer comes'); wait(lambda: not any(time.time() - a < 1 for a, l in pi.lines), 3)
    for k in range(-3, 10): m.text(command=f'space map 15 {k} {no[0] + 1} 7 ' + 'x' * 250)
    m.text(command='space off'); check(wait(lambda: pi.lines[-1][1] == 'space off', 2), 'navigation off comes'); n = sum(map(len, pi.layers.values())); time.sleep(1.5); check(sum(map(len, pi.layers.values())) - n <= 1, 'and no more of the map after it'); pi.every = 0.025
    check(m.page == 1 and m.links and m.links['use'] == 'espnow', 'the map program knows that the page is there, and which link carries it')

def beside_the_jobs(p, pi):
    """The person's own jobs over a slow radio (runner/jobs/jobs_wire.h): eight values' groups at 50 a second down, two up, how they do, and
    their code while all that goes on. The knobs are as smooth as without; each value comes in turn, never an older one after a newer."""
    on, up, down = [True], {}, {}; pi.jobs = []; no = [0]; sent = {}
    def V(to, frm, group, k): return b'j' + bytes([to]) + b'V' + bytes([frm]) + struct.pack('<IHBB', k, 0, 1, group) + struct.pack('<16f', *[k] * 16)
    def drone():
        while on[0]:
            no[0] += 1
            for g in range(8): sent[g] = no[0]; pi.at and pi.lab.sendto(V(3, 4, g, no[0]), pi.at)
            if no[0] % 20 == 0 and pi.at: pi.lab.sendto(b'j\x03S\x01' + struct.pack('<I', no[0]) + b'\1' * 200, pi.at)
            time.sleep(0.02)
    def page():
        k = 0
        while on[0]:
            k += 1
            for g in (8, 10): p.send(2, V(1, 3, g, k))
            time.sleep(0.02)
    T = [threading.Thread(target=f) for f in (drone, page)]; [t.start() for t in T]; time.sleep(1); pi.knobs.clear(); p.jobs.clear(); pi.jobs.clear(); n0 = len(p.tel); t0 = time.time()
    code = random.Random(2).randbytes(6000)
    for o in range(0, len(code), 1024): p.send(2, b'j\x01P\x03' + struct.pack('<3I', 9, len(code), o) + code[o:o + 1024])
    for k in range(80): p.k[0] = k; time.sleep(0.05)
    dt = time.time() - t0; t = [a for a, _ in list(pi.knobs)]; gap = max(b - a for a, b in zip(t, t[1:])); jobs = list(p.jobs); up = [b for b in list(pi.jobs) if b[2:3] == b'V']
    check(wait(lambda: len({b[12:16] for b in list(pi.jobs) if b[2:3] == b'P'}) == 6, 8), 'their code arrives whole beside it all'); on[0] = False; [t.join() for t in T]
    of = lambda L, g: [struct.unpack('<I', b[4:8])[0] for b in L if b[2:3] == b'V' and b[11] == g]; got = [of(jobs, g) for g in range(8)]; went = [of(up, g) for g in (8, 10)]
    check(gap < 0.4, f'the knobs beside the jobs: {gap * 1000:.0f} ms apart at most'); check(len(p.tel) - n0 > 5 * dt, f'telemetry beside them: {(len(p.tel) - n0) / dt:.0f} a second')
    check(all(x == sorted(x) for x in got + went), 'never an older value after a newer'); lo, hi = min(map(len, got)) / dt, max(map(len, got)) / dt; check(lo > 3 and hi < 3 * lo, f'each in turn: {lo:.0f} to {hi:.0f} a second down, {min(map(len, went)) / dt:.0f} up')
    check(sum(b[2:3] == b'S' for b in jobs) > 2, 'and how they do'); check(wait(lambda: all(of(list(p.jobs), g)[-1:] == [sent[g]] for g in range(8)), 4), 'the newest of each comes')

def radios():
    """The stand-in radios alone, for tools/test_link_live.cjs: a broker, and ExpressLRS between two ports, until the input ends."""
    b = Between('elrs', (1500, 1500), 0.02); print(json.dumps({'broker': f'127.0.0.1:{Broker().port}/drone', 'ground': b.gname, 'port': b.dname}), flush=True)
    for line in sys.stdin: b.cut = line.strip() == 'cut'
    b.stop()

def main():
    if sys.argv[1:] == ['--radios']: return radios()
    subprocess.run(['sh', os.path.join(HERE, '..', 'runner', 'link', 'build.sh')], check=True, capture_output=True)
    want = sys.argv[1:] or ['wifi', 'serial', 'elrs', 'espnow', 'mqtt', 'two', 'map', 'jobs']
    if 'wifi' in want: flight('Wi-Fi', 'link=wifi\n', 'link=wifi\n', 20, 0.25)
    if 'serial' in want:
        b = Between('serial', (5760, 5760), 0.01); flight('a serial line, 57600 baud', f'link=serial,{b.gname},baud=57600,half=0\n', f'link=serial,{b.dname},baud=57600,half=0\n', 5, 0.6, bt=b); b.stop()
        b = Between('serial', (11520, 11520)); flight('a serial line, one way at a time', f'link=serial,{b.gname},baud=115200,half=1\n', f'link=serial,{b.dname},baud=115200,half=1\n', 5, 0.6, bt=b); b.stop()
    if 'elrs' in want:
        b = Between('elrs', (450, 450), 0.02); s = 'link=elrs,%s,rate=250,ratio=2,power=100\n'; flight('ExpressLRS, 250 Hz, 1:2', s % b.gname, s % b.dname, 0.3, 1.6, slow=3, bt=b); check(b.writes[:2] == [('Packet Rate', 2), ('Telem Ratio', 7)] and all(w[0] != 'Max Power' for w in b.writes), f'the module is set to them, and only what differs ({b.writes})'); b.stop()
    if 'espnow' in want:
        b = Between('esp', (40000, 40000), 0.03); s = 'link=espnow,%s,channel=6,lr=0\n'; flight('an ESP32 radio', s % b.gname, s % b.dname, 15, 0.3, bt=b)
        check(len(b.cfg) == 2 and {x.split()[1] for x in b.cfg.values()} == {b'ground', b'air'} and len({x.split()[2] for x in b.cfg.values()}) == 1 and b'phrase' not in b''.join(b.cfg.values()), 'each ESP32 is told its end, one key, not the phrase'); b.stop()
    if 'mqtt' in want:
        s = f'link=mqtt,127.0.0.1:{Broker().port}/drone\n'; flight('MQTT', s, s, 15, 0.3)
    if 'two' in want:
        b = Between('esp', (40000, 40000), 0.02); s = 'link=espnow,%s,channel=6,lr=0\nlink=serial,%s,baud=57600,half=0\n'; c = Between('serial', (5760, 5760))
        def cut(p, pi):
            b.cut = True; t0 = time.time(); ok = wait(lambda: p.links['use'] == 'serial', 3); time.sleep(1.5)
            t = [a for a, _ in list(pi.knobs) if a > t0 - 0.2]; worst = max(y - x for x, y in zip(t, t[1:])); tel = sum(a > t0 + 1 for a, _ in p.tel)
            check(ok and worst < 0.6 and tel > 2 and not p.links['links'][0]['up'], f'the first link cut: the other carries on ({worst * 1000:.0f} ms without knobs)')
            b.cut = False; check(wait(lambda: p.links['use'] == 'espnow', 6), 'it works again: it is used again')
        flight('two links', s % (b.gname, c.gname), s % (b.dname, c.dname), 15, 0.4, during=cut); b.stop(); c.stop()
    if 'map' in want:
        b = Between('esp', (12500, 12500), 0.05); s = 'link=espnow,%s,channel=6,lr=1\n'; 
        def late(p, pi):
            beside_the_map(p, pi); n = len(pi.ctl); ctl = lambda k: p.send(2, b'f\x11\0\0' + struct.pack('<I', k))
            b.cut = True; time.sleep(0.05); ctl(3); ctl(2); time.sleep(0.15); ctl(1); time.sleep(0.1); b.cut = False; check(wait(lambda: 1 in pi.ctl[n:], 3), 'Stop after a Run the radio lost'); time.sleep(1.5); check(pi.ctl[n:] == [1], f'and the Run never comes after it ({pi.ctl[n:]})')
        flight('an ESP32 radio, long range, and the live map', s % b.gname, s % b.dname, 15, 0.4, during=late); b.stop()
    if 'jobs' in want:
        b = Between('esp', (12500, 12500), 0.05); s = 'link=espnow,%s,channel=6,lr=1\n'; flight('an ESP32 radio, long range, and jobs of one\'s own', s % b.gname, s % b.dname, 15, 0.4, during=beside_the_jobs); b.stop()
    print(f'{fails} FAILED' if fails else 'the link: ok'); sys.exit(fails != 0)
if __name__ == '__main__': main()
