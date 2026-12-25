#!/usr/bin/env python3
"""LiftLab's page to the real drone: a relay on this computer.

A browser can't send UDP, nor open a radio. The page opens a WebSocket to this program (ws://127.0.0.1:14571/lab), and
its binary messages are the datagrams of dfb_pi's lab port (--lab-port, 14562; runner/pi/lab_tap.h), each way, as they
are; its text messages are JSON: {"command": "status"} goes to dfb_pi's command port (--command-port, 14560) as a
line, and each answer comes back as {"reply": "..."}. On connecting the page gets {"lab": "HOST:PORT", "commands":
"HOST:PORT"}.

    python3 runner/ground/wifi_bridge.py --drone raspberrypi.local      (the drone's Pi)

With Wi-Fi alone (Ground -> Links) the datagrams go straight to the Pi. With another link on, the page says which
({"links": "the text of js/link.js linksText"}), and everything goes through the link program at both ends
(runner/link/dfb_link.c, docs/drone-link.md), over whichever link works: this builds it if it isn't here (cc), runs it
while the page is connected, and passes on how the links are, {"links": {"use": "wifi", "links": [...]}}.
{"links": ""} goes back to Wi-Fi alone.

The drone has one line, and two may be on it: the page, and the program that makes the map of its flight (Room Survey,
survey/live_drone.py), at ws://127.0.0.1:14571/map. What the drone says goes to both. The map program may only send its map
({"command": "space ..."}, pi/space_in.h) and ask for the cameras' pictures ('v'); it says what telemetry it needs besides the
page's ({"needs": {"hz": 10, "keep": [6 masks]}}), and is told which page is there ({"page": 3}: the third since this
started; 0: nobody, or it is quiet). The page gone, the line stays while the map program is there; the next page is another
caller for the drone, as ever.

The person's own jobs that run on the ground (docs/jobs.md) are a program of their own (runner/jobs/dfb_jobs.c), built and started here at
the page's first word to it. Its messages, and the drone's own jobs program's, start with 'j' and say who they are for (jobs/jobs_wire.h):
this passes them on. {"jobs": "why"} tells the page it can't run.

It listens on 127.0.0.1 only (--port, 14571 by default): pages on this computer, opened from LiftLab's address
(defaults/site.json), from a local server (http://localhost or 127.0.0.1, any port) or from a file, and any
--origin added. One page at a time. No page gets to /map: only a program on this computer. Python 3 alone, no packages.
"""
import argparse, base64, collections, hashlib, json, os, select, shutil, socket, struct, subprocess, sys, threading, time

def site():
    """Where this copy of LiftLab lives (defaults/site.json); without it, only the pages every bridge lets in."""
    try:
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'defaults', 'site.json')) as f: return json.load(f)
    except (OSError, ValueError): return {}


SITE = site()
BRIDGE, DRONE = SITE.get('bridge', {}), SITE.get('drone', {})
DEFAULT_PORT = BRIDGE.get('port', 14571)
LINK_PORT = DRONE.get('radioPort', 14570)                 # where the Pi's link program listens on Wi-Fi
LAB_PORT = DRONE.get('labPort', 14562)                    # pi/lab_tap.h LAB_PORT
COMMAND_PORT = DRONE.get('commandPort', 14560)            # dfb_pi --port
MAX_LAB = 2048                          # (lab datagrams: 1400 at most from the Pi, a 1 KB program piece to it)
HELLO, LOOK = 0x68, 0x76                # pi/lab_tap.h 'h', pi/cam_live.h 'v'
JOB, HUB, JOBS_GROUND, JOBS_PAGE = 0x6A, 0, 2, 3   # jobs/jobs_wire.h
HOLD = 3.0                              # [s] both hold for so long at the Pi (LAB_HOLD)
QUIET = 2.0                             # [s] a page not heard for so long: nobody is there
ORIGINS = tuple(BRIDGE.get('origins', ()))
WS_GUID = b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11'


def origin_ok(origin, extra=()):
    """The pages allowed: LiftLab's site, a local server, a file (Origin "null"), and those added."""
    if origin is None: return False
    o = origin.strip().rstrip('/')
    if o in ORIGINS or o in extra or o == 'null': return True
    for host in ('http://localhost', 'http://127.0.0.1', 'http://[::1]'):
        if o == host or (o.startswith(host + ':') and o[len(host) + 1:].isdigit()): return True
    return False


def accept_key(key):
    return base64.b64encode(hashlib.sha1(key.encode() + WS_GUID).digest()).decode()


def read_request(sock, limit=8192):
    """The HTTP upgrade request: (path, headers with lowercase names), or None."""
    data = b''
    while b'\r\n\r\n' not in data:
        chunk = sock.recv(1024)
        if not chunk or len(data) > limit: return None
        data += chunk
    head = data.split(b'\r\n\r\n', 1)[0].decode('latin-1').split('\r\n')
    parts = head[0].split(' ')
    if len(parts) < 3 or parts[0] != 'GET': return None
    headers = {}
    for line in head[1:]:
        if ':' in line:
            k, v = line.split(':', 1); headers[k.strip().lower()] = v.strip()
    return parts[1], headers


def frame(opcode, payload=b''):
    """One unmasked frame (server to page)."""
    n = len(payload)
    if n < 126: head = struct.pack('!BB', 0x80 | opcode, n)
    elif n < 65536: head = struct.pack('!BBH', 0x80 | opcode, 126, n)
    else: head = struct.pack('!BBQ', 0x80 | opcode, 127, n)
    return head + payload


class FrameReader:
    """The page's frames (masked, as RFC 6455 has a client's), from the bytes as they come."""
    def __init__(self): self.buf = b''; self.parts = b''; self.op = 0

    def feed(self, data):
        self.buf += data; out = []
        while True:
            if len(self.buf) < 2: return out
            b0, b1 = self.buf[0], self.buf[1]; fin, op, masked, n = b0 & 0x80, b0 & 0x0F, b1 & 0x80, b1 & 0x7F
            i = 2
            if n == 126:
                if len(self.buf) < 4: return out
                n = struct.unpack('!H', self.buf[2:4])[0]; i = 4
            elif n == 127:
                if len(self.buf) < 10: return out
                n = struct.unpack('!Q', self.buf[2:10])[0]; i = 10
            if not masked: raise ValueError('an unmasked frame from the page')
            if n > 2 * MAX_LAB: raise ValueError('a frame too big')
            if len(self.buf) < i + 4 + n: return out
            mask = self.buf[i:i + 4]; body = bytes(c ^ mask[k & 3] for k, c in enumerate(self.buf[i + 4:i + 4 + n]))
            self.buf = self.buf[i + 4 + n:]
            if op >= 8: out.append((op, body)); continue            # (control frames: never fragmented)
            if op: self.op = op; self.parts = body
            else: self.parts += body
            if fin: out.append((self.op, self.parts)); self.parts = b''


class Client:
    """One on the line. What it doesn't take in time is left out, the oldest first, as on a radio: a page that hangs mustn't hold
    the map up, nor the other way round."""
    MOST = 1 << 20                      # [bytes] waiting for it

    def __init__(self, sock): self.s = sock; self.r = FrameReader(); self.out = collections.deque(); self.n = 0; self.t = time.monotonic(); sock.setblocking(False)

    def put(self, op, data=b''):
        f = frame(op, data); self.out.append(f); self.n += len(f); self.flush()
        if self.n > self.MOST:
            first, *rest = self.out; left = self.MOST // 2; keep = []
            for f in reversed(rest):
                left -= len(f)
                if left > 0 or f[0] & 15 != 2: keep.append(f)   # (words are few, and said once)
            self.out = collections.deque([first] + keep[::-1]); self.n = sum(map(len, self.out))

    def say(self, **m): self.put(1, json.dumps(m).encode())

    def flush(self):
        while self.out:
            try: k = self.s.send(self.out[0])
            except BlockingIOError: return
            except OSError: self.out.clear(); self.n = 0; return   # (gone: its end is read next)
            self.n -= k
            if k < len(self.out[0]): self.out[0] = self.out[0][k:]
            else: self.out.popleft()


def needs_of(m):
    """What the map program needs of the telemetry: (how many a second at least, the six masks of values: pi/lab_tap.h 'h' 2)."""
    hz, keep = int(m.get('hz', 0)), [int(v) & 0xFFFFFFFF for v in m.get('keep', [])]
    if not 0 <= hz <= 200 or len(keep) != 6: raise ValueError('needs: hz and six masks')
    return hz, keep


def hello_with(h, needs):
    """A page's hello, with what the map program needs besides."""
    if not needs or len(h) < 4 or h[1] not in (1, 2): return h   # (an older hello: everything goes)
    hz, keep = needs; b = bytearray(h)
    if b[2] and b[2] < hz: b[2] = hz                              # (0: as fast as it comes)
    if b[1] == 2 and len(b) >= 28: struct.pack_into('<6I', b, 4, *[a | k for a, k in zip(struct.unpack_from('<6I', b, 4), keep)])
    return bytes(b)


class Line:
    """The line to the drone, and who is on it: the page, the map program, or both. One thread for all of it, for as long as
    somebody is there."""
    def __init__(self, bridge):
        self.B, self.log, self.lock, self.thread = bridge, bridge.log, threading.Lock(), None
        self.places, self.come, self.who = set(), [], {}         # the places taken, those who connect now, those on it: 'page', 'map' → Client
        self.links = Links(bridge.link, bridge.log); self.jobs = Jobs(bridge.log, self.nudge); self.u = self.q = None   # the lab port's datagrams, the commands and their replies
        self.ear, self.poke = socket.socketpair(); self.ear.setblocking(False); self.warned = 0; self.pages = 0

    # (from the threads that connect)
    def take(self, kind):
        with self.lock:
            if kind in self.places: return False
            self.places.add(kind); return True

    def free(self, kind):
        with self.lock: self.places.discard(kind)

    def join(self, kind, sock):
        with self.lock:
            self.come.append((kind, sock))
            if not self.thread: self.thread = threading.Thread(target=self.run, daemon=True); self.thread.start()
        self.nudge()

    def nudge(self):
        try: self.poke.send(b'.')
        except OSError: pass

    def end(self):
        with self.lock:
            if self.thread: self.nudge()                         # (its own thread closes what is open)
            else: self.ear.close(); self.poke.close()

    # (its own)
    def route(self, lab, commands):
        """Where the datagrams go: new sockets, so that nothing of the old way comes after (dfb_pi tells pages apart by them too)."""
        for s in (self.u, self.q):
            if s: s.close()
        self.u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.q = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for s, to in ((self.u, lab), (self.q, commands)): s.connect(to); s.setblocking(False)

    def run(self):
        while True:
            with self.lock:
                come, self.come = self.come, []
                if self.B.stopping or not (come or self.who):
                    for c in list(self.who.values()) + [Client(s) for _, s in come]: c.s.close()
                    self.who.clear(); self.places.clear(); self.links.stop(); self.jobs.stop()
                    for s in (self.u, self.q):
                        if s: s.close()
                    self.u = self.q = self.thread = None
                    if self.B.stopping: self.ear.close(); self.poke.close()
                    return
            for kind, s in come: self.came(kind, Client(s))
            clients = list(self.who.items())
            try: ready, out, _ = select.select([self.ear, self.u, self.q] + ([self.links.out] if self.links.out else []) + ([self.jobs.s] if self.jobs.s else []) + [c.s for _, c in clients], [c.s for _, c in clients if c.out], [], 0.25)
            except (OSError, ValueError): ready = out = []       # (one closed under it: it is found out below)
            if self.ear in ready: self.ear.recv(4096)
            for kind, c in clients:
                if c.s in out: c.flush()
                if c.s in ready and not self.read(kind, c): self.gone(kind)
            self.drone()
            self.work()
            self.watch(time.monotonic())

    def came(self, kind, c):
        self.who[kind] = c; to = dict(lab='%s:%d' % self.B.lab, commands='%s:%d' % self.B.commands)
        if kind == 'page':                                       # (a page is a new caller for the drone, whoever was on the line)
            self.links.stop(); self.route(self.B.lab, self.B.commands); self.hello = None; self.on = True; self.pages += 1; c.say(**to)
            if 'map' in self.who: self.who['map'].say(page=self.pages, links=None)
        else:
            if not self.u: self.route(self.B.lab, self.B.commands); self.hello = None; self.on = False
            self.needs = None; self.looked = self.hailed = -1e9; c.say(**to, page=self.pages if self.on else 0, links=self.links.state)

    def gone(self, kind):
        c = self.who.pop(kind); c.s.close(); self.free(kind); self.log('page disconnected' if kind == 'page' else 'the map program disconnected')
        if kind == 'page' and 'map' in self.who: self.on = False; self.who['map'].say(page=0)

    def read(self, kind, c):
        """What one of them says; False: it left."""
        try:
            data = c.s.recv(65536)
            if not data: return False
            for op, body in c.r.feed(data):
                c.t = time.monotonic()
                if op == 8: c.put(8, body[:2]); return False
                if op == 9: c.put(10, body); continue
                try: (self.page if kind == 'page' else self.map)(c, op, body)
                except (OSError, ValueError, TypeError, AttributeError) as e:   # (no route yet; a message that isn't a command)
                    if c.t - self.warned > 5: self.warned = c.t; self.log(f'to the drone: {e}')
        except BlockingIOError: pass
        except OSError: return False
        except ValueError as e: self.log(f'{kind}: {e}'); c.put(8, struct.pack('!H', 1002)); return False
        return True

    def page(self, c, op, body):
        if op == 2 and 0 < len(body) <= MAX_LAB:
            if body[0] == HELLO: self.hello = body; self.hail(); return
            if body[0] == LOOK and 'map' in self.who and c.t - self.looked < HOLD: return   # (the map program's pictures: one asks at a time)
            if body[0] == JOB and len(body) >= 8 and body[1] == JOBS_GROUND: self.jobs.tell(body, True); return
            self.B.counts['up'] += 1; self.u.send(body)
        elif op == 1:
            m = json.loads(body.decode('utf-8'))
            if 'links' in m:
                at = self.links.start(str(m['links'] or '')); self.route(*(at or (self.B.lab, self.B.commands))); self.tell_links(); return
            self.command(m)

    def map(self, c, op, body):
        if op == 2 and body[:1] == bytes([LOOK]) and len(body) <= 16: self.looked = c.t; self.B.counts['up'] += 1; self.u.send(body)
        elif op == 1:
            m = json.loads(body.decode('utf-8'))
            if 'needs' in m: self.needs = needs_of(m['needs']); self.hail()
            elif str(m.get('command', '')).startswith('space '): self.command(m)
            else: raise ValueError('the map program sends its map, and nothing else')
        else: raise ValueError('the map program asks for pictures, and nothing else')

    def command(self, m):
        cmd = str(m.get('command', '')).strip()
        if cmd and len(cmd) < 500 and not any(ch in cmd for ch in '\r\n\0'): self.q.send((cmd + '\n').encode())

    def hail(self):
        """The hello: the page's, with what the map needs. Without a page the map program's alone (no words: nobody reads them)."""
        self.hailed = time.monotonic(); self.B.counts['up'] += 1; self.u.send(hello_with(self.hello or b'h\1\0\1', self.needs if 'map' in self.who else None))

    def tell_links(self):
        for c in self.who.values(): c.say(links=self.links.state)

    def drone(self):
        """What the drone says, to everyone."""
        for s, much in ((self.u, MAX_LAB), (self.q, 4096)):
            for _ in range(200):
                try: d = s.recv(much)
                except BlockingIOError: break
                except OSError: continue                         # (dfb_pi isn't running there, or has no such port)
                if not d: continue
                if s is self.u: self.B.counts['down'] += 1
                if s is self.u and d[0] == JOB:                 # (the drone's jobs program, or the drone, to the ground's or the page)
                    if len(d) >= 8 and d[1] == JOBS_GROUND: self.jobs.tell(d)
                    elif len(d) >= 8 and d[1] == JOBS_PAGE and 'page' in self.who: self.who['page'].put(2, d)
                    continue
                for c in self.who.values(): c.put(2, d) if s is self.u else c.say(reply=d.decode('utf-8', 'replace').strip())
        if self.links.out and self.links.heard(): self.tell_links()

    def work(self):
        """What the ground's jobs program says: to the page, or over the line."""
        for d in self.jobs.heard():
            if d[1] == JOBS_PAGE:
                if 'page' in self.who: self.who['page'].put(2, d)
            else:
                try: self.B.counts['up'] += 1; self.u.send(d)
                except (OSError, AttributeError): pass
        if self.jobs.said is not None and 'page' in self.who: self.who['page'].say(jobs=self.jobs.said); self.jobs.said = None

    def watch(self, now):
        if 'map' not in self.who: return
        p = self.who.get('page'); on = p is not None and now - p.t < QUIET
        if on != self.on: self.on = on; self.who['map'].say(page=self.pages if on else 0)
        if p is None and now - self.hailed >= 1:                 # (the page gone: the stream goes on for the map)
            try: self.hail()
            except OSError: pass


class Bridge:
    def __init__(self, drone, port=DEFAULT_PORT, extra_origins=(), bind='127.0.0.1', log=print, lab_port=LAB_PORT, command_port=COMMAND_PORT, link_port=LINK_PORT):
        self.port = port; self.extra = tuple(o.rstrip('/') for o in extra_origins); self.bind = bind
        self.lab = (drone, lab_port); self.commands = (drone, command_port); self.link = (drone, link_port)
        self.log = log; self.counts = {'up': 0, 'down': 0}; self.stopping = False; self.line = Line(self)
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((bind, port)); self.srv.listen(4); self.port = self.srv.getsockname()[1]

    def serve_forever(self):
        while not self.stopping:
            try: c, _ = self.srv.accept()
            except OSError: break
            threading.Thread(target=self.client, args=(c,), daemon=True).start()

    def close(self):
        self.stopping = True; self.line.end()
        try: self.srv.close()
        except OSError: pass

    def refuse(self, c, code, why):
        try: c.sendall(f'HTTP/1.1 {code}\r\nContent-Type: text/plain\r\nContent-Length: {len(why)}\r\nConnection: close\r\n\r\n{why}'.encode())
        except OSError: pass
        c.close()

    def client(self, c):
        c.settimeout(5)
        try: req = read_request(c)
        except OSError: req = None
        if not req: c.close(); return
        path, h = req
        origin = h.get('origin'); path = path.split('?')[0].rstrip('/')
        if 'websocket' not in h.get('upgrade', '').lower() or 'sec-websocket-key' not in h:
            return self.refuse(c, '426 Upgrade Required', 'LiftLab Wi-Fi bridge: connect from LiftLab (Connect to drone)\n')
        if path == '/map' and origin is not None: return self.refuse(c, '403 Forbidden', 'for a program on this computer, not for a page\n')
        if path != '/map' and not origin_ok(origin, self.extra):
            self.log(f'refused a page from {origin}: not LiftLab (add it with --origin)')
            return self.refuse(c, '403 Forbidden', 'this page is not allowed\n')
        if path not in ('/lab', '/map'): return self.refuse(c, '404 Not Found', 'connect to /lab\n')
        kind = 'page' if path == '/lab' else 'map'
        if not self.line.take(kind):
            self.log(f'refused a second page from {origin}: one at a time' if kind == 'page' else 'refused a second map program: one at a time')
            return self.refuse(c, '409 Conflict', 'another page is connected\n' if kind == 'page' else 'another map program is connected\n')
        try:
            c.sendall(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                       f'Sec-WebSocket-Accept: {accept_key(h["sec-websocket-key"])}\r\n\r\n').encode())
        except OSError as e:
            self.line.free(kind); c.close(); self.log(f'{kind} connection: {e}'); return
        self.log((f'page connected ({origin})' if kind == 'page' else 'the map program connected') + f': lab {self.lab[0]}:{self.lab[1]}, commands {self.commands[0]}:{self.commands[1]}')
        self.line.join(kind, c)


def runs_here(exe):
    """Whether it is this computer's: tools/deploy_pi.sh builds the Pi's in the same place. (Without arguments both only say how to use them.)"""
    try: subprocess.run([exe], stdin=subprocess.DEVNULL, capture_output=True, timeout=5); return True
    except (OSError, subprocess.TimeoutExpired): return False


def built(folder, name, log):
    """The path of a program of runner/: built here the first time, and again when its source is newer or it is another computer's."""
    exe = os.path.join(folder, name); src = [os.path.join(folder, f) for f in os.listdir(folder) if f.endswith(('.c', '.h', '.sh')) and not f.startswith('test_')]
    if os.path.exists(exe) and os.path.getmtime(exe) >= max(os.path.getmtime(f) for f in src) and runs_here(exe): return exe
    what = {'dfb_link': 'the link program', 'dfb_jobs': 'the jobs program'}[name]
    if not shutil.which(os.environ.get('CC', 'cc').split()[0]): raise OSError(f'it needs a C compiler to build {what} (macOS: xcode-select --install)')
    r = subprocess.run(['sh', os.path.join(folder, 'build.sh')], capture_output=True, text=True)
    if r.returncode: raise OSError(f'{what} did not build: ' + (r.stderr.strip().split('\n') or [''])[0])
    log(f'built {what}'); return exe


class Jobs:
    """The ground's jobs program (runner/jobs/dfb_jobs.c): a child of this one, which ends when its input closes. It is started at the first
    word to it, beside the line: building it takes seconds, and the controls mustn't wait."""
    HERE = os.path.dirname(os.path.abspath(__file__))
    PROGRAMS = [os.path.join(HERE, 'programs.conf'), os.path.expanduser('~/.liftlab/programs.conf')]   # what may be started here: LiftLab's, and the person's own

    def __init__(self, log, nudge): self.log, self.nudge = log, nudge; self.s = self.p = self.at = self.said = None; self.busy = self.on = False; self.again = 0

    def tell(self, d, start=False):
        if self.p and self.p.poll() is not None: self.log('the jobs program ended'); self.stop(); self.again = time.monotonic() + 5
        if self.at:
            try: self.s.sendto(d, self.at)
            except OSError: pass
        elif start and not self.p and not self.busy and time.monotonic() >= self.again: self.busy = self.on = True; threading.Thread(target=self.start, daemon=True).start()

    def start(self):
        try:
            exe = built(os.path.join(self.HERE, '..', 'jobs'), 'dfb_jobs', self.log); s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('127.0.0.1', 0)); s.setblocking(False)
            args = [a for f in self.PROGRAMS for a in ('--programs', f)]
            p = subprocess.Popen([exe, 'ground', '--hub', str(s.getsockname()[1])] + args, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL); self.s, self.p, self.said = s, p, ''
            if not self.on: self.stop()                      # (everybody left meanwhile)
        except OSError as e: self.log(f'jobs: {e}'); self.said = str(e); self.again = time.monotonic() + 30
        self.busy = False; self.nudge()

    def heard(self):
        out = []
        for _ in range(200 if self.s else 0):
            try: d, at = self.s.recvfrom(MAX_LAB)
            except OSError: break
            if len(d) < 8 or d[0] != JOB: continue
            self.at = at
            if d[1] != HUB: out.append(d)
        return out

    def stop(self):
        self.on = False
        if self.p:
            try: self.p.stdin.close()
            except OSError: pass
            try: self.p.wait(5)
            except subprocess.TimeoutExpired: self.p.kill(); self.p.wait()
        if self.s: self.s.close()
        self.p = self.s = self.at = None


class Links:
    """The link program (runner/link/dfb_link.c), run while the page wants more than Wi-Fi: a child of this one, told
    its links on its input (no shell; it checks them: only devices under /dev), ended by closing it."""
    DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'link')

    def __init__(self, drone, log): self.drone = drone; self.log = log; self.p = None; self.out = None; self.state = None; self.buf = b''

    def program(self):
        """Its path: built here the first time, and again when its source is newer or it is another computer's."""
        return built(self.DIR, 'dfb_link', self.log)

    def start(self, text):
        """The links as the page has them: (lab, commands), where its datagrams go now; None: straight to the Pi."""
        self.stop()
        if not text.strip(): return None
        kinds = [l[5:].split(',')[0] for l in text.splitlines() if l.startswith('link=')]
        def no(why): self.log(f'links: {why}'); self.state = {'use': None, 'links': [{'kind': k, 'up': False, 'lq': 0, 'ms': 0, 'why': why} for k in kinds]}; return None
        try: exe = self.program()
        except OSError as e: return no(str(e))
        lines = [l for l in text.splitlines() if l.strip() and not l.startswith('drone=')]
        self.p = subprocess.Popen([exe, 'ground'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None)
        try: self.p.stdin.write(('\n'.join(lines) + f'\ndrone={self.drone[0]}:{self.drone[1]}\n\n').encode()); self.p.stdin.flush(); first = json.loads(self.p.stdout.readline() or b'{}')
        except (OSError, ValueError): first = {}
        if 'lab' not in first: self.stop(); return no(first.get('error', 'the link program did not start'))
        self.out = self.p.stdout; os.set_blocking(self.out.fileno(), False); self.buf = b''
        self.state = {'use': None, 'links': [{'kind': k, 'up': False, 'lq': 0, 'ms': 0, 'why': ''} for k in kinds]}
        self.log('links: ' + ', '.join(kinds)); return ('127.0.0.1', first['lab']), ('127.0.0.1', first['commands'])

    def heard(self):
        """What it says: 1 if the links' state is new."""
        try: d = os.read(self.out.fileno(), 65536)
        except BlockingIOError: return 0
        if not d:
            self.log('the link program ended'); self.stop(); self.state = {'use': None, 'links': [dict(l, up=False, why='the link program ended: connect again') for l in (self.state or {}).get('links', [])]}; return 1
        self.buf += d; *lines, self.buf = self.buf.split(b'\n')
        for l in lines[-1:]:
            try: self.state = json.loads(l)
            except ValueError: return 0
            return 1
        return 0

    def stop(self):
        if self.p:
            try: self.p.stdin.close()
            except OSError: pass
            try: self.p.wait(1)
            except subprocess.TimeoutExpired: self.p.kill(); self.p.wait()
            self.p.stdout.close()
        self.p = self.out = None; self.state = None


def parse_drone(s):
    try: return socket.gethostbyname(s)
    except OSError as e: raise argparse.ArgumentTypeError(f"can't find {s}: {e} (is this computer on the drone's network?)")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0], formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument('--drone', required=True, type=parse_drone, help="the drone's Pi on the Wi-Fi network: its name or address")
    ap.add_argument('--port', type=int, default=DEFAULT_PORT, help=f'where the page connects, on 127.0.0.1 ({DEFAULT_PORT})')
    ap.add_argument('--origin', action='append', default=[], help='another page address allowed to connect (repeatable)')
    ap.add_argument('--lab-port', type=int, default=LAB_PORT, help=f"dfb_pi's lab port ({LAB_PORT})")
    ap.add_argument('--command-port', type=int, default=COMMAND_PORT, help=f"dfb_pi's command port ({COMMAND_PORT})")
    ap.add_argument('--link-port', type=int, default=LINK_PORT, help=f"the Pi's link program, over Wi-Fi ({LINK_PORT})")
    a = ap.parse_args(argv)
    try: b = Bridge(a.drone, a.port, a.origin, lab_port=a.lab_port, command_port=a.command_port, link_port=a.link_port)
    except OSError as e: sys.exit(f'wifi_bridge: port {a.port}: {e}')
    print(f'LiftLab bridge: pages connect to ws://127.0.0.1:{b.port}/lab, the drone is {a.drone}. Ctrl+C stops it.', flush=True)
    def stats():
        last = dict(b.counts)
        while True:
            time.sleep(10)
            if b.counts != last: print(f"messages: {b.counts['up']} up, {b.counts['down']} down", flush=True); last = dict(b.counts)
    threading.Thread(target=stats, daemon=True).start()
    try: b.serve_forever()
    except KeyboardInterrupt: print()
    finally: b.close()


if __name__ == '__main__':
    main()
