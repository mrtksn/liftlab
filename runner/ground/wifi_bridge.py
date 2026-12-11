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

It listens on 127.0.0.1 only (--port, 14571 by default): pages on this computer, opened from LiftLab's address
(defaults/site.json), from a local server (http://localhost or 127.0.0.1, any port) or from a file, and any
--origin added. One page at a time. Python 3 alone, no packages.
"""
import argparse, base64, hashlib, json, os, select, shutil, socket, struct, subprocess, sys, threading, time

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


class Bridge:
    def __init__(self, drone, port=DEFAULT_PORT, extra_origins=(), bind='127.0.0.1', log=print, lab_port=LAB_PORT, command_port=COMMAND_PORT, link_port=LINK_PORT):
        self.port = port; self.extra = tuple(o.rstrip('/') for o in extra_origins); self.bind = bind
        self.lab = (drone, lab_port); self.commands = (drone, command_port); self.link = (drone, link_port)
        self.log = log; self.busy = threading.Lock(); self.counts = {'up': 0, 'down': 0}
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((bind, port)); self.srv.listen(4); self.port = self.srv.getsockname()[1]
        self.stopping = False

    def serve_forever(self):
        while not self.stopping:
            try: c, _ = self.srv.accept()
            except OSError: break
            threading.Thread(target=self.client, args=(c,), daemon=True).start()

    def close(self):
        self.stopping = True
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
        origin = h.get('origin')
        if 'websocket' not in h.get('upgrade', '').lower() or 'sec-websocket-key' not in h:
            return self.refuse(c, '426 Upgrade Required', 'LiftLab Wi-Fi bridge: connect from LiftLab (Connect to drone)\n')
        if not origin_ok(origin, self.extra):
            self.log(f'refused a page from {origin}: not LiftLab (add it with --origin)')
            return self.refuse(c, '403 Forbidden', 'this page is not allowed\n')
        if path.split('?')[0].rstrip('/') != '/lab': return self.refuse(c, '404 Not Found', 'connect to /lab\n')
        if not self.busy.acquire(blocking=False):
            self.log(f'refused a second page from {origin}: one at a time')
            return self.refuse(c, '409 Conflict', 'another page is connected\n')
        try:
            c.sendall(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                       f'Sec-WebSocket-Accept: {accept_key(h["sec-websocket-key"])}\r\n\r\n').encode())
            c.settimeout(None)
            self.log(f'page connected ({origin}): lab {self.lab[0]}:{self.lab[1]}, commands {self.commands[0]}:{self.commands[1]}')
            self.relay(c)
        except OSError as e:
            self.log(f'page connection: {e}')
        finally:
            self.busy.release()
            try: c.close()
            except OSError: pass
            self.log('page disconnected')

    def relay(self, c):
        """Binary messages are lab datagrams both ways; text messages are commands and their replies, and the links."""
        u = q = None; links = Links(self.link, self.log)
        def route(lab, commands):
            """Where the datagrams go: new sockets, so that nothing of the old way comes after (dfb_pi tells pages apart by them too)."""
            nonlocal u, q
            for s in (u, q):
                if s: s.close()
            u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); q = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); u.connect(lab); q.connect(commands)
        def say(**m): c.sendall(frame(1, json.dumps(m).encode()))
        try:
            route(self.lab, self.commands)
            say(lab=f'{self.lab[0]}:{self.lab[1]}', commands=f'{self.commands[0]}:{self.commands[1]}')
            r = FrameReader(); warned = 0
            while True:
                ready, _, _ = select.select([x for x in (c, u, q, links.out) if x], [], [], 1.0)
                if c in ready:
                    data = c.recv(65536)
                    if not data: return
                    for op, body in r.feed(data):
                        if op == 8: c.sendall(frame(8, body[:2])); return
                        if op == 9: c.sendall(frame(10, body)); continue
                        try:
                            if op == 2 and 0 < len(body) <= MAX_LAB: u.send(body); self.counts['up'] += 1
                            elif op == 1:
                                m = json.loads(body.decode('utf-8'))
                                if 'links' in m:
                                    at = links.start(str(m['links'] or ''))
                                    route(*(at or (self.lab, self.commands))); say(links=links.state); continue
                                cmd = str(m.get('command', '')).strip()
                                if cmd and len(cmd) < 500 and not any(ch in cmd for ch in '\r\n\0'): q.send((cmd + '\n').encode())
                        except (OSError, ValueError, AttributeError) as e:   # (no route yet; a message that isn't a command)
                            if time.monotonic() - warned > 5: warned = time.monotonic(); self.log(f'to the drone: {e}')
                        if u not in ready and q not in ready: continue
                        ready = [x for x in ready if x in (u, q, links.out)]   # (the sockets may be new ones now)
                if u in ready:
                    try: d = u.recv(MAX_LAB)
                    except OSError: d = b''                      # (dfb_pi isn't running there, or has no lab port)
                    if d: c.sendall(frame(2, d)); self.counts['down'] += 1
                if q in ready:
                    try: d = q.recv(4096)
                    except OSError: d = b''
                    if d: say(reply=d.decode('utf-8', 'replace').strip())
                if links.out and links.out in ready and links.heard(): say(links=links.state)
        except ValueError as e:
            self.log(f'page: {e}')
            try: c.sendall(frame(8, struct.pack('!H', 1002)))
            except OSError: pass
        finally:
            links.stop(); u.close(); q.close()


class Links:
    """The link program (runner/link/dfb_link.c), run while the page wants more than Wi-Fi: a child of this one, told
    its links on its input (no shell; it checks them: only devices under /dev), ended by closing it."""
    DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'link')

    def __init__(self, drone, log): self.drone = drone; self.log = log; self.p = None; self.out = None; self.state = None; self.buf = b''

    def program(self):
        """Its path: built here the first time, and again when its source is newer."""
        exe = os.path.join(self.DIR, 'dfb_link'); src = [os.path.join(self.DIR, f) for f in os.listdir(self.DIR) if f.endswith(('.c', '.h', '.sh')) and not f.startswith('test_')]
        if os.path.exists(exe) and os.path.getmtime(exe) >= max(os.path.getmtime(f) for f in src): return exe
        if not shutil.which(os.environ.get('CC', 'cc').split()[0]): raise OSError('it needs a C compiler to build the link program (macOS: xcode-select --install)')
        r = subprocess.run(['sh', os.path.join(self.DIR, 'build.sh')], capture_output=True, text=True)
        if r.returncode: raise OSError('the link program did not build: ' + (r.stderr.strip().split('\n') or [''])[0])
        self.log('built the link program'); return exe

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
