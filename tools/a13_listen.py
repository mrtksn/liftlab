#!/usr/bin/env python3
"""Listen on the A13 camera board's RX and TX pads while the Mac sends it stick packets over Wi-Fi.

    .venv/bin/python tools/a13_listen.py              the whole run, about a minute; results go to captures/
    .venv/bin/python tools/a13_listen.py --wired      only the wires, no Wi-Fi: levels and what's on the lines
    .venv/bin/python tools/a13_listen.py --motion     live: the board's motion numbers while you move it (Ctrl-C ends)
    .venv/bin/python tools/a13_listen.py --record 90  the wires while the phone's app flies it: every packet that isn't motion
    .venv/bin/python tools/a13_listen.py --replay captures/a13-serial-….json      read a saved run again

Props off. The ESP32-WROOM with the signal workbench's firmware listens on GPIO34 and GPIO35, which are inputs only:
it can't drive the camera board. Wiring: GND to GND, RX pad to D34, TX pad to D35, each pad through 10 kΩ.
Never sends take-off, land or a moved throttle. It leans the sticks a little and marks the packet's spare bytes, then looks for those
bytes on the wires. The packets are in docs/a13-wifi-protocol.md.
"""
import argparse, collections, glob, importlib.util, json, socket, statistics, struct, sys, threading, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location('a13_pilot', ROOT / 'tools' / 'a13_pilot.py')
pilot = importlib.util.module_from_spec(spec); spec.loader.exec_module(pilot)

LINES = [('RX pad', 34), ('TX pad', 35)]
BAUDS = [2400, 4800, 9600, 14400, 19200, 28800, 38400, 57600, 76800, 100000, 115200, 128000, 153600, 230400, 250000, 256000,
         460800, 500000, 921600, 1000000]
SPARE = bytes.fromhex('a1b2c3d4e5162738495a')
STICKS = dict(roll=0.13, pitch=-0.15, yaw=-0.10)      # 91, 6d, 73
PHASES = [('quiet', None),                            # nothing sent: what the board says by itself
          ('neutral', dict()),
          ('sticks', STICKS),
          ('spare', dict(spare=SPARE))]

# ---- reading a line ----

def runs(cap, ch):
    """One line of a capture as (level, start µs, end µs)."""
    level, t, out = cap['initial'] >> ch & 1, 0.0, []
    for us, bits in cap['edges']:
        v = bits >> ch & 1
        if v != level: out.append((level, t, us)); level, t = v, us
    return out + [(level, t, cap['duration'])]

def decode(rs, baud, idle=1):
    """8N1 bytes as (µs, value), and how many frames had no proper stop bit."""
    bit, end, got, bad, i = 1e6 / baud, rs[-1][2], [], 0, 0
    starts = [k for k, r in enumerate(rs) if r[0] != idle and k]
    # begin after a pause of a whole byte, so the first start bit is a real one
    first = next((k for k in starts if rs[k - 1][2] - rs[k - 1][1] >= 10 * bit), starts[0] if starts else None)
    if first is None: return got, bad
    t, i = rs[first][1], first
    def at(us):
        nonlocal i
        while i < len(rs) - 1 and rs[i][2] <= us: i += 1
        return int(rs[i][0] == idle)
    while t + 9.5 * bit < end:
        i0 = i
        if at(t + bit / 2): ok = False
        else:
            v = sum(at(t + (1.5 + b) * bit) << b for b in range(8))
            ok = at(t + 9.5 * bit)
            if ok: got.append((t, v))
        if not ok: bad += 1; i = i0
        after = t + (9.4 * bit if ok else bit / 2)
        k = next((k for k in range(i, len(rs)) if rs[k][0] != idle and rs[k][1] >= after), None)
        if k is None: break
        t, i = rs[k][1], k
    return got, bad

def read_line(caps, ch, bauds=BAUDS):
    """The line's idle level, its speed (the best of bauds), and its bytes grouped into packets by the pauses between them."""
    rss = [runs(c, ch) for c in caps]
    edges = sum(len(r) - 1 for r in rss)
    high = sum(e - s for r in rss for l, s, e in r if l); total = sum(c['duration'] for c in caps)
    out = dict(edges=edges, high=high / total if total else 0, baud=None, packets=[], bytes=0, bad=0)
    if edges < 8: return out
    # a line rests at the level of its longest pauses
    out['idle'] = idle = max((e - s, l) for r in rss for l, s, e in r)[1]
    inner = sorted(e - s for r in rss for l, s, e in r[1:-1])
    if not inner: return out
    shortest = inner[len(inner) // 50]
    best = None
    for baud in bauds:
        if shortest < 0.6e6 / baud: continue          # pulses shorter than a bit: too slow a guess
        res = [decode(r, baud, idle) for r in rss]
        n, bad = sum(len(g) for g, _ in res), sum(b for _, b in res)
        if n and (best is None or bad / (n + bad) < best[0] - 0.01): best = (bad / (n + bad), baud, res, n, bad)
    if best is None: return out
    out.update(baud=best[1], bytes=best[3], bad=best[4])
    gap = 2.5 * 10e6 / best[1]
    for got, _ in best[2]:
        last = None
        for t, v in got:
            if last is None or t - last > gap: out['packets'].append([])
            out['packets'][-1].append(v); last = t
    out['packets'] = [bytes(p).hex() for p in out['packets']]
    return out

def motion(packet):
    """The board's own 14-byte packet: 77 0e, x and y (signed 16 bit), a byte, x and y again, a byte, XOR, 99. None if it's another."""
    b = bytes.fromhex(packet)
    if len(b) != 14 or b[:2] != b'\x77\x0e' or b[13] != 0x99: return None
    chk = 0
    for v in b[2:12]: chk ^= v
    return struct.unpack('<hh', b[2:6]) if chk == b[12] else None

def report(run):
    """What was on the wires, and the answers it gives. Returns the lines of text and the answers."""
    text, answers = [], {}
    for v in run.get('levels', []):
        text.append(f"{v['name']}: {v['min'] / 1000:.1f} to {v['max'] / 1000:.1f} V")
    if run.get('replies') is not None: text.append(f"Wi-Fi: {run['replies']} replies, kinds: {', '.join(run['kinds']) or 'none'}")
    for ch, (name, _) in enumerate(LINES):
        text.append(f'\n{name}')
        marks, seen = {pilot.stick_byte(v) for v in STICKS.values()}, set()      # seen: bytes there before the sticks moved
        for phase, sent in PHASES:
            caps = run['captures'].get(phase)
            if not caps: continue
            r = read_line(caps, ch)
            if r['baud'] == 115200: r['packets'] = [p.hex() for c in caps for w, p in packets(c, ch) if w != 'edge']
            if not r['baud']:
                text.append(f"  {phase:8} no serial data ({r['edges']} changes, high {r['high'] * 100:.0f} % of the time)"); continue
            text.append(f"  {phase:8} {r['baud']} baud{'' if r['idle'] else ', upside down'}, {r['bytes']} bytes, {r['bad']} bad")
            moves = [m for m in map(motion, r['packets']) if m]
            if moves: text.append(f"           {len(moves):3} × motion, x and y typically {' and '.join(str(round(statistics.median(abs(m[i]) for m in moves))) for i in (0, 1))}")
            for p, n in collections.Counter(p for p in r['packets'] if not motion(p)).most_common(6): text.append(f'           {n:3} × {p[:96]}')
            if not sent: seen |= {v for p in r['packets'] for v in bytes.fromhex(p)}
            if sent and r['bad'] < r['bytes'] / 4:
                pkt = pilot.control_packet(**sent); joined = ' '.join(r['packets'])
                if pkt[1:].hex() in joined: answers.setdefault((name, phase), 'passes the packet on as it is')
                elif phase == 'sticks' and any(marks <= set(bytes.fromhex(p)) for p in r['packets']) and not marks & seen:
                    answers[name, phase] = 'carries the sticks in another form'
                elif phase == 'spare' and SPARE[:3].hex() in joined: answers[name, phase] = 'carries the spare bytes'
    text.append('')
    if any(run['captures'].get(p) for p, sent in PHASES if sent): text += [f'{n} {a} ({p})' for (n, p), a in answers.items()] or ["None of the sent packets' marks were found on the wires."]
    return text, answers

# ---- the workbench and the board ----

class Workbench:
    """The signal workbench's firmware over USB (docs/signal-workbench.md, protocol 2)."""
    def __init__(self, port):
        self.port, self.id, self.lock = port, 0, threading.Lock()

    @classmethod
    def open(cls, name=None):
        import serial
        name = name or next(iter(sorted(glob.glob('/dev/cu.usbserial*') + glob.glob('/dev/cu.SLAB*') + glob.glob('/dev/cu.wchusb*'))), None)
        if not name: sys.exit("No ESP32 found on USB. Plug in the WROOM, or name its port with --port.")
        p = serial.Serial(port=None, baudrate=921600, timeout=0.1); p.dtr = p.rts = False; p.port = name; p.open()
        w = cls(p)
        for _ in range(5):                            # opening the port can restart the board
            try: h = w.command('hello', wait=1.5)
            except TimeoutError: continue
            if h.get('protocol') != 2: break
            return w
        sys.exit(f"{name} doesn't answer as the signal workbench. Is its firmware on this board?")

    def command(self, cmd, wait=20, **args):
        self.id += 1; got = None; end = time.monotonic() + wait
        self.port.write((json.dumps(dict(cmd=cmd, id=self.id, **args)) + '\n').encode())
        buf = b''
        while time.monotonic() < end:
            buf += self.port.readline()
            if not buf.endswith(b'\n'): continue
            line, buf = buf.decode(errors='replace'), b''
            if '@SB ' not in line: continue
            try: o = json.loads(line.split('@SB ', 1)[1])
            except ValueError: continue
            if o.get('id') != self.id: continue
            k = o['type']
            if got is None and k in ('edges', 'captureEnd', 'analogPoints', 'analogEnd'): raise RuntimeError('The start of a capture got lost on USB')
            if k == 'error': raise RuntimeError(o.get('message', o))
            if k == 'capture': got = dict(o, edges=[])
            elif k == 'edges': got['edges'] += o['edges']
            elif k == 'analog': got = dict(o, points=[])
            elif k == 'analogPoints': got['points'] += o['points']
            elif k in ('captureEnd', 'analogEnd'):
                if len(got.get('edges', got.get('points'))) != got['count']: raise RuntimeError('Part of a capture got lost on USB')
                return got
            else: return o
        raise TimeoutError(f'No answer to {cmd}')

    def levels(self):
        self.command('configure', channels=[dict(pin=p, direction='analog', attenuation=12) for _, p in LINES])
        pts = self.command('analog', hz=500, ms=1000)['points']
        return [dict(name=n, min=min(p[2 + 2 * i] for p in pts), max=max(p[2 + 2 * i] for p in pts)) for i, (n, _) in enumerate(LINES)]

    def capture(self):
        c = self.command('capture', ms=100, includeOutputs=False)
        return {k: c[k] for k in ('initial', 'duration', 'edges', 'sampleUs', 'full')}

class Sender:
    """Stick packets at the app's rate and its heartbeat. Keeps every different answer."""
    def __init__(self, host, port=pilot.CONTROL_PORT):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.s.setblocking(False)
        self.addr, self.packet, self.replies, self.kinds, self.running = (host, port), None, 0, [], True
        self.t = threading.Thread(target=self.run, daemon=True); self.t.start()

    def send(self, data):
        try: self.s.sendto(data, self.addr)
        except OSError: pass

    def run(self):
        beat = 0.0
        while self.running:
            if time.time() - beat >= 1: self.send(pilot.HEARTBEAT); beat = time.time()
            if self.packet: self.send(self.packet)
            try:
                while True:
                    k = self.s.recv(64).hex(); self.replies += 1
                    if k not in self.kinds: self.kinds.append(k)
            except OSError: pass
            time.sleep(1 / pilot.SEND_HZ)

    def stop(self):
        self.running = False; self.t.join(1); self.send(pilot.GOODBYE); self.s.close()

def listen(bench, sender=None, count=10, say=print):
    run = dict(kind='a13-serial', lines=LINES, levels=bench.levels(), captures={}, replies=None, kinds=[])
    for v in run['levels']: say(f"{v['name']}: {v['min'] / 1000:.1f} to {v['max'] / 1000:.1f} V")
    bench.command('configure', channels=[dict(pin=p, direction='in') for _, p in LINES])
    for phase, sent in PHASES:
        if sent is not None and not sender: break
        if sender: sender.packet = None if sent is None else pilot.control_packet(**sent)
        say(f'{phase} …'); time.sleep(0.3)
        run['captures'][phase] = [bench.capture() for _ in range(count)]
    if sender: run.update(replies=sender.replies, kinds=list(sender.kinds))
    return run

def watch(bench, seconds=None, say=print):
    """The motion numbers as they come, drawn as marks left and right of zero. Returns [s, x, y] rows."""
    bench.command('configure', channels=[dict(pin=p, direction='in') for _, p in LINES])
    rows, t0 = [], time.time()
    def bar(v):
        k = max(-20, min(20, round(v / 10))); return ('█' * -k).rjust(20) + '│' + ('█' * k).ljust(20)
    try:
        while seconds is None or time.time() - t0 < seconds:
            got = [m for m in map(motion, read_line([bench.capture()], 1, [115200])['packets']) if m]
            if not got: say('no motion packets'); continue
            x, y = (round(statistics.mean(m[i] for m in got)) for i in (0, 1))
            rows.append([round(time.time() - t0, 2), x, y]); say(f'x {x:5} {bar(x)}  y {y:5} {bar(y)}')
    except KeyboardInterrupt: pass
    return rows

def split(data):
    """A window's bytes as packets, pauses ignored (video makes the board pause inside a packet): (what, bytes) in order.
    motion, sticks (66 14 … 99, the app's packet), other, or edge: a piece cut off by the window."""
    out, i, loose = [], 0, 0
    def rest(end):
        if end > loose: out.append(('edge' if loose == 0 and end - loose < 20 or end == len(data) and data[loose] in b'\x77\x66' and end - loose < 20
                                    else 'other', data[loose:end]))
    while i < len(data):
        n = data[i + 1] if i + 1 < len(data) else 0
        p = data[i:i + n]
        if data[i] in b'\x77\x66' and 4 <= n == len(p) and p[-1] == 0x99:
            chk = 0
            for v in p[2:-2]: chk ^= v
            if chk == p[-2]:
                rest(i); out.append(({0x770e: 'motion', 0x6614: 'sticks'}.get(p[0] << 8 | n, 'other'), p)); i += n; loose = i; continue
        i += 1
    rest(len(data))
    return out

def packets(cap, ch):
    """What split finds on one line of a capture, at 115200 baud: the motion packets, then the rest. The board can put a whole
    motion packet inside another packet, so those come out first and what they had cut is joined again."""
    first = split(bytes(v for _, v in decode(runs(cap, ch), 115200)[0]))
    return [x for x in first if x[0] == 'motion'] + split(b''.join(p for w, p in first if w != 'motion'))

def record(bench, seconds, say=print, rows=None):
    """Both lines for a while, sending nothing. Says every packet but motion when it changes. Adds [s, capture] to rows and
    returns it."""
    bench.command('configure', channels=[dict(pin=p, direction='in') for _, p in LINES])
    rows, last, t0 = [] if rows is None else rows, {}, time.time()
    try:
        while time.time() - t0 < seconds:
            t = round(time.time() - t0, 2)
            try: cap = bench.capture()
            except (RuntimeError, TimeoutError) as e: say(f'{t:6.2f} s  skipped: {e}', flush=True); continue      # one bad window
            except OSError as e: say(f'{t:6.2f} s  the ESP32 is gone: {e}', flush=True); break                       # keep what we have
            rows.append([t, cap])
            for ch, (name, _) in enumerate(LINES):
                for what, p in packets(cap, ch):
                    if what in ('motion', 'edge') or last.get((name, p[:2])) == p: continue
                    last[name, p[:2]] = p; say(f'{t:6.2f} s  {name}  {what}  {p.hex()}', flush=True)
    except KeyboardInterrupt: pass
    return rows

def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', help="the ESP32's USB port (default: the first one found)")
    ap.add_argument('--host', default='192.168.1.1')
    ap.add_argument('--wired', action='store_true', help='only listen, send nothing over Wi-Fi')
    ap.add_argument('--motion', action='store_true', help="show the board's motion numbers live")
    ap.add_argument('--seconds', type=float, help='how long --motion runs (default: until Ctrl-C)')
    ap.add_argument('--record', type=float, metavar='SECONDS', help='record both lines while the phone sends')
    ap.add_argument('--replay', help='read a saved run again')
    a = ap.parse_args()
    if a.replay: print('\n'.join(report(json.loads(Path(a.replay).read_text()))[0])); return
    bench = Workbench.open(a.port)
    if a.motion:
        try: rows = watch(bench, a.seconds)
        finally: bench.port.close()
        out = ROOT / 'captures' / time.strftime('a13-motion-%Y-%m-%d-%H%M%S.json')
        out.write_text(json.dumps(rows)); print(f'Saved: {out.relative_to(ROOT)}'); return
    if a.record:
        rows = []
        try: record(bench, a.record, rows=rows)
        finally:                                      # whatever went wrong, what was heard is kept
            out = ROOT / 'captures' / time.strftime('a13-record-%Y-%m-%d-%H%M%S.json')
            out.write_text(json.dumps(rows)); print(f'Saved: {out.relative_to(ROOT)}, {len(rows)} windows')
            bench.port.close()
        return
    sender = None if a.wired else Sender(a.host)
    try:
        if sender:
            time.sleep(1.5)
            sender.packet = pilot.control_packet(); time.sleep(1); sender.packet = None
            if not sender.replies: sys.exit(f"The camera board doesn't answer at {a.host}. Join the drone's Wi-Fi, or use --wired.")
        run = listen(bench, sender)
    finally:
        if sender: sender.stop()
        bench.port.close()
    out = ROOT / 'captures' / time.strftime('a13-serial-%Y-%m-%d-%H%M%S.json')
    out.write_text(json.dumps(run))
    print('\n' + '\n'.join(report(run)[0]) + f'\n\nSaved: {out.relative_to(ROOT)}')

if __name__ == '__main__':
    main()
