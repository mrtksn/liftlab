"""The drone whose flight is mapped live, and what passes between it and its map (live_flight.py): this conducts the live map.

In comes what the drone says of itself (its telemetry) and its cameras' pictures, as the datagrams its Pi sends (runner/pi/lab_tap.h
'b', runner/pi/cam_live.h 'V'). Out go the light map around it, how much room it needs and where it is to go: lines, "space ..."
(runner/nav/near_core.h). Who carries them:
  Bridge    the connected drone's: runner/ground/wifi_bridge.py, on the line that LiftLab's page has to it. No page is needed for the
            map: the tab may sleep, be loaded again or closed
  ByPage    the simulated drone's and a flight log's: they are in the page. It passes the same datagrams on, and takes the lines
A page only says what the drone doesn't (Brief: its design), shows what comes of it (LiveDrone.state) and gives the goal.

A flight's map begins when the drone lifts off, for its frame does. First whatever map it still has must be gone: it says so.
Where it goes is up to the page that sent it there. With nobody at that page who could stop it, it goes nowhere: the goal is taken back.
"""
import base64
import collections
import json
import os
import socket
import struct
import sys
import threading
import time
import traceback
import urllib.parse
import uuid

import cv2
import numpy as np

from live_cameras import Ways, checked

HEAD, SENSORS, SHOWN = 11, 21, 32        # floats of a telemetry record before s, of s, and at most of what its program shows (runner/fc/rt_core.h RT_T_)
FLAGS, PROGRAM, N_OUT, N_SHOW = 2, 8, 9, 10
FC, FC_KEPT, PI, PI_KEPT = 0x8B, 0xA8, 0xA4, 0xA9    # the flight controller's records, and the Pi program's; _KEPT: with values left out
LINK_AGE = 1                             # which of the Pi's s says how long no page has been heard [s]
AGAIN = 2.                               # [s] a time this much before the last: its clock began again. Less: a late datagram
MADE = 100                               # a camera's number from here on: its pictures are made by the page (js/live-map.js), not the Pi's
MOST = 12                                # cameras
OFTEN = 10                               # times a second its word is needed, at least
ALONE = 1.                               # [s] the drone hasn't heard its page for so long: nobody is there
DROP, OVER = 10., 60.                    # [s] nobody there: a goal is given up for good; the map too, once it is down or silent
FORGET = 600.                            # [s] a page that has the drone not heard for so long: over
NOWHERE, SURE = 10, 9                    # so often it is told that it goes nowhere, until it says so itself; that counts once fewer than SURE are left (it was told twice)
SIXTEEN = np.arange(16)*np.pi/8          # the directions a camera may look, for `space body`


def numbers(value, n, name, most=1e4):
    out = np.asarray(value, float) if isinstance(value, (list, tuple)) else np.empty(0)
    if out.shape != (n,) or not np.isfinite(out).all() or np.abs(out).max(initial=0) > most:
        raise ValueError(f"{name}: {n} numbers")
    return out


def mount(head):
    """How a camera sits on the drone: (its axes → the drone's, where [m])."""
    turn = numbers(head.get("turn"), 9, "turn", 1.01).reshape(3, 3)
    if np.abs(turn@turn.T - np.eye(3)).max() > .02 or np.linalg.det(turn) < 0:
        raise ValueError("turn is no rotation")
    return turn, numbers(head.get("at", [0, 0, 0]), 3, "at", 20)


def bends(head):
    """How a camera's lens bends: live_track.Lens's k, or "?"."""
    k = head.get("k", "?")
    return k if k is None or k == "?" else float(numbers([k], 1, "k", .5)[0])


def looks(cams):
    """Which way the cameras look, level: a bit for each of the 16 directions round the drone's nose (near_core.h `body`), those
    well inside a picture. On its way the drone turns until one of them sees where it flies. cams: (turn, how wide a picture is by
    its middle's scale [rad], k)."""
    bits = 0
    ahead = np.stack([np.cos(SIXTEEN), np.sin(SIXTEEN)], 1)
    for turn, wide, k in cams:
        half = np.arctan(wide/2) if k is None else wide/2
        x, y, z = (ahead@turn[:2]).T
        seen = (z > .1) & (np.abs(np.arctan2(x, z)) < max(.2, half - .6)) & (np.abs(np.arctan2(y, z)) < .7*half)
        bits |= int((seen << np.arange(16)).sum())
    return bits


# What the page says of the design --------------------------------------------------------------------------------------------
class Brief:
    """What the drone doesn't say of itself (js/live-map.js liveBrief): dict(
      room: [how far from its middle nothing may be, half its height with that] [m],
      shows: which of its program's values are what: fc, pi: how many the flight controller's and the Pi's program show; roll, pitch:
        among the flight controller's, and unit (1 of theirs [rad]); when: [which, what] says that they hold, or None;
        x, y, z, heading, range, sure: among the Pi's (range, sure: None if it shows none). None: its program doesn't say where it is,
      program: the id of the one it must run, or None,
      beam, sits: which way the rangefinder looks, in the drone's axes, and where it is on it,
      cams: those whose pictures come along: [dict(n: the camera's number, cam: its name, rad: how wide a picture one pixel wide is
        by its lens (a picture may say otherwise), k: how it bends (None: not; left out: not known), turn, at)]; 0, the one that looks
        down, says itself how it sits,
      streams: those that come by themselves (live_flight.py),
      hz, width, quality: the pictures to ask for; on: the kinds of link that are to carry them,
      say [s]: how often its room and its goal are said again)."""
    def __init__(self, said):
        if not isinstance(said, dict):
            raise ValueError("A brief says what the design has")
        self.room = numbers(said.get("room"), 2, "room", 3)
        if self.room.min() <= 0:
            raise ValueError("room: more than nothing")
        S = said.get("shows")
        self.shows = None if S is None else {k: self.index(S, k) for k in ("fc", "pi", "roll", "pitch", "x", "y", "z", "heading", "range", "sure")}
        self.unit, self.when = np.pi/180, None
        if S is not None:
            if any(self.shows[k] is None for k in ("fc", "pi", "roll", "pitch", "x", "y", "z", "heading")):
                self.shows = None
            self.unit = float(numbers([S.get("unit", self.unit)], 1, "unit", 1)[0])
            if S.get("when") is not None:
                which, what = numbers(S["when"], 2, "when")
                self.when = self.index(dict(when=which), "when"), float(what)
        self.program = None if said.get("program") is None else int(said["program"])
        self.beam = numbers(said.get("beam", [0., 0., -1.]), 3, "beam", 1.01).tolist()
        self.sits = numbers(said.get("sits", [0., 0., 0.]), 3, "sits", 20).tolist()
        cams, self.streams = said.get("cams") or [], said.get("streams") or []
        if len(cams) + len(self.streams) > MOST:
            raise ValueError("Too many cameras")
        self.cams = {}
        for c in cams:
            n = int(c["n"])
            if not 0 <= n < 256:
                raise ValueError("A camera's number is 0 to 255")
            turn, at = mount(c) if n else (None, None)
            self.cams[n] = dict(cam=str(c["cam"]), k=bends(c), rad=float(numbers([c.get("rad") or 0], 1, "rad", 6)[0]), turn=turn, at=at)
        for c in self.streams:
            mount(c), bends(c), checked(c.get("url")), numbers([c.get("rad")], 1, "rad", 6)
        self.hz = float(np.clip(float(said.get("hz", 4)), .5, 10))
        self.width, self.quality = int(np.clip(int(said.get("width", 160)), 32, 1280)), int(np.clip(int(said.get("quality", 80)), 0, 100))
        self.on = [str(k) for k in said.get("on") or []]
        self.say = float(np.clip(float(said.get("say", 2)), .5, 10))

    @staticmethod
    def index(S, k):
        v = S.get(k)
        if v is None:
            return None
        if not 0 <= int(v) <= SHOWN:
            raise ValueError(f"{k}: which of the shown values")
        return int(v)

    def needs(self):
        """What must come of its telemetry, whatever the page left out (runner/ground/wifi_bridge.py)."""
        S, bits = self.shows, lambda *which: sum(1 << k for k in {k for k in which if k is not None and k < 32})
        if S is None:
            return dict(hz=0, keep=[0]*6)
        return dict(hz=OFTEN, keep=[0, 0, bits(S["roll"], S["pitch"], self.when and self.when[0]), bits(0, LINK_AGE), 0, bits(*(S[k] for k in ("x", "y", "z", "heading", "range", "sure")))])


# What the drone says ---------------------------------------------------------------------------------------------------------
def records(d):
    """A batch's records: (type, when by the Pi's clock [s], its bytes)."""
    at = 4
    for _ in range(d[1]):
        if at + 8 > len(d):
            return
        kind, n, ms = struct.unpack_from("<BxHI", d, at)
        if at + 8 + n > len(d):
            return
        yield kind, ms/1000, d[at + 8:at + 8 + n]
        at += 8 + (n + 3 & ~3)


def telemetry(kind, raw):
    """A telemetry record: (flags, the program's id, s, what it shows), what was left out as NaN; None: it isn't whole."""
    if len(raw) % 4 or len(raw) < 4*(HEAD + 6):
        return None
    f = np.frombuffer(raw, "<f4")
    if not np.isfinite(f[[FLAGS, N_OUT, N_SHOW]]).all():
        return None
    many = SENSORS, int(f[N_OUT]), int(f[N_SHOW])
    if not (0 <= many[1] <= 32 and 0 <= many[2] <= SHOWN):
        return None
    values = f[HEAD:]
    if kind in (FC_KEPT, PI_KEPT):
        half = np.frombuffer(raw, "<u4")[HEAD:HEAD + 6]
        keep = np.concatenate([(int(half[2*g]) | int(half[2*g + 1]) << 16) >> np.arange(n) & 1 for g, n in enumerate(many)]).astype(bool)
        if len(values) - 6 != keep.sum():
            return None
        values, came = np.full(len(keep), np.nan, "f4"), values[6:]
        values[keep] = came
    if len(values) < sum(many):
        return None
    return int(f[FLAGS]), int(f[PROGRAM]) if np.isfinite(f[PROGRAM]) else 0, values[:SENSORS], values[SENSORS + many[1]:sum(many)]


class Word:
    """What the drone says of itself, record by record, as rows for live_cameras.Ways: how it leans is the flight controller's to say,
    where it is and which way it looks the Pi's. The two come by themselves, so that is worked out for the moments of the first."""
    def __init__(self, brief):
        self.brief = brief
        self.flights, self.since = 0, 0.             # how often it has lifted off, and when it last did, by its clock [s]
        self.alone, self.program = 0., None          # how long the Pi hasn't heard its page [s]; the program it runs
        self.clear()

    def clear(self):
        self.last, self.lean, self.place, self.rows, self.up = {}, collections.deque(maxlen=200), collections.deque(maxlen=200), [], False

    def hear(self, kind, t, raw):
        """A record, taken at t [s] by its clock; True: it was the drone's word."""
        which = {FC: "fc", FC_KEPT: "fc", PI: "pi", PI_KEPT: "pi"}.get(kind)
        got = which and telemetry(kind, raw)
        if not got:
            return False
        was = self.last.get(which, -np.inf)
        if t <= was:
            if t > was - AGAIN:
                return False
            self.clear()                             # (its clock began again)
        self.last[which] = t
        flags, program, s, shown = got
        S = self.brief.shows
        if which == "pi":
            self.alone = float(s[LINK_AGE]) if np.isfinite(s[LINK_AGE]) else 0.
        else:
            self.program = program if flags & 4 else 0
        if S is None or self.another() or not flags & 4 or flags & 2 or len(shown) != S[which]:
            return True
        if which == "fc":
            at = shown[[S["roll"], S["pitch"]]]*self.brief.unit
            if np.isfinite(at).all() and (self.brief.when is None or shown[self.brief.when[0]] == self.brief.when[1]):
                self.lean.append((t, *map(float, at)))
        else:
            x, y, z, heading = (float(shown[S[k]]) for k in ("x", "y", "z", "heading"))
            if not np.isfinite([x, y, z, heading]).all():
                return True
            up = bool(x or y or z)
            if up and not self.up:
                self.flights, self.since = self.flights + 1, t
                self.place.clear()
                self.rows = []
                while self.lean and self.lean[0][0] < t:
                    self.lean.popleft()
            self.up = up
            if up:
                sure, far = (float(shown[S[k]]) if S[k] is not None else np.nan for k in ("sure", "range"))
                self.place.append((t, x, y, z, -np.radians(heading), not sure < .3, far if far > 0 else 0.))
        self.join()
        return True

    def another(self):
        """Whether it runs another program than the design's: what its values are nobody knows then."""
        return bool(self.brief.program and self.program and self.program != self.brief.program)

    def join(self):
        while self.lean and self.place and self.place[-1][0] >= self.lean[0][0]:
            t, roll, pitch = self.lean.popleft()
            k = next(k for k in range(len(self.place) - 1, -1, -1) if k == 0 or self.place[k - 1][0] < t)
            b = self.place[k]
            a = self.place[k - 1] if k else b
            if b[0] - t > Ways.GAP or t - a[0] > Ways.GAP or k == 0 and b[0] - t > .02 or np.linalg.norm(np.subtract(b[1:4], a[1:4])) > Ways.JUMP:
                continue
            u = (t - a[0])/(b[0] - a[0]) if b[0] > a[0] else 0.
            x, y, z = (a[i] + u*(b[i] - a[i]) for i in (1, 2, 3))
            self.rows.append([t, roll, pitch, a[4] + u*((b[4] - a[4] + np.pi) % (2*np.pi) - np.pi), x, y, z, float(a[5] and b[5])])
        del self.rows[:-200]

    def range(self, t):
        """What the rangefinder said about then [m], or None."""
        near = min(self.place, key=lambda p: abs(p[0] - t), default=None)
        return near[6] if near and abs(near[0] - t) < .15 and near[6] > 0 else None


class Eyes:
    """Its cameras' pictures, from their pieces. One with a piece lost is left."""
    HEAD = struct.Struct("<2H12f")

    def __init__(self):
        self.parts = {}

    def hear(self, d):
        """A piece: the picture it makes whole, as dict(n: the camera's number, t [s], grey, rad (across, up), M, at), or None."""
        if len(d) < 13:
            return None
        k, n, cam, ms, frame = struct.unpack_from("<x3B2I", d)
        part = self.parts.get(cam)
        if part is None or part[0] != (frame, n):
            part = self.parts[cam] = (frame, n), {}
        part[1][k] = d[12:]
        if len(part[1]) < n:
            return None
        del self.parts[cam]
        whole = b"".join(part[1].get(k, b"") for k in range(n))
        if len(whole) < self.HEAD.size:
            return None
        w, h, _, _, _, across, up, *rest = self.HEAD.unpack_from(whole)
        data = np.frombuffer(whole, "u1", offset=self.HEAD.size)
        if not (32 <= w <= 1280 and 24 <= h <= 960) or not np.isfinite([across, up, *rest]).all():
            return None
        if len(data) == w*h:
            grey = data.reshape(h, w)
        else:
            grey = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE) if data[:2].tobytes() == b"\xff\xd8" else None
            if grey is None or grey.shape != (h, w):
                return None
        return dict(n=cam, t=ms/1000, grey=grey, rad=(across, up), M=rest[:4], at=rest[4:])


def sits(p, brief):
    """A picture with how its camera sits on the drone and what its lens does, as LiveFlight.see takes it: (head, grey); None: the design
    has no such camera."""
    c, (across, up), grey = brief.cams.get(p["n"]), p["rad"], p["grey"]
    h, w = grey.shape
    mirrored = across < 0
    if p["n"]:
        if c is None:
            return None
        turn, at, rad, k = c["turn"], c["at"], abs(up) or c["rad"]/w, c["k"]
    else:                                            # (it looks down, and says how the picture lies: right and up → the drone's forward and left)
        a, b, e, f = p["M"] if any(p["M"]) else (1, 0, 0, 1)
        size = np.hypot(a, e) or 1.
        m = (-1 if mirrored else 1)/size
        turn, at, rad, k = np.array([[a*m, -b/size, 0], [e*m, -f/size, 0], [0, 0, -1.]]), p["at"], abs(up)*size, c["k"] if c else "?"
    if not 1e-4 < rad < .1:
        return None
    head = dict(cam=c["cam"] if c else "flow", t=p["t"], w=w, h=h, rad=float(rad), turn=np.ravel(turn).tolist(), at=[float(v) for v in at])
    if k != "?":
        head["k"] = k
    return head, grey[:, ::-1] if mirrored else grey


# Who carries it --------------------------------------------------------------------------------------------------------------
class ByPage:
    """A page has the drone: the simulated one, or a flight log's. Its lines go with the answers to its requests."""
    up, page, kind, why, asks = True, 1, None, "", False

    def start(self):
        pass

    def say(self, line):
        pass

    def close(self):
        pass


class Bridge:
    """The connected drone's line: a WebSocket to the bridge on this computer. Lost, it is looked for again each second."""
    asks = True

    def __init__(self, url, to):
        at = urllib.parse.urlsplit(str(url))
        if at.scheme != "ws" or at.hostname not in ("127.0.0.1", "localhost", "::1") or not at.port:
            raise ValueError("The bridge is on this computer: ws://127.0.0.1:PORT")
        self.address, self.to = (at.hostname, at.port), to
        self.up, self.page, self.kind, self.why = False, 0, None, "Looking for the drone's bridge"
        self.s, self.lock, self.closed = None, threading.Lock(), threading.Event()

    def start(self):
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while not self.closed.is_set():
            try:
                self.connect()
                self.read()
                self.why = "The drone's bridge stopped"
            except ConnectionRefusedError:
                self.why = "The drone's bridge isn't running"
            except Exception as error:               # (whatever it is: again in a second)
                self.why = str(error) or "The drone's bridge stopped"
            self.up, self.page = False, 0
            if self.s:
                self.s.close()
            self.closed.wait(1)

    def connect(self):
        self.s = s = socket.create_connection(self.address, timeout=3)
        s.sendall(f"GET /map HTTP/1.1\r\nHost: {self.address[0]}:{self.address[1]}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                  f"Sec-WebSocket-Key: {base64.b64encode(os.urandom(16)).decode()}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode())
        head = b""
        while b"\r\n\r\n" not in head:
            more = s.recv(1) if len(head) < 4000 else b""
            if not more:
                raise OSError("The drone's bridge doesn't answer")
            head += more
        code = head.split(b" ", 2)[1]
        if code != b"101":
            raise OSError({b"409": "Another Room Survey makes the drone's map"}.get(code, "Start the drone's bridge again: it is from before Navigation's own line"))

    def read(self):
        held = b""
        while not self.closed.is_set():
            try:
                more = self.s.recv(262_144)
            except TimeoutError:                     # (nothing said for a while: it is still there)
                continue
            if not more:
                return
            held += more
            now = time.monotonic()
            while len(held) >= 2:
                n, at = held[1] & 127, 2
                if n == 126:
                    n, at = int.from_bytes(held[2:4], "big") if len(held) >= 4 else 1 << 30, 4
                elif n == 127:
                    raise ValueError("The drone's bridge says too much at once")
                if len(held) < at + n:
                    break
                op, body, held = held[0] & 15, held[at:at + n], held[at + n:]
                if op == 2 and body:
                    self.to.hear(body, now)
                elif op == 1:
                    self.told(json.loads(body))
                elif op == 9:
                    self.send(10, body)
                elif op == 8:
                    return

    def told(self, m):
        if "links" in m:
            self.kind = (m["links"] or {}).get("use") if m["links"] else "wifi"
        if "page" in m:
            self.page = int(m["page"])
        if "lab" in m:
            self.up, self.why = True, ""
            self.to.on_line()
        elif "page" in m:
            self.to.on_page()
        if "reply" in m:
            self.to.replied(str(m["reply"]))

    def send(self, op, body):
        mask, n = os.urandom(4), len(body)
        head = bytes([0x80 | op, 0x80 | n]) if n < 126 else bytes([0x80 | op, 0xFE]) + n.to_bytes(2, "big")
        masked = (np.frombuffer(body, "u1") ^ np.resize(np.frombuffer(mask, "u1"), n)).tobytes() if n else b""
        try:
            with self.lock:
                self.s.sendall(head + mask + masked)
        except (OSError, AttributeError):            # (its reader finds out too)
            pass

    def say(self, line):
        if self.up:
            self.send(1, json.dumps(dict(command=line)).encode())

    def needs(self, needs):
        if self.up:
            self.send(1, json.dumps(dict(needs=needs)).encode())

    def ask(self, hz, width, quality):
        """For its cameras' pictures, for the next three seconds (runner/pi/cam_live.h 'v')."""
        if self.up:
            self.send(2, struct.pack("<2BH2B", ord("v"), hz, width, 1, quality))

    def close(self):
        self.closed.set()
        s, self.up = self.s, False
        if s:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


# The conductor ---------------------------------------------------------------------------------------------------------------
class LiveDrone:
    """One drone and its live map, for as long as Navigation is on. begin: makes a flight's map (live_flight.Flights)."""
    def __init__(self, brief, bridge, begin, over=lambda drone: None):
        self.id, self.begin, self.over = uuid.uuid4().hex[:12], begin, over
        self.brief = Brief(brief)
        self.lock, self.news = threading.RLock(), threading.Event()
        self.come = collections.deque(maxlen=4000)           # (when it came, datagram)
        self.word, self.eyes = Word(self.brief), Eyes()
        self.flight, self.begun, self.r, self.at = None, 0, {}, None
        self.rows, self.waits, self.pics, self.cams, self.since, self.sent = [], {}, {}, {}, None, -1e9
        self.heard, self.here = -1e9, None                   # when its word last came; (then, its clock then)
        self.n, self.said = 0, {}                            # the lines, numbered; the newest of each kind: (its number, it)
        self.free, self.off_t, self.lifted = True, -1e9, 0.  # free: it has no other map any more, so it may have this one
        self.deaf, self.refused = False, -1e9                # it knows of no maps; it didn't take a line of this one
        self.to, self.for_page, self.goal_t, self.nowhere, self.absent = None, 0, -1e9, 0, None
        self.look, self.stray, self.body_t, self.ask_t = 0, None, -1e9, -1e9
        self.wrong, self.late, self.used, self.ended = "", 0, time.monotonic(), False
        self.laid = None                                     # where a page shows this map (heading, x, y, z): the next one shows it there too
        self.line, self.idle = Bridge(bridge, self) if bridge else ByPage(), None
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.line.start()
        self.thread.start()

    # From its line's thread, or a page's request
    def hear(self, datagram, now=None):
        self.come.append((time.monotonic() if now is None else now, bytes(datagram)))
        self.news.set()

    def on_line(self):
        self.line.needs(self.brief.needs())
        with self.lock:                              # (what was said last may not have got there: it goes nowhere until told again)
            self.ask_t, self.nowhere, self.goal_t = -1e9, NOWHERE, -1e9
        self.news.set()

    def on_page(self):
        with self.lock:
            self.stay(time.monotonic())

    def replied(self, text):
        with self.lock:
            if text.startswith("space: navigation off"):
                self.free, self.deaf = True, False
            elif text.startswith(("space: ?", "? status")):
                self.deaf = True
            elif text.startswith("space: not taken: ") and text[18:21] in ("map", "bod", "goa"):    # (its lines are of another make)
                self.refused = time.monotonic()
            elif text.startswith("space: no goal") and self.nowhere < SURE:
                self.nowhere = 0
        self.news.set()

    # For the page
    def rebrief(self, brief):
        """The design changed, or a camera turned on it."""
        brief = Brief(brief)
        with self.lock:
            was, self.brief, self.word.brief = self.brief, brief, brief
            if (brief.shows, brief.when, brief.program) != (was.shows, was.when, was.program):
                self.word.clear()                    # (another program: another start)
                if self.line.asks:
                    self.line.needs(brief.needs())
            if (brief.shows, *brief.room) != (was.shows, *was.room):
                self.body_t = -1e9

    def goal(self, at):
        """Where it is to go, on the map [x, y, z]; None: nowhere, at once."""
        at = None if at is None else numbers(at, 3, "at", 1000)
        with self.lock:
            if at is not None and not (self.flight and self.r.get("metres")):
                raise ValueError("It doesn't know the room yet: a moment.")
            self.to, self.for_page, self.goal_t = at, self.line.page, -1e9
            if at is None:                           # (whatever it answered until now: that may be to the page's own word, and before a goal said since)
                self.nowhere = NOWHERE
            self.steer(time.monotonic())

    def state(self, since=0):
        """What came of it, for the page; lines: [number, line], those said after number `since`, the newest of each kind."""
        with self.lock:
            self.used = now = time.monotonic()
            return dict(self.r, talk=self.id, drone=self.line.asks, flight=self.flight and self.flight.id, says=self.says(now), why=self.line.why or self.wrong, up=self.word.up, at=self.at, look=self.look,
                        stray=self.stray, late=self.late, laid=self.laid, goal=None if self.to is None else [round(float(v), 3) for v in self.to],
                        heard=sorted(self.brief.cams[n]["cam"] if n in self.brief.cams else "flow" for n, c in self.cams.items() if now - c[0] < 3),
                        n=self.n, lines=[[n, line] for n, line in sorted(self.said.values()) if n > since])

    def says(self, now):
        """How it is, in a word (js/live-map.js liveSays has them all)."""
        if not self.line.up:
            return "away"
        if self.deaf or now - self.refused < 5:
            return "deaf"
        if self.line.asks and now - self.heard > 3:
            return "silent"
        if self.word.another():
            return "other"
        if self.brief.shows is None:
            return "mute"
        if not self.flight or not self.word.up and not self.r:
            return "ready"
        if self.wrong:
            return "wrong"
        if not self.free and now - self.lifted > 3:
            return "without"
        return "apart" if self.r.get("apart") else self.r.get("state", "waiting")

    # Its own thread
    def run(self):
        while not self.ended:
            self.news.wait(.05)
            self.news.clear()
            try:
                self.step(time.monotonic())
            except Exception as error:               # (whatever it is, the next moment may do: the drone flies by this)
                if str(error) != self.wrong:
                    traceback.print_exc(file=sys.stderr)
                self.wrong = str(error) or type(error).__name__

    def step(self, now):
        while self.come:
            when, d = self.come.popleft()
            if d[0] == ord("b"):
                for kind, t, raw in records(d):
                    if self.word.hear(kind, t, raw):
                        self.heard = when
                        if self.here is None or t >= self.here[1] or t < self.here[1] - AGAIN:
                            self.here = when, t
            elif d[0] == ord("V"):
                p = self.eyes.hear(d)
                if p:
                    self.waits.setdefault(p["n"], collections.deque(maxlen=4)).append(p)
        with self.lock:
            self.rows = (self.rows + self.word.rows)[-400:]
            self.word.rows = []
            if self.word.up and self.word.flights != self.begun:
                self.lift()
            self.stay(now)
            self.clear(now)
        self.gather(now)
        head = self.moment(now)
        if head:
            self.see(*head)
        with self.lock:
            now = time.monotonic()
            self.steer(now)
            self.room(now)
        if self.line.asks and now - self.ask_t > 1:
            self.ask_t = now
            if self.line.kind in self.brief.on:
                self.line.ask(max(1, round(self.brief.hz)), self.brief.width, self.brief.quality)
        nobody = not self.line.page and (not self.word.up or now - self.heard > OVER)
        self.idle = (self.idle or now) if nobody else None
        if self.idle and now - self.idle > OVER or not self.line.asks and now - self.used > FORGET:
            self.over(self)

    def lift(self):
        """It lifted off: another frame, another map."""
        self.begun = self.word.flights
        if self.flight:
            self.flight.close()
        self.flight, first = self.begin(), self.word.since
        self.rows = [r for r in self.rows if r[0] >= first]          # (what was before is of another frame)
        for waits in self.waits.values():
            while waits and waits[0]["t"] < first:
                waits.popleft()
        self.late, self.since, self.pics, self.cams = 0, None, {}, {}
        self.anew()

    def anew(self):
        """A map begins, and nothing of another one holds in it: what the drone has of that, where it was to go, where a page shows it."""
        self.r, self.at, self.to, self.wrong, self.laid, self.said = {}, None, None, "", None, {}
        self.free, self.off_t, self.nowhere, self.body_t = not self.line.asks, -1e9, 0, -1e9
        self.lifted = time.monotonic()
        self.note("off", "space off")

    def clear(self, now):
        """Until it says that the map it had is gone it gets none: a layer of that one would be a wall where none is, or worse."""
        if self.flight and not self.free and now - self.off_t > .5:
            self.off_t = now
            self.line.say("space off")

    def note(self, kind, line):
        self.n += 1
        self.said[kind] = self.n, line

    def tell(self, kind, line):
        if not self.ended:                           # (after the last "space off" nothing more)
            self.note(kind, line)
            self.line.say(line)

    def gather(self, now):
        """The pictures whose moment the drone has told of: the newest of each camera."""
        told = self.rows[-1][0] if self.rows else -np.inf
        for n, waits in self.waits.items():
            while waits and waits[0]["t"] <= told:
                p = waits.popleft()
                got = sits(p, self.brief)
                if got is None:
                    self.stray = n
                    continue
                self.late += n in self.pics
                self.pics[n] = got
                self.cams[n] = now, got[0]

    def moment(self, now):
        """The pictures of about one moment, once they are together: those of all cameras heard lately, or what there is after a while (one
        got lost on the way). With streams alone: as often as pictures are wanted. (head, grey) for LiveFlight.see, or None."""
        streams, each = self.brief.streams if self.line.asks else [], 1/self.brief.hz
        if not self.flight or not self.rows or not self.word.up:
            return None
        if self.pics:
            self.since = self.since or now
            if any(n not in self.pics and now - c[0] < 4*each for n, c in self.cams.items()) and now - self.since < .6*each:
                return None
        elif not streams or now - self.sent < each:
            return None
        self.since, self.sent = None, now
        pics, self.pics, rows, self.rows = self.pics, {}, self.rows, self.rows[-1:]
        t = max((h["t"] for h, _ in pics.values()), default=rows[-1][0])
        self.look = looks([(np.reshape(h["turn"], (3, 3)), h["rad"]*h["w"], h.get("k", "?")) for when, h in self.cams.values() if now - when < 2]
                          + [(np.reshape(c["turn"], (3, 3)), float(c["rad"]), c.get("k", "?")) for c in streams])
        return dict(t=t, now=self.here[1] + now - self.here[0], ways=rows, range=self.word.range(t), beam=self.brief.beam, sits=self.brief.sits, pictures=[h for h, _ in pics.values()], streams=streams), \
            b"".join(np.ascontiguousarray(g).tobytes() for _, g in pics.values())

    def see(self, head, grey):
        """A moment to the map, and what came of it to the drone."""
        flight = self.flight
        r = flight.see(head, grey)
        lines = r.pop("lines")
        with self.lock:
            if flight is not self.flight or self.ended:
                return
            self.wrong = ""
            if r.pop("again"):                           # (the map was wrong and begins again)
                self.anew()
                self.line.say("space off")
            if r["state"] == "waiting" and self.r:       # (nothing new to look at: it is as it was)
                self.r["cams"] = r["cams"]
                return
            self.r, self.at = r, r.pop("at", None)
            if not self.free:
                flight.sent.clear()                      # (they go once it is ready for them)
                return
            for line in lines:
                self.tell("map" + line.split()[3], line)

    def room(self, now):
        """How much room it needs, which of its values say where it is, and which way its cameras look."""
        S = self.brief.shows
        if S and self.free and self.r and now - self.body_t > self.brief.say:
            self.body_t = now
            self.tell("body", "space body %.2f %.2f %d %d %d %d %d" % (*self.brief.room, S["x"], S["y"], S["z"], S["heading"], self.look))

    def there(self):
        """Whether somebody is at the page that gave the goal, and the drone hears it."""
        return bool(self.line.page) and not (self.line.asks and self.word.alone > ALONE)

    def stay(self, now):
        """Nobody at the page: it stays where it is until somebody is again. Another page, or gone for long: for good."""
        if self.to is None:
            return
        was, self.absent = self.absent, None if self.there() else self.absent or now
        if not self.line.up or self.line.page not in (0, self.for_page) or self.absent and now - self.absent > DROP:
            self.to = self.absent = None
        if self.to is None or self.absent and not was:
            self.goal_t = -1e9
            self.steer(now)

    def steer(self, now):
        """The goal, in the drone's own frame, which drifts: again and again. None: until it says that it has none."""
        if not self.free or not self.flight or not self.line.up or now - self.goal_t < self.brief.say/5:
            return
        if self.to is not None and self.there():
            if "yaw" in self.r:
                yaw, (x0, y0, _), (x, y) = self.r["yaw"], self.r["away"], self.to[:2]
                c, s, x, y = np.cos(yaw), np.sin(yaw), x - x0, y - y0
                self.goal_t, self.nowhere = now, NOWHERE
                self.tell("goal", "space goal %.2f %.2f" % (c*x + s*y, c*y - s*x))
        elif self.nowhere:
            self.goal_t, self.nowhere = now, self.nowhere - 1 if self.line.asks else 0
            self.tell("goal", "space goal none")

    def stop(self):
        """Navigation off: the drone is told until it says so, and the map is gone."""
        with self.lock:
            self.to, self.ended = None, True
            self.free = not (self.line.asks and self.line.up and self.flight)
        self.news.set()
        until = time.monotonic() + 2
        while not self.free and time.monotonic() < until:
            self.line.say("space off")
            time.sleep(.1)
        self.line.close()
        if self.thread is not threading.current_thread():
            self.thread.join(5)
        if self.flight:
            self.flight.close()
