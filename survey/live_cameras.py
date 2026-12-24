"""Pictures of the drone's cameras that come to this computer by themselves: a video board that streams over its Wi-Fi, a network
camera (js/camera-source.js says which camera's come from where). What comes by the drone's own link, or from the simulator, the
page sends along instead (live_flight.py).

A stream is an address: http with a JPEG after another (MJPEG), http with a single JPEG (asked for again and again), or anything
else FFmpeg reads over the network (H.264 over http, rtsp). It is late by its own much, which nobody says: the turns seen in it are
laid over those the drone felt, and that says it (Lag). Every picture is stamped by this computer's clock as it comes.
"""
import base64
import collections
import os
import threading
import time
import urllib.parse
import urllib.request

import cv2
import numpy as np

WIDE = 320                      # a picture is made this wide, at most [px]
KEEP = 80                       # pictures kept of each stream
IDLE = 8.                       # [s] nobody asks: it ends
WAIT = 5.                       # [s] for an answer
SNAPS = 12.                     # single pictures a second, at most
SCHEMES = "http", "https", "rtsp"
GUESS = .25                     # [s] how late a stream is taken to be until that is known


def body(roll, pitch, yaw):
    """The drone's axes → its frame."""
    a, b, c, d, e, f = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.stack([np.stack([e*c, e*d*b - f*a, e*d*a + f*b], -1), np.stack([f*c, f*d*b + e*a, f*d*a - e*b], -1), np.stack([-d, c*b, c*a], -1)], -2)


class Ways:
    """What the drone said of itself lately, as rows: time [s], roll, pitch, yaw [rad], x, y, z [m], whether it was sure of its speed."""
    GAP, JUMP, BACK = .3, .6, .5        # [s] between two of them; [m] put right meanwhile, or begun again; [s] how long it must have been sure

    def __init__(self):
        self.rows = np.empty((0, 8))

    def add(self, rows):
        rows = np.asarray(rows, float).reshape(-1, 8)
        if not np.isfinite(rows).all():
            raise ValueError("ways: numbers")
        for r in rows:
            if len(self.rows) and r[0] <= self.rows[-1, 0]:
                if r[0] > self.rows[-1, 0] - 2:          # (known already)
                    continue
                self.rows = self.rows[:0]                # (its clock began again)
            self.rows = np.concatenate([self.rows[-3000:], r[None]])

    def at(self, t):
        """dict(turn, eye, sure, rate [rad/s]) at a moment; None: it wasn't told."""
        R = self.rows
        k = int(np.searchsorted(R[:, 0], t, "right")) - 1
        if k < 0 or t > R[-1, 0] + .02:
            return None
        a, b = R[k], R[min(k + 1, len(R) - 1)]
        gap = b[0] - a[0]
        if gap > self.GAP or np.linalg.norm((b - a)[4:7]) > self.JUMP:
            return None
        u = np.clip((t - a[0])/gap, 0, 1) if gap > 0 else 0.
        d = b - a
        d[1:4] = (d[1:4] + np.pi) % (2*np.pi) - np.pi
        m = a + u*d
        since = R[int(np.searchsorted(R[:, 0], t - self.BACK)):k + 1, 7]
        return dict(turn=body(*m[1:4]), eye=m[4:7].copy(), sure=bool(since.all()), rate=float(np.linalg.norm(d[1:4])/gap) if gap > 0 else 0.)

    def still(self, t, around):
        """Whether it neither moved nor turned for so long before and after a moment: then it doesn't matter when exactly that was."""
        R = self.rows[(self.rows[:, 0] > t - around) & (self.rows[:, 0] < t + around)]
        if len(R) < 5 or np.diff(R[:, 0]).max() > self.GAP:
            return False
        turn = np.unwrap(R[:, 1:4], axis=0)
        return bool(np.linalg.norm(np.ptp(R[:, 4:7], 0)) < .05 and np.linalg.norm(np.ptp(turn, 0)) < .04)


class Clocks:
    """The drone's clock against this computer's. Word of its time comes late, by more or less: what came quickest is nearest the truth."""
    NEAR = 2.                            # [s] around a moment

    def __init__(self):
        self.rows = np.empty((0, 2))                        # (this computer's time, the drone's as it came less that)

    def add(self, here, there):
        if len(self.rows) and abs(there - here - self.rows[-1, 1]) > 1:
            self.rows = self.rows[:0]                       # (its clock began again)
        self.rows = np.concatenate([self.rows[-400:], [[here, there - here]]])

    def of(self, here):
        """The drone's time at moments of this computer's."""
        R, here = self.rows, np.asarray(here, float)
        near = np.abs(R[:, 0] - here[..., None]) < self.NEAR
        near[..., -1] |= ~near.any(-1)
        return here + np.where(near, R[:, 1], -np.inf).max(-1)


class Lag:
    """How late a stream is: the turns seen from picture to picture against those the drone says it made."""
    STEP, LATEST, EARLY = .02, 2., .1    # [s] tried
    LONG = 40.                           # [s] looked back
    TURNED, SURE = .12, .55              # it must have turned this much [rad/s, rms], and the turns fit this well (1: all of it)

    def __init__(self):
        self.seen = collections.deque(maxlen=1500)          # (when, since the picture before, the camera's turn meanwhile in its own axes)
        self.late = self.fit = self.scale = None
        self.asked = 0.

    def find(self, ways, clocks, turn):
        """The lag from what has been seen; clocks: Clocks; turn: the camera's axes → the drone's."""
        R, now = ways.rows, time.monotonic()
        if now - self.asked < 2 or len(R) < 50 or len(self.seen) < 30:
            return
        self.asked = now
        S = [s for s in self.seen if s[0] > self.seen[-1][0] - self.LONG]
        when, gap, saw = clocks.of([s[0] for s in S]), np.array([s[1] for s in S]), np.array([s[2] for s in S])
        grid = np.arange(R[0, 0], R[-1, 0], .01)
        if len(grid) < 200:
            return
        angles = np.stack([np.interp(grid, R[:, 0], np.unwrap(R[:, c]) if c == 3 else R[:, c]) for c in (1, 2, 3)], 1)
        B = body(*angles.T)
        D = np.einsum("nji,njk->nik", B[:-1], B[1:])
        rate = np.stack([D[:, 2, 1] - D[:, 1, 2], D[:, 0, 2] - D[:, 2, 0], D[:, 1, 0] - D[:, 0, 1]], 1)/2@turn    # (each hundredth's turn, in the camera's axes)
        way = np.concatenate([np.zeros((1, 3)), np.cumsum(rate, 0)])
        lags = np.arange(-self.EARLY, self.LATEST + 1e-9, self.STEP)
        fits = np.full((len(lags), 2), -1.)
        for n, lag in enumerate(lags):
            b = (when - lag - grid[0])/.01
            a = b - gap/.01
            ok = (a >= 0) & (b <= len(way) - 1)
            if ok.sum() < 30:
                continue
            at = lambda x: way[np.floor(x).astype(int)] + (x % 1)[:, None]*(way[np.minimum(np.floor(x).astype(int) + 1, len(way) - 1)] - way[np.floor(x).astype(int)])
            want, got = (at(b[ok]) - at(a[ok]))/gap[ok, None], saw[ok]/gap[ok, None]
            much = (want**2).sum()
            if np.sqrt(much/ok.sum()) < self.TURNED:
                continue
            by = (want*got).sum()/much
            soft = 1/(1 + (np.linalg.norm(got - by*want, axis=1)/.25)**2)              # (what moves by, or is near, counts less)
            by = (soft[:, None]*want*got).sum()/(soft[:, None]*want**2).sum()
            fits[n] = 1 - (soft[:, None]*(got - by*want)**2).sum()/max((soft[:, None]*got**2).sum(), 1e-12), by
        k = int(fits[:, 0].argmax())
        if fits[k, 0] < self.SURE or not .5 < fits[k, 1] < 2 or not 0 < k < len(lags) - 1:
            return
        low, top, high = fits[k - 1:k + 2, 0]
        bend = low - 2*top + high
        late = lags[k] + (np.clip(.5*(low - high)/bend, -.5, .5)*self.STEP if bend < 0 else 0)
        self.fit, self.scale = float(top), float(fits[k, 1])
        self.late = float(late) if self.late is None or abs(late - self.late) > .1 else .5*(self.late + float(late))


def turned_by(before, after, points, focal):
    """The camera's turn between two small grey pictures, in its own axes [rad]; None: can't be seen."""
    if points is None or len(points) < 12:
        return None
    there, ok, _ = cv2.calcOpticalFlowPyrLK(before, after, points, None, winSize=(15, 15), maxLevel=3)
    ok = ok.ravel() > 0
    if ok.sum() < 12:
        return None
    middle = np.array(before.shape[::-1])/2
    a, b = (points.reshape(-1, 2)[ok] - middle)/focal, (there.reshape(-1, 2)[ok] - middle)/focal
    x, y = ((a + b)/2).T
    one = np.ones_like(x)
    J = np.stack([np.stack([x*y, -(one + x*x), y], 1), np.stack([one + y*y, -x*y, -x], 1)], 1)
    d, w = b - a, np.ones(len(a))
    for _ in range(4):
        A = np.einsum("n,nki,nkj->ij", w, J, J)
        turn = np.linalg.solve(A + 1e-9*np.eye(3), np.einsum("n,nki,nk->i", w, J, d))
        off = np.linalg.norm(d - J@turn, axis=1)
        w = 1/(1 + (off/max(2*np.median(off), 1e-4))**2)
    return turn


def checked(url):
    """An address on the network, and nothing else."""
    if not isinstance(url, str) or len(url) > 300:
        raise ValueError("Not an address")
    at = urllib.parse.urlsplit(url.strip())
    if at.scheme not in SCHEMES or not at.hostname:
        raise ValueError("The address begins with http://, https:// or rtsp://")
    return url.strip()


class Stream:
    """One address, read by a thread of its own for as long as somebody asks."""
    def __init__(self, url):
        self.url = checked(url)
        self.frames = collections.deque(maxlen=KEEP)         # (when it came, how it is: BGR or grey, at most WIDE wide)
        self.says, self.size, self.last = "Connecting", None, None
        self.lag, self.focal, self.small = Lag(), None, None
        self.lock = threading.Lock()
        self.until = time.monotonic() + IDLE
        self.closed = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def wanted(self):
        self.until = time.monotonic() + IDLE

    def on(self):
        return not self.closed and time.monotonic() < self.until

    def close(self):
        self.closed = True

    def run(self):
        while self.on():
            try:
                self.read()
                self.says = "The video ended"
            except Exception as error:                       # (whatever a stranger's stream does, the map goes on)
                self.says = self.why(error)
            if self.on():
                time.sleep(1)
        self.closed = True

    def why(self, error):
        host = urllib.parse.urlsplit(self.url).hostname
        code = getattr(error, "code", None)
        if code:
            return f"{host} answers {code}: is the rest of the address right?"
        if isinstance(error, ValueError) and str(error):
            return str(error)
        return f"No answer from {host}. Is this computer on its Wi-Fi?"

    # Reading ----------------------------------------------------------------------------------------------------------
    def request(self):
        at = urllib.parse.urlsplit(self.url)
        head = {"User-Agent": "LiftLab"}
        url = self.url
        if at.username:
            head["Authorization"] = "Basic " + base64.b64encode(f"{urllib.parse.unquote(at.username)}:{urllib.parse.unquote(at.password or '')}".encode()).decode()
            url = urllib.parse.urlunsplit(at._replace(netloc=at.netloc.rpartition("@")[2]))
        return urllib.request.urlopen(urllib.request.Request(url, headers=head), timeout=WAIT)

    def read(self):
        if self.url.startswith("rtsp"):
            return self.video()
        with self.request() as answer:
            kind = answer.headers.get_content_type()
            if kind.startswith("multipart/"):
                return self.pictures(answer)
            if not kind.startswith("image/"):
                kind = None
        if kind is None:
            return self.video()
        while self.on():                                     # (one picture: ask again)
            start = time.monotonic()
            with self.request() as answer:
                data = answer.read(8_000_000)
            self.jpeg(data, time.monotonic())
            time.sleep(max(0., 1/SNAPS - (time.monotonic() - start)))

    def pictures(self, answer):
        """MJPEG: one JPEG after another. Only the newest of what has come is looked at."""
        held = b""
        while self.on():
            more = answer.read1(262_144)
            if not more:
                return
            held += more
            newest = None
            while True:
                start = held.find(b"\xff\xd8\xff")
                end = held.find(b"\xff\xd9", start + 2) if start >= 0 else -1
                if end < 0:
                    break
                newest, held = held[start:end + 2], held[end + 2:]
            if newest:
                self.jpeg(newest, time.monotonic())
            if len(held) > 8_000_000:
                raise ValueError("The address sends no pictures")

    def jpeg(self, data, now):
        head = cv2.imdecode(np.frombuffer(data, "u1"), cv2.IMREAD_REDUCED_COLOR_2 if self.size and self.size[0] >= 2*WIDE else cv2.IMREAD_COLOR)
        if head is None:
            raise ValueError("The address sends no pictures") if self.last is None else IOError()
        by = 2 if self.size and self.size[0] >= 2*WIDE else 1
        if by == 1:
            self.size = head.shape[1], head.shape[0]
        self.take(head, now)

    def video(self):
        """Anything else: FFmpeg reads it."""
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "protocol_whitelist;http,https,tcp,udp,rtp,rtsp,tls,crypto|fflags;nobuffer|flags;low_delay")
        V = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG, [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, int(1000*WAIT), cv2.CAP_PROP_READ_TIMEOUT_MSEC, int(1000*WAIT)])
        try:
            if not V.isOpened():
                raise IOError()
            while self.on():
                ok, image = V.read()
                if not ok:
                    return
                self.size = image.shape[1], image.shape[0]
                self.take(image, time.monotonic())
        finally:
            V.release()

    def take(self, image, now):
        h, w = image.shape[:2]
        if not (32 <= w <= 8000 and 24 <= h <= 8000):
            raise ValueError("The address sends no pictures")
        if w > WIDE:
            image = cv2.resize(image, (WIDE, round(h*WIDE/w)), interpolation=cv2.INTER_AREA)
        self.says = ""
        small = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(small, (WIDE//2, round(WIDE/2*h/w)), interpolation=cv2.INTER_AREA)
        if self.focal and self.small is not None and self.last and .01 < now - self.last < .5 and self.small[0].shape == small.shape:
            turn = turned_by(self.small[0], small, self.small[1], self.focal*WIDE/2)
            if turn is not None:
                self.lag.seen.append((now, now - self.last, turn))
        self.small = small, cv2.goodFeaturesToTrack(small, 60, .02, 7)
        with self.lock:
            self.frames.append((now, image))
        self.last = now

    # What it has ------------------------------------------------------------------------------------------------------
    def newest(self, before, after=-np.inf):
        """The newest picture that came before one moment (and after another), by this computer's clock: (when, image) or None."""
        with self.lock:
            return next((f for f in reversed(self.frames) if f[0] <= before), None) if self.frames and self.frames[-1][0] > after else None

    def about(self):
        with self.lock:
            when = [f[0] for f in self.frames]
        old = time.monotonic() - when[-1] if when else None
        rate = (len(when) - 1)/(when[-1] - when[0]) if len(when) > 2 and when[-1] > when[0] else None
        says = self.says or ("The video stopped" if old is not None and old > 2 else "")
        return dict(says=says, size=self.size, hz=None if rate is None else round(rate, 1), late=None if self.lag.late is None else round(self.lag.late, 3),
                    fit=None if self.lag.fit is None else round(self.lag.fit, 2), scale=None if self.lag.scale is None else round(self.lag.scale, 3))


class Streams:
    """The addresses being read."""
    def __init__(self):
        self.lock, self.all, self.late = threading.Lock(), {}, {}

    def of(self, url):
        url = checked(url)
        with self.lock:
            for k in [k for k, s in self.all.items() if s.closed]:
                self.late[k] = self.all.pop(k).lag.late                          # (it is as late the next time)
            if url not in self.all:
                if len(self.all) >= 16:
                    raise ValueError("Too many cameras at a time")
                self.all[url] = Stream(url)
                self.all[url].lag.late = self.late.get(url)
            self.all[url].wanted()
            return self.all[url]

    def look(self, asked):
        """What an address shows now, to look at: about(), and its newest picture as a JPEG in base64."""
        s = self.of(asked.get("url"))
        got = s.newest(np.inf)
        out = s.about()
        if got is not None and not out["says"]:
            ok, data = cv2.imencode(".jpg", got[1], [cv2.IMWRITE_JPEG_QUALITY, 70])
            out["picture"] = base64.b64encode(data.tobytes()).decode() if ok else None
        return out
