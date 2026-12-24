"""The live map of the flight a LiftLab page follows: server.py's /live/ requests.

The page has what the drone says of itself (js/live-map.js: the real drone, the simulated one or a flight log), and the pictures
of those of its cameras that come by its link, or from the simulator. The others it only names: their pictures come here by
themselves (live_cameras.py). For every moment to look at it sends its pictures and where the drone was lately, and gets back
  - the light map's lines for the drone (runner/nav/near_core.h), those that changed, in the drone's own frame;
  - the way from the drone's own frame to the map's at that moment. The drone's reckoning drifts, its heading most of all,
    and is never put right: what it flies by comes in its own frame each time, so the drift doesn't matter to it;
  - and, asked for apart, the surfaces that changed, to look at.
One flight at a time: a new one ends the one before.
"""
import json
import struct
import threading
import time
import uuid

import cv2
import numpy as np

import live_ground
import live_map
from live_cameras import GUESS, Clocks, Streams, Ways
from live_map import ACROSS, Depth, LiveMap
from live_track import Lens, Picture, turn_of

HEAD = struct.Struct("<I")
VERSION = 2                     # of what the page and this say to each other (js/live-map.js LIVE_TALK)
MOST = 12                       # cameras
UNEVEN = .02                    # [s] a stream's pictures come by so much sooner or later than they should
OLD = 1.                        # [s] a stream's picture older than this is no use
AGAIN, OFTEN = 2., .25          # each layer goes out again after so long [s]; and one that changed no sooner than this
DRIFT = 6                       # cells the drone may be off the light map's middle before that moves along
WIDE = 160                      # smaller pictures are brought up to this. (160 px brought up to 320 finds more, and its path is twice as far off)


def numbers(value, n, name, most=1e4):
    out = np.asarray(value, float) if isinstance(value, (list, tuple)) else np.empty(0)
    if out.shape != (n,) or not np.isfinite(out).all() or np.abs(out).max() > most:
        raise ValueError(f"{name}: {n} numbers")
    return out


def mount(head):
    """How a camera sits on the drone: (its axes → the drone's, where [m])."""
    turn = numbers(head["turn"], 9, "turn", 1.01).reshape(3, 3)
    if np.abs(turn@turn.T - np.eye(3)).max() > .02 or np.linalg.det(turn) < 0:
        raise ValueError("turn is no rotation")
    return turn, numbers(head.get("at", [0, 0, 0]), 3, "at", 20)


def bends(head):
    """How a camera's lens bends: live_track.Lens's k, or "?"."""
    k = head.get("k", "?")
    return k if k is None or k == "?" else float(numbers([k], 1, "k", .5)[0])


class LiveFlight:
    def __init__(self, depth=None, streams=None, rigs=None, **params):
        self.id = uuid.uuid4().hex[:12]
        self.map = LiveMap(depth=depth, axis=(0., 0., -1.), **params)
        self.streams = streams or Streams()
        self.lock = threading.Lock()                 # (moments come one after another)
        self.sent, self.middle, self.lenses = {}, None, {}
        self.ways, self.clocks = Ways(), Clocks()
        self.cams = {}                               # each camera: when its last picture was taken, how many landmarks it found
        self.rigs = {} if rigs is None else rigs     # how each camera really sits, found in the flights before: (as it was said, what it was off)
        self.pictures = 0
        self.way = 0., np.zeros(3)                   # from the drone's own frame to the map's, when that was last known
        self.last = time.monotonic()

    def lens(self, cam, *what):
        """what: width, height, rad, bends."""
        was = self.lenses.get(cam)
        if was is None or was[0] != what:
            was = self.lenses[cam] = what, Lens.seen(*what)
        return was[1]

    def see(self, head, grey):
        """A moment to look at; head: dict(
          t [s], now [s]: the moment, and the time as this is sent, both by the drone's clock,
          ways: rows of what the drone said of itself since the last request (live_cameras.Ways),
          range [m] or None, beam: which way the rangefinder looks, in the drone's axes, sits: where it is on the drone [m],
          pictures: dict(cam: its name, t, w, h, rad [rad a pixel at its middle], k: how its lens bends (live_track.Lens; None: not;
            left out: not known), turn [9: its axes → the drone's], at [m]), their grey bytes one after another in `grey`,
          streams: dict(cam, url, rad (of a picture one pixel wide: how wide it is), k, turn, at, late [s] or None: to be found out)).
        What came of it, as in the module's text."""
        start, t = time.monotonic(), float(head["t"])
        if not np.isfinite(t):
            raise ValueError("t is a time")
        cams, streams = head.get("pictures") or [], head.get("streams") or []
        if len(cams) + len(streams) > MOST:
            raise ValueError("Too many cameras")
        beam = numbers(head.get("beam", [0., 0., -1.]), 3, "beam", 1.01)
        if abs(np.linalg.norm(beam) - 1) > .02:
            raise ValueError("beam is no direction")
        sits = numbers(head.get("sits", [0., 0., 0.]), 3, "sits", 20)
        far = head.get("range")
        far = float(far) + sits@beam if far and .02 < float(far) < 20 else None      # (from the drone's middle, as the map has it)
        came, k = [], 0
        for c in cams:
            w, h, rad, when = int(c["w"]), int(c["h"]), float(c["rad"]), float(c["t"])
            if not (32 <= w <= 1280 and 24 <= h <= 960 and k + w*h <= len(grey) and 1e-4 < rad < .1 and np.isfinite(when)):
                raise ValueError("A picture is w × h grey bytes with its lens")
            image = np.frombuffer(grey, "u1", w*h, k).reshape(h, w)
            k += w*h
            if w < WIDE:
                by = WIDE/w
                image, rad = cv2.resize(image, (WIDE, round(h*by)), interpolation=cv2.INTER_CUBIC), rad/by
            came.append((str(c["cam"]), when, image, rad, bends(c), *mount(c)))
        if k != len(grey):
            raise ValueError("A picture is w × h grey bytes with its lens")
        streams = [(c, *mount(c), self.streams.of(c["url"])) for c in streams]
        with self.lock:
            self.last = start
            self.ways.add(head["ways"])
            if head.get("now") is not None:
                self.clocks.add(start, float(numbers([head["now"]], 1, "now", 1e9)[0]))
            for c, turn, at, s in streams:
                got = self.streamed(c, turn, s)
                if got:
                    came.append((str(c["cam"]), *got, bends(c), turn, at))
            here = self.ways.at(t)
            r = self.look(t, here, came, far, beam, {str(c["cam"]) for c, *_ in streams}) if came and here else dict(state="waiting", matched=0)
            out = dict(state=r["state"], matched=int(r.get("matched", 0)), lines=self.lines(t))
        out.update(self.about())
        for c, *_, s in streams:
            out["cams"].setdefault(str(c["cam"]), {}).update(s.about())
        return out

    def streamed(self, c, turn, s):
        """The newest picture of a stream that the drone's word is known for: (when, grey or colour, rad a pixel); None: nothing new."""
        wide = float(c["rad"])
        if not .1 < wide < 6 or not len(self.clocks.rows):
            raise ValueError("A stream has a lens and the drone's time")
        s.focal = 1/wide
        late = c.get("late")
        if late is None:
            s.lag.find(self.ways, self.clocks, turn)
            late = s.lag.late
        known, late = late is not None, GUESS if late is None else float(np.clip(late, -1, 5))
        was = self.cams.get(str(c["cam"]), {}).get("t", -np.inf)
        if not len(self.ways.rows):
            return None
        now = time.monotonic()
        got = s.newest(now - max(0., float(self.clocks.of(now)) - self.ways.rows[-1, 0]) + late)      # (the last its word is known for)
        if got is None:
            return None
        when, image = float(self.clocks.of(got[0])) - late, got[1]
        here = self.ways.at(when)
        if here is None or when <= was or when < self.ways.rows[-1, 0] - late - OLD or not known and not self.ways.still(when, 2.):
            return None
        return when, image, wide/image.shape[1]

    def look(self, t, here, came, far, beam, streamed=()):
        """The pictures of about one moment to the map; streamed: the cameras whose came by themselves."""
        pictures, sure = [], here["sure"]
        for cam, when, image, rad, k, turn, at in came:
            there = self.ways.at(when)
            if there is None:                                     # (not told of that moment: this one's word will do, if it was near)
                if abs(when - t) > .15:
                    continue
                there = here
            sure &= there["sure"]
            grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            pictures.append(Picture(grey, self.lens(cam, grey.shape[1], grey.shape[0], rad, k), cam, here["turn"].T@there["turn"]@turn,
                                    here["turn"].T@(there["eye"] - here["eye"] + there["turn"]@at), image, UNEVEN*there["rate"] if cam in streamed else 0.))
            self.cams.setdefault(cam, {})["t"] = when
        if not pictures:
            return dict(state="waiting", matched=0)
        T = self.map.tracker
        for cam, _, _, _, _, turn, _ in came:
            was = self.rigs.get(cam)
            if was is None or np.abs(was[0] - turn).max() > 1e-3:
                self.rigs[cam] = turn, None
            elif cam not in T.rig and was[1] is not None:
                T.rig[cam] = was[1]
        self.pictures += len(pictures)
        prior = dict(turn=here["turn"], eye=here["eye"], sure=sure)
        if far:
            prior["range"] = far
        self.map.tracker.axis = beam
        r = self.map.see(t, pictures, prior)
        for p in pictures:
            self.cams[p.cam]["seen"] = r.get("by", {}).get(p.cam, 0)
            if p.cam in T.rig:
                self.rigs[p.cam] = self.rigs[p.cam][0], T.rig[p.cam]
                self.cams[p.cam]["off"] = round(float(np.degrees(np.linalg.norm(turn_of(T.rig[p.cam])))), 1)
        return r

    def lines(self, t):
        """The light map's layers the drone doesn't have yet, or not for a while; those at its own height first."""
        A = self.map.around(self.middle)
        if A is None:
            return []
        here = A["here"]
        if self.middle is None or np.abs(here - (np.array(self.middle) + .5)).max() > DRIFT:
            self.middle = tuple(int(v) for v in np.floor(here))
            A = self.map.around(self.middle)
        out, at = [], A["up"]
        for k, line in sorted(LiveMap.lines(A).items(), key=lambda x: abs(x[0] + .5 - at)):
            was, when = self.sent.get(k, ("", -1e9))
            if t < when or t - when > AGAIN or line != was and t - when > OFTEN:
                self.sent[k] = line, t
                out.append(line)
        return out

    def about(self):
        M, T = self.map, self.map.tracker
        if T.apart is None:                          # (a piece of its own lies anywhere)
            self.way = M.frame()
        yaw, away = self.way
        P = M.pose
        return dict(votes=M.blocks.votes, age=M.age, floor=M.floor, yaw=round(yaw, 4), away=[round(float(v), 4) for v in away],
                    place=None if P is None else [round(float(v), 3) for v in P["eye"]], pictures=self.pictures, kept=len(T.keyframes), waiting=len(M.waiting),
                    metres=bool(T.metres), apart=T.apart is not None, cams={k: dict(seen=c.get("seen", 0), off=c.get("off")) for k, c in self.cams.items()}, track_ms=self.median("track"), depth_ms=self.median("depth"))

    def median(self, name):
        took = self.map.took[name][-20:]
        return round(1e3*float(np.median(took))) if took else None

    def surfaces(self, since, age):
        """The surfaces that changed after vote `since`: "LMS1", the length of a JSON head (votes, age, blocks: [i, j, k,
        vertices, triangles]; none left of one: 0, 0), it, then each block's vertices (f4 × 3 [m]), colours (u1 × 3) and triangles (u2 × 3),
        each padded to 4 bytes."""
        blocks, votes, now = self.map.meshes(since, age)
        pad = lambda b: b + bytes(-len(b) % 4)
        head, body = [], []
        for b, mesh in blocks.items():
            head.append([*(int(v) for v in b), *((len(mesh[0]), len(mesh[1])) if mesh else (0, 0))])
            if mesh:
                body += [mesh[0].astype("<f4").tobytes(), pad(mesh[2].astype("u1").tobytes()), pad(mesh[1].astype("<u2").tobytes())]
        text = json.dumps(dict(votes=votes, age=now, blocks=head), separators=(",", ":")).encode()
        text += b" "*(-len(text) % 4)
        return b"LMS1" + HEAD.pack(len(text)) + text + b"".join(body)

    def ground(self, since, age):
        """The room from above (live_ground.py), the pieces that changed after vote `since`: "LMG1", the length of a JSON head (votes, age, n:
        squares a side of a piece, side [m], step [m]: a height's unit, tiles: [i, j]), it, then each piece's colours (n × n × 3) and heights (n × n)."""
        square, tiles, votes, now = live_ground.ground(self.map, since, age)
        text = json.dumps(dict(votes=votes, age=now, n=live_ground.SIDE, side=live_ground.SIDE*square, step=live_ground.STEP, tiles=[[int(v) for v in t] for t in tiles]), separators=(",", ":")).encode()
        return b"LMG1" + HEAD.pack(len(text)) + text + b"".join(rgb.tobytes() + high.tobytes() for rgb, high in tiles.values())

    def close(self):
        self.map.close()


class Flights:
    """The flight there is, if any."""
    def __init__(self):
        self.lock, self.flight, self.depth, self.streams, self.rigs = threading.Lock(), None, None, Streams(), {}

    def start(self, body):
        with self.lock:
            if self.flight:
                self.flight.close()
            if self.depth is None:
                self.depth = Depth()                 # (about a second, the first time)
            self.flight = LiveFlight(self.depth, self.streams, self.rigs)
            return dict(id=self.flight.id, version=VERSION, cell=self.flight.map.p["light"], across=ACROSS)

    def of(self, name):
        flight = self.flight
        if flight is None or flight.id != name:
            raise ValueError("This flight's live map has ended")
        return flight

    def see(self, raw):
        if len(raw) < 4 or HEAD.unpack_from(raw)[0] > min(60_000, len(raw) - 4):
            raise ValueError("Not a picture")
        n = HEAD.unpack_from(raw)[0]
        head = json.loads(raw[4:4 + n])
        return self.of(head.get("id")).see(head, raw[4 + n:])

    def camera(self, body):
        """A stream to look at, or to try (live_cameras.Streams.look)."""
        return dict(self.streams.look(body), version=VERSION)

    def stop(self, body):
        with self.lock:
            if self.flight and self.flight.id == body.get("id"):
                self.flight.close()
                self.flight = None
        return dict(ok=True)
