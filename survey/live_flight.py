"""The live map of the flight a LiftLab page follows: server.py's /live/ requests.

The page has the drone's pictures and what the drone says of itself (js/live-map.js: the real drone, the simulated one or
a flight log). It sends each picture here with that moment's attitude and place, and gets back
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

import live_map
from live_map import ACROSS, Depth, LiveMap
from live_track import Lens

HEAD = struct.Struct("<I")
AGAIN, OFTEN = 2., .25          # each layer goes out again after so long [s]; and one that changed no sooner than this
DRIFT = 6                       # cells the drone may be off the light map's middle before that moves along
WIDE = 160                      # smaller pictures are brought up to this. (160 px brought up to 320 finds more, and its path is twice as far off)


def numbers(value, n, name, most=1e4):
    out = np.asarray(value, float) if isinstance(value, (list, tuple)) else np.empty(0)
    if out.shape != (n,) or not np.isfinite(out).all() or np.abs(out).max() > most:
        raise ValueError(f"{name}: {n} numbers")
    return out


class LiveFlight:
    def __init__(self, depth=None, **params):
        self.id = uuid.uuid4().hex[:12]
        self.map = LiveMap(depth=depth, **params)
        self.lock = threading.Lock()                 # (pictures come one after another)
        self.sent, self.middle, self.lens = {}, None, None
        self.pictures = 0
        self.way = 0., np.zeros(3)                   # from the drone's own frame to the map's, when that was last known
        self.last = time.monotonic()

    def see(self, head, grey):
        """One picture; head: dict(t [s], w, h, rad [rad a pixel at its middle], plain (a lens that doesn't bend), turn [9: camera → the drone's frame], eye
        [m, there], range [m] or None, beam [3: which way the rangefinder looks, in the camera's axes], sure). What came of it, as in the module's text."""
        w, h = int(head["w"]), int(head["h"])
        rad, t = float(head["rad"]), float(head["t"])
        if not (32 <= w <= 1280 and 24 <= h <= 960 and w*h == len(grey) and 1e-4 < rad < .1 and np.isfinite(t)):
            raise ValueError("A picture is w × h grey bytes with its lens")
        turn = numbers(head["turn"], 9, "turn", 1.01).reshape(3, 3)
        if np.abs(turn@turn.T - np.eye(3)).max() > .02 or np.linalg.det(turn) < 0:
            raise ValueError("turn is no rotation")
        prior = dict(turn=turn, eye=numbers(head["eye"], 3, "eye"), sure=bool(head.get("sure", True)))
        if head.get("range") and .02 < float(head["range"]) < 20:
            prior["range"] = float(head["range"])
        beam = numbers(head.get("beam", [0., 0., 1.]), 3, "beam", 1.01)
        if abs(np.linalg.norm(beam) - 1) > .02:
            raise ValueError("beam is no direction")
        image = np.frombuffer(grey, "u1").reshape(h, w)
        if w < WIDE:
            by = WIDE/w
            image, rad = cv2.resize(image, (WIDE, round(h*by)), interpolation=cv2.INTER_CUBIC), rad/by
        with self.lock:
            self.last = time.monotonic()
            self.pictures += 1
            if self.lens is None or (self.lens.width, self.lens.height) != image.shape[::-1] or abs(self.lens.focal*rad - 1) > 1e-3:
                self.lens = Lens.seen(image.shape[1], image.shape[0], rad, plain=bool(head.get("plain")))
            self.map.tracker.axis = beam
            r = self.map.see(t, image, self.lens, prior)
            out = dict(state=r["state"], matched=int(r.get("matched", 0)), lines=self.lines(t))
        out.update(self.about())
        return out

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
                    metres=bool(T.metres), apart=T.apart is not None, track_ms=self.median("track"), depth_ms=self.median("depth"))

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

    def close(self):
        self.map.close()


class Flights:
    """The flight there is, if any."""
    def __init__(self):
        self.lock, self.flight, self.depth = threading.Lock(), None, None

    def start(self, body):
        with self.lock:
            if self.flight:
                self.flight.close()
            if self.depth is None:
                self.depth = Depth()                 # (about a second, the first time)
            self.flight = LiveFlight(self.depth)
            return dict(id=self.flight.id, cell=self.flight.map.p["light"], across=ACROSS)

    def of(self, name):
        flight = self.flight
        if flight is None or flight.id != name:
            raise ValueError("This flight's live map has ended")
        return flight

    def see(self, raw):
        if len(raw) < 4 or HEAD.unpack_from(raw)[0] > min(4000, len(raw) - 4):
            raise ValueError("Not a picture")
        n = HEAD.unpack_from(raw)[0]
        head = json.loads(raw[4:4 + n])
        return self.of(head.get("id")).see(head, raw[4 + n:])

    def stop(self, body):
        with self.lock:
            if self.flight and self.flight.id == body.get("id"):
                self.flight.close()
                self.flight = None
        return dict(ok=True)
