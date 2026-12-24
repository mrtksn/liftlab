"""A room's surfaces while the drone is still flying in it: pictures and what the drone says of itself go in one by one,
surfaces to look at and a light map to fly by come out.

1. live_track.Tracker says where each picture was taken, and which are worth keeping.
2. A kept picture's depth (Depth Anything) is laid onto the landmarks it sees, as room_surfaces does it. Of several cameras each
   has its own turn: a picture that shows no more than that camera's last one is left out.
3. Surfaces: the room is cut into blocks of cells, made as pictures reach them. Every picture votes on the cells it sees:
   free, or at a surface. What was seen last counts most, so a moved chair goes. When the path is straightened, or its size
   put right, every kept picture votes again from its new place.
4. mesh(): the surfaces of the blocks that changed, as triangles. around(): the light map, cells around the drone in the
   drone's own frame: free, solid, or not seen.

Everything is in metres, in the drone's frame as it lifted off (live_track.py). The drone's own reckoning creeps away from
that; `frame()` is the way between the two at this moment.
"""
import threading
import time as clock

import cv2
from numba import njit, prange
import numpy as np
from skimage.measure import marching_cubes

from live_track import Lens, Picture, Tracker, turn_of
from room_surfaces import KERNELS, fit_depth, rough_depth

N = 16                                   # cells along a block
WIDTH, HEIGHT, FOCAL = 392, 294, .52     # the flat picture the depth model gets; its focal length in widths (88° across)
PARAMS = dict(cell=.08, reach=4., least=2., most=12., free=.4, agree=.55, wary=1.2, close=1.3, landmarks=30, under=.12, alone=.15, light=.15, skin=.03, above=1.2, flown=.12)
# cell [m]; reach: depth farther than this is not used [m]; least: votes a cell needs to be known; most: votes it can have
# (more would keep what has moved away); free: what a look past a cell counts, against one at it; agree: how far apart the votes of a
# cell may lie to count as they are: fewer do where they agree better, more are needed where they don't (_sure); wary: a thing this near counts
# also where only the depth model says so [m]; close: what a look from 1 m counts, a nearer one more by the square; landmarks:
# a picture with fewer has no depth; under: nothing is this far below the floor (a shiny one mirrors the room) [m]; alone: a picture's edge farther than this from
# any landmark is left out, in its widths
# light: the light map's cells; skin: things are this much thicker in it, else one right at the edge of a cell leaves it free
# (more: long ways round gaps it fits through; less: nearer to things than it thinks); above: how far over the drone it goes; flown: where the drone has been is free,
# this far around it [m]
ACROSS = 48                              # the light map's cells a side (runner/nav/near_core.h NEAR_N)
LINE = 440                               # letters of cells in a line to the drone, at most (the bridge takes 500 in all)
LETTERS = np.frombuffer(b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_", "u1")
UNSEEN, FREE, SOLID, LIKELY = range(4)


class Depth:
    """Depth Anything V2 Small on this computer: how near everything in a flat picture is, without a size."""
    def __init__(self, threads=4):
        import onnxruntime as ort
        from depth_assets import asset
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        self.run = ort.InferenceSession(str(asset("depth.onnx")), options, providers=["CPUExecutionProvider"])
        self.name = self.run.get_inputs()[0].name

    def __call__(self, image):
        rgb = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB if image.ndim == 2 else cv2.COLOR_BGR2RGB).astype("f")/255
        rgb = (rgb - np.float32([.485, .456, .406]))/np.float32([.229, .224, .225])
        return self.run.run(None, {self.name: rgb.transpose(2, 0, 1)[None]})[0].squeeze()


FIRM, LOOSE = .375, 2.                   # the share of `least` that will do where all votes agree; and how many times it where they don't
LOOKS = 3                                # and at least so many looks: one alone always agrees with itself


@njit(inline="always")
def _sure(votes, mean, square, looks, agree):
    """A cell's votes, as many as they are worth: looks from afar that all say the same of a thing say more than a few near ones that
    don't. That a place is free takes them all: looks past a thing always agree."""
    return votes/min(LOOSE, max(FIRM if mean < .5 and looks >= LOOKS else 1., max(0., square - mean*mean)/(agree*agree)))


@njit(parallel=True, cache=True)
def _vote(field, square, looks, sure, weight, colour, painted, slots, corners, cell, depth, rgb, eye, turn, focal, band, reach, most, free, wary, close, agree):
    h, w = depth.shape
    for b in prange(len(slots)):
        s = slots[b]
        for i in range(N):
            for j in range(N):
                for k in range(N):
                    x, y, z = corners[b, 0] + (i + .5)*cell - eye[0], corners[b, 1] + (j + .5)*cell - eye[1], corners[b, 2] + (k + .5)*cell - eye[2]
                    far = x*turn[0, 2] + y*turn[1, 2] + z*turn[2, 2]
                    if far < .5*cell or far > reach + band:
                        continue
                    u = int(np.floor((x*turn[0, 0] + y*turn[1, 0] + z*turn[2, 0])/far*focal + w/2))
                    v = int(np.floor((x*turn[0, 1] + y*turn[1, 1] + z*turn[2, 1])/far*focal + h/2))
                    if u < 0 or v < 0 or u >= w or v >= h:
                        continue
                    d = abs(depth[v, u])
                    if d <= 0:
                        continue
                    soft = max(band, .05*d)
                    gap = d - far
                    if gap < -soft:
                        continue
                    doubt = depth[v, u] < 0                 # (only the model says so: enough to keep off a near thing, not to call a place free)
                    if doubt and (gap >= soft or d > wary):
                        continue
                    share = max(1/(1 + (3*d/reach)**2), 0. if doubt else close/(.1 + d*d))   # (a near look is the surest)
                    if gap >= soft:
                        share *= free                       # (looking past a thing is easier than seeing it)
                    was = weight[s, i, j, k]
                    says = min(1., gap/soft)
                    field[s, i, j, k] = (field[s, i, j, k]*was + says*share)/(was + share)
                    square[s, i, j, k] = (square[s, i, j, k]*was + says*says*share)/(was + share)
                    weight[s, i, j, k] = min(most, was + share)
                    looks[s, i, j, k] += gap < soft
                    sure[s, i, j, k] = _sure(weight[s, i, j, k], field[s, i, j, k], square[s, i, j, k], looks[s, i, j, k], agree)
                    if abs(gap) < soft:
                        p = painted[s, i, j, k]
                        for c in range(3):
                            colour[s, i, j, k, c] = (colour[s, i, j, k, c]*p + rgb[v, u, c]*share)/(p + share)
                        painted[s, i, j, k] = min(most, p + share)


@njit(parallel=True, cache=True)
def _light(out, slots, first, field, sure, weight, least, skin, low, cell, light, ox, oy, k0, c, s, away):
    """The light map's cells from the room's: each is looked at in 27 places. Here enough votes do, whether they agree or not: the drone
    had better keep off what may be there."""
    layers, side = out.shape[0], out.shape[1]
    for j in prange(side):
        for i in range(side):
            below = UNSEEN
            for k in range(layers):
                free = solid = 0
                for a in range(27):
                    x, y = (ox + i + (a % 3 + .5)/3)*light, (oy + j + (a//3 % 3 + .5)/3)*light
                    z = (k0 + k + (a//9 + .5)/3)*light + away[2]
                    if z < low:
                        continue
                    X, Y, Z = int(np.floor((c*x - s*y + away[0])/cell)), int(np.floor((s*x + c*y + away[1])/cell)), int(np.floor(z/cell))
                    b0, b1, b2 = X//N - first[0], Y//N - first[1], Z//N - first[2]
                    if b0 < 0 or b1 < 0 or b2 < 0 or b0 >= slots.shape[0] or b1 >= slots.shape[1] or b2 >= slots.shape[2]:
                        continue
                    slot = slots[b0, b1, b2]
                    if slot < 0 or max(sure[slot, X % N, Y % N, Z % N], weight[slot, X % N, Y % N, Z % N]) < least:
                        continue
                    if field[slot, X % N, Y % N, Z % N] > skin:
                        free += 1
                    else:
                        solid += 1
                what = SOLID if solid > 2 else FREE if free > 4 else UNSEEN
                if what != UNSEEN:
                    below = what
                elif below == FREE:                         # (nobody looked at it; the camera looks down, and what is under it is free)
                    what = LIKELY
                out[k, j, i] = what


def runs(cells):
    """A layer's cells as the letters of a line (runner/nav/near_core.h)."""
    flat = cells.ravel()
    cut = np.flatnonzero(np.diff(flat)) + 1
    start, end = np.r_[0, cut], np.r_[cut, flat.size]
    if flat[-1] == UNSEEN:                           # (what is left out at the end is unseen)
        start, end = start[:-1], end[:-1]
    out = []
    for a, b in zip(start, end):
        v = int(flat[a]) << 4
        while a < b:
            n = min(79, b - a)
            out += [v | n - 1] if n < 16 else [v | 15, n - 16]
            a += n
    return LETTERS[np.array(out, int)].tobytes().decode()


class Blocks:
    """The room's cells, in blocks of N³ made where they are needed."""
    def __init__(self, cell, reach, most, free=1., wary=0., close=0., agree=.55):
        self.cell, self.reach, self.most, self.free, self.wary, self.close, self.agree, self.edge = cell, reach, most, free, wary, close, agree, cell*N
        self.where = {}                                      # block → its slot
        self.clear()

    def clear(self):
        self.where.clear()
        self.make(64)
        self.changed = {}                                    # block → the vote that changed it last
        self.votes = 0

    def make(self, room):
        old = getattr(self, "field", None) if self.where else None
        for name, tail, value in (("field", (), 1), ("square", (), 1), ("looks", (), 0), ("sure", (), 0), ("weight", (), 0), ("colour", (3,), 0), ("painted", (), 0)):
            new = np.full((room, N, N, N, *tail), value, "f")
            if old is not None:
                new[:len(old)] = getattr(self, name)
            setattr(self, name, new)

    def seen_by(self, depth, eye, turn, focal):
        """The blocks a depth picture looks into, up to its surfaces."""
        h, w = depth.shape
        v, u = np.mgrid[4:h:8, 4:w:8]
        d = np.abs(depth[v, u].ravel())
        ray = np.stack([(u.ravel() + .5 - w/2)/focal, (v.ravel() + .5 - h/2)/focal, np.ones(u.size)], 1)[d > 0]
        d = np.minimum(d[d > 0], self.reach) + 2*self.cell
        if not len(d):
            return np.empty((0, 3), int)
        steps = np.arange(0, d.max() + self.edge/2, self.edge/2)
        points = (ray[:, None]*np.minimum(steps[None], d[:, None])[..., None]).reshape(-1, 3)@turn.T + eye
        return np.unique(np.floor(points/self.edge).astype(int), axis=0)

    def vote(self, depth, rgb, eye, turn, focal, only=None):
        blocks = self.seen_by(depth, eye, turn, focal) if only is None else only
        if not len(blocks):
            return
        slots = np.empty(len(blocks), int)
        self.votes += 1
        for n, b in enumerate(map(tuple, blocks)):
            if b not in self.where:
                if len(self.where) == len(self.field):
                    self.make(2*len(self.field))
                self.where[b] = len(self.where)
            slots[n] = self.where[b]
            self.changed[b] = self.votes
        _vote(self.field, self.square, self.looks, self.sure, self.weight, self.colour, self.painted, slots, blocks*self.edge, self.cell, depth.astype(float), rgb,
              eye, turn, focal, 2.5*self.cell, self.reach, self.most, self.free, self.wary, self.close, self.agree)

    def floor(self, least, below):
        """The floor's height: the lowest with a good share of all level surface under `below`; None: not seen yet."""
        n = len(self.where)
        if not n:
            return None
        # (each block with the lowest cells of the one above it: the floor is near 0, where the drone lifted off, and there one block ends)
        above = np.fromiter((self.where.get((x, y, z + 1), -1) for x, y, z in self.where), int, n)
        lowest = self.field[above, :, :, 0]
        field = np.concatenate([self.field[:n], lowest[..., None]], 3)
        known = np.concatenate([self.sure[:n], np.where(above < 0, 0, self.sure[above, :, :, 0].T).T[..., None]], 3) >= least
        s, i, j, k = np.nonzero(known[..., :-1] & known[..., 1:] & (field[..., :-1] <= 0) & (field[..., 1:] > 0))
        a, b = field[s, i, j, k], field[s, i, j, k + 1]
        base = np.fromiter((key[2] for key in self.where), float, n)[s]*self.edge
        height = base + (k + .5 + a/(a - b))*self.cell
        height = height[height < below]
        if len(height)*self.cell**2 < .5:
            return None
        low, step = height.min() - self.cell, self.cell/2
        counts = np.convolve(np.bincount(((height - low)/step).astype(int), minlength=4), [1, 1, 1], "same")
        middle = low + (np.flatnonzero(counts > .4*counts.max())[0] + 1)*step
        near = np.abs(height - middle) < 1.5*self.cell
        return float(np.median(height[near])) if near.any() else None

    def block(self, b, least, low=-np.inf):
        """A block with a cell of its neighbours on the far sides: field and colour, and which of it is known."""
        M = N + 1
        field, known = np.ones((M, M, M), "f"), np.zeros((M, M, M), bool)
        colour, painted = np.zeros((M, M, M, 3), "f"), np.zeros((M, M, M), "f")
        for d in np.ndindex(2, 2, 2):
            s = self.where.get((b[0] + d[0], b[1] + d[1], b[2] + d[2]))
            if s is None:
                continue
            to = tuple(slice(N, M) if x else slice(0, N) for x in d)
            of = (s, *(slice(0, 1) if x else slice(0, N) for x in d))
            field[to], known[to] = self.field[of], self.sure[of] >= least
            colour[to], painted[to] = self.colour[of], self.painted[of]
        known[:, :, b[2]*self.edge + (np.arange(M) + .5)*self.cell < low] = False
        return field, known, colour, painted

    def mesh(self, b, least, low=-np.inf):
        """A block's surfaces as triangles facing the free side: (vertices [m], faces, colours), or None."""
        field, known, colour, painted = self.block(b, least, low)
        if not known.any() or not (field[known] < 0).any():
            return None
        whole = np.ones((N, N, N), bool)
        for d in np.ndindex(2, 2, 2):
            whole &= known[tuple(slice(x, x + N) for x in d)]
        mask = np.zeros(known.shape, bool)
        mask[1:, 1:, 1:] = whole
        field = np.where(known, field, 1)
        if not mask.any() or not field.min() < 0 < field.max():
            return None
        try:
            vertices, faces, _, _ = marching_cubes(field, 0, mask=mask, allow_degenerate=False, gradient_direction="ascent")
        except (ValueError, RuntimeError):
            return None
        if not len(faces):
            return None
        i = np.clip(np.round(vertices).astype(int), 0, N)
        ink = np.where(painted[i[:, 0], i[:, 1], i[:, 2], None] > 0, colour[i[:, 0], i[:, 1], i[:, 2]], 128)
        return (np.array(b)*self.edge + (vertices + .5)*self.cell).astype("f"), faces.astype("i4"), ink.clip(0, 255).astype("u1")


class View:
    """A camera's picture of a keyframe, with its depth. turn, eye: where its camera was when it last voted."""
    def __init__(self, k, v, flat):
        self.k, self.v, self.cam, self.flat = k, v, k.seen.cams[v], flat
        self.depth = self.rgb = self.turn = self.eye = None

    def now(self):
        """Where the map has its camera now: (turn, eye)."""
        return self.k.camera(self.v)


class LiveMap:
    """A flight's map. see() takes the pictures of a moment and says where the drone was; the depth of the kept ones is worked out behind
    it (work(), in a thread of its own when `threaded`), so that a slow one never holds up the next picture."""
    def __init__(self, axis=(0., 0., 1.), depth=None, threaded=True, **params):
        self.p = {**PARAMS, **params}
        self.tracker = Tracker(axis)
        self.blocks = Blocks(self.p["cell"], self.p["reach"], self.p["most"], self.p["free"], self.p["wary"], self.p["close"], self.p["agree"])
        self.depth = depth
        self.views = []                                     # kept pictures with a depth
        self.waiting = []
        self.lock = KERNELS                                 # the tracker's map, and the blocks (and numba's threads)
        self.wake = threading.Condition()
        self.moved = 0
        self.floor = None                                   # its height, once seen
        self.pose = None                                    # the last: dict(time, turn, eye, prior, state)
        self.took = dict(track=[], depth=[], vote=[])
        self.age = 0                                        # how often everything voted again: what was sent before is old
        self.dropped = 0
        self.closed = False
        self.done = {}                                      # and the keyframe of its last picture with one
        self.asked = {}                                     # each camera's last picture that got a depth: (turn, eye, how far what it saw was)
        self.thread = threading.Thread(target=self._behind, daemon=True) if threaded else None
        if self.thread:
            self.thread.start()

    def close(self):
        self.closed = True
        with self.wake:
            self.wake.notify_all()

    def see(self, time, pictures, prior=None):
        """The pictures (live_track.Picture) of the moment `time`; prior: what the drone says of it (live_track.Tracker.look)."""
        start = clock.perf_counter()
        with self.lock:
            r = self.tracker.look(time, pictures, prior)
            if r.get("restarted"):
                self.views, self.waiting, self.asked, self.done = [], [], {}, {}
                self.blocks.clear()
                self.age += 1
            if "turn" in r:
                self.pose = dict(time=time, turn=r["turn"], eye=r["eye"], prior=prior or {}, state=r["state"])
            elif self.pose is not None:
                self.pose["state"] = r["state"]
            K = r.pop("keyframe", None)
            r["metres"] = self.tracker.metres
            some = [v for v in range(len(pictures)) if self.worth(K, v)] if K is not None else []
        if some:
            with self.wake:
                for v in some:
                    p, mine = pictures[v], [w for w in self.waiting if w.cam == pictures[v].cam]
                    self.waiting.append(View(K, v, p.lens.straighten(p.image, WIDTH, HEIGHT, FOCAL)))
                    if len(mine) >= max(1, 4 - len(pictures)):   # (behind: the newest ones matter most)
                        self.waiting.remove(mine[0])
                        self.dropped += 1
                self.wake.notify_all()
        self.took["track"].append(clock.perf_counter() - start)
        if self.thread is None:
            while self.work():
                pass
        return r

    def worth(self, K, v):
        """Whether picture v of a keyframe shows its camera something new. (With one camera a keyframe is kept for just that.)"""
        cam, (turn, eye) = K.seen.cams[v], K.camera(v)
        deep = self.tracker.deep(K.seen, v, K.mark, K.turn, K.eye)
        was = self.asked.get(cam)
        if was is not None and len(K.seen.cams) > 1:
            bend = np.degrees(np.arccos(np.clip((np.trace(was[0].T@turn) - 1)/2, -1, 1)))
            if bend < 9 and np.linalg.norm(eye - was[1]) < .1*(deep or was[2] or 1.):
                return False
        self.asked[cam] = turn.copy(), eye.copy(), deep
        return True

    def _behind(self):
        while not self.closed:
            with self.wake:
                self.wake.wait_for(lambda: self.waiting or self.closed, .5)
            try:
                while not self.closed and self.work():
                    pass
            except Exception as error:                      # (one bad picture never ends the map)
                print("Live map:", repr(error), flush=True)

    def work(self):
        """The depth of one kept picture, and its vote. False: nothing is waiting."""
        with self.wake:
            if not self.waiting:
                return False
            view = min(self.waiting, key=lambda w: self.done.get(w.cam, -1))      # (the camera whose turn was longest ago)
            self.waiting.remove(view)
            self.done[view.cam] = view.k.number
        K, flat, f = view.k, view.flat, view.k.seen.few[view.v]
        start = clock.perf_counter()
        if self.depth is None:
            self.depth = Depth()
        raw = self.depth(flat)
        with self.lock:
            turn, eye = view.now()
            mine = K.mark[f]
            marks = mine[mine >= 0]
            sure = self.tracker.sure(marks)
            marks = marks[sure] if sure.sum() >= self.p["landmarks"] else marks
            local = (self.tracker.points[marks] - eye)@turn
            size = np.median(local[:, 2]) if len(local) else 1.
            every = (self.tracker.points[mine[mine >= 0]] - eye)@turn if self.tracker.spun(K, size) else None
        depth = fit_depth(raw, local, True, fewest=self.p["landmarks"], focal=FOCAL, reach=self.p["alone"]) if len(local) >= self.p["landmarks"] else None
        self.took["depth"].append(clock.perf_counter() - start)
        rough = rough_depth(raw, every, FOCAL) if every is not None else None
        if rough is not None:
            with self.lock:
                at = (K.seen.flat[f]*FOCAL*raw.shape[1] + [raw.shape[1]/2, raw.shape[0]/2]).astype(int)
                inside = ((at >= 0) & (at < raw.shape[::-1])).all(1)
                deep = np.zeros(len(K.seen))
                deep[f[inside]] = rough[at[inside, 1], at[inside, 0]]
                self.tracker.lend(K, deep)
        if depth is None or not self.tracker.metres:
            return True
        start = clock.perf_counter()
        view.depth, view.flat = depth[1::2, 1::2].copy(), None
        bgr = flat if flat.ndim == 3 else cv2.cvtColor(flat, cv2.COLOR_GRAY2BGR)
        view.rgb = cv2.resize(bgr, view.depth.shape[::-1], interpolation=cv2.INTER_AREA)[:, :, ::-1].copy()
        with self.lock:
            self.views.append(view)
            self.settle()
            if self.joined(view):
                self.vote(view)
            if self.floor is None or len(self.views) % 5 == 0:   # (hanging still it keeps few: the first floor isn't waited for)
                floor = self.blocks.floor(self.p["least"], np.median([v.k.eye[2] for v in self.views]))
                if floor is not None and (self.floor is None or abs(floor - self.floor) > self.p["cell"]/2):
                    self.floor = floor
                    self.age += 1
        self.took["vote"].append(clock.perf_counter() - start)
        return True

    def vote(self, view, only=None):
        view.turn, view.eye = view.now()
        self.blocks.vote(view.depth, view.rgb, view.eye, np.ascontiguousarray(view.turn), FOCAL*view.depth.shape[1], only)

    def settle(self):
        """Every kept picture votes again when the map under them has moved."""
        if self.tracker.moved == self.moved:
            return
        self.moved = self.tracker.moved
        def moved(v):
            turn, eye = v.now()
            return 1. if v.eye is None else np.linalg.norm(eye - v.eye) + np.linalg.norm(turn_of(turn.T@v.turn))
        far = [moved(v) for v in self.views[:-1] if self.joined(v)]
        if not far or max(far) < self.p["cell"]/2:
            return
        self.blocks.clear()
        self.age += 1
        for v in self.views[:-1]:
            if self.joined(v):
                self.vote(v)

    def joined(self, view):
        """Whether it is known where in the map this picture was taken (live_track.Tracker.bridge)."""
        return self.tracker.apart is None or view.k.number < self.tracker.apart

    def low(self):
        """Below this nothing is believed."""
        return -np.inf if self.floor is None else self.floor - self.p["under"]

    # What comes out: for the drone ---------------------------------------------------------------------------------
    def around(self, middle=None):
        """The light map around the drone (or the cell `middle`), in the drone's own frame: dict(cell, k0, ox, oy, layers [k, y, x],
        here [cells]: where the drone is in it, up: and how high); None: no place yet."""
        with self.lock:
            P = self.pose
            if P is None or not self.blocks.where or not self.tracker.metres or self.tracker.apart is not None:
                return None
            yaw, away = self.frame()
            c, s = np.cos(yaw), np.sin(yaw)
            mine = lambda p: ((p - away)@np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]))
            light, here = self.p["light"], mine(P["eye"])
            low = self.low()
            bottom = max(here[2] - 2.4, (self.floor if self.floor is not None else here[2] - 2.4) - away[2])
            k0, top = int(np.floor(bottom/light)), int(np.floor((here[2] + self.p["above"])/light))
            ox, oy = (int(np.floor(v)) - ACROSS//2 for v in (here[:2]/light if middle is None else middle))
            keys = np.array(list(self.blocks.where))
            first = keys.min(0)
            slots = np.full(keys.max(0) - first + 1, -1)
            slots[tuple((keys - first).T)] = list(self.blocks.where.values())
            out = np.zeros((max(1, top - k0 + 1), ACROSS, ACROSS), "u1")
            _light(out, slots, first, self.blocks.field, self.blocks.sure, self.blocks.weight, self.p["least"], self.p["skin"]/(2.5*self.p["cell"]), low, self.p["cell"], light, ox, oy, k0, c, s, away)
            # where it has been it can be
            path = mine(np.array(self.tracker.path() + [P["eye"]]))
        path = path[(np.abs(path[:, :2] - here[:2]) < light*ACROSS/2).all(1)]
        r = int(np.ceil(self.p["flown"]/light))
        step = np.mgrid[-r:r + 1, -r:r + 1, -1:2].reshape(3, -1).T
        cells = (np.floor(path/light).astype(int)[:, None] + step)
        near = np.linalg.norm(((cells + .5)*light - path[:, None])[..., :2], axis=2) < self.p["flown"]
        x, y, z = (cells[near] - [ox, oy, k0]).T
        ok = (x >= 0) & (y >= 0) & (z >= 0) & (x < ACROSS) & (y < ACROSS) & (z < len(out))
        x, y, z = x[ok], y[ok], z[ok]
        clear = out[z, y, x] != SOLID
        out[z[clear], y[clear], x[clear]] = FREE
        return dict(cell=light, k0=k0, ox=ox, oy=oy, layers=out, here=here[:2]/light, up=here[2]/light)

    @staticmethod
    def lines(A):
        """Its layers as the drone takes them, {layer: line}. One with too much in it leaves out what is farthest."""
        j, i = np.mgrid[:ACROSS, :ACROSS]
        far, out = np.hypot(i - (ACROSS - 1)/2, j - (ACROSS - 1)/2), {}
        for n, layer in enumerate(A["layers"]):
            for most in range(ACROSS//2, 4, -2):
                data = runs(np.where(far < most, layer, UNSEEN)) if (layer != UNSEEN).any() else ""
                if len(data) <= LINE:
                    break
            out[A["k0"] + n] = f"space map {round(100*A['cell'])} {A['k0'] + n} {A['ox']} {A['oy']} {data}"
        return out

    # And to look at -----------------------------------------------------------------------------------------------
    def frame(self):
        """The way from the drone's own reckoning to the map at this moment: (heading [rad], (x, y, z) added after it)."""
        P = self.pose
        if P is None or P["prior"].get("eye") is None or P["prior"].get("turn") is None:
            return 0., np.zeros(3)
        R = P["turn"]@P["prior"]["turn"].T
        yaw = float(np.arctan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))
        c, s = np.cos(yaw), np.sin(yaw)
        x, y, z = P["prior"]["eye"]
        return yaw, P["eye"] - (c*x - s*y, s*x + c*y, z)

    def meshes(self, since=0, age=None):
        """The surfaces of the blocks that changed after vote `since`: ({block: mesh or None}, the last vote, age)."""
        with self.lock:
            if age != self.age:
                since = 0
            least, low = self.p["least"], self.low()
            stale = set()
            for b, at in self.blocks.changed.items():
                if at > since:                              # (a block's edge has a cell of the next ones in it)
                    stale.update((b[0] - x, b[1] - y, b[2] - z) for x, y, z in np.ndindex(2, 2, 2))
            return {b: self.blocks.mesh(b, least, low) for b in stale if b in self.blocks.where}, self.blocks.votes, self.age
