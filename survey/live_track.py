"""Where the drone's camera is, picture by picture, while it flies, and the landmarks it goes by.

A picture is matched with the landmarks known so far, near where the drone says it is; the landmarks give its place to a
centimetre or two. Pictures that show something new are kept (keyframes): new landmarks are laid from them, and the last
few are put right together (adjust). What the drone knows helps where the pictures can't: its attitude says which way is
down and how it turned, its rangefinder and its own place say how big everything is. None of it is trusted alone, and any
of it may be missing.

Any number of cameras, looking any way: what they see at one moment goes in as one set of Pictures, and gives one place, the
drone's. A camera that has nothing to go by (a plain wall) is carried along by the others, and lays landmarks meanwhile.

Everything is in the drone's own frame [m]: 0, 0, 0 where it lifted off, x ahead and y left as it faced then, z up.
`turn` takes the drone's axes to that frame, `eye` is where the drone is; a Picture says how its camera sits on the drone.
The camera's axes are x right, y down, z along its view. (With one camera its axes may be taken for the drone's.)
"""
from concurrent.futures import ThreadPoolExecutor

import cv2
from numba import njit, prange
import numpy as np
from scipy import sparse
from scipy.sparse.linalg import splu

POOL = ThreadPoolExecutor(4)  # (each camera's corners at the same time)
FEATURES = 1400
RATIO = .82                 # a match must be this much closer than the next best
GATE, NARROW, CLOSE = .14, .045, .02     # how far from where it is expected a landmark is looked for, in picture widths: at first,
                            # where the drone says how it moved, and once the place is nearly known
FEWEST = 18                 # landmarks agreeing on a place
ERROR_PX = 1.5              # and how well, at PIXELS wide
PIXELS = 320
HEAVY = 40, 150             # landmarks count for no more than so many together: where one is off, those around it are off the same way.
                            # For one picture's place, and in each picture of those put right together
PLAIN = 1.25                # [rad] a picture less than this across is from a lens that keeps straight lines straight
PARALLAX = np.radians(1.6)  # the least angle between two looks a landmark is laid from
OPEN = np.radians(4.)       # and one it is known to have been here before by
WINDOW, AROUND = 7, 8       # keyframes put right together, and how many more hold them in place
SIGMA_UP = np.radians(2.)   # the attitude's tilt
UPRIGHT = 8, np.radians(.4) # how many keyframes together tell whether the whole map leans, and how little of that doesn't matter
BIASED = np.radians(1.)     # so far off is the upright that all its attitudes together say: they err the same way
LEVEL = .05, 8, np.radians(3)       # its own height: so far off [m], over so many keyframes the same way; and where it says that the map leans by so much more it is the floor that slopes
SIGMA_TURN = np.radians(.8), .06      # its turn between two pictures: so much, and so much of the turn itself
SIGMA_WAY = .015, .07       # the drone's own way between two pictures [m], and so much of the way itself
SIGMA_RIG = np.radians([5., .6, .1])    # how a camera is said to sit on the drone; how far that is put right at a time: at first, and later
SIGMA_RISE = .03, .5        # and how far it rose on it (way_sigma)
SIGMA_SCALE = .04, .02, .02      # the drone's reckoning and its rangefinder may be this much too long or short, always; and the reckoning creeps [m/s]
SIGMA_SIZE = .008, .01      # the map's own size goes off by so much from keyframe to keyframe (they add up as squares); and it is never surer
STEP, FAR = .15, 1.5        # [m] a step long enough to compare, and how far back
ASTRAY = np.radians(2.5), .1, .25, .5     # a place turned more than this, and this share of the turn, away from what the drone says is no
                            # place (what moves along with the camera says it stands still); nor one so far off [m], and this share of the way
RECENT, ACTIVE, OLD = 6, 12, 16   # keyframes: a landmark two of them saw is looked for so long; any one; and those of two are kept so long
LOW = .3, 3.                # [m, s] lower than that a map doesn't begin, for so long: a hand above the floor little is in sight, and none of it later
ANCHOR = .25, np.radians(10)            # the map's frame is the drone's own until it has gone so far [m] or turned so much, for its word drifts after that
OFF = .03, np.radians(.5)               # [m, rad] so far off it the map may be
EARLY = 30                  # keyframes: until then the whole map is resized
YOUNG = 6                   # keyframes: until then a map that isn't right begins again
LEAP = .5, .5               # [m, m/s] so far, and so fast, a young map may be off the drone's own word, whether that is sure of itself or not
APART = 25                  # keyframes a piece of its own gets to be joined to the rest; then the map begins again with it
BETTER = 1.3                # and explaining so many more than the place it thinks it is at
LOOP = 25                   # old landmarks agreeing on a place: it has been here before
RECALL = 6                  # earlier pictures asked at a time, for a place it has seen
ODD = 5.                    # a place it has been before that is this many sigmas from where the way there leads is another one
LEND = 6                    # landmarks a depth picture lends to a place without any
SPOT = .03                  # it has turned on the spot: moved no more than this, of how far the things in sight are
MOST = 1500                 # landmarks put right at a time


class Lens:
    """A wide one, as COLMAP's SIMPLE_RADIAL_FISHEYE has it: an angle a from the middle falls f a (1 + k a²) pixels out.
    k None: a plain one, which draws straight lines straight (f tan a)."""
    def __init__(self, width, height, focal, cx=None, cy=None, k=0.):
        self.width, self.height, self.focal, self.k = int(width), int(height), float(focal), k
        self.cx, self.cy = width/2 if cx is None else float(cx), height/2 if cy is None else float(cy)
        self.maps = {}

    @classmethod
    def seen(cls, width, height, rad, bends="?"):
        """By the angle of a pixel at the middle [rad], and how it bends (k), where that is known: else under about 70° across a
        lens is a plain one."""
        return cls(width, height, 1/rad, k=bends if bends != "?" else None if width*rad < PLAIN else -.04)

    def flat(self, pixels):
        """Pixels as places on a flat picture (x/z, y/z), and which are near enough the middle to have one."""
        out = (np.asarray(pixels, float).reshape(-1, 2) - (self.cx, self.cy))/self.focal
        far = np.linalg.norm(out, axis=1)
        if self.k is None:
            return out, far < 3
        angle = far.copy()
        for _ in range(5):
            angle -= (angle*(1 + self.k*angle**2) - far)/(1 + 3*self.k*angle**2)
        good = angle < np.radians(75)
        return out*(np.tan(np.minimum(angle, 1.3))/np.maximum(far, 1e-9))[:, None], good

    def pixels(self, flat):
        if self.k is None:
            return flat*self.focal + (self.cx, self.cy)
        far = np.linalg.norm(flat, axis=-1)
        angle = np.arctan(far)
        return flat*(self.focal*angle*(1 + self.k*angle**2)/np.maximum(far, 1e-9))[..., None] + (self.cx, self.cy)

    def straighten(self, image, width, height, focal):
        """The picture as a flat camera of `focal` (in its own widths) has it."""
        key = width, height, focal
        if key not in self.maps:
            v, u = np.mgrid[:height, :width]
            flat = np.stack([(u + .5 - width/2)/(focal*width), (v + .5 - height/2)/(focal*width)], -1)
            self.maps[key] = (self.pixels(flat) - .5).astype("f")
        return cv2.remap(image, self.maps[key], None, cv2.INTER_LINEAR)


class Picture:
    """A camera's picture: grey, its lens, which camera's (cam), and how that sat on the drone at the set's moment: turn (the
    camera's axes → the drone's) and at [m]. image: the same picture to colour surfaces with, if it isn't the grey one. rough: how far off
    its turn may be all the same [rad]: when exactly it was taken isn't known, and the drone was turning."""
    def __init__(self, grey, lens, cam=0, turn=None, at=None, image=None, rough=0.):
        self.grey, self.lens, self.cam, self.image, self.rough = grey, lens, cam, grey if image is None else image, rough
        self.turn = np.eye(3) if turn is None else np.asarray(turn, float)
        self.at = np.zeros(3) if at is None else np.asarray(at, float)


class Looks:
    """What the cameras see at one moment: every corner of every picture, in one row. view: which picture each is in."""
    def __init__(self, pictures, rig=None):
        """rig: how each camera really sits, against how its Picture says (its axes → its own, as said)."""
        got = list(POOL.map(lambda p: features(p.grey), pictures)) if len(pictures) > 1 else [features(p.grey) for p in pictures]
        flats, words, view = [], [], []
        for n, (p, (pixels, w)) in enumerate(zip(pictures, got)):
            flat, good = p.lens.flat(pixels)
            flats.append(flat[good]); words.append(w[good]); view.append(np.full(int(good.sum()), n))
        self.flat, self.words, self.view = np.concatenate(flats), np.concatenate(words), np.concatenate(view)
        self.cams = [p.cam for p in pictures]
        self.rig = [(rig or {}).get(p.cam, np.eye(3)) for p in pictures]
        self.turn, self.at = np.stack([p.turn@R for p, R in zip(pictures, self.rig)]), np.stack([p.at for p in pictures])
        self.wide = np.array([p.lens.width/p.lens.focal for p in pictures])      # how wide a picture is, flat
        self.half = np.array([np.arctan(np.hypot(p.lens.width, p.lens.height)/2/p.lens.focal) for p in pictures])
        self.fine = np.hypot(self.wide/PIXELS, [p.rough for p in pictures])      # and a pixel (errors are counted at PIXELS wide)
        self.look()
        self.few = {v: np.flatnonzero(self.view == v) for v in range(len(pictures))}

    def look(self):
        self.rays = np.einsum("nij,nj->ni", self.turn[self.view], np.concatenate([self.flat, np.ones((len(self.flat), 1))], 1))   # (in the drone's axes)

    def sits(self, v, rig):
        """Camera v sits like this, after all: the turn of its axes that makes."""
        by = self.rig[v].T@rig
        self.rig[v], self.turn[v] = rig, self.turn[v]@by
        return by

    def __len__(self):
        return len(self.flat)

    def sees(self, X, v, turn, eye):
        """Points in the axes of picture v, the drone at (turn, eye)."""
        return ((X - eye)@turn - self.at[v])@self.turn[v]

    def camera(self, v, turn, eye):
        """Where picture v's camera is, the drone at (turn, eye): (turn, eye)."""
        return turn@self.turn[v], eye + turn@self.at[v]

    def drone(self, v, turn, eye):
        """And back: where the drone is, by that camera's place."""
        turn = turn@self.turn[v].T
        return turn, eye - turn@self.at[v]

    def of(self, cam):
        return self.cams.index(cam) if cam in self.cams else None


def went(a, b, turn=None):
    """The drone's own way from one moment to another, None when it didn't know it: a reckoning it was unsure of on the way
    says nothing (`leg`: counts up each time that happened). turn: how it was turned at the first in the map: its own heading
    drifts, and its way is meant to be in the map's."""
    if a.get("eye") is None or b.get("eye") is None or a.get("sure") is False or b.get("sure") is False or a.get("leg") != b.get("leg"):
        return None
    way = b["eye"] - a["eye"]
    return way if turn is None or a.get("turn") is None else level(turn@a["turn"].T)@way


def level(R):
    """The part of a turn that is about the upright."""
    c, s = R[0, 0] + R[1, 1], R[1, 0] - R[0, 1]
    n = max(np.hypot(c, s), 1e-9)
    return np.array([[c/n, -s/n, 0], [s/n, c/n, 0], [0, 0, 1.]])


def way_sigma(way):
    """How far off the drone's own way may be, along each axis [m]. Its height is the least sure: it tells it from what is under it,
    and takes a surface that rises slowly for itself sinking."""
    wide = SIGMA_WAY[0] + SIGMA_WAY[1]*np.linalg.norm(way)
    return np.array([wide, wide, SIGMA_RISE[0] + SIGMA_RISE[1]*abs(way[2])])


def features(grey):
    """Corners and their descriptors, each of length 1. A dim, plain picture still has to give enough."""
    keys, words = cv2.SIFT_create(nfeatures=FEATURES, contrastThreshold=.012).detectAndCompute(grey, None)
    if words is None:
        return np.empty((0, 2)), np.empty((0, 128), "f")
    words = np.sqrt(words/np.maximum(words.sum(1, keepdims=True), 1e-6)).astype("f")
    return np.array([k.pt for k in keys], float).reshape(-1, 2) + .5, words


def pair(a, b, allowed=None, ratio=RATIO):
    """Pairs (i, j) of descriptors that are each other's best, clearly better than the next. allowed: which may be."""
    if len(a) < 2 or len(b) < 2:
        return np.empty((0, 2), int)
    like = a@b.T
    if allowed is not None:
        like = np.where(allowed, like, -1)
    best = like.argmax(1)
    rows = np.arange(len(a))
    top = like[rows, best]
    like[rows, best] = -1
    second = like.max(1)
    like[rows, best] = top
    good = (top > .6) & (2 - 2*top < ratio**2*(2 - 2*second)) & (like.argmax(0)[best] == rows)
    return np.stack([rows[good], best[good]], 1)


@njit(parallel=True, cache=True)
def _near(at, words, there, known, gate):
    """For each corner the most alike of the landmarks within `gate` of it, how alike, and how alike the next one is."""
    n = len(at)
    best, top, second = np.full(n, -1), np.full(n, -1., np.float32), np.full(n, -1., np.float32)
    order = np.argsort(there[:, 0])
    x = there[order, 0]
    for i in prange(n):
        for o in range(np.searchsorted(x, at[i, 0] - gate), np.searchsorted(x, at[i, 0] + gate)):
            j = order[o]
            if (there[j, 0] - at[i, 0])**2 + (there[j, 1] - at[i, 1])**2 > gate*gate:
                continue
            like = np.float32(0)
            for k in range(128):
                like += words[i, k]*known[j, k]
            if like > top[i]:
                second[i], top[i], best[i] = top[i], like, j
            elif like > second[i]:
                second[i] = like
    return best, top, second


def pair_near(at, words, there, known, gate, ratio=RATIO):
    """pair(), for landmarks expected at `there`."""
    best, top, second = _near(at, words, there, known, gate)
    good = np.flatnonzero((best >= 0) & (top > .6) & (2 - 2*top < ratio**2*(2 - 2*second)))
    order = good[np.argsort(-top[good])]                     # (one corner for each landmark: the most alike)
    _, first = np.unique(best[order], return_index=True)
    good = order[first]
    return np.stack([good, best[good]], 1)


def cross(v):
    """The matrices [v]× of an array of vectors."""
    zero = np.zeros(v.shape[:-1])
    return np.stack([zero, -v[..., 2], v[..., 1], v[..., 2], zero, -v[..., 0], -v[..., 1], v[..., 0], zero], -1).reshape(*v.shape[:-1], 3, 3)


def turn_of(R):
    return cv2.Rodrigues(R)[0].ravel()


def turned(w):
    return cv2.Rodrigues(np.asarray(w, float).reshape(3, 1))[0]


@njit(cache=True)
def _sums(n, m, slot, point, C, P, r, weight, slot2, C2):
    A, g, B = np.zeros((n, n, 6, 6)), np.zeros((n, 6)), np.zeros((n, m, 6, 3))
    Q, q = np.zeros((m, 3, 3)), np.zeros((m, 3))
    for o in range(len(slot)):
        s, p, w = slot[o], point[o], weight[o]
        for k in range(2):
            for i in range(3):
                a = w*P[o, k, i]
                q[p, i] += a*r[o, k]
                for j in range(3):
                    Q[p, i, j] += a*P[o, k, j]
            if s < 0:
                continue
            for i in range(6):
                a = w*C[o, k, i]
                g[s, i] += a*r[o, k]
                for j in range(6):
                    A[s, s, i, j] += a*C[o, k, j]
                for j in range(3):
                    B[s, p, i, j] += a*P[o, k, j]
        s2 = slot2[o]
        if s2 < 0:
            continue
        for k in range(2):
            for i in range(3):
                a = w*C2[o, k, i]
                g[s2, i] += a*r[o, k]
                for j in range(3):
                    A[s2, s2, i, j] += a*C2[o, k, j]
                    B[s2, p, i, j] += a*P[o, k, j]
                if s >= 0:
                    for j in range(6):
                        A[s2, s, i, j] += a*C[o, k, j]
                        A[s, s2, j, i] += a*C[o, k, j]
    return A, g, B, Q, q


def adjust(turns, eyes, free, points, cam, point, seen, sigma, ups=None, moves=(), beams=(), bends=(), steps=6, on=None, views=None, rig=None):
    """Cameras and points put right together. turns, eyes: the cameras; free: which of them may move; points: theirs;
    cam, point: which camera saw which point, and where (seen, flat; sigma: how well, for all or each). on: for drones with cameras
    instead, how the camera of each look sat on its drone (turn, at); views: how many pictures they took. ups: [camera or None] up as the attitude has it, in
    the camera's axes; moves: (a, b, how far from a to b, sigma); beams: (camera, points, axis, metres, sigma): how far the
    rangefinder says the points around its beam are; bends: (a, b, the turn from b's axes to a's, sigma). rig: cameras that may sit a
    little otherwise: (which of them each look is by, or -1; for each how far it is said to be off already [rad × 3], and how
    sure that and what is known of it by now are [rad]). Returns the turns, the eyes, the points, each look's error [sigmas] and those cameras' turns."""
    turns, eyes, points = turns.copy(), eyes.copy(), points.copy()
    slot = np.where(free, np.cumsum(free) - 1, -1)
    n, m = int(free.sum()), len(points)
    damp = 1e-4
    whose, said, loose, keen = rig if rig is not None else (np.full(len(cam), -1), np.zeros((0, 3)), 1., np.zeros(0))
    sits, q0 = np.repeat(np.eye(3)[None], len(said), 0), len(said)
    all = n + q0
    whose2 = np.where(whose >= 0, whose + n, -1)
    sigma = np.broadcast_to(np.asarray(sigma, float)*np.sqrt(max(1, len(cam)/(views or len(turns))/HEAVY[1])), len(cam))[:, None]

    def errors(turns, eyes, points, sits):
        y = np.einsum("nji,nj->ni", turns[cam], points[point] - eyes[cam])
        p = y if on is None else np.einsum("nji,nj->ni", on[0], y - on[1])
        if q0:
            p[ours] = np.einsum("nji,nj->ni", sits[whose[ours]], p[ours])
        z = np.maximum(p[:, 2], 1e-3)
        r = (p[:, :2]/z[:, None] - seen)/sigma
        far = np.linalg.norm(r, axis=1)
        return (p, y), z, r, np.where(p[:, 2] < 1e-2, 1e3, far)

    def cost(far, turns, eyes, points, sits):
        total = np.where(far < 2, far**2, 4*far - 4).sum()
        for a in range(q0):
            by = turn_of(sits[a])
            total += (by**2).sum()/keen[a]**2 + ((by + said[a])**2).sum()/loose**2
        for i, up in enumerate(ups or []):
            if up is not None and free[i]:
                total += (((turns[i]@up)[:2]/SIGMA_UP)**2).sum()
        for a, b, turn, s in bends:
            total += ((turn_of(turn.T@turns[a].T@turns[b])/s)**2).sum()
        for a, b, way, s in moves:
            total += ((((eyes[b] - eyes[a]) - way)/s)**2).sum()
        for c, which, axis, metres, s in beams:
            total += min(4., ((np.median((points[which] - eyes[c])@(turns[c]@axis)) - metres)/s)**2)*len(which)
        return total

    ours = np.flatnonzero(whose >= 0)
    (p, y), z, r, far = errors(turns, eyes, points, sits)
    before = cost(far, turns, eyes, points, sits)
    for _ in range(steps):
        weight = np.where(far < 2, 1., 2/np.maximum(far, 1e-9))
        D = np.zeros((len(cam), 2, 3))
        D[:, 0, 0] = D[:, 1, 1] = 1/z
        D[:, 0, 2], D[:, 1, 2] = -p[:, 0]/z**2, -p[:, 1]/z**2
        D /= sigma[..., None]
        C2 = np.zeros((len(cam), 2, 3))
        if q0:
            C2[ours] = D[ours]@cross(p[ours])
            D[ours] = D[ours]@np.swapaxes(sits[whose[ours]], 1, 2)
        if on is not None:
            D = D@np.swapaxes(on[0], 1, 2)
        back = np.swapaxes(turns[cam], 1, 2)
        P = D@back
        C = np.concatenate([D@cross(y), -P], 2)
        A, g, B, Q, q = _sums(n + q0, m, slot[cam], point, C, P, r, weight, whose2, C2)
        for a in range(q0):
            by = turn_of(sits[a])
            A[n + a, n + a, :3, :3] += np.eye(3)*(keen[a]**-2 + loose**-2)
            g[n + a, :3] += by/keen[a]**2 + (by + said[a])/loose**2
        for i, up in enumerate(ups or []):
            if up is None or slot[i] < 0:
                continue
            J = (-turns[i]@cross(np.asarray(up)))[:2]/SIGMA_UP
            e = (turns[i]@up)[:2]/SIGMA_UP
            A[slot[i], slot[i], :3, :3] += J.T@J
            g[slot[i], :3] += J.T@e
        for a, b, turn, sig in bends:                # (small angles: as good as straight)
            e = turn_of(turn.T@turns[a].T@turns[b])/sig
            Ja, Jb = -(turns[b].T@turns[a])/sig, np.eye(3)/sig
            for i, J in ((a, Ja), (b, Jb)):
                if slot[i] < 0:
                    continue
                g[slot[i], :3] += J.T@e
                for j, L in ((a, Ja), (b, Jb)):
                    if slot[j] >= 0:
                        A[slot[i], slot[j], :3, :3] += J.T@L
        for a, b, way, sig in moves:
            e = ((eyes[b] - eyes[a]) - way)/sig
            for i, k in ((a, -1), (b, 1)):
                if slot[i] < 0:
                    continue
                g[slot[i], 3:] += k*e/sig
                for j, l in ((a, -1), (b, 1)):
                    if slot[j] >= 0:
                        A[slot[i], slot[j], 3:, 3:] += np.eye(3)*k*l/sig**2
        for c, which, axis, metres, sig in beams:
            away = points[which] - eyes[c]
            along = turns[c]@axis
            e = (away@along - metres)/sig
            w = 1/np.maximum(1, np.abs(e)/2)
            Jp = along/sig
            np.add.at(Q, which, w[:, None, None]*np.outer(Jp, Jp))
            np.add.at(q, which, (w*e)[:, None]*Jp)
            if slot[c] >= 0:
                local = away@turns[c]
                Jc = np.concatenate([np.cross(local, axis), np.broadcast_to(-along, (len(which), 3))], 1)/sig
                A[slot[c], slot[c]] += (Jc*w[:, None]).T@Jc
                g[slot[c]] += (Jc*(w*e)[:, None]).sum(0)
                np.add.at(B[slot[c]], which, w[:, None, None]*Jc[:, :, None]*Jp)
        better = False
        for _ in range(4):
            Qi = np.linalg.inv(Q + np.eye(3)*(damp*np.trace(Q, axis1=1, axis2=2)[:, None, None] + 1e-9))
            if n + q0:
                W = np.einsum("cpij,pjk->cpik", B, Qi)
                S = A.transpose(0, 2, 1, 3).reshape(6*all, 6*all)
                S = S + np.diag(np.diag(S)*damp + 1e-9)
                left = W.transpose(0, 2, 1, 3).reshape(6*all, 3*m)
                right = B.transpose(0, 2, 1, 3).reshape(6*all, 3*m)
                S = S - left@right.T
                d = np.linalg.solve(S, -(g.reshape(-1) - left@q.reshape(-1))).reshape(all, 6)
                dp = -np.einsum("pij,pj->pi", Qi, q + np.einsum("cpij,ci->pj", B, d))
            else:
                d, dp = np.zeros((0, 6)), -np.einsum("pij,pj->pi", Qi, q)
            t2, e2 = turns.copy(), eyes.copy()
            for i in np.flatnonzero(free):
                t2[i], e2[i] = turns[i]@turned(d[slot[i], :3]), eyes[i] + d[slot[i], 3:]
            x2 = points + dp
            s2 = np.array([sits[a]@turned(d[n + a, :3]) for a in range(q0)]).reshape(-1, 3, 3)
            now = errors(t2, e2, x2, s2)
            after = cost(now[3], t2, e2, x2, s2)
            if after < before:
                better, damp = True, max(damp/5, 1e-7)
                break
            damp *= 10
        if not better:
            break
        turns, eyes, points, sits, ((p, y), z, r, far) = t2, e2, x2, s2, now
        done, before = before - after < 1e-4*before, after
        if done:
            break
    return turns, eyes, points, far, sits


def lay(turn_a, eye_a, flat_a, turn_b, eye_b, flat_b):
    """The points two cameras look at: (points, the angle between the looks, how deep in a, in b)."""
    a = np.concatenate([flat_a, np.ones((len(flat_a), 1))], 1)@turn_a.T
    b = np.concatenate([flat_b, np.ones((len(flat_b), 1))], 1)@turn_b.T
    away = eye_b - eye_a
    aa, bb, ab = (a*a).sum(1), (b*b).sum(1), (a*b).sum(1)
    da, db = a@away, b@away
    low = np.maximum(aa*bb - ab**2, 1e-12)
    s, t = (da*bb - db*ab)/low, (da*ab - db*aa)/low
    points = (eye_a + a*s[:, None] + eye_b + b*t[:, None])/2
    return points, np.arccos(np.clip(ab/np.sqrt(aa*bb), -1, 1)), s, t


class Keyframe:
    def __init__(self, number, time, turn, eye, seen, mark, prior):
        self.number, self.time, self.turn, self.eye = number, time, turn, eye
        self.seen, self.mark = seen, mark                         # seen: Looks; mark: each corner's landmark, or -1
        self.prior = prior
        self.reckoned = False                                     # its way here is the drone's own reckoning
        self.leapt = False                                        # its way here isn't known: a piece of its own, until joined

    def camera(self, v):
        """Where picture v's camera was: (turn, eye)."""
        return self.seen.camera(v, self.turn, self.eye)


class Tracker:
    """See the module. look() takes the pictures in turn; `keyframes` and `points` are the map."""
    def __init__(self, axis=(0., 0., 1.), beam=6.):
        self.axis = np.asarray(axis, float)/np.linalg.norm(axis)      # where the rangefinder points, in the drone's axes
        self.beam = np.radians(beam)
        self.turned_rig = 0
        self.rig, self.rigged = {}, {}                 # how each camera sits against what is said of it, and how often that was put right
        self.keyframes = []
        self.points = np.empty((0, 3))
        self.words = np.empty((0, 128), "f")
        self.looks = np.empty(0, int)                  # how many keyframes have seen each landmark
        self.fresh = np.empty(0, int)                  # and the last that did
        self.home = np.empty(0, int)                   # and the first: it moves along when the path is straightened
        self.borne = np.empty(0, bool)                 # a third keyframe has something like it there too
        self.lent = np.empty(0, bool)                  # laid by the depth picture alone (lend)
        self.open = np.empty(0)                        # the widest angle it was seen under: how sure its distance is [rad]
        self.moved = 0                                 # how often that was
        self.metres = False                            # whether its size is known
        self.sized, self.sized_at = .1, 0              # how far that may be off, and as of which keyframe
        self.first = None
        self.last = None                               # the last picture's place: dict(time, turn, eye, prior)
        self.lost = 0
        self.loops = []
        self.leg = self.asked = 0
        self.apart = None                              # the first keyframe of a piece not joined to the rest yet
        self.bridged = None                            # of one the drone's own reckoning led to, not seen to fit yet
        self.low = None                                # since when it has waited to be higher

    def again(self):
        kept = {k: getattr(self, k) for k in ("leg", "rig", "rigged", "low")}
        self.__init__(self.axis, np.degrees(self.beam))
        self.__dict__.update(kept)

    # What the drone says ------------------------------------------------------------------------------------------
    @staticmethod
    def up(prior):
        return prior["turn"][2] if prior.get("turn") is not None else None

    def expect(self, time, prior):
        """Where the camera should be, from the last place: turned and moved as the drone says, or going on as it went."""
        last, eye = self.last, None
        turn = last["turn"]
        if prior.get("turn") is not None and last["prior"].get("turn") is not None:
            turn = last["turn"]@last["prior"]["turn"].T@prior["turn"]
        way = went(last["prior"], prior, last["turn"])
        if way is not None and self.metres:
            eye = last["eye"] + way
        elif self.lost == 0 and last.get("speed") is not None:
            eye = last["eye"] + last["speed"]*min(time - last["time"], .5)
        return turn, last["eye"].copy() if eye is None else eye

    def loose(self, prior):
        """How far the turn since the last sure place may be from what the drone says."""
        return ASTRAY[0] + ASTRAY[1]*np.linalg.norm(turn_of(self.last["prior"]["turn"].T@prior["turn"]))

    def astray(self, turn, eye, time, prior):
        """Whether a place can't be, by what the drone says of its turn and its way since the last sure one."""
        want, there = self.expect(time, prior)
        turns, way = self.last["prior"].get("turn") is not None and prior.get("turn") is not None, went(self.last["prior"], prior) is not None
        if turns and np.linalg.norm(turn_of(want.T@turn)) > self.loose(prior):
            return True
        return bool(way and self.metres and np.linalg.norm(there - eye) > ASTRAY[2] + ASTRAY[3]*np.linalg.norm(there - self.last["eye"]) + .05*(time - self.last["time"]))

    # Finding its place --------------------------------------------------------------------------------------------
    @staticmethod
    def stand(seen, which, X, turn, close):
        """Where a drone of known turn sees the points X as the corners `which`: (eye, which agree), by trying pairs of them."""
        flat, view = seen.flat[which], seen.view[which]
        cams = turn@seen.turn                                            # (each picture's camera → the map)
        X, close = X - (seen.at@turn.T)[view], close*seen.fine[view]
        back = cams[view]
        rows = np.stack([np.stack([np.ones(len(X)), np.zeros(len(X)), -flat[:, 0]], 1), np.stack([np.zeros(len(X)), np.ones(len(X)), -flat[:, 1]], 1)], 1)@np.swapaxes(back, 1, 2)
        A = np.einsum("nki,nkj->nij", rows, rows)
        b = np.einsum("nij,nj->ni", A, X)
        rng = np.random.default_rng(0)
        two = rng.integers(0, len(X), (300, 2))
        two = two[two[:, 0] != two[:, 1]]
        S = A[two].sum(1)
        two = two[np.linalg.det(S) > 1e-7*np.trace(S, axis1=1, axis2=2)**3]
        if not len(two):
            return None
        eyes = np.linalg.solve(A[two].sum(1), b[two].sum(1)[..., None])[..., 0]
        some = rng.choice(len(X), 200, replace=False) if len(X) > 200 else slice(None)        # (enough to tell which is best)
        p = np.einsum("hni,nij->hnj", X[some][None] - eyes[:, None], back[some])
        ok = (p[..., 2] > .02) & (((p[..., :2]/np.maximum(p[..., 2:], 1e-3) - flat[some])**2).sum(-1) < close[some]**2)
        p = np.einsum("ni,nij->nj", X - eyes[ok.sum(1).argmax()], back)
        best = (p[:, 2] > .02) & (((p[:, :2]/np.maximum(p[:, 2:], 1e-3) - flat)**2).sum(1) < close**2)
        for _ in range(3):
            if best.sum() < FEWEST:
                return None
            eye = np.linalg.solve(A[best].sum(0), b[best].sum(0))
            p = np.einsum("ni,nij->nj", X - eye, back)
            best = (p[:, 2] > .02) & (((p[:, :2]/np.maximum(p[:, 2:], 1e-3) - flat)**2).sum(1) < close**2)
        return (eye, np.flatnonzero(best)) if best.sum() >= FEWEST else None

    @staticmethod
    def meet(seen, turn, eye, which, X):
        """How far off the corners `which` the points X are, the drone at (turn, eye), in pixels; behind a camera: far."""
        out = np.full(len(which), 1e3)
        for v in range(len(seen.cams)):
            m = seen.view[which] == v
            if m.any():
                p = seen.sees(X[m], v, turn, eye)
                out[m] = np.where(p[:, 2] > .02, np.linalg.norm(p[:, :2]/np.maximum(p[:, 2:], 1e-3) - seen.flat[which[m]], axis=1)/seen.fine[v], 1e3)
        return out

    def turned_anyhow(self, seen, which, marks):
        """(turn, eye, which agree) of corners and their landmarks, by the picture that says it best."""
        best, close = None, 2*ERROR_PX
        for v in range(len(seen.cams)):
            m = np.flatnonzero(seen.view[which] == v)
            if len(m) < max(6, FEWEST//2 if len(seen.cams) > 1 else FEWEST):
                continue
            ok, w, t, inside = cv2.solvePnPRansac(self.points[marks[m]], seen.flat[which[m]], np.eye(3), None, flags=cv2.SOLVEPNP_AP3P,
                                                  iterationsCount=300, reprojectionError=close*seen.fine[v], confidence=.999)
            if not ok or inside is None:
                continue
            R = cv2.Rodrigues(w)[0].T
            turn, eye = seen.drone(v, R, -(R@t).ravel())
            good = m[inside.ravel()] if len(seen.cams) == 1 else np.flatnonzero(self.meet(seen, turn, eye, which, self.points[marks]) < 2*close)
            if best is None or len(good) > len(best[2]):
                best = turn, eye, good
        return best if best is not None and len(best[2]) >= FEWEST else None

    def recall(self, seen, turn, eye, before=False):
        """The same as locate() anywhere, one earlier picture after another: what stands out in one picture is clear where the
        whole map has much that looks alike. A few a time: the last ones, and all others in turn."""
        n = self.since() if before and self.since() is not None else len(self.keyframes) - (ACTIVE if before else 0)
        if n < 1:
            return None
        some = [n - 1, n - 3] + [(self.asked + k*max(1, n//RECALL)) % n for k in range(RECALL)]
        self.asked += 1
        for k in dict.fromkeys(k for k in some if k >= 0):
            marks = self.keyframes[k].mark
            found = self.locate(seen, turn, eye, None, before, only=marks[marks >= 0])
            if found is not None and len(found[2]) >= LOOP:
                return found
        return None

    def in_sight(self, seen, turn, eye, use, gate, ratio=RATIO):
        """Which corners are the landmarks `use`, each within `gate` picture widths of where it should be: (corners, landmarks)."""
        mine, theirs = [], []
        for v, f in seen.few.items():
            if not len(f):
                continue
            p = seen.sees(self.points[use], v, turn, eye)
            at = p[:, :2]/np.maximum(p[:, 2:], 1e-3)
            near = gate*seen.wide[v]
            ok = np.flatnonzero((p[:, 2] > .05) & (np.abs(at) < np.abs(seen.flat[f]).max(0) + near).all(1))
            if len(ok):
                pairs = pair_near(seen.flat[f], seen.words[f], at[ok], self.words[use[ok]], near, ratio)
                mine.append(f[pairs[:, 0]]); theirs.append(use[ok][pairs[:, 1]])
        return (np.concatenate(mine), np.concatenate(theirs)) if mine else (np.empty(0, int), np.empty(0, int))

    def locate(self, seen, turn, eye, gate, before=False, sure_turn=False, only=None):
        """(turn, eye, which corners, their landmarks) by the landmarks near where they should be: those in use, or
        (before) those of an earlier visit; gate None: any, anywhere; only: these."""
        if not len(self.points):
            return None
        now = len(self.keyframes)
        old, sure = self.fresh <= now - ACTIVE, (self.looks > 2) | (self.fresh > now - RECENT)
        if before and self.since() is not None:                          # (a piece of its own: all there was before it)
            old = self.home < self.since()
        useful = (self.looks > 2) & old & (self.open > OPEN) if before else sure if gate is None else sure & ~old
        if only is not None:
            useful = np.zeros(len(self.points), bool)
            useful[only] = True
            useful &= old | (not before)
        chosen = np.flatnonzero(useful)
        if len(chosen) < FEWEST:
            return None
        if gate is None:
            pairs = [pair(seen.words[f], self.words[chosen], None, .75 if only is None else .8) for f in seen.few.values()]
            i, j = (np.concatenate(x) for x in zip(*((f[p[:, 0]], chosen[p[:, 1]]) for f, p in zip(seen.few.values(), pairs))))
        else:
            i, j = self.in_sight(seen, turn, eye, chosen, gate)
        if len(i) < FEWEST:
            return None
        if sure_turn:                                                    # turned as the drone says: only the place is open
            got = self.stand(seen, i, self.points[j], turn, 2.5*ERROR_PX)
            return None if got is None else (turn, got[0], i[got[1]], j[got[1]])
        got = self.turned_anyhow(seen, i, j)
        return None if got is None else (got[0], got[1], i[got[2]], j[got[2]])

    def near(self, seen, turn, eye, gate):
        """Which corners are landmarks in use, each close to where it should be: (corners, landmarks)."""
        now = len(self.keyframes)
        use = np.flatnonzero((self.fresh > now - ACTIVE) & ((self.looks > 2) | (self.fresh > now - RECENT)))
        return self.in_sight(seen, turn, eye, use, gate, .92) if len(use) else (use, use)

    def settle(self, turn, eye, seen, which, marks, time=None, prior=None, held=None):
        """The drone put right against landmarks that stay, seen as the corners `which`; (turn, eye, which agree). A few landmarks close together can't
        tell a small turn from a small step aside: with `time` what the drone says of both since the last place counts too; held:
        (turn, eye, how sure [rad], [m]): where it is known to be."""
        X, view, up = self.points[marks], seen.view[which], self.up(prior or {})
        flat, sigma, on, at = seen.flat[which], seen.fine[view][:, None], seen.turn[view], seen.at[view]
        heavy = np.minimum(1, HEAVY[0]/np.maximum(np.bincount(view, minlength=len(seen.cams)), 1))[view]
        want = there = None
        if held is not None:
            want, there, loose, wide = held
        elif time is not None and self.last is not None:
            own = self.last["prior"]
            w, e = self.expect(time, prior)
            if own.get("turn") is not None and prior.get("turn") is not None:
                want, loose = w, SIGMA_TURN[0] + SIGMA_TURN[1]*np.linalg.norm(turn_of(own["turn"].T@prior["turn"]))
            way = went(own, prior)
            if self.metres and way is not None:
                there, wide = e, way_sigma(way)
        for _ in range(8):
            y = (X - eye)@turn
            p = np.einsum("ni,nij->nj", y - at, on)
            z = np.maximum(p[:, 2], 1e-3)
            r = (p[:, :2]/z[:, None] - flat)/sigma
            far = np.linalg.norm(r, axis=1)
            w = np.where(far < 2, 1., 2/np.maximum(far, 1e-9))*heavy
            D = np.zeros((len(X), 2, 3))
            D[:, 0, 0] = D[:, 1, 1] = 1/z
            D[:, 0, 2], D[:, 1, 2] = -p[:, 0]/z**2, -p[:, 1]/z**2
            D = D/sigma[..., None]@np.swapaxes(on, 1, 2)
            J = np.concatenate([D@cross(y), -D@turn.T], 2)
            A = np.einsum("n,nki,nkj->ij", w, J, J)
            g = np.einsum("n,nki,nk->i", w, J, r)
            if up is not None:
                K = (-turn@cross(np.asarray(up)))[:2]/SIGMA_UP
                e = (turn@up)[:2]/SIGMA_UP
                A[:3, :3] += K.T@K
                g[:3] += K.T@e
            if want is not None:
                A[:3, :3] += np.eye(3)/loose**2
                g[:3] += turn_of(want.T@turn)/loose**2
            if there is not None:
                A[3:, 3:] += np.eye(3)/wide**2
                g[3:] += (eye - there)/wide**2
            d = np.linalg.solve(A + np.eye(6)*1e-6, -g)
            turn, eye = turn@turned(d[:3]), eye + d[3:]
            if np.abs(d).max() < 1e-6:
                break
        return turn, eye, self.meet(seen, turn, eye, which, X) < 2*ERROR_PX

    # Pictures -----------------------------------------------------------------------------------------------------
    def look(self, time, pictures, prior=None):
        """The pictures (a list of Picture) of the moment `time` [s]. prior: what the drone says of that moment: turn (its axes → its
        frame), eye [m] (sure: False when it hasn't known its speed all the time since the last ones), range [m]; any may be missing.
        Returns dict(state, turn, eye, matched, by: how many landmarks each camera found, keyframe)."""
        self.leg += (prior or {}).get("sure") is False
        prior = dict(prior or {}, leg=self.leg)
        seen = Looks(pictures, self.rig)
        r = self.find(time, seen, prior) if self.keyframes else self.begin(time, seen, prior)
        if self.wrong():
            self.again()
            return dict(self.begin(time, seen, prior), restarted=True)
        return r

    def wrong(self):
        """Whether a map that has hardly begun has the drone where it can't have got to: its first pictures, a hand above the floor, say
        little, and now and then a beginning made of them has it metres away."""
        if not self.metres or not 0 < len(self.keyframes) < YOUNG:
            return False
        K, now = self.keyframes[0], self.last
        if K.prior.get("eye") is None or now["prior"].get("eye") is None:
            return False
        off = now["eye"] - K.eye - (now["prior"]["eye"] - K.prior["eye"])
        return bool(np.linalg.norm(off) > LEAP[0] + LEAP[1]*(now["time"] - K.time))

    def find(self, time, seen, prior):
        """The place of these pictures in the map there is."""
        turn, eye = self.expect(time, prior)
        found = None
        sure = prior.get("turn") is not None and self.last["prior"].get("turn") is not None
        if not len(seen):
            return self.missed(time, seen, prior, 0)
        if went(self.last["prior"], prior) is not None and self.metres and self.lost < 20:
            found = self.locate(seen, turn, eye, NARROW, sure_turn=sure)
        if found is None and self.lost < 3:
            found = self.locate(seen, turn, eye, GATE, sure_turn=sure)
        if found is None and self.lost < 3 and sure:                     # (turning quickly, it doesn't say to the degree how far)
            found = self.locate(seen, turn, eye, GATE)
        if found is None and self.lost:
            found = self.locate(seen, turn, eye, None) or self.recall(seen, turn, eye)
            if found is not None:
                self.wake(found[3])
        if found is None:
            return self.missed(time, seen, prior, 0)
        turn, eye, which, marks = found
        turn, eye, ok = self.settle(turn, eye, seen, which, marks, time, prior)
        for _ in range(2):                                               # again, with all that is where it should be now
            which, marks = self.near(seen, turn, eye, CLOSE)
            if len(which) < 6:
                break
            turn, eye, ok = self.settle(turn, eye, seen, which, marks, time, prior)
            which, marks = which[ok], marks[ok]
        if len(which) < FEWEST or self.astray(turn, eye, time, prior):
            return self.missed(time, seen, prior, len(which))
        self.first = None
        gap = time - self.last["time"]
        speed = (eye - self.last["eye"])/gap if 0 < gap < 1 and self.lost == 0 else None
        self.lost = 0
        self.last = dict(time=time, turn=turn, eye=eye, prior=prior, speed=speed)
        mark = np.full(len(seen), -1)
        mark[which] = marks
        new = self.wanted(turn, eye, seen, mark)
        if new and self.apart is not None and len(self.keyframes) - self.apart > APART:
            self.again()
            return dict(self.begin(time, seen, prior), restarted=True)
        if new:
            self.keep(time, turn, eye, seen, mark, prior)
            turn, eye = self.last["turn"], self.last["eye"]
        by = {cam: int(n) for cam, n in zip(seen.cams, np.bincount(seen.view[which], minlength=len(seen.cams)))}
        return dict(state="tracking", turn=turn, eye=eye, matched=len(which), by=by, keyframe=self.keyframes[-1] if new else None)

    def missed(self, time, seen, prior, matched):
        """No place for these pictures. A map that has hardly begun begins again; in one with a size the drone's own
        reckoning goes on, and lays new landmarks until known ones are seen again. Where the drone was unsure of that as
        well, a piece of its own begins."""
        self.lost += 1
        reckoned = went(self.last["prior"], prior) is not None
        if self.lost > 1 and self.metres and reckoned and prior.get("turn") is not None:
            return self.bridge(time, seen, prior)
        if self.lost > 3 and len(self.keyframes) >= YOUNG and self.metres and prior.get("turn") is not None:
            return self.bridge(time, seen, prior, apart=True)
        if self.lost > 3 and len(self.keyframes) < YOUNG:
            self.again()
            return dict(self.begin(time, seen, prior), restarted=True)
        return dict(state="lost" if self.lost > 1 else "unsure", matched=matched)

    def two(self, F, here, fewest):
        """The move from the pictures F to these, by the camera that sees it best, and what it saw both times: dict(cam, its turns,
        eyes, points: at any size; pairs of corners), or how many corners agree."""
        best = 0
        for v, cam in enumerate(here["seen"].cams):
            u = F["seen"].of(cam)
            got = 0 if u is None else self.pair_of(F, here, u, v, fewest)
            if isinstance(got, int):
                best = max(best, got) if isinstance(best, int) else best
            elif isinstance(best, int) or len(got["pairs"]) > len(best["pairs"]):
                best = got
        return best

    def pair_of(self, F, here, u, v, fewest):
        """two() for one camera: picture u of F and v of these."""
        A, B, prior = F["seen"], here["seen"], here["prior"]
        mine, theirs = A.few[u], B.few[v]
        pairs = pair(A.words[mine], B.words[theirs])
        pairs = np.stack([mine[pairs[:, 0]], theirs[pairs[:, 1]]], 1)
        if len(pairs) < fewest + 5:
            return len(pairs)
        a, b = A.flat[pairs[:, 0]], B.flat[pairs[:, 1]]
        fine = B.fine[v]
        close = 1.5*fine
        ta, tb = F["prior"].get("turn"), prior.get("turn")
        start = F.get("turn", ta)
        if start is None:
            start = np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]])@A.turn[u].T
        start = start@A.turn[u]
        if ta is not None and tb is not None:                            # turned as the drone says: only the way is unknown
            rel = A.turn[u].T@ta.T@tb@B.turn[v]                          # (camera b → camera a)
            va, vb = (np.concatenate([x, np.ones((len(x), 1))], 1) for x in (a, b))
            normal = np.cross(va, vb@rel.T)
            slip = np.linalg.norm(normal, axis=1)/np.maximum(np.linalg.norm(va, axis=1)*np.linalg.norm(vb, axis=1), 1e-9)
            if np.median(slip) < .05:
                return len(pairs)
            unit = normal/np.maximum(np.linalg.norm(normal, axis=1), 1e-9)[:, None]
            best = 0, None, None
            for i, j in np.random.default_rng(0).integers(0, len(unit), (300, 2)):
                w = np.cross(unit[i], unit[j])
                if np.linalg.norm(w) < .05:
                    continue
                w /= np.linalg.norm(w)
                ok = np.abs(normal@w) < 6*close
                if ok.sum() > best[0]:
                    best = ok.sum(), w, ok
            if best[0] < fewest + 5:
                return int(best[0])
            away, inside = best[1], best[2]
        else:
            E, mask = cv2.findEssentialMat(a, b, np.eye(3), method=cv2.USAC_DEFAULT, prob=.999, threshold=close)
            if E is None or E.shape != (3, 3) or mask.sum() < fewest + 5:
                return len(pairs)
            _, R, w, _ = cv2.recoverPose(E, a, b, np.eye(3), mask=mask.copy())
            rel, away, inside = R.T, -(R.T@w).ravel(), mask.ravel() > 0
        a, b, pairs = a[inside], b[inside], pairs[inside]
        turns, eyes = np.stack([start, start@rel]), np.stack([np.zeros(3), start@away])
        X, angle, da, db = lay(turns[0], eyes[0], a, turns[1], eyes[1], b)
        if np.median(da) < 0:
            eyes[1] = -eyes[1]
            X, angle, da, db = lay(turns[0], eyes[0], a, turns[1], eyes[1], b)
        good = (da > 0) & (db > 0) & (angle > PARALLAX/2)
        if good.sum() < fewest or np.median(angle[good]) < PARALLAX:
            return int(good.sum())
        X, a, b, pairs = X[good], a[good], b[good], pairs[good]
        size = np.median(da[good])
        X, eyes = X/size, eyes/size
        n = len(X)
        ups = [None if up is None else S.turn[k].T@up for S, k, up in ((A, u, self.up(F["prior"])), (B, v, self.up(prior)))]
        turns, eyes, X, far, _ = adjust(turns, eyes, np.array([False, True]), X, np.repeat([0, 1], n), np.tile(np.arange(n), 2),
                                     np.concatenate([a, b]), fine, ups,
                                     bends=[(0, 1, rel, SIGMA_TURN[0] + SIGMA_TURN[1]*np.linalg.norm(turn_of(rel)))] if ta is not None and tb is not None else (), steps=12)
        ok = (far.reshape(2, n) < ERROR_PX).all(0) & (((X - eyes[1])@turns[1])[:, 2] > 0)
        return dict(cam=B.cams[v], u=u, v=v, turns=turns, eyes=eyes, X=X[ok], pairs=pairs[ok]) if ok.sum() >= fewest else int(ok.sum())

    @staticmethod
    def way_of(F, here, got):
        """How far the camera of two() went, as the drone has it [m]; None: it doesn't say."""
        way = went(F["prior"], here["prior"])
        ta, tb = F["prior"].get("turn"), here["prior"].get("turn")
        if way is None or ta is None or tb is None:
            return None if way is None else np.linalg.norm(way)
        return np.linalg.norm(way + tb@here["seen"].at[got["v"]] - ta@F["seen"].at[got["u"]])

    def grow(self, X, words, number, open, borne=False, lent=False):
        """New landmarks, seen by two keyframes (lent: by one), the last of them `number`: their numbers."""
        n, first = len(X), len(self.points)
        self.points, self.words = np.concatenate([self.points, X]), np.concatenate([self.words, words])
        self.looks = np.concatenate([self.looks, np.full(n, 1 if lent else 2)])
        self.fresh, self.home = (np.concatenate([a, np.full(n, number)]) for a in (self.fresh, self.home))
        self.borne, self.lent, self.open = (np.concatenate([a, np.broadcast_to(b, n)]) for a, b in ((self.borne, borne), (self.lent, lent), (self.open, open)))
        return first + np.arange(n)

    def angles(self, marks, eye):
        """From how far aside landmarks are seen from `eye`, against where they were laid [rad]."""
        a, b = self.points[marks] - self.homes()[self.home[marks]], self.points[marks] - eye
        return np.arccos(np.clip((a*b).sum(1)/np.maximum(np.linalg.norm(a, axis=1)*np.linalg.norm(b, axis=1), 1e-12), -1, 1))

    def homes(self):
        return np.array([k.eye for k in self.keyframes])

    def add(self, F, here, got, size, base):
        """Two sets of pictures as keyframes, and what two() found as landmarks, `size` times larger; base: where the drone was at F."""
        first, number, X = len(self.points), len(self.keyframes), got["X"]
        turn = got["turns"][0]@F["seen"].turn[got["u"]].T
        eye = base + turn@F["seen"].at[got["u"]]                          # (the camera, then)
        n = len(X)
        a, b = X - got["eyes"][0], X - got["eyes"][1]
        self.grow(eye + X*size, here["seen"].words[got["pairs"][:, 1]], number + 1, np.arccos(np.clip((a*b).sum(1)/np.linalg.norm(a, axis=1)/np.linalg.norm(b, axis=1), -1, 1)))
        for k, (at, v) in enumerate(((F, got["u"]), (here, got["v"]))):
            mark = np.full(len(at["seen"]), -1)
            mark[got["pairs"][:, k]] = first + np.arange(n)
            turn, place = at["seen"].drone(v, got["turns"][k], eye + got["eyes"][k]*size)
            self.keyframes.append(Keyframe(number + k, at["time"], turn, place, at["seen"], mark, at["prior"]))
        K = self.keyframes[-1]
        if len(K.seen.cams) > 1:
            self.discover(K)                                              # (and what the other cameras saw both times)
        return K

    def begin(self, time, seen, prior):
        """The first landmarks: from two sets of pictures far enough apart."""
        F, here = self.first, dict(time=time, seen=seen, prior=prior)
        if max((len(f) for f in seen.few.values()), default=0) < 60 or self.too_low(time, prior):
            return dict(state="starting", matched=0)
        if F is None:
            self.first = here
            return dict(state="starting", matched=0)
        got = self.two(F, here, 30)
        if isinstance(got, int):
            if got < 35 or time - F["time"] > 8:
                self.first = here
            return dict(state="starting", matched=got)
        # (cameras apart on the drone fit together at one size only: the drone's word for it until it is measured)
        way, size = self.way_of(F, here, got) if np.any(seen.at) else None, 1.
        if way is not None and way > .02:
            size = way/max(np.linalg.norm(got["eyes"][1] - got["eyes"][0]), 1e-9)
        K = self.add(F, here, got, size, np.zeros(3) if F["prior"].get("eye") is None else np.asarray(F["prior"]["eye"], float))
        self.first = None
        self.last = dict(time=time, turn=K.turn, eye=K.eye, prior=prior)
        self.measure()
        self.anchor()
        self.last.update(turn=K.turn, eye=K.eye)
        return dict(state="tracking", turn=K.turn, eye=K.eye, matched=len(got["X"]), by={got["cam"]: len(got["X"])}, keyframe=K)

    def too_low(self, time, prior):
        """Whether to wait until it is higher: it lifts off just now, or flies as low as that."""
        says = [v for v in (prior.get("range"), None if prior.get("eye") is None else prior["eye"][2]) if v is not None]
        if not says or max(says) >= LOW[0]:
            return False
        if self.low is None:
            self.low = time
        return time - self.low < LOW[1]

    def bridge(self, time, seen, prior, apart=False):
        """Where no known landmark is in sight: the place as the drone reckons it from the last sure one. apart: it doesn't
        know that either. Then a piece of its own begins, its size by the rangefinder; been_here joins it to the rest."""
        turn, eye = self.expect(time, prior)
        F, here = self.first, dict(time=time, seen=seen, prior=prior, turn=turn, eye=eye)
        out = dict(state="lost", matched=0) if apart else dict(state="reckoned", turn=turn, eye=eye, matched=0)
        if F is None or "eye" not in F or time - F["time"] > 3:
            self.first = here if len(seen) >= 30 else None
            return out
        way = np.linalg.norm(eye - F["eye"])
        got = self.two(F, here, FEWEST) if (apart or way > .05) and len(seen) >= 30 else 0
        if isinstance(got, int):
            if way > .4 or apart and (got < 2*FEWEST or time - F["time"] > 1.5):
                self.first = here
            return out
        if apart:
            sizes = [self.beam_size(at, v, got["pairs"][:, k], got["turns"][k], got["eyes"][k], got["X"]) for k, (at, v) in enumerate(((F, got["u"]), (here, got["v"])))]
            sizes = [s for s in sizes if s]
            if not sizes:
                return out
            size = float(np.mean(sizes))
        else:
            far = np.linalg.norm(seen.camera(got["v"], turn, eye)[1] - F["seen"].camera(got["u"], F["turn"], F["eye"])[1])
            size = far/max(np.linalg.norm(got["eyes"][1]), 1e-9)
        K = self.add(F, here, got, size, F["eye"])
        self.first, self.lost = None, 0
        self.keyframes[-2].reckoned, self.keyframes[-2].leapt = True, apart
        if apart and self.apart is None:
            self.apart = K.number - 1
        elif not apart:
            self.bridged = K.number - 1
        self.last = dict(time=time, turn=K.turn, eye=K.eye, prior=prior)
        return dict(state="tracking", turn=K.turn, eye=K.eye, matched=len(got["X"]), by={got["cam"]: len(got["X"])}, keyframe=K, bridged=True)

    def beam_size(self, at, v, which, turn, eye, X):
        """How many times larger a picture's points X are, by the rangefinder; None: it says nothing of them."""
        look, axis = at["seen"].rays[which], turn@at["seen"].turn[v].T@self.axis
        near = look@self.axis > np.cos(2*self.beam)*np.linalg.norm(look, axis=1)
        if not at["prior"].get("range") or near.sum() < 5:
            return None
        along = (X[near] - eye)@axis
        return at["prior"]["range"]/np.median(along) if np.median(np.abs(along/np.median(along) - 1)) < .15 else None

    def deep(self, seen, v, mark, turn, eye):
        """How far what picture v sees is, by its landmarks in the middle; None: it has none."""
        known = mark[seen.few[v]]
        known = known[known >= 0]
        return float(np.median(seen.sees(self.points[known], v, turn, eye)[:, 2])) if len(known) else None

    def wanted(self, turn, eye, seen, mark):
        """Whether these pictures are worth keeping: the drone stands or looks elsewhere, or a camera sees much that has no landmark."""
        K = self.keyframes[-1]
        if np.degrees(np.arccos(np.clip((np.trace(K.turn.T@turn) - 1)/2, -1, 1))) > 9:
            return True
        way = np.linalg.norm(eye - K.eye)
        for v, cam in enumerate(seen.cams):
            deep = self.deep(seen, v, mark, turn, eye)
            if deep is not None and way > .1*deep:
                return True
            u = K.seen.of(cam)
            if u is not None and (mark[seen.few[v]] >= 0).sum() < .5*(K.mark[K.seen.few[u]] >= 0).sum():
                return True
        return False

    def keep(self, time, turn, eye, seen, mark, prior):
        K = Keyframe(len(self.keyframes), time, turn, eye, seen, mark, prior)
        self.keyframes.append(K)
        old = mark[mark >= 0]
        self.words[old], self.fresh[old] = seen.words[mark >= 0], K.number
        self.looks[old] += 1
        self.open[old] = np.maximum(self.open[old], self.angles(old, eye))
        self.discover(K)
        self.improve()
        if self.bridged is not None and K.number - self.bridged > APART:
            self.bridged = None
        if self.since() is not None or K.number % 2 == 0:
            self.been_here(K)
        if not self.metres or K.number % 2:
            self.measure()
        self.upright()
        self.anchor()
        self.last.update(turn=K.turn, eye=K.eye)

    def discover(self, K):
        """New landmarks from what this keyframe and the ones that saw the same place have no landmark for, whichever camera did."""
        shared = self.neighbours(K)
        others = sorted({k.number for k in self.keyframes[max(0, K.number - 5):K.number]} | {n for n, _ in shared[:4]}, reverse=True)
        deep = [self.deep(K.seen, v, K.mark, K.turn, K.eye) or 0. for v in range(len(K.seen.cams))]
        free, new = {n: self.free(self.keyframes[n]) for n in (*others, K.number)}, []
        for same in (True, False):                                       # (the same camera's first: they look most alike)
            for other in (self.keyframes[n] for n in others):
                for v, cam in enumerate(K.seen.cams):
                    for u, theirs in enumerate(other.seen.cams):
                        if (cam == theirs) == same:
                            self.discover_in(K, v, other, u, deep[v], free, new)
        if new:
            X, corners, open, home = (np.concatenate(x) for x in zip(*new))
            words = K.seen.words[corners]
            self.grow(X, words, K.number, open, self.borne_out(X, words, [self.keyframes[n] for n in others], 2*ERROR_PX, home))

    def free(self, K):
        """Which corners of a keyframe have no landmark, or a lent one."""
        out = K.mark < 0
        out[~out] = self.lent[K.mark[~out]]
        return out

    def discover_in(self, K, v, other, u, deep, free, new):
        """discover() for picture v of K and u of another keyframe. free: each keyframe's corners without a landmark; new: what is found
        goes there: the points, K's corners, their angles and the other keyframe's number."""
        close = ERROR_PX*K.seen.fine[v]
        (ta, ea), (tb, eb) = other.camera(u), K.camera(v)
        if ta[:, 2]@tb[:, 2] < np.cos(min(np.pi, .9*(K.seen.half[v] + other.seen.half[u]))):      # (they look past each other)
            return
        if np.linalg.norm(eb - ea) < max(1e-6, PARALLAX*deep):       # (so close together only what isn't there seems to be somewhere: right before the lens)
            return
        i, j = (f[free[k.number][f]] for k, f in ((K, K.seen.few[v]), (other, other.seen.few[u])))
        if len(i) < 2 or len(j) < 2:
            return
        a = np.concatenate([other.seen.flat[j], np.ones((len(j), 1))], 1)@ta.T@tb
        b = np.concatenate([K.seen.flat[i], np.ones((len(i), 1))], 1)
        line = np.cross(tb.T@(ea - eb), a)                           # where in K each of the other's looks passes
        off = np.abs(b@line.T)/np.maximum(np.linalg.norm(line[:, :2], axis=1), 1e-9)
        pairs = pair(K.seen.words[i], other.seen.words[j], off < 1.5*close, .85)
        if not len(pairs):
            return
        i, j = i[pairs[:, 0]], j[pairs[:, 1]]
        X, angle, da, db = lay(ta, ea, other.seen.flat[j], tb, eb, K.seen.flat[i])
        good = (da > .02) & (db > .02) & (angle > PARALLAX)
        for t, e, f, fine in ((ta, ea, other.seen.flat[j], other.seen.fine[u]), (tb, eb, K.seen.flat[i], K.seen.fine[v])):
            p = (X - e)@t
            good &= np.linalg.norm(p[:, :2]/np.maximum(p[:, 2:], 1e-3) - f, axis=1) < ERROR_PX*fine
        if not good.any():
            return
        i, j, X = i[good], j[good], X[good]
        ids = len(self.points) + sum(len(n[0]) for n in new) + np.arange(len(X))
        new.append((X, i, angle[good], np.full(len(X), other.number)))
        K.mark[i], other.mark[j] = ids, ids
        free[K.number][i] = free[other.number][j] = False

    def borne_out(self, X, words, others, gate, home):
        """Two looks along the same line agree on a point by chance, too: on a carpet, or on a thing that has just come into
        the picture. Which of the points X a third keyframe has something like, where it should be (gate: in pixels); home: the keyframe
        each was laid from."""
        borne = np.zeros(len(X), bool)
        for k in others:
            for v, f in k.seen.few.items():
                p = k.seen.sees(X, v, k.turn, k.eye)
                there = p[:, :2]/np.maximum(p[:, 2:], 1e-3)
                ask = np.flatnonzero(~borne & (home != k.number) & (p[:, 2] > .02) & (np.abs(there) < 3).all(1))
                if len(ask) and len(f):
                    borne[ask[pair_near(k.seen.flat[f], k.seen.words[f], there[ask], words[ask], gate*k.seen.fine[v], 1.)[:, 1]]] = True
        return borne

    def sure(self, marks):
        """Which landmarks more than two keyframes agree on."""
        return ((self.looks[marks] > 2) | self.borne[marks]) & ~self.lent[marks]

    def spun(self, K, size):
        """Whether the drone has turned on the spot since the keyframe before K. size: how far the things in sight are."""
        if not 0 < K.number < len(self.keyframes) or self.keyframes[K.number] is not K:      # (the first; or the map has begun again)
            return False
        return np.linalg.norm(K.eye - self.keyframes[K.number - 1].eye) <= SPOT*size

    def lend(self, K, deep):
        """Landmarks from a picture's depth, where it has none of its own, when the drone has turned on the spot (spun): two looks
        then say nothing of how far a thing is, and it would lose sight of all it knows. Nor does it matter much there: deep, how far
        each of K's corners is (0: not known), may be rough. Two looks from apart replace them (discover)."""
        cell = np.concatenate([np.floor(K.seen.flat/.16).astype(int), K.seen.view[:, None]], 1)
        known = {tuple(c) for c in cell[K.mark >= 0]}
        f = np.array([i for i in np.flatnonzero((K.mark < 0) & (deep > 0)) if tuple(cell[i]) not in known], int)
        if len(f):                                                     # (a few in each place)
            _, place = np.unique(cell[f], axis=0, return_inverse=True)
            order = np.argsort(place.ravel(), kind="stable")
            rank = np.arange(len(f)) - np.searchsorted(place.ravel()[order], place.ravel()[order])
            f = np.sort(f[order[rank < LEND]])
        if not len(f):
            return
        X = K.eye + (K.seen.at[K.seen.view[f]] + K.seen.rays[f]*deep[f, None])@K.turn.T
        K.mark[f] = self.grow(X, K.seen.words[f], K.number, PARALLAX, lent=True)

    def wake(self, marks):
        """Old landmarks are in use again: those that were seen along with these."""
        mine = np.zeros(len(self.points), bool)
        mine[marks] = True
        for k in self.keyframes:
            seen = k.mark[k.mark >= 0]
            if mine[seen].sum() >= 8:
                self.fresh[seen] = np.maximum(self.fresh[seen], len(self.keyframes) - 1)

    def since(self):
        """The first keyframe of what isn't tied to the rest yet; None: all is."""
        return self.bridged if self.apart is None else self.apart

    def been_here(self, K):
        """Whether this keyframe sees landmarks of an earlier visit. Then the way since is straightened, so that both agree."""
        found = self.locate(K.seen, K.turn, K.eye, 2*GATE, before=True)
        if (found is None or len(found[2]) < LOOP) and (self.since() is not None or K.number % 4 == 0):
            found = self.locate(K.seen, K.turn, K.eye, None, before=True)
            if found is None or len(found[2]) < LOOP:
                found = self.recall(K.seen, K.turn, K.eye, before=True)
        if found is None or len(found[2]) < LOOP:
            return
        turn, eye, which, marks = found
        mine = np.zeros(len(self.points), bool)
        mine[marks] = True
        A = max(self.keyframes[:-1], key=lambda k: mine[k.mark[k.mark >= 0]].sum())
        bend, side = self.strayed(A.number, K.number, K.eye)              # (a few landmarks on one wall say little of some directions)
        turn, eye, ok = self.settle(turn, eye, K.seen, which, marks, prior=K.prior, held=(K.turn, K.eye, bend, side))
        which, marks = which[ok], marks[ok]
        if len(which) < LOOP or np.degrees(np.arccos(np.clip((turn@K.turn.T)[2, 2], -1, 1))) > 4:
            return
        if self.strays(A.number, K.number, turn, eye) > ODD:
            return
        if np.linalg.norm(eye - K.eye) > .01 or np.linalg.norm(turn_of(K.turn.T@turn)) > np.radians(.5):
            here = self.fits(K, K.turn, K.eye)
            if len(self.fits(K, turn, eye)[0]) > BETTER*len(here[0]) + 5:
                self.straighten(A.number, K.number, turn, eye)
            elif len(here[0]) >= FEWEST:                                  # (where it already is explains them as well: some landmarks are off, not the drone)
                which, marks = here
        free = K.mark[which] < 0                                          # (a corner with a new landmark keeps that)
        K.mark[which[free]] = marks[free]
        self.looks[marks[free]] += 1
        self.wake(marks)

    def stiff(self, i, j):
        """How far off the step from one keyframe to the next may be: its place [m], its heading [rad]."""
        a, b = self.keyframes[i], self.keyframes[j]
        far = np.linalg.norm(b.eye - a.eye)
        if b.leapt:
            return 5., np.radians(1.5)
        if b.reckoned:
            return .03 + .1*far + .03*(b.time - a.time), np.radians(1.5)
        return .004 + .03*far, np.radians(.3) + .03*far

    def fits(self, K, turn, eye):
        """The corners of a keyframe, and the landmarks of earlier visits they are, that agree with its being at (turn, eye)."""
        old = self.fresh <= len(self.keyframes) - ACTIVE if self.since() is None else self.home < self.since()
        use = np.flatnonzero((self.looks > 2) & old & (self.open > OPEN))
        which, marks = self.in_sight(K.seen, turn, eye, use, CLOSE) if len(use) else (use, use)
        ok = self.meet(K.seen, turn, eye, which, self.points[marks]) < 2*ERROR_PX
        return which[ok], marks[ok]

    def strayed(self, a, b, eye):
        """How far the way from keyframe a to b, at `eye`, may have gone astray: its heading [rad], its place [m]."""
        steps = np.array([self.stiff(i, i + 1) for i in range(a, b)]).reshape(-1, 2)
        eyes = np.array([k.eye for k in self.keyframes[a:b]]).reshape(-1, 3)
        bends = steps[:, 1]
        return np.sqrt((bends**2).sum() + .02**2), np.sqrt(((bends*np.linalg.norm(eyes - eye, axis=1))**2).sum() + (steps[:, 0]**2).sum() + .05**2)

    def strays(self, a, b, turn, eye):
        """How much farther keyframe b would be moved, to (turn, eye), than the way from a to it can have strayed, in the
        sigmas of its steps. Much looks alike (a carpet, a row of windows): what is too far is another place."""
        if b <= a:
            return 0.
        K = self.keyframes[b]
        bend, side = self.strayed(a, b, K.eye)
        R = turn@K.turn.T
        return max(abs(np.arctan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))/bend, np.linalg.norm(eye - K.eye)/side)

    def straighten(self, a, b, turn, eye):
        """The path put right with keyframe b at (turn, eye), as a's landmarks have it: heading and place of every keyframe,
        each step kept as much as it can; the tilt stays, gravity has it right. The landmarks go along."""
        n = len(self.keyframes)
        eyes, turns = np.array([k.eye for k in self.keyframes]), np.array([k.turn for k in self.keyframes])
        def twist(R):
            return np.arctan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1])
        steps = [(i, i + 1, eyes[i + 1] - eyes[i], 0., False) for i in range(n - 1)] + [(x, y, eyes[y] - eyes[x], 0., True) for x, y in self.loops]
        steps.append((a, b, eye - eyes[a], twist(turn@turns[b].T), True))
        yaw, place = np.zeros(n), eyes.copy()
        for _ in range(4):
            rows, cols, vals, rhs = [], [], [], []
            for m, (i, j, way, bend, loop) in enumerate(steps):
                s, w = (.02, np.radians(.7)) if loop else self.stiff(i, j)
                c, q = np.cos(yaw[i]), np.sin(yaw[i])
                go = np.array([c*way[0] - q*way[1], q*way[0] + c*way[1], way[2]])
                rhs += [*(-(place[j] - place[i] - go)/s), -(yaw[j] - yaw[i] - bend)/w]
                for k in range(3):
                    rows += [4*m + k]*2; cols += [4*j + k, 4*i + k]; vals += [1/s, -1/s]
                rows += [4*m, 4*m + 1]; cols += [4*i + 3]*2; vals += [go[1]/s, -go[0]/s]
                rows += [4*m + 3]*2; cols += [4*j + 3, 4*i + 3]; vals += [1/w, -1/w]
            J = sparse.csc_matrix((vals, (rows, cols)), shape=(4*len(steps), 4*n))[:, 4:]
            d = np.concatenate([np.zeros(4), splu((J.T@J + 1e-9*sparse.eye(4*n - 4)).tocsc()).solve(J.T@np.array(rhs))]).reshape(n, 4)
            place += d[:, :3]
            yaw += d[:, 3]
            if np.abs(d).max() < 1e-5:
                break
        self.loops.append((a, b))
        if self.apart is not None and a < self.apart <= b:
            self.apart = None
        if self.bridged is not None and a < self.bridged <= b:
            self.bridged = None
        c, q, o = np.cos(yaw), np.sin(yaw), np.zeros(n)
        R = np.stack([c, -q, o, q, c, o, o, o, o + 1], 1).reshape(n, 3, 3)
        h = self.home
        self.points = np.einsum("nij,nj->ni", R[h], self.points - eyes[h]) + place[h]
        for i, k in enumerate(self.keyframes):
            k.eye, k.turn = place[i], R[i]@k.turn
        self.moved += 1

    def neighbours(self, K):
        """The keyframes that share landmarks with K, the most first: [(number, how many)]."""
        mine = np.zeros(len(self.points) + 1, bool)
        mine[K.mark[K.mark >= 0]] = True
        count = [(k.number, int(mine[k.mark[k.mark >= 0]].sum())) for k in self.keyframes if k is not K]
        return sorted((c for c in count if c[1] > 10), key=lambda c: -c[1])

    def improve(self):
        """The last keyframes and what they see put right together, held by those that saw the same before them."""
        window = self.keyframes[-WINDOW:]
        use = {k.number for k in window}
        for n, _ in self.neighbours(self.keyframes[-1]):
            if len(use) >= WINDOW + AROUND:
                break
            use.add(n)
        held = use - {k.number for k in window}
        cams = [self.keyframes[n] for n in sorted(use)]
        marks, count = np.unique(np.concatenate([k.mark[k.mark >= 0] for k in cams]), return_counts=True)
        inside = np.zeros(len(self.points), bool)
        for k in window:
            inside[k.mark[k.mark >= 0]] = True
        good = inside[marks] & (count > 1)
        marks, count = marks[good], count[good]
        if len(marks) > MOST:
            marks = np.sort(marks[np.argsort(-count, kind="stable")[:MOST]])
        place = np.full(len(self.points), -1)
        place[marks] = np.arange(len(marks))
        cam, point, where = [], [], []
        seen, fine, on, at, views = [], [], [], [], 0
        for c, k in enumerate(cams):
            f = np.flatnonzero(k.mark >= 0)
            f = f[place[k.mark[f]] >= 0]
            view = k.seen.view[f]
            cam.append(np.full(len(f), c)); point.append(place[k.mark[f]]); where.append(f)
            seen.append(k.seen.flat[f]); fine.append(k.seen.fine[view]); on.append(k.seen.turn[view]); at.append(k.seen.at[view])
            views += max(1, len(np.unique(view)))
        cam, point, where, seen, fine, on, at = map(np.concatenate, (cam, point, where, seen, fine, on, at))
        free = np.array([k.number not in held and k.number > 0 for k in cams])
        if not held and len(window) == WINDOW and window[0].number > 0:
            free[0] = False
        moves, beams, bends = [], [], []
        for c in range(1, len(cams)):
            a, b = cams[c - 1], cams[c]
            if a.prior.get("turn") is not None and b.prior.get("turn") is not None and b.time - a.time < 3:
                bend = a.prior["turn"].T@b.prior["turn"]
                bends.append((c - 1, c, bend, SIGMA_TURN[0] + SIGMA_TURN[1]*np.linalg.norm(turn_of(bend))))
            way = went(a.prior, b.prior, a.turn)
            if way is None and b.leapt:                              # (a piece of its own stays where it was put)
                moves.append((c - 1, c, b.eye - a.eye, .05))
            elif self.metres and way is not None and b.time - a.time < 3:
                moves.append((c - 1, c, way, way_sigma(way)))
        for c, k in enumerate(cams):
            r = k.prior.get("range")
            if self.metres and r:
                which = self.around_beam(k)
                which = place[which] if which is not None else np.empty(0, int)
                if (which >= 0).sum() > 3:
                    beams.append((c, which[which >= 0], self.axis, r, .03 + .06*r))
        rig, names = self.loose_cameras(cams, cam, where)
        turns, eyes, X, far, sits = adjust(np.stack([k.turn for k in cams]), np.stack([k.eye for k in cams]), free, self.points[marks],
                                     cam, point, seen, fine, [self.up(k.prior) for k in cams], moves, beams, bends, on=(on, at), views=views, rig=rig)
        for c, k in enumerate(cams):
            if free[c]:
                k.turn, k.eye = turns[c], eyes[c]
        self.points[marks] = X
        if names:
            self.sit(names, sits, use, marks)
        for c, k in enumerate(cams):                                     # looks that don't agree are let go
            bad = (cam == c) & (far > 2*ERROR_PX)
            if bad.any():
                gone = k.mark[where[bad]]
                k.mark[where[bad]] = -1
                np.subtract.at(self.looks, gone, 1)
        if len(self.keyframes) % 8 == 0:
            self.forget()

    def path(self, step=.07, apart=1., pause=3.):
        """Where the drone has been: its keyframes' places, and points between two of them that follow each other closely."""
        out = []
        for a, b in zip([None] + self.keyframes, self.keyframes):
            if a is not None and not b.leapt and b.time - a.time < pause:
                far = np.linalg.norm(b.eye - a.eye)
                if far < apart:
                    out += [a.eye + (b.eye - a.eye)*k*step/far for k in range(1, int(np.ceil(far/step)))]
            out.append(b.eye)
        return out

    def loose_cameras(self, cams, cam, where):
        """The cameras that may sit a little otherwise than is said of them, for adjust(): all that see enough but one, which holds the
        others: the one that looks along the rangefinder, or the first. (its `rig`, their names)"""
        first = cams[-1].seen
        fixed = first.cams[int(np.argmax(first.turn[:, :, 2]@self.axis))]
        whose, names = np.full(len(cam), -1), []
        for name in {c for k in cams for c in k.seen.cams} - {fixed}:
            mine = np.zeros(len(cam), bool)
            for c, k in enumerate(cams):
                v = k.seen.of(name)
                if v is not None:
                    at = cam == c
                    mine[at] = k.seen.view[where[at]] == v
            if mine.sum() > 60:
                whose[mine] = len(names)
                names.append(name)
        if not names:
            return None, names
        said = np.array([turn_of(self.rig.get(n, np.eye(3))) for n in names])
        return (whose, said, SIGMA_RIG[0], np.array([max(SIGMA_RIG[2], SIGMA_RIG[1]/(1 + self.rigged.get(n, 0)/10)**.5) for n in names])), names

    def sit(self, names, sits, use, marks):
        """What adjust() found of how cameras sit. Keyframes it didn't touch (all but `use`) follow once it adds up, and the landmarks
        laid from them (all but `marks`)."""
        for name, by in zip(names, sits):
            self.rig[name] = self.rig.get(name, np.eye(3))@by
            self.rigged[name] = self.rigged.get(name, 0) + 1
        done = np.zeros(len(self.points), bool)
        done[marks] = True
        for k in self.keyframes:
            changed = False
            for v, name in enumerate(k.seen.cams):
                if name not in names or k.number not in use and np.linalg.norm(turn_of(k.seen.rig[v].T@self.rig[name])) < SIGMA_RIG[2]*2:
                    continue
                turn, eye = k.camera(v)
                by = k.seen.sits(v, self.rig[name])
                changed = True
                f = np.flatnonzero((k.mark >= 0) & (k.seen.view == v))
                mine = k.mark[f]
                mine = mine[(self.home[mine] == k.number) & ~done[mine]]
                if len(mine):
                    self.points[mine] = eye + (self.points[mine] - eye)@(turn@by@turn.T).T
            if changed:
                k.seen.look()
                self.turned_rig += k.number not in use
        if self.turned_rig > 10:
            self.turned_rig = 0
            self.moved += 1

    def forget(self):
        """Landmarks no more than two keyframes saw go after a while."""
        now = len(self.keyframes)
        keep = (self.looks > 2) | (self.fresh > now - OLD)
        label = np.where(keep, np.cumsum(keep) - 1, -1)
        for k in self.keyframes:
            k.mark = np.where(k.mark >= 0, label[k.mark], -1)
        self.points, self.words, self.looks, self.fresh, self.home, self.borne, self.lent, self.open = (
            a[keep] for a in (self.points, self.words, self.looks, self.fresh, self.home, self.borne, self.lent, self.open))

    # Its size -----------------------------------------------------------------------------------------------------
    def around_beam(self, K):
        """The landmarks K sees around the rangefinder's beam, if they lie at one distance."""
        f = np.flatnonzero(K.mark >= 0)
        look = K.seen.rays[f]
        near = look@self.axis > np.cos(self.beam)*np.linalg.norm(look, axis=1)
        marks = K.mark[f[near]]
        if len(marks) < 5:
            return None
        along = (self.points[marks] - K.eye)@(K.turn@self.axis)
        middle = np.median(along)
        ok = np.abs(along - middle) < .12*middle
        return marks[ok] if ok.mean() > .7 else None

    def measure(self):
        """Metres, once the drone's own way or the rangefinder says them. A path that goes on from landmark to landmark
        slowly shrinks or grows: what is in use is kept at the size those say, as far as they are surer of it than the map is."""
        now = len(self.keyframes)
        ks = self.keyframes[-40 if now < EARLY else -ACTIVE:]
        says = [x for x in (self.size_by_way(now), self.size_by_range(ks)) if x]
        if not says:
            return
        by = sum(b/s**2 for b, s in says)/sum(1/s**2 for _, s in says)
        off = sum(1/s**2 for _, s in says)**-.5
        if not self.metres or now < EARLY:
            if not .02 < by < 1e6 or self.metres and abs(by - 1) < max(.03, off):
                return
            self.resize(by)
            self.moved += self.metres
            self.metres, self.sized, self.sized_at = True, off, now
            return
        mine = np.hypot(self.sized, SIGMA_SIZE[0]*(now - self.sized_at)**.5)
        part = mine**2/(mine**2 + off**2)
        self.sized, self.sized_at = max(SIGMA_SIZE[1], mine*(1 - part)**.5), now
        by = np.clip(by, .7, 1.4)**part
        if abs(by - 1) < .002:
            return
        anchor, use = ks[0].eye.copy(), self.fresh > now - ACTIVE
        self.points[use] = anchor + (self.points[use] - anchor)*by
        for k in ks:
            k.eye = anchor + (k.eye - anchor)*by

    def size_by_way(self, now):
        """How many times larger the map is by the drone's own way, and how sure that is: over steps long enough to say something."""
        ks, own, seen, off, b, far = self.keyframes, [], [], [], None, 0.
        for a in range(now - 1, -1, -1):                                  # (the last ones first, until they went far enough)
            K = ks[a]
            if b is None:
                b = K
                continue
            if K.leapt or b.leapt or any(k.reckoned for k in ks[K.number + 1:b.number + 1]) or b.time - K.time > 5:
                b = K
                continue
            way = b.eye - K.eye
            if now >= 4 and np.linalg.norm(way) < STEP*(1 if self.metres else 0) and b.number - K.number < 8:
                continue
            step, flat = went(K.prior, b.prior, K.turn), [1, 1, 0] if now >= EARLY else [1, 1, 1]      # (over furniture its height is wrong: way_sigma)
            if step is not None:
                own.append(step*flat); seen.append(way*flat); off.append(SIGMA_WAY[0]*2**.5 + SIGMA_WAY[1]*np.linalg.norm(way)/2)
            elif K.prior.get("eye") is not None and b.prior.get("eye") is not None:
                step = (b.prior["eye"] - K.prior["eye"])*[0, 0, 1]                              # (how high it is it knows all the same)
                if abs(step[2]) > .05:
                    own.append(step); seen.append(way*[0, 0, 1]); off.append(SIGMA_RISE[0] + SIGMA_RISE[1]*abs(way[2]))
            far += np.linalg.norm(way)
            b = K
            if now >= EARLY and now - a > ACTIVE and far > FAR:
                break
        if not own or np.linalg.norm(own, axis=1).sum() < (.3 if self.metres else .1):
            return None
        own, seen, off = np.array(own), np.array(seen), np.array(off)
        w = 1/off**2
        much = (w[:, None]*seen**2).sum()
        if much < 1e-12:
            return None
        by = (w[:, None]*own*seen).sum()/much
        creep = SIGMA_SCALE[2]*(ks[-1].time - ks[a].time)/np.linalg.norm(own, axis=1).sum()
        return by, float(np.sqrt((by*much**-.5 if self.metres else .1*abs(by))**2 + (SIGMA_SCALE[0]*by)**2 + (creep*by)**2))

    def size_by_range(self, ks):
        """The same by the rangefinder: how far it says the landmarks around its beam are."""
        ratios = []
        for k in ks:
            which = self.around_beam(k) if k.prior.get("range") else None
            if which is not None:
                ratios.append(k.prior["range"]/np.median((self.points[which] - k.eye)@(k.turn@self.axis)))
        if len(ratios) < (6 if self.metres else 3):
            return None
        by = float(np.median(ratios))
        wide = float(np.median(np.abs(np.array(ratios)/by - 1)))
        return (by, abs(by)*float(np.hypot(max(wide, .03)/len(ratios)**.5*1.5, SIGMA_SCALE[1]))) if wide < .15 else None

    def upright(self):
        """The whole map set upright. Each keyframe is held by those before it far more firmly than by its own word of what is up,
        which is good to a degree or two: so a lean creeps in, on the way up most of all, that none of them undoes, and six metres on
        the floor is a foot too low. What all of them say together is much surer; and, once it has flown some way, how high it says it
        is: that comes from the rangefinder and doesn't creep. (h = z + ux x + uy y + c, where the upright is (ux, uy, 1) in the map.)"""
        ups = np.array([k.turn@self.up(k.prior) for k in self.keyframes if self.up(k.prior) is not None])
        if self.apart is not None or len(ups) < UPRIGHT[0]:
            return
        lean = np.median(ups[:, :2], axis=0)
        told = [(*k.eye, k.prior["eye"][2]) for k in self.keyframes if k.prior.get("eye") is not None and k.prior.get("sure") is not False]
        if self.metres and len(told) >= UPRIGHT[0]:
            P = np.array(told)
            for _ in range(3):                                           # (a step in the floor that it took for its own rise: left out)
                A, b = P[:, :2] - P[:, :2].mean(0), P[:, 3] - P[:, 2] - (P[:, 3] - P[:, 2]).mean()
                says = A.T@A/LEVEL[0]**2/LEVEL[1]
                there = np.linalg.solve(says + np.eye(2)/BIASED**2, A.T@b/LEVEL[0]**2/LEVEL[1] + lean/BIASED**2)
                off = np.abs(b - A@there)
                off -= np.median(off)
                if (off < 3*LEVEL[0]).all() or (off < 3*LEVEL[0]).sum() < UPRIGHT[0]:
                    break
                P = P[off < 3*LEVEL[0]]
            if np.linalg.norm(there - lean) < LEVEL[2]:
                lean = there
        if np.linalg.norm(lean) < max(UPRIGHT[1], SIGMA_UP/len(ups)**.5):
            return
        self.move(turned([lean[1], -lean[0], 0.]), self.keyframes[0].eye.copy())

    def anchor(self):
        """The map's frame is the drone's own as it was at first: all of it is moved and turned to where that had it before it flew off, and
        to its height all along, for that doesn't drift. It would hang on its first two pictures otherwise, which say it less well."""
        told = [k for k in self.keyframes if k.prior.get("eye") is not None and k.prior.get("turn") is not None]
        if not self.metres or self.apart is not None or not told:
            return
        sure = [k for k in told if k.prior.get("sure") is not False]
        way, turn, base, heading = np.zeros(3), 0., told[0].eye.copy(), lambda R: np.arctan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1])
        if sure:
            at = sure[0].prior
            gone = [np.linalg.norm((k.prior["eye"] - at["eye"])[:2]) > ANCHOR[0] or abs(heading(k.prior["turn"]@at["turn"].T)) > ANCHOR[1] for k in sure]
            first = sure[:gone.index(True) if any(gone) else None]
            turn = float(np.median([heading(k.prior["turn"]@k.turn.T) for k in first]))
            turn *= abs(turn) > OFF[1]
            base = np.mean([k.eye for k in first], axis=0)
            way[:2] = np.median([k.prior["eye"] - base - turned([0, 0, turn])@(k.eye - base) for k in first], axis=0)[:2]
        way[2] = np.median([k.prior["eye"][2] - k.eye[2] for k in told])
        way *= [np.linalg.norm(way[:2]) > OFF[0]]*2 + [abs(way[2]) > OFF[0]]
        if turn or way.any():
            self.move(turned([0, 0, turn]), base, way)

    def move(self, R, base, way=0.):
        """All of the map turned about `base`, and moved."""
        self.points = base + way + (self.points - base)@R.T
        for k in self.keyframes:
            k.turn, k.eye = R@k.turn, base + way + R@(k.eye - base)
        if self.last is not None:
            self.last.update(turn=R@self.last["turn"], eye=base + way + R@(self.last["eye"] - base), speed=None)
        self.moved += 1

    def resize(self, by):
        base = self.keyframes[0].eye.copy()
        self.points = base + (self.points - base)*by
        for k in self.keyframes:
            k.eye = base + (k.eye - base)*by
        if self.last is not None:
            self.last["eye"], self.last["speed"] = base + (self.last["eye"] - base)*by, None
