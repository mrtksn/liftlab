"""Where the drone's camera is, picture by picture, while it flies, and the landmarks it goes by.

A picture is matched with the landmarks known so far, near where the drone says it is; the landmarks give its place to a
centimetre or two. Pictures that show something new are kept (keyframes): new landmarks are laid from them, and the last
few are put right together (adjust). What the drone knows helps where the pictures can't: its attitude says which way is
down and how it turned, its rangefinder and its own place say how big everything is. None of it is trusted alone, and any
of it may be missing.

Everything is in the drone's own frame [m]: 0, 0, 0 where it lifted off, x ahead and y left as it faced then, z up.
The camera's axes are x right, y down, z along its view. `turn` takes the camera's axes to the drone's frame, `eye` is
where the camera is.
"""
import cv2
from numba import njit, prange
import numpy as np
from scipy import sparse
from scipy.sparse.linalg import splu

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
WINDOW, AROUND = 7, 8       # keyframes put right together, and how many more hold them in place
SIGMA_UP = np.radians(3.)   # the attitude's tilt
SIGMA_TURN = np.radians(.8), .06      # its turn between two pictures: so much, and so much of the turn itself
SIGMA_WAY = .015, .07       # the drone's own way between two pictures [m], and so much of the way itself
SIGMA_RISE = .03, .5        # and how far it rose on it (way_sigma)
ASTRAY = np.radians(2.5), .1, .25, .5     # a place turned more than this, and this share of the turn, away from what the drone says is no
                            # place (what moves along with the camera says it stands still); nor one so far off [m], and this share of the way
RECENT, ACTIVE, OLD = 6, 12, 16   # keyframes: a landmark two of them saw is looked for so long; any one; and those of two are kept so long
EARLY = 30                  # keyframes: until then the whole map is resized
APART = 25                  # keyframes a piece of its own gets to be joined to the rest; then the map begins again with it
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
    def seen(cls, width, height, rad, plain=False):
        """All that is known is the angle of a pixel at the middle [rad]: under about 70° across a lens is a plain one."""
        return cls(width, height, 1/rad, k=None if plain or width*rad < PLAIN else -.04)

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


def went(a, b):
    """The drone's own way from one moment to another, None when it didn't know it: a reckoning it was unsure of on the way
    says nothing (`leg`: counts up each time that happened)."""
    if a.get("eye") is None or b.get("eye") is None or a.get("sure") is False or b.get("sure") is False or a.get("leg") != b.get("leg"):
        return None
    return b["eye"] - a["eye"]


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
def _sums(n, m, slot, point, C, P, r, weight):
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
    return A, g, B, Q, q


def adjust(turns, eyes, free, points, cam, point, seen, sigma, ups=None, moves=(), beams=(), bends=(), steps=6):
    """Cameras and points put right together. turns, eyes: the cameras; free: which of them may move; points: theirs;
    cam, point: which camera saw which point, and where (seen, flat). ups: [camera or None] up as the attitude has it, in
    the camera's axes; moves: (a, b, how far from a to b, sigma); beams: (camera, points, axis, metres, sigma): how far the
    rangefinder says the points around its beam are; bends: (a, b, the turn from b's axes to a's, sigma). Returns the turns, the eyes, the points and each look's error [sigmas]."""
    turns, eyes, points = turns.copy(), eyes.copy(), points.copy()
    slot = np.where(free, np.cumsum(free) - 1, -1)
    n, m = int(free.sum()), len(points)
    damp = 1e-4
    sigma = sigma*np.sqrt(max(1, len(cam)/len(turns)/HEAVY[1]))

    def errors(turns, eyes, points):
        p = np.einsum("nji,nj->ni", turns[cam], points[point] - eyes[cam])
        z = np.maximum(p[:, 2], 1e-3)
        r = (p[:, :2]/z[:, None] - seen)/sigma
        far = np.linalg.norm(r, axis=1)
        return p, z, r, np.where(p[:, 2] < 1e-2, 1e3, far)

    def cost(far, turns, eyes, points):
        total = np.where(far < 2, far**2, 4*far - 4).sum()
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

    p, z, r, far = errors(turns, eyes, points)
    before = cost(far, turns, eyes, points)
    for _ in range(steps):
        weight = np.where(far < 2, 1., 2/np.maximum(far, 1e-9))
        D = np.zeros((len(cam), 2, 3))
        D[:, 0, 0] = D[:, 1, 1] = 1/z
        D[:, 0, 2], D[:, 1, 2] = -p[:, 0]/z**2, -p[:, 1]/z**2
        D /= sigma
        back = np.swapaxes(turns[cam], 1, 2)
        P = D@back
        C = np.concatenate([D@cross(p), -P], 2)
        A, g, B, Q, q = _sums(n, m, slot[cam], point, C, P, r, weight)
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
            if n:
                W = np.einsum("cpij,pjk->cpik", B, Qi)
                S = A.transpose(0, 2, 1, 3).reshape(6*n, 6*n)
                S = S + np.diag(np.diag(S)*damp + 1e-9)
                left = W.transpose(0, 2, 1, 3).reshape(6*n, 3*m)
                right = B.transpose(0, 2, 1, 3).reshape(6*n, 3*m)
                S = S - left@right.T
                d = np.linalg.solve(S, -(g.reshape(-1) - left@q.reshape(-1))).reshape(n, 6)
                dp = -np.einsum("pij,pj->pi", Qi, q + np.einsum("cpij,ci->pj", B, d))
            else:
                d, dp = np.zeros((0, 6)), -np.einsum("pij,pj->pi", Qi, q)
            t2, e2 = turns.copy(), eyes.copy()
            for i in np.flatnonzero(free):
                t2[i], e2[i] = turns[i]@turned(d[slot[i], :3]), eyes[i] + d[slot[i], 3:]
            x2 = points + dp
            now = errors(t2, e2, x2)
            after = cost(now[3], t2, e2, x2)
            if after < before:
                better, damp = True, max(damp/5, 1e-7)
                break
            damp *= 10
        if not better:
            break
        turns, eyes, points, (p, z, r, far) = t2, e2, x2, now
        done, before = before - after < 1e-4*before, after
        if done:
            break
    return turns, eyes, points, far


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
    def __init__(self, number, time, turn, eye, flat, words, mark, prior):
        self.number, self.time, self.turn, self.eye = number, time, turn, eye
        self.flat, self.words, self.mark = flat, words, mark      # mark: each feature's landmark, or -1
        self.prior = prior
        self.reckoned = False                                     # its way here is the drone's own reckoning
        self.leapt = False                                        # its way here isn't known: a piece of its own, until joined


class Tracker:
    """See the module. look() takes the pictures in turn; `keyframes` and `points` are the map."""
    def __init__(self, axis=(0., 0., 1.), beam=6.):
        self.axis = np.asarray(axis, float)/np.linalg.norm(axis)      # where the rangefinder points, in the camera's axes
        self.beam = np.radians(beam)
        self.keyframes = []
        self.points = np.empty((0, 3))
        self.words = np.empty((0, 128), "f")
        self.looks = np.empty(0, int)                  # how many keyframes have seen each landmark
        self.fresh = np.empty(0, int)                  # and the last that did
        self.home = np.empty(0, int)                   # and the first: it moves along when the path is straightened
        self.borne = np.empty(0, bool)                 # a third keyframe has something like it there too
        self.lent = np.empty(0, bool)                  # laid by the depth picture alone (lend)
        self.moved = 0                                 # how often that was
        self.metres = False                            # whether its size is known
        self.first = None
        self.last = None                               # the last picture's place: dict(time, turn, eye, prior)
        self.lost = 0
        self.loops = []
        self.leg = self.asked = 0
        self.apart = None                              # the first keyframe of a piece not joined to the rest yet
        self.bridged = None                            # of one the drone's own reckoning led to, not seen to fit yet

    def again(self):
        leg = self.leg
        self.__init__(self.axis, np.degrees(self.beam))
        self.leg = leg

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
        way = went(last["prior"], prior)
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
    def stand(flat, X, turn, close):
        """Where a camera of known turn sees X at `flat`: (eye, which agree), by trying pairs of them."""
        rows = np.stack([np.stack([np.ones(len(X)), np.zeros(len(X)), -flat[:, 0]], 1), np.stack([np.zeros(len(X)), np.ones(len(X)), -flat[:, 1]], 1)], 1)@turn.T
        A = np.einsum("nki,nkj->nij", rows, rows)
        b = np.einsum("nij,nj->ni", A, X)
        two = np.random.default_rng(0).integers(0, len(X), (400, 2))
        two = two[two[:, 0] != two[:, 1]]
        S = A[two].sum(1)
        two = two[np.linalg.det(S) > 1e-7*np.trace(S, axis1=1, axis2=2)**3]
        if not len(two):
            return None
        eyes = np.linalg.solve(A[two].sum(1), b[two].sum(1)[..., None])[..., 0]
        p = np.einsum("hni,ij->hnj", X[None] - eyes[:, None], turn)
        ok = (p[..., 2] > .02) & (((p[..., :2]/np.maximum(p[..., 2:], 1e-3) - flat)**2).sum(-1) < close**2)
        best = ok[ok.sum(1).argmax()]
        for _ in range(3):
            if best.sum() < FEWEST:
                return None
            eye = np.linalg.solve(A[best].sum(0), b[best].sum(0))
            p = (X - eye)@turn
            best = (p[:, 2] > .02) & (((p[:, :2]/np.maximum(p[:, 2:], 1e-3) - flat)**2).sum(1) < close**2)
        return (eye, np.flatnonzero(best)) if best.sum() >= FEWEST else None

    def recall(self, flat, words, turn, eye, before=False):
        """The same as locate() anywhere, one earlier picture after another: what stands out in one picture is clear where the
        whole map has much that looks alike. A few a time: the last ones, and all others in turn."""
        n = self.since() if before and self.since() is not None else len(self.keyframes) - (ACTIVE if before else 0)
        if n < 1:
            return None
        some = [n - 1, n - 3] + [(self.asked + k*max(1, n//RECALL)) % n for k in range(RECALL)]
        self.asked += 1
        for k in dict.fromkeys(k for k in some if k >= 0):
            marks = self.keyframes[k].mark
            found = self.locate(flat, words, turn, eye, None, before, only=marks[marks >= 0])
            if found is not None and len(found[2]) >= LOOP:
                return found
        return None

    def locate(self, flat, words, turn, eye, gate, before=False, sure_turn=False, only=None):
        """(turn, eye, which features, their landmarks) by the landmarks near where they should be: those in use, or
        (before) those of an earlier visit; gate None: any, anywhere; only: these."""
        if not len(self.points):
            return None
        now = len(self.keyframes)
        old, sure = self.fresh <= now - ACTIVE, (self.looks > 2) | (self.fresh > now - RECENT)
        if before and self.since() is not None:                          # (a piece of its own: all there was before it)
            old = self.home < self.since()
        useful = (self.looks > 2) & old if before else sure if gate is None else sure & ~old
        if only is not None:
            useful = np.zeros(len(self.points), bool)
            useful[only] = True
            useful &= old | (not before)
        if gate is None:
            chosen = np.flatnonzero(useful)
            if len(chosen) < FEWEST:
                return None
            pairs = pair(words, self.words[chosen], None, .75 if only is None else .8)
        else:
            p = (self.points - eye)@turn
            at = p[:, :2]/np.maximum(p[:, 2:], 1e-3)
            chosen = np.flatnonzero(useful & (p[:, 2] > .05) & (np.abs(at) < np.abs(flat).max(0) + gate).all(1))
            if len(chosen) < FEWEST:
                return None
            pairs = pair_near(flat, words, at[chosen], self.words[chosen], gate)
        if len(pairs) < FEWEST:
            return None
        i, j = pairs[:, 0], chosen[pairs[:, 1]]
        close = ERROR_PX/self.focal
        if sure_turn:                                                    # turned as the drone says: only the place is open
            got = self.stand(flat[i], self.points[j], turn, 2.5*close)
            return None if got is None else (turn, got[0], i[got[1]], j[got[1]])
        ok, w, t, inside = cv2.solvePnPRansac(self.points[j], flat[i], np.eye(3), None, flags=cv2.SOLVEPNP_AP3P,
                                              iterationsCount=300, reprojectionError=2*close, confidence=.999)
        if not ok or inside is None or len(inside) < FEWEST:
            return None
        good = inside.ravel()
        turn = cv2.Rodrigues(w)[0].T
        eye = -(turn@t).ravel()
        return turn, eye, i[good], j[good]

    def near(self, flat, words, turn, eye, gate):
        """Which features are landmarks in use, each close to where it should be: (features, landmarks)."""
        now = len(self.keyframes)
        use = np.flatnonzero((self.fresh > now - ACTIVE) & ((self.looks > 2) | (self.fresh > now - RECENT)))
        p = (self.points[use] - eye)@turn
        at = p[:, :2]/np.maximum(p[:, 2:], 1e-3)
        ok = (p[:, 2] > .05) & (np.abs(at) < np.abs(flat).max(0) + gate).all(1)
        if not ok.any():
            return np.empty(0, int), np.empty(0, int)
        pairs = pair_near(flat, words, at[ok], self.words[use[ok]], gate, .92)
        return pairs[:, 0], use[ok][pairs[:, 1]]

    def settle(self, turn, eye, flat, marks, time=None, prior=None):
        """One camera put right against landmarks that stay; (turn, eye, which agree). A few landmarks close together can't
        tell a small turn from a small step aside: with `time` what the drone says of both since the last place counts too."""
        X, sigma, up = self.points[marks], 1/self.focal, self.up(prior or {})
        want = there = None
        if time is not None and self.last is not None:
            own = self.last["prior"]
            w, e = self.expect(time, prior)
            if own.get("turn") is not None and prior.get("turn") is not None:
                want, loose = w, SIGMA_TURN[0] + SIGMA_TURN[1]*np.linalg.norm(turn_of(own["turn"].T@prior["turn"]))
            way = went(own, prior)
            if self.metres and way is not None:
                there, wide = e, way_sigma(way)
        for _ in range(8):
            p = (X - eye)@turn
            z = np.maximum(p[:, 2], 1e-3)
            r = (p[:, :2]/z[:, None] - flat)/sigma
            far = np.linalg.norm(r, axis=1)
            w = np.where(far < 2, 1., 2/np.maximum(far, 1e-9))*min(1, HEAVY[0]/len(X))
            D = np.zeros((len(X), 2, 3))
            D[:, 0, 0] = D[:, 1, 1] = 1/z
            D[:, 0, 2], D[:, 1, 2] = -p[:, 0]/z**2, -p[:, 1]/z**2
            D /= sigma
            J = np.concatenate([D@cross(p), -D@turn.T], 2)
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
        p = (X - eye)@turn
        far = np.linalg.norm((p[:, :2]/np.maximum(p[:, 2:], 1e-3) - flat)/sigma, axis=1)
        return turn, eye, (far < 2*ERROR_PX) & (p[:, 2] > .02)

    # Pictures -----------------------------------------------------------------------------------------------------
    def look(self, time, grey, lens, prior=None):
        """A picture taken at `time` [s]. prior: what the drone says of that moment: turn (camera → its frame), eye [m] (sure:
        False when it hasn't known its speed all the time since the last picture), range [m]; any may be missing.
        Returns dict(state, turn, eye, matched, keyframe)."""
        self.leg += (prior or {}).get("sure") is False
        prior = dict(prior or {}, leg=self.leg)
        self.focal = lens.focal*PIXELS/lens.width                      # (errors are counted at PIXELS wide)
        pixels, words = features(grey)
        flat, good = lens.flat(pixels)
        flat, words = flat[good], words[good]
        self.seen = flat
        if not self.keyframes:
            return self.begin(time, flat, words, prior)
        turn, eye = self.expect(time, prior)
        wide, found = PIXELS/self.focal, None
        sure = prior.get("turn") is not None and self.last["prior"].get("turn") is not None
        if not len(flat):
            return self.missed(time, flat, words, prior, 0)
        if went(self.last["prior"], prior) is not None and self.metres and self.lost < 20:
            found = self.locate(flat, words, turn, eye, NARROW*wide, sure_turn=sure)
        if found is None and self.lost < 3:
            found = self.locate(flat, words, turn, eye, GATE*wide, sure_turn=sure)
        if found is None and self.lost < 3 and sure:                     # (turning quickly, it doesn't say to the degree how far)
            found = self.locate(flat, words, turn, eye, GATE*wide)
        if found is None and self.lost:
            found = self.locate(flat, words, turn, eye, None) or self.recall(flat, words, turn, eye)
            if found is not None:
                self.wake(found[3])
        if found is None:
            return self.missed(time, flat, words, prior, 0)
        turn, eye, which, marks = found
        turn, eye, ok = self.settle(turn, eye, flat[which], marks, time, prior)
        for _ in range(2):                                               # again, with all that is where it should be now
            which, marks = self.near(flat, words, turn, eye, CLOSE*wide)
            if len(which) < 6:
                break
            turn, eye, ok = self.settle(turn, eye, flat[which], marks, time, prior)
            which, marks = which[ok], marks[ok]
        if len(which) < FEWEST or self.astray(turn, eye, time, prior):
            return self.missed(time, flat, words, prior, len(which))
        self.first = None
        gap = time - self.last["time"]
        speed = (eye - self.last["eye"])/gap if 0 < gap < 1 and self.lost == 0 else None
        self.lost = 0
        self.last = dict(time=time, turn=turn, eye=eye, prior=prior, speed=speed)
        mark = np.full(len(flat), -1)
        mark[which] = marks
        new = self.wanted(turn, eye, flat, mark)
        if new and self.apart is not None and len(self.keyframes) - self.apart > APART:
            self.again()
            return dict(self.begin(time, flat, words, prior), restarted=True)
        if new:
            self.keep(time, turn, eye, flat, words, mark, prior)
            turn, eye = self.last["turn"], self.last["eye"]
        return dict(state="tracking", turn=turn, eye=eye, matched=len(which), keyframe=self.keyframes[-1] if new else None)

    def missed(self, time, flat, words, prior, matched):
        """No place for this picture. A map that has hardly begun begins again; in one with a size the drone's own
        reckoning goes on, and lays new landmarks until known ones are seen again. Where the drone was unsure of that as
        well, a piece of its own begins."""
        self.lost += 1
        reckoned = went(self.last["prior"], prior) is not None
        if self.lost > 1 and self.metres and reckoned and prior.get("turn") is not None:
            return self.bridge(time, flat, words, prior)
        if self.lost > 3 and len(self.keyframes) >= 6 and self.metres and prior.get("turn") is not None:
            return self.bridge(time, flat, words, prior, apart=True)
        if self.lost > 3 and len(self.keyframes) < 6:
            self.again()
            return dict(self.begin(time, flat, words, prior), restarted=True)
        return dict(state="lost" if self.lost > 1 else "unsure", matched=matched)

    def two(self, F, flat, words, prior, fewest):
        """The camera's move from picture F to this one, and what both see: (turns, eyes, points, pairs), at any size, or how
        many corners agree."""
        pairs = pair(F["words"], words)
        if len(pairs) < fewest + 5:
            return len(pairs)
        a, b = F["flat"][pairs[:, 0]], flat[pairs[:, 1]]
        close = 1.5/self.focal
        ta, tb = F["prior"].get("turn"), prior.get("turn")
        start = F.get("turn", ta)
        if start is None:
            start = np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]])
        if ta is not None and tb is not None:                            # turned as the drone says: only the way is unknown
            rel = ta.T@tb                                                # (camera b → camera a)
            va, vb = (np.concatenate([v, np.ones((len(v), 1))], 1) for v in (a, b))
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
        turns, eyes, X, far = adjust(turns, eyes, np.array([False, True]), X, np.repeat([0, 1], n), np.tile(np.arange(n), 2),
                                     np.concatenate([a, b]), 1/self.focal, [self.up(F["prior"]), self.up(prior)],
                                     bends=[(0, 1, rel, SIGMA_TURN[0] + SIGMA_TURN[1]*np.linalg.norm(turn_of(rel)))] if ta is not None and tb is not None else (), steps=12)
        ok = (far.reshape(2, n) < ERROR_PX).all(0) & (((X - eyes[1])@turns[1])[:, 2] > 0)
        return (turns, eyes, X[ok], pairs[ok]) if ok.sum() >= fewest else int(ok.sum())

    def add(self, F, time, flat, words, prior, turns, eyes, X, pairs):
        """Two pictures and what both see, as keyframes and landmarks."""
        first, number = len(self.points), len(self.keyframes)
        self.points = np.concatenate([self.points, X])
        self.words = np.concatenate([self.words, words[pairs[:, 1]]])
        self.looks = np.concatenate([self.looks, np.full(len(X), 2)])
        self.fresh = np.concatenate([self.fresh, np.full(len(X), number + 1)])
        self.home = np.concatenate([self.home, np.full(len(X), number + 1)])
        self.borne = np.concatenate([self.borne, np.zeros(len(X), bool)])
        self.lent = np.concatenate([self.lent, np.zeros(len(X), bool)])
        for k, (when, f, w, pr) in enumerate(((F["time"], F["flat"], F["words"], F["prior"]), (time, flat, words, prior))):
            mark = np.full(len(f), -1)
            mark[pairs[:, k]] = first + np.arange(len(X))
            self.keyframes.append(Keyframe(number + k, when, turns[k], eyes[k], f, w, mark, pr))

    def begin(self, time, flat, words, prior):
        """The first landmarks: from two pictures far enough apart."""
        F, here = self.first, dict(time=time, flat=flat, words=words, prior=prior)
        if len(flat) < 60:
            return dict(state="starting", matched=0)
        if F is None:
            self.first = here
            return dict(state="starting", matched=0)
        got = self.two(F, flat, words, prior, 30)
        if isinstance(got, int):
            if got < 35 or time - F["time"] > 8:
                self.first = here
            return dict(state="starting", matched=got)
        turns, eyes, X, pairs = got
        base = np.zeros(3) if F["prior"].get("eye") is None else np.asarray(F["prior"]["eye"], float)
        self.add(F, time, flat, words, prior, turns, eyes + base, X + base, pairs)
        self.first, K = None, self.keyframes[-1]
        self.last = dict(time=time, turn=K.turn, eye=K.eye, prior=prior)
        self.measure()
        self.last["eye"] = K.eye
        return dict(state="tracking", turn=K.turn, eye=K.eye, matched=len(X), keyframe=K)

    def bridge(self, time, flat, words, prior, apart=False):
        """Where no known landmark is in sight: the place as the drone reckons it from the last sure one. apart: it doesn't
        know that either. Then a piece of its own begins, its size by the rangefinder; been_here joins it to the rest."""
        turn, eye = self.expect(time, prior)
        F, here = self.first, dict(time=time, flat=flat, words=words, prior=prior, turn=turn, eye=eye)
        out = dict(state="lost", matched=0) if apart else dict(state="reckoned", turn=turn, eye=eye, matched=0)
        if F is None or "eye" not in F or time - F["time"] > 3:
            self.first = here if len(flat) >= 30 else None
            return out
        way = np.linalg.norm(eye - F["eye"])
        got = self.two(F, flat, words, prior, FEWEST) if (apart or way > .05) and len(flat) >= 30 else 0
        if isinstance(got, int):
            if way > .4 or apart and (got < 2*FEWEST or time - F["time"] > 1.5):
                self.first = here
            return out
        turns, eyes, X, pairs = got
        if apart:
            sizes = [self.beam_size(p, f, t, e, X) for p, f, t, e in ((F["prior"], F["flat"][pairs[:, 0]], turns[0], eyes[0]), (prior, flat[pairs[:, 1]], turns[1], eyes[1]))]
            sizes = [s for s in sizes if s]
            if not sizes:
                return out
            size = float(np.mean(sizes))
        else:
            size = way/max(np.linalg.norm(eyes[1]), 1e-9)
        self.add(F, time, flat, words, prior, turns, F["eye"] + eyes*size, F["eye"] + X*size, pairs)
        self.first, self.lost, K = None, 0, self.keyframes[-1]
        self.keyframes[-2].reckoned, self.keyframes[-2].leapt = True, apart
        if apart and self.apart is None:
            self.apart = K.number - 1
        elif not apart:
            self.bridged = K.number - 1
        self.last = dict(time=time, turn=K.turn, eye=K.eye, prior=prior)
        return dict(state="tracking", turn=K.turn, eye=K.eye, matched=len(X), keyframe=K, bridged=True)

    def beam_size(self, prior, flat, turn, eye, X):
        """How many times larger two pictures' points X are, by the rangefinder; None: it says nothing of them."""
        look = np.concatenate([flat, np.ones((len(flat), 1))], 1)
        near = look@self.axis > np.cos(2*self.beam)*np.linalg.norm(look, axis=1)
        if not prior.get("range") or near.sum() < 5:
            return None
        along = (X[near] - eye)@(turn@self.axis)
        return prior["range"]/np.median(along) if np.median(np.abs(along/np.median(along) - 1)) < .15 else None

    def wanted(self, turn, eye, flat, mark):
        """Whether this picture is worth keeping: it stands or looks elsewhere, or sees much that has no landmark."""
        K = self.keyframes[-1]
        known = mark[mark >= 0]
        depth = np.median(((self.points[known] - eye)@turn)[:, 2])
        angle = np.degrees(np.arccos(np.clip((np.trace(K.turn.T@turn) - 1)/2, -1, 1)))
        return bool(np.linalg.norm(eye - K.eye) > .1*depth or angle > 9 or len(known) < .5*(K.mark >= 0).sum())

    def keep(self, time, turn, eye, flat, words, mark, prior):
        K = Keyframe(len(self.keyframes), time, turn, eye, flat, words, mark, prior)
        self.keyframes.append(K)
        old = mark[mark >= 0]
        self.words[old], self.fresh[old] = words[mark >= 0], K.number
        self.looks[old] += 1
        self.discover(K)
        self.improve()
        if self.bridged is not None and K.number - self.bridged > APART:
            self.bridged = None
        if self.since() is not None or K.number % 2 == 0:
            self.been_here(K)
        if not self.metres or K.number % 2:
            self.measure()
        self.last.update(turn=K.turn, eye=K.eye)

    def discover(self, K):
        """New landmarks from what this keyframe and the ones that saw the same place have no landmark for."""
        shared = self.neighbours(K)
        known = K.mark[K.mark >= 0]
        deep = np.median(((self.points[known] - K.eye)@K.turn)[:, 2]) if len(known) else 0.
        others = sorted({k.number for k in self.keyframes[-6:-1]} | {n for n, _ in shared[:4]}, reverse=True)
        close = ERROR_PX/self.focal
        for other in (self.keyframes[n] for n in others):
            away = K.eye - other.eye
            if np.linalg.norm(away) < max(1e-6, PARALLAX*deep):      # (so close together only what isn't there seems to be somewhere: right before the lens)
                continue
            i, j = (np.flatnonzero((k.mark < 0) | self.lent[k.mark]) if len(self.lent) else np.flatnonzero(k.mark < 0) for k in (K, other))
            if len(i) < 2 or len(j) < 2:
                continue
            a = np.concatenate([other.flat[j], np.ones((len(j), 1))], 1)@other.turn.T@K.turn
            b = np.concatenate([K.flat[i], np.ones((len(i), 1))], 1)
            line = np.cross(K.turn.T@(other.eye - K.eye), a)                # where in K each of the other's looks passes
            off = np.abs(b@line.T)/np.maximum(np.linalg.norm(line[:, :2], axis=1), 1e-9)
            pairs = pair(K.words[i], other.words[j], off < 1.5*close, .85)
            if not len(pairs):
                continue
            i, j = i[pairs[:, 0]], j[pairs[:, 1]]
            X, angle, da, db = lay(other.turn, other.eye, other.flat[j], K.turn, K.eye, K.flat[i])
            good = (da > .02) & (db > .02) & (angle > PARALLAX)
            for cam, f in ((other, other.flat[j]), (K, K.flat[i])):
                p = (X - cam.eye)@cam.turn
                good &= np.linalg.norm(p[:, :2]/np.maximum(p[:, 2:], 1e-3) - f, axis=1) < close
            i, j, X = i[good], j[good], X[good]
            first = len(self.points)
            ids = first + np.arange(len(X))
            self.points = np.concatenate([self.points, X])
            self.words = np.concatenate([self.words, K.words[i]])
            self.looks = np.concatenate([self.looks, np.full(len(X), 2)])
            self.fresh = np.concatenate([self.fresh, np.full(len(X), K.number)])
            self.home = np.concatenate([self.home, np.full(len(X), K.number)])
            self.borne = np.concatenate([self.borne, self.borne_out(X, K.words[i], [self.keyframes[n] for n in others if n != other.number], 2*close)])
            self.lent = np.concatenate([self.lent, np.zeros(len(X), bool)])
            K.mark[i], other.mark[j] = ids, ids

    def borne_out(self, X, words, others, gate):
        """Two looks along the same line agree on a point by chance, too: on a carpet, or on a thing that has just come into
        the picture. Which of the points X a third keyframe has something like, where it should be."""
        borne = np.zeros(len(X), bool)
        for k in others:
            p = (X - k.eye)@k.turn
            there = p[:, :2]/np.maximum(p[:, 2:], 1e-3)
            ask = np.flatnonzero(~borne & (p[:, 2] > .02) & (np.abs(there) < 3).all(1))
            if len(ask) and len(k.flat):
                borne[ask[pair_near(k.flat, k.words, there[ask], words[ask], gate, 1.)[:, 1]]] = True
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
        cell = np.floor(K.flat/.16).astype(int)
        known = {tuple(c) for c in cell[K.mark >= 0]}
        f = np.array([i for i in np.flatnonzero((K.mark < 0) & (deep > 0)) if tuple(cell[i]) not in known], int)
        if len(f):                                                     # (a few in each place)
            _, place = np.unique(cell[f], axis=0, return_inverse=True)
            order = np.argsort(place.ravel(), kind="stable")
            rank = np.arange(len(f)) - np.searchsorted(place.ravel()[order], place.ravel()[order])
            f = np.sort(f[order[rank < LEND]])
        if not len(f):
            return
        X = K.eye + np.concatenate([K.flat[f], np.ones((len(f), 1))], 1)*deep[f, None]@K.turn.T
        K.mark[f] = len(self.points) + np.arange(len(f))
        self.points, self.words = np.concatenate([self.points, X]), np.concatenate([self.words, K.words[f]])
        self.looks = np.concatenate([self.looks, np.ones(len(f), int)])
        self.fresh, self.home = (np.concatenate([a, np.full(len(f), K.number)]) for a in (self.fresh, self.home))
        self.borne, self.lent = np.concatenate([self.borne, np.zeros(len(f), bool)]), np.concatenate([self.lent, np.ones(len(f), bool)])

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
        found = self.locate(K.flat, K.words, K.turn, K.eye, 2*GATE*PIXELS/self.focal, before=True)
        if (found is None or len(found[2]) < LOOP) and (self.since() is not None or K.number % 4 == 0):
            found = self.locate(K.flat, K.words, K.turn, K.eye, None, before=True)
            if found is None or len(found[2]) < LOOP:
                found = self.recall(K.flat, K.words, K.turn, K.eye, before=True)
        if found is None or len(found[2]) < LOOP:
            return
        turn, eye, which, marks = found
        turn, eye, ok = self.settle(turn, eye, K.flat[which], marks, prior=K.prior)
        which, marks = which[ok], marks[ok]
        if len(which) < LOOP or np.degrees(np.arccos(np.clip((turn@K.turn.T)[2, 2], -1, 1))) > 4:
            return
        mine = np.zeros(len(self.points), bool)
        mine[marks] = True
        A = max(self.keyframes[:-1], key=lambda k: mine[k.mark[k.mark >= 0]].sum())
        if self.strays(A.number, K.number, turn, eye) > ODD:
            return
        if np.linalg.norm(eye - K.eye) > .01 or np.linalg.norm(turn_of(K.turn.T@turn)) > np.radians(.5):
            self.straighten(A.number, K.number, turn, eye)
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

    def strays(self, a, b, turn, eye):
        """How much farther keyframe b would be moved, to (turn, eye), than the way from a to it can have strayed, in the
        sigmas of its steps. Much looks alike (a carpet, a row of windows): what is too far is another place."""
        K = self.keyframes[b]
        steps = np.array([self.stiff(i, i + 1) for i in range(a, b)])
        if not len(steps):
            return 0.
        eyes = np.array([k.eye for k in self.keyframes[a:b]])
        bends = steps[:, 1]
        side = np.sqrt(((bends*np.linalg.norm(eyes - K.eye, axis=1))**2).sum() + (steps[:, 0]**2).sum() + .05**2)
        R = turn@K.turn.T
        bend = abs(np.arctan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))
        return max(bend/np.sqrt((bends**2).sum() + .02**2), np.linalg.norm(eye - K.eye)/side)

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
        cam, point, seen, where = [], [], [], []
        for c, k in enumerate(cams):
            f = np.flatnonzero(k.mark >= 0)
            f = f[place[k.mark[f]] >= 0]
            cam.append(np.full(len(f), c)); point.append(place[k.mark[f]]); seen.append(k.flat[f]); where.append(f)
        cam, point, seen, where = map(np.concatenate, (cam, point, seen, where))
        free = np.array([k.number not in held and k.number > 0 for k in cams])
        if not held and len(window) == WINDOW and window[0].number > 0:
            free[0] = False
        moves, beams, bends = [], [], []
        for c in range(1, len(cams)):
            a, b = cams[c - 1], cams[c]
            if a.prior.get("turn") is not None and b.prior.get("turn") is not None and b.time - a.time < 3:
                bend = a.prior["turn"].T@b.prior["turn"]
                bends.append((c - 1, c, bend, SIGMA_TURN[0] + SIGMA_TURN[1]*np.linalg.norm(turn_of(bend))))
            way = went(a.prior, b.prior)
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
        turns, eyes, X, far = adjust(np.stack([k.turn for k in cams]), np.stack([k.eye for k in cams]), free, self.points[marks],
                                     cam, point, seen, 1/self.focal, [self.up(k.prior) for k in cams], moves, beams, bends)
        for c, k in enumerate(cams):
            if free[c]:
                k.turn, k.eye = turns[c], eyes[c]
        self.points[marks] = X
        for c, k in enumerate(cams):                                     # looks that don't agree are let go
            bad = (cam == c) & (far > 2*ERROR_PX)
            if bad.any():
                gone = k.mark[where[bad]]
                k.mark[where[bad]] = -1
                np.subtract.at(self.looks, gone, 1)
        if len(self.keyframes) % 8 == 0:
            self.forget()

    def forget(self):
        """Landmarks no more than two keyframes saw go after a while."""
        now = len(self.keyframes)
        keep = (self.looks > 2) | (self.fresh > now - OLD)
        label = np.where(keep, np.cumsum(keep) - 1, -1)
        for k in self.keyframes:
            k.mark = np.where(k.mark >= 0, label[k.mark], -1)
        self.points, self.words, self.looks, self.fresh, self.home, self.borne, self.lent = (a[keep] for a in (self.points, self.words, self.looks, self.fresh, self.home, self.borne, self.lent))

    # Its size -----------------------------------------------------------------------------------------------------
    def around_beam(self, K):
        """The landmarks K sees around the rangefinder's beam, if they lie at one distance."""
        f = np.flatnonzero(K.mark >= 0)
        look = np.concatenate([K.flat[f], np.ones((len(f), 1))], 1)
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
        slowly shrinks or grows: what is in use is kept at the size those say."""
        now = len(self.keyframes)
        ks = self.keyframes[-40 if now < EARLY else -ACTIVE:]
        ratios = []
        for k in ks:
            which = self.around_beam(k) if k.prior.get("range") else None
            if which is not None:
                ratios.append(k.prior["range"]/np.median((self.points[which] - k.eye)@(k.turn@self.axis)))
        own, seen = [], []
        for a, b in zip(ks, ks[2:]):                                      # (two steps at a time: one is mostly noise)
            step, way = went(a.prior, b.prior), b.eye - a.eye
            if step is not None and now >= EARLY:                                  # (over furniture its height is wrong: way_sigma)
                step, way = step*[1, 1, 0], way*[1, 1, 0]
            if step is None and a.prior.get("eye") is not None and b.prior.get("eye") is not None and b.time - a.time < 5:
                step, way = (b.prior["eye"] - a.prior["eye"])*[0, 0, 1], way*[0, 0, 1]   # (how high it is it knows all the same)
                if abs(step[2]) < .05:
                    step = None
            if step is not None and not any(k.reckoned for k in self.keyframes[a.number + 1:b.number + 1]):
                own.append(step); seen.append(way)
        way = np.linalg.norm(own, axis=1).sum() if own else 0
        if way > (.3 if self.metres else .1):
            by = (np.array(own)*seen).sum()/max((np.array(seen)**2).sum(), 1e-12)
        elif len(ratios) >= (6 if self.metres else 3) and np.median(np.abs(np.array(ratios)/np.median(ratios) - 1)) < .15:
            by = float(np.median(ratios))
        else:
            return
        if not .02 < by < 1e6 or self.metres and abs(by - 1) < .03:
            return
        if not self.metres or now < EARLY:
            self.resize(by)
            self.moved += self.metres
            self.metres = True
            return
        by = np.clip(by, .7, 1.4)**.5
        anchor, use = ks[0].eye.copy(), self.fresh > now - ACTIVE
        self.points[use] = anchor + (self.points[use] - anchor)*by
        for k in ks:
            k.eye = anchor + (k.eye - anchor)*by

    def resize(self, by):
        base = self.keyframes[0].eye.copy()
        self.points = base + (self.points - base)*by
        for k in self.keyframes:
            k.eye = base + (k.eye - base)*by
        if self.last is not None:
            self.last["eye"], self.last["speed"] = base + (self.last["eye"] - base)*by, None
