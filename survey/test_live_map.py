"""The live map (live_track.py, live_map.py) in a made-up room whose walls are known, and the light map as the drone's own C
reads it (runner/nav). ../.venv/bin/python -m unittest test_live_map"""
import ctypes
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import cv2
import numpy as np
from scipy.ndimage import map_coordinates

import live_ground
import live_map
from live_map import ACROSS, FREE, LIKELY, N, SOLID, Blocks, LiveMap
from live_track import ODD, Keyframe, Lens, Looks, Picture, Tracker, adjust, turned, went

ROOM = np.array([[-2., -1.5, 0.], [2.2, 1.7, 2.4]])
BOX = np.array([[.6, -.4, 0.], [1.2, .5, .7]])           # something to fly round
LENS = Lens(320, 240, 200, k=-.04)


def paper(seed):
    """A wall's paper: spots of all sizes."""
    rng, out = np.random.default_rng(seed), np.zeros((1024, 1024), "f")
    for size, much in ((256, .5), (64, .8), (16, 1.), (6, .7)):
        out += much*cv2.resize(rng.random((1024//size, 1024//size)).astype("f"), (1024, 1024), interpolation=cv2.INTER_CUBIC)
    return cv2.normalize(out, None, 20, 235, cv2.NORM_MINMAX).astype("f")


PAPERS = [paper(n) for n in range(12)]


def look(turn, eye, rays):
    """What a camera sees of the room along `rays` (its own axes): grey, and how far ahead."""
    way = rays@turn.T
    best, grey = np.full(len(rays), 1e9), np.zeros(len(rays), "f")
    for n, (low, high, inside) in enumerate(((ROOM[0], ROOM[1], True), (BOX[0], BOX[1], False))):
        for axis in range(3):
            for side in range(2):
                with np.errstate(divide="ignore", invalid="ignore"):
                    far = ((low, high)[side][axis] - eye[axis])/way[:, axis]
                    at = eye + way*far[:, None]
                a, b = [k for k in range(3) if k != axis]
                ok = (far > 1e-3) & (far < best) & np.isfinite(far)
                if not inside:
                    ok &= (at[:, a] > low[a]) & (at[:, a] < high[a]) & (at[:, b] > low[b]) & (at[:, b] < high[b])
                else:
                    ok &= (at[:, a] > low[a] - 1e-6) & (at[:, a] < high[a] + 1e-6) & (at[:, b] > low[b] - 1e-6) & (at[:, b] < high[b] + 1e-6)
                grey[ok] = map_coordinates(PAPERS[6*n + 2*axis + side], np.mod(at[ok][:, [a, b]]*230, 1023).T, order=1)
                best[ok] = far[ok]
    return grey, best


def camera(yaw, down):
    """Camera → room: looking `down` from level, towards yaw."""
    c, s, u, v = np.cos(yaw), np.sin(yaw), np.cos(down), np.sin(down)
    ahead = np.array([c*u, s*u, -v])
    right = np.array([s, -c, 0.])
    return np.stack([right, np.cross(ahead, right), ahead], 1)


class Known:
    """In place of the depth model: the true depth, without its size, as the model gives it."""
    def __init__(self):
        v, u = np.mgrid[:live_map.HEIGHT, :live_map.WIDTH]
        f = live_map.FOCAL*live_map.WIDTH
        self.rays = np.stack([(u + .5 - live_map.WIDTH/2)/f, (v + .5 - live_map.HEIGHT/2)/f, np.ones(u.shape)], -1).reshape(-1, 3)
        self.pose = None

    def __call__(self, flat):
        return (3/look(*self.pose, self.rays)[1] + .4).reshape(flat.shape[:2]).astype("f")


def flight(pictures=70, creep=0.):
    """Round the box, looking ahead and down: (time, picture, the camera's true place, what the drone says)."""
    v, u = np.mgrid[:240, :320]
    flat, _ = LENS.flat(np.stack([u.ravel() + .5, v.ravel() + .5], 1))
    rays = np.concatenate([flat, np.ones((len(flat), 1))], 1)
    rng = np.random.default_rng(3)
    for n in range(pictures):
        a = 2*np.pi*n/pictures
        eye = np.array([.9 - 1.0*np.cos(a), .05 + 1.0*np.sin(a), 1.2 + .1*np.sin(3*a)])
        turn = camera(.3*np.sin(a), np.radians(55))
        grey, _ = look(turn, eye, rays)
        away = look(turn, eye, np.array([[0., 0, 1]]))[1][0]
        picture = (grey.reshape(240, 320) + rng.normal(0, 2, (240, 320))).clip(0, 255).astype("u1")
        yield n*.2, picture, (turn, eye), dict(turn=turn@turned(rng.normal(0, .003, 3)), eye=eye - [-.1, .05, 1.2] + creep*n*np.array([1, -1, 0]), range=away)


class LiveMapTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        depth = Known()
        cls.map, cls.off, cls.states = LiveMap((0, 0, 1), depth=depth, threaded=False), [], []
        for time, picture, true, prior in flight(creep=.004):
            depth.pose = true
            r = cls.map.see(time, [Picture(picture, LENS)], prior)
            cls.states.append(r["state"])
            if "eye" in r:
                cls.off.append(r["eye"] - (true[1] - [-.1, .05, 1.2]))
        cls.true = true

    def test_places(self):
        self.assertGreater(self.states.count("tracking"), 60)
        off = np.linalg.norm(np.array(self.off) - np.median(self.off, 0), axis=1)
        self.assertLess(np.median(off), .04)                 # (the drone's own reckoning is 40 cm off by the end)

    def test_the_drone_keeps_off_a_little_more(self):
        """In the light map things are thicker by how far off the map may be, and enough votes do whether they agree or not."""
        M, sure = self.map, self.map.blocks.sure
        solid = lambda: M.around()["layers"] == SOLID
        thick = solid()
        try:
            M.p["skin"] = 0.
            thin = solid()
            M.blocks.sure = np.zeros_like(sure)                 # (no votes agree)
            votes = solid()
        finally:
            M.p["skin"], M.blocks.sure = live_map.PARAMS["skin"], sure
        # (only what it flew through itself is free all the same)
        self.assertGreater(thick.sum(), thin.sum())
        self.assertFalse((thin & ~thick).any())
        self.assertFalse((votes & ~thin).any())
        self.assertGreater(votes.sum(), .5*thin.sum())

    def test_surfaces_are_where_the_walls_are(self):
        found = [m for m in self.map.meshes()[0].values() if m]
        at = np.concatenate([m[0] for m in found]) + [-.1, .05, 1.2] - np.median(self.off, 0)
        far = np.full(len(at), 9.)
        for low, high in (ROOM, BOX):
            out = np.maximum(np.maximum(low - at, at - high), 0)
            inside = np.minimum(at - low, high - at).min(1)
            far = np.minimum(far, np.where((out > 0).any(1), np.linalg.norm(out, axis=1), np.abs(inside)))
        self.assertGreater(len(at), 1500)
        self.assertLess(np.median(far), .04)
        self.assertGreater(np.mean(far < .1), .9)
        votes, age = self.map.meshes()[1:]
        self.assertEqual(self.map.meshes(votes, age)[0], {})   # nothing changed since

    def test_light_map_in_the_drones_frame(self):
        A = self.map.around()
        base = self.true[1] - self.map.pose["prior"]["eye"]    # the drone's frame → the room
        def what(x, y, z):
            i, j, k = np.floor((np.array([x, y, z]) - base)/A["cell"]).astype(int) - [A["ox"], A["oy"], A["k0"]]
            return A["layers"][k, j, i]
        self.assertEqual(what(.9, .05, .62), SOLID)            # the box's top
        self.assertIn(what(.9, .05, 1.1), (FREE, LIKELY))      # over it
        self.assertEqual(what(-.1, .05, 1.2), FREE)            # where it is
        self.assertIn(SOLID, [what(.9, .05, z) for z in (-.05, .1, .25, .4, .55)])

    @unittest.skipUnless(shutil.which("cc"), "no C compiler")
    def test_the_drone_reads_it_the_same(self):
        A = self.map.around()
        lines = LiveMap.lines(A)
        self.assertLess(max(map(len, lines.values())), 480)
        source = Path(__file__).resolve().parent.parent/"runner"/"nav"/"near_core.c"
        with tempfile.TemporaryDirectory() as folder:
            subprocess.run(["cc", "-O1", "-shared", "-fPIC", "-o", f"{folder}/near.so", str(source)], check=True)
            core = ctypes.CDLL(f"{folder}/near.so")
            core.near_line.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double]
            M = ctypes.create_string_buffer(200_000)
            core.near_init(M)
            for line in lines.values():
                self.assertEqual(core.near_line(M, line.removeprefix("space ").encode(), 1.), 1)
            raw = M.raw
            for n, layer in enumerate(A["layers"][-10:], len(A["layers"]) - 10):
                k = A["k0"] + n
                data = lines[k].split(" ", 6)[6]
                flat = np.zeros(ACROSS*ACROSS, "u1")
                at, letters = 0, [live_map.LETTERS.tobytes().index(c) for c in data.encode()]
                while letters:
                    v = letters.pop(0)
                    run = (v & 15) + 1 if v & 15 < 15 or not letters else 16 + letters.pop(0)
                    flat[at:at + run] = v >> 4
                    at += run
                self.assertIn(flat.tobytes().rstrip(b"\0") or b"\0", raw)
                near = np.hypot(*(np.mgrid[:ACROSS, :ACROSS] - (ACROSS - 1)/2)) < 10
                np.testing.assert_array_equal(flat.reshape(ACROSS, ACROSS)[near], layer[near])


class FloorTest(unittest.TestCase):
    def test_wherever_the_blocks_end(self):
        """A flat floor seen from straight above is found at any height, also where one block ends and the next begins."""
        cell = live_map.PARAMS["cell"]
        for floor in (0., .03, -.04, .5*N*cell, -N*cell):
            B = Blocks(cell, 4., 12.)
            for _ in range(3):
                B.vote(np.full((72, 96), .8), np.full((72, 96, 3), 128, "u1"), np.array([0., 0., floor + .8]), np.array([[0., -1, 0], [-1, 0, 0], [0, 0, -1]]), 48.)
            found = B.floor(2., floor + .8)
            self.assertIsNotNone(found, floor)
            self.assertLess(abs(found - floor), .02)


class TrackTest(unittest.TestCase):
    def test_what_only_the_depth_model_says(self):
        """Depth without a landmark near it (less than 0): a near thing is solid, but nothing is free for it."""
        def cells(depth, far):
            B = Blocks(.08, 4., 12., .4, 1.2, 1.3)
            for _ in range(4):
                B.vote(np.full((60, 80), depth, "f"), np.zeros((60, 80, 3), "u1"), np.array([.04, .04, .04]), np.eye(3), .5*80)
            b, at = (0, 0, int(far//.08)//N), int(far//.08) % N
            return (B.field[B.where[b]][0, 0, at], B.weight[B.where[b]][0, 0, at]) if b in B.where else (1., 0.)
        self.assertLess(cells(-.9, 1.)[0], .5)                 # behind the surface: in it
        self.assertGreater(cells(-.9, 1.)[1], 1)
        self.assertEqual(cells(-.9, .4)[1], 0)                 # before it: says nothing
        self.assertGreater(cells(.9, .4)[1], 1)                # (with a landmark: free)
        self.assertEqual(cells(-2., 2.1)[1], 0)                # farther off: nothing at all

    def test_votes_that_agree(self):
        """Few looks do for a thing where they say the same; where they don't, or say a place is free, it takes them all."""
        def sure(depths, far):
            B = Blocks(.08, 4., 12., .4, 1.2, 1.3)
            for d in depths:
                B.vote(np.full((60, 80), d, "f"), np.zeros((60, 80, 3), "u1"), np.array([.04, .04, .04]), np.eye(3), .5*80)
            b = B.where[0, 0, int(far//.08)//N]
            return B.sure[b][0, 0, int(far//.08) % N], B.weight[b][0, 0, int(far//.08) % N]
        alike, votes = sure([2.6]*6, 2.6)
        self.assertLess(votes, 2)
        self.assertGreater(alike, 2)
        self.assertLess(sure([2.4, 2.85]*3, 2.5)[0], 2)
        self.assertLess(sure([.9], .9)[0], 2)                   # one look, near as it is
        free, votes = sure([2.6]*6, 1.5)
        self.assertLessEqual(free, votes*1.001)

    def test_upright(self):
        """A map that leans is set upright by what all its keyframes say of up, places, turns and landmarks alike."""
        T, rng = Tracker((0, 0, 1)), np.random.default_rng(2)
        lean, true = turned(np.radians([3., -1.5, 0])), rng.uniform([-3, -3, 0], [3, 3, 2], (60, 3))
        eyes = np.array([[.2*n, .1*n, 1 + .05*n] for n in range(20)])
        turns = [camera(.3*n, np.radians(40)) for n in range(20)]
        T.points = true@lean.T
        T.keyframes = [Keyframe(n, .2*n, lean@t, lean@e, None, np.empty(0, int), dict(turn=t@turned(rng.normal(0, np.radians(1), 3)))) for n, (t, e) in enumerate(zip(turns, eyes))]
        T.last = dict(time=4., turn=T.keyframes[-1].turn, eye=T.keyframes[-1].eye, prior={}, speed=None)
        T.upright()
        self.assertEqual(T.moved, 1)
        ups = np.array([(k.turn@t.T)[:, 2] for k, t in zip(T.keyframes, turns)])
        self.assertLess(np.degrees(np.arccos(ups[:, 2].min())), .7)
        back = np.array([k.eye for k in T.keyframes]) - T.keyframes[0].eye - (eyes - eyes[0])
        self.assertLess(np.abs(back).max(), .06)                # (it leant by 20 cm at the far end)
        np.testing.assert_allclose(np.linalg.norm(T.points - T.keyframes[5].eye, axis=1), np.linalg.norm(true - eyes[5], axis=1), atol=1e-9)
        T.upright()
        self.assertEqual(T.moved, 1)                            # (once is enough)

    def test_lenses(self):
        at = np.random.default_rng(0).uniform([20, 20], [300, 220], (200, 2))
        for lens in (LENS, Lens.seen(320, 240, .0051), Lens.seen(320, 240, .0032)):
            flat, good = lens.flat(at)
            self.assertTrue(good.all())
            np.testing.assert_allclose(lens.pixels(flat), at, atol=1e-3)
        self.assertIsNone(Lens.seen(320, 240, .0032).k)        # 59° across: straight lines stay straight
        self.assertIsNotNone(Lens.seen(320, 240, .0051).k)

    def test_a_reckoning_it_was_unsure_of_says_nothing(self):
        a, b = dict(eye=np.zeros(3), leg=1), dict(eye=np.ones(3), leg=1)
        np.testing.assert_array_equal(went(a, b), np.ones(3))
        self.assertIsNone(went(a, dict(b, leg=2)))
        self.assertIsNone(went(a, dict(b, sure=False)))
        T = Tracker()
        for sure in (True, False, True):
            T.look(0, [Picture(np.zeros((240, 320), "u1"), LENS)], dict(eye=np.zeros(3), sure=sure))
        self.assertEqual(T.leg, 1)

    def test_turning_on_the_spot(self):
        """All round and back without going anywhere: two looks say nothing of how far a thing is, and it still knows where it is."""
        depth, off, states = Known(), [], []
        map_ = LiveMap((0, 0, 1), depth=depth, threaded=False)
        v, u = np.mgrid[:240, :320]
        flat, _ = LENS.flat(np.stack([u.ravel() + .5, v.ravel() + .5], 1))
        rays = np.concatenate([flat, np.ones((len(flat), 1))], 1)
        for n in range(70):
            side, yaw = min(n, 12)*.04, max(0, n - 12)*np.radians(8)
            eye, turn = np.array([-.6, side - .3, 1.2]), camera(yaw, np.radians(15))
            depth.pose = turn, eye
            grey = look(turn, eye, rays)[0].reshape(240, 320).clip(0, 255).astype("u1")
            drift = camera(yaw*1.04, np.radians(15))                      # (its own heading is 18° off by the end)
            r = map_.see(n*.25, [Picture(grey, LENS)], dict(turn=drift, eye=eye - [-.6, -.3, 1.2], range=look(turn, eye, np.array([[0., 0, 1]]))[1][0]))
            states.append(r["state"])
            if "turn" in r and n > 12:
                off.append(np.degrees(np.linalg.norm(cv2.Rodrigues(r["turn"].T@turn)[0])))
        self.assertGreater(states[13:].count("tracking"), 50)
        self.assertLess(max(off), 5)

    def test_another_place_that_looks_alike(self):
        T, none = Tracker(), np.empty(0, int)
        T.keyframes = [Keyframe(n, n*.3, np.eye(3), np.array([.1*n, 0, 1]), None, none, {}) for n in range(31)]
        here = T.keyframes[-1].eye
        self.assertLess(T.strays(0, 30, turned([0, 0, np.radians(6)]), here + [.1, .15, 0]), ODD)      # drifted
        self.assertGreater(T.strays(0, 30, turned([0, 0, np.radians(25)]), here), ODD)                 # turned round by a carpet
        self.assertGreater(T.strays(25, 30, np.eye(3), here + [.7, 0, 0]), ODD)
        T.keyframes[20].leapt = True                                                                   # (its way there isn't known)
        self.assertLess(T.strays(0, 30, np.eye(3), here + [2, 1, 0]), ODD)

    def test_put_right_together(self):
        rng = np.random.default_rng(1)
        X = rng.uniform([-1, -1, 2], [1, 1, 4], (150, 3))
        turns = np.stack([turned(np.array([0, .05*k, .02*k])) for k in range(4)])
        eyes = np.stack([np.array([.15*k, .02*k, 0]) for k in range(4)])
        cam, point = np.repeat(np.arange(4), 150), np.tile(np.arange(150), 4)
        p = np.einsum("nji,nj->ni", turns[cam], X[point] - eyes[cam])
        seen = p[:, :2]/p[:, 2:] + rng.normal(0, .3/200, (600, 2))
        T, E, Y, far, _ = adjust(np.stack([t@turned(rng.normal(0, .02, 3)) if k > 1 else t for k, t in enumerate(turns)]),
                              eyes + np.where(np.arange(4)[:, None] > 1, rng.normal(0, .03, (4, 3)), 0), np.array([False, False, True, True]),
                              X + rng.normal(0, .05, X.shape), cam, point, seen, 1/200, steps=12)
        self.assertLess(np.abs(E - eyes).max(), .01)
        self.assertLess(np.median(far), .6)


class RigTest(unittest.TestCase):
    """A drone with three small plain cameras, down, ahead and to the left; the last two sit 4° otherwise than is said of them."""
    SMALL, TURNS = Lens(160, 120, 100, k=None), 60

    @classmethod
    def setUpClass(cls):
        v, u = np.mgrid[:120, :160]
        rays = np.stack([(u.ravel() + .5 - 80)/100, (v.ravel() + .5 - 60)/100, np.ones(u.size)], 1)
        rng, depth, cls.wrong = np.random.default_rng(1), Known(), {}
        cams = dict(down=(camera(0, np.radians(89.9)), [0, 0, -.03]), ahead=(camera(0, .17), [.07, 0, 0]), left=(camera(np.pi/2, .17), [0, .06, 0]))
        for c in ("ahead", "left"):
            w = rng.normal(size=3)
            cls.wrong[c] = turned(np.radians(4)*w/np.linalg.norm(w))
        cls.map = M = LiveMap((0, 0, -1), threaded=False)
        true = {}
        def known(flat):
            """The true depth of the picture asked for."""
            depth.pose = true[M.done[known.cam]][known.cam]
            return depth(flat)
        def work():
            known.cam = min(M.waiting, key=lambda w: M.done.get(w.cam, -1)).cam if M.waiting else None
            return type(M).work(M)
        M.depth, M.work = known, work
        cls.off, cls.states, creep = [], [], np.zeros(3)
        for n in range(cls.TURNS):
            a = 2*np.pi*n/cls.TURNS
            eye = np.array([.9 - 1.25*np.cos(a), .05 + 1.15*np.sin(a), 1.1 + .15*np.sin(3*a)])
            body = turned([0, 0, .6*np.sin(a)])@turned([0, .12*np.sin(5*a), 0])@turned([.1*np.cos(4*a), 0, 0])
            start = eye if n == 0 else start
            # (its heading drifts 6° on the way round, and its place with it)
            bent = turned([0, 0, np.radians(6)*n/cls.TURNS])
            creep = creep + rng.normal(0, .01, 3)*[1, 1, .2]
            says = bent@(eye - start)*[1, 1, 0] + [0, 0, eye[2]] + creep
            pictures, here = [], {}
            for c, (turn, at) in cams.items():
                here[c] = body@turn, eye + body@at
                grey = look(*here[c], rays)[0].reshape(120, 160) + rng.normal(0, 2, (120, 160))
                pictures.append(Picture(grey.clip(0, 255).astype("u1"), cls.SMALL, c, turn@cls.wrong[c].T if c in cls.wrong else turn, at))
            true[max(1, len(M.tracker.keyframes))] = here               # (the number it gets, if it is kept)
            r = M.see(n*.25, pictures, dict(turn=bent@body, eye=says, range=look(body@cams["down"][0], eye, np.array([[0., 0, 1]]))[1][0]))
            cls.states.append(r["state"])
            if "eye" in r:
                cls.off.append(r["eye"] - ((eye - start)*[1, 1, 0] + [0, 0, eye[2]]))
        cls.start = start

    def test_places(self):
        self.assertGreater(self.states.count("tracking"), self.TURNS - 5)
        self.assertLess(np.median(np.linalg.norm(self.off, axis=1)), .05)

    def test_how_they_sit(self):
        for c, wrong in self.wrong.items():
            left = np.degrees(np.linalg.norm(cv2.Rodrigues(self.map.tracker.rig[c].T@wrong)[0]))
            self.assertLess(left, 1.)                                   # (of 4°)
        self.assertNotIn("down", self.map.tracker.rig)

    def test_from_above(self):
        square, tiles, votes, age = live_ground.ground(self.map)
        self.assertAlmostEqual(square, .02)
        self.assertLess(abs(self.map.floor), .05)
        def at(x, y):
            i, j = (int(np.floor((v - o)/square)) for v, o in ((x, self.start[0]), (y, self.start[1])))
            T = tiles.get((i//live_ground.SIDE, j//live_ground.SIDE))
            return (0, None) if T is None else (int(T[1][j % live_ground.SIDE, i % live_ground.SIDE]), T[0][j % live_ground.SIDE, i % live_ground.SIDE])
        box = [at(x, y)[0] for x in np.arange(.7, 1.1, .05) for y in np.arange(-.3, .4, .05)]
        self.assertLess(abs(np.median(box)*live_ground.STEP - .7), .08)           # (the box, .7 high)
        spots = [(x, y) for x in np.arange(-.5, .4, .04) for y in np.arange(-.9, 1., .04)]
        seen = [(at(x, y), PAPERS[4][int(x*230) % 1023, int(y*230) % 1023]) for x, y in spots]
        floor = [(float(rgb[0]), float(ink)) for (high, rgb), ink in seen if high and high*live_ground.STEP < .1]
        self.assertGreater(len(floor), .9*len(spots))
        self.assertGreater(np.corrcoef(np.array(floor).T)[0, 1], .7)              # (its paper, each spot in its place)
        self.assertEqual(live_ground.ground(self.map, votes, age)[1], {})         # nothing changed since


if __name__ == "__main__":
    unittest.main()
