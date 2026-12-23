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

import live_map
from live_map import ACROSS, FREE, LIKELY, SOLID, LiveMap
from live_track import Lens, Tracker, adjust, turned, went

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
            r = cls.map.see(time, picture, LENS, prior)
            cls.states.append(r["state"])
            if "eye" in r:
                cls.off.append(r["eye"] - (true[1] - [-.1, .05, 1.2]))
        cls.true = true

    def test_places(self):
        self.assertGreater(self.states.count("tracking"), 60)
        off = np.linalg.norm(np.array(self.off) - np.median(self.off, 0), axis=1)
        self.assertLess(np.median(off), .04)                 # (the drone's own reckoning is 40 cm off by the end)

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


class TrackTest(unittest.TestCase):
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
            T.look(0, np.zeros((240, 320), "u1"), LENS, dict(eye=np.zeros(3), sure=sure))
        self.assertEqual(T.leg, 1)

    def test_put_right_together(self):
        rng = np.random.default_rng(1)
        X = rng.uniform([-1, -1, 2], [1, 1, 4], (150, 3))
        turns = np.stack([turned(np.array([0, .05*k, .02*k])) for k in range(4)])
        eyes = np.stack([np.array([.15*k, .02*k, 0]) for k in range(4)])
        cam, point = np.repeat(np.arange(4), 150), np.tile(np.arange(150), 4)
        p = np.einsum("nji,nj->ni", turns[cam], X[point] - eyes[cam])
        seen = p[:, :2]/p[:, 2:] + rng.normal(0, .3/200, (600, 2))
        T, E, Y, far = adjust(np.stack([t@turned(rng.normal(0, .02, 3)) if k > 1 else t for k, t in enumerate(turns)]),
                              eyes + np.where(np.arange(4)[:, None] > 1, rng.normal(0, .03, (4, 3)), 0), np.array([False, False, True, True]),
                              X + rng.normal(0, .05, X.shape), cam, point, seen, 1/200, steps=12)
        self.assertLess(np.abs(E - eyes).max(), .01)
        self.assertLess(np.median(far), .6)


if __name__ == "__main__":
    unittest.main()
