"""The live map of a flight, moment by moment (live_flight.py), with the made-up room of test_live_map.py. (Who conducts it: test_live_drone.py.)"""
import json
import struct
import time
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from live_flight import LiveFlight
from live_track import Tracker, turned
from test_live_map import LENS, Known, camera, flight, look

V, U = np.mgrid[:240, :320]
RAYS = np.stack([(U.ravel() + .5 - 160)/LENS.focal, (V.ravel() + .5 - 120)/LENS.focal, np.ones(U.size)], 1)
AHEAD = camera(0., np.radians(55))                      # how the made-up flight's camera sits on the drone


def said(t, turn, eye, sure=True):
    """A row of the drone's own word (live_cameras.Ways); turn: its axes → its frame."""
    return [t, float(np.arctan2(turn[2, 1], turn[2, 2])), float(np.arcsin(-turn[2, 0])), float(np.arctan2(turn[1, 0], turn[0, 0])), *map(float, eye), int(sure)]


def picture(t, cam="1", turn=AHEAD, rad=1/LENS.focal, **more):
    return dict(cam=cam, t=t, w=320, h=240, rad=rad, turn=np.ravel(turn).tolist(), at=[0, 0, 0], **{"k": LENS.k, **more})


class LiveFlightTest(unittest.TestCase):
    def setUp(self):
        self.depth = Known()
        self.v = self.fresh()

    def fresh(self):
        v = LiveFlight(self.depth)
        v.map.close()                                          # (its depth in turn, not behind: the made-up one needs the place)
        v.map.thread = None
        return v

    def test_a_flight(self):
        got, lines, shift, v = [], {}, np.array([.25, -.1, 0]), self.v
        for n, (t, grey, true, prior) in enumerate(flight(50)):
            self.depth.pose = true
            # (from picture 30 on the drone's reckoning is 27 cm off: it slipped while it didn't know its speed)
            eye = prior["eye"] + (shift if n >= 30 else 0)
            head = dict(t=t, now=t + .05, ways=[said(t, prior["turn"]@AHEAD.T, eye, n != 30)], range=prior["range"], beam=AHEAD[:, 2].tolist(), pictures=[picture(t)])
            got.append(v.see(head, grey.tobytes()))
            np.testing.assert_allclose([got[-1]["at"][k] for k in ("t", "x", "y", "above")], [t, *eye], atol=1e-3)
            for line in got[-1]["lines"]:
                self.assertRegex(line, r"^space map 15 -?\d+ -?\d+ -?\d+ [\w-]*$")
                self.assertLess(len(line), 500)
                lines[int(line.split()[3])] = line
        self.assertGreater(sum(g["state"] == "tracking" for g in got), 42)
        self.assertGreater(len(lines), 8)
        # the map stays where it is, and the way from the drone's frame to it takes the slip up
        np.testing.assert_allclose(np.subtract(got[-1]["away"], got[29]["away"]), -shift, atol=.06)
        self.assertLess(abs(got[-1]["yaw"] - got[29]["yaw"]), .03)
        self.assertGreater(got[-1]["kept"], 10)
        self.assertGreater(got[-1]["cams"]["1"]["seen"], 20)
        self.look(v)

    def test_where_the_rangefinder_sits(self):
        """What it measures counts from where it sits on the drone, not from the drone's middle: else the whole map is so much too small."""
        beam, sits, moments = AHEAD[:, 2], AHEAD[:, 2]*.15, list(flight(50))
        def size(**more):
            v, here, true_ = self.fresh(), [], []
            for t, grey, true, prior in moments:
                self.depth.pose = true
                head = dict(t=t, now=t, ways=[said(t, prior["turn"]@AHEAD.T, prior["eye"])], range=prior["range"] - .15, beam=beam.tolist(), pictures=[picture(t)], **more)
                r = v.see(head, grey.tobytes())
                if r["state"] == "tracking" and r["metres"]:
                    here.append(v.map.pose["eye"]); true_.append(true[1])
            a, b = (np.array(x[len(x)//2:]) for x in (here, true_))
            return np.linalg.norm(a - a.mean(0))/np.linalg.norm(b - b.mean(0))
        self.assertLess(abs(size(sits=sits.tolist()) - 1), .02)
        self.assertLess(size(), .97)
        with self.assertRaisesRegex(ValueError, "sits"):
            size(sits=[0, 0])

    def test_it_stands_upright(self):
        """What a drone takes for level is a degree off, always the same way; its own height isn't. A step in the floor that it took for its
        own rise doesn't matter, and on a slope, where the height says level too, the attitude alone counts."""
        way = np.linspace(0, 1, 60)
        path = np.stack([6*way, 2*np.sin(3*way), 1 + .1*np.sin(9*way)], 1)
        biased, leans = turned([0, np.radians(1.2), 0]), {}
        for what, told in dict(alone=None, height=path[:, 2], step=path[:, 2] + .4*(np.abs(way - .6) < .1), slope=path[:, 2] + np.tan(np.radians(8))*path[:, 0]).items():
            T = Tracker()
            map_ = turned([0, np.radians(-2), 0])                 # the map leans by 2° as it is
            T.metres, T.points = True, path@map_.T
            T.keyframes = [SimpleNamespace(turn=map_, eye=map_@p, prior=dict(turn=biased, **({} if told is None else dict(eye=np.array([*p[:2], told[k]]), sure=True)))) for k, p in enumerate(path)]
            for _ in range(3):
                T.upright()
            K = np.array([k.eye for k in T.keyframes])
            A = np.c_[K[:, :2], np.ones(len(K))]
            leans[what] = float(np.degrees(np.linalg.norm(np.linalg.lstsq(A, path[:, 2] - K[:, 2], rcond=None)[0][:2])))
        self.assertAlmostEqual(leans["alone"], 1.2, 1)
        self.assertLess(max(leans["height"], leans["step"]), .45, leans)
        self.assertAlmostEqual(leans["slope"], leans["alone"], 1)

    def test_it_lies_where_the_drone_has_it(self):
        """The first pictures have the map 13 cm too high, 20 cm aside and turned by 3°: all of it is put where the drone had its first places by
        its own word. What that says later, drifting as it flies off, counts no more. Once is enough; and without metres there is no place to speak of."""
        path = [[0, 0, .4], [.02, .05, .6], [.05, .04, .8], [.03, .02, .8]] + [[.5*k, .1*k, .8] for k in range(1, 9)]
        wrong, aside = turned([0, 0, np.radians(3)]), np.array([.2, 0, .13])
        for metres in (False, True):
            T, looks = Tracker(), []
            for k, p in enumerate(np.array(path)):
                turn, drift = turned([0, 0, .1*max(0, k - 3)]), max(0, k - 3)
                looks.append((turn, p))
                T.keyframes.append(SimpleNamespace(time=.3*k, turn=wrong@turn, eye=wrong@p + aside, prior=dict(sure=k != 1, turn=turned([0, 0, .04*drift])@turn, eye=p + [.06*drift, -.05*drift, 0])))
            T.metres, T.points = metres, np.array([[3., 1, .5]])@wrong.T + aside
            T.last = dict(turn=T.keyframes[-1].turn, eye=T.keyframes[-1].eye, speed=np.ones(3))
            for _ in range(2):
                T.anchor()
            self.assertEqual(T.moved, int(metres))
            if metres:
                np.testing.assert_allclose(T.points, [[3, 1, .5]], atol=1e-6)
                for k, (turn, p) in zip(T.keyframes, looks):
                    np.testing.assert_allclose(k.eye, p, atol=1e-6)
                    np.testing.assert_allclose(k.turn, turn, atol=1e-6)
                np.testing.assert_allclose(T.last["eye"], path[-1], atol=1e-6)

    def test_it_waits_until_it_is_up(self):
        """No map begins a hand above the floor, unless the drone flies as low as that; and it waits only once."""
        T, low = Tracker(), dict(range=.1, eye=np.array([0, 0, .12]))
        self.assertTrue(T.too_low(5., low))
        self.assertFalse(T.too_low(5.5, dict(range=.1, eye=np.array([0, 0, .6]))))    # (over a table)
        self.assertFalse(T.too_low(5.5, {}))                                          # (nobody says how high)
        self.assertTrue(T.too_low(7.9, low))
        self.assertFalse(T.too_low(8.1, low))
        T.again()
        self.assertFalse(T.too_low(8.2, low))

    def test_a_wrong_beginning(self):
        """A map that has hardly begun and has the drone where it can't have got to begins again, as another one."""
        v, ids = self.v, []
        for n, (t, grey, true, prior) in enumerate(flight(24)):
            self.depth.pose = true
            r = v.see(dict(t=t, now=t, ways=[said(t, prior["turn"]@AHEAD.T, prior["eye"])], range=prior["range"], beam=AHEAD[:, 2].tolist(), pictures=[picture(t)]), grey.tobytes())
            ids.append(v.id)
            T = v.map.tracker
            if T.metres and not getattr(self, "bent", False):
                self.bent = n
                self.assertLess(len(T.keyframes), 6)
                T.last["eye"] = T.last["eye"] + [4.7, 0, 0]
                T.points += [4.7, 0, 0]
                for K in T.keyframes[1:]:
                    K.eye = K.eye + [4.7, 0, 0]
        n = self.bent + 1
        self.assertEqual((len(set(ids[:n])), ids[n] == ids[0], len(set(ids[n:]))), (1, False, 1))
        self.assertEqual((r["state"], r["metres"]), ("tracking", True))

    def look(self, v):
        """The surfaces as the page reads them."""
        raw = v.surfaces(0, -1)
        self.assertEqual(raw[:4], b"LMS1")
        long = struct.unpack_from("<I", raw, 4)[0]
        head, k, triangles = json.loads(raw[8:8 + long]), 8 + long, 0
        self.assertEqual(k % 4, 0)
        for *_, n, f in head["blocks"]:
            at_ = np.frombuffer(raw, "<f4", 3*n, k)
            k += 12*n + 3*n + (-3*n % 4)
            which = np.frombuffer(raw, "<u2", 3*f, k)
            k += 6*f + (-6*f % 4)
            triangles += f
            if n:
                self.assertLess(np.abs(at_).max(), 5)
                self.assertLess(which.max(), n)
        self.assertEqual(k, len(raw))
        self.assertGreater(triangles, 2000)
        self.assertEqual(json.loads(v.surfaces(head["votes"], head["age"])[8:].split(b"}")[0] + b"}")["blocks"], [])

    def test_one_from_the_page_and_one_that_streams(self):
        """The second camera's pictures come by themselves, .3 s late: they are laid where the drone was as they were taken."""
        v = self.v
        late, began, down, true = .3, time.monotonic(), camera(0., np.radians(89.9)), {}
        class Board:
            """In place of a stream: the picture taken at a time comes `late` after it."""
            focal, lag, last = None, None, None
            def newest(self, before, after=-np.inf):
                taken = [t for t in true if began + t + late <= before]
                return (began + max(taken) + late, self.see(max(taken))) if taken else None
            def see(self, t):
                turn, eye = true[t]
                grey = look(turn@AHEAD.T@down, eye, RAYS)[0].reshape(240, 320).clip(0, 255).astype("u1")
                return np.repeat(grey[..., None], 3, 2)
            def about(self):
                return dict(says="", hz=5, size=[320, 240], late=late, fit=1, scale=1)
        board = Board()
        v.streams = type("One", (), dict(of=lambda _, url: board))()
        got = []
        clock, now = "live_flight.time.monotonic", [began]
        with mock.patch(clock, lambda: now[0]):
            for t, grey, pose, prior in flight(40):
                true[t], self.depth.pose, now[0] = pose, pose, began + t
                head = dict(t=t, now=t, ways=[said(t, prior["turn"]@AHEAD.T, prior["eye"])], range=prior["range"], beam=AHEAD[:, 2].tolist(), pictures=[picture(t)],
                            streams=[dict(cam="2", url="http://board/", rad=320/LENS.focal, k=None, turn=down.ravel().tolist(), at=[0, 0, 0], late=late)])
                got.append(v.see(head, grey.tobytes()))
        self.assertGreater(sum(g["state"] == "tracking" for g in got), 34)
        self.assertGreater(got[-1]["cams"]["2"]["seen"], 20)     # (the streamed one's landmarks are where the other's are)
        self.assertEqual(got[-1]["cams"]["2"]["late"], late)
        off = [np.subtract(g["place"], p[1] - [-.1, .05, 1.2]) for g, p in zip(got, true.values()) if g["place"]]
        self.assertLess(np.median(np.linalg.norm(off - np.median(off, 0), axis=1)), .04)
        self.assertGreater(v.pictures, 70)

    def test_what_is_no_picture(self):
        grey, v = np.zeros((240, 320), "u1"), self.v
        good = dict(t=0, now=0, ways=[said(0, np.eye(3), [0, 0, 1])], pictures=[picture(0)])
        self.assertEqual(v.see(good, grey.tobytes())["state"], "starting")
        P = lambda **more: dict(pictures=[{**picture(0), **more}])
        S = lambda **more: dict(pictures=[], streams=[{**dict(cam="2", url="http://127.0.0.1:9/", rad=1.2, k=None, turn=np.eye(3).ravel().tolist(), at=[0, 0, 0]), **more}])
        for wrong in (P(w=300), P(rad=0), P(turn=[1]*9), P(turn=[float("nan")]*9), P(at=[0, 0]), P(t=float("inf")), P(k="x"), dict(ways=[[0, 0]]), dict(t=float("inf")), dict(beam=[0, 0, 0]),
                      dict(pictures=[picture(0)]*2), S(url="file:///etc/hosts"), S(turn=[1]*9), S(rad=0)):
            with self.assertRaises(ValueError, msg=wrong):
                v.see({**good, **wrong}, grey.tobytes() if "pictures" not in wrong or wrong["pictures"] else b"")
        for short in (b"", grey.tobytes()[:-1], grey.tobytes() + b"x"):
            with self.assertRaises(ValueError):
                v.see(good, short)
        self.assertEqual(v.see({**good, "pictures": []}, b"")["state"], "waiting")


if __name__ == "__main__":
    unittest.main()
