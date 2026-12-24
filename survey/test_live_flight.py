"""The live map of a flight as LiftLab's page asks for it (live_flight.py), with the made-up room of test_live_map.py."""
import json
import struct
import time
import unittest
from unittest import mock

import numpy as np

from live_flight import VERSION, Flights
from test_live_map import LENS, Known, camera, flight, look

V, U = np.mgrid[:240, :320]
RAYS = np.stack([(U.ravel() + .5 - 160)/LENS.focal, (V.ravel() + .5 - 120)/LENS.focal, np.ones(U.size)], 1)
AHEAD = camera(0., np.radians(55))                      # how the made-up flight's camera sits on the drone


def packed(head, *greys):
    text = json.dumps(head).encode()
    return struct.pack("<I", len(text)) + text + b"".join(g.tobytes() for g in greys)


def said(t, turn, eye, sure=True):
    """A row of the drone's own word (live_cameras.Ways); turn: its axes → its frame."""
    return [t, float(np.arctan2(turn[2, 1], turn[2, 2])), float(np.arcsin(-turn[2, 0])), float(np.arctan2(turn[1, 0], turn[0, 0])), *map(float, eye), int(sure)]


def picture(t, cam="1", turn=AHEAD, rad=1/LENS.focal, **more):
    return dict(cam=cam, t=t, w=320, h=240, rad=rad, turn=np.ravel(turn).tolist(), at=[0, 0, 0], **{"k": LENS.k, **more})


class LiveFlightTest(unittest.TestCase):
    def setUp(self):
        self.F = Flights()
        self.F.depth = Known()

    def test_a_flight(self):
        at = self.F.start({})
        got, lines, shift = [], {}, np.array([.25, -.1, 0])
        self.F.flight.map.close()                              # (its depth in turn, not behind: the made-up one needs the place)
        self.F.flight.map.thread = None
        for n, (t, grey, true, prior) in enumerate(flight(50)):
            self.F.depth.pose = true
            # (from picture 30 on the drone's reckoning is 27 cm off: it slipped while it didn't know its speed)
            eye = prior["eye"] + (shift if n >= 30 else 0)
            head = dict(id=at["id"], t=t, now=t + .05, ways=[said(t, prior["turn"]@AHEAD.T, eye, n != 30)], range=prior["range"], beam=AHEAD[:, 2].tolist(), pictures=[picture(t)])
            got.append(self.F.see(packed(head, grey)))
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
        self.look(at)
        self.assertTrue(self.F.stop(at)["ok"])
        with self.assertRaisesRegex(ValueError, "ended"):
            self.F.see(packed(dict(id=at["id"]), grey))

    def test_where_the_rangefinder_sits(self):
        """What it measures counts from where it sits on the drone, not from the drone's middle: else the whole map is so much too small."""
        beam, sits, moments = AHEAD[:, 2], AHEAD[:, 2]*.15, list(flight(50))
        def size(**more):
            at = self.F.start({})
            self.F.flight.map.close()
            self.F.flight.map.thread = None
            here, true_ = [], []
            for t, grey, true, prior in moments:
                self.F.depth.pose = true
                head = dict(id=at["id"], t=t, now=t, ways=[said(t, prior["turn"]@AHEAD.T, prior["eye"])], range=prior["range"] - .15, beam=beam.tolist(), pictures=[picture(t)], **more)
                r = self.F.see(packed(head, grey))
                if r["state"] == "tracking" and r["metres"]:
                    here.append(self.F.flight.map.pose["eye"]); true_.append(true[1])
            a, b = (np.array(x[len(x)//2:]) for x in (here, true_))
            return np.linalg.norm(a - a.mean(0))/np.linalg.norm(b - b.mean(0))
        self.assertLess(abs(size(sits=sits.tolist()) - 1), .02)
        self.assertLess(size(), .97)
        with self.assertRaisesRegex(ValueError, "sits"):
            size(sits=[0, 0])

    def look(self, at):
        """The surfaces as the page reads them."""
        flight_ = self.F.of(at["id"])
        raw = flight_.surfaces(0, -1)
        self.assertEqual(raw[:4], b"LMS1")
        n = struct.unpack_from("<I", raw, 4)[0]
        head, k, triangles = json.loads(raw[8:8 + n]), 8 + n, 0
        self.assertEqual(k % 4, 0)
        for *_, v, f in head["blocks"]:
            at_ = np.frombuffer(raw, "<f4", 3*v, k)
            k += 12*v + 3*v + (-3*v % 4)
            which = np.frombuffer(raw, "<u2", 3*f, k)
            k += 6*f + (-6*f % 4)
            triangles += f
            if v:
                self.assertLess(np.abs(at_).max(), 5)
                self.assertLess(which.max(), v)
        self.assertEqual(k, len(raw))
        self.assertGreater(triangles, 2000)
        self.assertEqual(json.loads(flight_.surfaces(head["votes"], head["age"])[8:].split(b"}")[0] + b"}")["blocks"], [])

    def test_one_from_the_page_and_one_that_streams(self):
        """The second camera's pictures come by themselves, .3 s late: they are laid where the drone was as they were taken."""
        at, F = self.F.start({}), self.F
        F.flight.map.close()
        F.flight.map.thread = None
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
        F.flight.streams = type("One", (), dict(of=lambda _, url: board))()
        got, v = [], F.flight
        clock, now = "live_flight.time.monotonic", [began]
        with mock.patch(clock, lambda: now[0]):
            for t, grey, pose, prior in flight(40):
                true[t], F.depth.pose, now[0] = pose, pose, began + t
                head = dict(id=at["id"], t=t, now=t, ways=[said(t, prior["turn"]@AHEAD.T, prior["eye"])], range=prior["range"], beam=AHEAD[:, 2].tolist(), pictures=[picture(t)],
                            streams=[dict(cam="2", url="http://board/", rad=320/LENS.focal, k=None, turn=down.ravel().tolist(), at=[0, 0, 0], late=late)])
                got.append(F.see(packed(head, grey)))
        self.assertGreater(sum(g["state"] == "tracking" for g in got), 34)
        self.assertGreater(got[-1]["cams"]["2"]["seen"], 20)     # (the streamed one's landmarks are where the other's are)
        self.assertEqual(got[-1]["cams"]["2"]["late"], late)
        off = [np.subtract(g["place"], p[1] - [-.1, .05, 1.2]) for g, p in zip(got, true.values()) if g["place"]]
        self.assertLess(np.median(np.linalg.norm(off - np.median(off, 0), axis=1)), .04)
        self.assertGreater(v.pictures, 70)

    def test_what_is_no_picture(self):
        at = self.F.start({})
        grey = np.zeros((240, 320), "u1")
        self.assertEqual(at["version"], VERSION)
        good = dict(id=at["id"], t=0, now=0, ways=[said(0, np.eye(3), [0, 0, 1])], pictures=[picture(0)])
        self.assertEqual(self.F.see(packed(good, grey))["state"], "starting")
        P = lambda **more: dict(pictures=[{**picture(0), **more}])
        S = lambda **more: dict(pictures=[], streams=[{**dict(cam="2", url="http://127.0.0.1:9/", rad=1.2, k=None, turn=np.eye(3).ravel().tolist(), at=[0, 0, 0]), **more}])
        for wrong in (P(w=300), P(rad=0), P(turn=[1]*9), P(turn=[float("nan")]*9), P(at=[0, 0]), P(t=float("inf")), P(k="x"), dict(ways=[[0, 0]]), dict(t=float("inf")), dict(id="x"), dict(beam=[0, 0, 0]),
                      dict(pictures=[picture(0)]*2), S(url="file:///etc/hosts"), S(turn=[1]*9), S(rad=0)):
            with self.assertRaises(ValueError, msg=wrong):
                self.F.see(packed({**good, **wrong}, grey if "pictures" not in wrong or wrong["pictures"] else np.zeros(0, "u1")))
        self.assertEqual(self.F.see(packed({**good, "pictures": []}))["state"], "waiting")
        for raw in (b"", b"ab", struct.pack("<I", 9999) + b"{}"):
            with self.assertRaises(ValueError):
                self.F.see(raw)
        self.F.stop(at)


if __name__ == "__main__":
    unittest.main()
