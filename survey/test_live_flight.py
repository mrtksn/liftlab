"""The live map of a flight as LiftLab's page asks for it (live_flight.py), with the made-up room of test_live_map.py."""
import json
import struct
import unittest

import numpy as np

from live_flight import Flights
from test_live_map import LENS, Known, flight


def packed(head, grey):
    text = json.dumps(head).encode()
    return struct.pack("<I", len(text)) + text + grey.tobytes()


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
            head = dict(id=at["id"], t=t, w=320, h=240, rad=1/LENS.focal, turn=prior["turn"].ravel().tolist(), eye=eye.tolist(), range=prior["range"], sure=n != 30)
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
        self.look(at)
        self.assertTrue(self.F.stop(at)["ok"])
        with self.assertRaisesRegex(ValueError, "ended"):
            self.F.see(packed(dict(id=at["id"]), grey))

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

    def test_what_is_no_picture(self):
        at = self.F.start({})
        grey = np.zeros((240, 320), "u1")
        good = dict(id=at["id"], t=0, w=320, h=240, rad=.005, turn=np.eye(3).ravel().tolist(), eye=[0, 0, 1])
        self.assertEqual(self.F.see(packed(good, grey))["state"], "starting")
        for wrong in (dict(w=300), dict(rad=0), dict(turn=[1]*9), dict(turn=[float("nan")]*9), dict(eye=[0, 0]), dict(t=float("inf")), dict(id="x")):
            with self.assertRaises(ValueError):
                self.F.see(packed({**good, **wrong}, grey))
        for raw in (b"", b"ab", struct.pack("<I", 9999) + b"{}"):
            with self.assertRaises(ValueError):
                self.F.see(raw)
        self.F.stop(at)


if __name__ == "__main__":
    unittest.main()
