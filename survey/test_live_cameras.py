"""Pictures that come by themselves (live_cameras.py): a made-up video board on this computer that sends what a turning drone's
camera sees, late. ../.venv/bin/python -m unittest test_live_cameras"""
import http.server
import threading
import time
import unittest

import cv2
import numpy as np

from live_cameras import Clocks, Lag, Stream, Streams, Ways, body, checked, turned_by
from live_track import turned
from test_live_map import PAPERS, camera

WIDE, HIGH, FOCAL = 320, 240, 220.
V, U = np.mgrid[:HIGH, :WIDE]
RAYS = np.stack([(U + .5 - WIDE/2)/FOCAL, (V + .5 - HIGH/2)/FOCAL, np.ones(U.shape)], -1).reshape(-1, 3)
MOUNT = camera(0., np.radians(10))                    # it looks ahead and a little down
CLOCK = 4321.5                                        # the drone's, ahead of this computer's


def attitude(t):
    """How the drone is turned: (roll, pitch, yaw)."""
    return .1*np.sin(2.1*t), .08*np.sin(1.7*t + 1), .6*np.sin(1.1*t) + .2*np.sin(3.1*t)


def seen(t):
    """What the camera sees then, of paper all round."""
    way = RAYS@(body(*attitude(t))@MOUNT).T
    at = np.stack([np.arctan2(way[:, 1], way[:, 0])*300, np.arcsin(way[:, 2]/np.linalg.norm(way, axis=1))*300], 1) + 512
    return cv2.remap(PAPERS[0], at[:, 0].astype("f").reshape(HIGH, WIDE), at[:, 1].astype("f").reshape(HIGH, WIDE), cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP).astype("u1")


class Board(http.server.BaseHTTPRequestHandler):
    LATE, HZ = .42, 15

    def do_GET(self):
        picture = lambda t: cv2.imencode(".jpg", cv2.cvtColor(seen(t), cv2.COLOR_GRAY2BGR))[1].tobytes()
        self.server.asked.append((self.path, self.headers.get("Authorization")))
        if self.path == "/one.jpg":
            data = picture(time.monotonic())
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            return self.wfile.write(data)
        if self.path == "/away":
            self.send_response(302)
            self.send_header("Location", "file:///etc/hosts")
            return self.end_headers()
        if not self.path.startswith("/stream"):
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            for n in range(12 if self.path == "/stream-short" else 10**6):
                start = time.monotonic()
                data = picture(start - self.LATE)
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n")
                time.sleep(max(0, 1/self.HZ - (time.monotonic() - start)))
        except OSError:
            pass

    def log_message(self, *_):
        pass


def until(what, seconds=6.):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if what():
            return True
        time.sleep(.05)
    return False


class CamerasTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Board)
        cls.board.daemon_threads, cls.board.asked = True, []
        threading.Thread(target=cls.board.serve_forever, daemon=True).start()
        cls.at = f"127.0.0.1:{cls.board.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.board.shutdown()
        cls.board.server_close()

    def test_how_late_it_is(self):
        s, ways, clocks = Stream(f"http://{self.at}/stream"), Ways(), Clocks()
        s.focal = FOCAL/WIDE
        def told():
            t = time.monotonic()
            ways.add([[t + CLOCK, *attitude(t), 0, 0, 1, 1]])
            s.wanted()
            s.lag.asked = 0 if len(s.lag.seen) % 10 == 0 else s.lag.asked
            clocks.add(t + .02*(len(ways.rows) % 7), t + CLOCK)             # (word of it comes up to .12 s late)
            s.lag.find(ways, clocks, MOUNT)
            return s.lag.late is not None and len(s.lag.seen) > 70
        self.assertTrue(until(told, 14), s.about())
        # (a picture is stamped when it has all come: some milliseconds later than it was sent)
        self.assertLess(abs(s.lag.late - Board.LATE - .01), .035)
        self.assertGreater(s.lag.fit, .8)
        self.assertLess(abs(s.lag.scale - 1), .08)               # (the lens as wide as said)
        about = s.about()
        self.assertEqual((about["says"], about["size"]), ("", (WIDE, HIGH)))
        self.assertLess(abs(about["hz"] - Board.HZ), 4)
        when, image = s.newest(time.monotonic() - 1)
        self.assertEqual(image.shape, (HIGH, WIDE, 3))
        self.assertGreater(when, time.monotonic() - 1.3)
        s.close()

    def test_a_still_drone_says_nothing(self):
        lag, ways = Lag(), Ways()
        ways.add([[k*.05, 0, 0, 1e-3*np.sin(k), 0, 0, 1, 1] for k in range(400)])
        lag.seen.extend((k*.1, .1, np.full(3, 1e-3*np.sin(k))) for k in range(150))
        clocks = Clocks()
        clocks.add(0, 0)
        lag.find(ways, clocks, MOUNT)
        self.assertIsNone(lag.late)

    def test_single_pictures_and_one_that_ends(self):
        one, short = Stream(f"http://me:it%20is@{self.at}/one.jpg"), Stream(f"http://{self.at}/stream-short")
        self.assertTrue(until(lambda: len(one.frames) > 5))
        self.assertIn(("/one.jpg", "Basic bWU6aXQgaXM="), self.board.asked)
        self.assertTrue(until(lambda: len(short.frames) > 14))   # (it ended after 12: asked again)
        one.close(), short.close()
        self.assertTrue(until(lambda: not one.thread.is_alive() and not short.thread.is_alive()))

    def test_what_it_says_when_there_is_nothing(self):
        streams = Streams()
        for path, says in ("/nothing", "answers 404"), ("/away", "302|No answer"):
            at = f"http://{self.at}{path}"
            streams.look(dict(url=at))
            self.assertTrue(until(lambda: streams.look(dict(url=at))["says"] not in ("", "Connecting")))
            self.assertRegex(streams.look(dict(url=at))["says"], says)
            self.assertNotIn("picture", streams.look(dict(url=at)))
        for s in streams.all.values():
            s.close()

    def test_only_addresses_on_the_network(self):
        for wrong in ("file:///etc/hosts", "/dev/video0", "ftp://a/b", "http://", "concat:http://a/b", "x"*400, None, 3):
            with self.assertRaises(ValueError):
                checked(wrong)
        self.assertEqual(checked(" http://192.168.4.1:81/stream "), "http://192.168.4.1:81/stream")

    def test_a_clock_that_runs_slower(self):
        C, rng = Clocks(), np.random.default_rng(0)
        for t in np.arange(0, 60, .25):
            late = rng.uniform(0, .1)
            C.add(t + late, 100 + .97*t)                         # (3 % slow: a simulated drone on a busy computer)
        self.assertLess(np.abs(C.of(np.arange(5, 58, .1)) - 100 - .97*np.arange(5, 58, .1)).max(), .1)
        C.add(61, 3.)                                            # (it began again)
        self.assertAlmostEqual(float(C.of(61.5)), 3.5)

    def test_where_it_was(self):
        W = Ways()
        W.add([[k*.1, 0, 0, 3.1 + k*.02, k*.1, 0, 1, k != 5] for k in range(10)])
        self.assertAlmostEqual(W.at(.25)["eye"][0], .25)
        np.testing.assert_allclose(W.at(.25)["turn"], body(0, 0, 3.15), atol=1e-9)
        self.assertAlmostEqual(W.at(.25)["rate"], .2)
        self.assertTrue(W.at(.45)["sure"])
        self.assertFalse(W.at(.6)["sure"])
        self.assertIsNone(W.at(1.2))                             # (not told yet)
        self.assertIsNone(W.at(-.1))
        W.add([[1.8, 0, 0, 0, 0, 0, 1, 1]])
        self.assertIsNone(W.at(1.4))                             # (nothing said for too long)
        W.add([[.1, 0, 0, 0, 0, 0, 1, 1]])                       # (within what is known: left out)
        self.assertEqual(len(W.rows), 11)
        W.add([[1.8 - 60, 0, 0, 0, 0, 0, 1, 1]])                 # (its clock began again)
        self.assertEqual(len(W.rows), 1)

    def test_the_turn_seen(self):
        for w in ([.02, 0, 0], [0, .03, 0], [0, 0, .04], [.01, -.02, .015]):
            grey = [cv2.resize(seen(0), (160, 120), interpolation=cv2.INTER_AREA)]
            way = RAYS@turned(w).T@(body(*attitude(0))@MOUNT).T
            at = np.stack([np.arctan2(way[:, 1], way[:, 0])*300, np.arcsin(way[:, 2]/np.linalg.norm(way, axis=1))*300], 1) + 512
            grey.append(cv2.resize(cv2.remap(PAPERS[0], *(at[:, k].astype("f").reshape(HIGH, WIDE) for k in (0, 1)), cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP).astype("u1"), (160, 120), interpolation=cv2.INTER_AREA))
            got = turned_by(*grey, cv2.goodFeaturesToTrack(grey[0], 60, .02, 7), FOCAL/2)
            np.testing.assert_allclose(got, w, atol=.003)


if __name__ == "__main__":
    unittest.main()
