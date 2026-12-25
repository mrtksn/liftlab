"""The live map's conductor (live_drone.py) and its requests (live_flight.Flights): a made-up drone says what a real one's Pi does, in the
same datagrams, in the made-up room of test_live_map.py. ../.venv/bin/python -m unittest test_live_drone"""
import json
import struct
import threading
import time
import unittest
from unittest import mock

import cv2
import numpy as np

import live_drone
from live_drone import FC, FC_KEPT, HEAD, PI, PI_KEPT, SENSORS, Brief, Bridge, Eyes, LiveDrone, Word, looks, records, sits
from live_flight import VERSION, Flights
from test_live_map import LENS, Known, camera, flight

AHEAD = camera(0., np.radians(55))
MS = 5_000_000                                              # the Pi's clock as it lifts off [ms]
SHOWS = dict(fc=6, pi=9, roll=1, pitch=2, when=[4, 2], x=3, y=4, z=5, heading=6, range=7, sure=8)
FLOW = dict(n=0, cam="flow")
FRONT = dict(n=1, cam="7", rad=320/LENS.focal, k=LENS.k, turn=AHEAD.ravel().tolist(), at=[0, 0, 0])


def brief(**more):
    return {**dict(room=[.3, .1], shows=SHOWS, cams=[FLOW, FRONT], beam=AHEAD[:, 2].tolist(), hz=5, on=["wifi"], say=2), **more}


def record(kind, ms, shown, s=(), flags=4, program=0, out=2, keep=None):
    """A telemetry record in a batch; keep: the three masks of the values that go (the rest is left out)."""
    values = [*s, *[0.]*(SENSORS - len(s)), *[1100.]*out, *shown]
    head = [1, ms/1000, flags, 0, 0, 0, 0, 0, program, out, len(shown)]
    if keep is None:
        raw = struct.pack(f"<{HEAD + len(values)}f", *head, *values)
    else:
        kept, masks = [], b""
        for n, mask in zip((SENSORS, out, len(shown)), keep):
            kept += [v for k, v in enumerate(values[:n]) if mask >> k & 1]
            values = values[n:]
            masks += struct.pack("<2I", mask & 0xFFFF & (1 << n) - 1, (mask & (1 << n) - 1) >> 16)
        raw = struct.pack(f"<{HEAD}f", *head) + masks + struct.pack(f"<{len(kept)}f", *kept)
    return struct.pack("<BxHI", kind, len(raw), ms) + raw + bytes(-len(raw) % 4)


def batch(*rows):
    return b"b" + bytes([len(rows), 0, 0]) + b"".join(rows)


def said(ms, turn, eye, far=1., sure=1., alone=0., **more):
    """What the drone says at a moment: turn: its axes → its frame, eye: where it is in that."""
    roll, pitch, yaw = np.degrees([np.arctan2(turn[2, 1], turn[2, 2]), np.arcsin(-turn[2, 0]), np.arctan2(turn[1, 0], turn[0, 0])])
    return batch(record(FC, ms, [0, roll, pitch, 9, 2, 0], **more), record(PI, ms, [5, 1, 0, *eye, -yaw, far, sure], s=[ms/1000, alone]))


def picture(ms, grey, cam=1, frame=None, rad=(0., 0.), M=(0,)*4, at=(0,)*3, quality=None, piece=1360):
    """Its pieces, as cam_live.h sends them."""
    h, w = grey.shape
    data = grey.tobytes() if quality is None else cv2.imencode(".jpg", grey, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()
    whole = struct.pack("<2H12f", w, h, 5, 1, 1, *rad, *M, *at) + data
    n = -(-len(whole)//piece)
    return [struct.pack("<4B2I", ord("V"), k, n, cam, ms, ms if frame is None else frame) + whole[k*piece:(k + 1)*piece] for k in range(n)]


class Radio:
    """In place of the bridge: what is said to the drone, and its answers."""
    asks = True

    def __init__(self, url, to):
        self.to, self.said, self.asked, self.needed = to, [], [], None
        self.up, self.page, self.kind, self.why, self.answers = True, 1, "wifi", "", True

    def start(self):
        self.to.on_line()

    def say(self, line):
        self.said.append(line)
        if self.answers and line == "space off":
            self.to.replied("space: navigation off")
        if self.answers and line.startswith("space goal"):
            self.to.replied("space: no goal" if line.endswith("none") else "space: goal taken")

    def needs(self, needs):
        self.needed = needs

    def ask(self, *what):
        self.asked.append(what)

    def close(self):
        self.up = False


def wait(what, secs=5.):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        if what():
            return True
        time.sleep(.005)
    return False


class WordTest(unittest.TestCase):
    def test_what_is_left_out(self):
        """Records with values left out are the whole ones, but for those."""
        shown, s = [.5, -3., 4., 9., 2., 7.], np.arange(1., SENSORS + 1).tolist()
        whole = live_drone.telemetry(FC, next(records(batch(record(FC, 10, shown, s))))[2])
        self.assertEqual((whole[0], whole[2].tolist(), whole[3].tolist()), (4, s, shown))
        keep = [1 << 20 | 5, 0, 0b010110]
        flags, _, s_, shown_ = live_drone.telemetry(FC_KEPT, next(records(batch(record(FC_KEPT, 10, shown, s, keep=keep))))[2])
        np.testing.assert_array_equal(s_, [v if keep[0] >> k & 1 else np.nan for k, v in enumerate(s)])
        np.testing.assert_array_equal(shown_, [v if keep[2] >> k & 1 else np.nan for k, v in enumerate(shown)])
        for raw in (b"", bytes(40), bytes(70), struct.pack("<11f", *[0]*9, 40, 40) + bytes(400), struct.pack("<11f", *[0]*9, np.nan, 1) + bytes(400)):
            self.assertIsNone(live_drone.telemetry(FC, raw))
        self.assertEqual(list(records(b"b\3\0\0" + bytes(5))), [])

    def test_the_needs_are_enough(self):
        """With only what a brief needs left in, it is worked out the same."""
        N = Brief(brief()).needs()["keep"]
        whole, thin = Word(Brief(brief())), Word(Brief(brief()))
        for k in range(20):
            shown, there = [1., 5. + k, -3., 9., 2., 7.], [5, 1, 0, .1*k, 1., 1.2, 10., 1.1, .9]
            for w, kinds, keep in ((whole, (FC, PI), (None, None)), (thin, (FC_KEPT, PI_KEPT), (N[:3], N[3:]))):
                for kind, ms, raw in records(batch(record(kinds[0], 20*k + 9, shown, keep=keep[0]), record(kinds[1], 20*k + 20, there, s=[0, .25], keep=keep[1]))):
                    w.hear(kind, ms, raw)
        np.testing.assert_allclose(whole.rows, thin.rows)
        self.assertEqual(len(whole.rows), 19)                # (the first moment is from before its first place)
        self.assertEqual((whole.alone, thin.alone), (.25, .25))
        # where it is comes at other moments than how it leans: at the latter's it is in between
        row = whole.rows[4]
        self.assertAlmostEqual(row[0], .109)
        np.testing.assert_allclose(row[1:], [np.radians(10), np.radians(-3), np.radians(-10), .1*(4 + 9/20), 1, 1.2, 1], atol=1e-5)
        self.assertAlmostEqual(whole.range(.2), 1.1, 5)
        self.assertIsNone(whole.range(1.))

    def test_when_it_flies_and_whose_word_it_is(self):
        w = Word(Brief(brief(program=4711)))
        def hear(ms, eye, turn=np.eye(3), **more):
            for r in records(said(ms, turn, eye, **more)):
                w.hear(*r)
        hear(0, [0, 0, 0], program=4711)
        self.assertEqual((w.up, w.flights, w.rows), (False, 0, []))
        for k in range(1, 5):
            hear(20*k, [0, 0, .01*k], program=4711)
        self.assertEqual((w.up, w.flights, len(w.rows)), (True, 1, 4))
        hear(70, [0, 0, 9], program=4711)                     # (a late one)
        hear(100, [0, 0, 9], program=4711, flags=6)           # (stopped)
        self.assertEqual((len(w.rows), w.rows[-1][0], w.rows[-1][6]), (4, .08, w.rows[-1][6]))
        hear(120, [0, 0, 9], program=1234)                    # another program: who knows what its values are
        self.assertTrue(w.another())
        self.assertEqual(len(w.rows), 4)
        hear(140, [0, 0, 0], program=4711)
        self.assertFalse(w.up)
        hear(160, [.1, 0, 0], program=4711)
        self.assertEqual((w.up, w.flights), (True, 2))
        w.clear()
        # not levelled yet (its `when`): it doesn't know how it leans
        for r in records(batch(record(FC, 200, [0, 1, 2, 9, 1, 0], program=4711), record(PI, 200, [5, 1, 0, 0, 0, 1, 0, 1, 1]))):
            w.hear(*r)
        self.assertEqual(w.rows, [])
        # its clock began again: another start
        hear(9000, [0, 0, 1], program=4711)
        n = w.flights
        hear(20, [0, 0, 1], program=4711)
        self.assertEqual((w.flights, w.last["pi"]), (n + 1, .02))

    def test_pictures(self):
        E, rng = Eyes(), np.random.default_rng(1)
        grey = cv2.resize(rng.integers(0, 255, (12, 16), "u1"), (160, 120), interpolation=cv2.INTER_CUBIC)
        got = [E.hear(d) for d in picture(40, grey)]
        self.assertEqual([g is None for g in got], [True]*14 + [False])
        np.testing.assert_array_equal(got[-1]["grey"], grey)
        got = [E.hear(d) for d in reversed(picture(80, grey, quality=80))][-1]
        self.assertLess(np.abs(got["grey"].astype(int) - grey).mean(), 6)
        # a piece lost: that one is left; two cameras' pieces beside each other
        a, b, c = picture(1, grey), picture(2, grey), picture(2, 255 - grey, cam=2)
        for d in a[:-1]:
            self.assertIsNone(E.hear(d))
        got = [g for x, y in zip(b, c) for g in (E.hear(x), E.hear(y)) if g]
        self.assertEqual([(g["n"], g["t"]) for g in got], [(1, .002), (2, .002)])
        for bad in (b"V", b"V\0\1\1" + bytes(8), b"V\0\1\1" + bytes(8) + struct.pack("<2H12f", 160, 120, *[0]*12) + b"\xff\xd8nothing", b"V\0\1\1" + bytes(8) + struct.pack("<2H12f", 9, 9, *[0]*12) + bytes(81)):
            self.assertIsNone(E.hear(bad))

    def test_how_a_camera_sits(self):
        """The one that looks down says it itself: the picture's right and up in the drone's forward and left."""
        B, grey = Brief(brief()), np.arange(48*32, dtype="u1").reshape(32, 48)
        p = dict(n=0, t=1., grey=grey, rad=(.01, .01), M=(0, 1.1, -1.1, 0), at=[.01, 0, -.02])        # (its right is the drone's right, its up ahead; the lens is 1.1 of what was said)
        head, seen = sits(p, B)
        np.testing.assert_allclose(np.reshape(head["turn"], (3, 3)), [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], atol=1e-9)
        self.assertAlmostEqual(head["rad"], .011)
        self.assertNotIn("k", head)
        self.assertIs(seen, grey)
        head, seen = sits({**p, "rad": (-.01, .01), "M": (0, 1, 1, 0)}, B)      # (mirrored: it is turned back, and sits as the other)
        np.testing.assert_allclose(np.reshape(head["turn"], (3, 3)), [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], atol=1e-9)
        np.testing.assert_array_equal(seen, grey[:, ::-1])
        head, _ = sits({**p, "n": 1, "rad": (0., 0.)}, B)
        self.assertEqual((head["cam"], head["k"], head["turn"]), ("7", LENS.k, FRONT["turn"]))
        self.assertAlmostEqual(head["rad"], 320/LENS.focal/48)
        self.assertIsNone(sits({**p, "n": 3}, B))

    def test_which_way_they_look(self):
        level, down = camera(0., 0.), camera(0., np.radians(90))
        self.assertEqual(looks([(level, 1.2, None)]), 1)
        self.assertEqual(looks([(down, 1.6, "?")]), 0)
        self.assertEqual(looks([(level, 1.2, None), (camera(np.pi, 0.), 1.2, None)]), 1 | 1 << 8)
        self.assertEqual(looks([(level, 3., 0.)]), 1 | 1 << 1 | 1 << 2 | 1 << 14 | 1 << 15)

    def test_a_brief(self):
        Brief(brief(cams=[], streams=[dict(FRONT, cam="2", url="http://board/")]))
        self.assertIsNone(Brief(brief(shows=None)).shows)
        self.assertIsNone(Brief(brief(shows={**SHOWS, "x": None})).shows)
        for wrong in (None, [], brief(room=[0, 1]), brief(room=None), brief(shows={**SHOWS, "x": 99}), brief(cams=[dict(FRONT, turn=[1]*9)]), brief(cams=[dict(FRONT, n=300)]), brief(beam=[0, 0]),
                      brief(streams=[dict(FRONT, url="file:///etc/hosts")]), brief(cams=[dict(FRONT, n=k + 1) for k in range(13)]), brief(shows={**SHOWS, "when": [1]})):
            with self.assertRaises((ValueError, TypeError), msg=wrong):
                Brief(wrong)


class FlightTest(unittest.TestCase):
    """A flight, conducted: its word and its pictures in, the lines for it out."""
    def setUp(self):
        self.F = Flights()
        self.F.depth = Known()
        self.radio = mock.patch.object(live_drone, "Bridge", Radio)
        self.radio.start()

    def tearDown(self):
        self.F.close()
        self.radio.stop()

    def fly(self, drone, pictures=40, first=0, page=True, each=None, steps=10, sure=1.):
        """The made-up flight as it would come: its word 50 times a second, a picture every .2 s."""
        moments = list(flight(pictures))
        for n, (t, grey, true, prior) in enumerate(moments[first:], first):
            self.F.depth.pose = true
            turn, eye = prior["turn"]@AHEAD.T, prior["eye"]
            ms = MS + round(1000*t)
            drone.hear(said(ms, turn, eye, prior["range"], sure))
            for d in picture(ms, grey):
                drone.hear(d)
            for k in range(1, steps):                         # (the drone goes on: here it waits for the next picture where it is)
                drone.hear(said(ms + 20*k, turn, eye, prior["range"], sure))
            self.assertTrue(wait(lambda: not drone.come and not drone.pics and (drone.at or {}).get("t") == ms/1000, 10), (n, drone.state()))
            if each:
                each(n, drone, true, prior)
        return moments

    def begin(self, **more):
        at = self.F.start(dict(brief=brief(**more), bridge="ws://127.0.0.1:1/lab"))
        self.assertEqual((at["version"], at["drone"], at["flight"]), (VERSION, True, None))
        drone = self.F.drone
        return at["talk"], drone, drone.line

    def in_turn(self, drone):
        """Its depth in turn, not behind: the made-up one needs the place."""
        def begin(was=self.F.begin):
            v = was()
            v.map.close()
            v.map.thread = None
            return v
        drone.begin = begin

    def test_a_flight(self):
        talk, drone, radio = self.begin()
        self.in_turn(drone)
        self.assertEqual(radio.needed, Brief(brief()).needs())
        self.assertEqual(self.F.state()["says"], "silent")
        drone.hear(said(MS - 500, np.eye(3), [0, 0, 0]))      # on the ground
        self.assertTrue(wait(lambda: self.F.state()["says"] == "ready"))
        self.assertEqual((radio.said, radio.asked[0]), ([], (5, 160, 80)))
        seen = []
        def each(n, drone, true, prior):
            seen.append(drone.state())
            if n == 25:
                self.F.goal(dict(talk=talk, at=[.5, .5, 1.]))
        self.fly(drone, each=each)
        self.assertEqual(radio.said[0], "space off")          # before anything of the map
        lines = [x for x in radio.said if x.startswith("space map")]
        self.assertGreater(len({x.split()[3] for x in lines}), 8)
        self.assertGreater(sum(s["says"] == "tracking" for s in seen), 32)
        self.assertTrue(any(x.startswith("space body 0.30 0.10 3 4 5 6 ") for x in radio.said), radio.said[:5])
        last = seen[-1]
        self.assertTrue(last["metres"] and last["up"] and last["flight"])
        self.assertEqual((last["heard"], last["stray"], last["late"]), (["7"], None, 0))
        np.testing.assert_allclose([last["at"][k] for k in "xy"], list(flight(40))[-1][3]["eye"][:2], atol=.01)
        # the goal: on the map as it was given, in the drone's own frame as it is said
        goals = [x for x in radio.said if x.startswith("space goal")]
        self.assertGreater(len(goals), 2)
        yaw, away = last["yaw"], last["away"]
        c, s, x, y = np.cos(yaw), np.sin(yaw), .5 - away[0], .5 - away[1]
        np.testing.assert_allclose([float(v) for v in goals[-1].split()[2:]], [c*x + s*y, c*y - s*x], atol=.03)
        # a page takes the lines it hasn't: all there is, or what is new
        whole = [x for _, x in drone.state(0)["lines"]]
        self.assertEqual([n for n, _ in drone.state(0)["lines"]], sorted(n for n, _ in drone.state(0)["lines"]))
        self.assertEqual(whole[0], "space off")
        self.assertEqual(len([x for x in whole if x.startswith("space map")]), len({x.split()[3] for x in lines}))
        self.assertEqual(drone.state(drone.n)["lines"], [])
        self.assertEqual(self.F.of(last["flight"]).surfaces(0, -1)[:4], b"LMS1")
        # landed, and up again: another map, and no goal from the last
        first = last["flight"]
        drone.hear(said(MS + 60_000, np.eye(3), [0, 0, 0]))
        n = len(radio.said)
        drone.hear(said(MS + 60_100, np.eye(3), [0, 0, .1]))
        self.assertTrue(wait(lambda: self.F.state()["flight"] != first))
        self.assertIsNone(self.F.state()["goal"])
        self.assertTrue(wait(lambda: len(radio.said) > n))
        self.assertEqual(radio.said[n], "space off")
        with self.assertRaisesRegex(ValueError, "know the room"):
            self.F.goal(dict(talk=talk, at=[1, 1, 1]))
        with self.assertRaisesRegex(ValueError, "ended"):
            self.F.of(first)
        self.F.stop(dict(talk=talk))
        self.assertEqual(radio.said[-1], "space off")
        for ask in (lambda: self.F.goal(dict(talk=talk, at=None)), lambda: self.F.say(struct.pack("<I", 2) + b"{}")):
            with self.assertRaisesRegex(ValueError, "ended"):
                ask()
        self.assertEqual(self.F.state(), dict(version=VERSION))

    def test_no_map_before_the_last_is_gone(self):
        """Until the drone says that it has no other map it gets none of this one."""
        talk, drone, radio = self.begin()
        self.in_turn(drone)
        radio.answers = False
        def each(n, drone, true, prior):
            if n == 14:
                self.assertEqual(set(radio.said), {"space off"})
                self.assertGreater(len(radio.said), 1)       # (again and again)
                self.assertNotEqual(drone.state()["says"], "without")
                with mock.patch.object(drone, "lifted", time.monotonic() - 4):
                    self.assertEqual(drone.state()["says"], "without")
                radio.answers = True
        self.fly(drone, 22, each=each)
        n = max(k for k, x in enumerate(radio.said) if x == "space off")
        self.assertFalse([x for x in radio.said[:n] if x != "space off"])
        self.assertGreater(len([x for x in radio.said[n:] if x.startswith("space map")]), 8)
        drone.replied("space: ? space fix X Y Z SURE | space floor X Y Z ...")
        self.assertEqual(self.F.state()["says"], "deaf")

    def test_a_map_that_begins_again(self):
        """Its beginning was wrong: another map, and nothing that was said of the first one holds."""
        talk, drone, radio = self.begin()
        self.in_turn(drone)
        first = []
        def each(n, drone, true, prior):
            T = drone.flight.map.tracker
            if n == 22:
                self.F.goal(dict(talk=talk, at=[.4, .4, 1.]))
                drone.laid = [0, 1, 2, 3]
                first.extend([drone.flight.id, len(radio.said)])
                look = T.look
                def once(*a):
                    T.look = look
                    T.again()
                    return dict(look(*a), restarted=True)
                T.look = once
        self.fly(drone, 24, each=each)
        r, since = drone.state(), radio.said[first[1]:]
        self.assertNotEqual(r["flight"], first[0])
        self.assertEqual((r["goal"], r["laid"], r["says"]), (None, None, "starting"))
        self.assertIn("space off", since)
        after = since[since.index("space off"):]
        self.assertFalse([x for x in after if x.startswith("space goal") and not x.endswith("none")])
        self.assertEqual(r["lines"][0][1], "space off")

    def test_nobody_there(self):
        """The page that gave the goal is gone, or the drone doesn't hear it: it stays where it is. Another page doesn't send it on."""
        talk, drone, radio = self.begin()
        self.in_turn(drone)
        goals = lambda: [x for x in radio.said if x.startswith("space goal")]
        last = lambda: goals()[-1]
        moments = self.fly(drone, 24)
        stands = lambda ms, alone=0.: drone.hear(said(MS + 5000 + ms, moments[-1][3]["turn"]@AHEAD.T, moments[-1][3]["eye"], alone=alone))
        to = lambda at: self.F.goal(dict(talk=talk, at=at))
        to([.4, .4, 1.])
        self.assertRegex(last(), r"goal -?\d")
        # quiet for a moment: nowhere at once, and on when it is back
        n = len(goals())
        radio.page = 0
        drone.on_page()
        self.assertEqual(goals()[n:], ["space goal none"])
        time.sleep(.6)
        self.assertEqual(goals()[n:], ["space goal none"]*2)  # (twice; and it said that it has none: no need to say it again)
        radio.page = 1
        drone.on_page()
        self.assertTrue(wait(lambda: last() != "space goal none"))
        # the page there, but the drone hears nothing of it (its own word)
        stands(0, alone=1.3)
        self.assertTrue(wait(lambda: last() == "space goal none"))
        stands(20)
        self.assertTrue(wait(lambda: last() != "space goal none"))
        # taken back: the page has told the drone itself, and its answer is here first. It is said all the same, for the goal may have been said
        # once more in between; and the page's own light map hears of it too
        n, since = len(goals()), self.F.state()["n"]
        drone.replied("space: no goal")
        to(None)
        self.assertEqual(goals()[n:], ["space goal none"])
        self.assertIn("space goal none", [line for _, line in drone.state(since)["lines"]])
        time.sleep(.6)
        self.assertEqual(goals()[n:], ["space goal none"]*2)
        to([.4, .4, 1.])
        # an answer that got lost: again
        radio.answers = False
        to(None)
        n = len(goals())
        self.assertEqual(last(), "space goal none")
        self.assertTrue(wait(lambda: len(goals()) > n + 1, 2))
        self.assertEqual(set(goals()[n:]), {"space goal none"})
        radio.answers = True
        # another page: that goal is over for good
        to([.4, .4, 1.])
        radio.page = 2
        drone.on_page()
        self.assertEqual(last(), "space goal none")
        self.assertIsNone(self.F.state()["goal"])
        radio.page = 1
        drone.on_page()
        time.sleep(.6)
        self.assertEqual(last(), "space goal none")
        # the same page away for long
        to([.4, .4, 1.])
        with mock.patch.object(live_drone, "DROP", .3):
            radio.page = 0
            drone.on_page()
            self.assertTrue(wait(lambda: self.F.state()["goal"] is None))
        # the line itself lost
        radio.page = 1
        to([.4, .4, 1.])
        radio.up, radio.page = False, 0
        self.assertTrue(wait(lambda: self.F.state()["goal"] is None))
        self.assertEqual(self.F.state()["says"], "away")
        # and back: the drone may still have that goal, for nobody could tell it. First of all it hears that there is none
        time.sleep(.6)
        n = len(goals())
        radio.up, radio.page = True, 2
        drone.on_line()
        self.assertTrue(wait(lambda: len(goals()) > n))
        self.assertEqual(goals()[n:], ["space goal none"])

    def test_a_page_s_drone(self):
        """The simulated one: what it says comes with requests, its lines go with the answers. With two cameras, one looking down."""
        at = self.F.start(dict(brief=brief(cams=[dict(n=0, cam="flow", k=None), dict(FRONT, n=100, k=LENS.k)])))
        drone = self.F.drone
        self.in_turn(drone)
        since, lines, down = 0, [], camera(0., np.radians(90))
        def say(*datagrams, **more):
            nonlocal since
            text = json.dumps(dict(talk=at["talk"], since=since, **more)).encode()
            r = self.F.say(struct.pack("<I", len(text)) + text + b"".join(struct.pack("<I", len(d)) + d for d in datagrams))
            since = r["n"]
            r["lines"] = [x for _, x in r["lines"]]
            lines.extend(r["lines"])
            return r
        for n, (t, grey, true, prior) in enumerate(flight(30)):
            self.F.depth.pose = true
            ms, turn = MS + round(1000*t), prior["turn"]@AHEAD.T
            say(said(ms, turn, prior["eye"], prior["range"]), *picture(ms, grey, 100, piece=1 << 20))
            wait(lambda: (drone.at or {}).get("t") == ms/1000, 10)
        r = say()
        self.assertEqual((r["says"], r["drone"], r["heard"]), ("tracking", False, ["7"]))
        self.assertEqual(lines[0], "space off")
        self.assertGreater(len([x for x in lines if x.startswith("space map")]), 8)
        self.assertRegex([x for x in lines if x.startswith("space body")][-1], r"^space body 0.30 0.10 3 4 5 6 \d+$")
        self.F.goal(dict(talk=at["talk"], at=[.4, .4, 1]))
        self.assertRegex(say()["lines"][-1], "space goal [-.0-9]+ [-.0-9]+$")
        self.F.goal(dict(talk=at["talk"], at=None))
        self.assertEqual(say()["lines"], ["space goal none"])
        self.assertEqual(say()["lines"], [])
        # where the page shows this flight's map, for the next page; another flight's is not taken
        flight_ = say()["flight"]
        self.assertEqual((say(laid=[flight_, .1, 1, 2, 3])["laid"], say(laid=["x", 0, 0, 0, 0])["laid"]), ([.1, 1, 2, 3],)*2)
        # the design changed: another size is said at once; and it flies on
        say(brief=brief(room=[.4, .2], cams=[dict(FRONT, n=100, cam="9")]))
        self.assertTrue(wait(lambda: any(x.startswith("space body 0.40 0.20") for x in say()["lines"])))
        self.assertEqual((say()["flight"], drone.brief.cams[100]["cam"]), (flight_, "9"))
        with self.assertRaises(ValueError):
            say(brief=dict(room=[0]))

    def test_only_a_stream(self):
        """No picture comes over the drone's own link: its only camera streams by itself. A moment is looked at as often as pictures are wanted."""
        url = "http://127.0.0.1:9/"
        stream = dict(FRONT, cam="2", url=url, turn=camera(0., 0.).ravel().tolist())
        del stream["n"]
        talk, drone, radio = self.begin(cams=[], streams=[stream], on=[], hz=10)
        heads = []
        def see(head, grey):
            heads.append((head, grey))
            return dict(state="waiting", matched=0, again=False, lines=[], cams={}, metres=False, votes=0, age=0)
        for k in range(60):
            drone.hear(said(MS + 20*k, np.eye(3), [0, 0, 1]))
            if drone.flight:
                drone.flight.see = see
            time.sleep(.01)
        self.assertGreater(len(heads), 3)
        self.assertLess(len(heads), 9)                        # (0.6 s, 10 a second)
        self.assertEqual({(tuple(h["pictures"]), h["streams"][0]["url"], g) for h, g in heads}, {((), url, b"")})
        self.assertEqual((drone.look, radio.asked), (1, []))   # (it looks ahead; and nobody asks the Pi for pictures)
        ts = [h["t"] for h, _ in heads]
        self.assertEqual(ts, sorted(set(ts)))

    def test_whose_turn(self):
        """The connected drone's flight isn't ended by a page that simulates; what isn't a drone's word is refused."""
        talk, drone, radio = self.begin()
        with self.assertRaises(ValueError):
            self.F.start(dict(brief=dict(room=[0, 0]), bridge="ws://127.0.0.1:1/lab"))
        self.assertIs(self.F.drone, drone)                    # (a brief that is none ends nothing)
        for d in (said(MS, np.eye(3), [0, 0, 1]), said(MS + 20, np.eye(3), [0, 0, 1])):
            drone.hear(d)
        self.assertTrue(wait(lambda: self.F.state()["up"]))
        with self.assertRaisesRegex(ValueError, "connected drone"):
            self.F.start(dict(brief=brief()))
        text = json.dumps(dict(talk=talk)).encode()
        word = lambda *ds: struct.pack("<I", len(text)) + text + b"".join(struct.pack("<I", len(d)) + d for d in ds)
        grey = np.zeros((120, 160), "u1")
        self.F.say(word(*picture(MS, grey, 100)))             # (a camera that the page makes for it)
        for raw in (b"", b"ab", struct.pack("<I", 9999) + b"{}", word(said(MS, np.eye(3), [0, 0, 2])), word(*picture(MS, grey, 1)), word(b"V")[:-1], word(b"abc")):
            with self.assertRaises(ValueError):
                self.F.say(raw)
        for d in (b"b\x05\0\0", b"b\1\0\0" + bytes(8), b"i\1\0\0" + bytes(16), b"Vxxx", bytes(40)):    # (whatever comes, it goes on)
            drone.hear(d)
        drone.hear(said(MS + 40, np.eye(3), [0, 0, 1]))
        self.assertTrue(wait(lambda: drone.word.last.get("pi") == (MS + 40)/1000))
        self.assertEqual(drone.wrong, "")

    def test_it_ends_when_nobody_is_left(self):
        talk, drone, radio = self.begin()
        drone.hear(said(MS, np.eye(3), [0, 0, 0]))
        self.assertTrue(wait(lambda: drone.word.last))
        with mock.patch.object(live_drone, "OVER", .3):
            time.sleep(.5)
            self.assertIs(self.F.drone, drone)                # (its page is there)
            radio.page = 0
            self.assertTrue(wait(lambda: self.F.drone is None))
        self.assertFalse(radio.up)


class BridgeTest(unittest.TestCase):
    """The line itself, against the real bridge (runner/ground/wifi_bridge.py) and a stand-in for dfb_pi."""
    def test_the_line(self):
        import os, socket, sys
        sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", p) for p in ("runner/ground", "tools")]
        import wifi_bridge
        from test_wifi_bridge import send, ws_connect
        def udp():
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(("127.0.0.1", 0))
            s.settimeout(3)
            return s
        lab, cmd, heard = udp(), udp(), []
        class To:
            lines = pages = 0
            replies = []
            def hear(self, d, now): heard.append(d)
            def on_line(self): self.lines += 1
            def on_page(self): self.pages += 1
            def replied(self, text): self.replies.append(text)
        say = dict(log=lambda *a: None, lab_port=lab.getsockname()[1], command_port=cmd.getsockname()[1])
        B = wifi_bridge.Bridge("127.0.0.1", 0, **say)
        to, port = To(), B.port
        line = Bridge(f"ws://127.0.0.1:{port}/lab", to)
        for wrong in ("ws://example.com:1/lab", "http://127.0.0.1:1", "ws://127.0.0.1", "x"):
            with self.assertRaises(ValueError):
                Bridge(wrong, to)
        line.start()
        threading.Thread(target=B.serve_forever, daemon=True).start()
        try:
            self.assertTrue(wait(lambda: line.up))
            self.assertEqual((to.lines, line.page, line.kind, line.why), (1, 0, "wifi", ""))
            line.needs(Brief(brief()).needs())
            self.assertEqual(lab.recvfrom(4096)[0], b"h\1\0\1")    # (no page: everything comes)
            P, _ = ws_connect(port, "http://localhost:1", "/lab")
            self.assertTrue(wait(lambda: line.page == 1))
            hello = b"h\2\5\0" + struct.pack("<6I", 1, 1, 1, 1, 1, 1)
            send(P, 2, hello)
            while True:
                d, at = lab.recvfrom(4096)
                if d[1] == 2:
                    break
            N = Brief(brief()).needs()
            self.assertEqual(d, b"h\2\x0a\0" + struct.pack("<6I", *[1 | k for k in N["keep"]]))
            line.say("space map 15 1 0 0 " + "A"*400)
            d, back = cmd.recvfrom(4096)
            self.assertEqual(d, b"space map 15 1 0 0 " + b"A"*400 + b"\n")
            cmd.sendto(b"space: navigation off\n", back)
            self.assertTrue(wait(lambda: to.replies == ["space: navigation off"]))
            line.ask(4, 160, 80)
            self.assertEqual(lab.recvfrom(4096)[0], b"v\4\xa0\0\1\x50")
            for n in (5, 125, 126, 1400):
                lab.sendto(b"b" + bytes(n - 1), at)
            self.assertTrue(wait(lambda: [len(d) for d in heard] == [5, 125, 126, 1400]))
            P.close()
            self.assertTrue(wait(lambda: line.page == 0 and to.pages == 2))
            # the bridge started again: found again
            B.close()
            self.assertTrue(wait(lambda: not line.up))
            self.assertTrue(line.why)
            time.sleep(.2)
            B = wifi_bridge.Bridge("127.0.0.1", port, **say)
            threading.Thread(target=B.serve_forever, daemon=True).start()
            self.assertTrue(wait(lambda: line.up and to.lines == 2))
        finally:
            line.close()
            B.close()
            for s in (lab, cmd):
                s.close()


if __name__ == "__main__":
    unittest.main()
