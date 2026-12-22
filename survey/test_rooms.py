"""The rooms: what each walk's card and panel say, its notes, and the actions behind them (rooms.py, server.py)."""
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest import mock

import cv2
import numpy as np

import operators
import rooms
import server
from node_params import defaults
from server import HERE, Survey, list_presets
import test_follow

INDEX = "features-" + "0"*32 + ".npz"
LEVEL = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]


def make_walk(root, name="20261122-100049-aaaaa", photos=20, **model):
    """A recorded walk of 10 photos a second along x, with a map when any of its fields are given."""
    run = Path(root)/name
    (run/"frames").mkdir(parents=True)
    rng = np.random.default_rng(3)
    names = [f"{i:07}.jpg" for i in range(photos)]
    for i, frame in enumerate(names):                                   # (photo 12 is the sharpest)
        image = np.full((120, 160, 3), 128, np.uint8) if i != 12 else rng.integers(0, 255, (120, 160, 3), np.uint8)
        cv2.imwrite(str(run/"frames"/frame), image)
    (run/"timestamps.csv").write_text("frame,pi_camera_relative_us\n" +
                                      "".join(f"{f},{100_000*i}\n" for i, f in enumerate(names)))
    if model:
        write_map(run, **model)
    return run


def write_map(run, mapped=15, **fields):
    turn = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
    rng = np.random.default_rng(4)
    model = dict(format="liftlab-room-survey-v1", run=run.name, units="relative", gravity_aligned=False, level_status=None,
                 feature_index=INDEX, params=defaults(operators.CAMERA_MAP_PARAMS), streams=list(operators.STREAMS), registered_views=mapped,
                 poses=[dict(frame=f"{i:07}.jpg", xyz=[.1*i, 0, 1], rotation=turn, forward=[0, 1, 0]) for i in range(mapped)],
                 points=[[*p, 90, 120, 150] for p in rng.uniform((-1, 1, 0), (3, 3, 2), (120, 3)).round(3).tolist()], landmark_views={"0": ["0000000.jpg"]})
    (run/"survey.json").write_text(json.dumps({**model, **fields}))


SURFACES = dict(method="camera-ray-seeds-v1", units="m", growth_distance_m=.2, status="ready",
                patches=[dict(landmarks=[0, 1, 2], vertices=[[0, 2, 0], [2, 2, 0], [2, 2, 2]]),
                         dict(landmarks=[0, 2, 3], vertices=[[0, 2, 0], [2, 2, 2], [0, 2, 2]])])


class RoomTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.survey = Survey(Path(folder.name), "unused")
        self.root = self.survey.root

    def room(self, name="20261122-100049-aaaaa"):
        return next(r for r in self.survey.rooms.list(list_presets(HERE/"presets")) if r["id"] == name)

    def result(self, label):
        return next(r for r in self.room()["results"] if r["label"] == label)

    def build(self, label):
        self.survey.action("build-result", {"name": self.room()["id"], "preset": self.result(label)["preset"]})
        for _ in range(100):
            if not self.room()["building"]:
                return
            time.sleep(.05)
        self.fail("Still building")

    def test_the_next_step_follows_what_the_room_has(self):
        run = make_walk(self.root)
        room = self.room()
        self.assertEqual((room["seconds"], room["photos"], room["map"], room["started"]), (1.9, 20, False, "2026-11-22T10:00:49"))
        self.assertEqual(room["next"], {"id": "map"})
        self.assertEqual([r["label"] for r in room["results"]], ["Points", "Surfaces", "Photoreal", "Mesh", "Free space"])

        write_map(run)
        room = self.room()
        self.assertEqual((room["mapped"], room["metres"], room["level"], room["next"]), (.75, False, None, {"id": "size"}))
        write_map(run, units="m")
        self.assertEqual(self.room()["next"], {"id": "level"})
        write_map(run, units="m", gravity_aligned=True, up_fit=dict(uncertainty_deg=.5))
        room = self.room()
        self.assertEqual(room["level"], dict(by="sensors", deg=.5))
        self.assertEqual((room["next"]["id"], room["next"]["label"]), ("result", "Surfaces"))
        write_map(run, units="m", gravity_aligned=True, surfaces=SURFACES)
        self.assertEqual(self.result("Surfaces")["state"], "ready")
        self.assertEqual(self.room()["next"], {"id": "world"})
        self.survey.action("world-sent", {"name": run.name})
        self.assertIsNone(self.room()["next"])
        write_map(run, units="m", gravity_aligned=True, surfaces=SURFACES, feature_index=INDEX.replace("0", "1"))
        self.assertEqual(self.room()["next"], {"id": "world"})              # (another map: its world is not in LiftLab)

    def test_a_result_says_what_it_needs(self):
        make_walk(self.root, units="relative")
        self.assertEqual(self.result("Points")["state"], "ready")
        surfaces = self.result("Surfaces")
        self.assertEqual((surfaces["state"], surfaces["needs"]["id"], surfaces["downloads"]), ("needs", "size", []))
        with self.assertRaisesRegex(ValueError, "size"):
            self.survey.action("build-result", {"name": "20261122-100049-aaaaa", "preset": surfaces["preset"]})
        with self.assertRaisesRegex(ValueError, "Unknown result"):
            self.survey.action("build-result", {"name": "20261122-100049-aaaaa", "preset": "Empty pipeline"})

    def test_a_result_is_built_without_a_page(self):
        run = make_walk(self.root, units="m", gravity_aligned=True)
        built = []
        def rebuild(run, model, *settings):
            built.append(run.name)
            write_map(run, units="m", gravity_aligned=True, surfaces=SURFACES)
            self.survey.finish_build()
        self.survey.rebuild_surfaces = rebuild
        self.assertEqual(self.result("Surfaces")["state"], "build")
        self.build("Surfaces")
        self.assertEqual(built, [run.name])
        self.assertEqual((self.room()["building"], self.room()["failed"], self.result("Surfaces")["state"]), (None, None, "ready"))

    def test_a_failed_build_says_why(self):
        make_walk(self.root, units="m", gravity_aligned=True, landmark_views={})
        self.build("Surfaces")
        room = self.room()
        self.assertIsNone(room["building"])
        self.assertIn("landmark tracks", room["failed"])
        self.assertEqual(self.result("Surfaces")["state"], "build")         # (it can be tried again)

    def test_only_a_live_map_still_needs_the_full_one(self):
        make_walk(self.root, units="m", live=True)
        room = self.room()
        self.assertTrue(room["partial"])
        self.assertEqual(room["next"], {"id": "map"})
        self.assertNotEqual(self.result("Points")["state"], "ready")

    def test_a_marked_distance_or_level_start_that_was_not_used_is_said(self):
        run = make_walk(self.root, level_status="IMU detected rotation during level start")
        self.assertEqual(self.room()["unused"], {"start": "it was turning"})
        (run/"reference.json").write_text(json.dumps(dict(A="0000002.jpg", B="0000018.jpg", metres=1.5)))
        self.assertEqual(self.room()["unused"], {"size": 1.5, "start": "it was turning"})       # (15 of the 20 are mapped)
        write_map(run, units="m", level_status="Level start")
        room = self.room()
        self.assertEqual((room["unused"], room["level"]), ({}, {"by": "start"}))

    def test_names_and_levels(self):
        run = make_walk(self.root, units="m")
        self.survey.action("rename", {"name": run.name, "title": "  Küche  "})
        self.assertEqual(self.room()["name"], "Küche")
        for bad in (None, 4, "x"*61):
            with self.assertRaises(ValueError):
                self.survey.action("rename", {"name": run.name, "title": bad})
        self.survey.action("level", {"name": run.name, "rotation": LEVEL})
        room = self.room()
        self.assertEqual((room["level"], room["name"]), ({"by": "hand"}, "Küche"))
        self.assertEqual(rooms.notes(run)["level"], {INDEX: LEVEL})
        mirror, stretched = [[1, 0, 0], [0, 1, 0], [0, 0, -1]], [[2, 0, 0], [0, 1, 0], [0, 0, 1]]
        for bad in ("up", [[1, 0], [0, 1]], mirror, stretched, [[math.nan, 0, 0], [0, 1, 0], [0, 0, 1]], [[True, 0, 0], [0, 1, 0], [0, 0, 1]]):
            with self.assertRaises(ValueError, msg=bad):
                self.survey.action("level", {"name": run.name, "rotation": bad})
        self.survey.action("level", {"name": run.name, "rotation": None})
        self.survey.action("rename", {"name": run.name, "title": ""})
        self.assertEqual((self.room()["level"], self.room()["name"]), (None, None))

    def test_trash_and_undo(self):
        run = make_walk(self.root, units="m")
        self.survey.action("rename", {"name": run.name, "title": "Hall"})
        trashed = self.survey.action("delete", {"name": run.name})["trashed"]
        self.assertEqual(self.survey.rooms.list([]), [])
        self.assertTrue((self.root/".trash"/trashed/"survey.json").is_file())
        for bad in ("", "../" + run.name, run.name, "nothing-00000000"):
            with self.assertRaises(ValueError):
                self.survey.action("restore", {"trashed": bad})
        self.survey.action("restore", {"trashed": trashed})
        self.assertEqual((self.room()["name"], self.room()["map"]), ("Hall", True))
        with self.assertRaises(ValueError):
            self.survey.action("restore", {"trashed": trashed})

    def test_a_broken_walk_does_not_hide_the_others(self):
        make_walk(self.root, units="m")
        broken = make_walk(self.root, "20261123-090000-bbbbb")
        (broken/"survey.json").write_text("{")
        self.assertIn("broken", self.room(broken.name))
        self.assertEqual(self.room()["next"], {"id": "level"})

    def test_the_photo_is_a_sharp_mapped_one(self):
        run = make_walk(self.root, units="m")
        self.assertEqual(rooms.photo(run, self.survey.model(run)).name, "0000012.jpg")
        self.assertIsNotNone(rooms.photo(run))
        self.assertIsNone(rooms.photo(self.root/"nowhere"))

    def test_progress(self):
        self.assertEqual(rooms.fraction("Placing views · 43/160"), 43/160)
        self.assertEqual(rooms.fraction("Placing views · 170/160"), 1)
        for text in ("Starting", "0/0"):
            self.assertIsNone(rooms.fraction(text))


class RecordingTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.survey, self.scheduled = Survey(Path(folder.name), "unused"), []
        self.schedule, self.survey.schedule = self.survey.schedule, lambda *settings: self.scheduled.append(self.survey.run.name)
        self.addCleanup(lambda: self.survey.log and self.survey.stop())
        self.stamp = 5_000_000

    def picture(self, count=1):
        for _ in range(count):
            self.stamp += 250_000
            self.survey.latest = test_follow.picture(test_follow.KITCHEN, (self.stamp - 5_000_000)//10_000)
            self.survey.stamp, self.survey.arrival = self.stamp, time.monotonic()
            if self.survey.log:
                self.survey.save_frame(self.survey.latest, self.stamp)
                self.survey.follow_event.set()

    def test_a_recording_from_start_to_finish(self):
        survey = self.survey
        with self.assertRaisesRegex(ValueError, "fresh"):
            survey.action("start", {})
        old = make_walk(survey.root)
        self.picture()
        survey.action("start", {"level": {"pitch": 30, "roll": 0}})
        run = survey.run
        self.picture(5)
        self.assertEqual(json.loads((run/"level-start.json").read_text()), {"pitch": 30, "roll": 0})
        for _ in range(100):
            if survey.state()["following"]["state"] == "following" and survey.state()["following"]["matches"]:
                break
            self.picture()
            time.sleep(.05)
        state = survey.state()
        self.assertTrue(state["recording"])
        self.assertEqual(state["following"]["state"], "following")
        self.assertGreater(state["following"]["matches"], 0)
        self.assertGreaterEqual(state["seconds"], 1)
        room = next(r for r in survey.rooms.list([]) if r["id"] == run.name)
        self.assertTrue(room["recording"])
        for action in ("load", "delete"):
            with self.assertRaises(ValueError):
                survey.action(action, {"name": old.name if action == "load" else run.name})
        survey.action("stop", {})
        self.assertEqual((survey.state()["recording"], survey.state()["seconds"], self.scheduled[-1]), (False, 0, run.name))

    def test_a_distance_is_marked_one_end_at_a_time(self):
        survey = self.survey
        with self.assertRaises(ValueError):
            survey.action("A", {})
        self.picture()
        survey.action("start", {})
        self.picture()
        for early in ("B", "metres"):
            with self.assertRaisesRegex(ValueError, "both ends"):
                survey.action(early, {"metres": 2})
        survey.action("A", {})
        with self.assertRaisesRegex(ValueError, "other end"):
            survey.action("B", {})
        self.picture(3)
        survey.action("B", {})
        survey.arrival -= 10                                                # (the metres can come later, without a picture)
        for bad in (0, -1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                survey.action("metres", {"metres": bad})
        survey.action("metres", {"metres": 1.5})
        self.assertEqual(rooms.marks(survey.run), {"A": "0000000.jpg", "B": "0000003.jpg", "metres": 1.5})
        survey.action("cancel-marks", {})
        self.assertEqual((survey.refs, rooms.marks(survey.run)), ({}, {}))

    def test_a_live_map_is_marked_and_never_replaces_the_finished_one(self):
        survey = self.survey
        self.picture()
        survey.action("start", {})
        self.picture(3)
        run = survey.run
        write_map(run)
        found = json.loads((run/"survey.json").read_text())
        (run/"survey.json").unlink()
        with mock.patch.object(server, "build", lambda *a, **k: json.loads(json.dumps(found))):
            survey.map(run, [], {})
            self.assertTrue(survey.model(run)["live"])
            survey.stop()
            write_map(run, units="m")
            survey.map(run, [], {})                                         # (one that was still at work when the walk ended)
        self.assertEqual((survey.model(run)["units"], survey.model(run).get("live")), ("m", None))


if __name__ == "__main__":
    unittest.main()
