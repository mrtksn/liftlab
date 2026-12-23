"""A room's surfaces (room_surfaces.py) on a made-up room, whose walls, floor and crate are known exactly."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import numpy as np

import room_surfaces as rs
from ai_surfaces import F, W
from node_params import validate

ROOM, CRATE = np.array([4., 3., 2.6]), (np.array([2.9, 1.9, 0]), np.array([4., 3., .7]))   # [m] a corner at 0, Z up
MAP = 2.                                                                                    # metres in one map unit


def turned(axis, deg):
    x, y, z = np.asarray(axis, float)/np.linalg.norm(axis)
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s*k + (1 - c)*k@k


TILT = turned([1, .4, .2], 14)                                                              # level → the map's own frame


def seen_from(eye, turn, shape=(60, 96)):
    """Depth and colour of the room in a camera at `eye` (level, metres), analytically."""
    h, w = shape
    v, u = np.mgrid[:h, :w] + .5
    rays = np.stack([(u - w/2)/(F*w/W), (v - h/2)/(F*w/W), np.ones(shape)], -1)@turn.T
    with np.errstate(divide="ignore", invalid="ignore"):
        depth = np.where(rays > 0, (ROOM - eye)/rays, -eye/rays).min(-1)                    # (along the ray, depth 1 a step)
        near, far = (CRATE[0] - eye)/rays, (CRATE[1] - eye)/rays
        enter, leave = np.minimum(near, far).max(-1), np.maximum(near, far).min(-1)
    crate = (enter < leave) & (enter > 0) & (enter < depth)
    rgb = np.where(crate[..., None], [200, 40, 40], [90, 120, 150]).astype("u1")
    return np.where(crate, enter, depth).astype("f"), rgb


def walk(count=60):
    """Photos all round from a small loop at 1.2 m, every other one looking at the floor near by: none looks up."""
    views = []
    for i in range(count):
        a = 2*np.pi*i/count
        eye = np.array([1.7 + .45*np.cos(a), 1.3 + .35*np.sin(a), 1.2])
        ahead = np.array([np.cos(3*a), np.sin(3*a), -1.6 if i % 2 else -.4])
        ahead /= np.linalg.norm(ahead)
        right = np.cross(ahead, [0, 0, 1])
        right /= np.linalg.norm(right)
        turn = np.stack([right, np.cross(ahead, right), ahead], 1)
        depth, rgb = seen_from(eye, turn)
        views.append(dict(frame=f"{i:07}.jpg", eye=TILT@eye/MAP, turn=TILT@turn, depth=depth/MAP, own=True, rgb=rgb))
    return views


def make(**settings):
    params = validate(rs.PARAMS, dict(dict(cell_cm=7, triangles=9000), **settings))
    with mock.patch.object(rs, "rough_size", lambda *a: MAP), mock.patch("gaussian_mesh.range_evidence", lambda *a: ({}, [])):
        return rs.make(None, dict(units="relative", poses=[]), walk(), params)


def crossings(vertices, faces, start, along):
    """Distances at which a ray goes through the shell."""
    a, b, c = (vertices[faces[:, k]].astype(float) for k in range(3))
    e, f = b - a, c - a
    h = np.cross(along, f)
    with np.errstate(divide="ignore", invalid="ignore"):
        k = 1/(e*h).sum(1)
        s = start - a
        u, q = k*(s*h).sum(1), np.cross(s, e)
        v, t = k*(q@along), k*(f*q).sum(1)
    return np.sort(t[(u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)])


class ShellTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vertices, cls.faces, cls.colours, cls.report = make()
        cls.metres = cls.vertices@TILT*MAP                                                  # back in the room's own frame

    def free(self, *point, vertices=None, faces=None):
        along = np.array([.62, .37, .69])
        return len(crossings(self.metres if vertices is None else vertices, self.faces if faces is None else faces,
                             np.array(point, float), along/np.linalg.norm(along))) % 2 == 1

    def test_the_shell_is_closed_and_faces_the_room(self):
        self.assertTrue(self.report["closed"])
        self.assertTrue(rs.watertight(self.vertices, self.faces))
        self.assertLessEqual(len(self.faces), 9000)
        a, b, c = (self.metres[self.faces[:, k]] for k in range(3))
        volume = -(np.cross(a, b)*c).sum()/6                                                # (inward faces: below 0 as it is)
        self.assertGreater(volume, .6*np.prod(ROOM))
        self.assertLess(volume, 1.05*np.prod(ROOM))

    def test_it_stays_closed_however_much_it_is_simplified(self):
        for triangles in (6000, 2500, 1000):
            vertices, faces, _, report = make(triangles=triangles)
            self.assertTrue(report["closed"], triangles)
            self.assertLessEqual(len(faces), triangles)
            for where, free in (((1.7, 1.3, 1.2), True), ((3.5, 2.5, .3), False), ((4.2, 1.5, 1), False)):
                self.assertEqual(self.free(*where, vertices=vertices@TILT*MAP, faces=faces), free, (triangles, where))

    def test_corners_that_nearly_meet_and_folded_triangles_dont_open_it(self):
        def box(x, y):                                                                      # (12 triangles, 1 cell wide)
            corners = np.array([[x + (i & 1), y + (i >> 1 & 1), i >> 2 & 1] for i in range(8)], float)
            return corners, np.array([[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4],
                                      [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]])
        (a, f), (b, g) = box(0, 0), box(1.002, 1.002)                                       # they nearly share an edge
        fold = np.array([[0, 1, 7], [7, 1, 0]])                                             # (a triangle and its back)
        self.assertFalse(rs.watertight(a, np.concatenate([f, fold])))
        vertices, faces = rs.tidy(np.concatenate([a, b]), np.concatenate([f, g + 8, fold]))
        self.assertEqual((len(vertices), len(faces)), (14, 24))                             # the edge is one, the fold is gone
        self.assertTrue(rs.watertight(vertices, faces))
        self.assertFalse(rs.watertight(vertices, faces[1:]))                                # a hole is a hole

    def test_it_says_so_rather_than_hand_over_an_open_shell(self):
        with mock.patch.object(rs, "watertight", lambda *a: False), self.assertRaisesRegex(ValueError, "don't come out closed"):
            make()

    def test_free_is_the_room_and_solid_is_the_rest(self):
        for where in ((1.7, 1.3, 1.2), (.4, .4, .5), (3.6, .4, 1), (.4, 2.6, 1), (3.4, 2.4, 1.1)):
            self.assertTrue(self.free(*where), where)
        for where in ((3.5, 2.5, .3), (4.12, 1.5, 1), (-.12, 1.5, 1), (2, -.12, 1), (2, 3.12, 1), (1.7, 1.3, -.1)):
            self.assertFalse(self.free(*where), where)

    def test_the_walls_the_floor_and_the_crate_are_where_they_are(self):
        middle = np.array([1.7, 1.3, 1.])
        for along, distance in (((1, 0, 0), 2.3), ((-1, 0, 0), 1.7), ((0, 1, 0), 1.7), ((0, -1, 0), 1.3), ((0, 0, -1), 1.)):
            self.assertAlmostEqual(crossings(self.metres, self.faces, middle, np.array(along, float))[0], distance, delta=.05, msg=along)
        self.assertAlmostEqual(crossings(self.metres, self.faces, np.array([3.5, 2.4, 1.2]), np.array([0, 0, -1.]))[0], .5, delta=.05)

    def test_over_the_walk_it_is_open_up_to_the_room_height(self):
        self.assertTrue(self.free(1.7, 1.3, 2.2))
        self.assertFalse(self.free(1.7, 1.3, 2.62))
        vertices, faces, _, report = make(unseen="solid")
        self.assertTrue(report["closed"])
        self.assertTrue(self.free(1.7, 1.3, 1.2, vertices=vertices@TILT*MAP, faces=faces))
        self.assertFalse(self.free(1.7, 1.3, 2.3, vertices=vertices@TILT*MAP, faces=faces))

    def test_the_floor_levels_the_map_and_is_flat(self):
        level = np.array(self.report["level"])
        self.assertLess(np.degrees(np.arccos(min(1, (level@TILT)[2, 2]))), 1.)
        flat, (x, y, z) = self.vertices@level.T*MAP, level@self.report["start"]*MAP
        drops = [crossings(flat, self.faces, np.array([x + dx, y + dy, z + 1]), np.array([0, 0, -1.]))[0]
                 for dx in (-.4, .01, .4) for dy in (-.4, .02, .4)]
        np.testing.assert_allclose(drops, 1, atol=.004)

    def test_a_drone_takes_off_from_the_clearest_part_of_the_floor(self):
        x, y, z = TILT.T@self.report["start"]*MAP
        self.assertAlmostEqual(z, 0, delta=.04)
        self.assertGreater(min(x, ROOM[0] - x, y, ROOM[1] - y), 1.05)
        self.assertGreater(np.hypot(max(0, CRATE[0][0] - x), max(0, CRATE[0][1] - y)), .9)

    def test_what_photos_saw_comes_first_in_its_colours(self):
        seen = self.report["seen"]
        self.assertTrue(0 < seen < len(self.faces))
        middles = self.metres[self.faces].mean(1)
        self.assertLess(middles[:seen, 2].max(), 2.5)                                       # (nobody saw the ceiling)
        crate = (middles[:seen] > CRATE[0] + [.2, .2, .6]).all(1) & (middles[:seen, 2] < .8)
        red, _, blue = self.colours[self.faces[:seen][crate]].reshape(-1, 3).mean(0)
        self.assertGreater(red, blue + 60)

    def test_open_leaves_only_what_was_seen(self):
        vertices, faces, _, report = make(unseen="open")
        self.assertFalse(report["closed"])
        self.assertEqual(report["seen"], len(faces))
        self.assertLess((vertices@TILT*MAP)[:, 2].max(), 2.5)


class PartTests(unittest.TestCase):
    def test_a_bent_depth_is_laid_onto_the_landmarks(self):
        rng = np.random.default_rng(1)
        true, _ = seen_from(np.array([1.7, 1.3, 1.2]), np.array([[0, 0, 1.], [-1, 0, 0], [0, -1, 0]]), (120, 192))
        v, u = np.mgrid[:120, :192]
        raw = 700/true*(1 + .12*np.sin(u/60) + .08*np.cos(v/45)) + 40                       # (relative inverse depth, bent)
        at = rng.integers((4, 4), (116, 188), (300, 2))
        z = true[at[:, 0], at[:, 1]]*np.exp(rng.normal(0, .005, 300))
        focal = F*192/W
        landmarks = np.stack([(at[:, 1] + .5 - 96)/focal*z, (at[:, 0] + .5 - 60)/focal*z, z], 1)
        before, after = rs.fit_depth(raw, landmarks, True, hold=5)
        self.assertLess(np.median(after), .02)
        self.assertLess(np.mean(after), .5*np.mean(before))                                 # (the line alone holds for most, not for all)
        wrong = landmarks.copy()
        wrong[::8] *= rng.uniform(.2, 5, (len(wrong[::8]), 1))                              # (some landmarks are anywhere)
        self.assertLess(np.median(np.abs(rs.fit_depth(raw, wrong, True)[60, 20:-20]/true[60, 20:-20] - 1)), .03)
        depth = rs.fit_depth(raw, landmarks, True)
        good = depth > 0
        self.assertGreater(good.mean(), .8)
        self.assertLess(np.median(np.abs(depth[good]/true[good] - 1)), .02)
        self.assertIsNone(rs.fit_depth(raw, landmarks[:20], True))                          # (too few to go by)

    def test_thin_unseen_slabs_between_free_cells_are_open(self):
        free, solid = np.zeros((12, 3, 3), bool), np.zeros((12, 3, 3), bool)
        free[[0, 1, 4, 5, 11], 1, 1] = True                                                 # (gaps of 2 and of 5 cells)
        self.assertEqual(np.nonzero(rs._slivers(free, solid, 3)[:, 1, 1])[0].tolist(), [2, 3])
        solid[2, 1, 1] = True                                                               # (a surface was seen there)
        self.assertFalse(rs._slivers(free, solid, 3).any())

    def test_surfaces_are_kept_per_map_and_settings(self):
        model = dict(units="relative", feature_index="features-" + "0"*32 + ".npz", poses=[dict(frame="a.jpg", xyz=[0, 0, 0])])
        made = []
        def make(run, model, views, p, progress):
            made.append(p["cell_cm"])
            return np.eye(3, dtype="f"), np.array([[0, 1, 2]]), np.zeros((3, 3), "u1"), dict(closed=False)
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(rs, "make", make), mock.patch.object(rs, "load_views", lambda *a: []):
            run = Path(folder)
            rs.build(run, model, "anything")
            rs.build(run, model, "anything")
            rs.build(run, model, "anything", params=dict(cell_cm=10))
            self.assertEqual((made, len(list(run.glob("room-surfaces-*")))), ([5, 10], 2))
            sized = dict(model, units="m")                                                  # (the same photos, now with a size)
            rs.build(run, sized, "anything")
            kept = list(run.glob("room-surfaces-*"))
            self.assertEqual(kept, [rs.artifact_dir(run, sized, "anything")])
            self.assertEqual(json.loads((kept[0]/"report.json").read_text())["depth"], "anything")


if __name__ == "__main__":
    unittest.main()
