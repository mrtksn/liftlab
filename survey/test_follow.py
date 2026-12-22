"""Lost while recording: the live picture still matches the walk, or it doesn't (follow.py)."""
import unittest
from unittest import mock

import cv2
import numpy as np

import follow

FOCAL, STEP = 400, 30                   # px; and how far the camera moves along a wall between pictures


def wall(seed):
    """A long textured wall: blobs of every size, so each crop has features of its own."""
    rng = np.random.default_rng(seed)
    image = np.zeros((480, 2400), np.float32)
    for size in (60, 120, 240):
        image += cv2.resize(rng.random((480//(480//size), 2400*size//480), np.float32), (2400, 480), interpolation=cv2.INTER_CUBIC)
    return cv2.normalize(image, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)


KITCHEN, HALL = wall(1), wall(2)


def picture(place, x):
    return cv2.imencode(".jpg", place[:, x:x + 640])[1].tobytes()


class FollowTests(unittest.TestCase):
    def setUp(self):
        self.follower, self.clock = follow.Follower(FOCAL), 0

    def see(self, place, x, after=.2):
        self.clock += after
        return self.follower.see(self.clock, picture(place, x))

    def walk(self, place, start, count):
        return [self.see(place, start + STEP*i) for i in range(count)]

    def test_follows_a_walk_and_marks_what_it_shares(self):
        self.assertTrue(all(self.walk(KITCHEN, 0, 6)))
        self.assertEqual(self.follower.length, 6)
        self.assertGreaterEqual(len(self.follower.pixels), follow.MIN_INLIERS)
        self.assertTrue((self.follower.pixels >= 0).all() and (self.follower.pixels <= (640, 480)).all())

    def test_lost_after_a_while_and_found_where_it_was(self):
        self.walk(KITCHEN, 0, 6)
        last = self.follower.last_picture
        self.assertTrue(self.see(HALL, 0))                                  # one bad picture isn't lost
        self.assertEqual(len(self.follower.pixels), 0)
        self.assertFalse(self.see(HALL, 900, after=follow.LOST_AFTER))
        self.assertEqual(self.follower.last_picture, last)                  # (the page shows it: carry the camera back here)
        self.assertTrue(self.see(KITCHEN, 5*STEP))
        self.assertFalse(self.follower.lost)

    def test_found_at_any_earlier_place(self):
        self.walk(KITCHEN, 0, 14)
        self.see(HALL, 0, after=follow.LOST_AFTER)
        self.assertTrue(self.follower.lost)
        # An old view may take a few pictures: only some of the older ones are tried each time.
        self.assertTrue(any(self.see(KITCHEN, 10) for _ in range(6)))

    def test_the_longer_part_becomes_the_walk(self):
        self.walk(KITCHEN, 0, 3)
        self.see(HALL, 0, after=follow.LOST_AFTER)
        states = self.walk(HALL, STEP, 3)
        self.assertEqual(states, [False, False, True])                      # four pictures of the hall, three of the kitchen
        self.assertEqual(self.follower.length, 4)
        self.assertTrue(self.see(HALL, 4*STEP))

    def test_pictures_that_dont_follow_each_other_never_become_the_walk(self):
        self.walk(KITCHEN, 0, 2)
        self.see(HALL, 0, after=follow.LOST_AFTER)
        for i in range(5):
            self.assertFalse(self.see((HALL, KITCHEN)[i % 2], (900, 1500, 1700)[i % 3]))
        self.assertEqual(self.follower.length, 2)

    def test_a_dark_start_waits_for_a_picture(self):
        dark = cv2.imencode(".jpg", np.zeros((480, 640), np.uint8))[1].tobytes()
        self.assertTrue(self.follower.see(0, dark))
        self.assertIsNone(self.follower.last_picture)
        self.assertTrue(all(self.walk(KITCHEN, 0, 2)))
        with self.assertRaises(ValueError):
            self.follower.see(9, b"not a picture")

    def test_a_long_walk_keeps_views_of_all_of_it(self):
        with mock.patch.object(follow, "KEEP", 8):
            self.walk(KITCHEN, 0, 20)
        stamps = [v.stamp for v in self.follower.views]
        self.assertLessEqual(len(stamps), 8)
        self.assertEqual(self.follower.length, 20)
        self.assertEqual(stamps, sorted(stamps))
        self.assertAlmostEqual(stamps[0], .2)                               # (its beginning is still there)
        self.assertAlmostEqual(stamps[-1], 4)


if __name__ == "__main__":
    unittest.main()
