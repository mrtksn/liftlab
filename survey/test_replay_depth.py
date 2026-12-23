import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np

import replay_depth
from replay_depth import gaussian_poses, inventory, output, preview


class FrameDepthTests(unittest.TestCase):
    def test_pose_gap_uses_capture_time_and_marks_untracked_endpoints(self):
        names = [f'{i:07d}.jpg' for i in range(5)]
        model = {'poses': [
            {'frame': names[i], 'rotation': np.eye(3), 'xyz': [x, 0, 0]}
            for i, x in [(1, 0), (3, 10)]
        ]}
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            (run/'timestamps.csv').write_text('frame,pi_camera_relative_us\n' +
                ''.join(f'{f},{t}\n' for f, t in zip(names,[0,100,110,200,300])))
            poses = list(gaussian_poses(run, names, model))
        self.assertEqual([p[3] for p in poses], ['Nearest saved pose', 'Saved pose',
                         'Interpolated pose', 'Saved pose', 'Nearest saved pose'])
        np.testing.assert_allclose([p[1][0] for p in poses], [0,0,1,10,10])

    def test_missing_depth_stays_black(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'depth.npy'
            np.save(path, [[0, np.nan, 1, 8]])
            png = cv2.imdecode(np.frombuffer(preview(path, 'apple'),np.uint8), cv2.IMREAD_COLOR)
        self.assertFalse(png[0,:2].any())
        self.assertTrue(png[0,2:].any())
        self.assertFalse(np.array_equal(png[0,2], png[0,3]))

    def test_depth_anything_needs_only_onnxruntime(self):
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(replay_depth, "CACHE", Path(folder)):
            with mock.patch.object(replay_depth.importlib.util, "find_spec", lambda name: object()):
                self.assertEqual(replay_depth.runtime("anything"), sys.executable)
                self.assertIsNone(replay_depth.runtime("apple"))
            with mock.patch.object(replay_depth.importlib.util, "find_spec", lambda name: None):
                self.assertIsNone(replay_depth.runtime("anything"))
        self.assertIn("survey/requirements.txt", replay_depth.missing("anything"))

    def test_a_worker_that_fails_says_why(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            (run/"frames").mkdir()
            (run/"frames/0000000.jpg").touch()
            python, said = run/"python", []
            python.write_text("#!/bin/sh\necho Loading >&2\necho 'ImportError: no such model' >&2\nexit 1\n")
            python.chmod(0o755)
            with mock.patch.object(replay_depth, "runtime", lambda method: str(python)), mock.patch("depth_assets.asset"), \
                    mock.patch.object(replay_depth, "CACHE", run), \
                    mock.patch("gaussian_map.rectified_frames", lambda *a: [("0000000.jpg", np.zeros((4, 4, 3), "u1"))]):
                for here in (False, True):                          # the download is said only when there is one
                    said.clear()
                    if here:
                        (run/"depth-v1").mkdir()
                        (run/"depth-v1/depth.onnx").touch()
                    with self.assertRaisesRegex(ValueError, "no such model"):
                        replay_depth.build_frames(run, dict(feature_index="x"), "anything", run, said.append)
                    self.assertEqual(any("27 MB" in line for line in said), not here)

    def test_batch_status_separates_missing_model_and_ready_archive(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            index = 'features-' + 'a'*32 + '.npz'
            dest = output(run, index, 'apple')
            dest.mkdir(parents=True)
            (dest/'complete.json').write_text('{}')
            results = inventory(run, index)
            self.assertTrue(results['apple']['complete'])
            self.assertFalse(results['gaussian']['available'])
            self.assertTrue(results['lingbot']['available'])
            with self.assertRaises(ValueError):
                output(run, index, '../frames')
