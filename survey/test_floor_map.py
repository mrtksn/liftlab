import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from floor_map import Floor, Sessions
from drone_fixes import Attitudes
from node_params import sensor_settings


class FloorTests(unittest.TestCase):
    def setUp(self):
        self.texture=np.random.default_rng(3).integers(0,256,(240,540,3),dtype=np.uint8)
        self.q=(1,0,0,0)

    def frame(self,x):
        return cv2.imencode('.jpg',self.texture[:,x:x+320])[1].tobytes()

    def test_anchor_drift_recovery_and_reload(self):
        m=Floor()
        for _ in range(4):
            with self.assertRaisesRegex(ValueError,'steady'):
                m.add(self.frame(0),self.q,1,0)
        m.add(self.frame(0),self.q,1,0)
        r=m.add(self.frame(80),self.q,1,0)
        np.testing.assert_allclose(r['xy'],[.4,0],atol=.015)
        # Inject 12 cm drift in the sequential estimate. The original view anchors it again.
        m.previous=(m.previous[0]+[.12,0],m.previous[1])
        r=m.add(self.frame(0),self.q,1,0)
        self.assertGreater(r['correction'],.10)
        np.testing.assert_allclose(r['xy'],[0,0],atol=.015)
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)/'map'
            m.save(folder)
            other=Floor()
            other.restore(folder)
            self.assertTrue(other.preview())
            r=other.add(self.frame(80),self.q,1,0)
            np.testing.assert_allclose(r['xy'],[.4,0],atol=.015)

    def test_missing_inputs(self):
        m=Floor()
        for q,d in [(None,1),(self.q,None),((0,1,0,0),1)]:
            with self.assertRaises(ValueError):
                m.add(self.frame(0),q,d,0)
        self.assertFalse(m.path)

    def test_live_pairing_and_duplicate(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            survey=SimpleNamespace(root=root,lock=threading.Lock(),calib=root/'none',
                device=dict(camera_source='drone',camera_turn_deg=0),latest=self.frame(0),
                arrival=time.monotonic(),attitudes=Attitudes(),live_sensors=sensor_settings(root),
                floor_ranges=[])
            sessions=Sessions()
            def call(op,**kw):
                return sessions.handle(survey,dict(op=op,session='test-live',**kw))
            call('start',level=True)
            for i in range(5):
                t=(i+1)*10**9
                survey.tof=(t,'',-1)
                survey.floor_ranges=[(t+1000,104)]
                r=call('step')
            self.assertTrue(r['assumed_level'])
            self.assertTrue(call('step')['unchanged'])
            self.assertTrue(call('start',map=call('save')['name'])['image'])
            self.assertFalse(call('step')['tracking'])


if __name__=='__main__':
    unittest.main()
