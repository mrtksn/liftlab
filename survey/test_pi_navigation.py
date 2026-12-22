import json
import socket
import tempfile
import threading
import time
import unittest
import urllib.request
from pathlib import Path

import numpy as np
from pi_navigation import Camera, FRAME, RANGE, Handler, ThreadingHTTPServer


class ServiceTest(unittest.TestCase):
    def test_local_stream(self):
        with tempfile.TemporaryDirectory() as tmp, socket.socket() as tcp, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as udp, ThreadingHTTPServer(('127.0.0.1',0),Handler) as http:
            camera=http.camera=Camera(Path(tmp),90)
            tcp.bind(('127.0.0.1',0))
            tcp.listen()
            udp.bind(('127.0.0.1',0))
            def receive():
                for _ in range(5):
                    _,end,raw=RANGE.unpack(udp.recv(128))
                    camera.floor_ranges.append((end,raw))
            for fn,args in [(receive,()),(camera.frames,(tcp.getsockname()[1],)),(http.serve_forever,())]:
                threading.Thread(target=fn,args=args,daemon=True).start()
            self.addCleanup(http.shutdown)
            def call(op):
                req=urllib.request.Request('http://127.0.0.1:%d/floor-map'%http.server_port,
                    json.dumps(dict(op=op,session='test-camera',level=True)).encode(),
                    {'Origin':'http://localhost:8000','Content-Type':'application/json'})
                with urllib.request.urlopen(req,timeout=5) as response:
                    return json.load(response)
            self.assertEqual(call('start')['host'],'pi')
            rgb=np.random.default_rng(1).integers(0,256,(240,320,3),dtype=np.uint8).tobytes()
            with tcp.accept()[0] as conn:
                for i in range(5):
                    t=(i+1)*10**9
                    udp.sendto(RANGE.pack(t,t,104),udp.getsockname())
                    conn.sendall(FRAME.pack(b'DFF1',320,240,t,i,0,0,len(rgb))+rgb)
                    for _ in range(1000):                  # (as long as a busy computer needs; it goes on as soon as it's there)
                        if camera.tof and camera.tof[0]==t and len(camera.floor_ranges)>i:
                            break
                        time.sleep(.01)
                    result=call('step')
                self.assertTrue(result['tracking'])
                self.assertTrue(call('save')['name'])
