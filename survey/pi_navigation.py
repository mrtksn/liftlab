"""Local visual localization service for the Pi. Access through an SSH forward."""
import argparse
import json
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import companion
from floor_map import Sessions
from node_params import default_sensor_settings
from pi_drone_camera import FRAME, RANGE, read_exact


class Camera:
    def __init__(self, root, turn):
        self.root = root
        self.calib = root/'calibration.json'
        self.device = dict(camera_source='drone', camera_turn_deg=turn)
        self.live_sensors = default_sensor_settings(root)
        self.lock = threading.RLock()
        self.floor_ranges = deque(maxlen=256)
        self.latest = self.tof = None
        self.attitudes = self
        self.maps = Sessions()

    def at(self, stamp):
        return None  # Current Pi companion has no attitude stream.

    def runs(self):
        return []

    def finished_walk(self, name):
        raise ValueError('Use the ground station for recorded walks.')

    def ranges(self, sock):
        while True:
            packet = sock.recv(128)
            if len(packet) == RANGE.size:
                _, end, raw = RANGE.unpack(packet)
                with self.lock:
                    self.floor_ranges.append((end, raw))

    def frames(self, port):
        while True:
            try:
                with socket.create_connection(('127.0.0.1', port), timeout=4) as sock:
                    while True:
                        magic,w,h,t,_,_,_,size = FRAME.unpack(read_exact(sock, FRAME.size))
                        if magic != b'DFF1' or size != w*h*3 or not 0<size<=4_000_000:
                            raise ValueError('Invalid flow camera frame')
                        rgb = np.frombuffer(read_exact(sock,size),np.uint8).reshape(h,w,3)
                        jpeg = cv2.imencode('.jpg',rgb[:,:,::-1])[1].tobytes()
                        with self.lock:
                            self.latest,self.arrival,self.tof = jpeg,time.monotonic(),(t,None,-1)
            except (OSError,ValueError) as exc:
                print('Waiting for flow camera',exc,flush=True)
                time.sleep(2)


class Handler(BaseHTTPRequestHandler):
    def do_OPTIONS(self):
        self.reply(False)

    def do_POST(self):
        self.reply(True)

    def reply(self, post):
        origin = self.headers.get('Origin')
        own = 'http://'+self.headers.get('Host','')
        headers = companion.preflight_headers(origin,own,(),True)
        if self.path!='/floor-map' or not headers or not own.startswith(('http://localhost:', 'http://127.0.0.1:')):
            return self.send_error(403)
        data,code = b'',204
        if post:
            try:
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=2048 or self.headers.get_content_type()!='application/json':
                    raise ValueError('Expected a small JSON request')
                body=json.loads(self.rfile.read(n))
                camera=self.server.camera
                result=camera.maps.handle(camera,body)
                data,code=json.dumps(dict(result,host='pi')).encode(),200
            except (ValueError,OSError,KeyError) as exc:
                data,code=json.dumps(dict(error=str(exc))).encode(),400
        self.send_response(code)
        for header in headers:
            self.send_header(*header)
        self.send_header('Content-Type','application/json')
        self.send_header('Content-Length',str(len(data)))
        self.end_headers()
        self.wfile.write(data)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--turn',type=float,default=90)
    parser.add_argument('--frames-port',type=int,default=14682)
    parser.add_argument('--output',type=Path,default=Path.home()/'liftlab-navigation')
    args=parser.parse_args()
    cv2.setNumThreads(1)
    camera=Camera(args.output,args.turn)
    ranges=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    ranges.bind(('127.0.0.1',14683))
    server=ThreadingHTTPServer(('127.0.0.1',8780),Handler)
    server.camera=camera
    threading.Thread(target=camera.ranges,args=(ranges,),daemon=True).start()
    threading.Thread(target=camera.frames,args=(args.frames_port,),daemon=True).start()
    print('Pi visual navigation listening on loopback port 8780',flush=True)
    server.serve_forever()
