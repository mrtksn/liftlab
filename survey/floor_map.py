"""Metric floor mosaic and camera localization. No flight commands or clearance inference."""
import base64
import csv
import json
import math
import threading
import time
from collections import OrderedDict

import cv2
import numpy as np

from node_params import pairing_ns, sensor_settings, tof_metres

SIZE, PPM = 1600, 100
PIXEL = np.array([[PPM, 0, SIZE/2], [0, -PPM, SIZE/2], [0, 0, 1.]])
MAX_KEYS = 64


def project(jpeg, q, distance, turn, calibration):
    if distance is None or not .15 <= distance <= 5:
        raise ValueError("Waiting for paired floor range (15 cm to 5 m).")
    if q is None or not .8 < np.linalg.norm(q) < 1.2:
        raise ValueError("Waiting for attitude within 100 ms of the picture.")
    w, x, y, z = np.asarray(q)/np.linalg.norm(q)
    body = np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
    if body[2, 2] < .82:
        raise ValueError("Camera too tilted for a floor projection.")
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("Unreadable camera image.")
    h, width = image.shape[:2]
    calibrated = bool(calibration and calibration.get("size") == [width, h])
    if calibrated:
        fx, fy, cx, cy, *dist = calibration["params"]
    else:
        fx = fy = width*200/320
        cx, cy = width/2, h/2
    K = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
    mask = np.full((h, width), 255, np.uint8)
    if calibrated:
        maps = cv2.fisheye.initUndistortRectifyMap(K, np.asarray(dist), np.eye(3), K, (width, h), cv2.CV_32FC1)
        image, mask = [cv2.remap(a, *maps, cv2.INTER_LINEAR) for a in (image, mask)]
    t = math.radians(turn)
    c, s = math.cos(t), math.sin(t)
    rays = body @ [[c, s, 0], [s, -c, 0], [0, 0, -1]] @ np.linalg.inv(K)
    height = distance*body[2, 2]
    H = np.diag([height, height, -1]) @ rays
    yy, xx = np.indices((h, width))
    mask[H[2, 0]*xx + H[2, 1]*yy + H[2, 2] < .45] = 0
    return image, mask, H, calibrated, float(height)


def transform(H, points):
    return cv2.perspectiveTransform(np.asarray(points, np.float64).reshape(-1, 1, 2), H).reshape(-1, 2)


def register(current, reference):
    """Fit a rigid floor transform. Scale disagreement often means a different surface."""
    xy, desc = current
    target, known = reference
    pairs = [a for a, b in cv2.BFMatcher().knnMatch(desc, known, k=2) if a.distance < .73*b.distance]
    unique = {m.trainIdx: m for m in sorted(pairs, key=lambda m: -m.distance)}
    if len(unique) < 10:
        return None
    src = xy[[m.queryIdx for m in unique.values()]]
    dst = target[list(unique)]
    return fit_floor(src,dst)


def flow_match(previous, gray, H):
    if previous is None:
        return None
    old, world = previous
    if old.shape != gray.shape:
        return None
    a=cv2.goodFeaturesToTrack(old,350,.008,6)
    if a is None:
        return None
    b,ok,_=cv2.calcOpticalFlowPyrLK(old,gray,a,None,winSize=(25,25))
    back,valid,_=cv2.calcOpticalFlowPyrLK(gray,old,b,None,winSize=(25,25))
    keep=(ok & valid).ravel().astype(bool) & (np.linalg.norm(back-a,axis=2).ravel()<1.)
    if keep.sum()<12:
        return None
    return fit_floor(transform(H,b[keep]),transform(world,a[keep]))


def fit_floor(src,dst):
    A, good = cv2.estimateAffinePartial2D(src, dst, ransacReprojThreshold=.035)
    if A is None or not .82 < np.linalg.norm(A[:, 0]) < 1.18:
        return None
    keep = good.ravel().astype(bool)
    if keep.sum() < 10 or keep.mean() < .48:
        return None
    a, b = src[keep], dst[keep]
    if np.linalg.norm(np.ptp(a, axis=0)) < .12:
        return None
    R = A[:, :2]/np.linalg.norm(A[:, 0])
    shift = np.median(b-a@R.T, axis=0)
    residual = np.linalg.norm(a@R.T+shift-b, axis=1)
    if np.median(residual) > .03:
        return None
    return int(keep.sum()), np.vstack((np.column_stack((R, shift)), [0., 0., 1.]))


class Floor:
    def __init__(self):
        self.image = np.zeros((SIZE, SIZE, 3), np.uint8)
        self.seen = np.zeros((SIZE, SIZE), np.uint8)
        self.quality = np.zeros_like(self.seen)
        self.keys, self.path = [], []
        self.previous = self.flow = None
        self.heights=[]
        self.sift = cv2.SIFT_create(nfeatures=350, contrastThreshold=.018)
        self.corrections = 0

    def add(self, jpeg, q, distance, turn, calibration=None):
        image, mask, H, calibrated, height = project(jpeg, q, distance, turn, calibration)
        if not self.keys:
            self.heights=(self.heights+[height])[-5:]
            if len(self.heights)<5 or max(self.heights)>1.16*min(self.heights):
                raise ValueError("Waiting for five pictures at a steady height.")
        gray=cv2.createCLAHE(clipLimit=2.).apply(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        features, desc = self.sift.detectAndCompute(gray, mask)
        if len(features) < 12:
            raise ValueError("Too few floor features. Map unchanged.")
        current = transform(H, [k.pt for k in features]), desc
        step = register(current, self.previous) if self.previous is not None else None
        if not step:
            step=flow_match(self.flow,gray,H)
        matches = []
        for i, (_, xy, known) in enumerate(self.keys):
            fit = register(current, (xy, known))
            if fit:
                matches.append((*fit, i))
        correction = 0.
        if matches:
            # Prefer the oldest well-supported observation to avoid accumulating
            # frame-to-frame drift. Reject competing locations on repeated textures.
            best = max(m[0] for m in matches)
            strong = [m for m in matches if m[0] >= .7*best]
            count, T, index = strong[0]
            if any(np.linalg.norm(m[1][:2, 2]-T[:2, 2]) > .20 for m in strong):
                raise ValueError("Ambiguous floor pattern. Map unchanged.")
            if step:
                correction = float(np.linalg.norm(T[:2, 2]-step[1][:2, 2]))
                self.corrections += 1
            status = f"Matched landmark view {index+1}"
        elif step:
            count, T = step
            status = "Tracking from preceding picture"
        elif self.keys:
            raise ValueError("Tracking lost. Revisit a mapped area to resume.")
        else:
            count, T, status = 0, np.eye(3), "First picture defines the origin"
        pos = T[:2, 2]
        if np.max(abs(pos)) >= SIZE/(2*PPM)-.05:
            raise ValueError("Outside the 16 m map. Start another map.")
        M = PIXEL @ T @ H
        # Warp only the visible rectangle. Keep unobserved pixels transparent on export.
        bounds = cv2.boundingRect(cv2.findNonZero(mask))
        x, y, w, h = bounds
        corners = transform(M, [(x,y),(x+w,y),(x,y+h),(x+w,y+h)])
        lo = np.clip(np.floor(corners.min(0)).astype(int), 0, SIZE)
        hi = np.clip(np.ceil(corners.max(0)).astype(int), 0, SIZE)
        if np.any(hi <= lo):
            raise ValueError("No floor in the map bounds.")
        region = np.s_[lo[1]:hi[1], lo[0]:hi[0]]
        local = np.array([[1,0,-lo[0]],[0,1,-lo[1]],[0,0,1.]]) @ M
        valid = cv2.warpPerspective(mask, local, tuple(hi-lo)) > 250
        pixels = cv2.warpPerspective(image, local, tuple(hi-lo))
        # Prefer the observation nearest the optical axis. Averaging every
        # overlapping view smears furniture and repeats edges under parallax.
        yy,xx=np.indices(image.shape[:2],dtype=np.float32)
        score=1+254*np.maximum(0,1-((xx-image.shape[1]/2)**2+(yy-image.shape[0]/2)**2)/
                               ((image.shape[1]**2+image.shape[0]**2)/4))
        quality=cv2.warpPerspective(score.astype(np.uint8),local,tuple(hi-lo))
        replace=valid & (quality>self.quality[region])
        self.image[region][replace]=pixels[replace]
        self.quality[region][replace]=quality[replace]
        self.seen[region][replace]=255
        self.flow=gray,T@H
        self.previous = transform(T, current[0]), desc
        if not self.keys or min(np.linalg.norm(pos-k[0]) for k in self.keys) > max(.10, height*.28) or not matches:
            if len(self.keys) == MAX_KEYS:
                self.keys.pop(1)
            self.keys.append((pos.copy(), *self.previous))
        self.path.append(pos.tolist())
        self.path = self.path[-5000:]
        return dict(status=status, xy=pos.tolist(), height=height, calibrated=calibrated,
                    inliers=count, correction=correction, corrections=self.corrections, landmarks=len(self.keys))

    def preview(self):
        x,y,w,h = cv2.boundingRect(cv2.findNonZero(self.seen))
        image = self.image[y:y+h,x:x+w].copy()
        if self.path:
            path = np.rint(transform(PIXEL,self.path)-[x,y]).astype(np.int32)
            cv2.polylines(image,[path],False,(0,200,255),2)
            cv2.circle(image,tuple(path[-1]),5,(255,255,255),-1)
        cv2.line(image,(10,h-10),(60,h-10),(255,255,255),3)
        return base64.b64encode(cv2.imencode('.jpg',image)[1]).decode()

    def save(self, folder):
        folder.mkdir(parents=True, exist_ok=False)
        if not cv2.imwrite(str(folder/'floor.png'), np.dstack((self.image,self.seen))):
            raise ValueError('Could not save the floor image.')
        (folder/'preview.jpg').write_bytes(base64.b64decode(self.preview()))
        np.savez_compressed(folder/'landmarks.npz', quality=self.quality, **{
            f'{i}_{j}':value for i,key in enumerate(self.keys) for j,value in enumerate(key)})
        (folder/'track.json').write_text(json.dumps(dict(xy_m=self.path,origin_pixel=[800,800],
            pixels_per_metre=PPM,axes="X right, Y up",views=len(self.keys))))

    def restore(self, folder):
        meta=json.loads((folder/'track.json').read_text())
        image=cv2.imread(str(folder/'floor.png'),cv2.IMREAD_UNCHANGED)
        if image is None or image.shape!=(SIZE,SIZE,4):
            raise ValueError("Invalid saved floor image.")
        self.image=image[:,:,:3].copy()
        self.seen=image[:,:,3].copy()
        with np.load(folder/'landmarks.npz',allow_pickle=False) as data:
            self.quality=data['quality'] if 'quality' in data else (self.seen>0).astype(np.uint8)
            self.keys=[tuple(data[f'{i}_{j}'] for j in range(3)) for i in range(meta['views'])]


class Walk:
    def __init__(self, run):
        self.run=run
        self.sensors=sensor_settings(run)
        with (run/'timestamps.csv').open() as f:
            self.rows=list(csv.DictReader(f))
        from drone_fixes import Attitudes
        self.att=Attitudes(keep=10**9)
        self.ranges=[]
        if (run/'range.csv').is_file():
            with (run/'range.csv').open() as f:
                self.ranges=[(int(r['pi_read_end_ns']),r['tof_raw']) for r in csv.DictReader(f)]
        self.times=np.asarray([r[0] for r in self.ranges])
        if not (run/'motion.csv').is_file():
            return
        with (run/'motion.csv').open() as f:
            for row in csv.DictReader(f):
                self.att.add(float(row['pi_uart_monotonic_s']),tuple(float(row[k]) for k in ('qw','qx','qy','qz')))

    def frame(self, i):
        row=self.rows[i]
        t=int(row['pi_encoder_callback_ns'])
        end=int(row['pi_tof_read_end_ns'] or 0)
        distance=tof_metres(row['tof_raw'],self.sensors) if abs(t-end)<=pairing_ns(self.sensors) else None
        if distance is None:
            j=int(np.searchsorted(self.times,t))
            near=self.ranges[max(0,j-1):j+1]
            if near:
                stamp,raw=min(near,key=lambda r:abs(t-r[0]))
                if abs(stamp-t)<=pairing_ns(self.sensors):
                    distance=tof_metres(raw,self.sensors)
        return (self.run/'frames'/f'{i:07}.jpg').read_bytes(),self.att.at(t/1e9),distance


class Sessions:
    """One bounded local workspace per browser/drone. Never hold the capture lock during vision."""
    def __init__(self):
        self.lock=threading.Lock()
        self.items=OrderedDict()

    def handle(self, survey, body):
        import re
        import uuid
        with self.lock:
            root=survey.root/'floor-maps'
            op=body.get('op')
            if op=='list':
                with survey.lock:
                    walks=survey.runs()
                return dict(walks=walks,maps=sorted((p.name for p in root.glob('floor-*') if
                    (p/'track.json').is_file() and not p.is_symlink()),reverse=True))
            key=body.get('session','')
            if not re.fullmatch('[a-zA-Z0-9-]{8,80}',key):
                raise ValueError("Invalid floor session.")
            if op=='start':
                name=body.get('map','')
                floor=Floor()
                if name:
                    if not re.fullmatch('floor-[a-z0-9-]+',name) or (root/name).is_symlink():
                        raise ValueError("Invalid floor map.")
                    floor.restore(root/name)
                with survey.lock:
                    run=survey.finished_walk(body['walk']) if body.get('walk') else None
                    calib=run/'calibration.json' if run else survey.calib
                    turn=survey.device['camera_turn_deg']
                floor.walk=Walk(run) if run else None
                floor.calibration=json.loads(calib.read_text()) if calib.is_file() else None
                floor.turn=turn
                floor.level=body.get("level") is True
                floor.cursor=0
                floor.last=None
                self.items[key]=floor
                if len(self.items)>6:
                    self.items.popitem(last=False)
                return dict(status='Waiting for a match in the saved map' if name else 'Waiting for pictures',
                            image=floor.preview() if name else None)
            if key not in self.items:
                raise ValueError("Floor session expired. Start again.")
            self.items.move_to_end(key)
            floor=self.items[key]
            if op=='save':
                if not floor.path:
                    raise ValueError("No mapped pictures yet.")
                name=time.strftime('floor-%Y%m%d-%H%M%S-')+uuid.uuid4().hex[:6]
                floor.save(root/name)
                return dict(name=name)
            if op!='step':
                raise ValueError("Unknown floor operation.")
            if floor.walk:
                if floor.cursor>=len(floor.walk.rows):
                    return dict(done=True,status="Replay complete")
                i=floor.cursor
                floor.cursor+=1
                frame=floor.walk.frame(i)
                progress=f'{i+1}/{len(floor.walk.rows)}'
            else:
                with survey.lock:
                    if survey.device['camera_source']!='drone' or not survey.latest or time.monotonic()-survey.arrival>2:
                        return dict(status="Connect the drone’s downward camera in Room Survey.")
                    if not survey.tof:
                        return dict(status="Waiting for paired range.")
                    t,_,raw=survey.tof
                    if floor.last==t:
                        return dict(unchanged=True)
                    floor.last=t
                    nearest=min(survey.floor_ranges,key=lambda pair:abs(pair[0]-t),default=None)
                    if nearest and abs(nearest[0]-t)<=pairing_ns(survey.live_sensors):
                        raw=nearest[1]
                    frame=survey.latest,survey.attitudes.at(t/1e9),tof_metres(raw,survey.live_sensors)
                progress='Live'
            assumed=frame[1] is None and floor.level
            if assumed:
                frame=frame[0],(1.,0.,0.,0.),frame[2]
            try:
                result=floor.add(*frame,floor.turn,floor.calibration)
            except ValueError as exc:
                return dict(status=str(exc),progress=progress,tracking=False)
            return dict(**result,progress=progress,tracking=True,assumed_level=assumed,mapped=len(floor.path),image=floor.preview())
