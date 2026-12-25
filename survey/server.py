"""Local Mac capture and reconstruction dashboard."""
import argparse
import base64
from collections import deque
import json
import math
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, quote, urlsplit
from zipfile import ZipFile
import re

from replay import read_timeline, read_recording_tables
from fusion import STREAMS, load_observations
from seed_surfaces import MAX_EDGE, build_surfaces
import gaussian_map
import ai_surfaces
import companion
import depth_assets
from cloud_planes import METHOD as PLANE_METHOD, build_planes
from cloth_surfaces import METHOD as CLOTH_METHOD, build_cloth


import cv2
import numpy as np
import pycolmap as sfm
from localize import Locator
import drone_fixes
import floor_map
import live_flight
from calibration import corners, solve
from reconstruct import atomic_json, build, recover_gaps
import follow
import node_params
import operators
import rooms
from node_params import (CAMERA_MAP_PARAMS, DEVICE_PARAMS, SENSOR_PARAMS, default_sensor_settings, device_settings,
                         pairing_ns, sensor_settings, tof_metres)

SURFACE_BUILDERS = {"camera-ray-seeds-v1": build_surfaces, CLOTH_METHOD: build_cloth, PLANE_METHOD: build_planes, ai_surfaces.METHOD: ai_surfaces.build_ai}
HERE = Path(__file__).resolve().parent
HEADER = struct.Struct(">4sQI")


MOTION = struct.Struct("<d17f")
RANGE = struct.Struct(">QQi")
SENSOR_BATCH = struct.Struct(">QHH")


def surface_mesh(run, model, method, distance, settings=None):
    """Build surfaces; the mesh records the extra settings it was built with."""
    settings = settings or {}
    if method == ai_surfaces.METHOD:
        mesh = ai_surfaces.build_ai(run, model, distance)
    elif method == PLANE_METHOD:
        observations = load_observations(run, model.get("streams", STREAMS))
        mesh = build_planes(model, distance, observations, **settings)
    else:
        mesh = SURFACE_BUILDERS.get(method, build_surfaces)(model, distance)
    if settings:
        mesh["settings"] = settings
    return mesh


def preset_files(root):
    return [(path, False) for path in sorted(root.glob("*.json"))] + \
           [(path, True) for path in sorted((root/"user").glob("*.json"))]


def list_presets(root):
    """Presets are graph files: built-ins in presets/, yours in presets/user/."""
    result = []
    for path, editable in preset_files(root):
        try:
            preset = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError):
            continue
        result.append(dict(preset, file=path.name, editable=editable))
    return result


def change_preset(root, body, delete):
    name = body.get("name")
    if not isinstance(name, str) or not name.strip() or len(name) > 64:
        raise ValueError("Enter a preset name of up to 64 characters.")
    slug = re.sub(r"[^a-z0-9]+", "-", name.strip().lower()).strip("-") or "preset"
    path = root/"user"/(slug + ".json")
    if delete:
        if not path.is_file():
            raise ValueError("Only your own presets can be deleted.")
        path.unlink()
        return list_presets(root)
    preset = body.get("preset")
    if not isinstance(preset, dict) or not isinstance(preset.get("graph"), dict):
        raise ValueError("A preset needs a graph.")
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(dict(preset, name=name.strip()), indent=1, ensure_ascii=False, allow_nan=False) + "\n")
    tmp.replace(path)
    return list_presets(root)


class Survey:
    def __init__(self, root, pi):
        self.root, self.pi_override = root, pi
        self.device = device_settings(root)
        # live fixes for the drone's navigation (drone_fixes.py): its pictures located in the opened walk's map
        self.attitudes, self.fixer, self.fix_sender, self.fix_frame, self.fix_last = drone_fixes.Attitudes(), None, None, None, {}
        self.fix_event = threading.Event()
        threading.Thread(target=self.fix_worker, daemon=True).start()
        root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.process = self.latest = self.run = self.log = None
        self.tof = None
        self.motion_log = self.range_log = None
        self.range_stats = deque()
        self.motion_arrival = 0
        self.connection = "Disconnected"
        self.message = "Ready"
        self.count = 0
        self.building = None
        self.build_queue = deque()
        self.progress = {}                # what each room's work last said: {walk: {message, fraction, failed}}
        self.live_building = False        # (the live map has its own turn: a room being built never holds it up)
        self.follower = self.following = None
        self.follow_event = threading.Event()
        threading.Thread(target=self.follow_worker, daemon=True).start()
        self.keys = []
        self.locator_key = self.locator = None
        self.locator_lock = threading.Lock()
        self.samples = []
        self.stamp = self.arrival = self.rate = 0
        self.recording_from = None        # the recording's first picture, on the camera's clock
        self.refs = {}
        self.version = self.notes_version = 0
        self.next_build = self.device["live_first_build"]
        self.live_sensors = default_sensor_settings(root)
        self.floor_maps = floor_map.Sessions()
        self.flights = live_flight.Flights()     # the live map of the flight a page follows (live_flight.py)
        self.floor_ranges = deque(maxlen=256)
        self.operator_jobs = {}
        self.presets = HERE / "presets"
        self.rooms = rooms.Rooms(self)

    @property
    def pi(self):
        return self.pi_override or self.device["pi_host"]

    @property
    def calib(self):
        return self.root / self.device["calibration_file"]

    @property
    def view_interval_us(self):
        return int(self.device["live_view_interval_s"] * 1e6)

    @property
    def busy(self):
        return self.building is not None

    def working(self, run):
        """Whether this walk is being built, or is waiting to be."""
        return run == self.building or any(run == job[0] for job in self.build_queue)

    def say(self, run, message, failed=False):
        """What a walk's work is doing: on its room, and as the page's message while it is the open one."""
        with self.lock:
            self.progress[run.name] = dict(message=message, fraction=rooms.fraction(message), failed=failed)
            self.notes_version += 1
            if self.run == run:
                self.message = message

    def changed(self, run=None):
        """Something of a walk's was built or noted: the page reads the open walk's map again, or only its list."""
        with self.lock:
            if run is not None and self.run == run:
                self.version += 1
            else:
                self.notes_version += 1

    def model(self, run):
        try:
            return json.loads((run/"survey.json").read_bytes())
        except FileNotFoundError:
            return None

    def connect(self):
        if self.process:
            return
        self.connection = "Connecting"
        self.range_stats.clear()
        self.tof = None
        err = (self.root / "camera.log").open("wb")
        try:
            p = subprocess.Popen(["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
                                  "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
                                  self.pi, "python3 -u - " + " ".join(self.sender_args())], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err)
        finally:
            err.close()
        self.process = p
        p.stdin.write((HERE / ("pi_drone_camera.py" if self.device["camera_source"] == "drone" else "pi_camera.py")).read_bytes())
        p.stdin.close()
        threading.Thread(target=self.capture, args=(p,), daemon=True).start()

    def camera_said(self):
        """The last thing the camera's connection printed: why it ended."""
        try:
            lines = [line.strip() for line in (self.root/"camera.log").read_text(errors="replace").splitlines()]
        except OSError:
            return ""
        return next((line for line in reversed(lines) if line), "")[:200]

    def sender_args(self):
        d = self.device
        if d["camera_source"] == "drone":                # (the drone's camera: its pictures, telemetry and ranges as they come)
            return [f"--frames-port={d['frames_port']}", f"--telemetry-port={d['telemetry_port']}", f"--rotate={int(d['rotate_180'])}"]
        return [f"--width={d['camera_width']}", f"--height={d['camera_height']}", f"--fps={d['camera_fps']}",
                f"--bitrate={d['jpeg_bitrate']}", f"--rotate={int(d['rotate_180'])}", f"--tof-address={d['tof_address']}",
                f"--tof-hz={d['tof_poll_hz']}", f"--telemetry-port={d['telemetry_port']}"]

    def board(self):
        return (self.device["board_columns"], self.device["board_rows"])

    def capture(self, p):
        reason = ""
        try:
            while header := p.stdout.read(HEADER.size):
                magic, stamp, size = HEADER.unpack(header)
                if magic not in (b"ROOM", b"RNG1", b"IMU1", b"IMU2") or not 0 < size < 2_000_000:
                    raise ValueError("Invalid camera packet")
                ranging, motion = [], []
                tof = None
                if magic == b"IMU2":
                    callback_ns, motion_count, range_count = SENSOR_BATCH.unpack(p.stdout.read(SENSOR_BATCH.size))
                    if max(motion_count, range_count) > 1024:
                        raise ValueError("Invalid sensor packet")
                    motion = list(MOTION.iter_unpack(p.stdout.read(motion_count * MOTION.size)))
                    ranging = list(RANGE.iter_unpack(p.stdout.read(range_count * RANGE.size)))
                    prior = next((row for row in reversed(ranging) if row[1] <= callback_ns), None)
                    if prior is None and self.tof and self.tof[1]:
                        prior = (0, self.tof[1], self.tof[2])
                    if prior and 0 <= callback_ns-prior[1] <= pairing_ns(self.live_sensors):
                        tof = (callback_ns, prior[1], prior[2])
                    else:
                        tof = (callback_ns, "", -1)
                elif magic != b"ROOM":
                    tof = RANGE.unpack(p.stdout.read(RANGE.size))
                    if magic == b"IMU1":
                        count, = struct.unpack(">H", p.stdout.read(2))
                        if count > 1024:
                            raise ValueError("Invalid sensor packet")
                        motion = list(MOTION.iter_unpack(p.stdout.read(count * MOTION.size)))
                data = p.stdout.read(size)
                if len(data) != size or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
                    raise ValueError("Incomplete JPEG")
                with self.lock:
                    if self.process is not p:
                        break
                    if self.stamp and stamp > self.stamp:
                        self.rate = 1e6 / (stamp - self.stamp)
                    self.latest, self.stamp, self.arrival = data, stamp, time.monotonic()
                    self.tof = tof
                    if ranging:
                        self.floor_ranges.extend((end, raw) for _, end, raw in ranging)
                        self.range_stats.extend((end, tof_metres(raw, self.live_sensors) is not None)
                                                for _, end, raw in ranging)
                        cutoff = ranging[-1][1] - 2_000_000_000
                        while self.range_stats and self.range_stats[0][0] < cutoff:
                            self.range_stats.popleft()
                    if motion:
                        self.motion_arrival = self.arrival
                        for m in motion:                   # (the flight core's attitude, on the Pi's clock: for the fixes)
                            self.attitudes.add(m[0], (m[4], m[5], m[6], m[7]))
                    if self.fixer and magic == b"IMU2":   # (the newest picture to the fixes' worker: an older one waiting is dropped)
                        self.fix_frame = (data, callback_ns / 1e9)
                        self.fix_event.set()
                    self.connection = "Live"
                    if self.log:
                        if self.motion_log:
                            for row in motion:
                                self.motion_log.write(",".join(map(str, row)) + "\n")
                            self.motion_log.flush()
                        if self.range_log and ranging:
                            self.range_log.writelines(f"{start},{end},{raw if raw >= 0 else ''}\n"
                                                     for start,end,raw in ranging)
                            self.range_log.flush()
                        self.save_frame(data, stamp)
                        self.follow_event.set()
        except Exception as exc:
            reason = str(exc)
        finally:
            p.stdout.close()
            p.terminate()
            p.wait()
            with self.lock:
                if self.process is p:
                    self.process = self.latest = None
                    self.connection = reason or self.camera_said() or "The camera stopped sending"
                    if self.log:
                        self.stop()

    def save_frame(self, data, stamp):
        name = f"{self.count:07}.jpg"
        (self.run / "frames" / name).write_bytes(data)
        fields = list(self.tof) if self.tof else ["","",""]
        if fields[-1] == -1:
            fields[-1] = ""
        self.log.write(",".join(map(str,[name,stamp,*fields]))+"\n")
        self.log.flush()
        self.count += 1
        if self.recording_from is None:
            self.recording_from = stamp
        if not self.keys or stamp - self.last_key >= self.view_interval_us:
            self.keys.append(name)
            self.last_key = stamp
            if len(self.keys) >= self.next_build and not self.live_building:
                self.next_build = len(self.keys) + max(16, len(self.keys)//2)
                self.schedule()

    def start(self, level=None):
        if self.log:
            raise ValueError("Finish the current recording first.")
        if not self.latest or time.monotonic()-self.arrival > 3:
            raise ValueError("Wait for a fresh camera frame.")
        if level is not None:
            if not isinstance(level,dict) or any(type(level.get(k)) not in (int,float) or
                    not math.isfinite(level[k]) or abs(level[k])>180 for k in ('pitch','roll')):
                raise ValueError("Enter the camera mount pitch and roll in degrees.")
        folder = datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:5]
        self.run = self.root / folder
        (self.run / "frames").mkdir(parents=True)
        if level is not None:
            atomic_json(self.run/"level-start.json",{k:level[k] for k in ('pitch','roll')})
        if self.calib.exists():
            shutil.copyfile(self.calib, self.run / "calibration.json")
        # The walk keeps the sensor settings it was recorded with.
        atomic_json(self.run / "sensors.json", self.live_sensors)
        self.log = (self.run / "timestamps.csv").open("w")
        self.log.write("frame,pi_camera_relative_us,pi_encoder_callback_ns,pi_tof_read_end_ns,tof_raw\n")
        self.motion_log = (self.run / "motion.csv").open("w")
        self.motion_log.write("pi_uart_monotonic_s,fc_time_mod_s,fc_state,flags,qw,qx,qy,qz,ax_m_s2,ay_m_s2,az_m_s2,gx_rad_s,gy_rad_s,gz_rad_s,battery_v,height_m,vz_m_s,height_valid\n")
        self.range_log = (self.run / "range.csv").open("w")
        self.range_log.write("pi_read_start_ns,pi_read_end_ns,tof_raw\n")
        self.recording_from = None
        self.keys, self.refs, self.count, self.next_build = [], {}, 0, self.device["live_first_build"]
        self.message = "Collecting overlapping views"
        self.version += 1
        self.follower = follow.Follower(self.focal())
        self.following = None

    def focal(self):
        """The lens's focal length in pixels: from its calibration, else the map solver's first guess."""
        try:
            return float(json.loads((self.run/"calibration.json").read_text())["params"][0])
        except (OSError, ValueError, KeyError, IndexError, TypeError):
            return node_params.defaults(CAMERA_MAP_PARAMS)["focal_guess_px"]

    def follow_worker(self):
        """Watch the newest picture of the recording: does it still match the walk, and where on the live map is it?"""
        located = 0
        while True:
            self.follow_event.wait()
            self.follow_event.clear()
            with self.lock:
                follower, run, jpeg, stamp, version = self.follower, self.run, self.latest, self.stamp, self.version
                recording = bool(self.log)
            if not follower or not recording or not jpeg:
                continue
            try:
                ok = follower.see(stamp/1e6, jpeg)
                seen = dict(lost=not ok, matches=len(follower.pixels), pixels=follower.pixels.round().astype(int).tolist()[:400])
                with self.lock:
                    before = self.following or {}
                    seen["since"] = before["since"] if before.get("lost") == seen["lost"] else time.monotonic()
                    for key in ("xyz", "rotation"):
                        if ok and key in before:
                            seen[key] = before[key]
                    if self.follower is follower:
                        self.following = seen
                if ok and time.monotonic()-located > 1 and (run/"survey.json").is_file():
                    located = time.monotonic()
                    place = self.place(run, version, jpeg, 12)
                    with self.lock:
                        if self.follower is follower and self.following and place["status"] == "Located":
                            self.following = dict(self.following, xyz=place["xyz"], rotation=place["rotation"])
            except (ValueError, OSError, KeyError, cv2.error):
                pass                                   # (one unreadable picture, or a map being replaced: the next one says)
            time.sleep(.15)                            # (leaves the live map its share of this Mac)

    def mark(self, label, distance=None):
        """Two ends of a measured distance. Each end is the picture at the press; the metres can follow later."""
        if label == "cancel":
            self.refs = {}
            if self.run and self.log:
                (self.run/"reference.json").unlink(missing_ok=True)
            return
        if not self.log or not self.count or (label != "metres" and time.monotonic()-self.arrival > 2):
            raise ValueError("Marking a distance needs a recording with fresh pictures.")
        frame, refs = f"{self.count-1:07}.jpg", dict(self.refs)
        if label == "A":
            refs = {"A": frame}
        elif "A" not in refs or (label == "metres" and "B" not in refs):
            raise ValueError("Mark both ends first.")
        elif label == "B":
            if refs["A"] == frame:
                raise ValueError("Move to the other end first.")
            refs = {"A": refs["A"], "B": frame}
        if label == "metres" or distance:
            if not distance or not math.isfinite(distance) or distance <= 0:
                raise ValueError("Enter the distance in metres.")
            refs["metres"] = distance
        self.refs = refs
        atomic_json(self.run / "reference.json", self.refs)

    def stop(self):
        if self.log:
            if self.motion_log:
                self.motion_log.close()
                self.motion_log = None
            if self.range_log:
                self.range_log.close()
                self.range_log = None
            self.log.close()
            self.log = self.follower = self.following = None
            self.version += 1
            self.schedule()

    def schedule(self, streams=STREAMS, params=None, run=None):
        """Build a walk's map: the live one while it records, the finished one after."""
        run = run or self.run
        params = node_params.validate(CAMERA_MAP_PARAMS, params)
        live = bool(self.log) and run == self.run
        if live:
            candidates, limit = self.keys, self.device["live_max_views"]
        else:
            # Denser overlap for turns and doorways on the final reconstruction.
            frames = sorted(p.name for p in (run/"frames").glob("*.jpg"))
            candidates = sorted(set(frames[::params["frame_stride"]] + frames[-1:]))
            limit = params["max_views"]
        if len(candidates) < 4:
            self.say(run, "Too short for a map: it needs at least four overlapping views from different places.", failed=True)
            return
        refs = self.refs.copy() if run == self.run else rooms.marks(run)
        selected = [candidates[i] for i in np.linspace(0,len(candidates)-1,min(len(candidates),limit),dtype=int)]
        names = sorted(set(selected + [refs[k] for k in ("A","B") if k in refs]))
        if live:
            self.live_building = True
            threading.Thread(target=self.map, args=(run, names, refs, False, streams, params), daemon=True).start()
            return
        self.build_queue.append((run, names, refs, True, streams, params))
        self.say(run, "Waiting for another room to finish" if self.busy else "Starting the map")
        if not self.busy:
            self.start_next_build()

    def start_next_build(self):
        job = self.build_queue.popleft()
        self.building = job[0]
        threading.Thread(target=self.map, args=job, daemon=True).start()

    def map(self, run, names, refs, recover=False, streams=STREAMS, params=None):
        def report(message):
            self.say(run, message)
        try:
            model = build(run, names, report, recover=recover, streams=streams, params=params)
            if recover and model["params"]["recover_gaps"]:
                recover_gaps(run, model, report)
            positions = {p["frame"]:np.array(p["xyz"]) for p in model["poses"]}
            if refs.get("metres") and all(refs.get(k) in positions for k in ("A","B")):
                baseline = np.linalg.norm(positions[refs["A"]] - positions[refs["B"]])
                if baseline > 1e-5:
                    scale = refs["metres"] / baseline
                    for p in model["poses"]:
                        p["xyz"] = (np.array(p["xyz"]) * scale).tolist()
                    for point in model["points"]:
                        point[:3] = (np.array(point[:3]) * scale).tolist()
                    model.update(units="m", reference=refs)
            path = run / "survey.json"
            if recover:
                report("Growing surfaces from observed landmarks")
                try:
                    previous = json.loads(path.read_bytes())
                except (FileNotFoundError, json.JSONDecodeError):
                    previous = {}
                mesh = previous.get("surfaces") or {}
                distance = mesh.get("growth_distance_m", mesh.get("max_edge_m", MAX_EDGE))
                model["surfaces"] = surface_mesh(run, model, mesh.get("method"), distance)
            model["run"] = run.name
            if not recover:
                model["live"] = True                    # (only what the walk showed while recording: the full map replaces it)
            if recover and previous.get("feature_index"):
                prior_index = previous["feature_index"]
                if (gaussian_map.artifact_dir(run,prior_index)/"gaussians.ply").is_file():
                    report("Training splats for the rebuilt photo map before switching")
                    gaussian_map.build(run, model, gaussian_map.artifact_dir(run,model["feature_index"]),
                                       os.getenv("ROOM_SURVEY_BRUSH"))
                atomic_json(run/"previous-photo-map.json",previous)
            with self.lock:
                # A live map that comes after the walk was finished is dropped: the finished one is on its way.
                if not recover and not (self.log and self.run == run):
                    return
                atomic_json(path, model)
                self.changed(run)
            registered = model["registered_views"]
            recovered = len(model["poses"]) - registered
            report(f"Registered {registered} of {len(names)} sampled views · {recovered} additional poses recovered")
        except Exception as exc:
            if recover:
                self.say(run, str(exc) or type(exc).__name__, failed=True)
        finally:
            if recover:
                self.finish_build()
            else:
                self.live_building = False

    def finish_build(self):
        with self.lock:
            self.building = None
            if self.build_queue:
                self.start_next_build()

    def rebuild_surfaces(self, run, model, distance, method, settings=None):
        try:
            mesh = surface_mesh(run, model, method, distance, settings)
            model["surfaces"] = mesh
            atomic_json(run / "survey.json", model)
            self.changed(run)
            unit = "polygons" if method in (PLANE_METHOD, ai_surfaces.METHOD) else "triangles"
            self.say(run, f"Surfaces rebuilt · {len(mesh['patches']):,} {unit}")
        except Exception as exc:
            self.say(run, f"Surface rebuild failed · {exc}", failed=True)
        finally:
            self.finish_build()

    def build_frame_depth(self, run, index, methods):
        import replay_depth
        finished, errors = [], []
        try:
            for method in methods:
                label = replay_depth.LABELS[method]
                self.say(run, f"Generating {label} depth for every saved frame")
                try:
                    replay_depth.build(run, method, index, lambda message: self.say(run, message))
                    finished.append(label)
                except Exception as exc:
                    errors.append(f"{label}: {exc}")
        finally:
            parts = (["Depth ready · " + ", ".join(finished)] if finished else []) + errors
            self.say(run, " · ".join(parts), failed=bool(errors))
            self.finish_build()

    def train_gaussians(self, run, model, target, steps=1500, dense_seed=True):
        try:
            result = gaussian_map.build(run, model, target, os.getenv("ROOM_SURVEY_BRUSH"), steps, dense_seed)
            self.say(run, f"Gaussian map ready · {result['test_views']} evaluation images")
        except Exception as exc:
            self.say(run, f"Gaussian mapping failed · {exc}", failed=True)
        finally:
            self.changed(run)
            self.finish_build()

    def build_gaussian_geometry(self, run, model, root, clearance_map, params=None):
        def progress(message):
            self.say(run, message)

        try:
            if clearance_map:
                import clearance
                result = clearance.build(run, model, root, progress, params)
                progress(f"Walk clearance ready · {len(result['frames'])} located frames")
            else:
                import gaussian_mesh
                result = gaussian_mesh.build(run, model, root, progress, params)
                progress(f"Gaussian mesh ready · {result['triangles']:,} triangles")
        except Exception as exc:
            label = "Walk clearance" if clearance_map else "Gaussian mesh"
            self.say(run, f"{label} failed · {exc}", failed=True)
        finally:
            self.changed(run)
            self.finish_build()

    def build_room_surfaces(self, run, model, method, params):
        try:
            import room_surfaces
            report = room_surfaces.build(run, model, method, lambda message: self.say(run, message), params)
            rooms.set_floor(run, model, report["level"])
            self.say(run, f"Surfaces ready · {report['triangles']:,} triangles from {report['photos']} photos")
        except Exception as exc:
            self.say(run, f"Surfaces failed · {exc}", failed=True)
        finally:
            self.changed(run)
            self.finish_build()

    def train_lingbot(self, run, model, target, stride=8):
        try:
            cache = Path.home() / "Library/Caches/RoomSurvey/lingbot"
            with tempfile.TemporaryDirectory(dir=run, prefix=".lingbot-") as tmp:
                stage = Path(tmp)
                gaussian_map.export_droid(run, model, stage/"rectified")
                proc = subprocess.run([str(cache/"env/bin/python"), str(HERE/"lingbot_apple.py"),
                    str(stage/"rectified"), str(cache/"lingbot-map.pt"), str(stage/"result"), "--stride", str(stride)],
                    env=dict(os.environ,PYTHONPATH=str(cache/"source"),PYTORCH_ENABLE_MPS_FALLBACK="1"),
                    stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
                if proc.returncode:
                    raise ValueError(proc.stderr.strip().splitlines()[-1] if proc.stderr.strip() else "Inference exited early")
                (stage/"result").rename(target)
            self.say(run, "LingBot-Map reconstruction ready")
        except Exception as exc:
            self.say(run, f"LingBot-Map failed · {exc}", failed=True)
        finally:
            self.changed(run)
            self.finish_build()

    def runs(self):
        return sorted((p.name for p in self.root.iterdir()
                       if not p.name.startswith(".") and not p.is_symlink()
                       and (p/"timestamps.csv").is_file()), reverse=True)

    def saved_walk(self, name):
        if name not in self.runs():
            raise ValueError("Select a saved walk.")
        return self.root / name

    def finished_walk(self, name):
        run = self.saved_walk(name)
        if (run == self.run and self.log) or self.working(run) or name in self.rooms.builder.wanted:
            raise ValueError("Wait for this walk to finish.")
        return run

    def delete(self, name):
        run = self.finished_walk(name)
        trash = self.root / ".trash"
        trash.mkdir(exist_ok=True)
        trashed = trash / f"{name}-{uuid.uuid4().hex[:8]}"
        run.rename(trashed)
        self.progress.pop(name, None)
        if self.run == run:
            self.run = None
            self.count = 0
            self.keys = []
            self.refs = {}
            self.locator_key = None
        self.version += 1
        self.message = f"Moved {name} to survey trash"
        return trashed.name

    def restore(self, trashed):
        """Take a walk back out of the trash."""
        folder = self.root/".trash"/str(trashed)
        name = str(trashed)[:-9]
        if not re.fullmatch(r"[A-Za-z0-9_.\-]+-[0-9a-f]{8}", str(trashed)) or not (folder/"timestamps.csv").is_file():
            raise ValueError("That walk is no longer in the trash.")
        if (self.root/name).exists():
            raise ValueError("A walk with that name is already there.")
        folder.rename(self.root/name)
        self.version += 1
        self.message = f"Took {name} back from the trash"

    def load(self, name):
        if self.log:
            raise ValueError("Finish the recording to open another room.")
        if name not in self.runs():
            raise ValueError("Select a saved walk.")
        self.run = self.root / name
        self.keys = []
        self.count = 0
        last = -1000000
        for row in (self.run/"timestamps.csv").read_text().splitlines()[1:]:
            filename, stamp = row.split(",")[:2]
            if not (self.run/"frames"/filename).is_file():
                continue
            self.count += 1
            if int(stamp)-last >= self.view_interval_us:
                self.keys.append(filename)
                last = int(stamp)
        ref = self.run/"reference.json"
        self.refs = json.loads(ref.read_text()) if ref.exists() else {}
        self.version += 1
        self.message = (self.progress.get(name) or {}).get("message", "") if self.working(self.run) else "Opened saved walk"

    def state(self):
        fresh = bool(self.latest and time.monotonic()-self.arrival < 3)
        following = None
        if self.log:
            f = self.following
            following = dict(state="starting") if not f else dict(
                {k: v for k, v in f.items() if k not in ("lost", "since")}, state="lost" if f["lost"] else "following",
                seconds=round(time.monotonic()-f["since"], 1))
        elapsed = (self.range_stats[-1][0]-self.range_stats[0][0])*1e-9 if len(self.range_stats)>1 else 0
        return dict(connection=self.connection, fresh=fresh,
                    tofHz=round((len(self.range_stats)-1)/elapsed,1) if fresh and elapsed else None,
                    tofValidPercent=round(100*sum(ok for _,ok in self.range_stats)/len(self.range_stats))
                                    if fresh and self.range_stats else None,
                    motionFresh=bool(self.motion_arrival and time.monotonic()-self.motion_arrival < 1),
                    tofRaw=self.tof[-1] if self.tof and self.tof[-1] >= 0 else None,
                    fps=round(self.rate,1), recording=bool(self.log), run=self.run.name if self.run else None,
                    frames=self.count, keys=len(self.keys), busy=self.busy, message=self.message,
                    seconds=round((self.stamp-self.recording_from)/1e6, 1) if self.log and self.recording_from else 0,
                    following=following, firstMap=self.device["live_first_build"],
                    hasPreviousMap=bool(self.run and (self.run/"previous-photo-map.json").is_file()),
                    buildingWalks=([self.building.name] if self.building else []) +
                                  [job[0].name for job in self.build_queue],
                    camera=[self.device["camera_width"], self.device["camera_height"]],
                    version=self.version, notesVersion=self.notes_version, refs=self.refs, samples=len(self.samples), calibrated=self.calib.exists(),
                    hasMap=bool(self.run and (self.run/"survey.json").exists()),
                    droneFixes=self.fix_state())

    def fix_state(self):
        f, last = self.fixer, self.fix_last or {}
        if not f:
            return dict(on=False)
        return dict(on=True, walk=getattr(self, "fix_walk", None), tried=f.n, located=f.located,
                    sent=self.fix_sender.sent if self.fix_sender else 0, status=last.get("status"),
                    xyz=[round(v, 2) for v in last["xyz"]] if last.get("xyz") else None,
                    psiDeg=round(math.degrees(last["psi"]), 1) if last.get("psi") is not None else None,
                    inliers=last.get("inliers"))

    def fix_worker(self):
        while True:
            self.fix_event.wait(); self.fix_event.clear()
            with self.lock:
                fixer, sender, frame = self.fixer, self.fix_sender, self.fix_frame
                self.fix_frame = None
            if not fixer or not frame:
                continue
            try:
                r = fixer.fix(frame[0], frame[1], self.attitudes)
                if r.get("line"):
                    sender.send(r["line"])
            except Exception as exc:                   # (a bad picture, the network: say so, carry on)
                r = dict(status=f"Failed: {exc}")
            with self.lock:
                self.fix_last = r

    def drone_fixes(self, body):
        if not body.get("on"):
            self.fixer, self.fix_sender, self.fix_last = None, None, {}
            self.message = "Fixes to the drone stopped"
            return
        if not self.run or not (self.run/"survey.json").is_file():
            raise ValueError("Open the walk whose map the drone flies in.")
        model = json.loads((self.run/"survey.json").read_bytes())
        fixer = drone_fixes.Fixer(self.run, model, self.device["camera_turn_deg"])
        self.fix_sender = drone_fixes.Sender(str(self.pi).split("@")[-1])
        self.fixer, self.fix_last = fixer, {}
        self.fix_walk = self.run.name
        self.message = f"Fixes to the drone: its pictures placed in {self.run.name}'s map"

    def place(self, run, version, jpeg, minimum):
        """Where on a walk's saved map a picture was taken."""
        with self.locator_lock:
            key = (run,version)
            if self.locator_key != key:
                model = json.loads((run/"survey.json").read_text())
                if not model.get("feature_index"):
                    raise ValueError("Use Rebuild to index this older walk.")
                self.locator = Locator(run, model)
                self.locator_key = key
            return self.locator.locate(jpeg, minimum)

    def locate(self, body):
        with self.lock:
            run = self.run
            if not run or self.working(run) or self.log or not (run/"survey.json").exists():
                raise ValueError("Open a finished reference walk first.")
            if body.get("run") != run.name:
                raise ValueError("Reference walk changed.")
            version = self.version
            source = body.get("source")
            if source == "live":
                if not self.state()["fresh"]:
                    raise ValueError("Waiting for a fresh camera frame.")
                stamp, jpeg = self.stamp, self.latest
            elif source == "replay":
                frame = int(body["frame"])
                if not 0 <= frame < self.count:
                    raise ValueError("Frame outside this walk.")
                stamp = frame
                jpeg = (run/"frames"/f"{frame:07}.jpg").read_bytes()
            else:
                raise ValueError("Choose live camera or replay.")
        result = self.place(run, version, jpeg, max(8,min(100,int(body.get("minimum",12)))))
        return dict(result,run=run.name,version=version,source=source,stamp=stamp,
                    image=base64.b64encode(jpeg).decode())

    def action(self, action, body):
        if action == "floor-map":
            return self.floor_maps.handle(self, body)
        if action == "locate":
            return self.locate(body)
        if action == "range":
            address = int(body["address"])
            with self.lock:
                if address == self.device["tof_address"] and self.state()["fresh"] and self.tof:
                    if self.tof[-1] < 0:
                        raise ValueError("TOF250 unavailable on the live stream")
                    return dict(raw=self.tof[-1], pi_read_ns=self.tof[1])
            if address not in [o[0] for o in next(p for p in DEVICE_PARAMS if p["key"] == "tof_address")["options"]]:
                raise ValueError("Unsupported TOF250 address")
            try:
                proc = subprocess.run(["ssh","-T","-o","BatchMode=yes","-o","ConnectTimeout=4",
                                      self.pi,f"python3 - {address}"], input=(HERE/"tof_probe.py").read_bytes(),
                                      capture_output=True,timeout=15)
            except subprocess.TimeoutExpired as e:
                raise ValueError("Range probe timed out") from e
            if proc.returncode:
                raise ValueError(proc.stderr.decode(errors="replace").strip().splitlines()[-1] if proc.stderr else "Range probe failed")
            return json.loads(proc.stdout)
        extra = {}
        with self.lock:
            if action == "connect":
                self.connect()
            elif action == "rename":
                rooms.rename(self.saved_walk(body["name"]), body.get("title"))
                self.changed()
            elif action == "restore":
                self.restore(body["trashed"])
            elif action == "level":
                run = self.finished_walk(body["name"])
                rooms.set_level(run, (self.model(run) or {}).get("feature_index"), body.get("rotation"))
                self.changed()
            elif action == "world-sent":
                run = self.saved_walk(body["name"])
                self.rooms.sent(run, list_presets(self.presets))
                self.changed()
            elif action == "build-result":
                run = self.finished_walk(body["name"])
                preset = next((p for p in list_presets(self.presets) if p["name"] == body.get("preset")), None)
                if not preset or not preset.get("result"):
                    raise ValueError("Unknown result.")
                self.rooms.builder.start(run, preset)
            elif action == "disconnect":
                if self.log:
                    self.stop()
                if self.process:
                    self.process.terminate()
                    self.process = None
                self.connection, self.latest, self.stamp = "Disconnected", None, 0
            elif action == "start":
                self.start(body.get("level"))
            elif action == "stop":
                self.stop()
            elif action in ("A","B","metres"):
                self.mark(action,float(body.get("metres") or 0))
            elif action == "cancel-marks":
                self.mark("cancel")
            elif action == "load":
                self.load(body["name"])
            elif action == "delete":
                extra["trashed"] = self.delete(body["name"])
            elif action == "replay-baseline":
                if self.log or not self.run or self.run.name != body.get("run") or self.working(self.run):
                    raise ValueError("Wait for this walk to finish.")
                model = json.loads((self.run/"survey.json").read_bytes())
                positions = {p["frame"]: np.asarray(p["xyz"]) for p in model["poses"]}
                a, b = body.get("A"), body.get("B")
                distance = float(body.get("metres") or 0)
                if a not in positions or b not in positions or np.linalg.norm(positions[a]-positions[b]) < 1e-5:
                    raise ValueError("Choose two distinct mapped camera positions.")
                if not math.isfinite(distance) or distance <= 0:
                    raise ValueError("Enter the measured camera separation in metres.")
                self.refs = {"A": a, "B": b, "metres": distance}
                atomic_json(self.run/"reference.json", self.refs)
                self.schedule(model.get("streams", STREAMS), model.get("params"))
            elif action == "build-frame-depth":
                import replay_depth
                if self.busy or self.log or not self.run or self.run.name != body.get("run"):
                    raise ValueError("Choose an idle, finished walk.")
                index, method = body.get("index"), body.get("method")
                if json.loads((self.run/"survey.json").read_bytes()).get("feature_index") != index:
                    raise ValueError("Reopen the camera map.")
                if method == "all":
                    methods = [key for key, result in replay_depth.inventory(self.run, index).items()
                               if result["available"] and not result["complete"] and not result["running"]]
                else:
                    replay_depth.output(self.run,index,method)
                    if method == "gaussian" and not (gaussian_map.artifact_dir(self.run,index)/"gaussians.ply").is_file():
                        raise ValueError("Build Gaussian mapping for this walk first.")
                    methods = [method]
                if methods:
                    self.building = self.run
                    self.message = "Generating depth for every saved frame"
                    threading.Thread(target=self.build_frame_depth,args=(self.run,index,methods),daemon=True).start()
            elif action == "sensor-settings":
                if self.busy or self.log or not self.run or self.run.name != body.get("run"):
                    raise ValueError("Choose an idle, finished walk.")
                values = node_params.validate(SENSOR_PARAMS, body.get("values"))
                atomic_json(self.run / "sensors.json", values)
                if body.get("default") is True:
                    atomic_json(self.root / "sensors.json", values)
                    self.live_sensors = values
                self.version += 1
                self.message = "Sensor settings saved for this walk" + (" and new walks" if body.get("default") is True else "")
            elif action == "sample":
                if self.log or not self.state()["fresh"]:
                    raise ValueError("Use the live preview before starting a walk.")
                pixels = corners(self.latest, self.board())
                if any(np.mean(np.linalg.norm(pixels-s,axis=2)) < 12 for s in self.samples):
                    raise ValueError("Change the board position or tilt before adding another view.")
                self.samples.append(pixels)
            elif action == "drone-fixes":
                self.drone_fixes(body)
            elif action == "device-settings":
                if self.log:
                    raise ValueError("Finish the recording before changing device settings.")
                values = node_params.validate(DEVICE_PARAMS, body.get("values"))
                if (values["board_columns"], values["board_rows"]) != self.board():
                    self.samples.clear()
                atomic_json(self.root / "device.json", values)
                self.device = values
                self.message = "Device settings saved" + (" · reconnect the camera to apply" if self.process else "")
            elif action == "reset-samples":
                self.samples.clear()
            elif action == "calibrate":
                if self.log:
                    raise ValueError("Finish the recording before changing calibration.")
                calibration = solve(self.samples, self.board(), (self.device["camera_width"], self.device["camera_height"]))
                atomic_json(self.calib,calibration)
                self.message = f"Calibration saved · {calibration['rms_px']:.2f} px RMS"
            else:
                raise ValueError("Unknown command")
            return dict(self.state(), **extra)


class Handler(BaseHTTPRequestHandler):
    @property
    def origins(self):
        """Page origins added with --origin."""
        return getattr(self.server, "origins", ())

    def own_origin(self):
        return "http://" + self.headers.get("Host", "")

    def origin_allowed(self):
        """No Origin header (the page's own requests), or a page allowed to use this server (companion.py)."""
        origin = self.headers.get("Origin")
        return origin is None or companion.origin_ok(origin, self.own_origin(), self.origins)

    def send(self, data, mime, code=200, filename=None):
        self.send_response(code)
        self.send_header("Content-Type",mime)
        self.send_header("Content-Length",str(len(data)))
        self.send_header("Cache-Control","no-store")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        for header in companion.cors_headers(self.headers.get("Origin"), self.own_origin(), self.origins):
            self.send_header(*header)
        if urlsplit(self.path).path == "/lingbot-artifact":
            self.send_header("Content-Security-Policy", "frame-ancestors " + companion.frame_ancestors(self.origins))
        else:
            self.send_header("X-Frame-Options", "DENY")
        if filename:
            self.send_header("Content-Disposition", "attachment; filename*=UTF-8''" + quote(filename, safe=""))
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def local_host(self):
        return self.headers.get("Host") in (f"127.0.0.1:{self.server.server_port}",
                                           f"localhost:{self.server.server_port}")

    def download_walk(self, name):
        with tempfile.TemporaryFile() as output:
            try:
                with survey.lock:
                    run = survey.finished_walk(name)
                    with ZipFile(output, "w") as archive:
                        for folder, _, files in os.walk(run):
                            for filename in sorted(files):
                                path = Path(folder) / filename
                                if not path.is_symlink() and path.is_file():
                                    archive.write(path, path.relative_to(run.parent).as_posix())
            except (ValueError, OSError) as exc:
                return self.send(str(exc).encode(), "text/plain; charset=utf-8", 400)
            size = output.tell()
            output.seek(0)
            self.send_response(200)
            self.send_header("Content-Type", "application/zip")
            self.send_header("Content-Length", str(size))
            self.send_header("Content-Disposition", "attachment; filename*=UTF-8''" + quote(name + ".zip", safe=""))
            self.send_header("Cache-Control", "no-store")
            for header in companion.cors_headers(self.headers.get("Origin"), self.own_origin(), self.origins):
                self.send_header(*header)
            self.end_headers()
            try:
                shutil.copyfileobj(output, self.wfile)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def do_OPTIONS(self):
        headers = companion.preflight_headers(self.headers.get("Origin"), self.own_origin(), self.origins,
                                              self.headers.get("Access-Control-Request-Private-Network") == "true")
        if not self.local_host() or headers is None:
            return self.send(b"Not allowed", "text/plain", 403)
        self.send_response(204)
        for header in headers:
            self.send_header(*header)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        if not self.local_host() or not self.origin_allowed():
            return self.send(b"Local dashboard required", "text/plain", 403)
        url = urlsplit(self.path)
        path = url.path
        files = {"/":"index.html","/index.html":"index.html","/api.js":"api.js","/app.js":"app.js","/look.js":"look.js","/replay-path.js":"replay-path.js","/target.html":"target.html","/ui.js":"ui.js","/pipeline-data.js":"pipeline-data.js","/graph.js":"graph.js","/gaussian-mesh-view.js":"gaussian-mesh-view.js","/gaussian-view.js":"gaussian-view.js","/depth-worker.js":"depth-worker.js","/ui.css":"ui.css","/target":"target.html"}
        if path in files:
            p = HERE / files[path]
            return self.send(p.read_bytes(), {".html":"text/html; charset=utf-8",".css":"text/css",".js":"text/javascript"}[p.suffix])
        # LiftLab's tokens and components, which the page shares (../css/ beside survey/, as on LiftLab's site).
        if path in ("/css/tokens.css", "/css/base.css", "/css/components.css"):
            return self.send((HERE.parent/"css"/path.removeprefix("/css/")).read_bytes(), "text/css")
        if path == "/live/state":
            return self.send(json.dumps(survey.flights.state(), separators=(",", ":")).encode(), "application/json")
        if path in ("/live/surfaces", "/live/ground"):
            query = {k: v[0] for k, v in parse_qs(url.query).items()}
            try:
                flight = survey.flights.of(query.get("id"))
                return self.send(getattr(flight, path[6:])(int(query.get("since", 0)), int(query.get("age", -1))), "application/octet-stream")
            except ValueError as exc:
                return self.send(str(exc).encode(), "text/plain", 404)
        if path == "/surfaces-artifact":
            query = {k: v[0] for k, v in parse_qs(url.query).items()}
            with survey.lock:
                run = survey.run if survey.run and not survey.log and query.get("run") == survey.run.name else None
            folder, name = query.get("surfaces", ""), query.get("file", "")
            if run and re.fullmatch(r"room-surfaces-v1-[0-9a-z-]+", folder) and name in ("mesh.ply", "report.json") \
                    and (run/folder/name).is_file():
                return self.send((run/folder/name).read_bytes(), "application/json" if name == "report.json" else "application/octet-stream",
                                 filename=None if name == "report.json" else "surfaces.ply")
            return self.send(b"Surfaces unavailable","text/plain",404)
        if path in ("/gaussian-artifact","/lingbot-artifact"):
            query = parse_qs(url.query)
            with survey.lock:
                run = survey.run
                if not run or survey.log or query.get("run") != [run.name]:
                    return self.send(b"Select a finished walk","text/plain",404)
            name = query.get("file",[""])[0]
            suffix = query.get("variant",[""])[0]
            if not re.fullmatch(r"[0-9a-f]{0,8}", suffix):
                return self.send(b"Invalid variant","text/plain",400)
            allowed = re.fullmatch(r"mesh-v1(-[0-9a-f]{8})?/(mesh\.ply|report\.json)", name) or name in ("report.json","cloud.ply","gaussians.ply",
                               "clearance-v1/report.json","clearance-v1/grid.npz") or re.fullmatch(r"clearance-v1/navmap(-[0-9a-f]{8})?\.dmp", name) or re.fullmatch(
                r"(reference/[0-9]{7}\.jpg|renders/[0-9]{7}\.png)",name)
            if path == "/lingbot-artifact":
                if name in ("view.html","cloud.ply","trajectory.json","predictions.npz"):
                    try:
                        index = ai_surfaces.index_path(run,query.get("index",[""])[0]).stem
                        file = run/("lingbot-v1-"+index+(f"-{suffix}" if suffix else ""))/name
                        mime = {".html":"text/html",".json":"application/json"}.get(file.suffix,"application/octet-stream")
                        return self.send(file.read_bytes(), mime, filename=name if mime == "application/octet-stream" else None)
                    except (ValueError,OSError):
                        pass
                return self.send(b"LingBot-Map result unavailable","text/plain",404)
            if name == "tof-evidence.json":
                try:
                    index = query.get("index", [""])[0]
                    root = gaussian_map.artifact_dir(run, index)
                    model = json.loads((run/"survey.json").read_bytes())
                    if model.get("feature_index") != index:
                        raise ValueError("The camera map changed. Reopen the walk.")
                    from gaussian_mesh import saved_range_evidence
                    chosen = query.get("mesh", ["mesh-v1"])[0]
                    if not re.fullmatch(r"mesh-v1(-[0-9a-f]{8})?", chosen):
                        raise ValueError("Unknown mesh")
                    evidence = saved_range_evidence(run, model, root/chosen/"mesh.ply")
                    return self.send(json.dumps(evidence, allow_nan=False).encode(), "application/json")
                except FileNotFoundError:
                    return self.send(b"Build Mesh first.", "text/plain", 404)
                except (ValueError, KeyError, OSError, ImportError) as exc:
                    return self.send(str(exc).encode(), "text/plain", 400)
            if allowed:
                try:
                    root = gaussian_map.artifact_dir(run,query.get("index",[""])[0],suffix)
                    file = root/name
                    if name.startswith("clearance-v1/"):
                        import clearance
                        chosen = query.get("clearance", [""])[0]
                        folder = root/chosen if re.fullmatch(r"clearance-v1-[0-9a-f]{16}", chosen) else clearance.artifact_dir(run, root)
                        file = folder/file.name
                    mime = {".ply":"application/octet-stream",".json":"application/json",
                            ".jpg":"image/jpeg",".png":"image/png",".npz":"application/octet-stream",".dmp":"application/octet-stream"}[file.suffix]
                    return self.send(file.read_bytes(), mime,
                                     filename=file.name if mime == "application/octet-stream" else None)
                except (ValueError,OSError):
                    pass
            return self.send(b"Gaussian map unavailable","text/plain",404)
        if path.startswith("/depth-assets/"):
            name = path.removeprefix("/depth-assets/")
            if name not in depth_assets.FILES:
                return self.send(b"Unknown asset","text/plain",404)
            try:
                asset = depth_assets.asset(name)
                mime = {".mjs":"text/javascript",".wasm":"application/wasm",".onnx":"application/octet-stream"}
                return self.send(asset.read_bytes(), mime[asset.suffix])
            except (OSError,ValueError,subprocess.SubprocessError) as exc:
                return self.send(str(exc).encode(),"text/plain",503)
        if path == "/device-settings":
            return self.send(json.dumps(dict(params=DEVICE_PARAMS, values=survey.device)).encode(), "application/json")
        if path == "/source":
            query = parse_qs(url.query)
            try:
                text = operators.source_text(query.get("file", [""])[0], query.get("name", [None])[0])
            except (ValueError, OSError, TypeError) as exc:
                return self.send(str(exc).encode(), "text/plain; charset=utf-8", 404)
            return self.send(text.encode(), "text/plain; charset=utf-8")
        if path == "/operators":
            return self.send(json.dumps(operators.catalog()).encode(), "application/json")
        if path == "/presets":
            return self.send(json.dumps(list_presets(survey.presets)).encode(), "application/json")
        if path in ("/frame-depth.png","/frame-depth-status","/frame-depth-sample", "/frame-depth.bin"):
            import replay_depth
            query = parse_qs(url.query)
            run = survey.run
            if not run or query.get("run") != [run.name] or survey.log:
                return self.send(b"Select a finished walk","text/plain",404)
            method = query.get("method",[""])[0]
            try:
                index = query.get("index",[""])[0]
                if path == "/frame-depth-status" and method == "all":
                    return self.send(json.dumps(replay_depth.inventory(run,index)).encode(),"application/json")
                dest = replay_depth.output(run,index,method)
                if path == "/frame-depth-status":
                    manifest = dest/"complete.json"
                    status = json.loads(manifest.read_bytes()) if manifest.exists() else {"saved":sum(1 for _ in dest.glob("*.npy"))}
                    profile = dest/"benchmark.json"
                    if profile.is_file():
                        status["benchmark"] = json.loads(profile.read_bytes())
                    status.update(replay_depth.inventory(run,index)[method])
                    return self.send(json.dumps(status).encode(),"application/json")
                frame = query.get("frame",[""])[0]
                if re.fullmatch(r"[0-9]{7}\.jpg",frame):
                    array_path = dest/(frame[:-4]+".npy")
                    if path == "/frame-depth.bin":
                        depth = np.load(array_path, allow_pickle=False).astype("<f4", copy=False)
                        height, width = depth.shape
                        return self.send(struct.pack("<II", width, height) + depth.tobytes(), "application/octet-stream")
                    if path == "/frame-depth-sample":
                        depth = np.load(array_path, mmap_mode="r", allow_pickle=False)
                        height,width = depth.shape
                        x = int(query.get("x",[width//2])[0])
                        y = int(query.get("y",[height//2])[0])
                        if not (0 <= x < width and 0 <= y < height):
                            raise ValueError("Outside depth frame")
                        value = float(depth[y,x])
                        sample = dict(width=width,height=height,x=x,y=y,value=value if math.isfinite(value) else None)
                        return self.send(json.dumps(sample).encode(),"application/json")
                    return self.send(replay_depth.preview(array_path,method),"image/png")
            except (ValueError,OSError):
                pass
            return self.send(b"Depth unavailable for this frame","text/plain",404)
        if path in ("/depth-cache","/depth-input.jpg","/depth-preview.png"):
            query = parse_qs(url.query)
            with survey.lock:
                run = survey.run
                if not run or run.name != query.get("run",[""])[0] or survey.log:
                    return self.send(b"Select a finished walk","text/plain",404)
            frame = query.get("frame",[""])[0]
            index = query.get("index",[""])[0]
            if path == "/depth-cache":
                try:
                    return self.send(json.dumps(ai_surfaces.cached_frames(run,index)).encode(),"application/json")
                except (ValueError,OSError):
                    return self.send(b"Invalid camera map","text/plain",400)
            if re.fullmatch(r"[0-9]{7}\.jpg",frame):
                try:
                    if path == "/depth-input.jpg":
                        return self.send(ai_surfaces.rectified_jpeg(run,index,frame),"image/jpeg")
                    return self.send(ai_surfaces.preview_png(run,index,frame),"image/png")
                except (ValueError,OSError,KeyError):
                    pass
            return self.send(b"Depth view unavailable","text/plain",404)
        if path == "/rooms":
            return self.send(json.dumps(survey.rooms.list(list_presets(survey.presets)), allow_nan=False).encode(),
                             "application/json")
        if path == "/photo.jpg":
            name = parse_qs(url.query).get("run", [""])[0]
            if name in survey.runs():
                run = survey.root/name
                chosen = rooms.photo(run, survey.model(run))
                if chosen:
                    return self.send(chosen.read_bytes(), "image/jpeg")
            return self.send(b"No photo", "text/plain", 404)
        if path == "/walk.zip":
            return self.download_walk(parse_qs(url.query).get("run", [""])[0])
        if path in ("/timeline", "/recording-tables", "/sensor-settings", "/recorded.jpg"):
            query = parse_qs(url.query)
            with survey.lock:
                run = survey.run
                if not run or run.name != query.get("run", [""])[0] or survey.log:
                    return self.send(b"Select a finished walk", "text/plain", 404)
            try:
                if path == "/recording-tables":
                    tables = read_recording_tables(run)
                    tables["sensors.json"] = [sensor_settings(run)]
                    return self.send(json.dumps(tables, allow_nan=False).encode(), "application/json")
                if path == "/timeline":
                    return self.send(json.dumps(read_timeline(run), allow_nan=False).encode(), "application/json")
                if path == "/sensor-settings":
                    return self.send(json.dumps(sensor_settings(run)).encode(), "application/json")
                frame = query.get("frame", [""])[0]
                if re.fullmatch(r"[0-9]{7}\.jpg", frame):
                    return self.send((run / "frames" / frame).read_bytes(), "image/jpeg")
            except OSError:
                pass
            return self.send(b"Recording data unavailable", "text/plain", 404)
        data, mime, code, filename = b"Unavailable", "text/plain", 404, None
        with survey.lock:
            if path == "/state":
                data, mime, code = json.dumps(survey.state()).encode(), "application/json", 200
            elif path == "/runs":
                data, mime, code = json.dumps(survey.runs()).encode(), "application/json", 200
            elif path == "/preview.jpg" and survey.latest:
                data, mime, code = survey.latest, "image/jpeg", 200
            elif path == "/followed.jpg" and survey.follower and survey.follower.last_picture:
                data, mime, code = survey.follower.last_picture, "image/jpeg", 200
            elif path == "/survey.json" and survey.run and (survey.run/"survey.json").exists():
                model = json.loads((survey.run/"survey.json").read_bytes())
                model.pop("submaps", None)
                model.pop("components", None)
                if "download" not in parse_qs(url.query):
                    model["map_settings"] = operators.map_settings(model)
                    saved = rooms.notes(survey.run)
                    model["level_by_hand"] = (saved.get("level") or {}).get(model.get("feature_index"))
                    model["level_by_floor"] = rooms.floor_level(model, saved)
                data, mime, code = json.dumps(model).encode(), "application/json", 200
                if "download" in parse_qs(url.query):
                    filename = "room-survey.json"
        self.send(data, mime, code, filename)

    def do_POST(self):
        try:
            if not self.local_host():
                raise ValueError("Local dashboard required")
            if not self.origin_allowed():
                raise ValueError("Local dashboard required")
            size = int(self.headers.get("Content-Length","0"))
            if self.path == "/live/say" and self.headers.get("Content-Type") == "application/octet-stream":   # (what a page's drone says, its pictures too)
                if not 0 < size <= 8_000_000:
                    raise ValueError("Invalid word")
                return self.send(json.dumps(survey.flights.say(self.rfile.read(size)), separators=(",",":")).encode(), "application/json")
            if self.headers.get("Content-Type") != "application/json":
                raise ValueError("Expected JSON")
            limit = {"/operator":64_000_000, "/save-preset":2_000_000,
                     "/live/start":20_000}.get(self.path, 2048)
            if not 0 < size <= limit:
                raise ValueError("Invalid command")
            body = json.loads(self.rfile.read(size))
            if self.path == "/operator":
                return self.send(json.dumps(operators.execute(survey, body), separators=(",",":"), allow_nan=False).encode(),
                                 "application/json")
            if self.path in ("/save-preset", "/delete-preset"):
                return self.send(json.dumps(change_preset(survey.presets, body, self.path == "/delete-preset")).encode(),
                                 "application/json")
            if self.path in ("/live/start", "/live/stop", "/live/goal", "/live/camera"):
                return self.send(json.dumps(getattr(survey.flights, self.path[6:])(body)).encode(), "application/json")
            result = survey.action(self.path.removeprefix("/"),body)
            self.send(json.dumps(result).encode(),"application/json")
        except (ValueError, OSError, KeyError) as exc:
            self.send(json.dumps({"error":str(exc)}).encode(),"application/json",400)

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--pi", default=None, help="Override the Pi SSH destination from the device settings")
    ap.add_argument("--port", type=int, default=8779)
    ap.add_argument("--origin", action="append", default=[], metavar="URL",
                    help="Another web page origin allowed to use this server, besides LiftLab's site and localhost pages")
    ap.add_argument("--output", type=Path, default=HERE.parent/"captures"/"room-surveys",
                    help="Walks and settings; LiftLab's captures/room-surveys by default")
    config = ap.parse_args()
    sfm.logging.minloglevel = 2
    survey = Survey(config.output,config.pi)
    server = ThreadingHTTPServer(("127.0.0.1",config.port),Handler)
    server.origins = tuple(o.rstrip("/") for o in config.origin)
    print(f"Room survey at http://127.0.0.1:{config.port}", flush=True)
    for name in ("SIGTERM", "SIGHUP"):               # (its window closed: what follows still happens)
        signal.signal(getattr(signal, name), lambda *_: sys.exit(0))
    try:
        server.serve_forever()
    finally:
        survey.flights.close()
        if survey.process:
            survey.process.terminate()
        server.server_close()
