"""The saved walks as rooms: a name, a photo, what has been built from each, and the one step to take next.

What a room can show comes from the presets that carry a `result` ({"label", "about", "order", "next"}): a preset file
with one appears in every room by itself. A result is ready when every server step of its graph has its output saved,
needs something when the first missing step says so (operators.py `needs`), and can be built otherwise.

A room's own notes are in its folder's walk.json: name, a level set by hand ({feature_index: rotation}), the level of the
floor its surfaces found ({map, level}) and whether its world went to LiftLab (the feature_index it had, and whether
the room had its surfaces by then: a world made of points alone is made again once there are some).
"""
from datetime import datetime
import csv
import json
import math
import re
import threading
import time

import gaussian_map
import operators
import replay_depth
import room_surfaces

NOTES = "walk.json"
NAME_LENGTH = 60


def notes(run):
    try:
        value = json.loads((run/NOTES).read_text())
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def note(run, **changes):
    """Write some of a room's notes; None takes one away."""
    value = {k: v for k, v in {**notes(run), **changes}.items() if v is not None}
    tmp = run/(NOTES + ".tmp")
    tmp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False))
    tmp.replace(run/NOTES)


def rename(run, name):
    if not isinstance(name, str) or len(name.strip()) > NAME_LENGTH:
        raise ValueError(f"A name has up to {NAME_LENGTH} characters.")
    note(run, name=name.strip() or None)


def set_level(run, index, rotation):
    """A level set by hand for one map: a rotation matrix, or None to go back to the map's own."""
    if not isinstance(index, str) or not index:
        raise ValueError("Build the map first.")
    if rotation is not None:
        rows = rotation if isinstance(rotation, list) and len(rotation) == 3 else []
        if len(rows) != 3 or any(not isinstance(r, list) or len(r) != 3 or
                                 any(type(v) not in (int, float) or not math.isfinite(v) for v in r) for r in rows):
            raise ValueError("A level is a rotation.")
        for i in range(3):
            for j in range(3):
                if abs(sum(rows[i][k]*rows[j][k] for k in range(3)) - (i == j)) > 1e-3:
                    raise ValueError("A level is a rotation.")
        a, b, c = rows
        if a[0]*(b[1]*c[2] - b[2]*c[1]) - a[1]*(b[0]*c[2] - b[2]*c[0]) + a[2]*(b[0]*c[1] - b[1]*c[0]) < 0:
            raise ValueError("A level is a rotation.")                                        # (a mirror)
    levels = {k: v for k, v in (notes(run).get("level") or {}).items() if k != index}
    if rotation is not None:
        levels[index] = rotation
    note(run, level=levels or None)


def set_floor(run, model, rotation):
    """The level that lays the floor flat, as the surfaces found it (None: they found no floor)."""
    note(run, floor=dict(map=room_surfaces.map_key(model), level=rotation) if rotation else None)


def floor_level(model, saved):
    """The floor's level for this very map, or None."""
    floor = saved.get("floor") or {}
    return floor.get("level") if floor and floor.get("map") == room_surfaces.map_key(model) else None


def marks(run):
    """The two marked ends of a measured distance: {A, B, metres}, or as many of them as were marked."""
    try:
        value = json.loads((run/"reference.json").read_text())
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


# Results ---------------------------------------------------------------------------------------------------------------

def result_presets(presets):
    return sorted((p for p in presets if isinstance(p.get("result"), dict) and p["result"].get("label")),
                  key=lambda p: (p["result"].get("order", 1000), p["name"]))


def settings(preset, node):
    """A node's parameters as the page resolves them: its own, a preset control's, else the operator's default."""
    operator = operators.OPERATORS_BY_ID[node["op"]]
    controls = {c.get("key"): c for c in preset.get("controls") or []}
    own = {c.get("key"): c for c in node.get("controls") or []}
    values = {}
    for p in operator["params"]:
        value = (node.get("settings") or {}).get(p["key"])
        if isinstance(value, dict) and isinstance(value.get("var"), str):
            key = value["var"]
            control = controls.get(key) or {}
            source = control.get("options_from")
            value = (preset.get("values") or {}).get(key, control.get("default"))
            if value is None and source:
                upstream = operators.OPERATORS_BY_ID.get(source.get("op")) or {}
                value = next((q["default"] for q in upstream.get("params", ()) if q["key"] == source.get("param")), None)
        if value is None:
            value = own.get(p["key"], {}).get("default", p["default"])
        values[p["key"]] = value
    return values


def steps(preset, model=None):
    """The server steps of a preset's graph that its viewer depends on, in the order they run, with their request.

    The room's map is what every result is made from: a preset that leaves the map's settings alone takes the ones the
    room's map was built with."""
    graph = preset["graph"]
    nodes = {n["id"]: n for n in graph.get("nodes") or []}
    viewer = nodes.get(graph.get("viewer")) or next((n for n in nodes.values() if n["op"] == "viewer"), None)
    if not viewer:
        raise ValueError(f"{preset['name']} has no viewer.")
    ordered, requests, open_ = [], {}, set()

    def links(node):
        inputs = node.get("inputs") or {}
        if isinstance(inputs, list):
            return [(str(i), link) for i, link in enumerate(inputs)]
        return [(name, link) for name, link in inputs.items() if link]

    def visit(id):
        if id in requests:
            return
        if id in open_ or id not in nodes:
            raise ValueError(f"{preset['name']} has a broken graph.")
        open_.add(id)
        node = nodes[id]
        upstream = links(node)
        for _, link in upstream:
            visit(link["node"])
        operator = operators.OPERATORS_BY_ID.get(node["op"]) or {}
        served = "run" in operator and not node.get("program")
        requests[id] = None
        if served:
            params = settings(preset, node)
            if operator.get("keeps_map") and model:
                own = {c.get("key") for c in node.get("controls") or []} | set(node.get("settings") or {})
                params.update({k: v for k, v in operators.map_settings(model).items() if k not in own})
            requests[id] = dict(op=node["op"], params=params,
                                inputs={name: requests[link["node"]] for name, link in upstream})
            # A step fed by the page's own code can only run in the page.
            if any(v is None for v in requests[id]["inputs"].values()):
                raise ValueError(f"{preset['name']} runs in the page: open How it's made.")
            ordered.append((node, requests[id]))

    visit(viewer["id"])
    return ordered, {link["node"] for _, link in links(viewer)}


def check(survey, run, model, preset):
    """One result's state in a room: {preset, label, about, state: ready | build | needs, needs?, downloads}."""
    told = preset["result"]
    row = dict(preset=preset["name"], label=told["label"], about=told.get("about", ""), next=bool(told.get("next")),
               state="ready", downloads=[])
    try:
        ordered, shown = steps(preset, model)
        for node, request in ordered:
            operator = operators.OPERATORS_BY_ID[node["op"]]
            body = dict(request, run=run.name, peek=True)
            try:
                outputs = operators.execute(survey, body, run, model).get("outputs")
            except ValueError:
                outputs = None
            if outputs is None:
                row["state"] = "build"
                context = operators.Context(survey, operator, body, run, model)
                missing = next((m for need in operator.get("needs", ()) if (m := need(context))), None)
                if missing:
                    row.update(state="needs", needs=missing)
                    break
                continue                                # (a later step may need something too: said before starting)
            if node["id"] in shown:
                for output in outputs.values():
                    if output.get("scale"):
                        row["scale"] = output["scale"]["metres_per_unit"]
                    row["downloads"] += [dict(d, label=f"{told['label']} ({d['kind']})") for d in output.get("download", [])]
    except (ValueError, KeyError, TypeError) as exc:
        row.update(state="needs", needs=dict(id="pipeline", label="Pipeline only", help=str(exc)))
    if row["state"] != "ready":
        row["downloads"] = []
    return row


class Builder:
    """Builds a room's result step by step, whether or not a page is open on it."""

    def __init__(self, survey):
        self.survey, self.wanted = survey, {}

    def start(self, run, preset):
        with self.survey.lock:
            if run.name in self.wanted:
                raise ValueError("Already building in this room.")
            model = self.survey.model(run)
            row = check(self.survey, run, model, preset)
            if row["state"] == "needs" and row["needs"]["id"] != "map":
                raise ValueError(row["needs"]["help"])
            ordered, _ = steps(preset, model)
            self.wanted[run.name] = preset["name"]
            self.survey.say(run, "Starting")
        threading.Thread(target=self.work, args=(run, ordered), daemon=True).start()

    def work(self, run, ordered):
        survey = self.survey
        try:
            for _, request in ordered:
                while True:
                    reply = operators.execute(survey, dict(request, run=run.name), run)
                    if "outputs" in reply:
                        break
                    if "request" in reply:
                        raise ValueError("This step runs in the page: open How it's made.")
                    while survey.busy or survey.build_queue:
                        time.sleep(.2)
        except Exception as exc:                        # (said on the room, whatever went wrong)
            survey.say(run, str(exc) or type(exc).__name__, failed=True)
        finally:
            with survey.lock:
                self.wanted.pop(run.name, None)
            survey.changed()


# Rooms -----------------------------------------------------------------------------------------------------------------

def recording(run):
    """When a walk was recorded, how long it is and how many photos it has."""
    first = last = None
    photos = 0
    with (run/"timestamps.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            try:
                stamp = int(row["pi_camera_relative_us"])
            except (KeyError, TypeError, ValueError):
                continue
            first = stamp if first is None else first
            last = stamp
            photos += 1
    try:
        started = datetime.strptime(run.name[:15], "%Y%m%d-%H%M%S").isoformat()
    except ValueError:
        started = None
    return dict(started=started, seconds=round((last - first)/1e6, 1) if photos else 0, photos=photos)


# Why a start on a level surface didn't level the map (reconstruct.startup_rotation), in a few words.
START_UNUSED = {"IMU detected rotation during level start": "it was turning", "Camera moved during level start": "the camera moved",
                "No mapped pose during level start": "the map doesn't reach it", "No startup frames": "there are no photos of it"}


def unused(model, marked):
    """What was given while recording and couldn't be used: {size: metres marked where there is no map, start: why}."""
    placed, found = {p["frame"] for p in model.get("poses", [])}, {}
    if marked.get("metres") and model.get("units") != "m" and not {marked.get("A"), marked.get("B")} <= placed:
        found["size"] = marked["metres"]
    status = model.get("level_status")
    if status and status != "Level start":
        found["start"] = START_UNUSED.get(status, status)
    return found


def level_of(model, saved):
    """How a map got its level: by hand, from the floor its surfaces found, by the drone's sensors (with their ±), from a
    level start, or not yet."""
    if (saved.get("level") or {}).get(model.get("feature_index")):
        return dict(by="hand")
    if floor_level(model, saved):
        return dict(by="floor")
    if model.get("gravity_aligned"):
        fit = model.get("up_fit") or {}
        return dict(by="sensors", deg=fit.get("uncertainty_deg"))
    if model.get("level_status") == "Level start":
        return dict(by="start")
    return None


def photo(run, model=None):
    """A frame that shows the room: the sharpest of a few spread over the mapped part (a blurred JPEG is a small one)."""
    frames = sorted(p["frame"] for p in (model or {}).get("poses", []) if not p.get("method"))
    if not frames:
        frames = sorted(p.name for p in (run/"frames").glob("*.jpg"))
    picks = [frames[round(i*(len(frames) - 1)/12)] for i in range(13)] if frames else []
    sizes = [((run/"frames"/f).stat().st_size, f) for f in dict.fromkeys(picks) if (run/"frames"/f).is_file()]
    return run/"frames"/max(sizes)[1] if sizes else None


class Rooms:
    def __init__(self, survey):
        self.survey, self.saved, self.builder = survey, {}, Builder(survey)

    def key(self, run, presets):
        """Everything a saved room's summary depends on."""
        def stamp(path):
            try:
                return path.stat().st_mtime_ns
            except OSError:
                return 0
        built = [p for p in (*run.glob("gaussian-v1-*"), *run.glob(room_surfaces.VERSION + "-*"),
                             *run.glob("frame-depth-v1-*/*")) if p.is_dir()]
        return (stamp(run), stamp(run/"survey.json"), stamp(run/NOTES), stamp(run/"reference.json"),
                stamp(run/"timestamps.csv"), tuple(sorted((p.name, stamp(p)) for folder in built
                                                          for p in (folder, *folder.glob("*-v1*")))),
                gaussian_map.brush_path(), replay_depth.runtime("anything"), json.dumps(presets, sort_keys=True))

    def saved_part(self, run, presets):
        key = self.key(run, presets)
        known = self.saved.get(run.name)
        if known and known[0] == key:
            return known[1]
        model, saved = self.survey.model(run), notes(run)
        made = recording(run)
        room = dict(id=run.name, name=saved.get("name"), **made, map=bool(model), marks=marks(run),
                    results=[check(self.survey, run, model, p) for p in presets], mapped=None, metres=False, size=None, level=None,
                    unused=unused(model, marks(run)) if model else {}, world=False, partial=bool((model or {}).get("live")))   # (its recording ended before the full map was built)
        room["size"] = next((r["scale"] for r in room["results"] if r["next"] and r.get("scale")), None)   # [m per map unit]
        if model:
            room.update(mapped=min(1, len(model["poses"])/made["photos"]) if made["photos"] else 0,
                        metres=model.get("units") == "m", level=level_of(model, saved), index=model.get("feature_index"),
                        world=bool(saved.get("world")) and saved["world"] == model.get("feature_index")
                        and (bool(saved.get("world_solid")) or not self.solid(room)))
        self.saved[run.name] = (key, room)
        return room

    @staticmethod
    def solid(room):
        return any(r["next"] and r["state"] == "ready" for r in room["results"])

    def sent(self, run, presets):
        """Its world was made in LiftLab."""
        room = self.saved_part(run, result_presets(presets))
        note(run, world=(self.survey.model(run) or {}).get("feature_index"), world_solid=self.solid(room) or None)

    def next_step(self, room):
        """The first of these still open. Everything else stays possible in any order."""
        if not room["map"] or room["partial"]:
            return dict(id="map")
        for row in room["results"]:
            if row["next"] and row["state"] == "build":
                return dict(id="result", preset=row["preset"], label=row["label"], about=row["about"])
            if row["next"] and row["state"] == "needs":     # (said, not skipped: a world without them has nothing to collide with)
                return dict(id="needs", label=row["label"], needs=row["needs"]["label"], help=row["needs"]["help"])
        if not room["metres"] and not room["size"]:         # (the surfaces measure a size and find the floor)
            return dict(id="size")
        if not room["level"]:
            return dict(id="level")
        return None if room["world"] else dict(id="world")

    def list(self, presets):
        survey, presets, rooms = self.survey, result_presets(presets), []
        for name in survey.runs():
            run = survey.root/name
            with survey.lock:
                live = bool(survey.log) and run == survey.run
                working = survey.working(run) or name in self.builder.wanted
                progress, wanted = survey.progress.get(name), self.builder.wanted.get(name)
            if live:
                rooms.append(dict(id=name, name=None, recording=True, **recording(run)))
                continue
            try:
                room = dict(self.saved_part(run, presets))
            except (OSError, ValueError, KeyError) as exc:
                rooms.append(dict(id=name, name=notes(run).get("name"), broken=str(exc), results=[], photos=0, seconds=0))
                continue
            room["next"] = self.next_step(room)
            room["building"] = dict(message=progress["message"] if progress else "Waiting", preset=wanted,
                                    fraction=progress["fraction"] if progress else None) if working else None
            room["failed"] = progress["message"] if progress and progress["failed"] and not working else None
            rooms.append(room)
        return rooms


def fraction(message):
    """How far along a message like "Placing views · 43/160" says the work is."""
    found = re.search(r"\b(\d+)/(\d+)\b", message)
    return min(1, int(found[1])/int(found[2])) if found and int(found[2]) else None
