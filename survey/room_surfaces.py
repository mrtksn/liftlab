"""A room's surfaces from the depth of its photos: the floor, the walls and the furniture, to keep away from.

A depth model says how far everything in one photo is, but not at the map's size, and bent by some percent across the
picture. The map's own landmarks are right to a centimetre or so, but far too few to make a wall from. Together:

1. fit_depth   each photo's depth is laid onto the landmarks it sees: first as a whole, then with a smooth correction
               over the picture and over depth. On landmarks held out of the fit it is 2 % off (5 % before the correction).
2. find_up     the direction most of the level surface faces: the floor's. It levels a map the sensors didn't level.
3. fuse        all the photos vote, cell by cell, on how far each cell is in front of or behind the nearest surface.
4. solidify    a cell is free only if photos looked through it and it hangs together with where the camera walked, or
               if it is over such a cell with nothing seen between. Everything else is solid, what nobody saw too:
               the result is a closed shell, seen from inside.
5. surface     that shell as triangles facing the free side, coloured from the photos: those they saw first, then the rest.

It writes mesh.ply (map coordinates) and report.json: how many of its triangles were seen (`seen`, the first ones), how
the floor lies (`level`, map to level), the size by the distance sensor, where on the floor a drone takes off best (`start`).
"""
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import threading

import cv2
import fast_simplification
import numpy as np
from numba import njit, prange
from scipy import ndimage
from scipy.spatial import cKDTree
from skimage.measure import marching_cubes

from ai_surfaces import F, W

VERSION = "room-surfaces-v1"
KERNELS = threading.RLock()      # numba's threads take one caller at a time: this and the live map (live_map.py) share them
MAX_CELLS = 24_000_000
MAX_TRIANGLES = 100_000          # what a LiftLab world object takes (part-geometry.js MESH_MAX_TRIANGLES)
UNSEEN = (150, 150, 154)         # the colour of what nobody looked at

PARAMS = (
    dict(key="cell_cm", label="Detail", kind="number", unit="cm", default=5.0, min=2.0, max=25.0,
         help="The cells the photos vote on. Smaller shows more and takes longer; under 4 cm the depth's own error shows."),
    dict(key="unseen", label="Space nobody looked at", kind="choice", default="above",
         options=[["above", "Solid, but open above open space"], ["solid", "Solid everywhere"],
                  ["open", "Open: only the surfaces themselves"]],
         help="Behind furniture and past the ends of the walk it is solid. A camera held level sees little of what is over "
              "it: open space goes on upward, unless this says solid everywhere."),
    dict(key="height_m", label="Room height", kind="number", unit="m", default=2.4, min=.5, max=20.0,
         when=dict(param="unseen", values=["above"]), help="Where no photo saw the ceiling, open space ends this far over the floor."),
    dict(key="reach_m", label="Farthest depth used", kind="number", unit="m", default=6.0, min=.5, max=50.0,
         help="A photo's depth gets worse with distance."),
    dict(key="min_views", label="Photos that must see a cell", kind="number", default=2.0, min=.5, max=100.0,
         help="Far photos count for less than one."),
    dict(key="smallest_cm", label="Smallest thing kept", kind="number", unit="cm", default=10.0, min=0.0, max=100.0,
         help="Smaller specks hanging free in the air are taken for noise."),
    dict(key="floor_cm", label="Flatten the floor within", kind="number", unit="cm", default=8.0, min=0.0, max=50.0,
         help="Lower things than this on the floor are part of it."),
    dict(key="triangles", label="Most triangles", kind="int", default=60_000, min=1_000, max=MAX_TRIANGLES),
)


# 1. A photo's depth, on the map's landmarks --------------------------------------------------------------------------

def _robust_line(x, y, weight, ridge=0.):
    """y = a x + b by reweighted least squares; `ridge` pulls a toward 1."""
    w, A = np.ones(len(x)), np.stack([x, np.ones_like(x)], 1)
    fit = np.array([1., 0.])
    for _ in range(12):
        B = A*(w*weight)[:, None]
        fit = np.linalg.solve(B.T@A + np.diag([ridge*len(x) + 1e-12, 1e-12]), B.T@y + [ridge*len(x), 0])
        error = np.abs(A@fit - y)*np.sqrt(weight)
        w = 1/np.maximum(1, error/(1.5*1.48*np.median(error) + 1e-6))
    return fit


def _through_pairs(raw, z):
    """1/z = a raw + b, where a tenth of the landmarks may be anywhere: the best of many lines through two of them, then
    through all that agree with it. Nearer is always more. Where everything is about as far (a floor from straight above)
    no two of them say much: a few likely slopes are among the lines tried."""
    near, typical = 1/z, np.median(1/z)/max(np.median(raw), 1e-6)
    i, j = np.random.default_rng(0).integers(0, len(z), (2, 400))
    apart = np.abs(raw[i] - raw[j]) > .02*max(np.median(raw), 1e-6)
    i, j = i[apart], j[apart]
    a = (near[i] - near[j])/(raw[i] - raw[j])
    b = near[i] - a*raw[i]
    likely = typical*np.array([.05, .1, .2, .4, .7, 1.])
    a, b = np.concatenate([a, likely]), np.concatenate([b, [np.median(near - x*raw) for x in likely]])
    good = (a > .03*typical) & (a < 3*typical)
    a, b = a[good], b[good]
    share = int(.6*len(z))
    error = np.partition(np.abs((a[:, None]*raw + b[:, None])*z - 1), share, 1)[:, share]
    k = error.argmin()
    a, b, error = a[k], b[k], error[k]
    for _ in range(4):
        use = np.abs((a*raw + b)*z - 1) < max(2.5*error, .06)
        if use.sum() < 10:
            break
        better = _robust_line(raw[use], near[use], z[use]**2)
        if not better[0] > .03*typical:
            break
        a, b = better
        error = np.partition(np.abs((a*raw + b)*z - 1), share)[share]
    return a, b


def _whole(raw, z, inverse):
    """The depth picture as a whole against depths z at the landmarks: a function from raw values to log depth."""
    if inverse:                                         # inverse depth, to a scale and an offset
        a, b = _through_pairs(raw, z)
        far = .25/np.quantile(z, .98)
        return lambda r: -np.log(np.maximum(a*r + b, far))
    a, b = _robust_line(np.log(raw), np.log(z), np.ones(len(z)), ridge=.02)
    return lambda r: a*np.log(np.maximum(r, 1e-3)) + b


REACH_PX, REACH_LOG, SWAY, NOISE = 45/384, .25, .12, .04    # how far a landmark's correction reaches: of the picture's width, in log depth


def _kernel(p, q):
    return SWAY**2*np.exp(-.5*((p[:, None] - q[None])**2).sum(-1))


def _bend(at, residual):
    """The smooth correction through the landmarks' residuals, outliers let go: a function of picture place and log depth."""
    K, w = _kernel(at, at), np.ones(len(at))
    for _ in range(4):
        weights = np.linalg.solve(K + np.diag(NOISE**2/w), residual)
        w = 1/np.maximum(1, (np.abs(residual - K@weights)/(2*NOISE))**2)
    return lambda q: np.concatenate([_kernel(q[i:i + 4000], at)@weights for i in range(0, len(q), 4000)])


def _places(u, v, log_z, width):
    return np.stack([u/(REACH_PX*width), v/(REACH_PX*width), log_z/REACH_LOG], 1)


def _borne_out(uv, z, w):
    """Which landmarks have two others near them in the picture at about their distance. One that has none is a false match."""
    d, n = cKDTree(uv).query(uv, k=min(9, len(uv)))
    return ((d[:, 1:] < .12*w) & (np.abs(np.log(z[n[:, 1:]]/z[:, None])) < .15)).sum(1) > 1


def fit_depth(raw, camera, inverse, hold=None, fewest=40, focal=F/W, reach=None):
    """A photo's raw depth as depth in map units (0: not known; with `reach`, less than 0: so far by the model alone), from its landmarks in camera coordinates.

    focal: the photo's, in its own widths. reach: sure no further than this from a landmark [widths], less where the model
    was off at that landmark: it is off around it too. With `hold` every hold-th landmark is kept out of the fit and only its relative error returned: (before, after)."""
    raw = raw.astype(float)
    h, w = raw.shape
    good = np.isfinite(raw) if inverse else np.isfinite(raw) & (raw > 1e-3) & (raw < 1e3)
    camera = camera[camera[:, 2] > 1e-6]
    uv = camera[:, :2]/camera[:, 2:]*(focal*w) + [w/2, h/2]
    inside = ((uv >= 0) & (uv < [w, h])).all(1)
    uv, z = uv[inside], camera[inside, 2]
    x, y = uv.astype(int).T
    keep = good[y, x]
    uv, z, value = uv[keep], z[keep], raw[y[keep], x[keep]]
    if reach and len(z) >= fewest:
        keep = _borne_out(uv, z, w)
        uv, z, value = uv[keep], z[keep], value[keep]
    if len(z) < fewest:
        return None
    train = np.ones(len(z), bool)
    if hold:
        train[::hold] = False
    whole = _whole(value[train], z[train], inverse)
    if whole is None:
        return None
    first = whole(value)
    residual, at = np.log(z) - first, _places(uv[:, 0], uv[:, 1], first, w)
    if not np.isfinite(residual).all():
        return None
    bend = _bend(at[train], residual[train])
    if hold:
        return np.abs(residual[~train]), np.abs(residual[~train] - bend(at[~train]))
    step = max(1, round(w/48))
    log_z = whole(np.where(good, raw, np.median(value)))
    v, u = np.mgrid[step//2:h:step, step//2:w:step]
    coarse = bend(_places(u.ravel(), v.ravel(), log_z[v, u].ravel(), w)).reshape(u.shape)
    depth = np.exp(log_z + cv2.resize(coarse, (w, h), interpolation=cv2.INTER_LINEAR))
    # Between a thing and what is behind it the model draws a slope that isn't there.
    slope = np.hypot(cv2.Sobel(log_z, cv2.CV_64F, 1, 0, ksize=3), cv2.Sobel(log_z, cv2.CV_64F, 0, 1, ksize=3))/8
    edge = cv2.dilate((slope > .05*384/w).astype("u1"), np.ones((3, 3)))
    depth[(edge > 0) | ~good | ~np.isfinite(depth)] = 0
    depth[[0, 1, -1, -2]] = depth[:, [0, 1, -1, -2]] = 0
    if reach:
        off, known = np.abs(bend(at)), np.zeros((h, w), bool)
        for least, most, share in ((0, .1, 1.), (.1, .25, .6), (.25, np.inf, .35)):
            here = (off >= least) & (off < most)
            if here.any():
                away = np.ones((h, w), "u1")
                away[tuple(uv[here].astype(int).T[::-1])] = 0
                known |= cv2.distanceTransform(away, cv2.DIST_L2, 3) < share*reach*w
        depth[~known] *= -1
    return depth.astype("f")


def rough_depth(raw, camera, focal, fewest=12):
    """The whole picture's depth, by its scale and offset alone (inverse depth): not good enough for surfaces. None: too few landmarks."""
    h, w = raw.shape
    camera = camera[camera[:, 2] > 1e-6]
    x, y = np.floor(camera[:, :2]/camera[:, 2:]*(focal*w) + [w/2, h/2]).astype(int).T
    inside = (x >= 0) & (y >= 0) & (x < w) & (y < h)
    if inside.sum() < fewest:
        return None
    whole = _whole(raw[y[inside], x[inside]].astype(float), camera[inside, 2], True)
    return None if whole is None else np.exp(whole(raw.astype(float))).astype("f")


def load_views(run, model, method, progress=lambda message: None):
    """Every photo with a place, a direction and enough landmarks: its pose, its depth in map units, its colours."""
    from gaussian_map import rectified_frames
    from replay_depth import UNITS, output
    folder = output(run, model["feature_index"], method)
    inverse, fitted = UNITS[method] == "relative inverse depth", method == "gaussian"
    xyz, seen = np.asarray(model["points"], float)[:, :3], model.get("landmark_views") or {}
    poses = [p for p in model["poses"] if "rotation" in p and (fitted or len(seen.get(p["frame"], [])) >= 40)]
    views = []
    for i, (pose, (_, image)) in enumerate(zip(poses, rectified_frames(run, model, [p["frame"] for p in poses]))):
        if i % 40 == 0:
            progress(f"Surfaces · laying the depth on the map {i + 1}/{len(poses)}")
        eye, turn = np.asarray(pose["xyz"], float), np.asarray(pose["rotation"], float)
        raw = np.load(folder/(Path(pose["frame"]).stem + ".npy"))
        depth = np.nan_to_num(raw.astype("f")) if fitted else fit_depth(raw, (xyz[seen[pose["frame"]]] - eye)@turn, inverse)
        if depth is None:
            continue
        half = depth[1::2, 1::2] if depth.shape[1] > 200 else depth
        views.append(dict(frame=pose["frame"], eye=eye, turn=turn, depth=half, own=not pose.get("method"),
                          rgb=cv2.resize(image, half.shape[::-1], interpolation=cv2.INTER_AREA)[:, :, ::-1].copy()))
    if len(views) < 3:
        raise ValueError("Too few photos show enough of the map's landmarks.")
    return views


# 2 and 3. Fusing ------------------------------------------------------------------------------------------------------

@njit(parallel=True)
def _vote(field, weight, colour, painted, origin, cell, depth, rgb, eye, turn, focal, band, reach):
    nx, ny, nz = field.shape
    h, w = depth.shape
    for i in prange(nx):
        for j in range(ny):
            for k in range(nz):
                x, y, z = origin[0] + (i + .5)*cell - eye[0], origin[1] + (j + .5)*cell - eye[1], origin[2] + (k + .5)*cell - eye[2]
                far = x*turn[0, 2] + y*turn[1, 2] + z*turn[2, 2]
                if far < cell or far > reach:
                    continue
                u = int(np.floor((x*turn[0, 0] + y*turn[1, 0] + z*turn[2, 0])/far*focal + w/2))
                v = int(np.floor((x*turn[0, 1] + y*turn[1, 1] + z*turn[2, 1])/far*focal + h/2))
                if u < 0 or v < 0 or u >= w or v >= h:
                    continue
                d = depth[v, u]
                if d <= 0:
                    continue
                gap, soft = d - far, max(band, .05*d)          # (the depth's error grows with it)
                if gap < -soft:
                    continue
                share = 1/(1 + (3*d/reach)**2)
                before = weight[i, j, k]
                field[i, j, k] = (field[i, j, k]*before + min(1., gap/soft)*share)/(before + share)
                weight[i, j, k] = before + share
                if abs(gap) < soft:
                    p = painted[i, j, k]
                    for c in range(3):
                        colour[i, j, k, c] = (colour[i, j, k, c]*p + rgb[v, u, c]*share)/(p + share)
                    painted[i, j, k] = p + share


def fuse(views, cell, reach, level=np.eye(3), progress=None):
    """The photos' vote on a grid turned by `level` (map → level): each cell's signed distance to the nearest surface
    in truncated steps (above 0 in front of it), how many photos saw it, and its colour."""
    points = []
    for view in views:
        d = view["depth"][::6, ::6]
        v, u = np.nonzero((d > 0) & (d < reach))
        h, w = view["depth"].shape
        z, f = d[v, u], F*w/W
        points.append((np.stack([(u*6 + .5 - w/2)/f*z, (v*6 + .5 - h/2)/f*z, z], 1)@view["turn"].T + view["eye"])@level.T)
    eyes = np.array([view["eye"] for view in views])@level.T
    points = np.concatenate(points)
    if len(points) < 100:
        raise ValueError("The photos' depth doesn't reach any surface.")
    low, high = np.quantile(points, [.003, .997], axis=0)
    low, high = np.minimum(low, eyes.min(0)) - 3*cell, np.maximum(high, eyes.max(0)) + 3*cell
    cell = max(cell, float(np.cbrt(np.prod(high - low)/MAX_CELLS)))
    shape = tuple(np.ceil((high - low)/cell).astype(int))
    field, weight = np.ones(shape, "f"), np.zeros(shape, "f")
    colour, painted = np.zeros((*shape, 3), "f"), np.zeros(shape, "f")
    for i, view in enumerate(views):
        if progress and i % 40 == 0:
            progress(f"Surfaces · fusing the photos {i + 1}/{len(views)}")
        with KERNELS:
            _vote(field, weight, colour, painted, low, cell, view["depth"].astype(float), view["rgb"], level@view["eye"],
                  level@view["turn"], F*view["depth"].shape[1]/W, 2.5*cell, reach)
    return dict(field=field, weight=weight, colour=colour, painted=painted, origin=low, cell=cell)


def _open_surface(grid, least):
    known = grid["weight"] >= least
    cells = np.zeros(known.shape, bool)
    whole = np.ones(tuple(n - 1 for n in known.shape), bool)
    for corner in np.ndindex(2, 2, 2):
        whole &= known[tuple(slice(a, a + n - 1) for a, n in zip(corner, known.shape))]
    cells[1:, 1:, 1:] = whole
    field = np.where(known, grid["field"], 1).astype("f")
    if not cells.any() or not field.min() < 0 < field.max():
        raise ValueError("The photos don't agree on any surface.")
    vertices, faces, _, _ = marching_cubes(field, 0, mask=cells, allow_degenerate=False)
    return grid["origin"] + (vertices + .5)*grid["cell"], faces


def find_up(vertices, faces, views, sensors_up=None):
    """Up, as the direction most of the level surface faces, near where up should be: the sensors' up, or else the
    photos' (held upright, or looking down). Returns (up, the share of all surface that faces it), or None."""
    normal = np.cross(vertices[faces[:, 1]] - vertices[faces[:, 0]], vertices[faces[:, 2]] - vertices[faces[:, 0]])
    area = np.linalg.norm(normal, axis=1)
    normal, area = normal[area > 0]/area[area > 0, None], area[area > 0]
    total = area.sum()
    turns = np.array([view["turn"] for view in views])
    guesses = [(np.asarray(sensors_up, float), 10)] if sensors_up is not None else \
        [(-turns[:, :, 1].mean(0), 40), (-turns[:, :, 2].mean(0), 40)]
    for guess, cone in guesses:
        if np.linalg.norm(guess) < .2:
            continue
        guess = guess/np.linalg.norm(guess)
        lean = normal@guess
        near = np.abs(lean) > np.cos(np.radians(cone))
        n, a = normal[near]*np.sign(lean[near])[:, None], area[near]
        if not len(n):
            continue
        tries = n[np.random.default_rng(0).choice(len(n), min(400, len(n)), p=a/a.sum())]
        up = tries[np.argmax([(a*(n@t > np.cos(np.radians(6)))).sum() for t in tries])]
        for cone in (8, 5, 4, 3, 3):
            close = n@up > np.cos(np.radians(cone))
            if not close.any():
                break
            up = (n[close]*a[close, None]).sum(0)
            up /= np.linalg.norm(up)
        share = float((a*(n@up > np.cos(np.radians(5)))).sum()/total)
        if share >= .05:
            return up, share
    return None


def level_to(up):
    """The smallest turn that takes `up` to +Z."""
    x, y, z = up
    if z < -.999999:
        return np.diag([1., -1., -1.])
    K = np.array([[0, 0, -x], [0, 0, -y], [x, y, 0]])
    return np.eye(3) + K + K@K/(1 + z)


# 4. What is solid -----------------------------------------------------------------------------------------------------

def _ball(radius):
    r = int(np.ceil(radius))
    x, y, z = np.ogrid[-r:r + 1, -r:r + 1, -r:r + 1]
    return x*x + y*y + z*z <= radius*radius + 1e-9


def _slivers(free, solid, thickest):
    """Cells nobody looked at that lie between free ones, along any axis, with no surface seen in between: a thing
    there would have shown its face to the photos that looked past it. At most `thickest` cells thick."""
    found = np.zeros(free.shape, bool)
    for axis in range(3):
        f, s = np.moveaxis(free, axis, 2), np.moveaxis(solid, axis, 2)
        at = np.arange(f.shape[2], dtype="i4")
        before = np.maximum.accumulate(np.where(f, at, -10**6), 2)
        after = np.minimum.accumulate(np.where(f, at, 10**6)[:, :, ::-1], 2)[:, :, ::-1]
        wall = np.maximum.accumulate(np.where(s, at, -10**6), 2)
        next_wall = np.minimum.accumulate(np.where(s, at, 10**6)[:, :, ::-1], 2)[:, :, ::-1]
        np.moveaxis(found, axis, 2)[...] |= ~f & (after - before - 1 <= thickest) & (wall < before) & (next_wall > after)
    return found


def floor_height(grid, least, below):
    """The height with the most level surface under the camera: the top face of solid cells with free ones above."""
    known = grid["weight"] >= least
    solid, free = known & (grid["field"] <= 0), known & (grid["field"] > 0)
    i, j, k = np.nonzero(solid[:, :, :-1] & free[:, :, 1:])
    a, b = grid["field"][i, j, k], grid["field"][i, j, k + 1]
    heights = grid["origin"][2] + (k + .5 + a/(a - b))*grid["cell"]
    heights = heights[heights < below]
    if len(heights) < 20:
        return None
    counts, edges = np.histogram(heights, bins=np.arange(heights.min() - grid["cell"], heights.max() + 2*grid["cell"], grid["cell"]/2))
    counts = np.convolve(counts, [1, 1, 1], "same")
    middle = edges[np.argmax(counts)] + grid["cell"]/4
    return float(np.median(heights[np.abs(heights - middle) < 1.5*grid["cell"]]))


def raise_top(grid, top):
    """More cells nobody has seen, up to the height `top`."""
    more = int(np.ceil((top - grid["origin"][2])/grid["cell"])) - grid["field"].shape[2]
    if more <= 0:
        return grid
    pad = lambda volume, value: np.pad(volume, [(0, 0), (0, 0), (0, more)] + [(0, 0)]*(volume.ndim - 3), constant_values=value)
    return dict(grid, field=pad(grid["field"], 1), **{k: pad(grid[k], 0) for k in ("weight", "colour", "painted")})


def solidify(grid, eyes, floor, least, smallest, flat, upward=True):
    """The grid as one closed shell: above 0 where the drone may be, below 0 everywhere else, with a border of solid.

    Returns the field, padded by one cell, and which of its cells photos have seen."""
    cell, shape = grid["cell"], grid["field"].shape
    seen = grid["weight"] >= least
    field = np.where(seen, grid["field"], -1).astype("f")
    height = grid["origin"][2] + (np.arange(shape[2]) + .5)*cell
    if floor is not None:
        above = ((height - floor)/(2.5*cell)).clip(-1, 1).astype("f")
        # Where the surface is at the floor, it is the floor: flat. Nothing is free under it (a shiny floor mirrors the room).
        near = (np.abs(height - floor) < max(flat, cell))
        crossing = (field[:, :, near] > 0).any(2) & (field[:, :, near] <= 0).any(2)
        under = np.searchsorted(height, floor - max(flat, cell))
        level = crossing & ~(field[:, :, np.searchsorted(height, floor + max(flat, cell)):][:, :, :1] <= 0).all(2)
        band = np.abs(height - floor) < max(flat, cell) + 2.5*cell
        columns = field[level]
        columns[:, band] = np.where(height[band] - floor > max(flat, cell), columns[:, band], above[band])
        field[level] = columns
        field[:, :, :under + 1] = np.minimum(field[:, :, :under + 1], above[:under + 1])
    # The camera itself went through these.
    at = np.floor((eyes - grid["origin"])/cell).astype(int)
    at = at[((at >= 0) & (at < shape)).all(1)]
    walked = np.zeros(shape, bool)
    walked[tuple(at.T)] = True
    walked = ndimage.binary_dilation(walked, _ball(max(1.5, .1/grid["metre"]/cell)))
    if floor is not None:
        walked[:, :, height < floor + cell] = False
    field[walked] = np.maximum(field[walked], .5)
    field[_slivers(field > 0, seen & (field <= 0), .5/grid["metre"]/cell)] = .5
    # Specks in the air. (Anything that touches more than itself is kept, whatever its size.)
    solid, count = ndimage.label(field <= 0)
    if count > 1 and smallest > 0:
        sizes = np.bincount(solid.ravel())
        small = sizes*cell**3 < smallest**3
        small[0] = False
        field[small[solid]] = .5
    # Free is what hangs together with the walk through gaps wider than a cell or two; not a leak through a noisy wall.
    free = field > 0
    core = ndimage.binary_erosion(free, _ball(1)) | walked
    parts, _ = ndimage.label(core)
    reached = np.isin(parts, np.unique(parts[walked & (parts > 0)]))
    reached = ndimage.binary_dilation(reached, _ball(2)) & free
    hold = ndimage.binary_dilation(reached, np.ones((3, 3, 3)))
    field = np.where(reached, field, np.where(hold & ~free, field, -1)).astype("f")
    if upward:
        over = reached.copy()
        for k in range(1, shape[2]):
            over[:, :, k] |= over[:, :, k - 1] & ~seen[:, :, k]
        field[over & ~reached] = 1
    # The edge of what was seen is a staircase of cells: rounded. Surfaces that were seen stay as the photos put them.
    unseen = ndimage.binary_dilation(~seen, _ball(1))
    field = np.where(unseen, ndimage.gaussian_filter(field, .8), field).astype("f")
    # (a value of exactly 0 would put several corners of the shell on one spot)
    field = np.where(np.abs(field) < .03, np.where(field > 0, .03, -.03), field).astype("f")
    return np.pad(field, 1, constant_values=-1), np.pad(seen, 1)


# 5. The shell as triangles --------------------------------------------------------------------------------------------

def _sample(volume, at):
    return ndimage.map_coordinates(volume, at.T, order=1, mode="nearest")


def watertight(vertices, faces):
    """Whether what is inside is certain, by how often a line from it goes through: every edge joins two triangles, or an
    even number where sheets touch, no two of which leave it the same way (LiftLab's rule too: meshClosed)."""
    edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), 1)
    _, which, count = np.unique(edges, axis=0, return_inverse=True, return_counts=True)
    if (count % 2).any():
        return False
    at = np.flatnonzero(count[which.reshape(-1)] > 2)
    start = vertices[edges[at, 0]]
    along, out = vertices[edges[at, 1]] - start, vertices[np.roll(faces, 1, 1).T.reshape(-1)[at]] - start
    along /= np.linalg.norm(along, axis=1)[:, None]
    way = out - (out*along).sum(1)[:, None]*along
    way /= np.linalg.norm(way, axis=1)[:, None] + 1e-12
    edge = which.reshape(-1)[at]
    return not any((np.linalg.norm(way[edge == e][:, None] - way[edge == e], axis=2) < 1e-3).sum() > count[e] for e in np.unique(edge))


def tidy(vertices, faces, grain=.01):
    """The shell without what simplifying leaves behind: corners less than a grain apart (rounded on their way to LiftLab,
    they could become one) and triangles folded onto each other. Closed before, it is closed after: joining corners keeps
    the number of triangles at every edge even."""
    places, corner = np.unique(np.round(vertices/grain).astype("i8"), axis=0, return_inverse=True)
    faces = corner.reshape(-1)[faces]
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])]
    _, first, count = np.unique(np.sort(faces, 1), axis=0, return_index=True, return_counts=True)
    faces = faces[np.sort(first[count % 2 == 1])]
    used, faces = np.unique(faces, return_inverse=True)
    return places[used]*grain, faces.reshape(-1, 3)


def surface(grid, field, seen, most, unseen="above"):
    """Triangles of the shell in the grid's own (level) frame, their winding facing the free side, their colours, and how
    many of them photos saw: those come first."""
    if not field.max() > 0:
        raise ValueError("No free space is left around the walk.")
    vertices, faces, normals, _ = marching_cubes(field, 0, allow_degenerate=False)
    vertices = vertices.astype(float)
    # (faces the free side: the way the field grows)
    a, b, c = vertices[faces[:, 0]], vertices[faces[:, 1]], vertices[faces[:, 2]]
    across, middle = np.cross(b - a, c - a), (a + b + c)/3
    across /= np.linalg.norm(across, axis=1)[:, None] + 1e-12
    if np.median(_sample(field, middle + .5*across) - _sample(field, middle - .5*across)) < 0:
        faces = faces[:, ::-1]
    if len(faces) > most:
        full = vertices.astype("f"), faces.astype("i4")
        for attempt in range(12):                       # (gently it may stop above `most`; and rarely two sheets end up on each other)
            vertices, faces = fast_simplification.simplify(*full, target_count=round(most*.95**(attempt//3)), agg=(4, 7, 10)[attempt % 3])
            vertices, faces = tidy(vertices.astype(float), faces)
            if len(faces) <= most and watertight(vertices, faces):
                break
        else:
            raise ValueError(f"The surfaces don't come out closed with {most:,} triangles. Allow more, or a coarser Detail.")
    # Seen: photos saw the solid side of it. (The padding shifted the cells by one.)
    painted = np.pad(grid["painted"], 1)
    share = _sample(ndimage.maximum_filter((painted > 0).astype("f"), 3), vertices)
    known = (_sample(ndimage.maximum_filter((seen & (field <= .3)).astype("f"), 3), vertices) > .5) & (share > .5)
    weight = ndimage.gaussian_filter(np.minimum(painted, 4), .7)
    colour = np.stack([_sample(ndimage.gaussian_filter(np.pad(grid["colour"][..., c], 1)*np.minimum(painted, 4), .7), vertices)
                       for c in range(3)], 1)/np.maximum(_sample(weight, vertices), 1e-3)[:, None]
    colour[~known] = UNSEEN
    seen_faces = known[faces].all(1)
    faces = np.concatenate([faces[seen_faces], faces[~seen_faces]])
    if unseen == "open":
        faces = faces[:seen_faces.sum()]
        used, faces = np.unique(faces, return_inverse=True)
        vertices, colour, faces = vertices[used], colour[used], faces.reshape(-1, 3)
    if not len(faces):
        raise ValueError("The photos don't agree on any surface.")
    return grid["origin"] + (vertices - .5)*grid["cell"], faces, colour.clip(0, 255).round().astype("u1"), int(seen_faces.sum())


def takeoff_spot(field, grid, floor):
    """Where a drone takes off best: [x, y, z] on the floor in the grid's frame. Flat where it stands (FLAT), with the most
    room around it from there up to where it holds its height and a little over (CLEAR)."""
    if floor is None:
        return None
    FLAT, CLEAR = .3, (.1, 1.4)                          # [m]
    cell, metre = grid["cell"], grid["metre"]
    height = grid["origin"][2] + (np.arange(field.shape[2]) - .5)*cell
    over = int(np.searchsorted(height, floor))           # (the first cell above the floor)
    if not 0 < over < field.shape[2] - 2:
        return None
    up = [max(over + 1, int(np.searchsorted(height, floor + v/metre))) for v in CLEAR]
    room = ndimage.distance_transform_edt((field[:, :, over:max(up[1], over + 2)] > 0)[:, :, up[0] - over:].all(2))
    flat = ndimage.distance_transform_edt((field[:, :, over - 1] <= 0) & (field[:, :, over:up[0] + 1] > 0).all(2))
    best = room*np.minimum(1, flat*cell*metre/FLAT)
    if not best.max() > 0:
        return None
    i, j = np.unravel_index(np.argmax(best), best.shape)
    return [float(grid["origin"][0] + i*cell - .5*cell), float(grid["origin"][1] + j*cell - .5*cell), floor]


def write_ply(path, vertices, faces, colours):
    header = (f"ply\nformat binary_little_endian 1.0\nelement vertex {len(vertices)}\n"
              "property float x\nproperty float y\nproperty float z\n"
              "property uchar red\nproperty uchar green\nproperty uchar blue\n"
              f"element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n")
    points = np.empty(len(vertices), dtype=[("xyz", "<f4", 3), ("rgb", "u1", 3)])
    points["xyz"], points["rgb"] = vertices, colours
    packed = np.empty(len(faces), dtype=[("size", "u1"), ("indices", "<i4", 3)])
    packed["size"], packed["indices"] = 3, faces
    with path.open("wb") as file:
        file.write(header.encode() + points.tobytes() + packed.tobytes())


# Size -----------------------------------------------------------------------------------------------------------------

def rough_size(run, model, views):
    """Metres per map unit by the distance sensor, against the depth the photos have where it points; None without one."""
    from gaussian_mesh import paired_range_rays
    by_frame = {view["frame"]: view for view in views}
    poses = sorted((p for p in model["poses"] if p["frame"] in by_frame and not p.get("method")), key=lambda p: p["frame"])
    _, paired, starts, rays, metres = paired_range_rays(run, dict(model, units="relative"), poses)
    ratios = []
    for pose, ray, far in zip(paired, rays, metres):
        view = by_frame[pose["frame"]]
        x, y, z = view["turn"].T@ray
        h, w = view["depth"].shape
        if z <= .2:
            continue
        u, v = int(F*w/W*x/z + w/2), int(F*w/W*y/z + h/2)
        patch = view["depth"][max(0, v - 2):v + 3, max(0, u - 2):u + 3]
        if patch.size and (patch > 0).sum() > 8:
            ratios.append(far*z/np.median(patch[patch > 0]))
    return float(np.median(ratios)) if len(ratios) >= 12 else None


# All of it ------------------------------------------------------------------------------------------------------------

def map_key(model):
    """Changes with anything that moves or resizes the map (a new size keeps its feature_index)."""
    placed = [model.get("units"), [[p["frame"], p["xyz"], p.get("rotation")] for p in model["poses"]]]
    return hashlib.sha1(json.dumps(placed).encode()).hexdigest()[:8]


def artifact_dir(run, model, method, params=None):
    """Where the surfaces of one map, depth model and settings are kept."""
    from ai_surfaces import index_path
    from node_params import defaults, validate
    base = defaults(PARAMS)
    changed = {k: v for k, v in validate(PARAMS, params).items() if v != base[k]}
    suffix = "-" + hashlib.sha1(json.dumps(changed, sort_keys=True).encode()).hexdigest()[:8] if changed else ""
    return run/f"{VERSION}-{index_path(run, model['feature_index']).stem}-{map_key(model)}-{method}{suffix}"


def make(run, model, views, p, progress=lambda message: None):
    """The surfaces from the photos' depth: (vertices in map coordinates, faces, colours, report)."""
    from gaussian_mesh import range_evidence
    metric = model.get("units") == "m"
    metre = 1. if metric else rough_size(run, model, views)        # metres in one map unit
    eyes = np.array([view["eye"] for view in views])
    if metre:
        cell, reach = p["cell_cm"]/100/metre, p["reach_m"]/metre
    else:                                                          # (no size at all: the walk itself is the measure)
        middle = np.median([np.median(view["depth"][view["depth"] > 0]) for view in views])
        cell, reach = middle*p["cell_cm"]/150, middle*p["reach_m"]/1.5
    progress("Surfaces · finding the floor")
    rough = fuse(views, 1.6*cell, reach)
    found = find_up(*_open_surface(rough, p["min_views"]), views, [0, 0, 1] if model.get("gravity_aligned") else None)
    level = level_to(found[0]) if found else np.eye(3)
    grid = fuse(views, cell, reach, level, progress)
    grid["metre"] = metre or p["cell_cm"]/100/cell
    progress("Surfaces · closing the room")
    walk = eyes[[view["own"] for view in views]]@level.T
    floor = floor_height(grid, p["min_views"], np.median(eyes@level.T, 0)[2]) if found or model.get("gravity_aligned") else None
    k = 1/grid["metre"]/100
    if floor is not None and p["unseen"] == "above":
        grid = raise_top(grid, floor + p["height_m"]*100*k)
    field, seen = solidify(grid, walk if len(walk) else eyes@level.T, floor, p["min_views"], p["smallest_cm"]*k, p["floor_cm"]*k, p["unseen"] == "above")
    vertices, faces, colours, seen_faces = surface(grid, field, seen, p["triangles"], p["unseen"])
    spot = takeoff_spot(field, grid, floor)
    vertices = vertices@level
    progress("Surfaces · checking them against the distance sensor")
    poses = sorted((q for q in model["poses"] if "rotation" in q and not q.get("method")), key=lambda q: q["frame"])
    sensor = range_evidence(run, model, vertices, faces, poses)[0]
    size = sensor.get("candidate_metres_per_unit") or metre
    report = dict(photos=len(views), triangles=len(faces), units=model.get("units"), cell=float(grid["cell"]),
                  metres_per_unit=1. if metric else size, tof=sensor, closed=p["unseen"] != "open" and watertight(vertices, faces),
                  seen=seen_faces, level=level.round(9).tolist() if found else None,
                  start=(level.T@spot).round(5).tolist() if spot else None, settings=p)
    return vertices, faces, colours, report


def build(run, model, method, progress=lambda message: None, params=None):
    from node_params import validate
    p = validate(PARAMS, params)
    folder = artifact_dir(run, model, method, p)
    if (folder/"report.json").is_file():
        return json.loads((folder/"report.json").read_text())
    vertices, faces, colours, report = make(run, model, load_views(run, model, method, progress), p, progress)
    report["depth"] = method
    with tempfile.TemporaryDirectory(dir=run, prefix=".surfaces-") as tmp:
        ready = Path(tmp)/"ready"
        ready.mkdir()
        write_ply(ready/"mesh.ply", vertices, faces, colours)
        (ready/"report.json").write_text(json.dumps(report, indent=1, allow_nan=False))
        for old in run.glob(f"{VERSION}-*"):             # (of the map before it moved or got its size)
            if f"-{map_key(model)}-" not in old.name:
                shutil.rmtree(old)
        ready.rename(folder)
    return report


if __name__ == "__main__":
    import sys
    walk = Path(sys.argv[1])
    print(json.dumps(build(walk, json.loads((walk/"survey.json").read_bytes()), sys.argv[2] if len(sys.argv) > 2 else "anything",
                           lambda message: print(message, flush=True)), indent=1))
