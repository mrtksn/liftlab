"""The room from above, as a picture: the live map's ground map.

Every small square is as high as the surfaces there are (live_map.Blocks): the floor, or the top of what stands on it. Its colour
is that of the picture which saw that place best, whichever camera took it: the nearest and the most from above, and only one that
really saw it: its depth says nothing stood in between. Made anew from the kept pictures for the pieces that changed, so it
moves along when the map is put right.
"""
from numba import njit, prange
import numpy as np

from live_map import FOCAL, N

FINE = 4                    # squares along a cell of the map
SIDE = N*FINE               # and along a piece, one block wide
STEP = .02                  # [m] what a square's height counts in
NOTHING, LOW = 0, 1         # a square's height: not seen; the floor's own. Above: so many steps over the floor, 255 at most


@njit(cache=True)
def _heights(out, field, weight, slots, base, cell, least, floor, top):
    """How high each cell of a column of blocks is: its highest surface under `top`; nan: none. slots: the column's, from below."""
    for i in range(N):
        for j in range(N):
            out[i, j] = np.nan
            over, clear = 1., False                          # (of the cell above: its distance, whether it is known)
            for n in range(len(slots) - 1, -1, -1):
                s, done = slots[n], False
                for k in range(N - 1, -1, -1):
                    z = base + (n*N + k + .5)*cell
                    if z > top:
                        continue
                    if s < 0 or weight[s, i, j, k] < least:
                        clear = False
                        continue
                    d = field[s, i, j, k]
                    if d <= 0:
                        out[i, j] = max(floor, z + (cell*d/(d - over) if clear and over > 0 else 0.))
                        done = True
                        break
                    over, clear = d, True
                if done:
                    break


@njit(parallel=True, cache=True)
def _paint(rgb, high, heights, floor, x0, y0, square, depths, inks, eyes, turns, lights, focal):
    """The squares of one piece from the pictures: rgb, and high (NOTHING where none saw it)."""
    count, h, w = depths.shape
    for a in prange(SIDE):
        for b in range(SIDE):
            z = heights[a//FINE, b//FINE]
            known = not np.isnan(z)
            if not known:
                z = floor
            x, y, all, ink0, ink1, ink2 = x0 + (a + .5)*square, y0 + (b + .5)*square, 0., 0., 0., 0.
            for n in range(count):
                X, Y, Z = x - eyes[n, 0], y - eyes[n, 1], z - eyes[n, 2]
                if Z > -.05:
                    continue
                T = turns[n]
                far = X*T[0, 2] + Y*T[1, 2] + Z*T[2, 2]
                if far < .05:
                    continue
                u, v = (X*T[0, 0] + Y*T[1, 0] + Z*T[2, 0])/far*focal + w/2, (X*T[0, 1] + Y*T[1, 1] + Z*T[2, 1])/far*focal + h/2
                if u < 1 or v < 1 or u >= w - 1 or v >= h - 1:
                    continue
                way = np.sqrt(X*X + Y*Y + Z*Z)
                edge = min(1., min(min(u, w - u)/(.12*w), min(v, h - v)/(.12*h)))     # (toward its edge a picture bends, and another takes over)
                good = edge*(-Z/way)**2/(.2 + way*way)
                d = abs(depths[n, int(v), int(u)])
                if d <= 0 or abs(d - far) > max(.1, .1*far):
                    if d > 0 or not known:
                        continue
                    good *= .1                                # (it doesn't know how far that was)
                good = good**4                 # (nearly the best look alone, but no hard seams)
                i, j = int(v - .5), int(u - .5)
                q, p = v - .5 - i, u - .5 - j
                g, k00, k01, k10, k11 = good*lights[n], (1 - q)*(1 - p), (1 - q)*p, q*(1 - p), q*p
                ink0 += g*(k00*inks[n, i, j, 0] + k01*inks[n, i, j + 1, 0] + k10*inks[n, i + 1, j, 0] + k11*inks[n, i + 1, j + 1, 0])
                ink1 += g*(k00*inks[n, i, j, 1] + k01*inks[n, i, j + 1, 1] + k10*inks[n, i + 1, j, 1] + k11*inks[n, i + 1, j + 1, 1])
                ink2 += g*(k00*inks[n, i, j, 2] + k01*inks[n, i, j + 1, 2] + k10*inks[n, i + 1, j, 2] + k11*inks[n, i + 1, j + 1, 2])
                all += good
            if all > 0:
                rgb[b, a, 0], rgb[b, a, 1], rgb[b, a, 2] = np.uint8(min(255., ink0/all)), np.uint8(min(255., ink1/all)), np.uint8(min(255., ink2/all))
                high[b, a] = np.uint8(min(255, LOW + max(0, int((z - floor)/STEP + .5))))


def ground(M, since=0, age=None):
    """The pieces of a LiveMap from above that changed after vote `since`: (cell [m], {(i, j): (rgb [y, x, 3], how high [y, x])}, the last
    vote, age); a piece's corner is at i, j × its side. None while the floor isn't known."""
    with M.lock:
        B = M.blocks
        if age != M.age:
            since = 0
        square, out = B.cell/FINE, {}
        views = [v for v in M.views if v.depth is not None and v.eye is not None and M.joined(v)]
        if M.floor is None or not views:
            return square, out, B.votes, M.age
        top = max(v.k.eye[2] for v in views) + .1              # (what is over the highest it flew isn't looked at from above: the ceiling)
        eyes, turns = np.array([v.eye for v in views]), np.array([v.turn for v in views])
        shape = views[0].depth.shape
        # (each picture as bright as the others: a camera sets its own exposure)
        mean = np.array([v.rgb[::4, ::4].mean() for v in views]) + 1
        lights = np.clip(np.median(mean)/mean, .5, 2)**.7
        layers = range(int(np.floor((M.floor - M.p["under"])/B.edge)), int(np.floor(top/B.edge)) + 1)
        for i, j in {b[:2] for b, at in B.changed.items() if at > since}:
            slots = np.array([B.where.get((i, j, k), -1) for k in layers])
            if (slots < 0).all():
                continue
            heights = np.empty((N, N))
            _heights(heights, B.field, B.weight, slots, layers[0]*B.edge, B.cell, M.p["least"], M.floor, top)
            x, y = i*B.edge, j*B.edge
            far = np.linalg.norm(eyes[:, :2] - [x + B.edge/2, y + B.edge/2], axis=1)
            near = np.argsort(far)[:40]
            near = near[far[near] < M.p["reach"]]
            rgb, high = np.zeros((SIDE, SIDE, 3), "u1"), np.zeros((SIDE, SIDE), "u1")
            if len(near):
                _paint(rgb, high, heights, M.floor, x, y, square, np.stack([views[n].depth for n in near]).astype("f"), np.stack([views[n].rgb for n in near]), eyes[near], np.ascontiguousarray(turns[near]), lights[near], FOCAL*shape[1])
            if high.any():
                out[i, j] = rgb, high
        return square, out, B.votes, M.age

