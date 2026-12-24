"""The objects of the map "Courtyard" (defaults/maps/courtyard.liftlab-map.json), made in Blender: real sizes in metres, each with its
own textures.

In Blender: exec(compile(open("tools/courtyard_blender.py").read(), "courtyard", "exec"), {"OUT": "/some/folder"})
It makes a scene of its own, "Courtyard", writes one .glb per object into OUT, and layout.json: what stands where. The map file is put
together from those: node tools/make_map.cjs /some/folder "Courtyard" defaults/maps/courtyard.liftlab-map.json

No pattern repeats over a surface: a camera that looks at the same square again and again can't tell where it is. The tiles
(brick, planks) repeat, so every surface is also tinted by a noise of its own (the vertex colours), and the paving is one big picture.
"""
import json
import math
import os

import bmesh
import bpy
from mathutils import Matrix, Vector
import numpy as np

OUT = globals().get("OUT", "/tmp/courtyard")
WIDE, DEEP, MIDDLE = 13., 11., (3.4, 0.)          # the yard, and its middle: flights start at 0, 0, looking along +x


# ───────── pictures ─────────
def noise(size, cells, seed, wrap=True):
    """Smooth noise 0 to 1, size × size, that goes on at its edges."""
    r = np.random.default_rng(seed).random((cells, cells))
    t = np.arange(size)*cells/size
    i, f = t.astype(int), t % 1
    f = f*f*(3 - 2*f)
    j = (i + 1) % cells
    a = r[np.ix_(i, i)]*(1 - f)[None] + r[np.ix_(i, j)]*f[None]
    b = r[np.ix_(j, i)]*(1 - f)[None] + r[np.ix_(j, j)]*f[None]
    return a*(1 - f)[:, None] + b*f[:, None]


def clouds(size, cells, seed, layers=4):
    out, k = np.zeros((size, size)), 0.
    for n in range(layers):
        if cells << n < size:
            out += noise(size, cells << n, seed + n)*.6**n
            k += .6**n
    return out/k


def stones(size, cells, seed, joint):
    """Irregular stones: for every pixel its stone's number, and how far inside it is (0 at the joint)."""
    r = np.random.default_rng(seed).random((cells, cells, 2))*.7 + .15
    y, x = np.mgrid[:size, :size]*cells/size
    i, j = y.astype(int), x.astype(int)
    first, second, which = np.full((size, size), 9.), np.full((size, size), 9.), np.zeros((size, size), int)
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            a, b = (i + di) % cells, (j + dj) % cells
            d = np.hypot(i + di + r[a, b, 0] - y, j + dj + r[a, b, 1] - x)
            nearer = d < first
            second = np.where(nearer, first, np.minimum(second, d))
            which = np.where(nearer, a*cells + b, which)
            first = np.where(nearer, d, first)
    return which, np.clip((second - first)/joint, 0, 1)


def mix(a, b, k):
    return np.asarray(a)*(1 - k[..., None]) + np.asarray(b)*k[..., None]


def picture(name, rgb):
    size = rgb.shape[0]
    old = bpy.data.images.get(name)
    if old:
        bpy.data.images.remove(old)
    im = bpy.data.images.new(name, size, size)
    out = np.ones((size, size, 4), "f")
    out[..., :3] = np.clip(rgb, 0, 1)
    im.pixels.foreach_set(out.ravel())
    path = os.path.join(OUT, name + ".jpg")
    im.filepath_raw, im.file_format = path, "JPEG"
    im.save()
    im.pack()
    return im


def bricks(size, across, up, seed, dark, light, mortar, gap):
    y, x = np.mgrid[:size, :size]/size
    row = (y*up).astype(int)
    u = (x*across + .5*(row % 2)) % across
    n = row*across + u.astype(int)
    shade = np.random.default_rng(seed).random(across*up)[n]
    edge = np.minimum(np.minimum(u % 1, 1 - u % 1)*up/across, np.minimum(y*up % 1, 1 - y*up % 1))
    face = mix(dark, light, np.clip(.75*shade + .5*clouds(size, 16, seed) - .1, 0, 1))
    return mix(mortar*np.ones(3), face, np.clip(edge/gap - .6, 0, 1))*(.82 + .36*clouds(size, 32, seed + 9))[..., None]


def planks(size, count, seed, dark, light):
    y, x = np.mgrid[:size, :size]/size
    n = (y*count).astype(int)
    shade = np.random.default_rng(seed).random(count)[n]
    grain = noise(size, 64, seed + 1)[:, ::8]
    grain = np.repeat(grain, 8, 1)[:, :size]*.5 + clouds(size, 8, seed + 2)*.5
    lines = .5 + .5*np.sin(260*y + 9*clouds(size, 4, seed + 3))
    knots = np.clip(1 - 9*np.abs(noise(size, 9, seed + 4) - .93), 0, 1)
    face = mix(dark, light, np.clip(.5*shade + .35*grain + .25*lines - .1, 0, 1))
    edge = np.minimum(y*count % 1, 1 - y*count % 1)
    return face*(np.clip(edge/.045, .25, 1)*(1 - .55*knots))[..., None]


def leaves(size, seed, dark, light, bloom=None):
    n, inside = stones(size, 34, seed, .5)
    r = np.random.default_rng(seed + 1).random((34*34, 2))
    rgb = mix(dark, light, np.clip(r[n, 0]*.8 + .35*clouds(size, 6, seed) - .1, 0, 1))*(.45 + .55*inside)[..., None]
    if bloom is not None:
        rgb = np.where((r[n, 1] > .94)[..., None], np.asarray(bloom)*(.6 + .4*inside)[..., None], rgb)
    return rgb


def paving(size, seed):
    """The whole yard in one picture: cobbles, worn, with moss, stains, a path of slabs and fallen leaves."""
    n, inside = stones(size, 46, seed, .16)
    r = np.random.default_rng(seed).random((46*46, 3))
    grey = mix((.33, .31, .30), (.72, .67, .60), r[n, 0]) + ((r[n, 1] - .5)*.12)[..., None]*np.array([1, .5, -1])
    rgb = mix((.21, .19, .16), grey*(.8 + .4*clouds(size, 64, seed + 1))[..., None], inside)
    moss = np.clip(3*(clouds(size, 5, seed + 2) - .55) + .8*(1 - inside), 0, 1)*np.clip(4*(clouds(size, 7, seed + 3) - .42), 0, 1)
    rgb = mix(rgb, (.25, .34, .15), .75*moss)
    rgb *= (.62 + .76*clouds(size, 4, seed + 4))[..., None]                       # (sun and wear)
    stain = np.clip(8*(clouds(size, 6, seed + 5) - .63), 0, 1)
    rgb = mix(rgb, (.13, .12, .12), .6*stain)
    s = np.random.default_rng(seed + 6)
    for _ in range(420):                                                          # (leaves)
        cy, cx, a, k = s.random()*size, s.random()*size, s.random()*np.pi, 5 + 6*s.random()
        y0, x0 = max(0, int(cy - 14)), max(0, int(cx - 14))
        yy, xx = np.mgrid[y0:min(size, y0 + 28), x0:min(size, x0 + 28)]
        u, v = (xx - cx)*np.cos(a) + (yy - cy)*np.sin(a), -(xx - cx)*np.sin(a) + (yy - cy)*np.cos(a)
        leaf = (u/k)**2 + (v/(.45*k))**2 < 1
        rgb[yy[leaf], xx[leaf]] = np.array([.72, .42, .12]) + (s.random() - .5)*np.array([.3, .3, .1])
    return rgb


def make_pictures():
    S = 512
    y, x = np.mgrid[:S, :S]/S
    grit = lambda seed, lo=.75, hi=.5: (lo + hi*clouds(S, 24, seed))[..., None]
    P = dict(
        brick=bricks(S, 4, 12, 3, (.42, .17, .11), (.76, .40, .27), .66, .09),
        block=bricks(S, 2, 4, 5, (.45, .43, .38), (.80, .76, .67), .34, .035),
        roof=bricks(S, 5, 7, 8, (.38, .15, .10), (.70, .32, .20), .16, .10),
        wood=planks(S, 6, 11, (.30, .19, .10), (.72, .52, .32)),
        old=planks(S, 5, 14, (.27, .25, .22), (.62, .58, .50)),
        blue=planks(S, 7, 17, (.10, .22, .33), (.28, .50, .62)),
        green=planks(S, 7, 20, (.12, .26, .17), (.33, .50, .33)),
        hedge=leaves(S, 23, (.07, .17, .05), (.30, .46, .16)),
        crown=leaves(S, 26, (.13, .24, .06), (.52, .62, .20)),
        rose=leaves(S, 29, (.08, .20, .07), (.30, .44, .18), (.86, .24, .33)),
        bark=mix((.20, .14, .09), (.52, .40, .28), np.clip(noise(S, 40, 31)[:, ::1]*.5 + .5*(.5 + .5*np.sin(2*np.pi*(x*14 + 1.3*clouds(S, 5, 32)))), 0, 1)),
        plaster=np.array([.83, .76, .62])*grit(35, .62, .7),
        metal=mix((.13, .14, .15), (.40, .33, .27), np.clip(3*(clouds(S, 9, 38) - .45), 0, 1))*grit(39),
        stripe=np.where(((x*6).astype(int) % 2 == 0)[..., None], np.array([.80, .22, .17]), np.array([.93, .88, .77]))*grit(41, .72, .5),
        water=mix((.10, .25, .30), (.42, .62, .66), clouds(S, 9, 44))*grit(45, .8, .4),
        fruit=np.stack([(lambda n, k: np.array([[.86, .30, .10], [.90, .68, .14], [.45, .62, .16], [.72, .12, .14]])[(np.arange(26*26)*7 % 4)[n], c]*(.35 + .65*k))(*stones(S, 26, 47, .8)) for c in range(3)], -1),
        paving=paving(2048, 50))
    return {k: picture("yard_" + k, v) for k, v in P.items()}


# ───────── shapes ─────────
def material(name):
    key = "yard_" + name
    m = bpy.data.materials.get(key) or bpy.data.materials.new(key)
    m.use_nodes = True
    N, L = m.node_tree.nodes, m.node_tree.links
    N.clear()
    out, bsdf, tex, col, mul = N.new("ShaderNodeOutputMaterial"), N.new("ShaderNodeBsdfPrincipled"), N.new("ShaderNodeTexImage"), N.new("ShaderNodeVertexColor"), N.new("ShaderNodeMix")
    tex.image, col.layer_name = PICTURES[name], "Tint"
    mul.data_type, mul.blend_type = "RGBA", "MULTIPLY"
    mul.inputs[0].default_value = 1
    colours = [s for s in mul.inputs if s.type == "RGBA"]
    L.new(tex.outputs["Color"], colours[0])
    L.new(col.outputs["Color"], colours[1])
    L.new([s for s in mul.outputs if s.type == "RGBA"][0], bsdf.inputs["Base Color"])
    bsdf.inputs["Roughness"].default_value = .9 if name not in ("water", "metal") else .5
    L.new(bsdf.outputs[0], out.inputs[0])
    return m


class Thing:
    """An object being put together from closed pieces, each with a picture that lies on it at `tile` metres."""
    def __init__(self, name, seed):
        self.name, self.bm, self.names, self.rng = name, bmesh.new(), [], np.random.default_rng(seed)
        self.uv, self.tint = self.bm.loops.layers.uv.new("UVMap"), self.bm.loops.layers.color.new("Tint")

    def dress(self, faces, picture, tile=1., tint=1.):
        """Lays the picture onto the faces from the side each one looks to, and tints them by a noise in space."""
        if picture not in self.names:
            self.names.append(picture)
        which, slip = self.names.index(picture), self.rng.random(2)
        wave = self.rng.random((6, 4))*[3.2, 3.2, 3.2, 6.28] - [1.6, 1.6, 1.6, 0]
        for f in faces:
            f.material_index = which
            n = f.normal
            a = max(range(3), key=lambda k: abs(n[k]))
            for l in f.loops:
                p = l.vert.co
                u, v = ((p.y, p.z), (p.x, p.z), (p.x, p.y))[a]
                l[self.uv].uv = (u/tile + slip[0], v/tile + slip[1])
                w = sum(math.sin(2.1*(q[0]*p.x + q[1]*p.y + q[2]*p.z) + q[3]) for q in wave)/6
                k = tint*(.80 + .34*w)
                l[self.tint] = (k, k, k, 1)

    def add(self, make, picture, tile=1., at=(0, 0, 0), turn=(0, 0, 0), size=(1, 1, 1), tint=1., cut=None, rough=0.):
        M = Matrix.Translation(at)@Matrix.Rotation(turn[2], 4, "Z")@Matrix.Rotation(turn[1], 4, "Y")@Matrix.Rotation(turn[0], 4, "X")@Matrix.Diagonal((*size, 1))
        verts = make(self.bm)["verts"]
        if cut:                                                     # (in squares of about `cut`, so that the tint has somewhere to change)
            piece = {*verts, *(e for v in verts for e in v.link_edges), *(f for v in verts for f in v.link_faces)}
            for k in range(3):
                n = math.ceil(size[k]/cut)
                for i in range(1, n):
                    side = [float(k == q) for q in range(3)]
                    r = bmesh.ops.bisect_plane(self.bm, geom=list(piece), plane_co=[q*(i/n - .5) for q in side], plane_no=side)
                    piece = {g for g in r["geom"] if g.is_valid}
            verts = [g for g in piece if isinstance(g, bmesh.types.BMVert)]
        faces = {f for v in verts for f in v.link_faces}
        for v in verts:
            v.co = M@v.co
        if rough:
            for v in verts:
                v.co += Vector(self.rng.normal(0, rough, 3))
        self.bm.normal_update()
        self.dress(faces, picture, tile, tint)
        return faces

    def box(self, picture, lo, hi, tile=1., cut=.4, **k):
        lo, hi = Vector(lo), Vector(hi)
        return self.add(lambda bm: bmesh.ops.create_cube(bm, size=1), picture, tile, at=(lo + hi)/2, size=tuple(hi - lo), cut=cut, **k)

    def beam(self, picture, a, b, wide, tile=.6, **k):
        a, b = Vector(a), Vector(b)
        way = b - a
        turn = way.to_track_quat("Z", "Y").to_euler()
        M = Matrix.Translation((a + b)/2)@turn.to_matrix().to_4x4()@Matrix.Diagonal((wide, wide, way.length, 1))
        verts = bmesh.ops.create_cube(self.bm, size=1)["verts"]
        for v in verts:
            v.co = M@v.co
        self.bm.normal_update()
        self.dress({f for v in verts for f in v.link_faces}, picture, tile, **k)

    def tube(self, picture, at, radii, heights, sides=20, tile=.6, **k):
        """A turned shape, closed at both ends: a radius at each height."""
        rings = [[self.bm.verts.new((at[0] + r*math.cos(2*math.pi*n/sides), at[1] + r*math.sin(2*math.pi*n/sides), at[2] + h)) for n in range(sides)] for r, h in zip(radii, heights)]
        faces = [self.bm.faces.new((a[n], a[(n + 1) % sides], b[(n + 1) % sides], b[n])) for a, b in zip(rings, rings[1:]) for n in range(sides)]
        faces += [self.bm.faces.new(rings[0][::-1]), self.bm.faces.new(rings[-1])]
        self.bm.normal_update()
        self.dress(faces, picture, tile, **k)

    def ball(self, picture, at, size, detail=2, rough=0., tile=.7, **k):
        self.add(lambda bm: bmesh.ops.create_icosphere(bm, subdivisions=detail, radius=1), picture, tile, at=at, size=size, rough=rough, **k)

    def plate(self, picture, points, thick, tile=1., **k):
        """A flat piece with that outline (in x, z), `thick` in y from 0."""
        front, back = [self.bm.verts.new((x, 0, z)) for x, z in points], [self.bm.verts.new((x, thick, z)) for x, z in points]
        n = len(points)
        faces = [self.bm.faces.new(front), self.bm.faces.new(back[::-1])] + [self.bm.faces.new((front[(i + 1) % n], front[i], back[i], back[(i + 1) % n])) for i in range(n)]
        bmesh.ops.recalc_face_normals(self.bm, faces=faces)
        self.bm.normal_update()
        self.dress(faces, picture, tile, **k)
        return faces

    def done(self):
        bmesh.ops.triangulate(self.bm, faces=self.bm.faces[:])
        me = bpy.data.meshes.new(self.name)
        self.bm.to_mesh(me)
        self.bm.free()
        for n in self.names:
            me.materials.append(material(n))
        me.color_attributes.active_color = me.color_attributes["Tint"]
        o = bpy.data.objects.new(self.name, me)
        SCENE.collection.objects.link(o)
        return o


def paved():
    T = Thing("Paving", 1)
    x, y = WIDE/2, DEEP/2
    n, m = 26, 22
    grid = [[T.bm.verts.new((-x + WIDE*i/n, -y + DEEP*j/m, 0)) for j in range(m + 1)] for i in range(n + 1)]
    faces = [T.bm.faces.new((grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1])) for i in range(n) for j in range(m)]
    T.bm.normal_update()
    T.names.append("paving")
    for f in faces:
        for l in f.loops:
            l[T.uv].uv = (l.vert.co.x/WIDE + .5, l.vert.co.y/WIDE + .5)
            l[T.tint] = (1, 1, 1, 1)
    return T.done()


def wall(name, long, high, seed, posts=()):
    T = Thing(name, seed)
    T.box("brick", (-long/2, -.12, 0), (long/2, .12, high), cut=.5)
    T.box("block", (-long/2 - .02, -.17, high), (long/2 + .02, .17, high + .08), cut=.5)
    for p in posts:
        T.box("block", (p - .2, -.2, 0), (p + .2, .2, high + .3), cut=.5)
        T.box("block", (p - .25, -.25, high + .3), (p + .25, .25, high + .38), cut=None)
    s = np.random.default_rng(seed + 100)
    for _ in range(int(long*1.1)):                                               # (ivy)
        x, k = (s.random() - .5)*(long - 1), .25 + .3*s.random()
        T.ball("hedge", (x, -.10 if s.random() < .5 else .10, .2 + s.random()*(high - .5)), (k, .09, k*(.7 + .8*s.random())), rough=.02, tile=.8)
    return T.done()


def arch():
    T = Thing("Stone arch", 60)
    r, spring, half, top, deep = .8, 1.35, 1.35, 2.6, .5
    # each side a leg, and over the opening wedges between the round and the top
    for s in (-1, 1):
        T.box("block", (min(s*r, s*half), -deep/2, 0), (max(s*r, s*half), deep/2, spring), tile=1.1, cut=.35)
    n = 14
    for i in range(n):
        a, b = math.pi*i/n, math.pi*(i + 1)/n
        A, B = (r*math.cos(a), spring + r*math.sin(a)), (r*math.cos(b), spring + r*math.sin(b))
        out = lambda t: (max(-half, min(half, half*1.3*math.cos(t))), min(top, spring + (top - spring)*1.3*math.sin(t))) if 0 < t < math.pi else (half*(1 if t <= 0 else -1), spring)
        faces = T.plate("block", [A, out(a), out(b), B], deep, tile=1.1)
        bmesh.ops.translate(T.bm, verts=list({v for f in faces for v in f.verts}), vec=(0, -deep/2, 0))
    T.box("roof", (-half - .1, -deep/2 - .1, top), (half + .1, deep/2 + .1, top + .12), cut=.4)
    for x, z, k in ((-1.2, .5, .34), (1.25, 1.7, .42), (.9, 2.55, .4), (-1.0, 2.3, .3)):
        T.ball("rose", (x, -deep/2, z), (k, .16, k), rough=.025, tile=.7)
    return T.done()


def fountain():
    T = Thing("Fountain", 61)
    T.tube("block", (0, 0, 0), (1., 1., .92, .92), (0, .12, .14, .46), sides=28, tile=.9)
    T.tube("plaster", (0, 0, .46), (1.02, 1.02), (0, .08), sides=28)
    T.tube("water", (0, 0, .54), (.80, .80), (0, .015), sides=28, tile=.9)
    T.tube("block", (0, 0, .54), (.24, .16, .13, .13, .22), (0, .1, .25, .72, .80), sides=18, tile=.5)
    T.tube("plaster", (0, 0, 1.34), (.14, .48, .52, .50), (0, .14, .2, .22), sides=22)
    T.tube("metal", (0, 0, 1.56), (.08, .05, .11, .02), (0, .22, .32, .46), sides=12, tile=.3)
    return T.done()


def stall():
    T = Thing("Market stall", 62)
    w, d, h = 1.15, .75, 2.05
    for x in (-w, w):
        for y in (-d, d):
            T.beam("wood", (x, y, 0), (x, y, h + (.25 if y > 0 else 0)), .08)
    T.box("blue", (-w - .05, -d - .05, .1), (w + .05, -d + .45, .88), cut=.4)
    T.box("wood", (-w - .1, -d - .12, .88), (w + .1, -d + .5, .93), cut=.4)
    for n, x in enumerate((-.8, -.27, .27, .8)):
        T.box("old", (x - .23, -d - .02, .93), (x + .23, -d + .4, 1.05), tile=.5, cut=None)
        for k in range(7):
            q = T.rng.random(2)
            T.ball("fruit", (x - .16 + .32*q[0], -d + .05 + .28*q[1], 1.07), (.08, .08, .07), detail=1, tile=.4, tint=.9 + .12*n)
    roof = [(-w - .2, -d - .35, h - .12), (w + .2, -d - .35, h - .12), (w + .2, d + .15, h + .33), (-w - .2, d + .15, h + .33)]
    a = [T.bm.verts.new(p) for p in roof]
    b = [T.bm.verts.new((p[0], p[1], p[2] - .05)) for p in roof]
    faces = [T.bm.faces.new(a), T.bm.faces.new(b[::-1])] + [T.bm.faces.new((a[i], b[i], b[(i + 1) % 4], a[(i + 1) % 4])) for i in range(4)]
    bmesh.ops.recalc_face_normals(T.bm, faces=faces)
    T.bm.normal_update()
    T.dress(faces, "stripe", 1.6)
    return T.done()


def crate(T, at, size, turn, picture="wood"):
    s, b = size/2, .035
    c, q = math.cos(turn), math.sin(turn)
    P = lambda x, y, z: (at[0] + c*x - q*y, at[1] + q*x + c*y, at[2] + z)
    T.add(lambda bm: bmesh.ops.create_cube(bm, size=1), picture, .7, at=P(0, 0, s), turn=(0, 0, turn), size=(size - .03,)*3, cut=None)
    for x in (-1, 1):
        for y in (-1, 1):
            T.add(lambda bm: bmesh.ops.create_cube(bm, size=1), "old", .5, at=P(x*(s - b/2), y*(s - b/2), s), turn=(0, 0, turn), size=(b*1.6, b*1.6, size), cut=None)
            for z in (b, size - b):
                T.add(lambda bm: bmesh.ops.create_cube(bm, size=1), "old", .5, at=P(0, y*(s - b/2), z), turn=(0, 0, turn), size=(size, b*1.4, b*2), cut=None)


def crates():
    T = Thing("Crates", 63)
    crate(T, (-.35, 0, 0), .62, .10)
    crate(T, (.38, .06, 0), .58, -.16, "green")
    crate(T, (-.05, .66, 0), .60, .45)
    crate(T, (0, .05, .62), .55, .30, "blue")
    crate(T, (.05, .02, 1.17), .42, -.35)
    return T.done()


def barrels():
    T = Thing("Barrels", 64)
    for x, y, k, p in ((-.36, 0, 1., "wood"), (.34, .10, .92, "old"), (.02, .62, 1.05, "wood")):
        r, h = .29*k, .88*k
        T.tube(p, (x, y, 0), (r*.80, r*.95, r, r*.95, r*.80), (0, .25*h, .5*h, .75*h, h), sides=20, tile=.8)
        for z in (.12, .3, .7, .88):
            q = r*(.80 + .20*math.sin(math.pi*z)) + .008
            T.tube("metal", (x, y, z*h - .02), (q, q), (0, .04), sides=20, tile=.4)
    return T.done()


def tree(name, seed, high):
    T = Thing(name, seed)
    lean = T.rng.normal(0, .05, 2)
    T.tube("bark", (0, 0, 0), (.21, .13, .11, .10), (0, .25, .9, high*.55), sides=12, tile=.6)
    for n in range(5):
        a, k = 2*math.pi*n/5 + T.rng.random(), .35 + .25*T.rng.random()
        T.beam("bark", (0, 0, high*.42), (math.cos(a)*k, math.sin(a)*k, high*.68), .07)
    for n in range(9):
        a, k = 2*math.pi*n/8 + .4*T.rng.random(), 0 if n == 8 else .42 + .2*T.rng.random()
        z = high*(.88 if n == 8 else .62 + .16*T.rng.random())
        s = .40 + .18*T.rng.random()
        T.ball("crown", (math.cos(a)*k + lean[0], math.sin(a)*k + lean[1], z), (s, s, s*.82), rough=.035, tile=.9, tint=.8 + .4*T.rng.random())
    T.box("block", (-.42, -.42, 0), (.42, .42, .16), tile=.7, cut=.3)
    return T.done()


def shed():
    T = Thing("Garden shed", 67)
    w, d, h, r = 1.1, .85, 1.85, 2.45
    T.box("green", (-w, -d, .06), (w, d, h), tile=1.2, cut=.45)
    T.box("block", (-w - .06, -d - .06, 0), (w + .06, d + .06, .1), cut=.5)
    faces = T.plate("green", [(-w, h), (w, h), (0, r)], 2*d, tile=1.2)
    bmesh.ops.translate(T.bm, verts=list({v for f in faces for v in f.verts}), vec=(0, -d, 0))
    a = math.atan2(r - h, w)
    long = math.hypot(r - h, w) + .22
    for s in (-1, 1):
        T.add(lambda bm: bmesh.ops.create_cube(bm, size=1), "roof", 1., at=(s*(w/2 + .06), 0, (h + r)/2 + .02), turn=(0, s*a, 0), size=(long, 2*d + .3, .07), cut=.4)
    T.box("wood", (-.42, -d - .05, .1), (.36, -d, 1.72), tile=.8, cut=.4)
    T.box("old", (-.48, -d - .07, .1), (-.42, -d, 1.78), tile=.5, cut=None)
    T.box("old", (.36, -d - .07, .1), (.42, -d, 1.78), tile=.5, cut=None)
    T.box("old", (-.48, -d - .07, 1.72), (.42, -d, 1.79), tile=.5, cut=None)
    T.box("metal", (.24, -d - .09, .85), (.29, -d - .04, .97), cut=None)
    T.box("water", (.56, -d - .03, 1.0), (.98, -d, 1.45), tile=.9, cut=None)
    for lo, hi in (((.52, 1.45), (1.02, 1.5)), ((.52, .95), (1.02, 1.0)), ((.52, 1.0), (.56, 1.45)), ((.98, 1.0), (1.02, 1.45)), ((.75, 1.0), (.79, 1.45))):
        T.box("plaster", (lo[0], -d - .06, lo[1]), (hi[0], -d, hi[1]), cut=None)
    return T.done()


def pergola():
    T = Thing("Pergola", 68)
    half, w, h = 1.6, .85, 2.05
    for x in (-half, -half/3, half/3, half):
        for y in (-w, w):
            T.beam("wood", (x, y, 0), (x, y, h), .10)
    for y in (-w, w):
        T.box("wood", (-half - .25, y - .05, h), (half + .25, y + .05, h + .12), cut=.5)
        T.box("hedge", (-half, y - .10, 0), (half, y + .10, 1.1), tile=.9, cut=.28, rough=.022)
    for n in range(9):
        x = -half + 2*half*n/8
        T.box("old", (x - .03, -w - .25, h + .12), (x + .03, w + .25, h + .20), tile=.5, cut=None)
    for n in range(16):
        q = T.rng.random(3)
        T.ball("rose", (-half + 2*half*q[0], (-w if q[1] < .5 else w)*(.75 + .3*q[2]), h + .16), (.34, .24, .13), rough=.025, tile=.7)
    return T.done()


def hedge(name, long, seed):
    T = Thing(name, seed)
    T.box("hedge", (-long/2, -.22, 0), (long/2, .22, 1.2), tile=.9, cut=.2, rough=.024)
    return T.done()


def cart():
    T = Thing("Hand cart", 71)
    T.box("blue", (-.65, -.38, .42), (.65, .38, .50), cut=.4)
    for lo, hi in (((-.65, -.38), (.65, -.33)), ((-.65, .33), (.65, .38)), ((-.65, -.33), (-.60, .33)), ((.60, -.33), (.65, .33))):
        T.box("blue", (*lo, .50), (*hi, .78), tile=.7, cut=.4)
    T.ball("fruit", (0, 0, .62), (.55, .30, .24), rough=.02, tile=.5)
    for y in (-.45, .45):
        T.add(lambda bm: bmesh.ops.create_cone(bm, cap_ends=True, segments=22, radius1=.34, radius2=.34, depth=.06), "old", .5, at=(-.1, y, .34), turn=(math.pi/2, 0, 0))
        T.add(lambda bm: bmesh.ops.create_cone(bm, cap_ends=True, segments=12, radius1=.07, radius2=.07, depth=.14), "metal", .3, at=(-.1, y, .34), turn=(math.pi/2, 0, 0))
        T.beam("wood", (.6, .75*y, .46), (1.35, .75*y, .62), .05)
    T.beam("wood", (.55, 0, 0), (.55, 0, .44), .06)
    return T.done()


def table():
    T = Thing("Table and benches", 72)
    T.box("wood", (-.8, -.38, .70), (.8, .38, .75), tile=.9, cut=.4)
    for y in (-.72, .72):
        T.box("wood", (-.8, y - .14, .42), (.8, y + .14, .46), tile=.7, cut=.4)
    for x in (-.6, .6):
        T.beam("old", (x, -.72, .02), (x, .20, .70), .07)
        T.beam("old", (x, .72, .02), (x, -.20, .70), .07)
        T.box("old", (x - .03, -.8, .36), (x + .03, .8, .42), tile=.5, cut=None)
    T.tube("plaster", (-.25, .05, .75), (.10, .12, .07, .08), (0, .1, .2, .24), sides=14, tile=.4)
    T.ball("rose", (-.25, .05, 1.06), (.17, .17, .14), rough=.02, tile=.5)
    return T.done()


def lamp():
    T = Thing("Lamp post", 73)
    T.tube("metal", (0, 0, 0), (.16, .15, .07, .05, .045, .045, .09), (0, .18, .28, .6, .9, 2.35, 2.42), sides=14, tile=.5)
    T.box("plaster", (-.11, -.11, 2.42), (.11, .11, 2.72), tile=.6, cut=None)
    T.tube("metal", (0, 0, 2.72), (.19, .03), (0, .16), sides=4, tile=.4)
    return T.done()


# What stands where: the object, x, y, turned by [degrees]. Ways between things are 1 m wide or more, as for a small drone
LAYOUT = [
    ("Paving", *MIDDLE, 0),
    ("Long wall", MIDDLE[0], 5.35, 0), ("Long wall", MIDDLE[0], -5.35, 180), ("Short wall", -2.95, 0, 90), ("Short wall", 9.75, 0, -90),
    ("Fountain", 3.3, 0, 0), ("Stone arch", 3.2, 2.75, 90), ("Pergola", 3.3, -2.9, 0),
    ("Market stall", 7.2, 3.9, 180), ("Garden shed", 8.35, -4.15, 180), ("Table and benches", 7.9, .5, 80),
    ("Crates", -1.1, -4.1, 0), ("Barrels", 4.7, 4.5, 20), ("Hand cart", -.9, 4.2, -15),
    ("Apple tree", -1.7, -1.9, 0), ("Pear tree", -1.7, 1.8, 0), ("Pear tree", 9., -1.9, 120),
    ("Hedge", 6.7, -1.45, 0), ("Hedge", 5.6, 1.6, 0), ("Lamp post", 1.6, 1.3, 0)]


def make():
    global PICTURES, SCENE
    os.makedirs(OUT, exist_ok=True)
    old = bpy.data.scenes.get("Courtyard")
    if old:
        meshes = {o.data for o in old.objects if o.type == "MESH"}
        for o in list(old.objects):
            bpy.data.objects.remove(o, do_unlink=True)
        for m in meshes:
            bpy.data.meshes.remove(m)
    SCENE = old or bpy.data.scenes.new("Courtyard")
    SCENE.unit_settings.system = "METRIC"
    bpy.context.window.scene = SCENE
    PICTURES = make_pictures()
    things = {o.name: o for o in (
        paved(), wall("Long wall", WIDE - .3, 2.1, 81, (-6.1, -2., 2., 6.1)), wall("Short wall", DEEP - .5, 2.1, 85, (-1.7, 1.7)), arch(), fountain(), stall(), crates(), barrels(),
        tree("Apple tree", 65, 2.9), tree("Pear tree", 66, 3.2), shed(), pergola(), hedge("Hedge", 1.7, 69), cart(), table(), lamp())}
    sizes = {}
    for name, o in things.items():                                               # (each by itself, where it was made: at 0, 0, 0)
        for x in SCENE.objects:
            x.select_set(x is o)
        bpy.context.view_layer.objects.active = o
        path = os.path.join(OUT, name.replace(" ", "-").lower() + ".glb")
        bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=True, use_active_scene=True, export_image_format="JPEG", export_image_quality=82, export_yup=True, export_apply=True,
                                  export_vertex_color="ACTIVE", export_all_vertex_colors=False, export_animations=False)
        me = o.data
        # LiftLab puts the middle of an object's base where it is told: from there to where it was made
        lo, hi = (np.array([f([c[k] for c in o.bound_box]) for k in range(3)]) for f in (min, max))
        sizes[name] = dict(file=os.path.basename(path), triangles=len(me.polygons), bytes=os.path.getsize(path), middle=[round(float(v), 4) for v in ((lo[0] + hi[0])/2, (lo[1] + hi[1])/2, lo[2])])
    seen = {}
    for name, x, y, turn in LAYOUT:                                              # (and as it stands in the yard, to look at here)
        o = things[name]
        if name in seen:
            o = o.copy()
            SCENE.collection.objects.link(o)
        seen[name] = 1
        o.location, o.rotation_euler = (x, y, 0), (0, 0, math.radians(turn))
    json.dump(dict(objects=sizes, layout=[dict(name=n, x=x, y=y, turn=t) for n, x, y, t in LAYOUT]), open(os.path.join(OUT, "layout.json"), "w"), indent=1)
    return sizes


SIZES = make()
