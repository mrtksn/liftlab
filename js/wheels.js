'use strict';
// Wheels. A wheel is a part: a tyre on its axle, a caster whose fork turns where it is pushed, a ball in its socket. On a joint
// that turns without end (a gear motor's, a continuous servo's) it turns with it, and drives the robot along; anywhere else it
// turns freely on its own axle. What kind it is (wtype; defaults/types/wheels/, docs/types.md) says how its tyre gives under a
// load and how hard it grips, in rn code that runs every physics step wherever it touches. LiftLab does the rest, the same for
// every wheel: finds where it touches the ground and the things on it, holds it there until it slips (laws.js gripForce), and
// lets it roll.

function mkWheel(name, x, y, z, o = {}) {
  const T = wheelTypeOf(o); return base(Object.assign({ type: 'wheel', name, pos: [x, y, z], hingeAz: 90, hingeEl: 0, mass: T.mass, known: true }, o));
}
const wheels = () => cfg.comps.filter(c => c.type === 'wheel');
const liveWheels = () => liveComps().filter(c => c.type === 'wheel');
const wheelBody = c => ({ ...wheelTypeOf(c).body, ...c.body });
const WHEEL_ESTIMATES = { inertia: c => 0.75 * (c.mass || 0) * wheelSetting(c, 'radius') ** 2 };   // (what a type leaves open, null: between a disc's and a ring's)
const wheelSetting = (c, k, T = wheelTypeOf(c)) => +(c[k] ?? T.params[k] ?? (WHEEL_ESTIMATES[k] ? WHEEL_ESTIMATES[k](c) : 0)) || 0;
// What turns it: the joint without end it is on, or whose axis it is centred on (a rod for an axle between them). null: nothing does.
function wheelDrive(c) {
  const j = chainOf(c)[0]; if (!j || wheelBody(c).shape !== 'tyre' || motorTurns(j) !== 'free') return null;
  if (parentOf(c) === j) return j;
  const a = jointAxis(j), r = sub(c.pos, j.pos); return nrm(sub(r, scl(a, dot(r, a)))) < 0.002 && Math.abs(dot(a, jointAxis(c))) > 0.99 ? j : null;
}
// The command that would have a joint's motor turn on and on while it is told an angle: its place among the type's (-1: none, or
// it does already). One whose shaft stands upright steers what it carries: it keeps its angle.
function wheelSpin(j) {
  const L = motorTypeOf(j).command; return Array.isArray(L) && motorTurns(j) !== 'free' && Math.abs(jointAxis(j)[2]) < 0.7 ? L.findIndex(x => x.turns === 'free') : -1;
}
// Its axle at rest, body axes: that joint's, or its own (hingeAz, hingeEl, as a joint's). Turning forward about it, it rolls to
// axle × up: an axle to the left rolls it ahead.
const wheelAxle = c => jointAxis(wheelDrive(c) || c);
function wheelRot(c) {   // its axes: X the way it rolls, Y its axle, Z up
  const a = wheelAxle(c), x = crs(a, [0, 0, 1]), f = nrm(x) < 0.05 ? unit(crs(a, [0, 1, 0])) : unit(x), u = crs(f, a);
  return [f[0], a[0], u[0], f[1], a[1], u[1], f[2], a[2], u[2]];
}
// What turns in it that nothing drives, outermost first: a caster's fork, and a wheel on its own axle. Each is a body of its own
// in the physics (multibody.js), its angle kept with the joints' (jst): { id, axis, pivot }, at rest.
const wheelForkId = c => c.id + 'f';
function wheelHinges(c) {
  const shape = wheelBody(c).shape; if (shape === 'ball' || wheelDrive(c)) return [];
  const M = wheelRot(c), spin = { id: c.id, axis: wheelAxle(c), pivot: c.pos }; if (shape !== 'caster') return [spin];
  return [{ id: wheelForkId(c), fork: true, axis: [M[2], M[5], M[8]], pivot: add(c.pos, scl([M[0], M[3], M[6]], wheelSetting(c, 'trail'))) }, spin];
}
// How round it is: R its radius, edge its edge's, core what is left inside that, ends where its core's discs are along its axle,
// patch how wide what it stands on is at each.
// A narrow tyre touches in one place, one much wider than its edge at both sides.
function wheelShape(c, T = wheelTypeOf(c)) {
  const R = wheelSetting(c, 'radius', T); if (wheelBody(c).shape === 'ball') return { R, W: 2 * R, edge: R, core: 0, ends: [0], patch: 2 * R };
  const W = wheelSetting(c, 'width', T), edge = Math.min(W / 2, 0.4 * R), half = W / 2 - edge;
  const ends = half > 0.15 * W ? [-half, half] : [0]; return { R, W, edge, core: R - edge, ends, patch: W / ends.length };
}
function wheelI(c) {   // its turning inertia about its middle, body axes at rest
  const { W } = wheelShape(c), J = wheelSetting(c, 'inertia'); if (wheelBody(c).shape === 'ball') return [J, 0, 0, 0, J, 0, 0, 0, J];
  const a = wheelAxle(c), across = J / 2 + c.mass * W * W / 12;
  return [0, 1, 2].flatMap(i => [0, 1, 2].map(k => (i === k ? across : 0) + (J - across) * a[i] * a[k]));
}
// Balls round its rim: where it touches as a part that fell off (cargo.js), and what a door closing on it meets (world-animation.js)
function wheelRim(c) {
  const { edge, core, ends } = wheelShape(c), M = wheelRot(c); if (!(core > 0)) return [{ rest: c.pos.slice(), r: edge }];
  return ends.flatMap(y => Array.from({ length: 12 }, (_, k) => ({ rest: add(c.pos, m3v(M, [core * Math.cos(k * Math.PI / 6), y, core * Math.sin(k * Math.PI / 6)])), r: edge })));
}
// Boxes that together are about as round as it is, along its axes: what other robots meet (fleet-collisions.js, cargo.js)
function wheelBoxes(c) { const { R, W } = wheelShape(c); return [[1.42 * R, W, 1.42 * R], [1.86 * R, W, 0.74 * R], [0.74 * R, W, 1.86 * R]]; }
// The wheels of a robot that is only shown where it is (a real one followed, a log replayed), turned as far as it went since it
// was at p, q: each rolls, a caster's fork comes round behind
function wheelsRolled(p, q) {
  const Q = qmat(S.q), was = qmat(q), d = m3v(m3T(Q), sub(S.p, p)), a = Math.atan2(Q[3], Q[0]) - Math.atan2(was[3], was[0]), turn = Math.atan2(Math.sin(a), Math.cos(a)), done = new Set(); if (!(Math.hypot(d[0], d[1]) + Math.abs(turn) > 1e-9)) return;
  for (const c of liveWheels()) {
    const kind = wheelBody(c).shape, own = jst.get((wheelDrive(c) || c).id); if (kind === 'ball' || !own || done.has(own)) continue; done.add(own);
    const fork = kind === 'caster' && jst.get(wheelForkId(c)), at = fork ? wheelHinges(c)[0].pivot : c.pos, went = [d[0] - turn * at[1], d[1] + turn * at[0]], far = Math.hypot(...went); let { f, way } = wheelHolds(c);
    if (fork) { const off = Math.atan2(went[1], went[0]) - Math.atan2(f[1], f[0]) - fork.th; fork.th += Math.atan2(Math.sin(off), Math.cos(off)) * (1 - Math.exp(-far / wheelSetting(c, 'trail'))); const k = Math.cos(fork.th), s = Math.sin(fork.th); f = way = [f[0] * k - f[1] * s, f[1] * k + f[0] * s]; }
    const by = wheelSetting(c, 'radius') * (f[0] * way[0] + f[1] * way[1]); if (Math.abs(by) > 1e-5) own.th += (went[0] * way[0] + went[1] * way[1]) / by;
  }
}
// Where what it is on holds it, from its middle: its axle, the top of its fork, the top of its socket
function wheelHeld(c) {
  const shape = wheelBody(c).shape, R = wheelSetting(c, 'radius'); if (shape === 'tyre') return [0, 0, 0];
  return m3v(wheelRot(c), shape === 'ball' ? [0, 0, 1.15 * R] : [wheelSetting(c, 'trail'), 0, 1.5 * R]);
}

// A new one, where it goes at first: beside the frame, left then right, the first two ahead and the next behind, a caster in the
// middle of its end; under it, or as low as those there already. drive: on a gear motor of its own, j.
function wheelNew(kind) {
  const caster = kind === 'caster', [L, B, H] = frameDims(), there = wheels(), c = mkWheel('', 0, 0, 0, caster ? { wtype: 'caster' } : {}), { R, W } = wheelShape(c), named = s => { let n = 1, t = s; while (cfg.comps.some(x => x.name === t)) t = s + ' ' + ++n; return t; };
  let k = 0, side, x, y; const taken = () => there.some(w => Math.hypot(w.pos[0] - x, w.pos[1] - y) < R + wheelShape(w).R);
  do { side = caster ? 0 : k % 2 ? -1 : 1; x = (caster ? [-0.4, 0.4, 0] : [0.3, -0.3, 0])[(caster ? k : k >> 1) % 3] * L; y = side * (B / 2 + 0.005 + W / 2); } while (taken() && ++k < 12);
  const word = side > 0 ? 'Left' : 'Right', floor = Math.min(...there.map(w => w.pos[2] - wheelShape(w).R)); let z = -H / 2 - wheelHeld(c)[2], j = null;
  if (kind === 'drive') {
    j = mkJoint(named(word + ' motor'), x, side * (B / 2 + 0.005), 0, { hingeAz: 90 * side }); motorUse(j, 'gearmotor', {}, cfg.comps); z = -H / 2 - Math.max(...jointContacts(j).map(p => p.rest[2] + p.r));
  }
  if (there.length) z = floor + R; c.name = named(caster ? 'Caster' : word + ' wheel'); if (side < 0) c.hingeAz = -90;
  c.pos = [x, y, z].map(v => +v.toFixed(4)); if (j) { j.pos = [j.pos[0], j.pos[1], c.pos[2]].map(v => +v.toFixed(4)); c.parent = j.id; c.pos[1] = +(j.pos[1] + side * W / 2).toFixed(4); }
  return { c, j };
}

/* ───────── what its tyre does: its type's code ───────── */
//   function model(st, p, params, dt) { … return { load, damp, along, across, roll, twist }; }
// Runs for each place it touches (st: that place's memory, new when it touches again). p: t; depth, how far it is pressed in
// [m]; along, across, how fast it slides there, the way it rolls and along its axle [m/s]; turn, how fast it turns on its axle
// [rad/s]; grip, the surface's share of a dry floor's. It returns
//   load           what it pushes back with [N]
//   along, across  the most it holds before it slips, those two ways, as shares of its load
// and may return
//   damp           how much of the load each m/s of bouncing takes [N·s/m]
//   roll           what it takes to keep it rolling, a share of its load
//   twist          how hard it is to turn on the spot, as an arm [m]: times its load, that couple
//   creep          how much less far than it rolls it goes, as a share, pushing with as much as its load: less push, less of that
//   rollers        what its rollers take to turn, a share of its load: it gives way across them at that, and still holds along
//   angle          those two ways, turned to the left [rad]: the slant of a mecanum wheel's rollers
//   fork           the friction a caster's fork turns against [N·m]
const WHEEL_SHAPES = ['tyre', 'caster', 'ball'];
const WHEEL_CODE = { made: new Map(), of: new WeakMap() }, WHEEL_TAKES = ['t', 'depth', 'along', 'across', 'turn', 'grip'], WHEEL_GIVES = { load: 1, damp: 0, along: 1, across: 1, roll: 0, twist: 0, creep: 0, rollers: 0, angle: 0, fork: 0 };   // (1: it must)
// What a wheel is besides its type: a setting can't have these names, as both are kept in the part
const WHEEL_OWN = ['id', 'type', 'name', 'pos', 'wtype', 'hingeAz', 'hingeEl', 'known', 'parent', 'parentPoint', 'selfPoint', 'mass', 'body', 'cog', 'points', 'deviceW'];
const wheelSetNames = T => Object.keys(T.params || {}).filter(k => !Array.isArray(T.params[k]));
const wheelModel = T => modelOf(WHEEL_CODE, T, () => JSON.stringify([T.model, wheelSetNames(T)]), () => {
  const { num, rec, opt, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num])));
  return { names: ['st', 'p', 'params', 'dt'], args: [state(), nums(WHEEL_TAKES), nums(wheelSetNames(T)), num], ret: rec(Object.fromEntries(Object.entries(WHEEL_GIVES).map(([k, must]) => [k, must ? num : opt(num)]))) };
}, wheelSetNames);
function wheelTypeErrors(t) {
  const e = [], P = t.params, b = t.body || {}, size = (k, what) => { if (!(P[k] >= 0.0005 && P[k] <= 2)) e.push(`params.${k}: ${what} [m]`); };
  if (!WHEEL_SHAPES.includes(b.shape)) e.push('body.shape: tyre (on its axle), caster (a tyre under a fork that turns) or ball');
  size('radius', 'how big it is, from its middle'); if (b.shape !== 'ball') size('width', 'how wide its tyre is');
  if (b.shape === 'caster') size('trail', 'how far its axle is behind its fork\'s');
  if (b.rollers != null && !(Number.isInteger(b.rollers) && b.rollers >= 3 && b.rollers <= 60)) e.push('body.rollers: how many it has round it, 3 to 60');
  for (const k of Object.keys(P)) if (WHEEL_OWN.includes(k)) e.push('params.' + k + ': a wheel has a ' + k + ' of its own, name it another way');
  if (t.presets != null) e.push(...typePresetErrors(t));
  if (typeof t.model !== 'string' || t.model.length > 20000 || !/\bfunction\s+model\s*\(/.test(t.model)) e.push('model: rn code, function model(st, p, params, dt), up to 20000 characters');
  else if (typeof rnCompileAll === 'function' && !e.length) { const m = wheelModel(t); if (m.error) e.push('model: ' + m.error); }
  return e;
}
// A wheel becomes one of another type: what it was set to for the one before goes
function wheelSwap(c, id) {
  const was = wheelTypeOf(c), T = TYPES.wheels[id]; if (!T || T === was) return;
  for (const k of [...Object.keys(was.params), 'body']) delete c[k];
  if (id === 'tyre') delete c.wtype; else c.wtype = id; c.mass = T.mass;
}

/* ───────── where it touches ───────── */
// A wheel as the physics wants it (sim.js contactPoints; cargo.js, for one that came off):
// c, b the body it turns with, rest its middle and axle its axle at rest, its rim, its shape, its settings in its model's order, places
// its memory at each of its edges, st what its model said, now what it does (for the page).
function wheelTouching(c, b = 0, hub = null) {
  const T = wheelTypeOf(c), m = wheelModel(T), shape = wheelShape(c, T);
  return { c, b, rest: c.pos.slice(), axle: wheelAxle(c), hub, rim: wheelRim(c), shape, m, set: m.error ? [] : m.names.map(k => wheelSetting(c, k, T)), places: shape.ends.map(() => ({ held: null })), st: {}, now: { load: 0, slides: 0 } };
}
const wheelsNow = (on, pts) => liveWheels().map(c => wheelTouching(c, on(c), pts.find(p => p.c === c)));   // (pts: every point of the robot that touches, a wheel's hub among them)
// A wheel's edge is a disc (middle C, axle a, radius core), rounded off by r. The nearest of that disc to q:
const discNear = (C, a, core, q) => { const d = sub(q, C), r = sub(d, scl(a, dot(d, a))), l = nrm(r); return add(C, l > core ? scl(r, core / l) : r); };
// Where it touches a flat face (its corners in order), from the side its hub is on: { depth, n: the way out, q: the place, x: the
// disc's place nearest to it }, or null. On the face, with the lowest of its rim; else on one of its edges.
function discTouch(C, a, core, r, face) {
  const raw = crs(sub(face[1], face[0]), sub(face[2], face[0])), size = nrm(raw); if (size < 1e-14) return null;
  const s = dot(raw, sub(C, face[0])) / size, n = scl(raw, (s < 0 ? -1 : 1) / size), high = Math.abs(s), lean = dot(n, a), flat = Math.sqrt(Math.max(0, 1 - lean * lean)), over = high - core * flat;
  if (over >= r) return null;
  const low = flat > 1e-6 ? sub(C, scl(sub(n, scl(a, lean)), core / flat)) : C, foot = sub(low, scl(n, over)), on = { depth: r - over, n, q: foot, x: low }, N = face.length;
  const inside = face.every((A, i) => dot(raw, crs(sub(face[(i + 1) % N], A), sub(foot, A))) >= 0); if (inside && over >= 0) return on;
  let best = null; const cuts = [];
  for (let i = 0; i < N; i++) {
    const A = face[i], B = face[(i + 1) % N], d = sub(B, A), L = nrm(d); if (!(L > 1e-9)) continue;
    const u = scl(d, 1 / L), sA = dot(sub(A, C), a), sB = dot(sub(B, C), a);
    if (sA * sB < 0) {   // it goes through the disc's plane
      const q = add(A, scl(d, sA / (sA - sB))), in_ = sub(C, q), l = nrm(in_); cuts.push(q);
      if (l < core) {   // …through the disc: out across that edge, and across the rim there
        if (l < 1e-9) continue; const m = scl(in_, 1 / l), w = crs(crs(a, m), u), k = nrm(w), way = scl(w, (dot(w, m) < 0 ? -1 : 1) / k), depth = (core - l) * dot(m, way) + r;
        if (!best || depth > best.depth) best = { depth, n: way, q, x: sub(C, scl(m, core)) }; continue;
      }
    }
    if (nrm(sub(C, add(A, scl(u, clamp(dot(sub(C, A), u), 0, L))))) >= core + r) continue;
    // Along an edge its distance to the disc falls, then grows: the least is where it runs along neither way
    const at = t => { const q = add(A, scl(u, t)), x = discNear(C, a, core, q), gap = sub(q, x); return { t, q, x, gap, slope: dot(gap, u) }; };
    let from = at(0), to = at(L), p = from.slope >= 0 ? from : to.slope <= 0 ? to : null;
    if (!p) for (let k = 0, f = from.slope, g = to.slope; k < 24; k++) {
      p = at(from.t + (to.t - from.t) * f / (f - g)); if (Math.abs(p.slope) < 1e-8 || to.t - from.t < 1e-8) break;
      if (p.slope < 0) { from = p; f = p.slope; g /= 2; } else { to = p; g = p.slope; f /= 2; }
    }
    const l = nrm(p.gap); if (l < r && l > 1e-9 && (!best || r - l > best.depth)) best = { depth: r - l, n: scl(p.gap, -1 / l), q: p.q, x: p.x };
  }
  if (cuts.length === 2 && (inside || !best || best.depth < r)) {   // (its core is in the face: straight out)
    const [A, B] = cuts, d = sub(B, A), t = clamp(dot(sub(C, A), d) / (dot(d, d) || 1), 0, 1); if (nrm(sub(C, add(A, scl(d, t)))) < core) return on;
  }
  return best;
}
// Each triangle of a mesh whose bounds come within half of p, along each axis
function meshAround(mesh, p, half, visit) {
  const { list, box, next, from, to, edge } = meshFlat(mesh), apart = (a, i) => a[i] > p[0] + half[0] || a[i + 1] > p[1] + half[1] || a[i + 2] > p[2] + half[2] || a[i + 3] < p[0] - half[0] || a[i + 4] < p[1] - half[1] || a[i + 5] < p[2] - half[2];
  for (let i = 0; i < next.length;) { if (apart(box, i * 6)) { i = next[i]; continue; } for (let j = from[i]; j < to[i]; j++) if (!apart(edge, j * 6)) visit(list[j].v); i++; }
}
function discShape(b, C, a, core, r, put) {   // (b as terrain.js has it: a box, a mesh, or one of those that moves)
  if (b.body) {
    const { R, RT, origin, pivot, v, w } = b.pose;
    return discShape(b.body, m3v(RT, sub(C, origin)), m3v(RT, a), core, r, h => { const q = add(origin, m3v(R, h.q)); put({ ...h, q, n: m3v(R, h.n), x: add(origin, m3v(R, h.x)), velocity: add(v, crs(w, sub(q, pivot))), turn: w }); });
  }
  if (!b.mesh) {   // (a box: its sides that the hub is outside of)
    for (let i = 0; i < 3; i++) {
      const side = C[i] > b.hi[i] ? b.hi[i] : C[i] < b.lo[i] ? b.lo[i] : null; if (side === null) continue;
      const j = (i + 1) % 3, k = (i + 2) % 3, corner = (y, z) => { const p = [0, 0, 0]; p[i] = side; p[j] = y; p[k] = z; return p; };
      const h = discTouch(C, a, core, r, [corner(b.lo[j], b.lo[k]), corner(b.hi[j], b.lo[k]), corner(b.hi[j], b.hi[k]), corner(b.lo[j], b.hi[k])]); if (h) put(h);
    }
    return;
  }
  const o = b.origin, at = sub(C, o), half = a.map(x => core * Math.sqrt(Math.max(0, 1 - x * x)) + r);
  meshAround(b.mesh, at, half, v => { const h = discTouch(at, a, core, r, v); if (h) put({ ...h, q: add(h.q, o), x: add(h.x, o) }); });
}
// Every place an edge touches: the ground and what is near. One that lies in the surface of a deeper one is left out: the seam
// between two boards or two triangles of a floor is no step.
function discHits(C, a, { core, edge: r, R }, near) {
  const hits = [];
  if (C[2] < R) {   // the ground: straight under its lowest point
    const flat = Math.hypot(a[0], a[1]), k = flat > 1e-6 ? core / flat : 0, x = [C[0] + a[2] * a[0] * k, C[1] + a[2] * a[1] * k, C[2] - flat * flat * k], depth = r - x[2];
    if (depth > 0) hits.push({ depth, n: [0, 0, 1], q: [x[0], x[1], 0], x, what: 'the ground', ground: true, key: 'ground' });
  }
  for (const b of near) if (nearBox(C, R, b)) discShape(b, C, a, core, r, h => { h.what = b.what; h.key = b.obj ?? b; h.grip = b.grip; hits.push(h); });
  if (hits.length < 2) return hits;
  const out = []; hits.sort((p, q) => q.depth - p.depth);
  for (const h of hits) if (!out.some(o => h.depth <= r - dot(sub(h.x, o.q), o.n) + 1e-5)) out.push(h);
  return out;
}
// Where a wheel (one of wheelsNow) touches, its middle at C and its axle along a (world axes), added to list as sim.js takes them:
// { pt: whose, Q: the place, h, held: its memory there, wheel, a }
function wheelTouches(w, C, a, near, list) {
  w.now.load = w.now.slides = 0; const hub = w.hub && w.hub.held;   // (squashed so far that its hub is in the thing: that one knows the way out)
  w.shape.ends.forEach((e, i) => {
    let hits = discHits(e ? add(C, scl(a, e)) : C, a, w.shape, near); if (hub) hits = hits.filter(h => !hub.some(m => m.key === h.key && dot(m.n, h.n) < -0.3));
    const place = w.places[i]; if (!hits.length) { place.held = null; return; }
    const held = heldAt(place, hits); hits.forEach((h, k) => list.push({ pt: w, Q: h.q, h, held: held[k], wheel: w, a }));
  });
}
// The friction a caster's fork turns against now (h: its hinge): what its tyre's model said last
const forkHolds = h => { const w = cPts.wheels.find(w => wheelForkId(w.c) === h.id); return w && w.now.load > 0 ? w.now.fork || 0 : 0; };
// The two ways it slides on a surface: the way it rolls, and across that
function wheelWays(a, n) { const f = crs(a, n), l = nrm(f); if (l < 0.02) return alongSurface(n); const x = scl(f, 1 / l); return [x, crs(n, x)]; }
// What its tyre does at one place it touches (held: its memory there), or null if its model failed: it is a plain thing then
function wheelRun(w, held, depth, slides, turn, grip, dt) {
  const m = w.m, out = held.out || (held.out = {}); if (m.error) return deviceSays(w.st, 'Wheel', w.c.name, m.error), null;
  const A = deviceArena(held, m), at = m.at; A[at.t] = S.t; A[at.depth] = depth; A[at.along] = slides[0]; A[at.across] = slides[1]; A[at.turn] = turn; A[at.grip] = grip; A[m.dt] = dt;
  for (let i = 0; i < w.set.length; i++) A[m.set + i] = w.set[i];
  const why = modelRun(m, held, out); deviceSays(w.st, 'Wheel', w.c.name, why); if (why) return null;
  const E = w.shape.ends, share = 1 / E.length; out.load *= share; out.damp *= share; out.fork *= share; if (E.length > 1) out.twist = Math.max(0, out.twist - out.along * E[1]);   // (a wide one: half at each edge, which already makes some of what turning it takes)
  return out;
}
if (typeof module !== 'undefined') module.exports = { WHEEL_TAKES, WHEEL_GIVES, wheelModel, wheelTypeErrors, wheelShape, discTouch, discHits };
