'use strict';
// Airframe configuration, simulation state, controller plumbing, physics stepping and the
// flight-envelope check. The physics formulas are in laws.js.

/* ───────── configuration ───────── */
let uid = 1;
const base = o => Object.assign({ id: uid++ }, o);
function mkMotor(name, x, y, z, o = {}) { return withProp(base(Object.assign({ type: 'motor', name, pos: [x, y, z], tilt: 0, az: 0, tmax: 6, spin: 1, push: false, tsens: false, telem: true, tmaxC: 120, cool: 1, failHeat: true, failMode: 'stop', failLoss: 50, tau: 0.03, pitch: 'fixed', fm: 0.6, mass: 0.06, health: 100, healthKnown: true }, o))); }
function withProp(c) { if (!c.prop) c.prop = +clamp(0.035 * Math.sqrt(c.tmax), 0.05, 0.2).toFixed(3); return c; }
function mkMass(name, x, y, z, o = {}) { return base(Object.assign({ type: 'mass', name, pos: [x, y, z], shape: 'box', mass: 0.2, size: [0.08, 0.05, 0.03], radius: 0.04, length: 0.1, known: true, aero: 'prism', inc: 0 }, o)); }
function mkHang(name, x, y, z, o = {}) { return base(Object.assign({ type: 'hang', name, pos: [x, y, z], length: 0.5, mass: 0.15, known: true }, o)); }
const r3 = v => +v.toFixed(3);
// The layouts a drone starts from: defaults/layouts/*.json. Each time one is built its parts get numbers of their own.
const PRESETS = Object.fromEntries(Object.entries(LL_DEFAULTS.layouts).map(([key, L]) => [key, { label: L.label, blank: L.blank, cargoTask: L.cargoTask,
  build() {
    const comps = JSON.parse(JSON.stringify(L.comps)), off = uid - Math.min(...comps.map(c => c.id));
    for (const c of comps) { c.id += off; if (c.parent != null) c.parent += off; uid = Math.max(uid, c.id + 1); }
    return { frame: L.frame, frameShape: L.frameShape, comps, mode: L.mode, ...(L.battery ? { battery: { ...defaultBattery(L.battery.type), ...L.battery } } : {}) };
  },
  // (its boards, or the default ones, its ESC type and what its parts are wired to; the parts are the design's by now, numbered in the same order)
  ...(L.boards || L.esc || L.wiring ? { computers() {
    const C = { ...defaultComputers(), ...(L.boards ? { boards: JSON.parse(JSON.stringify(L.boards)) } : {}) }, core = C.boards.find(b => b.tasks.includes('core')), E = LL_DEFAULTS.hardware.esc[L.esc], first = Math.min(...L.comps.map(c => c.id)), now = Math.min(...cfg.comps.map(c => c.id));
    const { board, ...parts } = L.wiring || {};
    C.wiring = { parts: {}, boards: E || board ? { [core.id]: { ...(E ? Object.fromEntries(ESC_FIELDS.map(f => [f, E[f]])) : {}), ...board } } : {} };
    for (const [id, p] of Object.entries(parts)) C.wiring.parts[+id - first + now] = { board: core.id, ...p };
    return C;
  } } : {}) }]));
let cfg = { frame: { mass: 0.45 }, comps: [] };
let setpoint = { x: 0, y: 0, z: 1.5, yaw: 0 };
const DEFAULT_ENVIRONMENT = Object.freeze({ wind: 0, windDir: 0, turb: 0.3, spread: 1, texture: 0.8, light: 1, ambient: 25, pressure: 101325, grip: 1, sensorEffects: false, structure: false, rotorSamples: 5,
  fields: Object.freeze([Object.freeze({ name: 'humidity', unit: '%', expr: '50' })]) });   // (world-fields.js: what sensors can read over the world)
const envr = { ...DEFAULT_ENVIRONMENT };   // texture and light matter to optical flow
// No two motors and props are quite alike: each one's thrust, drag and spin-up differ a little from its card
// (a few percent, its own every time, fixed by its id and the world's parts seed). The flight program isn't told.
let spreadCache = new Map();
function spreadOf(c) {
  const k = envr.spread ?? 1, meas = typeof motorMeasured === 'function' && !!motorMeasured(c), hit = spreadCache.get(c.id); if (hit && hit.k === k && hit.seed === worldSeeds.parts && hit.meas === meas) return hit;
  const R = mulberry32(seedHash(worldSeeds.parts, c.id)), n = () => clamp(Math.sqrt(-2 * Math.log(R() + 1e-12)) * Math.cos(2 * Math.PI * R()), -2.5, 2.5);
  const sp = { k, seed: worldSeeds.parts, meas, kT: 1 + 0.03 * k * n(), kQ: 1 + 0.05 * k * n(), J: 1 + 0.1 * k * n() };
  if (meas) sp.kT = 1;   // measured on a scale: the card is this motor's thrust (its drag and spin-up still differ)
  spreadCache.set(c.id, sp); return sp;
}

/* ───────── state ───────── */
// p, v: the frame's centre (the hub) in the world; q, w: its attitude and body rates. Joints carry their own angles (jst).
let S = { p: [0, 0, 1.5], v: [0, 0, 0], q: [1, 0, 0, 0], w: [0, 0, 0], acc: [0, 0, 0], wdot: [0, 0, 0], batt: {}, battV: 16.8, rotors: [], mb: null, crashed: null, t: 0, steps: 0 };
let act = new Map();   // id -> { cmd: what its wire carries, u: how hard it's driven, Omega: prop speed, i: current, T: still-air thrust, out: its model's last word }
let pend = new Map();  // id -> { p, v, Tn }
let truth = null, model = null, nb = [0, 0, 1];
let onCrash = () => {};

const actuators = () => cfg.comps.filter(c => c.type === 'motor');   // thrust inputs; servo joints are in joints.js
// Thrust share the design says a motor gives: its known health.
const hModel = c => c.healthKnown ? c.health / 100 : 1;
// A motor is mounted along its shaft (tilt, az: the way the shaft points, toward the prop). A puller's thrust
// points along the shaft, toward the prop (a tractor); a pusher's prop is pitched the other way, so its thrust
// points back along the shaft, toward the motor, and it blows air away past the prop. Spin is the prop's
// turning seen looking down the shaft at the prop, so a pusher's spin about its thrust axis is the reverse.
function mountDir(c) { const t = c.tilt * D2R, a = c.az * D2R; return [Math.sin(t) * Math.cos(a), Math.sin(t) * Math.sin(a), Math.cos(t)]; }
function actDir(c) { const m = mountDir(c); return c.push ? [-m[0], -m[1], -m[2]] : m; }   // thrust axis at rest
const spinOf = c => c.push ? -c.spin : c.spin;   // spin about the thrust axis, the way rotorWrench takes it
function rotorNow(c, ang = angleTrue) { const P = poseOf(c, ang); return { p: P.p, d: m3v(P.R, actDir(c)) }; }   // where a rotor is and points
function wrenchCol(pos, d, spin, kappa, cog) { const w = rotorWrench(d, sub(pos, cog), 1, spin, kappa); return [w.F[0], w.F[1], w.F[2], w.tau[0], w.tau[1], w.tau[2]]; }
const scl6 = (c, s) => c.map(x => x * s);

/* ───────── shapes in the air ───────── */
// Every solid part is a prism (drag on the face it shows the air: bluffDrag) or a wing (lift and drag: wingAero):
// the frame (cfg.frame.aero) and each rigid mass (c.aero). A wing is a box: chord along X, span along Y, thickness
// along Z, tipped by its incidence (inc, degrees, leading edge up). The flight computers aren't told: to them it's
// an oddly shaped body.
// A box frame's size (cfg.frame.size, [x, y, z] m: a hub, or a plate everything is screwed to); a design saved before
// it had one is the 120 × 120 × 40 mm hub. Its mass sits at its centre (or its own centre of mass) and its inertia,
// landing corners, collisions and the downwash on it follow the size.
const FRAME_BOX = [0.12, 0.12, 0.04];
const FRAME_SIZE_LIMITS = [[0.005, 2], [0.005, 2], [0.0005, 0.5]];
const frameSizeOk = s => Array.isArray(s) && s.length === 3 && s.every((v, i) => Number.isFinite(+v) && +v >= FRAME_SIZE_LIMITS[i][0] && +v <= FRAME_SIZE_LIMITS[i][1]);
const frameWing = () => cfg.frame.aero === 'wing';
const frameDims = () => frameWing() ? [cfg.frame.chord || 0.25, cfg.frame.span || 0.8, cfg.frame.thick || 0.03] : frameSizeOk(cfg.frame.size) ? cfg.frame.size : FRAME_BOX;
function incR(deg) { const a = -(deg || 0) * D2R, c = Math.cos(a), s = Math.sin(a); return [c, 0, s, 0, 1, 0, -s, 0, c]; }   // leading edge (+X) up by deg
// The frame's shape, as a design keeps it.
// (material: what it is made of; arms: how its arms are made: structure.js)
const frameShapeOf = () => ({ aero: frameWing() ? 'wing' : 'prism', size: (frameSizeOk(cfg.frame.size) ? cfg.frame.size : FRAME_BOX).slice(), span: cfg.frame.span ?? 0.8, chord: cfg.frame.chord ?? 0.25, thick: cfg.frame.thick ?? 0.03, inc: cfg.frame.inc ?? 0, polar: cfg.frame.polar, source: cfg.frame.source, cog: cfg.frame.cog, points: cfg.frame.points, material: cfg.frame.material, arms: cfg.frame.arms });
function setFrameShape(o) {
  o = o || {}; const n = (v, d, lo, hi) => isFinite(+v) ? clamp(+v, lo, hi) : d;
  Object.assign(cfg.frame, { aero: o.aero === 'wing' ? 'wing' : 'prism', size: frameSizeOk(o.size) ? o.size.map(Number) : FRAME_BOX.slice(), span: n(o.span, 0.8, 0.1, 4), chord: n(o.chord, 0.25, 0.05, 1.5), thick: n(o.thick, 0.03, 0.005, 0.2), inc: n(o.inc, 0, -20, 20) });
  cfg.frame.polar = o.polar ? FlightPhysics.polar(o.polar) : undefined; cfg.frame.source = o.source;
  validatePartGeometry(o); cfg.frame.cog = o.cog ? o.cog.slice() : undefined; cfg.frame.points = o.points ? JSON.parse(JSON.stringify(o.points)) : undefined;
  cfg.frame.material = materialFix({ material: o.material }).material; cfg.frame.arms = armsFix(o.arms);
}
const isWing = c => c.type === 'mass' && c.aero === 'wing' && (c.shape === 'box' || !!c.model);
const massRot = c => c.type === 'mass' ? m3m(eulerR(...(c.rotation || [0, 0, 0])), incR(c.inc)) : [1, 0, 0, 0, 1, 0, 0, 0, 1];
const setMassRot = (c, R) => { c.rotation = eulerFromR(m3m(R, m3T(incR(c.inc)))); };
const frameRot = () => frameWing() && cfg.frame.inc ? incR(cfg.frame.inc) : [1, 0, 0, 0, 1, 0, 0, 0, 1];
// The frontal area a prism shows along its X, Y and Z [m²].
function frontalAreas(c) {
  if (c.shape === 'sphere') { const a = Math.PI * c.radius ** 2; return [a, a, a]; }
  if (c.shape === 'cylinder') { const s = 2 * c.radius * c.length; return [s, s, Math.PI * c.radius ** 2]; }
  return [c.size[1] * c.size[2], c.size[0] * c.size[2], c.size[0] * c.size[1]];
}
// A box's eight corners (rest, body axes), turned by its incidence.
const boxCorners = (pos, size, R) => [-1, 1].flatMap(x => [-1, 1].flatMap(y => [-1, 1].map(z => add(pos, m3v(R, [x * size[0] / 2, y * size[1] / 2, z * size[2] / 2])))));

/* ───────── mass properties ───────── */
function boxI(m, a, b, c) { return [m * (b * b + c * c) / 12, 0, 0, 0, m * (a * a + c * c) / 12, 0, 0, 0, m * (a * a + b * b) / 12]; }
function shapeI(c) {
  if (c.model) return partSolidInertia(c);
  const m = c.mass; let I;
  if (c.shape === 'sphere') { const I = 0.4 * m * c.radius * c.radius; return [I, 0, 0, 0, I, 0, 0, 0, I]; }
  if (c.shape === 'cylinder') { const r = c.radius, L = c.length, ix = m * (3 * r * r + L * L) / 12; I = [ix, 0, 0, 0, ix, 0, 0, 0, m * r * r / 2]; }
  else I = boxI(m, c.size[0], c.size[1], c.size[2]);
  const R = massRot(c);
  return c.inc || c.rotation ? m3m(m3m(R, I), m3T(R)) : I;
}
const frameI = () => boxI(cfg.frame.mass, ...frameDims());
// Mass, CoG and inertia with every part where its joints put it.
// A thin rod's inertia about its middle: m L²/12 across it, nothing along it.
function rodI(l) { const d = linkDir(l), k = l.mass * l.length * l.length / 12; return [0, 1, 2].flatMap(i => [0, 1, 2].map(j => k * ((i === j ? 1 : 0) - d[i] * d[j]))); }
// The truth is what's on the drone now (a load dropped or picked up, cargo.js); the model is the design, at rest, without the masses its maker said aren't known.
function massProps(which, comps = which === 'truth' ? liveComps() : cfg.comps, ang = which === 'truth' ? angleTrue : restAngle) {
  const items = [{ m: cfg.frame.mass, r: partMassRest(cfg.frame), I: frameI() }];
  for (const c of comps) {
    const pose = () => posePoint(c, partMassRest(c), ang);
    if (c.type === 'motor' || c.type === 'joint' || c.type === 'sensor' || c.type === 'latch') { const P = pose(), I = c.type === 'joint' ? jointI(c) : null; items.push({ m: c.mass, r: P.p, I: I && m3m(m3m(P.R, I), m3T(P.R)) }); }
    else if (c.type === 'mass') { if (which === 'truth' || c.known) { const P = pose(); items.push({ m: c.mass, r: P.p, I: m3m(m3m(P.R, shapeI(c)), m3T(P.R)) }); } }
    else if (c.type === 'link') { if (which === 'truth' || c.known) { const P = pose(); items.push({ m: c.mass, r: P.p, I: m3m(m3m(P.R, rodI(c)), m3T(P.R)) }); } }
    else if (c.type === 'wheel') { const P = pose(); items.push({ m: c.mass, r: P.p, I: m3m(m3m(P.R, wheelI(c)), m3T(P.R)) }); }
  }
  let m = 0, cm = [0, 0, 0]; for (const it of items) { m += it.m; cm = add(cm, scl(it.r, it.m)); } cm = scl(cm, 1 / m);
  const J = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (const it of items) {
    if (it.I) for (let i = 0; i < 9; i++) J[i] += it.I[i];
    const d = sub(it.r, cm), dd = dot(d, d);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) J[i * 3 + j] += it.m * ((i === j ? dd : 0) - d[i] * d[j]);
  }
  return { m, c: cm, J, Jinv: m3inv(J) };
}
function nominalAxis() {
  let s = [0, 0, 0];
  // At rest (manual joints at their set angle), from the rotors that lift: a sideways rotor, like a
  // helicopter's tail rotor, steers but doesn't set which way is up.
  for (const c of actuators()) { const d = rotorNow(c, restAngle).d; s = add(s, scl(d, c.tmax * hModel(c) * Math.max(0, d[2]))); }
  return nrm(s) > 1e-9 ? unit(s) : [0, 0, 1];
}
function syncRuntime() {
  const live = liveComps(), ids = new Set(cfg.comps.map(c => c.id).concat(live.map(c => c.id))), here = new Set(live.map(c => c.id));
  for (const k of [...act.keys()]) if (!ids.has(k)) act.delete(k);
  const hinges = live.filter(c => c.type === 'wheel').flatMap(wheelHinges), turns = new Set(hinges.map(h => h.id));   // (wheels nothing drives)
  for (const k of [...jst.keys()]) if (!ids.has(k) && !turns.has(k)) jst.delete(k);
  for (const h of hinges) if (!jst.has(h.id)) jst.set(h.id, { th: 0, rate: 0, acc: 0 });
  for (const k of [...pend.keys()]) if (!here.has(k)) pend.delete(k);   // (a cable payload that fell is a loose body now)
  const R = qmat(S.q);
  for (const c of cfg.comps.concat(cargo.extra)) {
    if (c.type === 'hang' && !here.has(c.id)) continue;
    if (c.type === 'motor' && !act.has(c.id)) act.set(c.id, { cmd: 0, T: 0, u: 0, v: 0, k: 1, Omega: 0, i: 0 });
    if (c.type === 'joint' && !jst.has(c.id)) { const t0 = restAngle(c); const f = motorFace(c); jst.set(c.id, { cmd: f.zero + (motorTurns(c) === 'range' ? f.per * t0 * R2D : 0), th: t0 + motorSetting(c, 'offset') * D2R, rate: 0, acc: 0 }); }
    if (c.type === 'hang' && !pend.has(c.id)) { const a = add(S.p, m3v(R, posNow(c))); pend.set(c.id, { p: typeof fleetPayloadSpawn === 'function' ? fleetPayloadSpawn(c,a) : [a[0], a[1], a[2] - c.length], v: S.v.slice(), Tn: 0 }); }
  }
  syncSensors();
}
function reseatPend(c) {
  const st = pend.get(c.id); if (!st) return;
  const R = qmat(S.q); const a = add(S.p, m3v(R, posNow(c)));
  const d = sub(st.p, a), L = nrm(d);
  if (L > c.length && L > 1e-6) st.p = add(a, scl(d, c.length / L));
  st.p[2] = Math.max(payloadR(c), st.p[2]); st.Tn = 0;
}
let designRevision = 0;
function recomputeProps() {
  designRevision++;
  materialsWeigh(); flightPrepare();
  truth = massProps('truth'); model = massProps('model');
  buildBodies(); nb = nominalAxis(); syncRuntime();
}

/* ───────── control ───────── */

// The thrust a motor settles at, driven as it is now, in still air [N]
const thrustAsked = (c, u = (act.get(c.id) || {}).u || 0) => isCollective(c) ? c.tmax * clamp(u, 0, 1) : FlightPhysics.commandThrust(flightMotor(c), u, S.battV, flightAtmosphere().rho);
function hubState() { return { hub: S.p, vh: S.v }; }
// One step of the flight controller: the sensor readings go to the design's program, which flies the drone (boards.js).
function control(dt) {
  readSensors();
  boardsControl(dt);
  sensorsDone();
}

/* ───────── physics ───────── */
const PDT = 0.0005;
// Where the airframe can touch the ground or a building: small spheres (rest point, radius r) on the body
// that carries them, posed each step. The hub, each motor and servo, the arms out to them, every box mass,
// rods along their length, and the sensors.
//
// A box is its corners while it's small. A bigger one (a wing, a long battery, the frame as a wing) is spread over
// its whole surface, so a building's edge can't pass between its corners: a thin plate as spheres as thick as it
// across its middle, a solid box as points across each face, no more than about BOX_STEP apart.
const BOX_STEP = 0.05, BOX_SMALL = 0.12, BOX_THIN = 0.03;
function boxPoints(c0, size, R) {
  const big = Math.max(...size);
  if (big <= BOX_SMALL) return boxCorners(c0, size, R).map(p => ({ rest: p, r: 0 }));
  const step = Math.max(BOX_STEP, big / 16), n = size.map(s => Math.max(2, Math.ceil(s / step) + 1));
  const at = (i, k) => (n[k] === 1 ? 0 : (i / (n[k] - 1) - 0.5) * size[k]);
  const out = [], seen = new Set(), put = (x, r) => { const k = x.map(v => v.toFixed(4)).join(); if (!seen.has(k)) { seen.add(k); out.push({ rest: add(c0, m3v(R, x)), r }); } };
  const thin = [0, 1, 2].reduce((a, k) => (size[k] < size[a] ? k : a), 0);
  if (size[thin] <= BOX_THIN) {   // a plate: its middle sheet, as spheres as thick as it
    const [u, v] = [0, 1, 2].filter(k => k !== thin);
    for (let i = 0; i < n[u]; i++) for (let j = 0; j < n[v]; j++) { const x = [0, 0, 0]; x[u] = at(i, u); x[v] = at(j, v); put(x, size[thin] / 2); }
    return out;
  }
  for (let k = 0; k < 3; k++) {   // a solid box: a grid on each pair of faces (the edges and corners among them)
    const [u, v] = [0, 1, 2].filter(q => q !== k);
    for (const sgn of [-0.5, 0.5]) for (let i = 0; i < n[u]; i++) for (let j = 0; j < n[v]; j++) {
      const x = [0, 0, 0]; x[k] = sgn * size[k]; x[u] = at(i, u); x[v] = at(j, v); put(x, 0);
    }
  }
  return out;
}
function contactPoints() {   // (c: whose it is, for its grip)
  const on = c => (MB && MB.of.get(c.id)) || 0;
  const pts = liveWheels().length ? [] : [{ rest: [0, 0, -0.03], b: 0, r: 0, c: cfg.frame }];   // (a foot under it, unless it has wheels to stand on)
  for (const p of boxPoints([0, 0, 0], frameDims(), frameRot())) pts.push({ ...p, b: 0, c: cfg.frame });   // the hub (or the body as a wing)
  for (const c of liveComps()) {
    const b = on(c), put = (rest, r = 0) => pts.push({ rest, b, r, c });
    if (c.type === 'motor' || c.type === 'joint') {
      if (c.type === 'joint' && jointCase(c).solid) for (const p of jointContacts(c)) put(p.rest, p.r);
      else { put(add(c.pos, [0, 0, -0.03])); put(c.pos.slice(), c.type === 'motor' ? 0.018 : 0.015); }
      if (!parentOf(c)) for (const k of [1 / 3, 2 / 3]) pts.push({ rest: scl(c.pos, k), b: 0, r: 0.008, c: cfg.frame });   // the arm from the hub
    } else if (c.type === 'mass') {
      if (c.model) { for (const p of partSolidContacts(c)) put(p.rest, p.r); continue; }
      const hz = c.shape === 'box' ? c.size[2] / 2 : c.shape === 'sphere' ? c.radius : c.length / 2;
      put(add(c.pos, [0, 0, -hz]));
      if (c.shape === 'box') for (const p of boxPoints(c.pos, c.size, massRot(c))) put(p.rest, p.r);
      else if (c.shape === 'sphere') put(c.pos.slice(), c.radius);
      else { put(add(c.pos, [0, 0, c.length / 2 - c.radius]), c.radius); put(add(c.pos, [0, 0, -c.length / 2 + c.radius]), c.radius); }
    } else if (c.type === 'link') { put(linkTip(c)); put(c.pos.slice()); put(add(c.pos, scl(linkDir(c), c.length / 2)), 0.008); }
    else if (c.type === 'sensor') put(add(c.pos, [0, 0, -0.005]), 0.006);
    else if (c.type === 'latch') put(add(c.pos, [0, 0, -0.01]), 0.008);
    else if (c.type === 'wheel') { const s = wheelShape(c); pts.push({ rest: c.pos.slice(), b, r: Math.min(s.core || 0.4 * s.R, s.W / 2), c, reach: s.R }); }   // its hub, for when its tyre gives way that far; the tyre: below
  }
  pts.wheels = wheelsNow(on, pts);
  cReach = Math.max(0.1, ...pts.map(p => nrm(p.rest) + (p.reach || p.r)), ...liveMotors().map(c => nrm(c.pos) + propR(c)));
  return pts;
}
let cPts = Object.assign([{ rest: [0, 0, -0.03], b: 0, r: 0 }], { wheels: [] }), cReach = 0.3;   // how far from the hub any part (or prop tip) reaches
// Friction: what a part holds on a dry, hard floor, as a share of what presses it there (its own setting, what it is made of, or LiftLab's),
// times the surface's share of that (1: such a floor): the ground's in the map's Environment, a thing's own on it.
const CONTACT = LL_DEFAULTS.settings.contact;
const gripOf = c => (c && (c.grip ?? (c.type === 'wheel' ? wheelTypeOf(c).params.grip : materialSetting(c, 'grip')))) ?? CONTACT.grip;
const surfaceGrip = h => h.grip ?? envr.grip ?? 1;
// What each of these contacts of a point holds with (gripForce): kept for as long as it touches the same thing, the same way up,
// and as it goes on to the next thing of one surface (the seam between two boards).
function heldAt(pt, hits) {
  const was = pt.held; if (!was) return pt.held = hits.map(h => ({ key: h.key, n: h.n, f: [0, 0, 0] }));
  const take = fits => { for (let i = 0; i < was.length; i++) if (was[i] && fits(was[i])) { const m = was[i]; was[i] = null; return m; } return null; };
  const now = hits.map(h => take(m => m.key === h.key && dot(m.n, h.n) > 0.7));
  return pt.held = hits.map((h, i) => Object.assign(now[i] || take(m => dot(m.n, h.n) > 0.999) || { f: [0, 0, 0] }, { key: h.key, n: h.n }));
}
// What one contact pushes with, on a robot (dynamics) or on a thing that came off (cargo.js): { f, a force [N]; c, a couple [N·m],
// a wheel's; out, how fast it comes off [m/s] }, world axes. h: what is touched; held: the contact's memory; pt: whose it is; wheel, a:
// a wheel and its axle. v, w: how fast it moves there and turns. gives(u): the mass that gives way along u, turns(u): the inertia
// that does about it, each this contact's share. law: a plain thing's spring; a wheel's is what its type's model says.
// A contact's damping is applied once a step, and on something light it can be more than one step can take: it then reverses the
// motion every step and the thing chatters on the ground, which an IMU feels. So it is capped at what stops that motion in one step.
function contactPush({ pt, h, held, wheel, a }, v, w, gives, turns, law, dt) {
  const n = h.n, relative = h.velocity ? sub(v, h.velocity) : v, out = dot(relative, n), grip = surfaceGrip(h);
  let [t1, t2] = wheel ? wheelWays(a, n) : alongSurface(n), slides = [dot(relative, t1), dot(relative, t2)];
  const turning = wheel && sub(w, h.turn || [0, 0, 0]), tyre = wheel && wheelRun(wheel, held, h.depth, slides, dot(turning, a), grip, dt);
  if (tyre && tyre.angle) { const c = Math.cos(tyre.angle), s = Math.sin(tyre.angle); [t1, t2] = [add(scl(t1, c), scl(t2, s)), sub(scl(t2, c), scl(t1, s))]; slides = [dot(relative, t1), dot(relative, t2)]; }
  const still = tyre ? tyre.load : groundContact(h.depth, 0, law), most = gives(n) * Math.abs(out) / dt, damped = tyre ? -tyre.damp * out : groundContact(h.depth, out, law) - still;
  const load = Math.max(0, still + clamp(damped, -most, most)), hold = tyre ? [tyre.along * load, tyre.across * load] : [gripOf(pt.c) * grip * load, gripOf(pt.c) * grip * load];
  const m = wheel ? held.f : [dot(held.f, t1), dot(held.f, t2)], rolls = tyre && load > 0 ? Math.abs(dot(turning, a)) * wheel.shape.R * tyre.creep / load : 0, g = gripForce(m, slides, hold, [gives(t1), gives(t2)], dt, tyre && tyre.rollers > 0 ? tyre.rollers * load : Infinity, rolls);   // (what a tyre holds turns with it, a plain thing's stays as the ground lies)
  if (!wheel) held.f = add(scl(t1, m[0]), scl(t2, m[1]));
  const f = add(add(scl(t1, g[0]), scl(t2, g[1])), scl(n, load)); if (!tyre) return { f, c: null, out };
  wheel.now.load += load; wheel.now.slides = Math.max(wheel.now.slides, Math.hypot(slides[0] + rolls * g[0], slides[1] + rolls * g[1])); wheel.now.fork = tyre.fork;
  const resist = (k, u, most, creep) => {   // against turning about u, up to `most` [N·m], holding as friction does
    if (!(most > 0)) return [0, 0, 0]; const J = turns(u), x = [held[k] || 0, 0], c = gripForce(x, [dot(turning, u), 0], [most, most], [J, J], dt, Infinity, creep)[0]; held[k] = x[0]; return scl(u, c);
  };
  return { f, c: add(resist('roll', a, tyre.roll * load * wheel.shape.R, 0), resist('twist', n, tyre.twist * load, rolls * 12 / wheel.shape.patch ** 2)), out };   // (its sides creep against each other)
}
// Two directions along a surface: on the ground, x and y
function alongSurface(n) { const t = unit(Math.abs(n[0]) < 0.9 ? [1 - n[0] * n[0], -n[0] * n[1], -n[0] * n[2]] : [-n[1] * n[0], 1 - n[1] * n[1], -n[1] * n[2]]); return [t, crs(n, t)]; }
const propR = c => c.prop || clamp(0.035 * Math.sqrt(c.tmax), 0.05, 0.2);   // prop radius [m]
const propOmega = c => flightMotor(c).Om;
const kappaOf = c => { const mp = flightMotor(c); return mp.ratedQ / Math.max(1e-6, mp.ratedThrust); };
const payloadR = c => 0.025 + 0.035 * Math.cbrt(c.mass);
function washParts() {   // parts the downwash can push: the hub plate and rigid masses (horizontal frontal area); a wing meets it in wingAero
  const parts = frameWing() ? [] : [{ rest: [0, 0, 0], b: 0, area: frameDims()[0] * frameDims()[1] }];
  for (const c of liveComps()) if (c.type === 'mass' && !isWing(c)) parts.push({ rest: c.pos, b: MB.of.get(c.id) || 0, area: c.shape === 'box' ? c.size[0] * c.size[1] : Math.PI * c.radius * c.radius });
  return parts;
}
function crash(why) { if (S.crashed) return; S.crashed = why; for (const a of act.values()) a.cmd = 0; onCrash(); }
// A hard knock (over 3 m/s) ends a flight. A robot on the ground goes on: it is heard (audio.js), and it may get up again.
function hardKnock(what, speed) {
  if (actuators().length) crash(`Hit ${what} at ${speed.toFixed(1)} m/s.`);
  else if (!S.knock || S.t - S.knock.t > 0.3 || S.t < S.knock.t) S.knock = { t: S.t, speed };
}
function windVec() { const g = S.gust || [0, 0, 0]; return [envr.wind * cosd(envr.windDir) + g[0], envr.wind * sind(envr.windDir) + g[1], g[2]]; }
// Turbulence: gusts on top of the steady wind, random and correlated over about 2 s (stronger in stronger wind,
// weaker vertically).
function stepGusts(dt) {
  const tg = 2, sg = (envr.turb ?? 0) * (0.5 + 0.15 * envr.wind), k = sg * Math.sqrt(2 * dt / tg);
  S.gust = withRng(seedHash(worldSeeds.air, 'gust', S.steps), () => (S.gust || [0, 0, 0]).map((g, i) => g - g * dt / tg + k * (i === 2 ? 0.4 : 1) * randn()));
}

/* ───────── motors ───────── */
// Generic motors retain the inferred electrical model. Fixed motor profiles keep
// KV/resistance/inertia independent of prop edits; their attainable thrust is derived.
function motorParams(c) {
  return flightMotor(c);
}

// A collective-pitch rotor (as on a helicopter): its motor's driver holds the rotor at a set speed (its type's model,
// motor-models.js) and the blade pitch sets the thrust, so thrust follows the command after the pitch servo's short lag,
// the rotor doesn't speed up or slow down (no spin-up twist), and it keeps its gyroscopic stiffness. More pitch means
// more drag torque, which the motor supplies and the frame feels the other way.
const isCollective = c => c.pitch === 'collective';
const GOV = 0.85;                                        // governed speed, as a fraction of the fixed-pitch full speed
const collectiveTorque = c => Math.max(1e-4, kappaOf(c)) * c.tmax;   // what turns it at that speed, blades fully pitched [N·m]
function collectiveLoad(c, mp, col) {                    // thrust and drag coefficients at blade pitch col (0–1)
  const Og = GOV * mp.Om;
  return { Og, kT: c.tmax / (Og * Og) * col, kQ: collectiveTorque(c) / (Og * Og) * (0.3 + 0.7 * col ** 1.5) };
}
// This particular motor's shaft and prop (each differs a little from its card: spreadOf), or the stub of a broken one: no
// thrust, almost no drag.
function rotorShaft(c, st, broken) {
  const mp = motorParams(c), sp = spreadOf(c), K = st.shaft;
  if (K && K.mp === mp && K.sp === sp && K.broken === broken) return K;
  const x = { mp, sp, broken, J: mp.J * sp.J, kT: mp.kT * sp.kT, kQ: mp.kQ * sp.kQ, table: mp.table, rhoRef: mp.rhoRef, radius: mp.radius, tScale: mp.table ? sp.kT : 1, qScale: mp.table ? sp.kQ : 1 };
  return st.shaft = broken ? { ...x, table: null, kT: 0, kQ: 0.03 * x.kQ, J: 0.4 * x.J } : x;
}
// What the prop takes from its motor and gives, in this air (what came through it last step), at its tip speed and, on a
// collective rotor, at its blades' pitch (0–1): shaftStep's p.
function rotorLoad(c, st, sh, pitch) {
  const air = flightAtmosphere(), Om = st.Omega || 0, mach = Math.hypot(Om * propR(c) + (st.airPlane || 0), st.airAx || 0) / air.sound;
  const loss = FlightPhysics.propLoss(sh, Om, mach, air.sound);
  st.mach = mach; st.outsidePropData = !!(sh.table && Om > sh.table[sh.table.length - 1][0]);
  const p = { J: sh.J, kT: sh.kT, kQ: sh.kQ, table: sh.table, rhoRef: sh.rhoRef, rho: air.rho, qFactor: (st.airQ || 1) * loss.torque * sh.qScale, tFactor: loss.thrust * sh.tScale };
  if (isCollective(c)) { const L = collectiveLoad(c, sh.mp, clamp(pitch, 0, 1)); p.table = null; p.kT = sh.broken ? 0 : L.kT; p.kQ = sh.broken ? 0.03 * L.kQ : L.kQ; }
  return p;
}

// The air each rotor meets (wind, its own motion, the other rotors' wash) and what that does to its thrust.
// Each disc also meets churned air of its own: small eddies (a tenth of a second) from turbulence and from its own
// wash curling back, much stronger close to the ground or a roof. That's what makes a real hover twitch.
function rotorAir(rotors, K, R, RT, wv, dt) {
  const rho = flightAtmosphere().rho;
  for (const ro of rotors) ro.va = sub(m3v(RT, wv), mbPointVel(K, ro.b, ro.p));   // oncoming air at each disc
  for (let ri = 0; ri < rotors.length; ri++) {
    const ro = rotors[ri], u = add(ro.va, flightRotorWake(ro, rotors, rho));   // plus the other rotors' wash, averaged over overlapping disks
    const pw = add(S.p, m3v(R, ro.p)), h = pw[2] - (terrain.boxes.length ? surfaceBelow(pw) : 0);   // height above the ground or the roof below
    if (dt) {
      const tr = 0.1, sr = (0.15 + (envr.turb ?? 0)) * 1.3 * (1 + 2.5 * Math.exp(-Math.max(0, h) / (6 * ro.R))) * Math.min(1, ro.T / 0.2);
      ro.st.gz = (ro.st.gz || 0) * (1 - dt / tr) + sr * Math.sqrt(2 * dt / tr) * withRng(seedHash(worldSeeds.air, 'eddy', ri, S.steps), randn);
    }
    const ua = dot(u, ro.d) + (ro.st.gz || 0);
    ro.st.airAx = ua; ro.st.airPlane = nrm(sub(u, scl(ro.d, dot(u, ro.d))));
    ro.ae = rotorAero(ro.T, ro.R, -ua, sub(u, scl(ro.d, ua)), h, rho);
    ro.st.airQ = ro.ae.Qfactor ?? 1;   // lagged by one 0.5 ms step; no additional global airflow solve
    ro.st.k = ro.T > 1e-6 ? ro.ae.T / ro.T : 1; ro.st.Teff = ro.ae.T;
  }
}

function dynamics(dt) {
  stepGusts(dt);
  const R = qmat(S.q), RT = m3T(R), wv = windVec(), acts = liveMotors(), N = MB.bodies.length;
  const K = mbKinematics(cat6(S.w, m3v(RT, S.v)));
  const posed = (b, rest) => add(K.ob[b], m3v(K.Rb[b], sub(rest, MB.bodies[b].pivot)));   // a rest point on body b, now (frame axes)
  const fext = MB.bodies.map(() => [0, 0, 0, 0, 0, 0]);
  // Every load also adds to the torque about the centre of mass (frame axes), for the view: gravity adds nothing
  // there, so it is what the rotors, the air, cables and the ground do to the drone's attitude.
  const cgF = truth.c; let tqNet = [0, 0, 0], tqRotors = [0, 0, 0], fRotors = [0, 0, 0];
  const push = (b, F, P) => { fext[b] = add6v(fext[b], mbForce(K, b, F, P)); tqNet = add(tqNet, crs(sub(P, cgF), F)); };   // force F (frame axes) at P
  const pushT = (b, T) => { fext[b] = add6v(fext[b], mbTorque(K, b, T)); tqNet = add(tqNet, T); };
  const toWorld = P => add(S.p, m3v(R, P)), velW = (b, P) => m3v(R, mbPointVel(K, b, P));

  // Gravity on every body at its own centre of mass.
  MB.bodies.forEach((B, i) => { if (B.I.m > 0) push(i, m3v(RT, gravity(B.I.m, G)), posed(i, add(B.pivot, B.I.c))); });

  // Motors: what each one's wire carries → its torque, as its type's model says (motor-models.js) → prop speed → thrust.
  // Each runs on its own source (the main pack unless the power list says otherwise) and draws from it what its model
  // says; the electronics draw on theirs (flightDevicePower). Watts per source, then each source steps: the main pack
  // below, the rest in sourceStep.
  const pm = cargo.pmap, W = new Map(), addW = (id, w) => { if (id != null) W.set(id, (W.get(id) || 0) + w); };
  if (cargo.power) flightDevicePower(addW, dt); else S.deviceW = 0;
  S.motorW = 0; S.shaftW = 0;
  const news = [];   // (motors that just stopped themselves, or went on again)
  const rotors = acts.map(c => {
    const hsc = hsOf(c), st = act.get(c.id), mp = motorParams(c), T = motorTypeOf(c), said = st.out ? st.out.state : 0;
    const src = pm ? pm.motor.get(c.id) : null, V = sourceV(src);   // the volts it gets (0: no source, or it's down)
    const on = motorRun(c, st, T, motorCmd(c, st, st.cmd, T.params.lag ? motorSetting(c, 'lag', T) : 0), 0, st.Omega || 0, V, hsc.T, dt);
    if (hsc.dead) { on.torque = on.amps = on.heat = on.damp = 0; on.watts = V > 0.5 ? mp.idleW : 0; }   // (burnt out, or stopped: its prop only drags it round)
    if (on.state !== said) news.push(c);
    const md = shaftStep(st.Omega || 0, on, rotorLoad(c, st, rotorShaft(c, st, !!hsc.prop), on.pitch), dt);
    st.Omega = md.Omega; st.T = md.T; st.i = on.amps; st.tauM = on.torque; st.u = on.drive;
    addW(src, on.watts); S.motorW += on.watts;
    S.shaftW += Math.max(0, on.torque * md.Omega);
    st.overspeed = mp.maxRpm > 0 && md.Omega * 60 / (2 * Math.PI) > mp.maxRpm;
    heatMotor(c, st, on.heat, mp, dt);
    const b = MB.of.get(c.id) || 0;
    let d = m3v(K.Rb[b], actDir(c));
    if (isCollective(c)) {   // helicopter blades flap: the disc follows the mast a moment behind (world axes), instead of the whole airframe acting as a gyroscope
      const mast = m3v(R, d), tf = 16 / (4 * Math.max(50, md.Omega));   // flapping time constant 16/(γΩ), Lock number γ ≈ 4
      st.disc = st.disc ? unit(add(st.disc, scl(sub(mast, st.disc), Math.min(1, dt / tf)))) : mast;
      d = m3v(RT, st.disc);
    }
    return { c, st, b, p: posed(b, c.pos), d, T: md.T * motorEff(c), R: propR(c), Om: md.Omega, J: st.shaft.J, tauM: on.torque };
  });
  if (news.length) motorNews(news);
  // The pack and the motors pull on each other within a step (more current, more sag, less current), so the voltage
  // the ESCs see settles through their input capacitors (about 2 ms) rather than jumping each step, which would
  // ring once a nearly empty pack's resistance is high.
  for (const [id, w] of W) if (pm && id !== pm.main) sourceStep(id, w, dt);
  if (pm) for (const id of pm.srcs.keys()) if (id !== pm.main && !W.has(id)) sourceStep(id, 0, dt);
  const Ibatt = pm && pm.main != null ? (W.get(pm.main) || 0) / Math.max(1, S.battV) : 0;
  if (pm && pm.main != null) {   // (a connected main pack keeps its voltage even when the flight controller, on a source of its own, is off)
    S.battV += (battStep(Math.max(0, Ibatt), dt) - S.battV) * Math.min(1, dt / 0.002);
    S.battI = hb.cut ? 0 : Ibatt;
  } else { S.battV = 0; S.battI = 0; }

  // Rotors in the air: inflow, wake interaction, ground effect, then the loads on whatever carries them.
  rotorAir(rotors, K, R, RT, wv, dt);
  for (const ro of rotors) {
    const Tw = Math.max(ro.ae.T, 1e-6);
    const rw = rotorWrench(ro.d, [0, 0, 0], Tw, spinOf(ro.c), ro.tauM / Tw);   // thrust, and the stator pushed back by the motor torque
    ro.tqReact = rw.tau;                                                               // (the reaction alone: r = 0 above)
    ro.st.tqR = ro.st.tqR ? add(ro.st.tqR, scl(sub(rw.tau, ro.st.tqR), Math.min(1, dt / 0.1))) : rw.tau.slice();   // smoothed, for the view
    push(ro.b, add(rw.F, ro.ae.H), ro.p);
    tqRotors = add(tqRotors, add(rw.tau, crs(sub(ro.p, cgF), add(rw.F, ro.ae.H))));   // (the rotors' own torque and force: what turns and lifts it on a rope)
    fRotors = add(fRotors, add(rw.F, ro.ae.H));
    const h = isCollective(ro.c) ? [0, 0, 0] : scl(ro.d, spinOf(ro.c) * ro.J * ro.Om);   // the spinning prop's angular momentum (flapping blades don't pass it on)
    pushT(ro.b, sub(rw.tau, crs(mbOmega(K, ro.b), h)));                              // turning it takes a gyroscopic torque
  }
  S.rotors = rotors;
  const airDensity = flightAtmosphere().rho;
  for (const part of washParts()) { const P = posed(part.b, part.rest); push(part.b, wakeLoad(wakeVelocity(P, rotors, airDensity), part.area, airDensity), P); }
  const dr = bodyDrag(S.v, wv, S.w, airDensity); push(0, m3v(RT, dr.F), [0, 0, 0]); pushT(0, dr.tau);
  // Shapes in the air: each wing's lift and drag (in the wind, its own motion and the rotors' wash), each blunt part's drag.
  S.aero = [];
  const aeroPart = (b, P, Rw, wing, dims, areas, settings) => {
    const air = sub(m3v(RT, wv), mbPointVel(K, b, P)), u = m3v(m3T(Rw), wing ? add(air, wakeVelocity(P, rotors, airDensity)) : air);
    let F, at = P;
    if (wing) { const w = wingAero(u, dims[0], dims[1], airDensity, settings?.polar); F = m3v(Rw, w.F); at = add(P, m3v(Rw, [w.xcp, 0, 0])); }
    else F = m3v(Rw, bluffDrag(u, areas, airDensity, settings?.dragCd));
    push(b, F, at);
    if (wing) {   // for the view: drag is the part along the air past it, lift the rest (across it); its angle of attack and airspeed
      const a = m3v(Rw, u), V = nrm(a), dh = V > 1e-6 ? scl(a, 1 / V) : [0, 0, 0], D = scl(dh, dot(F, dh));
      S.aero.push({ b, P: at, F, L: sub(F, D), D, alpha: Math.atan2(u[2], -u[0]) * R2D, V: Math.hypot(u[0], u[2]) });
    }
  };
  if (frameWing()) aeroPart(0, [0, 0, 0], frameRot(), true, frameDims(), null, cfg.frame);
  for (const c of liveComps()) if (c.type === 'mass') { const b = MB.of.get(c.id) || 0; aeroPart(b, posed(b, c.pos), m3m(K.Rb[b], massRot(c)), isWing(c), c.size, isWing(c) ? null : frontalAreas(c), c); }

  // Hanging payloads on cables.
  for (const c of liveComps()) {
    if (c.type !== 'hang') continue; const st = pend.get(c.id); if (!st) continue;
    const b = MB.of.get(c.id) || 0, P = posed(b, c.pos), aw = toWorld(P), va = velW(b, P);
    const dv = sub(st.p, aw), L = nrm(dv); let Fc = [0, 0, 0], Tn = 0;
    if (L > 1e-9) { const n = scl(dv, 1 / L); Tn = cableTension(L - c.length, dot(sub(st.v, va), n), c.mass); Fc = scl(n, Tn); }
    st.Tn = Tn; push(b, m3v(RT, Fc), P);
    const wash = m3v(R, wakeLoad(wakeVelocity(m3v(RT, sub(st.p, S.p)), rotors, airDensity), Math.PI * payloadR(c) ** 2, airDensity));
    const Fp = add(add(add(scl(Fc, -1), gravity(c.mass, G)), payloadDrag(st.v, wv, airDensity)), wash);
    st.v = add(st.v, scl(Fp, dt / c.mass)); st.p = add(st.p, scl(st.v, dt));
    if (st.p[2] < payloadR(c)) { st.p[2] = payloadR(c); if (st.v[2] < 0) st.v[2] = 0; st.v[0] *= 0.995; st.v[1] *= 0.995; }
    if (terrain.boxes.length) for (const h of terrainContacts(st.p, payloadR(c), terrainNear(st.p, payloadR(c) + 0.05), st.prev, st)) {   // a payload swung into a building
      st.p = add(st.p, scl(h.n, h.depth)); const vn = dot(sub(st.v,h.velocity||[0,0,0]), h.n); if (vn < 0) st.v = sub(st.v, scl(h.n, vn)); st.v = scl(st.v, 0.995);
    }
    st.prev = st.p.slice();
  }
  // Ground and buildings: a contact spring at every point that's inside something, along the way out (groundContact), and
  // friction along it that holds until it slips (gripForce). Hitting anything at more than 3 m/s is a crash (hardKnock);
  // bumping into a wall slower isn't, but the props may not survive it (below).
  const near = (terrain.boxes.length ? terrainNear(S.p, cReach + 0.2 + nrm(S.v) * 0.02) : []).concat(cargoSolids(S.p, cReach + 0.2 + nrm(S.v) * 0.02, null, typeof fleet !== 'undefined' && fleet.ready));   // cable balls use the shared dynamic collision solver
  const touching = [];
  for (const pt of cPts) {
    if (pt.b >= N) continue;
    const P = posed(pt.b, pt.rest), pw = toWorld(P);
    if (pw[2] >= pt.r && !near.length) { pt.prev = pw; pt.held = null; continue; }
    const hits = terrainContacts(pw, pt.r, near, pt.prev, pt); pt.prev = pw; if (!hits.length) { pt.held = null; continue; }
    const held = heldAt(pt, hits);
    hits.forEach((h, i) => touching.push({ pt, P: pt.r ? sub(P, m3v(RT, scl(h.n, pt.r - h.depth))) : P, h, held: held[i] }));   // (where it touches, not its middle)
  }
  for (const w of cPts.wheels) if (w.b < N) wheelTouches(w, toWorld(posed(w.b, w.rest)), m3v(R, m3v(K.Rb[w.b], w.axle)), near, touching);
  for (const t of touching) {
    const { pt, h, wheel } = t, P = t.P || m3v(RT, sub(t.Q, S.p));
    if (S.struck && !S.crashed && h.n[2] > 0.3 && dot(m3v(R, nb), [0, 0, 1]) < 0.94 && !h.velocity && rotors.some(ro => hsOf(ro.c).prop)) crash(`Came down after a prop hit ${S.struck}.`);   // (leaning over 20°: not a landing on the props it has left)
    const share = touching.length, { f, c, out } = contactPush(t, velW(pt.b, P), wheel && m3v(R, mbOmega(K, pt.b)), u => massAt(K, pt.b, P, m3v(RT, u)) / share, u => inertiaAt(K, pt.b, m3v(RT, u)) / share, CONTACT, dt);
    if (out < -3 && !S.crashed) hardKnock(h.ground ? 'the ground' : (h.n[2] > 0.7 ? 'the top of ' : '') + h.what, -out);
    push(pt.b, m3v(RT, f), P); if (c) pushT(pt.b, m3v(RT, c));
  }
  propStrikes(rotors, toWorld, near);
  // Joints: each one's motor sees its command after its delay and pushes as its type's model says; a failed one is stuck,
  // or turns loose; one that swings between two ends stops hard a little past them.
  const tauJ = new Array(N).fill(0), dampJ = new Array(N).fill(0);
  for (let i = 1; i < N; i++) {
    const j = MB.bodies[i].j, st = jst.get(j.id); if (!st) continue;
    if (MB.bodies[i].own) { tauJ[i] = j.fork ? jointFriction(st, forkHolds(j), st.th, st.rate, MB.bodies[i].turns, dt) : 0; continue; }   // (nothing drives it: a wheel on its own axle, a caster's fork)
    const T = motorTypeOf(j), rate = st.rate || 0, off = motorSetting(j, 'offset', T) * D2R, V = T.supply ? servoV(T.supply) : sourceV(pm ? pm.motor.get(j.id) : null);
    st.volts = V;
    const said = st.out ? st.out.state : 0, on = motorRun(j, st, T, motorCmd(j, st, jointCmd(j), motorSetting(j, 'lag', T)), st.th - off, rate, st.volts, hsOf(j).T, dt);
    if (on.state !== said) motorNews([j]);
    heatJoint(j, T, on.heat, dt);
    const bad = jointFault(j, st, dt); let t = bad ? bad.torque : on.torque + jointFriction(st, on.friction, st.th, rate, MB.bodies[i].armature, dt);
    dampJ[i] = (bad || on).damp * dt; if (bad) st.stick = null;
    if (motorTurns(j, T) === 'range') {
      const x = st.th - off, over = Math.abs(x) - (motorSetting(j, 'range', T) + 5) * D2R;
      if (over > 0) t += -Math.sign(x) * 50 * over - 0.5 * rate;
    }
    tauJ[i] = t; st.tq = t;
  }
  // Torque about the centre of mass, smoothed over about 0.15 s for the view (step to step it jitters with the
  // controller's corrections).
  const TQS = 0.15;
  S.tqRaw = tqNet; S.tq = S.tq ? add(S.tq, scl(sub(tqNet, S.tq), Math.min(1, dt / TQS))) : tqNet.slice();
  // Everything together: the frame and every joint, solved as one articulated body.
  const sol = mbSolve(K, fext, tauJ, dampJ);
  const al = top3(sol.a0), acl = add(bot3(sol.a0), crs(S.w, m3v(RT, S.v)));   // spatial → ordinary acceleration of the hub
  S.acc = m3v(R, acl); S.wdot = al;
  S.v = add(S.v, scl(S.acc, dt)); S.p = add(S.p, scl(S.v, dt));
  S.w = add(S.w, scl(al, dt));
  const dq = qmul(S.q, [0, S.w[0], S.w[1], S.w[2]]); S.q = qnorm(S.q.map((x, i) => x + 0.5 * dq[i] * dt));
  for (let i = 1; i < N; i++) {
    const st = jst.get(MB.bodies[i].j.id); if (!st) continue;
    st.acc = sol.qdd[i]; st.rate = (st.rate || 0) + st.acc * dt; st.th += st.rate * dt;
  }
  if (N > 1) truth = massProps('truth');
  S.mb = { K: mbKinematics(cat6(S.w, m3v(m3T(qmat(S.q)), S.v))), acc: sol.acc };   // for the sensors
  if (!S.crashed) {
    const up = dot(m3v(R, nb), [0, 0, 1]);
    if (!isFinite(S.p[0] + S.p[1] + S.p[2] + S.q[0] + S.w[0])) { crash('The state became invalid (NaN). '); S.p = [setpoint.x, setpoint.y, 0.2]; S.v = [0, 0, 0]; S.w = [0, 0, 0]; S.q = [1, 0, 0, 0]; S.mb = null; }
    else if (up < -0.17 || nrm(S.w) > 35 || Math.abs(S.p[0]) > 40 || Math.abs(S.p[1]) > 40 || S.p[2] > 40) flightEnds(up);
  }
}
// What ends a flight. A robot on the ground may turn over, spin and drive as far as it likes.
function flightEnds(up) {
  const M = actuators(); if (!M.length) return;
  if (up < -0.17) crash(M.some(c => hsOf(c).prop) ? 'Flipped over after losing a prop.' : 'Flipped over. The actuators could not hold the attitude.');
  else crash(nrm(S.w) > 35 ? 'Spun out of control. Check yaw authority and spin directions.' : 'Flew away from the target.');
}
function finishPhysStep() {
  // Dynamic payload contacts can support the drone: its IMU must feel those
  // impulses, just as it feels ground-contact forces in the dynamics solver.
  const impact=S.contactImpulse;
  if(impact && S.mb){
    const RT=m3T(qmat(S.q)),vb=m3v(RT,S.v),old=S.mb.K.v[0];
    const dw=scl(impact.dw,1/PDT);
    // Keep ordinary acceleration unchanged when replacing the spatial velocity.
    // Sensor impulses are averaged over each sensor's sampling interval below.
    const a0=cat6([0,0,0],scl(sub(crs(S.w,vb),crs(top3(old),bot3(old))),-1));
    const K=mbKinematics(cat6(S.w,vb)),extra=mbAccHeld(K,a0);
    S.mb={K,acc:S.mb.acc.map((a,i)=>add6v(a,extra[i]))};
    S.acc=add(S.acc || [0,0,0],scl(impact.dv,1/PDT));S.wdot=add(S.wdot || [0,0,0],dw);
  }
  sampleSensors(PDT);S.contactImpulse=null;healthStep();if(S.steps%40===0)pushHist();
}
function physStep(deferSamples=false) { S.contactImpulse=null;S.steps++;if(S.steps%2===0)control(PDT*2);dynamics(PDT);cargoStep(PDT);S.t+=PDT;if(!deferSamples)finishPhysStep(); }

// Every flight starts on the ground, motors stopped, under the target (or at the start point if a building is in
// the way); the flight computers then start as if just powered on, and the simulator arms and takes off for you.
let spawnAt = [0, 0, 0];
// Whether something is in the way of a start at x, y, up to `top`, within `room` of the drone's middle.
// (a mesh is in the way where it is solid or its surface is beside the drone, not everywhere in its bounds: you can start inside a room)
function startBlocked(x, y, top, room) {
  const sides = Array.from({ length: 8 }, (_, k) => [Math.cos(k * Math.PI / 4), Math.sin(k * Math.PI / 4), 0]);
  const near = (p, b) => !b.mesh || insideBox(p, b) || sides.some(d => terrainShapeRay(b, p, d, room) < Infinity);
  for (let z = 0.3; z <= Math.max(0.3, top) + 0.01; z += 0.4) if (terrainNear([x, y, z], room).some(b => near([x, y, z], b))) return true;
  return false;
}
function resetSim() {
  if (fleet.active) { endFlyTo('Started again.'); fleet.active.goal = null; }
  resetHealth(); nb = nominalAxis();   // parts repaired, 
  S.packs = new Map(); S.convs = new Map();   // the other sources' state (sourcesReset, after the power map), the converters'
  cargoReset();                        // every part back on board, the items to pick up where they're set
  buildBodies(); cPts = contactPoints();
  if (terrain.boxes.length && startBlocked(setpoint.x, setpoint.y, setpoint.z, cReach + 0.4)) {   // a building in the way: start again at the start point, in the open, beside a drone that is there
    const s = typeof fleet !== 'undefined' && fleet.ready ? fleetSpawn({ x: 0, y: 0 }, true, fleet.active) : { x: 0, y: 0 };
    Object.assign(setpoint, { x: s.x, y: s.y, z: 1.5 });
    if (typeof syncSp === 'function') syncSp();
    healthEvent('Started again at the start point: the target was against a building.', 'info');
  }
  // level, facing the target heading, resting on its lowest point
  S.q = matToQuat(m3m(frameFrom([0, 0, 1], [cosd(setpoint.yaw), sind(setpoint.yaw), 0]), m3T(frameFrom(nb, [1, 0, 0]))));
  const R0 = qmat(S.q); let low = 0;
  for (const pt of cPts) low = Math.min(low, m3v(R0, pt.rest)[2] - (pt.reach || pt.r || 0));
  S.p = [setpoint.x, setpoint.y, surfaceBelow([setpoint.x, setpoint.y, 0.3]) - low + 0.001]; spawnAt = S.p.slice();   // (a room's floor lies just over the ground)
  S.v = [0, 0, 0]; S.w = [0, 0, 0]; S.gust = [0, 0, 0]; S.crashed = S.struck = S.knock = null; S.t = 0; S.steps = 0; S.tq = null; S.tqRaw = null; S.contactImpulse=null;
  pend.clear(); act.clear(); jst.clear(); syncRuntime();
  battReset(); sourcesReset();         // every source charged again
  S.mb = { K: mbKinematics([0, 0, 0, 0, 0, 0]), acc: MB.bodies.map(() => [0, 0, 0, 0, 0, 0]) };
  resetSensors();
  truth = massProps('truth'); model = massProps('model');
  hist.t.length = hist.tilt.length = hist.err.length = hist.util.length = 0; trail.length = 0;
  boardsStart();
}

// A spinning prop that touches anything breaks. The disc's rim is checked at 16 points against the ground
// and nearby buildings; a stopped prop just rests against things.
const propRoom = new WeakMap();   // rotor → how near an open surface is: { p: its hub then, mesh, room [m] }
// An open surface has no inside for the rim to be in: the disc touches it where a blade, hub to tip, goes through it.
function propCuts(b, ro, hub, rim) {
  const mesh = b.mesh || b.body.mesh, K = propRoom.get(ro.c); if (K && K.mesh === mesh && !b.body && nrm(sub(hub, K.p)) + ro.R < K.room) return false;
  if (!b.body) { const near = meshNearest(mesh, sub(hub, b.origin), ro.R + 0.1), room = near ? near.d : ro.R + 0.1; propRoom.set(ro.c, { p: hub, mesh, room }); if (room > ro.R) return false; }
  return rim.some(P => terrainShapeRay(b, hub, scl(sub(P, hub), 1 / ro.R), ro.R) < ro.R);
}
function propStrikes(rotors, toWorld, near) {
  const sheets = near.filter(openMesh);
  for (const ro of rotors) {
    const s = hsOf(ro.c); if (s.prop || ro.Om * ro.R < 12) continue;   // tips slower than 12 m/s: not spinning in earnest
    const d = ro.d, e1 = unit(crs(d, Math.abs(d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])), e2 = crs(d, e1);
    const rim = Array.from({ length: 16 }, (_, k) => { const a = k * Math.PI / 8; return toWorld(add(ro.p, add(scl(e1, ro.R * Math.cos(a)), scl(e2, ro.R * Math.sin(a))))); });
    let what = null; for (const P of rim) if ((what = solidAt(P, near))) break;
    if (!what && sheets.length) { const hub = toWorld(ro.p); what = sheets.find(b => propCuts(b, ro, hub, rim))?.what; }
    if (what) { breakDevice(ro.c, 'prop', 'hit ' + what); S.struck = what; }
  }
}

/* ───────── flight envelope ───────── */
// Attainable accelerations form a zonotope: the sum of each input's segment [lo, hi]·column.
// Hover is feasible when the acceleration hover needs lies inside it. Headroom along each axis is
// the distance from that point to the zonotope boundary.
function envelopeCalc() {
  const k = 4, gens = [];
  const sj = steerJoints();
  const sets = [];   // what each rotor can really make: its thrust (0 to full) along any direction its servos can swing it to
  for (const c of liveMotors()) {
    const h = motorEff(c) * flightAvailable(c) / Math.max(1e-6, c.tmax); if (h <= 0) continue;   // actual voltage, density and output ceiling
    const toK = col => { const f = scl([col[0], col[1], col[2]], 1 / truth.m), al = m3v(truth.Jinv, [col[3], col[4], col[5]]); return [dot(f, nb), al[0], al[1], al[2]]; };
    const js = chainOf(c).filter(x => sj.includes(x));
    if (js.length) {   // a rotor its steering joints can swing: its thrust at the middle, plus each joint's swing (linearized over its range)
      gens.push({ g: toK((() => { const n = rotorNow(c, restAngle); return wrenchCol(n.p, n.d, spinOf(c), kappaOf(c), truth.c); })()), lo: 0, hi: c.tmax * h });
      let grid = [new Map()];   // every combination of its servos' angles, 7 steps across each range (49 at most)
      for (const j of js) { const R = Math.min(180, jointSpan(j)) * D2R, st = js.length > 1 ? 4 : 7; grid = grid.flatMap(g => Array.from({ length: st }, (_, i) => new Map([...g, [j.id, -R + 2 * R * i / (st - 1)]]))); }
      sets.push(grid.map(g => { const n = rotorNow(c, x => g.has(x.id) ? g.get(x.id) : restAngle(x)); return toK(wrenchCol(n.p, n.d, spinOf(c), kappaOf(c), truth.c)).map(x => x * c.tmax * h); }));
      for (const j of js) {
        const at = th => { const n = rotorNow(c, x => x === j ? th : restAngle(x)); return wrenchCol(n.p, n.d, spinOf(c), kappaOf(c), truth.c); };
        const e = 1e-3, sb = Math.sin(Math.min(90, jointSpan(j)) * D2R) * c.tmax * h;
        gens.push({ g: toK(at(e).map((v, i) => (v - at(-e)[i]) / (2 * e))), lo: -sb, hi: sb });
      }
    } else { const n = rotorNow(c); const g = toK(wrenchCol(n.p, n.d, spinOf(c), kappaOf(c), truth.c)); gens.push({ g, lo: 0, hi: c.tmax * h }); sets.push([g.map(x => x * c.tmax * h)]); }
  }
  let mp = 0, treq = [0, 0, 0];
  for (const c of liveComps()) if (c.type === 'hang') { mp += c.mass; treq = add(treq, crs(sub(posNow(c), truth.c), scl(nb, c.mass * G))); }
  const fz = (truth.m + mp) * G / truth.m, areq = m3v(truth.Jinv, treq);
  const w = [fz, areq[0], areq[1], areq[2]];
  const labels = ['Climb', 'Roll', 'Pitch', 'Yaw'];
  const units = ['g', 'ang', 'ang', 'ang'];
  const res = { k, labels, units, w, rank: rankOf(gens.map(x => x.g), k), n: gens.length };
  if (res.rank < k) {
    res.verdict = actuators().length ? 'bad' : ''; res.title = actuators().length ? 'Not controllable' : 'Stays on the ground';
    res.why = !actuators().length ? 'No propeller lifts it and no wheel drives it: it stands, and moves its joints.'
      : `The actuators control only ${res.rank} of 4 axes (climb, roll, pitch, yaw). Add a motor, a servo or change spin directions.`;
    res.head = null; return res;
  }
  let cnt = 1; for (let i = 0; i < k - 1; i++) cnt = cnt * (gens.length - i) / (i + 1);
  if (cnt > 40000) { res.verdict = 'warn'; res.title = 'Too many actuators'; res.why = 'Envelope check skipped: too many actuator combinations.'; res.head = null; return res; }
  // The attainable set is the sum of every rotor's own set, so its faces lie across k−1 of the rotors' edges:
  // a thrust direction (0 to full), or the step between two directions a servo can swing it to. A swung
  // rotor's sideways push costs it lift (T cos θ up, T sin θ across), which a straight-line guess would miss.
  const H = [], normalsFrom = vecs => {
    const idx = [];
    (function rec(s, d) {
      if (d === k - 1) {
        const rows = idx.map(i => vecs[i]); const nv = new Array(k);
        for (let i = 0; i < k; i++) { const minor = rows.map(r => r.filter((_, j) => j !== i)); nv[i] = (i % 2 ? -1 : 1) * det(minor); }
        const nn = Math.hypot(...nv); if (nn > 1e-9) { const n = nv.map(x => x / nn); H.push(n, n.map(x => -x)); } return;
      }
      for (let i = s; i < vecs.length; i++) { idx[d] = i; rec(i + 1, d + 1); }
    })(0, 0);
  };
  normalsFrom(gens.map(g => g.g));
  const edges = [];
  for (const S of sets) { const sc = Math.max(1e-9, ...S.map(v => Math.hypot(...v))); for (let i = 0; i < S.length; i++) { edges.push(S[i]); for (let j = i + 1; j < S.length; j++) { const e = S[i].map((x, q) => x - S[j][q]); if (Math.hypot(...e) > 1e-3 * sc) edges.push(e); } } }
  let ce = 1; for (let i = 0; i < k - 1; i++) ce = ce * (edges.length - i) / (i + 1);
  if (ce <= 60000) normalsFrom(edges);
  const planes = H.map(n => {   // how far each face sits beyond hover: the sets' reach along n, less hover's
    let h = 0; for (const S of sets) { let b = 0; for (const v of S) b = Math.max(b, n.reduce((s, x, i) => s + x * v[i], 0)); h += b; }
    return { n, m: h - n.reduce((s, x, i) => s + x * w[i], 0) };
  });
  let minM = Infinity; for (const p of planes) minM = Math.min(minM, p.m);
  res.inside = minM > -1e-9;
  res.head = labels.map((_, i) => [-1, 1].map(sg => { let t = Infinity; for (const p of planes) { const ni = p.n[i] * sg; if (ni > 1e-9) t = Math.min(t, p.m / ni); } return t; }));
  const weak = [];
  res.head.forEach((hh, i) => {
    const u = units[i], lo = Math.min(hh[0], hh[1]);
    if (u === 'g') { if (hh[1] < 0.15 * G) weak.push(labels[i] + ' (climb)'); }
    else { const lim = labels[i] === 'Yaw' ? 0.5 : 5; if (lo < lim) weak.push(labels[i]); }
  });
  res.weak = weak;
  if (!res.inside) { res.verdict = 'bad'; res.title = 'Cannot hover'; res.why = 'Hover needs more force or torque than the actuators can make on at least one axis. Reduce mass, move it toward the center, or add thrust.'; }
  else if (weak.length) { res.verdict = 'warn'; res.title = 'Marginal'; res.why = 'Hover is possible, but there is little authority left on: ' + weak.join(', ') + '.'; }
  else { res.verdict = 'good'; res.title = 'Flyable'; res.why = 'Hover sits inside the attainable set with margin on every axis.'; }
  return res;
}

/* ───────── history ───────── */
let hist = { t: [], tilt: [], err: [], util: [] }; const HMAX = 500;
let trail = [];
function pushHist() {
  const R = qmat(S.q); const { hub } = hubState(R); const up = clamp(dot(m3v(R, nb), [0, 0, 1]), -1, 1);
  let util = 0; for (const c of actuators()) { const st = act.get(c.id); util = Math.max(util, thrustAsked(c, st.u) / c.tmax); }
  hist.t.push(S.t); hist.tilt.push(Math.acos(up) * R2D); hist.err.push(nrm(sub(hub, [setpoint.x, setpoint.y, setpoint.z])) * 100); hist.util.push(util * 100);
  if (hist.t.length > HMAX) { for (const k in hist) hist[k].shift(); }
  if (S.steps % 200 === 0) { trail.push(hub); if (trail.length > 600) trail.shift(); }
  if (typeof fvSample === 'function') fvSample();   // (the Flight readouts' charts: flight-views.js)
}
