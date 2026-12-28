'use strict';
// Robots that drive: what their wheels do for them, worked out from the design. Each driven wheel's figures for the program
// (rt-program.js RT_DESIGN "wheel…"), and how it stands, how fast and how steep it goes (docs/simulation-physics.md, "What a
// robot that drives can do"). It is all asked of the parts' own code, the wheels' and the motors'. The physics takes nothing
// from here: there a wheel is turned, and rolls (wheels.js).

// It flies: it has a propeller. It drives: it has none, and a wheel that a motor turns.
const robotFlies = (comps = cfg.comps) => comps.some(c => c.type === 'motor');
const robotDrives = (comps = cfg.comps) => !robotFlies(comps) && comps.some(c => c.type === 'wheel' && wheelDrive(c));

/* ───────── what turns a wheel ───────── */
// The motors that turn its wheels
const wheelMotors = () => [...new Set(wheels().map(wheelDrive).filter(Boolean))];
// The motors a robot goes by, as its motor test, its charts and the picture of it from above count them: a flyer's
// propellers', else those that turn its wheels, in the outputs' order (0: the first), as its program does (kept until the design changes)
const goesBy = new WeakMap();
function robotMotors() {
  if (robotFlies()) return actuators();
  let K = goesBy.get(cfg); if (!K || K.rev !== designRevision || K.types !== typesRev || K.C !== cfg.computers) goesBy.set(cfg, K = { rev: designRevision, types: typesRev, C: cfg.computers, list: drivenWheels().filter(Boolean).map(w => w.j) });
  return K.list;
}
// What each is told now, a part of its full command: 0 to 1, a wheel's -1 to 1 (null: let go)
const robotMotorsNow = () => robotFlies() ? actuators().map(c => act.get(c.id)?.u) : robotMotors().map(j => jointPart(j));
// The volts a joint's motor has from a pack at its rated charge
function motorVolts(j, T = motorTypeOf(j)) {
  if (T.supply) return T.supply;
  const C = computers(), src = consumerSource(C, cfg.comps, 'motor:' + j.id); return src ? sourceSpec(C, src, cfg.comps).vrated : 0;
}
// What it gives at full command (or a part of it), turning at `speed` [rad/s]: its torque less its own friction [N·m]. One
// that is only told a speed or a torque keeps to its settings; the others say it themselves (their model).
function motorGives(j, speed, volts = motorVolts(j), T = motorTypeOf(j), part = 1) {
  const x = motorCommand(j, T), face = motorFace(j, T);
  if (x.unit === 'rad/s' || x.unit === 'N·m') return volts > 0.5 && speed < motorSetting(j, 'rate', T) * D2R ? part * motorSetting(j, 'torque', T) : 0;
  const st = {}; let on = null; for (let k = 0; k < 4; k++) on = motorRun(j, st, T, x.zero + part * face.hi * face.per, 0, speed, volts, 25, PDT);
  return on.torque - on.friction;
}
// How much of its full command it needs to begin to turn (0 to 0.5)
function motorStart(j, volts = motorVolts(j), T = motorTypeOf(j)) {
  let lo = 0, hi = 0.5; if (motorGives(j, 0, volts, T, 0.001) > 0 || !(motorGives(j, 0, volts, T, hi) > 0)) return 0;
  for (let k = 0; k < 12; k++) { const mid = (lo + hi) / 2; if (motorGives(j, 0, volts, T, mid) > 0) hi = mid; else lo = mid; }
  return hi;
}
// How fast it turns at full command against `load` [N·m]: [rad/s], 0: it doesn't
function motorTop(j, load = 0, volts = motorVolts(j)) {
  const over = w => motorGives(j, w, volts) - load; if (!(over(0) > 0)) return 0;
  let lo = 0, hi = 1; while (over(hi) > 0 && hi < 1e5) { lo = hi; hi *= 2; }
  for (let k = 0; k < 30 && hi - lo > 1e-4 * hi; k++) { const mid = (lo + hi) / 2; if (over(mid) > 0) lo = mid; else hi = mid; }
  return lo;
}

/* ───────── which way it carries the robot ───────── */
// How a wheel holds the floor, from its own code: { along, across, roll, rollers, way: the direction it holds, body axes }.
// One with rollers holds along one way only: a mecanum's lies askew.
function wheelHolds(c) {
  const M = wheelRot(c), f = [M[0], M[3]], w = wheelTouching(c), on = wheelRun(w, {}, 0.0005, [0, 0], 0, 1, PDT) || { along: 0, across: 0, roll: 0, rollers: 0, angle: 0 };
  const a = on.rollers > 0 ? on.angle || 0 : 0, k = Math.cos(a), s = Math.sin(a);
  return { along: on.along, across: on.across, roll: on.roll || 0, rollers: on.rollers || 0, f, way: [f[0] * k - f[1] * s, f[1] * k + f[0] * s] };
}
const WHEEL_KIND = { 'µs': 1, duty: 1, 'rad/s': 2, 'N·m': 3 };   // what its motor is told: how much of its power, a speed it holds itself, a torque
// The wheels the flight controller's outputs turn, one entry an output (null: it turns none): { j, list, R, x, y: where they
// stand, kind, top, full, step, ahead, left, turn }. ahead, left, turn: how fast the motor turns [rad/s] for the robot going
// 1 m/s ahead, 1 m/s to the left, turning left at 1 rad/s, with no slip the way the wheel holds.
function drivenWheels(b = typeof boardOf === 'function' ? boardOf('core') : null) {
  const on = new Map(); for (const c of wheels()) { const j = wheelDrive(c); if (j) on.set(j, [...(on.get(j) || []), c]); }
  return (b && on.size ? runtimeChannels(b) : []).map(ch => {
    const list = on.get(ch.j), T = list && motorTypeOf(ch.j), kind = T ? WHEEL_KIND[ch.unit] || 0 : 0; if (!kind) return null;
    const mean = f => list.reduce((s, c) => s + f(c), 0) / list.length, R = mean(c => wheelSetting(c, 'radius')), x = mean(c => c.pos[0]), y = mean(c => c.pos[1]);
    const { f, way } = wheelHolds(list[0]), per = 1 / (R * (f[0] * way[0] + f[1] * way[1])), counts = motorCounts(ch.j, T);
    return { j: ch.j, list, R, x, y, kind, top: kind === 2 ? ch.face.hi * ch.face.per : motorTop(ch.j), full: ch.face.hi * ch.face.per, step: counts > 0 ? 2 * Math.PI / counts : 0,
      ahead: way[0] * per, left: way[1] * per, turn: (x * way[1] - y * way[0]) * per };
  });
}
// The other way round: how far the robot goes for each radian its wheels turn, the least-squares inverse of K, its wheels'
// [ahead, turn, left]. A way they can't carry it (tyres don't go sideways) is none: null for that one.
function wheelWay(K) {
  const base = [], used = [];   // the ways they do carry it, each less what the ones before it say already
  for (const k of [0, 1, 2]) {
    let v = K.map(r => r[k]); const size = Math.hypot(...v); if (!(size > 1e-6)) continue;
    for (const b of base) { const d = v.reduce((s, x, i) => s + x * b[i], 0); v = v.map((x, i) => x - d * b[i]); }
    const left = Math.hypot(...v); if (left < 0.02 * size) continue; base.push(v.map(x => x / left)); used.push(k);
  }
  if (!used.length) return [null, null, null];
  const n = used.length, M = used.map((a, i) => [...used.map(c => K.reduce((s, r) => s + r[a] * r[c], 0)), ...used.map((_, c) => +(i === c))]);
  for (let c = 0; c < n; c++) {
    let p = c; for (let i = c + 1; i < n; i++) if (Math.abs(M[i][c]) > Math.abs(M[p][c])) p = i; [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c]; M[c] = M[c].map(x => x / d); for (let i = 0; i < n; i++) if (i !== c) { const q = M[i][c]; M[i] = M[i].map((x, k) => x - q * M[c][k]); }
  }
  return [0, 1, 2].map(k => { const i = used.indexOf(k); return i < 0 ? null : K.map(r => used.reduce((s, u, c) => s + M[i][n + c] * r[u], 0)); });
}
// What it weighs and where its middle of mass is: as it is, or as it was built (one only looked at: the gallery's)
const robotMass = () => truth || massProps('truth', cfg.comps, restAngle);
// How far ahead of the robot's middle [m] the place is that it turns about when its wheels can't carry it sideways: where its tyres
// hold it, each as hard as what it carries lets it (a caster comes round, rollers give way)
function wheelsAbout() {
  const pts = groundPoints(), M = robotMass(), loads = standLoads(pts, M.m * G, M.c[0], M.c[1]); let sum = 0, all = 0;
  pts.forEach((p, i) => {
    if (!p.wheel || wheelBody(p.c).shape !== 'tyre') return; const { f, across, rollers } = wheelHolds(p.c); if (rollers) return;
    const k = (loads ? loads[i] : 1) * across * f[0]; sum += k * (p.x * f[0] + p.y * f[1]); all += k * f[0];
  });
  return all > 0 ? sum / all : 0;
}
// What a program can take of them (rt-program.js RT_DESIGN), a number for each output
function designWheels(b) {
  const W = drivenWheels(b), D = W.filter(Boolean); if (!D.length) return {};
  const way = wheelWay(D.map(w => [w.ahead, w.turn, w.left])), can = [0, 2, 1].map(k => !!way[k]), r = v => +(+v).toPrecision(6) + 0, each = f => W.map(w => w ? r(f(w)) : 0), back = k => each(w => way[k] ? way[k][D.indexOf(w)] : 0);
  // how fast each speeds up with all of them at full command: they push all that moves, themselves and their motors' rotors too
  const by = w => Math.abs(can[0] ? w.ahead : w.left), pushed = robotMass().m + wheels().reduce((s, c) => s + wheelSetting(c, 'inertia') / wheelSetting(c, 'radius') ** 2, 0) + D.reduce((s, w) => s + motorSetting(w.j, 'inertia') * by(w) ** 2, 0);
  const speeds = D.reduce((s, w) => s + Math.max(0, motorGives(w.j, 0)) * by(w), 0) / pushed;
  return { 'wheel.kind': each(w => w.kind), 'wheel.top': each(w => w.top), 'wheel.full': each(w => w.full), 'wheel.start': each(w => w.kind === 1 ? motorStart(w.j) : 0), 'wheel.quick': each(w => speeds * by(w)), 'wheel.step': each(w => w.step),
    'wheel.ahead': each(w => can[0] ? w.ahead : 0), 'wheel.left': each(w => can[1] ? w.left : 0), 'wheel.turn': each(w => can[2] ? w.turn : 0),
    'wheel.wayAhead': back(0), 'wheel.wayLeft': back(2), 'wheel.wayTurn': back(1), 'wheel.about': can[1] ? 0 : r(1000 * wheelsAbout()) };
}

/* ───────── legs ───────── */
// Two wheels, each at the end of a leg: a thigh that a motor turns at the hip, a shin that one turns at the knee (rt-program.js
// RT_DESIGN "leg…"). What rides on the hips, what a knee and an axle carry (a rod's weight goes to its two ends, by where its
// middle is), and the outputs of each. Both legs alike, thigh and shin as long, folded as far; else null: a program keeps its own.
function legsNow(b) {
  const W = drivenWheels(b), at = W.map((w, i) => w && { ...w, i }).filter(Boolean).sort((p, q) => q.y - p.y); if (at.length !== 2) return null;
  const up = c => { let p = parentOf(c); while (p && p.type !== 'joint') p = parentOf(p); return p || null; }, chans = runtimeChannels(b);
  const L = at.map(w => { const knee = up(w.j), hip = knee && up(knee); return hip && !up(hip) && { w, hip, knee, outs: [hip, knee, w.j].map(j => chans.findIndex(c => c.j === j)) }; });
  if (!L.every(l => l && l.outs.every(i => i >= 0) && [l.hip, l.knee].every(j => motorTurns(j) === 'range' && dot(jointAxis(j), jointAxis(l.w.j)) > 0.999))) return null;
  const O = L[0].hip.pos, flat = (p, q) => [q[0] - p[0], q[2] - p[2]], bones = L.map(l => [flat(l.hip.pos, l.knee.pos), flat(l.knee.pos, l.w.j.pos)]), long = Math.hypot(...bones[0][0]), bent = Math.atan2(-bones[0][0][0], -bones[0][0][1]);
  if (!(long > 0.02) || !bones.every(([t, s]) => Math.abs(Math.hypot(...t) - long) < 0.005 * long && Math.abs(Math.hypot(...s) - long) < 0.005 * long && Math.abs(Math.atan2(-t[0], -t[1]) - bent) < 0.01 && Math.abs(Math.atan2(-s[0], -s[1]) + bent) < 0.01) || Math.hypot(...flat(O, L[1].hip.pos)) > 0.002) return null;
  const body = [], hips = [], sum = [0, 0]; let spin = 0;
  for (const c of cfg.comps) {
    if (c.type === 'hang') continue; const j = up(c), k = L.findIndex(l => l.hip === j || l.knee === j || l.w.j === j); if (k < 0) { body.push(c); continue; }
    if (c.type === 'wheel') spin += wheelSetting(c, 'inertia') / 2;
    if (j === L[k].w.j) { sum[1] += c.mass / 2; continue; }
    const thigh = j === L[k].hip, [u, v] = bones[k][+!thigh], p = flat((thigh ? L[k].hip : L[k].knee).pos, posePoint(c, partMassRest(c), restAngle).p), far = clamp((p[0] * u + p[1] * v) / (long * long), 0, 1);
    if (thigh) hips.push(c.mass * (1 - far)); sum[thigh ? 0 : 1] += c.mass * far / 2; if (!thigh) sum[0] += c.mass * (1 - far) / 2;
  }
  const M = massProps('truth', body, restAngle), hung = hips.reduce((s, m) => s + m, 0), m = M.m + hung, [mx, mz] = flat(O, M.c), x = mx * M.m / m, z = mz * M.m / m;
  return { outs: L.map(l => l.outs), long, bent, m, x, z, turns: M.J[4] + M.m * ((mx - x) ** 2 + (mz - z) ** 2) + hung * (x * x + z * z), knee: sum[0], axle: sum[1], spin: spin + L.reduce((s, l) => s + motorSetting(l.w.j, 'inertia') / 2, 0) };
}
function designLegs(b) {
  const l = legsNow(b), r = v => +v.toPrecision(4) + 0; if (!l) return {};
  return { 'leg.outs': l.outs.flat(), 'leg.bones': [r(l.long), r(l.bent * R2D)], 'leg.body': [l.m, l.x, l.z, l.turns].map(r), 'leg.weights': [l.knee, l.axle, l.spin].map(r) };
}

/* ───────── how it stands, and what it can do ───────── */
// Its program holds it up on its wheels (the panel's "balances")
function robotBalances() { try { return JSON.parse(rtText(softwareOf()?.project?.panel) || '{}').balances === true; } catch (e) { return false; } }
// Where it may touch the ground: each wheel's lowest place, and the rest of it. { c, x, y, z, k: its stiffness, wheel }
function groundPoints() {
  const pts = contactPoints(), out = [];
  for (const w of wheelsNow(() => 0, pts)) { const on = wheelRun(w, {}, 0.0005, [0, 0], 0, 1, PDT); out.push({ c: w.c, x: w.rest[0], y: w.rest[1], z: w.rest[2] - w.shape.R, k: on ? on.load * w.shape.ends.length / 0.0005 : CONTACT.stiffness, wheel: true }); }
  for (const p of pts) if (p.c?.type !== 'wheel') out.push({ c: p.c || null, x: p.rest[0], y: p.rest[1], z: p.rest[2] - p.r, k: CONTACT.stiffness });
  return out;
}
// The load on each point [N] when what it weighs, W, bears down at x, y: on springs, on a floor that is flat. null: it tips over.
function standLoads(pts, W, x, y) {
  const low = Math.min(...pts.map(p => p.z)); let on = pts.map(p => p.z < low + 0.002), h = null;
  for (let k = 0; k < 40; k++) {
    const A = [[0, 0, 0, W], [0, 0, 0, W * x], [0, 0, 0, W * y]];
    pts.forEach((p, i) => { if (on[i]) { const v = [1, p.x, p.y], z = p.z - low; for (let r = 0; r < 3; r++) { for (let c = 0; c < 3; c++) A[r][c] += p.k * v[r] * v[c]; A[r][3] += p.k * v[r] * z; } } });
    h = null;
    if (on.filter(Boolean).length >= 3) h = solveLin(A.map(r => r.slice(0, 3)), A.map(r => r[3]));
    if (!h || !h.every(Number.isFinite) || Math.hypot(h[1], h[2]) > 0.6) {   // (on two or fewer: it leans over until something else touches)
      const next = pts.map((p, i) => on[i] ? Infinity : p.z).reduce((b, z, i) => z < b[0] ? [z, i] : b, [Infinity, -1])[1]; if (next < 0) return null; on[next] = true; continue;
    }
    const now = pts.map(p => h[0] + h[1] * p.x + h[2] * p.y - (p.z - low) > 0); if (now.every((v, i) => v === on[i])) return pts.map((p, i) => on[i] ? p.k * (h[0] + h[1] * p.x + h[2] * p.y - (p.z - low)) : 0);
    on = now;
  }
  return null;
}
// What it can do on this ground: { points: [{ c, wheel, load }], speed [m/s], side [m/s], turn [rad/s], climb [rad], ends: what
// ends the climb (grip, power, tips), verdict, title, trouble: what is wrong, can: what it can do, why: both }. null: it doesn't drive.
const driveNot = trouble => ({ points: [], speed: 0, side: 0, turn: 0, climb: 0, ends: '', verdict: 'bad', title: 'Can\'t drive', trouble, can: '', why: trouble });
const DRIVE_ENDS = { grip: 'its wheels slip', power: 'its motors stall', tips: 'it tips back' };
function driveCalc() {
  if (!robotDrives()) { const j = robotFlies() ? null : wheels().map(c => parentOf(c)).find(p => p?.type === 'joint' && wheelSpin(p) >= 0); return j ? driveNot(`${j.name} is told an angle. For a wheel, give it its Speed command.`) : null; }
  const W = drivenWheels().filter(Boolean), M = robotMass(), w = M.m * G, floor = envr.grip ?? 1, pts = groundPoints(), low = Math.min(...pts.filter(p => p.wheel).map(p => p.z)), high = M.c[2] - low;
  const res = driveNot('');
  const say = (verdict, title, trouble) => Object.assign(res, { verdict, title, trouble, why: [trouble, res.can].filter(Boolean).join(' ') });
  const other = wheels().map(wheelDrive).find(j => j && !W.some(x => x.j === j));
  if (!W.length) return say('bad', 'Can\'t drive', other ? `${other.name} isn't driven by the flight controller: wire it to that board${WHEEL_KIND[motorCommand(other).unit] ? '' : ', and give it its Speed command'}.` : 'No motor turns its wheels.');
  const held = robotBalances(), rides = pts.filter(p => p.wheel).length, stand = (P, N, x, y) => held ? P.map(p => p.wheel ? N / rides : 0) : standLoads(P, N, x, y);   // (up on its wheels: they carry it all)
  const flat = stand(pts, w, M.c[0], M.c[1]); if (!flat) return say('bad', 'Falls over', 'Its weight isn\'t over its wheels. Move them apart, or add a caster.');
  res.points = pts.map((p, i) => ({ c: p.c, wheel: !!p.wheel, load: flat[i] })).filter(p => p.wheel || p.load > 0);
  const hold = new Map(wheels().map(c => [c, wheelHolds(c)])), way = wheelWay(W.map(x => [x.ahead, x.turn, x.left]));
  const drag = loads => pts.reduce((s, p, i) => s + loads[i] * (!p.wheel ? CONTACT.grip : wheelBody(p.c).shape === 'ball' ? hold.get(p.c).along : hold.get(p.c).roll), 0);
  // the speed at which the motors, sharing what rolling takes, give no more: the slowest wheel's
  const roll = drag(flat), most = k => way[k === 'ahead' ? 0 : k === 'turn' ? 1 : 2] ? Math.min(...W.filter(x => Math.abs(x[k]) > 1e-6).map(x => (x.kind === 2 ? x.top : motorTop(x.j, roll / W.length * x.R)) / Math.abs(x[k]))) : 0;
  res.speed = most('ahead'); res.turn = most('turn'); res.side = most('left');
  if (!(res.speed > 0) && !(res.side > 0)) return say('bad', 'Can\'t drive', way[0] || way[2] ? 'Its motors are too weak to turn its wheels.' : 'Its wheels don\'t carry it ahead: turn their axles across the way it goes.');
  // a slope ahead: its weight bears down further back the steeper it is, and pulls it back
  const push = new Map(W.map(x => [x.j, Math.max(0, motorGives(x.j, 0.1 * x.top)) / x.R])), can = way[0] ? 1 : 0;
  for (let a = 0.5; a <= 60 && can; a += 0.5) {
    const s = Math.sin(a * D2R), c = Math.cos(a * D2R), loads = stand(pts, w * c, M.c[0] - high * s / c, M.c[1]); if (!loads) { res.ends = 'tips'; break; }
    if (loads.some((l, i) => !pts[i].wheel && l > 0.02 * w) && !flat.some((l, i) => !pts[i].wheel && l > 0.02 * w)) { res.ends = 'tips'; break; }   // (it leans back onto its frame)
    let grips = 0, pulls = 0; for (const x of W) { const f = Math.abs(hold.get(x.list[0]).way[0]), N = x.list.reduce((n, q) => n + loads[pts.findIndex(p => p.c === q)] * hold.get(q).along * floor, 0) * f; grips += N; pulls += Math.min(N, push.get(x.j) * f); }
    const need = w * s + drag(loads); if (pulls < need) { res.ends = grips < need ? 'grip' : 'power'; break; }
    res.climb = a * D2R;
  }
  const drags = res.points.filter(p => !p.wheel && p.load > 0.02 * w), up = Math.round(res.climb * R2D), n = (v, d) => +v.toFixed(d);
  res.can = `Up to ${n(res.speed || res.side, 2)} m/s${res.turn ? ' and ' + Math.round(res.turn * R2D) + '°/s' : ''}, up slopes of ${up}°` + (res.ends ? ` (then ${DRIVE_ENDS[res.ends]}).` : '.');
  if (drags.length) return say('warn', 'Drags', `${[...new Set(drags.map(p => p.c?.name || 'Its frame'))].join(', ')} rest${drags.length > 1 ? '' : 's'} on the ground: add a caster there, or lower its wheels.`);
  if (!res.turn) return say('warn', 'Can\'t turn', 'Only straight on: it needs two driven wheels, one on each side.');
  if (up < 3) return say('warn', 'Weak', 'It hardly climbs: give it stronger motors, or a slower gear.');
  return say('good', held ? 'Balances' : 'Drives', '');
}
if (typeof module !== 'undefined') module.exports = { wheelWay };
