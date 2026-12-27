#!/usr/bin/env node
'use strict';
// Wheels (js/wheels.js, docs/types.md) and what they stand on, in the simulator itself, without a browser: where a tyre touches, how
// it rolls, drives, slips and stands on a slope; casters, balls, omni and mecanum wheels; floors made of triangles, kerbs, things
// that move under it.
const assert = require('assert');
// node tools/test_wheels.js, or a part of it: 1/3, 2/3, 3/3 (tools/test.py runs them side by side)
const [part, of] = (process.argv[2] || '1/1').split('/').map(Number); let checks = 0, at = 0; const mine = () => at++ % of === part - 1, ok = (c, why) => { checks++; assert(c, why); }, near = (a, b, by, why) => ok(Math.abs(a - b) <= by, `${why}: ${a}, not ${b} ± ${by}`);

(async () => {
  const run = await require('./headless')({ layout: 'blank' });

  /* ── robots to try them on ── */
  run(() => {
    envr.turb = 0;   // (still air: even without wind it moves a little)
    globalThis.T = {
      go: s => fleetStep(Math.round(s * 2000)), yaw: () => { const R = qmat(S.q); return Math.atan2(R[3], R[0]); }, tilt: () => Math.acos(clamp(qmat(S.q)[8], -1, 1)) * R2D,
      motor(name, x, y, z, az, o = {}) { const j = mkJoint(name, x, y, z, { hingeAz: az, stop: 'zero', mode: 'manual', manual: 0 }); for (const k of ['range', 'rate', 'lag', 'torque', 'offset']) delete j[k]; return Object.assign(j, { mtype: 'gearmotor', mass: 0.031 }, o); },
      battery: (o = {}) => mkMass('Battery', 0, 0, 0.02, { battery: true, mass: 0.1, size: [0.07, 0.035, 0.018], ...o }),
      robot(parts, on = [], frame = 0.3) { cfg.frame.mass = frame; setFrameShape({ size: [0.16, 0.1, 0.02] }); cfg.comps = parts; Object.assign(cfg.battery, { cells: 2, cap: 1500 }); structural(); for (const [c, h] of on) attachTo(c, h); structural(); doReset(); },
      // two driven wheels, and a third thing in front
      two(third = 'ball', o = {}, m = {}) { const l = T.motor('Left', -0.04, 0.055, 0, 90, m), r = T.motor('Right', -0.04, -0.055, 0, -90, m), wl = mkWheel('Left wheel', 0, 0, 0, { ...o }), wr = mkWheel('Right wheel', 0, 0, 0, { ...o }), R = wheelSetting(wl, 'radius'), P = TYPES.wheels[third].params;
        const c = mkWheel('Third', 0.06, 0, P.radius - R, { wtype: third }); T.robot([l, r, wl, wr, c, T.battery()], [[wl, l], [wr, r]]); return { l, r, wl, wr, c, drive(a, b = a) { l.manual = a; r.manual = -b; } }; },
      // four wheels that turn freely, their axles across it
      four(o = {}, frame = 0.4) { const w = [[0.06, 0.06], [0.06, -0.06], [-0.06, 0.06], [-0.06, -0.06]].map(([x, y], i) => mkWheel('W' + i, x, y, -0.01, { ...o })); T.robot(w, [], frame); return w; },
      wedge(deg, grip, L = 6) { const h = L * Math.tan(deg * D2R), a = L / 2, b = 1.5, P = [[-a, -b, 0], [-a, b, 0], [a, -b, 0], [a, b, 0], [a, -b, h], [a, b, h]], at = [0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4, 0, 4, 5, 0, 5, 1, 0, 2, 4, 1, 5, 3], mesh = collisionMesh(at.flatMap(i => P[i]));
        terrainSetObjectBoxes([{ lo: mesh.lo, hi: mesh.hi, mesh, origin: [0, 0, 0], what: 'a ramp', obj: 'ramp', grip }], new Set()); T.up = deg; T.L = L; },
      boxes(list) { terrainSetObjectBoxes(list, new Set()); }, clear() { terrainSetObjectBoxes([], new Set()); },
      low: () => -Math.min(...cPts.map(p => p.rest[2] - (p.reach || p.r || 0))), at(x, y, z = 0) { doReset(); S.p = [x, y, z + T.low() + 0.0002]; },   // (a reset puts it where nothing is in its way)
      stand(yaw = 0, part = 0.5) { doReset(); const s = T.up * D2R, low = T.low(); S.q = qmul([Math.cos(s / 2), 0, -Math.sin(s / 2), 0], [Math.cos(yaw * D2R / 2), 0, 0, Math.sin(yaw * D2R / 2)]); S.p = add([(part - 0.5) * T.L, 0, part * T.L * Math.tan(s)], scl([-Math.sin(s), 0, Math.cos(s)], low + 0.0002)); S.v = [0, 0, 0]; S.w = [0, 0, 0]; },
      load: () => cPts.wheels.map(w => w.now.load), slides: () => cPts.wheels.map(w => w.now.slides), fails: () => cPts.wheels.map(w => w.st.why || '').join(''),
    };
  });

  /* ── the definitions ── */
  if (mine()) {
  const types = run(() => Object.values(TYPES.wheels).map(t => [t.id, typeErrors('wheel', t)]));
  ok(types.length === 5, 'five kinds of wheel: ' + types.map(t => t[0])); for (const [id, e] of types) ok(!e.length, id + ': ' + e.join('; '));
  const bad = run(() => { const T = TYPES.wheels.tyre, of = o => typeErrors('wheel', { ...JSON.parse(JSON.stringify(T)), id: 'mine', ...o }).join('; ');
    return { shape: of({ body: { shape: 'square' } }), radius: of({ params: { width: 0.02 }, fields: [], presets: undefined }), own: of({ params: { ...T.params, mass: 1 } }), rollers: of({ body: { shape: 'tyre', rollers: 2 } }),
      code: of({ model: 'function model(st, p, params, dt) { return { load: 1, along: 1 }; }' }), words: of({ model: 'function model(st, p, params, dt) { return { load: p.nothing, along: 1, across: 1 }; }' }), fine: of({}) }; });
  ok(/shape/.test(bad.shape) && /radius/.test(bad.radius) && /mass/.test(bad.own) && /rollers/.test(bad.rollers) && /across/.test(bad.code) && /nothing/.test(bad.words) && !bad.fine, JSON.stringify(bad));
  }

  /* ── where a tyre touches: against trying every place on it ── */
  if (mine()) {
  const geometry = run(() => {
    let seed = 7; const rnd = (a = -1, b = 1) => { seed = (seed * 16807) % 2147483647; return a + (b - a) * seed / 2147483647; }, dir = () => unit([rnd(), rnd(), rnd()]);
    let worst = 0, hits = 0, wrong = 0, jump = 0; const C = [0, 0, 0], core = 0.02, r = 0.012;
    for (let k = 0; k < 4000; k++) {
      const a = dir(), tri = [0, 1, 2].map(() => scl([rnd(), rnd(), rnd()], 0.06)); if (nrm(crs(sub(tri[1], tri[0]), sub(tri[2], tri[0]))) < 1e-4) continue;
      const h = discTouch(C, a, core, r, tri), u = unit(crs(a, Math.abs(a[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0])), v = crs(a, u); let least = Infinity;
      for (let i = 0; i <= 40; i++) for (let j = 0; j < 120; j++) { const c = core * i / 40, w = j * Math.PI / 60, q = add(scl(u, c * Math.cos(w)), scl(v, c * Math.sin(w))); least = Math.min(least, nrm(sub(q, triangleClosest(q, tri)))); }
      if (h) hits++; if (!!h !== least < r && Math.abs(least - r) > 6e-4) wrong++;
      if (h && least > 9e-4) worst = Math.max(worst, Math.abs(h.depth - (r - least)));   // (nearer: its core may be in it, and then it is deeper than its rounding)
      if (h && h.depth < r + 0.004) { const n = h.n; for (let i = 0; i < 3; i++) { const step = scl(dir(), 1e-5), g = discTouch(step, a, core, r, tri); if (g) jump = Math.max(jump, Math.abs(g.depth - h.depth)); } }   // (a hair to the side it is as deep: no jolts)
    }
    return { worst, hits, wrong, jump };
  });
  ok(geometry.hits > 1000 && geometry.wrong === 0, 'it touches where it should: ' + JSON.stringify(geometry)); near(geometry.worst, 0, 5e-4, 'how deep');
  }

  /* ── on the flat: it stands still, carries its weight, rolls without slipping, turns on the spot ── */
  if (mine()) {
  const flat = run(() => {
    const c = T.two(), out = {}; T.go(1); const p = S.p.slice(); T.go(1); out.crept = nrm(sub(S.p, p)); out.load = T.load().reduce((a, b) => a + b); out.weight = truth.m * G; out.fails = T.fails();
    c.drive(50); T.go(2); const w = (jst.get(c.l.id).rate - jst.get(c.r.id).rate) / 2; out.v = S.v[0]; out.rolls = w * (0.0325 - T.load()[0] / 8000); out.slides = Math.max(...T.slides().slice(0, 2)); out.y = S.p[1] - p[1];
    c.drive(0); T.go(1); out.stopped = nrm(S.v);
    c.drive(-30, 30); T.go(1); const q = S.p.slice(), turn = S.w[2], track = c.wl.pos[1] - c.wr.pos[1], rate = -(jst.get(c.l.id).rate + jst.get(c.r.id).rate) / 2; out.turn = turn; out.turns = 2 * rate * 0.0323 / track;
    out.axle = nrm(velWorld([-0.04, 0, 0])); out.uneven = Math.abs(jst.get(c.l.id).rate - jst.get(c.r.id).rate) / 2 * 0.0323; return out; function velWorld(P) { return add(S.v, m3v(qmat(S.q), crs(S.w, P))); }
  });
  ok(!flat.fails, flat.fails); near(flat.crept, 0, 2e-6, 'it stands still [m]'); near(flat.load, flat.weight, 0.002 * flat.weight, 'its wheels carry it'); near(flat.v, flat.rolls, 0.004 * flat.v, 'it rolls as far as its wheels turn');
  ok(flat.v > 0.4, 'and it gets somewhere: ' + flat.v); near(flat.slides, 0, 1e-3, 'without slipping'); near(flat.y, 0, 1e-3, 'straight'); near(flat.stopped, 0, 1e-3, 'braked, it stops');
  ok(flat.turn > 1, 'it turns on the spot: ' + flat.turn); near(flat.turn, flat.turns, 0.02 * flat.turn, 'as far as its wheels say'); near(flat.axle, flat.uneven, 0.001, 'about the middle of its axle, but for one motor being a little quicker');
  }

  /* ── free wheels down a slope: its share of gravity, less what they take to turn and to roll ── */
  if (mine()) {
  const roll = run(() => {
    const w = T.four(), out = {}; envr.pressure = 20000; T.wedge(10); T.stand(180, 0.9);   // (thin air: little drag)
     T.go(0.1); const v = nrm(S.v), t = 0.2; T.go(t); out.a = (nrm(S.v) - v) / t;
    const M = truth.m, J = 4 * wheelSetting(w[0], 'inertia'), R = wheelSetting(w[0], 'radius'), s = 10 * D2R; out.should = G * (Math.sin(s) - 0.03 * Math.cos(s)) / (1 + J / (M * R * R)); out.slides = Math.max(...T.slides()); out.spins = jst.get(w[0].id).rate * R / nrm(S.v);
    T.wedge(1.5); T.stand(180, 0.9); T.go(0.5); const p = S.p.slice(); T.go(1); out.held = nrm(sub(S.p, p)); envr.pressure = 101325; return out;
  });
  near(roll.a, roll.should, 0.01 * roll.should, 'free wheels roll down as fast as they should [m/s²]'); near(roll.slides, 0, 1e-3, 'without slipping'); near(Math.abs(roll.spins), 1, 0.02, 'turning as they go');
  near(roll.held, 0, 1e-5, 'on a slope less steep than their rolling resistance they stay put');
  }

  /* ── a tyre that rolls creeps as it pushes, ahead and to the side; and it lets the robot turn, where one that stands holds on ── */
  if (mine()) {
  const creeps = run(() => {
    const out = {}, { creep, side, width } = TYPES.wheels.tyre.params, c = T.two('ball'), th = j => Math.abs(jst.get(j.id).th); T.wedge(12); T.stand(0, 0.2); c.drive(30); T.go(1);
    const p = S.p.slice(), a = th(c.l) + th(c.r), n = 1000; let N = 0; for (let i = 0; i < n; i++) { fleetStep(1); const l = T.load(); N += (l[0] + l[1]) / n; }
    out.less = 1 - nrm(sub(S.p, p)) / ((th(c.l) + th(c.r) - a) / 2 * (0.0325 - N / 2 / 8000)); out.should = creep * (truth.m * G * Math.sin(12 * D2R) + 0.08 * T.load()[2]) / N; out.slides = Math.max(...T.slides().slice(0, 2));
    const w = T.four({ rolling: 0.001 }); T.wedge(6); T.stand(90, 0.5); S.v = [0, 0.5, 0]; for (const x of w) jst.get(x.id).rate = 0.5 / 0.0325; T.go(0.2);
    const q = S.p.slice(); T.go(0.4); const d = sub(S.p, q); out.aside = Math.hypot(d[0], d[2]) / Math.abs(d[1]); out.slope = creep * Math.tan(6 * D2R); T.clear();
    const drag = v => {   // what its tyres hold against a slow turn (2° a second), going ahead at v
      T.two('ball'); T.at(0, 0); T.go(0.2); const [L, R] = ['Left', 'Right'].map(k => jst.get(joints().find(j => j.name === k).id)); let sum = 0;
      for (let i = 0; i < 1200; i++) { S.v = [v, 0, 0]; S.w = [0, 0, 0.035]; L.rate = v / 0.0325; R.rate = -L.rate; fleetStep(1); if (i >= 600) sum += cPts.wheels.slice(0, 2).reduce((a, w) => a + Math.abs(w.places[0].held[0].twist), 0) / 600; } return sum;
    };
    out.rolling = drag(0.4); out.standing = drag(0); out.most = side * width / 4 * (T.load()[0] + T.load()[1]); out.fails = T.fails(); return out;
  });
  ok(!creeps.fails, creeps.fails); near(creeps.less, creeps.should, 0.05 * creeps.should, 'climbing 12° it goes less far than it rolls, by what it pushes'); near(creeps.slides, 0, 1e-3, 'which is no slipping'); near(creeps.aside, creeps.slope, 0.05 * creeps.slope, 'rolling across 6° it drifts down');
  near(creeps.standing, creeps.most, 0.02 * creeps.most, 'standing, its tyres hold against a turn as hard as they can [N·m]'); ok(creeps.rolling < 0.05 * creeps.most, 'rolling, hardly: ' + JSON.stringify(creeps));
  }

  /* ── across a slope: they hold up to their grip, and no further; less on a floor that grips less ── */
  if (mine()) {
  const across = run(() => { T.four({ rolling: 0 }); const at = (deg, grip) => { T.wedge(deg, grip); T.stand(90); T.go(0.3); const p = S.p.slice(); T.go(0.7); return nrm(sub(S.p, p)); }; return { below: at(37), over: at(40), ice: at(20, 0.4), dry: at(20, 0.5) }; });
  near(across.below, 0, 1e-5, 'at 37° (tan 0.75, under its 0.8) it holds'); ok(across.over > 0.05, 'at 40° (0.84) it slides: ' + across.over); ok(across.ice > 0.05, 'at 20° (0.36) on a floor with 0.4 of the grip (0.32) it slides: ' + across.ice); near(across.dry, 0, 1e-5, 'with 0.5 (0.4) it holds');
  }

  /* ── a wheel that pushes harder than it holds spins ── */
  if (mine()) {
  const spin = run(() => { const c = T.two('ball', {}, { torque: 1, speed: 3000 }); envr.grip = 0.05; c.drive(100); T.go(1); const out = { slides: T.slides()[0], a: S.v[0], most: 0.8 * 0.05 * T.load().slice(0, 2).reduce((a, b) => a + b) / truth.m }; envr.grip = 1; return out; });
  ok(spin.slides > 0.5, 'on ice its wheels spin: ' + spin.slides); ok(spin.a <= spin.most * 1.02 && spin.a > spin.most * 0.6, `and it speeds up no more than they hold: ${spin.a} of ${spin.most} m/s²`);
  }

  /* ── a swivel caster turns round when it is pushed back ── */
  if (mine()) {
  const caster = run(() => { const c = T.two('caster'), f = () => { const th = jst.get(wheelForkId(c.c)).th * R2D; return ((th % 360) + 540) % 360 - 180; }, out = { fails: T.fails() }; c.drive(50); T.go(2); out.ahead = f(); c.drive(-50, -52); T.go(4); out.back = f(); out.still = Math.abs(jst.get(wheelForkId(c.c)).rate); out.slides = T.slides()[2]; out.v = S.v; return out; });
  ok(!caster.fails, caster.fails); near(caster.ahead, 0, 3, 'going ahead it trails'); ok(Math.abs(caster.back) > 170, 'going back it has turned round: ' + caster.back + '°'); ok(caster.still < 0.3, 'and it does not flutter: ' + caster.still + ' rad/s'); near(caster.slides, 0, 0.01, 'and rolls');
  }

  /* ── a kerb: a low one it climbs, a high one stops it ── */
  if (mine()) {
  const kerb = run(() => { const c = T.two('ball', {}, { torque: 0.3 }), step = h => { T.boxes([{ lo: [0.2, -1, 0], hi: [3, 1, h], what: 'a kerb', obj: 'k' }]); T.at(0, 0); T.go(0.3); c.drive(45); T.go(1.6); c.drive(0); return { x: S.p[0], z: S.p[2], crashed: S.crashed }; }; const out = { low: step(0.004), high: step(0.04) }; T.clear(); return out; });
  ok(kerb.low.x > 0.6 && kerb.low.z > 0.03, 'over a kerb of 4 mm: ' + JSON.stringify(kerb.low)); ok(kerb.high.x < 0.2 && !kerb.high.crashed, 'not over one of 40 mm: ' + JSON.stringify(kerb.high));
  }

  /* ── a floor of many triangles, or of boards side by side, is as flat as the ground ── */
  if (mine()) {
  const floors = run(() => {
    const c = T.two(), out = {}, drive = () => { T.at(0, 0, 0.05); T.go(0.5); c.drive(50); T.go(0.7); let rough = 0, slides = 0, z = S.p[2]; const x = S.p[0]; for (let i = 0; i < 300; i++) { T.go(0.005); rough = Math.max(rough, Math.abs(S.p[2] - z)); slides = Math.max(slides, ...T.slides().slice(0, 2)); } c.drive(0); return { v: (S.p[0] - x) / 1.5, rough, slides, tilt: T.tilt() }; };
    const tris = []; const N = 60, d = 0.05, at = (i, j) => [i * d - 0.5, j * d - 1.5, 0.05]; for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) tris.push(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1));
    const open = collisionMesh(tris.flat()); T.boxes([{ lo: open.lo, hi: open.hi, mesh: open, origin: [0, 0, 0], what: 'a floor', obj: 'floor' }]); out.mesh = drive();
    T.boxes(Array.from({ length: 40 }, (_, i) => ({ lo: [-0.5 + i * 0.07, -1, 0], hi: [-0.43 + i * 0.07, 1, 0.05], what: 'a board', obj: 'b' + i }))); out.boards = drive();
    T.clear(); T.boxes([{ lo: [-2, -2, 0], hi: [3, 2, 0.05], what: 'a slab', obj: 's' }]); out.slab = drive(); T.clear(); return out;
  });
  for (const k of ['mesh', 'boards', 'slab']) { near(floors[k].v, floors.slab.v, 0.002, k + ': as fast as on one slab [m/s]'); near(floors[k].rough, 0, 2e-5, k + ': no bumps [m]'); near(floors[k].slides, 0, 2e-3, k + ': no slipping'); }
  }

  /* ── omni and mecanum wheels: any way they are turned for, without turning round ── */
  if (mine()) {
  const ways = run(() => {
    const out = {}, seen = () => { const R = qmat(S.q), v = m3v(m3T(R), S.v); return [v[0], v[1], S.w[2]]; };
    const kiwi = (vx, vy, wz) => {   // three omni wheels, their axles out from the middle
      const J = [0, 120, 240].map((d, i) => T.motor('M' + i, 0.06 * Math.cos(d * D2R), 0.06 * Math.sin(d * D2R), 0, d, { torque: 0.3 })), W = J.map((j, i) => mkWheel('W' + i, 0, 0, 0, { wtype: 'omni' })); T.robot([...J, ...W, T.battery()], W.map((w, i) => [w, J[i]]));
      const arm = 0.073, dir = J.map((j, i) => [Math.sin(i * 120 * D2R), -Math.cos(i * 120 * D2R)]); J.forEach((j, i) => { j.manual = 100 * (dir[i][0] * vx + dir[i][1] * vy - arm * wz); }); T.go(1.5);
      const rim = J.map(j => jst.get(j.id).rate * 0.029); return { is: seen(), says: [0, 1].map(k => 2 / 3 * rim.reduce((a, x, i) => a + x * dir[i][k], 0)).concat(-rim.reduce((a, b) => a + b) / 3 / arm), fails: T.fails() };
    };
    out.ahead = kiwi(0.4, 0, 0); out.left = kiwi(0, 0.4, 0); out.turn = kiwi(0, 0, 3); out.both = kiwi(0.2, 0.2, 1);
    const mecanum = (...go) => {   // four, their rollers slanted two each way
      const J = [[0.06, 0.055], [0.06, -0.055], [-0.06, 0.055], [-0.06, -0.055]].map(([x, y], i) => T.motor('M' + i, x, y, 0, y > 0 ? 90 : -90, { torque: 0.3 })), W = J.map((j, i) => mkWheel('W' + i, 0, 0, 0, { wtype: 'mecanum', slant: i === 0 || i === 3 ? -45 : 45 }));
      T.robot([...J, ...W, T.battery()], W.map((w, i) => [w, J[i]])); go.forEach((x, i) => { J[i].manual = i % 2 ? -x : x; }); T.go(1.5); const rim = J.map((j, i) => (i % 2 ? -1 : 1) * jst.get(j.id).rate * 0.024), arm = 0.06 + 0.055 + 0.01275;
      return { is: seen(), says: [(rim[0] + rim[1] + rim[2] + rim[3]) / 4, (-rim[0] + rim[1] + rim[2] - rim[3]) / 4, (-rim[0] + rim[1] - rim[2] + rim[3]) / 4 / arm], fails: T.fails() };
    };
    out.mecanumAhead = mecanum(40, 40, 40, 40); out.mecanumLeft = mecanum(-40, 40, 40, -40); out.mecanumTurn = mecanum(-40, 40, -40, 40); return out;
  });
  for (const [k, { is, says, fails }] of Object.entries(ways)) { ok(!fails, fails); ok(Math.hypot(...says) > 0.2, `${k}: it goes somewhere: ${says}`); for (const i of [0, 1, 2]) near(is[i], says[i], i < 2 ? 0.012 : 0.1, `${k}: goes as its wheels say, ${['ahead', 'left', 'turning'][i]}`); }
  }

  /* ── on a thing that moves: it goes along, holding its place on it ── */
  if (mine()) {
  const moved = run(() => {
    const out = {}, mover = (v, w) => { const o = { at: [0, 0, 0], a: 0 }, body = { lo: [-3, -3, -0.05], hi: [3, 3, 0.05] }, put = () => { const R = qmat([Math.cos(o.a / 2), 0, 0, Math.sin(o.a / 2)]), pose = { R, RT: m3T(R), origin: o.at.slice(), pivot: o.at.slice(), v, w: [0, 0, w] };
      T.boxes([{ ...worldMotionBounds(body, pose), body, pose, previousPose: o.pose || pose, what: 'a table', obj: 'table' }]); o.pose = pose; }; put();
      o.go = s => { for (let i = Math.round(s * 2000); i--;) { o.at = add(o.at, scl(v, PDT)); o.a += w * PDT; put(); fleetStep(1); } }; o.on = () => [...m3v(o.pose.RT, sub(S.p, o.at)), T.yaw() - o.a]; return o; };
    T.two('caster'); const slip = (m, s) => { m.go(0.5); const a = m.on(); m.go(s); return Math.max(...sub(m.on(), a).map(Math.abs)); };
    T.at(0, 0, 0.05); out.belt = slip(mover([0.2, 0, 0], 0), 1.5); out.v = S.v[0]; T.at(0.5, 0, 0.05); const table = mover([0, 0, 0], 0.5); out.table = slip(table, 2); out.turned = T.yaw() - table.a; T.clear(); return out;
  });
  near(moved.belt, 0, 2e-5, 'on a belt it stays where it is on it [m]'); near(moved.v, 0.2, 1e-3, 'and goes as fast [m/s]'); near(moved.table, 0, 1e-4, 'on a turntable too');
  }

  /* ── what came off: a box holds on a slope up to its grip, a wheel rolls down it ── */
  if (mine()) {
  const loose = run(() => {
    const drop = (deg, part, grip, after = 0.9) => { const l = mkLatch('Hook', 0, 0, -0.03); T.robot([l, part, T.battery()], [[part, l]]); T.wedge(deg, grip); T.stand(90, 0.8); S.p = add(S.p, [0, 0, 0.12]); cargoRelease(l); const L = cargo.loose.find(L => L.parts.some(p => p.name === part.name)); S.p = add(S.p, [0, 5, 0]); T.go(after); const p = L.p.slice(), v = nrm(L.v); T.go(0.1); const w = nrm(L.v) - 0.5 * (nrm(L.v) - v); return { a: (nrm(L.v) - v) * 10, air: (L.air[0] * w + L.air[1] * w / 0.0325 ** 2) / L.m, moved: nrm(sub(L.p, p)), turning: nrm(L.w) * 0.0325 / Math.max(1e-9, nrm(L.v)) }; };
    const box = () => mkMass('Box', 0, 0, -0.06, { mass: 0.2, size: [0.06, 0.06, 0.03] }), out = { holds: drop(28, box()), slides: drop(35, box()), ice: drop(20, box(), 0.4), wheel: drop(10, mkWheel('W', 0, 0, -0.08, { hingeAz: 0 }), undefined, 0.35) }; T.clear(); return out;
  });
  near(loose.holds.moved, 0, 1e-5, 'a box stays on a slope of 28° (tan 0.53, under 0.6)'); near(loose.slides.a, G * (Math.sin(35 * Math.PI / 180) - 0.6 * Math.cos(35 * Math.PI / 180)), 0.06, 'slides down one of 35° as fast as it should [m/s²]');
  near(loose.ice.a, G * (Math.sin(20 * Math.PI / 180) - 0.24 * Math.cos(20 * Math.PI / 180)), 0.09, 'and down 20° where the floor has 0.4 of the grip'); near(loose.wheel.a, (G * (Math.sin(10 * Math.PI / 180) - 0.03 * Math.cos(10 * Math.PI / 180)) - loose.wheel.air) / 1.75, 0.015, 'a wheel that came off rolls down'); near(loose.wheel.turning, 1, 0.01, 'turning as it goes');
  }

  /* ── added from + Add: a robot that stands on its wheels, level ── */
  if (mine()) {
  const added = run(() => {
    loadPreset('blank'); const kinds = ['drive', 'drive', 'caster'].map(k => addComp(k)), [l, r, c] = kinds, out = { names: cfg.comps.filter(c => ['joint', 'wheel'].includes(c.type)).map(c => c.name), driven: kinds.map(w => (wheelDrive(w) || {}).name || null) };
    doReset(); fleetStep(3000); out.tilt = T.tilt(); out.load = T.load().reduce((a, b) => a + b); out.weight = truth.m * G; const j = wheelDrive(l), only = addComp('drive', { on: j }); out.only = [only.type, wheelDrive(only) === j]; cfg.comps = cfg.comps.filter(c => c !== only);
    attachTo(r, null); structural(); out.off = [wheelDrive(r), wheelHinges(r).length, r.hingeAz]; const s = addComp('joint'); motorUse(s, 'servo', {}, cfg.comps); const steered = addComp('drive', { on: s }); out.steered = chainOf(steered).map(j => motorTurns(j)); return out;
  });
  ok(added.names.join() === 'Left motor,Left wheel,Right motor,Right wheel,Caster', 'named: ' + added.names); ok(added.driven.join() === 'Left motor,Right motor,', 'the motors turn them: ' + added.driven); ok(added.tilt < 0.6, 'it stands level: ' + added.tilt); near(added.load, added.weight, 0.01 * added.weight, 'on its wheels');
  ok(added.only[0] === 'wheel' && added.only[1], 'on a motor that turns on and on, only the wheel'); ok(added.off[0] === null && added.off[1] === 1 && added.off[2] === -90, 'taken off its motor it turns freely, its axle as it was: ' + added.off); ok(added.steered.join() === 'free,range', 'on a servo: a wheel on a motor, steered: ' + added.steered);
  }

  console.log(`wheels${process.argv[2] ? ' ' + process.argv[2] : ''} ok (${checks} checks)`); process.exit(0);
})().catch(e => { console.error(e.code === 'ERR_ASSERTION' ? e.message : e); process.exit(1); });
