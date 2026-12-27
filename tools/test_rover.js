#!/usr/bin/env node
'use strict';
// Robots that drive, in the simulator itself, without a browser: the shipped rover and its program (defaults/layouts/rover.json,
// defaults/programs/drive.json) on the flat, on slopes, with every kind of joint motor and wheels of other kinds, and when things go
// wrong; what LiftLab works out of a robot's wheels (js/drive.js), and what the page makes of a robot that stays on the ground.
const assert = require('assert');
// node tools/test_rover.js, or a part of it: 1/9 … 9/9 (tools/test.py runs them side by side). The last has the longest alone.
const [part, of] = (process.argv[2] || '1/1').split('/').map(Number); let checks = 0, at = 0, was = 0; const mine = (alone = false) => { const now = Date.now(); if (process.env.V && was) console.log(`  ${at}: ${now - was} ms`); was = now; return of === 1 || (alone ? part === of : at++ % (of - 1) === part - 1); }, ok = (c, why) => { checks++; assert(c, why); }, near = (a, b, by, why) => ok(Math.abs(a - b) <= by, `${why}: ${a}, not ${b}`);

(async () => {
  const run = await require('./headless')({ layout: 'rover' });
  run(() => {
    globalThis.D = {
      go(s) { fleetStep(Math.round(s / PDT)); },
      // what its program shows now, by name; out: its outputs
      show() { const R = brt.rt, t = R.tel, n = t[9] | 0, o = { out: Array.from(t.slice(32, 32 + n)) }; R.C.panel.show.forEach((k, i) => { o[k] = t[32 + n + i]; }); return o; },
      logs() { return brt.rt.logs.splice(0).map(l => l.text).join(' | '); },
      true() { const M = qmat(S.q); return { x: S.p[0], y: S.p[1], z: S.p[2], yaw: Math.atan2(M[3], M[0]) * R2D, v: Math.hypot(S.v[0], S.v[1]) }; },
      set(o) { Object.assign(brt.rt.knobs, o); }, press(n, o = {}) { D.set(o); brt.rt.pulses.add(n); },
      // (its own time: a gyro's offset is measured standing still, before Run)
      start() { D.go(1.5); runtimeCtl('run'); D.go(0.1); D.set({ arm: 1 }); D.go(0.1); },
      // until it stands again, at most so long [s]: how long it took
      wait(most) { let t = 0; while (t < most) { D.go(0.1); t += 0.1; if (t > 0.3 && D.show().mode === 1) return t; } return Infinity; },
      far(a, b = S.p) { return Math.hypot(...a.map((v, i) => v - b[i])); },
      again() { terrainSetObjectBoxes([], new Set()); loadPreset('rover'); resetSim(); },
      wedge(deg, L = 6) { const h = L * Math.tan(deg * D2R), a = L / 2, b = 1.5, P = [[-a, -b, 0], [-a, b, 0], [a, -b, 0], [a, b, 0], [a, -b, h], [a, b, h]], at = [0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4, 0, 4, 5, 0, 5, 1, 0, 2, 4, 1, 5, 3], mesh = collisionMesh(at.flatMap(i => P[i]));
        terrainSetObjectBoxes([{ lo: mesh.lo, hi: mesh.hi, mesh, origin: [0, 0, 0], what: 'a ramp', obj: 'ramp' }], new Set()); },
      // at rest on that slope, its nose up it, so far from its foot [m]
      onWedge(deg, from) { const s = deg * D2R; resetSim(); const low = S.p[2]; S.q = [Math.cos(s / 2), 0, -Math.sin(s / 2), 0]; S.p = add([from - 3, 0, from * Math.tan(s)], scl([-Math.sin(s), 0, Math.cos(s)], low + 0.0005)); },
    };
  });

  /* ── the shipped rover, its wiring, its program ── */
  if (mine()) {
    const d = run(() => {
      const b = boardOf('core'), W = boardWiringPlan(b), D = driveCalc(), p = softwareOf().project;
      return { flies: robotFlies(), drives: robotDrives(), errors: [...(W.errors || []), ...(W.warnings || [])], C: rtCompile(p).errors, other: swOtherKind(p), D, n: drivenWheels(b).filter(Boolean).length, same: Object.keys(p.files).join() === Object.keys(LL_DEFAULTS.driving.files).join(), body: boardBodyOf(b)?.name };
    });
    ok(!d.flies && d.drives && d.n === 2, 'it drives, on two wheels'); ok(!d.errors.length, 'its wiring: ' + d.errors.join('; ')); ok(!d.C.length, 'its program compiles: ' + JSON.stringify(d.C)); ok(d.same && !d.other, 'it gets the driving program'); ok(d.body === 'ESP32 DevKit', 'its board is a part of it');
    ok(d.D.title === 'Drives' && d.D.verdict === 'good', `the check: ${d.D.title}: ${d.D.why}`); ok(d.D.speed > 0.8 && d.D.speed < 1.1 && d.D.climb > 0.35 && d.D.turn > 8, 'how fast, how steep: ' + d.D.why);
    near(d.D.points.reduce((s, p) => s + p.load, 0), run(() => truth.m * G), 0.01, 'what its wheels carry is what it weighs');
    // a flyer's program on it, or its own on a drone, is said to be another kind's
    const k = run(() => { const F = rtFromDesign(LL_DEFAULTS.program, designValues()), own = rtFromDesign(LL_DEFAULTS.driving, designValues()), on = swOtherKind(F); loadPreset('quadx'); const q = [swOtherKind(own), swOtherKind(softwareOf().project)]; loadPreset('rover'); return [on, ...q]; });
    ok(k[0] && k[1] && !k[2], 'a program of the other kind is told: ' + JSON.stringify(k));
    // what is wrong with one that can't: said
    const bad = run(() => {
      const t = f => { loadPreset('rover'); f(cfg.comps); structural(); const D = robotCheck(); return D.title + ': ' + D.why; }, J = () => joints(), W = () => wheels();
      const r = { caster: t(() => { cfg.comps = cfg.comps.filter(c => c.wtype !== 'caster'); }), one: t(() => { const w = W()[1]; cfg.comps = cfg.comps.filter(c => c !== w && c !== J()[1]); }), aside: t(() => { for (const c of [...J(), ...W()]) c.hingeAz = 0; }), weak: t(() => { cfg.frame.mass = 14; }),
        angle: t(() => { const j = J()[0], k = J()[1]; for (const x of [j, k]) { motorUse(x, 'sts3215', {}, cfg.comps); motorSet(x, 'by', 0); } }), narrow: t(() => { for (const c of [...J(), ...W()]) c.pos[0] = -0.069; }) };
      loadPreset('rover'); return r;
    });
    ok(/^(Drags|Falls over)/.test(bad.caster), 'without its caster: ' + bad.caster); ok(/^Can't turn/.test(bad.one) || /^Drags|^Falls/.test(bad.one), 'one driven wheel: ' + bad.one); ok(/^Can't drive.*axles/.test(bad.aside), 'its axles along it: ' + bad.aside);
    ok(/^(Weak|Can't drive.*weak)/.test(bad.weak), 'too heavy: ' + bad.weak); ok(/^Can't drive.*Speed command/.test(bad.angle), 'told an angle: ' + bad.angle); ok(/^(Falls over|Drags)/.test(bad.narrow), 'all its wheels behind: ' + bad.narrow);
    // a wheel put on a bus motor has it told a speed; on one that stands upright (it steers) it stays an angle
    const on = run(() => { const r = {}; for (const [n, id, el] of [['sts', 'sts3215', 0], ['dxl', 'dynamixel-x', 0], ['can', 'damiao', 0], ['rs', 'robstride', 0], ['steer', 'sts3215', 90], ['pwm', 'servo', 0]]) { loadPreset('blank'); const j = addComp('joint'); motorUse(j, id, {}, cfg.comps); j.hingeEl = el; structural(); const was = motorTurns(j), w = addComp('wheel', { on: j }); r[n] = [was, motorTurns(j), wheelDrive(w) === j]; } loadPreset('rover'); return r; });
    for (const n of ['sts', 'dxl', 'can', 'rs']) assert.deepStrictEqual([...on[n]], ['range', 'free', true], n + ' turns the wheel it is given'); ok(on.steer[1] === 'range' && !on.steer[2], 'a steering servo keeps its angle'); ok(on.pwm[1] === 'range', 'a hobby servo can only be told one'); checks += 4;
  }

  /* ── how wheels carry it: the other way round ── */
  if (mine()) {
    const w = run(() => {
      const say = K => wheelWay(K).map(r => r && r.map(v => +v.toFixed(6)));
      return { diff: say([[10, -1, 0], [10, 1, 0]]), one: say([[10, 0, 0]]), mec: say([[20, -2, -20], [20, 2, 20], [20, -2, 20], [20, 2, -20]]), four: say([[10, -1, 0], [10, 1, 0], [10, -1, 0], [10, 1, 0]]) };
    });
    const by = (K, way) => way.map(r => r && [0, 1, 2].map(k => K.reduce((s, x, i) => s + x[k] * r[i], 0)));
    assert.deepStrictEqual(by([[10, -1, 0], [10, 1, 0]], w.diff).map(r => r && r.map(v => Math.round(v * 1e4) / 1e4 + 0)), [[1, 0, 0], [0, 1, 0], null], 'two wheels: ahead and turning, never sideways');
    ok(w.one[0] && !w.one[1] && !w.one[2], 'one wheel: only ahead'); ok(w.mec.every(Boolean), 'four mecanum wheels: every way'); near(w.four[0].reduce((s, v) => s + v, 0), 0.1, 1e-6, 'four tyres share it');
    // the words and the numbers the page has for one that stays on the ground
    const p = run(() => {
      loadPreset('rover'); resetSim(); const P = rtPanelOf(softwareOf().project), r = { word: robotWord(), says: robotSays('The drone\'s flight program'), quiet: quietDrone(), quietSays: quietSays(), idle: JOBS.filter(jobIdle).map(j => j.id).join(), off: P.knobs.filter(k => k.off).map(k => k.name).join(), slow: P.slow, motors: robotMotors().map(j => j.name).join(),
        does: jobsSay('ground'), core: jobOf('core').short, moves: robotMoves(), facts: droneFacts({ stats: droneDesignStats(), flies: robotFlies(), drive: driveCalc(), driven: wheelMotors().length, wheels: wheels().length, turning: joints().length, pack: battCfg() }, { getSize: () => ({ x: 0.2, y: 0.1 }) }).map(f => f.join(' ')).join(', ') };
      D.start(); const now = () => rtStateNow(brt.rt.C.panel, fvShow())[0]; r.now = [now()]; D.set({ pitch: 1 }); D.go(0.5); r.now.push(now()); r.told = robotMotorsNow().map(u => Math.sign(Math.round(u * 100))); D.set({ pitch: 0, arm: 0 }); D.go(0.5); r.now.push(now());
      loadPreset('quadx'); resetSim(); r.fly = [robotWord(), robotSays('The drone\'s flight program'), quietDrone(), robotMotors().length, rtPanelOf(softwareOf().project).slow]; loadPreset('rover'); return r;
    });
    ok(p.word === 'robot' && p.says === 'The robot\'s program', p.says); ok(p.quiet === 'covers' && /stops where it is/.test(p.quietSays), p.quietSays); ok(p.idle === 'nav,avoid' && p.slow === false && !/Hold place/.test(p.does), `no slow part, so nobody holds its place: ${p.idle}`); ok(p.core === 'Drive', p.core);
    ok(p.off.split(',').includes('sideways'), 'two wheels: no control for sideways'); ok(p.motors === 'Left motor,Right motor', p.motors); assert.deepStrictEqual([...p.now], ['Standing', 'Driving', 'Disarmed'], 'what it says it does'); assert.deepStrictEqual([...p.told], [1, -1], 'forward: the right motor is mounted the other way round'); ok(/Wheels 3, 2 driven, Speed 0\.9 m\/s/.test(p.facts), 'the gallery: ' + p.facts); checks += 3;
    ok(p.fly[0] === 'drone' && /drone/.test(p.fly[1]) && p.fly[2] === 'hovers' && p.fly[3] === 4 && p.fly[4], 'a drone is still one: ' + JSON.stringify(p.fly));
  }

  /* ── a square on the flat ── */
  if (mine()) {
    run(() => { D.again(); D.start(); }); ok(/armed/.test(run(() => D.logs())), 'it arms');
    for (let i = 0; i < 4; i++) {
      const r = run(() => { const a = D.true(), t = [(D.press('forward', { forwardBy: 1 }), D.wait(8))], b = D.true(); t.push((D.press('turn', { turnBy: 90 }), D.wait(4))); const c = D.true(); return { t, side: Math.hypot(b.x - a.x, b.y - a.y), turned: ((a.yaw - c.yaw) % 360 + 360) % 360 }; });
      ok(r.t[0] < 6 && r.t[1] < 3, 'each move ends: ' + r.t); near(r.side, 1, 0.012, `side ${i + 1} [m]`); near(r.turned, 90, 1.5, `corner ${i + 1}, to the right [°]`);
    }
    const e = run(() => ({ t: D.true(), s: D.show(), logs: D.logs() }));
    ok(Math.hypot(e.t.x, e.t.y) < 0.05, `it is back where it began: ${(e.t.x * 1000).toFixed(0)}, ${(e.t.y * 1000).toFixed(0)} mm`); ok(Math.abs(((e.t.yaw + 540) % 360) - 180) < 5, `facing as it began: ${e.t.yaw}°`); ok(Math.hypot(e.s.mapX, e.s.mapY) < 0.02 && Math.abs(e.s.heading) < 1, `and says so: ${e.s.mapX}, ${e.s.mapY}, ${e.s.heading}°`);
    // the sticks: straight on, its heading held, against a knock; then home by itself
    const s = run(() => { D.set({ pitch: 1 }); D.go(2); const v = D.true().v, h0 = D.true().yaw; for (let i = 0; i < 200; i++) { S.w[2] += 0.02; fleetStep(1); } D.go(1); const h1 = D.true().yaw; D.set({ pitch: 0, yaw: 1 }); D.go(1); const w = S.w[2] * R2D; D.set({ yaw: 0 }); D.go(1); D.press('home'); const t = D.wait(20); return { v, off: h1 - h0, w, t, at: D.true(), logs: D.logs() }; });
    near(s.v, 0.6, 0.02, 'a full stick: the speed it is set to'); near(s.off, 0, 0.6, 'knocked, it comes back to its heading [°]'); near(s.w, -180, 8, 'a full turn stick, to the right [°/s]'); ok(s.t < 20 && Math.hypot(s.at.x, s.at.y) < 0.07, `home: ${s.at.x}, ${s.at.y}, ${s.logs}`);
  }

  /* ── slopes: up, standing still, across ── */
  for (const deg of [10, 18]) if (mine()) {
    const r = run(deg => {
      D.again(); D.wedge(deg); resetSim(); S.p = [-3.4, 0, S.p[2]]; D.start(); D.logs(); D.press('forward', { forwardBy: 3 }); const t = D.wait(16), up = D.true(), s = D.show(); D.go(1); const p = S.p.slice(); D.go(6); const crept = D.far(p);
      D.press('turn', { turnBy: 90 }); D.wait(5); D.go(0.5); const q = S.p.slice(); D.go(3); const across = D.far(q); D.set({ arm: 0 }); D.go(0.5); const o = S.p.slice(); D.go(3); return { t, up, s, crept, across, off: D.far(o), logs: D.logs(), pitch: s.pitch };
    }, deg);
    ok(r.t < 16, `${deg}°: it gets up there: ${r.logs}`); near(r.up.z, 2.6 * Math.sin(deg * Math.PI / 180) + 0.04, 0.05, `${deg}°: 2.6 m up the slope [m high]`); near(r.pitch, -deg, 1, 'it knows how steep it is'); near(r.s.aboveStart, r.up.z - 0.04, 0.05, 'and how high it is');
    ok(r.crept < 0.001, `${deg}°: it stands still: ${(r.crept * 1000).toFixed(3)} mm in 6 s`); ok(r.across < 0.001, `across it too: ${(r.across * 1000).toFixed(3)} mm in 3 s`); ok(r.off < 0.002, `and disarmed, on its motors' brake: ${(r.off * 1000).toFixed(3)} mm in 3 s`);
  }

  /* ── every kind of joint motor, other wheels, other encoders ── */
  run(() => {
    Object.assign(D, {
      motors(id, by) { for (const j of joints()) { motorUse(j, id, {}, cfg.comps); if (by != null) j.by = by; if (id !== 'gearmotor') j.mass = Math.min(j.mass || 0.05, 0.1); } },
      // a robot of a size for its motors: by, what they are told; R, its wheels' radius; the cells in its pack; its frame's mass
      big(id, by, R, cells, mass) {
        const J = joints(), W = J.map(j => wheels().find(w => w.parent === j.id)), k = R / 0.03; D.motors(id, by); setFrameShape({ size: [0.17 * k, 0.11 * k, 0.006] }); cfg.frame.mass = mass; Object.assign(cfg.battery, { cells, cap: 2000 }); cfg.computers.wiring.boards[boardOf('core').id].batteryDivider = Math.ceil(4.2 * cells / 2.9);
        J.forEach((j, i) => { const s = i ? -1 : 1; j.mass = motorTypeOf(j).mass || 0.3; j.pos = [0.03 * k, s * 0.058 * k, 0]; Object.assign(W[i], { radius: R, width: 0.35 * R, mass: 0.0113 * k ** 2.5 }); delete W[i].inertia; W[i].pos = [0.03 * k, s * 0.07 * k, 0]; });
        const c = wheels().find(w => w.wtype === 'caster'); Object.assign(c, { radius: 0.0125 * k, width: 0.008 * k, trail: 0.01 * k, mass: 0.018 * k * k }); c.pos = [-0.07 * k, 0, -R + 0.0125 * k]; for (const p of cfg.comps) if (!['joint', 'wheel'].includes(p.type)) p.pos = [p.pos[0] * k, p.pos[1] * k, 0.01 * k];
      },
      // four driven wheels and no caster
      four(kind) {
        cfg.comps = cfg.comps.filter(c => c.wtype !== 'caster'); const J = joints().slice(), W = J.map(j => wheels().find(w => w.parent === j.id));
        J.forEach((j, i) => { const j2 = JSON.parse(JSON.stringify(j)), w = W[i], w2 = JSON.parse(JSON.stringify(w)); j2.id = uid++; w2.id = uid++; j2.name = 'Back ' + j.name.toLowerCase(); w2.name = 'Back ' + w.name.toLowerCase(); j2.pos[0] = w2.pos[0] = -0.05; w2.parent = j2.id; j.pos[0] = w.pos[0] = 0.05; cfg.comps.push(j2, w2); });
        if (kind !== 'tyre') for (const w of wheels()) { wheelSwap(w, kind); w.radius = 0.03; w.slant = (w.pos[0] > 0) === (w.pos[1] > 0) ? -45 : 45; }
      },
    });
  });
  // change: what is other than on the shipped one; ahead, turn: how far off a 1 m move and a 90° turn may be [m, °]
  const kinds = {
    coarse: { change() { for (const j of joints()) j.counts = 40; }, ahead: 0.05, turn: 4 }, 'no encoder': { change() { for (const j of joints()) j.counts = 0; }, ahead: 0.25, turn: 4 }, 'no IMU': { change() { cfg.comps = cfg.comps.filter(c => c.kind !== 'imu'); }, ahead: 0.02, turn: 6 },
    servo360: { change() { D.motors('servo360'); }, ahead: 0.25, turn: 5 }, sts3215: { change() { D.big('sts3215', 1, 0.045, 2, 0.4); } }, 'dynamixel-x': { change() { D.big('dynamixel-x', 1, 0.045, 3, 0.4); } }, 'damiao, speed': { change() { D.big('damiao', 1, 0.08, 6, 2); }, ahead: 0.03 }, 'damiao, torque': { change() { D.big('damiao', 2, 0.08, 6, 2); }, ahead: 0.03 },
    'robstride, speed': { change() { D.big('robstride', 1, 0.1, 12, 6); }, ahead: 0.045 }, 'robstride, torque': { change() { D.big('robstride', 2, 0.1, 12, 6); }, ahead: 0.045 },   // (a heavy robot's tyres are pressed in: they roll a little shorter than their radius)
    'four tyres': { change() { D.four('tyre'); }, ahead: 0.03, turn: 6 }, mecanum: { change() { D.four('mecanum'); }, ahead: 0.05, turn: 6, side: true }, 'on a ball': { change() { const c = wheels().find(c => c.wtype === 'caster'); wheelSwap(c, 'ball'); c.pos = [-0.07, 0, -0.027]; } },
  };
  for (const [name, { change, ahead = 0.02, turn = 2, side }] of Object.entries(kinds)) if (mine()) {
    const r = run((change, side) => {
      D.again(); (0, eval)('(function ' + change + ')')(); structural(); cfg.software = designProgram(); resetSim(); const err = brt.err, C = driveCalc(), r = { err, title: C?.title, why: C?.why };
      D.start(); r.logs = D.logs(); if (!brt.rt || !/armed/.test(r.logs)) return r; const at = () => D.true();
      const done = most => { D.wait(most); D.go(0.4); }; let a = at(); D.press('forward', { forwardBy: 1 }); done(6); let b = at(); r.ahead = b.x - a.x; r.aside = b.y - a.y; D.press('turn', { turnBy: 90 }); done(4); a = at(); r.turned = ((b.yaw - a.yaw) % 360 + 360) % 360; if (side) { D.press('sideways', { sidewaysBy: 0.5 }); done(5); b = at(); r.side = a.x - b.x; r.sideOff = b.y - a.y; }
      D.set({ pitch: 1, yaw: 0.5 }); D.go(1); D.set({ pitch: 0, yaw: 0 }); D.go(1.2); r.stands = at().v; r.logs += ' | ' + D.logs();
      D.wedge(10); D.onWedge(10, 1); D.start(); D.go(1.5); const p = S.p.slice(); D.press('forward', { forwardBy: 0.5 }); done(4); r.up = D.far(p); const q = S.p.slice(); D.go(2); r.crept = D.far(q); r.logs += ' | ' + D.logs(); r.crashed = S.crashed; return r;
    }, change.toString(), side);
    const no = `${name}: `; ok(!r.err && r.ahead != null, no + (r.err || r.logs)); ok(!/stuck|disarmed|crash/.test(r.logs) && !r.crashed, no + r.logs); near(r.ahead, 1, ahead, no + '1 m ahead'); near(r.aside, 0, 0.05, no + 'straight'); near(r.turned, 90, turn, no + '90° to the right'); ok(r.stands < 0.01, no + `it stands when the sticks are let go: ${r.stands} m/s`);
    near(r.up, 0.5, Math.max(0.05, ahead), no + 'half a metre up 10°'); ok(r.crept < 0.004, no + `and stands there: ${(r.crept * 1000).toFixed(2)} mm in 2 s`); if (side) { near(r.side, 0.5, 0.05, no + 'half a metre sideways, to its right'); near(r.sideOff, 0, 0.05, no + 'straight'); }
  }

  /* ── what goes wrong ── */
  const wrong = (what, fn, alone = false) => { if (mine(alone)) { run(() => { D.again(); }); const r = run(fn); r.what = what; return r; } return null; };
  let r;
  if ((r = wrong('the link is lost', () => {
    D.start(); D.logs(); D.set({ pitch: 1 }); D.go(1.5); breakLink(); D.go(0.6); const a = { v: D.true().v, mode: D.show().mode, st: runtimeState()[0], out: D.show().out.some(u => u) }; D.go(1); const p = S.p.slice(); D.go(2); a.moved = D.far(p); a.logs = D.logs(); repairAll(); D.set({ pitch: 1 }); D.go(1.5); a.back = D.true().v; a.logs2 = D.logs(); return a;
  }))) { ok(r.v < 0.05 && r.mode === 5 && r.st === 'Running', `lost: it stops by itself: ${JSON.stringify(r)}`); ok(r.moved < 0.001 && /no word from the page/.test(r.logs), 'and stands: ' + r.logs); near(r.back, 0.6, 0.03, 'back again: it drives on'); ok(/the page is back/.test(r.logs2), r.logs2); }
  if ((r = wrong('the link is lost for good', () => { D.start(); D.go(1); breakLink(); D.go(119); const a = { late: runtimeState()[0] }; D.go(2.5); a.halted = runtimeState()[0]; repairAll(); D.go(0.5); a.after = runtimeState()[0]; return a; }, true))) ok(r.late === 'Running' && r.halted === 'Halted' && r.after === 'Halted', `two minutes later its motors are stopped, until Run: ${r.late}, ${r.halted}, ${r.after}`);
  if ((r = wrong('it falls over', () => { D.start(); D.set({ pitch: 0.5 }); D.go(1); D.logs(); for (let i = 0; i < 300; i++) { const M = qmat(S.q); S.w = [M[0] * 5.5, M[3] * 5.5, 0]; S.v[2] = i < 150 ? 0.4 : -0.1; fleetStep(2); } S.w = [0, 0, 0]; D.go(0.5); const a = { mode: D.show().mode, logs: D.logs() }; D.set({ arm: 0, pitch: 0 }); D.go(0.2); D.set({ arm: 1 }); D.go(0.2); a.again = D.logs(); return a; }))) { ok(r.mode === 0 && /disarmed: it fell over/.test(r.logs), 'on its side: its motors stop: ' + r.logs); ok(/arm refused: it lies on its side/.test(r.again), r.again); }
  if ((r = wrong('an encoder wired the wrong way round', () => { const was = devFloats; let flip = false; devFloats = d => { const v = was(d); if (flip) for (let i = v.length - 2; i < v.length; i++) v[i] = -v[i]; return v; }; D.start(); D.logs(); D.set({ pitch: 0.3 }); D.go(0.5); const a = { v: D.true().v }; D.set({ pitch: 0 }); D.go(0.8); flip = true; D.set({ pitch: 0.3 }); D.go(2); a.mode = D.show().mode; a.logs = D.logs(); D.go(1); a.after = D.true().v; devFloats = was; return a; }))) { near(r.v, 0.158, 0.01, 'the right way round it drives (0.3 of the stick, less its dead middle)'); ok(r.mode === 0 && /swap A and B of its encoder/.test(r.logs) && r.after < 0.01, 'the wrong way round it stops and says so: ' + r.logs); }
  if ((r = wrong('turned by hand', () => { D.start(); D.go(0.5); const turn = deg => { for (let i = 0; i < 800; i++) { S.w = [S.w[0], S.w[1], deg * D2R / 0.8]; fleetStep(2); } D.go(1.5); return D.true().yaw; }; const a = turn(3), first = D.show().headingGoal; D.set({ pitch: 0.5 }); D.go(1); const on = D.true().yaw; D.set({ pitch: 0 }); D.go(1); return { a, first, on, b: turn(45), goal: -D.show().headingGoal, says: -D.show().heading }; }))) { near(r.on, 0, 0.5, 'and it is back on it as soon as it drives'); ok(Math.abs(r.a) < 3.2 && Math.abs(r.first) < 0.1, `nudged by 3°, its heading stays the one it had: ${r.a}°, ${r.first}°`); ok(Math.abs(r.b - r.a) > 35 && Math.abs(r.goal - r.says) < 1 && Math.abs(r.says - r.b) < 4, `put down facing another way, that is its heading now: ${r.b}°, it says ${r.says}°, goal ${r.goal}°`); }
  if ((r = wrong('it runs into a wall', () => { D.start(); terrainSetObjectBoxes([{ lo: [S.p[0] + 0.5, -3, 0], hi: [S.p[0] + 0.7, 3, 1], what: 'a wall', obj: 'w' }], new Set()); S.v[0] = 5; D.go(0.3); const a = { knock: S.knock?.speed, crashed: S.crashed }; const p = S.p.slice(); D.set({ pitch: -1 }); D.go(1.5); a.far = D.far(p); resetSim(); a.after = S.knock; return a; }))) ok(r.knock > 3 && !r.crashed && r.far > 0.3 && r.after === null, 'a hard knock doesn\'t end it: it drives on: ' + JSON.stringify(r));
  if ((r = wrong('its battery is low', () => { D.start(); D.set({ pitch: 1 }); D.go(1.5); D.logs(); const v = D.true().v; S.batt.soc = 0.004; D.go(4); return { v, low: D.true().v, logs: D.logs() }; }))) { ok(/battery low/.test(r.logs) && r.low < 0.5 * r.v && r.low > 0.1, `battery low: slowly, and it says so: ${r.low} m/s, ${r.logs}`); }
  if ((r = wrong('held up, and put down', () => { D.start(); D.set({ pitch: 0.5 }); D.go(1); for (let i = 0; i < 1000; i++) { S.v = [0, 0, i < 200 ? 0.5 : 0]; S.w = [0, 0, 0]; fleetStep(2); } D.go(1.2); return { v: D.true().v, mode: D.show().mode, logs: D.logs(), crashed: S.crashed }; }))) { near(r.v, 0.3, 0.03, 'put down again it drives on'); ok(r.mode === 2 && !r.crashed, r.logs); }
  if ((r = wrong('it can\'t go on', () => { D.start(); D.logs(); D.go(0.2); for (const j of joints()) breakDevice(j, 'jam'); D.press('forward', { forwardBy: 1 }); D.go(1); const at = D.true(); D.go(3); return { mode: D.show().mode, logs: D.logs(), out: Math.max(...D.show().out.map(Math.abs)), far: D.far([at.x, at.y, at.z]), crashed: S.crashed }; }))) { ok(r.far < 0.001 && !r.crashed, `jammed, its wheels hold it still: ${r.far} m, ${r.crashed}`); ok(r.mode === 4 && /stuck/.test(r.logs), `its wheels are held: it gives up and says so: mode ${r.mode}, ${r.logs}`); ok(r.out < 0.05, `and doesn't go on pushing: ${r.out}`); }

  console.log(`rover ${part}/${of}: ${checks} checks`); process.exit(0);
})().catch(e => { console.error(e.message || e); if (process.env.V) console.error(e.stack); process.exit(1); });
