#!/usr/bin/env node
'use strict';
// The shipped robot that balances on two wheeled legs (defaults/layouts/strider.json) and its program (defaults/programs/balance.json),
// the whole of it in the simulator: it stands up, stands still, goes where it is told, hops, does its show and sits down; pushed, loaded,
// on slopes and over steps it stays up. What the program balances with comes from the design.
//   node tools/test_strider.js [PART/PARTS]
const assert = require('assert'); let checks = 0, cases = 0; const ok = (c, why) => { checks++; assert(c, why); }, near = (a, b, by, why) => ok(Math.abs(a - b) <= by, `${why}: ${a}, not ${b} ± ${by}`);
const [PART, PARTS] = (process.argv[2] || '1/1').split('/').map(Number), mine = () => cases++ % PARTS === PART - 1;

(async () => {
  global.CSS = { escape: String }; const run = await require('./headless')({ layout: 'strider' });
  run(() => {
    const solid = (P, at) => { const mesh = collisionMesh(at.flatMap(i => P[i])); terrainSetObjectBoxes([{ lo: mesh.lo, hi: mesh.hi, mesh, origin: [0, 0, 0], what: 'a ramp', obj: 'ramp' }], new Set()); };
    globalThis.D = {
      go(s) { fleetStep(Math.round(s / PDT)); }, logs() { return brt.rt.logs.splice(0).map(l => l.text).join(' | '); },
      show() { const R = brt.rt, t = R.tel, n = t[9] | 0, o = { out: Array.from(t.slice(32, 32 + n)) }; R.C.panel.show.forEach((k, i) => { o[k] = t[32 + n + i]; }); return o; },
      true() { const M = qmat(S.q); return { x: S.p[0], y: S.p[1], z: S.p[2], yaw: Math.atan2(M[3], M[0]) * R2D, pitch: Math.asin(clamp(-M[6], -1, 1)) * R2D, roll: Math.atan2(M[7], M[8]) * R2D }; },
      true2() { return { v: Math.hypot(S.v[0], S.v[1]) }; },
      set(o) { Object.assign(brt.rt.knobs, o); }, press(n, o = {}) { D.set(o); brt.rt.pulses.add(n); },
      // a new one, standing: how long it took
      stand() { terrainSetObjectBoxes([], new Set()); loadPreset('strider'); resetSim(); D.go(1.5); runtimeCtl('run'); D.go(0.1); D.set({ arm: 1 }); let t = 0; while (t < 5 && D.show().mode !== 2) { D.go(0.1); t += 0.1; } D.go(1); D.from = D.true(); return t; },
      // so long: the most it leaned, how high it got, how far it went; how it is then
      see(s) { const r = { lean: 0, roll: 0, top: 0, far: 0 }; for (let i = 0; i < s * 50; i++) { D.go(0.02); const t = D.true(); r.lean = Math.max(r.lean, Math.abs(t.pitch)); r.roll = Math.max(r.roll, Math.abs(t.roll)); r.top = Math.max(r.top, t.z); r.far = Math.max(r.far, Math.hypot(t.x - D.from.x, t.y - D.from.y)); } const t = D.true(), s1 = D.show(); return { ...r, up: s1.mode > 0, mode: s1.mode, speed: s1.speed, x: t.x - D.from.x, y: t.y - D.from.y, z: t.z, turned: ((t.yaw - D.from.yaw + 540) % 360) - 180, logs: D.logs() }; },
      ramp(deg, L = 6) { const h = L * Math.tan(deg * D2R), a = 1, b = 1.5; solid([[a, -b, 0], [a, b, 0], [a + L, -b, 0], [a + L, b, 0], [a + L, -b, h], [a + L, b, h]], [0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4, 0, 4, 5, 0, 5, 1, 0, 2, 4, 1, 5, 3]); },
      // a step across its way, or under its right wheel only
      step(x, w, h, half) { const b = half ? 0 : 1, X = [x - w / 2, x + w / 2]; solid([[X[0], -1, 0], [X[0], b, 0], [X[1], -1, 0], [X[1], b, 0], [X[0], -1, h], [X[0], b, h], [X[1], -1, h], [X[1], b, h]], [0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5, 0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6, 0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3]); },
    };
  });

  /* ── the design, its program, and what one gives the other ── */
  if (mine()) {
    const d = run(() => {
      const b = boardOf('core'), W = boardWiringPlan(b), p = softwareOf().project, C = rtCompile(p), l = legsNow(b), all = robotMass(), c = rtConsts(p), D = driveCalc();
      return { errors: [...W.errors, ...W.warnings, ...C.errors.map(e => e.reason)], own: Object.keys(p.files).join() === Object.keys(LL_DEFAULTS.layoutPrograms.balance.files).join(), words: C.P?.code.length, most: RT_CODE_MAX, l, mass: all.m, body: c.body, weights: c.weights, bones: c.bones, D, flies: robotFlies(), other: swOtherKind(p) };
    });
    ok(!d.errors.length, 'its wiring and its program: ' + d.errors.join('; ')); ok(d.own && !d.other && !d.flies, 'it starts with the program its layout names'); ok(d.words < d.most - 50, `room left in it to add to: ${d.words} of ${d.most} words`);
    near(d.l.m + 2 * d.l.knee + 2 * d.l.axle, d.mass, 1e-6, 'its body, knees and axles weigh what it weighs'); near(d.body[0], d.l.m, 1e-3, 'the program has that'); near(d.weights[1], d.l.axle, 1e-3, 'and what an axle carries'); near(d.bones[0], 0.14, 1e-6, 'and how long its legs are');
    ok(d.D.title === 'Balances' && d.D.verdict === 'good', `the check: ${d.D.title}: ${d.D.why}`); near(d.D.points.filter(p => p.wheel).reduce((s, p) => s + p.load, 0), d.mass * 9.80665, 0.02, 'its wheels carry it all');
    // a heavier part goes into the program; legs that aren't alike leave the program's own
    const e = run(() => { cfg.comps.find(c => c.name === 'Head').mass += 0.2; recomputeProps(); const v = designValues()['leg.body'], own = rtConsts(rtFromDesign(softwareOf().project, designValues())).body; cfg.comps.find(c => c.name === 'Left shin').length = 0.1; cfg.comps.find(c => c.name === 'Left wheel motor').pos[0] -= 0.04; const odd = designValues()['leg.body']; loadPreset('rover'); const none = [designValues()['leg.body'], driveCalc().title]; return { v, own, odd, none }; });
    near(e.v[0], d.body[0] + 0.2, 2e-3, 'a heavier head'); assert.deepStrictEqual([...e.own], [...e.v]); ok(e.odd === undefined && e.none[0] === undefined && e.none[1] === 'Drives', 'no legs, or legs that differ: none');
  }
  /* ── up, still, and down again ── */
  if (mine()) {
    const r = run(() => { const t = D.stand(), high = D.true().z, still = D.see(20); D.set({ height: 9 }); const low = D.see(2.5); D.set({ height: 26 }); const tall = D.see(3); D.set({ arm: 0 }); const sat = D.see(4); return { t, high, still, low, tall, sat }; });
    ok(r.t < 4, `it stands up in ${r.t} s`); near(r.high, 0.299, 0.006, 'as high as it is told'); ok(r.still.far < 0.08 && r.still.lean < 5 && Math.abs(r.still.turned) < 2, 'and stands still for 20 s: ' + JSON.stringify(r.still)); near(r.low.z, 0.19, 0.006, 'low'); near(r.tall.z, 0.359, 0.006, 'tall');
    ok(!r.sat.up && /it sits down.*disarmed: it sits/.test(r.sat.logs) && r.sat.z < 0.165 && r.sat.lean < 6, 'Arm off: it sits down first: ' + JSON.stringify(r.sat));
  }
  /* ── where it is told ── */
  if (mine()) {
    const r = run(() => { D.stand(); D.press('forward', { forwardBy: 1 }); const f = D.see(5); D.press('turn', { turnBy: 90 }); const t = D.see(3.5); D.press('home'); const h = D.see(13); return { f, t, h }; });
    near(r.f.x, 1, 0.05, 'Forward 1 m'); ok(r.f.lean < 42 && Math.abs(r.f.turned) < 2, 'without falling about: ' + JSON.stringify(r.f)); near(r.t.turned, -90, 4, 'Turn 90° right'); ok(Math.hypot(r.h.x, r.h.y) < 0.1 && Math.abs(r.h.turned) < 5 && r.h.mode === 2, 'Home: ' + JSON.stringify(r.h));
  }
  if (mine()) {
    const r = run(() => { D.stand(); D.set({ pitch: 1, yaw: 0.6 }); const a = D.see(4), roll = D.true().roll; D.set({ pitch: 0, yaw: 0 }); const s = D.see(3); D.set({ stickSpeed: 1.2, pitch: -1 }); const b = D.see(3); D.set({ pitch: 0 }); const e = D.see(3); return { a, roll, s, b, e }; });
    ok(r.a.up && r.roll > 10 && r.roll < 24, `a turn to the right: it leans into it: ${r.roll}°`); ok(r.s.mode === 2 && Math.abs(r.s.speed) < 0.05, 'the sticks let go: it stands'); ok(r.b.up && r.b.speed < -1.1 && r.b.speed > -1.3 && r.e.mode === 2, 'backwards, as fast as its slider says');
  }
  /* ── fast ── */
  if (mine()) {
    const r = run(() => { D.stand(); D.set({ pitch: 1 }); let to3 = 0; while (to3 < 5 && D.true2().v < 3) { D.go(0.02); to3 += 0.02; } const a = D.see(2.5), v = D.true2().v, at = D.true(); D.set({ pitch: 0 }); let stop = 0; while (stop < 5 && D.true2().v > 0.3) { D.go(0.02); stop += 0.02; } const b = D.true(), e = D.see(3); return { to3, v, a, stop, far: Math.hypot(b.x - at.x, b.y - at.y), e }; });
    ok(r.to3 < 1.4, `to 3 m/s in ${r.to3} s`); near(r.v, 3.6, 0.15, 'its top speed'); ok(r.a.up && r.stop < 1.7 && r.far < 3.2 && r.e.mode === 2, 'and it stops again: ' + JSON.stringify(r));
  }
  if (mine()) {
    const r = run(() => { D.stand(); D.set({ pitch: 1, yaw: 1 }); D.go(3); const v = D.true2().v, roll = D.true().roll, a = D.see(2); D.stand(); D.set({ pitch: 1 }); D.go(2); D.set({ pitch: -1 }); D.go(2.5); const w = D.true2().v; D.set({ pitch: 0 }); const b = D.see(4); return { v, roll, a, w, b }; });
    ok(r.a.up && r.v > 2.4 && r.roll > 14, `both sticks to their stops from standing: it leans ${r.roll}° into a curve at ${r.v} m/s`); ok(r.b.mode === 2 && r.w > 3, 'from full speed ahead to full speed back: ' + JSON.stringify(r));
  }
  if (mine()) {
    const r = run(() => { D.stand(); D.set({ pitch: 1 }); D.go(1.5); for (let i = 0; i < 6; i++) { D.set({ yaw: i % 2 ? 1 : -1 }); D.go(0.6); } D.set({ pitch: 0, yaw: 0 }); const a = D.see(4); D.stand(); for (let i = 0; i < 10; i++) { D.set({ pitch: i % 2 ? 0 : 1 }); D.go(0.15 + 0.05 * (i % 4)); } D.set({ pitch: 0 }); return [a, D.see(2.5)]; });
    ok(r[0].mode === 2, 'from side to side at speed: ' + JSON.stringify(r[0])); ok(r[1].mode === 2, 'the key tapped quickly: ' + JSON.stringify(r[1]));
  }
  // a wheel in the air, or slipping, spins: that isn't speed
  if (mine()) {
    const r = run(() => { D.stand(); D.step(4, 0.05, 0.012); D.set({ pitch: 1 }); const a = D.see(3); D.stand(); D.step(4, 0.05, 0.008, true); D.set({ pitch: 1 }); return [a, D.see(3)]; });
    ok(r[0].up && r[0].speed > 3.3, 'over a bump of 12 mm at full speed: ' + JSON.stringify(r[0])); ok(r[1].up && r[1].speed > 3.3, 'one wheel over 8 mm: ' + JSON.stringify(r[1]));
  }
  if (mine()) { const r = run(() => { D.stand(); envr.grip = 0.55; D.set({ pitch: 1 }); const a = D.see(3); D.set({ pitch: 0 }); const b = D.see(3); envr.grip = 1; return [a, b]; }); ok(r[0].up && r[0].speed > 3 && r[1].mode === 2, 'to full speed and back on a slippery floor: ' + JSON.stringify(r)); }
  /* ── hops ── */
  for (const v of [0, 0.6, 1, -1]) if (mine()) {
    const r = run(v => { D.stand(); D.set({ pitch: v }); D.go(2.5); D.press('hop'); return D.see(4); }, v);
    ok(r.up && r.top > 0.335 && r.lean < 42, `a hop at ${v} of full speed: ` + JSON.stringify(r));
  }
  /* ── its show ── */
  if (mine()) {
    const r = run(() => { D.stand(); D.press('show'); return D.see(32); });
    ok(r.mode === 2 && /the show \| that was the show/.test(r.logs), 'to its end: ' + JSON.stringify(r)); ok(r.lean < 45 && r.roll > 10 && r.top > 0.345, 'it swayed and hopped'); ok(Math.abs(r.turned) < 8 && Math.hypot(r.x, r.y) < 1, 'and faces the way it began');
  }
  /* ── pushed, loaded, knocked over ── */
  for (const v of [1, -1]) if (mine()) { const r = run(v => { D.stand(); S.v[0] += v; return D.see(5); }, v); ok(r.up && Math.hypot(r.x, r.y) < 0.12, `pushed ${v} m/s it catches itself, and comes back: ` + JSON.stringify(r)); }
  if (mine()) {
    const r = run(() => { D.stand(); cfg.comps.find(c => c.name === 'Head').mass += 0.3; recomputeProps(); truth = massProps('truth'); return D.see(8); });
    ok(r.up && Math.hypot(r.x, r.y) < 0.1, '300 g put on its head: it finds out how to stand with that: ' + JSON.stringify(r));
    const t = run(() => { D.stand(); D.set({ getUp: 0 }); S.w[1] += 14; const r = D.see(3); D.set({ arm: 0 }); D.go(0.1); D.set({ arm: 1 }); D.go(0.2); return { r, out: D.show().out.map(Number.isNaN), again: D.logs() }; });
    ok(!t.r.up && /disarmed: it fell over/.test(t.r.logs) && t.out.every(Boolean), 'thrown over, told not to get up, it lets go of its motors'); ok(/arm refused: it lies on its side/.test(t.again), 'and says why it won\'t get up: ' + t.again);
  }
  /* ── fallen over: it gets up by itself, however it lies ── */
  for (const falls of [
    { 'on its face': [0, 14, 0], 'on its back': [0, -14, 0], 'on its side': [14, 0, 0], 'on the other': [-12, 4, 2] },
    { 'on its face at full speed': [0, 12, 0, 1], 'on its back at full speed': [0, -14, 0, 1], 'right over': [0, 20, 0, 0, 2.5], 'tumbling': [9, -11, 3, 1, 2] },
    { 'on a slippery floor': [0, 14, 0, 0, 0, 'icy'], 'on its side there': [13, 0, 0, 0, 0, 'icy'], 'between two walls': [0, -14, 0, 1, 0, 'walls'], 'sideways between them': [12, 5, 0, 1, 0, 'walls'] },
  ]) if (mine()) {
    const r = run(falls => Object.fromEntries(Object.entries(falls).map(([name, [x, y, z, go = 0, up = 0, where]]) => {
      D.stand(); if (where === 'icy') envr.grip = 0.55;
      if (where === 'walls') terrainSetObjectBoxes([[0.9, 1.1], [-1.1, -0.9]].map(([a, b], i) => ({ lo: [S.p[0] + a, S.p[1] - 6, 0], hi: [S.p[0] + b, S.p[1] + 6, 1.2], what: 'a wall', obj: 'w' + i })), new Set());
      D.set({ pitch: go }); D.go(where === 'walls' ? 0.5 : 1.5); S.v[2] += up; for (let by = 1; by < 4 && D.show().mode !== 1; by *= 1.3) { [x, y, z].forEach((w, k) => { S.w[k] += by * w; }); for (let i = 0; i < 40 && D.show().mode !== 1; i++) D.go(0.02); } D.set({ pitch: 0 });   // (it catches itself: harder)
     
      let t = 0; while (t < 14 && !(D.show().mode === 2)) { D.go(0.1); t += 0.1; } const e = D.see(2); envr.grip = 1; return [name, { t: Math.round(t * 10) / 10, mode: e.mode, lean: e.lean, crashed: S.crashed, logs: e.logs }];
    })), falls);
    for (const [name, e] of Object.entries(r)) ok(/it fell over: it gets up/.test(e.logs) && e.mode === 2 && e.lean < 20 && !e.crashed, `fallen ${name}, it gets up: ` + JSON.stringify(e));
  }
  if (mine()) {
    const r = run(() => {
      const fall = () => { D.stand(); D.logs(); S.w[1] += 14; D.go(0.6); };
      fall(); D.set({ arm: 0 }); D.go(0.1); const off = { mode: D.show().mode, logs: D.logs() }; D.go(2); D.set({ arm: 1 }); const again = D.see(8);
      fall(); D.go(0.5); runtimeCtl('stop'); D.go(0.2); const stop = { mode: D.show().mode, logs: D.logs() };
      fall(); const q = S.q.slice(), p = S.p.slice(); let t = 0; while (t < 40 && D.show().mode) { D.go(0.02); t += 0.02; S.w = [0, 0, 0]; S.q = q.slice(); S.p = p.slice(); S.v = [0, 0, 0]; } return { off, again, stop, held: { t, logs: D.logs() } };
    });
    ok(r.off.mode === 0 && /disarmed: it stays down/.test(r.off.logs), 'Arm off as it gets up: it lets go'); ok(r.again.mode === 2, 'Arm as it lies there: it gets up: ' + JSON.stringify(r.again)); ok(r.stop.mode === 0, 'Stop stops it');
    ok(r.held.t < 32 && /disarmed: it cannot get up/.test(r.held.logs), 'held down it gives up, and says so: ' + JSON.stringify(r.held));
  }
  /* ── sitting down from a run, and keys pressed any which way ── */
  if (mine()) {
    const r = run(() => [[{ pitch: 1 }, 2], [{ pitch: -1 }, 1.2], [{ pitch: 1, yaw: 1 }, 2], [{ pitch: 1, yaw: 1, height: 12 }, 1.5], [{ pitch: -1, height: 14 }, 1.9]].map(([keys, t]) => { D.stand(); D.set(keys); D.go(t); D.set({ pitch: 0, yaw: 0, arm: 0 }); D.go(7); const q = D.true(); return { mode: D.show().mode, pitch: Math.round(q.pitch), roll: Math.round(q.roll) }; }));
    for (const x of r) ok(x.mode === 0 && Math.abs(x.pitch) < 8 && Math.abs(x.roll) < 4, 'told to sit at full speed it stops first, and sits: ' + JSON.stringify(r));
  }
  if (mine()) {
    const r = run(() => { let x = 31 * 7919 + 1; const rnd = () => (x = (x * 16807) % 2147483647) / 2147483647; D.stand(); let top = 0; for (let t = 0; t < 15;) { const d = 0.15 + rnd() * 1.1; D.set({ pitch: [1, 1, 1, 0, -1, 0][Math.floor(rnd() * 6)], yaw: [0, 0, 1, -1][Math.floor(rnd() * 4)] }); if (rnd() < 0.12) D.press('hop'); for (let k = 0; k < d; k += 0.05) { D.go(0.05); top = Math.max(top, Math.abs(D.show().speed)); } t += d; } return { top, mode: D.show().mode }; });
    ok(r.mode > 0 && r.top > 2.5, 'keys pressed any which way for 15 s: ' + JSON.stringify(r));
  }
  /* ── slopes and steps ── */
  if (mine()) { const r = run(() => { D.stand(); D.ramp(15); D.press('forward', { forwardBy: 4 }); return D.see(14); }); ok(r.mode === 2 && r.z > 0.95 && r.lean < 42, 'up a slope of 15°, and stands on it: ' + JSON.stringify(r)); }
  if (mine()) { const r = run(() => { D.stand(); D.ramp(10); D.press('forward', { forwardBy: 3 }); D.go(9); D.press('turn', { turnBy: 90 }); return D.see(6); }); ok(r.up && Math.abs(r.turned + 90) < 5 && r.roll < 8, 'across a slope of 10° one leg is longer, and it stands upright: ' + JSON.stringify(r)); }
  if (mine()) { const r = run(() => { D.stand(); D.step(0.8, 0.05, 0.015, true); D.step(1.5, 1.4, 0.02); D.press('forward', { forwardBy: 1.4 }); const a = D.see(7); D.stand(); D.step(0.8, 0.05, 0.015, true); D.press('forward', { forwardBy: 1.6 }); return [a, D.see(7)]; }); ok(r[0].up && r[0].z > 0.31, 'up a step of 2 cm: ' + JSON.stringify(r[0])); ok(r[1].up && r[1].x > 1.4, 'one wheel over 1.5 cm: ' + JSON.stringify(r[1])); }
  /* ── no page ── */
  if (mine()) {
    const r = run(() => { const P = rtCompile(softwareOf().project).panel; return { cover: [...P.cover.is], says: P.state.says.length, view: P.knobs.filter(k => k.view).map(k => k.name) }; });
    assert.deepStrictEqual({ cover: [...r.cover], view: [...r.view] }, { cover: [1, 2, 3, 4, 5, 6, 7, 8], view: ['show', 'hop'] }); ok(r.says === 9, 'without its page it goes on standing, in every state but disarmed');
  }
  console.log(`strider ${PART}/${PARTS}: ${checks} checks ok`); process.exit(0);
})().catch(e => { console.error(e.message.slice(0, 1500)); process.exit(1); });
