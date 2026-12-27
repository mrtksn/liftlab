#!/usr/bin/env node
'use strict';
// A robot and the page on the other end of its link, without a browser. The rover: the keys that drive it, the word that it copes
// without the link, the real one shown where it is with its wheels turning, its log. A quadcopter beside it, whose program has a part
// on the Pi: what each does when the link is lost, in the air and on the ground.
//   node tools/test_rover_page.js rover|quadx|ground      (ground: the quadcopter with its slow part on the ground)
const assert = require('assert'); let checks = 0; const ok = (c, why) => { checks++; assert(c, why); }, near = (a, b, by, why) => ok(Math.abs(a - b) <= by, `${why}: ${a}, not ${b}`), what = process.argv[2] || 'rover';

(async () => {
  const run = await require('./headless')({ layout: what === 'rover' ? 'rover' : 'quadx' });
  run(() => {
    globalThis.D = {
      go(s) { fleetStep(Math.round(s / PDT)); }, logs() { return brt.rt.logs.splice(0).map(l => l.text).join(' | '); },
      true() { const M = qmat(S.q); return { x: S.p[0], y: S.p[1], z: S.p[2], yaw: Math.atan2(M[3], M[0]) * R2D }; },
      // what the real one would send: the same program's telemetry, the simulated one's
      heard() { const t = brt.rt.tel; return t.slice(0, DL_T.S + DL_SN + (t[DL_T.NOUT] | 0) + (t[DL_T.NSHOW] | 0)); },
    };
  });

  if (what === 'rover') {
    /* ── the keys ── */
    const keys = run(() => {
      const P = brt.rt.C.panel, r = { does: Object.fromEntries(['up', 'down', 'left', 'right', 'fwd', 'back', 'yawL', 'yawR'].map(a => [a, stickAct(a, P)])) };
      D.go(1); runtimeCtl('run'); D.go(0.1); brt.rt.knobs.arm = 1; D.go(0.1); const now = () => ['pitch', 'yaw', 'roll'].map(k => Math.sign(Math.round(brt.rt.knobs[k] * 100))).join();
      // (fleetStep doesn't read the keys: the page's own frame does)
      const hold = c => { press(c, 'test'); for (let i = 0; i < 30; i++) { pilotSticks(brt.rt, 0.02); D.go(0.02); } const at = now(); release(c, 'test'); for (let i = 0; i < 60; i++) { pilotSticks(brt.rt, 0.02); D.go(0.02); } return [at, now()]; };
      r.held = Object.fromEntries(['up', 'down', 'left', 'right', 'yawR'].map(c => [c, hold(c)])); loadPreset('quadx'); r.quad = ['up', 'left', 'fwd'].map(a => stickAct(a, rtPanelOf(softwareOf().project))); loadPreset('rover'); return r;
    });
    assert.deepStrictEqual({ ...keys.does }, { up: 'fwd', down: 'back', left: 'yawL', right: 'yawR', fwd: 'fwd', back: 'back', yawL: 'yawL', yawR: 'yawR' }, 'a robot that only goes ahead and turns: every arrow does something'); checks++;
    assert.deepStrictEqual(Object.fromEntries(Object.entries(keys.held).map(([k, v]) => [k, v.join(' ')])), { up: '1,0,0 0,0,0', down: '-1,0,0 0,0,0', left: '0,-1,0 0,0,0', right: '0,1,0 0,0,0', yawR: '0,1,0 0,0,0' }, 'held, a key moves its stick; let go, it is in the middle'); checks++;
    assert.deepStrictEqual([...keys.quad], ['up', 'left', 'fwd'], 'on a drone each its own'); checks++;

    /* ── it is told that its program copes without the link ── */
    const cover = run(() => {
      loadPreset('rover'); doReset(); const C = rtCompile(rtFromDesign(softwareOf().project, designValues())), id = rtImageId(rtImage(C).img), sent = [], P = C.panel;
      DL.ws = { readyState: 1, send: b => { if (typeof b !== 'string') { const u = new Uint8Array(b.buffer || b); if (u[0] === 0x66 && u[1] === 17) { const v = new DataView(u.buffer, u.byteOffset); sent.push([v.getUint32(4, true), v.getUint32(8, true)]); } } } };
      DL.up = true; DL.prog = { C }; const tel = new Float32Array(40); DL.rt = { C, tel, knobs: {} };
      dlHello(); const other = sent.splice(0); tel[DL_T.PROG] = id; dlHello(); const its = sent.splice(0); DL.ws = null; DL.up = false; DL.prog = DL.rt = null;
      const says = P.state.says.map(s => Array.isArray(s) ? s[0] : s); return { other, its, at: P.show.indexOf(P.cover.show), is: [...P.cover.is], says };
    });
    ok(!cover.other.length, 'another program runs there: nothing told'); assert.deepStrictEqual(cover.its.map(c => [...c]), [[7, ((cover.at << 24) | cover.is.reduce((m, v) => m | 1 << v, 0)) >>> 0]], 'its own: which of its values say that it copes'); checks++;
    ok(cover.is.every(v => v > 0) && cover.is.length === cover.says.length - 1, `in every state but disarmed: ${cover.is}`);

    /* ── the real one shown where it is, and its log ── */
    const real = run(() => {
      const L = 6, deg = 8, h = L * Math.tan(deg * D2R), a = L / 2, b = 2, V = [[-a, -b, 0], [-a, b, 0], [a, -b, 0], [a, b, 0], [a, -b, h], [a, b, h]], mesh = collisionMesh([0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4, 0, 4, 5, 0, 5, 1, 0, 2, 4, 1, 5, 3].flatMap(i => V[i]));
      loadPreset('rover'); terrainSetObjectBoxes([{ lo: mesh.lo, hi: mesh.hi, mesh, origin: [0, 0, 0], what: 'a ramp', obj: 'ramp' }], new Set()); resetSim();
      // on a slope that goes down behind it, so it ends lower than it began
      const s = deg * D2R, low = S.p[2]; S.q = [Math.cos(s / 2), 0, -Math.sin(s / 2), 0]; S.p = add([-1, 0, (a - 1) * Math.tan(s)], scl([-Math.sin(s), 0, Math.cos(s)], low + 0.0005)); D.go(1.5); runtimeCtl('run'); D.go(0.1); brt.rt.knobs.arm = 1; D.go(0.1);
      const from = D.true(), P = brt.rt.C.panel, rows = [], wheel0 = joints().map(j => jst.get(j.id).th), K = brt.rt.knobs, coreB = boardOf('core'), chans = runtimeChannels(coreB).map(ch => ({ kind: ch.kind, min: ch.min, max: ch.max, zero: ch.face?.zero, id: (ch.c || ch.j).id }));
      const steps = t => { for (let i = 0; i < t * 50; i++) { D.go(0.02); rows.push([brt.rt.tel[DL_T.TIME], D.heard()]); } };
      K.pitch = -1; steps(1.2); K.pitch = 0; steps(0.8); K.yaw = 1; steps(0.6); K.yaw = 0; steps(1); K.pitch = 1; steps(1); K.pitch = 0; steps(1); const to = D.true(), wheel1 = joints().map(j => jst.get(j.id).th), turned = wheel1.map((x, i) => x - wheel0[i]);
      return { from, to, turned, rows: rows.map(([t, f]) => [t, Array.from(f)]), chans, names: [...P.show] };
    });
    ok(real.to.z < real.from.z - 0.02, `the trial ends lower than it began: ${real.to.z} under ${real.from.z}`);
    const shown = run(real => {
      loadPreset('rover'); resetSim(); const C = brt.rt.C, home = S.p.slice(), wheel0 = joints().map(j => jst.get(j.id).th), fork = wheels().find(w => w.wtype === 'caster'), fork0 = jst.get(wheelForkId(fork)).th;
      const F = follow.at = followNew(), r = { fork: 0 }; DL.ws = { readyState: 1, send() {} }; DL.up = true; DL.rt = { C, knobs: {}, mount: [1, 0, 0, 0, 1, 0, 0, 0, 1] }; r.motors = [];
      for (const [t, a] of real.rows) { const f = Float32Array.from(a), base = DL_T.S + DL_SN + (f[DL_T.NOUT] | 0), show = C.panel.show.map((n, i) => [n, f[base + i]]), motors = dlMotorU(f); r.motors.push(motors); followStep(F, { time: t, attitude: dlAttitude(DL.rt, f, f.subarray(DL_T.S, DL_T.S + DL_SN), show, motors.every(u => !u)), motors, goals: rtGoals(C.panel, show, null) }); followFrame(0.02); r.fork = Math.max(r.fork, Math.abs(jst.get(wheelForkId(fork)).th - fork0)); }
      for (let i = 0; i < 60; i++) followFrame(0.02);
      const s = D.true(), start = spawnAt || [0, 0, 0]; r.at = { x: s.x - start[0], y: s.y - start[1], z: s.z - start[2], yaw: s.yaw }; r.turned = joints().map((j, i) => jst.get(j.id).th - wheel0[i]); r.on = follow.on;
      DL.ws = null; DL.up = false; DL.rt = null; followEnd(); r.back = S.p.map((x, i) => x - home[i]); r.wheels = joints().map((j, i) => jst.get(j.id).th - wheel0[i]); return r;
    }, real);
    const c = Math.cos(real.from.yaw * Math.PI / 180), z = Math.sin(real.from.yaw * Math.PI / 180), d = [real.to.x - real.from.x, real.to.y - real.from.y], went = [c * d[0] + z * d[1], c * d[1] - z * d[0], real.to.z - real.from.z];
    ok(shown.on, 'the picture follows it'); near(shown.at.x, went[0], 0.02, 'where it is: ahead [m]'); near(shown.at.y, went[1], 0.02, 'to its left [m]'); near(shown.at.z, went[2], 0.02, 'and lower than it began [m]'); near(shown.at.yaw, real.to.yaw - real.from.yaw, 2, 'which way it faces [°]');
    shown.turned.forEach((t, i) => near(t, real.turned[i], 0.06 * Math.abs(real.turned[i]) + 0.3, `its wheel ${i + 1} turns as far as the real one's [rad]`)); ok(shown.fork > 2, `going back, its caster comes round: ${shown.fork} rad`);
    ok(shown.motors.some(m => m[0] < -0.2 && m[1] > 0.2) && shown.motors.some(m => m[0] > 0.2 && m[1] < -0.2) && shown.motors.some(m => m[0] > 0.1 && m[1] > 0.1) && shown.motors.every(m => m.length === 2), 'its motors, the right one mounted the other way round: back, ahead, turning'); ok(Math.hypot(...shown.back) < 1e-9 && shown.wheels.every(w => Math.abs(w) < 1e-9), 'and the simulated one is back where it was');
    const log = await run(async real => {
      const C = brt.rt.C, L = { fc: { t: real.rows.map(r => r[0] - real.rows[0][0]), v: real.rows.map(r => Float32Array.from(r[1])) }, flow: { t: [], v: [] }, range: { t: [], v: [] }, mount: null }, P = await logPath(L, C.panel, [1, 0, 0, 0, 1, 0, 0, 0, 1], real.chans, async () => {}), n = L.fc.t.length - 1;
      const E = { meta: { design: { channels: real.chans } } }; return { own: P.own, x: P.x[n], y: P.y[n], h: P.h[n], yaw: P.yaw[n], motors: L.fc.v.map(f => logMotorU(E, f)) };
    }, real);
    ok(log.own, 'its log (of the same robot, opened again since: its parts have other ids): its place is its program\'s own'); near(log.x, shown.at.x, 0.01, 'the same place in its log: ahead [m]'); near(log.y, shown.at.y, 0.01, 'left [m]'); near(log.h, shown.at.z, 0.01, 'height [m]');
    ok(log.motors.some(m => m[0] < -0.2) && log.motors.some(m => m[0] > 0.2) && log.motors.every(m => m.length === 2), 'its motors in the log: both ways');
  } else {
    /* ── a drone whose link is lost ── */
    const r = run(what => {
      const st = () => runtimeState()[0], shows = n => { const P = brt.rt.pi; return P.show[brt.rt.C.panel.pi.show.indexOf(n)]; }, r = {}; if (what === 'ground') jobPlace('nav', 'ground');
      r.alone = rtPageCover(brt.rt.C, rtImageId(rtImage(brt.rt.C).img)); D.go(1); breakLink(); D.go(1); r.standing = st(); repairAll(); D.go(0.5); simLaunch(); D.go(15); r.up = S.p[2]; const p = S.p.slice(); D.logs(); breakLink(); D.go(0.4); r.first = st(); D.go(4); r.then = st(); r.z = S.p[2]; r.far = Math.hypot(S.p[0] - p[0], S.p[1] - p[1]);
      D.go(what === 'ground' ? 30 : 6); r.later = [st(), S.p[2], S.crashed]; repairAll(); D.go(2); r.back = st(); r.crashed = S.crashed; r.logs = D.logs(); r.phase = shows('phase'); return r;
    }, what);
    ok(!r.alone, 'its Pi says so, not the page'); ok(r.up > 0.5 && !r.crashed, `it flew: ${JSON.stringify(r)}`); ok(r.first === 'Running' && r.then === 'Running', 'the link lost in the air: it flies on: ' + JSON.stringify(r));
    if (what === 'quadx') { near(r.z, r.up, 0.1, 'at its height [m]'); ok(r.far < 0.4 && r.later[0] === 'Running' && Math.abs(r.later[1] - r.up) < 0.15, `holding its place: ${JSON.stringify(r)}`); ok(r.back === 'Running', 'back again, it is flown on'); }
    else ok(r.later[1] < 0.2 && !r.later[2], `its slow part on the ground is out of reach: the board brings it down by itself: ${JSON.stringify(r)}`);
  }
  console.log(`${what} and its page: ${checks} checks`); process.exit(0);
})().catch(e => { console.error(e.message || e); if (process.env.V) console.error(e.stack); process.exit(1); });
