'use strict';
// How the frame bends and rings (js/structure.js), and what the gyro and its spectrum make of it. The whole simulator in Node.
//   node tools/test_structure.js        all of it; 1/4 to 4/4: a part
// 1 The sums: sections, a matrix's own values, a beam by itself and arms with motors against the textbook, the stepping
//   against the exact steady answer.
// 2 What an IMU samples, as a spectrum: its humps where the beam formulas put them, moved the right way by a stiffer arm and a
//   softer mount, folded down where they are over half its rate.
// 3 In flight: off, nothing of it runs and nothing is left of it; on, the drone's own program records the motors where they turn.
// 4 The other layouts with it on: they fly.
const assert = require('node:assert/strict'), part = +(process.argv[2] || '0').split('/')[0], close = (got, want, share, what) => assert(Math.abs(got / want - 1) <= share, `${what}: ${got} is not within ${100 * share} % of ${want}`);
(async () => {
  const run = await require('./headless')({ layout: 'quadx' }), pc = v => (100 * v).toFixed(2) + ' %';
  run(() => {
    globalThis.imuOf = () => cfg.comps.find(c => c.type === 'sensor' && chipType(sensorTypeOf(c)));
    globalThis.ringing = () => { recomputeProps(); designRevision++; return structureRings(structureMesh()).filter(r => !r.stiff).map(r => r.hz); };
    // The drone as it is, its rotors held turning, each `apart` faster than the last [Hz]: what its IMU's chip passes on, a spectrum for
    // each axis. rough: how rough the air is [% of the lift], which shakes it at every frequency alike; quiet: without imbalance and blades
    globalThis.held = (secs, { rough = 20, turn = 145, apart = 0, quiet = true } = {}) => {
      recomputeProps(); designRevision++; struct = null; envr.structure = true; envr.spread = 0; S.q = [1, 0, 0, 0]; S.w = [0, 0, 0]; S.steps = 0; cargo.power = true;
      const imu = imuOf(), T = 2.2, gyro = [], acc = []; imu.lowpass = 0;
      for (const c of actuators()) c.motorPhysics = { ...c.motorPhysics, rough, ...(quiet ? { imbalance: 0, ripple: 0 } : {}) };
      S.rotors = actuators().map((c, i) => ({ c, d: actDir(c), T, R: propR(c), Om: 2 * Math.PI * (turn + apart * i), tauM: 0.02 * T, ae: { T, H: [0, 0, 0] }, tqReact: [0, 0, 0] }));
      for (let i = 0; i < secs * 2000; i++) { S.steps++; S.t += PDT; structureStep(PDT); if (i > 1000 && i % 2 === 0) { const o = struct.chips.get(imu.id).out; gyro.push(...o.gyro); acc.push(...o.acc); } }
      const of = v => [0, 1, 2].map(k => GyroSpectrum.spectrum({ rate: 1000, n: v.length / 3, parts: new Map([[0, v.map((x, i) => (i % 3 === k ? x : 0))]]) })); return { gyro: of(gyro), acc: of(acc) };
    };
    // A spectrum's humps: { hz, size }, the strongest first, each the middle of what is over 0.7 of its height, over a smooth of five bins
    globalThis.humps = Z => {
      const w = Z.size.map((v, i) => { let s = 0, m = 0; for (let k = -2; k <= 2; k++) if (Z.size[i + k] > 0) { s += Z.size[i + k] ** 2; m++; } return s / m; }), out = [];
      for (let i = 4; i < w.length - 4; i++) if (w[i] === Math.max(...w.slice(i - 4, i + 5)) && w[i] > 2.25 * Math.max(Math.min(...w.slice(Math.max(0, i - 14), i)), Math.min(...w.slice(i + 1, i + 15)))) {
        let a = i, b = i, t = 0, f = 0; while (a > 0 && w[a - 1] > w[i] / 2) a--; while (b < w.length - 1 && w[b + 1] > w[i] / 2) b++; for (let k = a; k <= b; k++) { t += w[k]; f += w[k] * Z.hz[k]; } out.push({ hz: f / t, size: Math.sqrt(w[i]) });
      }
      return out.sort((a, b) => b.size - a.size);
    };
    // A boom out of a frame too heavy to move, with a motor and the IMU at its end: the textbook's beam, held at its root
    globalThis.boom = (L, section, type, kg = 0.06) => {
      loadPreset('quadx'); cfg.frame.mass = 1000; const imu = imuOf(), l = mkLink('Boom', 0.06, 0, 0, { length: L, az: 0, el: 0, mass: 0.02 }); l.section = section; l.material = { type, auto: true };
      const m = mkMotor('End', 0.06 + L, 0, 0, { mass: kg, parent: l.id }); cfg.comps = [l, m, Object.assign(imu, { pos: [0.06 + L, 0, 0], parent: l.id, mount: [0, 0, 0] })]; structural();
      const M = materialAt(l, 100), tip = kg + imu.mass; return [beamHz(section, M, L, tip), beamHz(section, M, L, tip, true)];   // (up and down, sideways)
    };
  });

  if (!part || part === 1) {
    // ── sections, against the known sums [mm] ──
    const [tube, rod, bar, square] = run(() => [{ shape: 'tube', d: 0.014, wall: 0.001 }, { shape: 'tube', d: 0.01, wall: 0.005 }, { shape: 'bar', w: 0.015, h: 0.004 }, { shape: 'bar', w: 0.01, h: 0.01 }].map(sectionOf)), PI = Math.PI;
    for (const [got, want, what] of [[tube.A, PI * 13e-6, 'a tube\'s area'], [tube.Iy, PI / 4 * (7 ** 4 - 6 ** 4) * 1e-12, 'a tube bent'], [rod.Iy, PI / 64 * 1e-8, 'a round rod bent'], [rod.J, PI / 32 * 1e-8, 'a round rod twisted'],
      [bar.Iy, 15 * 64 / 12 * 1e-12, 'a bar bent flat'], [bar.Iz, 4 * 3375 / 12 * 1e-12, 'a bar bent on edge'], [square.J, 0.1406e-8, 'a square bar twisted']]) close(got, want, 0.002, what);
    // ── a matrix's own values and vectors ──
    const off = run(() => { const n = 40, R = mulberry32(5), A = new Float64Array(n * n); for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) A[i * n + j] = A[j * n + i] = R() - 0.5; const E = symEigen(A, n); let worst = 0;
      E.vectors.forEach((v, q) => { for (let i = 0; i < n; i++) { let s = 0; for (let j = 0; j < n; j++) s += A[i * n + j] * v[j]; worst = Math.max(worst, Math.abs(s - E.values[q] * v[i])); } E.vectors.forEach((u, p) => { let s = 0; for (let j = 0; j < n; j++) s += u[j] * v[j]; worst = Math.max(worst, Math.abs(s - (p === q))); }); }); return worst; });
    assert(off < 1e-12, 'symEigen is off by ' + off);
    // ── a long thin arm with nothing at its end: Euler's exact answer, its first two swings each way ──
    const long = run(() => {
      const section = { shape: 'bar', w: 0.02, h: 0.01 }, L = 1; cfg.frame.mass = 1e6; cfg.frame.size = [0.1, 0.1, 0.1]; cfg.comps = [mkMotor('A', 0.05 + L, 0, 0, { mass: 1e-7 })]; cfg.frame.arms = { ...section, material: { type: 'aluminium' } };
      const M = materialAt(armsSpec(), 100), Q = sectionOf(section); return { got: ringing().slice(0, 4), want: [[1.875104, Q.Iy], [1.875104, Q.Iz], [4.694091, Q.Iy], [4.694091, Q.Iz]].map(([l, I]) => l * l / (2 * Math.PI * L * L) * Math.sqrt(M.stiffness * I / (M.density * Q.A))) };
    });
    long.want.forEach((w, i) => close(long.got[i], w, 0.002, 'a long thin arm, swing ' + (i + 1)));
    // ── arms with motors at their ends, against the textbook's beam with a mass on it ──
    let worst = 0;
    for (const [L, kg, section, type] of [[0.17, 0.06, { shape: 'tube', d: 0.014, wall: 0.001 }, 'carbon-tube'], [0.1, 0.01, { shape: 'bar', w: 0.008, h: 0.005 }, 'abs'], [0.3, 0.12, { shape: 'tube', d: 0.016, wall: 0.001 }, 'aluminium'], [0.12, 0.03, { shape: 'bar', w: 0.015, h: 0.004 }, 'pla']]) {
      const [got, want] = run((L, kg, section, type) => { cfg.frame.mass = 1e6; cfg.comps = [mkMotor('A', 0.05 + L, 0, 0, { mass: kg })]; cfg.frame.arms = { ...section, material: { type } }; const M = materialAt(armsSpec(), 100); return [ringing().slice(0, 2), [beamHz(section, M, L, kg), beamHz(section, M, L, kg, true)]]; }, L, kg, section, type);
      want.forEach((w, i) => { close(got[i], w, 0.01, `a ${type} arm of ${L} m`); worst = Math.max(worst, Math.abs(got[i] / w - 1)); });
    }
    // ── a wheel on a rod: it bends nothing of its own, and weighs on the rod like anything else ──
    const wheel = run(() => {
      const section = { shape: 'bar', w: 0.01, h: 0.01 }, on = c => { loadPreset('quadx'); cfg.frame.mass = 1000; const l = mkLink('Boom', 0.06, 0, 0, { length: 0.3, az: 0, el: 0, mass: 0.02 }); Object.assign(l, { section, material: { type: 'aluminium', auto: true } }); cfg.comps = [l, Object.assign(c, { pos: [0.36, 0, 0], parent: l.id, mass: 0.05 })]; structural(); return [ringing().slice(0, 2), structureMesh().beams.every(b => b.what === l.id), beamHz(section, materialAt(l, 100), 0.3, 0.05)]; };
      return on(mkWheel('Wheel', 0, 0, 0, { hingeAz: 90 }));
    });
    assert(wheel[1], 'a wheel has an arm of its own'); for (const hz of wheel[0]) close(hz, wheel[2], 0.02, 'a rod with a wheel at its end');
    // ── the drone in the air: its hub goes up as its motors go down ──
    const air = run(() => { loadPreset('quadx'); const hz = ringing(), arms = frameArms(), spec = armsSpec(), M = materialAt(spec, 100), Q = sectionOf(spec), L = beamLength(arms[0]), tip = arms[0].c.mass + 33 / 140 * M.density * Q.A * L, all = massProps('truth').m, k = 1 / (L ** 3 / (3 * M.stiffness * Q.Iy) + L / (Q.kz * M.shear * Q.A)), want = Math.sqrt(k * (1 / tip + 4 / (all - 4 * tip))) / (2 * Math.PI); return [hz.reduce((a, b) => (Math.abs(b - want) < Math.abs(a - want) ? b : a)), want]; });
    close(air[0], air[1], 0.015, 'the Quad X, its hub up as its motors go down');
    // ── stepped in time: one motor out of balance, against the exact steady answer of the same modes ──
    const step = run(() => {
      loadPreset('quadx'); envr.structure = true; envr.spread = 0; recomputeProps(); S.q = [1, 0, 0, 0]; cargo.power = true; const imu = imuOf(), mot = actuators(), rows = []; imu.lowpass = 0; imu.vib = 1;
      for (const c of mot) c.motorPhysics = { ...c.motorPhysics, imbalance: c === mot[0] ? 1.27 : 0, ripple: 0, rough: 0, propHeight: 30, blades: 2 };
      for (const hz of [100, 210, 440, 505, 800, 1200]) {
        const Om = 2 * Math.PI * hz; struct = null; designRevision++; S.steps = 0; S.rotors = mot.map(c => ({ c, d: actDir(c), T: 0, R: propR(c), Om: c === mot[0] ? Om : 0, tauM: 0, ae: { T: 0, H: [0, 0, 0] }, tqReact: [0, 0, 0] }));
        for (let i = 0; i < 4000; i++) { S.steps++; structureStep(PDT); } const M = struct.M, K = struct.motors.get(mot[0].id), P = M.sensors.get(imu.id), fit = Array.from({ length: 6 }, () => [0, 0]); let cc = 0, ss = 0, cs = 0;
        for (let i = 0; i < 4000; i++) { S.steps++; structureStep(PDT); const V = structureAt(struct, P, new Float64Array(6)), c = Math.cos(K.ph), s = Math.sin(K.ph); cc += c * c; ss += s * s; cs += c * s; for (let j = 0; j < 6; j++) { fit[j][0] += V[j] * c; fit[j][1] += V[j] * s; } }
        const det = cc * ss - cs * cs, amp = fit.map(([a, b]) => Math.hypot((a * ss - b * cs) / det, (b * cc - a * cs) / det)), F = 1.27e-6 * Om * Om, re = Array(6).fill(0), im = Array(6).fill(0);
        for (let q = 0; q < M.n; q++) {
          const B = K.B.slice(q * 6, q * 6 + 6), A = M.co[q * 10 + 9] - Om * Om, D = M.co[q * 10 + 8] * Om, den = A * A + D * D, fc = F * (B[0] + 0.03 * B[4]), fs = F * K.way * (B[1] - 0.03 * B[3]), xr = (fc * A - fs * D) / den, xi = (-fs * A - fc * D) / den;
          for (let j = 0; j < 3; j++) { re[j] -= Om * xi * P[q * 6 + 3 + j]; im[j] += Om * xr * P[q * 6 + 3 + j]; re[3 + j] -= Om * Om * xr * P[q * 6 + j]; im[3 + j] -= Om * Om * xi * P[q * 6 + j]; }
        }
        const want = re.map((r, j) => Math.hypot(r, im[j])), top = j => Math.max(...want.slice(j < 3 ? 0 : 3, j < 3 ? 3 : 6)); rows.push([hz, Math.max(...amp.map((a, j) => (want[j] > 1e-3 * top(j) ? Math.abs(a / want[j] - 1) : 0)))]);
      }
      return rows;
    });
    for (const [hz, off] of step) assert(off < (hz <= 505 ? 0.002 : 0.015), `at ${hz} Hz the stepping is ${pc(off)} off`);
    console.log(`The sums: a beam by itself within ${pc(Math.max(...long.want.map((w, i) => Math.abs(long.got[i] / w - 1))))} of Euler's, arms with motors within ${pc(worst)} of the textbook, the drone in the air within ${pc(Math.abs(air[0] / air[1] - 1))}, the stepping within ${pc(Math.max(...step.filter(s => s[0] <= 505).map(s => s[1])))} to 505 Hz.`);
  }

  if (!part || part === 2) {
    // ── the IMU's spectrum against the formula ──
    const said = []; let worst = 0;
    const look = (L, section, type) => { const [want, got] = run((L, s, t) => { const f = boom(L, s, t), B = held(9); return [f, [humps(B.acc[2])[0]?.hz, humps(B.acc[1])[0]?.hz]]; }, L, section, type); return { want, got }; }, fold = hz => (hz > 500 ? 1000 - hz : hz);
    const put = (L, section, type) => { const r = look(L, section, type); r.want.forEach((w, i) => { const at = fold(w), off = Math.abs(r.got[i] - at) / w; assert(off < 0.015, `${type} boom, ${L} m, ${i ? 'sideways' : 'up and down'}: its spectrum peaks at ${r.got[i]} Hz, the formula says ${w}${w > 500 ? ', folded to ' + at : ''}`); worst = Math.max(worst, off); }); said.push(`${type} ${r.want.map((w, i) => `${w.toFixed(1)} → ${r.got[i].toFixed(1)}`).join(', ')}`); return r.got; };
    const thin = put(0.25, { shape: 'tube', d: 0.012, wall: 0.001 }, 'carbon-tube'), thick = put(0.25, { shape: 'tube', d: 0.016, wall: 0.001 }, 'carbon-tube'), pla = put(0.2, { shape: 'bar', w: 0.02, h: 0.012 }, 'pla'), alu = put(0.2, { shape: 'bar', w: 0.02, h: 0.012 }, 'aluminium');
    assert(thick[0] > 1.4 * thin[0], 'A thicker tube did not move its peak up'); assert(alu[0] > 3 * pla[0], 'A stiffer material did not move its peak up');
    put(0.1, { shape: 'bar', w: 0.02, h: 0.012 }, 'aluminium');   // (sideways it is over half the IMU's rate: folded)
    console.log(`What the IMU samples peaks within ${pc(worst)} of the beam formulas [Hz]: ${said.join('; ')}.`);
    // ── on soft pads: what is slower than they bob comes through, at 1.41 times that as it is, faster ones weaker ──
    const pad = run(() => {
      const spec = pad => { loadPreset('quadx'); const imu = imuOf(); imu.mass = 0.02; imu.pos = [0, 0, 0]; imu.pad = pad; structural(); const P = padOf(imu), all = massProps('truth').m, B = held(9), smooth = a => a.map((_, i) => { let s = 0; for (let k = -3; k <= 3; k++) s += (a[i + k] || 0) ** 2; return Math.sqrt(s); }); return { z: smooth(B.acc[2].size), hz: B.acc[2].hz, bob: P && Math.sqrt(P.k[2] * (1 / imu.mass + 1 / (all - imu.mass))) / (2 * Math.PI) }; };
      const screwed = spec(undefined), out = []; for (const hardness of [20, 35, 50]) { const p = spec({ material: { type: 'silicone', hardness }, side: 0.005, thick: 0.006, count: 4 }), T = p.z.map((v, i) => v / screwed.z[i]), at = f => T.reduce((b, _, i) => (Math.abs(p.hz[i] - f) < Math.abs(p.hz[b] - f) ? i : b), 0); let i = at(p.bob); while (i < T.length - 1 && T[i] > 1) i++; out.push({ hardness, bob: p.bob, rises: T[at(p.bob)], even: p.hz[i], high: T[at(Math.min(480, 3 * p.bob))] }); } return out;
    });
    for (const p of pad) { assert(p.rises > 2, `at ${p.bob.toFixed(0)} Hz its pads do not ring: ×${p.rises.toFixed(2)}`); close(p.even, Math.SQRT2 * p.bob, 0.08, `pads of ${p.hardness} Shore A: where they begin to help`); assert(p.high < 0.45, `well over it they let ×${p.high.toFixed(2)} through`); }
    assert(pad[0].bob < pad[1].bob && pad[1].bob < pad[2].bob, 'Softer pads do not bob slower');
    // ── the motors' own lines: where each turns, where its blades pass, twice that folded down ──
    const lines = run(() => { loadPreset('quadx'); const B = held(5, { turn: 140, apart: 6, quiet: false, rough: 0 }), all = B.gyro[0].size.map((_, i) => Math.hypot(...B.gyro.map(g => g.size[i]))), at = f => all.reduce((b, _, i) => (Math.abs(B.gyro[0].hz[i] - f) < Math.abs(B.gyro[0].hz[b] - f) ? i : b), 0), near = f => { const i = at(f); return Math.max(...all.slice(i - 1, i + 2)); }; return [140, 146, 152, 158, 280, 292, 304, 316, 440, 416].map(f => [f, near(f)]).concat([[200, near(200)]]); });
    const floor = lines.pop()[1]; for (const [f, v] of lines) assert(v > 8 * floor, `no line at ${f} Hz: ${v} over ${floor}`);
    console.log(`Pads that bob at ${pad.map(p => p.bob.toFixed(0)).join(', ')} Hz begin to help at ${pad.map(p => p.even.toFixed(0)).join(', ')} Hz; the motors' lines stand where they turn.`);
  }

  if (!part || part === 3) {
    // ── off: nothing of it runs, and nothing is left of it once it was on ──
    const flight = run(() => {
      globalThis.fly = s => { for (let i = 0; i < s * 20; i++) fleetStep(100); }; globalThis.up = () => { doReset(); running = false; if (!simLaunch()) throw Error('no program to take off with'); };
      globalThis.wayOf = s => { const out = []; for (let i = 0; i < s * 20; i++) { fleetStep(100); out.push(...S.p, ...S.v, ...S.q, ...S.w, ...(S.rotors || []).map(r => r.Om)); } return out; };
      loadPreset('quadx'); envr.structure = false; struct = null; for (const k in extraSpent) extraSpent[k] = 0; up(); const a = wayOf(11), ran = [struct, extraSpent.structure]; envr.structure = true; up(); fly(1); const on = !!struct?.M; envr.structure = false; up(); const b = wayOf(11); return { same: a.length === b.length && a.every((v, i) => Object.is(v, b[i])), n: a.length, ran, on, z: S.p[2] };
    });
    assert.deepEqual(flight.ran, [null, 0], 'Switched off it ran'); assert(flight.on); assert(flight.same, 'Once on and off again, the flight is another one'); assert(flight.z > 0.5, 'It did not take off');
    // ── on: it flies, and its own program records the motors where they turned; the marks over the spectrum say so ──
    const rec = run(() => {
      envr.structure = true; loadPreset('quadx'); armsSet({ shape: 'bar', w: 0.012, h: 0.012, material: { type: 'petg' } }); structural(); up(); fly(11); TUNE_UI.rec = TUNE_UI.spec = null; runtimeKnob('recordGyro', 1); fly(2.4);
      const p = GyroSpectrum.peak(TUNE_UI.spec), M = TUNE_UI.rec.marks, turning = [...struct.motors.values()].map(K => K.Om / (2 * Math.PI)); return { z: S.p[2], crashed: S.crashed, p, motors: M.filter(m => m.name === 'motors').map(m => m.hz), names: [...new Set(M.map(m => m.name))], turning, brackets: GyroSpectrum.brackets(M, 1000).map(b => [b.name, b.from, b.to, b.folded]), spent: extraSpent.structure };
    });
    assert(!rec.crashed && rec.z > 0.5, 'With it on it does not fly'); assert(rec.spent > 0, 'It does not say what it takes'); assert(rec.p && rec.p.size > 3, 'Soft arms do not shake the gyro'); assert.deepEqual(rec.names, ['motors', 'blades', 'arms']);
    assert(rec.motors.some(hz => Math.abs(hz - rec.p.hz) < 4), `the gyro shakes at ${rec.p.hz} Hz, the motors turned at ${rec.motors.map(v => v.toFixed(1))}`); rec.motors.forEach((hz, i) => close(hz, rec.turning[i], 0.06, 'a motor\'s mark'));
    for (const [name, a, b, folded] of rec.brackets) assert(a <= b && b <= 500 && (!folded || name !== 'motors'), 'a bracket off the picture');
    console.log(`In flight: off, the same over ${flight.n} numbers; on, the gyro shakes at ${rec.p.hz} Hz with motors at ${rec.motors.map(v => v.toFixed(0)).join(', ')} Hz.`);
  }

  if (!part || part === 4) {
    const flown = run(() => { const out = {}; for (const key of ['hex', 'tri', 'toy1s', 'wingquad', 'tiltquad']) { envr.structure = true; loadPreset(key); doReset(); running = false; if (!simLaunch()) throw Error('no program to take off with'); for (let i = 0; i < 240; i++) fleetStep(100); let n = 0; for (const c of struct.chips.values()) n = Math.max(n, ...c.out.gyro.map(Math.abs)); out[key] = [S.crashed, S.p[2], struct.M.kept.length, n]; } envr.structure = false; return out; });
    for (const [key, [crashed, z, modes, gyro]] of Object.entries(flown)) assert(!crashed && z > 0.4 && modes > 6 && gyro < 3, `${key} with it on: ${crashed || ''} z ${z}, ${modes} modes, gyro ${gyro}`);
    console.log(`With it on ${Object.entries(flown).map(([k, f]) => `${k} (${f[2] - 6} modes)`).join(', ')} fly.`);
  }
  process.exit(0);
})().catch(e => { console.error(e); process.exit(1); });
