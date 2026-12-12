#!/usr/bin/env node
'use strict';
// The compass's calibration (js/compass-cal.js): one turn flat on a table, by hand (unsteady, back a little, on), of a
// drone whose compass sits tilted against the design's mount, with the drone's own field (hard iron), a squashed
// circle (soft iron) and noise, the ESP32 giving its readings at 10 Hz through the design's settings. What it finds
// puts the readings right: a round circle about the vertical, headings that follow the gyro. And what it refuses.
const assert = require('assert'), fs = require('fs'), vm = require('vm'), path = require('path');
const ctx = vm.createContext({ console, Math, Number, Array, Object, JSON, Error, require });
for (const f of ['math.js', 'defaults-data.js', 'compass-cal.js']) vm.runInContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), ctx, { filename: f });
const { C, eulerR, m3v, m3m, m3T, axisAngleR } = vm.runInContext('({ C: CompassCal, eulerR, m3v, m3m, m3T, axisAngleR })', ctx);
let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
let seed = 7; const rnd = () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
const gauss = () => Math.sqrt(-2 * Math.log(rnd() + 1e-12)) * Math.cos(2 * Math.PI * rnd());
const D = 180 / Math.PI, wrap = a => Math.atan2(Math.sin(a), Math.cos(a));

// A drone: true: the compass's real mount (its chip → the drone), design: the one the ESP32 has; hard [µT, chip],
// soft (chip axes' gains), table: the table's tilt [°], earth: the field [µT, the room's: z up]. Turned by turn(t)
// [rad, + left] for secs; the IMU straight (chip = drone), its gyro with a little noise and an offset.
function spin({ trueMount = eulerR(6, -5, 0), design = eulerR(0, 0, 0), hard = [8, -5, 3], soft = [1.06, 0.95, 1], table = 2, earth = [19, 2, -44],
  turn = t => 2 * Math.PI * 1.2 * (t / 14 - 0.15 * Math.sin(t / 2)), secs = 14, noise = +(process.env.NOISE ?? 0.25), old = null, near = null } = {}) {
  const R = C.start([1, 0, 0, 0, 1, 0, 0, 0, 1]), tableR = axisAngleR([1, 1, 0], table / D);
  const st = old || { matrix: design, bias: [0, 0, 0], scale: [1, 1, 1] };
  const raws = [], body = []; let mag = null, magT = -1;   // (raws: what the compass would read without its noise, to check against)
  for (let t = 0; t <= secs; t += 0.02) {
    const Rb = m3m(tableR, axisAngleR([0, 0, 1], turn(t)));   // drone → room
    const w = m3v(m3T(Rb), m3v(tableR, [0, 0, (turn(t + 1e-4) - turn(t)) / 1e-4]));
    const Fb = m3v(m3T(Rb), near ? near(t, earth) : earth);
    if (t - magT >= 0.1) {
      magT = t;
      const raw0 = m3v(m3T(trueMount), Fb).map((x, i) => x * soft[i] + hard[i]), raw = raw0.map(x => x + noise * gauss());
      mag = m3v(st.matrix, raw.map((x, i) => (x - st.bias[i]) * st.scale[i])); raws.push(raw0); body.push({ Fb, Rb });
    }
    C.feed(R, { t, gyro: w.map(x => x + 0.002 + 0.01 * gauss()), acc: m3v(m3T(Rb), [0, 0, 9.81]).map(x => x + 0.03 * gauss()), mag });
  }
  return { R, st, raws, body, earth };
}
// The ESP32's readings with new settings, against the truth: how round about the vertical, how far its headings are off
function check(run, set) {
  const s = { matrix: set.matrix, bias: String(set.bias).split(',').map(Number), scale: String(set.scale).split(',').map(Number) };
  const u0 = [0, 0, 1];   // (the drone's up: it turns about it, on the tilted table)
  const ms = run.raws.map(raw => m3v(s.matrix, raw.map((x, i) => (x - s.bias[i]) * s.scale[i])));
  const hz = ms.map(m => { const v = m[0] * u0[0] + m[1] * u0[1] + m[2] * u0[2]; return Math.hypot(m[0] - v * u0[0], m[1] - v * u0[1], m[2] - v * u0[2]); });
  const mean = hz.reduce((a, b) => a + b) / hz.length, round = Math.max(...hz.map(x => Math.abs(x / mean - 1)));
  const e = ms.map((m, i) => { const t = m3v(m3T(run.body[i].Rb), run.earth); return wrap(C.heading(m, u0) - C.heading(t, u0)); });
  const off = Math.atan2(e.reduce((a, x) => a + Math.sin(x), 0), e.reduce((a, x) => a + Math.cos(x), 0));
  return { round, err: Math.max(...e.map(x => Math.abs(wrap(x - off)))) * D };
}

// the turn: covered, then done
{
  const run = spin(), p = C.progress(run.R);
  CHECK(C.done(run.R) && p.covered === 1 && p.turned > 360, `one turn by hand: ${p.readings} readings, ${p.turned.toFixed(0)}° turned, every slice covered`);
  const half = spin({ secs: 5 });
  CHECK(!C.done(half.R) && C.progress(half.R).covered < 0.75 && /not a whole turn/.test(C.solve(half.R, half.st).why), `half a turn: ${(C.progress(half.R).covered * 100).toFixed(0)}% covered, not solved`);
  const r = C.solve(run.R, run.st), before = check(run, run.st), after = check(run, C.settings(r));
  CHECK(!r.why, `solved (${r.why || 'ok'})`);
  CHECK(Math.abs(r.tilt - 7.8) < 1 && /tilted/.test(r.say), `the compass sits ${r.tilt.toFixed(1)}° tilted against the design (6° and 5°: 7.8° together), said`);
  CHECK(before.err > 15 && after.err < 2, `its headings: ${before.err.toFixed(1)}° off at most before, ${after.err.toFixed(1)}° after`);
  CHECK(before.round > 0.3 && after.round < 0.04, `the level field round: ${(before.round * 100).toFixed(0)}% off before, ${(after.round * 100).toFixed(1)}% after`);
  CHECK(r.gains && Math.abs(r.ellipse - 0.11) < 0.04, `the squashed circle (6% and −5% gains) found: ${(r.ellipse * 100).toFixed(0)}%, its gains put right`);
  CHECK(r.after < 1.5 && r.before > 5, `against the gyro: ${r.before.toFixed(1)}° rms before, ${r.after.toFixed(1)}° after`);
  // the matrix is one the ESP32 takes (orthonormal), and again on the drone it finds nothing more
  const M = C.settings(r).matrix, ok = [0, 1, 2].every(i => [0, 1, 2].every(j => Math.abs(M[3 * i] * M[3 * j] + M[3 * i + 1] * M[3 * j + 1] + M[3 * i + 2] * M[3 * j + 2] - (i === j ? 1 : 0)) < 0.01));
  const again = spin({ old: { ...C.settings(r), bias: C.settings(r).bias.split(',').map(Number), scale: C.settings(r).scale.split(',').map(Number) } });
  const r2 = C.solve(again.R, again.st);
  CHECK(ok && !r2.why && r2.tilt < 1 && Math.hypot(...r2.centre) < 1 && r2.ellipse < 0.03, `again with it: ${r2.tilt.toFixed(1)}° tilted, ${Math.hypot(...r2.centre).toFixed(1)} µT off centre, ${(r2.ellipse * 100).toFixed(1)}% squashed`);
}
// turned the other way, on a level table, the compass upside down against the design, its axes not along the drone's
{
  const run = spin({ turn: t => -2 * Math.PI * 1.1 * t / 14, table: 0 }), r = C.solve(run.R, run.st);
  CHECK(!r.why && check(run, C.settings(r)).err < 2, `turned clockwise: ${check(run, C.settings(r)).err.toFixed(1)}° off after`);
  const flip = spin({ trueMount: eulerR(180, 0, 0) }), f = C.solve(flip.R, flip.st);
  CHECK(!f.why && Math.abs(f.tilt - 180) < 2 && check(flip, C.settings(f)).err < 2, `the compass upside down against the design: ${f.tilt.toFixed(0)}° apart, put right (${check(flip, C.settings(f)).err.toFixed(1)}° off after)`);
  const skew = spin({ trueMount: eulerR(6, -5, 30), design: eulerR(0, 0, 30), soft: [1, 1, 1] }), k = C.solve(skew.R, skew.st);
  CHECK(!k.why && !k.gains && check(skew, C.settings(k)).err < 2, `its axes 30° from the drone's: the gains left (${k.gains ? 'changed' : 'kept'}), the offset and tilt put right`);
}
// what it refuses
{
  const steel = spin({ hard: [0, 0, 0], earth: [2, 1, -44] }), s = C.solve(steel.R, steel.st);
  CHECK(/level field is only/.test(s.why || ''), `a level field of 2 µT: "${s.why}"`);
  const moved = spin({ near: (t, e) => t > 7 ? [e[0] + 25, e[1], e[2]] : e }), m = C.solve(moved.R, moved.st);
  CHECK(!!m.why, `a steel tool put down beside it halfway: "${m.why}"`);
}
process.exit(fails ? 1 : 0);
