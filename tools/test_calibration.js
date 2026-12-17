#!/usr/bin/env node
'use strict';
// One calibration everywhere (js/calibration.js): the IMU's mount as the flight program's level, read back the same,
// and flown: the flight program on a drone whose board sits upside down and turned flies as the one with it level.
// Then the motors: outputs found by spinning them, put right by their pins; the directions; what is refused.
const assert = require('assert'), fs = require('fs'), vm = require('vm'), path = require('path');
const { flightBench, onFeet } = require('./flight_pi_bench.js');
const ctx = vm.createContext({ console, Math, Number, Array, Object, JSON, Error, Set });
for (const f of ['math.js', 'calibration.js']) vm.runInContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), ctx, { filename: f });
const { Calibration: K, eulerR } = vm.runInContext('({ Calibration, eulerR })', ctx);
const plain = x => JSON.parse(JSON.stringify(x));

// the mount → the program's constants → the mount
for (const e of [[0, 0, 0], [178, -4, 93], [-102, -60, 30]]) {
  const M = eulerR(...e), back = K.programMount(K.withConstants('{"levelZ":[0,0,0],"levelX":[0,0,0],"idle":0.2}', K.levelValues(M)));
  assert(K.between(M, back) < 0.02, `${e}: ${K.between(M, back)}°`);
}
{ const M = eulerR(180, 0, 0), t = '{"levelZ":[0,0,0],"levelX":[0,0,0],"idle":0.2}', n = K.withConstants(t, K.levelValues(M));
  assert.strictEqual(JSON.parse(n).idle, 0.2, 'the rest stays');
  assert.strictEqual(K.withConstants(n, K.levelValues(M)), n, 'nothing to change: the same text');
  assert.strictEqual(K.withConstants('{"idle":0.2}', K.levelValues(M)), null, 'a program that doesn\'t level itself is left alone');
  assert.strictEqual(K.withConstants('not json', K.levelValues(M)), null);
  const b = JSON.parse(K.withBenchMount('{"m":0.3,"imu":[1,0,0,0,1,0,0,0,1]}', eulerR(0, 0, 90)));
  assert.strictEqual(b.m, 0.3); assert.deepStrictEqual(b.imu, plain(K.transpose(eulerR(0, 0, 90))).map(x => Math.round(x) || 0));
  assert.strictEqual(K.withBenchMount('nonsense', M), 'nonsense'); }

// read from anything else: none; which way up the design has it
for (const c of [null, '', '{}', 'nonsense', '{"levelZ":[0,0,0],"levelX":[0,0,0]}', '{"levelZ":[0,0,1],"levelX":[0,0,1]}']) assert.strictEqual(K.programMount(c), null);
const near = (a, b) => assert(Math.abs(a - b) < 1e-3, `${a} vs ${b}`);
near(K.tilt(eulerR(180, 0, 0), [0, 0, -9.8]), 0); near(K.tilt(eulerR(0, 0, 0), [0, 0, -9.8]), 180); assert.strictEqual(K.tilt(eulerR(0, 0, 0), [0, 0, 0]), null);

// flown: take-off and a hold, the same however the board sits
const fly = (e, calibrated = true) => {
  const M = plain(eulerR(...e)), F = flightBench({ constants: calibrated ? plain(K.levelValues(M)) : {}, bench: { imu: plain(K.transpose(M)) } });
  F.run(0.5); F.set({ arm: 1 }); F.run(5.5); F.set({ fly: 1 }); F.run(10);
  return { phase: F.phase(), p: plain(Array.from(F.B.drone.p)), lean: F.lean() };
};
const level = fly([0, 0, 0]), over = fly([178, -4, 93]);
assert(level.phase === 5 && Math.abs(level.p[2] - 0.8) < 0.05, `level: ${JSON.stringify(level)}`);
assert(over.phase === 5 && Math.hypot(...over.p.map((x, i) => x - level.p[i])) < 0.1 && over.lean < 3, `upside down and turned: ${JSON.stringify(over)}`);
assert(fly([178, -4, 93], false).phase !== 5, 'the same drone with the old level doesn\'t fly');

// Set as leveled: the level is the body's, set standing on something flat; the front stays. Then off a slope: the program
// knows how far it leans, so it levels itself as it lifts off and stays where it is. The board sits 5° off its old level.
const V = (M, v) => [0, 3, 6].map(i => M[i] * v[0] + M[i + 1] * v[1] + M[i + 2] * v[2]);
{ const off = plain(eulerR(4, -3, 0)), old = plain(eulerR(0, 0, 0)), flat = V(plain(K.transpose(off)), [0, 0, 9.81]), M = plain(K.leveled(old, flat));
  assert(K.between(M, off) < 0.3, `set level on the flat: the board as it sits, ${K.between(M, off)}°`); assert(K.tilt(M, flat) < 1e-3 && Math.abs(K.tilt(old, flat) - 5) < 0.01);
  const turned = plain(eulerR(178, -4, 93)), again = plain(K.leveled(turned, V(plain(K.transpose(turned)), [0.5, -0.3, 9.7])));
  assert(Math.abs(K.between(turned, again) - 3.4) < 0.1, 'a board upside down and turned: only tilted'); assert.strictEqual(K.leveled(old, [9.81, 0, 0]), null, 'on its side: not a level');
  const lift = (M, ramp) => { const F = onFeet({ ramp, constants: plain(K.levelValues(M)), bench: { imu: plain(K.transpose(off)) } }), d = F.B.drone; let far = 0, tip = 0, off0 = 0;
    F.run(0.5); F.set({ arm: 1, liftHeight: 0.8 }); F.run(5.5); const p0 = [d.p[0], d.p[1]]; F.set({ fly: 1 });
    F.run(6, () => { if (d.load === 0 && d.p[2] > 0.1) off0 = 1; if (off0) { far = Math.max(far, Math.hypot(d.p[0] - p0[0], d.p[1] - p0[1])); } }); for (let i = 0; i < 1000; i++) { F.run(0.001); tip = Math.max(tip, F.lean()); }
    return { phase: F.phase(), far, tip }; };
  for (const ramp of [[0, 0], [10, 0], [-10, 0], [8, 8]]) { const n = lift(M, ramp), o = lift(old, ramp), best = lift(off, ramp); console.log(`  slope ${ramp}: leveled, it moves ${n.far.toFixed(2)} m and leans ${n.tip.toFixed(1)}°; calibrated perfectly ${best.far.toFixed(2)} m; with the old level ${o.far.toFixed(2)} m`);
    assert(n.phase === 5 && n.tip < 1.5 && Math.abs(n.far - best.far) < 0.05, `off a slope ${ramp}: ${JSON.stringify(n)}`); } }

// the motors, in output order: front left, rear left, rear right, front right
const quad = [[1, 1, true], [-1, 1, false], [-1, -1, true], [1, -1, false]].map(([x, y, cw], i) => ({ x: x * 0.08, y: y * 0.08, cw, pin: 25 + i }));
const picks = (spots, cw) => Object.fromEntries(spots.map((spot, k) => [k, { spot, cw: cw[k] }]));
let r = K.motors(quad, picks([0, 1, 2, 3], [true, false, true, false]));
assert(!r.why && !r.warn && !r.moved && !r.spins && r.yawSign === 1);
// the front moved by a quarter turn: output 0 (pin 25) now spins at the rear left, and so on round
r = K.motors(quad, picks([1, 2, 3, 0], [true, false, true, false]));
assert.deepStrictEqual(plain(r.pins), [28, 25, 26, 27]); assert.deepStrictEqual(plain(r.cw), [false, true, false, true]);
assert(r.moved === 4 && r.spins === 4 && r.yawSign === -1);
{ // spun again with those pins, every output is at home
  const now = quad.map((m, i) => ({ ...m, pin: r.pins[i], cw: r.cw[i] })), at = { 25: 1, 26: 2, 27: 3, 28: 0 };
  const again = K.motors(now, picks(now.map(m => at[m.pin]), now.map((m, k) => now[at[m.pin]].cw)));
  assert(!again.moved && !again.spins); }
assert.match(K.motors(quad, picks([0, 1], [true, false])).why, /Output 3 of 4/);
assert.match(K.motors(quad, { ...picks([0, 1, 2, 3], [true, false, true, false]), 1: { spot: 1 } }).why, /Output 2/);
assert.match(K.motors(quad, picks([0, 1, 1, 3], [true, false, true, false])).why, /same place/);
r = K.motors(quad, picks([0, 1, 2, 3], [true, true, true, false])); assert(/diagonally/.test(r.warn) && r.yawSign === undefined);
assert.deepStrictEqual(quad.map(K.place), ['front left', 'rear left', 'rear right', 'front right']);
assert.strictEqual(K.place({ x: 0.1, y: 0 }), 'front'); assert.strictEqual(K.quad([{ x: 1, y: 0 }, { x: -1, y: 0 }, { x: 0, y: 1 }, { x: 0, y: -1 }]), null);
console.log('calibration: all checks passed');
