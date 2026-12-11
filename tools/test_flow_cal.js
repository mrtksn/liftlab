#!/usr/bin/env node
'use strict';
// The optical flow's calibration (js/flow-cal.js): dfb_pi's numbers read, what's asked for next, when it's done, what
// is kept, and the readings put right by it. (The fit itself: runner/pi/test_flow_in.c.)
const assert = require('assert'), fs = require('fs'), vm = require('vm'), path = require('path');
const ctx = vm.createContext({ console, Math, Number, Array, Object, JSON, Error });
for (const f of ['math.js', 'defaults-data.js', 'flow-cal.js']) vm.runInContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), ctx, { filename: f });
const { C, eulerR } = vm.runInContext('({ C: FlowCal, eulerR })', ctx);
const near = (a, b, e = 1e-6) => assert(Math.abs(a - b) < e, `${a} vs ${b}`);

// a line as test_flow_in.c prints it
const d = C.parse('flowcal data: 1 339 0.856 0.640 0.999 90.05 0.001 12 1.0010 0 1 0.00 0.80');
assert(d && d.on && d.mounted && d.n === 339 && !d.mirror); near(d.turn, 90.05); near(d.scale, 1.001); near(d.quality, 0.8);
for (const s of ['flowcal: collecting', 'flowcal data: 1 2 3', '', null, 'esp32: flowcal data']) assert.strictEqual(C.parse(s), null);
// before any fit, and before any camera
assert.strictEqual(C.parse('flowcal data: 1 0 0.000 0.000 -1.000 0.00 0.000 0 0.0000 0 1 -1.00 0.00').age, -1);

const at = o => ({ ...d, ...o }), five = o => Array(5).fill(at(o));
assert.match(C.judge([at({ age: -1 })]).say, /hears nothing/);
assert.match(C.judge([at({ age: 3 })]).say, /stopped/);
assert.match(C.judge([at({ quality: 0.1 })]).say, /more light/);
assert.match(C.judge([at({ ry: 0.05 })]).say, /nose up and down/);
assert.match(C.judge([at({ rx: 0.05 })]).say, /side to side/);
assert.match(C.judge([at({ n: 150, rx: 1, ry: 1 })]).say, /Keep tilting/);
assert.match(C.judge(five({ r2: 0.5 })).say, /without carrying/);
assert.match(C.judge(five({ skew: 0.5 })).say, /don't agree/);
assert(!C.judge([at({})]).done, 'one poll is not steady');
assert(!C.judge([at({ turn: 85 }), ...Array(4).fill(at({}))]).done, 'the angle still moving');
assert(C.judge(five({})).done);
assert(C.judge([at({ turn: 179.8 }), at({ turn: -179.9 }), at({ turn: 179.9 }), at({ turn: -179.8 }), at({ turn: 180 })]).done, 'steady across ±180');

let r = C.result(d); assert.strictEqual(r.turn, 90); assert(!r.scaleChanged && r.scale === 1 && !r.mirror);
assert.strictEqual(C.result(at({ turn: -179.9 })).turn, 180);
assert(Object.is(C.result(at({ turn: -0.2 })).turn, 0), 'no −0');
assert(!C.result(at({ scale: 1.15 })).scaleChanged, "a hand's sway: the scale stays");
r = C.result(at({ scale: 1.6, mirror: true })); assert(r.scaleChanged && r.mirror); near(r.scale, 1.6);
r = C.result(at({ scale: 1.7 }), 1.6); assert(!r.scaleChanged); near(r.scale, 1.6);          // (measured again: the one it has)
assert.strictEqual(C.result(at({ scale: 0 })).scale, 1);

// the readings put right: any sensor, turned, mirrored, to its own scale, gives the drone's rates (as test_flow_in.c makes them)
for (const turn of [0, 90, 180, -45]) for (const mirror of [false, true]) for (const scale of [1, 0.7, 2.5]) {
  const R = C.matrix(eulerR(0, 0, turn), scale, mirror), p = turn * Math.PI / 180, w = [0.6, -0.4];
  const cx = Math.cos(p) * w[0] + Math.sin(p) * w[1], cy = -Math.sin(p) * w[0] + Math.cos(p) * w[1], f = [scale * cy * (mirror ? -1 : 1), -scale * cx];
  near(R[0] * f[0] + R[1] * f[1], w[1]); near(R[3] * f[0] + R[4] * f[1], -w[0]); near(R[8], 1);   // (flow from turning: the rate about y, minus the rate about x)
}
const M = eulerR(178, -4, 93);
// what the Pi is sent reads back as the matrix, within its limits (dfb_pi takes lines well over this)
const line = C.startLine(M); assert(line.length < 120, line); assert(!/-0\.00000/.test(C.startLine(eulerR(180, 0, 0))));
line.split(' ').slice(2).map(Number).forEach((x, i) => near(x, M[i], 1e-5));
console.log('flow calibration: all checks passed');
