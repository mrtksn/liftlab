'use strict';
// The flight program's mixer, worked out from a design (rtMixer), and what a program that has flown gives the design
// (rtToDesign): a calibrated drone keeps turning the way it flew.
const fs = require('fs'), vm = require('vm'), path = require('path');
require('./lib.js');
vm.runInThisContext(fs.readFileSync(path.join(__dirname, '../js/rt-program.js'), 'utf8') + ';Object.assign(globalThis,{rtMixer,rtToDesign,rtFromDesign,rtConsts});');
let bad = 0; const CHECK = (ok, what) => { if (!ok) bad++; console.log((ok ? 'ok   ' : 'FAIL ') + what); };
const same = (a, b) => JSON.stringify(a) === JSON.stringify(b);
// motors at [x, y], turning spin (+1: counterclockwise): lift, then the torques about x, y, z at full
const motor = (x, y, spin, T = 1) => ({ f: [T, y * T, -x * T, -spin * 0.016 * T], bend: 0.7 });
const quad = s => [motor(0.1, 0.1, s), motor(-0.1, 0.1, -s), motor(-0.1, -0.1, s), motor(0.1, -0.1, -s)];
const I = [0.0005, 0.0005];
const m = rtMixer(quad(1), 1.8, I), X = { roll: [1, 1, -1, -1], pitch: [-1, 1, 1, -1], yaw: [1, -1, 1, -1] };
CHECK(same(m['mix.lift'], [1, 1, 1, 1]) && same(m['mix.roll'], X.roll) && same(m['mix.pitch'], X.pitch) && same(m['mix.yaw'], X.yaw.map(x => -x)), 'four equal motors in an X: each a full share; a counterclockwise motor turns it right');
const six = [0, 1, 2, 3, 4, 5].map(i => motor(Math.cos(i * Math.PI / 3), Math.sin(i * Math.PI / 3), i % 2 ? -1 : 1)), h = rtMixer(six, 3, [0.001, 0.001]);
const sum = (o, mix, k) => o.reduce((s, x, i) => s + x.f[k] * mix[i], 0);
CHECK([1, 2, 3].every(k => Math.abs(sum(six, h['mix.lift'], k)) < 0.02) && Math.abs(sum(six, h['mix.roll'], 2)) < 0.05 && sum(six, h['mix.roll'], 1) > 1, 'six motors: the lift turns nothing, a roll only rolls');
CHECK(rtMixer([motor(0.1, 0, 1), motor(-0.1, 0, -1)], 1, I) === null, 'two fixed motors cannot steer: no mixer');
const D = JSON.parse(fs.readFileSync(path.join(__dirname, '../defaults/programs/flight-pi.json'), 'utf8'));
for (const sign of [1, -1]) {
  const old = JSON.parse(JSON.stringify(D)), C = JSON.parse(old.constants), P = JSON.parse(old.panel);
  for (const k in C) if (/^mix/.test(k)) { delete C[k]; delete P.design[k]; }
  Object.assign(C, { yawSign: sign, levelZ: [0, 0, 1], levelX: [1, 0, 0] }); old.constants = JSON.stringify(C); old.panel = JSON.stringify(P);
  const t = rtToDesign(D, old, m), want = X.yaw.map(x => x * sign);
  CHECK(same(t['mix.yaw'] || m['mix.yaw'], want), `a calibrated program with yawSign ${sign}: the design's motors turn the way it flew`);
  C.levelZ = [0, 0, 0]; old.constants = JSON.stringify(C);
  CHECK(!rtToDesign(D, old, m)['mix.yaw'], '  never calibrated: the design says');
}
const big = rtFromDesign(D, rtMixer(six, 3, [0.001, 0.001])), K = JSON.parse(big.panel).knobs.find(k => k.test === 'motor');
CHECK(rtConsts(big).mixRoll.length === 6 && K.max === 7, 'the program takes six outputs, and its motor test reaches them all');
console.log(bad ? bad + ' FAILED' : 'all ok'); process.exit(bad ? 1 : 0);
