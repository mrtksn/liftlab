// The starter program a design ships with (js/rt-program.js rtStarterFor; software.js designStarter): for a quad X,
// a hexacopter, a tricopter (a servo), a brushed quad and a helicopter it compiles within the ESP32 runtime's limits,
// sends every motor its stop output until it's armed (the switch on with the throttle down), then the throttle, and
// its sticks move the motors the way the design turns: roll right lifts the left side, pitch forward the rear, yaw
// right the props turning counter-clockwise. Its panel's sliders carry the pilot's sticks.
//   node tools/test_starter_program.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });

let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const cosd = a => Math.cos(a * Math.PI / 180), sind = a => Math.sin(a * Math.PI / 180), UP = [0, 0, 1];
const esc = (name, x, y, spin, o = {}) => ({ kind: 'esc', name, pos: [x, y, 0.02], dir: UP, spin, lo: 1000, hi: 2000, ...o });
const ring = (n, r, o) => Array.from({ length: n }, (_, i) => { const a = n === 4 ? 45 + 90 * i : 360 / n * i; return esc('M' + (i + 1), r * cosd(a), r * sind(a), i % 2 ? -1 : 1, o); });

const designs = {
  'quad X': ring(4, 0.2),
  hexacopter: ring(6, 0.25),
  tricopter: [esc('Left', 0.11, 0.19, 1), esc('Right', 0.11, -0.19, -1), esc('Tail', -0.22, 0, 1), { kind: 'servo', name: 'Tail servo', center: 1500 }],
  'brushed quad': ring(4, 0.06, { kind: 'brushed', stop: 0, lo: 0, hi: 0.9 }),
  'toy quad (a stop pulse)': ring(4, 0.12, { stop: 550, lo: 1070, hi: 1940 }),
  helicopter: [esc('Main rotor', 0, 0, 1), { kind: 'esc', name: 'Tail rotor', pos: [-0.48, 0, 0.04], dir: [0, -1, 0], spin: 1, lo: 1000, hi: 2000 },
    { kind: 'servo', name: 'Head pitch', center: 1500 }, { kind: 'servo', name: 'Head roll', center: 1500 }],
};

CHECK(rtStarterFor([{ kind: 'servo', name: 'S', center: 1500 }]) === null, 'no propeller: no flying starter');
// A robot with no propeller (rtStarterMoves): a slider for each joint, in its own unit, straight to its output
{
  const servo = (name, range, zero = 1500, per = 11.111) => ({ name, unit: '°', lo: -range, hi: range, step: 1, zero, per });
  const arm = [servo('Shoulder', 60), servo('Elbow', 90, 1480, 10), servo('Elbow', 45), servo('st', 20), servo('3 fingers', 20)], proj = rtStarterMoves(arm), C = rtCompile(proj);
  CHECK(!C.errors.length, `an arm: it compiles ${JSON.stringify(C.errors)}`);
  CHECK(JSON.stringify(C.panel.knobs.map(k => k.name)) === '["shoulder","elbow","elbow2","motor4","motor5"]', 'an arm: a slider named after each joint, twice the same name told apart, no reserved word: ' + C.panel.knobs.map(k => k.name));
  CHECK(C.panel.knobs[1].min === -90 && C.panel.knobs[1].max === 90, 'an arm: a slider goes as far as its joint');
  const im = rtImage(C); CHECK(rtTooBig(C, im, RT_SIZE_OLD) === '', `an arm: within every ESP32's runtime (${im.bytes} bytes)`);
  const R = new BenchRun(C, proj.files), S = new Array(64).fill(0), o = R.run(S, [30, -45, 0, 0, 0], 0.001).out;
  CHECK(Math.abs(o[0] - (1500 + 30 * 11.111)) < 0.01 && Math.abs(o[1] - (1480 - 450)) < 0.01 && o[2] === 1500, `an arm: each slider's pulse to its own servo: ${o.slice(0, 3)}`);
  CHECK(rtStarterUntouched(proj) && rtStarterUntouched({ ...proj, constants: JSON.stringify(JSON.parse(proj.constants)) }), 'LiftLab knows its starter again, however its text is laid out');
  CHECK(!rtStarterUntouched({ ...proj, files: { ...proj.files, tick: proj.files.tick + ' ' } }) && !rtStarterUntouched(rtEditValues(proj, { knobs: { shoulder: 10 } })) && !rtStarterUntouched(rtEditValues(proj, { constants: { zero: [1, 2, 3, 4, 5] } })),
    'edited (its code, a slider\'s start, a constant): it is the person\'s own');
  const linked = rtFromDesign(proj, { 'out.zero': [1510, 1480, 1500, 1500, 1500], 'out.unit': [9, 10, 11.111, 11.111, 11.111] });
  CHECK(JSON.parse(linked.constants).zero[0] === 1510 && JSON.parse(linked.constants).unit[0] === 9, 'a servo\'s middle and scale stay the design\'s');
  CHECK(rtStarterMoves([]) === null, 'no motor at all: no starter');
  // Motors that say where they are: the starter shows it, an angle in degrees, a speed in rpm; none that doesn't answer
  const says = [{ name: 'Knee', unit: '°', lo: -180, hi: 180, step: 1, zero: 0, per: Math.PI / 180, dev: 'knee', turns: 'range' }, { name: 'Wheel', unit: '%', lo: -100, hi: 100, step: 1, zero: 0, per: 0.01, dev: 'wheel', turns: 'free' }, servo('Grip', 45)];
  const devices = [{ name: 'knee', outputs: [['angle', 1], ['speed', 1], ['torque', 1]] }, { name: 'wheel', outputs: [['angle', 1], ['speed', 1]] }], mp = rtStarterMoves(says), M = rtCompile(mp, { devices });
  CHECK(!M.errors.length, `motors that answer: it compiles ${JSON.stringify(M.errors)}`);
  CHECK(JSON.stringify(M.panel.show) === '["kneeDeg","wheelRpm"]' && JSON.parse(mp.constants).unit[0] === 0.0174533, 'what they say is shown, and a degree keeps its digits: ' + mp.constants.replace(/\s+/g, ' '));
  const MR = new BenchRun(M, mp.files), S2 = new Array(64).fill(0); let r = MR.run(S2, [90, -50, 0], 0.001);
  CHECK(Math.abs(r.out[0] - Math.PI / 2) < 1e-4 && Math.abs(r.out[1] + 0.5) < 1e-6 && r.out[2] === 1500, `each in its wire's unit: ${r.out}`);
}
for (const [what, outs] of Object.entries(designs)) {
  const proj = rtStarterFor(outs), C = rtCompile(proj);
  CHECK(!C.errors.length, `${what}: it compiles ${JSON.stringify(C.errors)}`);
  if (C.errors.length) continue;
  const im = rtImage(C);
  CHECK(rtTooBig(C, im, RT_SIZE_OLD) === '', `${what}: within every ESP32's runtime, the smallest size too (${im.bytes} bytes)`);
  CHECK(['throttle', 'roll', 'pitch', 'yaw'].every(n => C.panel.knobs.find(k => k.name === n).stick === n), `${what}: its sliders are the pilot's sticks`);
  const R = new BenchRun(C, proj.files), S = new Array(64).fill(0);
  const names = C.panel.knobs.map(k => k.name);
  const run = k => { const r = R.run(S, names.map(n => k[n] ?? 0), 0.001); if (r.error) throw Error(r.error); return r.out; };
  const ms = outs.filter(o => o.kind !== 'servo'), lo = ms.map(m => m.stop ?? m.lo), frac = (o, i) => (o[i] - ms[i].lo) / (ms[i].hi - ms[i].lo);
  let o = run({ arm: 1, throttle: 0.5 });
  CHECK(o.length === outs.length && ms.every((m, i) => o[i] === lo[i]), `${what}: not armed (the switch was on at the start): every motor at its stop output`);
  run({ arm: 0 }); o = run({ arm: 1, throttle: 0 });
  CHECK(ms.every((m, i) => o[i] === lo[i]), `${what}: armed at zero throttle: still stopped`);
  o = run({ arm: 1, throttle: 0.5 });
  CHECK(ms.every((m, i) => Math.abs(frac(o, i) - 0.5 * Math.max(0, m.dir[2])) < 1e-3), `${what}: the throttle to every motor that lifts`);
  CHECK(outs.every((x, i) => x.kind !== 'servo' || o[i] === x.center), `${what}: the servos held straight`);
  const base = o.slice(), d = k => { const v = run({ arm: 1, throttle: 0.5, ...k }); return ms.map((m, i) => frac(v, i) - frac(base, i)); };
  if (what === 'helicopter') {
    const y = d({ yaw: -1 });
    CHECK(y[1] > 0 && Math.abs(y[0]) < 0.05, 'helicopter: yaw left speeds the tail rotor (it pushes the nose left)');
  } else {
    const r = d({ roll: 1 }), p = d({ pitch: 1 }), y = d({ yaw: 1 });
    CHECK(ms.every((m, i) => Math.sign(r[i]) === Math.sign(m.pos[1]) || Math.abs(m.pos[1]) < 1e-6), `${what}: roll right lifts the left side`);
    CHECK(ms.every((m, i) => Math.abs(m.pos[0] - ms.reduce((a, q) => a + q.pos[0], 0) / ms.length) < 1e-6 || Math.sign(p[i]) === -Math.sign(m.pos[0] - ms.reduce((a, q) => a + q.pos[0], 0) / ms.length)), `${what}: pitch forward lifts the rear`);
    CHECK(ms.every((m, i) => Math.sign(y[i]) === m.spin), `${what}: yaw right speeds the props turning counter-clockwise`);
    CHECK(Math.max(...r.map(Math.abs)) <= RT_STARTER_STICK + 1e-6, `${what}: a full stick moves a motor ${RT_STARTER_STICK} of its range`);
  }
  const n = ms.length;
  o = run({ arm: 1, throttle: 0.5, testMotor: 1, testThrottle: 0.3 });
  CHECK(o.every((v, i) => v === base[i]), `${what}: armed, the motor test does nothing`);
  run({ arm: 0 });
  o = run({ arm: 0, testMotor: 1, testThrottle: 0.3 });
  CHECK(Math.abs(frac(o, 0) - 0.3) < 1e-3 && ms.every((m, i) => !i || o[i] === lo[i]), `${what}: disarmed, the motor test spins motor 1 alone`);
  o = run({ arm: 0, testMotor: n + 1, testThrottle: 0.2 });
  CHECK(ms.every((m, i) => Math.abs(frac(o, i) - 0.2) < 1e-3), `${what}: and all ${n} of them`);
  CHECK(C.panel.knobs.find(k => k.name === 'testMotor').test === 'motor' && C.panel.knobs.find(k => k.name === 'testThrottle').test === 'throttle', `${what}: its motor test knobs are marked for LiftLab`);
  run({ arm: 0, throttle: 0.5 }); o = run({ arm: 0, throttle: 0.5 });
  CHECK(ms.every((m, i) => o[i] === lo[i]), `${what}: the switch off stops it`);
}
let bad = null; try { rtPanel({ knobs: [{ name: 'a', kind: 'switch', stick: 'roll' }] }); } catch (e) { bad = e.message; }
CHECK(bad && /stick/.test(bad), 'a stick on a switch is refused');
console.log(fails ? `${fails} FAILED` : 'Starter program tests passed');
process.exit(fails ? 1 : 0);
