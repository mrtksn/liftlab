// The position hold on two computers (defaults/programs/position-hold-pi.json) on the bench (js/fc-bench.js): the
// flight controller levels and leans as the knobs leanRoll and leanPitch say; the Pi's program (pi) sets them, holding
// the drone's place on the camera's flow. It compiles within both runtimes' limits, calibrates, hovers, holds its
// heading against a steady twist (the gyro alone, no compass), holds against
// a push, lets go to level when tracking is lost, takes hold up again; and with the Pi's program stopped the drone
// flies level on (the knobs go back to their values).
//   node tools/test_position_hold_pi.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });

let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const D = 180 / Math.PI;

const proj = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'position-hold-pi.json'), 'utf8'));
const C = rtCompile(proj);
CHECK(!C.errors.length, 'it compiles: ' + JSON.stringify(C.errors || []));
if (C.errors.length) process.exit(1);
const im = rtImage(C);
CHECK(C.P.arenaSize <= RT_ARENA_MAX && C.P.code.length <= RT_CODE_MAX && !im.tooBig,
  `within an ESP32-S3's runtime: ${C.P.arenaSize}/${RT_ARENA_MAX} numbers, ${C.P.code.length}/${RT_CODE_MAX} words, ${im.bytes}/${RT_IMG_MAX} bytes`);

CHECK(!!C.pi, 'it has a Pi program');
const pim = rtPiImage(C);
CHECK(!pim.tooBig && pim.tests > 0, `the Pi's image: ${pim.bytes} bytes, self-tested (${pim.tests} tests), ${C.pi.P.code.length} words`);
const sets = C.pi.layout.sets.map(x => x.name);
CHECK(JSON.stringify(sets) === JSON.stringify(['leanRoll', 'leanPitch', 'tuneOn', 'tunePushR', 'tunePushP', 'tuneBand', 'useTuned',
  'rollP', 'rollI', 'rollD', 'pitchP', 'pitchI', 'pitchD', 'yawGoal']) && C.pi.layout.hz === 100,
  `it sets leanRoll and leanPitch, auto-tune's knobs (tools/test_autotune.js) and the heading to hold (tools/test_fly_commands.js), 100 times a second: ${sets.join(' ')}`);

const bench = JSON.parse(typeof proj.bench === 'string' ? proj.bench : JSON.stringify(proj.bench));
bench.rope = { on: false };
const B = new FcBench(benchConfig(bench)); B.load(C, proj.files); B.ctl('clear');
const names = C.panel.knobs.map(k => k.name), def = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
const K = o => names.map(n => o[n] ?? def[n]);
const show = () => ({ ...Object.fromEntries(C.panel.show.map((n, i) => [n, +B.show[i]])), ...Object.fromEntries(C.panel.pi.show.map((n, i) => [n, +B.pi.show[i]])) });
let pilot = false;   // the pilot's throttle: about 0.6 m up
const run = (o, sec) => {
  for (let i = 0; i < sec * B.cfg.rate; i++) {
    const k = { ...o };
    if (pilot) k.throttle = Math.min(0.85, Math.max(0.4, 0.655 + 0.25 * (0.6 - B.drone.p[2]) - 0.25 * B.drone.v[2]));
    B.tick(K(k));
  }
};
const press = (name, o = {}) => { run({ ...o, [name]: 1 }, 0.05); run(o, 0.05); };
const lean = () => { const a = B.drone.attitude(); return Math.max(Math.abs(a.roll), Math.abs(a.pitch)) * D; };
const xy = () => [B.drone.p[0], B.drone.p[1]], dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

// calibrate: level on the ground, then the nose lifted 60° (the bench keeps it flat on the ground: its IMU tilts instead)
run({}, 0.3); press('setLevel');
const c = 0.5, s = Math.sqrt(3) / 2; B.cfg.imu = [c, 0, s, 0, 1, 0, -s, 0, c]; run({}, 0.2); press('setNose');
B.cfg.imu = [1, 0, 0, 0, 1, 0, 0, 0, 1]; run({}, 0.3);
CHECK(show().calibration === 2, 'calibrated: level, then nose up');
press('startHover', { throttle: 0.05 }); run({ throttle: 0.05 }, 1.2);
CHECK(show().armed === 1, 'Start hover arms it');
run({ throttle: 0.72 }, 1.0); pilot = true; run({}, 2);
CHECK(B.drone.p[2] > 0.4 && lean() < 3, `hovering: ${B.drone.p[2].toFixed(2)} m up, level within ${lean().toFixed(1)}°`);

// Yaw, without a compass: real motors never quite match. A steady twist (4 mN·m, about a fifth of one motor's yaw at
// full thrust) would turn it round and round; the gyro's heading and its I hold it where it started.
{
  const step0 = B.drone.step, J = B.cfg.inertia;
  let twist = 0.004, worst = 0;
  B.drone.step = function (us, dt) { step0.call(this, us, dt); this.w[2] += twist / J[2] * dt; };
  const yawDeg = () => B.drone.attitude().yaw * D, y0 = yawDeg(), turned = () => Math.abs(((yawDeg() - y0 + 540) % 360) - 180);
  for (let i = 0; i < 50; i++) { run({}, 0.1); worst = Math.max(worst, turned()); }
  CHECK(worst < 10 && turned() < 2 && lean() < 3 && Math.abs(show().yaw) < 2 && Math.abs(show().twist) > 0.01,
    `a steady twist: turned at most ${worst.toFixed(1)}°, back within ${turned().toFixed(1)}° in 5 s (it reads ${show().yaw.toFixed(1)}°), ` +
    `level within ${lean().toFixed(1)}°, the twist held by the heading's I (${show().twist.toFixed(3)})`);
  twist = 0; B.drone.step = step0; run({}, 1);
}

press('holdPosition'); run({}, 1.5);
CHECK(show().holdState === 2 && show().flowQuality > 0.5, `Hold position: holding a second after tracking is good (state ${show().holdState}, range ${show().flowRange.toFixed(2)} m)`);
const p0 = xy(); run({}, 3);
CHECK(dist(xy(), p0) < 0.15, `held 3 s: moved ${(dist(xy(), p0) * 100).toFixed(0)} cm`);

B.drone.v[0] += 0.5; B.drone.v[1] -= 0.3; const p1 = xy(); let far = 0;
for (let i = 0; i < 4000; i++) { run({}, 0.001); far = Math.max(far, dist(xy(), p1)); }
CHECK(far < 0.5 && dist(xy(), p1) < 0.12, `pushed 0.5 m/s forward and 0.3 m/s right: went ${(far * 100).toFixed(0)} cm, back within ${(dist(xy(), p1) * 100).toFixed(0)} cm in 4 s`);

B.cfg.flow.quality = 0.05; run({}, 0.5);
const m = B.piRun.memory();
CHECK(show().holdState === 3 && Math.abs(m.roll) < 0.02 && Math.abs(m.pitch) < 0.02 && lean() < 5,
  `dark (quality 0.05): tracking lost, the lean target back to level, ${lean().toFixed(1)}°`);
B.cfg.flow.quality = 1; run({}, 0.5);
const waiting = show().holdState; run({}, 1.2);
CHECK(waiting === 3 && show().holdState === 2, 'light again: it waits a second, then holds where it is now');


// Keep real simulated camera frames arriving while changing only the range the Pi receives.
const readSensors = B.drone.sensors;
let reportedRange = 0;
B.drone.sensors = function (...args) {
  const sensors = readSensors.apply(this, args);
  this.flow[10] = reportedRange;
  return sensors;
};
run({}, 1.3);
CHECK(show().flowQuality === 1 && show().flowRange === 0 && show().holdState === 3 && lean() < 5,
  'bright floor, missing distance: releases hold and stays level');
reportedRange = 0.1;
run({}, 1.3);
CHECK(show().holdState === 3 && Math.abs(show().flowRange - reportedRange) < 1e-5,
  'bright floor at 10 cm: remains in tracking lost');
B.drone.sensors = readSensors;
run({}, 0.5);
CHECK(show().holdState === 3, 'a usable range must persist before recapturing the hold point');
run({}, 0.8);
CHECK(show().holdState === 2, 'reacquires horizontal hold after range recovery');

// the Pi's program fails: its values go back to the panel's (no lean), and the flight controller flies on level
B.drone.v[0] += 0.3; run({}, 0.3);
B.pi.stopped = 1; B.pi.panic = true; B.pi.out = C.pi.layout.sets.map(x => x.safe); run({}, 2);
CHECK(B.drone.p[2] > 0.3 && lean() < 3 && !B.panic, `the Pi's program stopped: leanRoll/leanPitch back to 0, it hovers level (${lean().toFixed(1)}°), still flying`);

console.log(fails ? `${fails} FAILED` : 'position hold on the Pi: ok');
process.exit(fails ? 1 : 0);
