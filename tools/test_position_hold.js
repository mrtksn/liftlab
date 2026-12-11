// The FC IDE's position-hold example (defaults/programs/position-hold.json) on the bench (js/fc-bench.js): it compiles
// within the ESP32 runtime's limits, calibrates, hovers level, holds its place on optical flow against a push, lets
// go to level when tracking is lost (dark), and takes up hold again a second after tracking comes back.
// A pilot holds the height with the throttle (the example leaves height to the slider).
//   node tools/test_position_hold.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });

let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const D = 180 / Math.PI;

const proj = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'position-hold.json'), 'utf8'));
const C = rtCompile(proj);
CHECK(!C.errors.length, 'it compiles: ' + JSON.stringify(C.errors || []));
if (C.errors.length) process.exit(1);
const im = rtImage(C);
CHECK(C.P.arenaSize <= RT_ARENA_MAX && C.P.code.length <= RT_CODE_MAX && !im.tooBig,
  `within an ESP32-S3's runtime: ${C.P.arenaSize}/${RT_ARENA_MAX} numbers, ${C.P.code.length}/${RT_CODE_MAX} words, ${im.bytes}/${RT_IMG_MAX} bytes`);

const nst = C.P.fns.tick.state.length, block = rnStateBlock(C.P.fns.tick);
CHECK(nst <= RT_STATE_MAX || (Buffer.from(im.img).includes(Buffer.from(block.name)) && block.size >= nst),
  `its memory (${nst} fields, the ESP32's loader keeps ${RT_STATE_MAX}) goes to the drone as one block of ${block.size} numbers (${block.name})`);

const bench = JSON.parse(typeof proj.bench === 'string' ? proj.bench : JSON.stringify(proj.bench));
bench.rope = { on: false };
const B = new FcBench(benchConfig(bench)); B.load(C, proj.files); B.ctl('clear');
const names = C.panel.knobs.map(k => k.name), def = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
const K = o => names.map(n => o[n] ?? def[n]);
const show = () => Object.fromEntries(C.panel.show.map((n, i) => [n, +B.show[i]]));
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

// every refusal says why in the console
const said = () => B.logs.map(l => C.sites[l.site].parts[0].label);
const refused = (what, label) => { const n = B.logs.length; what(); CHECK(said().slice(n).some(x => x.startsWith(label)), `${label}…`); };
run({}, 0.3);
refused(() => press('startHover', { throttle: 0.1 }), 'start refused: not calibrated');
refused(() => press('setNose'), 'setNose refused: press Set level first');
refused(() => press('setLevel', { throttle: 0.1 }), 'setLevel refused');

// calibrate: level on the ground, then the nose lifted 60° (the bench keeps it flat on the ground: its IMU tilts instead)
press('setLevel');
const c = 0.5, s = Math.sqrt(3) / 2; B.cfg.imu = [c, 0, s, 0, 1, 0, -s, 0, c]; run({}, 0.2); press('setNose');
B.cfg.imu = [1, 0, 0, 0, 1, 0, 0, 0, 1]; run({}, 0.3);
CHECK(show().calibration === 2, 'calibrated: level, then nose up');
refused(() => press('startHover'), 'start refused: throttle at 0');
press('startHover', { throttle: 0.05 }); run({ throttle: 0.05 }, 1.2);
CHECK(show().armed === 1, 'Start hover arms it');
run({ throttle: 0.72 }, 1.0); pilot = true; run({}, 2);
CHECK(B.drone.p[2] > 0.4 && lean() < 3, `hovering: ${B.drone.p[2].toFixed(2)} m up, level within ${lean().toFixed(1)}°`);

press('holdPosition'); run({}, 1.5);
CHECK(show().holdState === 2 && show().flowQuality > 0.5, `Hold position: holding a second after tracking is good (state ${show().holdState}, range ${show().flowRange.toFixed(2)} m)`);
const p0 = xy(); run({}, 3);
CHECK(dist(xy(), p0) < 0.15, `held 3 s: moved ${(dist(xy(), p0) * 100).toFixed(0)} cm`);

B.drone.v[0] += 0.5; B.drone.v[1] -= 0.3; const p1 = xy(); let far = 0;
for (let i = 0; i < 4000; i++) { run({}, 0.001); far = Math.max(far, dist(xy(), p1)); }
CHECK(far < 0.5 && dist(xy(), p1) < 0.12, `pushed 0.5 m/s forward and 0.3 m/s right: went ${(far * 100).toFixed(0)} cm, back within ${(dist(xy(), p1) * 100).toFixed(0)} cm in 4 s`);

B.cfg.flow.quality = 0.05; run({}, 0.5);
const m = B.run.memory();
CHECK(show().holdState === 3 && Math.abs(m.posRoll) < 0.02 && Math.abs(m.posPitch) < 0.02 && lean() < 5,
  `dark (quality 0.05): tracking lost, the lean target back to level, ${lean().toFixed(1)}°`);
B.cfg.flow.quality = 1; run({}, 0.5);
const waiting = show().holdState; run({}, 1.2);
CHECK(waiting === 3 && show().holdState === 2, 'light again: it waits a second, then holds where it is now');

// Yaw. Real motors never quite match: a steady twist (here 4 mN·m, about a fifth of one motor's yaw at full
// thrust) turned the drone round and round when nothing held the heading. It holds it now.
const step0 = B.drone.step, J = B.cfg.inertia;
let twist = 0;
B.drone.step = function (us, dt) { step0.call(this, us, dt); this.w[2] += twist / J[2] * dt; };
const yawDeg = () => B.drone.attitude().yaw * D;
const yawDiff = (a, b) => ((a - b + 540) % 360) - 180;
press('holdPosition'); run({}, 0.5);
let y0 = yawDeg(); twist = 0.004; let worst = 0;
for (let i = 0; i < 50; i++) { run({}, 0.1); worst = Math.max(worst, Math.abs(yawDiff(yawDeg(), y0))); }
CHECK(worst < 10 && Math.abs(yawDiff(yawDeg(), y0)) < 2 && lean() < 3,
  `a steady twist: turned at most ${worst.toFixed(1)}°, back within ${Math.abs(yawDiff(yawDeg(), y0)).toFixed(1)}° in 5 s, level within ${lean().toFixed(1)}°`);
CHECK(Math.abs(show().yawRate) < 3 && Math.abs(show().twist) > 0.01, `the heading's I holds the twist (${show().twist.toFixed(3)})`);

// A compass (the bench has none: the field turned into the chip's axes) keeps the heading when the gyro drifts.
const field = [20, 0, -40];   // µT: north, and down
const sensors0 = B.drone.sensors;
let drift = 0;
B.drone.sensors = function (...args) {
  const r = sensors0.apply(this, args), R = bq.mat(this.q);
  const body = [0, 1, 2].map(i => R[i] * field[0] + R[3 + i] * field[1] + R[6 + i] * field[2]);
  const chip = [0, 1, 2].map(i => B.cfg.imu[3 * i] * body[0] + B.cfg.imu[3 * i + 1] * body[1] + B.cfg.imu[3 * i + 2] * body[2]);
  r[3] += drift; r[8] = 1; r[9] = chip[0]; r[10] = chip[1]; r[11] = chip[2];
  return r;
};
run({}, 1);
CHECK(show().compassOk === 1 && Math.abs(yawDiff(show().compass, yawDeg())) < 2,
  `the compass reads the true heading: ${show().compass.toFixed(1)}° (true ${yawDeg().toFixed(1)}°)`);
y0 = yawDeg(); drift = 0.01;   // the gyro now reads 0.6°/s of turning that isn't there
run({}, 20);
const withCompass = Math.abs(yawDiff(yawDeg(), y0));
CHECK(withCompass < 4, `gyro drifting 0.6°/s for 20 s (11° without a compass): the heading held within ${withCompass.toFixed(1)}°`);
B.drone.sensors = sensors0; drift = 0; twist = 0;

console.log(fails ? `${fails} FAILED` : 'position hold: ok');
process.exit(fails ? 1 : 0);
