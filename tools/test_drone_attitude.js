// LiftLab's own reckoning of the drone's attitude for the gauges and charts (js/drone-link.js dlTilt), on a gyro with a
// large offset: still, the heading stays; turned, it follows; a repeated packet or a gap in the telemetry doesn't
// start it again at 0; and with the motors running nothing is taken for an offset.
//   node tools/test_drone_attitude.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
const src = fs.readFileSync(path.join(__dirname, '..', 'js', 'drone-link.js'), 'utf8');
const part = src.slice(src.indexOf('const DL_STILL'), src.indexOf('function dlSample(f)'));
const maths = fs.readFileSync(path.join(__dirname, '..', 'js', 'math.js'), 'utf8');
const dlTilt = vm.runInNewContext(`${maths}\nconst DL_T = { TIME: 1 };\n${part}\ndlTilt;`, { Math, Float32Array, Array });
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const D = Math.PI / 180, rnd = (k => () => { k = (k * 16807) % 2147483647; return k / 2147483647 - 0.5; })(7);
const drone = off => ({ R: {}, t: 1000, off, last: null,
  say(rate, stopped, keepT) { if (!keepT) this.t += 0.02; const s = new Float32Array(21); s.set([0, 0.01 + rnd() * 0.01, -0.02 + rnd() * 0.01, this.off * D + rate * D + rnd() * 0.01, rnd() * 0.1, rnd() * 0.1, 9.81 + rnd() * 0.1]); return this.last = dlTilt(this.R, [0, this.t], s, stopped); },
  run(sec, rate = 0, stopped = true) { let far = 0; const y = this.last ? this.last.yaw : 0; for (let i = 0; i < sec * 50; i++) far = Math.max(far, Math.abs(this.say(rate, stopped).yaw - y)); return far; } });
{
  const A = drone(8.7); A.run(2); const y = A.last.yaw, far = A.run(60);
  CHECK(Math.abs(y) < 0.5 && far < 0.5, `still, the gyro 8.7°/s off: the heading stays (${y.toFixed(2)}°, then at most ${far.toFixed(2)}° in a minute)`);
  A.run(2, 45); const turned = A.last.yaw - y; A.run(5);
  CHECK(Math.abs(turned - 90) < 1.5 && Math.abs(A.last.yaw - y - 90) < 2, `turned by 90°: ${turned.toFixed(1)}°, and it stays there (${(A.last.yaw - y).toFixed(1)}°)`);
  const y1 = A.last.yaw; A.say(0, true, true); CHECK(Math.abs(A.last.yaw - y1) < 0.1, 'the same moment twice: no change');
  A.t += 2; A.say(0, true); CHECK(Math.abs(A.last.yaw - y1) < 0.5, 'two seconds without telemetry: the heading goes on from where it was');
  for (let i = 0; i < 400; i++) A.say(10 + 4 * Math.sin(i / 12), true); const slow = A.last.yaw - y1; CHECK(Math.abs(slow - 80) < 4, `turned slowly by hand, 80° in 8 s, the hand a little unsteady: ${slow.toFixed(0)}°, not taken for an offset`);
}
{
  const B = drone(0); B.run(3); const y = B.last.yaw; B.run(4, 10, false);
  CHECK(Math.abs(B.last.yaw - y - 40) < 2, `flying, a steady slow turn is a turn: ${(B.last.yaw - y).toFixed(1)}° of 40°`);
  B.run(3); B.off = 3; const y2 = B.last.yaw; B.run(20); CHECK(Math.abs(B.last.yaw - y2) < 3, `the offset drifts by 3°/s on the ground: learnt again (${(B.last.yaw - y2).toFixed(1)}° off)`);
  B.t = 5; CHECK(B.say(0, true).yaw === 0, 'the ESP32 started again: from 0');
}
{
  // Flying level but for a small wobble, the motors shaking the accelerometer, the telemetry losing up to 0.8 s now and then
  const S = {}; let t = 100, gap = 0, worst = 0, sum = 0, n = 0; const A = 1.5 * D, w = 10 * Math.PI;
  for (let i = 0; i < 50 * 300; i++) {
    t += 0.02; if (gap > 0) { gap -= 0.02; continue; } if (rnd() > 0.49) { gap = (rnd() + 0.5) * 0.8; continue; }
    const r = A * Math.sin(w * t), s = new Float32Array(21); s.set([0, A * w * Math.cos(w * t) + rnd() * 0.1, rnd() * 0.1, rnd() * 0.04, rnd() * 8, 9.81 * Math.sin(r) + rnd() * 8, 9.81 + rnd() * 8]);
    const e = Math.abs(dlTilt(S, [0, t], s, false).roll - r / D); worst = Math.max(worst, e); sum += e * e; n++;
  }
  CHECK(worst < 20 && Math.sqrt(sum / n) < 5, `hovering level, shaken, with gaps: the bank shown is ${Math.sqrt(sum / n).toFixed(1)}° off, ${worst.toFixed(0)}° at the worst`);
}
console.log(fails ? `${fails} FAILED` : 'the drone\'s attitude as shown: ok'); process.exit(fails ? 1 : 0);
