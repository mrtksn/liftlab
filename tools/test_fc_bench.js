// The FC IDE's bench (js/fc-bench.js): the starter project arms its ESCs and lifts the drone straight, a stabilizing
// program holds it level on its rope against a push, breakpoints stop on a line and go on, and a program that fails
// stops with its outputs safe.
//   node tools/test_fc_bench.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });

const RT_STARTER = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'starter.json'), 'utf8')); delete RT_STARTER.bench;
let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const D = 180 / Math.PI;

function bench(project) {
  const C = rtCompile(project);
  if (C.errors.length) throw new Error(JSON.stringify(C.errors));
  const B = new FcBench(benchConfig(project.bench || {})); B.load(C, project.files);
  return { B, C, knobs: v => C.panel.knobs.map(k => v[k.name] ?? k.value) };
}
const run = (B, knobs, s) => { for (let k = 0; k < s * B.cfg.rate; k++) if (B.tick(knobs) === 'paused') return 'paused'; return 'ran'; };

// the starter: disarmed at first, arms on the switch with the throttle down, then the slider
{
  const { B, knobs } = bench(RT_STARTER);
  B.ctl('clear');
  run(B, knobs({ arm: 1, throttle: 0 }), 0.5);
  CHECK(B.sent.every(u => u === 1000) && B.drone.p[2] === 0, 'starter: the switch was on at the start: not armed, 1000 µs');
  run(B, knobs({ arm: 0, throttle: 0 }), 0.2); run(B, knobs({ arm: 1, throttle: 0 }), 1.2);
  CHECK(B.show[0] === 1, 'starter: off then on with the throttle down: armed');
  run(B, knobs({ arm: 1, throttle: 0.7 }), 3);
  CHECK(B.sent.every(u => Math.abs(u - 1700) < 1e-3) && B.drone.p[2] > 0.3, `starter: 70% → 1700 µs, it lifts (${B.drone.p[2].toFixed(2)} m)`);
  CHECK(Math.hypot(...B.drone.p) < 0.5, `starter: the rope holds it (${Math.hypot(...B.drone.p).toFixed(2)} m from where it's tied)`);
  run(B, knobs({ arm: 0, throttle: 0.7 }), 1);
  CHECK(B.sent.every(u => u === 1000), 'starter: switch off: disarmed');
}
// ESCs need their minimum pulse first
{
  const { B, knobs } = bench({ ...RT_STARTER, files: { ...RT_STARTER.files, tick: RT_STARTER.files.tick.replace('const armed = armDisarm(st, knobs.arm, knobs.throttle);', 'const armed = 1;') } });
  B.ctl('clear'); run(B, knobs({ arm: 1, throttle: 0.7 }), 1);
  CHECK(B.drone.p[2] === 0 && B.drone.T.every(t => t === 0), 'an ESC that never saw its minimum pulse doesn\'t run');
}

// a stabilizer: a complementary filter and a PD on roll and pitch, a damper on yaw, mixed onto the four motors
const stab = {
  ...RT_STARTER,
  panel: { knobs: [{ name: 'arm', kind: 'switch' }, { name: 'throttle', kind: 'slider', value: 0 }], show: ['roll', 'pitch', 'armed'] },
  constants: { escMin: 1000, escMax: 2000, kp: 0.3, kd: 0.04, kyaw: 0.05, mx: [1, -1, -1, 1], my: [1, 1, -1, -1], ms: [1, -1, 1, -1] },
  files: {
    ...RT_STARTER.files,
    tick: `function tick(st, s, knobs, dt) {
  const armed = armDisarm(st, knobs.arm, knobs.throttle);
  const a = attitude(st, s, dt);
  const r = clamp(C.kp * a.roll + C.kd * s.gyro[0], -0.3, 0.3), p = clamp(C.kp * a.pitch + C.kd * s.gyro[1], -0.3, 0.3), y = C.kyaw * s.gyro[2];
  const out = [];
  for (let i = 0; i < 4; i++) {
    const u = armed ? clamp(knobs.throttle - C.my[i] * r + C.mx[i] * p - C.ms[i] * y, 0, 1) : 0;
    out.push(C.escMin + u * (C.escMax - C.escMin));
  }
  return { out: out, show: { roll: a.roll * R2D, pitch: a.pitch * R2D, armed: armed }, panic: 0 };
}`,
    attitude: `function attitude(st, s, dt) {
  if (st.roll == null) { st.roll = 0; st.pitch = 0; }
  const ra = Math.atan2(s.acc[1], s.acc[2]), pa = Math.atan2(-s.acc[0], Math.sqrt(s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]));
  const k = Math.abs(Math.sqrt(s.acc[0] * s.acc[0] + s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]) - G) < 1 ? 0.005 : 0;   // (gravity only near 1 g)
  st.roll = (1 - k) * (st.roll + s.gyro[0] * dt) + k * ra;
  st.pitch = (1 - k) * (st.pitch + s.gyro[1] * dt) + k * pa;
  return { roll: st.roll, pitch: st.pitch };
}`,
  },
};
{
  const { B, knobs } = bench(stab);
  B.ctl('clear');
  run(B, knobs({ arm: 0 }), 0.2); run(B, knobs({ arm: 1, throttle: 0 }), 1.2); run(B, knobs({ arm: 1, throttle: 0.72 }), 2);
  let worst = 0; for (let k = 0; k < 2000; k++) { B.tick(knobs({ arm: 1, throttle: 0.72 })); const a = B.drone.attitude(); worst = Math.max(worst, Math.abs(a.roll), Math.abs(a.pitch)); }
  CHECK(B.drone.p[2] > 0.2 && worst * D < 5, `stabilized at 72%: up on its rope (${B.drone.p[2].toFixed(2)} m), level within ${(worst * D).toFixed(2)}°`);
  { const a0 = B.drone.attitude();
    CHECK(Math.abs(B.show[0] - a0.roll * D) < 2, `hovering, the program's own roll agrees with the drone's (${B.show[0].toFixed(2)}° vs ${(a0.roll * D).toFixed(2)}°)`);
    const mem = B.run.memory();
    CHECK(mem.armed === 1 && Math.abs(mem.roll - a0.roll) < 0.035, `tick's memory: armed ${mem.armed}, roll ${mem.roll.toFixed(3)}`); }
  B.drone.w[0] = 3;   // a push
  run(B, knobs({ arm: 1, throttle: 0.72 }), 2);
  const a = B.drone.attitude();
  // (swinging on a taut rope, the rope's pull tilts what the accelerometer calls up: a few degrees off is the physics)
  CHECK(Math.abs(a.roll) * D < 6 && Math.abs(a.pitch) * D < 6 && B.drone.p[2] > 0.2, `a push of 3 rad/s in roll: it catches itself (${(a.roll * D).toFixed(2)}°, ${(a.pitch * D).toFixed(2)}°, ${B.drone.p[2].toFixed(2)} m up)`);
  // the trace of a step: tick, armDisarm, attitude, in and out
  const t = B.traces[B.traces.length - 1], C = B.run.C;
  const calls = t.recs.filter(r => r.kind === 1).map(r => `${C.sites[r.site].kind}:${C.sites[r.site].fn}`).join(' ');
  CHECK(calls === 'enter:tick enter:armDisarm exit:armDisarm enter:attitude exit:attitude exit:tick', 'a step\'s calls: ' + calls);
  // breakpoints: a line in attitude
  B.setBreaks({ 'attitude:4': true });
  const r = B.tick(knobs({ arm: 1, throttle: 0.72 }));
  const w = B.where();
  CHECK(r === 'paused' && w && w.file === 'attitude' && w.line === 4, `a breakpoint on attitude line 4: stopped there (${JSON.stringify(w)})`);
  const r2 = B.tick(knobs({ arm: 1, throttle: 0.72 }));
  CHECK(r2 !== 'paused' && r2.step === t.step + 1 + 0, 'and goes on: the step finishes');
  // stepping a line at a time from there
  B.setBreaks({ 'attitude:4': true }); B.tick(knobs({ arm: 1, throttle: 0.72 }));
  B.run.P.brk = B.stepLines(); B.tick(knobs({ arm: 1, throttle: 0.72 }));
  const w2 = B.where();
  CHECK(w2 && w2.file === 'attitude' && w2.line === 5, `step: the next line (${JSON.stringify(w2)})`);
  B.setBreaks({}); B.tick(knobs({ arm: 1, throttle: 0.72 }));
  CHECK(!B.where(), 'breakpoints off: it runs on');
}
// a program that fails: stopped, panic, outputs safe
{
  const bad = { ...RT_STARTER, files: { ...RT_STARTER.files, tick: RT_STARTER.files.tick.replace('const us = ', 'const us = knobs.throttle > 0.5 ? Math.sqrt(-1) : ') } };
  const { B, knobs } = bench(bad);
  B.ctl('clear'); run(B, knobs({ arm: 0 }), 0.1); run(B, knobs({ arm: 1, throttle: 0 }), 0.2); run(B, knobs({ arm: 1, throttle: 0.6 }), 0.1);
  CHECK(B.panic && B.run.stopped && B.sent.every(u => u === 1000) && /finite/.test(B.why), 'NaN out: stopped, panic, 1000 µs: ' + B.why);
  B.ctl('clear'); CHECK(B.panic, 'clear refused while stopped');
  B.ctl('restart'); B.ctl('clear'); run(B, knobs({ arm: 0, throttle: 0 }), 0.05);
  CHECK(!B.panic && !B.run.stopped, 'restart and clear: running');
}
console.log(fails ? `${fails} FAILED` : 'bench: ok');
process.exit(fails ? 1 : 0);
