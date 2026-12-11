// Auto-tune of roll and pitch (defaults/programs/position-hold-pi.json, docs/autotune.md) on the bench (js/fc-bench.js):
// the flight controller's relays (relayAxis) swing the hovering drone a little, the Pi's program (autotunePi) fits each
// axis' model from the swings and designs the gains, which then fly. Checked: it fits within both runtimes, refuses
// when not hovering, measures the bench drone's real control power, lag and delay, its gains fly at least as well as
// the sliders', it rescues a drone the sliders' gains leave wobbling (a slower drone: 15 ms more delay), a slider moved
// or the button stop it, a tilt soon after gives the sliders back, swings that don't repeat leave the gains alone, and
// a tune kept in the constants flies from the start.
//   node tools/test_autotune.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });

let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const D = 180 / Math.PI;
const near = (x, want, tol) => Math.abs(x - want) <= tol * Math.abs(want);

const proj0 = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'position-hold-pi.json'), 'utf8'));
const C0 = rtCompile(proj0);
CHECK(!C0.errors.length, 'it compiles: ' + JSON.stringify(C0.errors || []));
if (C0.errors.length) process.exit(1);
const im = rtImage(C0), pim = rtPiImage(C0);
CHECK(C0.P.code.length <= RT_CODE_MAX && C0.P.arenaSize <= RT_ARENA_MAX && !im.tooBig,
  `the flight controller's side within an ESP32-S3's runtime: ${C0.P.code.length}/${RT_CODE_MAX} words, ${C0.P.arenaSize}/${RT_ARENA_MAX} numbers, ${im.bytes} bytes`);
CHECK(!pim.tooBig && C0.pi.P.code.length <= RT_PI_CODE_MAX && C0.pi.P.arenaSize <= RT_PI_ARENA_MAX,
  `the Pi's side within its runtime: ${C0.pi.P.code.length}/${RT_PI_CODE_MAX} words, ${C0.pi.P.arenaSize}/${RT_PI_ARENA_MAX} numbers, ${pim.bytes}/${RT_PI_IMG_MAX} bytes`);

// A bench drone, hovering about 0.6 m up on a pilot's throttle. opt: lag [s] of the motors, delay [ms] more on the
// outputs, sliders { kp, ki, kd }, constants to change.
function flight(opt = {}) {
  const proj = JSON.parse(JSON.stringify(proj0));
  if (opt.constants) proj.constants = JSON.stringify({ ...JSON.parse(proj.constants), ...opt.constants });
  const C = rtCompile(proj);
  const bench = JSON.parse(proj.bench); bench.rope = { on: false };
  if (opt.lag) bench.lag = opt.lag;
  const B = new FcBench(benchConfig(bench)); B.load(C, proj.files); B.ctl('clear');
  const q = [], step0 = B.drone.step, delay = opt.delay || 0;
  B.drone.step = function (us, dt) { q.push(us.slice()); step0.call(this, q.length > delay ? q.shift() : us.map(() => bench.esc.min), dt); };
  const names = C.panel.knobs.map(k => k.name), def = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
  const K = o => names.map(n => o[n] ?? def[n]);
  const F = { B, C, bench, sliders: opt.sliders || {}, pilot: false, logs: 0 };
  F.show = () => ({ ...Object.fromEntries(C.panel.show.map((n, i) => [n, +B.show[i]])), ...Object.fromEntries(C.panel.pi.show.map((n, i) => [n, +B.pi.show[i]])) });
  F.lean = () => { const a = B.drone.attitude(); return Math.max(Math.abs(a.roll), Math.abs(a.pitch)) * D; };
  F.run = (o, sec, each) => {
    for (let i = 0; i < sec * B.cfg.rate; i++) {
      const k = { ...F.sliders, ...o };
      if (F.pilot) k.throttle = Math.min(0.85, Math.max(0.4, 0.655 + 0.25 * (0.6 - B.drone.p[2]) - 0.25 * B.drone.v[2]));
      B.tick(K(k)); if (each) each();
    }
  };
  F.press = (name, o = {}) => { F.run({ ...o, [name]: 1 }, 0.05); F.run(o, 0.05); };
  F.said = label => B.logs.slice(F.logs).some(l => l.pi && C.pi.sites[l.site].parts[0].label.startsWith(label));
  F.mark = () => { F.logs = B.logs.length; };
  F.pi = () => B.piRun.memory();
  F.knob = name => +B.pi.out[C.pi.layout.sets.findIndex(x => x.name === name)];
  // a knock of 2 rad/s on roll and pitch: the worst lean, and the worst after the first second
  F.kick = () => {
    F.run({}, 1); B.drone.w[0] += 2; B.drone.w[1] -= 2; let peak = 0, late = 0, n = 0;
    F.run({}, 2, () => { n++; const l = F.lean(); peak = Math.max(peak, l); if (n > 1000) late = Math.max(late, l); });
    return { peak, late };
  };
  F.run({}, 0.3); F.press('setLevel');
  const c = 0.5, s = Math.sqrt(3) / 2; B.cfg.imu = [c, 0, s, 0, 1, 0, -s, 0, c]; F.run({}, 0.2); F.press('setNose');
  B.cfg.imu = [1, 0, 0, 0, 1, 0, 0, 0, 1]; F.run({}, 0.3);
  return F;
}
const takeOff = F => { F.press('startHover', { throttle: 0.05 }); F.run({ throttle: 0.05 }, 1.2); F.run({ throttle: 0.72 }, 1.0); F.pilot = true; F.run({}, 2); };
// the tune, up to 25 s: the state at the end and the worst lean while it swung
const tune = F => {
  F.mark(); F.press('autotune'); let swing = 0, t = 0;
  for (; t < 25 && F.show().tuning < 4; t += 0.1) F.run({}, 0.1, () => { if (F.show().tuning >= 2) swing = Math.max(swing, F.lean()); });
  return { state: F.show().tuning, swing, t };
};

// 1. Not hovering: refused, and says why.
{
  const F = flight(); F.mark(); F.press('autotune'); F.run({}, 0.2);
  CHECK(F.show().tuning === 0 && F.said('autotune refused'), 'on the ground: refused (hover first)');
}

// 2. The bench drone as it is: the fitted model is the drone's, the gains fly at least as well as the sliders'.
{
  const F = flight(); takeOff(F);
  const before = F.kick();
  const r = tune(F), m = F.pi(), J = F.bench.inertia;
  CHECK(r.state === 4 && r.swing < 2, `tuned in ${r.t.toFixed(1)} s, swinging at most ${r.swing.toFixed(1)}°`);
  // the truth: torque per push 4·0.085 m·dT/du at hover (1.25 N·(0.7 + 0.6·0.655)), over the inertia; lag 0.03 s
  const b = 4 * 0.085 * 1.25 * (0.7 + 0.6 * 0.655);
  CHECK(near(m.tuneR[0], b / J[0], 0.2) && near(m.tuneP[0], b / J[1], 0.2) && near(m.tuneR[1], 0.03, 0.35) && near(m.tuneP[1], 0.03, 0.35) &&
        m.tuneR[2] < 0.006 && m.tuneP[2] < 0.006,
    `the model: control power roll ${m.tuneR[0].toFixed(0)} pitch ${m.tuneP[0].toFixed(0)} (true ${(b / J[0]).toFixed(0)}, ${(b / J[1]).toFixed(0)}), ` +
    `lag ${m.tuneR[1].toFixed(3)} ${m.tuneP[1].toFixed(3)} s (0.03), delay ${(m.tuneR[2] * 1e3).toFixed(1)} ${(m.tuneP[2] * 1e3).toFixed(1)} ms`);
  CHECK(F.knob('useTuned') === 1 && F.show().P === F.knob('rollP') && F.knob('tuneOn') === 0,
    `its gains fly: roll ${[F.knob('rollP'), F.knob('rollI'), F.knob('rollD')].map(x => x.toFixed(3))}, pitch ${[F.knob('pitchP'), F.knob('pitchI'), F.knob('pitchD')].map(x => x.toFixed(3))}`);
  const after = F.kick();
  CHECK(after.peak < before.peak * 1.1 && after.late < 1.5,
    `a knock: ${after.peak.toFixed(1)}° at worst, within ${after.late.toFixed(2)}° after a second (sliders: ${before.peak.toFixed(1)}°, ${before.late.toFixed(2)}°)`);
  // 5. a gain slider moved: the sliders fly again
  F.mark(); F.sliders = { kp: 0.5 }; F.run({}, 0.3);
  CHECK(F.knob('useTuned') === 0 && F.show().P === 0.5 && F.said('autotune: a gain slider moved'), 'a P slider moved: the sliders fly again');
}

// 3. The drone the sliders can't hold: 15 ms more delay. On the sliders' gains (P 0.9, I 0.25, D 0.08) it wobbles;
// the tune catches it, measures the delay and the gains hold it.
{
  const F = flight({ delay: 15 }); takeOff(F);
  const before = F.kick();
  CHECK(before.late > 5, `15 ms more delay: on the sliders' gains a knock leaves it wobbling (${before.late.toFixed(1)}° after a second)`);
  const r = tune(F), m = F.pi();
  CHECK(r.state === 4 && near(m.tuneR[2], 0.017, 0.35) && near(m.tuneP[2], 0.017, 0.35),
    `the tune catches it and measures the delay: roll ${(m.tuneR[2] * 1e3).toFixed(1)} ms, pitch ${(m.tuneP[2] * 1e3).toFixed(1)} ms (16 + the gyro's filter)`);
  F.run({}, 2); let worst = 0; F.run({}, 3, () => { worst = Math.max(worst, F.lean()); });
  const after = F.kick();
  CHECK(worst < 1.5 && after.late < 2.5 && F.show().armed === 1,
    `on its gains it hovers within ${worst.toFixed(1)}°, and a knock settles to ${after.late.toFixed(2)}° within a second`);
}

// 7. Tipped past 15° soon after a tune (a hard knock: 9 rad/s): the sliders fly again.
{
  const F = flight(); takeOff(F); tune(F);
  F.mark(); F.B.drone.w[0] += 9; let worst = 0; F.run({}, 0.3, () => { worst = Math.max(worst, F.lean()); });
  CHECK(F.knob('useTuned') === 0 && F.said('autotune: tilted past') && F.show().armed === 1, `knocked to ${worst.toFixed(0)}° within 10 s of the tune: the sliders fly again`);
}

// 6. The button again stops it: the relays let go, the gains stay.
{
  const F = flight(); takeOff(F);
  F.press('autotune'); F.run({}, 1.2);
  const swinging = F.knob('tuneOn');
  F.mark(); F.press('autotune'); F.run({}, 0.1);
  CHECK(swinging === 1 && F.show().tuning === 5 && F.knob('tuneOn') === 0 && F.knob('useTuned') === 0 && F.said('autotune: stopped'),
    'the button again: stopped, the relays off, the sliders fly');
}

// 8. Swings that don't repeat (here: any spread at all is too much) leave the gains alone.
{
  const F = flight({ constants: { tuneSpread: 0.001 } }); takeOff(F);
  const r = tune(F);
  CHECK(r.state === 5 && F.knob('useTuned') === 0 && F.knob('tuneOn') === 0 && F.said('autotune failed: the swings did not repeat'),
    'swings that don\'t repeat: it says so, and the sliders fly');
}

// 9. A tune kept in the constants (rollP … pitchD) flies from the start, until a slider moves.
{
  const kept = { rollP: 0.4, rollI: 3, rollD: 0.06, pitchP: 0.6, pitchI: 5, pitchD: 0.12 };
  const F = flight({ constants: kept }); takeOff(F);
  const k = ['rollP', 'rollI', 'rollD', 'pitchP', 'pitchI', 'pitchD'].map(n => F.knob(n));
  CHECK(F.knob('useTuned') === 1 && k.every((x, i) => Math.abs(x - Object.values(kept)[i]) < 1e-6) && F.lean() < 1.5,
    `kept gains (constants rollP … pitchD) fly from the start: ${k.map(x => +x.toFixed(3)).join(' ')}, level within ${F.lean().toFixed(1)}°`);
  F.sliders = { kd: 0.05 }; F.run({}, 0.3);
  CHECK(F.knob('useTuned') === 0 && Math.abs(F.show().D - 0.05) < 1e-6, `a D slider moved: the sliders fly again (D ${F.show().D.toFixed(3)})`);
}

console.log(fails ? `${fails} FAILED` : 'auto-tune: ok');
process.exit(fails ? 1 : 0);
