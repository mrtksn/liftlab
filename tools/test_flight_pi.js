// The flight program (examples/fc-ide/flight-pi.json, docs/flight-program.md) on the bench (js/fc-bench.js), with a
// rangefinder that reads only from 0.5 m, as the real drone's: it fits both runtimes; calibrates; refuses to arm when
// it shouldn't; arms the motors one by one (0.2 s apart, up to 20 %, then 10 %); lifts off on the accelerometer, the
// ToF taking over at 0.5 m, to the lift-off height without overshooting; holds it and its place (the Pi); the sticks
// climb, move and turn it, and a stick during lift-off corrects a drift; lands and idles; lifts off quicker the second
// time (the hover learnt); a drone too heavy to lift goes back to idle; with no ToF at all it lands; Arm off stops
// the motors at once; the oscillation guard calms a drone that oscillates and leaves a good one alone.
//   node tools/test_flight_pi.js
'use strict';
const { flightBench, D } = require('./flight_pi_bench.js');

let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const f2 = x => x.toFixed(2);

// fits both runtimes
{
  const F = flightBench();
  const C = F.C, im = rtImage(C), pim = rtPiImage(C);
  CHECK(C.P.code.length <= RT_CODE_MAX && C.P.arenaSize <= RT_ARENA_MAX && !im.tooBig,
    `the flight controller's side within an ESP32-S3's runtime: ${C.P.code.length}/${RT_CODE_MAX} words, ${C.P.arenaSize}/${RT_ARENA_MAX} numbers, ${im.bytes} bytes`);
  CHECK(!pim.tooBig && C.pi.P.code.length <= RT_PI_CODE_MAX && C.pi.P.arenaSize <= RT_PI_ARENA_MAX,
    `the Pi's side within its runtime: ${C.pi.P.code.length}/${RT_PI_CODE_MAX} words, ${pim.bytes}/${RT_PI_IMG_MAX} bytes`);
  CHECK(C.panel.knobs.length <= RT_KNOB_MAX && C.panel.show.length <= RT_SHOW_MAX, `${C.panel.knobs.length} knobs, ${C.panel.show.length} values shown`);
  const pilot = Object.fromEntries(C.panel.knobs.filter(k => k.pilot).map(k => [k.pilot, k.name]));
  const sticks = Object.fromEntries(C.panel.knobs.filter(k => k.stick).map(k => [k.stick, k.name]));
  CHECK(pilot.arm === 'arm' && pilot.fly === 'fly' && pilot.hold === 'stop' && ['climb', 'roll', 'pitch', 'yaw'].every(k => sticks[k] === k),
    `the simulator's controls reach it: Arm, Take off and Hold (${JSON.stringify(pilot)}), the sticks (${Object.keys(sticks).join(', ')})`);
}

// calibration, then arming refused while it shouldn't
{
  const F = flightBench({ calibrated: false });
  F.run(0.3); F.set({ arm: 1 }); F.run(0.2);
  CHECK(F.phase() === -2 && F.saidAny(/arm refused: calibrate first/), 'not calibrated: arming refused, phase -2 (Set level next)');
  F.set({ arm: 0 }); F.run(0.1); F.press('setLevel');
  const c = 0.5, s = Math.sqrt(3) / 2; F.B.cfg.imu = [c, 0, s, 0, 1, 0, -s, 0, c]; F.run(0.2); F.press('setNose');
  F.B.cfg.imu = [1, 0, 0, 0, 1, 0, 0, 0, 1]; F.run(1);
  CHECK(F.phase() === 0 && F.saidAny(/calibrated .*put these into the constants: levelZ/), 'Set level, then Set nose up: calibrated, and it says what to keep in the constants');
  // a Set level on its own (a slip, or a new calibration begun) leaves the calibration it has flying
  F.mark(); F.press('setLevel'); F.run(0.2);
  CHECK(F.phase() === 0 && F.saidAny(/the calibration it has flies until then/), 'Set level again: still calibrated until Set nose up completes the new one');
  F.mark(); F.press('setNose'); F.run(0.2);
  CHECK(F.saidAny(/lift the nose 30 to 70/) && F.phase() === 0, 'Set nose up while level: refused, the old calibration still on');
  F.mark(); F.set({ fly: 1 }); F.run(0.1); F.set({ arm: 1 }); F.run(0.2);
  CHECK(F.phase() === 0 && F.saidAny(/Take off is on/), 'Take off on while arming: refused');
  F.set({ arm: 0, fly: 0 }); F.run(0.1); F.mark(); F.set({ arm: 1 }); F.run(0.2);
  CHECK(F.phase() === 1, 'then it arms');
}

// arming: a second at the ESCs' minimum, then each motor in a 1 s slot of its own: straight to 12 % (1.2 x idle: no
// trickle an ESC can't start a motor on), up to 15 % (1.5 x idle), back to 10 %, idling while the next one starts
const F = flightBench();
F.run(0.5); F.set({ arm: 1 });
{
  const t0 = F.B.drone.t, starts = [null, null, null, null], first = [0, 0, 0, 0], peak = [0, 0, 0, 0], peakT = [0, 0, 0, 0];
  let early = 0, overlap = 0, armedT = -1;
  F.run(5.5, () => {
    const t = F.B.drone.t - t0, m = F.motors();
    m.forEach((u, i) => {
      if (u > 0.005 && starts[i] == null) { starts[i] = t; first[i] = u; }
      if (u > peak[i]) { peak[i] = u; peakT[i] = t; }
    });
    if (t < 0.99) early = Math.max(early, ...m);
    // another motor off idle while one is starting: their starts overlap
    overlap = Math.max(overlap, m.filter(u => u > 0.1 + 0.005).length);
    if (armedT < 0 && F.phase() === 2) armedT = t;
  });
  const gaps = starts.slice(1).map((x, i) => x - starts[i]);
  CHECK(early < 0.005 && Math.abs(starts[0] - 1) < 0.02 && gaps.every(g => Math.abs(g - 1) < 0.01) && overlap <= 1,
    `arming: a second at the ESCs' minimum, then the motors start at ${starts.map(x => x.toFixed(2)).join(', ')} s, 1 s apart, one at a time`);
  CHECK(first.every(u => u > 0.115 && u < 0.125) && peak.every(u => Math.abs(u - 0.15) < 0.003) && peakT.every((x, i) => Math.abs(x - starts[i] - 0.3) < 0.02),
    `each starts straight at ${first.map(u => (u * 100).toFixed(1)).join(' ')} %, peaks at ${peak.map(u => (u * 100).toFixed(1)).join(' ')} % 0.3 s in`);
  CHECK(Math.abs(armedT - 5) < 0.02 && F.phase() === 2 && F.motors().every(u => Math.abs(u - 0.1) < 0.005) && F.z() === 0,
    `armed ${armedT.toFixed(2)} s after Arm, all at ${F.motors().map(u => (u * 100).toFixed(0)).join(' ')} %, idling on the ground`);
}

// take off: on the accelerometer up to 0.5 m, the ToF from there, to 0.8 m without overshooting
let hover1, liftT1;
{
  F.mark(); F.set({ fly: 1 }); const t0 = F.B.drone.t;
  let top = 0, worstLean = 0, maxV = 0, tUp = -1, tTof = -1, tHold = -1, worstErr = 0;
  F.run(7, () => {
    const s = F.show(), t = F.B.drone.t - t0;
    top = Math.max(top, F.z()); worstLean = Math.max(worstLean, F.lean()); maxV = Math.max(maxV, F.B.drone.v[2]);
    if (tUp < 0 && F.z() > 0.01) tUp = t;
    if (tTof < 0 && F.saidAny(/rangefinder reads/)) tTof = t;
    if (tHold < 0 && s.holdState === 2) tHold = t;
    if (F.z() > 0.02) worstErr = Math.max(worstErr, Math.abs(s.height - F.z()));
  });
  const s = F.show(); hover1 = s.collective; liftT1 = tUp;
  CHECK(tUp > 0 && tUp < 2.5 && F.saidAny(/lifted off at throttle/), `off the ground ${f2(tUp)} s after Take off (the throttle up to 30 % at once, then 0.3 a second)`);
  CHECK(worstErr < 0.08, `its height on the accelerometer alone until the ToF reads (from 0.5 m): at most ${(worstErr * 100).toFixed(0)} cm off`);
  CHECK(s.phase === 5 && Math.abs(F.z() - 0.8) < 0.04 && top < 0.88 && maxV < 0.6,
    `at 0.8 m: ${f2(F.z())} m, the highest ${f2(top)} m, climbing at most ${f2(maxV)} m/s`);
  CHECK(worstLean < 3, `level all the way: at most ${worstLean.toFixed(1)}°`);
  CHECK(tHold > 0 && s.holdState === 2, `the Pi holds its place once the flow is good: ${f2(tHold)} s after Take off`);
}

// holding: still, then a push, then the sticks
{
  const p0 = [F.B.drone.p[0], F.B.drone.p[1]]; let moved = 0;
  F.run(3, () => { moved = Math.max(moved, Math.hypot(F.B.drone.p[0] - p0[0], F.B.drone.p[1] - p0[1])); });
  CHECK(moved < 0.05 && Math.abs(F.z() - 0.8) < 0.03, `held 3 s: moved ${(moved * 100).toFixed(0)} cm, at ${f2(F.z())} m`);
  F.B.drone.v[0] += 0.4; F.B.drone.v[2] -= 0.3; F.run(3);
  CHECK(Math.hypot(F.B.drone.p[0] - p0[0], F.B.drone.p[1] - p0[1]) < 0.1 && Math.abs(F.z() - 0.8) < 0.04,
    `pushed forward and down: back within ${(Math.hypot(F.B.drone.p[0] - p0[0], F.B.drone.p[1] - p0[1]) * 100).toFixed(0)} cm, at ${f2(F.z())} m`);

  const z0 = F.z(); F.set({ climb: 0.65 }); F.run(1); F.set({ climb: 0 }); const z1 = F.z(); F.run(2);
  CHECK(z1 - z0 > 0.2 && Math.abs(F.z() - z1) < 0.1 && Math.abs(F.B.drone.v[2]) < 0.05, `climb stick a second: up ${f2(z1 - z0)} m, then holds ${f2(F.z())} m`);
  F.set({ climb: -0.65 }); F.run(1); F.set({ climb: 0 }); F.run(2);
  CHECK(Math.abs(F.z() - z0) < 0.12, `and back down: ${f2(F.z())} m`);

  const x0 = F.B.drone.p[0]; F.set({ pitch: 0.65 }); F.run(2); F.set({ pitch: 0 }); const x1 = F.B.drone.p[0]; let back = 0;
  F.run(4, () => { back = Math.min(back, F.B.drone.p[0] - x1); });
  CHECK(x1 - x0 > 0.3 && Math.abs(F.B.drone.p[0] - x1) < 0.15 && back > -0.05 && F.show().holdState === 2 && Math.hypot(F.B.drone.v[0], F.B.drone.v[1]) < 0.05,
    `forward stick 2 s: ${f2(x1 - x0)} m forward, let go: it stops ${f2(F.B.drone.p[0] - x1)} m on and holds there (never back past where it was let go)`);
  const y0 = F.B.drone.p[1]; F.set({ roll: 0.65 }); F.run(2); F.set({ roll: 0 }); F.run(4);
  CHECK(y0 - F.B.drone.p[1] > 0.3, `right stick 2 s: ${f2(y0 - F.B.drone.p[1])} m right`);
  const yaw0 = F.B.drone.attitude().yaw; F.set({ yaw: 0.65 }); F.run(1.5); F.set({ yaw: 0 }); const yaw1 = F.B.drone.attitude().yaw; F.run(2);
  const turned = (yaw0 - yaw1) * D, drift = Math.abs(F.B.drone.attitude().yaw - yaw1) * D;
  CHECK(turned > 45 && drift < 8, `yaw stick 1.5 s: turned ${turned.toFixed(0)}° right, then holds that heading (${drift.toFixed(1)}° on)`);
  CHECK(F.show().guardCuts === 0, 'the oscillation guard left it alone through all of that');
}

// landing
{
  F.mark(); F.set({ fly: 0 }); let vLand = 0, prevZ = F.z(); const t0 = F.B.drone.t; let tDown = -1;
  F.run(8, () => { const z = F.z(); if (tDown < 0 && z <= 0 && prevZ > 0) tDown = F.B.drone.t - t0; if (z > 0) vLand = -F.B.drone.v[2]; prevZ = z; });
  CHECK(F.phase() === 2 && F.saidAny(/landed: idling/) && F.z() === 0 && F.motors().every(u => Math.abs(u - 0.1) < 0.005),
    `Take off off: landed ${f2(tDown)} s later and idles`);
  CHECK(vLand < 0.35, `touching down at ${f2(vLand)} m/s`);
}

// the second lift-off: quicker, the hover known
{
  F.mark(); F.set({ fly: 1 }); const t0 = F.B.drone.t; let tUp = -1, top = 0;
  F.run(6, () => { if (tUp < 0 && F.z() > 0.01) tUp = F.B.drone.t - t0; top = Math.max(top, F.z()); });
  CHECK(tUp > 0 && tUp < liftT1 - 0.4 && F.show().phase === 5 && top < 0.88,
    `the second lift-off: off the ground in ${f2(tUp)} s (the first ${f2(liftT1)} s), to ${f2(F.z())} m (highest ${f2(top)})`);
  F.set({ arm: 0 }); F.run(0.02);
  CHECK(F.phase() === 0 && F.B.sent.every(us => us === F.B.cfg.esc.min), 'Arm off in flight: the motors stop at once');
}

// a drift during lift-off (a breeze from the right as it leaves the ground), corrected with the stick on the way up
{
  const climbOut = stick => {
    const G = flightBench(); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 });
    const step0 = G.B.drone.step;
    G.B.drone.step = function (us, dt) { step0.call(this, us, dt); if (this.p[2] > 0 && this.p[2] < 0.7) this.v[1] += 0.4 * dt; };
    G.until(() => G.z() > 0.15, 4); const y0 = G.B.drone.p[1];
    if (stick) G.set({ roll: 0.5 });
    G.until(() => G.phase() === 5, 6); return { y: G.B.drone.p[1] - y0, ph: G.phase(), lean: G.B.drone.attitude().roll * D };
  };
  const no = climbOut(false), yes = climbOut(true);
  CHECK(yes.y < no.y - 0.1 && yes.ph === 5,
    `a breeze pushing it left on the way up: ${f2(no.y)} m left by the time it's up; with the stick right during the climb ${f2(yes.y)} m`);
}

// too heavy to lift: gives up and idles
{
  const G = flightBench({ bench: { mass: 0.7 } });
  G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6);
  CHECK(G.phase() === 2 && G.z() === 0 && G.saidAny(/no lift-off at throttle/), 'too heavy (0.7 kg): full throttle for 1.5 s, no lift-off, back to idle');
}

// no rangefinder at all: climbs on the accelerometer and the barometer, then lands
{
  const G = flightBench({ bench: { flow: { quality: 1, minRange: 9 } } });
  G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); let top = 0;
  G.run(16, () => { top = Math.max(top, G.z()); });
  CHECK(top < 1.3 && G.saidAny(/no height reading for/) && G.phase() === 2 && G.z() === 0,
    `no ToF and no camera: it climbed to ${f2(top)} m on the accelerometer and barometer, said so, and landed`);
}

// the oscillation guard: a drone whose loop is 15 ms slower (the default gains oscillate on it)
{
  const run = guard => {
    const G = flightBench(), q = [], step0 = G.B.drone.step;
    G.B.drone.step = function (us, dt) { q.push(us.slice()); step0.call(this, q.length > 15 ? q.shift() : us.map(() => 1070), dt); };
    G.set({ oscGuard: guard }); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6);
    let lean = 0; G.run(4, () => { lean = Math.max(lean, G.lean()); });
    return { G, lean, s: G.show() };
  };
  const off = run(0), on = run(1);
  CHECK(off.lean > 8 && off.s.oscR > 2, `15 ms slower, the guard off: it oscillates (${off.s.oscR.toFixed(1)} rad/s at ${off.s.oscHzR.toFixed(1)} Hz, ${off.lean.toFixed(0)}°)`);
  CHECK(on.lean < 2 && on.s.oscR < 0.3 && on.s.guardR < 0.9 && on.G.saidAny(/oscillation guard: roll swings/),
    `the guard on: it turned roll's gains to ${f2(on.s.guardR)} and flies level (${on.lean.toFixed(1)}°, ${on.s.oscR.toFixed(2)} rad/s)`);
  const H = flightBench(), q = [], step0 = H.B.drone.step;
  H.B.drone.step = function (us, dt) { q.push(us.slice()); step0.call(this, q.length > 5 ? q.shift() : us.map(() => 1070), dt); };
  H.run(0.5); H.set({ arm: 1 }); H.run(5.5); H.set({ fly: 1 }); H.run(6); H.mark(); H.set({ kd: 0.3 }); let late = 0;
  H.run(6, () => { if (H.B.drone.t > 0) late = H.show().oscR; });
  CHECK(H.saidAny(/oscillation guard: roll swings .* at (9|1\d)\./) && late < 0.3 && H.show().guardR < 1,
    `D turned up too far (0.3): a fast buzz, the guard takes D down most (D x${f2(H.show().guardR)}), ${late.toFixed(2)} rad/s after`);
}

console.log(fails ? `${fails} FAILED` : 'the flight program: ok');
process.exit(fails ? 1 : 0);
