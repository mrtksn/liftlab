// The flight program (defaults/programs/flight-pi.json, docs/flight-program.md) on the bench (js/fc-bench.js), with a
// rangefinder that reads from 0.12 m, about as the real drone's (8 cm standing; nothing to go by just above that). The Pi flies the flight (arming, the motor test,
// lift-off, the height, landing, auto-tune); the ESP32 keeps it level and safe. It fits both runtimes; calibrates;
// refuses to arm when it shouldn't; arms the motors individually or together; lifts off on the accelerometer, the
// ToF taking over at 0.5 m, to the lift-off height without overshooting; holds it and its place; the sticks
// climb, move and turn it, and a stick during lift-off corrects a drift; lands and idles; lifts off quicker the second
// time (the hover learnt); a drone too heavy to lift goes back to idle; with no ToF at all it flies on the barometer; Arm off stops
// the motors at once; the ESP32 comes down by itself when the Pi's program stops or the knobs stop coming, and flies on when it
// is back; a cable, a load, a silent IMU or a page gone never drop it; it all works
// with a delay on the link between the Pi and the ESP32; auto-tune finds its gains; the oscillation guard calms a
// drone that oscillates and leaves a good one alone; a compass holds the heading, and is ignored when it isn't to be
// believed.
//   node tools/test_flight_pi.js [2/4: the second quarter of it, to run side by side (tools/test.py)]
'use strict';
const { realDrone, onFeet, motorShake, rangeFault, roughAir, flightBench, D, frameGate, cameraTurned } = require('./flight_pi_bench.js');

let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const f2 = x => x.toFixed(2);
const [NTH, OF] = (process.argv[2] || '1/1').split('/').map(Number); let nPart = 0;
const part = f => { if (nPart++ % OF === NTH - 1) { const t = Date.now(); f(); if (process.env.TEST_TIMES) console.log(`     part ${nPart}: ${Date.now() - t} ms`); } };

// fits both runtimes
part(() => {
  const F = flightBench();
  const C = F.C, im = rtImage(C), pim = rtPiImage(C);
  CHECK(C.P.code.length <= RT_CODE_MAX && C.P.arenaSize <= RT_ARENA_MAX && !im.tooBig,
    `the flight controller's side within an ESP32-S3's runtime: ${C.P.code.length}/${RT_CODE_MAX} words, ${C.P.arenaSize}/${RT_ARENA_MAX} numbers, ${im.bytes} bytes`);
  CHECK(!pim.tooBig && C.pi.P.code.length <= RT_PI_CODE_MAX && C.pi.P.arenaSize <= RT_PI_ARENA_MAX,
    `the Pi's side within its runtime: ${C.pi.P.code.length}/${RT_PI_CODE_MAX} words, ${pim.bytes}/${RT_PI_IMG_MAX} bytes`);
  CHECK(C.panel.knobs.length <= RT_KNOB_MAX && C.panel.show.length <= RT_SHOW_MAX && C.pi.layout.sets.length <= RT_OUT_MAX,
    `${C.panel.knobs.length} knobs, ${C.panel.show.length} values shown, the Pi sets ${C.pi.layout.sets.length}`);
  CHECK(C.P.code.length < RT_CODE_MAX - 25, `the ESP32 has room to spare: ${RT_CODE_MAX - C.P.code.length} words free`);
  const pilot = Object.fromEntries(C.panel.knobs.filter(k => k.pilot).map(k => [k.pilot, k.name]));
  const sticks = Object.fromEntries(C.panel.knobs.filter(k => k.stick).map(k => [k.stick, k.name]));
  CHECK(pilot.arm === 'arm' && pilot.fly === 'fly' && pilot.hold === 'stop' && ['climb', 'roll', 'pitch', 'yaw'].every(k => sticks[k] === k),
    `the simulator's controls reach it: Arm, Take off and Hold (${JSON.stringify(pilot)}), the sticks (${Object.keys(sticks).join(', ')})`);
});

// Exercise the same selectors the Motor Test panel sends, including All and release.
part(() => {
  const B = flightBench({ calibrated: false });
  const knob = role => B.C.panel.knobs.find(k => k.test === role).name;
  const motor = knob('motor'), throttle = knob('throttle');
  // Normalized throttle hides the difference between a stop pulse and the start of the running range.
  const stopped = () => B.B.sent.every(us => us === B.consts.escStop);
  B.run(0.1);
  for (let n = 1; n <= 5; n++) {
    B.set({ [motor]: n, [throttle]: 0.15 });
    B.run(0.02);
    CHECK(B.B.sent.every((us, i) => n === 5 || n === i + 1 || us === B.consts.escStop),
      'every unselected output stays at the stop pulse');
    CHECK(B.motors().every((u, i) => Math.abs(u - (n === 5 || n === i + 1 ? 0.15 : 0)) < 0.002),
      `disarmed motor test selection ${n}`);
    B.set({ [motor]: 0 });
    B.run(0.01);
    CHECK(stopped(), 'release stops all outputs');
  }
  CHECK(B.saidAny(/motor test start command/) && B.saidAny(/motor test stop command/), 'test transitions reach the console');
  B.set({ [motor]: 1, arm: 1 });
  B.run(0.02);
  CHECK(stopped() && B.saidAny(/release Motor Test first/), 'Arm and Motor Test exclude each other');
  B.set({ arm: 0 });
  B.run(0.02);
  CHECK(stopped(), 'a held test cannot restart on disarm');
});

// calibration, then arming refused while it shouldn't
part(() => {
  const F = flightBench({ calibrated: false });
  F.run(0.3); F.set({ arm: 1 }); F.run(0.2);
  CHECK(F.phase() === -2 && F.saidAny(/arm refused: calibrate first/), 'not calibrated: arming refused, phase -2 (Set level next)');
  F.set({ arm: 0 }); F.run(0.1); F.press('setLevel');
  const c = 0.5, s = Math.sqrt(3) / 2; F.B.cfg.imu = [c, 0, s, 0, 1, 0, -s, 0, c]; F.run(0.2); F.press('setNose');
  F.B.cfg.imu = [1, 0, 0, 0, 1, 0, 0, 0, 1]; F.run(1);
  CHECK(F.phase() === 0 && F.saidAny(/calibrated .*put these into the constants: levelZ/), 'Set level, then Set nose up: calibrated, and it says what to keep in the constants');
  // a Set level on its own (a slip, or a new calibration begun) leaves the calibration it has flying
  F.mark(); F.press('setLevel'); F.run(0.2);
  CHECK(F.phase() === 0 && F.saidAny(/calibration it has flies until then/), 'Set level again: still calibrated until Set nose up completes the new one');
  F.mark(); F.press('setNose'); F.run(0.2);
  CHECK(F.saidAny(/lift the nose 30 to 70/) && F.phase() === 0, 'Set nose up while level: refused, the old calibration still on');
  F.mark(); F.set({ fly: 1 }); F.run(0.1); F.set({ arm: 1 }); F.run(0.2);
  CHECK(F.phase() === 0 && F.saidAny(/Take off is on/), 'Take off on while arming: refused');
  F.set({ arm: 0, fly: 0 }); F.run(0.1); F.mark(); F.set({ arm: 1 }); F.run(0.2);
  CHECK(F.phase() === 1, 'then it arms');
  // Arm with Run (the drone card does both): the Pi waits for the flight controller's telemetry to say it runs
  F.set({ arm: 0 }); F.run(0.1); F.B.ctl('panic'); F.run(0.1); F.mark();
  F.set({ arm: 1 }); F.run(0.02); F.B.ctl('clear'); F.run(0.2);
  CHECK(F.phase() === 1 && !F.saidAny(/arm refused/), 'Arm together with Run: it waits for the flight controller to run, then arms');
  F.set({ arm: 0 }); F.run(0.1); F.B.ctl('panic'); F.mark(); F.set({ arm: 1 }); F.run(0.7);
  CHECK(F.phase() === 0 && F.saidAny(/arm refused: the flight controller is not running/), 'Arm while it stays panicked: refused after half a second, and says why');
});

// Each idle transition takes effect within one step of the Pi (10 ms) and goes straight to idle on all four, never
// through a stop pulse (a single one can disappear between telemetry frames).
part(() => {
  const B = flightBench();
  const idleUs = B.consts.escMin + B.consts.idle * (B.consts.escMax - B.consts.escMin);
  const atIdle = () => B.phase() === 2 && B.B.sent.every(us => Math.abs(us - idleUs) < 0.01);
  // one step of the Pi; whether an output stopped on the way
  const step = () => { let stopped = false; B.run(0.01, () => { if (B.B.sent.some(us => us === B.consts.escStop)) stopped = true; }); return stopped; };
  B.run(0.5);
  B.set({ arm: 1, sequential: 0 });
  B.run(1.2);
  B.set({ fly: 1 });
  B.run(1);
  CHECK(atIdle(), 'Take off during startup cannot queue lift-off');
  B.set({ fly: 0 });
  step();
  B.set({ fly: 1 });
  B.run(0.03);
  CHECK(B.phase() === 3, 'a fresh Take off after idle starts lift-off');
  B.set({ fly: 0 });
  const s1 = step();
  CHECK(atIdle() && !s1, 'cancelling lift-off commands idle within a step, never a stop pulse');
  B.set({ arm: 0 });
  B.run(0.5);
  B.set({ arm: 1 });
  B.run(1.2);
  B.set({ manual: 1, throttle: 0.65 });
  B.run(1);
  CHECK(atIdle(), 'Manual during startup cannot queue high throttle');
  B.set({ manual: 0 });
  step();
  B.set({ manual: 1 });
  step();
  CHECK(atIdle() && B.saidAny(/manual refused/), 'Manual checks throttle again on entry');
  B.set({ throttle: 0 });
  step();
  CHECK(atIdle(), 'lowering throttle alone cannot activate a refused Manual request');
  B.set({ manual: 0 });
  step();
  B.set({ manual: 1 });
  step();
  CHECK(B.phase() === 7, 'fresh Manual at low throttle works');
  B.set({ manual: 0 });
  const s2 = step();
  CHECK(atIdle() && !s2, 'leaving Manual commands idle within a step, never a stop pulse');
});
part(() => {
  const B = flightBench();
  B.run(0.5);
  const sensors = B.B.drone.sensors.bind(B.B.drone);
  B.B.drone.sensors = (...args) => {
    const sample = sensors(...args);
    sample[7] = 0; // imuOk
    return sample;
  };
  B.run(0.1);
  B.set({ arm: 1 });
  let spun = false;
  B.run(B.consts.escArm + 0.3, () => { if (B.B.sent.some(us => us !== B.consts.escStop)) spun = true; });   // (asked for once the ESCs had their stop pulse)
  CHECK(!spun && B.phase() === 0 && B.saidAny(/motors stopped: stale IMU/) && B.saidAny(/the flight controller stopped the motors/),
    'a stale IMU: the ESP32 never starts a motor and says why, and the Pi disarms');
});

// Every press that can't be done is answered: "... refused: why" (LiftLab says it and turns the switch back off)
part(() => {
  const B = flightBench();
  B.run(0.5);
  const tap = (name, why, what, left = name) => {
    B.mark(); B.set({ [name]: 1 }); B.run(0.1);
    CHECK(B.saidAny(why), what);
    B.set({ [left]: 0 }); B.run(0.1);
  };
  tap('fly', /take off refused: first Arm/, 'Take off, disarmed: refused, and said');
  tap('manual', /manual refused: only once armed/, 'Manual, disarmed: refused');
  for (const b of ['stop', 'turn', 'forward', 'sideways']) tap(b, /command refused: fly first/, `${b}, not flying: refused`);
  tap('holdPosition', /hold refused: fly first/, 'Hold position, not flying: refused');
  tap('autotune', /autotune refused: fly first/, 'Auto-tune, not flying: refused');
  tap('setNose', /nose up refused/, 'Set nose up before Set level: refused');
  B.set({ arm: 1 }); B.run(B.consts.escArm + 0.1);
  tap('fly', /take off refused: still arming/, 'Take off while it arms: refused, and said');
  tap('manual', /manual refused: still arming/, 'Manual while it arms: refused');
  tap('setLevel', /calibration refused/, 'Set level while it arms: refused');
  for (let k = 0; k < 100 && B.phase() === 1; k++) B.run(0.1);
  CHECK(B.phase() === 2, 'armed');
  B.mark(); B.run(1); CHECK(B.phase() === 2 && !B.saidAny(/refused/), 'nothing queued from the refused presses');
  B.set({ manual: 1 }); B.run(0.1);
  tap('fly', /take off refused: first Arm, with Manual off/, 'Take off on the manual throttle: refused');
  CHECK(B.phase() === 7, 'it stays on the manual throttle'); B.set({ manual: 0 }); B.run(0.1);
  B.mark(); B.set({ fly: 1 }); B.run(0.05);
  CHECK(B.phase() === 3 && B.saidAny(/lifting off/) && !B.saidAny(/refused/), 'armed: Take off lifts off');
  tap('manual', /manual refused/, 'Manual in flight: refused'); CHECK(B.phase() >= 3, 'and it flies on');
});

// Longer ramps must extend the sequence. Changing the switch takes effect on the next arm.
part(() => {
  const B = flightBench({ constants: { armUp: 0.7, armDown: 0.5, armWait: 0.4 } });
  B.run(0.5);
  B.set({ arm: 1 });
  B.run(1.4);
  B.set({ sequential: 0 });
  B.run(1.1);
  CHECK(Math.abs(B.motors()[0] - 0.1) < 0.005 && B.motors().slice(1).every(u => u < 0.005),
    'motor one waits at idle through the extended cycle');
  B.run(0.2);
  CHECK(B.motors()[1] > 0.12, 'motor two starts after the wait');
  B.set({ arm: 0 });
  B.run(0.1);
  CHECK(B.phase() === 0 && B.motors().every(u => u <= 0), 'disarming interrupts startup');
  CHECK(B.saidAny(/received Sequential arming .*Arm 0/) && B.saidAny(/arming: Sequential ON/) &&
    B.saidAny(/disarmed: Arm switched off/) && B.saidAny(/stop command for every motor, previous phase 1/),
    'the console confirms the switch change and explains the interrupted startup');
  B.mark();
  B.set({ arm: 1 });
  B.run(1.35);
  CHECK(B.motors().every(u => Math.abs(u - 0.135) < 0.003), 'all four ramp up together on rearm');
  B.run(0.6);
  CHECK(B.motors().every(u => Math.abs(u - 0.125) < 0.003), 'all four ramp down together');
  B.run(0.55);
  CHECK(B.phase() === 1 && B.motors().every(u => Math.abs(u - 0.1) < 0.003), 'all four wait at idle');
  B.run(0.2);
  CHECK(B.phase() === 2, 'simultaneous startup finishes after one cycle');
  const events = B.said().filter(line => /^pi: motor [1-4] /.test(line));
  CHECK(B.saidAny(/arming: Sequential OFF/) && events.length === 12 && [1, 2, 3, 4].every(i =>
    ['start', 'ramp down', 'idle'].every(stage => events.some(line => line.startsWith(`pi: motor ${i} ${stage} command, us `)))),
    'each motor reports its three pulse commands once in simultaneous mode');
});

// arming: a second at the ESC stop pulse, then each motor in a 1 s slot of its own: straight to 12 % (1.2 x idle: no
// trickle an ESC can't start a motor on), up to 15 % (1.5 x idle), back to 10 %, idling while the next one starts
part(() => {   // (one flight: these follow one another)
const F = flightBench();
F.run(0.5); F.set({ arm: 1 });
{
  const t0 = F.B.drone.t, starts = [null, null, null, null], first = [0, 0, 0, 0], peak = [0, 0, 0, 0], peakT = [0, 0, 0, 0];
  let early = 0, overlap = 0, armedT = -1, waitingStopped = true;
  F.run(5.5, () => {
    const t = F.B.drone.t - t0, m = F.motors();
    m.forEach((u, i) => {
      if (u > 0.005 && starts[i] == null) { starts[i] = t; first[i] = u; }
      if (starts[i] == null && F.B.sent[i] !== F.consts.escStop) waitingStopped = false;
      if (u > peak[i]) { peak[i] = u; peakT[i] = t; }
    });
    if (t < 0.99) early = Math.max(early, ...m);
    // another motor off idle while one is starting: their starts overlap
    overlap = Math.max(overlap, m.filter(u => u > 0.1 + 0.005).length);
    if (armedT < 0 && F.phase() === 2) armedT = t;
  });
  const gaps = starts.slice(1).map((x, i) => x - starts[i]);
  CHECK(waitingStopped, 'ESC hold and motors waiting their turn use the exact stop pulse');
  const events = F.said().filter(line => /^pi: motor [1-4] /.test(line));
  CHECK(events.length === 12 && events.every((line, i) => line.startsWith(`pi: motor ${1 + Math.floor(i / 3)} ${['start', 'ramp down', 'idle'][i % 3]} command`)),
    'sequential logs finish each motor before reporting the next start');
  CHECK(early < 0.005 && Math.abs(starts[0] - 1) < 0.02 && gaps.every(g => Math.abs(g - 1) < 0.01) && overlap <= 1,
    `arming: a second at the ESC stop pulse, then the motors start at ${starts.map(x => x.toFixed(2)).join(', ')} s, 1 s apart, one at a time`);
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
  CHECK(worstErr < 0.22, `its height on the accelerometer and a barometer as noisy as the real one until the ToF reads (from 0.2 m): at most ${(worstErr * 100).toFixed(0)} cm off`);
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
  CHECK(z1 - z0 > 0.4 && Math.abs(F.z() - z1) < 0.25 && Math.abs(F.B.drone.v[2]) < 0.05, `climb stick a second: up ${f2(z1 - z0)} m, then holds ${f2(F.z())} m`);
  F.set({ climb: -0.65 }); F.run(1); F.set({ climb: 0 }); F.run(2);
  CHECK(Math.abs(F.z() - z0) < 0.15, `and back down: ${f2(F.z())} m`);

  const x0 = F.B.drone.p[0]; F.set({ pitch: 0.65 }); F.run(2); F.set({ pitch: 0 }); const x1 = F.B.drone.p[0]; let back = 0;
  F.run(4, () => { back = Math.min(back, F.B.drone.p[0] - x1); });
  CHECK(x1 - x0 > 3 && Math.abs(F.B.drone.p[0] - x1) < 1.1 && back > -0.05 && F.show().holdState === 2 && Math.hypot(F.B.drone.v[0], F.B.drone.v[1]) < 0.05,
    `forward stick 2 s: ${f2(x1 - x0)} m forward, let go: it stops ${f2(F.B.drone.p[0] - x1)} m on and holds there (never back past where it was let go)`);
  const y0 = F.B.drone.p[1]; F.set({ roll: 0.65 }); F.run(2); F.set({ roll: 0 }); F.run(4);
  CHECK(y0 - F.B.drone.p[1] > 0.9, `right stick 2 s: ${f2(y0 - F.B.drone.p[1])} m right`);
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
  CHECK(F.phase() === 0 && F.B.sent.every(us => us === F.consts.escStop), 'Arm off in flight: the motors stop at once');
}
});

// a drift during lift-off (a breeze from the right as it leaves the ground), corrected with the stick on the way up
part(() => {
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
});

// too heavy to lift: gives up and idles
part(() => {
  const G = flightBench({ bench: { mass: 0.7 } });
  G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6);
  CHECK(G.phase() === 2 && G.z() === 0 && G.saidAny(/no lift-off at throttle/), 'too heavy (0.7 kg): full throttle for 1.5 s, no lift-off, back to idle');
});

// no rangefinder at all: climbs on the accelerometer and the barometer, flies on with them, and lands when told
part(() => {
  for (const [what, gone] of [['no ToF and no camera', 0], ['both gone in flight', 1]]) {
    const G = flightBench(gone ? {} : { bench: { flow: { quality: 1, minRange: 9 } } });
    G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); if (gone) G.B.drone.cfg.flow.minRange = 9; let top = 0, low = 9;
    G.run(60, () => { top = Math.max(top, G.z()); low = Math.min(low, G.z()); }); const ph = G.phase(); G.set({ fly: 0 }); let hit = 0;
    G.run(25, () => { if (G.z() > 0) hit = -G.B.drone.v[2]; });
    CHECK(ph === 5 && top < 1.9 && low > 0.4 && G.saidAny(/no height reading for/) && G.phase() === 2 && G.z() === 0 && hit < 0.5,
      `${what}: a minute on the accelerometer and barometer, between ${f2(low)} and ${f2(top)} m, said so; told to, it lands at ${f2(hit)} m/s`);
  }
});

// the rangefinder wrong for a moment, gone for a moment, or over something else than the floor: it keeps its height and
// its throttle (it took a jump for a climb, cut the throttle to 60 % of the hover and fell, or shot up)
part(() => {
  const cases = [['0.6 m too far for 0.1 s', (r, t) => t < 0.1 ? r + 0.6 : r], ['0.6 m too far for 0.5 s', (r, t) => t < 0.5 ? r + 0.6 : r], ['0.6 m too far for a second', (r, t) => t < 1 ? r + 0.6 : r],
    ['1.4 m too far for a second', (r, t) => t < 1 ? r + 1.4 : r], ['0.4 m too near for a second', (r, t) => t < 1 ? r - 0.4 : r], ['a box of 0.35 m under it for 2 s', (r, t) => t < 2 ? r - 0.35 : r], ['a box of 0.22 m', (r, t) => t < 2 ? r - 0.22 : r], ['a box of 0.15 m', (r, t) => t < 2 ? r - 0.15 : r],
    ['past a table\'s edge, the floor 0.5 m lower', r => r + 0.5], ['nothing for 0.6 s', (r, t) => t < 0.6 ? 0 : r], ['nothing for 2 s, then 0.25 m off for 0.5 s', (r, t) => t < 2 ? 0 : t < 2.5 ? r + 0.25 : r], ['each third reading 0.5 m off', (r, t) => Math.round(t * 10) % 3 === 0 ? r + 0.5 : r], ['0 and right by turns', (r, t) => t < 3 && Math.floor(t / 0.2) % 2 ? 0 : r]];
  for (const [what, fn] of cases) {
    const G = flightBench(); G.run(0.5); G.set({ arm: 1, liftHeight: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(9);
    const z = G.z(), hover = G.show().collective; let lo = 1, hi = 0, dz = 0, v = 0; rangeFault(G.B, fn);
    G.run(6, () => { const s = G.show(); lo = Math.min(lo, s.collective); hi = Math.max(hi, s.collective); dz = Math.max(dz, Math.abs(G.z() - z)); v = Math.max(v, Math.abs(G.B.drone.v[2])); });
    CHECK(G.phase() === 5 && lo > 0.78 * hover && hi < 1.25 * hover && dz < (/1.4 m/.test(what) ? 0.45 : 0.3) && v < 0.55, `the rangefinder: ${what}: within ${f2(dz)} m, at most ${f2(v)} m/s, the throttle ${f2(lo)} to ${f2(hi)} (hover ${f2(hover)})`);
  }
  // and whatever it takes its climb rate for, it doesn't drop: the throttle down at most by C.pushDown (here it is
  // pushed up for real, which the accelerometer feels)
  const K = flightBench(); K.run(0.5); K.set({ arm: 1, liftHeight: 1.2 }); K.run(5.5); K.set({ fly: 1 }); K.run(9);
  const hover = K.show().collective, D = K.B.drone, step = D.step; let lo = 1, top = 0, n = 0;
  D.step = function (us, dt) { step.call(this, us, dt); if (n++ < 200) { this.v[2] += 5 * dt; this.a[2] += 5; } };
  K.run(7, () => { lo = Math.min(lo, K.show().collective); top = Math.max(top, K.z()); });
  CHECK(lo > 0.6 * hover && Math.abs(K.z() - 1.2) < 0.05, `pushed up at 5 m/s² for 0.2 s: the throttle goes down to ${f2(lo)} (hover ${f2(hover)}), up to ${f2(top)} m, and back at ${f2(K.z())} m`);
});

// How sure it is of where it is: calm, it flies on without the camera for seconds; pushed, or thrown about by a stick, it
// soon doesn't know any more, and says so. (On the old program the stalls of a real flight, 2026-12-15, made it lose its
// place again and again: any gap over 0.1 s did.)
part(() => {
  const up = (wind, k = {}) => { const G = flightBench({ piLag: 0.03, bench: { lag: 0.05 } }), air = roughAir(G.B, { seed: 77, wind }); G.run(0.5); G.set({ arm: 1, liftHeight: 1, ...k }); G.run(5.5); G.set({ fly: 1 }); G.run(10); air.on = true; G.run(4); G.mark(); return G; };
  const lost = (G, s) => { const t0 = G.B.drone.t, t = G.until(() => G.show().holdState !== 2, s); return t < 0 ? Infinity : t - t0; };
  const stray = (G, s) => { const D = G.B.drone, p = [...D.p]; let far = 0; G.run(s, () => { far = Math.max(far, Math.hypot(D.p[0] - p[0], D.p[1] - p[1])); }); return far; };
  for (const [what, wind, most] of [['calm air', 0.05, 0.3], ['a draught', 0.35, 0.7]]) {
    const G = up(wind); frameGate(G.B, t => { const x = t % 2.5; return x < 0.22 || (x > 0.4 && x < 0.55) || (x > 1.2 && x < 1.45); });
    const far = stray(G, 28); CHECK(far < most && !G.saidAny(/hold lost/), `${what}, the camera held up 0.15 to 0.25 s three times in 2.5 s: it keeps its place, within ${(100 * far).toFixed(0)} cm over 28 s`);
  }
  let G = up(0.05); frameGate(G.B, () => true); const sure0 = G.show().holdSure, calm = lost(G, 8), far = stray(G, 3);
  CHECK(sure0 > 0.8 && calm > 2 && calm < 4 && G.saidAny(/hold lost: its speed may be off/) && far < 1.6, `the camera gone in calm air: it holds on for ${f2(calm)} s (${(100 * sure0).toFixed(0)} % sure before), then says it's lost; ${(100 * far).toFixed(0)} cm on in the 3 s after`);
  G = up(0.05); let shut = true; frameGate(G.B, () => shut); lost(G, 8); shut = false; G.until(() => G.show().holdState === 2, 3); G.run(0.3);
  CHECK(G.show().holdState === 2, 'and holds again as soon as the camera is back');
  G = up(0.05); frameGate(G.B, () => true); G.set({ pitch: 1 }); const stick = lost(G, 4);
  G = up(0.05); frameGate(G.B, () => true); G.run(0.5); const D = G.B.drone, step = D.step; let n = 0; D.step = function (us, dt) { step.call(this, us, dt); if (n++ < 150) { this.v[0] += 5 * dt; this.a[0] += 5; } }; const push = lost(G, 4);
  CHECK(stick < 1.2 && push < 0.4, `without the camera and leaning hard: lost after ${f2(stick)} s; pushed: ${f2(push)} s`);
  // the rangefinder silent for a second: the last distance and the climb since do
  G = up(0.05); rangeFault(G.B, (r, t) => t < 1 ? 0 : r); const gap = stray(G, 3); CHECK(gap < 0.2 && !G.saidAny(/hold lost/), `no distance for a second: it keeps its place (${(100 * gap).toFixed(0)} cm)`);
  // the camera mounted another way than the design says: every correction would go sideways
  G = flightBench({ piLag: 0.03 }); roughAir(G.B, { seed: 5, noise: 0.02 }).on = true; cameraTurned(G.B); G.run(0.5); G.set({ arm: 1, liftHeight: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6); G.set({ pitch: 0.6 }); G.run(1); G.set({ pitch: -0.6 }); G.run(1); G.set({ pitch: 0 }); G.run(3);
  CHECK(G.saidAny(/as if the camera were turned (-?90|180)/) && G.show().holdState === 4 && G.phase() === 5, 'the camera turned 90°: it says so, shows it (4), and holds no place by it');
});

// The sticks move a spot and the drone goes after it, leaning as far as that takes. Soft level gains don't slow it: a lean
// asked for is pushed (C.leanQuick), without that it needed a second to lean, and flew slower to be able to stop
part(() => {
  const go = k => { const G = flightBench({ piLag: 0.03, bench: { lag: 0.05 } }), D = G.B.drone; G.run(0.5); G.set({ arm: 1, liftHeight: 1, ...k }); G.run(5.5); G.set({ fly: 1 }); G.until(() => G.show().holdState === 2 && G.phase() === 5, 15); G.run(2);
    const t0 = D.t; let quick = Infinity, top = 0, lean = 0; G.set({ pitch: 1 }); G.run(2, () => { const v = D.v[0]; if (quick === Infinity && v > 1) quick = D.t - t0; top = Math.max(top, v); lean = Math.max(lean, G.lean()); });
    G.set({ pitch: 0 }); const x = D.p[0]; let far = 0; G.run(5, () => { far = Math.max(far, D.p[0] - x); }); return { quick, top, lean, far, end: Math.hypot(D.v[0], D.v[1]), G }; };
  const a = go({}), soft = go({ agility: 1 }), slow = go({ kp: 0.06, ki: 0.1, kd: 0.07 });
  CHECK(a.quick < 0.6 && a.top > 3.4 && a.lean > 24 && a.lean < 36 && a.far < 2.2 && a.end < 0.1 && a.G.show().guardCuts === 0, `forward at full stick: 1 m/s in ${f2(a.quick)} s, ${f2(a.top)} m/s, leaning ${a.lean.toFixed(0)}°; let go it stops ${f2(a.far)} m on`);
  CHECK(soft.quick > 1.4 * a.quick && soft.lean < 0.8 * a.lean, `agility 1: 1 m/s in ${f2(soft.quick)} s, leaning ${soft.lean.toFixed(0)}°`);
  CHECK(slow.quick < 0.8 && slow.top > 3 && slow.far < 2.2 && slow.end < 0.1 && slow.G.phase() === 5, `soft level gains (P 0.06, D 0.07): 1 m/s in ${f2(slow.quick)} s, ${f2(slow.top)} m/s; let go it stops ${f2(slow.far)} m on`);
  // a cable that carries half its weight up to 0.7 m: the hover throttle learned at lift-off is far too low
  const G = flightBench({ bench: { lag: 0.05 } }), D = G.B.drone, step = D.step; D.step = function (us, dt) { step.call(this, us, dt); if (this.p[2] > 0 && this.p[2] < 0.7) { this.v[2] += 5 * dt; this.a[2] += 5; } };
  G.run(0.5); G.set({ arm: 1, liftHeight: 1.7 }); G.run(5.5); G.set({ fly: 1 }); G.run(12);
  CHECK(Math.abs(G.z() - 1.7) < 0.05 && !G.saidAny(/does not climb/), `half its weight on a cable at lift-off: it finds the throttle and climbs to ${f2(G.z())} m all the same`);
});

// the hold itself, as in a room: the camera's frames late and noisy, the link slow, the level 1.2° off, a draught. It
// stays on its spot (it stood 27 cm off it and wandered 26 cm before it had an I and its own speed estimate)
part(() => {
  const L = 0.021, level = { levelZ: [-Math.sin(L), 0, Math.cos(L)], levelX: [Math.cos(L), 0, Math.sin(L)] };
  const hold = (k, bench, seed, lag = 0.03) => {
    const G = flightBench({ constants: level, piLag: lag, bench }), D = G.B.drone, air = roughAir(G.B, { seed }); G.run(0.5); G.set({ arm: 1, liftHeight: 1, ...k }); G.run(5.5); G.set({ fly: 1 }); G.run(8); air.on = true; G.run(8);
    let n = 0, off = [0, 0], d2 = 0; const at = [];
    G.run(15, () => { const s = G.show(); n++; off[0] += s.forwardM; off[1] += s.leftM; at.push([D.p[0], D.p[1]]); });
    const m = [0, 1].map(i => at.reduce((a, p) => a + p[i], 0) / n); for (const p of at) d2 += (p[0] - m[0]) ** 2 + (p[1] - m[1]) ** 2;
    air.on = false; G.run(6); const x0 = D.p[0], t0 = D.t; let past = 0, back = 0; D.v[0] += 0.6;
    G.run(6, () => { const x = D.p[0] - x0; past = Math.min(past, x); if (Math.abs(x) > 0.06) back = D.t - t0; });
    return { off: Math.hypot(...off) / n, rms: Math.sqrt(d2 / n), past: -past, back, phase: G.phase() };
  };
  for (const [what, bench, lag] of [['', { lag: 0.05 }, 0.03], [', slow motors', { lag: 0.08 }, 0.03], [', a slow link', { lag: 0.05 }, 0.04]]) {
    const R = [77, 154].map(seed => hold({}, bench, seed, lag)), w = k => Math.max(...R.map(r => r[k]));
    CHECK(R.every(r => r.phase === 5) && w('off') < 0.08 && w('rms') < 0.22 && w('past') < 0.15 && w('back') < 6, `position hold in a draught${what}: ${(100 * w('off')).toFixed(0)} cm off its spot, wandering ${(100 * w('rms')).toFixed(0)} cm; shoved at 0.6 m/s: back in ${f2(w('back'))} s, ${(100 * w('past')).toFixed(0)} cm past`);
  }
  // on auto-tuned gains the level loop answers slower: the hold softens itself (it swung up at 2 Hz by itself), says so
  {
    const G = flightBench({ piLag: 0.015, constants: { rollP: 0.389, rollI: 3.9, rollD: 0.065, pitchP: 0.75, pitchI: 7.26, pitchD: 0.148 } }), air = roughAir(G.B, { seed: 77 });
    G.run(0.5); G.set({ arm: 1, liftHeight: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); air.on = true; G.run(5); let lean = 0; G.run(15, () => { lean = Math.max(lean, G.lean()); }); air.on = false; G.run(8); let still = 0; G.run(3, () => { still = Math.max(still, G.lean()); });
    CHECK(G.phase() === 5 && lean < 14 && still < 3 && G.saidAny(/softer than its sliders/), `on auto-tuned gains: it leans ${lean.toFixed(1)}° at most in the draught, ${still.toFixed(1)}° once it's gone, and says it holds softer`);
  }
  const soft = hold({ holdP: 1.5, holdI: 0, holdD: 2 }, { lag: 0.05 }, 77), firm = hold({}, { lag: 0.05 }, 77);
  CHECK(firm.rms < 0.8 * soft.rms && firm.off < 0.5 * soft.off, `its sliders do it: wandering ${(100 * soft.rms).toFixed(0)} cm with hold P 1.5, I 0, D 2; ${(100 * firm.rms).toFixed(0)} cm as they start`);
});

// the sticks' strength: the sliders stickSpeed, stickTilt, stickClimb and stickTurn, moved while it flies
part(() => {
  const up = (k = {}) => { const G = flightBench(); G.set(k); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); G.mark(); return G; };
  const spd = G => Math.hypot(G.B.drone.v[0], G.B.drone.v[1]);
  {
    const G = up({ stickClimb: 0.3 }); G.set({ climb: 1 }); G.run(1); const v0 = G.B.drone.v[2], thr0 = G.show().collective; G.set({ stickClimb: 1.2 }); let thr = 0, v = 0; G.run(0.5, () => { thr = Math.max(thr, G.show().collective); v = Math.max(v, G.B.drone.v[2]); });
    CHECK(v0 > 0.2 && v0 < 0.42 && v > 0.85 && thr > thr0 + 0.08, `Climb held, stickClimb moved from 0.3 to 1.2: from ${f2(v0)} to ${f2(v)} m/s within half a second (throttle ${f2(thr0)} to ${f2(thr)})`);
    G.set({ climb: 0 }); G.run(3); CHECK(Math.abs(G.B.drone.v[2]) < 0.05 && G.phase() === 5, 'let go: it holds');
  }
  {
    const G = up({ stickSpeed: 0.5 }); G.set({ pitch: 1 }); G.run(2.5); const v0 = spd(G); G.set({ stickSpeed: 2 }); G.run(2.5); const v1 = spd(G);
    CHECK(v0 > 0.3 && v0 < 0.75 && v1 > 1.6 && v1 < 2.6, `Forward held, stickSpeed moved from 0.5 to 2: from ${f2(v0)} to ${f2(v1)} m/s`);
  }
  {
    const lean = k => { const G = up({ stickSpeed: 3, ...k }); let m = 0; G.set({ pitch: 1 }); G.run(1.5, () => { m = Math.max(m, G.lean()); }); return m; }, a = lean({ stickTilt: 8 }), b = lean({ stickTilt: 25 });
    CHECK(a < 12 && b > 20 && b < 32, `stickTilt 8 leans it at most ${f2(a)} deg, 25 ${f2(b)}`);
  }
  {
    const G = up({ stickTurn: 180 }), a0 = G.show().heading; G.set({ yaw: 1 }); G.run(1.5); G.set({ yaw: 0 }); G.run(2); const a = G.show().heading - a0;
    CHECK(a > 190 && a < 300 && !G.saidAny(/yaw runs away/), `stickTurn 180: ${a.toFixed(0)} deg in 1.5 s, and nothing takes it for a runaway`);
  }
  {
    const most = { stickSpeed: 3, stickTilt: 25, stickClimb: 1.5, stickTurn: 180 }, G = up(most); let top = 0, low = 9, tilt = 0; const see = () => { top = Math.max(top, G.z()); low = Math.min(low, G.z()); tilt = Math.max(tilt, G.lean()); };
    G.set({ climb: 1, pitch: 1, yaw: 0.5 }); G.run(3, see); G.set({ climb: -1, pitch: -1, roll: 1, yaw: 0 }); G.run(3, see); G.set({ climb: 0, pitch: 0, roll: 0 }); G.run(5, see); const p = G.B.drone.p.slice(); G.run(2);
    CHECK(G.phase() === 5 && top < 2.15 && low > 0.5 && tilt < 40 && G.show().holdState === 2 && Math.hypot(G.B.drone.p[0] - p[0], G.B.drone.p[1] - p[1]) < 0.1,
      `all four at their most, all the sticks at once: between ${f2(low)} and ${f2(top)} m, leaning ${f2(tilt)} deg at most, then it holds`);
    const W = flightBench({ bench: { thrustMax: 1.0 } }); W.set(most); W.run(0.5); W.set({ arm: 1 }); W.run(5.5); W.set({ fly: 1 }); W.run(8); let m = 0, lo = 9; W.set({ climb: 1, pitch: 1 }); W.run(2, () => { m = Math.max(m, W.lean()); lo = Math.min(lo, W.z()); }); W.set({ climb: 0, pitch: 0 }); W.run(4, () => { lo = Math.min(lo, W.z()); });
    CHECK(W.phase() === 5 && m < 45 && lo > 0.6, `the same on a drone with little thrust to spare: it keeps level control (${f2(m)} deg at most, lowest ${f2(lo)} m)`);
  }
});

// the page quiet in flight (the tab closed, Wi-Fi gone). The Pi covers (the panel's pi.cover): it hovers where it is for
// as long as that lasts, and lands only on a low pack (or after awayLand, when set); on the ground half a second stops it
part(() => {
  const up = () => { const G = flightBench(); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); G.mark(); return G; };
  for (const gap of [0.6, 2.5]) {
    const G = up(); G.set({ pitch: 0.65 }); G.run(1);   // (moving, the stick held)
    const x0 = G.B.drone.p[0]; let low = 9, far = 0;
    G.page = false; G.run(gap, () => { low = Math.min(low, G.z()); far = Math.max(far, G.B.drone.p[0] - x0); });
    G.page = true; G.set({ pitch: 0 }); G.run(3, () => { low = Math.min(low, G.z()); });
    CHECK(!G.B.panic && !G.B.pi.panic && G.phase() === 5 && low > 0.7 && far < 1.6 && Math.abs(G.z() - 0.8) < 0.05,
      `no page for ${gap} s while moving: the stick let go (${f2(far)} m on), it holds (lowest ${f2(low)} m) and flies on when the page is back`);
  }
  // how it comes down: { at: s after the page went, v: its speed there, lean } (at -1: it doesn't)
  const down = (G, sec) => { let v = 0, lean = 0, at = -1; const t0 = G.B.drone.t; G.run(sec, () => { lean = Math.max(lean, G.lean()); if (G.z() > 0) v = -G.B.drone.v[2]; else if (at < 0) at = G.B.drone.t - t0; }); return { at, v, lean }; };
  const stopped = G => G.z() === 0 && G.B.panic && G.B.sent.every(us => us === G.consts.escStop);
  {
    const G = up(), p0 = G.B.drone.p.slice(); let far = 0, dz = 0;
    G.page = false; G.run(200, () => { far = Math.max(far, Math.hypot(G.B.drone.p[0] - p0[0], G.B.drone.p[1] - p0[1])); dz = Math.max(dz, Math.abs(G.z() - p0[2])); });
    CHECK(!G.B.panic && !G.B.pi.panic && G.phase() === 5 && G.show().holdState === 2 && far < 0.5 && dz < 0.06 && G.saidAny(/hovering here until it is back/),
      `the page gone for 200 s: it hovers on (the camera's flow alone holds its place, so it wanders a little: within ${f2(far)} m, ${f2(dz)} m up or down)`);
    G.page = true; G.run(0.3); G.set({ fly: 0 }); G.run(10);
    CHECK(G.saidAny(/the page is back/) && G.phase() === 2 && G.z() === 0, 'and it lands when the page, back, says so');
  }
  {
    const G = up(); G.press('holdPosition'); G.run(0.5); const off = G.show().holdState; G.page = false; G.run(3);
    CHECK(off === 0 && G.show().holdState === 2, 'position hold switched off before: on again while no page holds the sticks');
  }
  {
    const G = up(); G.page = false; G.run(20); G.B.cfg.vbatt = 3.2; G.run(1.5); G.B.cfg.vbatt = 3.6; G.run(5); const dip = G.phase();
    G.B.cfg.vbatt = 3.2; const d = down(G, 14);
    CHECK(dip === 5 && G.saidAny(/pack is down to/) && d.at > 3 && d.v < 0.35 && d.lean < 3 && stopped(G),
      `no page and a low pack (3.2 V for 3 s, not a dip): it lands (down after ${f2(d.at)} s, at ${f2(d.v)} m/s) and the motors stop`);
    const H = up(); H.B.cfg.vbatt = 3.2; H.run(8); CHECK(H.phase() === 5, 'a low pack with a page there: the person decides');
    const N = up(); N.B.cfg.vbatt = 0; N.page = false; N.run(20); CHECK(N.phase() === 5, 'nothing measures the pack: it hovers on');
  }
  {
    const set = { constants: { awayLand: 3 } }, upL = () => { const G = flightBench(set); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); G.mark(); return G; };
    const G = upL(); G.page = false; const d = down(G, 12);
    CHECK(G.saidAny(/no word from the page for/) && d.at > 3 && d.v < 0.35 && d.lean < 3 && stopped(G), `awayLand 3: it lands after 3 s without the page (down after ${f2(d.at)} s, at ${f2(d.v)} m/s)`);
    const H = upL(); H.page = false; H.run(4); H.page = true; H.run(0.2); H.set({ fly: 0 }); H.run(0.1); H.set({ fly: 1 }); H.run(3);
    CHECK(H.phase() === 5 && H.z() > 0.5, 'back while it lands: Take off off and on calls the landing off');
  }
  // the page gone while it lifts off, at every moment of it: not risen yet, it idles and stops; risen, it climbs out and hovers
  let bad = 0; const went = [];
  for (const at of [0.3, 0.6, 0.9, 1.2, 1.5, 2, 2.5]) {
    const K = flightBench(); K.run(0.5); K.set({ arm: 1 }); K.run(5.5); K.set({ fly: 1 }); K.run(at); K.page = false; let hit = 0, was = 0;
    K.run(14, () => { if (K.z() > 0) was = -K.B.drone.v[2]; else { hit = Math.max(hit, was); was = 0; } });
    const hover = K.phase() === 5 && Math.abs(K.z() - 0.8) < 0.06 && !K.B.panic; went.push(hover ? 'hovers' : 'stopped'); if (!(hover || (stopped(K) && hit < 0.8))) bad++;
  }
  CHECK(bad === 0 && went[0] === 'stopped' && went[6] === 'hovers', 'gone at any moment of the lift-off: ' + went.join(', '));
  {
    const K = up(); K.page = false; K.run(1); K.page = true; K.set({ arm: 0 }); K.run(0.3); CHECK(K.phase() === 0 && K.B.sent.every(us => us === K.consts.escStop), 'the same page back with Arm off: that is the person, the motors stop');
  }
  const I = flightBench(); I.run(0.5); I.set({ arm: 1 }); I.run(5.5); I.page = false; I.run(0.7);
  CHECK(I.B.panic && I.B.sent.every(us => us === I.consts.escStop), 'idling on the ground: no page for half a second, the motors stop');
  const M = flightBench(); M.run(0.5); M.set({ arm: 1 }); M.run(5.5); M.set({ manual: 1 }); M.run(0.1); M.set({ throttle: 0.4 }); M.run(1); M.page = false; M.run(0.7);
  CHECK(M.motors().every(u => u <= 0.1), 'the manual throttle on the ground: no page for half a second, it idles, then stops'); M.run(1); CHECK(M.motors().every(u => u === 0) && M.z() === 0, 'and stops');
  const N = flightBench(); N.run(0.5); N.set({ arm: 1 }); N.run(5.5); N.set({ manual: 1 }); N.run(0.1); let u = 0.4; N.until(() => { u += 0.0002; N.set({ throttle: Math.min(0.75, u) }); return N.z() > 0.5; }, 12); N.mark(); const z = N.z(); N.page = false; const nd = down(N, 25);
  CHECK(z > 0.5 && N.saidAny(/manual throttle, and no word from the page/) && nd.at > 1 && nd.v < 0.4 && nd.lean < 3 && stopped(N), `the manual throttle in the air (${f2(z)} m): it comes down by itself, at ${f2(nd.v)} m/s, and stops`);
});

// told of tables that aren't there, crossed fast: each looks like a step in the floor, and leaning at speed the camera's picture
// grows without a climb (over a level floor, by 1.5 times the speed along the lean). Its height above the start stays right
part(() => {
  const G = flightBench({ piLag: 0.03, limits: true, bench: { zoomNoise: 0.03 } }); G.run(0.5); G.set({ arm: 1, liftHeight: 1, stickSpeed: 3 }); G.run(5.5); G.set({ fly: 1 }); G.run(8);
  let worst = 0; const see = () => { worst = Math.max(worst, Math.abs(G.show().aboveStart - G.B.drone.p[2])); };
  for (const way of [1, -1, 1, -1]) {
    const s = G.show(), T = []; for (let d = 0.8; d < 1.6; d += 0.25) for (let y = -0.5; y < 0.6; y += 0.25) T.push([s.mapX + way * d, s.mapY + y, 0.35]);
    G.B.space({ floor: T }); G.run(0.3, see); G.set({ pitch: 0.7 * way }); G.run(0.9, see); G.set({ pitch: 0 }); G.run(3, see);
  }
  CHECK(worst < 0.1 && G.phase() === 5, `tables that aren't there, crossed at speed: its height above the start within ${(100 * worst).toFixed(0)} cm`);
});
// a start in the air (hanging on a rope, or a table's edge: the rangefinder already reads): liftHeight is above the floor
// too, not above where it started (a real flight, 2026-12-16: 1.1 m asked for from 0.57 m up, it went for 1.68). Moved in
// flight it goes there. The climb stick: down to floorMin (the bench's 0.6 m); and it says when it is as low, or
// as high, as it goes
part(() => {
  const G = flightBench(), up = 0.55, step0 = G.B.drone.step;
  G.B.drone.step = function (us, dt) { step0.call(this, us, dt); if (this.flow.raised && this.t - this.flow[1] < 1 / 30) return;
    const f = this.flow = new Array(12).fill(0), a = this.attitude(); f.raised = 1; f[0] = 1; f[1] = this.t; f[10] = (this.p[2] + up) / Math.max(0.5, Math.cos(a.roll) * Math.cos(a.pitch)); f[11] = 1;
    f[2] = this.w[1] - this.v[0] / f[10]; f[3] = -this.w[0] - this.v[1] / f[10]; this.zoom = -this.v[2] / f[10]; };
  G.run(0.5); G.set({ arm: 1, liftHeight: 1.1 }); G.run(5.5); G.set({ fly: 1 }); let top = 0; G.run(8, () => { top = Math.max(top, G.show().height); });
  const s = G.show(); CHECK(G.phase() === 5 && Math.abs(s.heightGoal - 1.1) < 0.01 && Math.abs(s.height - 1.1) < 0.05 && top < 1.25, `started ${up} m up, lift-off height 1.1: it holds ${f2(s.height)} m above the floor (top ${f2(top)})`);
  G.set({ liftHeight: 1.6 }); G.run(6); const hi = G.show().height; G.set({ liftHeight: 0.8 }); let down = 0; G.run(6, () => { down = Math.max(down, -G.B.drone.v[2]); }); const lo = G.show().height;
  CHECK(Math.abs(hi - 1.6) < 0.06 && Math.abs(lo - 0.8) < 0.06 && down < 0.8 && G.phase() === 5, `the slider moved in flight: up to ${f2(hi)}, down to ${f2(lo)} m, at ${f2(down)} m/s at most`);
  G.set({ liftHeight: 0.6 }); G.run(4); CHECK(Math.abs(G.show().heightGoal - up - 0.1) < 0.03, `never back into the rope it started on: ${f2(G.show().heightGoal)} m`);
  G.set({ fly: 0 }); G.run(0.3); G.set({ fly: 1 }); G.run(0.3); CHECK(G.phase() === 5 && G.show().heightGoal < 0.75, `landing called off: it stays at ${f2(G.show().heightGoal)} m`);
  G.set({ liftHeight: 1.3 }); G.run(5); const h0 = G.show().height; G.mark();
  G.set({ climb: -0.65 }); G.run(4); G.set({ climb: 0 }); G.run(1);
  CHECK(h0 > 1.2 && Math.abs(G.show().height - 0.6) < 0.03 && G.saidAny(/as low as it flies/), `started ${up} m up: Descend takes it from ${f2(h0)} to ${f2(G.show().height)} m above the floor, and says that's the lowest`);
  G.set({ climb: 0.65 }); G.run(6); G.set({ climb: 0 }); G.run(1);
  CHECK(Math.abs(G.show().height - 2) < 0.06 && G.saidAny(/as high as it goes/), `Climb: up to ${f2(G.show().height)} m, and says that's the highest`);
});

// The floor's shape and the three heights (space): over tables and stairs it has never seen, through a real barometer's
// noise and late frames, it knows how high it is above its start, how high above the floor, and where it is
part(() => {
  const trip = (boxes, opt = {}) => {
    const G = flightBench({ piLag: 0.03, limits: true, ...opt, bench: { ...(opt.bench || {}), boxes } }), D = G.B.drone, o = { z: 0, xy: 0, floor: 0, seen: [], lo: 9, hi: 0, hist: [] }; G.G = G;
    G.run(1); G.set({ arm: 1, liftHeight: 1, stickSpeed: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); const z0 = D.p[2];
    const start = D.floor(0, 0), each = () => { const s = G.show(), fl = D.floor(D.p[0], D.p[1]); o.z = Math.max(o.z, Math.abs(s.aboveStart + start - D.p[2])); o.xy = Math.max(o.xy, Math.hypot(s.mapX - D.p[0], s.mapY - D.p[1])); o.lo = Math.min(o.lo, D.p[2] - fl); o.hi = Math.max(o.hi, D.p[2] - fl); o.hist.push([D.p[0], D.p[2], s.floorAt + start, fl]); };
    for (const [pitch, sec] of [[0.5, 4], [0, 2], [-0.5, 4], [0, 4]]) { G.set({ pitch }); G.run(sec, each); }
    return { G, D, z0, ...o };
  };
  const on = (h, a, b) => h.filter(x => x[0] > a && x[0] < b);
  let t = trip([]); CHECK(t.z < 0.03 && t.xy < 0.08 && Math.abs(t.z0 - 1) < 0.02, `a flat floor: its height above the start within ${f2(t.z)} m, its place within ${f2(t.xy)} m over 4 m`);
  t = trip([{ x: 1.2, y: 0, w: 0.6, d: 2, h: 0.17 }, { x: 1.8, y: 0, w: 0.6, d: 2, h: 0.34 }, { x: 2.4, y: 0, w: 0.6, d: 2, h: 0.51 }]);
  // (over ten link delays it is 2 to 7 cm, by when a reading falls on an edge)
  CHECK(t.z < 0.08 && t.xy < 0.1 && t.lo > 0.45, `up and down three steps of 17 cm: above the start within ${f2(t.z)} m, never nearer than ${f2(t.lo)} m`);
  CHECK(t.G.phase() === 5 && Math.abs(t.D.p[2] - 1) < 0.1, `and back where it began, at the height it was asked for: ${f2(t.D.p[2])} m`);
  t = trip([{ x: 0, y: 0, w: 1.2, d: 1.2, h: 0.7 }]);
  CHECK(Math.abs(t.z0 - 1.7) < 0.03 && on(t.hist, 1.3, 2.2).every(x => Math.abs(x[2]) < 0.05 && x[1] < 1.75), `started on a table of 0.7 m: off its edge it finds the floor (${f2(on(t.hist, 1.3, 2.2)[0][2])} m)`);
  CHECK(Math.abs(t.D.p[2] - 1.7) < 0.05 && Math.min(...on(t.hist, 1.5, 2.2).map(x => x[1])) < 1.55, `there the highest limit brings it down to 1.5 m, and over the table again it goes back to ${f2(t.D.p[2])} m`);
  // a table so high that the rangefinder, blind under 0.5 m, sees nothing over it: silence is something near, not no floor
  t = trip([{ x: 1.2, y: 0, w: 0.8, d: 2, h: 0.6 }], { bench: { flow: { quality: 1, minRange: 0.5 } } });
  CHECK(t.G.saidAny(/silent where it should see/) && t.lo > 0.38 && t.z < 0.1 && Math.max(...on(t.hist, 0.9, 1.5).map(x => x[1])) > 1.2, `over a table nearer than the rangefinder reads: it climbs until it sees it (to ${f2(Math.max(...on(t.hist, 0.9, 1.5).map(x => x[1])))} m), above the start within ${f2(t.z)} m`);
  // once it knows the table it goes up before it gets there
  const G = t.G, D = t.D; G.set({ pitch: 0.5 }); let nearest = 9; G.run(3.2, () => { if (Math.abs(D.p[0] - 1.2) < 0.4) nearest = Math.min(nearest, D.p[2] - 0.6); });
  CHECK(nearest > t.lo + 0.15, `over it again, from its map: never nearer than ${f2(nearest)} m (the first time ${f2(t.lo)})`);
  t = trip([{ x: 1.2, y: 0, w: 0.8, d: 2, h: 0.4 }], { constants: { followFloor: 1 } });
  CHECK(Math.max(...on(t.hist, 1.3, 1.5).map(x => x[1])) > 1.25 && t.G.phase() === 5, `followFloor: its height goes up with a table of 0.4 m (${f2(Math.max(...on(t.hist, 1.3, 1.5).map(x => x[1])))} m)`);
});

// What a base on the ground sends back (runner/pi/space_in.h): a piece of floor the drone never saw, and how far off it is
part(() => {
  const up = () => { const G = flightBench({ piLag: 0.03, limits: true }); G.run(1); G.set({ arm: 1, liftHeight: 1, stickSpeed: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); return G; };
  let G = up(); const D = G.B.drone, box = [];
  for (let x = 1; x < 1.8; x += 0.25) for (let y = -0.5; y <= 0.5; y += 0.25) box.push([x, y, 0.5]);
  G.B.space({ floor: box }); G.run(0.5); let before = 0; G.set({ pitch: 0.5 }); G.until(() => D.p[0] > 0.95, 5); before = D.p[2]; G.run(0.6); const over = D.p[2];
  CHECK(before > 1.08 && over > 1.15 && G.saidAny(/the floor limits it: up/), `told of a table 1 m ahead, 0.5 m high: ${f2(before)} m before it gets there, ${f2(over)} over it`);
  G.B.space({ floor: [[40, 0, 3]] }); G.run(0.3); CHECK(G.show().floorNear < 1, 'a piece of floor far away is left out');
  G = up(); let s = G.show(); const x0 = s.mapX, z0 = s.aboveStart, p0 = [...G.B.drone.p];
  G.B.space({ fix: [0.4, -0.2, 0, 0.02] }); G.run(0.5); s = G.show();
  CHECK(s.mapX - x0 > 0.2 && s.mapX - x0 < 0.41 && s.mapY < -0.1 && Math.hypot(G.B.drone.p[0] - p0[0], G.B.drone.p[1] - p0[1]) < 0.1, `a sure fix moves its place on the map by ${f2(s.mapX - x0)} of 0.40 m, and the drone not at once`);
  G.run(6); CHECK(Math.abs(G.B.drone.p[0] - p0[0] + 0.4) < 0.08 && Math.abs(G.B.drone.p[1] - p0[1] - 0.2) < 0.08, `then it flies the ${f2(G.B.drone.p[0] - p0[0])}, ${f2(G.B.drone.p[1] - p0[1])} m back to its spot`);
  let x1 = G.show().mapX; G.B.space({ fix: [0.4, 0, 0, 2] }); G.run(0.5); CHECK(Math.abs(G.show().mapX - x1) < 0.03, `an unsure one hardly moves it (${f2(G.show().mapX - x1)} m)`);
  x1 = G.show().mapX; G.B.space({ fix: [3, 0, 0, 0.02] }); G.run(0.5); CHECK(Math.abs(G.show().mapX - x1) < 0.03, 'one 3 m off is not believed');
  CHECK(Math.abs(G.show().aboveStart - z0) < 0.02 && G.phase() === 5, 'and it flies on as it was');
});

// The limits: asked for more or less, by slider or by stick, it stays between them
part(() => {
  const G = flightBench({ limits: true }); G.run(0.5); G.set({ arm: 1, liftHeight: 2 }); G.run(5.5); G.set({ fly: 1 }); let top = 0; G.run(10, () => { top = Math.max(top, G.z()); });
  CHECK(G.phase() === 5 && top < 1.56 && Math.abs(G.z() - 1.5) < 0.04, `asked to lift off to 2 m, floorMax 1.5: ${f2(G.z())} m, at most ${f2(top)}`);
  G.set({ floorMax: 2.2 }); G.run(5); CHECK(Math.abs(G.z() - 2) < 0.05, `the limit raised: it goes on to its target, ${f2(G.z())} m`);
  G.set({ climb: -1 }); let low = 9; G.run(5, () => { low = Math.min(low, G.z()); }); G.set({ climb: 0 }); G.run(1);
  CHECK(low > 0.62 && Math.abs(G.z() - 0.7) < 0.05, `Descend held: no nearer than ${f2(low)} m (floorMin 0.7)`);
  G.set({ floorMin: 1.1 }); G.run(4); CHECK(Math.abs(G.z() - 1.1) < 0.05, `floorMin raised in flight: up to ${f2(G.z())} m`);
  G.set({ floorMax: 0.8 }); G.run(3); CHECK(Math.abs(G.z() - 1.1) < 0.05, `the two crossed: the lowest wins (${f2(G.z())} m)`);
  G.set({ fly: 0 }); G.run(9); CHECK(G.phase() === 2 && G.z() < 0.01, 'landing goes below the lowest, to the floor');
});

// Held down: a rope, a cable whose weight it drags up, a load hung on. It pulls on and stays up (on 2026-12-16 it took
// that for a landing under 0.5 m and idled in the air); let go, it doesn't shoot up
part(() => {
  const at = (rope, o = {}) => { const G = flightBench({ bench: { ...(rope ? { rope: { on: true, length: rope, stiff: 80, damp: 4 } } : {}), ...(o.bench || {}) } }), d = G.B.drone, st = d.step; G.more = () => 0; d.step = function (us, dt) { st.call(this, us, dt); if (this.p[2] > 0) this.v[2] -= G.more(this.p[2]) * dt; };
    G.run(0.5); G.set({ arm: 1, liftHeight: o.h || 1.2 }); G.run(5.5); G.set({ fly: 1 }); return G; };
  const watch = (G, s) => { const r = { low: 9, top: 0, cut: 0 }; G.run(s, () => { r.low = Math.min(r.low, G.z()); r.top = Math.max(r.top, G.z()); if (G.z() > 0.05 && G.motors().some(m => m < 0.1)) r.cut = 1; }); return r; };
  for (const len of [0.15, 0.3, 0.75]) {
    const G = at(len); G.run(4); const r = watch(G, 30);
    CHECK(G.phase() === 5 && r.low > len - 0.05 && !r.cut, `lift-off to 1.2 m on a ${len} m rope, 30 s: it pulls on and stays up (lowest ${f2(r.low)} m)`);
    if (len === 0.75) { const z1 = G.z(); G.set({ climb: -0.65 }); G.run(1.5); const z2 = G.z(); G.set({ climb: 0 }); G.run(1); CHECK(z1 - z2 > 0.04, `Descend works on it: ${f2(z1 - z2)} m down`); G.set({ fly: 0 }); G.run(15); CHECK(G.phase() === 2 && G.z() < 0.01, 'and landing'); }
    else { G.B.drone.cfg.rope.on = false; const f = watch(G, 8); CHECK(f.top < 1.35 && Math.abs(G.z() - 1.2) < 0.06 && G.phase() === 5, `it lets go: up to 1.2 m, ${f2(f.top)} at most`); }
  }
  const C = at(0, { h: 0.8 }); C.more = z => 1.2 * z / 0.297; C.run(4); const c = watch(C, 25);   // (1.2 N a metre, of 2.9 N)
  // (under 0.2 m the rangefinder says nothing and the barometer may be 0.4 m off: about once in 24 starts it sinks back to
  // the floor first, and goes up again by itself)
  CHECK(C.phase() >= 4 && C.z() > 0.3 && !c.cut, `a cable it drags up, heavier the higher it gets: it stays up as high as it can (${f2(C.z())} m; the lowest ${f2(c.low)})`);
  const L = at(0, { h: 0.8 }); L.run(9); L.B.drone.cfg.mass *= 1.1; const l = watch(L, 10); CHECK(L.phase() === 5 && l.low > 0.6 && Math.abs(L.z() - 0.8) < 0.04, `a tenth more weight hung on in flight: ${f2(l.low)} m at the lowest, and back`);
  const H = at(0, { h: 0.8 }); H.run(9); H.B.drone.cfg.mass *= 2; let hit = 0; H.run(25, () => { if (H.z() > 0) hit = -H.B.drone.v[2]; }); CHECK(H.phase() === 2 && H.z() === 0 && H.saidAny(/does not lift it: idling/), `more than it can carry: full throttle all the way down (${f2(hit)} m/s), idle only on the ground`);
});

// the Pi gone in flight: its program stops (its knobs go back to their values for no Pi), or the knobs stop coming
// altogether (the link): the ESP32 lands by itself, level, slowly, and stops the motors once down
part(() => {
  const lost = how => {
    const G = flightBench(); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(7); G.mark();
    if (how === 'program') { const P = G.B.pi; P.stopped = 1; P.panic = true; P.out = G.B.piRun.C.pi.layout.sets.map(x => x.safe); }
    else { const sensors = G.B.drone.sensors.bind(G.B.drone); G.B.drone.sensors = (...a) => { const x = sensors(...a); x[19] = 1; return x; }; }
    let lean = 0, vDown = 0, vTouch = 0, prevZ = G.z(), tDown = -1; const t0 = G.B.drone.t, z0 = G.z();
    G.run(12, () => {
      const z = G.z(); lean = Math.max(lean, G.lean());
      if (z > 0.1) vDown = Math.max(vDown, -G.B.drone.v[2]);
      if (z > 0) vTouch = -G.B.drone.v[2];
      if (tDown < 0 && z <= 0 && prevZ > 0) tDown = G.B.drone.t - t0; prevZ = z;
    });
    return { G, lean, vDown, vTouch, tDown, z0 };
  };
  for (const how of ['program', 'link']) {
    const r = lost(how);
    CHECK(r.G.saidAny(/no word from the Pi in flight/) && r.G.saidAny(/landed by itself/) && r.G.z() === 0 && r.G.B.sent.every(us => us === r.G.consts.escStop),
      `the Pi's ${how === 'program' ? 'program stops' : 'knobs stop coming'} at ${f2(r.z0)} m: the ESP32 lands by itself (down ${f2(r.tDown)} s later) and stops the motors`);
    CHECK(r.lean < 3 && r.vDown < 0.3 && r.vTouch < 0.3, `  level (${r.lean.toFixed(1)}°), down at ${f2(r.vDown)} m/s at most, touching down at ${f2(r.vTouch)} m/s`);
  }
  // on the ground the Pi gone just stops them; and Arm off stops them while it lands by itself
  const G = flightBench(); G.run(0.5); G.set({ arm: 1 }); G.run(5.5);
  const P = G.B.pi; P.stopped = 1; P.panic = true; P.out = G.B.piRun.C.pi.layout.sets.map(x => x.safe); G.run(0.01);
  CHECK(G.B.sent.every(us => us === G.consts.escStop), 'idling and the Pi\'s program stops: the motors stop');
  const H = flightBench(); H.run(0.5); H.set({ arm: 1 }); H.run(5.5); H.set({ fly: 1 }); H.run(7);
  const sensors = H.B.drone.sensors.bind(H.B.drone); H.B.drone.sensors = (...a) => { const x = sensors(...a); x[19] = 1; return x; };
  H.run(0.8); H.set({ arm: 0 }); H.run(0.002);
  CHECK(H.show().mode === 0 && H.B.sent.every(us => us === H.consts.escStop), 'Arm off while it lands by itself: the motors stop at once');
});

// a 15 ms delay each way between the Pi and the ESP32 (the bench has none; the real link has a few ms): it still
// arms, lifts off to its height, holds and lands as well
part(() => {
  const G = flightBench({ piLag: 0.015 });
  G.run(0.5); G.set({ arm: 1 }); G.run(5.6);
  const armed = G.phase() === 2 && G.motors().every(u => Math.abs(u - 0.1) < 0.005);
  G.set({ fly: 1 }); let top = 0; G.run(8, () => { top = Math.max(top, G.z()); });
  const held = G.phase() === 5 && Math.abs(G.z() - 0.8) < 0.04 && top < 0.9;
  const z1 = G.z(), x0 = [G.B.drone.p[0], G.B.drone.p[1]]; G.run(3);
  const still = Math.hypot(G.B.drone.p[0] - x0[0], G.B.drone.p[1] - x0[1]) < 0.06;
  G.set({ fly: 0 }); let vTouch = 0; G.run(8, () => { if (G.z() > 0) vTouch = -G.B.drone.v[2]; });
  CHECK(armed && held && still && G.phase() === 2 && G.z() === 0 && vTouch < 0.35,
    `15 ms each way: armed, up to ${f2(z1)} m (highest ${f2(top)}), held, landed at ${f2(vTouch)} m/s`);
});

// auto-tune, run by the Pi on the ESP32's relays: it finds the gains, flies on them, and the swings stay small;
// with the link's delay too
for (const lag of [0, 0.015]) part(() => {
  const G = flightBench(lag ? { piLag: lag } : {});
  G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); G.mark(); G.press('autotune');
  let lean = 0; const t0 = G.B.drone.t;
  const end = G.until(() => G.saidAny(/autotune (done|failed)/), 40, () => { lean = Math.max(lean, G.lean()); });
  G.run(5, () => { lean = Math.max(lean, G.lean()); });
  const s = G.show();
  CHECK(G.saidAny(/autotune done/) && s.rollP > 0.25 && s.rollP < 0.75 && s.pitchP > 0.5 && s.pitchP < 1.5 && lean < 3 && G.phase() === 5,
    `auto-tune${lag ? ' (15 ms each way)' : ''}: done in ${f2(end - t0)} s, roll P ${f2(s.rollP)} pitch P ${f2(s.pitchP)}, at most ${lean.toFixed(1)}°`);
});

// the oscillation guard: a drone whose loop is 15 ms slower (the default gains oscillate on it). With the filters set by
// hand: tuning themselves they leave it nothing to do
part(() => {
  const run = guard => {
    const G = flightBench(), q = [], step0 = G.B.drone.step;
    G.B.drone.step = function (us, dt) { q.push(us.slice()); step0.call(this, q.length > 15 ? q.shift() : us.map(() => 1070), dt); };
    G.set({ oscGuard: guard, autoFilter: 0 }); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6);
    let lean = 0; G.run(4, () => { lean = Math.max(lean, G.lean()); });
    return { G, lean, s: G.show() };
  };
  const off = run(0), on = run(1);
  CHECK(off.lean > 8 && off.s.oscR > 2, `15 ms slower, the guard off: it oscillates (${off.s.oscR.toFixed(1)} rad/s at ${off.s.oscHzR.toFixed(1)} Hz, ${off.lean.toFixed(0)}°)`);
  // (from start to start 1.4 to 3.1 deg)
  CHECK(on.lean < 3.5 && on.s.oscR < 0.3 && on.s.guardR < 0.9 && on.G.saidAny(/oscillation guard: roll swings/),
    `the guard on: it turned roll's gains to ${f2(on.s.guardR)} and flies level (${on.lean.toFixed(1)}°, ${on.s.oscR.toFixed(2)} rad/s)`);
  const H = flightBench(), q = [], step0 = H.B.drone.step;
  H.B.drone.step = function (us, dt) { q.push(us.slice()); step0.call(this, q.length > 5 ? q.shift() : us.map(() => 1070), dt); };
  H.run(0.5); H.set({ arm: 1, autoFilter: 0 }); H.run(5.5); H.set({ fly: 1 }); H.run(6); H.mark(); H.set({ kd: 0.3 }); let late = 0;
  H.run(6, () => { if (H.B.drone.t > 0) late = H.show().oscR; });
  CHECK(H.saidAny(/oscillation guard: roll swings .* at (9|1\d)\./) && late < 0.3 && H.show().guardR < 1,
    `D turned up too far (0.3): a fast buzz, the guard takes D down most (D x${f2(H.show().guardR)}), ${late.toFixed(2)} rad/s after`);
});

// a buzz (the real drone's pitch at 75 Hz, 2026-12-12): the D term's, so the guard takes D down and leaves P and I,
// the level; disarmed, it forgets its cuts
part(() => {
  const G = flightBench({ constants: { thrGain: 0 } }), show = G.C.panel.show, iA = show.indexOf('oscP'), iH = show.indexOf('oscHzP');
  G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6);
  const before = G.show(); G.mark();
  G.each = () => { G.B.show[iA] = 1.2; G.B.show[iH] = 75; }; G.run(2.5); G.each = null;
  const s = G.show();
  CHECK(G.saidAny(/oscillation guard: pitch swings .* at 75/) && s.pitchD < 0.35 * before.pitchD + 1e-6 && Math.abs(s.pitchP - before.pitchP) < 1e-6 && Math.abs(s.pitchI - before.pitchI) < 1e-6 && s.guardP < 0.35,
    `a 75 Hz buzz on pitch: D x${f2(s.pitchD / before.pitchD)}, P x${f2(s.pitchP / before.pitchP)} and I x${f2(s.pitchI / before.pitchI)} kept, roll's gains x${f2(s.rollD / before.rollD)}`);
  CHECK(G.lean() < 2, `and it flies level meanwhile (${G.lean().toFixed(1)}°)`);
  G.set({ fly: 0 }); G.until(() => G.phase() === 2, 15); G.set({ arm: 0 }); G.run(0.5);
  const after = G.show();
  CHECK(G.phase() === 0 && after.guardCuts === 0 && after.guardP === 1, `disarmed, the guard forgets its cuts (cuts ${after.guardCuts}, pitch x${f2(after.guardP)})`);
});

// The compass holds the heading (the gyro alone drifts with its bias): a bias that comes as the motors start (they
// warm it), through lift-off, where the camera has little, and the hover; a turn on the stick, held where it let go.
// A compass that isn't to be believed (steel near, its field turned, it disagrees with the gyro) counts for nothing.
const COMPASS = { field: [20, 0, -40], noise: 0.3, hz: 10 };   // [µT] the earth's, about Europe's; the QMC7983's 10 Hz
const compassFlight = ({ mag = true, bias = 0, add = null, turn = 0, t = 20, constants = {} }) => {
  const G = flightBench({ bench: mag ? { mag: COMPASS } : {}, constants });
  const yaw = () => G.B.drone.attitude().yaw * D;
  G.run(0.5); G.set({ arm: 1 }); G.run(0.5);
  G.B.drone.cfg.gyroBias[2] += bias; G.run(5); G.set({ fly: 1 }); G.run(8);
  if (add) G.B.drone.magAdd = add;
  if (turn) { G.set({ yaw: 0.6 }); G.run(turn); G.set({ yaw: 0 }); G.run(1); }
  const y0 = yaw(); let most = 0;
  G.run(t, () => { most = Math.max(most, Math.abs(yaw() - y0)); });
  return { G, most, flying: G.phase() === 5, turned: y0 };
};
part(() => {
  const no = compassFlight({ mag: false, bias: 0.02 }), yes = compassFlight({ bias: 0.02 });
  CHECK(no.flying && yes.flying && no.most > 15 && yes.most < 5,
    `the gyro's bias 1.1°/s from the motors' start: in 20 s of hover it turned ${no.most.toFixed(1)}° on the gyro alone, ${yes.most.toFixed(1)}° with the compass`);
  const turn = compassFlight({ bias: 0.02, turn: 1.5, t: 10 });
  CHECK(turn.flying && turn.turned < -60 && turn.most < 3.5,
    `turned ${(-turn.turned).toFixed(0)}° on the stick: held there within ${turn.most.toFixed(1)}° for 10 s (the compass turns with it)`);
});
part(() => {
  const cases = [['steel near it (the field 34 % stronger)', [0, 40, 0]], ['its field turned 30° about the nose (the size kept)', [0, 20, 5.36]],
    ['its field turned 10° about the nose: 19° off the gyro', [0, 40 * Math.sin(0.1745), 40 - 40 * Math.cos(0.1745)]]];
  for (const [what, add] of cases) {
    const r = compassFlight({ add, t: 15 });
    CHECK(r.flying && r.most < 1.5, `a compass not to be believed, ${what}: it holds its heading on the gyro (${r.most.toFixed(1)}° in 15 s)`);
  }
  const blind = compassFlight({ add: [0, 40, 0], t: 15, constants: { compassFar: 100 } });
  CHECK(blind.most > 5, `(believing it whatever it says, the same steel turns it ${blind.most.toFixed(0)}°)`);
});

// Hanging on a rope before it arms, it turns slowly: the gyro's bias is not that turn (the real drone, 2026-12-16: 1.3°/s
// learnt so, its heading 34° off after 26 s). The compass tells the two apart; a true bias is still learnt.
part(() => {
  const rope = ({ rate, bias = 0, mag = true }) => {
    const G = flightBench({ bench: mag ? { mag: COMPASS } : {} }), d = G.B.drone, [x, , z] = COMPASS.field; let th = 0, on = true;
    d.cfg.gyroBias = [0.001, -0.001, bias]; G.run(6); d.cfg.gyroBias[2] = bias + rate; const t0 = d.t; let was = t0;
    G.each = () => { if (!on) return; th += rate * (d.t - was); was = d.t; d.magAdd = [x * Math.cos(th) - x, -x * Math.sin(th), 0]; };
    G.run(15); on = false; d.cfg.gyroBias[2] = bias; G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6);
    // in the air the compass is no use (the motors' current): the gyro alone
    d.magAdd = [d.magAdd[0] + 60, d.magAdd[1], d.magAdd[2]]; const y0 = d.attitude().yaw * D; G.run(20); return { off: Math.abs(d.attitude().yaw * D - y0), flying: G.phase() === 5 };
  };
  const turning = rope({ rate: 0.0234 }), both = rope({ rate: -0.06, bias: 0.02 }), blind = rope({ rate: 0.0234, mag: false });
  CHECK(turning.flying && turning.off < 3, `turning 1.3°/s on a rope before it arms: 20 s in the air, its heading ${turning.off.toFixed(1)}° off`);
  CHECK(both.flying && both.off < 4, `turning the other way at 3.4°/s, with a true bias of 1.1°/s: ${both.off.toFixed(1)}° off`);
  console.log(`     (no compass: ${blind.off.toFixed(1)}°, as nothing tells the turn from a bias)`);
  // the motors' current bends the field with the throttle, as measured on the real one (47 µT idling, 70 to 105 flying)
  const G = flightBench({ bench: { mag: COMPASS } }), d = G.B.drone; d.cfg.gyroBias = [0.001, -0.001, 0.01];
  G.each = () => { const u = G.motors().reduce((a, b) => a + b, 0) / 4; d.magAdd = [90 * u * u, 0, 8 * u * u]; };
  G.run(15); G.set({ arm: 1 }); G.run(5.5); const y0 = d.attitude().yaw * D; G.set({ fly: 1 }); G.run(30); const off = Math.abs(d.attitude().yaw * D - y0);
  CHECK(G.phase() === 5 && off < 4, `the motors' current bending the compass's field from the start: ${off.toFixed(1)}° off after 30 s (${Math.hypot(...d.mag).toFixed(0)} µT in the hover)`);
});

// Which way is up, found again after the motors' start. At 17:22 on 2026-12-16 all four starting together shook the IMU to 5
// rad/s and 24 m/s², its readings missing: 16° off, 2° still left at take-off, and the drone slid away backwards. It lifts
// off once the accelerometer's mean says how far off it may be, and not a moment later when nothing shook it
part(() => {
  const go = shaken => { const G = onFeet({ ramp: [3.65, 0], knobs: { kp: 0.16, ki: 0.17, kd: 0.08, pitchGain: 1.85, oscGuard: 0, liftRate: 0.5, liftHeight: 0.6 } }); if (shaken) motorShake(G.B);
    G.run(1); G.set({ arm: 1 }); G.until(() => G.phase() === 2, 6); const d = G.B.drone, t0 = d.t; G.set({ fly: 1 }); G.until(() => G.phase() === 3, 4); const wait = d.t - t0, off = Math.abs(G.show().pitch - d.attitude().pitch * D);
    G.until(() => G.phase() >= 4, 6); const p = [...d.p]; let far = 0; G.run(4, () => { far = Math.max(far, Math.hypot(d.p[0] - p[0], d.p[1] - p[1])); }); return { G, wait, off, far }; };
  const a = go(true), b = go(false);
  CHECK(a.wait > 0.5 && a.wait < 2.1 && a.off < 0.8 && a.far < 0.4 && a.G.phase() === 5 && Math.abs(a.G.z() - 0.6) < 0.06, `the motors' start shakes the IMU: it lifts off ${f2(a.wait)} s after the press, its level ${f2(a.off)}° off, and stays within ${f2(a.far)} m`);
  CHECK(b.wait < 0.3 && b.off < 0.3 && b.far < 0.4, `nothing shakes it: ${f2(b.wait)} s after the press, ${f2(b.off)}° off`);
});

// The filters tune themselves (steady). A drone as late to answer as that flight's, on that flight's gains: swinging up by
// hand, calm on its own. A gyro that shakes: a lower low-pass; a quiet one: a high one. Off: the sliders, exactly
part(() => {
  const go = (knobs, { dead = 10, lag = 0.02, noise = 0 } = {}) => { const G = onFeet({ dead, bench: { lag }, knobs: { kp: 0.16, ki: 0.17, kd: 0.08, pitchGain: 1.85, oscGuard: 0, liftRate: 0.5, liftHeight: 0.6, ...knobs } }), d = G.B.drone;
    G.run(1); G.set({ arm: 1 }); G.until(() => G.phase() === 2, 6); if (noise) d.cfg.gyroNoise = noise; G.run(1.5); G.set({ fly: 1 }); G.until(() => G.phase() >= 4, 8); G.run(3); let w = 0; G.run(3, () => { w = Math.max(w, Math.hypot(d.w[0], d.w[1])); });
    const at = G.C.pi.layout.sets.findIndex(x => x.index === G.C.panel.knobs.findIndex(k => k.name === 'filterHz')); return { G, w, hz: G.B.pi.out[at], s: G.show() }; };
  const late = { dead: 25, lag: 0.035 }, hand = go({ autoFilter: 0 }, late), own = go({}, late);
  CHECK(hand.w > 2 && own.w < 0.1 && own.G.phase() === 5 && Math.abs(own.G.z() - 0.6) < 0.05, `late to answer, D 0.08 and pitch 1.85 times: by hand it swings at ${hand.w.toFixed(1)} rad/s, tuning itself ${f2(own.w)} (pitch D down to ${own.s.pitchD.toFixed(3)})`);
  const quiet = go({}), loud = go({}, { noise: 0.25 });
  CHECK(Math.abs(quiet.s.pitchD - 0.08 * 1.85) < 1e-3 && quiet.hz > 120, `quick to answer and quiet: its gains left alone, the low-pass at ${quiet.hz.toFixed(0)} Hz`);
  CHECK(loud.hz < 0.75 * quiet.hz && loud.hz >= 40 && loud.G.phase() === 5 && Math.abs(loud.G.z() - 0.6) < 0.06, `a gyro that shakes: the low-pass at ${loud.hz.toFixed(0)} Hz, and it flies (${f2(loud.w)} rad/s)`);
  CHECK(hand.hz === 0 && Math.abs(hand.s.pitchD / hand.s.rollD - 1.85) < 1e-3, 'switched off: the sliders fly');
  own.G.set({ autoFilter: 0, kd: 0.03 }); own.G.run(0.5); CHECK(own.G.B.pi.out.includes(own.hz) === false && Math.abs(own.G.show().rollD - 0.03) < 1e-3, 'and switched off in flight too');
});

// The level on a drone that answers as the real one does (measured in flight, 2026-12-16: roll 720, pitch 440 rad/s² for
// each unit of push, motors 20 ms, 10 ms dead): it goes to a lean at once, not when the P has an error to work on; the gains
// come down with the throttle, or it swings near full throttle; pitch may have more gain than roll.
const armedReal = (knobs, constants = {}, bench = {}) => { const G = realDrone({ constants, bench, knobs: { liftRate: 0.5, liftHeight: 0.8, ...knobs } }); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); return G; };
part(() => {
  for (const [kp, kd] of [[0.16, 0.04], [0.06, 0.07]]) {
    const G = armedReal({ kp, kd, pitchGain: 1.5, autoFilter: 0 }), roll = () => G.B.drone.attitude().roll * D; G.set({ fly: 1 }); G.run(6); G.press('holdPosition'); G.run(0.5);
    const y = []; G.set({ roll: 1 }); G.run(0.9, () => y.push(roll())); const top = y[y.length - 1], most = Math.max(...y), t90 = y.findIndex(v => v >= 0.9 * top) / 1000, s = G.show(); G.set({ roll: 0 }); let past = 0; G.run(1.2, () => { past = Math.max(past, -roll()); });
    CHECK(top > 12 && t90 < 0.35 && most < top + 1 && past < 1.5, `asked to lean on P ${kp} D ${kd}: there in ${(1000 * t90).toFixed(0)} ms (${top.toFixed(0)}°), ${(most - top).toFixed(1)}° past it, ${past.toFixed(1)}° past level coming back`);
    CHECK(Math.abs(s.pitchP / s.rollP - 1.5) < 1e-3 && Math.abs(s.pitchD / s.rollD - 1.5) < 1e-3, `pitch flies 1.5 times roll's gains (P ${f2(s.rollP)} and ${f2(s.pitchP)})`);
  }
  // moving off and braking hard is the pilot's doing, not a wobble: the guard leaves the gains alone (with 0.5 s of C.oscQuiet it cut them)
  let cuts = 0; const ways = [];
  for (const [lag, stick, climb] of [[0.002, 0.6, -1], [0.015, 0.8, -1], [0.03, 1, 0]]) for (const real of [0, 1]) {
    const G = real ? armedReal({ kp: 0.16, kd: 0.04 }) : flightBench({ piLag: lag }); if (!real) { G.run(0.5); G.set({ arm: 1 }); G.run(5.5); }
    G.set({ fly: 1 }); G.run(5); G.set({ climb: 1 }); G.run(1); G.set({ climb: 0, pitch: stick }); G.run(1.5); G.set({ pitch: 0, climb }); G.run(1); G.set({ climb: 0 }); G.run(3);
    cuts += G.show().guardCuts; ways.push(G.phase());
  }
  CHECK(cuts === 0 && ways.every(x => x === 5), `${ways.length} times off at speed and braked hard: the guard takes none of it for a wobble`);
  // knocked in the air on the manual throttle, hovering and flat out: what is left of the swing half a second on
  const knock = thrGain => {
    const G = armedReal({ kp: 0.25, kd: 0.07, oscGuard: 0, autoFilter: 0 }, { thrGain }, { mass: 0.25, inertia: [0.00062, 0.00117, 0.00223], bend: 0.8 }), d = G.B.drone; G.set({ manual: 1, throttle: 0 }); G.run(0.3);
    for (let u = 0.1; u < 0.9 && d.p[2] < 0.1; u += 0.01) { G.set({ throttle: u }); G.run(0.04); }
    const left = () => { d.w[0] += 1.5; G.run(0.1); let a = 0, b = 0; G.run(0.2, () => { a = Math.max(a, Math.abs(d.w[0])); }); G.run(0.35); G.run(0.2, () => { b = Math.max(b, Math.abs(d.w[0])); }); return b / a; };
    const p0 = G.show().rollP, low = left(); G.set({ throttle: 1 }); G.run(0.35); return { low, high: left(), p0, p: G.show().rollP, z: d.p[2] };
  };
  const same = knock(0), less = knock(1);
  CHECK(less.z > 0.5 && less.low < 0.4 && less.high < 0.3 && same.high > 0.6 && less.p < 0.8 * 0.25, `a knock at the hover: ${(100 * less.low).toFixed(0)} % of the swing left half a second on; at full throttle ${(100 * less.high).toFixed(0)} % (P down to ${f2(less.p)}; the same gains all the way: ${(100 * same.high).toFixed(0)} %)`);
});

// It flies the way it is: whatever its weight, motors and the ground under it are like, it finds its balance as it lifts.
// (On 2026-12-16 the real one, its nose 6 mm too heavy, tipped 27° and shot forward)
part(() => {
  const lift = o => {   // (a ramp is a small thing: it comes down beside it, on the floor)
    const G = onFeet(o), d = G.B.drone, r = { G, off: 0, tip: 0, v: 0, air: 0, back: 0 }; G.run(o.rocks ? 6 : 0.5); G.set({ arm: 1, liftHeight: 0.8 }); G.run(5.5); G.set({ fly: 1 });
    G.run(10, () => { r.air = d.load === 0 ? r.air + 0.001 : 0; if (!r.off && r.air > 0.1) r.off = d.t; if (r.off) { r.tip = Math.max(r.tip, G.lean()); r.v = Math.max(r.v, Math.hypot(d.v[0], d.v[1])); r.back = Math.min(r.back, d.v[0]); } });
    r.up = G.phase() === 5 && Math.abs(d.p[2] - 0.8) < 0.1; G.set({ fly: 0 }); G.run(10); r.down = G.phase() === 2 && G.lean() < 1 + 1.2 * (o.rocks || 0); return r;
  };
  const soft = { kp: 0.06, ki: 0.1, kd: 0.07 };
  for (const [what, o, tip] of [['nose 6.4 mm too heavy, soft gains (as on 2026-12-16)', { cog: [0.0064, 0], knobs: soft }, 8], ['nose 6.4 mm too heavy', { cog: [0.0064, 0], knobs: { pitchGain: 1.5 } }, 8],
    ['a motor 15 % weak', { power: [0.85, 1, 1, 1] }, 10], ['both front motors 10 % weak, nose heavy', { power: [0.9, 1, 1, 0.9], cog: [0.005, 0] }, 17], ['off a ramp, 10° up ahead', { ramp: [10, 0] }, 9], ['off a ramp, 15° cornerwise', { ramp: [11, 10] }, 9],
    ['nose down off a 10° ramp, nose heavy', { ramp: [-10, 0], cog: [0.0064, 0], knobs: { pitchGain: 1.5 } }, 14], ['off a slippery ramp', { ramp: [8, 0], grip: 0.2 }, 10], ['hardly any P, little D', { cog: [0.0064, 0.002], knobs: { kp: 0.06, kd: 0.03 } }, 14], ['a slow link, nose heavy', { cog: [0.0064, 0], piLag: 0.04 }, 10]]) {
    const r = lift(o); CHECK(r.up && r.down && r.tip < tip && r.v < 1.1, `${what}: lifts off tipping ${r.tip.toFixed(1)}° at most, ${f2(r.v)} m/s, hovers and lands`);
  }
  // it stands rocked 4° nose down on its feet (as the real one, 2026-12-16): no kick past level that sends it backwards
  for (const cog of [[0.001, 0], [0.003, 0.003], [0.0064, 0]]) {
    const r = lift({ rocks: 4, cog, knobs: { pitchGain: 1.5 } }); CHECK(r.up && r.down && r.tip < 5 && r.v < 0.3 && r.back > -0.1, `rocking on its feet, the weight ${(1000 * cog[0]).toFixed(1)} mm ahead: off tipping ${r.tip.toFixed(1)}°, ${f2(-r.back)} m/s backwards at most`);
  }
  const heavy = lift({ cog: [0.014, 0.008] }); CHECK(!heavy.off && heavy.G.saidAny(/too much on one side/) && heavy.G.lean() < 2, `more on one corner than its motor can lift: it stays down and says so`);
  // its balance is a share of the lift: it stays balanced as the throttle goes up and down
  const G = onFeet({ cog: [0.0064, 0], bench: { thrustMax: 1.8 }, knobs: { stickClimb: 2 } }); G.set({ floorMax: 9 }); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(10);
  let tip = 0, lo = 1, hi = 0; for (const climb of [1, 0, -1, 0, 1, -1, 0]) { G.set({ climb }); G.run(0.7, () => { tip = Math.max(tip, G.lean()); const c = G.show().collective; lo = Math.min(lo, c); hi = Math.max(hi, c); }); }
  CHECK(tip < 3 && hi - lo > 0.5, `nose heavy, the throttle between ${f2(lo)} and ${f2(hi)}: it tips ${tip.toFixed(1)}° at most`);
  // every motor at full and it is knocked: the throttle comes down to make room for the correction, and goes back up
  const K = onFeet({ bench: { thrustMax: 1.8 } }), d = K.B.drone; K.run(0.5); K.set({ arm: 1 }); K.run(5.5); K.set({ manual: 1, throttle: 0 }); K.run(0.3);
  for (let u = 0.1; u < 0.95 && d.p[2] < 0.15; u += 0.01) { K.set({ throttle: u }); K.run(0.04); } K.set({ throttle: 1 }); K.run(0.8); const full = K.show().collective; d.w[0] += 5; let least = 1; K.run(1.2, () => { least = Math.min(least, K.show().collective); });
  CHECK(full > 0.97 && least < 0.92 && K.lean() < 3 && K.show().collective > 0.97, `knocked at full throttle (${f2(full)}): down to ${f2(least)} to right itself, then up again`);
  // gains of its own for each thing it does
  const M = armedReal({}, { gainHover: [1, 1, 1], gainMove: [1.5, 1, 1.25], gainLand: [0.5, 2, 1] }); M.set({ fly: 1 }); M.until(() => M.show().holdState === 2, 15); M.run(3); const h = M.show(); M.set({ pitch: 0.5 }); M.run(1.3); const m = M.show(); M.set({ pitch: 0 }); M.run(5); M.set({ fly: 0 }); M.run(1.3); const l = M.show();
  CHECK(Math.abs(h.rollP - 0.16) < 0.005 && Math.abs(m.rollP / m.rollI / (h.rollP / h.rollI) - 1.5) < 0.05 && Math.abs(m.rollD / m.rollI / (h.rollD / h.rollI) - 1.25) < 0.04 && Math.abs(l.rollP / l.rollD / (h.rollP / h.rollD) - 0.5) < 0.03, `its own gains hovering (P ${f2(h.rollP)}), moving (${f2(m.rollP)}) and landing (${f2(l.rollP)})`);
});

// The IMU dropping out (a loose wire; on 2026-12-16 it did as the motors spun up, 2 s before it flew): not up with it. In
// the air it flies on through the gaps: it landed, and over 50 ms it stopped the motors, so it fell
part(() => {
  const rig = o => { const G = realDrone(o || {}), d = G.B.drone, was = d.sensors, r = { G, on: 0 };
    d.sensors = function (...a) { const s = was.apply(this, a); if (r.on && r.on(this.t)) { for (let i = 1; i < 8; i++) s[i] = 0; } return s; }; G.run(0.5); return r; };
  const some = t => t % 0.08 < 0.008;   // (8 ms without a reading, 12 times a second)
  const A = rig(); A.on = () => true; A.G.run(0.5); A.G.set({ arm: 1 }); A.G.run(1); CHECK(A.G.phase() === 0 && A.G.saidAny(/arm refused: the IMU does not answer/), 'no IMU: it does not arm, and says why');
  const B = rig(); B.G.set({ arm: 1 }); B.G.run(5.5); B.on = some; B.G.run(0.3); B.on = 0; B.G.set({ fly: 1 }); B.G.run(1); const no = B.G.phase() === 2 && B.G.saidAny(/take off refused: IMU readings missed since Arm/);
  B.G.set({ fly: 0, arm: 0 }); B.G.run(1.5); B.G.set({ arm: 1 }); B.G.run(5.5); B.G.set({ fly: 1 }); B.G.run(6); CHECK(no && B.G.phase() >= 4, 'it missed readings as the motors idled: no take-off, until armed again without');
  const N = rig({ constants: { imuMiss: 0 } }); N.G.set({ arm: 1 }); N.G.run(5.5); N.on = some; N.G.run(0.3); N.G.set({ fly: 1 }); N.G.run(9); CHECK(N.G.phase() === 5 && Math.abs(N.G.z() - 0.8) < 0.1, 'imuMiss 0: it takes off all the same');
  const uneven = { bench: { cog: [0.0045, 0.002], motors: BENCH_DEFAULT.motors.map((m, i) => ({ ...m, power: i ? 1 : 0.93 })) } };
  for (const [what, on, most] of [['8 ms in every 80', some, 4], ['60 ms every second', t => t % 1 < 0.06, 4], ['150 ms every 2 s', t => t % 2 < 0.15, 5], ['300 ms', t => t % 10 < 0.3, 8]]) {
    const E = rig(uneven); E.G.set({ arm: 1 }); E.G.run(5.5); E.G.set({ fly: 1 }); E.G.run(8); E.on = on; let tip = 0, low = 9; E.G.run(12, () => { tip = Math.max(tip, E.G.lean()); low = Math.min(low, E.G.z()); });
    CHECK(E.G.phase() === 5 && low > 0.55 && tip < most, `${what} without the IMU in the air, nose heavy, a motor weak: it flies on (lowest ${f2(low)} m, ${tip.toFixed(1)}° at most)`);
  }
  const C = rig(); C.G.set({ arm: 1 }); C.G.run(5.5); C.G.set({ fly: 1 }); C.G.until(() => C.G.z() > 0.15, 5); C.on = some; C.G.run(9); CHECK(C.G.phase() === 5 && Math.abs(C.G.z() - 0.8) < 0.1, 'as it lifts off: up, and it flies on');
  const D1 = rig(); D1.G.set({ arm: 1 }); D1.G.run(5.5); D1.G.set({ fly: 1 }); D1.G.run(8); D1.on = () => true; let hit = 0; D1.G.run(8, () => { if (D1.G.z() > 0) hit = -D1.G.B.drone.v[2]; });
  CHECK(D1.G.phase() <= 2 && D1.G.z() === 0 && hit < 2, `gone for good at 0.8 m: gently down on what it has left (${f2(hit)} m/s; motors off it would be 3.9), then the motors stop`);
});

// The flight of 2026-12-16 14:39: the accelerometer 0.6 m/s² low with the motors up, and the ToF as it really is: 8 cm
// standing, junk just above that, now and then a reading 17 cm short. It went up past its height, as the ToF didn't count under 0.5 m
part(() => {
  for (const bias of [-0.6, 0, 0.6]) {
    const G = realDrone({ knobs: { pitchGain: 1.5 }, bench: { flow: { quality: 1, minRange: 0 } } }), d = G.B.drone; let fl = d.flow, said = 0.08, at = -1, n = 3, thr = 0;
    Object.defineProperty(d, 'flow', { configurable: true, get: () => fl, set(v) { if (this.t - at >= 0.1) { at = this.t; const r = v[10] + 0.08; n++; said = this.p[2] < 0.004 ? 0.08 : r < 0.12 ? (n % 2 ? 0.05 : 0.07) : r > 2.5 ? 0 : n % 9 === 0 ? Math.max(0.05, r - 0.17) : Math.round(r * 100) / 100; } fl = v.slice(); fl[10] = said; } });
    const st = d.step; d.step = function (us, dt) { thr = us.reduce((a, b) => a + b, 0) / us.length; st.call(this, us, dt); }; const se = d.sensors; d.sensors = function (...a) { const s = se.apply(this, a); if (thr > 1450) s[6] += bias; return s; };
    G.run(0.5); G.set({ arm: 1, liftHeight: 0.8 }); G.run(5.5); G.set({ fly: 1 }); let top = 0; G.run(15, () => { top = Math.max(top, G.z()); }); const z = G.z(), ph = G.phase(); G.set({ fly: 0 }); let hit = 0; const t0 = d.t, t = G.until(() => G.phase() === 2, 25, () => { if (G.z() > 0) hit = -d.v[2]; }) - t0;
    CHECK((ph === 5 || ph === 4) && top < 0.95 && z > 0.55 && t < 6 && hit < 0.5, `the accelerometer ${bias} m/s² off with the motors up, the ToF as in the 14:39 log: ${f2(z)} m (highest ${f2(top)}), landed in ${f2(t)} s at ${f2(hit)} m/s`);
  }
});

// The rangefinder wrong for good: stuck at what it read standing, the cargo hanging in front of it, or none at all, with the
// accelerometer 0.6 m/s² off either way. It never goes far, nothing stops in the air, and it lands gently
part(() => {
  for (const [what, says, most] of [['stuck at 8 cm', () => 0.08, 3.2], ['the cargo in front of it from 8 s on', (r, t) => t > 14 ? 0.09 : r + 0.08, 2.2], ['something in front of it a second in three', (r, t) => t % 3 < 1 ? 0.1 : r + 0.08, 1.6], ['none', () => 0, 2.2]]) for (const bias of [-0.6, 0.6]) {
    const G = realDrone({ knobs: { pitchGain: 1.5 }, bench: { flow: { quality: 1, minRange: 0 } } }), d = G.B.drone; let fl = d.flow, said = 0.08, at = -1, thr = 0;
    Object.defineProperty(d, 'flow', { configurable: true, get: () => fl, set(v) { if (this.t - at >= 0.1) { at = this.t; said = Math.round(100 * says(v[10], this.t)) / 100; } fl = v.slice(); fl[10] = said; } });
    const st = d.step; d.step = function (us, dt) { thr = us.reduce((a, b) => a + b, 0) / us.length; st.call(this, us, dt); }; const se = d.sensors; d.sensors = function (...a) { const s = se.apply(this, a); if (thr > 1450) s[6] += bias; return s; };
    let top = 0, cut = 0, hit = 0; const see = () => { top = Math.max(top, G.z()); if (G.z() > 0.1 && G.motors().some(m => m < 0.2)) cut = 1; if (G.z() > 0) hit = -d.v[2]; };
    G.run(0.5); G.set({ arm: 1, liftHeight: 0.8 }); G.run(5.5); G.set({ fly: 1 }); G.run(25, see); const z = G.z(), ph = G.phase(); G.set({ fly: 0 }); G.until(() => G.phase() === 2, 25, see);
    CHECK(ph === 5 && !cut && z > 0.4 && z < 1.4 && top < most && G.phase() === 2 && G.z() === 0 && hit < 0.6, `the rangefinder: ${what}, the accelerometer ${bias} m/s² off: ${f2(z)} m after 25 s, the highest ${f2(top)}, down at ${f2(hit)} m/s`);
  }
});

// the Pi itself dead in flight (no frames at all, not only its program): the ESP32 comes down by itself and stops; back
// on the way down, it flies on
part(() => {
  const up = () => { const G = flightBench(); G.run(0.5); G.set({ arm: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8); return G; };
  const G = up(); G.B.piOff = true; let hit = 0, cut = 0; G.run(12, () => { if (G.z() > 0) hit = -G.B.drone.v[2]; if (G.z() > 0.1 && G.motors().some(m => m < 0.1)) cut = 1; });
  CHECK(G.z() === 0 && !cut && hit < 0.5 && G.motors().every(m => m === 0), `the Pi dead at 0.8 m: down by itself at ${f2(hit)} m/s, then the motors stop`);
  const K = up(); K.B.piOff = true; K.run(1.2); const low = K.z(); K.B.piOff = false; K.run(6);
  // (frozen, it didn't see itself sink: it takes that for the floor being higher)
  CHECK(low < 0.78 && K.phase() === 5 && Math.abs(K.z() - 0.8) < 0.15, `the Pi back after 1.2 s (${f2(low)} m): it flies on, ${f2(K.z())} m`);
});

// armed the moment it starts, while it still settles on its feet (LiftLab's Arm on a paused simulation): that turning is
// not the gyro's offset. It was flown on, 1.6 deg/s off: the level drifted to 25 deg, and the drone up and sideways with it
part(() => {
  const G = flightBench(), c = G.B.drone.cfg, own = c.gyroBias.slice(), off = () => { const a = G.show(); return Math.hypot(G.B.drone.w[0] - a.gx, G.B.drone.w[1] - a.gy) * D; };
  c.gyroBias = [own[0] + 0.15, own[1] - 0.1, own[2]]; G.run(0.1); G.set({ arm: 1 }); c.gyroBias = own; G.run(5.5);
  let sum = 0, n = 0; G.run(1, () => { sum += off(); n++; }); const armed = G.phase();
  G.set({ fly: 1 }); G.run(30); const a = G.B.drone.attitude(), s = G.show(), tilt = Math.max(Math.abs(a.roll * D - s.roll), Math.abs(a.pitch * D - s.pitch));
  CHECK(armed === 2 && sum / n < 1.2 && G.phase() === 5 && tilt < 3 && Math.abs(G.z() - 0.8) < 0.15,
    `armed at once, settling at 10 deg/s: the gyro's offset is ${f2(sum / n)} deg/s off, half a minute up its level is ${f2(tilt)} deg off, at ${f2(G.z())} m`);
});

// the manual throttle: on the floor no I terms (they wound up there and tipped the real drone forward as it got
// light, 2026-12-12); they come on once it rises, and go again with the throttle down
part(() => {
  const M = flightBench(), mode = () => M.show().mode;
  M.run(0.5); M.set({ arm: 1 }); M.run(5.5); M.set({ manual: 1 }); M.run(0.2);
  M.set({ throttle: 0.5 }); M.run(2);
  CHECK(M.phase() === 7 && mode() === 3 && M.z() < 0.01 && !M.saidAny(/manual: off the ground/),
    `manual at 0.5, under the hover: on the floor, the flight controller holds level without I terms (its mode ${mode()})`);
  let t = 0; const up = M.until(() => { t += 0.001; M.set({ throttle: Math.min(0.8, 0.5 + 0.1 * t) }); return M.saidAny(/manual: off the ground/); }, 6);
  const z1 = M.z(); M.run(0.3);
  CHECK(up > 0 && mode() === 4 && z1 < 0.15, `the throttle up: it said it was off the ground at ${z1.toFixed(2)} m (${M.z().toFixed(2)} m 0.3 s later), the I terms on (mode ${mode()})`);
  M.set({ throttle: 0.6 }); M.until(() => M.z() < 0.005, 10); M.set({ throttle: 0.2 }); M.run(0.5);
  CHECK(mode() === 3, `back down and the throttle under ${M.consts.manualFly}: on the floor again (mode ${mode()})`);
  M.set({ throttle: 0, manual: 0 }); M.run(0.5);
  CHECK(M.phase() === 2, 'and out of manual: idling');
  const learnt = +(M.B.logs.map(M.text).find(x => /manual: off the ground .*hover about/.test(x)) || '').match(/hover about ([\d.]+)/)?.[1];
  M.set({ manual: 1 }); M.run(0.2); M.set({ throttle: 0.55 }); M.run(1); M.mark();
  M.set({ throttle: 0.62 }); M.run(0.2);
  CHECK(learnt > 0.55 && learnt < 0.75 && mode() === 4 && M.saidAny(/manual: off the ground .*\(past .* of the hover/) && M.z() < 0.01,
    `it learnt the hover (${learnt}; the bench's 0.65): the next time the I terms come on at 0.62, before it rises (mode ${mode()}, ${M.z().toFixed(2)} m)`);
});

console.log(fails ? `${fails} FAILED` : 'the flight program: ok');
process.exit(fails ? 1 : 0);
