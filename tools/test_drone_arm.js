// Arm on the real drone (js/drone-arm.js): a held program runs first; a refusal, a program that can't run and silence
// are each said (on screen and in the console) and turn the switch back off; connecting is no press; the banner says
// what keeps the drone from flying.
//   node tools/test_drone_arm.js
'use strict';
const fs = require('fs'), path = require('path'), vm = require('vm');
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? '  ok  ' : '  FAIL'} ${what}`); if (!ok) fails++; };

let tick = null, now = 0;
const W = { on: true, arm: 0, st: ['Running', ''], pi: null, phase: 0, prog: [true, ''], ran: 0, said: [], imu: 1, logs: true, sensors: 0, outs: 4, wired: 4 };
const K = [{ name: 'arm', label: 'Arm', kind: 'switch', pilot: 'arm' }, { name: 'fly', label: 'Take off (off: land)', kind: 'switch', pilot: 'fly' }, { name: 'forward', label: 'Forward', kind: 'button' }];
const ctx = {
  console, setInterval: f => { tick = f; return 0; }, performance: { now: () => now },
  droneOn: () => W.on, rtPilotKnob: () => ({ k: K[0] }), rtPilotOn: () => W.arm > 0.5, rtPilotDo: () => { W.arm = W.arm > 0.5 ? 0 : 1; },
  runtimeState: () => W.st, dlPiState: () => W.pi, dlPiShow: () => W.phase, dlProgLine: () => W.prog,
  runtimeCtl: c => { if (c === 'run') W.ran++; }, DL: { rt: { C: { panel: { knobs: K } }, logs: [], get tel() { const f = new Float32Array(40); f[11 + 7] = W.imu; f[9] = W.wired; return f; } }, telT: 0 },
  cfg: { comps: [{ type: 'motor' }] }, sensorsOf: () => Array(W.sensors).fill({}), dlNow: () => 0, dlFresh: () => 1, DL_T: { NOUT: 9, S: 11 }, rtDesignOutputs: () => Array(W.outs).fill({}), dlLink: () => ({ logs: W.logs }),
  robotFlies: () => ctx.cfg.comps.some(c => c.type === 'motor'), robotWord: () => 'drone', robotSays: s => s,
  liftlabConsole: { write: (lvl, src, t) => W.said.push(`${lvl} ${src}: ${t}`) },
};
ctx.globalThis = ctx;
vm.createContext(ctx);
const src = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
vm.runInContext(src('rt-program.js').match(/^const rtLabel = .*$/m)[0], ctx);
vm.runInContext(src('drone-press.js'), ctx);
vm.runInContext(src('drone-arm.js') + '\nthis.T = { ARM, droneWaits, armTaken, mark: () => pressState("arm")?.s || "", stop: () => { pressWant("stop"); } };', ctx);
const { droneWaits, armTaken } = ctx.T;
const run = s => { for (let t = 0; t < s; t += 0.2) { now += 200; tick(); } };
const log = text => ctx.DL.rt.logs.push({ text });
const fresh = () => { W.said = []; W.ran = 0; };

W.arm = 1; run(0.4);
CHECK(W.arm === 1 && !W.said.length, 'connecting with Arm on: no press, nothing said');
W.arm = 0; run(0.4);

fresh(); W.arm = 1; run(0.2); log('arm refused: not level, tilted deg 23'); run(0.4);
CHECK(W.arm === 0, 'refused: the switch goes back off');
CHECK(W.said.some(s => /^warning Arm: Not armed: not level, tilted deg 23$/.test(s)), 'refused: the console says why');
CHECK(JSON.stringify(droneWaits()) === JSON.stringify(['Not armed', 'not level, tilted deg 23', 'warn']), 'refused: the banner says why');
now += 9000; CHECK(droneWaits() === null, 'the note goes after a while');

fresh(); W.st = ['Halted', 'panic: the knobs stopped coming (no link for 0.5 s)']; W.arm = 1; run(0.2);
CHECK(W.ran === 1 && W.said.some(s => /^info Arm: Run first \(Halted: panic: the knobs stopped coming/.test(s)), 'halted after a panic: Arm runs the program first, and says so');
CHECK(W.arm === 0 && droneWaits()[0] === 'Arming', 'meanwhile Arm stays off (an Arm before it runs is refused), the banner says it\'s arming');
run(2);
CHECK(W.arm === 0 && !W.said.some(s => /Not armed/.test(s)), 'a slow link: still waiting for it to run, not given up');
W.st = ['Running', '']; run(0.2);
CHECK(W.arm === 1, 'running: Arm goes on');
W.phase = 1; run(4);
CHECK(W.arm === 1 && !W.said.some(s => /Not armed/.test(s)), 'then it arms (the Pi\'s phase): nothing more said');
W.arm = 0; W.phase = 0; run(0.4);

fresh(); W.pi = ['Pi program halted', 'panic: the knobs stopped coming (no link for 0.5 s)']; W.arm = 1; run(0.2);
CHECK(W.ran === 1, 'the Pi program halted, the ESP32\'s running: Run too');
W.pi = null; run(3.4);
CHECK(W.arm === 0 && W.said.some(s => /^error Arm: Not armed: no answer from the drone's program$/.test(s)), 'no word at all: said, and the switch back off');

fresh(); W.st = ['Error', 'stopped: a trap at step 5']; W.arm = 1; run(0.4);
CHECK(W.arm === 0 && W.ran === 0 && W.said.some(s => /Not armed: the program can't run: stopped: a trap/.test(s)), 'a program that can\'t run: not run, said why');
now += 9000; W.st = ['Running', '']; W.arm = 0; run(0.4);

fresh(); W.st = ['Halted', 'x']; W.arm = 1; run(9);
CHECK(W.arm === 0 && W.said.some(s => /Not armed: the program didn't start \(Halted: x\)/.test(s)), 'it never runs: said, Arm off');
W.st = ['Running', '']; now += 9000;

fresh(); W.imu = 0; W.arm = 1; run(0.4);
CHECK(W.arm === 0 && W.ran === 0 && W.said.some(s => /Not armed: the flight controller reads no IMU/.test(s)), 'no IMU: not armed, said');
now += 9000; CHECK(droneWaits()[0] === 'No IMU', 'banner: no IMU');
ctx.cfg.comps = []; CHECK(droneWaits() === null, 'a robot whose design has no propeller and no IMU: nothing is missing');
W.sensors = 1; CHECK(droneWaits()[0] === 'No IMU', 'a robot whose design has one: said'); W.sensors = 0; ctx.cfg.comps = [{ type: 'motor' }];
W.imu = NaN; CHECK(droneWaits() === null, 'the IMU left out of the telemetry: unknown, nothing said');
W.imu = 1;

// The ESP32 was never sent its wiring, or an old one: it runs any program, and drives nothing (or not all)
fresh(); W.wired = 0; W.imu = 0; W.arm = 1; run(0.4);
CHECK(W.arm === 0 && W.ran === 0 && W.said.some(s => /Not armed: the ESP32's wiring has no motor: Computers/.test(s)), 'no wiring on the ESP32: not armed, said');
now += 9000; CHECK(droneWaits()[0] === 'No wiring', 'banner: no wiring, before what follows from it (no IMU)');
W.imu = 1; W.st = ['Ready', '']; CHECK(droneWaits()[0] === 'No wiring', 'Ready, without its wiring: said before Run is asked for'); W.st = ['Running', ''];
W.wired = 3; CHECK(/^the ESP32's wiring has 3 of 4 motors: /.test(droneWaits()[1]), 'an old wiring: how many of the motors it drives');
ctx.DL.telT = -5; CHECK(droneWaits() === null, 'nothing heard lately: unknown, nothing said'); ctx.DL.telT = 0;
W.wired = 5; CHECK(droneWaits() === null, 'more on the board than the design has: nothing is missing');
W.outs = W.wired = 0; CHECK(droneWaits() === null, 'a design without a motor: nothing is missing'); W.outs = W.wired = 4;

fresh(); W.logs = false; W.arm = 1; run(3.4);
CHECK(W.said.some(s => /no answer: Program logs are off for this link/.test(s)), 'silence with Program logs off: says so');
W.logs = true; now += 9000;

fresh(); W.prog = [false, 'another']; W.arm = 1; run(3.4);
CHECK(W.said.some(s => /no answer: the drone runs another program than the design's/.test(s)), 'silence from another program: says the drone runs another');
W.prog = [true, '']; now += 9000;

// Taken over from a drone that flies (the page came back): whatever the drone says or doesn't, Arm stays as it was
for (const [what, set] of Object.entries({
  'no word yet': { st: ['–', 'no word'] }, 'the Pi not heard yet': { pi: ['Pi program', 'not heard'] }, 'the Pi said to be halted': { pi: ['Pi program halted', 'x'] },
  'an error in its state': { st: ['Error', 'x'] }, 'no IMU': { imu: 0 }, 'no phase, no log line': {},
})) {
  fresh(); W.arm = 0; W.st = ['Running', '']; W.pi = null; W.imu = 1; run(0.4);
  Object.assign(W, set); W.arm = 1; armTaken(); run(12);
  CHECK(W.arm === 1 && !W.ran && !W.said.length, `taken over in flight, ${what}: Arm stays on, nothing run`);
}
W.st = ['Running', '']; W.pi = null; W.imu = 1;
fresh(); W.arm = 0; run(0.4); W.st = ['Halted', 'x']; W.arm = 1; run(0.4); W.st = ['Running', '']; W.arm = 1; armTaken(); run(12);
CHECK(W.arm === 1 && !W.said.some(s => /Not armed/.test(s)), 'taken over while an Arm pressed here still waited: that wait ends, Arm stays on');
fresh(); W.arm = 0; run(0.4); W.arm = 1; run(0.2); log('arm refused: calibrate first'); run(0.4);
CHECK(W.arm === 0, 'after it, a press is a press again: refused, back off');
W.arm = 0; run(0.4); now += 9000;

// Take off pressed right after Arm: its refusal is not Arm's
fresh(); W.arm = 1; run(0.2); log('take off refused: still arming. Press it again once armed'); log('command refused: fly first (Arm, then Take off)'); run(0.4);
CHECK(W.arm === 1 && ctx.T.mark() === 'wait' && !W.said.length, 'Take off refused while it arms: Arm stays on, still waiting for its own answer');
log('arming: Sequential ON, one motor after another'); run(0.4); CHECK(W.arm === 1 && ctx.T.mark() === 'ok', 'then its answer: a tick');
W.arm = 0; run(0.4);
// Stop while Arm still waits for the program to start: it must not arm afterwards
fresh(); W.st = ['Halted', 'x']; W.arm = 1; run(0.4); CHECK(W.ran === 1 && W.arm === 0 && ctx.T.mark() === 'wait', 'Arm waits for the program to start');
ctx.T.stop(); W.st = ['Running', '']; run(3); CHECK(W.arm === 0 && ctx.T.mark() === '', 'Stop meanwhile: it never arms, even if the program then runs');
now += 9000;

W.st = ['Halted', 'panic: the knobs stopped coming (no link for 0.5 s)'];
CHECK(JSON.stringify(droneWaits()) === JSON.stringify(['Halted', 'panic: the knobs stopped coming (no link for 0.5 s). Arm or Run clears it', 'bad']), 'banner: halted, and why');
W.st = ['Running', '']; W.pi = ['Pi program halted', 'panic: from the IDE'];
CHECK(droneWaits()[0] === 'Pi program halted', 'banner: the Pi program halted');
W.pi = null; CHECK(droneWaits() === null, 'banner: all running, nothing');

console.log(fails ? `${fails} FAILED` : 'all passed');
process.exit(fails ? 1 : 0);
