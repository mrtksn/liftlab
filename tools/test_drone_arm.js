// Arm on the real drone (js/drone-arm.js): a held program runs first; a refusal, a program that can't run and silence
// are each said (on screen and in the console) and turn the switch back off; connecting is no press; the banner says
// what keeps the drone from flying.
//   node tools/test_drone_arm.js
'use strict';
const fs = require('fs'), path = require('path'), vm = require('vm');
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? '  ok  ' : '  FAIL'} ${what}`); if (!ok) fails++; };

let tick = null, now = 0;
const W = { on: true, arm: 0, st: ['Running', ''], pi: null, phase: 0, prog: [true, ''], ran: 0, said: [] };
const ctx = {
  console, setInterval: f => { tick = f; return 0; }, performance: { now: () => now },
  droneOn: () => W.on, rtPilotKnob: () => ({}), rtPilotOn: () => W.arm > 0.5, rtPilotDo: () => { W.arm = W.arm > 0.5 ? 0 : 1; },
  runtimeState: () => W.st, dlPiState: () => W.pi, dlPiShow: () => W.phase, dlProgLine: () => W.prog,
  runtimeCtl: c => { if (c === 'run') W.ran++; }, DL: { rt: { logs: [] } },
  liftlabConsole: { write: (lvl, src, t) => W.said.push(`${lvl} ${src}: ${t}`) },
};
ctx.globalThis = ctx;
vm.createContext(ctx);
vm.runInContext(fs.readFileSync(path.join(__dirname, '..', 'js', 'drone-arm.js'), 'utf8') + '\nthis.T = { ARM, droneWaits };', ctx);
const { droneWaits } = ctx.T;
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
W.st = ['Running', '']; W.phase = 1; run(0.6);
CHECK(W.arm === 1 && !W.said.some(s => /Not armed/.test(s)), 'then it arms (the Pi\'s phase): nothing more said');
W.arm = 0; W.phase = 0; run(0.4);

fresh(); W.pi = ['Pi program halted', 'panic: the knobs stopped coming (no link for 0.5 s)']; W.arm = 1; run(0.2);
CHECK(W.ran === 1, 'the Pi program halted, the ESP32\'s running: Run too');
W.pi = null; run(3);
CHECK(W.arm === 0 && W.said.some(s => /^error Arm: Not armed: no answer from the drone's program$/.test(s)), 'no word at all: said, and the switch back off');

fresh(); W.st = ['Error', 'stopped: a trap at step 5']; W.arm = 1; run(0.4);
CHECK(W.arm === 0 && W.ran === 0 && W.said.some(s => /Not armed: the program can't run: stopped: a trap/.test(s)), 'a program that can\'t run: not run, said why');
now += 9000; W.st = ['Running', '']; W.arm = 0; run(0.4);

fresh(); W.prog = [false, 'another']; W.arm = 1; run(3);
CHECK(W.said.some(s => /no answer: the drone runs another program than the design's/.test(s)), 'silence from another program: says the drone runs another');
W.prog = [true, '']; now += 9000;

W.st = ['Halted', 'panic: the knobs stopped coming (no link for 0.5 s)'];
CHECK(JSON.stringify(droneWaits()) === JSON.stringify(['Halted', 'panic: the knobs stopped coming (no link for 0.5 s). Arm or Run clears it', 'bad']), 'banner: halted, and why');
W.st = ['Running', '']; W.pi = ['Pi program halted', 'panic: from the IDE'];
CHECK(droneWaits()[0] === 'Pi program halted', 'banner: the Pi program halted');
W.pi = null; CHECK(droneWaits() === null, 'banner: all running, nothing');

console.log(fails ? `${fails} FAILED` : 'all passed');
process.exit(fails ? 1 : 0);
