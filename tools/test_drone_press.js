// Controls that must be answered (js/drone-press.js), with a stand-in drone and simulator: a button stays pressed until
// the drone has it and then is pressed once; a tick when the program answers; a cross and why when it refuses, when it
// says nothing and when it was never heard; Take off and Manual back off then; any kind of control with "ack"; Run and
// Stop sent again until the telemetry shows them.
//   node tools/test_drone_press.js
'use strict';
const fs = require('fs'), path = require('path'), vm = require('vm');
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? '  ok  ' : '  FAIL'} ${what}`); if (!ok) fails++; };
const js = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');

const K = [
  { name: 'arm', label: 'Arm', kind: 'switch', pilot: 'arm', min: 0, max: 1, value: 0 }, { name: 'fly', label: 'Take off (off: land)', kind: 'switch', pilot: 'fly', min: 0, max: 1, value: 0 },
  { name: 'manual', label: 'Manual throttle (rope tests)', kind: 'switch', ack: true, min: 0, max: 1, value: 0 }, { name: 'holdPosition', label: 'Hold position', kind: 'button', ack: true, min: 0, max: 1, value: 0 },
  { name: 'forward', label: 'Forward', kind: 'button', ack: true, min: 0, max: 1, value: 0 }, { name: 'plain', label: 'Plain', kind: 'button', min: 0, max: 1, value: 0 },
  { name: 'liftHeight', label: 'lift-off height', kind: 'slider', ack: true, min: 0, max: 3, value: 1 }, { name: 'kp', label: 'P', kind: 'slider', min: 0, max: 3, value: 1 },
  { name: 'sequential', label: 'Sequential arming', kind: 'switch', keep: true, ack: true, min: 0, max: 1, value: 1 },
  { name: 'hop', label: 'Hop', kind: 'button', ack: true, min: 0, max: 1, value: 0 }];
// one page with a drone (or the simulator): link up/down, the program's answers after each knob frame it gets
function world(onDrone) {
  let tick = null, now = 100;
  const W = { on: onDrone, up: true, down: true, phase: 2, flags: 4, st: ['Running', ''], got: {}, rises: {}, ctl: [], takes: true, program: () => {}, said: [] };
  const R = { drone: onDrone, t: 0, C: { pi: {}, panel: { knobs: K, pi: { show: ['phase'] } } }, knobs: Object.fromEntries(K.map(k => [k.name, k.value])), pulses: new Set(), logs: [], tel: new Float32Array(40), piTel: new Float32Array(40), pi: { show: [2] } };
  const ctx = { console, setInterval: f => { tick = f; }, performance: { now: () => now * 1000 }, ARM: { note: null, start: 0 }, DL: { rt: R, telT: now, seq: 0 }, DL_T: { FLAGS: 2 }, DL_KNOB_SEQ: 7,
    dlNow: () => now, dlFresh: (s = 1.5) => s, dlPace: () => ({}), dlPressFrames: () => 3, droneOn: () => W.on, rtNow: () => R, runtimeState: () => W.st, dlAsleep: () => false, dlPiShow: () => W.phase,
    dlCtl: c => { W.ctl.push(c); if (W.up && W.takes) W.flags = c === 1 ? 5 : c === 2 ? 4 : W.flags; }, armDrop: () => { W.dropped = true; }, linkLost: () => !!W.lost, robotWord: () => 'drone', liftlabConsole: { write: (l, s, t) => W.said.push(t) } };
  ctx.globalThis = ctx; vm.createContext(ctx);
  vm.runInContext(js('rt-program.js').match(/^const rtLabel = .*$/m)[0], ctx);
  vm.runInContext(js('drone-press.js') + '\nthis.P = { PRESS, pressState, pressFrame, pressSent, pressSim, pressWant, pressFresh, pressHeard };', ctx);
  const P = ctx.P, log = text => R.logs.push({ text }), was = {};
  const gets = v => K.forEach((k, i) => { if (v[i] !== was[k.name]) { const w0 = was[k.name]; was[k.name] = v[i]; if (w0 !== undefined) { if (k.kind === 'button' && v[i]) W.rises[k.name] = (W.rises[k.name] || 0) + 1; W.program(k.name, v[i], log); } } });
  let n = 0;
  const run = s => { for (let t = 0; t < s - 1e-9; t += 0.05) {
    now += 0.05; n++;
    if (W.on) {
      const down = P.pressFrame(R), v = K.map(k => k.kind === 'button' ? down(k.name) : R.knobs[k.name]), seq = ++ctx.DL.seq; P.pressSent(R, v, seq);
      if (W.up) { gets(v); W.seq = seq; }
      if (W.down) { R.tel[7] = R.piTel[7] = W.seq || 0; R.tel[2] = R.piTel[2] = W.flags; ctx.DL.telT = R.piTelT = now; }
    } else if (!W.paused) { R.t += 0.05; if (R.pulses.size) P.pressSim(R); gets(K.map(k => k.kind === 'button' ? (R.pulses.has(k.name) ? 1 : 0) : R.knobs[k.name])); R.pulses.clear(); R.pi.show[0] = W.phase; }
    if (n % 2 === 0) tick();
  } };
  const st = name => { const x = P.pressState(name); return x ? x.s + (x.why ? ': ' + x.why : '') : ''; };
  R.piTelT = now; run(0.5);
  return { W, R, P, ctx, run, st, log, press: n => R.pulses.add(n), set: (n, v) => { R.knobs[n] = v; }, note: () => ctx.ARM.note && now * 1000 < ctx.ARM.note.until ? ctx.ARM.note.w.join(' | ') : '' };
}

for (const real of [true, false]) {
  const at = real ? 'the drone: ' : 'the simulator: ';
  let w = world(real); const { W } = w;
  CHECK(!w.st('fly') && !w.note(), at + 'connecting is no press');
  W.program = (n, v, log) => { if (n === 'fly' && v) { log('take off refused: still arming. Press it again once armed'); } };
  W.phase = 1; w.set('fly', 1); w.run(0.4);
  CHECK(w.st('fly') === 'no: still arming. Press it again once armed' && w.R.knobs.fly === 0, at + 'Take off while arming: a cross, why, and the switch back off');
  CHECK(w.note() === 'Take off refused | still arming. Press it again once armed | warn', at + 'and in the banner (' + w.note() + ')');
  w.run(1); CHECK(w.st('fly').startsWith('no'), at + 'the switch going back is no press (Land)');
  W.program = (n, v, log) => { if (n === 'fly') { log(v ? 'lifting off: to 1 m' : 'landing'); W.phase = v ? 3 : 6; } }; W.phase = 2; w.ctx.ARM.note = null;
  w.set('fly', 1); w.run(0.4); CHECK(w.st('fly') === 'ok' && w.R.knobs.fly === 1 && !w.note(), at + 'armed: a tick, nothing in the banner');
  w.run(2); CHECK(!w.st('fly'), at + 'the tick goes');
  w.set('fly', 0); w.run(0.4); CHECK(w.st('fly') === 'ok', at + 'Land: a tick');
  W.program = () => {}; W.phase = 2; w.set('fly', 1); w.run(1); CHECK(w.st('fly') === 'wait' && w.R.knobs.fly === 1, at + 'no answer yet: it waits');
  w.run(3.5); CHECK(w.st('fly') === 'no: no answer from the program' && w.R.knobs.fly === 0, at + 'no answer: an error, the switch back off');
  W.program = (n, v, log) => { if (n === 'holdPosition' && v) log('position hold on'); if (n === 'liftHeight') log('lift-off height set'); if (n === 'sequential') log('received Sequential arming (1 on, 0 off)'); };
  w.press('holdPosition'); w.run(0.5); CHECK(w.st('holdPosition') === 'ok' && W.rises.holdPosition === 1, at + 'a button answered: a tick, pressed once');
  w.set('liftHeight', 2); w.run(0.4); CHECK(w.st('liftHeight') === 'ok', at + 'a slider with ack: answered');
  w.set('sequential', 0); w.run(0.4); CHECK(w.st('sequential') === 'ok', at + 'a setting with ack: answered');
  W.program = () => {}; w.set('liftHeight', 1); w.set('sequential', 1); w.set('kp', 2); w.press('plain'); w.run(0.3);
  CHECK(w.st('liftHeight') === 'wait' && !w.st('kp') && !w.st('plain'), at + 'a slider waits; those without ack show nothing');
  w.run(4); CHECK(w.st('liftHeight').startsWith('no') && w.R.knobs.liftHeight === 1 && w.R.knobs.sequential === 1, at + 'unanswered: an error; a setting stays as it was put');
  W.program = (n, v, log) => { if (n === 'forward' && v) log('forward 0.3 for 2 s'); };
  w.press('forward'); w.run(0.5); CHECK(w.st('forward') === 'ok', at + 'Forward: taken'); w.log('move refused: no position hold after 4 s'); w.run(0.2);
  CHECK(/^Move refused \| no position hold/.test(w.note()), at + 'refused later: said');
  W.program = (n, v, log) => { if (v && (n === 'holdPosition' || n === 'manual')) log(n === 'manual' ? 'manual refused: throttle down first' : 'position hold on'); };
  w.press('holdPosition'); w.set('manual', 1); w.run(0.5);
  CHECK(w.st('holdPosition') === 'ok' && w.st('manual') === 'no: throttle down first' && w.R.knobs.manual === 0, at + 'two at once: each its own answer');
}
{ // the simulator, its link lost (Health): nothing gets there
  const w = world(false); w.W.lost = true; w.press('forward'); w.run(4); CHECK(w.st('forward') === 'no: it didn\'t reach the drone', 'the simulator, its link lost: ' + w.st('forward'));
}
{ // a button with a short name: "Hop"
  const w = world(true); w.W.program = (n, v, log) => { if (v && n === 'hop') log('it hops'); };
  w.press('hop'); w.run(1); CHECK(w.st('hop') === 'ok', 'a short name is answered too: ' + w.st('hop'));
}
{ // the simulator paused, or not running
  const w = world(false); w.W.paused = true; w.set('fly', 1); w.run(10); CHECK(w.st('fly') === 'wait' && w.R.knobs.fly === 1, 'the simulator paused: it waits, no error');
  w.W.paused = false; w.W.st = ['Ready', '']; w.run(1); CHECK(!w.st('fly') && w.R.knobs.fly === 1, 'before Run: nothing is asked of it');
}
{ // lost on the way
  const w = world(true), { W } = w; W.program = (n, v, log) => { if (v && n === 'holdPosition') log('position hold on'); };
  W.up = false; w.press('holdPosition'); w.run(0.8); W.up = true; w.run(0.6);
  CHECK(W.rises.holdPosition === 1 && w.st('holdPosition') === 'ok', 'the link out for 0.8 s: the button stays pressed until the drone has it, once');
  w.press('holdPosition'); w.run(0.1); w.press('holdPosition'); w.run(1); CHECK(W.rises.holdPosition === 3, 'pressed twice quickly: two presses (' + W.rises.holdPosition + ')');
  W.up = false; w.set('fly', 1); w.press('forward'); w.run(4); CHECK(/didn't reach the drone/.test(w.st('fly')) && w.R.knobs.fly === 0 && /didn't reach/.test(w.st('forward')), 'never heard: an error; Take off off, so it can\'t act later');
  W.up = true; w.run(1); CHECK(!W.rises.forward && !W.phase3, 'the link back: nothing old happens');
  w.ctx.DL.seq = 5; W.seq = 9000; W.up = false; w.run(0.2); CHECK(w.P.pressHeard(6) === false, 'a number another page sent doesn\'t count');
}
{ // Stop and Run
  const w = world(true), { W } = w;
  W.up = false; w.ctx.dlCtl(1); w.P.pressWant('stop'); w.run(1.2); CHECK(W.ctl.filter(c => c === 1).length > 3 && /^Stop not confirmed/.test(w.note()), 'Stop lost: sent again, and said');
  W.up = true; w.run(0.6); const n = W.ctl.length; CHECK(W.flags === 5 && /^Motors stopped/.test(w.note()), 'until it stopped'); w.run(1); CHECK(W.ctl.length === n, 'then no more');
  W.up = false; w.ctx.dlCtl(2); w.P.pressWant('run'); w.run(0.5); W.up = true; w.run(0.5); const m = W.ctl.length; CHECK(W.flags === 4, 'Run lost: sent again until it runs'); w.run(1); CHECK(W.ctl.length === m, 'then no more');
  W.flags = 5; W.takes = false; w.P.pressWant('run'); w.run(4); CHECK(/^Not running/.test(w.note()), 'it never runs: said'); const k = W.ctl.length; w.run(1); CHECK(W.ctl.length === k, 'and given up on');
  w.P.pressWant('run'); w.P.pressWant('stop'); const j = W.ctl.length; W.flags = 4; w.run(0.6); CHECK(W.ctl.slice(j).every(c => c === 1), 'Stop after Run: only Stop'); CHECK(W.dropped, 'Stop drops an Arm that still waits');
}
console.log(fails ? `${fails} FAILED` : 'all passed'); process.exit(fails ? 1 : 0);
