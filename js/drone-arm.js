'use strict';
// Arm on the real drone, however it's switched on (Control, the keys): a program that's held (Ready, or halted after a
// panic, on the ESP32 or on the Pi) runs first, and Arm goes on once both say they run (a slow link takes seconds, and
// an Arm that came first would be refused: the flight controller not running yet); a drone whose IMU reads nothing
// isn't armed at all. What comes of it is said on screen (the banner over the 3D view,
// ui.js renderLaunch) and in the console: why the drone refused (its program's log: not level, calibrate first …), that
// it can't run, or that nothing answered. Refused or unanswered, the switch goes back off. While connected, the banner
// also says when a program on the drone isn't running, and why.

const ARM = { live: false, was: false, wait: false, t: 0, last: null, note: null, start: 0 };
const ARM_WAIT = 3;     // [s] for the drone's word on an Arm
const ARM_START = 8;    // [s] for its programs to run after Run
const ARM_SHOW = 8;     // [s] a note stays on screen

// Its control shows it waits, a tick, or why not (drone-press.js)
function armMark(s, why) { const p = rtPilotKnob('arm'); if (p?.k && typeof pressMark === 'function') pressMark(p.k.name, s, why); }
function armNote(title, why, tone = 'bad') {
  ARM.note = { w: [title, why, tone], until: performance.now() + ARM_SHOW * 1000 };
  armMark('no', why);
  globalThis.liftlabConsole?.write(tone === 'bad' ? 'error' : 'warning', 'Arm', `${title}: ${why}`);
}
function armOff() {
  if (rtPilotOn('arm')) { rtPilotDo('arm'); if (typeof LAB !== 'undefined') LAB.frame?.contentWindow?.fcIde?.knobIs?.(rtPilotKnob('arm').k.name, 0); }   // (its switch in the FC lab too)
  ARM.was = false;
}
// A design with a propeller: it flies, or may. One without (a robot on the ground) misses no IMU if it has none.
const armFlies = () => cfg.comps.some(c => c.type === 'motor');
// Whether the flight controller reads its IMU: false when it says it doesn't, null when unknown (left out of the telemetry) or it needs none
function armImuOk() { if (!armFlies() && !sensorsOf('imu').length) return null; const f = DL.rt?.tel, v = f && dlNow() - DL.telT < dlFresh() ? f[DL_T.S + 7] : NaN; return Number.isFinite(v) ? v > 0.5 : null; }
const ARM_NO_IMU = 'the flight controller reads no IMU: check its wiring (SDA, SCL, 3.3 V, ground)';
// The design's motors the ESP32 doesn't drive: [how many it does, of how many], when its wiring wasn't sent or has
// changed since (it says how many outputs it has; the design's are counted the same way). null when it drives them all, or unknown.
function armUnwired() { const f = DL.rt?.tel, n = f && dlNow() - DL.telT < dlFresh() ? f[DL_T.NOUT] | 0 : NaN, of = rtDesignOutputs().length; return n < of ? [n, of] : null; }
const armWireSay = ([n, of]) => `the ESP32's wiring has ${n ? `${n} of ${of} motors` : 'no motor'}: Computers → ESP32 → Install…`;
// Both programs run (the Pi's, when the drone has one)
const armRuns = () => runtimeState()?.[0] === 'Running' && !dlPiState();
// Arm on, by this page: the drone's answer is waited for from here
function armGo() {
  const L = DL.rt?.logs || [];
  if (!rtPilotOn('arm')) rtPilotDo('arm');
  armMark('wait');
  Object.assign(ARM, { was: true, wait: true, t: performance.now(), last: L[L.length - 1] || null, start: 0 });
}
// The switch was taken over from a flying drone (dlTakeOver): no press. Nothing is waited for, so no late or missing
// word from the drone can turn it off and stop the motors.
function armTaken() { Object.assign(ARM, { was: !!rtPilotOn('arm'), wait: false, start: 0 }); }
// Stop: an Arm still waiting for the program to start must not come after it
function armDrop() { if (ARM.start || ARM.wait) armMark(''); Object.assign(ARM, { was: false, wait: false, start: 0 }); }
function armPressed() {
  Object.assign(ARM, { wait: false, start: 0, note: null });
  const st = runtimeState(), pi = dlPiState();
  const stop = why => { armOff(); armNote('Not armed', why); };
  if (!st || st[0] === '–') return stop(st ? st[1] : 'no word from the drone');
  if (/^(Error|No program|Old software)$/.test(st[0])) return stop(`the program can't run: ${st[1]}`);
  if (pi && !/halted/.test(pi[0])) return stop(`${pi[0].toLowerCase()}${pi[1] ? `: ${pi[1]}` : ''}`);
  const un = armUnwired(); if (un && !un[0]) return stop(armWireSay(un));
  if (armImuOk() === false) return stop(ARM_NO_IMU);
  if (armRuns()) return armGo();
  // held: Arm waits off while Run starts them
  armOff(); armMark('wait'); ARM.start = performance.now();
  globalThis.liftlabConsole?.write('info', 'Arm', `Run first (${st[0] !== 'Running' ? `${st[0]}: ${st[1]}` : `${pi[0]}: ${pi[1]}`})`);
  runtimeCtl('run');
}
// What the drone said since the press: the program's refusal, or that it arms (its log, or the Pi's phase)
function armHeard() {
  const L = DL.rt?.logs || [], i = L.indexOf(ARM.last), since = (ARM.last && i < 0 ? L.slice(-10) : L.slice(i + 1)).map(l => l.text);   // (the last line gone: the log was trimmed meanwhile)
  const K = DL.rt?.C?.panel?.knobs || [], arm = rtPilotKnob('arm')?.k;   // (another control's refusal isn't Arm's: "take off refused: still arming")
  const refused = since.find(t => /refused|can't|cannot/i.test(t) && pressFor(t, arm, K));
  if (refused) return { refused: refused.replace(/^arm refused:\s*/, '') };
  return since.some(t => /^arm(ing|ed)\b/i.test(t)) || dlPiShow('phase') >= 1 ? { ok: true } : null;
}
{ setInterval(() => {
    const live = droneOn() && !!rtPilotKnob('arm'), on = live && !!rtPilotOn('arm');
    if (live && !ARM.live) { ARM.live = true; ARM.was = on; return; }   // (connecting: the switch as the drone has it is no press)
    ARM.live = live;
    if (on && !ARM.was) armPressed();
    ARM.was = !!rtPilotOn('arm') && live;
    if (ARM.start) {
      if (!live) ARM.start = 0;
      else if (armRuns()) armGo();
      else if (performance.now() - ARM.start > ARM_START * 1000) { ARM.start = 0; const st = runtimeState(), pi = dlPiState(); armNote('Not armed', `the program didn't start (${st && st[0] !== 'Running' ? `${st[0]}: ${st[1]}` : pi ? `${pi[0]}: ${pi[1]}` : 'no word'})`); }
      return;
    }
    if (!ARM.wait) return;
    const h = armHeard();
    if (!on || h?.ok) { ARM.wait = false; armMark(on ? 'ok' : ''); }
    else if (h?.refused) { ARM.wait = false; armOff(); armNote('Not armed', h.refused, 'warn'); }
    else if (performance.now() - ARM.t > ARM_WAIT * 1000) {
      ARM.wait = false; armOff();
      const st = runtimeState(), pi = dlPiState(), prog = dlProgLine();
      armNote('Not armed', 'no answer' + (st && st[0] !== 'Running' ? ` (${st[0]}: ${st[1]})` : pi ? ` (${pi[0]}: ${pi[1]})` : prog[0] === false ? ': the drone runs another program than the design\'s'
        : dlLink()?.logs === false ? ': Program logs are off for this link (Ground → Links), so its reasons don\'t come' : ' from the drone\'s program'));
    }
  }, 200); }

const armOrRun = () => rtPilotKnob('arm') ? 'Arm or Run' : 'Run';
// The banner while connected: a note of Arm's, else what keeps the drone from flying. [title, why, tone] or null.
function droneWaits() {
  if (ARM.note && performance.now() < ARM.note.until) return ARM.note.w;
  if (ARM.start) return ['Arming', 'starting the program first', ''];
  const st = runtimeState(); if (!st) return null;
  if (st[0] === '–') return ['No word from the drone', st[1], 'bad'];
  const un = armUnwired(); if (un) return [un[0] ? 'Motors not wired' : 'No wiring', armWireSay(un), 'bad'];   // (first: a board without its wiring reads no IMU either)
  if (armImuOk() === false) return ['No IMU', ARM_NO_IMU.replace(/^the flight controller reads no IMU: /, ''), 'bad'];
  if (st[0] === 'Sleeping') return ['Sleeping', st[1], ''];
  if (st[0] === 'Ready') return ['Waiting for Run', armOrRun() + ' starts the program', ''];
  if (st[0] !== 'Running') return [st[0], st[1] + (st[0] === 'Halted' ? `. ${armOrRun()} clears it` : ''), 'bad'];
  const pi = dlPiState(); if (pi) return [pi[0], (pi[1] || '') + (/halted/.test(pi[0]) ? `. ${armOrRun()} clears it` : ''), 'bad'];
  return null;
}
