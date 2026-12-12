'use strict';
// Arm on the real drone, however it's switched on (Control, the keys): a program that's held (Ready, or halted after a
// panic, on the ESP32 or on the Pi) runs first, and what comes of it is said on screen (the banner over the 3D view,
// ui.js renderLaunch) and in the console: why the drone refused (its program's log: not level, calibrate first …), that
// it can't run, or that nothing answered. Refused or unanswered, the switch goes back off. While connected, the banner
// also says when a program on the drone isn't running, and why.

const ARM = { live: false, was: false, wait: false, t: 0, last: null, note: null };
const ARM_WAIT = 2.5;   // [s] for the drone's word on an Arm
const ARM_SHOW = 8;     // [s] a note stays on screen

function armNote(title, why, tone = 'bad') {
  ARM.note = { w: [title, why, tone], until: performance.now() + ARM_SHOW * 1000 };
  globalThis.liftlabConsole?.write(tone === 'bad' ? 'error' : 'warning', 'Arm', `${title}: ${why}`);
}
function armOff() { if (rtPilotOn('arm')) rtPilotDo('arm'); ARM.was = false; }
function armPressed() {
  const R = DL.rt, L = R?.logs || [];
  Object.assign(ARM, { wait: true, t: performance.now(), last: L[L.length - 1] || null, note: null });
  const st = runtimeState(), pi = dlPiState();
  const stop = why => { ARM.wait = false; armOff(); armNote('Not armed', why); };
  if (!st || st[0] === '–') return stop(st ? st[1] : 'no word from the drone');
  if (/^(Error|No program|Old software)$/.test(st[0])) return stop(`the program can't run: ${st[1]}`);
  if (pi && !/halted/.test(pi[0])) return stop(`${pi[0].toLowerCase()}${pi[1] ? `: ${pi[1]}` : ''}`);
  if (st[0] !== 'Running' || pi) {
    globalThis.liftlabConsole?.write('info', 'Arm', `Run first (${st[0] !== 'Running' ? `${st[0]}: ${st[1]}` : `${pi[0]}: ${pi[1]}`})`);
    runtimeCtl('run');
  }
}
// What the drone said since the press: the program's refusal, or that it arms (its log, or the Pi's phase)
function armHeard() {
  const L = DL.rt?.logs || [], i = L.indexOf(ARM.last), since = (ARM.last && i < 0 ? L.slice(-10) : L.slice(i + 1)).map(l => l.text);   // (the last line gone: the log was trimmed meanwhile)
  const refused = since.find(t => /refused|can't|cannot/i.test(t));
  if (refused) return { refused: refused.replace(/^arm refused:\s*/, '') };
  return since.some(t => /^arm(ing|ed)\b/i.test(t)) || dlPiShow('phase') >= 1 ? { ok: true } : null;
}
{ setInterval(() => {
    const live = droneOn() && !!rtPilotKnob('arm'), on = live && !!rtPilotOn('arm');
    if (live && !ARM.live) { ARM.live = true; ARM.was = on; return; }   // (connecting: the switch as the drone has it is no press)
    ARM.live = live;
    if (on && !ARM.was) armPressed();
    ARM.was = on;
    if (!ARM.wait) return;
    const h = armHeard();
    if (!on || h?.ok) ARM.wait = false;
    else if (h?.refused) { ARM.wait = false; armOff(); armNote('Not armed', h.refused, 'warn'); }
    else if (performance.now() - ARM.t > ARM_WAIT * 1000) {
      ARM.wait = false; armOff();
      const st = runtimeState(), pi = dlPiState(), prog = dlProgLine();
      armNote('Not armed', 'no answer' + (st && st[0] !== 'Running' ? ` (${st[0]}: ${st[1]})` : pi ? ` (${pi[0]}: ${pi[1]})` : prog[0] === false ? ': the drone runs another program than the design\'s' : ' from the drone\'s program'));
    }
  }, 200); }

// The banner while connected: a note of Arm's, else what keeps the drone from flying. [title, why, tone] or null.
function droneWaits() {
  if (ARM.note && performance.now() < ARM.note.until) return ARM.note.w;
  const st = runtimeState(); if (!st) return null;
  if (st[0] === '–') return ['No word from the drone', st[1], 'bad'];
  if (st[0] === 'Sleeping') return ['Sleeping', st[1], ''];
  if (st[0] === 'Ready') return ['Waiting for Run', 'Arm or Run starts the program', ''];
  if (st[0] !== 'Running') return [st[0], st[1] + (st[0] === 'Halted' ? '. Arm or Run clears it' : ''), 'bad'];
  const pi = dlPiState(); if (pi) return [pi[0], (pi[1] || '') + (/halted/.test(pi[0]) ? '. Arm or Run clears it' : ''), 'bad'];
  return null;
}
