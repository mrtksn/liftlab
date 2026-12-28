'use strict';
// A control with "ack" in the panel (any kind: a button, a switch, a slider; Arm and Take off always) must be answered
// by the program: until then it shows that it waits, then a tick, or a cross and why (ack-ui.js; the drone card, and the
// banner over the 3D view). The answer is a line the program logs about it ("position hold on"), or "NAME refused: why";
// the flight program's phase says it too. No answer in time is an error. A switch that was refused or never heard
// (Take off, Manual) goes back off, so that it can't act later. The same in the simulator and on the drone.
// On the drone every button, ack or not, stays pressed until the telemetry says it arrived (the number of the last knob
// frame its program took), and Run and Stop are sent again until it shows them. Arm there is drone-arm.js's.

const PRESS = { waits: [], sw: null, last: null, prev: null, R: null, want: null, state: {} };
const PRESS_OK = 1.6, PRESS_NO_S = 10, PRESS_BANNER = 8, PRESS_STOP = 30;   // [s] how long a tick, a cross, the banner show; how long an unheard Stop is sent
const PRESS_SIM = 3;   // [s] (simulated) for an answer in the simulator

const pressNeeds = k => !!k.ack || k.pilot === 'arm' || k.pilot === 'fly';
// What a control shows: { s: 'wait' | 'ok' | 'no', why } or null
function pressState(name) {
  const x = PRESS.state[name]; if (!x) return null;
  if (x.until && performance.now() > x.until) { delete PRESS.state[name]; return null; }
  return x;
}
function pressMark(name, s, why = '') {
  if (!s) delete PRESS.state[name];
  else PRESS.state[name] = { s, why, until: s === 'wait' ? 0 : performance.now() + (s === 'ok' ? PRESS_OK : PRESS_NO_S) * 1000 };
}

function pressNote(title, why, tone, log = true) {
  ARM.note = { w: [title, why, tone], until: performance.now() + (tone === 'good' ? 2.5 : PRESS_BANNER) * 1000 };
  if (tone === 'good') return;
  if (log) globalThis.liftlabConsole?.write(tone === 'bad' ? 'error' : 'warning', 'Controls', why ? `${title}: ${why}` : title);
}
// Whether the drone's programs took knob frame seq (or a later one): true, false, or null when they don't say
function pressHeard(seq) {
  const R = DL.rt, now = dlNow(); if (!R?.tel || !seq) return false;
  const has = (f, t) => !f || !(now - t < dlFresh()) ? false : !Number.isFinite(f[DL_KNOB_SEQ]) ? null : f[DL_KNOB_SEQ] >= seq && f[DL_KNOB_SEQ] <= DL.seq;   // (more than was sent: another page's, from before)
  const esp = has(R.tel, DL.telT); if (!esp || !R.C.pi) return esp;
  return has(R.piTel, R.piTelT);
}
// The buttons' part of a knob frame: { name: 1 } while each is down. Down for a few frames at least and until heard, then
// up until that is heard (a second press meanwhile comes after it: the program takes the rise).
function pressFrame(R) {
  const P = R.pressN ||= {}, now = dlNow();
  for (const n of R.pulses) { if (P[n]) P[n].again = true; else P[n] = { left: dlPressFrames(), t: now, down: true, seq: 0 }; }
  R.pulses.clear();
  return n => P[n]?.down ? 1 : 0;
}
// The frame went, as number seq: new presses are waited for from here
function pressSent(R, v, seq) {
  const P = R.pressN, now = dlNow(), keep = dlFresh(), first = !PRESS.sw, sw = PRESS.sw ||= {};
  R.C.panel.knobs.forEach((k, i) => {
    if (pressWatches(k)) {
      if (!first && sw[k.name] !== undefined && sw[k.name] !== v[i]) pressWait(R, k, v[i] > 0.5, seq);
      sw[k.name] = v[i];
    }
    const p = P[k.name]; if (!p) return;
    if (!p.seq) { p.seq = seq; if (p.down) pressWait(R, k, true, seq); }
    const over = pressHeard(p.seq) !== false || now - p.t > keep;
    if (p.down) { if (--p.left <= 0 && over) Object.assign(p, { down: false, seq: 0, t: now }); }
    else if (over) { if (p.again) P[k.name] = { left: dlPressFrames(), t: now, down: true, seq: 0 }; else delete P[k.name]; }
  });
}
// A switch or slider whose change is a press
const pressWatches = k => k.kind === 'switch' ? pressNeeds(k) || !k.keep : k.kind === 'slider' && !!k.ack;
// In the simulator: its buttons as the program takes them (software.js), its switches and sliders each look
function pressSim(R) { for (const k of R.C.panel.knobs) if (k.kind === 'button' && R.pulses.has(k.name)) pressWait(R, k, true, 0); }
function pressSimLook(R) {
  const first = !PRESS.sw, sw = PRESS.sw ||= {};
  for (const k of R.C.panel.knobs) if (pressWatches(k)) { const v = +(R.knobs[k.name] ?? k.value); if (!first && sw[k.name] !== undefined && sw[k.name] !== v) pressWait(R, k, v > 0.5, 0); sw[k.name] = v; }
}
// The switches were set by something else than a person (Stop, another program, the drone's own taken over): no presses
function pressFresh() { PRESS.sw = null; PRESS.waits = []; for (const n in PRESS.state) if (PRESS.state[n].s === 'wait') delete PRESS.state[n]; }
const pressNow = R => droneOn() ? dlNow() : R.t;   // (the simulator's own time: paused, nothing is late)
function pressPhase(R) { if (droneOn()) return dlPiShow('phase'); const i = R.C.panel.pi?.show?.indexOf('phase') ?? -1; return i < 0 ? undefined : R.pi?.show?.[i]; }
function pressWait(R, k, on, seq) {
  if (k.pilot === 'arm' && on && droneOn()) return;   // (drone-arm.js)
  PRESS.waits = PRESS.waits.filter(w => w.k.name !== k.name);
  PRESS.waits.push({ k, on, seq, t: pressNow(R), heardT: 0, last: droneOn() ? R.logs.at(-1) || null : PRESS.prev });
  if (pressNeeds(k)) pressMark(k.name, 'wait'); else pressMark(k.name, '');
}
// A switch off here, in the FC lab too
function pressOff(name) {
  const R = rtNow(); if (!R || !(R.knobs[name] > 0)) return;
  R.knobs[name] = R.C.panel.knobs.find(k => k.name === name)?.min ?? 0; if (PRESS.sw) PRESS.sw[name] = 0;
  if (typeof LAB !== 'undefined') LAB.frame?.contentWindow?.fcIde?.knobIs?.(name, R.knobs[name]);
  if (typeof syncPilotButtons === 'function') syncPilotButtons();
}
const pressSince = (logs, last) => { const i = logs.indexOf(last); return last && i < 0 ? logs.slice(-10) : logs.slice(i + 1); };   // (the last line gone: the log was trimmed meanwhile)
const PRESS_NO = /\brefused\b|still arming|can't|cannot|\bfly first\b/i;
const pressWords = (s, least = 4) => String(s).replace(/([a-z])([A-Z])/g, '$1 $2').toLowerCase().replace(/-/g, '').match(new RegExp(`[a-z]{${least},}`, 'g')) || [];
// Whether a line is about this control: they share a word ("take off refused", "position hold on", "turn 90 deg")
function pressAbout(text, k) {
  const of = /^\s*([\w\- ]+?) refused/i.exec(text)?.[1], at = pressWords(of || text), says = rtLabel(k) + ' ' + k.name, long = pressWords(says), names = long.length ? long : pressWords(says, 3);   // ("Hop" has no longer one)
  return (of && /^(command|move)$/i.test(of) && k.kind === 'button') || at.some(a => names.some(b => a.startsWith(b) || b.startsWith(a)));
}
// Whether a refusal is this control's: it names it, or none of the others ("calibration refused")
const pressFor = (text, k, knobs) => (k && pressAbout(text, k)) || !knobs.some(o => o.name !== k?.name && o.kind !== 'slider' && pressAbout(text, o));
const pressWhy = text => text.replace(/^.*?\brefused:?\s*/i, '');
// What came of a press: { ok: true }, { no: why }, or null (not known yet)
function pressCame(R, w) {
  const k = w.k, since = pressSince(R.logs, w.last).map(l => l.text), one = PRESS.waits.length === 1;
  const no = since.find(t => PRESS_NO.test(t) && (one ? pressFor(t, k, R.C.panel.knobs) : pressAbout(t, k)));
  if (no) return { no: pressWhy(no) };
  if (!w.heardT) return null;
  const phase = pressPhase(R), role = k.pilot || k.name;
  if (Number.isFinite(phase)) {   // (LiftLab's flight program says where it is: flight-pi.json)
    const up = phase >= 3 && phase <= 6;
    if (role === 'fly') return (w.on ? up && phase < 6 || since.some(t => /^(lifting off|take off: )/.test(t)) : phase === 6 || !up) ? { ok: true } : null;
    if (role === 'manual' && !w.on && phase === 7 && since.some(t => /throttle is down/.test(t))) return { no: 'on until the throttle is down' };
    if (role === 'manual') return (phase === 7) === w.on ? { ok: true } : null;
    if (role === 'arm') return (phase > 0) === w.on ? { ok: true } : null;
  }
  if (!pressNeeds(k)) return { ok: true };   // (it arrived: nothing more is asked of it)
  const word = role === 'fly' ? (w.on ? /\b(lift|tak)/i : /\b(land|lift-off stopped)/i) : role === 'arm' ? (w.on ? /\barm/i : /\bdisarm/i) : null;
  return since.some(t => word?.test(t) || pressAbout(t, k)) ? { ok: true } : null;
}
function pressFailed(R, w, why) {
  const label = rtLabel(w.k), off = w.on && w.k.kind === 'switch' && !w.k.keep;   // (a switch that drives: back off)
  if (off) pressOff(w.k.name);
  pressMark(w.k.name, 'no', why); return label;
}
function pressTick() {
  const on = droneOn(), R = rtNow();
  if (R !== PRESS.R) { PRESS.R = R; PRESS.last = PRESS.prev = R?.logs?.at(-1) || null; PRESS.want = null; PRESS.state = {}; pressFresh(); return; }
  if (!R?.logs || R.log) return;
  if (on) pressWantTick(R, dlNow()); else pressSimLook(R);
  const now = pressNow(R);
  for (const w of [...PRESS.waits]) {
    if (!on && runtimeState()?.[0] !== 'Running') { PRESS.waits = PRESS.waits.filter(x => x !== w); pressMark(w.k.name, ''); continue; }   // (it waits for Run, as the banner says)
    if (!w.heardT && (on ? pressHeard(w.seq) !== false : now - w.t > 0.02 && !linkLost())) w.heardT = now;
    const c = pressCame(R, w), late = !c && now - w.t > (on ? dlFresh(3) : PRESS_SIM); if (!c && !late) continue;
    PRESS.waits = PRESS.waits.filter(x => x !== w);
    if (c?.ok) { if (pressNeeds(w.k)) pressMark(w.k.name, 'ok'); continue; }
    const why = c ? c.no : w.heardT ? 'no answer from the program' : `it didn't reach the ${robotWord()}`, was = PRESS.last; PRESS.last = c ? R.logs.at(-1) : was;
    const label = pressFailed(R, w, why), still = !w.on && w.k.kind === 'switch';
    if (still && w.k.pilot === 'fly' && !c) pressNote('Not landing', `${why}. Stop motors ends it`, 'bad');
    else pressNote(c ? (still ? `${label} stays` : `${label} refused`) : label, why, c ? 'warn' : 'bad', !c);
  }
  // any other refusal: one that comes later (a move that found no position hold)
  const fresh = pressSince(R.logs, PRESS.last); if (fresh.length) PRESS.last = R.logs.at(-1);
  for (const { text } of fresh) {
    const of = /^\s*([\w\- ]+?) refused/i.exec(text)?.[1]?.toLowerCase(); if (!of || (on && of === 'arm') || PRESS.waits.length) continue;
    for (const k of R.C.panel.knobs) if (k.ack && !/^(command|move)$/.test(of) && pressAbout(text, k)) pressMark(k.name, 'no', pressWhy(text));
    pressNote(`${of[0].toUpperCase()}${of.slice(1)} refused`, pressWhy(text), 'warn', false);
  }
  PRESS.prev = R.logs.at(-1) || null;
}
/* ── Run and Stop: single frames, sent again until the telemetry shows them ── */
function pressWant(what) { const now = dlNow(); PRESS.want = { what, t: now, sent: now }; if (what === 'stop') { pressFresh(); armDrop(); } }
function pressWantTick(R, now) {
  const W = PRESS.want; if (!W) return;
  const fl = t => t ? t[DL_T.FLAGS] | 0 : 0, at = W.t + 0.15, new_ = DL.telT > at && R.tel, f = fl(R.tel), pi = R.C.pi && R.piTel && R.piTelT > at;   // (what came sooner was on its way before the press)
  if (W.what === 'stop' ? dlAsleep() || (new_ && (!(f & 4) || f & 3)) : new_ && !(f & 3) && (!R.C.pi || (pi && !(fl(R.piTel) & 3)))) { PRESS.want = null; if (W.said) pressNote(W.what === 'stop' ? 'Motors stopped' : 'Running', '', 'good'); return; }
  const on = now - W.t;
  if (W.what === 'stop' ? on > PRESS_STOP : on > dlFresh(3)) {
    PRESS.want = null;
    if (W.what === 'run' && !ARM.start) { const st = runtimeState(); pressNote('Not running', st ? `${st[0]}: ${st[1]}` : 'no answer from the drone', 'bad'); }
    return;
  }
  if (W.what === 'stop' && on > dlFresh(0.5)) { if (!W.said) globalThis.liftlabConsole?.write('error', 'Controls', 'Stop: no answer from the drone yet; sent again until it answers'); W.said = true; ARM.note = { w: ['Stop not confirmed', 'sending it until the drone answers', 'bad'], until: performance.now() + 500 }; }
  if (now - W.sent < Math.max(0.2, 3 * (dlPace().ms || 0) / 1000)) return;
  W.sent = now;
  if (W.what === 'stop') dlCtl(1); else { if (f & 2) dlCtl(3); dlCtl(2); }
}
setInterval(pressTick, 100);
