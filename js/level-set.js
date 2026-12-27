'use strict';
// "Set as leveled" (Tuning → Calibration): the way the drone stands now is its level. The level belongs to the drone's
// body, so it is set once, on something flat: on a slope the program then knows how far it leans, and levels itself as it
// lifts off. Its front stays where it was; the accelerometer's offsets and gains too.
// It is the program's levelZ and levelX (calibration.js): the program the drone has goes back onto it with the new ones,
// both parts, so it flies by them at once. Until Save that is a try: the design isn't touched, Cancel sends the program
// from before, and so does a restart of the drone (the ESP32 keeps every program it is sent, so the page that sees it
// come back does it). The try is remembered here, through a reload too. Save puts the level into the design, and makes
// sure that the drone keeps it.

const LEVEL = { busy: '', msg: '', tone: '', rec: null, again: 0, key: 'liftlab.level' };
// The try: { id: the program tried, was: the one before, wasId, M: the new mount, M0: the old, from [°], design, t: the drone's
// clock when last seen [s], back: it restarted }. Its clock is written apart: it changes, the programs are long.
{ try { LEVEL.rec = JSON.parse(localStorage.getItem(LEVEL.key) || 'null'); const c = JSON.parse(localStorage.getItem(LEVEL.key + '.clock') || 'null'); if (LEVEL.rec && c) Object.assign(LEVEL.rec, c); } catch (e) {} }
function levelKeep(rec) {
  LEVEL.rec = rec;
  try { if (rec) localStorage.setItem(LEVEL.key, JSON.stringify(rec)); else localStorage.removeItem(LEVEL.key); } catch (e) {}
  levelClock();
}
function levelClock() {
  const r = LEVEL.rec; LEVEL.clockT = performance.now();
  try { if (r) localStorage.setItem(LEVEL.key + '.clock', JSON.stringify({ t: r.t, back: !!r.back })); else localStorage.removeItem(LEVEL.key + '.clock'); } catch (e) {}
}
const levelTel = () => droneOn() && DL.rt?.tel && dlNow() - DL.telT < dlFresh(3) ? DL.rt.tel : null;
const levelOn = () => droneOn() && DL.rt?.tel ? DL.rt.tel[DL_T.PROG] | 0 : 0;            // the program on the drone (asleep: as it was)
// The try that the drone flies by now, or null (another program since: it's over)
const levelTry = () => { const r = LEVEL.rec; return r && levelOn() === r.id && dlDesign()?.id !== r.id ? r : null; };
const levelSpins = () => !!DL.rt?.tel && (fvArmed() || (dlMotorU(DL.rt.tel) || []).some(u => u > 0));
// Why it can't be pressed now, or ''
function levelWhy() {
  if (!droneOn()) return 'Connect to the drone first (top right)';
  if (!scalImu()) return 'This design has no IMU';
  if (fcal.on || ccal.on || scal.busy || (typeof scalG !== 'undefined' && scalG.on) || scalUploading() || (DL.U && !DL.U.done)) return 'Something else is measured or sent now';
  if (!levelTel()) return dlAsleep() ? '' : 'Waiting to hear from the drone';               // (asleep: the press wakes it)
  if (levelSpins()) return 'Disarm first';
  if (!DL.prog || DL.prog.id !== levelOn()) return 'The program on the drone isn\'t known here: send it from the FC lab';
  if (!('levelZ' in levelConstants(DL.prog.snap))) return 'The program on the drone keeps no level';
  return '';
}
const levelConstants = snap => { try { return JSON.parse(snap.constants || '{}') || {}; } catch (e) { return {}; } };
const levelNote = (msg, tone = '') => { LEVEL.msg = msg; LEVEL.tone = tone; levelRender(); };
const levelWait = async (done, s) => { const t = dlNow(); while (dlNow() - t < s) { if (done()) return true; await new Promise(r => setTimeout(r, 50)); } return !!done(); };

const levelStay = () => {};   // (as DL.watch: the ESP32 stays awake for it)
// A program onto the drone, both parts, and not into the design: '' once both run it, else what went wrong
async function levelSend(snap, id, why) {
  const pi0 = DL.UP, no = dlSendProgram(snap, why, true); if (no) return no;
  const U = DL.U; await levelWait(() => U.done, 60);
  if (!await levelWait(() => levelOn() === id, 3)) return DL.sayBad ? DL.say : 'the drone didn\'t take it';
  if (!U.pi) return levelFresh(snap);
  const n0 = DL.saidN; let said = '';
  await levelWait(() => { if (!said) { const k = Math.min(DL.said.length, DL.saidN - n0); said = DL.said.slice(DL.said.length - k).findLast(s => /^pi program:/.test(s)) || ''; } return said || (DL.UP && DL.UP !== pi0 && DL.UP.done); }, 15);
  if (!(DL.UP && DL.UP !== pi0 && DL.UP.done)) return 'the Pi didn\'t take its part';
  return /^pi program: (?!\d+ bytes loaded)/.test(said) ? said : levelFresh(snap);
}
// A program sent takes over the memory of the one before, and the level is in it: only a fresh memory takes the level of
// its constants (RT_CTL_RESTART, both parts; on the ground, the motors off). Then the lean the drone itself shows must be
// what its accelerometer says against that level: '' once it is, else what went wrong.
function levelOff(snap) {   // how far apart the two are now [°], or null: it shows none
  const f = levelTel(), R = DL.rt, M = Calibration.programMount(snap.constants), map = R?.C.panel.attitude; if (!f || !M || !map) return null;
  const at = DL_T.S + DL_SN + (f[DL_T.NOUT] | 0), its = rtShownAttitude(R.C.panel.show.map((n, i) => [n, f[at + i]]), map); if (!its) return null;
  const r = its.roll / R2D, p = its.pitch / R2D, a = m3v(M, Array.from(f.subarray(DL_T.S + 4, DL_T.S + 7))), n = Math.hypot(...a);
  return Math.acos(clamp((-Math.sin(p) * a[0] + Math.cos(p) * Math.sin(r) * a[1] + Math.cos(p) * Math.cos(r) * a[2]) / n, -1, 1)) * R2D;
}
async function levelFresh(snap) {
  const shows = !!DL.rt.C.panel.attitude && !!Calibration.programMount(snap.constants); let off = null;
  for (let k = 0; k < 4; k++) {   // (one frame: it may be lost)
    if (levelSpins()) return 'the motors are on';
    const t = dlNow(); dlCtl(3);
    if (!shows) { await levelWait(() => false, 0.2); if (k) return ''; continue; }
    if (await levelWait(() => { if (DL.telT < t + 0.3) return false; off = levelOff(snap); return off != null && off < 1.5; }, 2)) return '';
  }
  return off == null ? 'the drone shows no lean' : `the drone shows a lean ${off.toFixed(0)}° off it`;
}
// After a calibration elsewhere put a level on the drone (calibration-ui.js calSetMount)
async function levelFollow() {
  const U = DL.U, pi0 = DL.UP; if (!U || U.done) return;
  await levelWait(() => U.done, 60); if (levelOn() !== U.prog) return;
  if (U.pi) await levelWait(() => DL.UP && DL.UP !== pi0 && DL.UP.done, 15);
  const no = await levelFresh(U.snap);
  if (no) globalThis.liftlabConsole?.write('warning', 'Calibration', `the drone doesn't fly by the new level yet: ${no}. Restart the ESP32 before you fly`);
}
// A second of the drone standing still, from its telemetry (as its program reads it): { acc [m/s²] } or { why }
async function levelRead() {
  const t0 = performance.now(); let h = null; scalWatch(true);
  try { do { await new Promise(r => setTimeout(r, 80)); h = SensorCal.hold(scalLive.buf.filter(q => q.at >= t0), SensorCal.STAND); } while (!h.ready && performance.now() - t0 < 6000); }
  finally { scalWatch(false); DL.watch = levelStay; }
  if (!h.acc) return { why: 'no readings from the IMU' };
  if (!h.ready) return { why: 'it moves: let it stand still' };
  const g = Math.hypot(...h.acc) / G;
  return g > 0.85 && g < 1.15 ? { acc: h.acc } : { why: `the accelerometer reads ${g.toFixed(2)} g standing still: calibrate it first (step 1)` };
}
const levelDo = async (busy, fn) => {   // one thing at a time, and always an end to it
  if (LEVEL.busy) return; LEVEL.busy = busy; levelNote('');
  let m; try { DL.watch ||= levelStay; m = await dlAwake() ? await fn() : ['The drone didn\'t wake.', 'bad']; } catch (e) { m = [String(e.message || e), 'bad']; }
  if (DL.watch === levelStay) DL.watch = null;
  LEVEL.busy = ''; levelNote(...m); calRender();
};
const levelSet = () => levelDo('set', async () => {
  const a = await levelRead(); if (a.why) return [`Not set: ${a.why}.`, 'bad'];
  const why = levelWhy(); if (why) return [`Not set: ${why}.`, 'bad'];
  const old = levelTry(), now = DL.prog.snap, c = scalImu(), M1 = Calibration.programMount(now.constants) || (c.known ? knownMount(c) : null);
  if (!M1) return ['Not set: it doesn\'t know its front yet. Do step 1 once.', 'bad'];
  const M = Calibration.leveled(M1, a.acc); if (!M) return [`Not set: that's ${Calibration.tilt(M1, a.acc).toFixed(0)}° from the level it had. If the IMU board was turned, do step 1.`, 'bad'];
  const was = old ? old.was : { files: { ...now.files }, panel: now.panel, constants: now.constants }, wasId = old ? old.wasId : DL.prog.id, M0 = old ? old.M0 : M1;
  const snap = { ...now, files: { ...now.files }, constants: Calibration.withConstants(now.constants, Calibration.levelValues(M)) }, prog = dlProgFrom(snap);
  if (!prog?.id) return ['Not set: the program doesn\'t compile.', 'bad'];
  const from = Calibration.between(M0, M), before = LEVEL.rec;
  if (prog.id !== DL.prog.id) {
    levelKeep({ id: prog.id, was, wasId, M, M0, from, design: liftlabLab.selectedId(), t: DL.rt.tel[DL_T.TIME] });   // (before it goes: the page may close meanwhile)
    const no = await levelSend(snap, prog.id, 'a new level, not saved yet');
    if (no) { if (levelOn() !== prog.id) levelKeep(before); return [`${levelOn() === prog.id ? 'Only partly set' : 'Not set'}: ${no}.`, 'bad']; }
  } else { const no = await levelFresh(snap); if (no) return [`Not set: ${no}.`, 'bad']; }   // (the program has it already; its memory may not)
  return levelTry() ? ['', ''] : ['Leveled, as it was saved.', 'good'];
});
// The program from before the try
async function levelUndo(r, why) {
  const no = await levelSend({ ...r.was, files: { ...r.was.files } }, r.wasId, why); if (!no) levelKeep(null); return no;
}
const levelCancel = () => levelDo('cancel', async () => {
  const r = levelTry(); if (!r) return ['', ''];
  if (levelSpins()) return ['Disarm first.', 'bad'];
  const no = await levelUndo(r, 'the level from before'); return no ? [`Still the new level: ${no}.`, 'bad'] : ['Back to the level from before.', 'good'];
});
const levelSave = () => levelDo('save', async () => {
  const r = levelTry(), kept = () => levelOn() === r.id && !!((levelTel()?.[DL_T.FLAGS] | 0) & DL_KEPT); if (!r) return ['', ''];
  // (a running program is written to its flash only once it halts; the motors are off)
  if (!kept() && !await levelWait(kept, 2)) {
    if (levelSpins()) return ['Disarm first.', 'bad'];
    dlStop(); if (!await levelWait(kept, 6)) return ['Not saved: the drone doesn\'t say it keeps it. Try again.', 'bad'];
  }
  calSetMount(r.M, null, false, r.M0); levelKeep(null);
  return [`Saved, ${r.from.toFixed(1)}° from before.`, 'good'];
});
// The drone restarted before Save: its clock began again. The level from before goes back. (A running program isn't in
// its flash yet: then the ESP32 has the one before already, but the Pi still the new one's part. Both get it.)
function levelTick() {
  const r = LEVEL.rec, was = !!r && levelOn() === r.wasId; if (!r || LEVEL.busy || !levelTel() || !(was || levelTry())) return;
  const t = DL.rt.tel[DL_T.TIME];
  if (!r.back && (t < r.t - 0.5 || (was && !LEVEL.saw))) { r.back = true; levelClock(); }
  if (!r.back && was) { levelKeep(null); return; }   // (sent from elsewhere: the FC lab)
  if (!r.back) { LEVEL.saw = true; r.t = t; if (performance.now() - (LEVEL.clockT || 0) > 5000) levelClock(); return; }
  if (performance.now() < LEVEL.again || levelSpins() || (DL.U && !DL.U.done)) return;
  LEVEL.again = performance.now() + 10000;
  levelDo('back', async () => { const no = await levelUndo(r, 'the drone restarted before Save: the level from before'); return no ? [`It restarted, with the level not saved: ${no}.`, 'bad'] : ['The drone restarted before Save: back to the level from before.', 'warn']; });
}

const levelEl = () => el('div', { id: 'calLevel', class: 'cal-level' });
function levelRender() {
  const box = $('#calLevel'); if (!box) return;
  const r = levelTry(), b = LEVEL.busy, why = levelWhy(), other = r && r.design !== liftlabLab.selectedId();
  const focus = box.contains(document.activeElement) ? document.activeElement.dataset.focusKey : null;
  const btn = (key, text, title, onclick, off, main) => UI.button({ class: 'btn' + (main ? ' primary' : ''), type: 'button', 'data-focus-key': 'level-' + key, disabled: off || undefined, text, title, onclick });
  box.replaceChildren(el('div', { class: 'design-tools' },
    btn('set', b === 'set' ? 'Setting…' : 'Set as leveled', why || 'The way it stands now is level. Stand it on something flat first', levelSet, !!b || !!why, !r),
    r && btn('cancel', b === 'cancel' ? 'Cancelling…' : 'Cancel', 'Back to the level from before', levelCancel, !!b),
    r && btn('save', b === 'save' ? 'Saving…' : 'Save', other ? 'It was set with another design: open that one' : 'Keep it, through restarts too', levelSave, !!b || other, true)),
    ...(LEVEL.msg ? [el('p', { class: 'ui-status' + (LEVEL.tone ? ' ' + LEVEL.tone : ''), role: 'status', text: LEVEL.msg })]
      : r && !b ? [el('p', { class: 'ui-status warn', role: 'status', text: `Leveled, ${r.from.toFixed(1)}° from before. Not saved.` })]
      : [el('p', { class: 'hint', text: b ? 'Let it stand still.' : 'Drone on something flat, motors off.' })]));
  robotWords(box);
  if (focus) { const f = box.querySelector(`[data-focus-key="${focus}"]`) || box.querySelector('button:not(:disabled)'); if (f && !f.disabled) f.focus({ preventScroll: true }); }
}
{ let seen = ''; setInterval(() => { levelTick(); if (!$('#calLevel')?.offsetParent) return; const w = [levelWhy(), levelTry()?.id, LEVEL.busy, liftlabLab.selectedId()].join('|'); if (w !== seen) { seen = w; levelRender(); } }, 500); }
