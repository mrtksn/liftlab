'use strict';
// Computers → Calibration: the drone measured by moving it, in order: which way the IMU sits (sensor-cal-ui.js), which
// output drives which motor (here), how the optical flow sensor is turned and reads (flow-cal-ui.js), then onto the drone. What each
// finds goes everywhere it is used at once (calibration.js): the design, so the simulated drone is the real one; the
// flight program's own constants, in the design, in the FC lab's edits and on the drone; and the bench.

const CAL = { busy: false, msg: '', tone: '', mot: { k: 0, picks: {}, applied: false, safe: false, msg: '', tone: '' } };

/* ── one calibration, everywhere ── */
// The program's constants that the calibration knows, set wherever the program is. What was done, as a sentence, or ''
// if the program has none of them.
function calToProgram(values, mount) {
  const old = softwareOf()?.project; let said = '';
  const text = old ? Calibration.withConstants(old.constants, values) : null, changed = !!old && text != null && text !== old.constants;
  const next = changed ? { files: { ...old.files }, panel: old.panel, constants: text } : old;
  const drone = droneOn() ? DL.prog : null, sameAsDesign = !!drone && !!old && drone.key === dlKey(old);
  // the FC lab's edits of this design (they keep their own copy, and the design they started from)
  const id = typeof liftlabLab !== 'undefined' ? liftlabLab.selectedId() : null;
  if (id) try {
    const K = `fcide.ll.${id}.`, pr = JSON.parse(localStorage.getItem(K + 'project') || 'null');
    if (pr) {
      const c = Calibration.withConstants(pr.constants, values); if (c != null) pr.constants = c;
      if (mount && pr.bench) pr.bench = Calibration.withBenchMount(pr.bench, mount);
      localStorage.setItem(K + 'project', JSON.stringify(pr));
    }
    if (changed && localStorage.getItem(K + 'base') === JSON.stringify(dlKey(old))) localStorage.setItem(K + 'base', JSON.stringify(dlKey(next)));
  } catch (e) {}
  if (changed) { setSoftware(next, 'software', droneOn()); said = 'the flight program'; }
  if (!drone) return droneOn() && text != null ? said + '; the program on the drone isn\'t known here, so send it from the FC lab' : said;
  const onDrone = Calibration.withConstants(drone.snap.constants, values);
  if (onDrone == null || onDrone === drone.snap.constants) return said;
  // (a program sent becomes the design's: only when it is the design's already)
  if (!sameAsDesign) return said + '; the drone runs another program than the design, so send the design\'s from the FC lab';
  const why = dlSendProgram({ ...drone.snap, files: { ...drone.snap.files }, constants: onDrone }, 'keeping the calibration on the drone');
  return said + (why ? `; not on the drone yet (${why}): send it from the FC lab` : ' and the one on the drone');
}
// The IMU's mount (board → body), with its offsets and gains if they were measured. What else took it, or ''.
function calSetMount(M, cal, fromProgram) {
  const c = scalImu(); if (!c) return '';
  const moved = !c.known || Calibration.between(knownMount(c), M) > 5;
  c.mount = eulerFromR(m3m(m3T(poseOf(c, restAngle).R), M)).map(x => +x.toFixed(2) || 0); c.known = true;
  edited(c, 'mount');
  editWiring(w => {
    w.parts[c.id] = { ...w.parts[c.id], ...(cal ? { cal } : {}), level: 'off', levelYaw: 0, mountAt: Date.now() };
    if (moved) for (const f of sensorsOf('flow')) if (w.parts[f.id]) delete w.parts[f.id].turnAt;   // (its angle is against the front: measure it again)
  }, c.id);
  const said = fromProgram ? '' : calToProgram(Calibration.levelValues(M), M);
  calRender(); return said;
}
// The program on the drone calibrated itself (Set level, Set nose up): the design's IMU sits that way too (software.js)
function calFromProgram(keep) {
  const M = Calibration.programMount(keep); if (!M || !scalImu()) return;
  calSetMount(M, null, true);
  globalThis.liftlabConsole?.write('info', 'Calibration', 'the IMU\'s mount in the design is the program\'s new calibration: the gauge and the simulated drone follow it');
}

/* ── onto the drone ── */
// Upload settings as the drone card does it, after a program still on its way, then dfb_pi's restart if one of its
// files changed (it reads the flow sensor's mount when it starts). say: each line as it goes. { ok, text }
async function calUpload(say) {
  const wait = ms => new Promise(r => setTimeout(r, ms)), done = (ok, text) => { CAL.busy = false; calRender(); return { ok, text }; };
  if (CAL.busy || cardUp.on) return { ok: false, text: 'An upload is going already.' };
  CAL.busy = true;
  if (droneOn() && DL.U && !DL.U.done) { say('The program is still on its way to the drone…'); while (droneOn() && DL.U && !DL.U.done) await wait(200); await wait(500); }
  const why = cardUploadStart(); if (why) return done(false, why);
  while (cardUp.on) { say(cardUp.said || 'Uploading…'); await wait(300); }
  if (card.msgTone === 'bad' || card.msgTone === 'warn') return done(false, card.msg);
  if (!droneOn() || !/next start/.test(card.msg)) return done(true, droneOn() ? 'On the drone.' : card.msg);
  say('Uploaded. Restarting the Pi\'s program…');
  const said = await fcalAsk('restart', /^restart:/);
  return said && /starts it again/.test(said) ? done(true, 'On the drone. Its Pi starts again with it in a few seconds. First flight after this: low, and ready to stop.')
    : done(false, `Uploaded, but the Pi's program didn't restart${said ? ` (${said.replace(/^restart:\s*/, '')})` : ''}: it uses the new settings after a restart.`);
}

/* ── the motors: which output is where, and which way it turns ── */
const mcalList = () => { const G = fvGeometry(); return G ? G.motors.map((m, i) => ({ c: actuators()[i], pin: partWiring(actuators()[i]).pin, x: m.r[0], y: m.r[1], cw: m.cw })) : []; };
const mcalNote = (msg, tone = '') => { CAL.mot.msg = msg; CAL.mot.tone = tone; renderMotorCal(); };
function mcalPick(patch) {
  const M = CAL.mot, list = mcalList(), p = M.picks[M.k] = { ...M.picks[M.k], ...patch }; M.applied = false;
  if (patch.spot != null) for (const k in M.picks) if (+k !== M.k && M.picks[k].spot === patch.spot) delete M.picks[k];   // (one motor a place: the other is asked again)
  if (p.spot != null && p.cw != null) { const next = list.findIndex((_, k) => !M.picks[k] || M.picks[k].cw == null); M.k = next < 0 ? M.k : next; }
  mcalNote('');
}
function mcalApply() {
  const list = mcalList(), r = Calibration.motors(list, CAL.mot.picks); if (r.why || r.warn) return;
  list.forEach((m, i) => { if (m.cw !== r.cw[i]) { m.c.spin = -m.c.spin; edited(m.c, 'spin'); } });
  editWiring(w => list.forEach((m, i) => { w.parts[m.c.id] = { ...w.parts[m.c.id], pin: r.pins[i], spotAt: Date.now() }; }), 'motors');
  const said = r.yawSign ? calToProgram({ yawSign: r.yawSign }) : '';
  CAL.mot.applied = true; CAL.mot.picks = {}; CAL.mot.k = 0;
  mcalNote(`Saved in the design${said ? ', ' + said : ''}. Put it on the drone below.`, 'ok'); calRender();
}
function mcalDrawing(list) {
  const NS = 'http://www.w3.org/2000/svg', sv = (t, a, ...k) => { const n = document.createElementNS(NS, t); for (const [x, v] of Object.entries(a)) n.setAttribute(x, v); n.append(...k); return n; };
  const R = Math.max(0.02, ...list.map(m => Math.hypot(m.x, m.y))), P = m => [110 - m.y / R * 70, 112 - m.x / R * 70], M = CAL.mot;
  const g = sv('svg', { viewBox: '0 0 220 210', class: 'mcal-draw', role: 'group', 'aria-label': 'The drone from above, its front at the top' },
    sv('path', { d: 'M110 6 l9 15 h-18 z', class: 'mcal-front' }), sv('text', { x: 128, y: 18, class: 'mcal-front-t' }, 'front'));
  for (const m of list) { const [x, y] = P(m); g.append(sv('line', { x1: 110, y1: 112, x2: x, y2: y, class: 'mcal-arm' })); }
  list.forEach((m, i) => {
    const [x, y] = P(m), k = Object.keys(M.picks).find(k => M.picks[k].spot === i), name = Calibration.place(m);
    const b = sv('g', { class: 'mcal-spot' + (k != null ? ' is-set' : '') + (+k === M.k ? ' is-now' : ''), role: 'button', tabindex: 0, 'aria-label': `${name}${k != null ? `: output ${+k + 1}` : ''}`, 'data-focus-key': 'mcal-spot-' + i },
      sv('circle', { cx: x, cy: y, r: 24 }), sv('text', { x, y: y + 5 }, k != null ? `${+k + 1}${M.picks[k].cw == null ? '' : M.picks[k].cw ? ' ↻' : ' ↺'}` : '?'));
    const go = () => mcalPick({ spot: i }); b.addEventListener('click', go); b.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); go(); } });
    g.append(b);
  });
  return g;
}
function renderMotorCal() {
  const box = $('#motorCal'); if (!box || (FV.test != null && !FV.testKept)) return;   // (a motor is held: its button stays as it is)
  const M = CAL.mot, list = mcalList(), n = list.length, focus = document.activeElement && box.contains(document.activeElement) ? document.activeElement.dataset.focusKey : null;
  box.textContent = '';
  box.append(el('p', { class: 'hint', text: 'Finds which output drives which motor, and which way each turns. Put the drone in front of you the way it flies, its front away from you. Spin an output, then tap where you saw it turn.' }));
  if (n < 2) { box.append(el('p', { class: 'hint warn', text: 'This design has no set of motors to tell apart.' })); return; }
  const knobs = !runtimeOn() || fvTestKnobs(), off = !knobs ? 'The program has no motor test: send the drone one that does (the flight program has).' : fvArmed() ? 'Disarm first.' : '';
  if (off) box.append(el('p', { class: 'hint warn', text: off }));
  const safe = UI.input({ type: 'checkbox', id: 'mcalSafe', 'data-focus-key': 'mcal-safe' }); safe.checked = M.safe; safe.addEventListener('change', () => { M.safe = safe.checked; renderMotorCal(); });
  box.append(el('label', { class: 'check', for: 'mcalSafe' }, safe, 'The propellers are off'));
  M.k = Math.min(M.k, n - 1);
  const thr = $('#fvTestThr'), spin = UI.button({ class: 'btn', type: 'button', 'data-focus-key': 'mcal-spin', disabled: !M.safe || !!off || !thr || undefined, text: `Hold to spin output ${M.k + 1}`, title: 'It turns while you hold the button' });
  const down = () => { spin.classList.add('held'); fvTestStart(M.k); }, up = () => { if (!spin.classList.contains('held')) return; spin.classList.remove('held'); const why = FV.testWhy; fvTestStop(); if (why) mcalNote(why, 'bad'); };
  spin.addEventListener('pointerdown', e => { if (spin.disabled) return; e.preventDefault(); spin.focus({ preventScroll: true }); try { spin.setPointerCapture(e.pointerId); } catch (x) {} down(); });
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture', 'blur']) spin.addEventListener(ev, up);
  spin.addEventListener('keydown', e => { if ((e.key === ' ' || e.key === 'Enter')) { e.preventDefault(); if (!e.repeat) down(); } });
  spin.addEventListener('keyup', e => { if (e.key === ' ' || e.key === 'Enter') { e.preventDefault(); up(); } });
  const pct = el('output', { text: thr ? Math.round(+thr.value * 100) + '%' : '' }), power = UI.input({ type: 'range', min: 0.05, max: 0.3, step: 0.01, value: thr ? thr.value : 0.1, 'aria-label': 'How hard it spins', 'data-focus-key': 'mcal-thr' });
  power.addEventListener('input', () => { thr.value = power.value; thr.dispatchEvent(new Event('input')); pct.textContent = Math.round(+power.value * 100) + '%'; });
  box.append(el('div', { class: 'mcal-spin' }, spin, el('label', {}, el('span', { text: 'Throttle' }), power, pct)));
  const p = M.picks[M.k] || {};
  box.append(el('p', { class: 'mcal-ask', text: p.spot == null ? `Where did output ${M.k + 1} turn? Tap it.` : p.cw == null ? `Output ${M.k + 1}, ${Calibration.place(list[p.spot])}: which way does it turn, seen from above?` : 'All of them are placed. Tap a place to change it.' }), mcalDrawing(list));
  if (p.spot != null && p.cw == null) box.append(el('div', { class: 'design-tools' }, ...[['↻ Clockwise', true], ['↺ Counter-clockwise', false]].map(([t, cw]) => UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'mcal-cw-' + cw, text: t, onclick: () => mcalPick({ cw }) }))));
  const r = Calibration.motors(list, M.picks);
  if (!r.why) {
    if (r.warn) box.append(el('p', { class: 'ui-status warn', text: r.warn }));
    else box.append(el('p', { class: 'ui-status good', text: r.moved || r.spins ? `${r.moved ? `${r.moved} motors are on other outputs than the design has` : 'Every output is where the design has it'}${r.spins ? `; ${r.spins} turn the other way` : ''}. Apply puts that right in the design.` : 'Every motor is where the design has it, and turns the way it should.' }));
  }
  box.append(el('div', { class: 'design-tools' },
    UI.button({ class: 'btn sm' + (!r.why && !r.warn ? ' primary' : ''), type: 'button', 'data-focus-key': 'mcal-apply', disabled: !!r.why || !!r.warn || undefined, text: 'Apply', onclick: mcalApply }),
    UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'mcal-clear', disabled: !Object.keys(M.picks).length || undefined, text: 'Start over', onclick: () => { M.picks = {}; M.k = 0; mcalNote(''); } })));
  if (M.msg) box.append(el('p', { class: 'ui-status' + (M.tone ? ' ' + (M.tone === 'ok' ? 'good' : M.tone) : ''), role: 'status', text: M.msg }));
  if (focus) { const f = box.querySelector(`[data-focus-key="${focus}"]`); if (f && !f.disabled) f.focus({ preventScroll: true }); }
}

/* ── the section ── */
const calFlow = () => { const C = computers(); return sensorsOf('flow').find(c => DEVICE_PROFILES.flow[hardwarePart(C, c, cfg.comps).driver]?.id > 0) || null; };   // (the design's flow sensor, if it's a real device)
const calWhen = t => t ? new Date(t).toLocaleDateString(undefined, { day: 'numeric', month: 'short' }) : '';
// Each step's state: [text, done, trouble]
function calState() {
  const P = computers().wiring?.parts || {}, imu = scalImu(), flow = calFlow(), ms = actuators(), apart = imu ? fcalApart() : 0;
  const imuAt = imu && (P[imu.id]?.cal?.at || P[imu.id]?.mountAt), spots = ms.length > 1 && ms.every(m => P[m.id]?.spotAt), turn = flow && P[flow.id]?.turnAt;
  return {
    imu: !imu ? ['no IMU'] : apart ? [`${apart.toFixed(0)}° off the program's`, false, true] : imuAt ? ['✓ ' + calWhen(imuAt), true] : ['not measured'],
    motors: ms.length < 2 ? ['no motors'] : spots ? ['✓ ' + calWhen(P[ms[0].id].spotAt), true] : ['not checked'],
    flow: !flow ? ['no flow sensor'] : fcal.on ? ['measuring'] : turn ? ['✓ ' + calWhen(turn), true] : ['not measured'],
  };
}
// The section's frame, once (computers-ui.js): the steps keep what they show while the rest of the tab is built again
function calSection() {
  const fold = (id, n, title, sum, body) => UI.details({ class: 'fold cal-step', id, title: [el('span', { text: `${n}. ${title}` }), el('small', { id: sum })], onToggle: open => { if (open) calRender(); } }, body);
  return [
    el('p', { class: 'hint', text: 'Measures the drone instead of typing it in: move it as each step asks. The results go into the design, its flight program and the simulated drone alike. Do them in order; the front you lift in step 1 is the front for the rest.' }),
    fold('sensorCalFold', 1, 'Which way is up and forward', 'sensorCalSum', el('div', { id: 'sensorCal' })),
    fold('motorCalFold', 2, 'Which motor is where', 'motorCalSum', el('div', { id: 'motorCal' })),
    fold('flowCalFold', 3, 'How the optical flow sensor sits', 'flowCalSum', el('div', { id: 'flowCal' })),
    el('div', { id: 'calUpload' }),
    UI.details({ class: 'fold', title: [el('span', { text: 'What still needs a ruler and a scale' })] },
      el('p', { class: 'hint', text: 'Turning the drone by hand shows directions exactly, but not distances: a part 2 cm further out changes the readings less than the hand\'s own sway. So the motors\' spacing, where the sensors sit and the weight stay in Airframe, measured with a ruler and a scale. The flight program doesn\'t use them, apart from the flow sensor\'s place (a centimetre is near enough); the simulated drone flies more like yours the closer they are.' })),
  ];
}
function calRender() {
  if (!$('#calUpload')) return;
  const S = calState();
  for (const [k, id] of [['imu', 'sensorCalSum'], ['motors', 'motorCalSum'], ['flow', 'flowCalSum']]) { const n = $('#' + id); setText(n, S[k][0]); n.classList.toggle('is-done', !!S[k][1]); n.classList.toggle('is-bad', !!S[k][2]); }
  renderSensorCal(); renderMotorCal(); renderFlowCal();
  const box = $('#calUpload'), on = droneOn(), focused = box.contains(document.activeElement); box.textContent = '';
  const b = UI.button({ class: 'btn', type: 'button', 'data-focus-key': 'cal-upload', disabled: !on || CAL.busy || fcal.on || undefined, text: CAL.busy ? 'Putting it on the drone…' : 'Put it on the drone', title: 'Upload settings, and restart the Pi\'s program if the flow sensor changed', onclick: async () => {
    const r = await calUpload(t => { CAL.msg = t; CAL.tone = ''; calRender(); }); CAL.msg = r.text; CAL.tone = r.ok ? 'good' : 'bad'; calRender(); } });
  box.append(el('div', { class: 'design-tools' }, b), el('p', { class: 'hint', text: on ? 'The program stopped, props off.' : 'Connect to the drone (Ground → Connect to drone) to measure it and to put this on it. The simulated drone already flies by it.' }));
  if (CAL.msg) box.append(el('p', { class: 'ui-status' + (CAL.tone ? ' ' + CAL.tone : ''), role: 'status', text: CAL.msg }));
  if (focused) box.querySelector('button')?.focus({ preventScroll: true });
}
// To a step, from a part's card
function calOpen(id) {
  compFocus(null); const d = $('#' + id); if (!d) return; d.open = true; calRender(); requestAnimationFrame(() => d.scrollIntoView({ block: 'start' }));
}
{ let seen = ''; setInterval(() => { if (!$('#calUpload')?.offsetParent || CAL.busy) return; const w = [droneOn(), fvArmed(), !!fvTestKnobs(), JSON.stringify(calState()), actuators().length].join('|'); if (w !== seen) { seen = w; calRender(); } }, 1000); }
