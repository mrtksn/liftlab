'use strict';
// Tuning → Calibration: the drone measured by moving it, in order: which way the IMU sits (sensor-cal-ui.js), which
// output drives which motor (here), how the optical flow sensor is turned and reads (flow-cal-ui.js), what the drone adds
// to the compass and how it sits (compass-cal-ui.js), then onto the drone. What each
// finds goes everywhere it is used at once (calibration.js): the design, so the simulated drone is the real one; the
// flight program's own constants, in the design, in the FC lab's edits and on the drone; and the bench.

const CAL = { get busy() { return typeof UP !== 'undefined' && UP.busy; }, msg: '', tone: '', mot: { k: 0, picks: {}, applied: false, safe: false, msg: '', tone: '' } };

/* ── one calibration, everywhere ── */
// The program's constants that the calibration knows, set wherever the program is. What was done, as a sentence, or ''
// if the program has none of them.
function calToProgram(values, mount) {
  const has = softwareOf()?.project && Calibration.withConstants(softwareOf().project.constants, values) != null;
  const edit = p => { const c = Calibration.withConstants(p.constants, values); return c == null || c === p.constants ? null : { ...p, constants: c }; };
  const r = swEditProgram(edit, 'keeping the calibration on the drone', { lab: pr => { if (mount && pr.bench) pr.bench = Calibration.withBenchMount(pr.bench, mount); } });
  const said = r.design ? 'the flight program' : '';
  if (r.drone === 'unknown') return has ? said + '; the program on the drone isn\'t known here, so send it from the FC lab' : said;
  if (!r.drone || r.drone === 'same') return said;
  if (r.drone === 'other') return said + '; the drone runs another program than the design, so send the design\'s from the FC lab';
  return said + (r.drone === 'sent' ? ' and the one on the drone' : `; not on the drone yet (${r.drone}): send it from the FC lab`);
}
// The IMU's mount (board → body), with its offsets and gains if they were measured. What else took it, or ''.
// from: the mount it was measured from, its front the same: what is against the front stays, unless the design had another.
function calSetMount(M, cal, fromProgram, from) {
  const c = scalImu(); if (!c) return '';
  const moved = !c.known || Calibration.between(knownMount(c), from || M) > 5;
  c.mount = eulerFromR(m3m(m3T(poseOf(c, restAngle).R), M)).map(x => +x.toFixed(2) || 0); c.known = true;
  edited(c, 'mount');
  editWiring(w => {
    w.parts[c.id] = { ...w.parts[c.id], ...(cal ? { cal } : {}), level: 'off', levelYaw: 0, mountAt: Date.now() };
    if (moved) for (const f of sensorsOf('flow')) if (w.parts[f.id]) delete w.parts[f.id].turnAt;   // (its angle is against the front: measure it again)
  }, c.id);
  const said = fromProgram ? '' : calToProgram(Calibration.levelValues(M), M);
  if (!fromProgram && droneOn()) levelFollow();   // (it flies by it only from a fresh memory: level-set.js)
  calRender(); return said;
}
// The program on the drone calibrated itself (Set level, Set nose up): the design's IMU sits that way too (software.js)
function calFromProgram(keep) {
  const M = Calibration.programMount(keep); if (!M || !scalImu()) return;
  calSetMount(M, null, true);
  globalThis.liftlabConsole?.write('info', 'Calibration', 'the IMU\'s mount in the design is the program\'s new calibration: the gauge and the simulated drone follow it');
}


/* ── the motors: which output is where, and which way it turns ── */
const mcalList = () => { const G = fvGeometry(); return G?.motors ? G.motors.map((m, i) => ({ c: actuators()[i], pin: partWiring(actuators()[i]).pin, x: m.r[0], y: m.r[1], cw: m.cw })) : []; };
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
  mcalNote(`Saved in the design${said ? ', ' + said : ''}. Upload puts it on the drone.`, 'ok'); calRender();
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
  const pct = el('output', { text: thr ? Math.round(+thr.value * 100) + '%' : '' }), power = UI.input({ type: 'range', min: LL_DEFAULTS.settings.motorTest.calibrateLeast, max: LL_DEFAULTS.settings.motorTest.calibrateMost, step: LL_DEFAULTS.settings.motorTest.step, value: thr ? thr.value : LL_DEFAULTS.settings.motorTest.throttle, 'aria-label': 'How hard it spins', 'data-focus-key': 'mcal-thr' });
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
const calFlow = () => { const C = computers(); return sensorsOf('flow').find(c => sensorDrivers(c)[hardwarePart(C, c, cfg.comps).driver]?.id > 0) || null; };   // (the design's flow sensor, if it's a real device)
const calWhen = t => t ? new Date(t).toLocaleDateString(undefined, { day: 'numeric', month: 'short' }) : '';
// Each step's state: [text, done, trouble]
function calState() {
  const P = computers().wiring?.parts || {}, imu = scalImu(), flow = calFlow(), mag = calCompass(), ms = actuators(), apart = imu && !levelTry() ? fcalApart() : 0;   // (a level being tried: it is apart until Save)
  const imuAt = imu && (P[imu.id]?.cal?.at || P[imu.id]?.mountAt), spots = ms.length > 1 && ms.every(m => P[m.id]?.spotAt), turn = flow && P[flow.id]?.turnAt;
  return {
    imu: !imu ? ['no IMU'] : apart ? [`${apart.toFixed(0)}° off the program's`, false, true] : imuAt ? ['✓ ' + calWhen(imuAt), true] : ['not measured'],
    motors: ms.length < 2 ? ['no motors'] : spots ? ['✓ ' + calWhen(P[ms[0].id].spotAt), true] : ['not checked'],
    flow: !flow ? ['no device chosen'] : fcal.on ? ['measuring'] : turn ? ['✓ ' + calWhen(turn), true] : ['not measured'],
    compass: !mag ? ['no device chosen'] : ccal.on ? ['measuring'] : P[mag.id]?.magCalAt ? ['✓ ' + calWhen(P[mag.id].magCalAt), true] : ['not measured'],
  };
}
// The built-in procedures (cal-protocol.js): each measures the whole drone, shown when a part offers it. The order is
// the order to do them in: the front you lift in the first is the front for the rest.
calRegister('imu', { order: 10, title: 'Which way is up and forward', fold: 'sensorCalFold', body: 'sensorCal', render: () => renderSensorCal(), state: () => calState().imu });
calRegister('motors', { order: 20, title: 'Which motor is where', fold: 'motorCalFold', body: 'motorCal', render: () => renderMotorCal(), state: () => calState().motors });
calRegister('flow', { order: 30, title: 'How the optical flow sensor sits', fold: 'flowCalFold', body: 'flowCal', render: () => renderFlowCal(), state: () => calState().flow });
calRegister('compass', { order: 40, title: 'The compass', fold: 'compassCalFold', body: 'compassCal', render: () => renderCompassCal(), state: () => calState().compass });
// Tuning → Calibration: one section, made once and kept (the tab is built again often; a step being measured, a part's
// own page, keep going). Its cards follow the design: one for each calibration its parts offer.
function calSectionEl() {
  if (CAL.sec) return CAL.sec;
  CAL.cards = new Map();
  CAL.sec = UI.section({ class: 'sec', id: 'calSec' }, el('h2', {}, document.createTextNode('Calibration '), el('small', { id: 'calSecCount' })),
    el('p', { class: 'hint', text: 'Measure the drone instead of typing it in. Results go into the design, its program and the simulator. In order.' }),
    levelEl(), el('div', { id: 'calCards' }), el('div', { id: 'calProgram' }), el('div', { id: 'calUpload' }),
    UI.details({ class: 'fold', title: [el('span', { text: 'What still needs a ruler and a scale' })] },
      el('p', { class: 'hint', text: 'Turning the drone by hand shows directions exactly, but not distances: a part 2 cm further out changes the readings less than the hand\'s own sway. So the motors\' spacing, where the sensors sit and the weight stay in Airframe, measured with a ruler and a scale.' })));
  robotWords(CAL.sec); return CAL.sec;
}
// The cards the design calls for, in order: new ones made, gone ones taken away, the rest left as they are.
function calCardsSync() {
  const box = $('#calCards'); if (!box) return;
  const want = calCards(), keys = new Set(want.map(w => w.key));
  for (const [k, x] of CAL.cards) if (!keys.has(k) || x.c && !cfg.comps.includes(x.c)) { x.node.remove(); CAL.cards.delete(k); }
  let prev = null;
  want.forEach((w, i) => {
    let x = CAL.cards.get(w.key);
    if (x && x.c && x.c !== w.c) { x.node.remove(); CAL.cards.delete(w.key); x = null; }   // (another design's part with the same id)
    if (!x) {
      const P = w.proc, sum = el('small', { class: 'cal-sum' }), title = el('span');
      const body = P ? el('div', { id: P.body }) : calOwnCard(w);
      const node = UI.details({ class: 'fold cal-step', id: P ? P.fold : 'calOwn-' + w.key.replace(':', '-'), 'data-cal': w.key, title: [title, sum], onToggle: open => { if (open) calRender(); } }, body);
      x = { ...w, node, sum, title }; CAL.cards.set(w.key, x);
      box.insertBefore(node, prev ? prev.nextSibling : box.firstChild);
    }
    x.title.textContent = (i + 1) + '. ' + (w.proc ? w.proc.title : w.c.name + ': ' + w.cal.label);
    prev = x.node;
  });
  setText($('#calSecCount'), want.length ? String(want.length) : '');
}
function calRender() {
  if (!$('#calUpload')) return;
  calCardsSync(); levelRender();
  for (const x of CAL.cards.values()) {
    const S = x.proc ? x.proc.state() : x.state();
    setText(x.sum, S[0]); x.sum.classList.toggle('is-done', !!S[1]); x.sum.classList.toggle('is-bad', !!S[2]);
    if (x.proc) x.proc.render(); else if (x.node.open) x.refresh();
  }
  if (!CAL.cards.size) $('#calCards').replaceChildren(el('p', { class: 'hint', id: 'calNone', text: 'Nothing in this design offers a calibration.' }));
  else $('#calNone')?.remove();
  const box = $('#calUpload'), on = droneOn(), focused = box.contains(document.activeElement); box.textContent = '';
  if (on) box.append(el('div', { class: 'design-tools' }, UI.button({ class: 'btn', type: 'button', 'data-focus-key': 'cal-upload', disabled: fcal.on || ccal.on || undefined, text: 'Upload…', title: robotSays('Choose what of the design goes onto the drone (also at the top of Computers)'), onclick: upOpen })),
    el('p', { class: 'hint', text: robotFlies() ? 'The program stopped, props off.' : 'The program stopped, wheels off the ground.' }));
  else box.append(el('p', { class: 'hint', text: robotSays('Connect to the drone (top right) to measure it and to put this on it. The simulated drone already goes by it.') }));
  if (focused) box.querySelector('button')?.focus({ preventScroll: true });
}
// From the FC lab (fc-lab-host.js): the section, on its first step
function calOpenSection() { calOpen('sensorCalFold'); }
// To a step, from a part's card
function calOpen(id) {
  compFocus(null); UI_PANELS.select('tuning');
  if (!CAL.sec || !CAL.sec.isConnected) return;
  calRender(); const d = $('#' + id); if (!d) return; d.open = true; calRender(); requestAnimationFrame(() => d.scrollIntoView({ block: 'start' }));
}
{ let seen = ''; setInterval(() => { if (!$('#calUpload')?.offsetParent || CAL.busy) return; const w = [droneOn(), fvArmed(), !!fvTestKnobs(), JSON.stringify(calState()), actuators().length].join('|'); if (w !== seen) { seen = w; calRender(); } }, 1000); }
// A part's own calibration, open: its readings live, five times a second.
setInterval(() => { if (!CAL.cards || !$('#calUpload')?.offsetParent) return; for (const x of CAL.cards.values()) if (!x.proc && x.node.open) x.refresh(); }, 200);
