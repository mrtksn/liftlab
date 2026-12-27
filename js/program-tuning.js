'use strict';
// The Tuning & calibration tab: the flight program's knobs and constants, grouped by its panel's tags (rt-program.js rtTagged; the
// tags with "tab": "tuning", and every constant). A slider works at once, in flight too; the Save beside it makes where
// it stands the value it starts from. A constant is part of the program: saved, the program goes to the drone again (on the
// ground), and the simulator starts again. Filters: what shakes the gyro and what the filters leave of it, from a
// recording the program makes (gyro-spectrum.js).

const TUNE_UI = { at: null, C: null, drone: null, src: null, edits: {}, consts: {}, rec: null, spec: null, drawn: '', msg: '', tone: '', hover: null, sentT: 0 };
const tuneNum = (v, d) => +(+v).toFixed(d);

// The program whose constants and starting values are shown: the one on the drone while connected (if known), else the design's
const tuneProject = () => (typeof droneOn === 'function' && droneOn() && DL.prog ? DL.prog.snap : softwareOf()?.project) || null;
// The runtime it tunes: never a flight log's (log-replay.js), whose knobs are the past's
const tuneRt = () => typeof logReplayOn === 'function' && logReplayOn() ? brt.rt : rtNow();
// The tab as it should be now: built again when the program changes, its values kept up
function tuningTab() {
  const pane = document.getElementById('paneTuning'); if (!pane || paneAsleep('paneTuning')) return;
  const on = runtimeOn() || (typeof droneOn === 'function' && droneOn()), R = on ? tuneRt() : null, pr = tuneProject();
  const src = pr ? pr.panel + '\n' + pr.constants : '';
  if (TUNE_UI.at === null || src !== TUNE_UI.src || (R && R.C) !== TUNE_UI.C || !!(R && R.drone) !== TUNE_UI.drone || on !== TUNE_UI.on || TUNE_UI.known !== RT_KNOWN.n) {
    const key = JSON.stringify([src, swPanelOf(R), on]);
    Object.assign(TUNE_UI, { src, C: R ? R.C : null, drone: !!(R && R.drone), on, known: RT_KNOWN.n });
    if (R && R.C && !R.C.panel.tags.length) rtTagsLoad();
    if (key !== TUNE_UI.at) { TUNE_UI.at = key; tuningBuild(pane, R, pr); }
  }
  if (!R || !pr) return;
  swKnobsSync(pane, R); knobKeepSync(pane, R); tuningBar(R); tuningSteady(R); tuningFigure(R);
}
function tuningBuild(pane, R, pr) {
  const scroller = UI_PANELS.panelOf('tuning'), top = scroller?.scrollTop || 0;   // (the panel Tuning is in)
  pane.textContent = ''; TUNE_UI.drawn = '';
  const head = UI.section({ class: 'sec', id: 'tuneHeadSec' }, el('h2', {}, document.createTextNode('Tuning '), el('small', { text: !pr ? '' : R && R.drone ? 'the drone' : 'the simulator' })));
  pane.append(head);
  // Calibration after the tuning (what's changed often first), with the program's own calibration values in it; it's
  // made once and kept through rebuilds (calibration-ui.js)
  const calSec = typeof calSectionEl === 'function' ? calSectionEl() : null, calBox = calSec && calSec.querySelector('#calProgram');
  calBox?.replaceChildren();
  const tail = () => { robotWords(head); if (calSec) { pane.append(calSec); calRender(); } };
  if (!pr) { head.append(el('p', { class: 'tune-note', text: 'This design has no flight program, so there is nothing to tune here. Write one in the FC lab (the tab at the top).' })); tail(); return; }
  const panel = (() => { try { return rtPanel(pr.panel); } catch (e) { return null; } })();
  if (!R || !panel) { head.append(el('p', { class: 'tune-note', text: panel ? `The program isn't running: ${(runtimeState() || ['', 'not started'])[1]}` : 'The program\'s panel has a mistake in it.' }), UI.button({ class: 'btn', type: 'button', text: 'Open the FC lab', onclick: () => openFcLab({ file: '#panel' }) })); tail(); return; }
  TUNE_UI.consts = (() => { try { return JSON.parse(pr.constants || '{}'); } catch (e) { return {}; } })();
  for (const n in TUNE_UI.edits) if (!Object.hasOwn(TUNE_UI.consts, n) || TUNE_UI.edits[n] === TUNE_UI.consts[n]) delete TUNE_UI.edits[n];
  const find = UI.input({ type: 'search', id: 'tuneFind', placeholder: 'Find a setting', 'aria-label': 'Find a setting', value: SW_FIND.q });
  find.addEventListener('input', () => { SW_FIND.q = find.value.trim().toLowerCase(); tuningFind(pane); });
  head.append(el('p', { class: 'hint', text: 'Sliders work at once, in flight too. Constants are part of the program: they take effect when you save them, on the ground.' }), find);
  // (an older flight program, or one written by hand: grouped by the tags LiftLab's own give the same names)
  const roles = kn => kn.filter(k => k.filter).map(k => k.filter), has = roles(panel.knobs);
  if (robotFlies() && !has.includes('follow')) {
    const what = has.length ? 'a notch that follows the motors' : 'filter sliders, a notch that follows the motors, and the vibration recording';
    const newer = R.drone && (() => { try { return roles(rtPanel(softwareOf().project.panel).knobs).includes('follow'); } catch (e) { return false; } })();
    head.append(el('p', { class: 'tune-note', id: 'tuneOlder', text: newer ? `The drone flies an older program than the design, without ${what}. In the FC lab: Send changes to the drone.` : `This program is without ${what}. If it is LiftLab's flight program, the newest has ${has.length ? 'it' : 'them'}: in the FC lab press Load (your values stay)` + (R.drone ? ', then Send.' : ', then Save.') }),
      UI.button({ class: 'btn', type: 'button', id: 'tuneLab', text: 'Open the FC lab', onclick: () => openFcLab() }));
  }
  // (the groups with sliders first, then those that are only constants)
  const groups = rtTagged(R.C.panel, TUNE_UI.consts), live = g => g.tab === 'tuning' && g.knobs.length > 0;
  let jobsIn = false; const jobs = () => { if (!jobsIn && typeof jobTuning === 'function') pane.append(...jobTuning()); jobsIn = true; };   // (the person's own jobs: job-ui.js)
  for (const g of [...groups.filter(live), ...groups.filter(g => !live(g))]) {
    if (!live(g)) jobs();
    const knobs = g.tab === 'tuning' ? g.knobs : []; if (!knobs.length && !g.constants.length) continue;
    const body = [];
    if (g.about && knobs.length) body.push(el('p', { class: 'hint', text: g.about }));
    // (under its switch: what the filters tuning themselves have measured)
    if (knobs.length) body.push(el('div', { class: 'rt-knobs' }, ...knobs.flatMap(k => k.filter === 'auto' ? [swKnobRow(R, k), tuningSteadyBuild()] : [swKnobRow(R, k)])));
    if (knobs.some(k => k.filter === 'record')) body.push(tuningFigureBuild());
    if (g.constants.length) {
      const list = el('div', { class: 'tune-consts' }, ...g.constants.map(tuningConst));
      body.push(knobs.length ? UI.details({ class: 'tune-more', title: `Constants (${g.constants.length})` }, list) : list);
    }
    if (calBox && /^calibration$/i.test(g.name) && !knobs.length) {   // (the values a calibration measured: with it)
      calBox.append(UI.details({ class: 'fold tune-more', title: `Values in the program (${g.constants.length})` }, ...body)); continue;
    }
    pane.append(swGroup('tuning', g.name, knobs.length > 0, ...body));
  }
  jobs();
  pane.append(UI.section({ class: 'tune-bar', id: 'tuneBar', hidden: '' }));
  tail();
  tuningFind(pane);
  if (scroller) scroller.scrollTop = top;
}
// A constant: its name, what it is, its value (a list, such as a calibration, is only shown)
function tuningConst(c) {
  const known = typeof c.value === 'number', id = 'tuneC-' + c.name;
  const inp = known ? UI.input({ type: 'number', step: 'any', id, value: TUNE_UI.edits[c.name] ?? c.value, 'data-const': c.name }) : el('output', { id, class: 'tune-list', text: JSON.stringify(Array.isArray(c.value) ? c.value.map(v => typeof v === 'number' ? tuneNum(v, 3) : v) : c.value) });
  const row = el('div', { class: 'tune-const', 'data-find': `${c.name} ${c.about}`.toLowerCase() }, el('label', { for: id }, el('code', { text: c.name }), ...(c.about ? [el('span', { text: c.about })] : [])), inp);
  const mark = () => { row.classList.toggle('is-changed', Object.hasOwn(TUNE_UI.edits, c.name)); };
  if (known) inp.addEventListener('input', () => {
    const v = inp.value.trim() === '' ? NaN : +inp.value;
    inp.setAttribute('aria-invalid', String(!Number.isFinite(v)));
    if (!Number.isFinite(v) || v === c.value) delete TUNE_UI.edits[c.name]; else TUNE_UI.edits[c.name] = v;
    TUNE_UI.msg = ''; mark();
  });
  const key = TUNE_UI.C?.panel.design?.[c.name]; if (key) row.querySelector('label').append(el('span', { class: 'tune-link', text: /^wheel\./.test(key) ? 'Worked out from its wheels and their motors.' : key === 'out.zero' || key === 'out.unit' ? 'Worked out from the motors.' : `Also in ${key === 'battery.low' ? 'Computers → Power, the main pack' : 'Computers → ESC configuration'}.` }));
  mark(); return row;
}
function tuningFind(pane) {
  const q = SW_FIND.q; let n = 0;
  for (const g of pane.querySelectorAll('.sw-group')) {
    const all = !!q && g.dataset.tag.toLowerCase().includes(q); let here = 0;
    for (const r of g.querySelectorAll('[data-find]')) { const ok = !q || all || r.dataset.find.includes(q); r.hidden = !ok; if (ok) here++; }
    g.hidden = !here; n += here; g.showFor(q);
    const more = g.querySelector('.tune-more'); if (more) { const hit = [...more.querySelectorAll('[data-find]')].some(r => !r.hidden); more.hidden = !hit; if (q) more.open = hit; else if (more.dataset.found) more.open = false; more.dataset.found = q && hit ? '1' : ''; }
  }
  const cs = pane.querySelector('#calSec');
  if (cs) {   // calibration: its steps by name, the program's values by name and what they are
    const all = !!q && 'calibration'.includes(q); let here = 0;
    for (const d of cs.querySelectorAll('.cal-step')) { const ok = !q || all || d.querySelector('summary').textContent.toLowerCase().includes(q); d.hidden = !ok; if (ok) here++; }
    for (const m of cs.querySelectorAll('#calProgram .tune-more')) {
      let hit = 0; for (const r of m.querySelectorAll('[data-find]')) { const ok = !q || all || r.dataset.find.includes(q); r.hidden = !ok; if (ok) hit++; }
      m.hidden = !hit; if (q) m.open = hit > 0; here += hit;
    }
    for (const x of cs.querySelectorAll(':scope > p, :scope > .fold:not(.cal-step), #calUpload')) x.hidden = !!q && !all;
    cs.hidden = !!q && !here; n += here;
  }
  let none = pane.querySelector('#tuneNone'); if (q && !n) { if (!none) pane.querySelector('#tuneHeadSec').append(el('p', { class: 'tune-note', id: 'tuneNone', role: 'status', text: 'Nothing is called that.' })); } else none?.remove();
}

/* ── what isn't kept yet: the sliders that moved, the constants typed ── */
// Where the program starts its knobs: the panel shown (the drone's while connected, else the design's)
const KNOB_START = { src: null, v: null };
function knobStart() {
  const pr = tuneProject(), src = pr ? pr.panel : '';
  if (src !== KNOB_START.src) {
    let panel = null; try { panel = pr ? rtPanel(pr.panel) : null; } catch (e) {}
    KNOB_START.src = src; KNOB_START.v = panel ? Object.fromEntries(panel.knobs.filter(k => k.kind === 'slider' || k.kind === 'switch').map(k => [k.name, k.value])) : null;
  }
  return KNOB_START.v;
}
// Whether a knob's place can be saved, and whether it moved from it: rt-program.js (the FC lab's panel has the same)
const knobKeepable = rtKnobKeepable, knobDiffers = rtKnobDiffers;
// The knobs of a tab ('tuning', 'control') that stand elsewhere than where the program starts them: { name: value }
function knobsMoved(R, tab) {
  const out = {}, start = knobStart(); if (!R || !R.C || !start) return out;
  for (const k of rtTagged(R.C.panel, {}).filter(g => g.tab === tab).flatMap(g => g.knobs)) {
    if (!knobKeepable(k)) continue;
    const was = start[k.name], v = R.knobs[k.name]; if (was === undefined || v === undefined) continue;
    if (knobDiffers(k, was, v)) out[k.name] = k.kind === 'switch' ? (v ? 1 : 0) : tuneNum(v, swDigits(k));
  }
  return out;
}
const tuningMoved = R => knobsMoved(R, 'tuning');
// Save one: where it stands becomes where the program starts it, in the design (and in the drone's copy: its image is the
// same, so nothing is sent)
function knobSave(name) {
  const R = tuneRt(), k = R?.C?.panel.knobs.find(x => x.name === name); if (!k || !knobKeepable(k) || R.knobs[name] === undefined) return;
  knobSaveAt(k, R.knobs[name]);
}
// A knob of the program shown (the drone's while connected, else the design's) whose place can be saved, or null
function knobSavable(name) { const pr = tuneProject(); try { return pr ? rtPanel(pr.panel).knobs.find(k => k.name === name && knobKeepable(k)) || null : null; } catch (e) { return null; } }
// (and from the FC lab's panel, liftlabLab.saveKnob: the value its own slider or switch has)
function knobSaveAt(k, value) {
  const v = rtKnobRound(k, value), knobs = { [k.name]: v };
  const r = swEditProgram(p => rtEditValues(p, { knobs }), `saving ${k.name}`, { keepOnly: true });
  const said = r.drone === 'send' || r.drone === 'unknown' ? `${k.label}: ${rtFmt(v)} saved in the design. The drone starts with it after the next Send from the FC lab.` : `${k.label}: ${rtFmt(v)} saved: the program starts with it.`;
  globalThis.liftlabConsole?.write('info', 'Controls', said);
  return { ...r, value: v, said };
}
// Its indicator, beside the control (software-ui.js swKnobRow): saved (where the program starts it) or changed, with Save
function knobKeepMark(k) {
  const b = UI.button({ class: 'rt-keep ui-keep', type: 'button', 'data-keep': k.name, 'data-state': 'saved' }, el('span', { class: 'rt-keep-lbl', text: 'Saved' }));
  b.addEventListener('click', () => { if (b.dataset.state === 'changed') knobSave(k.name); });
  return b;
}
// Every indicator in root, as it is now (each pass: something else moves knobs too)
function knobKeepSync(root, R) {
  const start = R && !R.log ? knobStart() : null;
  for (const b of root.querySelectorAll('[data-keep]')) {
    const n = b.dataset.keep, k = R?.C?.panel.knobs.find(x => x.name === n), was = start?.[n], v = R?.knobs[n];
    const state = !k || was === undefined || v === undefined ? 'none' : knobDiffers(k, was, v) ? 'changed' : 'saved';
    if (b.dataset.state === state) continue;
    b.dataset.state = state; b.disabled = state !== 'changed'; b.closest('.rt-knob')?.classList.toggle('is-changed', state === 'changed');
    b.querySelector('.rt-keep-lbl').textContent = state === 'changed' ? 'Save' : 'Saved';
    b.title = state === 'changed' ? `Changed from ${rtFmt(was)}: Save makes where it is now the value it starts with` : 'Where the saved program starts it';
    b.setAttribute('aria-label', `${k ? k.label : n}: ${state === 'changed' ? 'changed, save it' : 'saved'}`);
  }
}
const tuningMany = (n, one, many = one + 's') => `${n} ${n === 1 ? one : many}`;
function tuningBar(R) {
  const bar = document.getElementById('tuneBar'); if (!bar) return;
  const e = Object.keys(TUNE_UI.edits);
  const drone = !!R.drone, other = drone && !!softwareOf() && !!DL.prog && DL.prog.key !== dlKey(softwareOf().project), busy = drone && !!DL.U && !DL.U.done;
  const why = !e.length ? '' : other ? 'The drone runs another program than the design. Send the design\'s from the FC lab first.' : drone && fvArmed() ? 'Turn Arm off to save constants: the program starts again with them.' : busy ? 'A program is on its way to the drone.' : '';
  const key = JSON.stringify([e, why, TUNE_UI.msg]); if (bar.dataset.key === key) return; bar.dataset.key = key;
  bar.textContent = ''; bar.hidden = !e.length && !TUNE_UI.msg;
  if (TUNE_UI.msg) bar.append(el('p', { class: 'hint', role: 'status', 'data-tone': TUNE_UI.tone, text: TUNE_UI.msg }));
  if (e.length) bar.append(el('div', { class: 'tune-bar-row' }, el('span', { text: `${tuningMany(e.length, 'constant')} changed`, title: e.join(', ') }),
    UI.button({ class: 'btn', type: 'button', id: 'tuneDiscard', text: 'Discard', onclick: () => { TUNE_UI.edits = {}; TUNE_UI.msg = ''; TUNE_UI.at = null; tuningTab(); } }),
    UI.button({ class: 'btn primary', type: 'button', id: 'tuneSave', text: drone ? 'Save and send' : 'Save', disabled: why ? 'disabled' : null, title: why || (drone ? 'Into the design, and the program goes to the drone with them' : 'Into the design; the simulator starts again with them'), onclick: tuningSave })), ...(why ? [el('p', { class: 'hint', text: why })] : []));
}
function tuningSay(msg, tone = '') { TUNE_UI.msg = msg; TUNE_UI.tone = tone; globalThis.liftlabConsole?.write(tone === 'bad' ? 'warning' : 'info', 'Tuning', msg); clearTimeout(TUNE_UI.msgT); TUNE_UI.msgT = setTimeout(() => { TUNE_UI.msg = ''; }, 12000); }
const tuningList = o => Object.entries(o).map(([n, v]) => `${n} ${rtFmt(v)}`).join(', ');
function tuningSave() {
  const constants = { ...TUNE_UI.edits }, moved = tuneRt() ? tuningMoved(tuneRt()) : {};
  const r = swEditProgram(p => rtEditValues(p, { constants }), `the constants ${Object.keys(constants).join(', ')}`);
  if (r.drone === 'other' || r.drone === 'unknown') tuningSay('Saved in the design. The drone runs another program: send the design\'s from the FC lab.', 'bad');
  else if (r.drone && !['sent', 'same'].includes(r.drone)) { tuningSay(`Saved in the design, not on the drone yet (${r.drone}). Send it from the FC lab.`, 'bad'); }
  else tuningSay(r.drone === 'sent' ? `On their way to the drone: ${tuningList(constants)}. Press Run when it has them.` : `Saved: ${tuningList(constants)}.`);
  TUNE_UI.edits = {};
  // (the simulator started again: the sliders that stood elsewhere stand there still)
  if (!r.drone) for (const n in moved) runtimeKnob(n, moved[n]);
}

/* ── the vibration, and what the filters leave of it ── */
// A recording's line from the program (software.js runtimeLogs)
function tuningSamples(R, line) {
  // (where the notch that follows the motors is, 4 times a second; over a recording, where it was then)
  if (line.name === 'notch') { const t = performance.now() / 1000; TUNE_UI.follow = { hz: line.values[0], t }; if (TUNE_UI.rec && t - TUNE_UI.rec.t < 0.5) TUNE_UI.rec.follow = line.values[0]; return; }
  // (the filters tuning themselves, twice a second: flight-pi.json steady says what)
  if (line.name === 'filter') { const [hz, ...v] = line.values, p = n => [v[n], v[n + 1]]; TUNE_UI.steady = { t: performance.now() / 1000, hz, axes: [0, 1].map(k => ({ raw: v[2 * k], left: v[2 * k + 1], late: p(4)[k], K: p(6)[k], off: p(8)[k], cap: p(10)[k] })) }; return; }
  if (line.name !== 'gyro') return;
  TUNE_UI.rec = GyroSpectrum.add(TUNE_UI.rec, line, performance.now() / 1000);
  TUNE_UI.spec = GyroSpectrum.spectrum(TUNE_UI.rec); TUNE_UI.recFrom = R.drone ? 'the drone' : 'the simulator';
  if (!R.drone) tuningMarks(TUNE_UI.rec);
}
// What shook the simulated frame as this was recorded, and what rings in it (structure.js): the motors as fast as they turned over all of it
function tuningMarks(rec) {
  const M = structureMarks(); if (!M) return;
  const on = rec.speeds ||= new Map(), called = of => { const c = of === 'arms' ? null : compById(of); return !c ? 'arms' : c.type === 'sensor' ? c.name + '\'s pads' : c.name; };
  rec.marks = [...M.motors.flatMap(({ id, hz, turns }) => {
    const a = on.get(id) || [0, 0], c = compById(id); a[0] += hz; a[1]++; on.set(id, a); const mean = a[0] / a[1], blades = motorSetting(c, 'blades');
    return mean < 10 ? [] : turns.map(t => ({ name: t === 1 ? 'motors' : t % blades ? 'motors × ' + rtFmt(t) : 'blades', hz: mean * t, who: c.name }));
  }), ...M.rings.filter(r => r.felt > 0.05 && r.hz < rec.rate).map(r => ({ name: called(r.of), hz: r.hz }))];
}
// (a notch that follows the motors: where it is now; for a recording, where it was then, or where it would go)
const tuningFollow = () => TUNE_UI.follow && performance.now() / 1000 - TUNE_UI.follow.t < 1.5 ? TUNE_UI.follow.hz : null;
function tuningFilters(R) {
  const F = {}; for (const k of R.C.panel.knobs) if (k.filter && k.filter !== 'record') F[k.filter] = +(R.knobs[k.name] ?? k.value);
  // (tuning themselves: the low-pass they chose, for the gyro and the D, the notch following)
  if (F.auto > 0.5) { F.follow = 1; const hz = TUNE_UI.steady?.hz; if (hz > 0) { F.lowpass2 = hz; if (F.dterm != null) F.dterm = hz; } }
  if (F.follow > 0.5) F.notch = Math.round(TUNE_UI.rec?.follow ?? (TUNE_UI.spec && GyroSpectrum.peak(TUNE_UI.spec)?.hz) ?? tuningFollow() ?? 0);
  return F;
}
// What the filters tuning themselves have measured, and what they made of it: the low-pass, and for roll and pitch how
// much the gyro shakes, how late the drone answers (and how surely that is known), and what is left of the gains
const STEADY_HZ = [30, 160], STEADY_NOISE = 0.4;
function tuningSteadyBuild() {
  const cell = (k, what) => el('td', { 'data-at': k + what });
  const bar = (k, what, ...over) => el('td', {}, el('span', { class: 'tune-bar-in ui-meter', 'data-at': k + what }, el('i', {}), ...over), el('output', { 'data-at': k + what + 'Say' }));
  return el('div', { class: 'tune-steady', id: 'tuneSteady' },
    el('div', { class: 'tune-steady-hz' }, el('span', { text: 'Low-pass' }), el('span', { class: 'tune-bar-in ui-meter', 'data-at': 'hz' }, el('i', {})), el('output', { 'data-at': 'hzSay' })),
    el('table', {}, el('thead', {}, el('tr', {}, el('th', {}), el('th', { scope: 'col', text: 'Noise', title: 'How much the gyro shakes [rad/s]: raw, and after the filters' }), el('th', { scope: 'col', text: 'Answers in', title: 'From a push of the motors to the turn, and how surely that is known' }), el('th', { scope: 'col', text: 'Gains', title: 'What that delay leaves of the sliders\' P, I and D' }))),
      el('tbody', {}, ...['Roll', 'Pitch'].map((n, k) => el('tr', {}, el('th', { scope: 'row', text: n }), bar(k, 'noise', el('b', {})), cell(k, 'late'), bar(k, 'cap'))))));
}
function tuningSteady(R) {
  const box = document.getElementById('tuneSteady'); if (!box) return;
  const S = TUNE_UI.steady, of = f => R.C.panel.knobs.find(k => k.filter === f), ak = of('auto'), on = !!ak && (R.knobs[ak.name] ?? ak.value) > 0.5, old = !S || performance.now() / 1000 - S.t > 2;
  for (const f of ['lowpass2', 'dterm', 'follow']) { const k = of(f); if (k) document.querySelector(`#paneTuning [data-knob="${k.name}"]`)?.closest('.rt-knob').classList.toggle('is-idle', on); }
  const key = JSON.stringify([S, on, old]); if (key === TUNE_UI.steadyWas && box.dataset.drawn) return; TUNE_UI.steadyWas = key; box.dataset.drawn = '1';
  box.classList.toggle('is-old', old);
  const at = n => box.querySelector(`[data-at="${n}"]`), fill = (n, sel, part) => { at(n).querySelector(sel).style.width = `${100 * Math.max(0, Math.min(1, part))}%`; }, hz = on && S ? S.hz : 0;
  fill('hz', 'i', (hz - STEADY_HZ[0]) / (STEADY_HZ[1] - STEADY_HZ[0])); setText(at('hzSay'), !on ? 'the sliders' : hz > 0 ? `${hz.toFixed(0)} Hz` : 'in flight');
  for (let k = 0; k < 2; k++) {
    const a = S?.axes[k], known = !!a && a.K > 0;
    fill(k + 'noise', 'i', a ? a.raw / STEADY_NOISE : 0); fill(k + 'noise', 'b', a ? a.left / STEADY_NOISE : 0); setText(at(k + 'noiseSay'), a ? `${a.raw.toFixed(2)} → ${a.left.toFixed(2)}` : '–');
    setText(at(k + 'late'), known ? `${(1000 * a.late).toFixed(0)} ms ±${(100 * a.off).toFixed(0)} %` : '–');
    fill(k + 'cap', 'i', a ? a.cap : 0); setText(at(k + 'capSay'), a ? `×${a.cap.toFixed(2)}` : '–');
  }
}
function tuningFigureBuild() {
  const cv = el('canvas', { id: 'tuneVib', role: 'img', tabindex: '0', 'aria-label': 'The gyro\'s shaking by frequency' });
  const at = e => { const b = cv.getBoundingClientRect(); TUNE_UI.hover = Math.max(0, Math.min(1, (e.clientX - b.left - 30) / (b.width - 38))) * 500; tuningFigure(tuneRt(), true); };
  cv.addEventListener('pointermove', at); cv.addEventListener('pointerleave', () => { TUNE_UI.hover = null; tuningFigure(tuneRt(), true); });
  cv.addEventListener('keydown', e => { const d = { ArrowLeft: -2, ArrowRight: 2 }[e.key]; if (!d) return; e.preventDefault(); TUNE_UI.hover = Math.max(0, Math.min(500, (TUNE_UI.hover ?? 100) + d)); tuningFigure(tuneRt(), true); });
  cv.addEventListener('blur', () => { TUNE_UI.hover = null; });
  return el('figure', { class: 'tune-vib' },
    el('div', { class: 'tune-vib-key' }, el('span', {}, el('i', { class: 'k-raw' }), 'recorded'), el('span', {}, el('i', { class: 'k-left' }), 'after the filters'), el('span', { class: 'k-dterm', id: 'tuneVibD' }, el('i', { class: 'k-d' }), 'for D')),
    cv, el('p', { class: 'tune-vib-at', id: 'tuneVibAt' }), el('p', { class: 'hint', id: 'tuneVibSay', role: 'status' }), el('div', { class: 'tune-bar-row', id: 'tuneVibDo' }));
}
function tuningFigure(R, now) {
  const cv = document.getElementById('tuneVib'); if (!cv || !R || !cv.clientWidth) return;
  const S = TUNE_UI.spec, F = tuningFilters(R), rate = TUNE_UI.rec?.rate || 1000, W = cv.clientWidth, H = cv.clientHeight, dpr = window.devicePixelRatio || 1, css = fvCss;
  const recording = !!TUNE_UI.rec && TUNE_UI.rec.n < 2000 && performance.now() / 1000 - TUNE_UI.rec.t < 1.5;
  const follows = F.follow > 0.5, live = follows ? tuningFollow() : null, nk = R.C.panel.knobs.find(k => k.filter === 'notch'), wk = R.C.panel.knobs.find(k => k.filter === 'width'), fk = R.C.panel.knobs.find(k => k.filter === 'follow');
  if (nk) document.querySelector(`#paneTuning [data-knob="${nk.name}"]`)?.closest('.rt-knob').classList.toggle('is-idle', follows);
  const key = JSON.stringify([F, live && Math.round(live), TUNE_UI.rec?.n, TUNE_UI.rec?.t, recording, R.drone || extraOn('structure'), W, H, dpr, css('--panel'), TUNE_UI.hover]); if (key === TUNE_UI.drawn) return; TUNE_UI.drawn = key;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const over = S && TUNE_UI.rec.marks ? GyroSpectrum.brackets(TUNE_UI.rec.marks, rate) : [];   // (what is known to shake it, over the picture)
  const P = { l: 30, r: 8, t: over.length ? 24 : 8, b: 18 }, pw = W - P.l - P.r, ph = H - P.t - P.b, X = f => P.l + f / 500 * pw, D = F.dterm != null && F.dterm < 160;
  // (from 10 Hz up: under that it is the flying itself)
  const ids = S ? S.hz.map((f, i) => i).filter(i => S.hz[i] >= 10 && S.hz[i] <= 500) : [], top = Math.max(2, ...ids.map(i => S.size[i])) * 1.08, Y = v => P.t + (1 - v / top) * ph;
  g.font = `10px ${css('--f-mono', 'monospace')}`; g.textBaseline = 'middle'; g.textAlign = 'right'; g.lineWidth = 1;
  const { ticks, step } = fvTicks(0, top);
  for (const v of ticks) { if (v < 0) continue; const y = Math.round(Y(v)) + 0.5; g.strokeStyle = css(v === 0 ? '--grid-strong' : '--grid'); g.beginPath(); g.moveTo(P.l, y); g.lineTo(W - P.r, y); g.stroke(); if (S) { g.fillStyle = css('--muted'); g.fillText(v.toFixed(step < 1 ? 1 : 0), P.l - 5, y); } }
  g.textAlign = 'center'; g.textBaseline = 'alphabetic'; g.fillStyle = css('--muted');
  for (const f of [100, 200, 300, 400]) g.fillText(String(f), X(f), H - 5); g.textAlign = 'right'; g.fillText('Hz', W - P.r, H - 5);
  // the notch: the band it takes out
  if (F.notch >= 50) { const w = F.width ?? 50; g.fillStyle = css('--line'); g.fillRect(X(Math.max(0, F.notch - w / 2)), P.t, w / 500 * pw, ph); }
  const line = (of, color, dash) => { g.strokeStyle = css(color); g.lineWidth = 1.75; g.setLineDash(dash || []); g.lineJoin = 'round'; g.beginPath(); ids.forEach((i, n) => { const y = Y(S.size[i] * of(S.hz[i])); if (n) g.lineTo(X(S.hz[i]), y); else g.moveTo(X(S.hz[i]), y); }); g.stroke(); g.setLineDash([]); };
  document.getElementById('tuneVibD').hidden = !D;
  tuningBrackets(g, over, X, P, W); cv.closest('.tune-vib').classList.toggle('has-marks', over.length > 0);
  const say = document.getElementById('tuneVibSay'), at = document.getElementById('tuneVibAt'), todo = document.getElementById('tuneVibDo');
  const late = GyroSpectrum.delay(F, rate), lateD = GyroSpectrum.delay(F, rate, true), cost = (follows ? live ? `The notch follows the motors: it is at ${live.toFixed(0)} Hz now. ` : 'The notch follows the motors while the program runs. ' : '') + `The filters make the answer ${late.toFixed(1)} ms late${D ? `, D ${lateD.toFixed(1)} ms` : ''}.`;
  if (!S) { setText(at, ''); setText(say, (recording ? 'Recording… ' : TUNE_UI.rec ? 'Too much of the recording was lost on the link: record again. ' : 'Press Record vibration in a steady hover, or with a motor test running: two seconds, and nothing changes in the flight. ') + cost); tuningDo(todo, R, ''); return; }
  line(() => 1, '--muted'); line(f => GyroSpectrum.left(F, f, rate), '--mark'); if (D) line(f => GyroSpectrum.left(F, f, rate, true), '--ink', [4, 3]);
  const p = GyroSpectrum.peak(S), near = f => ids.reduce((a, i) => Math.abs(S.hz[i] - f) < Math.abs(S.hz[a] - f) ? i : a, ids[0]), says = i => { const f = S.hz[i], v = S.size[i]; return `${f.toFixed(0)} Hz: ${v.toFixed(1)} °/s, ${(v * GyroSpectrum.left(F, f, rate)).toFixed(1)} after the filters${D ? `, ${(v * GyroSpectrum.left(F, f, rate, true)).toFixed(1)} for D` : ''}${tuningWho(over, f, rate)}`; };
  const i = TUNE_UI.hover != null ? near(TUNE_UI.hover) : null;
  if (i != null) {
    const x = Math.round(X(S.hz[i])) + 0.5; g.strokeStyle = css('--ink-2'); g.lineWidth = 1; g.globalAlpha = 0.6; g.beginPath(); g.moveTo(x, P.t); g.lineTo(x, P.t + ph); g.stroke(); g.globalAlpha = 1;
    for (const [v, c] of [[S.size[i], '--muted'], [S.size[i] * GyroSpectrum.left(F, S.hz[i], rate), '--mark']]) { g.beginPath(); g.arc(x, Y(v), 4, 0, 2 * Math.PI); g.fillStyle = css(c); g.fill(); g.lineWidth = 2; g.strokeStyle = css('--panel'); g.stroke(); }
  }
  setText(at, i != null ? says(i) : p ? says(near(p.hz)) : `°/s, recorded on ${TUNE_UI.recFrom}`);
  const left = p ? p.size * GyroSpectrum.left(F, p.hz, rate) : 0, gone = p && left < p.size * 0.15;
  setText(say, (recording ? 'Recording… ' : '') + (!p ? `Nothing shakes it enough to need a notch. ${cost}` : gone ? `The motors shake it at ${p.hz} Hz, and the filters take it out. ${cost}` : `The motors shake it at about ${p.hz} Hz. ${follows ? 'The notch was not on it. Is it wide enough? Motors at different speeds need a wider one.' : 'A notch there takes it out for very little delay' + (fk ? '; one that follows the motors stays on it as they speed up and slow down.' : '.')} ${cost}`));
  tuningDo(todo, R, p && nk && !follows && !recording && !gone && p.hz <= nk.max ? p : null, { nk, wk, fk });
}
// What to press under it: the notch where the shaking is (the panel's own knobs, within their ends); in the simulator, that the
// frame shakes at all (sim-extras.js)
function tuningDo(todo, R, p, { nk, wk, fk } = {}) {
  const still = !R.drone && !extraOn('structure'), key = `${p ? p.hz + '|' + p.wide : ''}|${still}`; if (todo.dataset.key === key) return;
  todo.dataset.key = key; todo.textContent = '';
  if (p && fk) todo.append(UI.button({ class: 'btn primary', type: 'button', id: 'tuneFollow', text: 'Follow the motors', title: 'Turns the notch that follows them on, at once', onclick: () => { runtimeKnob(fk.name, 1); if (wk) runtimeKnob(wk.name, Math.min(wk.max, Math.max(50, p.wide))); swKnobLog(`${fk.label}: on, from the recording`); } }));
  if (p) todo.append(UI.button({ class: fk ? 'btn' : 'btn primary', type: 'button', id: 'tuneNotch', text: `Set the notch to ${p.hz} Hz`, title: 'Moves the notch sliders there, at once', onclick: () => { runtimeKnob(nk.name, p.hz); if (wk) runtimeKnob(wk.name, Math.min(wk.max, p.wide)); swKnobLog(`${nk.label}: set to ${p.hz}, from the recording`); } }));
  if (still) todo.append(UI.button({ class: 'btn', type: 'button', id: 'tuneShake', text: 'Let the frame vibrate', title: 'Extra physics (Environment): the simulated motors shake the arms, rods and soft mounts, and the gyro feels them ring. Record again after it.',
    onclick: () => { userAction('set', ['env', 'structure', true]); TUNE_UI.rec = TUNE_UI.spec = null; tuningFigure(tuneRt(), true); } }));
}
// Over the picture, what is known to shake the frame or to ring in it: a bracket from its lowest to its highest frequency, by name;
// dashed: folded down from over half the gyro's rate. Where two names don't fit, the less likely one is left to the pointer
function tuningBrackets(g, over, X, P, W) {
  const css = fvCss, taken = [], order = b => (b.name === 'motors' ? 0 : b.name === 'blades' ? 1 : 2) + (b.folded ? 3 : 0);
  g.textAlign = 'center'; g.textBaseline = 'alphabetic'; g.lineWidth = 1.5; g.strokeStyle = g.fillStyle = css('--ink-2');
  for (const b of over.slice().sort((a, b) => order(a) - order(b))) {
    const x0 = X(b.from) - 2, x1 = X(b.to) + 2, y = P.t - 7, w = g.measureText(b.name).width / 2 + 3, x = Math.max(P.l + w, Math.min(W - P.r - w, (x0 + x1) / 2));
    g.setLineDash(b.folded ? [2, 2] : []); g.beginPath(); g.moveTo(x0, y + 4); g.lineTo(x0, y); g.lineTo(x1, y); g.lineTo(x1, y + 4); g.stroke();
    if (!taken.some(([a, c]) => x - w < c && x + w > a)) { taken.push([x - w, x + w]); g.fillText(b.name, x, y - 4); }
  }
  g.setLineDash([]);
}
// So at one frequency: who shakes it there, or what rings
function tuningWho(over, hz, rate) {
  const near = over.flatMap(b => b.all.filter(m => Math.abs(m.at - hz) < 1.6 * rate / 512).map(m => ({ ...m, folded: b.folded }))), names = new Map();
  for (const m of near) { const n = (m.who && m.name === 'motors' ? m.who : m.who ? `${m.who} ${m.name}` : `${m.name} ring`) + (m.folded ? ` (${m.hz.toFixed(0)} Hz, folded)` : ''); names.set(n, true); }
  return names.size ? ' · ' + [...names.keys()].slice(0, 4).join(', ') : '';
}
