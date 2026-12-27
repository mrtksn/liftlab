'use strict';
// The design's software in LiftLab's panels (software.js; docs/fc-runtime.md). Right, Control: the program as it runs (in
// the simulator or on the drone), its state, Run and Stop, and the knobs its panel's tags put there (arming, moves,
// sticks, calibration). Left, Tuning (program-tuning.js): the other tags' knobs and the constants. What it takes of the
// ESP32, its functions and its code are the FC lab's (fc-ide.js).

// Whether a group stays open, remembered by its tag's name. first: how it is before anyone has touched it
const SW_OPEN = (() => { try { return JSON.parse(localStorage.getItem('dfb.tags') || '{}') || {}; } catch (e) { return {}; } })();
function swGroup(where, name, first, ...body) {
  const key = where + ':' + name, trigger = UI.button({ class: 'sw-group-btn', type: 'button', text: name }), inner = el('div', { class: 'sw-group-body' }, ...body);
  const fold = UI.bindDisclosure(trigger, inner, { open: SW_OPEN[key] ?? first, onToggle: on => { if (SW_FIND.q) return; SW_OPEN[key] = on; try { localStorage.setItem('dfb.tags', JSON.stringify(SW_OPEN)); } catch (e) {} } });
  const node = UI.section({ class: 'sec sw-group', 'data-tag': name }, el('h2', { 'data-name': name }, trigger), inner);
  node.showFor = q => fold.setOpen(q ? true : SW_OPEN[key] ?? first, false);
  return node;
}
const SW_FIND = { q: '' };   // (Tuning's Find opens the groups it finds in: that isn't remembered)
const swDigits = k => rtKnobDigits(k);   // (rt-program.js: the FC lab's panel saves with the same)
// One knob: what it is, its control, its value. R: the runtime shown (rtNow)
function swKnobRow(R, k) {
  const val = el('span', { class: 'rt-v' }), held = k.kind === 'pi' ? 'the Pi' : k.stick ? 'the ' + k.stick + ' stick' : k.test ? 'the motor test' : 'this panel';
  const about = `${k.name}: ${k.kind === 'slider' || k.kind === 'pi' ? `${rtFmt(k.min)} to ${rtFmt(k.max)}, starts at ${rtFmt(k.value)}` : k.kind}; set by ${held}`;
  let ctl;
  if (k.kind === 'slider') {
    ctl = el('input', { type: 'range', min: k.min, max: k.max, step: k.step, value: R.knobs[k.name] ?? k.value, 'aria-label': k.label });
    const show = () => { setText(val, (+ctl.value).toFixed(swDigits(k))); };
    ctl.addEventListener('input', () => { runtimeKnob(k.name, +ctl.value); show(); }); show();
  } else if (k.kind === 'switch') {
    // a switch: stays as set; its look says which (a lit track and On, or Off)
    ctl = UI.button({ class: 'rt-switch', type: 'button', 'aria-pressed': String(!!R.knobs[k.name]), 'aria-label': k.label, title: `${k.label}: a switch, on until you switch it off` },
      el('span', { class: 'rt-switch-track ui-switch', 'aria-hidden': 'true' }, el('i')), el('span', { class: 'rt-switch-lbl', text: R.knobs[k.name] ? 'On' : 'Off' }));
    ctl.addEventListener('click', () => { const on = rtNow()?.knobs[k.name] ? 0 : 1; runtimeKnob(k.name, on); swSwitchShow(ctl, on); swKnobLog(`${k.label}: switched ${on ? 'on' : 'off'}`); });
  } else {
    // a button: one command a press; it goes down, then says it went
    ctl = UI.button({ class: 'rt-press', type: 'button', 'aria-label': k.label, title: `${k.label}: a button, one command a press` }, el('span', { class: 'rt-press-lbl', text: 'Press' }));
    ctl.addEventListener('click', () => { runtimeKnob(k.name, 1); swPressShow(ctl, k.ack); swKnobLog(`${k.label}: pressed`); });
  }
  ctl.dataset.knob = k.name; ctl.dataset.kind = k.kind; ctl.dataset.digits = swDigits(k);
  // (beside it: saved, or changed with Save; program-tuning.js knobKeepMark. A place kept for those that never keep)
  const mark = knobKeepable(k) ? knobKeepMark(k) : el('span', { class: 'rt-keep ui-keep', 'data-state': 'none', 'aria-hidden': 'true' });
  return el('div', { class: 'rt-knob', 'data-kind': k.kind, 'data-find': `${k.name} ${k.label}`.toLowerCase(), title: about }, el('span', { class: 'rt-name', text: k.label }), ...(k.kind === 'slider' ? [val] : [ctl]), mark, ...(k.kind === 'slider' ? [ctl] : []));
}
// A control that a job of the person's own sets now (job-run.js, job-link.js): it says which, and to what
function swJobSets(ctl) {
  const row = ctl.closest('.rt-knob'), j = row && typeof jobSetting === 'function' ? jobSetting(ctl.dataset.knob) : null; let by = row?.querySelector('.rt-by'); if (!j) { by?.remove(); return; }
  if (!by) { by = el('small', { class: 'rt-by' }); row.querySelector('.rt-name').append(by); }
  const g = j.own.gives.findIndex(g => g.to === ctl.dataset.knob), v = jobLive(j.id)?.gives?.[g]; setText(by, `${j.label} sets it${Number.isFinite(v) ? `: ${rtFmt(v)}` : ''}`);
}
// The knobs as they are (something else may set them: a preset, a test, the page's pilot)
function swKnobsSync(root, R) {
  for (const ctl of root.querySelectorAll('[data-knob]')) {
    const v = R.knobs[ctl.dataset.knob];
    swJobSets(ctl);
    { const row = ctl.closest('.rt-knob'); if (row && typeof pressState === 'function') ackMark(row, row.querySelector('.rt-name'), pressState(ctl.dataset.knob)); }
    if (ctl.dataset.kind === 'switch') swSwitchShow(ctl, v);
    else if (ctl.dataset.kind === 'slider' && document.activeElement !== ctl && v !== undefined && +ctl.value !== +v) { ctl.value = v; setText(ctl.parentNode.querySelector('.rt-v'), (+v).toFixed(+ctl.dataset.digits)); }
  }
}
// A press, shown: down for a moment, then "Sent" (to the drone or the simulator) for a second
function swPressShow(b, ack) {   // (one that must be answered says so itself: ack-ui.js)
  const L = b.querySelector('.rt-press-lbl'); clearTimeout(b._t); clearTimeout(b._t2);
  b.classList.add('is-down'); b._t = setTimeout(() => b.classList.remove('is-down'), 160); if (ack) return;
  b.classList.add('is-sent'); L.textContent = typeof droneOn === 'function' && droneOn() ? robotSays('Sent to the drone') : 'Sent';
  b._t2 = setTimeout(() => { b.classList.remove('is-sent'); L.textContent = 'Press'; }, 1100);
}
function swSwitchShow(b, on) {
  on = !!on; if (b.getAttribute('aria-pressed') === String(on)) return;
  b.setAttribute('aria-pressed', String(on)); b.querySelector('.rt-switch-lbl').textContent = on ? 'On' : 'Off';
}
// Each press, in the console: what, and where it went
function swKnobLog(what) {
  const where = typeof droneOn === 'function' && droneOn() ? 'the ' + robotWord() : 'the simulator';
  globalThis.liftlabConsole?.write('info', 'Controls', `${what} (to ${where})`);
}
// Stop motors in the header, beside Console, on every screen: the drone while it's connected, else the simulator, and with
// the FC lab open what it runs too (fc-ide.js panicAll: its bench). Lit while the program's outputs go to the motors.
function hdrStop() {
  swKnobLog('Stop motors'); runtimeCtl('stop');
  try { if (typeof LAB !== 'undefined') LAB.frame?.contentWindow?.fcIde?.panic?.(true); } catch (e) {}
}
{ const b = document.getElementById('hdrStop');
  if (b) { b.addEventListener('click', hdrStop); setInterval(() => { const st = typeof runtimeState === 'function' ? runtimeState() : null; b.classList.toggle('hot', !!st && st[0] === 'Running'); }, 250); } }
// What the panel is made of: again when it changes (another program, the drone instead of the simulator)
const swPanelOf = R => R ? JSON.stringify([RT_KNOWN.n, R.C.panel.tags, R.C.panel.knobs, R.C.panel.show, R.C.panel.pi?.show, !!R.drone, !!R.log, !!R.pi]) : 'none';
// The Control tab's first part: the program as it runs, its controls, the values it shows, its log lines
const SW_PANEL = { C: null, drone: null, at: null };
function softwarePanel() {
  const host = document.getElementById('progControls'); if (!host) return;
  const on = runtimeOn() || (typeof droneOn === 'function' && droneOn());
  if (!on) { if (host.childElementCount) host.textContent = ''; SW_PANEL.at = null; return; }
  if (paneAsleep('rpane-control')) return;
  const R = rtNow(), C = R ? R.C : null;
  if (SW_PANEL.at === null || C !== SW_PANEL.C || SW_PANEL.known !== RT_KNOWN.n || (R && R.drone ? 1 : R && R.log ? 2 : 0) !== SW_PANEL.drone) {
    SW_PANEL.known = RT_KNOWN.n; if (C && !C.panel.tags.length) rtTagsLoad();   // (a program without tags: LiftLab's)
    SW_PANEL.C = C; SW_PANEL.drone = R && R.drone ? 1 : R && R.log ? 2 : 0;
    const key = swPanelOf(R); if (key !== SW_PANEL.at) { SW_PANEL.at = key; swPanelBuild(host, R); }
  }
  const st = runtimeState() || ['–', ''];
  setText(document.getElementById('rtState'), st[0]);
  setText(document.getElementById('rtWhy'), st[1] || '');
  const ps = runtimePiState(), PW = document.getElementById('rtPiWhy');
  if (PW && ps) setText(PW, `The Pi's program: ${ps[0]} · ${ps[1]}`);
  const dp = document.getElementById('rtDroneProg');
  if (dp && R && R.drone) { const pr = dlProgLine(); setText(dp, pr[0] === false ? pr[1] + ' Send it from the FC lab (Send changes to the drone).' : pr[1]); dp.dataset.tone = pr[0] === false ? 'warn' : ''; }
  if (SW_PANEL.sleep) { const heard = dlNow() - DL.piT < 3; SW_PANEL.sleep.show(heard ? DL.sleep : null, heard ? DL.info : null, st[0] === 'Running'); }
  const runB = document.getElementById('rtRun'); if (runB) runB.disabled = !R || !!R.log || !(['Ready', 'Halted', 'Error', 'Sleeping'].includes(st[0]) || (ps && ['Ready', 'Halted', 'Error'].includes(ps[0])));
  if (!R) return;
  { const W = document.getElementById('rtDead'); if (SW_PANEL.dead !== R.files || SW_PANEL.deadC !== R.C) { SW_PANEL.dead = R.files; SW_PANEL.deadC = R.C; SW_PANEL.deadWhy = R.files ? rtDeadWhy(R.files, R.C.panel) : ''; }
    if (W) { W.hidden = !SW_PANEL.deadWhy; setText(W, SW_PANEL.deadWhy ? SW_PANEL.deadWhy + '.' : ''); } }
  swKnobsSync(host, R); knobKeepSync(host, R); tkSync();
  if (!document.getElementById('rtSays') || document.querySelector('#rtSays > .sw-group-body').hidden) return;
  if (R.tel) {
    const f = R.tel, nOut = f[9] | 0, nShow = f[10] | 0, base = 11 + 21 + nOut, D = document.getElementById('rtShow');
    const pn = R.pi ? R.C.panel.pi.show : [], names = R.C.panel.show.concat(pn.map(n => 'pi.' + n)), nf = R.C.panel.show.length;
    if (D.childElementCount !== names.length * 2) { D.textContent = ''; for (const n of names) D.append(el('dt', { text: n }), el('dd')); }
    names.forEach((n, i) => setText(D.children[2 * i + 1], i < nf ? (i < nShow && !Number.isNaN(f[base + i]) ? rtFmt(f[base + i]) : '–') : (R.pi.show[i - nf] != null ? rtFmt(R.pi.show[i - nf]) : '–')));
  }
  setText(document.getElementById('rtLog'), R.logs.slice(-6).map(l => `#${l.step} ${l.file}: ${l.text}`).join('\n'));
}
function swPanelBuild(host, R) {
  host.textContent = '';
  const run = UI.button({ class: 'btn', type: 'button', id: 'rtRun', text: 'Run' }), stop = UI.button({ class: 'btn lab-kill', type: 'button', id: 'rtStop', text: 'Stop motors', title: robotFlies() ? 'Stops every motor now, in flight too' : 'Stops every motor now' });
  run.addEventListener('click', () => { swKnobLog('Run'); runtimeCtl('run'); }); stop.addEventListener('click', () => { swKnobLog('Stop motors'); runtimeCtl('stop'); });
  const sec = UI.section({ class: 'sec', id: 'rtPanelSec' }, el('h2', {}, document.createTextNode(R && R.drone ? robotSays('On the drone ') : R && R.log ? robotSays('In the flight log ') : 'In the simulator '), el('small', { id: 'rtState' })), el('p', { class: 'hint steady', id: 'rtWhy' }));
  if (R && R.drone) sec.append(el('p', { class: 'hint steady', id: 'rtDroneProg' }));   // (the program goes to the drone from the FC lab: Send changes to the drone)
  if (R && R.pi) sec.append(el('p', { class: 'hint steady', id: 'rtPiWhy' }));
  sec.append(el('div', { class: 'design-actions' }, run, stop));
  SW_PANEL.sleep = R && R.drone ? sleepRow(dlRaw, { el, setText }) : null; if (SW_PANEL.sleep) sec.append(SW_PANEL.sleep.node);
  sec.append(el('p', { class: 'hint warn', id: 'rtDead', hidden: '' }));   // (Arm or Take off that the program never reads)
  host.append(sec); if (!R) return;
  for (const g of rtTagged(R.C.panel, {})) {
    if (g.tab !== 'control') continue;
    host.append(swGroup('control', g.name, !/^(Motor test|Calibration)$/.test(g.name), ...(g.about ? [el('p', { class: 'hint', text: g.about })] : []), el('div', { class: 'rt-knobs' }, ...g.knobs.map(k => swKnobRow(R, k)))));
  }
  const says = swGroup('control', 'What it says', false, el('p', { class: 'hint', text: 'The values the program shows, and its last log lines (all of them: Console, at the top).' }), el('dl', { class: 'rt-show', id: 'rtShow' }), el('pre', { class: 'rt-log ui-output', id: 'rtLog' }));
  says.id = 'rtSays'; host.append(says);
  if (R.drone || R.C.pi || R.C.panel.show.length) host.append(swGroup('control', 'Telemetry', false, ...tkCard(R)));   // (which values come from the drone: telemetry-keep.js)
}
setInterval(() => { try { softwarePanel(); tuningTab(); } catch (e) { console.error(e); } }, 200);
