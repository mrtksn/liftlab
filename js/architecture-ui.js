'use strict';
// Computers → Architecture: which computer does which job (jobs.js, defaults/jobs.json). On the panel a small picture of it and what
// the drone does when the ground isn't heard; opened, the whole of it: the computers from the motors to the ground, each with its
// jobs and how soon each must react, and the links between them with what crosses them. A job goes to another computer by dragging
// it there, or picked, by its list. The setups place all of them at once. Things come onto the drone and off it here and nowhere else
// in this tab: computers, jobs, sensors, batteries and other parts (+ Add opens the library's window for it).
//
// Look: a computer is a frame, a job a row in it, a link a line whose black part is how much of it is used. Red: it can't be so.
const ARCH = { view: null, quiet: false, said: '', timer: 0, live: '', setup: null, form: null, sure: '' };   // setup: the one last used; form: the setup being named, or removed; sure: what Remove was pressed on

const archIcon = j => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); for (const [k, v] of Object.entries({ viewBox: '0 0 20 20', class: 'arch-icon', 'aria-hidden': 'true', fill: 'none', stroke: 'currentColor', 'stroke-width': '1.5', 'stroke-linecap': 'round', 'stroke-linejoin': 'round' })) s.setAttribute(k, v); s.innerHTML = j.icon; return s; };
const archRate = r => r < 1000 ? 'under 1 KB/s' : Math.round(r / 1000) + ' KB/s';
const archKey = v => v ? v.kind + ':' + v.id : '';
const archOpenOn = v => archKey(ARCH.view) === archKey(v);
// The drone's other computers, beside the one that drives the motors: the one the ground talks to first
const archOthers = C => { const hub = hubOf(C), gate = gateOf(C); return C.boards.filter(b => b !== hub).sort((a, b) => (b === gate) - (a === gate)); };
const archBad = (s, C) => jobsAt(s, C).some(j => jobState(j.id, C).tone === 'bad');
// What is wrong, else what the drone does without the ground, in one line
function archLine(C) {
  for (const j of jobsAll()) { const s = jobState(j.id, C); if (s.tone === 'bad') return { tone: 'bad', text: `${j.label}: ${s.says.charAt(0).toLowerCase()}${s.says.slice(1)}` }; }
  const q = quietSays(C); return { tone: quietDrone(C) === 'stops' ? 'warn' : '', text: `If the ground isn't heard, ${q.charAt(0).toLowerCase()}${q.slice(1)}` };
}

/* ───────── on the panel ───────── */
function archPanel(C = computers()) {
  const box = $('#archPanel'); if (!box) return;
  const does = s => jobsAt(s, C).filter(j => !jobIdle(j)), mini = s => el('span', { class: 'arch-mini-box' + (s === 'ground' ? ' ground' : '') + (archBad(s, C) ? ' bad' : '') }, el('b', { text: spotName(s, C) }),
    el('span', { class: 'arch-mini-jobs' }, ...does(s).map(archIcon), ...(does(s).length ? [] : [el('small', { text: 'nothing to do' })])));
  const others = archOthers(C), S = setupNow(C, ARCH.setup), line = archLine(C), wire = air => el('i', { class: 'arch-mini-wire' + (air ? ' air' : '') });
  box.replaceChildren(
    UI.button({ class: 'arch-mini', 'data-focus-key': 'arch-mini', 'aria-label': 'Open the architecture', title: 'Which computer does which job', onclick: () => archOpen() },
      mini(hubOf(C)), ...(others.length ? [wire(false), el('span', { class: 'arch-mini-stack' }, ...others.map(mini))] : []), wire(true), mini('ground')),
    el('p', { class: 'hint arch-line' + (line.tone ? ' ' + line.tone : ''), text: line.text }),
    el('div', { class: 'arch-foot' }, el('span', { class: 'hint', text: S ? S.label : 'An arrangement of your own' }), UI.button({ class: 'btn sm', id: 'archEdit', text: 'Edit…', onclick: () => archOpen() })));
  robotWords(box);
}

/* ───────── the window ───────── */
// view: { kind: 'job' | 'spot' | 'link' | 'part' | 'power', id } to open it on
function archOpen(view = null) {
  let dlg = $('#archDlg');
  if (!dlg) {
    const d = computerDialog('archDlg', 'Architecture'); dlg = d.dialog; dlg.classList.add('arch-dialog'); document.body.append(dlg);
    dlg.addEventListener('close', () => { clearInterval(ARCH.timer); archPanel(); });
    dlg.addEventListener('pointerdown', archGrab);
  }
  Object.assign(ARCH, { view, quiet: false, said: '', form: null, sure: '' }); if (!dlg.open) dlg.showModal(); renderUndo(); archDraw(); dlg.scrollTop = 0;
  archWatch();
}
const archWatch = () => { clearInterval(ARCH.timer); ARCH.timer = setInterval(() => { if (archLiveNow() !== ARCH.live) archDraw(); else archGives(); }, 500); };
const archShown = () => !!$('#archDlg')?.open;
function archSync(C) { archPanel(C); if (archShown()) archDraw(C); if (typeof floorMappingUI !== 'undefined') floorMappingUI.placed(); }
// The connected drone's computers: heard now or not (nothing to say of the design's when none is connected)
function archLive(s, C) {
  if (typeof droneOn !== 'function' || !droneOn()) return null; if (s === 'ground') return true;
  const t = s === hubOf(C) ? DL.telT : s === gateOf(C) ? DL.piT : null; return t == null ? null : dlNow() - t < dlFresh();
}
const archLiveNow = (C = computers()) => JSON.stringify([[...C.boards, 'ground'].map(s => archLive(s, C)), jobsOwn().map(j => { const l = jobLive(j.id); return [!!l, l?.error, l?.stand, l?.says]; })]);
function archPick(v) { ARCH.view = archOpenOn(v) ? null : v; ARCH.said = ''; ARCH.sure = ''; archDraw(); }

function archDraw(C = computers()) { keepFocus(() => { archDraw1(C); robotWords($('#archDlgBody')); }); }
function archDraw1(C) {
  ARCH.live = archLiveNow(C); if (ARCH.view && !archThere(ARCH.view, C)) ARCH.view = null;
  const S = setupNow(C, ARCH.setup), others = archOthers(C), gate = gateOf(C), T = jobTraffic(C), n = Math.max(1, others.length), line = archLine(C);
  const at = (node, col, row, span = 1) => { node.style.gridArea = `${row} / ${col} / span ${span}`; return node; };
  const draw = el('div', { class: 'arch-draw' + (others.length ? '' : ' two') + (ARCH.quiet ? ' quiet' : ''), role: 'group', 'aria-label': 'The computers, from the motors to the ground' },
    el('div', { class: 'arch-side' }, el('span', { text: 'On the drone' }), UI.button({ class: 'btn sm', id: 'archAdd', 'data-focus-key': 'arch-add', title: 'A job, a computer, a sensor, a battery or another part', text: '+ Add', onclick: () => typeLibraryOpen({ add: true }) })), el('div', { class: 'arch-side ground' }, el('span', { text: 'On the ground' })),
    at(archSpot(hubOf(C), C), 1, 2, n));
  others.forEach((b, i) => draw.append(at(archWire('wire:' + b.id, C, T), 2, i + 2), at(archSpot(b, C), 3, i + 2)));
  const last = others.length ? 4 : 2; draw.append(at(archWire('radio', C, T), last, others.length ? others.indexOf(gate) + 2 : 2), at(archSpot('ground', C), last + 1, 2, n));
  if (S) ARCH.setup = S.id;
  const list = setups(), seg = el('div', { class: 'seg seg-sm arch-setups', role: 'group', 'aria-label': 'Setups', hidden: list.length ? null : '' }, ...list.map(s => UI.button({ 'data-setup': s.id, 'data-focus-key': 'arch-setup-' + s.id, 'aria-pressed': String(S === s), title: s.about || null, text: s.label, onclick: () => archSetup(s) })));
  const quiet = UI.button({ class: 'btn sm tog', id: 'archQuiet', 'aria-pressed': String(ARCH.quiet), title: 'What the drone does when the ground isn\'t heard', text: 'Link lost', onclick: () => { ARCH.quiet = !ARCH.quiet; archDraw(); } });
  const note = ARCH.said ? ['', ARCH.said] : ARCH.quiet || line.tone === 'bad' ? [line.tone === 'bad' ? 'bad' : line.tone, line.text] : null;
  $('#archDlgBody').replaceChildren(el('div', { class: 'arch-bar' }, seg, archSetupMenu(S), quiet),
    ARCH.form ? archSetupForm() : el('p', { class: 'hint arch-about', text: S ? S.about : 'An arrangement of your own: Setups keeps it with a name.' }), draw, archRest(C),
    ...(note ? [el('p', { class: 'ui-notice arch-note ' + note[0], role: 'status', text: note[1] })] : []),
    archDetail(C, T));
}
const archThere = (v, C) => v.kind === 'job' ? !!jobOf(v.id) : v.kind === 'part' ? !!compById(v.id) : v.kind === 'power' ? !!sourceOf(v.id) : v.kind === 'spot' ? !!spotOf(v.id, C) : v.id === 'radio' || C.boards.some(b => 'wire:' + b.id === v.id);
function archSetup(s) {
  ARCH.form = null; if (setupNow(computers(), ARCH.setup) === s) { archDraw(); return; } const r = setupUse(s); ARCH.view = null; if (!r.error) ARCH.setup = s.id;
  ARCH.said = r.error || [r.added.length ? `Added: ${r.added.join(', ')}. It isn't on the airframe yet: its settings put it there.` : '', r.idle.length ? `${r.idle.join(', ')} ${r.idle.length > 1 ? 'have' : 'has'} nothing to do now: pick it to see what is wired to it, or to remove it.` : ''].filter(Boolean).join(' '); archDraw();
}
// The setups are the person's to keep: this arrangement as a new one, the one in use changed, renamed or removed, LiftLab's brought back
function archSetupMenu(S) {
  const last = S || setups().find(s => s.id === ARCH.setup), form = what => { ARCH.form = { what, id: what === 'new' ? null : last.id, label: what === 'new' ? '' : last.label, about: what === 'new' ? '' : last.about, error: '' }; archDraw(); $('#archSetupName,#archSetupGo')?.focus(); };
  return menuButton({ text: 'Setups', cls: 'sm', key: 'arch-setups', label: 'Setups: save, change, remove', items: () => [
    { value: 'new', label: 'Save as a new one…', hint: 'the arrangement shown' },
    ...(last ? [...(S ? [] : [{ value: 'take', label: 'Save the changes', hint: 'the arrangement shown', group: last.label }]), { value: 'edit', label: 'Name and note…', group: last.label }, { value: 'remove', label: 'Remove…', group: last.label }] : []),
    ...(setupsChanged() ? [{ value: 'restore', label: 'Bring LiftLab\'s back', hint: 'as they came; yours stay', group: 'All' }] : [])],
    onPick: v => {
      if (v === 'take') { const r = setupSave({ ...last, ...setupFrom() }); ARCH.said = r.error || `Saved in ${last.label}.`; archDraw(); archPanel(); }
      else if (v === 'restore') { ARCH.said = setupsRestore(); ARCH.form = null; archDraw(); archPanel(); } else { ARCH.said = ''; form(v); }
    } }).node;
}
function archSetupForm() {
  const f = ARCH.form, done = said => { ARCH.form = null; ARCH.said = said; archDraw(); archPanel(); }, cancel = UI.button({ class: 'btn sm', text: 'Cancel', onclick: () => done('') });
  if (f.what === 'remove') return el('div', { class: 'arch-form', role: 'alert' }, el('p', { text: `Remove the setup “${f.label}”? The design stays as it is.` }),
    UI.button({ class: 'btn sm danger', id: 'archSetupGo', text: 'Remove', onclick: () => { const e = setupRemove(f.id); if (ARCH.setup === f.id) ARCH.setup = null; done(e); } }), cancel);
  const name = UI.input({ type: 'text', id: 'archSetupName', maxlength: 32, value: f.label, placeholder: 'Name', 'aria-label': 'Name' }), about = UI.input({ type: 'text', id: 'archSetupAbout', maxlength: 160, value: f.about, placeholder: 'What it is good for', 'aria-label': 'Note' });
  name.addEventListener('input', () => { f.label = name.value; }); about.addEventListener('input', () => { f.about = about.value; });
  const go = () => { const was = f.id && setups().find(s => s.id === f.id), r = setupSave({ ...(was || setupFrom()), id: f.id, label: f.label, about: f.about }); if (r.error) { f.error = r.error; archDraw(); $('#archSetupName')?.focus(); return; } ARCH.setup = r.id; done(''); };
  return el('form', { class: 'arch-form', onsubmit: e => { e.preventDefault(); go(); } }, name, about, UI.button({ class: 'btn sm primary', id: 'archSetupGo', type: 'submit', text: 'Save' }), cancel, ...(f.error ? [el('p', { class: 'ui-notice bad', role: 'alert', text: f.error })] : []));
}
// Taking something off: asked once more, in its place
function archRemove(what, go, no = '') {
  const key = archKey(ARCH.view), ask = sure => { ARCH.sure = sure; archDraw(); $(sure ? '#archRemoveGo' : '#archRemove')?.focus(); };
  if (ARCH.sure !== key) return UI.button({ class: 'btn sm danger', id: 'archRemove', disabled: no ? 'disabled' : null, title: no || null, text: 'Remove…', onclick: () => ask(key) });
  return el('div', { class: 'ui-notice arch-sure', role: 'alert' }, el('p', { text: what }), UI.button({ class: 'btn sm', text: 'Cancel', onclick: () => ask('') }),
    UI.button({ class: 'btn sm danger', id: 'archRemoveGo', text: 'Remove', onclick: () => { ARCH.sure = ''; ARCH.view = null; const e = go(); if (e) ARCH.said = e; archDraw(); } }));
}

/* ── the parts: sensors, batteries and what else has wires ── */
// [{ v: its view, name, tag, on: the board it is wired to or null, bad }]
function archParts(C) {
  const main = powerSources(C, cfg.comps);
  return [...cfg.comps.filter(c => c.type === 'sensor').map(c => ({ v: { kind: 'part', id: c.id }, name: c.name, on: hardwareOwner(C, c), bad: !hardwareOwner(C, c) })),
    ...main.map(p => ({ v: { kind: 'power', id: p.id }, name: p.name, on: null, bad: !sourceOn(C, p) })), ...otherElec(C).map(c => ({ v: { kind: 'part', id: c.id }, name: cameraModuleName(C, c), on: csiOwner(C, c) || null }))];
}
const archPart = p => UI.button({ class: 'arch-part' + (archOpenOn(p.v) ? ' on' : '') + (p.bad ? ' bad' : ''), 'data-part-of': archKey(p.v), 'data-focus-key': 'arch-' + archKey(p.v), 'aria-pressed': String(archOpenOn(p.v)), title: p.bad ? 'Not connected' : null, text: p.name, onclick: () => archPick(p.v) });
function archRest(C) { const rest = archParts(C).filter(p => !p.on); return rest.length ? el('div', { class: 'arch-gear arch-rest', role: 'group', 'aria-label': 'Also on the drone' }, el('span', { text: 'Also on the drone' }), ...rest.map(archPart)) : el('span', { hidden: '' }); }
function archPartDetail(box, v, C, go) {
  const s = v.kind === 'power' ? sourceOf(v.id) : null, c = s ? s.part : compById(v.id), sensor = c?.type === 'sensor', T = sensor && sensorTypeOf(c), name = s ? s.name : sensor ? c.name : cameraModuleName(C, c), at = sensor && hardwareOwner(C, c), set = sensor && C.wiring?.parts?.[c.id];
  const settings = go('Its settings…', () => { UI_PANELS.select('form'); compFocus(s ? { kind: 'power', id: v.id } : { kind: sensor ? 'device' : 'part', id: c.id }); });
  const read = s && sourceReadBy(C, cfg.comps, v.id);
  put(box, el('h3', { class: 'arch-title', text: name }), sensor && !at && el('p', { class: 'dissue ui-notice bad', text: 'No computer reads it.' }), s && !sourceOn(C, s) && el('p', { class: 'dissue ui-notice', text: 'It isn\'t connected: its settings say what it powers.' }),
    dfacts(sensor && ['Kind', T?.label || c.kind], s && ['Kind', sourceLabel(C, s, cfg.comps)], c && ['Mass', gramsOf(c)], !sensor && c?.deviceW > 0 && ['Draws', c.deviceW + ' W'], read && ['Read by', read]));
  if (sensor) {
    const auto = !set || !Object.hasOwn(set, 'board'), task = TASKS[T?.board || 'core'].short, list = el('div', { class: 'choice-list arch-places', role: 'group', 'aria-label': 'Wired to' });
    const place = (to, title, text, on) => list.append(UI.button({ class: 'choice ui-option', 'data-part-to': to, 'data-focus-key': 'arch-part-to-' + to, 'aria-pressed': String(on), onclick: () => { if (!on) { partToBoard(c, to); archDraw(); } } }, el('b', { text: title }), el('span', { text })));
    place('auto', 'Automatic', `with ${task}` + (auto && at ? `: ${at.name}` : ''), auto); for (const b of partBoards(C, c)) place(b.id, b.name, BOARD_KINDS[b.kind].label, !auto && at === b); place('off', 'None', 'it reads nothing', !auto && !at);
    put(box, dsec('Wired to', list));
  }
  put(box, dactions(settings, archRemove(`Remove ${name}?`, () => { if (c) partRemove(c); else removeSource(s); })));
  return box;
}

/* ── a computer and its jobs ── */
function archSpot(s, C) {
  const id = spotId(s), K = BOARD_KINDS[spotKind(s, C)], jobs = jobsAt(s, C), v = { kind: 'spot', id }, live = archLive(s, C), gear = s === 'ground' ? [] : archParts(C).filter(p => p.on === s);
  return el('div', { class: 'arch-spot' + (s === 'ground' ? ' ground' : '') + (archOpenOn(v) ? ' on' : ''), 'data-spot': id },
    UI.button({ class: 'arch-head', 'data-focus-key': 'arch-' + archKey(v), 'aria-pressed': String(archOpenOn(v)), onclick: () => archPick(v) },
      el('b', {}, ...(live == null ? [] : [el('i', { class: 'ui-dot ' + (live ? 'good' : 'bad'), title: live ? 'heard' : 'not heard' })]), spotName(s, C)), el('small', { text: K.label })),
    el('div', { class: 'arch-jobs' }, ...jobs.map(j => archJob(j, C)), ...(jobs.length ? [] : [el('p', { class: 'hint', text: 'Nothing to do' })])),
    ...(gear.length ? [el('div', { class: 'arch-gear', role: 'group', 'aria-label': 'Wired to ' + spotName(s, C) }, ...gear.map(archPart))] : []),
    el('p', { class: 'arch-why', 'aria-hidden': 'true' }));
}
function archJob(j, C) {
  const v = { kind: 'job', id: j.id }, st = jobState(j.id, C), q = ARCH.quiet ? quietJob(j.id, C) : null, idle = !jobInProgram(j), stand = j.own && jobStandIn(j.id, C);
  return UI.button({ class: 'arch-job' + (j.with ? ' with' : '') + (archOpenOn(v) ? ' on' : '') + (st.tone ? ' ' + st.tone : '') + (q && !q.on ? ' gone' : '') + (idle ? ' idle' : '') + (jobMoves(j) ? ' moves' : ''), 'data-job': j.id, 'data-focus-key': 'arch-' + archKey(v), 'aria-pressed': String(archOpenOn(v)),
    title: j.label + (stand ? `; ${spotName(stand, C)} stands in` : ''), onclick: () => { if (ARCH.dragged) return; archPick(v); } }, archIcon(j), el('span', { text: j.short }), el('small', { text: q ? q.says : j.react ? jobTime(j.react) : '' }));
}
/* ── a link: the line, its black part how much of it is used ── */
function archWire(w, C, T) {
  const v = { kind: 'link', id: w }, air = w === 'radio', l = air && jobLink(C), { rate, room } = linkLoad(w, C, T), cut = air && ARCH.quiet, share = room ? Math.min(1, rate / room) : 0;
  return UI.button({ class: 'arch-wire' + (air ? ' air' : '') + (cut ? ' cut' : '') + (archOpenOn(v) ? ' on' : '') + (rate > room ? ' full' : ''), 'data-link': w, 'data-focus-key': 'arch-' + archKey(v), 'aria-pressed': String(archOpenOn(v)), onclick: () => archPick(v) },
    el('span', { text: air ? l ? LINK_KINDS[l.kind].label.replace(/ \(.*| 2\.4 GHz/g, '') : 'No link' : 'Serial wire' }),
    el('i', { class: 'arch-line-use', 'aria-hidden': 'true' }, el('i', { style: `--use:${(share * 100).toFixed(1)}%` })),
    el('small', { text: cut ? 'not heard' : rate ? archRate(rate) : 'nothing' }));
}

/* ── below it: what was picked ── */
function archDetail(C, T) {
  const v = ARCH.view, box = el('div', { class: 'computer-detail arch-detail' }); if (!v) { box.append(el('p', { class: 'hint', text: 'Drag a job to another computer. Or pick anything to see more.' })); return box; }
  const go = (text, fn) => UI.button({ class: 'btn sm', text, onclick: () => { $('#archDlg').close(); fn(); } }), head = text => el('h3', { class: 'arch-title', text });
  if (v.kind === 'job' && jobOf(v.id).own) return archOwn(box, jobOf(v.id), C, go);
  if (v.kind === 'part' || v.kind === 'power') return archPartDetail(box, v, C, go);
  if (v.kind === 'job') {
    const j = jobOf(v.id), at = jobAt(j.id, C), st = jobState(j.id, C), q = at ? quietJob(j.id, C) : null, run = at && jobHead(j).runs[at === 'ground' ? 'ground' : 'board'], h = jobHead(j);
    put(box, head(j.label), dlead(j.about), st.says && el('p', { class: 'dissue ui-notice ' + st.tone, text: st.says }),
      !jobInProgram(j) && el('p', { class: 'dissue ui-notice', text: 'This design\'s flight program has no such part yet: nothing runs.' }),
      dfacts(j.react && ['Must react within', jobTime(j.react)], run && ['Program', run.program + (typeof jobLinkProgram === 'function' && jobLinkProgram(j.id)?.state === 'runs' ? ': runs' : '')], q && ['Without the ground', q.says.charAt(0).toUpperCase() + q.says.slice(1)]));
    if (typeof jobLinkProgram === 'function' && jobLinkProgram(j.id)?.state === 'missing') put(box, archInstall(run.start, at === 'ground'));
    if (j.with) put(box, dactions(UI.button({ class: 'btn sm', text: 'Goes with: ' + h.short, onclick: () => archPick({ kind: 'job', id: h.id }) })));
    else if (jobMoves(j)) put(box, dsec('Runs on', archPlaces(j, at, C)));
    const lab = h.part || h.needs === 'mcu';
    put(box, dactions(...(lab && typeof openFcLab === 'function' ? [go('Its program…', () => openFcLab())] : []), ...(['map', 'place'].includes(j.id) ? [go('Open Navigation', () => UI_PANELS.select('navigation'))] : [])));
  } else if (v.kind === 'spot') {
    const s = spotOf(v.id, C), K = BOARD_KINDS[spotKind(s, C)], ground = s === 'ground', body = !ground && boardBodyOf(s), stays = !ground && boardStays(C, s);
    const wired = !ground && cfg.comps.filter(c => ['motor', 'joint', 'sensor', 'latch'].includes(c.type) && hardwareOwner(C, c) === s);
    put(box, head(spotName(s, C)), dlead(K.note.charAt(0).toUpperCase() + K.note.slice(1) + '.'),
      dfacts(['Kind', K.label], !ground && ['On the airframe', body ? gramsOf(body) : 'no', body ? '' : 'muted'], K.watts && ['Draws about', K.watts + ' W'], !K.mcu && ['Depth of a picture', K.depthTime ? jobTime(K.depthTime) : 'too slow', K.depthTime ? '' : 'muted'], !ground && ['Wired to it', wired.length ? wired.length + ' part' + (wired.length > 1 ? 's' : '') : 'nothing']),
      dactions(go('Its settings…', () => { UI_PANELS.select('form'); compFocus({ kind: 'board', id: v.id }); }),
        ground ? null : archRemove(`Remove ${s.name}? ${[jobsAt(s, C).length ? 'Its jobs go to another computer that can do them' : '', wired.length ? 'its wires are taken off' : ''].filter(Boolean).join(', ').replace(/^./, c => c.toUpperCase()) || 'Nothing is on it'}.`, () => boardRemove(s.id), stays)), stays && el('p', { class: 'hint', text: stays }));
  } else {
    const air = v.id === 'radio', l = air && jobLink(C), { rate, room } = linkLoad(v.id, C, T), list = (T[v.id] || []).slice().sort((a, b) => b.rate - a.rate), cams = jobCameras();
    const b = !air && C.boards.find(b => 'wire:' + b.id === v.id), ends = air ? [spotName(gateOf(C), C), C.ground.name] : [hubOf(C).name, b.name];
    put(box, head(ends.join(' ↔ ')), rate > room && el('p', { class: 'dissue ui-notice bad', text: l || !air ? 'More than it has room for: the pictures and the map come late, the controls still go first.' : 'No link to the ground is on.' }),
      dfacts(air ? ['Links on', linksOn(C).map(l => LINK_KINDS[l.kind].label).join(', ') || 'none', linksOn(C).length ? '' : 'bad'] : ['Wire', 'Serial, 921600 baud'], room && ['Used', `${archRate(rate)} of about ${Math.round(room / 1000)}`], l && ['One way takes about', jobTime(groundLate(C))]),
      list.length ? el('table', { class: 'ui-table arch-flows' }, el('tbody', {}, ...list.map(f => el('tr', {}, el('td', { text: f.what }), el('td', { text: `${jobOf(f.from).short} → ${f.to.map(t => jobOf(t).short).join(', ')}` }), el('td', { text: (f.pic ? `${f.pic.n > 1 ? f.pic.n + ' cameras, ' : ''}${archHz(f.pic.hz)}${f.pic.hz < LIVE.hz ? ` of ${LIVE.hz}` : ''} a second, ${f.pic.w} wide${f.pic.w < LIVE.width ? ` of ${LIVE.width}` : ''} · ` : f.own ? `${archHz(f.own.rate)}${f.own.rate < f.own.want - 0.05 ? ` of ${archHz(f.own.want)}` : ''} a second · ` : '') + archRate(f.rate) }))))) : el('p', { class: 'hint', text: 'Nothing crosses it.' }),
      air && cams.own ? el('p', { class: 'hint', text: `${cams.own} camera${cams.own > 1 ? 's stream by links of their own' : ' streams by a link of its own'}.` }) : null,
      el('p', { class: 'hint', text: 'Reckoned with Navigation on, not measured.' }),
      dactions(go(air ? 'Links…' : 'Its wires…', air ? openLinks : () => { UI_PANELS.select('form'); compFocus({ kind: 'link', id: b.id }); })));
  }
  return box;
}
// How a program that isn't there gets there: LiftLab's by its command (defaults/jobs.json programs), the person's own by that computer's list
function archInstall(name, ground) {
  const p = LL_DEFAULTS.jobs.programs[name]; if (p?.install) return dsec('Install it', cmdBox(p.install, 'the install command', 'repo'));
  return el('p', { class: 'hint', text: `Say how it is started in ${ground ? '~/.liftlab/programs.conf on this computer' : '~/liftlab/programs.conf on the drone'}, under [${name}].` });
}
/* ── a job of the person's own ── */
const archHz = r => +r.toPrecision(2);
const archGive = (g, v) => v == null || !Number.isFinite(v) ? '–' : jobLeaves(v) ? 'leaves it' : `${+v.toPrecision(3)}${g.unit ? ' ' + g.unit : ''}`;
function archOwn(box, j, C, go) {
  const o = j.own, at = jobAt(j.id, C), st = jobState(j.id, C), P = jobsHere().P, live = jobLive(j.id), V = jobValues(P, o.name), stand = jobStandIn(j.id, C), said = e => { ARCH.said = e || ''; archDraw(); };
  const takes = o.takes.map(t => V.find(x => x.id === t)).filter(Boolean), more = menuButton({ text: 'More', cls: 'sm', key: 'arch-job-more', items: () => [{ value: 'on', label: o.on ? 'Switch off' : 'Switch on' }, { value: 'copy', label: 'Make a copy' }, { value: 'keep', label: 'Save to the library', hint: 'for other designs' }, { value: 'remove', label: 'Remove…' }], onPick: v => {
    if (v === 'on') return said(jobSwitch(j.id, !o.on)); if (v === 'remove') { ARCH.sure = archKey(ARCH.view); archDraw(); $('#archRemoveGo')?.focus(); return; }
    if (v === 'keep') return said(jobToLibrary(j.id) || `${j.label} is in your library.`); const r = jobAdd({ ...jobRaw(o), label: `${o.label} copy`.slice(0, 48), code: jobCode(o, jobProgram().files) }); if (r.error) return said(r.error); ARCH.view = { kind: 'job', id: r.id }; said('');
  } });
  put(box, el('h3', { class: 'arch-title', text: j.label }), j.about && dlead(j.about), st.says && el('p', { class: 'dissue ui-notice ' + st.tone, text: st.says }),
    dactions(UI.button({ class: 'btn sm primary', id: 'archJobEdit', text: 'Edit…', onclick: () => jobEdit({ id: j.id }, () => archDraw()) }), o.fn && go('Its function…', () => openFcLab({ file: o.fn })), o.params.length && go('Its settings…', () => { UI_PANELS.select('tuning'); requestAnimationFrame(() => document.querySelector(`[data-tag="${CSS.escape(j.label)}"]`)?.scrollIntoView({ block: 'start' })); }),
      more.node, ARCH.sure === archKey(ARCH.view) && archRemove(`Remove the job “${j.label}”? Its function goes too, unless something else uses it.`, () => jobDelete(j.id))),
    dfacts(['Runs', `${o.hz} times a second`], ['Must react within', jobTime(o.react)], ['Program', j.runs.board.program], o.on && ['Without the ground', (q => q.charAt(0).toUpperCase() + q.slice(1))(quietJob(j.id, C).says)]));
  put(box, el('table', { class: 'ui-table arch-flows' }, el('tbody', {}, ...takes.map(t => el('tr', {}, el('td', { text: 'Takes' }), el('td', { text: `${jobGroupLabel(t.group, P)}: ${t.about || t.field}` }), el('td', { text: t.unit || '' }))),
    ...o.gives.map((g, i) => el('tr', {}, el('td', { text: 'Gives' }), el('td', { text: (g.label || g.name) + (g.to ? `: sets “${P?.knobs[g.knob]?.label || g.to}”` : '') }), el('td', { 'data-job-give': i, text: archGive(g, live?.gives?.[i]) }))))), live?.stand && el('p', { class: 'dissue ui-notice', role: 'status', text: 'Its stand-in\'s values are used now: the first isn\'t heard.' }));
  if (live?.missing) put(box, archInstall(o.program, at === 'ground'));
  put(box, dsec('Runs on', archPlaces(j, at, C)));
  const list = el('div', { class: 'choice-list arch-places', role: 'group', 'aria-label': 'Stand-in' }), place = (s, title, text, no) => list.append(UI.button({ class: 'choice ui-option', 'data-job-stand': spotId(s) ?? '', 'data-focus-key': 'arch-stand-' + (spotId(s) ?? ''), 'aria-pressed': String(spotId(stand) === spotId(s)), disabled: no ? 'disabled' : null, onclick: () => said(jobStandInSet(j.id, s && spotId(s))) }, el('b', { text: title }), el('span', { text: no || text })));
  place(null, 'Nobody', 'then it is gone', ''); for (const s of [...C.boards, 'ground']) if (spotId(s) !== spotId(at)) place(s, spotName(s, C), 'runs it too, and takes over', jobWhyNot(j.id, s, C));
  put(box, dsec('When that one isn\'t heard', list)); return box;
}
// What the job shown gives now, kept up without drawing again
function archGives() {
  const v = ARCH.view, j = v?.kind === 'job' ? jobOf(v.id) : null, cells = j?.own ? $('#archDlgBody').querySelectorAll('[data-job-give]') : []; if (!cells.length) return; const l = jobLive(j.id);
  for (const c of cells) setText(c, archGive(j.own.gives[c.dataset.jobGive], l?.gives?.[c.dataset.jobGive]));
}
// The computers a job may go to; the others say why not
function archPlaces(j, at, C) {
  const list = el('div', { class: 'choice-list arch-places', role: 'group', 'aria-label': 'Runs on' });
  for (const s of [...C.boards, 'ground']) {
    const no = jobWhyNot(j.id, s, C), here = spotId(at) === spotId(s), run = j.runs[s === 'ground' ? 'ground' : 'board'];
    list.append(UI.button({ class: 'choice ui-option', 'data-job-to': spotId(s), 'data-focus-key': 'arch-to-' + spotId(s), 'aria-pressed': String(here), disabled: no && !here ? 'disabled' : null, onclick: () => { if (!here) archMove(j.id, spotId(s)); } }, el('b', { text: spotName(s, C) }), el('span', { text: no || (run?.simulated ? 'Simulator only' : BOARD_KINDS[spotKind(s, C)].label) })));
  }
  if (j.id === 'core') list.append(UI.button({ class: 'choice ui-option', 'data-job-to': '', 'aria-pressed': String(!at), onclick: () => { if (at) archMove(j.id, null); } }, el('b', { text: 'Nobody' }), el('span', { text: 'the motors stay off' })));
  return list;
}
function archMove(id, to) { const no = jobPlace(id, to); ARCH.said = no ? no + '.' : ''; ARCH.view = { kind: 'job', id }; archDraw(); }

/* ── a job dragged (mouse, pen; a finger scrolls, and picks from the list) ── */
function archGrab(e) {
  const n = e.target.closest('.arch-job.moves'); if (!n || e.button || e.pointerType === 'touch') return;
  const id = n.dataset.job, C = computers(), dlg = $('#archDlg'), x0 = e.clientX, y0 = e.clientY; let ghost = null, over = null; ARCH.dragged = false;
  const move = m => {
    if (!ghost) {
      if (Math.hypot(m.clientX - x0, m.clientY - y0) < 6) return;
      ghost = n.cloneNode(true); ghost.classList.add('arch-ghost'); ghost.removeAttribute('data-focus-key'); ghost.style.width = n.offsetWidth + 'px'; dlg.append(ghost); n.classList.add('lifted'); ARCH.dragged = true; clearInterval(ARCH.timer);
      for (const box of dlg.querySelectorAll('[data-spot]')) { const no = jobWhyNot(id, spotOf(box.dataset.spot, C), C); box.classList.add(no ? 'cannot' : 'can'); box.querySelector('.arch-why').textContent = no; }
    }
    ghost.style.transform = `translate(${m.clientX - x0 + n.getBoundingClientRect().left}px,${m.clientY - y0 + n.getBoundingClientRect().top}px)`;
    const to = document.elementsFromPoint(m.clientX, m.clientY).map(x => x.closest?.('[data-spot]')).find(Boolean) || null;
    if (to !== over) { over?.classList.remove('over'); over = to; over?.classList.add('over'); }
  };
  const end = (drop) => {
    removeEventListener('pointermove', move); removeEventListener('pointerup', up); removeEventListener('pointercancel', stop); removeEventListener('keydown', key, true);
    if (!ghost) return; ghost.remove(); setTimeout(() => { ARCH.dragged = false; });
    const to = drop && over?.classList.contains('can') ? over.dataset.spot : null; archWatch();
    if (to) archMove(id, to === 'ground' ? to : +to); else archDraw();
  };
  const up = () => end(true), stop = () => end(false), key = k => { if (k.key === 'Escape' && ghost) { k.preventDefault(); k.stopPropagation(); end(false); } };
  addEventListener('pointermove', move); addEventListener('pointerup', up); addEventListener('pointercancel', stop); addEventListener('keydown', key, true); e.preventDefault(); n.focus({ preventScroll: true });
}
