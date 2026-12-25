'use strict';
// The library (Computers → Library): the kinds of things a design is made of, to change and to make: jobs (job-ui.js), computers,
// sensors, and the setups they are arranged in. A type has its name, weight and size, its settings' defaults and ranges and which
// stay in view on its card, its pins, its model and drivers. The whole definition (docs/types.md) is there too, as JSON. The user's
// types are kept in this browser (types.js) and travel inside each design that uses them.
// The same window puts one in the design: Architecture's + Add (architecture-ui.js) opens it for that, and only that does.
const TLIB = { k: null, draft: null, isNew: false, json: '', q: '', adopt: null, fresh: null, add: false, tab: 'jobs', said: '', setup: null };
const TLIB_TABS = { jobs: 'Jobs', boards: 'Computers', sensors: 'Sensors', power: 'Power', parts: 'Other parts', setups: 'Setups' };
const TLIB_KINDS = { boards: 'board', sensors: 'sensor' };
// add: to put one in the design; tab: of which kind (TLIB_TABS)
function typeLibraryOpen({ add = false, tab = null } = {}) {
  let d = $('#typeLibDlg');
  if (!d) {
    d = el('dialog', { id: 'typeLibDlg', class: 'ask ui-dialog parts-dialog type-lib', 'aria-labelledby': 'typeLibTitle' }); document.body.append(d);
    d.addEventListener('close', () => { TLIB.adopt = null; });
  }
  Object.assign(TLIB, { draft: null, adopt: null, q: '', add, said: '', setup: null }); if (tab) TLIB.tab = tab; if (!tlibTabs().includes(TLIB.tab)) TLIB.tab = 'jobs';
  typeLibraryRender(); if (!d.open) d.showModal();
  d.querySelector('#tlibFind')?.focus();
}
const tlibTabs = () => TLIB.add ? ['jobs', 'boards', 'sensors', 'power', 'parts'] : ['jobs', 'boards', 'sensors', 'setups'];
function typeLibraryRender() {
  const d = $('#typeLibDlg'); if (!d) return;
  const top = d.scrollTop; d.replaceChildren(...(TLIB.draft ? typeEditorView() : TLIB.setup ? setupEditorView() : typeListView())); d.scrollTop = TLIB.draft && TLIB.keepScroll ? top : 0; TLIB.keepScroll = false;
}
// After a type changes: everything drawn from the types is drawn again.
function typeLibraryApplied() { if (typeof structural === 'function') structural(); if (typeof renderComputers === 'function') renderComputers(true); }
const typeUsed = (k, id) => k === 'boards' ? [...computers().boards, computers().ground].some(b => b && b.kind === id) : cfg.comps.some(c => c.type === 'sensor' && (c.stype || c.kind) === id);
const typeFreeId = label => { const base = (label.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^[^a-z]+|-+$/g, '') || 'type').slice(0, 28); let id = base, n = 2; while (TYPES.boards[id] || TYPES.sensors[id]) id = base + '-' + n++; return id; };

/* ───────── the list ───────── */
// One kind at a time; Find looks through all of them. Each row its name and what it is; in the library a click opens it, to put one
// in the design each has Add.
function typeListView() {
  const sourceText = { builtin: 'LiftLab', library: 'Yours', design: 'This design' }, full = computers().boards.length >= BOARD_MAX, adding = TLIB.add;
  const again = said => { TLIB.said = typeof said === 'string' ? said : ''; if ($('#typeLibDlg')?.open) typeLibraryRender(); };
  const addBtn = (v, label, off) => UI.button({ class: 'btn sm primary', 'data-tlib-add': v.split(':')[1] || v, disabled: off ? 'disabled' : null, title: off ? 'A design has at most ' + BOARD_MAX + ' boards' : 'Put one in this design',
    'aria-label': 'Add ' + label, onclick: () => { $('#typeLibDlg').close(); compAddPick(v); } }, 'Add');
  // (open: what clicking the row does, its editor)
  const row = (key, label, about, src, open, ...acts) => {
    const name = [el('strong', { text: label }), src && !(adding && src === 'builtin') ? el('span', { class: 'tlib-src tlib-' + src, text: sourceText[src] }) : null, el('span', { class: 'hint tlib-about', text: about })];
    return el('div', { class: 'tlib-row' + (TLIB.fresh === key ? ' tlib-fresh' : ''), 'data-type': key, 'data-find': (label + ' ' + about).toLowerCase() },
      open ? UI.button({ class: 'tlib-name tlib-open', 'data-tlib-open': key, title: 'Edit ' + label, onclick: open }, ...name) : el('div', { class: 'tlib-name' }, ...name),
      el('div', { class: 'hrow' }, ...acts.filter(Boolean)));
  };
  const typeRow = (k, id, t) => {
    const src = typeSource(k, id), what = TLIB_KINDS[k];
    const about = k === 'sensors' ? (SENSOR_QUANTITY_LABEL[t.kind] || t.kind) + ' · ' + gramsOf({ mass: t.mass })
      : (t.mcu ? (t.firmware && t.firmware.chipName !== t.label ? t.firmware.chipName + ' firmware' : 'microcontroller') : t.groundOnly ? 'ground computer' : 'Linux computer') + (t.loopHz && t.mcu ? ' · ' + t.loopHz + ' Hz' : '');
    if (adding) return what === 'board' && t.groundOnly ? null : row(k + ':' + id, t.label, about, src, null, addBtn(what + ':' + id, t.label, what === 'board' && full));
    return row(k + ':' + id, t.label, about, src, () => typeOpen(k, id, t),
      src !== 'builtin' ? UI.button({ class: 'btn sm', 'data-tlib-dup': id, title: 'A copy of it, to change apart', onclick: () => typeEdit(k, t, true) }, 'Duplicate') : null,
      src === 'design' ? UI.button({ class: 'btn sm', 'data-tlib-keep': id, title: 'Keep it in your library, for other designs', onclick: () => { typeLibrarySave(k, t); typeLibraryRender(); } }, 'Save to library') : null,
      src === 'library' ? UI.button({ class: 'btn sm danger', 'data-tlib-del': id, 'aria-label': 'Remove ' + t.label + ' from the library',
        title: typeUsed(k, id) ? 'This design keeps its copy' : 'Remove from the library', onclick: () => { typeLibraryRemove(k, id, typeUsed(k, id)); typeLibraryApplied(); typeLibraryRender(); } }, 'Remove') : null);
  };
  const types = k => Object.entries(TYPES[k]).sort(([a], [b]) => (typeSource(k, a) === 'builtin') - (typeSource(k, b) === 'builtin')).map(([id, t]) => typeRow(k, id, t)).filter(Boolean);
  const rows = { jobs: () => jobLibraryRows(row, adding, again), boards: () => types('boards'), sensors: () => [...(adding && boardOf('core') && ESP_PROFILES[boardOf('core').kind] ? [row('sensor:10dof', '10DOF module', 'MPU6050, BMP180 and HMC5883L on one board: motion, pressure, heading', '', null, addBtn('sensor:10dof', '10DOF module'))] : []), ...types('sensors')],
    power: () => Object.entries(POWER_KINDS).map(([k, P]) => row('power:' + k, P.label, k === 'battery' ? 'on the airframe' : 'stays off the drone', '', null, addBtn('power:' + k, P.label))),
    parts: () => [row('part', 'Electronic part', 'a converter, a cable, a camera board…', '', null, addBtn('part', 'Electronic part'))],
    setups: () => setups().map(s => row('setup:' + s.id, s.label, s.about, setupShipped(s.id) ? 'builtin' : 'library', () => { TLIB.setup = { ...s }; typeLibraryRender(); }, UI.button({ class: 'btn sm danger', 'aria-label': 'Remove ' + s.label, text: 'Remove', onclick: () => { const e = setupRemove(s.id); archPanel(); again(e); } }))) };
  const tabs = tlibTabs(), secs = tabs.map(t => el('section', { class: 'tlib-sec', 'data-tab': t }, el('h3', { text: TLIB_TABS[t] }), ...rows[t]()));
  const find = UI.input({ type: 'search', id: 'tlibFind', placeholder: 'Find in all of them', 'aria-label': 'Find', value: TLIB.q, autocomplete: 'off', spellcheck: 'false' });
  const none = el('p', { class: 'hint', id: 'tlibNone', hidden: true, text: 'Nothing by that name.' });
  const seg = el('div', { class: 'seg', role: 'group', 'aria-label': 'Kind', id: 'tlibTabs' }, ...tabs.map(t => UI.button({ 'data-tlib-tab': t, 'data-focus-key': 'tlib-tab-' + t, text: TLIB_TABS[t], onclick: () => { TLIB.tab = t; TLIB.q = ''; TLIB.said = ''; typeLibraryRender(); $('#typeLibDlg').scrollTop = 0; } })));
  const filter = () => {
    const q = TLIB.q = find.value.trim().toLowerCase(); let any = 0;
    for (const s of secs) {
      let n = 0; for (const r of s.querySelectorAll('.tlib-row')) { const ok = !q || r.dataset.find.includes(q); r.hidden = !ok; n += ok; }
      s.hidden = q ? !n : s.dataset.tab !== TLIB.tab; s.querySelector('h3').hidden = !q; any += s.hidden ? 0 : n;
    }
    for (const b of seg.children) b.setAttribute('aria-pressed', String(!q && b.dataset.tlibTab === TLIB.tab)); none.hidden = !!any;
  };
  find.addEventListener('input', filter);
  // a new one of the kind shown: a job goes into this design, a type into the library
  const make = { jobs: ['+ New job', () => jobEdit({}, id => { $('#typeLibDlg').close(); archOpen({ kind: 'job', id }); })], boards: ['+ New computer', () => typeNew('boards')], sensors: ['+ New sensor', () => typeNew('sensors')] }[TLIB.tab];
  const restore = TLIB.tab === 'setups' && setupsChanged() ? UI.button({ class: 'btn', text: 'Bring LiftLab\'s back', title: 'As they came; yours stay', onclick: () => { const e = setupsRestore(); archPanel(); again(e); } }) : null;
  const view = [el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'typeLibTitle', text: adding ? 'Add to the design' : 'Library' }),
      el('div', { class: 'dialog-actions' }, make && (!adding || TLIB.tab === 'jobs') ? UI.button({ class: 'btn', id: 'tlibNew', onclick: make[1] }, make[0]) : null, restore, UI.button({ class: 'btn', id: 'tlibClose', onclick: () => $('#typeLibDlg').close() }, 'Close'))),
    el('div', { class: 'tlib-find' }, seg, find), TLIB.said ? el('p', { class: 'ui-notice', role: 'status', text: TLIB.said }) : null, none, ...secs].filter(Boolean);
  queueMicrotask(() => { if ($('#typeLibDlg')) { filter(); $('#typeLibDlg .tlib-fresh')?.scrollIntoView({ block: 'center' }); } TLIB.fresh = null; });
  return view;
}
// A setup, to rename and describe. What it gives each computer is arranged in the Architecture and saved from there
function setupEditorView() {
  const s = TLIB.setup, names = a => a.map(t => jobOf(t)?.short || t.replace(JOB_PRE, '')).join(', ') || 'nothing', done = said => { TLIB.setup = null; TLIB.said = said || ''; typeLibraryRender(); archPanel(); };
  const save = () => { const r = setupSave(s); if (r.error) { s.error = r.error; typeLibraryRender(); } else done(''); };
  return [el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'typeLibTitle', text: 'Edit the setup' }), el('div', { class: 'hrow' }, UI.button({ class: 'btn', text: 'Cancel', onclick: () => done('') }), UI.button({ class: 'btn primary', id: 'setupSaveGo', text: 'Save', onclick: save }))),
    s.error ? el('p', { class: 'ui-notice bad', role: 'alert', text: s.error }) : null, jobText('setupName', 'Name', () => s.label, v => { s.label = v; }, { maxlength: 32 }), jobText('setupAbout', 'What it is good for', () => s.about, v => { s.about = v; }, { maxlength: 160 }),
    dfacts(...s.boards.map(b => [BOARD_KINDS[b.kind]?.label || b.kind, names(b.jobs)]), ['The ground', names(s.ground)]),
    el('p', { class: 'hint', text: 'To change who does what: pick this setup in the Architecture, move the jobs, then Setups → Save the changes.' })].filter(Boolean);
}
// A new type from a blank start: a sensor with one output, a model that only adds noise and a driver in code to fill
// in; a board as an ESP32, renamed (its pins and firmware to set).
function typeNew(k) {
  const base = JSON.parse(JSON.stringify(TYPES_SHIPPED[k][k === 'sensors' ? 'dev' : 'esp32']));
  typeEdit(k, base, true); const d = TLIB.draft;
  if (k === 'sensors') {
    Object.assign(d, { label: 'New sensor', tag: 'New', short: 'New', word: 'sensor', summary: '{rate!} Hz · {pos}', probes: [], outputs: { value: { unit: '' } },
      params: { rate: 10, latency: 0, noise: 0.01 }, calibrations: [] });
    d.fields = d.fields.filter(f => ['rate', 'latency', 'noise'].includes(f.path && f.path[0])).map(f => f.path[0] === 'noise' ? { ...f, label: 'Noise', u: '' } : f);
    d.model = 'function model(st, p, params, dt) {\n  return { value: params.noise * p.noise[0] };\n}\n';
    d.drivers = { code1: { label: 'Driver 1', addresses: [0x60], ...driverStarter(d) } };
  } else { delete d.groundOnly; d.label = 'New board'; }
  d.id = typeFreeId(d.label); TLIB.json = JSON.stringify(d, null, 1); typeLibraryRender();
}
const SENSOR_QUANTITY_LABEL = { imu: 'Motion (IMU)', mag: 'Heading (compass)', baro: 'Air pressure', fix: 'Position fix', flow: 'Optical flow', tof: 'Distance', dev: 'Its own outputs' };

/* ───────── the editor ───────── */
// A type, to change: yours (or the design's) as it is; a built-in one as your own copy of it, the built-in staying.
function typeOpen(k, id, t) {
  if (typeSource(k, id) !== 'builtin') { typeEdit(k, t, false); return; }
  typeEdit(k, t, true); const d = TLIB.draft;
  d.label = (t.label + ' (mine)').slice(0, 40); d.id = typeFreeId(d.label); TLIB.base = t.label; TLIB.json = JSON.stringify(d, null, 1); typeLibraryRender();
}
function typeEdit(k, t, copy) {
  const d = JSON.parse(JSON.stringify(t));
  if (copy) { d.label = (t.label + ' copy').slice(0, 40); d.id = typeFreeId(d.label); delete d.groundOnly; }
  TLIB.k = k; TLIB.draft = d; TLIB.isNew = copy; TLIB.base = null; TLIB.json = JSON.stringify(d, null, 1); TLIB.jsonErr = ''; typeLibraryRender();
}
// One change to the draft: the JSON follows it and the form is drawn again (keeping the field being typed in).
function typeSet(fn) { fn(TLIB.draft); TLIB.json = JSON.stringify(TLIB.draft, null, 1); TLIB.jsonErr = ''; TLIB.keepScroll = true; keepFocus(typeLibraryRender); }
// Inputs: a number shown times k (g for kg, mm for m), a text, a list of whole numbers ("2, 4, 12-15").
function tNum(id, label, get, set, k = 1, u = '', step = 'any') {
  const i = UI.input({ type: 'number', id, step, value: String(+((get() ?? 0) * k).toFixed(6)) });
  i.addEventListener('change', () => { const v = Number(i.value); if (i.value.trim() !== '' && Number.isFinite(v)) typeSet(() => set(v / k)); });
  return UI.field({ label: label + (u ? ' (' + u + ')' : '') }, i);
}
function tText(id, label, get, set, max = 40) {
  const i = UI.input({ type: 'text', id, value: get() || '', maxlength: String(max) });
  i.addEventListener('change', () => typeSet(() => set(i.value.trim())));
  return UI.field({ label }, i);
}
const parseInts = s => { const out = []; for (const part of String(s).split(/[\s,]+/).filter(Boolean)) { const m = /^(\d+)(?:-(\d+))?$/.exec(part); if (!m) return null; for (let i = +m[1]; i <= +(m[2] ?? m[1]); i++) out.push(i); } return out; };
function tInts(id, label, get, set) {
  const i = UI.input({ type: 'text', id, value: (get() || []).join(', ') });
  i.addEventListener('change', () => { const v = parseInts(i.value); if (v) typeSet(() => set(v)); else i.setCustomValidity('Numbers, commas and ranges like 12-15'), i.reportValidity(); });
  return UI.field({ label }, i);
}
function tCheck(id, label, get, set) {
  const i = UI.input({ type: 'checkbox', id }); i.checked = !!get();
  i.addEventListener('change', () => typeSet(() => set(i.checked)));
  return el('label', { class: 'check', for: id }, i, label);
}
function typeEditorView() {
  const k = TLIB.k, t = TLIB.draft, what = TLIB_KINDS[k];
  const errs = TLIB.jsonErr ? [TLIB.jsonErr] : typeErrors(what, t).concat(TLIB.isNew && (TYPES.boards[t.id] || TYPES.sensors[t.id]) ? ['id: ' + t.id + ' is taken'] : []);
  const save = UI.button({ class: 'btn primary', id: 'typeSave', disabled: errs.length ? 'disabled' : null, onclick: () => {
    const r = typeLibrarySave(k, t); if (!r.ok) { TLIB.jsonErr = r.errors.join(' '); typeLibraryRender(); return; }
    const c = TLIB.adopt != null && TLIB.isNew && typeof compById === 'function' ? compById(TLIB.adopt) : null;
    if (c) { c.stype = t.id; undoKey = 'stype'; }   // (a part's driver manager made this copy: the part takes it)
    TLIB.fresh = k + ':' + t.id; TLIB.tab = k; TLIB.q = ''; TLIB.draft = null; typeLibraryApplied();   // (no search hiding it)
    if (c) { TLIB.adopt = null; $('#typeLibDlg').close(); return; }
    typeLibraryRender();
  } }, TLIB.isNew ? 'Add to library' : 'Save');
  const body = t.body || (t.body = {}), size = body.size || [0.02, 0.02, 0.005];
  const common = [tText('tlib-label', 'Name', () => t.label, v => { t.label = v; if (TLIB.isNew) t.id = typeFreeId(v || 'type'); })];
  const form = what === 'sensor' ? sensorTypeForm(t, common, size) : boardTypeForm(t, common, size);
  const json = UI.textarea({ class: 'code', id: 'tlib-json', rows: 16, spellcheck: 'false', 'aria-label': 'The definition as JSON' }); json.value = TLIB.json;
  json.addEventListener('change', () => {
    try { const d = JSON.parse(json.value); if (!d || typeof d !== 'object' || Array.isArray(d)) throw new Error('not an object'); if (!TLIB.isNew) d.id = t.id; TLIB.draft = d; TLIB.json = json.value; TLIB.jsonErr = ''; }
    catch (e) { TLIB.json = json.value; TLIB.jsonErr = 'JSON: ' + e.message; }
    TLIB.keepScroll = true; keepFocus(typeLibraryRender);
  });
  return [el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'typeLibTitle', text: TLIB.base ? TLIB.base + ': your own copy' : (TLIB.isNew ? 'New ' : 'Edit ') + what + ' type' }),
      el('div', { class: 'hrow' }, UI.button({ class: 'btn', id: 'typeCancel', onclick: () => { TLIB.draft = null; if (TLIB.adopt != null) { TLIB.adopt = null; $('#typeLibDlg').close(); } else typeLibraryRender(); } }, 'Cancel'), save)),
    errs.length ? el('div', { class: 'dissues', role: 'status' }, ...errs.map(m => el('p', { class: 'dissue ui-notice bad', text: m }))) : null,
    el('p', { class: 'hint', text: 'id ' + t.id + (TLIB.base ? ' · the built-in ' + TLIB.base + ' stays as it is' : TLIB.isNew ? '' : ' · parts using it follow your changes; their own values stay') }),
    ...form,
    UI.details({ title: 'Definition (JSON)', class: 'fold', open: !!TLIB.jsonOpen, onToggle: o => { TLIB.jsonOpen = o; } }, json,
      el('p', { class: 'hint', text: 'Everything about the type, the fields above included. The format is in docs/types.md.' }))].filter(Boolean);
}
function sensorTypeForm(t, common, size) {
  const base = TYPES_SHIPPED.sensors;
  const kind = UI.choice({ label: 'Measures', id: 'tlib-kind', options: SENSOR_QUANTITIES.map(q => [q, SENSOR_QUANTITY_LABEL[q] || q]), value: t.kind,
    onChange: q => typeSet(d => {   // another quantity: its simulation and drivers are that one's
      const b = JSON.parse(JSON.stringify(base[q]));
      for (const key of ['kind', 'bus', 'board', 'axes', 'beam', 'known', 'summary', 'hint', 'posHint', 'params', 'fields', 'drivers', 'presets', 'place', 'calibrations', 'pins', 'probes', 'outputs', 'model']) if (b[key] !== undefined) d[key] = b[key]; else delete d[key];
    }) });
  const rows = (t.fields || []).map(f => {
    const p = f.path && f.path[0], kk = f.k || 1, set = fn => typeSet(d => fn(d.fields.find(x => x.id === f.id)));
    const def = f.check ? tCheck('tlib-def-' + f.id, '', () => t.params[f.id], v => { t.params[f.id] = v; })
      : f.choices ? UI.choice({ label: f.label + ' default', id: 'tlib-def-' + f.id, options: f.choices.map(([v, l]) => [v, l]), value: t.params[f.id] ?? f.choices[0][0], onChange: v => typeSet(d => { d.params[f.id] = isNaN(+v) ? v : +v; }) })
      : (() => { const i = UI.input({ type: 'number', step: 'any', id: 'tlib-def-' + f.id, 'aria-label': f.label + ' default', value: String(+((t.params[p] ?? 0) * kk).toFixed(6)) }); i.addEventListener('change', () => { const v = Number(i.value); if (Number.isFinite(v)) typeSet(d => { d.params[p] = v / kk; }); }); return i; })();
    const lim = key => { if (f.check || f.choices) return el('span'); const i = UI.input({ type: 'number', step: 'any', id: 'tlib-' + key + '-' + f.id, 'aria-label': f.label + ' ' + key, value: String(+(f[key] * kk).toFixed(6)) }); i.addEventListener('change', () => { const v = Number(i.value); if (Number.isFinite(v)) set(x => { x[key] = v / kk; }); }); return i; };
    const label = UI.input({ type: 'text', id: 'tlib-lab-' + f.id, 'aria-label': 'Label of ' + f.id, value: f.label || f.check || '', maxlength: '60' });
    label.addEventListener('change', () => set(x => { if (x.check) x.check = label.value; else x.label = label.value; }));
    const core = UI.input({ type: 'checkbox', id: 'tlib-core-' + f.id, 'aria-label': (f.label || f.check) + ' in view on the card' }); core.checked = !!f.core;
    core.addEventListener('change', () => set(x => { if (core.checked) x.core = true; else delete x.core; }));
    return el('tr', {}, el('td', {}, label), el('td', {}, def), el('td', {}, lim('min')), el('td', {}, lim('max')), el('td', { class: 'u', text: f.u || '' }), el('td', {}, core));
  });
  return [...common,
    tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; t.short = v; }, 8),
    UI.field({ label: 'Measures' }, kind),
    el('div', { class: 'subgrid' }, tNum('tlib-mass', 'Mass', () => t.mass, v => { t.mass = v; }, 1000, 'g'),
      ...[0, 1, 2].map(i => tNum('tlib-size' + i, 'XYZ'[i], () => size[i], v => { t.body.size = size.slice(); t.body.size[i] = v; }, 1000, 'mm'))),
    el('h3', { text: 'Settings' }),
    el('table', { class: 'tlib-table ui-table' }, el('thead', {}, el('tr', {}, ...['Setting', 'Default', 'Min', 'Max', '', 'In view'].map(h => el('th', { text: h })))), el('tbody', {}, ...rows)),
    el('h3', { text: 'Pins' }), sensorPinsTable(t),
    el('h3', { text: 'Model' }), ...sensorModelForm(t),
    ...(DRIVER_KINDS.includes(t.kind) ? [el('h3', { text: 'Drivers' }), ...sensorDriversForm(t)] : []),
    el('h3', { text: 'Calibration' }),
    el('p', { class: 'hint', text: (t.calibrations || []).length ? (t.calibrations || []).map(x => typeof x === 'string' ? (CAL_PROCS[x] ? CAL_PROCS[x].title : x) + ' (built-in)' : x.label + ' (its own)').join(' · ') : 'None.' }),
    el('p', { class: 'hint', text: 'A calibration of its own: standard controls (steps, a live reading, a timed measurement, values) or its own HTML and JavaScript, run sandboxed. Write them in the definition below (docs/types.md); they show in Tuning → Calibration.' })];
}
// A starting model of each quantity: what it senses, and its readings from that with the type's noise.
const MODEL_STARTERS = {
  imu: [['motion'], 'return { gyro: add(p.motion.gyro, scl([p.noise[0], p.noise[1], p.noise[2]], params.gyroNoise * D2R)),\n           accel: add(p.motion.acc, scl([p.noise[3], p.noise[4], p.noise[5]], params.accNoise)) };'],
  mag: [['magnetic'], 'return { mag: add(p.magnetic, scl([p.noise[0], p.noise[1], p.noise[2]], params.noise)) };'],
  baro: [['pressure'], 'return { alt: p.pressure.alt + params.noise * p.noise[0] };'],
  tof: [['ray'], 'if (p.ray < params.minRange || p.ray > params.maxRange) return { range: -1 };\n  return { range: p.ray + params.rangeNoise * p.noise[0] };'],
  flow: [['flow'], 'return { flow: [p.flow.rate[0] + params.noise * p.noise[0], p.flow.rate[1] + params.noise * p.noise[1]], q: p.flow.quality, range: p.flow.range };'],
  fix: [['position'], 'return { p: add(p.position.p, scl([p.noise[0], p.noise[1], p.noise[2]], params.noise)), v: add(p.position.v, scl([p.noise[3], p.noise[4], p.noise[5]], params.velNoise)) };'],
};
// Its model: the built-in one for what it measures, or its own in code (sensor-models.js): what it senses, what it gives
// (a device of its own), the code.
function sensorModelForm(t) {
  const own = typeof t.model === 'string', dev = t.kind === 'dev', out = [];
  if (!dev) out.push(el('div', { class: 'hrow' }, UI.button({ class: 'btn sm', id: 'tlib-model-toggle', text: own ? 'Use the built-in model' : 'Write its own model',
    onclick: () => typeSet(d => { if (own) { delete d.model; delete d.probes; } else { const [pr, body] = MODEL_STARTERS[d.kind]; d.probes = pr.slice(); d.model = 'function model(st, p, params, dt) {\n  ' + body + '\n}\n'; } }) }),
    el('span', { class: 'hint', text: own ? '' : 'the built-in ' + (SENSOR_QUANTITY_LABEL[t.kind] || t.kind).toLowerCase() + ' model' })));
  if (!own) return out;
  const probes = t.probes || [], fields = probes.filter(p => p.startsWith('field:')).map(p => p.slice(6));
  const setProbes = fn => typeSet(d => { d.probes = fn((d.probes || []).slice()); });
  out.push(el('div', { class: 'tlib-probes', role: 'group', 'aria-label': 'What it senses' }, ...PROBE_NAMES.map(n => {
    const i = UI.input({ type: 'checkbox', id: 'tlib-probe-' + n, title: PROBES[n][1] }); i.checked = probes.includes(n);
    i.addEventListener('change', () => setProbes(L => i.checked ? [...L, n] : L.filter(x => x !== n)));
    return el('label', { class: 'check', for: i.id, title: PROBES[n][1] }, i, n);
  })));
  const fl = UI.input({ type: 'text', id: 'tlib-fields', value: fields.join(', '), placeholder: 'humidity, gas', spellcheck: 'false' });
  fl.addEventListener('change', () => setProbes(L => [...L.filter(x => !x.startsWith('field:')), ...fl.value.split(/[,\s]+/).filter(Boolean).map(f => 'field:' + f)]));
  out.push(UI.field({ label: 'Map fields it reads' }, fl));
  if (dev) {
    const outs = Object.entries(t.outputs || {}), setOut = fn => typeSet(d => { const L = Object.entries(d.outputs || {}); fn(L); d.outputs = Object.fromEntries(L); });
    const rows = outs.map(([k, o], i) => {
      const nm = UI.input({ type: 'text', id: 'tlib-out-' + i, value: k, maxlength: '24', 'aria-label': 'Output ' + (i + 1) + ' name' });
      nm.addEventListener('change', () => setOut(L => { L[i][0] = nm.value.trim(); }));
      const un = UI.input({ type: 'text', id: 'tlib-outu-' + i, value: (o && o.unit) || '', maxlength: '12', 'aria-label': k + ' unit' });
      un.addEventListener('change', () => setOut(L => { L[i][1] = { ...L[i][1], unit: un.value.trim() }; }));
      const sz = UI.select({ id: 'tlib-outn-' + i, 'aria-label': k + ' size' });
      for (const n of [1, 2, 3]) { const op = el('option', { value: String(n), text: n === 1 ? 'number' : n + ' numbers' }); if (((o && o.size) || 1) === n) op.selected = true; sz.append(op); }
      sz.addEventListener('change', () => setOut(L => { const n = +sz.value; L[i][1] = { ...L[i][1] }; if (n > 1) L[i][1].size = n; else delete L[i][1].size; }));
      return el('tr', {}, el('td', {}, nm), el('td', {}, un), el('td', {}, sz), el('td', {}, UI.button({ class: 'btn sm', 'aria-label': 'Remove ' + k, text: '×', onclick: () => setOut(L => { L.splice(i, 1); }) })));
    });
    out.push(el('table', { class: 'tlib-table ui-table' }, el('thead', {}, el('tr', {}, ...['Output', 'Unit', '', ''].map(h => el('th', { text: h })))), el('tbody', {}, ...rows)),
      el('div', { class: 'hrow' }, UI.button({ class: 'btn sm', id: 'tlib-out-add', text: '+ Output', onclick: () => setOut(L => { let n = 1; while (L.some(([k]) => k === 'out' + n)) n++; L.push(['out' + n, { unit: '' }]); }) })),
      el('p', { class: 'hint', text: 'On the flight controller, a program reads them as s.dev.<part name>.<output> (null until it has a reading).' }));
  }
  const code = UI.textarea({ class: 'code', id: 'tlib-model', rows: 12, spellcheck: 'false', 'aria-label': 'Its model, in rn' }); code.value = t.model;
  code.addEventListener('change', () => typeSet(d => { d.model = code.value; }));
  const io = 'p: ' + ['t', 'noise[8]', ...probes.filter(p => PROBES[p]).map(p => p), ...(fields.length ? ['field.' + fields.join(', field.')] : [])].join(', ')
    + ' · params: ' + sensorTypeParams(t).join(', ') + ' · returns: ' + typeOutputs(t).map(([k, n]) => n > 1 ? k + '[' + n + ']' : k).join(', ') + ({ imu: ' rad/s, m/s²', baro: ' m', mag: ' µT' }[t.kind] || '');
  out.push(code, el('p', { class: 'hint mono', text: io }), el('p', { class: 'hint', text: 'model(st, p, params, dt) runs at its sample rate. An output that isn\'t a number: no reading that time.' }));
  return out;
}
// A starting driver in code for a device's outputs, and the chip it reads in the simulator: each number two bytes, signed,
// in hundredths, from register 0 up.
function driverStarter(t) {
  const outs = typeOutputs(t), reads = [], enc = []; let at = 0;
  for (const [k, n] of outs) {
    const one = () => { const i = at; at += 2; return i; };
    if (n > 1) { const ix = Array.from({ length: n }, one); reads.push(k + ': [' + ix.map(i => `s16(b[${i}], b[${i + 1}]) / 100`).join(', ') + ']'); ix.forEach((i, j) => enc.push(`v.${k}[${j}]`)); }
    else { const i = one(); reads.push(`${k}: s16(b[${i}], b[${i + 1}]) / 100`); enc.push('v.' + k); }
  }
  const code = `// Reads its outputs from the chip at addr: i2cRead(addr, register, n) gives n bytes (none: it didn't answer),
// i2cWrite(addr, byte, …) sends bytes (1: sent). null: no reading this time.
function driver(st, dt) {
  const b = i2cRead(addr, 0x00, ${at});
  if (b.length === 0) return null;
  return { ${reads.join(', ')} };
}
`;
  const chip = `// The chip as its driver sees it, in the simulator: v is what the model reads now (null before its first reading).
// A read from x.reg gives x.n bytes; a write sends x.bytes. Return the bytes read ([]: it doesn't answer).
function chip(st, v, params, x) {
  if (x.write) return [];
  const b = new Array(${at}).fill(0);
  if (v != null) {
    const w = [${enc.join(', ')}];
    for (let i = 0; i < ${at / 2}; i++) { const k = clamp(Math.round(w[i] * 100), -32768, 32767), u = k < 0 ? k + 65536 : k; b[2 * i] = byteAt(u, 1); b[2 * i + 1] = byteAt(u, 0); }
  }
  return b;
}
`;
  return { code, chip };
}
// A sensor type's drivers: those in code (rn: sensor-drivers.js), each with the chip the simulator gives it; the others by name.
function sensorDriversForm(t) {
  const ds = Object.entries(t.drivers || {}), set = fn => typeSet(d => { d.drivers = d.drivers || {}; fn(d.drivers); });
  const out = ds.map(([id, d]) => {
    if (typeof d.code !== 'string') return el('p', { class: 'hint', text: d.label || id });
    const lab = UI.input({ type: 'text', id: 'tlib-drv-label-' + id, value: d.label || '', maxlength: '40', 'aria-label': 'Driver ' + id + ' name' });
    lab.addEventListener('change', () => set(D => { D[id].label = lab.value.trim() || id; }));
    const ad = UI.input({ type: 'text', id: 'tlib-drv-addr-' + id, value: (d.addresses || []).map(a => '0x' + a.toString(16)).join(', '), 'aria-label': (d.label || id) + ' I²C addresses', spellcheck: 'false' });
    ad.addEventListener('change', () => { const v = ad.value.split(/[\s,]+/).filter(Boolean).map(x => Number(x)); if (v.length && v.every(Number.isInteger)) set(D => { D[id].addresses = v; }); else { ad.setCustomValidity('Addresses like 0x38, 0x39'); ad.reportValidity(); } });
    const area = (key, label) => { const a = UI.textarea({ class: 'code', id: 'tlib-drv-' + key + '-' + id, rows: 10, spellcheck: 'false', 'aria-label': (d.label || id) + ' ' + label }); a.value = d[key] || ''; a.addEventListener('change', () => set(D => { D[id][key] = a.value; })); return a; };
    return el('div', { class: 'tlib-driver' },
      el('div', { class: 'subgrid' }, UI.field({ label: 'Driver' }, lab), UI.field({ label: 'I²C addresses' }, ad),
        UI.button({ class: 'btn sm', 'aria-label': 'Remove ' + (d.label || id), text: '×', onclick: () => set(D => { delete D[id]; }) })),
      UI.details({ title: 'Code: driver(st, dt)', class: 'fold', open: !!TLIB['drvOpen' + id], onToggle: o => { TLIB['drvOpen' + id] = o; } }, area('code', 'driver code'),
        el('p', { class: 'hint mono', text: 'i2cRead(addr, reg, n) · i2cWrite(addr, byte, …) · u16 s16 u24 s24 bits byteAt · params: ' + sensorTypeParams(t).join(', ') + ' · returns: ' + typeOutputs(t).map(([k, n]) => n > 1 ? k + '[' + n + ']' : k).join(', ') + ({ imu: ' rad/s, m/s²', baro: ' m', mag: ' µT' }[t.kind] || '') + ' or null' })),
      UI.details({ title: 'Simulated chip: chip(st, v, params, x)', class: 'fold', open: !!TLIB['chipOpen' + id], onToggle: o => { TLIB['chipOpen' + id] = o; } }, area('chip', 'simulated chip'),
        el('p', { class: 'hint mono', text: 'v: the model\'s reading or null · x: write, reg, n, bytes, t · returns the bytes read' })));
  });
  out.push(el('div', { class: 'hrow' }, UI.button({ class: 'btn sm', id: 'tlib-drv-add', text: '+ Driver in code', onclick: () => set(D => {
    let n = 1; while (D['code' + n]) n++;
    D['code' + n] = { label: 'Driver ' + n, addresses: [0x60], ...driverStarter(t) };
  }) })), el('p', { class: 'hint', text: 'Sent with the flight program; reads the chip on the flight controller\'s I²C bus, and in the simulator its chip below.' }));
  return out;
}
// A sensor's pins: name, what it does, needed or not. Bus and supply pins follow the board's; an input, output or
// analog pin is wired to a GPIO of its own on the part's card (hardware.js hardwarePinClaims).
function sensorPinsTable(t) {
  const pins = t.pins || [], set = fn => typeSet(d => { d.pins = d.pins || []; fn(d.pins); });
  const rows = pins.map((P, i) => {
    const name = UI.input({ type: 'text', id: 'tlib-pin-' + i, 'aria-label': 'Pin ' + (i + 1) + ' name', value: P.name || '', maxlength: '12' });
    name.addEventListener('change', () => set(ps => { ps[i].name = name.value.trim(); }));
    const role = UI.select({ id: 'tlib-pinrole-' + i, 'aria-label': (P.name || 'Pin') + ' role' });
    for (const [v, l] of Object.entries(PIN_ROLES)) { const o = el('option', { value: v, text: l }); if (P.role === v) o.selected = true; role.append(o); }
    role.addEventListener('change', () => set(ps => { ps[i].role = role.value; if (!PIN_OWN.includes(role.value)) delete ps[i].optional; }));
    const opt = UI.input({ type: 'checkbox', id: 'tlib-pinopt-' + i, 'aria-label': (P.name || 'Pin') + ' optional' }); opt.checked = !!P.optional; opt.disabled = !PIN_OWN.includes(P.role);
    opt.addEventListener('change', () => set(ps => { if (opt.checked) ps[i].optional = true; else delete ps[i].optional; }));
    const rm = UI.button({ class: 'btn sm', 'aria-label': 'Remove ' + (P.name || 'pin'), text: '×', onclick: () => set(ps => { ps.splice(i, 1); }) });
    return el('tr', {}, el('td', {}, name), el('td', {}, role), el('td', {}, opt), el('td', {}, rm));
  });
  const add = UI.button({ class: 'btn sm', id: 'tlib-pin-add', text: '+ Pin', onclick: () => set(ps => { let n = 1; while (ps.some(x => x.name === 'IO' + n)) n++; ps.push({ name: 'IO' + n, role: 'in', optional: true }); }) });
  return el('div', {}, el('table', { class: 'tlib-table ui-table' }, el('thead', {}, el('tr', {}, ...['Pin', 'Does', 'Optional', ''].map(h => el('th', { text: h })))), el('tbody', {}, ...rows)),
    el('div', { class: 'hrow' }, add), el('p', { class: 'hint', text: 'Bus and supply pins follow the board. An input, output or analog pin is wired to a GPIO on the part\'s card.' }));
}
function boardTypeForm(t, common, size) {
  const out = [...common, tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 120),
    el('div', { class: 'subgrid' }, tNum('tlib-loop', 'Loop rate', () => t.loopHz || 1000, v => { t.loopHz = Math.round(v); }, 1, 'Hz', '1'), tNum('tlib-watts', 'Draw', () => t.watts ?? 0, v => { t.watts = v; }, 1, 'W'),
      t.mcu ? null : tNum('tlib-depth', 'Depth of a picture', () => t.depthTime ?? 0, v => { if (v > 0) t.depthTime = v; else delete t.depthTime; }, 1, 's, 0: too slow')),
    el('div', { class: 'subgrid' }, tNum('tlib-bmass', 'Mass', () => (t.body || {}).mass ?? 0.01, v => { t.body.mass = v; }, 1000, 'g'),
      ...[0, 1, 2].map(i => tNum('tlib-bsize' + i, 'XYZ'[i], () => size[i], v => { t.body.size = size.slice(); t.body.size[i] = v; }, 1000, 'mm')))];
  const color = UI.input({ type: 'color', id: 'tlib-color', value: (t.body || {}).color || '#22303f' });
  color.addEventListener('change', () => typeSet(d => { d.body.color = color.value; }));
  out.push(UI.field({ label: 'Colour' }, color));
  if (t.firmware && t.pins) {
    const p = t.pins;
    out.push(el('h3', { text: 'Pins' }), el('p', { class: 'hint', text: 'Runs the ' + (t.firmware.chipName || t.firmware.chip) + ' firmware.' }),
      tInts('tlib-out', 'Outputs (GPIO)', () => p.out, v => { p.out = v; }),
      tInts('tlib-inonly', 'Inputs only', () => p.inOnly, v => { p.inOnly = v; }),
      tInts('tlib-motors', 'Motor outputs, in order', () => p.motors, v => { p.motors = v; }),
      tInts('tlib-servos', 'Servo outputs, in order', () => p.servos, v => { p.servos = v; }),
      tInts('tlib-adc', 'Analog inputs (ADC)', () => p.adc, v => { p.adc = v; }),
      el('div', { class: 'subgrid' }, tNum('tlib-sda', 'I²C SDA', () => p.i2c[0], v => { p.i2c = [Math.round(v), p.i2c[1]]; }, 1, '', '1'), tNum('tlib-scl', 'I²C SCL', () => p.i2c[1], v => { p.i2c = [p.i2c[0], Math.round(v)]; }, 1, '', '1')));
  } else if (t.linux) {
    const L = t.linux;
    out.push(el('h3', { text: 'Pins and ports' }), tInts('tlib-gpio', 'GPIO', () => L.gpio, v => { L.gpio = v; }),
      tCheck('tlib-csi', 'Camera connector (CSI)', () => L.camera === 'csi', v => { if (v) L.camera = 'csi'; else delete L.camera; }),
      tCheck('tlib-bt', 'Bluetooth', () => L.bluetooth, v => { L.bluetooth = v; }));
  }
  return out;
}
