'use strict';
// The library (Computers → Library): the kinds of things a design is made of, to change and to make: jobs (job-ui.js), computers,
// sensors, motors, latches, wheels, power sources, radios, what parts are made of, and the setups they are arranged in. A type has its name, weight and size, its settings' defaults
// and ranges and which stay in view on its card, its pins, its behaviour in code, its drivers. The whole definition (docs/types.md)
// is there too, as JSON. The user's types are kept in this browser (types.js) and travel inside each design that uses them.
// The same window puts one in the design: Architecture's + Add (architecture-ui.js) opens it for that, and only that does.
const TLIB = { k: null, draft: null, isNew: false, start: null, from: null, json: '', due: false, press: false, tabbed: false, q: '', fresh: null, add: false, tab: 'jobs', said: '', setup: null };
const TLIB_TABS = { jobs: 'Jobs', boards: 'Computers', sensors: 'Sensors', motors: 'Motors', latches: 'Latches', wheels: 'Wheels', power: 'Power', radios: 'Radios', materials: 'Materials', parts: 'Other', setups: 'Setups' };
const TLIB_KINDS = { boards: 'board', sensors: 'sensor', motors: 'motor', latches: 'latch', wheels: 'wheel', power: 'power', radios: 'radio', materials: 'material' };
// What a new one of each is called, and starts as
const TLIB_NEW = { boards: ['computer', 'New board', 'esp32'], sensors: ['sensor', 'New sensor', 'dev'], motors: ['motor', 'New motor', 'servo'], latches: ['latch', 'New latch', 'hook'], wheels: ['wheel', 'New wheel', 'tyre'], power: ['power source', 'New power source', 'lipo'], radios: ['radio', 'New radio', 'serial'], materials: ['material', 'New material', 'pla'] };
// add: to put one in the design; tab: of which kind (TLIB_TABS)
function typeLibraryOpen({ add = false, tab = null } = {}) {
  let d = $('#typeLibDlg');
  if (!d) {
    d = el('dialog', { id: 'typeLibDlg', class: 'ask ui-dialog parts-dialog type-lib', 'aria-labelledby': 'typeLibTitle' }); document.body.append(d);
    d.addEventListener('close', () => { TLIB.from = null; });
    d.addEventListener('pointerdown', () => { TLIB.press = true; TLIB.tabbed = false; }, true); d.addEventListener('keydown', e => { TLIB.tabbed = e.key === 'Tab'; }, true);
    for (const e of ['pointerup', 'pointercancel']) window.addEventListener(e, () => { if (TLIB.press) setTimeout(() => { TLIB.press = false; typeRedrawNow(); }); }, true);
  }
  Object.assign(TLIB, { draft: null, from: null, q: '', add, said: '', setup: null }); if (tab) TLIB.tab = tab; if (!tlibTabs().includes(TLIB.tab)) TLIB.tab = 'jobs';
  typeLibraryRender(); if (!d.open) d.showModal();
  d.querySelector('#tlibFind')?.focus();
}
const tlibTabs = () => ['jobs', ...Object.keys(TLIB_KINDS).filter(k => !(TLIB.add && k === 'materials')), TLIB.add ? 'parts' : 'setups'];   // (a material isn't a part: a part's card picks its own)
function typeLibraryRender() {
  const d = $('#typeLibDlg'); if (!d) return; TLIB.due = false;
  const top = d.scrollTop; d.replaceChildren(...(TLIB.draft ? typeEditorView() : TLIB.setup ? setupEditorView() : typeListView())); d.scrollTop = TLIB.draft && TLIB.keepScroll ? top : 0; TLIB.keepScroll = false;
}
// After a type changes: everything drawn from the types is drawn again.
function typeLibraryApplied() { if (typeof structural === 'function') structural(); if (typeof renderFrameShape === 'function') renderFrameShape(); if (typeof renderComputers === 'function') renderComputers(true); }
const typeUsed = (k, id) => !!(typesUsedBy(computers(), cfg.comps, cfg.battery, cfg.frame) || {})[k]?.[id];
const typeTaken = id => TYPE_TABLES.some(([, k]) => TYPES[k][id]);
const typeFreeId = label => { const base = (label.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^[^a-z]+|-+$/g, '') || 'type').slice(0, 28); let id = base, n = 2; while (typeTaken(id)) id = base + '-' + n++; return id; };

/* ───────── the list ───────── */
// One kind at a time; Find looks through all of them. Each row its name and what it is; in the library a click opens it, to put one
// in the design each has Add.
function typeListView() {
  const sourceText = { builtin: 'LiftLab', library: 'Yours', design: 'This design' }, full = computers().boards.length >= BOARD_MAX, adding = TLIB.add;
  const again = said => { TLIB.said = typeof said === 'string' ? said : ''; if ($('#typeLibDlg')?.open) typeLibraryRender(); };
  // (off: why it can't)
  const addBtn = (v, label, off) => UI.button({ class: 'btn sm primary', 'data-tlib-add': v.split(':')[1] || v, disabled: off ? 'disabled' : null, title: off || 'Put one in this design',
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
    const about = !['boards', 'sensors'].includes(k) ? typeAbout(k, t) : k === 'sensors' ? (SENSOR_QUANTITY_LABEL[t.kind] || t.kind) + ' · ' + gramsOf({ mass: t.mass })
      : (t.mcu ? (t.firmware && t.firmware.chipName !== t.label ? t.firmware.chipName + ' firmware' : 'microcontroller') : t.groundOnly ? 'ground computer' : 'Linux computer') + (t.loopHz && t.mcu ? ' · ' + t.loopHz + ' Hz' : '');
    // (a converter comes with what it feeds, a plain gauge or a divider with the battery)
    if (adding) return what === 'board' && t.groundOnly || t.kind === 'converter' || t.kind === 'monitor' && !(t.bus === 'i2c' && monitorHost()) ? null : row(k + ':' + id, t.label, about, src, null,
      addBtn(what + ':' + id, t.label, what === 'board' && full ? 'A design has at most ' + BOARD_MAX + ' boards' : what === 'radio' && linksOn(computers()).some(l => l.kind === id) ? 'It is on already' : ''));
    return row(k + ':' + id, t.label, about, src, () => typeOpen(k, id, t),
      src !== 'builtin' ? UI.button({ class: 'btn sm', 'data-tlib-dup': id, title: 'A copy of it, to change apart', onclick: () => typeEdit(k, t, true) }, 'Duplicate') : null,
      src === 'design' ? UI.button({ class: 'btn sm', 'data-tlib-keep': id, title: 'Keep it in your library, for other designs', onclick: () => { typeLibrarySave(k, t); typeLibraryRender(); } }, 'Save to library') : null,
      src === 'library' ? UI.button({ class: 'btn sm danger', 'data-tlib-del': id, 'aria-label': 'Remove ' + t.label + ' from the library',
        title: typeUsed(k, id) ? 'This design keeps its copy' : 'Remove from the library', onclick: () => { typeLibraryRemove(k, id, typeUsed(k, id)); typeLibraryApplied(); typeLibraryRender(); } }, 'Remove') : null);
  };
  const types = k => Object.entries(TYPES[k]).sort(([a], [b]) => (typeSource(k, a) === 'builtin') - (typeSource(k, b) === 'builtin')).map(([id, t]) => typeRow(k, id, t)).filter(Boolean);
  const rows = { jobs: () => jobLibraryRows(row, adding, again), boards: () => types('boards'), sensors: () => [...(adding && boardOf('core') && ESP_PROFILES[boardOf('core').kind] ? [row('sensor:10dof', '10DOF module', 'MPU6050, BMP180 and HMC5883L on one board: motion, pressure, heading', '', null, addBtn('sensor:10dof', '10DOF module'))] : []), ...types('sensors')],
    motors: () => types('motors'), latches: () => types('latches'), wheels: () => types('wheels'), power: () => types('power'), radios: () => types('radios'), materials: () => types('materials'),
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
  const make = { jobs: ['+ New job', () => jobEdit({}, id => { $('#typeLibDlg').close(); archOpen({ kind: 'job', id }); })], ...Object.fromEntries(Object.entries(TLIB_NEW).map(([k, [word]]) => [k, ['+ New ' + word, () => typeNew(k)]])) }[TLIB.tab];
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
// in; a board as an ESP32, renamed (its pins and firmware to set); any other as another it is like.
function typeNew(k) {
  const [, name, as] = TLIB_NEW[k]; typeEdit(k, TYPES_SHIPPED[k][as], true); const d = TLIB.draft; d.label = name;
  if (k !== 'sensors' && k !== 'boards') TLIB.start = as;
  if (k === 'sensors') {
    Object.assign(d, { tag: 'New', short: 'New', word: 'sensor', summary: '{rate!} Hz · {pos}', probes: [], outputs: { value: { unit: '' } },
      params: { rate: 10, latency: 0, noise: 0.01 }, calibrations: [] });
    d.fields = d.fields.filter(f => ['rate', 'latency', 'noise'].includes(f.path && f.path[0])).map(f => f.path[0] === 'noise' ? { ...f, label: 'Noise', u: '' } : f);
    d.model = 'function model(st, p, params, dt) {\n  return { value: params.noise * randn() };\n}\n';
    d.drivers = { code1: { label: 'Driver 1', addresses: [0x60], ...driverStarter(d) } };
  }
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
// From a part's own settings: its type, to edit; a built-in one as a copy that the part then uses (use(t): it takes it)
function typeEditFrom(k, id, use) { typeLibraryOpen({ tab: k }); typeOpen(k, id, TYPES[k][id]); TLIB.from = use; }
const typeEditBtn = (k, id, use, btnId) => UI.button({ class: 'btn sm type-edit', id: btnId, text: 'Edit its type…', title: typeSource(k, id) === 'builtin' ? 'Its behaviour in code, its settings and models: your own copy, which this one then uses' : 'Its behaviour in code, its settings and models', onclick: () => typeEditFrom(k, id, use) });
function typeEdit(k, t, copy) {
  const d = JSON.parse(JSON.stringify(t));
  if (copy) { d.label = (t.label + ' copy').slice(0, 40); d.id = typeFreeId(d.label); delete d.groundOnly; }
  TLIB.k = k; TLIB.draft = d; TLIB.isNew = copy; TLIB.base = TLIB.start = null; TLIB.json = JSON.stringify(d, null, 1); TLIB.jsonErr = ''; typeLibraryRender();
}
// One change to the draft: the JSON follows it and the form is drawn again.
function typeSet(fn) { fn(TLIB.draft); TLIB.json = JSON.stringify(TLIB.draft, null, 1); TLIB.jsonErr = ''; typeRedraw(); }
// Drawn again once the press or the Tab that ended the typing is over, so what it went to is still there: a button gets its click,
// a field its focus. Everything stays scrolled as it was.
function typeRedraw() { TLIB.due = true; if (!TLIB.press) setTimeout(typeRedrawNow); }
function typeRedrawNow() {
  const d = $('#typeLibDlg'); if (!TLIB.due || TLIB.press || !d) return;
  const at = () => [...d.querySelectorAll('.tlib-wide,textarea')], was = at().map(n => [n.id, n.scrollLeft, n.scrollTop, n.style.height]); TLIB.keepScroll = true; keepFocus(typeLibraryRender);
  at().forEach((n, i) => { const w = n.id ? was.find(w => w[0] === n.id) : was[i]; if (w) { n.style.height = w[3]; n.scrollLeft = w[1]; n.scrollTop = w[2]; } });
  const a = document.activeElement; if (TLIB.tabbed && a.matches('input') && d.contains(a)) a.select(); TLIB.tabbed = false;   // (Tab selects what a field has)
}
// What is wrong with the draft (or the one given), said under the title, where it stays in view; there is no saving until it is right.
const typeWrong = t => typeErrors(TLIB_KINDS[TLIB.k], { ...t }).concat(TLIB.isNew && typeTaken(t.id) ? ['id: ' + t.id + ' is taken'] : []);
function typeSay(errs, box = $('#typeIssues'), save = $('#typeSave')) {
  box.replaceChildren(...errs.map(m => el('p', { class: 'dissue ui-notice bad', text: m }))); box.hidden = !errs.length; save.disabled = !!errs.length;
}
// While a box is typed in: check() a moment after the last key. The form isn't drawn again, so the cursor and Undo stay.
function typeTyped(a, check) { a.addEventListener('input', () => { clearTimeout(TLIB.typing); TLIB.typing = setTimeout(() => { if (a.isConnected) typeSay(check()); }, 300); }); }
// A box of code; keep() puts it in the draft
function typeCode(a, keep) {
  a.addEventListener('change', () => typeSet(keep));
  typeTyped(a, () => { keep(); TLIB.json = JSON.stringify(TLIB.draft, null, 1); TLIB.jsonErr = ''; $('#tlib-json').value = TLIB.json; return typeWrong(TLIB.draft); });
  return a;
}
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
  const issues = el('div', { class: 'dissues', id: 'typeIssues', role: 'status' }), save = UI.button({ class: 'btn primary', id: 'typeSave', onclick: () => {
    if (TLIB.jsonErr) return;   // (pressed straight from a JSON box that doesn't read: the form drawn next says so)
    const r = typeLibrarySave(k, t); if (!r.ok) { TLIB.jsonErr = r.errors.join(' '); typeLibraryRender(); return; }
    const from = TLIB.from; if (from && TLIB.isNew) from(t);   // (a part's own settings made this copy: the part takes it)
    TLIB.fresh = k + ':' + t.id; TLIB.tab = k; TLIB.q = ''; TLIB.draft = null; typeLibraryApplied();   // (no search hiding it)
    if (from) $('#typeLibDlg').close(); else typeLibraryRender();
  } }, TLIB.isNew ? 'Add to library' : 'Save');
  if (!['radio', 'material'].includes(what) && !['monitor', 'converter'].includes(t.kind)) t.body ||= {}; const size = (t.body || {}).size || [0.02, 0.02, 0.005];   // (those have none)
  const common = [tText('tlib-label', 'Name', () => t.label, v => { t.label = v; if (TLIB.isNew) t.id = typeFreeId(v || 'type'); })];
  const form = { sensor: sensorTypeForm, board: boardTypeForm, motor: motorTypeForm, latch: latchTypeForm, wheel: wheelTypeForm, power: powerTypeForm, radio: radioTypeForm, material: materialTypeForm }[what](t, common, size);
  const json = UI.textarea({ class: 'code', id: 'tlib-json', rows: 16, spellcheck: 'false', 'aria-label': 'The definition as JSON' }); json.value = TLIB.json;
  const read = () => { const d = JSON.parse(json.value); if (!d || typeof d !== 'object' || Array.isArray(d)) throw new Error('not an object'); if (!TLIB.isNew) d.id = t.id; return d; };
  json.addEventListener('change', () => {
    // (into the same draft: a button pressed straight from here, Save among them, works on it before the form is drawn again)
    try { const d = read(); for (const key of Object.keys(t)) delete t[key]; Object.assign(t, d); TLIB.json = json.value; TLIB.jsonErr = ''; } catch (e) { TLIB.json = json.value; TLIB.jsonErr = 'JSON: ' + e.message; }
    typeRedraw();
  });
  typeTyped(json, () => { try { return typeWrong(read()); } catch (e) { return ['JSON: ' + e.message]; } });
  typeSay(TLIB.jsonErr ? [TLIB.jsonErr] : typeWrong(t), issues, save);
  return [el('div', { class: 'tlib-head' }, el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'typeLibTitle', text: TLIB.base ? TLIB.base + ': your own copy' : (TLIB.isNew ? 'New ' : 'Edit ') + (t.kind === 'monitor' ? 'power monitor' : t.kind === 'converter' ? 'converter' : TLIB_NEW[k][0]) + ' type' }),
      el('div', { class: 'hrow' }, UI.button({ class: 'btn', id: 'typeCancel', onclick: () => { TLIB.draft = null; if (TLIB.from) $('#typeLibDlg').close(); else typeLibraryRender(); } }, 'Cancel'), save)), issues),
    el('p', { class: 'hint', text: 'id ' + t.id + (TLIB.base ? ' · the built-in ' + TLIB.base + ' stays as it is' : TLIB.isNew ? '' : ' · parts using it follow your changes; their own values stay') }),
    ...form.filter(Boolean),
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
  return [...common,
    tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; t.short = v; }, 8),
    UI.field({ label: 'Measures' }, kind),
    el('div', { class: 'subgrid' }, tNum('tlib-mass', 'Mass', () => t.mass, v => { t.mass = v; }, 1000, 'g'),
      ...[0, 1, 2].map(i => tNum('tlib-size' + i, 'XYZ'[i], () => size[i], v => { t.body.size = size.slice(); t.body.size[i] = v; }, 1000, 'mm'))),
    el('h3', { text: 'Settings' }),
    ...typeSettings(t),
    el('h3', { text: 'Pins' }), sensorPinsTable(t),
    el('h3', { text: 'Model' }), ...sensorModelForm(t), sensorFilterForm(t),
    ...(DRIVER_KINDS.includes(t.kind) ? [el('h3', { text: 'Drivers' }), ...sensorDriversForm(t)] : []),
    el('h3', { text: 'Calibration' }),
    el('p', { class: 'hint', text: (t.calibrations || []).length ? (t.calibrations || []).map(x => typeof x === 'string' ? (CAL_PROCS[x] ? CAL_PROCS[x].title : x) + ' (built-in)' : x.label + ' (its own)').join(' · ') : 'None.' }),
    el('p', { class: 'hint', text: 'A calibration of its own: standard controls (steps, a live reading, a timed measurement, values) or its own HTML and JavaScript, run sandboxed. Write them in the definition below (docs/types.md); they show in Tuning → Calibration.' })];
}
// Its model, in code (sensor-models.js): LiftLab's for what it measures, or its own, which starts as a copy of that: what it
// senses, what it gives (a device of its own), the code.
function sensorModelForm(t) {
  const own = typeof t.model === 'string', dev = t.kind === 'dev', out = [];
  if (!dev) out.push(el('div', { class: 'hrow' }, UI.button({ class: 'btn sm', id: 'tlib-model-toggle', text: own ? 'Use LiftLab\'s model' : 'Change the model',
    onclick: () => typeSet(d => { if (own) { delete d.model; delete d.probes; } else { const s = simType(d); d.probes = s.probes.slice(); d.model = s.model; d.params = s.params; } }) }),
    el('span', { class: 'hint', text: own ? '' : 'LiftLab\'s, for ' + (SENSOR_QUANTITY_LABEL[t.kind] || t.kind).toLowerCase() })));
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
  typeCode(code, () => { t.model = code.value; });
  const io = 'randn() · p: ' + ['t', 'effects', ...probes.filter(p => PROBES[p]).map(p => p), ...(fields.length ? ['field.' + fields.join(', field.')] : [])].join(', ')
    + ' · params: ' + sensorTypeParams(t).join(', ') + ' · returns: ' + typeOutputs(t).map(([k, n]) => n > 1 ? k + '[' + n + ']' : k).join(', ') + ({ imu: ' rad/s, m/s²', baro: ' m', mag: ' (Earth = 1)' }[t.kind] || '');
  out.push(code, el('p', { class: 'hint mono', text: io }), el('p', { class: 'hint', text: 'model(st, p, params, dt) runs at its sample rate. null, or an output that isn\'t a number: no reading that time.' }));
  return out;
}
// A starting driver in code for a device's or a power monitor's outputs, and the chip it reads in the simulator: each number two bytes, signed,
// in hundredths, from register 0 up.
function driverStarter(t) {
  const outs = codeOutputs(t), reads = [], enc = []; let at = 0;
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
// A sensor's or a power monitor's drivers: those in code (rn: sensor-drivers.js), each with the chip the simulator gives it; the others by name.
function sensorDriversForm(t) {
  const ds = Object.entries(t.drivers || {}), set = fn => typeSet(d => { d.drivers = d.drivers || {}; fn(d.drivers); }), numbered = ([k, n]) => n > 1 ? k + '[' + n + ']' : k;
  const out = ds.map(([id, d]) => {
    if (typeof d.code !== 'string') return el('p', { class: 'hint', text: d.label || id });
    const lab = UI.input({ type: 'text', id: 'tlib-drv-label-' + id, value: d.label || '', maxlength: '40', 'aria-label': 'Driver ' + id + ' name' });
    lab.addEventListener('change', () => set(D => { D[id].label = lab.value.trim() || id; }));
    const ad = UI.input({ type: 'text', id: 'tlib-drv-addr-' + id, value: addressText(d.addresses), 'aria-label': (d.label || id) + ' I²C addresses', spellcheck: 'false' });
    ad.addEventListener('change', () => { const v = addressParse(ad.value); if (v) set(D => { D[id].addresses = v; }); else { ad.setCustomValidity('Addresses like 0x38, 0x40–0x43'); ad.reportValidity(); } });
    const area = (key, label) => { const a = UI.textarea({ class: 'code', id: 'tlib-drv-' + key + '-' + id, rows: 10, spellcheck: 'false', 'aria-label': (d.label || id) + ' ' + label }); a.value = d[key] || ''; return typeCode(a, () => { d[key] = a.value; }); };
    return el('div', { class: 'tlib-driver' },
      el('div', { class: 'subgrid' }, UI.field({ label: 'Driver' }, lab), UI.field({ label: 'I²C addresses' }, ad),
        t.kind === 'monitor' ? tNum('tlib-drv-rate-' + id, 'Runs', () => d.rate ?? t.params.rate, v => { d.rate = v; }, 1, 'times a second') : null,
        UI.button({ class: 'btn sm', 'aria-label': 'Remove ' + (d.label || id), text: '×', onclick: () => set(D => { delete D[id]; }) })),
      UI.details({ title: 'Code: driver(st, dt)', class: 'fold', open: !!TLIB['drvOpen' + id], onToggle: o => { TLIB['drvOpen' + id] = o; } }, area('code', 'driver code'),
        el('p', { class: 'hint mono', text: 'i2cRead(addr, reg, n) · i2cWrite(addr, byte, …) · u16 s16 u24 s24 bits byteAt · params: ' + codeSets(t).map(numbered).join(', ') + ' · returns: ' + codeOutputs(t).map(numbered).join(', ') + ({ imu: ' rad/s, m/s²', baro: ' m', mag: ' µT' }[t.kind] || '') + ' or null' })),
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
    out.push(el('h3', { text: 'Pins' }), el('p', { class: 'hint', text: boardRuns(t.firmware) }),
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
  if (t.headers || t.firmware || t.linux) out.push(el('h3', { text: 'Header pins' }), ...boardHeadersForm(t));
  return out;
}
