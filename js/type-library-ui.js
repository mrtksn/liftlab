'use strict';
// The device library (Computers → + Add → Device library…): every board and sensor type, the built-ins and the user's.
// Duplicate one to make your own: its name, weight and size, its settings' defaults and ranges and which stay in view on
// its card, a board's pins. The whole definition (docs/types.md) is there too, as JSON. The user's types are kept in this
// browser (types.js) and travel inside each design that uses them.
const TLIB = { k: null, draft: null, isNew: false, json: '' };
const TLIB_KINDS = { boards: 'board', sensors: 'sensor' };
function typeLibraryOpen() {
  let d = $('#typeLibDlg');
  if (!d) { d = el('dialog', { id: 'typeLibDlg', class: 'ask parts-dialog type-lib', 'aria-labelledby': 'typeLibTitle' }); document.body.append(d); }
  TLIB.draft = null; typeLibraryRender(); if (!d.open) d.showModal();
}
function typeLibraryRender() {
  const d = $('#typeLibDlg'); if (!d) return;
  const top = d.scrollTop; d.replaceChildren(...(TLIB.draft ? typeEditorView() : typeListView())); d.scrollTop = TLIB.draft && TLIB.keepScroll ? top : 0; TLIB.keepScroll = false;
}
// After a type changes: everything drawn from the types is drawn again.
function typeLibraryApplied() { if (typeof structural === 'function') structural(); if (typeof renderComputers === 'function') renderComputers(true); }
const typeUsed = (k, id) => k === 'boards' ? [...computers().boards, computers().ground].some(b => b && b.kind === id) : cfg.comps.some(c => c.type === 'sensor' && (c.stype || c.kind) === id);
const typeFreeId = label => { const base = (label.toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^[^a-z]+|-+$/g, '') || 'type').slice(0, 28); let id = base, n = 2; while (TYPES.boards[id] || TYPES.sensors[id]) id = base + '-' + n++; return id; };

/* ───────── the list ───────── */
function typeListView() {
  const sourceText = { builtin: 'Built-in', library: 'Yours', design: 'This design' };
  const row = (k, id, t) => {
    const src = typeSource(k, id), what = TLIB_KINDS[k];
    const about = k === 'sensors' ? (SENSOR_QUANTITY_LABEL[t.kind] || t.kind) + ' · ' + gramsOf({ mass: t.mass })
      : (t.mcu ? (t.firmware && t.firmware.chipName !== t.label ? t.firmware.chipName + ' firmware' : 'microcontroller') : t.groundOnly ? 'ground computer' : 'Linux computer') + (t.loopHz && t.mcu ? ' · ' + t.loopHz + ' Hz' : '');
    const add = what === 'board' ? !t.groundOnly : true;
    return el('div', { class: 'tlib-row', 'data-type': k + ':' + id },
      el('div', { class: 'tlib-name' }, el('strong', { text: t.label }), el('span', { class: 'tlib-src tlib-' + src, text: sourceText[src] }), el('p', { class: 'hint', text: about })),
      el('div', { class: 'hrow' },
        add ? UI.button({ class: 'btn btn-sm', 'data-tlib-add': id, title: 'Put one in this design', onclick: () => { $('#typeLibDlg').close(); compAddPick(what + ':' + id); } }, 'Add') : null,
        UI.button({ class: 'btn btn-sm', 'data-tlib-dup': id, title: 'A copy of it to make your own', onclick: () => typeEdit(k, t, true) }, 'Duplicate'),
        src === 'library' ? UI.button({ class: 'btn btn-sm', 'data-tlib-edit': id, onclick: () => typeEdit(k, t, false) }, 'Edit') : null,
        src === 'design' ? UI.button({ class: 'btn btn-sm', 'data-tlib-keep': id, title: 'Keep it in your library, for other designs', onclick: () => { typeLibrarySave(k, t); typeLibraryRender(); } }, 'Save to library') : null,
        src === 'library' ? UI.button({ class: 'btn btn-sm danger', 'data-tlib-del': id, 'aria-label': 'Remove ' + t.label + ' from the library',
          title: typeUsed(k, id) ? 'This design keeps its copy' : 'Remove from the library', onclick: () => { typeLibraryRemove(k, id, typeUsed(k, id)); typeLibraryApplied(); typeLibraryRender(); } }, 'Remove') : null));
  };
  const sec = (k, title) => el('section', {}, el('h3', { text: title }),
    ...Object.entries(TYPES[k]).sort(([a], [b]) => (typeSource(k, a) === 'builtin') - (typeSource(k, b) === 'builtin')).map(([id, t]) => row(k, id, t)));
  return [el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'typeLibTitle', text: 'Device library' }), UI.button({ class: 'btn', onclick: () => $('#typeLibDlg').close() }, 'Close')),
    el('p', { class: 'hint', text: 'Duplicate a type to make your own. Yours stay in this browser and go with every design that uses them.' }),
    sec('sensors', 'Sensors'), sec('boards', 'Boards')];
}
const SENSOR_QUANTITY_LABEL = { imu: 'Motion (IMU)', mag: 'Heading (compass)', baro: 'Air pressure', fix: 'Position fix', flow: 'Optical flow', tof: 'Distance' };

/* ───────── the editor ───────── */
function typeEdit(k, t, copy) {
  const d = JSON.parse(JSON.stringify(t));
  if (copy) { d.label = (t.label + ' copy').slice(0, 40); d.id = typeFreeId(d.label); delete d.groundOnly; }
  TLIB.k = k; TLIB.draft = d; TLIB.isNew = copy; TLIB.json = JSON.stringify(d, null, 1); TLIB.jsonErr = ''; typeLibraryRender();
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
    TLIB.draft = null; typeLibraryApplied(); typeLibraryRender();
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
  return [el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'typeLibTitle', text: (TLIB.isNew ? 'New ' : 'Edit ') + what + ' type' }),
      el('div', { class: 'hrow' }, UI.button({ class: 'btn', id: 'typeCancel', onclick: () => { TLIB.draft = null; typeLibraryRender(); } }, 'Back'), save)),
    errs.length ? el('div', { class: 'dissues', role: 'status' }, ...errs.map(m => el('p', { class: 'dissue bad', text: m }))) : null,
    el('p', { class: 'hint', text: 'id ' + t.id + (TLIB.isNew ? '' : ' · parts using it follow your changes; their own values stay') }),
    ...form,
    UI.details({ title: 'Definition (JSON)', class: 'fold', open: !!TLIB.jsonOpen, onToggle: o => { TLIB.jsonOpen = o; } }, json,
      el('p', { class: 'hint', text: 'Everything about the type, the fields above included. The format is in docs/types.md.' }))].filter(Boolean);
}
function sensorTypeForm(t, common, size) {
  const base = TYPES_SHIPPED.sensors;
  const kind = UI.choice({ label: 'Measures', id: 'tlib-kind', options: SENSOR_QUANTITIES.map(q => [q, SENSOR_QUANTITY_LABEL[q] || q]), value: t.kind,
    onChange: q => typeSet(d => {   // another quantity: its simulation and drivers are that one's
      const b = JSON.parse(JSON.stringify(base[q]));
      for (const key of ['kind', 'bus', 'board', 'axes', 'beam', 'known', 'summary', 'hint', 'posHint', 'params', 'fields', 'drivers', 'presets', 'place', 'calibrations', 'pins']) if (b[key] !== undefined) d[key] = b[key]; else delete d[key];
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
    el('table', { class: 'tlib-table' }, el('thead', {}, el('tr', {}, ...['Setting', 'Default', 'Min', 'Max', '', 'In view'].map(h => el('th', { text: h })))), el('tbody', {}, ...rows)),
    el('h3', { text: 'Pins' }), sensorPinsTable(t),
    el('h3', { text: 'Calibration' }),
    el('p', { class: 'hint', text: (t.calibrations || []).length ? (t.calibrations || []).map(x => typeof x === 'string' ? (CAL_PROCS[x] ? CAL_PROCS[x].title : x) + ' (built-in)' : x.label + ' (its own)').join(' · ') : 'None.' }),
    el('p', { class: 'hint', text: 'A calibration of its own: standard controls (steps, a live reading, a timed measurement, values) or its own HTML and JavaScript, run sandboxed. Write them in the definition below (docs/types.md); they show in Tuning → Calibration.' }),
    el('p', { class: 'hint', text: 'Its simulation is the built-in one for what it measures; models and drivers of your own, in code, come next.' })];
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
  return el('div', {}, el('table', { class: 'tlib-table' }, el('thead', {}, el('tr', {}, ...['Pin', 'Does', 'Optional', ''].map(h => el('th', { text: h })))), el('tbody', {}, ...rows)),
    el('div', { class: 'hrow' }, add), el('p', { class: 'hint', text: 'Bus and supply pins follow the board. An input, output or analog pin is wired to a GPIO on the part\'s card.' }));
}
function boardTypeForm(t, common, size) {
  const out = [...common, tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 120),
    el('div', { class: 'subgrid' }, tNum('tlib-loop', 'Loop rate', () => t.loopHz || 1000, v => { t.loopHz = Math.round(v); }, 1, 'Hz', '1'), tNum('tlib-watts', 'Draw', () => t.watts ?? 0, v => { t.watts = v; }, 1, 'W')),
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
