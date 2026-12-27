'use strict';
// The library's forms (type-library-ui.js) for motors, latches, wheels, power sources, radios and materials, and what every form shares: a type's settings, the
// models it comes in, its behaviour in code; and a board's firmware and header pins. docs/types.md says what a definition
// has, and types.js and the devices' own files check it after each change.

/* ───────── in a table ───────── */
// A number, shown times k. auto: it may be left empty (null), and what the empty box says
function tCellNum(id, label, v, set, k = 1, auto = '') {
  const i = UI.input({ type: 'number', step: 'any', id, 'aria-label': label, value: v == null ? '' : String(+(v * k).toPrecision(9)), placeholder: auto });
  i.addEventListener('change', () => { const s = i.value.trim(), n = Number(s); if (!i.validity.badInput && (s === '' ? auto : Number.isFinite(n))) typeSet(() => set(s === '' ? null : n / k)); });
  return i;
}
// A text. read: what it means (undefined: not that, and why says what it takes)
function tCellText(id, label, v, set, { read = null, why = '', ...more } = {}) {
  const i = UI.input({ type: 'text', id, 'aria-label': label, value: v || '', maxlength: '40', spellcheck: 'false', ...more });
  i.addEventListener('input', () => i.setCustomValidity(''));
  i.addEventListener('change', () => { const s = i.value.trim(), x = read ? read(s) : s; if (x === undefined) { i.setCustomValidity(why); i.reportValidity(); } else typeSet(() => set(x)); });
  return i;
}
function tCellCheck(id, label, on, set) {
  const i = UI.input({ type: 'checkbox', id, 'aria-label': label }); i.checked = !!on;
  i.addEventListener('change', () => typeSet(() => set(i.checked))); return i;
}
const tDrop = (label, go) => UI.button({ class: 'btn sm', 'aria-label': 'Remove ' + label, title: 'Remove ' + label, text: '×', onclick: () => typeSet(go) });
const tMore = (id, text, go) => UI.button({ class: 'btn sm', id, text, onclick: go });
const tNamed = (...kids) => el('div', { class: 'tlib-named' }, ...kids);
// heads and rows: a text (muted, in a row) or a node
const tTable = (heads, rows) => el('div', { class: 'tlib-wide' }, el('table', { class: 'tlib-table ui-table' },
  el('thead', {}, el('tr', {}, ...heads.map(h => typeof h === 'string' ? el('th', { text: h }) : el('th', {}, h)))),
  el('tbody', {}, ...rows.map(r => el('tr', {}, ...r.map(x => typeof x === 'string' ? el('td', { class: 'u', text: x }) : el('td', {}, x)))))));
const tFold = (key, title, ...kids) => UI.details({ title, class: 'fold', open: !!TLIB[key], onToggle: o => { TLIB[key] = o; } }, ...kids);
const tCopy = x => JSON.parse(JSON.stringify(x));

/* ───────── what every form shares ───────── */
// A new one starts as another type, all of it but its name
function typeStarts(k) {
  if (!TLIB.start) return null;
  return UI.field({ label: 'Starts as' }, UI.choice({ label: 'Starts as', id: 'tlib-start', value: TLIB.start, options: Object.entries(TYPES[k]).map(([id, t]) => [id, t.label]),
    onChange: v => { const { id, label } = TLIB.draft; TLIB.start = v; TLIB.draft = { ...tCopy(TYPES[k][v]), id, label }; typeSet(() => {}); } }));
}
const typeParam = f => f.path ? f.path[0] : f.id;
const typeWords = n => { const s = n.replace(/_+/g, ' ').replace(/([a-z\d])([A-Z])/g, '$1 $2').toLowerCase(); return s[0].toUpperCase() + s.slice(1); };
// A limit of a setting's, and a step for its slider that suits what's between its limits
function typeLimit(f, key, v) {
  f[key] = v; if (key === 'max' && f.hmax < v) f.hmax = v; if (key === 'min' && f.hmin > v) f.hmin = v;
  const k = f.k || 1, span = (f.max - f.min) * k, step = (f.step || 0) * k; if (f.int || !(span > 0) || step >= span / 5000 && step <= span / 20) return;
  const e = Math.floor(Math.log10(span / 200)); f.step = +(10 ** e / k).toPrecision(6); f.dp = Math.max(0, -e);
}
// Its settings: what the card calls each and the code does, where it starts (auto: what an empty box means), its limits
// (apart: those the form has elsewhere)
function typeSettings(t, auto = '', apart = []) {
  const has = new Set((t.fields || []).map(typeParam)), off = Object.keys(t.params || {}).filter(p => !has.has(p) && !apart.includes(p) && !Array.isArray(t.params[p]));
  const rows = (t.fields || []).map((f, i) => {
    const p = typeParam(f), k = f.k || 1, name = f.label || f.check, id = s => 'tlib-' + s + '-' + f.id, num = !f.check && !f.choices;
    const first = f.check ? tCellCheck(id('def'), name + ' at first', t.params[p], v => { t.params[p] = v; })
      : f.choices ? UI.choice({ label: name + ' at first', id: id('def'), options: f.choices, value: t.params[p] ?? f.choices[0][0], onChange: v => typeSet(() => { t.params[p] = isNaN(+v) ? v : +v; }) })
      : tCellNum(id('def'), name + ' at first', t.params[p], v => { t.params[p] = v; }, k, auto);
    const lim = key => num ? tCellNum(id(key), name + ' ' + key, f[key], v => typeLimit(f, key, v), k) : '';
    return [tCellText(id('lab'), 'Label of ' + p, name, v => { f[f.check ? 'check' : 'label'] = v || p; }, { maxlength: '60' }), el('code', { text: p }), first, lim('min'), lim('max'),
      num ? tCellText(id('u'), name + ' unit', f.u, v => { f.u = v; }, { maxlength: '12', class: 'tlib-unit' }) : '',
      tCellCheck(id('core'), name + ' in view on the card', f.core, v => { if (v) f.core = true; else delete f.core; }), tDrop(name, d => { d.fields.splice(i, 1); delete d.params[p]; if (d.sources) delete d.sources[p]; })];
  });
  const name = UI.input({ type: 'text', id: 'tlib-set-name', 'aria-label': 'A new setting\'s name in the code', placeholder: 'name in the code', maxlength: '24', spellcheck: 'false', autocomplete: 'off', list: 'tlib-set-off' });
  name.addEventListener('input', () => name.setCustomValidity(''));
  const add = () => {
    const n = name.value.trim(); if (!OUT_NAME.test(n) || has.has(n)) { name.setCustomValidity(has.has(n) ? 'It has a setting by that name' : 'Letters and digits, a letter first'); name.reportValidity(); return; }
    typeSet(d => {   // (one the code has that isn't on the card keeps its value)
      d.params ||= {}; d.fields ||= []; if (!(n in d.params)) d.params[n] = 0; const v = d.params[n];
      if (typeof v === 'boolean') { d.fields.push({ id: n, check: typeWords(n) }); return; }
      const f = { id: n, label: typeWords(n), path: [n], min: 0, max: 1, step: 0.01, u: '', dp: 2 }; d.fields.push(f); if (v > 0) typeLimit(f, 'max', 10 ** Math.ceil(Math.log10(v) + 0.5)); if (v < 0) typeLimit(f, 'min', -(10 ** Math.ceil(Math.log10(-v) + 0.5)));
    });
  };
  return [tTable(['On the card', 'In the code', 'At first', 'Min', 'Max', 'Unit', 'In view', ''], rows), el('datalist', { id: 'tlib-set-off' }, ...off.map(p => el('option', { value: p }))),
    el('div', { class: 'hrow' }, name, tMore('tlib-set-add', '+ Setting', add)),
    off.length ? el('p', { class: 'hint mono', text: 'not on the card: ' + off.map(p => p + ' ' + (t.params[p] ?? auto)).join(', ') }) : null];
}
// The models it comes in, as a data sheet has them: what each sets. More models than settings: a row for each model.
function typeModels(t, word) {
  const L = Object.entries((t.presets || {}).choices || {}), field = p => (t.fields || []).find(f => typeParam(f) === p) || {}, sized = t.drives === 'joint' || TLIB.k === 'latches', heavy = t.kind !== 'supply';
  const keys = [...new Set(L.flatMap(([, m]) => Object.keys(m.values || {})))], unit = p => p === 'mass' ? ['Mass', 'g', 1000] : [field(p).label || field(p).check || p, field(p).u || '', field(p).k || 1];
  const model = ([id, m]) => tNamed(tCellText('tlib-m-' + id, word + ' name', m.label, v => { m.label = v; }), tDrop(m.label, d => { delete d.presets.choices[id]; if (!Object.keys(d.presets.choices).length) delete d.presets; }));
  const what = p => { const [n, u] = unit(p); return tNamed(el('span', { text: n + (u ? ' (' + u + ')' : '') }), tDrop(n + ' from all of them', d => { for (const m of Object.values(d.presets.choices)) delete m.values[p]; })); };
  const cell = ([id, m], p) => { const [n, , k] = unit(p); return tCellNum('tlib-m-' + id + '-' + p, m.label + ': ' + n, (m.values || {})[p], v => { m.values ||= {}; if (v == null) delete m.values[p]; else m.values[p] = v; }, k, '–'); };
  const size = ([id, m]) => tCellText('tlib-m-' + id + '-size', m.label + ': size', m.body?.size ? m.body.size.map(v => +(v * 1000).toFixed(2)).join(' × ') : '',
    v => { if (v) m.body = { ...(m.body || t.body), size: v }; else delete m.body; }, { placeholder: '–', class: 'tlib-size', why: 'Three numbers in mm, like 45 × 25 × 35; empty: as the type\'s',
      read: s => { const n = s.split(/[^\d.]+/).filter(Boolean).map(x => Number(x) / 1000); return !s ? null : n.length === 3 && n.every(x => x > 0) ? n : undefined; } });
  const down = L.length <= keys.length, sizes = 'Size (mm)';
  const table = !L.length ? null : down ? tTable(['', ...L.map(model)], [...keys.map(p => [what(p), ...L.map(m => cell(m, p))]), ...(sized ? [[sizes, ...L.map(size)]] : [])])
    : tTable(['', ...keys.map(what), ...(sized ? [sizes] : [])], L.map(m => [model(m), ...keys.map(p => cell(m, p)), ...(sized ? [size(m)] : [])]));
  const add = tMore('tlib-m-add', '+ ' + word, () => typeSet(d => {   // (a copy of the last; the first one: what's in view on its card)
    d.presets ||= { label: word, choices: {} }; const C = d.presets.choices, last = Object.values(C).at(-1), nums = (d.fields || []).filter(f => f.path && !f.choices), shown = nums.filter(f => f.core);
    let n = 1; while (C['m' + n]) n++;
    C['m' + n] = last ? { ...tCopy(last), label: (last.label + ' copy').slice(0, 40) } : { label: word + ' 1', values: Object.fromEntries((shown.length ? shown : nums.slice(0, 1)).map(f => [typeParam(f), d.params[typeParam(f)] ?? f.min])) };
  }));
  const left = [...(t.fields || []).filter(f => f.path && !f.choices).map(typeParam), ...(heavy ? ['mass'] : [])].filter(p => !keys.includes(p));
  const also = L.length && left.length ? UI.choice({ label: 'Another setting they differ in', id: 'tlib-m-also', value: '', options: [['', 'They differ in…'], ...left.map(p => [p, unit(p)[0]])],
    onChange: p => p && typeSet(d => { for (const m of Object.values(d.presets.choices)) (m.values ||= {})[p] = p === 'mass' ? d.mass ?? 0.1 : d.params[p] ?? field(p).min ?? 0; }) }) : null;
  return [table, el('div', { class: 'hrow' }, add, also)];
}
// Code, and under it the names it has to work with
function tCode(id, label, code, set, ...names) {
  const a = UI.textarea({ class: 'code', id, rows: clamp(String(code || '').split('\n').length + 1, 6, 20), spellcheck: 'false', 'aria-label': label }); a.value = code || ''; typeCode(a, () => set(a.value));
  return [a, ...names.map(n => el('p', { class: 'hint mono', text: n }))];
}
const typeParamNames = t => Object.keys(t.params || {}).filter(k => !Array.isArray(t.params[k])).join(', ');
// Its code for an extra kind of physics (sim-extras.js), in a fold: as `base`, LiftLab's own type, has it until it is changed. key: where it is
function typeExtraCode(t, key, base, extra, title, takes, gives, about) {
  const own = typeof t[key] === 'string', id = 'tlib-' + key;
  const swap = () => typeSet(d => {   // (LiftLab's code comes with the settings it reads)
    if (own) { delete d[key]; return; } d[key] = base[key]; d.params ||= {};
    for (const f of (base.fields || []).filter(f => f.extra === extra)) { const p = typeParam(f); if (p in d.params) continue; d.params[p] = tCopy(base.params[p]); (d.fields ||= []).push(tCopy(f)); }
  });
  return tFold('own' + key, title, el('div', { class: 'hrow' }, UI.button({ class: 'btn sm', id: id + '-own', text: own ? 'Use LiftLab\'s' : 'Change it', onclick: swap }), own ? null : el('span', { class: 'hint', text: 'LiftLab\'s' })),
    ...(own ? tCode(id, title, t[key], v => { t[key] = v; }, takes + ' · params: ' + typeParamNames(t) + ' · returns: ' + gives) : []), el('p', { class: 'hint', text: about }));
}

/* ───────── a motor ───────── */
const MOTOR_ON = { pulse: 'a pulse', pwm: 'a MOSFET', bridge: 'an H-bridge', serial: 'a serial bus', can: 'a CAN bus' };
const MOTOR_TOLD = { 'µs': 'a pulse', duty: 'a duty', rad: 'an angle', 'rad/s': 'a speed', 'N·m': 'a torque' };
// What a type is, in its row of the library
function typeAbout(k, t) {
  const n = Object.keys((t.presets || {}).choices || {}).length;
  if (k === 'latches') return [t.mass ? gramsOf(t) : '', 'reaches ' + +(t.params.reach * 100).toPrecision(2) + ' cm', n > 1 ? n + ' models' : ''].filter(Boolean).join(' · ');
  if (k === 'wheels') { const [d, w] = [2 * t.params.radius, t.params.width].map(x => +(x * 1000).toFixed(1)); return [w ? `${d} × ${w} mm` : d + ' mm', gramsOf(t), n > 1 ? n + ' models' : ''].filter(Boolean).join(' · '); }
  if (k === 'materials') { const v = materialFigures(t); return v ? v.density + ' · ' + v.stiffness : 'its code fails'; }
  if (k === 'radios') { const { room, late } = linkAir({ kind: t.id }, 0, t); return room > 0 ? 'room for ' + (room < 1000 ? Math.round(room) + ' B/s' : +(room / 1000).toPrecision(2) + ' kB/s') + ' · ' + +(late * 1000).toPrecision(2) + ' ms late' : 'carries nothing'; }
  if (t.kind === 'converter') return `${t.params.volts} V, from ${t.params.least}–${t.params.most} V`;
  if (t.kind === 'monitor') return 'reads ' + t.measures.join(' and ') + ' · ' + { i2c: 'I²C' + (t.channels > 1 ? ', ' + t.channels + ' channels' : ''), adc: 'analog pin', none: 'no pin' }[t.bus];
  return k === 'motors' ? [t.drives === 'joint' ? 'joint' : 'propeller', MOTOR_ON[t.signal].replace(/^an? /, ''), n > 1 ? n + ' models' : ''].filter(Boolean).join(' · ') : (t.kind === 'battery' ? 'on the airframe' : 'stays off the drone') + (n > 1 ? ' · ' + n + ' sizes' : '');
}
function motorTypeForm(t, common) {
  const joint = t.drives === 'joint', bus = MOTOR_BUSES.includes(t.signal), told = [t.command].flat().filter(Boolean), goal = motorGoals(t), P = typeParamNames(t), says = Object.entries(t.feedback || {});
  const out = [...common, tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; }, 8), typeStarts('motors'), tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 160),
    dfacts(['Turns', joint ? 'a joint' : 'a propeller'], ['Driven by', MOTOR_ON[t.signal] || String(t.signal)], ['Told', told.map(x => MOTOR_TOLD[x.unit] || x.unit).join(', ')])];
  const B = t.body || {}, size = B.size || JOINT_CASE.size;
  out.push(el('div', { class: 'subgrid' }, tNum('tlib-mass', 'Mass', () => t.mass, v => { t.mass = v; }, 1000, 'g'), bus ? tNum('tlib-baud', 'Bus speed', () => t.baud, v => { t.baud = Math.round(v); }, 0.001, 'kbit/s') : null,
    ...(joint ? [...['Length', 'Width', 'Height, along the shaft'].map((l, i) => tNum('tlib-size' + i, l, () => size[i], v => { t.body = { shaft: B.size ? B.shaft || 0 : JOINT_CASE.shaft, ...B, size: size.map((x, j) => j === i ? v : x) }; }, 1000, 'mm')),
      B.size ? tNum('tlib-shaft', 'Shaft from the middle', () => B.shaft || 0, v => { t.body.shaft = v; }, 1000, 'mm') : null] : [])));
  if (joint && B.size) out.push(tCheck('tlib-round', 'Round, as wide as it is long', () => B.round, v => { if (v) t.body.round = true; else delete t.body.round; }));
  if (joint) {   // (what it may do when its program stops, the first of them unless its card says otherwise)
    const L = t.stops || ['zero'], word = s => MOTOR_STOPS[s][0].toUpperCase() + MOTOR_STOPS[s].slice(1);
    out.push(el('h3', { text: 'When its program stops' }), el('div', { class: 'tlib-probes', role: 'group', 'aria-label': 'When its program stops, it may' },
      ...Object.keys(MOTOR_STOPS).filter(s => s !== 'hold' || told.some(x => x.turns === 'range')).map(s => tCheck('tlib-stop-' + s, word(s), () => L.includes(s), v => { const now = v ? [...L, s] : L.filter(x => x !== s); t.stops = now.length ? now : ['zero']; }))),
      L.length > 1 ? UI.field({ label: 'At first' }, UI.choice({ label: 'At first', id: 'tlib-stop', value: L[0], options: L.map(s => [s, word(s)]), onChange: s => typeSet(() => { t.stops = [s, ...L.filter(x => x !== s)]; }) })) : null);
  }
  out.push(el('h3', { text: 'Settings' }), ...typeSettings(t, 'auto'), el('h3', { text: 'Models' }), ...typeModels(t, 'Model'));
  if (t.signal === 'bridge') out.push(el('h3', { text: 'Driver chips' }), ...motorChipsForm(t));
  out.push(el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; },
    'p: ' + ['t', 'cmd', 'on', 'angle', 'speed', 'volts', 'temp', ...goal.map(g => 'goal.' + g)].join(', ') + ' · params: ' + P + ' · returns: torque, watts, and may: amps, heat, damp, friction, drive, ' + (joint ? '' : 'pitch, ') + 'state'),
    el('p', { class: 'hint', text: 'model(st, p, params, dt) runs every step of the physics, ' + Math.round(1 / PDT) + ' times a second. LiftLab turns the shaft, warms the motor and drains the pack with what it returns.' }));
  if (!joint) out.push(typeExtraCode(t, 'vibration', TYPES_SHIPPED.motors.brushless, 'structure', 'Vibration: vibration(p, params)', 'p: ' + SHAKE_TAKES.join(', '),
    `lines, up to ${SHAKE_LINES} of { ${SHAKE_LINE.join(', ')} }, noise: { ${SHAKE_LINE.slice(1).join(', ')} }`, 'Runs as it flies, with Vibration through the structure on (Environment). turns: how many times a turn it shakes; across, along [N] and twist [N·m]: how hard; at [m]: how far out on the shaft; noise: the same for each √Hz.'));
  if (bus) {
    const set = fn => { const L = Object.entries(t.feedback || {}); fn(L); t.feedback = Object.fromEntries(L); }, can = t.signal === 'can';
    out.push(el('h3', { text: 'On its bus' }), tTable(['It says', 'Unit', ''], says.map(([n, u], i) => [tCellText('tlib-say-' + i, 'What it says, ' + (i + 1), n, v => set(L => { L[i][0] = v; }), { maxlength: '24' }), tCellText('tlib-sayu-' + i, n + ' unit', u, v => set(L => { L[i][1] = v; }), { maxlength: '12', class: 'tlib-unit' }), tDrop(n, () => set(L => { L.splice(i, 1); }))])),
      el('div', { class: 'hrow' }, tMore('tlib-say-add', '+ Reading', () => typeSet(() => set(L => { let n = 1; while (L.some(([k]) => k === 'say' + n)) n++; L.push(['say' + n, '']); })))),
      el('p', { class: 'hint', text: 'A program reads them as s.dev.<joint>.<reading>.' }),
      tFold('motorDrv', 'Driver: driver(st, u, params, dt)', ...tCode('tlib-driver', 'Its driver, in rn', t.driver, v => { t.driver = v; },
        'u: what it is asked for, null: let go · ' + (can ? 'canWrite(id, bytes) · canWriteExt(top, id, bytes) · canRead(ms)' : 'serialWrite(bytes) · serialRead(n, ms)') + ' · crc16(bytes, poly, start, reflected) · params: ' + P + ' · returns: ' + says.map(([n]) => n).join(', ') + ', or null'),
        el('p', { class: 'hint', text: 'Goes to the flight controller with the flight program, and talks to the motor there; in the simulator it talks to the controller below.' })),
      tFold('motorChip', 'Simulated controller: chip(st, v, params, x)', ...tCode('tlib-chip', 'Its simulated controller, in rn', t.chip, v => { t.chip = v; },
        'v: ' + (can ? 'the frame sent: id, top, n, data' : 'the bytes sent') + ' · x: angle, speed, torque, volts, temp, t · returns: reply, goal: ' + goal.join(', '))),
      tText('tlib-goal', 'What the controller keeps for the behaviour (p.goal)', () => goal.join(', '), v => { t.goal = v.split(/[,\s]+/).filter(Boolean); }, 200));
  }
  return out;
}
// A bridge's chips: their inputs, what they carry and take, and what each sets: a start the card can change, or for good
const tPairs = o => Object.entries(o || {}).map(([k, v]) => k + ' ' + (v === true ? 'yes' : v === false ? 'no' : v)).join(', ');
const tPairsRead = s => { const o = {}; for (const x of s.split(',').map(x => x.trim()).filter(Boolean)) { const m = /^(\w+)[\s:=]+(\S+)$/.exec(x), v = m && (/^(yes|true|on)$/.test(m[2]) ? true : /^(no|false|off)$/.test(m[2]) ? false : Number(m[2])); if (!m || Number.isNaN(v)) return undefined; o[m[1]] = v; } return Object.keys(o).length ? o : null; };
function motorChipsForm(t) {
  const why = 'Settings and their values, like: drop 1.8, brakes no', words = { 'in-in': 'IN1, IN2', 'pwm-in-in': 'PWM, IN1, IN2', 'pwm-dir': 'PWM, direction', pwm: 'PWM, one way' };
  const rows = Object.entries(t.drivers || {}).map(([id, d]) => {
    const at = s => 'tlib-chip-' + id + '-' + s, put = (k, v) => { if (v == null) delete d[k]; else d[k] = v; };
    const volts = i => tCellNum(at('v' + i), d.label + (i ? ': most volts' : ': least volts'), d.supply?.[i], v => { const s = d.supply || [0, 60]; if (v == null) delete d.supply; else d.supply = s.map((x, j) => j === i ? v : x); }, 1, '–');
    return [tCellText(at('label'), 'Chip name', d.label, v => { d.label = v; }), UI.choice({ label: d.label + ': inputs', id: at('in'), value: d.inputs, options: Object.keys(BRIDGE_INPUTS).map(k => [k, words[k] || k]), onChange: v => typeSet(() => { d.inputs = v; }) }),
      tCellNum(at('amps'), d.label + ': amps it carries', d.amps, v => put('amps', v), 1, '–'), volts(0), volts(1), tCellNum(at('hz'), d.label + ': fastest PWM', d.pwmHz, v => put('pwmHz', v), 0.001, '–'),
      tCellCheck(at('go'), d.label + ' can let go', d.letsGo !== false, v => { if (v) delete d.letsGo; else d.letsGo = false; }),
      tCellText(at('set'), d.label + ': sets', tPairs(d.values), v => put('values', v), { read: tPairsRead, why, maxlength: '200' }), tCellText(at('only'), d.label + ': always', tPairs(d.only), v => put('only', v), { read: tPairsRead, why, maxlength: '200' }),
      tDrop(d.label, x => { delete x.drivers[id]; if (!Object.keys(x.drivers).length) delete x.drivers; })];
  });
  return [rows.length ? tTable(['Chip', 'Inputs', 'Carries (A)', 'From (V)', 'To (V)', 'PWM (kHz)', 'Lets go', 'Sets', 'Always', ''], rows) : null,
    el('div', { class: 'hrow' }, tMore('tlib-chip-add', '+ Chip', () => typeSet(d => { d.drivers ||= {}; let n = 1; while (d.drivers['chip' + n]) n++; d.drivers['chip' + n] = { label: 'Chip ' + n, inputs: 'in-in' }; })))];
}

/* ───────── a latch ───────── */
const LATCH_SHAPES = [['hook', 'A hook with a jaw'], ['disc', 'A disc with a face']];
function latchTypeForm(t, common) {
  const B = t.body || {}, size = B.size || [0.03, 0.022, 0.012], put = v => { t.body = { shape: 'hook', size, ...B, ...v }; };
  return [...common, tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; }, 8), typeStarts('latches'), tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 160),
    el('div', { class: 'subgrid' }, tNum('tlib-mass', 'Mass', () => t.mass, v => { t.mass = v; }, 1000, 'g'), UI.field({ label: 'Drawn as' }, UI.choice({ label: 'Drawn as', id: 'tlib-shape', value: B.shape || 'hook', options: LATCH_SHAPES, onChange: v => typeSet(() => put({ shape: v })) })),
      ...[0, 1, 2].map(i => tNum('tlib-size' + i, 'XYZ'[i], () => size[i], v => put({ size: size.map((x, j) => j === i ? v : x) }), 1000, 'mm')), tNum('tlib-hangs', 'A load hangs under its middle by', () => B.hangs ?? 0.018, v => put({ hangs: v }), 1000, 'mm')),
    el('h3', { text: 'Settings' }), ...typeSettings(t), el('h3', { text: 'Models' }), ...typeModels(t, 'Model'),
    el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; },
      'p: ' + LATCH_TAKES.join(', ') + ' · params: ' + typeParamNames(t) + ' · returns: ' + Object.keys(LATCH_GIVES).filter(k => LATCH_GIVES[k]).join(', ') + ', and may: ' + Object.keys(LATCH_GIVES).filter(k => !LATCH_GIVES[k]).join(', ')),
    el('p', { class: 'hint', text: 'model(st, p, params, dt) runs every step of the physics, ' + Math.round(1 / PDT) + ' times a second. p.cmd: 1 closed, 0 open. When holds goes to 0 its load falls; while it holds nothing, grabs takes what is within reach.' })];
}

/* ───────── a wheel ───────── */
const WHEEL_LOOKS = [['tyre', 'A tyre on its axle'], ['caster', 'A caster: a tyre in a fork that swings'], ['ball', 'A ball in its socket']];
function wheelTypeForm(t, common) {
  const B = t.body ||= {}, shape = v => typeSet(d => {   // (a caster needs its trail, a ball no width)
    d.body.shape = v; if (v !== 'tyre') delete d.body.rollers; if (v !== 'caster' || d.params.trail > 0) return; const r = d.params.radius || 0.0125; d.params.trail = +(0.8 * r).toFixed(4);
    if (!(d.fields ||= []).some(f => typeParam(f) === 'trail')) d.fields.push({ id: 'trail', label: 'Trail', path: ['trail'], min: 0, max: 0.1, step: 0.001, u: 'mm', dp: 1, k: 1000 });
  });
  return [...common, tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; }, 8), typeStarts('wheels'), tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 160),
    el('div', { class: 'subgrid' }, tNum('tlib-mass', 'Mass', () => t.mass, v => { t.mass = v; }, 1000, 'g'), UI.field({ label: 'Built as' }, UI.choice({ label: 'Built as', id: 'tlib-shape', value: B.shape || 'tyre', options: WHEEL_LOOKS, onChange: shape })),
      B.shape === 'tyre' ? tNum('tlib-rollers', 'Rollers round it (0: a tyre)', () => B.rollers || 0, v => { if (v > 0) B.rollers = Math.round(v); else delete B.rollers; }) : null),
    el('h3', { text: 'Settings' }), ...typeSettings(t), el('h3', { text: 'Models' }), ...typeModels(t, 'Model'),
    el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; },
      'p: ' + WHEEL_TAKES.join(', ') + ' · params: ' + typeParamNames(t) + ' · returns: ' + Object.keys(WHEEL_GIVES).filter(k => WHEEL_GIVES[k]).join(', ') + ', and may: ' + Object.keys(WHEEL_GIVES).filter(k => !WHEEL_GIVES[k]).join(', ')),
    el('p', { class: 'hint', text: 'model(st, p, params, dt) runs for each place it touches, ' + Math.round(1 / PDT) + ' times a second. load: what it pushes back with [N]; along and across: the most it holds before it slips, the way it rolls and along its axle, as shares of that load.' })];
}

/* ───────── a radio ───────── */
function radioTypeForm(t, common) {
  const own = LINK_CARRIERS[t.carrier] || [], as = TYPES_SHIPPED.radios[t.carrier], ends = t.ends || (as || {}).ends, sets = own.map(k => ((t.fields || []).find(f => typeParam(f) === k) || {}).label || k);
  return [...common, typeStarts('radios'), dfacts(['The link program runs it as', as ? as.label : String(t.carrier)], sets.length && ['And sets', sets.join(', ')]),
    ends ? el('div', { class: 'subgrid' }, ...['At the drone\'s end', 'At the ground\'s end'].map((l, i) => tText('tlib-end' + i, l, () => ends[i], v => { t.ends = ends.map((x, j) => j === i ? v : x); }, 60))) : null,
    tText('tlib-wire', 'How it is wired', () => t.wire, v => { t.wire = v; }, 300),
    el('h3', { text: 'Settings' }), ...typeSettings(t),
    el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; }, 'p: bytes · params: ' + typeParamNames(t) + ' · returns: room (bytes a second), late (s)'),
    el('p', { class: 'hint', text: 'model(p, params) is asked when LiftLab plans: how much it has room for, and how late a message of p.bytes comes. The link program on the drone keeps to that room.' })];
}

/* ───────── what a part is made of ───────── */
const materialFigures = t => { const v = materialRun(t, k => t.params[k]), pa = x => +(x >= 1e9 ? x / 1e9 : x / 1e6).toPrecision(3) + (x >= 1e9 ? ' GPa' : ' MPa'); return v && { density: +v.density.toPrecision(4) + ' kg/m³', stiffness: pa(v.stiffness), shear: pa(v.shear), loss: String(+v.loss.toPrecision(3)) }; };
function materialTypeForm(t, common) {
  const color = UI.input({ type: 'color', id: 'tlib-color', value: t.color || '#8a929c' }), now = materialFigures(t), name = k => ((t.fields || []).find(f => typeParam(f) === k) || {}).label || k;
  color.addEventListener('change', () => typeSet(() => { t.color = color.value; }));
  const from = (k, v) => { t.sources ||= {}; if (v) t.sources[k] = v; else delete t.sources[k]; };
  return [...common, tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; }, 8), typeStarts('materials'), tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 160), UI.field({ label: 'Colour' }, color),
    now && dfacts(['Density', now.density], ['Stiffness', now.stiffness], ['Shear stiffness', now.shear], ['Damping', now.loss]),
    el('h3', { text: 'Settings' }), ...typeSettings(t), el('h3', { text: 'Where its figures are from' }),
    tTable(['Setting', 'From'], materialSetNames(t).map(k => [name(k), tCellText('tlib-from-' + k, name(k) + ': where it is from', (t.sources || {})[k], v => from(k, v), { maxlength: '400', class: 'tlib-from' })])),
    el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; }, 'p: ' + MATERIAL_TAKES.join(', ') + ' · params: ' + typeParamNames(t) + ' · returns: ' + MATERIAL_GIVES.join(', ')),
    el('p', { class: 'hint', text: 'model(p, params) is asked when LiftLab works a part out, not as it flies. hz: how fast it is shaken; fill: how much of the part\'s shape is material, 0 to 1. density [kg/m³]; stiffness and shear [Pa]; loss: what a swing loses of its energy, over 2π.' })];
}

/* ───────── what a sensor's chip lets through ───────── */
const sensorFilterForm = t => { const T = chipType(t); return T && typeExtraCode(t, 'filter', TYPES_SHIPPED.sensors[t.kind] || T, 'structure', 'Its chip\'s filter: filter(st, p, params, dt)', 'p: motion.gyro, motion.acc, vibration.gyro, vibration.acc', 'gyro, acc',
  `Runs ${Math.round(STRUCTURE_SUBS / PDT)} times a second, as the chip measures inside, with Vibration through the structure on (Environment); its samples are what this gives. motion: all it feels, the shaking in it; vibration: the shaking alone.`); };

/* ───────── a power source, what converts and what reads one ───────── */
function converterTypeForm(t, common) {
  const P = t.params, volts = (k, label) => tNum('tlib-' + k, label, () => P[k], v => { P[k] = v; }, 1, 'V');
  return [...common, tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; }, 8), typeStarts('power'), tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 160),
    el('div', { class: 'subgrid' }, volts('volts', 'Gives'), volts('least', 'Takes from'), volts('most', 'to')),
    el('h3', { text: 'Settings' }), ...typeSettings(t, '', ['volts', 'least', 'most']),
    el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; }, 'p: t, volts (its source\'s), amps (asked of it) · params: ' + typeParamNames(t) + ' · returns: amps (from its source), and may: state'),
    el('p', { class: 'hint', text: 'model(st, p, params, dt) runs every step of the physics, ' + Math.round(1 / PDT) + ' times a second. Pick it where a board or the servos get their 5 V.' })];
}
const MONITOR_ON = { i2c: 'A chip on the I²C bus', adc: 'An analog pin', none: 'Nothing: a plain gauge' };
function monitorTypeForm(t, common) {
  const i2c = t.bus === 'i2c', M = t.measures || [];
  const on = v => typeSet(d => {   // (a chip has drivers and channels, a pin or a plain gauge has neither)
    d.bus = v; if (v === 'i2c') { d.drivers ||= { code1: { label: 'Driver 1', addresses: [0x40], ...driverStarter(d) } }; return; }
    d.channels = 1; for (const k of ['drivers', 'shuntV', 'maxV']) delete d[k];
  });
  return [...common, tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; }, 8), typeStarts('power'), tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 160),
    el('div', { class: 'tlib-probes', role: 'group', 'aria-label': 'It reads' }, ...MONITOR_MEASURES.map(k => tCheck('tlib-reads-' + k, k[0].toUpperCase() + k.slice(1), () => M.includes(k), v => { t.measures = MONITOR_MEASURES.filter(x => x === k ? v : M.includes(x)); }))),
    el('div', { class: 'subgrid' }, UI.field({ label: 'Reads through' }, UI.choice({ label: 'Reads through', id: 'tlib-bus', value: t.bus, options: Object.entries(MONITOR_ON), onChange: on })),
      ...(i2c ? [tNum('tlib-channels', 'Sources it reads', () => t.channels, v => { t.channels = Math.round(v); }, 1, '', '1'), tNum('tlib-maxv', 'Most it takes', () => t.maxV, v => { if (v > 0) t.maxV = v; else delete t.maxV; }, 1, 'V'),
        tNum('tlib-shuntv', 'Most across its shunt, 0: none', () => t.shuntV, v => { if (v > 0) t.shuntV = v; else delete t.shuntV; }, 1000, 'mV')] : [])),
    el('h3', { text: 'Settings' }), ...typeSettings(t),
    el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; }, 'randn() · p: t, volts, amps · params: ' + typeParamNames(t) + ' · returns: ' + M.join(', ')),
    el('p', { class: 'hint', text: 'model(st, p, params, dt) runs ' + (i2c ? 'for each source, ' : '') + 'as often as it reads: p is the source as it is, what it returns is what the drone sees.' + (i2c ? ' A setting on the card is a channel\'s own.' : '') }),
    ...(i2c ? [el('h3', { text: 'Drivers' }), ...sensorDriversForm(t)] : [])];
}
function powerTypeForm(t, common) {
  if (t.kind === 'monitor') return monitorTypeForm(t, common); if (t.kind === 'converter') return converterTypeForm(t, common);
  const bat = t.kind === 'battery', c = t.cell || {}, cell = (k, label, kk = 1, u = 'V') => tNum('tlib-cell-' + k, label, () => c[k], v => { (t.cell ||= {})[k] = v; }, kk, u), B = t.body || {}, size = B.size || [0.05, 0.035, 0.02];
  const out = [...common, tText('tlib-tag', 'Tag', () => t.tag, v => { t.tag = v; }, 8), typeStarts('power'), tText('tlib-note', 'About it', () => t.note, v => { t.note = v; }, 160)];
  if (bat) out.push(el('h3', { text: 'A cell' }), el('div', { class: 'subgrid' }, cell('full', 'Full'), cell('rated', 'Rated'), cell('ref', 'Thrust is rated at'), cell('low', 'Low, under load'), cell('flat', 'Empty'),
    cell('rating', 'Most it gives', 1, 'C'), cell('mass', 'Mass for each Ah', 1000, 'g'), cell('leads', 'Leads and wrap', 1000, 'g')));
  else {
    const color = UI.input({ type: 'color', id: 'tlib-color', value: B.color || '#5b6470' }); color.addEventListener('change', () => typeSet(() => { t.body.color = color.value; }));
    out.push(el('p', { class: 'hint', text: 'Stays off the drone, on a cable.' }), el('div', { class: 'subgrid' }, ...[0, 1, 2].map(i => tNum('tlib-size' + i, 'XYZ'[i], () => size[i], v => { t.body = { ...B, size: size.map((x, j) => j === i ? v : x) }; }, 1000, 'mm')), UI.field({ label: 'Colour' }, color)));
  }
  out.push(el('h3', { text: 'Settings' }), ...typeSettings(t, bat ? 'auto' : ''), el('h3', { text: bat ? 'Sizes' : 'Models' }), ...typeModels(t, bat ? 'Size' : 'Model'),
    el('h3', { text: 'Behaviour' }), ...tCode('tlib-model', 'Its behaviour, in rn', t.model, v => { t.model = v; },
      'p: t, amps' + (bat ? ', charge, temp, cells, fade' : '') + ' · params: ' + typeParamNames(t) + ' · returns: volts' + (bat ? ', drain, and may: heat, wear, state' : ', and may: state')),
    el('p', { class: 'hint', text: 'model(st, p, params, dt) runs every step of the physics, ' + Math.round(1 / PDT) + ' times a second' + (bat ? '; charge goes from 1 to 0, and a little under past empty.' : '.') }));
  return out;
}

/* ───────── a board's firmware and header pins ───────── */
const boardRuns = f => 'Runs the ' + (f.chipName || f.chip) + ' firmware: ' + [f.outputs + ' outputs', f.encoders ? f.encoders + ' encoders' : '', 'a servo bus', f.can ? 'a CAN bus' : ''].filter(Boolean).join(', ') + '.';
function boardHeadersForm(t) {
  const as = typeof t.headers === 'string' ? TYPES_SHIPPED.boards[t.headers] : null;
  if (as) return [el('div', { class: 'hrow' }, el('span', { class: 'hint', text: 'As the ' + as.label + '\'s' }), tMore('tlib-head-own', 'Change them', () => typeSet(d => { d.headers = tCopy(as.headers); })))];
  return [...Object.entries(t.headers || {}).map(([id, m]) => tFold('head' + id, m.label || id, ...pinoutEditor(m, 'tlib-head-' + id, x => typeSet(d => { d.headers[id] = x; }), true).nodes,
      el('div', { class: 'hrow' }, UI.button({ class: 'btn sm danger', text: 'Remove', 'aria-label': 'Remove ' + (m.label || id), onclick: () => typeSet(d => { delete d.headers[id]; }) })))),
    el('div', { class: 'hrow' }, tMore('tlib-head-add', '+ Board model', () => typeSet(d => { d.headers = d.headers || {}; let n = 1; while (d.headers['model' + n]) n++; d.headers['model' + n] = { label: d.label, layout: 'sides', top: 'USB end', cols: [[], []] }; TLIB['headmodel' + n] = true; }))),
    el('p', { class: 'hint', text: PINOUT_HOW })];
}
