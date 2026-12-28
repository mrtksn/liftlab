'use strict';
// Panels: airframe editor, telemetry, traces, target & environment, header controls, persistence.

let running = true, speed = 1;

/* ───────── components ───────── */
const TAG = { motor: 'Motor', joint: 'Joint', link: 'Rod', mass: 'Mass', hang: 'Cable', latch: 'Latch', wheel: 'Wheel' };
const tagOf = c => (c.type === 'sensor' ? (sensorTypeOf(c) || {}).tag || 'Sensor' : c.type === 'joint' ? motorTypeOf(c).tag : c.type === 'latch' && c.ltype ? latchTypeOf(c).tag : c.type === 'wheel' ? wheelTypeOf(c).tag : '') || TAG[c.type];   // (a sensor's, a joint's motor's, a latch's, a wheel's: its type's, types.js)
const FD = {
  x: { label: 'X', path: ['pos', 0], hmin: -2, hmax: 2,  min: -0.6, max: 0.6, step: 0.005, u: 'm', dp: 3 },
  y: { label: 'Y', path: ['pos', 1], hmin: -2, hmax: 2,  min: -0.6, max: 0.6, step: 0.005, u: 'm', dp: 3 },
  z: { label: 'Z', path: ['pos', 2], hmin: -2, hmax: 2,  min: -0.3, max: 0.3, step: 0.005, u: 'm', dp: 3 },
  tilt: { label: 'Shaft tilt from vertical', hmax: 180,  path: ['tilt'], min: 0, max: 90, step: 1, u: '°', dp: 0 },
  az: { label: 'Tilt toward (azimuth)', path: ['az'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  prop: { label: 'Prop radius', path: ['prop'], min: 0.03, max: 0.25, hmax: 0.6, step: 0.005, u: 'm', dp: 3 },
  tmax: { label: 'Max thrust', hmax: 200,  path: ['tmax'], min: 0.5, max: 30, step: 0.5, u: 'N', dp: 1 },
  fm: { label: 'Prop efficiency (figure of merit)', path: ['fm'], min: 0.3, max: 0.85, step: 0.01, u: '', dp: 2 },
  tau: { label: 'Spin-up time constant · hidden', hmin: 0.001, hmax: 1,  path: ['tau'], min: 0.01, max: 0.2, step: 0.005, u: 'ms', dp: 0, k: 1000 },
  mass: { label: 'Mass', hmax: 50,  path: ['mass'], min: 0.01, max: 2, step: 0.01, u: 'kg', dp: 3 },
  health: { label: 'Health (thrust delivered)', path: ['health'], min: 0, max: 100, step: 1, u: '%', dp: 0 },
  tmaxC: { label: 'Temperature limit', path: ['tmaxC'], min: 60, max: 180, step: 5, u: '°C', dp: 0 },
  cool: { label: 'Cooling (1 = typical)', path: ['cool'], min: 0.2, max: 2, step: 0.05, u: '×', dp: 2 },
  failLoss: { label: 'Thrust it loses when it fails', path: ['failLoss'], min: 10, max: 90, step: 5, u: '%', dp: 0 },
  hingeAz: { label: 'Hinge axis heading', path: ['hingeAz'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  hingeEl: { label: 'Hinge axis tilt up', path: ['hingeEl'], min: -90, max: 90, step: 5, u: '°', dp: 0 },
  laz: { label: 'Points toward (azimuth)', path: ['az'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  lel: { label: 'Points up or down (−90° straight down)', path: ['el'], min: -90, max: 90, step: 5, u: '°', dp: 0 },
  lroll: { label: 'Rolled about its length', path: ['roll'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  llen: { label: 'Length', path: ['length'], min: 0.02, max: 0.6, hmax: 3, step: 0.005, u: 'm', dp: 3 },
  smass: { label: 'Mass', path: ['mass'], min: 0.001, max: 0.05, hmin: 0.0001, hmax: 1, step: 0.001, u: 'g', dp: 1, k: 1000 },
  jmass: { label: 'Mass', path: ['mass'], min: 0.002, max: 0.2, hmax: 20, step: 0.005, u: 'kg', dp: 3 },
  lx: { label: 'Size X', path: ['size', 0], min: 0.01, max: 0.5, step: 0.005, u: 'm', dp: 3 },
  ly: { label: 'Size Y', path: ['size', 1], min: 0.01, max: 0.5, step: 0.005, u: 'm', dp: 3 },
  lz: { label: 'Size Z', path: ['size', 2], min: 0.01, max: 0.5, step: 0.005, u: 'm', dp: 3 },
  radius: { label: 'Radius', path: ['radius'], min: 0.01, max: 0.25, step: 0.005, u: 'm', dp: 3 },
  length: { label: 'Length', path: ['length'], min: 0.02, max: 0.6, step: 0.005, u: 'm', dp: 3 },
  cable: { label: 'Cable length', hmax: 10,  path: ['length'], min: 0.05, max: 2, step: 0.01, u: 'm', dp: 2 },
  inc: { label: 'Incidence (leading edge up)', path: ['inc'], min: -20, max: 20, step: 0.5, u: '°', dp: 1 },
  camFov: { label: 'Field of view (horizontal)', path: ['camera', 'fov'], min: 20, max: 170, hmax: 240, step: 1, u: '°', dp: 0 },
  camW: { label: 'Picture width', path: ['camera', 'w'], min: 64, max: 1920, step: 8, u: 'px', dp: 0 },
  camH: { label: 'Picture height', path: ['camera', 'h'], min: 48, max: 1440, step: 8, u: 'px', dp: 0 },
  camFps: { label: 'Frame rate', path: ['camera', 'fps'], min: 1, max: 120, step: 1, u: 'fps', dp: 0 },
  camTilt: { label: 'Looks up or down (−90° straight down)', path: ['camera', 'tilt'], min: -90, max: 90, step: 5, u: '°', dp: 0 },
  camPan: { label: 'Looks left or right (+ left)', path: ['camera', 'pan'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  wchord: { label: 'Chord (X)', path: ['size', 0], min: 0.03, max: 0.6, hmax: 1.5, step: 0.005, u: 'm', dp: 3 },
  wspan: { label: 'Span (Y)', path: ['size', 1], min: 0.1, max: 2, hmax: 4, step: 0.01, u: 'm', dp: 2 },
  wthick: { label: 'Thickness (Z)', path: ['size', 2], min: 0.003, max: 0.08, step: 0.001, u: 'm', dp: 3 },
  wmass: { label: 'Mass', path: ['mass'], min: 0.001, max: 0.2, hmin: 0.0001, hmax: 100, step: 0.001, u: 'g', dp: 1, k: 1000 },
  lmass: { label: 'Latch mass', path: ['mass'], min: 0.005, max: 0.2, hmin: 0.0001, hmax: 100, step: 0.005, u: 'kg', dp: 3 },
  // sensors: where it sits and how it's turned (its own settings are its type's fields, types.js)
  mr: { label: 'Mount roll', path: ['mount', 0], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  mp: { label: 'Mount pitch', path: ['mount', 1], min: -90, max: 90, step: 5, u: '°', dp: 0 },
  my: { label: 'Mount yaw', path: ['mount', 2], min: -180, max: 180, step: 5, u: '°', dp: 0 },
};
const getP = (o, p) => p.reduce((a, k) => a[k], o);
function setP(o, p, v) { const last = p[p.length - 1]; p.slice(0, -1).reduce((a, k) => a[k], o)[last] = v; }
let openSet = new Set();
// How a joint is mounted: which way it swings (or turns, on and on) what it carries (see swingOf), relative to what it's on.
const swingTag = j => { if (motorTurns(j) === 'free') return 'shaft ' + axlePointing(j); const p = swingPreset(j), w = swingOf(j); return 'swings ' + (p ? p.label.toLowerCase() : `${w.swing.toFixed(0)}°`) + (Math.abs(w.lean) > 0.5 ? `, lean ${w.lean.toFixed(0)}°` : ''); };
const ROD_PRESETS = [['down', 'Straight down', 0, -90], ['fwd', 'Forward', 0, 0], ['back', 'Back', 180, 0], ['left', 'Left', 90, 0], ['right', 'Right', -90, 0], ['up', 'Straight up', 0, 90], ['custom', 'Custom direction', null, null]];
const AXLE_PRESETS = [['left', 'Left', 90, 0], ['right', 'Right', -90, 0], ['fwd', 'Forward', 0, 0], ['back', 'Back', 180, 0], ['up', 'Up', 0, 90], ['down', 'Down', 0, -90], ['custom', 'Custom direction', null, null]];
const near = (a, b) => Math.abs(((a - b + 540) % 360) - 180) < 0.5;
function presetOf(list, az, el) { const p = list.find(([k, , a, e]) => k !== 'custom' && Math.abs(el - e) < 0.5 && (Math.abs(e) > 89.5 || near(az, a))); return p ? p[0] : 'custom'; }
function axlePointing(c) { const k = presetOf(AXLE_PRESETS, c.hingeAz, c.hingeEl); return k === 'custom' ? `${c.hingeAz}° / ${c.hingeEl}°` : AXLE_PRESETS.find(p => p[0] === k)[1].toLowerCase(); }
function linkPointing(l) { const k = presetOf(ROD_PRESETS, l.az, l.el); return k === 'custom' ? `${l.az}° / ${l.el}°` : ROD_PRESETS.find(p => p[0] === k)[1].toLowerCase(); }
// A sensor's line, from its type's summary: {name} a setting as its field shows it, {name!} as it is, {?name|text} text
// when the setting is on, {preset} the preset's name, {unknown} when the controller doesn't know its mount, {pos} where.
function sensorSummary(c, pos) {
  const T = sensorTypeOf(c); if (!T) return (c.stype || c.kind) + ' (type not installed) · ' + pos;
  const field = name => (T.fields || []).find(f => f.path && f.path[0] === name);
  return String(T.summary || '{rate!} Hz{unknown} · {pos}').replace(/\{(\?)?(\w+)(!)?(?:\|([^}]*))?\}/g, (m, cond, name, raw, text) => {
    if (cond) return c[name] ? text || '' : '';
    if (name === 'pos') return pos;
    if (name === 'unknown') return c.known ? '' : ' · mount unknown';
    if (name === 'preset') { const P = T.presets, v = P && c[P.param]; return !P ? '' : v === 'custom' ? P.custom || 'Custom' : (P.choices[v] || {}).label || String(v); }
    const v = c[name], f = field(name);
    return raw || typeof v !== 'number' || !f ? String(v) : (v * (f.k || 1)).toFixed(f.dp ?? 2);
  });
}
function summary(c) {
  const on = parentOf(c), p = `(${c.pos[0].toFixed(2)}, ${c.pos[1].toFixed(2)}, ${c.pos[2].toFixed(2)})` + (on ? ` · on ${on.name}` : '');
  if (c.type === 'link') { const n = descendants(c).length; return `${Math.round(c.length * 100)} cm · ${linkPointing(c)} · carries ${n}${on ? ' · on ' + on.name : ''}`; }
  if (c.type === 'motor') return `${c.tmax.toFixed(1)} N · ${c.push ? 'pusher · ' : ''}${c.spin > 0 ? 'CCW' : 'CW'} · ${p}${c.health < 100 ? ' · ' + c.health + '%' : ''}`;
  if (c.type === 'joint') {
    const n = descendants(c).length, u = motorFace(c).unit, how = c.mode === 'manual' ? `set to ${+c.manual || 0}${/^[°%]/.test(u) ? '' : ' '}${u}` : motorTurns(c) === 'range' ? `±${jointSpan(c)}°` : 'on and on';
    return `${swingTag(c)} · ${how} · carries ${n} part${n === 1 ? '' : 's'} · ${p}`;
  }
  if (c.type === 'mass' && isWing(c)) return `${c.mass.toFixed(2)} kg wing · span ${c.size[1].toFixed(2)} m · chord ${c.size[0].toFixed(2)} m · ${(c.inc || 0).toFixed(1)}° · ${p}`;
  if (c.type === 'mass') return `${c.mass.toFixed(2)} kg ${c.battery ? 'battery' : c.camera ? 'camera' : c.model ? (PART_CATEGORIES[c.category] || 'Payload').toLowerCase() : c.shape}${c.known ? '' : ' · unknown'} · ${p}`;
  if (c.type === 'latch') { const n = descendants(c).length; return `${c.closed ? 'closed' : 'open'} at take-off · holds ${n} part${n === 1 ? '' : 's'} · reach ${+(latchSetting(c, 'reach') * 100).toFixed(1)} cm · ${p}`; }
  if (c.type === 'wheel') { const j = wheelDrive(c), { R, W } = wheelShape(c), mm = x => +(x * 1000).toFixed(1); return `${mm(2 * R)}${wheelBody(c).shape === 'ball' ? '' : ' × ' + mm(W)} mm · ${j ? 'turned by ' + j.name : wheelBody(c).shape === 'ball' ? 'rolls any way' : 'turns freely'} · ${p}`; }
  if (c.type === 'sensor') return Math.round(c.mass * 1000) + ' g · ' + sensorSummary(c, p);
  return `${c.mass.toFixed(2)} kg on ${c.length.toFixed(2)} m${c.known ? '' : ' · unknown'}`;
}
// A labelled value with a slider and a box you can type into. The slider covers the usual range;
// typed values may go further, up to hmin/hmax. `get`/`set` work in SI units, the box shows d.k × value.
// A typed value outside the limits is clamped, and a note beside the box says so for a moment. d.ends: words
// for the two ends of the slider (the scale), shown under it. d.int: whole numbers only.
// A number: a slider over the usual range, and a box where you can type anything past it (a 200 kg payload, a
// 3 m rod). Typing keeps only what makes sense physically: no zero or negative for something that must be positive
// (a mass, a size), fractions and percentages within their range (d.hard: a field whose range is real).
// A joint's swing, relative to what it's mounted on: quick picks, then the exact angle and lean.
function hingeFields(c, rerender) {
  const free = motorTurns(c) === 'free', pre = free ? AXLE_PRESETS.filter(p => p[2] != null).map(([k, label, az, el]) => ({ k, label, to: { hingeAz: az, hingeEl: el } })) : swingPresets(c), word = free ? 'Shaft points' : 'Swings';   // (one that turns on and on: where its shaft points, what is on it going along)
  const cur = free ? { k: presetOf(AXLE_PRESETS, c.hingeAz, c.hingeEl) } : swingPreset(c), seg = el('div', { class: 'seg seg-sm seg-fill', role: 'group', 'aria-label': word });
  for (const o of pre) {
    const b = UI.button( { type: 'button', 'aria-pressed': String(!!cur && cur.k === o.k), text: o.label, 'data-focus-key': `swing-${c.id}-${o.k}` });
    b.addEventListener('click', () => { if (free) pointShaft(c, jointAxis(o.to)); else setSwing(c, o.deg, 0); edited(c, 'swing'); rerender(); });
    seg.append(b);
  }
  const f = (key, label, min, max, get, set) => {
    const r = numField(`f-${c.id}-${key}`, { label, min, max, step: 1, u: '°', dp: 0 }, get, v => { set(v); edited(c, 'swing'); });
    if (!cardRefresh.has(c.id)) cardRefresh.set(c.id, []); cardRefresh.get(c.id).push(r.refresh);
    return r.node;
  };
  const top = el('div', { class: 'field stack core-f' }, el('span', { class: 'flab', text: word }), seg);
  if (free) return [top, f('swingdeg', 'Shaft heading', -180, 180, () => c.hingeAz, v => pointShaft(c, jointAxis({ hingeAz: v, hingeEl: c.hingeEl }))), f('swinglean', 'Shaft up', -90, 90, () => c.hingeEl, v => pointShaft(c, jointAxis({ hingeAz: c.hingeAz, hingeEl: v })))];
  return [top,
    f('swingdeg', 'Swing direction', -180, 180, () => swingOf(c).swing, v => setSwing(c, v)),
    f('swinglean', 'Hinge lean (cone sweep)', -80, 80, () => swingOf(c).lean, v => setSwing(c, swingOf(c).swing, v)),
    el('p', { class: 'hint', text: `Which way it swings what it carries. Relative to ${mountName(c)}: 0° swings toward ${swingRefName(c)}, and it stays that way when ${mountName(c)} moves.` })];
}
const cardRefresh = new Map();   // component id -> functions that redraw its open card's values
function slider(c, key, d = FD[key]) {   // (d: the field, when it isn't one of FD's: a sensor type's)
  const f = numField(`f-${c.id}-${key}`, d, () => getP(c, d.path), v => { setP(c, d.path, v); edited(c, key); });
  if (!cardRefresh.has(c.id)) cardRefresh.set(c.id, []); cardRefresh.get(c.id).push(f.refresh);
  return f.node;
}
// What follows from a motor's prop, thrust rating and efficiency (sim.js propOmega, kappaOf): how fast it spins at
// full thrust, its drag torque ratio κ (also its yaw), and what it costs to make half its thrust.
function propInfo(c) {
  const p = el('p', { class: 'hint derived' });
  const put = () => {
    const w = Math.pow(c.tmax / 2, 1.5) / ((c.fm || 0.6) * Math.sqrt(2 * 1.225 * Math.PI * propR(c) ** 2));
    setText(p, `At the ${designVref()} V reference (the pack's ${cfg.battery?.cells || 4}S at ${packType(cfg.battery).cell.ref} V a cell): ${Math.round(propOmega(c) * 60 / (2 * Math.PI)).toLocaleString()} rpm · torque ratio κ ${kappaOf(c).toFixed(4)} m · ${Math.round(w)} W generic hover shaft-power estimate at half thrust${c.propPhysics?.rows ? ' (use imported torque for actual power)' : ''}`);
  };
  put(); if (!cardRefresh.has(c.id)) cardRefresh.set(c.id, []); cardRefresh.get(c.id).push(put);
  return p;
}
function refreshCard(c) {
  for (const f of cardRefresh.get(c.id) || []) f();
  const s = document.querySelector(`[data-id="${c.id}"] .comp-sum`); if (s) s.textContent = summary(c);
}
// A sensor's own fields, as its type lists them: a preset choice first (the position fix's GPS, RTK …), its hints, where
// it is and, if it has axes, how it's turned; then each field: a slider, a choice, or a switch.
function sensorFields(c, T, pos, rerender) {
  const out = [], P = T.presets;
  if (P) out.push(selectF(c, P.param, P.label || 'Type', [...Object.entries(P.choices).map(([k, p]) => [k, p.label]), ['custom', P.custom || 'Custom']], () => {
    if (c[P.param] !== 'custom') Object.assign(c, sensorPresetValues(sensorTypeId(c), c[P.param])); rerender(); save();
  }));
  if (T.hint) out.push(el('p', { class: 'hint', text: T.hint }));
  if (T.posHint) out.push(el('p', { class: 'hint', text: T.posHint }));
  out.push(pos);
  if (T.axes) out.push(physF(el('div', { class: 'subgrid' }, slider(c, 'mr'), slider(c, 'mp'), slider(c, 'my'))));
  out.push(...padFields(c, rerender));
  for (const f of T.fields || []) if (!f.extra || extraOn(f.extra)) out.push(f.check ? checkF(c, f.id, f.check) : f.choices ? selectF(c, f.id, f.label, f.choices) : slider(c, f.id, f));
  return out;
}
// A part's motor, as its type lists it (motor-models.js): a joint's is chosen here, a propeller's with its wiring; the model
// of it; what a bus motor is told; its settings; what a joint does when its program stops. What a propeller motor's Physical
// model has isn't here again, nor what is set with the wiring (an ID, what a bridge leaves no choice of).
function motorFields(c, rerender) {
  const T = motorTypeOf(c), joint = c.type === 'joint', pre = `f-${c.id}-`, P = T.presets, only = (motorChip(c, T) || {}).only || {}, elsewhere = joint ? ['busId'] : Object.keys(PROP_MOTOR_SETS), out = [];
  const pick = (key, label, options, value, go) => { const s = UI.choice({ id: pre + key, options, value, commit: true, onChange: go }); out.push(el('div', { class: 'field' }, el('label', { for: s.id, text: label }), s)); return s; };
  if (joint) pick('mtype', 'Type', motorChoices(c), motorTypeId(c), v => motorSwap(c, v));
  const model = P && pick('model', P.label || 'Model', [...Object.entries(P.choices).map(([k, p]) => [k, p.label]), ['custom', 'Custom', true]], motorPresetOf(c, T), v => { motorPreset(c, v); edited(c, 'model'); rerender(); });
  if (joint && T.command.length > 1) pick('by', 'Command', T.command.map((x, i) => [i, x.label]), motorSetting(c, 'by', T), v => { Object.assign(c, { by: +v, manual: 0 }); undoKey = c.id + ':by'; doReset(); structural(); });
  const face = joint && c.mode === 'manual' ? motorFace(c, T) : null;
  const set = (k, v) => { motorSet(c, k, v); edited(c, k); if (model) model.value = motorPresetOf(c, T); };
  for (const f of T.fields || []) {
    const k = f.check ? f.id : f.path[0], get = () => motorSetting(c, k, T); if (f.extra && !extraOn(f.extra) || elsewhere.includes(k) || k in only || k === 'range' && motorTurns(c, T) === 'free') continue;
    if (f.choices) { pick(f.id, f.label, f.choices, get(), v => set(k, +v)); continue; }
    if (f.check) { out.push(checkRow(pre + f.id, f.check, !!get(), v => set(k, v))); continue; }
    const n = numField(pre + f.id, f, get, v => set(k, v)); cardRefresh.get(c.id).push(n.refresh); out.push(n.node);
    if (face) n.node.addEventListener('change', () => { const now = motorFace(c, T); if (now.lo !== face.lo || now.hi !== face.hi) rerender(); });   // (how far your own slider goes)
  }
  const stops = joint ? motorStops(c, T) : [];
  if (stops.length > 1) pick('stop', 'When its program stops', stops.map(s => [s, MOTOR_STOPS[s][0].toUpperCase() + MOTOR_STOPS[s].slice(1)]), motorStop(c, T), v => { c.stop = v; edited(c, 'stop'); });
  out.push(typeEditBtn('motors', motorTypeId(c), t => { c.mtype = t.id; undoKey = c.id + ':mtype'; }, pre + 'code'));   // (its own settings stay: the copy has the same)
  return out;
}
// A part whose type says what it does (a latch: cargo.js, a wheel: wheels.js): its type, the model of it, where it is, its type's settings, its code
const TYPED = { latch: { table: 'latches', key: 'ltype', of: latchTypeOf, get: latchSetting, swap: latchSwap }, wheel: { table: 'wheels', key: 'wtype', of: wheelTypeOf, get: wheelSetting, swap: wheelSwap } };
function typedFields(c, ...place) {
  const K = TYPED[c.type], T = K.of(c), pre = `f-${c.id}-`, out = [], pick = (key, label, o) => { const n = UI.choice({ id: pre + key, commit: true, ...o }); out.push(el('div', { class: 'field' }, el('label', { for: n.id, text: label }), n)); return n; };
  const anew = key => { undoKey = c.id + ':' + key; doReset(); structural(); };
  pick(K.key, 'Type', { options: Object.values(TYPES[K.table]).map(t => [t.id, t.label]), value: T.id, onChange: id => { K.swap(c, id); anew(K.key); } });
  const P = T.presets, now = () => typePresetOf(T, k => K.get(c, k, T)), model = P && pick('model', P.label || 'Model', { options: [...Object.entries(P.choices).map(([k, p]) => [k, p.label]), ['custom', 'Custom', true]], value: now(), onChange: v => { motorPreset(c, v, T); anew('model'); } });
  out.push(el('p', { class: 'hint', text: T.note || '' }), ...place);
  for (const f of T.fields || []) {
    const k = f.check ? f.id : f.path[0], get = () => K.get(c, k, T), set = v => { c[k] = v; edited(c, k); if (model) model.value = now(); };
    if (f.check) out.push(checkRow(pre + f.id, f.check, !!get(), set));
    else if (f.choices) pick(f.id, f.label, { options: f.choices, value: get(), onChange: v => set(+v) });
    else { const n = numField(pre + f.id, f, get, set); cardRefresh.get(c.id).push(n.refresh); out.push(n.node); }
  }
  out.push(typeEditBtn(K.table, T.id, t => { c[K.key] = t.id; undoKey = c.id + ':' + K.key; }, pre + 'code'));   // (its own settings stay: the copy has the same)
  return out;
}
// What you set a joint to yourself: an angle, a speed, how hard it pushes
function manualField(c) {
  const F = motorFace(c), word = { '°': 'Angle', rpm: 'Speed', 'N·m': 'Torque' }[F.unit] || (motorCommand(c).unit === 'µs' ? 'Speed' : 'Power');
  const n = numField(`f-${c.id}-manual`, { label: word + ' (set by you)', min: F.lo, max: F.hi, hard: true, step: F.step, u: F.unit, dp: F.step < 0.1 ? 2 : F.step < 1 ? 1 : 0 }, () => clamp(+c.manual || 0, F.lo, F.hi), v => { c.manual = v; edited(c, 'manual'); });
  cardRefresh.get(c.id).push(n.refresh); return n.node;
}
// Where a motor or a joint is wired, in a line: it opens its wiring (Computers)
function wiringRow(c) {
  const go = UI.button({ class: 'btn sm wiring-go', id: `f-${c.id}-wiring`, title: 'Its board, its driver and its pins', onclick: () => { bench.want = true; compFocus({ kind: 'device', id: c.id }); } });
  const put = () => { const w = partWired(computers(), cfg.comps, c); setText(go, w.b ? w.b.name + ' · ' + w.text : 'No board'); go.classList.toggle('bad', !w.ok); };
  put(); cardRefresh.get(c.id).push(put);
  return el('div', { class: 'field' }, el('label', { for: go.id, text: 'Wiring' }), go);
}
function checkRow(id, label, on, set) {
  const i = UI.input({ type: 'checkbox', id }); i.checked = on; i.addEventListener('change', () => set(i.checked));
  return el('label', { class: 'check', for: id }, i, label);
}
function selectF(c, key, label, opts, onchg) {
  const id = `f-${c.id}-${key}`; const s = UI.select( { id });
  for (const [v, t] of opts) { const o = el('option', { value: v, text: t }); if (String(c[key]) === String(v)) o.selected = true; s.append(o); }
  s.addEventListener('change', () => { const v = s.value; c[key] = v === 'true' ? true : v === 'false' ? false : isNaN(+v) ? v : +v; edited(c, key); if (onchg) onchg(); });
  return el('div', { class: 'field' }, el('label', { for: id, text: label }), s);
}
const checkF = (c, key, label, on = !!c[key]) => checkRow(`f-${c.id}-${key}`, label, on, v => { c[key] = v; edited(c, key); });
// Fields that are the part's physical properties (where it sits and how it's turned, its mass, size, shape and drag)
// are marked phys-f: Computers keeps them behind Edit physical properties, with what's particular to the part (a
// camera's picture, a sensor's rate and noise, a draw) always in view. Airframe shows them all.
const physF = n => { if (n && n.classList) n.classList.add('phys-f'); return n; };
function compBody(c, only) {   // only: 'part' (its own settings) or 'phys' (its physical properties), or everything
  if (!only) cardRefresh.set(c.id, []); else if (!cardRefresh.has(c.id)) cardRefresh.set(c.id, []);   // (a half keeps the other half's refreshers)
  const b = el('div', { class: 'comp-body' });
  const nid = `f-${c.id}-name`; const ni = UI.input( { type: 'text', id: nid, value: c.name, maxlength: '60' });
  ni.addEventListener('input', () => { c.name = ni.value || tagOf(c); document.querySelector(`[data-id="${c.id}"] .comp-name`).textContent = c.name; buildActRows(); save(); });
  b.append(el('div', { class: 'field' }, el('label', { for: nid, text: 'Name' }), ni));
  // Attached to: the frame, or any joint that isn't this part or below it.
  const holders = partMountOptions(c);
  const aid = `f-${c.id}-parent`, asel = UI.select( { id: aid });
  for (const [v, t] of holders) { const o = el('option', { value: v, text: t }); if (String(c.parent ?? '') + (c.parentPoint ? '|' + c.parentPoint : '') === v) o.selected = true; asel.append(o); }
  asel.addEventListener('change', () => { partChooseMount(c, asel.value); if (c.type === 'hang') reseatPend(c); structural(); });
  b.append(physF(el('div', { class: 'field' }, el('label', { for: aid, text: 'Attached to' }), asel)));
  const own = partOwnMountField(c); if (own) { own.classList.add('core-f'); b.append(physF(own)); }
  const pos = physF(el('div', { class: 'subgrid' }, slider(c, 'x'), slider(c, 'y'), slider(c, 'z')));
  if (parentOf(c) || isHolder(c)) b.append(el('p', { class: 'hint phys-f', text: 'Positions are body axes with every joint at 0°; the joints above a part carry it from there. Moving or turning a joint or rod carries what\'s on it.' }));
  const presetSel = (list, kAz, kEl, label) => {   // quick directions, with the exact angles below
    const id = `f-${c.id}-${kAz}-preset`, sel = UI.select( { id }), cur = presetOf(list, c[kAz], c[kEl]);
    for (const [k, t] of list) { const o = el('option', { value: k, text: t }); if (k === cur) o.selected = true; sel.append(o); }
    sel.addEventListener('change', () => { const p = list.find(x => x[0] === sel.value); if (p[2] == null) return; c[kAz] = p[2]; c[kEl] = p[3]; edited(c, kAz); rerender(); });
    return el('div', { class: 'field' }, el('label', { for: id, text: label }), sel);
  };
  const spinSel = () => selectF(c, 'spin', 'Spin, facing the prop', [[1, 'CCW'], [-1, 'CW']]);
  const pushSel = () => selectF(c, 'push', 'Prop', [['false', 'Pulls (tractor)'], ['true', 'Pushes (pusher)']], rerender);
  const rerender = () => keepFocus(() => { for (const n of document.querySelectorAll(`[data-id="${c.id}"]`)) n.replaceWith(compCard(c, n.dataset.only ? { only: n.dataset.only, bare: true } : undefined)); moreSync(); });
  if (c.type === 'motor') {
    b.append(el('span', { class: 'lbl', text: 'Placement' }), pos, slider(c, 'tilt'), slider(c, 'az'),
      el('span', { class: 'lbl', text: 'Motor and prop' }), slider(c, 'tmax'), slider(c, 'prop'), spinSel(), pushSel(), selectF(c, 'pitch', 'Blade pitch', [['fixed', 'Fixed: speed sets thrust'], ['collective', 'Collective: governed speed, pitch sets thrust']]), slider(c, 'tau'), slider(c, 'fm'), propInfo(c),
      el('span', { class: 'lbl', text: 'Mass and health' }), slider(c, 'mass'), slider(c, 'health'), checkF(c, 'healthKnown', 'Controller knows the health'),
      el('span', { class: 'lbl', text: 'Heat, sensing and failure' }),
      ...Object.entries(motorTypeOf(c).sensors || {}).map(([k, s]) => checkF(c, k, s.label)),
      slider(c, 'tmaxC'), slider(c, 'cool'), checkF(c, 'failHeat', 'Overheating damages it'),
      selectF(c, 'failMode', 'When it fails', [['stop', 'It stops'], ['loss', 'It loses thrust']], rerender));
    if (c.failMode === 'loss') b.append(slider(c, 'failLoss'));
    { const own = motorFields(c, rerender); if (own.length) b.append(el('span', { class: 'lbl', text: motorTypeOf(c).label }), ...own); }
    b.append(el('span', { class: 'lbl core-f', text: 'Connection' }), wiringRow(c));
    b.append(el('p', { class: 'hint', text: 'To spin it alone: Motor test, in the Flight tab.' }));
    b.append(el('p', { class: 'hint', text: 'It heats from the current in its windings and cools faster with the prop spinning. Past its limit its magnet weakens for good; 35 °C past it, it fails the way you set here. You can also break it from the Health panel while flying. A temperature sensor shows its heat in the Health panel.' }),
      el('p', { class: 'hint', text: 'The shaft points from the motor to the prop. A puller\'s thrust points along it, toward the prop; a pusher\'s prop is pitched the other way, so its thrust points back toward the motor and it blows air away past the prop. The motor, ESC and prop are simulated from these: prop speed, current and torque, spin-up and spin-down, the throttle curve and the battery sag all follow. Hidden values are real hardware traits the controller isn\'t told. Learning measures them.' }));
  } else if (c.type === 'joint') {
    const carried = descendants(c), T = motorTypeOf(c);
    b.append(el('p', { class: 'hint', text: carried.length ? 'Carries: ' + carried.map(x => x.name).join(', ') + '.' : 'Nothing is attached yet. Set a part\'s "Attached to" to this joint.' }));
    b.append(el('span', { class: 'lbl', text: 'Pivot' }), pos, el('span', { class: 'lbl', text: motorTurns(c) === 'free' ? 'Turn' : 'Swing' }), ...hingeFields(c, rerender),
      el('span', { class: 'lbl', text: 'Motor' }), ...motorFields(c, rerender), slider(c, 'jmass', { ...FD.jmass, max: Math.max(FD.jmass.max, 2 * T.mass) }), selectF(c, 'failMode', 'When it fails', [['jam', 'It jams where it is'], ['limp', 'It goes limp']]),
      ...('heatCapacity' in T.params ? [checkF(c, 'failHeat', 'Overheating breaks it', c.failHeat !== false)] : []),
      el('p', { class: 'hint', text: 'Its speed is without a load: under one it runs slower, and enough of it holds it off its target (its stall torque). Hidden values are traits the controller isn\'t told. Learning measures them.' }),
      el('span', { class: 'lbl', text: 'Control' }), selectF(c, 'mode', 'Moved by', [['auto', 'The program'], ['manual', 'Me, in the simulator']], rerender));
    if (c.mode === 'manual') b.append(manualField(c));
    b.append(wiringRow(c));
  } else if (c.type === 'link') {
    const carried = descendants(c);
    b.append(el('p', { class: 'hint', text: carried.length ? 'At its far end: ' + carried.map(x => x.name).join(', ') + '.' : 'A stick or lever. Attach parts to it (drag them onto it in the list) and they ride at its far end.' }),
      el('span', { class: 'lbl', text: 'Base' }), pos, presetSel(ROD_PRESETS, 'az', 'el', 'Points'), slider(c, 'laz'), slider(c, 'lel'), slider(c, 'lroll'), slider(c, 'llen'), slider(c, 'mass'), ...partMadeFields(c, rerender),
      checkF(c, 'known', 'Controller knows this rod\'s mass'));
  } else if (c.type === 'mass') {
    if (c.model) { const m = physF(partModelFields(c)); m.classList.add('core-f'); b.append(physF(slider(c, 'mass')), pos, m); }
    else b.append(physF(selectF(c, 'aero', 'In the air', [['prism', 'Prism: blunt (drag)'], ['wing', 'Wing: lift and drag']], () => { if (c.aero === 'wing') c.shape = 'box'; edited(c, 'shape'); rerender(); })));
    if (!c.model && isWing(c)) b.append(slider(c, 'mass'), pos, el('div', { class: 'subgrid' }, slider(c, 'wchord'), slider(c, 'wspan'), slider(c, 'wthick')), slider(c, 'inc'),
      el('p', { class: 'hint', text: 'Chord along X (the leading edge forward), span along Y. It lifts as the air meets it at an angle, stalls past about 15°, and catches the wind and the rotors\' wash (the Wing lift and drag formula). On a servo set by you, it is a flap, a tilting wing or an air brake. The flight computers aren\'t told about it: to them it\'s an oddly shaped body.' }));
    else if (!c.model) {
      b.append(physF(selectF(c, 'shape', 'Shape', [['box', 'Box'], ['sphere', 'Sphere'], ['cylinder', 'Cylinder (vertical)']], rerender)), physF(slider(c, 'mass')), pos);
      if (c.shape === 'box') b.append(physF(el('div', { class: 'subgrid' }, slider(c, 'lx'), slider(c, 'ly'), slider(c, 'lz'))));
      else if (c.shape === 'sphere') b.append(physF(slider(c, 'radius'))); else b.append(physF(slider(c, 'radius')), physF(slider(c, 'length')));
    }
    b.append(...partMadeFields(c, rerender).map(physF));
    {   // electronics are listed (and drawn apart) in the Computers tab; anything else here
      const id = `f-${c.id}-elec`, i = UI.input({ type: 'checkbox', id }); i.checked = partIsElec(c);
      i.addEventListener('change', () => { c.elec = i.checked; undoKey = c.id + ':elec'; structural(); if (typeof renderComputers === 'function') renderComputers(true); });
      b.append(el('label', { class: 'check', for: id }, i, 'Electronics: listed in Computers, not Airframe'));
    }
    b.append(physF(checkF(c, 'known', 'Controller knows this mass')), checkF(c, 'battery', 'It\'s a battery: it powers the drone'),
      c.battery ? el('p', { class: 'hint', text: 'It powers the drone while it\'s on board and connected (Computers → Power). With no battery connected, or the last one dropped from a latch, the motors stop and the boards go dark until the next reset.' }) : '');
    {   // a camera on it: its picture shows in a corner of the view (onboard-cam.js)
      const id = `f-${c.id}-camera`, i = UI.input({ type: 'checkbox', id }); i.checked = !!c.camera;
      i.addEventListener('change', () => { if (i.checked) c.camera = { ...CAMERA_DEFAULTS }; else delete c.camera; edited(c, 'camera'); rerender(); });
      b.append(el('label', { class: 'check', for: id }, i, 'It carries a camera: show its picture on the view'));
      if (c.camera) {   // the lens: normal, or a fisheye (its projection)
        const lid = `f-${c.id}-camLens`, ls = UI.select({ id: lid }, ...Object.entries(CAMERA_LENSES).map(([k, t]) => el('option', { value: k, text: t })));
        ls.value = cameraSpec(c).lens;
        ls.addEventListener('change', () => { c.camera.lens = ls.value; if (ls.value === 'rect' && c.camera.fov > 170) c.camera.fov = 170; else if (ls.value !== 'rect' && (c.camera.fov ?? 90) <= 120) c.camera.fov = 160;   /* (a fisheye starts wide, as they are) */ edited(c, 'camera'); rerender(); });
        b.append(el('div', { class: 'field' }, el('label', { for: lid, text: 'Lens' }), ls));
      }
      if (c.camera) b.append(slider(c, 'camFov'), el('div', { class: 'subgrid' }, slider(c, 'camW'), slider(c, 'camH'), slider(c, 'camFps')), slider(c, 'camTilt'), slider(c, 'camPan'),
        el('p', { class: 'hint', text: 'It looks along the part\'s forward (+X) axis, turned by the angles above; the picture\'s top is the part\'s up. The view draws it at this resolution and frame rate (Settings → Onboard camera; ⇄ switches between cameras). A fisheye lens bends straight lines as the real one does and can see past 180°. Exposure and the video link\'s delay are not simulated.' }), ...(only === 'part' ? [] : cameraSourceFields(c, () => edited(c, 'camera'), rerender)));
    }
  } else if (c.type === 'latch') {
    const held = descendants(c);
    b.append(el('p', { class: 'hint', text: held.length ? 'Holds: ' + held.map(x => x.name).join(', ') + '. Opened in flight, all of it falls away together.' : 'Nothing hangs from it yet: drag a part onto it (a mass, a cable payload, an arm, even a motor or the battery), or pick something up in flight.' }),
      ...typedFields(c, pos), checkF(c, 'closed', 'Closed at take-off'), slider(c, 'lmass'));
  } else if (c.type === 'wheel') {
    const by = wheelDrive(c), ball = wheelBody(c).shape === 'ball';
    b.append(...typedFields(c, by ? el('p', { class: 'hint core-f', text: 'Turned by ' + by.name + '.' }) : ball ? '' : presetSel(AXLE_PRESETS, 'hingeAz', 'hingeEl', 'Axle points'), pos, ...(by || ball ? [] : [slider(c, 'hingeAz', { ...FD.hingeAz, label: 'Axle heading' }), slider(c, 'hingeEl', { ...FD.hingeEl, label: 'Axle tilt up' })])), slider(c, 'wmass'));
  } else if (c.type === 'sensor') {
    const T = sensorTypeOf(c);
    if (T) {
      b.append(...sensorFields(c, T, pos, rerender));
      if (T.model && (c.kind === 'dev' || typeSource('sensors', sensorTypeId(c)) !== 'builtin')) b.append(sensorReadout(c));   // (a model of your own, or a device: what it reads now, or why not)
    } else b.append(el('p', { class: 'hint bad core-f', text: 'Its type (' + (c.stype || c.kind) + ') isn\'t installed: add it to the library to edit it.' }), pos);
    b.append(physF(slider(c, 'smass')), physF(checkF(c, 'known', T && T.known || 'Controller knows the position')));
  } else {
    b.append(el('p', { class: 'hint', text: 'Attachment point:' }), pos, slider(c, 'cable'), slider(c, 'mass'), checkF(c, 'known', 'Controller knows the static load'));
  }
  if (typeof flightPhysicsFields === 'function') {   // (a draw is the part's own, outside the physical model; a joint has the rest in its motor's settings)
    const fp = physF(flightPhysicsFields(c)); if (c.type !== 'joint') b.append(fp);
    if (fp.deviceDraw && (['mass', 'sensor'].includes(c.type) || c.type === 'joint' && c.deviceW > 0)) b.insertBefore(fp.deviceDraw, c.type === 'joint' ? null : fp);
  }
  if (c.type === 'motor' && (flightMotor(c).kind !== 'generic' || c.propPhysics?.rows)) {
    for (const key of ['tmax', 'tau']) b.querySelectorAll(`[id^="f-${c.id}-${key}"]`).forEach(input => { input.disabled = true; input.title = 'Derived by the fixed physical model'; });
  }
  { const m = physF(partMassFields(c)); if (c.model) m.classList.add('core-f'); b.append(m); }   // (an imported model's mounting points are set as it goes on: in view)
  partTagCore(c, b);
  if (!only && b.querySelector(':scope>.more-f')) b.append(el('div', { class: 'core-f dactions' }, moreButton(() => ({ tag: tagOf(c), name: c.name }), () => [...document.querySelectorAll(`[data-id="${c.id}"]`)], 'more-' + c.id)));
  // Computers splits it: its own settings in view ('part', with every detailed one for the dialog), its core
  // physical ones behind Edit physical properties ('phys')
  if (only) for (const n of [...b.children]) { const phys = n.classList.contains('phys-f'), more = n.classList.contains('more-f'); if (only === 'phys' ? !phys || more : phys && !more) n.remove(); }
  return b;
}
// What a part's card keeps in view: the fields named here (a sensor's, a motor's: those its type marks core), and anything marked
// core-f. The rest is marked more-f, for Detailed settings (ui-components.js MORE).
const PART_CORE = {
  motor: 'parent x y z tilt az tmax prop spin model wiring',
  joint: 'parent x y z mtype model by mode manual wiring',
  link: 'parent x y z az llen mass',
  mass: 'parent aero shape mass x y z lx ly lz radius length wchord wspan wthick inc battery camera',
  latch: 'parent ltype model x y z closed',
  wheel: 'parent wtype model x y z hingeAz',
  hang: 'parent x y z cable mass',
  sensor: 'parent x y z mr mp my smass',
};
function partTagCore(c, b) {
  const T = c.type === 'sensor' ? sensorTypeOf(c) : ['motor', 'joint'].includes(c.type) ? motorTypeOf(c) : TYPED[c.type] ? TYPED[c.type].of(c) : null;
  const keys = new Set(['name', ...(PART_CORE[c.type] || '').split(' '), ...(T ? [...(T.fields || []).filter(f => f.core).map(f => f.id), ...(T.presets?.param ? [T.presets.param] : [])] : [])]);
  const pre = `f-${c.id}-`, keyOf = id => id.startsWith(pre) ? id.slice(pre.length).split('-')[0] : null;
  for (const n of b.children) {
    if (n.classList.contains('core-f') || n.classList.contains('more-f') || n.classList.contains('lbl')) continue;
    const ids = [n, ...n.querySelectorAll('[id]')].map(x => x.id).filter(Boolean);
    n.classList.add(ids.some(id => keys.has(keyOf(id))) ? 'core-f' : 'more-f');
  }
  // a heading goes with what it heads: in view over its core fields (the dialog shows them all, under it), else only there
  for (const h of [...b.querySelectorAll(':scope>.lbl')]) {
    const group = []; for (let n = h.nextElementSibling; n && !n.classList.contains('lbl'); n = n.nextElementSibling) group.push(n);
    const core = group.some(n => n.classList.contains('core-f')), more = group.find(n => n.classList.contains('more-f'));
    h.classList.add(core || !more ? 'core-f' : 'more-f'); if (!core && more) h.classList.toggle('phys-f', more.classList.contains('phys-f'));
  }
}
function compCard(c, opt) {
  if (opt && opt.only) {   // half of the editor, without its header (Computers: the row above already names it)
    const card = UI.card({ class: 'comp open bare', 'data-id': c.id, 'data-only': opt.only }, el('span', { class: 'comp-name', hidden: true, text: c.name }), compBody(c, opt.only));
    return card;
  }
  const open = openSet.has(c.id);
  const head = UI.button( { class: 'comp-head', type: 'button', 'aria-expanded': String(open), 'data-focus-key': 'head-' + c.id }, el('span', { class: 'tag ui-tag tag-' + c.type, text: tagOf(c) }), el('span', { class: 'comp-name', text: c.name }), el('span', { class: 'comp-sum', text: summary(c) }));
  const del = UI.button( { class: 'icon-btn', type: 'button', 'aria-label': 'Remove ' + c.name, title: 'Remove', text: '×', 'data-focus-key': 'del-' + c.id });
  del.addEventListener('click', () => {   // parts on a removed joint move to what the joint was on
    for (const x of cfg.comps) if (x.parent === c.id) x.parent = c.parent ?? null;
    cfg.comps = cfg.comps.filter(x => x !== c); openSet.delete(c.id); structural();
  });
  const selected = typeof edit !== 'undefined' && edit.sel === c.id;
  const grip = el('span', { class: 'grip', title: 'Drag onto a joint or rod to attach', 'aria-hidden': 'true', text: '⠿' });
  const top = el('div', { class: 'comp-top', draggable: 'true' }, grip, head, del);
  top.addEventListener('dragstart', e => { dragId = c.id; e.dataTransfer.effectAllowed = 'move'; e.dataTransfer.setData('text/plain', String(c.id)); requestAnimationFrame(() => top.closest('.comp').classList.add('dragging')); });
  top.addEventListener('dragend', () => { dragId = null; document.querySelectorAll('.dragging,.drop-ok').forEach(x => x.classList.remove('dragging', 'drop-ok')); });
  const card = UI.card( { class: 'comp' + (open ? ' open' : '') + (selected ? ' sel' : ''), 'data-id': c.id }, top, open ? compBody(c) : null);
  UI.bindDisclosure(head,card.querySelector('.comp-body'),{open,beforeToggle:()=>{
    if(typeof editMode!=='undefined' && editMode && edit.sel!==c.id){edit.refocus=true;selectComp(c.id);return false;}
  },onToggle:next=>{openSet.clear();if(next)openSet.add(c.id);renderComps();}});
  // a servo or rod: a drop target, and the twisty that folds what it carries (here, so a re-rendered card keeps them)
  if (isHolder(c)) dropTarget(card, c);
  const kids = childrenOf(c);
  if (kids.length) {
    const folded = foldSet.has(c.id);
    const tw = UI.button( { class: 'twisty', type: 'button', 'aria-expanded': String(!folded), title: folded ? 'Show what it carries' : 'Hide what it carries', 'aria-label': (folded ? 'Show what ' : 'Hide what ') + c.name + ' carries', text: folded ? `▸ ${kids.length}` : '▾', 'data-focus-key': 'tw-' + c.id });
    tw.addEventListener('click', () => { folded ? foldSet.delete(c.id) : foldSet.add(c.id); renderComps(); });
    top.prepend(tw);
  }
  return card;
}
let foldSet = new Set();
let dragId = null;
function dropTarget(elm, holder) {   // accept a dragged part if it may be attached here
  const ok = () => { const c = compById(dragId); return c && (holder ? canAttach(c, holder) : !!parentOf(c)); };
  elm.addEventListener('dragover', e => { if (!ok()) return; e.preventDefault(); e.stopPropagation(); elm.classList.add('drop-ok'); });
  elm.addEventListener('dragleave', () => elm.classList.remove('drop-ok'));
  elm.addEventListener('drop', e => {
    elm.classList.remove('drop-ok'); if (!ok()) return; e.preventDefault(); e.stopPropagation();
    const c = compById(dragId); dragId = null; attachTo(c, holder); if (c.type === 'hang') reseatPend(c);
    if (holder) foldSet.delete(holder.id); structural();
  });
}
function renderComps() { keepFocus(renderComps1); }
function renderComps1() {
  const L = $('#compList'); L.textContent = '';
  // The parts as a tree: the frame at the root, each servo or rod followed by what it carries. Drag a part
  // onto a servo or rod to attach it there, or onto Frame to take it off.
  const fOpen = openSet.has('frame');
  const fHead = UI.button({ class: 'comp-head', type: 'button', 'aria-expanded': String(fOpen), 'data-focus-key': 'head-frame', id: 'frameHead', title: 'The frame: its shape, size and mass. Drop a part here to take it off a joint or rod.' },
    el('span', { class: 'tag ui-tag tag-frame', text: 'Frame' }), el('span', { class: 'comp-name', text: frameWing() ? 'Frame (wing)' : 'Frame' }), el('span', { class: 'comp-sum', id: 'frameSum', text: frameSummary() }));
  fHead.addEventListener('click', () => { const open = openSet.has('frame'); openSet.clear(); if (!open) openSet.add('frame'); renderComps(); });
  frameShapeBox.hidden = !fOpen; if (fOpen) { renderFrameShape(); frameMassField.refresh(); }   // (as the design is now: its arms go out to the motors)
  const frameRow = UI.card({ class: 'comp frame-card' + (fOpen ? ' open' : ''), 'data-drop': 'frame' }, el('div', { class: 'comp-top' }, fHead), frameShapeBox);
  dropTarget(frameRow, null); L.append(frameRow);
  const put = (c, box) => {
    const node = el('div', { class: 'node' }), card = compCard(c), kids = childrenOf(c);
    node.append(card); box.append(node);
    if (kids.length && !foldSet.has(c.id)) { const kb = el('div', { class: 'kids' }); node.append(kb); for (const k of kids) put(k, kb); }
  };
  const top = el('div', { class: 'kids root' }); L.append(top);
  for (const c of cfg.comps.filter(x => !parentOf(x) && !partIsElec(x))) put(c, top);
  // The electronics (boards, batteries, sensors, converters, cables) are in the Computers tab, with the 3D view on them.
  const elec = cfg.comps.filter(partIsElec);
  if (elec.length) {
    const g = elec.reduce((m, c) => m + (c.mass || 0), 0), names = elec.slice(0, 4).map(c => c.name).join(', ') + (elec.length > 4 ? '…' : '');
    const go = UI.button({ class: 'comp-head elec-link', type: 'button', id: 'elecLink', title: 'Boards, batteries, sensors and wiring are managed in the Computers tab' },
      el('span', { class: 'tag ui-tag tag-sensor', text: 'Elec' }), el('span', { class: 'comp-name', text: elec.length + ' electronic part' + (elec.length === 1 ? '' : 's') + ' → Computers' }), el('span', { class: 'comp-sum', text: Math.round(g * 1000) + ' g · ' + names }));
    go.addEventListener('click', () => { if (typeof compFocus === 'function') { bench.want = true; UI_PANELS.select('form'); } });
    L.append(UI.card({ class: 'comp elec-row' }, el('div', { class: 'comp-top' }, go)));
  }
  const air = cfg.comps.filter(x => !partIsElec(x)), na = actuators().length, nj = joints().length, nw = wheels().length, s = (n, w) => `${n} ${w}${n === 1 ? '' : 's'}`;
  $('#compCount').textContent = [s(na, 'motor'), s(nw, 'wheel'), s(nj, 'joint'), `${air.length - na - nj - nw} other`, `${elec.length} electronic`].filter(t => !t.startsWith('0 ')).join(' · ');   // (what there is)
}
function edited(c, key) {
  if (c.type === 'mass' && c.battery && key === 'mass') {
    c.batteryAutoMass = false; const checkbox = document.getElementById(`physics-${c.id}-auto`); if (checkbox) checkbox.checked = false;
  }
  if (c.material?.auto && key === 'mass') { materialAuto(c, false); const box = document.getElementById(`f-${c.id}-matauto`); if (box) box.checked = false; }   // (a mass set by hand stays)
  undoKey = `${c.id}:${key}`;   // repeated edits to the same field (a slider or handle drag) are one undo step
  const P = c.type === 'sensor' && (sensorTypeOf(c) || {}).presets;   // (a setting a preset fills, changed: no longer that preset)
  if (P && c[P.param] !== 'custom' && (sensorTypeOf(c).fields || []).some(f => f.id === key && f.preset)) {
    c[P.param] = 'custom'; const q = document.getElementById(`f-${c.id}-${P.param}`); if (q) q.value = 'custom';
  }
  if (isHolder(c)) carryAlong(c);
  recomputeProps(); if (c.type === 'hang' && (key === 'cable' || key === 'x' || key === 'y' || key === 'z')) reseatPend(c);
  if (c.type === 'motor' && (key === 'prop' || key === 'tmax' || key === 'fm') || c.material?.auto) refreshCard(c);
  if (c.type === 'motor' && key === 'prop' && !c.propPhysics?.rows) {
    const area = document.querySelector(`[data-id="${c.id}"] textarea[aria-label="Measured fixed-pitch prop data"]`);
    if (area) { area.value = ''; const status = area.parentElement.querySelector('[role="status"]'); if (status) status.textContent = 'No imported data. Generic model in use.'; }
  }
  const s = document.querySelector(`[data-id="${c.id}"] .comp-sum`); if (s) s.textContent = summary(c);
  cPts = contactPoints(); rebuildDrone(); refreshEnvelope(); renderMass(); save();
  if (typeof edit !== 'undefined' && editMode && edit.sel === c.id && c.type === 'joint') updateEditMsg();   // keep the edit bar's servo tools in step
}
// Last seen place of every servo and rod, so editing one carries what's on it along.
const holderSnap = new WeakMap();
function snapHolder(c) { if (isHolder(c)) holderSnap.set(c, { pos: c.pos.slice(), dir: c.type === 'link' ? linkDir(c) : null, F: partRot(c), len: c.length }); }
function carryAlong(c) {
  const s0 = holderSnap.get(c); if (!s0) { snapHolder(c); return; }
  const d = sub(c.pos, s0.pos);
  if (nrm(d) > 1e-9) shiftSubtree(c, d);
  if (c.type === 'link') {
    const dir = linkDir(c);
    const F = rodFrameOf(c); if (F.some((v, i) => Math.abs(v - s0.F[i]) > 1e-9)) rotateSubtree(c, m3m(F, m3T(s0.F)), c.pos);   // what's on it keeps its place and angle relative to the rod
    if (Math.abs(c.length - s0.len) > 1e-9) for (const x of childrenOf(c).filter(x => !x.parentPoint || x.parentPoint === 'tip' && !c.points)) { const d = scl(dir, c.length - s0.len); x.pos = add(x.pos, d); shiftSubtree(x, d); }
  }
  if (c.type !== 'link' && s0.F) { const F = partRot(c); if (F.some((v, i) => Math.abs(v - s0.F[i]) > 1e-9)) rotateSubtree(c, m3m(F, m3T(s0.F)), c.pos); }
  snapHolder(c); for (const k of descendants(c)) snapHolder(k);
  for (const k of descendants(c)) { refreshCard(k); if (k.type === 'hang') reseatPend(k); }
}
function structural() {
  for (const c of cfg.comps) snapHolder(c); recomputeProps(); cPts = contactPoints(); rebuildDrone(); renderComps(); buildActRows(); refreshEnvelope(); renderMass(); save(); }
// Add a part of a kind, where place says (place-ui.js): { on: a holder } on a servo, rod or latch, { above: a part }
// between that part and what it hangs on, or nothing: on the frame, at a default place.
function addComp(type, place = null) {
  const n = cfg.comps.filter(c => c.type === type).length + 1; let c, root = null;
  if (type === 'motor') c = mkMotor('Motor ' + n, 0.3, 0, 0.02);
  else if (type === 'link') c = mkLink('Rod ' + (links().length + 1), 0, 0, -0.03);
  else if (type === 'joint') c = mkJoint('Joint ' + (joints().length + 1), -0.3, 0, 0.02, { hingeAz: 90 });
  else if (type === 'tilt') { const k = joints().length + 1, pr = mkServoMotor('Rotor ' + k, -0.3, 0, 0.02, { hingeAz: 90 }); cfg.comps.push(pr[0]); c = pr[1]; root = pr[0]; }
  else if (type === 'mass') c = mkMass('Mass ' + n, 0.1, 0, -0.04, { mass: 0.15 });
  else if (type === 'battery') { const k = cfg.comps.filter(x => x.type === 'mass' && x.battery).length; c = mkMass(k ? 'Battery ' + (k + 1) : 'Battery', 0, 0, -0.035, { battery: true, mass: 0.18, size: [0.1, 0.04, 0.03] }); }
  else if (type === 'hang') c = mkHang('Cable ' + n, 0, 0, -0.03);
  else if (type === 'latch') c = mkLatch('Latch ' + n, 0, 0, -0.04);
  else if (['drive', 'wheel', 'caster'].includes(type)) { const on = (place || {}).on, w = wheelNew(type === 'drive' && on?.type === 'joint' && (motorTurns(on) === 'free' || wheelSpin(on) >= 0) ? 'wheel' : type); ({ c, j: root } = w); if (root) cfg.comps.push(root); }   // (on a motor that turns on and on: only the wheel)
  else if (type === 'wing') c = mkMass('Wing ' + (cfg.comps.filter(x => isWing(x)).length + 1), 0, 0, 0.06, { shape: 'box', size: [0.1, 0.7, 0.01], mass: 0.06, aero: 'wing', inc: 6 });
  else {
    const T = sensorType(type); if (!T) return null;   // (a sensor type's id: where its type says it goes at first)
    const k = cfg.comps.filter(x => x.type === 'sensor' && sensorTypeId(x) === type).length + 1;
    c = mkSensor(type, T.label + ' ' + k, ...(T.place || [0, 0, 0.01]));
  }
  cfg.comps.push(c); placeNew(root || c, place);
  openSet.clear(); openSet.add(c.id); for (let p = parentOf(c); p; p = parentOf(p)) foldSet.delete(p.id);   // (open, and what it's on unfolded)
  structural();
  if (partIsElec(c) && typeof compFocus === 'function' && $('#paneForm').hidden) { compFocus(benchViewOf('part:' + c.id) || (c.battery ? { kind: 'power', id: c.id } : c.type === 'sensor' ? { kind: 'device', id: c.id } : { kind: 'part', id: c.id })); return c; }   // (electronics live in Computers)
  requestAnimationFrame(() => { const card = document.querySelector(`[data-id="${c.id}"]`); if (card) card.scrollIntoView({ block: 'nearest' }); });
  return c;
}

/* ───────── telemetry ───────── */
let actRows = new Map(), envRes = null;
function buildActRows() {
  const box = $('#acts'); box.textContent = ''; actRows = new Map();
  const acts = actuators(); if (!acts.length && !joints().length) { box.append(el('p', { class: 'hint', text: 'No motors attached.' })); return; }
  for (const c of acts) {
    const fill = el('div', { class: 'fill' }), mk = el('div', { class: 'act' }); const val = el('span', { class: 'av' });
    box.append(el('div', { class: 'arow' }, el('span', { class: 'an', text: c.name, title: c.name }), el('div', { class: 'tbar ui-meter' }, fill, mk), val));
    actRows.set(c.id, { fill, mk, val });
  }
  for (const j of joints()) {   // servo joints: where the angle sits in its range (middle = 0°)
    const mk = el('div', { class: 'act' }), cmd = el('div', { class: 'act cmd' }); const val = el('span', { class: 'av' });
    box.append(el('div', { class: 'arow jrow' }, el('span', { class: 'an', text: j.name, title: j.name }), el('div', { class: 'tbar ui-meter jbar' }, cmd, mk), val));
    actRows.set(j.id, { mk, cmd, val, joint: true });
  }
}
const fmtSign = v => (v > -0.05 ? '+' : '−') + Math.abs(v).toFixed(1);   // (never −0.0)
function updateActs() {
  for (const c of actuators()) {
    const r = actRows.get(c.id), st = act.get(c.id); if (!r || !st) continue;
    const pc = clamp(st.u || 0, 0, 1), Te = st.Teff ?? st.T; r.fill.style.width = (pc * 100).toFixed(1) + '%'; r.fill.classList.toggle('sat', pc > 0.99);
    r.mk.style.left = `calc(${(clamp(Te / c.tmax, 0, 1) * 100).toFixed(1)}% - 1px)`;
    r.val.textContent = `${Math.round(pc * 100)}% · ${Te.toFixed(2)} N`;
    r.val.title = `Allowance: ${Math.round(Math.min(pc, 1 - pc) * 100)}% of the range left before a limit · prop ${Math.round((st.Omega || 0) * 60 / (2 * Math.PI))} rpm · ${(st.i || 0).toFixed(1)} A`;
  }
  for (const j of joints()) {
    const r = actRows.get(j.id), st = jst.get(j.id); if (!r || !st) continue;
    const f = motorFace(j), a = jointAsked(j), gone = !Number.isFinite(a.v), turns = motorTurns(j) === 'free', pos = x => `calc(${(clamp(0.5 + x / 2, 0, 1) * 100).toFixed(1)}% - 1px)`;
    const top = motorSetting(j, 'rate') / 6, now = turns ? (st.rate || 0) * 30 / Math.PI : st.th * R2D;   // (one that turns on: its speed [rpm], over its top speed)
    r.mk.style.left = pos(now / (turns ? top || 1 : f.hi || 1)); r.cmd.style.left = pos(gone ? 0 : a.v / (f.hi || 1)); r.cmd.hidden = gone;
    r.val.textContent = `${fmtSign(now)}${turns ? ' rpm' : '°'} ${gone ? '· let go' : '→ ' + fmtSign(a.v) + (f.unit === '°' ? '°' : ' ' + f.unit)}`;
    r.val.title = `${turns ? 'Actual speed' : 'Actual angle'} → ${j.mode === 'manual' ? 'what you set' : 'commanded'}`;
  }
}
// The check can take tens of milliseconds for a layout with several servo rotors, so a burst of edits (a
// slider or handle drag) runs it once, after the burst settles, instead of on every step.
let envTimer = null;
function refreshEnvelope() {
  clearTimeout(envTimer);
  envTimer = setTimeout(() => { envTimer = null; try { envRes = robotCheck(); } catch (e) { envRes = null; } renderEnvelope(); renderMass(); }, 60);
}
// What the design can do: hover (sim.js envelopeCalc), or, without a propeller, drive (drive.js driveCalc: its drive)
function robotCheck() { const D = driveCalc(); return D ? { verdict: D.verdict, title: D.title, why: D.why, weak: [], head: null, drive: D } : envelopeCalc(); }
function renderDrive(D) {
  const n = (v, d) => +v.toFixed(d), up = Math.round(D.climb * R2D), moves = D.speed > 0 || D.side > 0;
  setTile('tileAir', D.title, moves ? `${n(D.speed || D.side, 2)} m/s · slopes ${up}°` : D.trouble.split(':')[0], D.verdict, D.why);
  setText($('#verdictWhy'), D.trouble); $('#verdictWhy').hidden = !D.trouble;
  syncKv($('#driveKv'), !moves ? [] : [['Speed', `${n(D.speed, 2)} m/s`], ...(D.side ? [['Sideways', `${n(D.side, 2)} m/s`]] : []), ['Turning', D.turn ? `${Math.round(D.turn * R2D)}°/s` : 'it can\'t'],
    ['Slopes', `up to ${up}°${D.ends ? ', then ' + DRIVE_ENDS[D.ends] : ''}`]]);
}
function renderEnvelope() {
  const r = envRes; if (!r) return;
  if (r.drive) return renderDrive(r.drive);
  $('#verdictWhy').hidden = false; syncKv($('#driveKv'), []);
  const n = joints().length, flies = actuators().length > 0;
  setTile('tileAir', r.title, r.weak && r.weak.length ? 'weak: ' + r.weak.join(', ') : flies ? 'climb, roll, pitch, yaw' : n ? `moves ${n} joint${n === 1 ? '' : 's'}` : 'no motors yet', r.verdict, `${r.title}: ${r.why}${flies ? ' (the Control tab has the headroom on each axis)' : ''}`);
  setText($('#verdictWhy'), r.title + '. ' + r.why);
  const box = $('#env'), sig = r.head ? r.labels.join('|') : '-';
  if (box._sig !== sig) {   // the rows are built once per set of axes; the bars and numbers update in place
    box._sig = sig; box.textContent = ''; box._rows = [];
    if (!r.head) box.append(el('p', { class: 'hint', text: 'No headroom to show until every axis is controllable.' }));
    else for (const lab of r.labels) {
      const mk = cls => { const b = el('div', { class: 'b' }), t = el('span', { class: 't' }); return { n: el('div', { class: 'ebar ' + cls }, b, t), b, t }; };
      const neg = mk('eneg'), pos = mk('epos'); box._rows.push([neg, pos]);
      box.append(el('div', { class: 'erow' }, el('span', { class: 'en', text: lab }), neg.n, pos.n));
    }
  }
  if (!r.head) return;
  r.labels.forEach((lab, i) => {
    const u = r.units[i];
    const fmt = t => !isFinite(t) ? '—' : u === 'g' ? (t / G).toFixed(2) + ' g' : t.toFixed(lab === 'Yaw' ? 1 : 0) + ' rad/s²';
    const scale = u === 'g' ? 2 * G : lab === 'Yaw' ? 20 : 200;
    const lim = u === 'g' ? 0.15 * G : lab === 'Yaw' ? 0.5 : 5;
    const put = (t, ref, isPos) => {
      const w = clamp(Math.abs(isFinite(t) ? t : 0) / scale, 0, 1) * 100; let st = '';
      if (t < 0) st = ' bad'; else if (t < lim && !(u === 'g' && !isPos)) st = ' warn';
      if (ref.b.className !== 'b' + st) ref.b.className = 'b' + st; ref.b.style.width = w.toFixed(1) + '%'; setText(ref.t, fmt(t));
    };
    put(r.head[i][0], box._rows[i][0], false); put(r.head[i][1], box._rows[i][1], true);
  });
}
function renderMass() {
  const mp = cfg.comps.filter(c => c.type === 'hang').reduce((s, c) => s + c.mass, 0);
  const tw = actuators().reduce((s, c) => s + flightAvailable(c) * motorEff(c), 0) / ((truth.m + mp) * G);
  const cm = truth.c.map(x => (x * 1000).toFixed(0)).join(', '), flying = robotFlies();
  const D = envRes?.drive, load = D ? D.points.reduce((s, p) => s + p.load, 0) : 0;   // (one that drives: what each wheel carries, and whatever else rests on the ground)
  const rows = [['Rigid mass', truth.m.toFixed(3) + ' kg'], ...(flying || mp ? [['On cables', mp.toFixed(3) + ' kg']] : []), ...(flying ? [['Thrust / weight', tw.toFixed(2)]] : []),
    ...(load ? D.points.map(p => [`On ${p.c?.name || 'its frame'}`, `${p.load.toFixed(2)} N · ${Math.round(100 * p.load / load)}%`]) : []), ['True CoG from hub', `(${cm}) mm`],
    ['Inertia Ixx / Iyy / Izz', `${(truth.J[0] * 1000).toFixed(1)} / ${(truth.J[4] * 1000).toFixed(1)} / ${(truth.J[8] * 1000).toFixed(1)} g·m²`]];
  syncKv($('#massKv'), rows);
  if (typeof renderBattSmall === 'function') renderBattSmall();
}
$('#tileCode').addEventListener('click', () => UI_PANELS.select('tuning'));
$('#tileBatt').addEventListener('click', fvOpenPower);
// The launch banner: what the simulated drone waits for, or why it can't fly; connected, the real drone's (drone-arm.js).
// Gone once it runs.
let fellAt = null;   // since when it lies there [s]
function simWaits() {   // [title, why, tone], or null
  if (droneOn()) return typeof droneWaits === 'function' ? droneWaits() : null;
  if (S.crashed) return null;
  if (typeof ARM !== 'undefined' && ARM.note && performance.now() < ARM.note.until) return ARM.note.w;   // (a press refused: drone-press.js)
  if (!cargo.power) { const why = powerWhy(); return ['No power', why[0].toUpperCase() + why.slice(1) + (/^no battery/.test(why) ? `: add one (${robotFlies() ? 'Airframe' : 'Frame'} → Add a part → Battery).` : / off the \w+$| is off$/.test(why) ? '. Reset (R) to start again.' : ': connect it in Computers.'), 'bad']; }
  if (!brt.ready) return !brt.err || /^starting/.test(brt.err) ? ['Starting up', 'Loading the flight program', ''] : ['Can\'t start', brt.err, 'bad'];
  const [state, why] = runtimeState() || ['Error', brt.err], at = act => vbHas(act) ? 'on the view or in Control' : 'in Control', its = role => rtLabel(rtPilotKnob(role).k);
  if (state === 'Ready') return ['Waiting for Run', vbHas('arm') && rtPilotKnob('arm') ? `Press ${its('arm')}, or Run in Control` : 'Press Run (Control, on the right) to enable simulated motor outputs', ''];
  if (state !== 'Running') return [state === 'Error' ? 'Program error' : state, why, 'bad'];
  if (linkLost()) return ['No link', `${sentence(rtQuiet(brt.rt?.C.panel))}. ${sup.lost ? 'Health → Repair all brings it back' : 'Switch one on: Ground → Links'}.`, 'bad'];
  if (!robotDrives() || dot(m3v(qmat(S.q), nb), [0, 0, 1]) >= 0.3) fellAt = null;
  else if ((fellAt = fellAt == null ? S.t : Math.min(fellAt, S.t)) < S.t - 0.5) {   // (its program has a moment to see to it)
    const P = brt.rt?.C.panel, arm = P?.state?.rights.length && rtPilotKnob('arm') && its('arm'); if (rtRights(P, fvShow())) return null;   // (it gets up by itself)
    return ['Fell over', arm ? `Press ${arm}${rtPilotOn('arm') ? ' twice' : ''}: it gets up. Or Reset (R)` : 'Reset (R) sets it on its wheels again', 'bad'];
  }
  if (brt.rt?.escWhy) return ['Waiting for motors', brt.rt.escWhy, 'warn'];
  if (rtPilotKnob('arm')?.k.kind === 'switch' && !rtPilotOn('arm')) return [`Waiting for ${its('arm')}`, `Press ${its('arm')}, ${at('arm')}`, ''];
  if (rtPilotKnob('fly')?.k.kind === 'switch' && !rtPilotOn('fly')) return pressPhase(brt.rt) === 1 ? ['Arming', `The motors start. Then ${its('fly')}`, ''] : ['Ready to take off', `Press ${its('fly')}, ${at('fly')}`, ''];
  return null;
}
function renderLaunch() {
  const box = $('#liftoff'), W = editMode ? null : simWaits();
  box.hidden = !W; if (!W) return;
  setText($('#liftoffTitle'), W[0]); setText($('#liftoffSub'), W[1]);
  for (const t of ['warn', 'bad', 'good']) box.classList.toggle(t, W[2] === t);
}
// The status strip on top of the readouts: four tiles that are always there (so nothing below moves), and one line of
// warnings. Tones: good, warn, bad, or none.
function setTile(id, value, sub, tone, title) {
  const t = $('#' + id), cls = 'tile' + (t.tagName === 'BUTTON' ? ' ui-button' : '') + (tone ? ' ' + tone : ''); if (t.className !== cls) t.className = cls;
  setText(t.querySelector('.tv'), value); setText(t.querySelector('.ts'), sub);
  if (title != null && t.title !== title) t.title = title;
}
// The readouts, top left: a click on the word over them (Simulated, Real drone) folds them down to it, and back. Kept in this browser.
const HUD_LS = 'liftlab.hud-folded';
function hudFold(on) {
  const tl = $('.hud-tl'), b = $('#hudFold'); if (on !== undefined) { tl.classList.toggle('is-folded', on); try { localStorage.setItem(HUD_LS, on ? '1' : ''); } catch (e) {} }
  const folded = tl.classList.contains('is-folded'); b.setAttribute('aria-expanded', String(!folded)); b.title = `${(SRC[b.dataset.src] || [])[1] || ''} Click to ${folded ? 'show' : 'hide'} the readouts.`.trim();
}
{ let on = false; try { on = localStorage.getItem(HUD_LS) === '1'; } catch (e) {} if (on) $('.hud-tl').classList.add('is-folded'); hudFold(); }
$('#hudFold').addEventListener('click', e => { hudFold(!$('.hud-tl').classList.contains('is-folded')); if (e.detail) e.currentTarget.blur(); });   // (a click doesn't keep the keyboard: Space still flies)
// What a robot on the ground does now, [word, how, tone]: its program's own word for it (its panel's state), else as it moves
function robotMoves() {
  const own = rtStateNow(rtNow()?.C.panel, fvShow()), v = Math.hypot(S.v[0], S.v[1]), turn = Math.abs(S.w[2]), on = v > 0.01 || turn > 0.05;
  return [own ? own[0] : on ? 'Moving' : 'Standing', v > 0.01 || !on ? `${v.toFixed(2)} m/s` : `turning ${Math.round(turn * R2D)}°/s`, own?.[1] || 'good'];
}
function updateLive() {
  if (typeof fleet !== 'undefined' && fleet.ready && !fleet.selected) {
    setText($('#hudTime'), `t ${fleet.time.toFixed(1)} s · ${running ? 'running' : simPausedWord()} · ${fleet.drones.length} drones`);
    syncSp(); return;
  }
  robotKindSync(); renderDesignHud();
  { const tag = $('.hud-src'), k = follow.on ? 'real' : 'sim'; if (tag.dataset.src !== k) { tag.dataset.src = k; tag.replaceChildren(srcTags([k])); hudFold(); } }   // (whose pose the view shows)
  renderFlightPhysics();
  {   // flight
    const W = simWaits(), up = S.p[2] - spawnAt[2];
    if (logReplayOn()) setTile('tileFly', 'Flight log', logState(logReplay.rt.tel || [0, 0, 0])[0].toLowerCase(), '', 'A flight log plays: the bar over the view');
    else if (S.crashed) setTile('tileFly', 'Crashed', S.crashed, 'bad', S.crashed);
    else if (W) setTile('tileFly', W[0], W[1], W[2], W[1]);
    else if (!robotFlies()) setTile('tileFly', ...robotMoves(), follow.on ? 'What the real robot does' : 'What the simulated robot does');
    else setTile('tileFly', up > 0.03 ? 'Flying' : 'On the ground', up > 0.03 ? `${up.toFixed(2)} m up` : 'the motors may run', 'good', follow.on ? 'What the real drone does' : 'What the simulated drone does');
  }
  if (TELEMETRY.source.live) {
    const sample = telemetryAge() <= 5 ? TELEMETRY.sample : null;
    const volts = pack => Number.isFinite(pack?.volts) && pack.volts > 0 ? `${pack.volts.toFixed(2)} V` : '';
    const main = volts(sample?.battery), second = volts(sample?.battery2);
    setTile('tileBatt', main || '—', second ? `Pack 2 · ${second}` : main ? 'Motors’ pack' : 'Waiting for power data', '',
      `Open Motors & power · Motors’ pack ${main || '—'}${second ? ' · Second pack ' + second : ''}`);
    $('#battFill').setAttribute('width', '0');
  } else {   // simulated battery
    const soc = Math.max(0, S.batt.soc ?? 1), b = battCfg();
    let other = null;   // the emptiest of the other packs, if there are any
    if (cargo.pmap) for (const [id, e] of cargo.pmap.srcs) { const st = S.packs && S.packs.get(id); if (id !== cargo.pmap.main && e.src.kind === 'battery' && st && (!other || st.soc < other.soc)) other = { name: e.src.name, soc: Math.max(0, st.soc) }; }
    const low = Math.min(soc, other ? other.soc : 1), from = cfg.comps.some(isBattery) ? null : extraSources(computers()).map(s => s.name || supplyType(s.kind).label);   // (no battery: a robot on a supply)
    if (from) setTile('tileBatt', 'No battery', from.length ? 'On ' + from.join(', ') : 'Nothing powers it', cargo.power ? 'good' : 'bad', !cargo.power ? 'No power: ' + powerWhy() : 'Open Motors & power');
    else setTile('tileBatt', `${Math.round(soc * 100)}%`, `${(S.battV || 0).toFixed(1)} V · ${b.cells}S` + (other ? ` · ${other.name} ${Math.round(other.soc * 100)}%` : ''), !cargo.power ? 'bad' : low < 0.25 ? 'bad' : low < 0.5 ? 'warn' : 'good', !cargo.power ? 'No power: ' + powerWhy() : 'Open Motors & power');
    const f = $('#battFill'); if (f) f.setAttribute('width', (10.8 * clamp(cargo.power && !from ? soc : 0, 0, 1)).toFixed(2));
  }
  {   // its program
    const [state, why] = runtimeState() || ['None', 'this design has no flight program'];
    setTile('tileCode', state, why, state === 'Running' ? 'good' : state === 'Ready' ? '' : 'bad', `${why} · open Tuning`);
  }
  {   // warnings: one line, the most pressing first
    const w = [];
    if (!S.crashed) {
      if (typeof anyBroken === 'function' && anyBroken()) w.push(['bad', 'a part is broken (Health)']);
      if (actuators().some(c => (act.get(c.id)?.u || 0) > 0.99) || wheelMotors().some(j => Math.abs(jointPart(j) || 0) > 0.99)) w.push(['warn', 'a motor at its limit']);
      if (pend.size && [...pend.values()].some(p => p.Tn <= 0.01)) w.push(['warn', 'cable slack']);
      if (S.aero && S.aero.length) {   // the wings' pull
        const F = S.aero.reduce((s, e) => add(s, e.F), [0, 0, 0]), f = nrm(F), wt = truth.m * G;
        if (f > 0.05) w.push([f > 0.3 * wt ? 'warn' : '', `wings ${f.toFixed(1)} N (${Math.round(100 * f / wt)}% of its weight)`]);
      }
    }
    const L = $('#liveAlerts'), txt = w.length ? w.map(x => x[1]).join(' · ') : 'No warnings', cls = 'alerts' + (w.length ? ' ' + (w.some(x => x[0] === 'bad') ? 'bad' : w.some(x => x[0] === 'warn') ? 'warn' : 'info') : '');
    if (L.className !== cls) L.className = cls; if (L.dataset.t !== txt) { L.dataset.t = txt; L.textContent = (w.length ? '⚠ ' : '✓ ') + txt; L.title = txt; }
  }
  const R = qmat(S.q); const { hub } = hubState(R);
  if (!editMode) {
    setText($('#hudTime'), `t ${S.t.toFixed(1)} s · ${running ? 'running' : simPausedWord()}`);
    setText($('#hudPos'), `${robotFlies() ? 'hub' : 'at'} (${hub.map(x => x.toFixed(2)).join(', ')}) m`);
    const vh = hubState(R).vh, gs = Math.hypot(vh[0], vh[1]);
    setText($('#hudCmd'), `speed ${robotFlies() ? `${gs.toFixed(1)} m/s · climb ${fmtSign(vh[2])}` : gs.toFixed(2)} m/s · heading ${Math.round(Math.atan2(R[3], R[0]) * R2D)}°`);
  }
  {   // the net torque on the drone about its centre of mass, in body axes (roll: X forward, pitch: Y left, yaw: Z up)
    const t = S.tq, f = x => (x < 0 ? '−' : '+') + Math.abs(x).toFixed(3);
    setText($('#hudTq'), view.readouts && (view.rtorque || view.ntorque) && t && !S.crashed ? `torque · roll ${f(t[0])} · pitch ${f(t[1])} · yaw ${f(t[2])} N·m` : '');
  }
  {   // the wings, together: lift, drag, and the angle of attack and airspeed (the biggest wing's)
    const A = !S.crashed && !editMode && S.aero && S.aero.length ? S.aero : null;
    if (A && view.readouts && (view.lift || view.drag)) {
      const Lv = m3v(R, A.reduce((s, e) => add(s, e.L), [0, 0, 0])), L = nrm(Lv), D = nrm(A.reduce((s, e) => add(s, e.D), [0, 0, 0])), big = A.reduce((a, e) => nrm(e.F) > nrm(a.F) ? e : a);
      setText($('#hudWing'), `wing${A.length > 1 ? 's' : ''} · lift ${L.toFixed(2)} N ${L < 0.01 ? '' : Lv[2] >= 0 ? 'up' : 'down'} · drag ${D.toFixed(2)} N · α ${big.alpha.toFixed(0)}°${Math.abs(big.alpha) > 15 && Math.abs(big.alpha) < 165 ? ' (stalled)' : ''} · air ${big.V.toFixed(1)} m/s`);
    } else setText($('#hudWing'), '');
  }
  $('#kbdHint').hidden = document.hasFocus();
  syncSp(); updateActs(); renderSense();
}

/* ───────── what the sensors can tell ───────── */
function renderSense() {
  const chips = []; const chip = (t, c, src) => chips.push({ key: t, src: src || 'calc', text: t, tone: c });
  const has = k => sensorsOf(k).length > 0, fixOk = sensorsOf('fix').some(c => !c.dropout);
  if (!has('imu')) chip('No IMU: attitude is unknown', 'bad');
  if (!has('mag')) chip('No compass: heading drifts', robotFlies() ? 'warn' : '');
  const fs = est.flowState;
  if (fs === 'tracking') chip('Optical flow tracking', 'good', 'sensor');
  else if (fs === 'tracking, above the rangefinder') chip('Optical flow tracking: above the rangefinder, on the barometer\'s height', 'good', 'sensor');
  else if (fs === 'range only') chip('Optical flow: nothing to track (texture or light)', 'warn', 'sensor');
  else if (fs === 'out of range') chip('Optical flow: out of rangefinder range', 'warn', 'sensor');
  for (const c of sensorsOf('tof')) {
    const sample = sens.get(c.id);
    const range = onBoard(c) && cargo.power && sample?.latest && S.t - sample.ts <= 2 / c.rate + c.latency / 1000 ? sample.latest.range : 0;
    chip(`${c.name} · ${range > 0 ? range.toFixed(2) + ' m' : range < 0 ? 'out of range' : 'unavailable'}`, range > 0 ? 'good' : 'warn', 'sensor');
  }
  if (robotFlies()) {
    if (!fixOk && fs !== 'tracking') chip(has('fix') ? 'Position fix lost: position drifts' : 'No position reference: position drifts', 'warn', has('fix') ? 'sensor' : 'calc');
    if (!has('baro') && !fixOk && !(fs === 'tracking' || fs === 'range only')) chip('No altitude reference', 'warn');
  } else {   // (one that drives finds its way by its wheels)
    const W = wheelMotors(), n = W.filter(j => motorCounts(j) > 0).length;
    if (W.length) chip(n === W.length ? 'Encoders on its driven wheels: they measure its way' : n ? `${W.length - n} of its ${W.length} driven wheels has no encoder` : 'No encoders: its way is guessed', n === W.length ? 'good' : 'warn');
    if (has('fix') && !fixOk) chip('Position fix lost', 'warn', 'sensor');
  }
  syncChips($('#senseChips'), chips);
}

// Hold and Home: shown when the program flying (the simulator's, or the drone's while connected) has its own (its
// panel's pilot "hold" and "home" knobs); the simulated drone flies Home with any program that holds its position (fly-to.js). Again when a program starts or the drone link changes.
function syncPilotButtons() {
  vbSync();
}
function syncFlightUi() { syncPilotButtons(); renderHealth(true); renderComputers(); }
/* ───────── target & environment ───────── */
const spRefs = [];
function spSlider(key, label, min, max, step, u, obj, ends) {
  // (a change in flight is an input: recorded, and replayed on the same step)
  const f = numField('sp-' + key, { label, min, max, step, u, dp: step < 1 ? (step < 0.1 ? 2 : 1) : 0, ends }, () => obj[key], v => userAction('set', [obj === setpoint ? 'sp' : 'env', key, v]));
  spRefs.push(f.refresh);
  return f.node;
}
function setTargetOrWorld([which, key, v]) {
  if (which === 'sp') { setpoint[key] = v; fleet.active.goal = null; flyTo(setpoint.x, setpoint.y, setpoint.z, setpoint.yaw * D2R); fleetSave(); }   // (holding its place: it goes there; on the ground: Reset starts there)
  else { envr[key] = v; refreshEnvelope(); renderMass(); save(); if (droneUiActive() && SIM_EXTRAS.some(x => x.key === key)) { renderComps(); renderComputers(true); } }   // (what is there to set for it, on the cards)
  if (droneUiActive()) syncSp();
}
function syncSp() { for (const r of spRefs) r(); }  // keep the target fields in step with flying
function buildSp() {
  // (the Map editor's Environment tab, by section)
  const world = { spWind: ['wind', 'windDir', 'turb'], spAir: ['ambient'], spLight: ['light', 'texture', 'grip'], spDrones: ['spread'] };
  if (typeof renderWorldFields === 'function') renderWorldFields();
  const target = $('#targetFields'); target.replaceChildren();
  target.append(spSlider('x', 'Target X', -3, 3, 0.1, 'm', setpoint), spSlider('y', 'Target Y', -3, 3, 0.1, 'm', setpoint), spSlider('z', 'Target altitude', 0.3, 5, 0.1, 'm', setpoint),
    spSlider('yaw', 'Target heading', -180, 180, 5, '°', setpoint));
  const env = { wind: ['Wind speed', 0, 10, 0.5, 'm/s'], windDir: ['Wind toward', -180, 180, 5, '°'], turb: ['Turbulence', 0, 1, 0.05, '', ['0 still air', '1 gusty']],
    spread: ['Motor and prop differences', 0, 3, 0.1, '× typical', ['0 identical', '3× typical']], texture: ['Ground texture', 0, 1, 0.05, '', ['0 water', '1 gravel']],
    light: ['Light', 0, 1, 0.05, '', ['0 dark', '1 daylight']], grip: ['Ground grip', 0, 1.5, 0.05, '', ['0 ice', '1 dry floor']], ambient: ['Air temperature', -10, 45, 1, '°C'] };
  for (const [id, keys] of Object.entries(world)) $('#' + id).replaceChildren(...keys.map(k => { const [label, lo, hi, step, unit, ends] = env[k]; return spSlider(k, label, lo, hi, step, unit, envr, ends); }));
}

/* ───────── header ───────── */
// A layout in the drone's place: its airframe, battery and computers (part of the design)
function presetInto(key) {
  const p = PRESETS[key].build(); cfg.frame.mass = p.frame; setFrameShape(p.frameShape); cfg.comps = migrateComps(p.comps); cfg.battery = p.battery || defaultBattery();
  cfg.computers = fixComputers(PRESETS[key].computers ? PRESETS[key].computers() : defaultComputers());
  cfg.speeds = pilotSpeedsFix(LL_DEFAULTS.layouts[key].speeds) || undefined;   // (how far the keys go, where it has its own)
}
function loadPreset(key) {
  presetInto(key); openSet.clear();
  cfg.software = layoutProgram(key);
  syncFlightUi();
  designLoaded(null, ''); designs.preset = key; afterLoad();
  if (PRESETS[key].blank && typeof setEditMode === 'function') setEditMode(true);   // a bare frame: straight to building
}
// A design from before each board had its own draw: its avionics draw included the flight controller's board, which now
// draws on its own (Computers → Power), so the avionics draw keeps only the rest (sensors, receiver, LEDs). Once.
function migratePowerDraw() {
  const b = battCfg(); if (b.drawModel === 2) return;
  const core = computers().boards.find(x => x.tasks.includes('core')), w = core ? boardWatts(computers(), core) : 0;
  b.avionicsW = Math.max(0, +((b.avionicsW ?? 8) - w).toFixed(2)); b.drawModel = 2;
}
function afterLoad() {
  migratePowerDraw();
  frameMassField.refresh(); renderFrameShape();
  truth = null; recomputeProps(); renderBattery(); cPts = contactPoints(); rebuildDrone(); renderComps(); buildActRows(); doReset(); refreshEnvelope(); renderMass(); save();
}
const frameMassField = numField('frameMass', { label: 'Mass', min: 0.01, max: 2, hmin: 0.002, hmax: 50, step: 0.001, u: 'kg', dp: 3 }, () => cfg.frame.mass,
  v => { cfg.frame.mass = v; if (cfg.frame.material?.auto) { materialAuto(cfg.frame, false); $('#frame-matauto').checked = false; } undoKey = 'frame'; recomputeProps(); refreshEnvelope(); renderMass(); save(); setText($('#frameSum'), frameSummary()); });
// The frame's editor lives in Airframe's Frame card (renderComps), like a part's: one instance, moved into the card.
const frameShapeBox = el('div', { id: 'frameShape', class: 'comp-body frame-body' });
const frameSummary = () => { const d = frameDims(), g = cfg.frame.mass * 1000; return (g < 100 ? g.toFixed(g < 10 ? 1 : 0) + ' g' : (g / 1000).toFixed(2) + ' kg') + ' · ' + (frameWing() ? 'wing · span ' + d[1].toFixed(2) + ' m' : d.map(v => +(v * 1000).toFixed(1)).join(' × ') + ' mm'); };
// The frame's shape in the air: a prism (a box hub: drag) or a wing (lift and drag; its span, chord, thickness and
// incidence).
function renderFrameShape() {
  const box = frameShapeBox; box.textContent = '';
  const changed = (key = 'frame-shape') => { undoKey = key; recomputeProps(); frameMassField.refresh(); cPts = contactPoints(); rebuildDrone(); refreshEnvelope(); renderMass(); save(); setText($('#frameSum'), frameSummary()); };
  const sel = UI.select( { id: 'frameAero' }, el('option', { value: 'prism', text: 'Box (a hub or a plate)' }), el('option', { value: 'wing', text: 'Wing (lift and drag)' }));
  sel.value = frameWing() ? 'wing' : 'prism';
  sel.addEventListener('change', () => { cfg.frame.aero = sel.value; changed(); renderFrameShape(); });
  box.append(el('div', { class: 'field' }, el('label', { for: 'frameAero', text: 'Shape' }), sel));
  if (!frameWing()) {   // its size: a hub, or the plate everything is fixed to
    const sz = (i, label, d) => numField('frame-size-' + 'xyz'[i], { label, u: 'm', step: 0.001, dp: 3, hard: true, hmin: FRAME_SIZE_LIMITS[i][0], hmax: FRAME_SIZE_LIMITS[i][1], ...d }, () => frameDims()[i], v => { cfg.frame.size = frameDims().slice(); cfg.frame.size[i] = v; changed('frame-size'); }).node;
    box.append(el('div', { class: 'subgrid' }, sz(0, 'Size X', { min: 0.02, max: 0.5 }), sz(1, 'Size Y', { min: 0.02, max: 0.5 }), sz(2, 'Size Z', { min: 0.001, max: 0.08 })),
      frameMassField.node, el('p', { class: 'hint', text: 'X forward, Y left, Z up, centred on the hub. Its inertia, the corners it rests on, its collisions and the air\'s push on it follow the size; a thin plate is fine (2 mm).' }));
  } else box.append(frameMassField.node);
  box.append(...frameMadeFields(k => changed('frame-' + k), () => keepFocus(renderFrameShape)));
  box.append(partMassFields(cfg.frame, true)); const more = () => { if (box.querySelector(':scope>.more-f')) box.append(el('div', { class: 'dactions' }, moreButton({ tag: 'Frame', name: frameSummary() }, () => [box], 'frameMore'))); };
  if (!frameWing()) return more();
  const f = (key, d) => numField('frame-' + key, d, () => frameShapeOf()[key], v => { cfg.frame[key] = v; changed(); }).node;
  box.append(el('div', { class: 'subgrid' }, f('span', { label: 'Span', min: 0.2, max: 2, hmin: 0.1, hmax: 4, step: 0.01, u: 'm', dp: 2 }), f('chord', { label: 'Chord', min: 0.05, max: 0.8, hmax: 1.5, step: 0.01, u: 'm', dp: 2 }), f('thick', { label: 'Thickness', min: 0.005, max: 0.1, hmax: 0.2, step: 0.005, u: 'm', dp: 3 })),
    f('inc', { label: 'Incidence (leading edge up)', min: -20, max: 20, step: 0.5, u: '°', dp: 1 }),
    el('p', { class: 'hint', text: 'The hub becomes a wing, chord along X, span along Y: it lifts in forward flight and catches the wind and the rotors\' wash.' }));
  if (typeof flightPolarEditor === 'function') box.append(flightPolarEditor(cfg.frame, () => { changed(); renderFrameShape(); }, 'frame-physics'));
  more();
}
// With the real drone connected the simulator is paused, and the 3D view follows the drone (drone-follow.js)
function simPausedWord() { return typeof droneOn === 'function' && droneOn() ? follow.on ? 'following the real drone' : 'paused: the real drone is connected' : 'paused'; }
function renderRun() { vbSync(); }   // (its button on the view shows pause while running, play while paused)
function simToggle() {
  if (editMode && !bench.on) { editWasRunning = true; setEditMode(false); return; }   // Run leaves edit mode (the Computers bench only shows the design: it runs and pauses as it is)
  if (worldEditOn()) { wedit.wasRunning = true; worldEditSet(false); return; }   // (in the Map editor: its objects held still)
  if (worldTabOn() && running) { worldEditPause(); return; }
  if (typeof logReplayOn === 'function' && logReplayOn()) { logReplayToggle(); return; }   // (a flight log plays: its play and pause)
  running = !running; renderRun();
}
function doReset() { resetSim(); $('#crash').hidden = true; }
$('#crashReset').addEventListener('click', () => userAction('reset'));
/* Poke: hold to charge, release to hit. Strength grows with hold time up to POKE_FULL seconds. */
const POKE_FULL = 1.5;
const poke = { t0: 0, src: null, raf: 0, last: '' };
const pokeCharge = () => clamp((performance.now() - poke.t0) / 1000 / POKE_FULL, 0, 1);
function pokeStart(src) {
  if (poke.src || S.crashed) return;
  poke.src = src; poke.t0 = performance.now();
  for (const b of vbNodes('poke')) { b.classList.add('charging'); b.classList.remove('fired', 'full'); }
  const tick = () => {
    const c = pokeCharge();
    for (const b of vbNodes('poke')) { b.style.setProperty('--charge', (c * 100).toFixed(1) + '%'); b.classList.toggle('full', c >= 1); }
    vbSync(); poke.raf = requestAnimationFrame(tick);
  };
  tick();
}
function pokeEnd(src, fire) {
  if (poke.src !== src) return;
  const c = pokeCharge(); cancelAnimationFrame(poke.raf); poke.src = null;
  for (const b of vbNodes('poke')) { b.classList.remove('charging', 'full'); b.style.setProperty('--charge', '0%'); }
  if (!fire || S.crashed) { vbSync(); return; }
  userAction('poke', Math.round(c * 1000) / 1000);             // (recorded on this step, to replay the same hit)
  for (const b of vbNodes('poke')) { void b.offsetWidth; b.classList.add('fired'); }
  vbSync();
}
// The hit itself: its direction from the world's seed and the moment, so the same poke at the same time is the same.
function pokeHit(c) {
  const spin = 1.5 + 10.5 * c, push = 0.3 + 2.7 * c;          // rad/s and m/s added to the current motion
  withRng(seedHash(worldSeeds.air, 'poke', S.steps), () => {
    const a = rand() * Math.PI * 2, b = rand() * Math.PI * 2;
    S.w = add(S.w, [Math.cos(a) * spin, Math.sin(a) * spin, (rand() - 0.5) * spin * 0.5]);
    S.v = add(S.v, [Math.cos(b) * push, Math.sin(b) * push, 0]);
  });
  if (droneUiActive()) poke.last = `Last poke: ${Math.round(c * 100)}% · ${spin.toFixed(1)} rad/s spin, ${push.toFixed(1)} m/s shove. Hold to charge`;
  return { spin, push };
}
window.addEventListener('blur', () => { if (poke.src) pokeEnd(poke.src, false); });
// The world: open ground or a city (terrain.js). Changing it starts the flight again in the open plaza.
function applyTerrain(kind, seed) {
  if (typeof replayWorldChanged === 'function') replayWorldChanged();   // (a recording or a replay was of the old world)
  setTerrain(kind, seed); syncTerrainUi(); if (typeof seedsUiSync === 'function') seedsUiSync();
  if (typeof fleet !== 'undefined' && fleet.ready) for(const d of fleet.drones)withDrone(d,resetSim);
  else { cPts = contactPoints(); doReset(); }
  syncSp();save();
}
function syncTerrainUi() {
  if (typeof mapUiSync === 'function') mapUiSync();
  else { $('#terrainSel').value = terrain.kind; $('#terrainNew').disabled = terrain.kind === 'open'; }
}
commitSelect($('#terrainSel'), v => mapOpen(v), 'Press Enter to switch maps: it starts every flight again');
$('#terrainNew').addEventListener('click', () => applyTerrain(terrain.kind, 1 + Math.floor(Math.random() * 1e9)));
function setSpeed(v) { speed = v; document.querySelectorAll('#speedSeg [data-speed]').forEach(b => b.setAttribute('aria-pressed', String(+b.dataset.speed === v))); vbSync(); }
onCrash = () => { if (typeof droneUiActive === 'function' && !droneUiActive()) return; $('#crashWhy').textContent = S.crashed; $('#crash').hidden = false; };

/* ───────── what the view draws: Settings → View (view-settings.js) ───────── */
// One switch per overlay (LAYERS in view3d.js), grouped, with presets. The choice is kept in this browser.
const SHOW_LS = 'drone-force-bench-show';
const SHOW_PRESETS = {
  Defaults: () => Object.fromEntries(LAYERS.map(L => [L.key, L.on])),
  All: () => Object.fromEntries(LAYERS.map(L => [L.key, true])),
  'Drone only': () => Object.fromEntries(LAYERS.map(L => [L.key, ['grid', 'wide'].includes(L.key)])),
  Phone: () => Object.fromEntries(LAYERS.map(L => [L.key, ['thrust', 'spin', 'target', 'heading', 'grid', 'shadow', 'trail', 'servo', 'day', 'wide'].includes(L.key)])),   // a small screen: the drone and where it's going, no panels over it
};
// The layout, Phone or Full (ui-mode.js): each keeps its own choice of what the view draws.
const showKey = () => SHOW_LS + (phoneMode() ? '-phone' : '');
function showSave() { try { localStorage.setItem(showKey(), JSON.stringify(Object.fromEntries(LAYERS.filter(L => !L.card).map(L => [L.key, view[L.key]])))); } catch (e) {} }
function showLoad() {   // this layout's layers: as you left them, or its preset
  let saved = null; try { saved = JSON.parse(localStorage.getItem(showKey()) || 'null'); } catch (e) {}
  const base = (phoneMode() ? SHOW_PRESETS.Phone : SHOW_PRESETS.Defaults)(); overLoad();   // (and its cards over the view)
  for (const L of LAYERS) if (!L.card) view[L.key] = typeof saved?.[L.key] === 'boolean' ? saved[L.key] : base[L.key];
}
function applyUiMode() {
  document.documentElement.classList.toggle('phone', phoneMode());
  showLoad(); showApply(); if (vb.sticks) vbRender();   // (each layout has its own buttons)
  if (typeof cardLayout === 'function') cardLayout();   // (the drone card: folded or not, as this layout had it)
  for (const b of document.querySelectorAll('[data-uimode]')) b.setAttribute('aria-pressed', String(b.dataset.uimode === uiPref));
  const n = document.getElementById('uiNow'); if (n) n.textContent = uiPref === 'auto' ? `now: ${phoneMode() ? 'phone' : 'full'}` : '';
}
function setUiMode(m) { uiPref = m; try { localStorage.setItem(UIMODE_LS, m); } catch (e) {} applyUiMode(); }
{ let t = 0; window.addEventListener('resize', () => { clearTimeout(t); t = setTimeout(() => {   // (Auto: a phone turned, a window resized)
  if (uiPref === 'auto' && phoneMode() !== document.documentElement.classList.contains('phone')) applyUiMode(); }, 150); }); }
function showApply() {   // buttons, legend keys and readouts follow the layers
  for (const b of document.querySelectorAll('#setPaneView [data-key]')) b.setAttribute('aria-pressed', String(!!view[b.dataset.key]));
  const torque = view.rtorque || view.ntorque;
  { const vb = document.querySelector('.view-box'); if (vb) vb.hidden = !view.viewctl; }
  { const tl = document.querySelector('.hud-tl'); if (tl) tl.classList.toggle('bare', !view.readouts && !view.legend); }   // (no readouts and no legend: nothing but warnings top left)
  for (const el of document.querySelectorAll('.hud-tl [data-layer]')) {
    const k = el.dataset.layer; el.hidden = !(k === 'torque' ? torque : view[k]);
  }
  $('#legend').hidden = !view.legend;
  document.dispatchEvent(new Event('daylight'));   // (its controls show while it is on: view-settings.js)
  if (typeof editMode !== 'undefined') renderDesignHud();
  const base = typeof phoneMode === 'function' && phoneMode() ? SHOW_PRESETS.Phone() : null, n = LAYERS.filter(L => view[L.key] !== (base ? base[L.key] : L.on)).length;   // (changed from this layout's own starting set)
  setText($('#showChanged'), n ? `${n} changed` : '');
}
function setLayers(next) { for (const L of LAYERS) if (L.key in next) view[L.key] = !!next[L.key]; showApply(); showSave(); }
function toggleTorque() {   // Q: rotor and net torque together
  const on = !(view.rtorque || view.ntorque); setLayers({ rtorque: on, ntorque: on });
}
function syncRtabAlerts() {
  const hot = anyBroken();
  const b = $('#rtab-health'); b.classList.toggle('alert', !!hot); b.title = hot ? 'Something is broken' : 'The parts and the sensors';
}

// Long explanations fold behind an ⓘ in their section's heading (the panels read at a glance; the ⓘ opens them).
// Only fixed text: a hint the code rewrites (it has an id) stays in view. Sections built later (the Computers and
// Ground tabs) get theirs as they appear.
function infoize(root) {
  for (const sec of root.querySelectorAll('.sec')) {
    const h = sec.querySelector(':scope > h2'); if (!h || h.querySelector(':scope > .info-btn')) continue;
    const hints = [...sec.querySelectorAll(':scope > p.hint:not([id])')].filter(p => p.textContent.trim().length > 70);
    if (!hints.length) continue;
    hints.forEach(p => p.classList.add('info-more'));
    const first = h.firstChild, name = (first && robotOwnText(first) || 'this').trim();
    const b = UI.button( { class: 'info-btn', type: 'button', 'aria-expanded': 'false', title: 'What this is', 'aria-label': 'About ' + name, 'data-robot-label': 'About ' + (first?.dataset?.robotText || robotReword(name)), text: 'i' });
    robotWords(b);
    b.addEventListener('click', () => { const o = sec.classList.toggle('show-info'); b.setAttribute('aria-expanded', String(o)); });
    h.insertBefore(b, h.childNodes[1] || null);
  }
}
infoize(document);
{ let t = 0; const panes = EDITOR_TABS.map(t => document.getElementById(t.panel));   // (the design's tabs, in whichever panel)
  const mo = new MutationObserver(() => { clearTimeout(t); t = setTimeout(() => panes.forEach(infoize), 50); }); panes.forEach(p => mo.observe(p, { childList: true, subtree: true })); }
// The folded rows' summaries (Airframe tab): what's inside, at a glance.
function syncFolds() {
  setText($('#frameSum'), frameSummary());
}

/* ───────── persistence (this browser only) ───────── */
const LS = 'drone-force-bench-v1';
function save() {
  if (typeof fleet !== 'undefined' && fleet.ready && !fleet.selected && !fleet.restoring) { fleetSave(); return; }
  cfg.environment = flightEnvironment();
  if (typeof typesUsedBy === 'function') { const C = computers(), T = typesUsedBy(C, cfg.comps, cfg.battery, cfg.frame); if (T) C.types = T; else delete C.types; }   // (a design carries its own types)
  if (typeof swFollowDesign === 'function') swFollowDesign();   // (its program's constants that are the design's settings)
  if (typeof markDesign === 'function') markDesign();   // undo history and "unsaved changes" (designs.js)
  try {
    localStorage.setItem(LS, JSON.stringify({ cfg, designCur: typeof designs !== 'undefined' ? designs.cur : null, designPreset: typeof designs !== 'undefined' ? designs.preset : null, designName: typeof designs !== 'undefined' ? designs.name : '', designClean: typeof designs !== 'undefined' && !!designs.cur && designs.savedKey === designKey(), designEdited: typeof designs !== 'undefined' && designChanged(), terrain: { kind: terrain.kind, seed: terrain.seed } }));
  } catch (e) {}
  if (typeof fleetSave === 'function') fleetSave();
}
// Brings a design saved by an older version up to date.
// old: saved before boards had jobs, and maybe before there were sensors (a later one without any has none, as a robot may)
function migrateComps(comps, old = false) {
  if (old && !comps.some(c => c.type === 'sensor')) comps.push(...defaultSensors());
  comps = migrateTiltParts(comps);   // saved before servo joints existed
  for (const c of comps) if (c.type === 'motor' && !c.prop) withProp(c);
  for (const c of comps) {   // saved before the hidden hardware traits existed
    validatePartGeometry(c); partMadeFix(c);
    if (c.type === 'motor') { delete c.curve; delete c.kappa; }   // the throttle curve, and the prop's drag (κ), now come from the motor and prop physics
    if (c.type === 'motor' && !c.pitch) c.pitch = 'fixed';
    if (c.type === 'motor') { c.push = !!c.push; for (const [k, v] of Object.entries({ tsens: false, telem: true, tmaxC: 120, cool: 1, failHeat: true, failMode: 'stop', failLoss: 50 })) if (c[k] == null) c[k] = v; }
    if (c.type === 'joint' && !c.failMode) c.failMode = 'jam';
    if (c.type === 'joint' && !c.mtype) {   // saved before the program moved every servo: one with no motor on it stood at the angle you set
      c.mtype = 'servo';
      const by = new Map(comps.map(x => [x.id, x])), on = x => { for (let p = by.get(x.parent), n = 0; p && n < 99; p = by.get(p.parent), n++) if (p === c) return true; return false; };
      if (c.mode !== 'manual' && c.manual && !comps.some(x => x.type === 'motor' && on(x))) c.mode = 'manual';
    }
    if (c.type === 'link' && c.roll == null) c.roll = 0;
    if (c.type === 'sensor') {   // saved before a setting of its type existed (an IMU's scale error, a compass's soft iron …), or weighing nothing
      const T = sensorTypeOf(c);
      if (c.kind === 'fix' && c.needsSky == null) c.needsSky = c.quality === 'gps' || c.quality === 'rtk';
      if (T) for (const [k, v] of Object.entries(T.params)) if (c[k] == null) c[k] = JSON.parse(JSON.stringify(v));
      if (!(c.mass > 0)) c.mass = T && T.mass || 0.003;
    }
    if (c.type === 'joint' && !(c.mass > 0)) c.mass = 0.015;
    if (c.type === 'motor' && c.fm == null) c.fm = 0.6;
    if (c.type === 'joint' && c.hingeEl == null) c.hingeEl = 0;
    if (c.type === 'mass' && !c.aero) c.aero = 'prism';
    if (c.type === 'mass' && c.inc == null) c.inc = 0;
    if (c.type === 'mass' && c.battery == null) c.battery = /battery/i.test(c.name || '');   // saved before batteries powered anything
    if (c.type === 'latch') { for (const [k, v] of Object.entries({ mass: latchTypeOf(c).mass, closed: true, known: true })) if (c[k] == null) c[k] = v; if (c.latchW != null) { c.watts = c.latchW; delete c.latchW; } }
    if (c.type === 'wheel') for (const [k, v] of Object.entries({ mass: wheelTypeOf(c).mass, hingeAz: 90, hingeEl: 0, known: true })) if (c[k] == null) c[k] = v;
  }
  return comps;
}
let bootDesign = null;   // which saved design the page was showing when it was last closed
function load() {
  let s = null; try { s = JSON.parse(localStorage.getItem(LS) || 'null'); } catch (e) {}
  if (!s) return false;
  if (s.terrain && TERRAINS[s.terrain.kind]) setTerrain(s.terrain.kind, s.terrain.seed);
  if (s.cfg && Array.isArray(s.cfg.comps) && s.cfg.comps.length) {
    cfg.frame.mass = s.cfg.frame.mass; setFrameShape(s.cfg.frame); cfg.comps = migrateComps(s.cfg.comps, !s.cfg.computers); cfg.speeds = pilotSpeedsFix(s.cfg.speeds) || undefined;
    if (s.cfg.computers) cfg.computers = fixComputers(s.cfg.computers);
    uid = Math.max(0, ...cfg.comps.map(c => c.id)) + 1;
    cfg.battery = { ...defaultBattery(s.cfg.battery?.type), ...(s.cfg.battery || {}) };
    cfg.software = fixSoftware(s.cfg.software) || designProgram();   // (saved when LiftLab had a flight control of its own: LiftLab's flight program)
    flightRestoreEnvironment(s.cfg.environment);
    bootDesign = { cur: s.designCur || null, name: s.designName || '', preset: PRESETS[s.designPreset] ? s.designPreset : null, clean: !!s.designClean, edited: s.designEdited !== false && !(s.designCur && s.designClean) };
    return true;
  }
  return false;
}

/* ───────── theme ───────── */
const onTheme = () => { if (typeof fleet !== 'undefined' && fleet.ready) fleetTheme(); else applyTheme(); objectPreviewTheme(); renderEnvelope(); };
const mq = window.matchMedia('(prefers-color-scheme: dark)'); mq.addEventListener && mq.addEventListener('change', onTheme);
new MutationObserver(onTheme).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });

/* ───────── boot ───────── */
function boot() {
  UI.hydrate(document);
  buildSp(); buildComputers(); viewButtonsStart();
  const loaded = load(); if (!terrain.ver) setTerrain('parkour', 1); syncTerrainUi();
  if (!loaded) { const p = PRESETS.quadx.build(); cfg.frame.mass = p.frame; cfg.comps = p.comps; cfg.software = designProgram(); }
  buildMaterials(); applyTheme(); afterLoad();
  initDesigns(bootDesign); syncFlightUi(); buildFlightPhysicsUI();
  UI_PANELS.restore();   // (each panel's tab, as it was)
  fleetInit(); robotKindSync();   // (its words fit the robot from the first picture)
  mapsInit();worldSoundInit();
  let lastT = performance.now(), envT = 0, uiT = 0, physicsCostPerStep = .1;
  function frame(now) {
    const cpuStart = performance.now(), simStart = fleet.time, rawDt = Math.max(0, (now - lastT) / 1000);
    const dt = Math.min(0.05, rawDt); lastT = now; sceneRoomPace(rawDt);
    if (logReplayOn() && !running) logReplayFrame(Math.min(0.5, rawDt));   // a flight log: the view from what it says, in real time however slow the frames (log-replay.js)
    else if (running) {
      if (logReplayOn()) logReplayClose(false);                      // (Run ends it)
      if (follow.on) followEnd();                                    // (and the following: the simulation goes on from where it was)
      // Keep the 0.5 ms integration/control step. Bound work per rendered frame
      // instead of letting a late frame request still more catch-up work.
      const requested = Math.round(dt * speed / PDT), budgeted = Math.max(1, Math.floor(11 / physicsCostPerStep));
      const steps = replaySeekSteps(Math.max(1, Math.floor(30 / physicsCostPerStep))) ?? Math.min(200, requested, budgeted);   // (a replay seeking: as fast as it can)
      fleetStep(steps);
      if (steps > 0) physicsCostPerStep = .9 * physicsCostPerStep + .1 * Math.max(.001, (performance.now() - cpuStart) / steps);
    }
    else if (droneOn() || follow.on) followFrame(Math.min(0.5, rawDt));   // the real drone's pose (drone-follow.js)
    const physicsMs = performance.now() - cpuStart;
    envT += dt; if (fleet.selected && envT > 1) { envT = 0; refreshEnvelope(); renderMass(); if (!paneAsleep('paneForm')) renderComputers(); }
    if (fleet.selected) renderGs();
    uiT += dt; if (uiT > 0.1) { uiT = 0; updateLive(); vbSync(); if (typeof rtNoteState === 'function') rtNoteState(); if (fleet.selected) { if (typeof renderHealth === 'function') renderHealth(); cargoBarSync(); cargoSecSync(); syncRtabAlerts(); syncFolds(); } }
    if (fleet.selected) renderLaunch();
    replayUi();
    worldMotionFrame(dt);daySwitch();fleetScene(); updateOpticsPreview(); sceneRoomFit(); dayFrame(dt); overLayout(); onboardCamRender(); renderer.render(scene, camera);
    // Project the leader with the same camera and world matrices as the rendered cable.
    if (typeof bench !== 'undefined' && bench.on) benchLeader();
    groundFrame();
    flightPerf.record(rawDt, performance.now() - cpuStart, physicsMs, Math.max(0, fleet.time - simStart)); requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}
