'use strict';
// Panels: airframe editor, telemetry, traces, target & environment, header controls, persistence.

let running = true, speed = 1;

/* ───────── components ───────── */
const TAG = { motor: 'Motor', joint: 'Servo', link: 'Rod', mass: 'Mass', hang: 'Cable', latch: 'Latch' };
const SENSOR_TAG = { imu: 'IMU', mag: 'Compass', baro: 'Baro', fix: 'Fix', flow: 'Flow', tof: 'ToF' };
const tagOf = c => c.type === 'sensor' ? SENSOR_TAG[c.kind] : TAG[c.type];
const FD = {
  x: { label: 'X', path: ['pos', 0], hmin: -2, hmax: 2,  min: -0.6, max: 0.6, step: 0.005, u: 'm', dp: 3 },
  y: { label: 'Y', path: ['pos', 1], hmin: -2, hmax: 2,  min: -0.6, max: 0.6, step: 0.005, u: 'm', dp: 3 },
  z: { label: 'Z', path: ['pos', 2], hmin: -2, hmax: 2,  min: -0.3, max: 0.3, step: 0.005, u: 'm', dp: 3 },
  tilt: { label: 'Shaft tilt from vertical', hmax: 180,  path: ['tilt'], min: 0, max: 90, step: 1, u: '°', dp: 0 },
  az: { label: 'Tilt toward (azimuth)', path: ['az'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  prop: { label: 'Prop radius', path: ['prop'], min: 0.03, max: 0.25, hmax: 0.6, step: 0.005, u: 'm', dp: 3 },
  tmax: { label: 'Max thrust', hmax: 200,  path: ['tmax'], min: 0.5, max: 30, step: 0.5, u: 'N', dp: 1 },
  fm: { label: 'Prop efficiency (figure of merit)', path: ['fm'], min: 0.3, max: 0.85, step: 0.01, u: '', dp: 2 },
  storque: { label: 'Servo stall torque · hidden', path: ['torque'], min: 0.05, max: 5, hmax: 40, step: 0.05, u: 'N·m', dp: 2 },
  slag: { label: 'Servo command delay · hidden', path: ['lag'], min: 0, max: 0.15, step: 0.005, u: 'ms', dp: 0, k: 1000 },
  offset: { label: 'Servo trim error · hidden', path: ['offset'], min: -10, max: 10, step: 0.5, u: '°', dp: 1 },
  tau: { label: 'Spin-up time constant · hidden', hmin: 0.001, hmax: 1,  path: ['tau'], min: 0.01, max: 0.2, step: 0.005, u: 'ms', dp: 0, k: 1000 },
  mass: { label: 'Mass', hmax: 50,  path: ['mass'], min: 0.01, max: 2, step: 0.01, u: 'kg', dp: 2 },
  health: { label: 'Health (thrust delivered)', path: ['health'], min: 0, max: 100, step: 1, u: '%', dp: 0 },
  tmaxC: { label: 'Temperature limit', path: ['tmaxC'], min: 60, max: 180, step: 5, u: '°C', dp: 0 },
  cool: { label: 'Cooling (1 = typical)', path: ['cool'], min: 0.2, max: 2, step: 0.05, u: '×', dp: 2 },
  failLoss: { label: 'Thrust it loses when it fails', path: ['failLoss'], min: 10, max: 90, step: 5, u: '%', dp: 0 },
  hingeAz: { label: 'Hinge axis heading', path: ['hingeAz'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  manual: { label: 'Angle (set by you)', path: ['manual'], min: -90, max: 90, step: 1, u: '°', dp: 0 },
  hingeEl: { label: 'Hinge axis tilt up', path: ['hingeEl'], min: -90, max: 90, step: 5, u: '°', dp: 0 },
  laz: { label: 'Points toward (azimuth)', path: ['az'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  lel: { label: 'Points up or down (−90° straight down)', path: ['el'], min: -90, max: 90, step: 5, u: '°', dp: 0 },
  lroll: { label: 'Rolled about its length', path: ['roll'], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  llen: { label: 'Length', path: ['length'], min: 0.02, max: 0.6, hmax: 3, step: 0.005, u: 'm', dp: 3 },
  smass: { label: 'Mass', path: ['mass'], min: 0.001, max: 0.05, hmin: 0.0001, hmax: 1, step: 0.001, u: 'g', dp: 1, k: 1000 },
  jmass: { label: 'Servo mass', path: ['mass'], min: 0.002, max: 0.2, step: 0.005, u: 'kg', dp: 3 },
  range: { label: 'Servo limit ±', path: ['range'], min: 5, max: 90, step: 1, u: '°', dp: 0 },
  rate: { label: 'Servo speed', hmax: 5000,  path: ['rate'], min: 20, max: 1000, step: 10, u: '°/s', dp: 0 },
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
  lreach: { label: 'Reach (how close a thing must be to grab it)', path: ['reach'], min: 0.02, max: 0.3, step: 0.005, u: 'cm', dp: 1, k: 100 },
  ltravel: { label: 'Time to open or close', path: ['travel'], min: 0.03, max: 1, hmax: 5, step: 0.01, u: 'ms', dp: 0, k: 1000 },
  lmass: { label: 'Latch mass', path: ['mass'], min: 0.005, max: 0.2, step: 0.005, u: 'kg', dp: 3 },
  // sensors
  mr: { label: 'Mount roll', path: ['mount', 0], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  mp: { label: 'Mount pitch', path: ['mount', 1], min: -90, max: 90, step: 5, u: '°', dp: 0 },
  my: { label: 'Mount yaw', path: ['mount', 2], min: -180, max: 180, step: 5, u: '°', dp: 0 },
  rateImu: { label: 'Sample rate', hmin: 10, hmax: 8000,  path: ['rate'], min: 50, max: 2000, step: 50, u: 'Hz', dp: 0 },
  rateMag: { label: 'Sample rate', path: ['rate'], min: 10, max: 200, step: 10, u: 'Hz', dp: 0 },
  rateBaro: { label: 'Sample rate', path: ['rate'], min: 5, max: 100, step: 5, u: 'Hz', dp: 0 },
  rateFix: { label: 'Update rate', path: ['rate'], min: 1, max: 200, step: 1, u: 'Hz', dp: 0 },
  latImu: { label: 'Delay', path: ['latency'], min: 0, max: 50, step: 0.5, u: 'ms', dp: 1 },
  lat: { label: 'Delay', hmax: 2000,  path: ['latency'], min: 0, max: 300, step: 1, u: 'ms', dp: 0 },
  gyroNoise: { label: 'Gyro noise', path: ['gyroNoise'], min: 0, max: 1, step: 0.01, u: '°/s', dp: 2 },
  gyroBias: { label: 'Gyro turn-on bias (σ)', path: ['gyroBias'], min: 0, max: 5, step: 0.05, u: '°/s', dp: 2 },
  scaleErr: { label: 'Scale error (σ)', path: ['scaleErr'], min: 0, max: 0.05, step: 0.001, u: '%', dp: 1, k: 100 },
  misalign: { label: 'Axis misalignment (σ)', path: ['misalign'], min: 0, max: 2, step: 0.05, u: '°', dp: 2 },
  gyroDrift: { label: 'Gyro bias drift', path: ['gyroDrift'], min: 0, max: 0.2, step: 0.005, u: '°/s/√s', dp: 3 },
  accNoise: { label: 'Accel noise', path: ['accNoise'], min: 0, max: 0.5, step: 0.01, u: 'm/s²', dp: 2 },
  accBias: { label: 'Accel bias (σ)', path: ['accBias'], min: 0, max: 0.5, step: 0.01, u: 'm/s²', dp: 2 },
  vib: { label: 'Vibration pickup (mounting)', path: ['vib'], min: 0, max: 3, step: 0.1, u: '×', dp: 1 },
  magNoise: { label: 'Noise', path: ['noise'], min: 0, max: 0.1, step: 0.002, u: '% of field', dp: 1, k: 100 },
  softIron: { label: 'Soft-iron distortion (σ)', path: ['softIron'], min: 0, max: 0.3, step: 0.005, u: '%', dp: 1, k: 100 },
  hardIron: { label: 'Hard-iron offset (σ)', path: ['hardIron'], min: 0, max: 0.5, step: 0.01, u: '% of field', dp: 0, k: 100 },
  interference: { label: 'Motor interference', path: ['interference'], min: 0, max: 3, step: 0.1, u: '×', dp: 1 },
  baroNoise: { label: 'Noise', path: ['noise'], min: 0, max: 0.5, step: 0.01, u: 'm', dp: 2 },
  baroDrift: { label: 'Drift', path: ['drift'], min: 0, max: 0.05, step: 0.001, u: 'm/√s', dp: 3 },
  fixNoise: { label: 'Noise', path: ['noise'], min: 0, max: 1, step: 0.001, u: 'm', dp: 3 },
  wander: { label: 'Wandering error (σ)', path: ['wander'], min: 0, max: 3, step: 0.01, u: 'm', dp: 2 },
  rateFlow: { label: 'Sample rate', path: ['rate'], min: 10, max: 400, step: 10, u: 'Hz', dp: 0 },
  rateTof: { label: 'Sample rate', path: ['rate'], min: 1, max: 18, step: 1, u: 'Hz', dp: 0 },
  flowNoise: { label: 'Flow noise (good texture)', path: ['noise'], min: 0, max: 0.3, step: 0.005, u: 'rad/s', dp: 3 },
  flowScale: { label: 'Scale error (σ)', path: ['scale'], min: 0, max: 0.1, step: 0.005, u: '%', dp: 1, k: 100 },
  flowMax: { label: 'Max flow rate', path: ['maxRate'], min: 1, max: 15, step: 0.5, u: 'rad/s', dp: 1 },
  rangeMax: { label: 'Rangefinder max range', path: ['maxRange'], min: 0.5, max: 40, step: 0.5, u: 'm', dp: 1 },
  rangeNoise: { label: 'Rangefinder noise', path: ['rangeNoise'], min: 0, max: 0.1, step: 0.002, u: 'm', dp: 3 },
  velNoise: { label: 'Velocity noise', path: ['velNoise'], min: 0, max: 0.5, step: 0.01, u: 'm/s', dp: 2 },
};
const FIX_TUNED = ['rateFix', 'lat', 'fixNoise', 'wander', 'velNoise'];
const getP = (o, p) => p.reduce((a, k) => a[k], o);
function setP(o, p, v) { const last = p[p.length - 1]; p.slice(0, -1).reduce((a, k) => a[k], o)[last] = v; }
const fmtV = (v, d) => (d.k ? v * d.k : v).toFixed(d.dp) + ' ' + d.u;
let openSet = new Set();
// How a servo is mounted: which way it swings what it carries (see swingOf), relative to what it's on.
const swingTag = j => { const p = swingPreset(j), w = swingOf(j); return 'swings ' + (p ? p.label.toLowerCase() : `${w.swing.toFixed(0)}°`) + (Math.abs(w.lean) > 0.5 ? `, lean ${w.lean.toFixed(0)}°` : ''); };
const ROD_PRESETS = [['down', 'Straight down', 0, -90], ['fwd', 'Forward', 0, 0], ['back', 'Back', 180, 0], ['left', 'Left', 90, 0], ['right', 'Right', -90, 0], ['up', 'Straight up', 0, 90], ['custom', 'Custom direction', null, null]];
const near = (a, b) => Math.abs(((a - b + 540) % 360) - 180) < 0.5;
function presetOf(list, az, el) { const p = list.find(([k, , a, e]) => k !== 'custom' && Math.abs(el - e) < 0.5 && (Math.abs(e) > 89.5 || near(az, a))); return p ? p[0] : 'custom'; }
function linkPointing(l) { const k = presetOf(ROD_PRESETS, l.az, l.el); return k === 'custom' ? `${l.az}° / ${l.el}°` : ROD_PRESETS.find(p => p[0] === k)[1].toLowerCase(); }
function summary(c) {
  const on = parentOf(c), p = `(${c.pos[0].toFixed(2)}, ${c.pos[1].toFixed(2)}, ${c.pos[2].toFixed(2)})` + (on ? ` · on ${on.name}` : '');
  if (c.type === 'link') { const n = descendants(c).length; return `${Math.round(c.length * 100)} cm · ${linkPointing(c)} · carries ${n}${on ? ' · on ' + on.name : ''}`; }
  if (c.type === 'motor') return `${c.tmax.toFixed(1)} N · ${c.push ? 'pusher · ' : ''}${c.spin > 0 ? 'CCW' : 'CW'} · ${p}${c.health < 100 ? ' · ' + c.health + '%' : ''}`;
  if (c.type === 'joint') { const n = descendants(c).length; return `${swingTag(c)} · ${steerJoints().includes(c) ? 'steering ±' + c.range + '°' : 'set to ' + c.manual + '°'} · carries ${n} part${n === 1 ? '' : 's'} · ${p}`; }
  if (c.type === 'mass' && isWing(c)) return `${c.mass.toFixed(2)} kg wing · span ${c.size[1].toFixed(2)} m · chord ${c.size[0].toFixed(2)} m · ${(c.inc || 0).toFixed(1)}° · ${p}`;
  if (c.type === 'mass') return `${c.mass.toFixed(2)} kg ${c.battery ? 'battery' : c.camera ? 'camera' : c.model ? (PART_CATEGORIES[c.category] || 'Payload').toLowerCase() : c.shape}${c.known ? '' : ' · unknown'} · ${p}`;
  if (c.type === 'latch') { const n = descendants(c).length; return `${c.closed ? 'closed' : 'open'} at take-off · holds ${n} part${n === 1 ? '' : 's'} · reach ${Math.round((c.reach ?? 0.08) * 100)} cm · ${p}`; }
  if (c.type === 'sensor') {
    const u = (c.known ? '' : ' · mount unknown'), g = Math.round(c.mass * 1000) + ' g · ';
    if (c.kind === 'imu') return `${g}${c.rate} Hz · gyro ±${c.gyroNoise.toFixed(2)}°/s${u} · ${p}`;
    if (c.kind === 'mag') return `${g}${c.rate} Hz · ×${c.interference.toFixed(1)} interference${u} · ${p}`;
    if (c.kind === 'baro') return `${g}${c.rate} Hz · ±${c.noise.toFixed(2)} m${u} · ${p}`;
    if (c.kind === 'flow' || c.kind === 'tof') return `${g}${c.rate} Hz · range ${c.maxRange} m${u} · ${p}`;
    return g + `${c.quality === 'custom' ? 'Custom' : FIX_QUALITY[c.quality].label} · ${c.rate} Hz · ${c.latency} ms${c.dropout ? ' · no fix' : ''}${u}`;
  }
  return `${c.mass.toFixed(2)} kg on ${c.length.toFixed(2)} m${c.known ? '' : ' · unknown'}`;
}
// A labelled value with a slider and a box you can type into. The slider covers the usual range;
// typed values may go further, up to hmin/hmax. `get`/`set` work in SI units, the box shows d.k × value.
// A typed value outside the limits is clamped, and a note beside the box says so for a moment. d.ends: words
// for the two ends of the slider (the scale), shown under it. d.int: whole numbers only.
// A number: a slider over the usual range, and a box where you can type anything past it (a 200 kg payload, a
// 3 m rod). Typing keeps only what makes sense physically: no zero or negative for something that must be positive
// (a mass, a size), fractions and percentages within their range (d.hard: a field whose range is real).
// A servo's swing, relative to what it's mounted on: quick picks, then the exact angle and lean.
function hingeFields(c, rerender) {
  const pre = swingPresets(c), cur = swingPreset(c);
  const seg = el('div', { class: 'seg seg-sm seg-fill', role: 'group', 'aria-label': 'Swings' });
  for (const o of pre) {
    const b = UI.button( { type: 'button', 'aria-pressed': String(!!cur && cur.k === o.k), text: o.label, 'data-focus-key': `swing-${c.id}-${o.k}` });
    b.addEventListener('click', () => { setSwing(c, o.deg, 0); edited(c, 'swing'); rerender(); });
    seg.append(b);
  }
  const f = (key, label, min, max, get, set) => {
    const r = numField(`f-${c.id}-${key}`, { label, min, max, step: 1, u: '°', dp: 0 }, get, v => { set(v); edited(c, 'swing'); });
    if (!cardRefresh.has(c.id)) cardRefresh.set(c.id, []); cardRefresh.get(c.id).push(r.refresh);
    return r.node;
  };
  return [el('div', { class: 'field stack' }, el('span', { class: 'flab', text: 'Swings' }), seg),
    f('swingdeg', 'Swing direction', -180, 180, () => swingOf(c).swing, v => setSwing(c, v)),
    f('swinglean', 'Hinge lean (cone sweep)', -80, 80, () => swingOf(c).lean, v => setSwing(c, swingOf(c).swing, v)),
    el('p', { class: 'hint', text: `Which way it swings what it carries. Relative to ${mountName(c)}: 0° swings toward ${swingRefName(c)}, and it stays that way when ${mountName(c)} moves.` })];
}
const cardRefresh = new Map();   // component id -> functions that redraw its open card's values
function slider(c, key) {
  const d = FD[key];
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
    setText(p, `At the ${designVref()} V reference (the pack's ${cfg.battery?.cells || 4}S at 4 V a cell): ${Math.round(propOmega(c) * 60 / (2 * Math.PI)).toLocaleString()} rpm · torque ratio κ ${kappaOf(c).toFixed(4)} m · ${Math.round(w)} W generic hover shaft-power estimate at half thrust${c.propPhysics?.rows ? ' (use imported torque for actual power)' : ''}`);
  };
  put(); if (!cardRefresh.has(c.id)) cardRefresh.set(c.id, []); cardRefresh.get(c.id).push(put);
  return p;
}
function refreshCard(c) {
  for (const f of cardRefresh.get(c.id) || []) f();
  const s = document.querySelector(`[data-id="${c.id}"] .comp-sum`); if (s) s.textContent = summary(c);
}
function selectF(c, key, label, opts, onchg) {
  const id = `f-${c.id}-${key}`; const s = UI.select( { id });
  for (const [v, t] of opts) { const o = el('option', { value: v, text: t }); if (String(c[key]) === String(v)) o.selected = true; s.append(o); }
  s.addEventListener('change', () => { const v = s.value; c[key] = v === 'true' ? true : v === 'false' ? false : isNaN(+v) ? v : +v; edited(c, key); if (onchg) onchg(); });
  return el('div', { class: 'field' }, el('label', { for: id, text: label }), s);
}
function checkF(c, key, label) {
  const id = `f-${c.id}-${key}`; const i = UI.input( { type: 'checkbox', id }); i.checked = !!c[key];
  i.addEventListener('change', () => { c[key] = i.checked; edited(c, key); });
  return el('label', { class: 'check', for: id }, i, label);
}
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
  // Attached to: the frame, or any servo joint that isn't this part or below it.
  const holders = partMountOptions(c);
  const aid = `f-${c.id}-parent`, asel = UI.select( { id: aid });
  for (const [v, t] of holders) { const o = el('option', { value: v, text: t }); if (String(c.parent ?? '') + (c.parentPoint ? '|' + c.parentPoint : '') === v) o.selected = true; asel.append(o); }
  asel.addEventListener('change', () => { partChooseMount(c, asel.value); if (c.type === 'hang') reseatPend(c); structural(); });
  b.append(physF(el('div', { class: 'field' }, el('label', { for: aid, text: 'Attached to' }), asel)));
  const own = partOwnMountField(c); if (own) b.append(physF(own));
  const pos = physF(el('div', { class: 'subgrid' }, slider(c, 'x'), slider(c, 'y'), slider(c, 'z')));
  if (parentOf(c) || isHolder(c)) b.append(el('p', { class: 'hint phys-f', text: 'Positions are body axes with every servo at 0°; the servos above a part carry it from there. Moving or turning a servo or rod carries what\'s on it.' }));
  const presetSel = (list, kAz, kEl, label) => {   // quick directions, with the exact angles below
    const id = `f-${c.id}-${kAz}-preset`, sel = UI.select( { id }), cur = presetOf(list, c[kAz], c[kEl]);
    for (const [k, t] of list) { const o = el('option', { value: k, text: t }); if (k === cur) o.selected = true; sel.append(o); }
    sel.addEventListener('change', () => { const p = list.find(x => x[0] === sel.value); if (p[2] == null) return; c[kAz] = p[2]; c[kEl] = p[3]; edited(c, kAz); rerender(); });
    return el('div', { class: 'field' }, el('label', { for: id, text: label }), sel);
  };
  const spinSel = () => selectF(c, 'spin', 'Spin, facing the prop', [[1, 'CCW'], [-1, 'CW']]);
  const pushSel = () => selectF(c, 'push', 'Prop', [['false', 'Pulls (tractor)'], ['true', 'Pushes (pusher)']], rerender);
  const rerender = () => keepFocus(() => { for (const n of document.querySelectorAll(`[data-id="${c.id}"]`)) n.replaceWith(compCard(c, n.dataset.only ? { only: n.dataset.only, bare: true } : undefined)); });
  if (c.type === 'motor') {
    b.append(pos, slider(c, 'tilt'), slider(c, 'az'), slider(c, 'tmax'), slider(c, 'prop'), pushSel(), spinSel(), selectF(c, 'pitch', 'Blade pitch', [['fixed', 'Fixed: speed sets thrust'], ['collective', 'Collective: governed speed, pitch sets thrust']]), slider(c, 'tau'), slider(c, 'fm'), propInfo(c), slider(c, 'mass'), slider(c, 'health'), checkF(c, 'healthKnown', 'Controller knows the health'),
      el('span', { class: 'lbl', text: 'Heat, sensing and failure' }),
      checkF(c, 'tsens', 'Temperature sensor on the motor'), checkF(c, 'telem', 'ESC telemetry (reports rpm and current)'),
      slider(c, 'tmaxC'), slider(c, 'cool'), checkF(c, 'failHeat', 'Overheating damages it'),
      selectF(c, 'failMode', 'When it fails', [['stop', 'It stops'], ['loss', 'It loses thrust']], rerender));
    if (c.failMode === 'loss') b.append(slider(c, 'failLoss'));
    if (typeof motorTestBox === 'function') b.append(motorTestBox(c));   // (spin it alone on the real drone: drone-card.js)
    b.append(el('p', { class: 'hint', text: 'It heats from the current in its windings and cools faster with the prop spinning. Past its limit its magnet weakens for good; 35 °C past it, it fails the way you set here. You can also break it from the Health panel while flying. The sensors are what the supervisor has to go on: without a temperature sensor it estimates the heat from the ESC\'s current, and without either it can\'t see it.' }),
      el('p', { class: 'hint', text: 'The shaft points from the motor to the prop. A puller\'s thrust points along it, toward the prop; a pusher\'s prop is pitched the other way, so its thrust points back toward the motor and it blows air away past the prop. The motor, ESC and prop are simulated from these: prop speed, current and torque, spin-up and spin-down, the throttle curve and the battery sag all follow. Hidden values are real hardware traits the controller isn\'t told. Calibrate measures them.' }));
  } else if (c.type === 'joint') {
    const carried = descendants(c), steer = motorsUnder(c).length > 0;
    b.append(el('p', { class: 'hint', text: carried.length ? 'Carries: ' + carried.map(x => x.name).join(', ') + '.' : 'Nothing is attached yet. Set a part\'s "Attached to" to this servo.' }));
    b.append(el('span', { class: 'lbl', text: 'Pivot' }), pos, el('span', { class: 'lbl', text: 'Swing' }), ...hingeFields(c, rerender),
      el('span', { class: 'lbl', text: 'Control' }),
      selectF(c, 'mode', 'Servo control', [['auto', steer ? 'Allocator steers it' : 'Allocator steers it (needs a motor on it)'], ['manual', 'Set by me']], rerender));
    if (c.mode === 'manual' || !steer) b.append(slider(c, 'manual'));
    b.append(slider(c, 'range'), slider(c, 'rate'), el('span', { class: 'lbl', text: 'Servo hardware' }),
      slider(c, 'storque'), slider(c, 'slag'), slider(c, 'offset'), checkF(c, 'feedback', 'Servo reports its angle (feedback)'), slider(c, 'jmass'),
      selectF(c, 'failMode', 'When it fails', [['jam', 'It jams where it is'], ['limp', 'It goes limp']]),
      el('p', { class: 'hint', text: 'Speed is no-load; under load it runs slower, and a heavy load or thrust on an arm can hold it off its target (stall torque). Hidden values are traits the controller isn\'t told. Calibrate measures them.' }));
  } else if (c.type === 'link') {
    const carried = descendants(c);
    b.append(el('p', { class: 'hint', text: carried.length ? 'At its far end: ' + carried.map(x => x.name).join(', ') + '.' : 'A stick or lever. Attach parts to it (drag them onto it in the list) and they ride at its far end.' }),
      el('span', { class: 'lbl', text: 'Base' }), pos, presetSel(ROD_PRESETS, 'az', 'el', 'Points'), slider(c, 'laz'), slider(c, 'lel'), slider(c, 'lroll'), slider(c, 'llen'), slider(c, 'mass'),
      checkF(c, 'known', 'Controller knows this rod\'s mass'));
  } else if (c.type === 'mass') {
    if (c.model) b.append(physF(slider(c, 'mass')), pos, physF(partModelFields(c)));
    else b.append(physF(selectF(c, 'aero', 'In the air', [['prism', 'Prism: blunt (drag)'], ['wing', 'Wing: lift and drag']], () => { if (c.aero === 'wing') c.shape = 'box'; edited(c, 'shape'); rerender(); })));
    if (!c.model && isWing(c)) b.append(slider(c, 'mass'), pos, el('div', { class: 'subgrid' }, slider(c, 'wchord'), slider(c, 'wspan'), slider(c, 'wthick')), slider(c, 'inc'),
      el('p', { class: 'hint', text: 'Chord along X (the leading edge forward), span along Y. It lifts as the air meets it at an angle, stalls past about 15°, and catches the wind and the rotors\' wash (the Wing lift and drag formula). On a servo set by you, it is a flap, a tilting wing or an air brake. The flight computers aren\'t told about it: to them it\'s an oddly shaped body.' }));
    else if (!c.model) {
      b.append(physF(selectF(c, 'shape', 'Shape', [['box', 'Box'], ['sphere', 'Sphere'], ['cylinder', 'Cylinder (vertical)']], rerender)), physF(slider(c, 'mass')), pos);
      if (c.shape === 'box') b.append(physF(el('div', { class: 'subgrid' }, slider(c, 'lx'), slider(c, 'ly'), slider(c, 'lz'))));
      else if (c.shape === 'sphere') b.append(physF(slider(c, 'radius'))); else b.append(physF(slider(c, 'radius')), physF(slider(c, 'length')));
    }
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
        el('p', { class: 'hint', text: 'It looks along the part\'s forward (+X) axis, turned by the angles above; the picture\'s top is the part\'s up. The view draws it at this resolution and frame rate (Show → Onboard camera; ⇄ switches between cameras). A fisheye lens bends straight lines as the real one does and can see past 180°. Exposure and the video link\'s delay are not simulated.' }));
    }
  } else if (c.type === 'latch') {
    const held = descendants(c);
    b.append(el('p', { class: 'hint', text: held.length ? 'Holds: ' + held.map(x => x.name).join(', ') + '. Opened in flight, all of it falls away together.' : 'Nothing hangs from it yet: drag a part onto it (a mass, a cable payload, an arm, even a motor or the battery), or pick something up in flight.' }),
      pos, slider(c, 'lreach'), slider(c, 'ltravel'), slider(c, 'lmass'), checkF(c, 'closed', 'Closed at take-off'), checkF(c, 'sense', 'Load switch: it can tell when something hangs from it'),
      el('p', { class: 'hint', text: 'A hook, gripper or electromagnet that a board running the Cargo task opens and closes (Computers tab). Half open, what it holds falls; closed again, it holds whatever loose thing has its top within reach of the hook, snapped under it. The buttons on the view (G) send the command, up the radio when the drone has one.' }));
  } else if (c.type === 'sensor') {
    const mount = physF(el('div', { class: 'subgrid' }, slider(c, 'mr'), slider(c, 'mp'), slider(c, 'my')));
    if (c.kind === 'imu') b.append(pos, mount, slider(c, 'rateImu'), slider(c, 'latImu'), slider(c, 'gyroNoise'), slider(c, 'gyroBias'), slider(c, 'gyroDrift'),
      selectF(c, 'gyroRange', 'Gyro range', [[250, '±250 °/s'], [500, '±500 °/s'], [1000, '±1000 °/s'], [2000, '±2000 °/s']]),
      slider(c, 'accNoise'), slider(c, 'accBias'), selectF(c, 'accRange', 'Accel range', [[2, '±2 g'], [4, '±4 g'], [8, '±8 g'], [16, '±16 g']]), slider(c, 'scaleErr'), slider(c, 'misalign'), slider(c, 'vib'));
    else if (c.kind === 'mag') b.append(pos, mount, slider(c, 'rateMag'), slider(c, 'lat'), slider(c, 'magNoise'), slider(c, 'hardIron'), slider(c, 'softIron'), slider(c, 'interference'));
    else if (c.kind === 'baro') b.append(pos, slider(c, 'rateBaro'), slider(c, 'lat'), slider(c, 'baroNoise'), slider(c, 'baroDrift'));
    else if (c.kind === 'flow') b.append(el('p', { class: 'hint', text: 'Looks along its own −Z (down, with no mount rotation).' }), pos, mount, slider(c, 'rateFlow'), slider(c, 'lat'), slider(c, 'flowNoise'), slider(c, 'flowScale'), slider(c, 'flowMax'), slider(c, 'rangeMax'), slider(c, 'rangeNoise'));
    else if (c.kind === 'tof') b.append(el('p', { class: 'hint', text: 'Measures distance along its own −Z axis (down with no mount rotation).' }), pos, mount, slider(c, 'rateTof'), slider(c, 'lat'), slider(c, 'rangeMax'), slider(c, 'rangeNoise'));
    else {
      const q = selectF(c, 'quality', 'Type', [['gps', 'GPS'], ['rtk', 'RTK GPS'], ['mocap', 'Motion capture'], ['custom', 'Custom']], () => {
        if (c.quality !== 'custom') Object.assign(c, fixDefaults(c.quality)); rerender(); save();
      });
      b.append(q, el('p', { class: 'hint', text: 'Antenna or marker position:' }), pos, slider(c, 'rateFix'), slider(c, 'lat'), slider(c, 'fixNoise'), slider(c, 'wander'), slider(c, 'velNoise'), checkF(c, 'dropout', 'Signal lost (no fix)'));
    }
    b.append(physF(slider(c, 'smass')), physF(checkF(c, 'known', c.kind === 'baro' ? 'Controller knows the position' : c.kind === 'fix' ? 'Controller knows the antenna position' : 'Controller knows the position and mount')));
  } else {
    b.append(el('p', { class: 'hint', text: 'Attachment point:' }), pos, slider(c, 'cable'), slider(c, 'mass'), checkF(c, 'known', 'Controller knows the static load'));
  }
  if (typeof flightPhysicsFields === 'function') { const fp = physF(flightPhysicsFields(c)); b.append(fp); if (fp.deviceDraw && (c.type === 'mass' || c.type === 'sensor')) b.insertBefore(fp.deviceDraw, fp); }   // (a draw is the part's own, outside the physical model)
  if (c.type === 'motor' && (flightMotor(c).kind !== 'generic' || c.propPhysics?.rows)) {
    for (const key of ['tmax', 'tau']) b.querySelectorAll(`[id^="f-${c.id}-${key}"]`).forEach(input => { input.disabled = true; input.title = 'Derived by the fixed physical model'; });
  }
  b.append(physF(partMassFields(c)));
  if (only) for (const n of [...b.children]) if (n.classList.contains('phys-f') !== (only === 'phys')) n.remove();
  return b;
}
function compCard(c, opt) {
  if (opt && opt.only) {   // half of the editor, without its header (Computers: the row above already names it)
    const card = UI.card({ class: 'comp open bare', 'data-id': c.id, 'data-only': opt.only }, el('span', { class: 'comp-name', hidden: true, text: c.name }), compBody(c, opt.only));
    return card;
  }
  const open = openSet.has(c.id);
  const head = UI.button( { class: 'comp-head', type: 'button', 'aria-expanded': String(open), 'data-focus-key': 'head-' + c.id }, el('span', { class: 'tag tag-' + c.type, text: tagOf(c) }), el('span', { class: 'comp-name', text: c.name }), el('span', { class: 'comp-sum', text: summary(c) }));
  const del = UI.button( { class: 'icon-btn', type: 'button', 'aria-label': 'Remove ' + c.name, title: 'Remove', text: '×', 'data-focus-key': 'del-' + c.id });
  del.addEventListener('click', () => {   // parts on a removed joint move to what the joint was on
    for (const x of cfg.comps) if (x.parent === c.id) x.parent = c.parent ?? null;
    cfg.comps = cfg.comps.filter(x => x !== c); openSet.delete(c.id); structural();
  });
  const selected = typeof edit !== 'undefined' && edit.sel === c.id;
  const grip = el('span', { class: 'grip', title: 'Drag onto a servo or rod to attach', 'aria-hidden': 'true', text: '⠿' });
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
  const fHead = UI.button({ class: 'comp-head', type: 'button', 'aria-expanded': String(fOpen), 'data-focus-key': 'head-frame', id: 'frameHead', title: 'The frame: its shape, size and mass. Drop a part here to take it off a servo or rod.' },
    el('span', { class: 'tag tag-frame', text: 'Frame' }), el('span', { class: 'comp-name', text: frameWing() ? 'Frame (wing)' : 'Frame' }), el('span', { class: 'comp-sum', id: 'frameSum', text: frameSummary() }));
  fHead.addEventListener('click', () => { const open = openSet.has('frame'); openSet.clear(); if (!open) openSet.add('frame'); renderComps(); });
  frameShapeBox.hidden = !fOpen;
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
      el('span', { class: 'tag tag-sensor', text: 'Elec' }), el('span', { class: 'comp-name', text: elec.length + ' electronic part' + (elec.length === 1 ? '' : 's') + ' → Computers' }), el('span', { class: 'comp-sum', text: Math.round(g * 1000) + ' g · ' + names }));
    go.addEventListener('click', () => { if (typeof compFocus === 'function') { bench.want = true; UI_PANELS.editor.select('form'); } });
    L.append(UI.card({ class: 'comp elec-row' }, el('div', { class: 'comp-top' }, go)));
  }
  const air = cfg.comps.filter(x => !partIsElec(x)), na = actuators().length, nj = joints().length, np = air.length - na - nj;
  $('#compCount').textContent = `${na} motor${na === 1 ? '' : 's'} · ${nj} servo${nj === 1 ? '' : 's'} · ${np} other · ${elec.length} electronic`;
}
function edited(c, key) {
  if (c.type === 'mass' && c.battery && key === 'mass') {
    c.batteryAutoMass = false; const checkbox = document.getElementById(`physics-${c.id}-auto`); if (checkbox) checkbox.checked = false;
  }
  undoKey = `${c.id}:${key}`;   // repeated edits to the same field (a slider or handle drag) are one undo step
  if (c.type === 'sensor' && c.kind === 'fix' && FIX_TUNED.includes(key) && c.quality !== 'custom') {
    c.quality = 'custom'; const q = document.getElementById(`f-${c.id}-quality`); if (q) q.value = 'custom';
  }
  if (isHolder(c)) carryAlong(c);
  recomputeProps(); if (c.type === 'hang' && (key === 'cable' || key === 'x' || key === 'y' || key === 'z')) reseatPend(c);
  if (c.type === 'motor' && (key === 'prop' || key === 'tmax' || key === 'fm')) refreshCard(c);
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
  else if (type === 'joint') c = mkJoint('Servo ' + (joints().length + 1), -0.3, 0, 0.02, { hingeAz: 90 });
  else if (type === 'tilt') { const k = joints().length + 1, pr = mkServoMotor('Rotor ' + k, -0.3, 0, 0.02, { hingeAz: 90 }); cfg.comps.push(pr[0]); c = pr[1]; root = pr[0]; }
  else if (type === 'mass') c = mkMass('Mass ' + n, 0.1, 0, -0.04, { mass: 0.15 });
  else if (type === 'battery') { const k = cfg.comps.filter(x => x.type === 'mass' && x.battery).length; c = mkMass(k ? 'Battery ' + (k + 1) : 'Battery', 0, 0, -0.035, { battery: true, mass: 0.18, size: [0.1, 0.04, 0.03] }); }
  else if (type === 'hang') c = mkHang('Cable ' + n, 0, 0, -0.03);
  else if (type === 'latch') c = mkLatch('Latch ' + n, 0, 0, -0.04);
  else if (type === 'wing') c = mkMass('Wing ' + (cfg.comps.filter(x => isWing(x)).length + 1), 0, 0, 0.06, { shape: 'box', size: [0.1, 0.7, 0.01], mass: 0.06, aero: 'wing', inc: 6 });
  else {
    const k = cfg.comps.filter(x => x.type === 'sensor' && x.kind === type).length + 1;
    const at = { imu: [0.05, 0, 0.01], mag: [0.1, 0, 0.05], baro: [-0.03, -0.02, 0.005], fix: [-0.05, 0, 0.09], flow: [0, -0.03, -0.03], tof: [0, 0.03, -0.03] }[type];
    c = mkSensor(type, SENSOR_KINDS[type] + ' ' + k, ...at);
  }
  cfg.comps.push(c); placeNew(root || c, place);
  if (type === 'latch') latchNeedsBoard();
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
  const acts = actuators(); if (!acts.length) { box.append(el('p', { class: 'hint', text: 'No actuators attached.' })); return; }
  for (const c of acts) {
    const fill = el('div', { class: 'fill' }), mk = el('div', { class: 'act' }); const val = el('span', { class: 'av' });
    box.append(el('div', { class: 'arow' }, el('span', { class: 'an', text: c.name, title: c.name }), el('div', { class: 'tbar' }, fill, mk), val));
    actRows.set(c.id, { fill, mk, val });
  }
  for (const j of joints()) {   // servo joints: where the angle sits in its range (middle = 0°)
    const mk = el('div', { class: 'act' }), cmd = el('div', { class: 'act cmd' }); const val = el('span', { class: 'av' });
    box.append(el('div', { class: 'arow jrow' }, el('span', { class: 'an', text: j.name, title: j.name }), el('div', { class: 'tbar jbar' }, cmd, mk), val));
    actRows.set(j.id, { mk, cmd, val, joint: true });
  }
}
const fmtSign = v => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1);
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
    const R = j.range || 1, pos = a => `calc(${(clamp(0.5 + a * R2D / (2 * R), 0, 1) * 100).toFixed(1)}% - 1px)`, t = jointTarget(j);
    r.mk.style.left = pos(st.th); r.cmd.style.left = pos(t);
    r.val.textContent = `${fmtSign(st.th * R2D)}° → ${fmtSign(t * R2D)}°`;
    r.val.title = steerJoints().includes(j) ? 'Actual angle → commanded' : 'Actual angle → the angle you set';
  }
}
// Allocation preference sliders, and a live readout of rotor power and the tightest allowance.
const allocFieldRefs = [], allocOff = {};
function buildAllocFields() {
  const box = $('#allocFields'); box.textContent = '';
  const f = (key, label) => { const n = numField('ap-' + key, { label, min: 0, max: 0.2, step: 0.005, u: '', dp: 3, ends: ['0 off', '0.2 strongest'] }, () => allocPrefs[key], v => { allocPrefs[key] = v; save(); }); allocFieldRefs.push(n.refresh); allocOff[key] = n.setOff; return n.node; };
  box.append(f('allowance', 'Keep margin (allowance)'), f('efficiency', 'Save power (efficiency)'), f('servoMove', 'Servo move cost (uses speed and lag)'));
  const m = numField('ap-mix', { label: 'Mixed steering: servos\' share of sideways force', min: 0, max: 1, step: 0.05, u: '%', dp: 0, k: 100, ends: ['0: the body leans', '100: servos only'] }, () => steerMix.share, v => { steerMix.share = v; steerMix.rho = 1; save(); });
  allocFieldRefs.push(m.refresh); allocOff.mix = m.setOff; $('#mixSlot').append(m.node);
}
function syncAllocFields() {   // what doesn't apply to this airframe or steering is greyed out, with why
  const nj = joints().length, steer = steerJoints().length;
  allocOff.servoMove(!nj, 'No servos on this airframe.');
  allocOff.mix(mode !== 'mixed' || !steer, mode !== 'mixed' ? 'Used only when Steering is Mixed.' : 'No servos steer this airframe.');
  $('#mixSlot').hidden = mode !== 'mixed';
  // Mixed and Stay level push sideways by tilting rotors: they need a servo that swings one.
  for (const id of ['modeMixed', 'modeLevel']) { const b = $('#' + id); b.disabled = !steer && b.getAttribute('aria-pressed') !== 'true'; b.title = steer ? '' : 'Needs a servo that tilts a rotor (Motor on servo)'; }
  setText($('#steerNote'), !steer ? 'Only leaning: no servo tilts a rotor on this airframe.' + (mode !== 'tilt' ? ' Pick Tilt body.' : '') : 'Part of the design: the flight controller reads it when it starts (it\'s in its airframe file), so a change starts the flight again.');
}
function updateAllocInfo() {
  let P = (S.battV || 0) * (S.battI || 0), tight = null;   // electrical power from the pack
  for (const c of actuators()) {
    const st = act.get(c.id); if (!st) continue;
    const m = Math.min(st.u || 0, 1 - (st.u || 0)); if (!tight || m < tight.m) tight = { c, m };
  }
  for (const j of steerJoints()) { const st = jst.get(j.id); if (!st) continue; const ms = (j.range * D2R - Math.abs(st.th)) / (2 * j.range * D2R); if (!tight || ms < tight.m) tight = { c: j, m: ms, servo: true }; }
  setText($('#allocSmall'), (tight ? `≈ ${Math.round(P)} W · tightest ${tight.c.name} ${Math.round(tight.m * 100)}%` : '') +
    (mode === 'mixed' ? ` · servos take ${Math.round(mixShare() * 100)}% sideways` : ''));
}
// The check can take tens of milliseconds for a layout with several servo rotors, so a burst of edits (a
// slider or handle drag) runs it once, after the burst settles, instead of on every step.
let envTimer = null;
function refreshEnvelope() {
  clearTimeout(envTimer);
  envTimer = setTimeout(() => { envTimer = null; try { envRes = envelopeCalc(); } catch (e) { envRes = null; } renderEnvelope(); }, 60);
}
function renderEnvelope() {
  const r = envRes; if (!r) return;
  setTile('tileAir', r.title, r.k === 6 ? '6-axis (stay level)' : mode === 'mixed' ? '4-axis (mixed)' : '4-axis (tilt body)', r.verdict, `${r.title}: ${r.why} (the Control tab has the headroom on each axis)`);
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
    const fmt = t => !isFinite(t) ? '—' : u === 'g' ? (t / G).toFixed(2) + ' g' : u === 'lin' ? t.toFixed(1) + ' m/s²' : t.toFixed(lab === 'Yaw' ? 1 : 0) + ' rad/s²';
    const scale = u === 'g' ? 2 * G : u === 'lin' ? 6 : lab === 'Yaw' ? 20 : 200;
    const lim = u === 'g' ? 0.15 * G : u === 'lin' ? 0.5 : lab === 'Yaw' ? 0.5 : 5;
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
  const cm = truth.c.map(x => (x * 1000).toFixed(0)).join(', '); const dc = nrm(sub(truth.c, model.c)) * 1000;
  const rows = [['Rigid mass', truth.m.toFixed(3) + ' kg'], ['On cables', mp.toFixed(3) + ' kg'], ['Thrust / weight', tw.toFixed(2)], ['True CoG from hub', `(${cm}) mm`],
    ["Controller's CoG error", dc.toFixed(0) + ' mm'], ['Controller rigid mass error', ((model.m - truth.m) * 1000).toFixed(0) + ' g'],
    ['Inertia Ixx / Iyy / Izz', `${(truth.J[0] * 1000).toFixed(1)} / ${(truth.J[4] * 1000).toFixed(1)} / ${(truth.J[8] * 1000).toFixed(1)} g·m²`]];
  syncKv($('#massKv'), rows);
  if (typeof renderBattSmall === 'function') renderBattSmall();
}
const goForm = () => UI_PANELS.editor.select('form');
// Phones: the header is one line (play/pause, the airframe, share) until ⋯ opens the rest.
$('#hdrMore').addEventListener('click', () => { const o = $('#topBar').classList.toggle('open'); $('#hdrMore').setAttribute('aria-expanded', String(o)); });
$('#tileCode').addEventListener('click', goForm);
// The launch banner: from a reset to flying, what the drone is doing and waiting for (as a game shows it), and why
// it's stuck when it is (a refusal to arm, a position that won't settle). It fades once it flies.
const launchUi = { key: '', flyT: null };
function renderLaunch() {
  const box = $('#liftoff'); if (!box) return;
  const P = brt.pilot, nav = hasTask('nav'), throwing = launchMode === 'throw' && hasTask('learn');
  const steps = ['Computers', 'Level', 'Armed', ...(nav ? ['Position'] : []), throwing ? 'Thrown' : 'Airborne'];
  let k = -1, title = '', sub = '', tone = '';
  if (P.phase !== 'flying') launchUi.flyT = null;
  const starting = !brt.err || /^starting/.test(brt.err);
  if (editMode || S.crashed || liveOn()) title = '';
  else if (!cargo.power) { const why = powerWhy(); title = 'No power'; sub = why === 'the battery is off the drone' ? 'The battery is off the drone. Reset (R) to start again.' : why === 'no battery on the drone' ? 'No battery on the drone: add one (Airframe → Add a part → Battery).' : 'The battery isn\'t connected: connect it in Computers → Power.'; tone = 'bad'; }
  else if (!brt.ready) { k = 0; title = starting ? 'Starting up' : 'Can\'t start'; sub = starting ? 'Loading the flight program onto each board' : brt.err; tone = starting ? '' : 'bad'; }
  else if (P.phase === 'ground') { k = 1; title = 'Levelling'; sub = 'The flight core\'s attitude settles while it stands still'; }
  else if (P.phase === 'arming') {
    k = 2; title = 'Arming';
    if (P.t > 0.15 && brt.fcState !== 1) { sub = 'It won\'t arm: ' + (brt.fcWhy || 'no reason given') + '. Trying again.'; tone = 'warn'; } else sub = 'The motors spin up to idle';
  } else if (P.phase === 'takeoff' && nav && brt.navOut && !brt.navOut.ready) {
    const refs = [sensorsOf('fix').length ? 'GPS' : '', sensorsOf('flow').length ? 'optical flow' : '', sensorsOf('baro').length ? 'barometer' : ''].filter(Boolean).join(', ') || 'sensors';
    k = 3; title = 'Finding its position'; sub = `The navigation's estimate settles on its ${refs} · ${P.t.toFixed(1)} s`;
    if (P.t > 8) { sub += ' (a long wait: is a sensor missing, or its signal lost?)'; tone = 'warn'; }
  } else if (P.phase === 'takeoff') {
    const h0 = brt.home ? brt.home[2] : spawnAt[2], h = Math.max(0, (est.havePos ? est.p[2] : S.p[2]) - h0), to = Math.max(0.1, setpoint.z - h0);
    k = steps.length - 1; title = 'Taking off'; sub = `${h.toFixed(1)} of ${to.toFixed(1)} m`;
  } else if (P.phase === 'hand') { k = steps.length - 1; title = !thr ? 'Caught' : thr.phase === 'hand' ? 'In the hand' : thr.phase === 'toss' ? 'Throw!' : 'Catching itself'; sub = flightPhaseText(); }
  else if (P.phase === 'flying') {
    if (launchUi.flyT == null) launchUi.flyT = S.t;
    if (S.t - launchUi.flyT < 1.5) { k = steps.length; title = 'Flying'; tone = 'good'; sub = nav ? 'The keys move its target; G works the latches' : 'Angle mode: the keys lean it'; }
  } else if (P.phase === 'landed') { title = 'Landed'; sub = flightPhaseText() + ' · R starts again'; }
  box.hidden = !title;
  box.classList.toggle('fade', P.phase === 'flying' && launchUi.flyT != null && S.t - launchUi.flyT > 1.0);
  if (!title) return;
  setText($('#liftoffTitle'), title); setText($('#liftoffSub'), sub);
  for (const t of ['warn', 'bad', 'good']) box.classList.toggle(t, tone === t);
  const key = steps.join() + '|' + k;
  if (key !== launchUi.key) {
    launchUi.key = key; const ol = $('#liftoffSteps'); ol.textContent = ''; ol.hidden = k < 0;
    steps.forEach((s, i) => ol.append(el('li', { class: i < k ? 'done' : i === k ? 'now' : '', text: s, title: s })));
  }
}
// The status strip on top of the readouts: four tiles that are always there (so nothing below moves), and one line of
// warnings. Tones: good, warn, bad, or none.
function setTile(id, value, sub, tone, title) {
  const t = $('#' + id), cls = 'tile' + (t.tagName === 'BUTTON' ? ' ui-button' : '') + (tone ? ' ' + tone : ''); if (t.className !== cls) t.className = cls;
  setText(t.querySelector('.tv'), value); setText(t.querySelector('.ts'), sub);
  if (title != null && t.title !== title) t.title = title;
}
function updateLive() {
  if (typeof fleet !== 'undefined' && fleet.ready && !fleet.selected) {
    setText($('#hudTime'), `t ${fleet.time.toFixed(1)} s · ${running ? 'running' : 'paused'} · ${fleet.drones.length} drones`);
    syncSp(); return;
  }
  renderDesignHud();
  renderFlightPhysics();
  {   // flight
    const last = hist.err.length ? hist.err[hist.err.length - 1] : 0, P = flightPhaseText();
    if (S.crashed) setTile('tileFly', 'Crashed', S.crashed, 'bad', S.crashed);
    else if (brt.err && !brt.ready) setTile('tileFly', 'Not running', brt.err, 'bad', brt.err);
    else {
      const flying = brt.pilot.phase === 'flying', sub = flying && hasTask('nav') ? (last < 60 ? 'holding its target' : `${Math.round(last)} cm off target`) : brt.fcState !== 1 && brt.fcWhy ? brt.fcWhy : hasTask('nav') ? '' : 'angle mode (no navigation)';
      setTile('tileFly', P.charAt(0).toUpperCase() + P.slice(1), sub, brt.fcState === 3 ? 'bad' : flying ? (hasTask('nav') && last >= 60 ? 'warn' : 'good') : '', `${P}${sub ? ': ' + sub : ''}`);   // (GPS alone is good to a few tens of cm)
    }
  }
  {   // battery
    const soc = Math.max(0, S.batt.soc ?? 1), b = battCfg();
    let other = null;   // the emptiest of the other packs, if there are any
    if (cargo.pmap) for (const [id, e] of cargo.pmap.srcs) { const st = S.packs && S.packs.get(id); if (id !== cargo.pmap.main && e.src.kind === 'battery' && st && (!other || st.soc < other.soc)) other = { name: e.src.name, soc: Math.max(0, st.soc) }; }
    const low = Math.min(soc, other ? other.soc : 1);
    setTile('tileBatt', `${Math.round(soc * 100)}%`, `${(S.battV || 0).toFixed(1)} V · ${b.cells}S` + (other ? ` · ${other.name} ${Math.round(other.soc * 100)}%` : ''), !cargo.power ? 'bad' : low < 0.25 ? 'bad' : low < 0.5 ? 'warn' : 'good', !cargo.power ? 'No power: ' + powerWhy() : null);
    const f = $('#battFill'); if (f) f.setAttribute('width', (10.8 * clamp(cargo.power ? soc : 0, 0, 1)).toFixed(2));
  }
  {   // formulas
    const ed = editedLaws(), bad = ed.filter(L => L.status === 'error').length, nb = computers().boards.length;
    setTile('tileCode', bad ? `${bad} stopped` : ed.length ? `${ed.length} edited` : 'Defaults', `${nb} board${nb === 1 ? '' : 's'}`, bad ? 'bad' : ed.length ? 'accent' : '');
  }
  {   // warnings: one line, the most pressing first
    const w = [];
    if (!S.crashed) {
      const sv = brt.superView; if (sv && sv.mode > 0) w.push(['bad', 'supervisor: ' + (MODE_TXT[sv.mode] || MODE_TXT[0])[0].toLowerCase()]);
      if (typeof anyBroken === 'function' && anyBroken()) w.push(['bad', 'a part is broken (Health)']);
      if (brt.out && brt.out.sat) w.push(['warn', 'a motor at its limit']);
      if (pend.size && [...pend.values()].some(p => p.Tn <= 0.01)) w.push(['warn', 'cable slack']);
      if (S.aero && S.aero.length) {   // the wings' pull, which the flight computers don't know about
        const F = S.aero.reduce((s, e) => add(s, e.F), [0, 0, 0]), f = nrm(F), wt = truth.m * G;
        if (f > 0.05) w.push([f > 0.3 * wt ? 'warn' : '', `wings ${f.toFixed(1)} N (${Math.round(100 * f / wt)}% of its weight)`]);
      }
    }
    const L = $('#liveAlerts'), txt = w.length ? w.map(x => x[1]).join(' · ') : 'No warnings', cls = 'alerts' + (w.length ? ' ' + (w.some(x => x[0] === 'bad') ? 'bad' : w.some(x => x[0] === 'warn') ? 'warn' : 'info') : '');
    if (L.className !== cls) L.className = cls; if (L.dataset.t !== txt) { L.dataset.t = txt; L.textContent = (w.length ? '⚠ ' : '✓ ') + txt; L.title = txt; }
  }
  const R = qmat(S.q); const { hub } = hubState(R);
  if (!editMode) {
    setText($('#hudTime'), `t ${S.t.toFixed(1)} s · ${running ? 'running' : 'paused'}`);
    setText($('#hudPos'), `hub (${hub.map(x => x.toFixed(2)).join(', ')}) m`);
    const vh = hubState(R).vh, gs = Math.hypot(vh[0], vh[1]);
    setText($('#hudCmd'), `speed ${gs.toFixed(1)} m/s · climb ${fmtSign(vh[2])} m/s · heading ${Math.round(setpoint.yaw)}°`);
  }
  {   // the net torque on the drone about its centre of mass, in body axes (roll: X forward, pitch: Y left, yaw: Z up)
    const t = S.tq, f = x => (x < 0 ? '−' : '+') + Math.abs(x).toFixed(3);
    setText($('#hudTq'), view.readouts && (view.rtorque || view.ntorque || view.want) && t && !S.crashed ? `torque · roll ${f(t[0])} · pitch ${f(t[1])} · yaw ${f(t[2])} N·m` : '');
  }
  {   // the wings, together: lift, drag, and the angle of attack and airspeed (the biggest wing's)
    const A = !S.crashed && !editMode && S.aero && S.aero.length ? S.aero : null;
    if (A && view.readouts && (view.lift || view.drag)) {
      const Lv = m3v(R, A.reduce((s, e) => add(s, e.L), [0, 0, 0])), L = nrm(Lv), D = nrm(A.reduce((s, e) => add(s, e.D), [0, 0, 0])), big = A.reduce((a, e) => nrm(e.F) > nrm(a.F) ? e : a);
      setText($('#hudWing'), `wing${A.length > 1 ? 's' : ''} · lift ${L.toFixed(2)} N ${L < 0.01 ? '' : Lv[2] >= 0 ? 'up' : 'down'} · drag ${D.toFixed(2)} N · α ${big.alpha.toFixed(0)}°${Math.abs(big.alpha) > 15 && Math.abs(big.alpha) < 165 ? ' (stalled)' : ''} · air ${big.V.toFixed(1)} m/s`);
    } else setText($('#hudWing'), '');
  }
  $('#kbdHint').hidden = document.hasFocus();
  syncSp(); syncAllocFields();
  updateActs(); updateAllocInfo(); renderEst(); if (hasTask('learn')) renderLearn();
}

/* ───────── state estimate ───────── */
function setSensing(m) { sensing = 'sensors'; }   // the flight computers always fly on their sensors
function renderEst() {
  const chips = []; const chip = (t, c, src) => chips.push({ key: t, src: src || 'calc', text: t, tone: c });
  const has = k => sensorsOf(k).length > 0, fixOk = sensorsOf('fix').some(c => !c.dropout);
  const core = boardOf('core'), nav = boardOf('nav');
  if (!has('imu')) chip('No IMU: attitude is unknown', 'bad');
  if (!has('mag')) chip('No compass: heading drifts', 'warn');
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
  if (!nav) chip('No navigation: angle mode, no position hold', 'warn');
  else {
    if (!fixOk) chip(fs === 'tracking' ? 'No GPS: holding with optical flow, slow drift' : has('fix') ? 'Position fix lost: position drifts' : 'No position fix: position drifts', fs === 'tracking' ? '' : 'warn', has('fix') ? 'sensor' : 'calc');
    if (!has('baro') && !fixOk && !(fs === 'tracking' || fs === 'range only')) chip('No altitude reference', 'warn');
    if (has('imu') && has('mag') && fixOk) chip('All references present', 'good');
  }
  syncChips($('#senseChips'), chips);
  setText($('#estMode'), `attitude: ${core ? core.name : '—'}${nav ? ' · position: ' + nav.name : ''}`);
  const e = estimateErrors(); const f = (v, d, u) => (v == null ? '—' : v.toFixed(d) + ' ' + u);
  const rows = [['Attitude error', f(e.ang, 2, '°')], ['Tilt error', f(e.tilt, 2, '°')], ['Heading error', f(e.head, 1, '°')],
    ['Horizontal position error', f(e.pos, 1, 'cm')], ['Altitude error', f(e.alt, 1, 'cm')], ['Velocity error', f(e.vel, 1, 'cm/s')],
    ['Gyro turn-on bias (IMU 1)', e.gb == null ? '—' : `${e.gb.toFixed(2)} °/s`]];
  syncKv($('#estKv'), rows);
}

/* ───────── the learning (a task on a board: boards.js) ───────── */
$('#useDesc').addEventListener('click', () => { atStop('Flight model changed; measure again.'); pilotLearnCmd('useDesc'); renderLearn(true); });
$('#useLearned').addEventListener('click', e => { if (e.currentTarget.getAttribute('aria-disabled') === 'true') return; atStop('Flight model changed; measure again.'); pilotLearnCmd('useLearned'); renderLearn(true); });
$('#keepLearn').addEventListener('change', e => { const keep=e.target.checked; atStop('Adaptation preference changed; measure again.'); learnPrefs.keep = keep; pilotLearnCmd(keep ? 'keepOn' : 'keepOff'); save(); });
$('#calBtn').addEventListener('click', () => {
  if (typeof atStop === 'function') atStop('Starting an airframe calibration; tuning test stopped.');
  const v = learn.view;
  if (v && v.cal) { pilotLearnCmd('stop'); renderLearn(true); return; }
  if (S.crashed) return;
  if (typeof editMode !== 'undefined' && editMode) setEditMode(false);
  if (!running) { running = true; renderRun(); }
  pilotLearnCmd('calibrate'); renderLearn(true);
});
$('#holdPulses').addEventListener('change', e => { learnPrefs.holdPulses = e.target.checked; pilotLearnCmd(e.target.checked ? 'holdOn' : 'holdOff'); save(); });
$('#thenCal').addEventListener('change', e => { throwCfg.thenCalibrate = e.target.checked; pilotLearnCmd(e.target.checked ? 'thenCalOn' : 'thenCalOff'); save(); });
function setLaunch(m, go = true) {
  launchMode = m;
  $('#launchHover').setAttribute('aria-pressed', String(m === 'hover')); $('#launchThrow').setAttribute('aria-pressed', String(m === 'throw'));
  $('#crashResetLbl').textContent = m === 'throw' ? 'Throw again' : 'Reset';
  if (go) { if (!running) { running = true; renderRun(); } doReset(); renderLearn(true); save(); }
}
$('#launchHover').addEventListener('click', () => userAction('launch', 'hover')); $('#launchThrow').addEventListener('click', () => userAction('launch', 'throw'));
// What's on screen follows the flight computers: learning and the throw start need a learning task, Hold and Home
// need navigation, the supervisor's parts of the Health panel need a supervisor task.
function syncFlightUi() {
  const nav = hasTask('nav'), learnT = hasTask('learn');
  $('#learnSec').hidden = !learnT;
  $('#launchSeg').hidden = !learnT; if (!learnT && launchMode !== 'hover') setLaunch('hover', false);
  document.querySelectorAll('[data-act="hold"],[data-act="home"]').forEach(b => { b.hidden = !nav; });
  if (typeof renderHealth === 'function') renderHealth(true);
  if (typeof renderComputers === 'function') renderComputers();
}
const throwFieldRefs = [];
function buildThrowFields() {
  const box = $('#throwFields'); box.textContent = '';
  const f1 = numField('throwH', { label: 'Throw height (top of the arc)', min: 2.5, max: 15, step: 0.1, u: 'm', dp: 1 }, () => throwCfg.height, v => { throwCfg.height = v; save(); });
  const f2 = numField('throwS', { label: 'Tumble when thrown', min: 0, max: 15, step: 0.5, u: 'rad/s', dp: 1 }, () => throwCfg.spin, v => { throwCfg.spin = v; save(); });
  box.append(f1.node, f2.node); throwFieldRefs.push(f1.refresh, f2.refresh);
}
function throwHintText() {
  const b = boardOf('learn'), w = b && brt.ready && brt.inst.get(b.id);
  if (!actuators().length) return 'Add actuators to throw it.';
  if (!w) return '';
  const T = w.learn_plan(), n = new Float32Array(w.memory.buffer, w.fr_ptr(), 1)[0];
  if (learn.n > RN_THROW_IN) return `The throw start identifies at most ${RN_THROW_IN} inputs; this airframe has ${learn.n}.`;
  const v = G * T / 2, need = setpoint.z + 0.5 * G * (T / 2) ** 2 + v * v / 10 + 1.5;
  return `This airframe has ${n} pulses to fire, about ${T.toFixed(1)} s around the top of the throw. Throw it to at least ${need.toFixed(1)} m so there is room to catch it. Each pulse stops early once the drone turns 4 rad/s faster, well inside the gyro's range.`;
}
function throwStageText() {
  const v = learn.view;
  if (thr && thr.phase === 'hand') return brt.pilot.phase === 'hand' && brt.navOut && !brt.navOut.ready ? 'In the hand, motors off; the navigation is finding its position' : 'In the hand, motors off';
  if (thr && thr.phase === 'toss') return 'Being thrown';
  if (!v) return '';
  if (v.thr === 2) return 'Thrown, climbing with the motors off';
  if (v.thr === 3) { const c = actuators()[v.pulseMotor]; return c ? `Free fall: pulsing ${c.name}` : 'Fitting the model'; }
  if (v.thr === 4) return 'Catching itself on what it learned';
  return '';
}
const CAL_STAGE = ['Settling', 'Testing each motor', 'Testing each servo', 'Sweeping servos', 'Exciting everything together', 'Validating'];
let matchT = 0, matchCache = [];
function renderResponses() {
  const box = $('#respRows'); if (!box) return;
  const v = learn.view; let any = false;
  const tbl = el('table', { class: 'resp' });
  tbl.append(el('tr', {}, el('th', { text: '' }), el('th', { text: 'measured' }), el('th', { text: 'true' })));
  const row = (name, what, l, t) => tbl.append(el('tr', {}, el('td', { text: `${name} ${what}` }), el('td', { text: l }), el('td', { text: t })));
  if (v) {
    actuators().forEach((c, i) => { const r = v.motors[i]; if (r && r.measured) { any = true; row(c.name, 'lag', `${Math.round(r.tau * 1000)} ms`, `${Math.round(c.tau * 1000)} ms near hover`); row(c.name, 'curve bend', r.curve.toFixed(2), trueBend(c).toFixed(2)); } });
    joints().forEach((j, k) => { const r = v.joints[k]; if (r && r.measured) { any = true; row(j.name, 'speed', `${Math.round(r.rate * R2D)}°/s`, `${Math.round(j.rate)}°/s no-load`); row(j.name, 'lag', `${Math.round(r.lag * 1000)} ms`, `${Math.round((j.lag || 0) * 1000)} ms`); } });
  }
  const sig = any ? tbl.textContent : '-'; if (box._sig === sig) return; box._sig = sig; box.textContent = '';   // (rebuilt only when a number changed)
  if (any) box.append(tbl); else box.append(el('p', { class: 'hint', text: 'Calibrate to measure each motor\'s lag and throttle curve, and each servo\'s real speed and lag. The servos\' are sent to the flight core; the curve is only shown.' }));
}
function renderLearn(force) {
  if (typeof atRender === 'function') atRender();
  const v = learn.view, b = boardOf('learn');
  setText($('#learnWhere'), b ? `On ${b.name}, on the flight core's telemetry (200 times a second). It asks the flight core for test moves and tells it which model to fly on.` : '');
  $('#useDesc').setAttribute('aria-pressed', String(!v || !v.useLearned)); $('#useLearned').setAttribute('aria-pressed', String(!!(v && v.useLearned)));
  {   // Learned needs something learned first
    const can = !!(v && v.accepted), ul = $('#useLearned');
    if (ul.getAttribute('aria-disabled') !== String(!can)) { ul.setAttribute('aria-disabled', String(!can)); ul.title = can ? 'Fly on what the calibration or a throw learned' : 'Nothing learned yet: calibrate (or throw it) first'; $('#learnedWhy').hidden = can; }
  }
  $('#keepLearn').checked = v ? v.keep : learnPrefs.keep;
  const cal = v && v.cal, busy = !!thr || (v && v.thr > 0 && v.thr < 4);
  setText($('#calBtn'), cal ? 'Stop' : v && v.haveFit ? 'Calibrate again' : 'Calibrate');
  $('#calBtn').disabled = !!S.crashed || !actuators().length || busy || !v;
  $('#holdPulses').checked = v ? v.holdPulses : learnPrefs.holdPulses; $('#thenCal').checked = throwCfg.thenCalibrate;
  if (force || performance.now() - (renderLearn.hintT || 0) > 2000) { renderLearn.hintT = performance.now(); setText($('#throwHint'), throwHintText()); }
  const throwing = busy || (v && v.thr === 4);
  $('#calProg').hidden = !cal && !throwing;
  if (throwing && !cal) { $('#calFill').style.width = (100 * (thr && thr.phase !== 'free' ? 0 : v ? v.thrProg : 0)).toFixed(1) + '%'; setText($('#calStage'), throwStageText()); }
  if (cal) {
    const who = v.segKind === 1 ? actuators()[v.segWho] : v.segKind === 2 || v.segKind === 3 ? joints()[v.segWho] : null;
    $('#calFill').style.width = (100 * v.calProg).toFixed(1) + '%';
    setText($('#calStage'), v.held ? 'Paused until the drone settles…' : `${CAL_STAGE[v.segKind] || 'Starting'}${who ? ': ' + who.name : ''} · ${v.left.toFixed(1)} s left`);
  }
  if (learn.msg) setText($('#learnMsg'), learn.msg);
  setText($('#learnSmall'), !v ? '' : v.useLearned ? (v.keep ? 'accepted · observing' : 'accepted') : (v.keep ? 'description · observing' : 'description'));
  setText($('#adaptState'), !v || !v.keep ? '' : `${v.adaptation===2?'Checking an applied update':v.adaptation===1?'Validating a candidate on fresh data':'Waiting for informative flight data'} · ${v.updates} updates, ${v.rollbacks} rollbacks${v.confidence>0?' · fit '+Math.round(v.confidence*100)+'%':''}`);
  if (force || performance.now() - matchT > 400) { matchT = performance.now(); matchCache = matchScores(); }
  const box = $('#matchRows'), sig = busy ? 'busy' : matchCache.map(m => m.c.id + m.c.name).join('|');
  if (box._sig !== sig) {   // rows built once per set of parts, the bars and numbers updated in place
    box._sig = sig; box.textContent = ''; box._rows = [];
    if (busy) box.append(el('p', { class: 'hint', text: 'Shown once it has caught itself.' }));
    else for (const m of matchCache) { const i = el('i'), mv = el('span', { class: 'mv' }); box._rows.push({ i, mv }); box.append(el('div', { class: 'mrow' }, el('span', { class: 'an', text: m.c.name }), el('div', { class: 'mbar' }, i), mv)); }
  }
  if (busy) return;
  matchCache.forEach((m, k) => {
    const pc = Math.round(m.match * 100), cls = pc >= 85 ? '' : pc >= 65 ? 'warn' : 'bad', r = box._rows[k];
    if (r.i.className !== cls) r.i.className = cls; r.i.style.width = pc + '%'; setText(r.mv, pc + '%');
  });
  renderResponses();
}

/* ───────── traces ───────── */
const cv = $('#chart'), cx = cv.getContext('2d'); let hoverX = null;
cv.addEventListener('pointermove', e => { const r = cv.getBoundingClientRect(); hoverX = e.clientX - r.left; }); cv.addEventListener('pointerleave', () => hoverX = null);
function drawChart() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2); const W = cv.clientWidth, H = cv.clientHeight; if (!W) return;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  cx.setTransform(dpr, 0, 0, dpr, 0, 0); cx.clearRect(0, 0, W, H);
  const acc = tok('--accent'), muted = tok('--muted'), ink = tok('--ink'), line = tok('--line'), lineS = tok('--line-strong');
  const t1 = S.t, t0 = t1 - 10; const xOf = t => (t - t0) / 10 * W;
  const bands = [{ k: 'tilt', lab: 'Tilt', u: '°', min: 10, dp: 1, src: 'sim' }, { k: 'err', lab: 'Position error (from the target)', u: 'cm', min: 10, dp: 1, src: 'sim' },
    { k: 'est', lab: 'Attitude estimate error', u: '°', min: 2, dp: 2, src: 'cmp' }, { k: 'util', lab: 'Peak motor command', u: '%', min: 100, dp: 0, fix: true, src: 'board' }];
  const gap = 10, bh = (H - gap * (bands.length - 1)) / bands.length; let hi = -1;
  if (hoverX != null && hist.t.length) { const th = t0 + hoverX / W * 10; let best = 1e9; hist.t.forEach((t, i) => { const d = Math.abs(t - th); if (d < best) { best = d; hi = i; } }); }
  bands.forEach((b, bi) => {
    const y0 = bi * (bh + gap), top = y0 + 14, bot = y0 + bh; const data = hist[b.k];
    const mx = b.fix ? 100 : Math.max(b.min, ...data) * 1.1; const yOf = v => bot - (clamp(v, 0, mx) / mx) * (bot - top);
    cx.strokeStyle = line; cx.lineWidth = 1; cx.beginPath(); cx.moveTo(0, bot + .5); cx.lineTo(W, bot + .5); cx.moveTo(0, Math.round((top + bot) / 2) + .5); cx.lineTo(W, Math.round((top + bot) / 2) + .5); cx.stroke();
    cx.beginPath(); cx.arc(3.5, y0 + 6, 3.5, 0, Math.PI * 2); cx.fillStyle = tok('--src-' + b.src); cx.fill();   // where it comes from (sources.js)
    cx.font = '600 11px "Barlow Condensed", "Arial Narrow", sans-serif'; cx.fillStyle = muted; cx.textBaseline = 'top'; cx.fillText(b.lab.toUpperCase(), 11, y0);
    cx.font = '10px "JetBrains Mono", monospace'; cx.textAlign = 'right'; cx.fillText(`max ${mx.toFixed(0)} ${b.u}`, W, y0); cx.textAlign = 'left';
    if (data.length > 1) {
      cx.beginPath(); data.forEach((v, i) => { const x = xOf(hist.t[i]), y = yOf(v); i ? cx.lineTo(x, y) : cx.moveTo(x, y); });
      cx.lineTo(xOf(hist.t[data.length - 1]), bot); cx.lineTo(xOf(hist.t[0]), bot); cx.closePath(); cx.globalAlpha = 0.12; cx.fillStyle = acc; cx.fill(); cx.globalAlpha = 1;
      cx.beginPath(); data.forEach((v, i) => { const x = xOf(hist.t[i]), y = yOf(v); i ? cx.lineTo(x, y) : cx.moveTo(x, y); }); cx.strokeStyle = acc; cx.lineWidth = 2; cx.lineJoin = 'round'; cx.stroke();
      const li = data.length - 1; cx.beginPath(); cx.arc(xOf(hist.t[li]), yOf(data[li]), 3.5, 0, Math.PI * 2); cx.fillStyle = acc; cx.fill();
      cx.font = '500 11px "JetBrains Mono", monospace'; cx.fillStyle = ink; cx.textAlign = 'right'; if (hi < 0) cx.fillText(`${data[li].toFixed(b.dp)} ${b.u}`, W - 4, top + 2); cx.textAlign = 'left';
    }
    if (hi >= 0) {
      const x = xOf(hist.t[hi]); cx.strokeStyle = lineS; cx.lineWidth = 1; cx.beginPath(); cx.moveTo(x + .5, top); cx.lineTo(x + .5, bot); cx.stroke();
      cx.beginPath(); cx.arc(x, yOf(data[hi]), 4, 0, Math.PI * 2); cx.fillStyle = acc; cx.fill();
      const txt = `${data[hi].toFixed(b.dp)} ${b.u} @ ${(hist.t[hi] - t1).toFixed(1)} s`; cx.font = '500 11px "JetBrains Mono", monospace'; cx.fillStyle = ink;
      const tw = cx.measureText(txt).width; cx.fillText(txt, clamp(x + 6, 0, W - tw), top + 2);
    }
  });
}

/* ───────── target & environment ───────── */
const spRefs = [];
function spSlider(key, label, min, max, step, u, obj, ends) {
  // (a change in flight is an input: recorded, and replayed on the same step)
  const f = numField('sp-' + key, { label, min, max, step, u, dp: step < 1 ? (step < 0.1 ? 2 : 1) : 0, ends }, () => obj[key], v => userAction('set', [obj === setpoint ? 'sp' : 'env', key, v]));
  spRefs.push(f.refresh);
  return f.node;
}
function setTargetOrWorld([which, key, v]) {
  if (which === 'sp') { setpoint[key] = v; pilot.vref = [0, 0, 0]; ctl.vRef = [0, 0, 0]; if (typeof fleetSave === 'function') fleetSave(); }
  else { envr[key] = v; refreshEnvelope(); renderMass(); save(); }
  if (droneUiActive()) syncSp();
}
function syncSp() { for (const r of spRefs) r(); }  // keep the target fields in step with flying
function buildSp() {
  const b = $('#spFields'); b.textContent = '';
  const target = $('#targetFields'); target.replaceChildren();
  target.append(spSlider('x', 'Target X', -3, 3, 0.1, 'm', setpoint), spSlider('y', 'Target Y', -3, 3, 0.1, 'm', setpoint), spSlider('z', 'Target altitude', 0.3, 5, 0.1, 'm', setpoint),
    spSlider('yaw', 'Target heading', -180, 180, 5, '°', setpoint));
  b.append(spSlider('wind', 'Wind speed', 0, 10, 0.5, 'm/s', envr), spSlider('windDir', 'Wind toward', -180, 180, 5, '°', envr),
    spSlider('turb', 'Turbulence', 0, 1, 0.05, '', envr, ['0 still air', '1 gusty']), spSlider('spread', 'Motor and prop differences', 0, 3, 0.1, '× typical', envr, ['0 identical', '3× typical']),
    spSlider('texture', 'Ground texture', 0, 1, 0.05, '', envr, ['0 water', '1 gravel']), spSlider('light', 'Light', 0, 1, 0.05, '', envr, ['0 dark', '1 daylight']), spSlider('ambient', 'Air temperature', -10, 45, 1, '°C', envr));
}

/* ───────── header ───────── */
// Start from a layout or one of your saved designs: a menu, so nothing loads until you pick one.
const presetMenu = menuButton({ text: 'Layouts', key: 'presetMenu', align: 'left', title: 'Start from a layout (Blank is a bare frame) or one of your saved designs',
  items: () => [...Object.entries(PRESETS).map(([k, p]) => ({ value: 'p:' + k, label: p.label, group: 'Layouts', hint: p.blank ? 'opens the editor' : null, cur: typeof designs !== 'undefined' && !designs.name && designs.preset === k })),
    ...(typeof designs !== 'undefined' ? designs.list : []).map(d => ({ value: 'd:' + d.id, label: d.name || 'Untitled design', group: 'My designs', cur: d.id === designs.cur })),
    { value: 'x:paste', label: 'Open a shared design…', group: 'Shared with you', hint: 'paste a link or a code' }],
  onPick: v => {
    if (v === 'x:paste') { openShare(true); return; }
    if (v.startsWith('d:')) { const d = designs.list.find(x => x.id === v.slice(2)); if (d) fleetCreate('quadx',{design:d.design,name:d.name,designName:d.name,designId:d.id}); }
    else { const k = v.slice(2); if (PRESETS[k]) fleetCreate(k); }
  } });
$('#presetSlot').replaceWith(presetMenu.node); presetMenu.node.id = 'presetSlot';
function loadPreset(key) { const p = PRESETS[key].build(); cfg.frame.mass = p.frame; setFrameShape(p.frameShape); cfg.comps = migrateComps(p.comps); cfg.battery = p.battery || defaultBattery(); setMode(p.mode, false); openSet.clear();
  {   // the computers are part of the design: a layout comes with its own (the default boards; a layout with a latch has the Cargo task on the flight controller to drive it)
    const C = PRESETS[key].computers ? PRESETS[key].computers() : defaultComputers();
    if (PRESETS[key].cargoTask) C.boards.find(b => b.tasks.includes('core')).tasks.push('cargo');
    cfg.computers = fixComputers(C); brt.sig = null; syncFlightUi();
  }
  setLaws({}); cfg.tuning = tuneDefaults(); cfg.programs = []; cfg.apps = []; cfg.software = null; delete cfg.motorTiming;   // (and the formulas and gains as they come, no programs, apps or measured motor timing)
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
  truth = null; recomputeProps(); renderBattery(); cPts = contactPoints(); rebuildDrone(); renderComps(); buildActRows(); doReset(); refreshEnvelope(); renderMass(); if (typeof refreshTuning === 'function') refreshTuning(); save();
}
const frameMassField = numField('frameMass', { label: 'Mass', min: 0.01, max: 2, hmin: 0.002, hmax: 50, step: 0.001, u: 'kg', dp: 3 }, () => cfg.frame.mass,
  v => { cfg.frame.mass = v; undoKey = 'frame'; recomputeProps(); refreshEnvelope(); renderMass(); save(); setText($('#frameSum'), frameSummary()); });
// The frame's editor lives in Airframe's Frame card (renderComps), like a part's: one instance, moved into the card.
const frameShapeBox = el('div', { id: 'frameShape', class: 'comp-body frame-body' });
const frameSummary = () => { const d = frameDims(), g = cfg.frame.mass * 1000; return (g < 100 ? g.toFixed(g < 10 ? 1 : 0) + ' g' : (g / 1000).toFixed(2) + ' kg') + ' · ' + (frameWing() ? 'wing · span ' + d[1].toFixed(2) + ' m' : d.map(v => +(v * 1000).toFixed(1)).join(' × ') + ' mm'); };
// The frame's shape in the air: a prism (a box hub: drag) or a wing (lift and drag; its span, chord, thickness and
// incidence). The flight computers aren't told either way.
function renderFrameShape() {
  const box = frameShapeBox; box.textContent = '';
  const changed = (key = 'frame-shape') => { undoKey = key; recomputeProps(); cPts = contactPoints(); rebuildDrone(); refreshEnvelope(); renderMass(); save(); setText($('#frameSum'), frameSummary()); };
  const sel = UI.select( { id: 'frameAero' }, el('option', { value: 'prism', text: 'Box (a hub or a plate)' }), el('option', { value: 'wing', text: 'Wing (lift and drag)' }));
  sel.value = frameWing() ? 'wing' : 'prism';
  sel.addEventListener('change', () => { cfg.frame.aero = sel.value; changed(); renderFrameShape(); });
  box.append(el('div', { class: 'field' }, el('label', { for: 'frameAero', text: 'Shape' }), sel));
  if (!frameWing()) {   // its size: a hub, or the plate everything is fixed to
    const sz = (i, label, d) => numField('frame-size-' + 'xyz'[i], { label, u: 'm', step: 0.001, dp: 3, hard: true, hmin: FRAME_SIZE_LIMITS[i][0], hmax: FRAME_SIZE_LIMITS[i][1], ...d }, () => frameDims()[i], v => { cfg.frame.size = frameDims().slice(); cfg.frame.size[i] = v; changed('frame-size'); }).node;
    box.append(el('div', { class: 'subgrid' }, sz(0, 'Size X', { min: 0.02, max: 0.5 }), sz(1, 'Size Y', { min: 0.02, max: 0.5 }), sz(2, 'Size Z', { min: 0.001, max: 0.08 })),
      frameMassField.node, el('p', { class: 'hint', text: 'X forward, Y left, Z up, centred on the hub. Its inertia, the corners it lands on, its collisions and the rotors\' wash on it follow the size; a thin plate is fine (2 mm).' }));
  } else box.append(frameMassField.node);
  box.append(partMassFields(cfg.frame, true));
  if (!frameWing()) return;
  const f = (key, d) => numField('frame-' + key, d, () => frameShapeOf()[key], v => { cfg.frame[key] = v; changed(); }).node;
  box.append(el('div', { class: 'subgrid' }, f('span', { label: 'Span', min: 0.2, max: 2, hmin: 0.1, hmax: 4, step: 0.01, u: 'm', dp: 2 }), f('chord', { label: 'Chord', min: 0.05, max: 0.8, hmax: 1.5, step: 0.01, u: 'm', dp: 2 }), f('thick', { label: 'Thickness', min: 0.005, max: 0.1, hmax: 0.2, step: 0.005, u: 'm', dp: 3 })),
    f('inc', { label: 'Incidence (leading edge up)', min: -20, max: 20, step: 0.5, u: '°', dp: 1 }),
    el('p', { class: 'hint', text: 'The hub becomes a wing, chord along X, span along Y: it lifts in forward flight and catches the wind and the rotors\' wash (the Wing lift and drag formula). The flight computers aren\'t told: they fly it as an oddly shaped body.' }));
  if (typeof flightPolarEditor === 'function') box.append(flightPolarEditor(cfg.frame, () => { changed(); renderFrameShape(); }, 'frame-physics'));
}
const MODE_DESC = { tilt: 'Leans to move; servos help turn.', mixed: 'Servos push part, leaning does the rest.', level: 'Stays level; servos push sideways.' };
function setMode(m, recalc = true) {
  mode = m; steerMix.rho = 1;
  $('#modeTilt').setAttribute('aria-pressed', String(m === 'tilt')); $('#modeMixed').setAttribute('aria-pressed', String(m === 'mixed')); $('#modeLevel').setAttribute('aria-pressed', String(m === 'level'));
  setText($('#modeDesc'), MODE_DESC[m] || '');
  ctl.iAtt = [0, 0, 0]; if (recalc) { refreshEnvelope(); save(); }
}
// A choice made here is a change to the design the flight controller loads at start (fc-export.js): fly it from the start.
const pickMode = m => { if (m === mode) return; setMode(m); doReset(); syncAllocFields(); };
$('#modeTilt').addEventListener('click', () => pickMode('tilt')); $('#modeMixed').addEventListener('click', () => pickMode('mixed')); $('#modeLevel').addEventListener('click', () => pickMode('level'));
function renderRun() {   // one button: shows pause while running, play while paused
  const b = $('#runBtn'); b.classList.toggle('paused', !running);
  b.setAttribute('aria-label', running ? 'Pause' : 'Run'); b.title = running ? 'Pause (K)' : 'Run (K)';
}
$('#runBtn').addEventListener('click', () => {
  if (typeof liveOn === 'function' && liveOn()) return;               // (the real drone: no simulation to run)
  if (editMode && !bench.on) { editWasRunning = true; setEditMode(false); return; }   // Run leaves edit mode (the Computers bench only shows the design: it runs and pauses as it is)
  if (worldEditOn()) { wedit.wasRunning = true; worldEditSet(false); return; }   // (and editing the world's objects)
  if (typeof usbViewOn === 'function' && usbViewOn()) usbViewStop(false);   // (Run ends the board's view)
  running = !running; renderRun();
});
function doReset() { if (typeof liveOn === 'function' && liveOn()) return; pilot.vref = [0, 0, 0]; resetSim(); $('#crash').hidden = true; }
$('#resetBtn').addEventListener('click', () => userAction('reset')); $('#crashReset').addEventListener('click', () => userAction('reset'));
/* Poke: hold to charge, release to hit. Strength grows with hold time up to POKE_FULL seconds. */
const POKE_FULL = 1.5;
const poke = { t0: 0, src: null, raf: 0 };
const pokeBtn = $('#pokeBtn'), pokeLbl = pokeBtn.querySelector('.poke-lbl');
const pokeCharge = () => clamp((performance.now() - poke.t0) / 1000 / POKE_FULL, 0, 1);
function pokeStart(src) {
  if (poke.src || S.crashed) return;
  poke.src = src; poke.t0 = performance.now();
  pokeBtn.classList.add('charging'); pokeBtn.classList.remove('fired', 'full');
  const tick = () => {
    const c = pokeCharge();
    pokeBtn.style.setProperty('--charge', (c * 100).toFixed(1) + '%');
    pokeLbl.textContent = `Poke ${Math.round(c * 100)}%`;
    pokeBtn.classList.toggle('full', c >= 1);
    poke.raf = requestAnimationFrame(tick);
  };
  tick();
}
function pokeEnd(src, fire) {
  if (poke.src !== src) return;
  const c = pokeCharge(); cancelAnimationFrame(poke.raf); poke.src = null;
  pokeBtn.classList.remove('charging', 'full'); pokeBtn.style.setProperty('--charge', '0%');
  pokeLbl.textContent = 'Poke';
  if (!fire || S.crashed) return;
  userAction('poke', Math.round(c * 1000) / 1000);             // (recorded on this step, to replay the same hit)
  void pokeBtn.offsetWidth; pokeBtn.classList.add('fired');
}
// The hit itself: its direction from the world's seed and the moment, so the same poke at the same time is the same.
function pokeHit(c) {
  const spin = 1.5 + 10.5 * c, push = 0.3 + 2.7 * c;          // rad/s and m/s added to the current motion
  withRng(seedHash(worldSeeds.air, 'poke', S.steps), () => {
    const a = rand() * Math.PI * 2, b = rand() * Math.PI * 2;
    S.w = add(S.w, [Math.cos(a) * spin, Math.sin(a) * spin, (rand() - 0.5) * spin * 0.5]);
    S.v = add(S.v, [Math.cos(b) * push, Math.sin(b) * push, 0]);
  });
  if (droneUiActive()) pokeBtn.title = `Last poke: ${Math.round(c * 100)}% · ${spin.toFixed(1)} rad/s spin, ${push.toFixed(1)} m/s shove. Hold to charge (P).`;
  return { spin, push };
}
pokeBtn.addEventListener('pointerdown', e => { if (e.button !== 0) return; e.preventDefault(); try { pokeBtn.setPointerCapture(e.pointerId); } catch (x) {} pokeStart('ptr:' + e.pointerId); });
pokeBtn.addEventListener('pointerup', e => pokeEnd('ptr:' + e.pointerId, true));
pokeBtn.addEventListener('pointercancel', e => pokeEnd('ptr:' + e.pointerId, false));
pokeBtn.addEventListener('lostpointercapture', e => pokeEnd('ptr:' + e.pointerId, true));
pokeBtn.addEventListener('contextmenu', e => e.preventDefault());
pokeBtn.addEventListener('keydown', e => {   // Enter/Space on the focused button charges too
  if (e.code !== 'Space' && e.code !== 'Enter') return;
  e.preventDefault(); e.stopPropagation(); if (!e.repeat) pokeStart('key:btn');
});
pokeBtn.addEventListener('keyup', e => { if (e.code === 'Space' || e.code === 'Enter') { e.preventDefault(); e.stopPropagation(); pokeEnd('key:btn', true); } });
pokeBtn.addEventListener('blur', () => pokeEnd('key:btn', true));
window.addEventListener('keydown', e => {
  if (typeof fleet !== 'undefined' && fleet.ready && !fleet.selected) return;
  if (e.code !== 'KeyP' || e.metaKey || e.ctrlKey || e.altKey || typingIn(e.target)) return;
  e.preventDefault(); if (!e.repeat) pokeStart('key:P');
});
window.addEventListener('keyup', e => { if (e.code === 'KeyP') pokeEnd('key:P', true); });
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
$('#worldDefaults').addEventListener('click', () => {
  if (liveOn()) return;
  Object.assign(envr, DEFAULT_ENVIRONMENT); setWorldSeeds(DEFAULT_SEEDS);
  // Terrain changes use the normal fleet respawn; environment-only resets keep flights in place.
  if (terrain.kind !== 'parkour' || terrain.seed !== 1) applyTerrain('parkour', 1);
  syncTerrainUi(); syncSp(); seedsUiSync(); refreshEnvelope(); renderMass(); save(); fleetSave();
});
commitSelect($('#terrainSel'), v => mapSelect(v), 'Press Enter to switch maps: it starts every flight again');
$('#terrainNew').addEventListener('click', () => applyTerrain(terrain.kind, 1 + Math.floor(Math.random() * 1e9)));
function setSpeed(v) { speed = v; document.querySelectorAll('#speedSeg [data-speed]').forEach(b => b.setAttribute('aria-pressed', String(+b.dataset.speed === v))); }
document.querySelectorAll('#speedSeg [data-speed]').forEach(b => b.addEventListener('click', () => setSpeed(+b.dataset.speed)));
[['tFollow', 'follow'], ['tChase', 'chase']].forEach(([id, k]) => { const b = $('#' + id); b.addEventListener('click', () => { view[k] = !view[k]; b.setAttribute('aria-pressed', String(view[k])); }); });
onCrash = () => { if (typeof droneUiActive === 'function' && !droneUiActive()) return; $('#crashWhy').textContent = S.crashed; $('#crash').hidden = false; };

/* ───────── Show menu: what the view draws ───────── */
// One switch per overlay (LAYERS in view3d.js), grouped, with presets. The choice is kept in this browser.
const SHOW_LS = 'drone-force-bench-show';
const SHOW_PRESETS = {
  Defaults: () => Object.fromEntries(LAYERS.map(L => [L.key, L.on])),
  All: () => Object.fromEntries(LAYERS.map(L => [L.key, true])),
  'Drone only': () => Object.fromEntries(LAYERS.map(L => [L.key, L.key === 'grid'])),
  Phone: () => Object.fromEntries(LAYERS.map(L => [L.key, ['thrust', 'spin', 'target', 'heading', 'grid', 'shadow', 'trail', 'servo', 'onboard'].includes(L.key)])),   // a small screen: the drone and where it's going, no panels over it
};
// The layout: Phone (a one-line header, the flight pads with Home and Poke, no Keys, a lean view) or Full. Auto picks Phone
// while the view is taller than it is wide, or 640 px wide or less, and follows the window as it turns or is resized. What
// you pick in the Show menu is kept, and each layout keeps its own choice of what the view draws.
const UIMODE_LS = 'drone-force-bench-ui';
let uiPref = 'auto'; try { const m = localStorage.getItem(UIMODE_LS); if (m === 'phone' || m === 'full') uiPref = m; } catch (e) {}
const autoPhone = () => window.innerHeight > window.innerWidth || window.innerWidth <= 640;
const phoneMode = () => uiPref === 'phone' || (uiPref === 'auto' && autoPhone());
const showKey = () => SHOW_LS + (phoneMode() ? '-phone' : '');
function showSave() { try { localStorage.setItem(showKey(), JSON.stringify(Object.fromEntries(LAYERS.map(L => [L.key, view[L.key]])))); } catch (e) {} }
function showLoad() {   // this layout's layers: as you left them, or its preset
  let saved = null; try { saved = JSON.parse(localStorage.getItem(showKey()) || 'null'); } catch (e) {}
  Object.assign(view, (phoneMode() ? SHOW_PRESETS.Phone : SHOW_PRESETS.Defaults)());
  if (saved) for (const L of LAYERS) if (typeof saved[L.key] === 'boolean') view[L.key] = saved[L.key];
}
function applyUiMode() {
  document.documentElement.classList.toggle('phone', phoneMode());
  showLoad(); showApply();
  if (typeof cardLayout === 'function') cardLayout();   // (the drone card: folded or not, as this layout had it)
  for (const b of document.querySelectorAll('[data-uimode]')) b.setAttribute('aria-pressed', String(b.dataset.uimode === uiPref));
  const n = document.getElementById('uiNow'); if (n) n.textContent = uiPref === 'auto' ? `now: ${phoneMode() ? 'phone' : 'full'}` : '';
}
function setUiMode(m) { uiPref = m; try { localStorage.setItem(UIMODE_LS, m); } catch (e) {} applyUiMode(); }
{ let t = 0; window.addEventListener('resize', () => { clearTimeout(t); t = setTimeout(() => {   // (Auto: a phone turned, a window resized)
  if (uiPref === 'auto' && phoneMode() !== document.documentElement.classList.contains('phone')) applyUiMode(); }, 150); }); }
function showApply() {   // buttons, legend keys and readouts follow the layers
  for (const b of document.querySelectorAll('#showMenu [data-key]')) b.setAttribute('aria-pressed', String(!!view[b.dataset.key]));
  const torque = view.rtorque || view.ntorque || view.want;
  { const vb = document.querySelector('.view-box'); if (vb) vb.hidden = !view.viewctl; }
  { const tl = document.querySelector('.hud-tl'); if (tl) tl.classList.toggle('bare', !view.readouts && !view.legend); }   // (no readouts and no legend: nothing but warnings top left)
  for (const el of document.querySelectorAll('.hud-tl [data-layer]')) {
    const k = el.dataset.layer; el.hidden = !(k === 'torque' ? torque : view[k]);
  }
  $('#legend').hidden = !view.legend;
  if (typeof editMode !== 'undefined') renderDesignHud();
  const base = typeof phoneMode === 'function' && phoneMode() ? SHOW_PRESETS.Phone() : null, n = LAYERS.filter(L => view[L.key] !== (base ? base[L.key] : L.on)).length;   // (changed from this layout's own starting set)
  $('#tShow').firstChild.textContent = n ? `Show (${n} changed) ` : 'Show ';
}
function setLayers(next) { for (const L of LAYERS) if (L.key in next) view[L.key] = !!next[L.key]; showApply(); showSave(); }
function toggleTorque() {   // Q: rotor and net torque together
  const on = !(view.rtorque || view.ntorque); setLayers({ rtorque: on, ntorque: on });
}
(function buildShowMenu() {
  const menu = $('#showMenu'), btn = $('#tShow');
  const groups = [...new Set(LAYERS.map(L => L.group))];
  menu.innerHTML = `<div class="show-grp"><span class="lbl">Camera</span><p class="hint">Drag to rotate. Ctrl/Command-drag to pan. Wheel to zoom. Touch: one finger rotates, two fingers pan or pinch to zoom.</p><button type="button" class="btn" id="centerView">Center view</button></div><div class="show-grp"><span class="lbl">Layout</span><div class="show-layout"><div class="seg seg-sm" role="group" aria-label="Layout">${[['auto', 'Auto'], ['phone', 'Phone'], ['full', 'Full']].map(([k, l]) => `<button type="button" data-uimode="${k}" aria-pressed="false" title="${{ auto: 'Phone when the page opens taller than it is wide, Full otherwise', phone: 'A one-line header, the flight pads with Home and Poke, a lean view', full: 'Everything' }[k]}">${l}</button>`).join('')}</div><span class="hint" id="uiNow"></span></div></div>` + groups.map(g => `<div class="show-grp"><span class="lbl">${g}</span><div class="show-btns">${
    LAYERS.filter(L => L.group === g).map(L => `<button type="button" class="btn tog" data-key="${L.key}" aria-pressed="false" title="${L.tip.replace(/"/g, '&quot;')}">${L.label}</button>`).join('')}</div></div>`).join('')
    + `<div class="show-grp show-presets"><span class="lbl">Presets</span><div class="show-btns">${Object.keys(SHOW_PRESETS).map(p => `<button type="button" class="btn" data-preset="${p}">${p}</button>`).join('')}</div></div>`;
  UI.hydrate(menu);
  menu.addEventListener('click', e => {
    const b = e.target.closest('button'); if (!b) return;
    if (b.dataset.key) setLayers({ [b.dataset.key]: !view[b.dataset.key] });
    else if (b.dataset.preset) setLayers(SHOW_PRESETS[b.dataset.preset]());
    else if (b.dataset.uimode) setUiMode(b.dataset.uimode);
    else if (b.id === 'centerView') centerCamera();
  });
  popover(btn, menu);
  applyUiMode();
})();
// A button that shows a panel under it (the Show menu, the keys): Escape or a click elsewhere closes it.
function popover(btn, pop) {
  const open = on => { pop.hidden = !on; btn.setAttribute('aria-expanded', String(on)); };
  btn.addEventListener('click', e => { e.stopPropagation(); open(pop.hidden); });
  document.addEventListener('pointerdown', e => { if (!pop.hidden && !btn.parentElement.contains(e.target)) open(false); });
  document.addEventListener('keydown', e => { if (e.key === 'Escape' && !pop.hidden) { e.preventDefault(); open(false); btn.focus(); } });
}
popover($('#tKeys'), $('#keysPop'));

function syncRtabAlerts() {
  const sv = brt.superView, hot = (typeof anyBroken === 'function' && anyBroken()) || (sv && sv.mode > 0);
  const b = $('#rtab-health'); b.classList.toggle('alert', !!hot); b.title = hot ? 'Something is broken or failing, or the supervisor has stepped in' : 'The parts, the supervisor and the state estimate';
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
    const name = (h.firstChild && h.firstChild.textContent || 'this').trim();
    const b = UI.button( { class: 'info-btn', type: 'button', 'aria-expanded': 'false', title: 'What this is', 'aria-label': 'About ' + name, text: 'i' });
    b.addEventListener('click', () => { const o = sec.classList.toggle('show-info'); b.setAttribute('aria-expanded', String(o)); });
    h.insertBefore(b, h.childNodes[1] || null);
  }
}
infoize(document);
{ let t = 0; const mo = new MutationObserver(() => { clearTimeout(t); t = setTimeout(() => { infoize($('#airframe')); }, 50); }); mo.observe($('#airframe'), { childList: true, subtree: true }); }
// The folded rows' summaries (Airframe tab): what's inside, at a glance.
function syncFolds() {
  setText($('#frameSum'), frameSummary());
  setText($('#steerSum'), { tilt: 'Tilt body', mixed: `Mixed · ${Math.round(steerMix.share * 100)}% servos`, level: 'Stay level' }[mode] || '');
  const n = typeof designs !== 'undefined' ? designs.list.length : 0; setText($('#designsCount'), n ? String(n) : 'none yet');
}

/* ───────── persistence (this browser only) ───────── */
const LS = 'drone-force-bench-v1';
function save() {
  if (typeof fleet !== 'undefined' && fleet.ready && !fleet.selected && !fleet.restoring) { fleetSave(); return; }
  cfg.environment = flightEnvironment();
  if (typeof markDesign === 'function') markDesign();   // undo history and "unsaved changes" (designs.js)
  try {
    const laws = {}; for (const L of editedLaws()) laws[L.def.key] = L.src;
    localStorage.setItem(LS, JSON.stringify({ cfg, mode, laws, sensing, keepLearning: learnPrefs.keep, holdPulses: learnPrefs.holdPulses, allocPrefs: { allowance: allocPrefs.allowance, efficiency: allocPrefs.efficiency, servoMove: allocPrefs.servoMove }, mixShare: steerMix.share, designCur: typeof designs !== 'undefined' ? designs.cur : null, designPreset: typeof designs !== 'undefined' ? designs.preset : null, designName: typeof designs !== 'undefined' ? designs.name : '', designClean: typeof designs !== 'undefined' && !!designs.cur && designs.savedSnap === designSnap(), designEdited: typeof designs !== 'undefined' && designChanged(), terrain: { kind: terrain.kind, seed: terrain.seed }, launch: launchMode, throwCfg: { v: 2, height: throwCfg.height, spin: throwCfg.spin, thenCalibrate: throwCfg.thenCalibrate }, radio: { ...radioCfg }, radio2: { ...radioCfg2 }, tlmV: 1 }));
  } catch (e) {}
  if (typeof fleetSave === 'function') fleetSave();
}
// Brings a design saved by an older version up to date.
function migrateComps(comps) {
  if (!comps.some(c => c.type === 'sensor')) comps.push(...defaultSensors());   // saved before sensors existed
  comps = migrateTiltParts(comps);   // saved before servo joints existed
  for (const c of comps) if (c.type === 'motor' && !c.prop) withProp(c);
  for (const c of comps) {   // saved before the hidden hardware traits existed
    validatePartGeometry(c);
    if (c.type === 'motor') { delete c.curve; delete c.kappa; }   // the throttle curve, and the prop's drag (κ), now come from the motor and prop physics
    if (c.type === 'motor' && !c.pitch) c.pitch = 'fixed';
    if (c.type === 'motor') { c.push = !!c.push; for (const [k, v] of Object.entries({ tsens: false, telem: true, tmaxC: 120, cool: 1, failHeat: true, failMode: 'stop', failLoss: 50 })) if (c[k] == null) c[k] = v; }
    if (c.type === 'joint' && !c.failMode) c.failMode = 'jam';
    if (c.type === 'link' && c.roll == null) c.roll = 0;
    if (c.type === 'joint' && c.torque == null) c.torque = 0.8;
    if (c.type === 'sensor' && c.kind === 'imu') { if (c.scaleErr == null) c.scaleErr = 0.005; if (c.misalign == null) c.misalign = 0.2; }
    if (c.type === 'sensor' && c.kind === 'mag' && c.softIron == null) c.softIron = 0.03;
    if (c.type === 'sensor' && !(c.mass > 0)) c.mass = SENSOR_MASS[c.kind] || 0.003;   // saved when sensors weighed nothing
    if (c.type === 'joint' && !(c.mass > 0)) c.mass = 0.015;
    if (c.type === 'motor' && c.fm == null) c.fm = 0.6;
    if (c.type === 'joint' && c.hingeEl == null) c.hingeEl = 0;
    if (c.type === 'mass' && !c.aero) c.aero = 'prism';
    if (c.type === 'mass' && c.inc == null) c.inc = 0;
    if (c.type === 'mass' && c.battery == null) c.battery = /battery/i.test(c.name || '');   // saved before batteries powered anything
    if (c.type === 'latch') for (const [k, v] of Object.entries({ mass: 0.02, closed: true, reach: 0.08, travel: 0.15, sense: true, known: true })) if (c[k] == null) c[k] = v;
  }
  return comps;
}
let bootDesign = null;   // which saved design the page was showing when it was last closed
function load() {
  let s = null; try { s = JSON.parse(localStorage.getItem(LS) || 'null'); } catch (e) {}
  if (!s) return false;
  if (s.laws) for (const [key, src] of Object.entries(s.laws)) {
    if (!LAWS[key]) continue;
    try { applyLaw(key, src); } catch (e) { const L = LAWS[key]; L.src = src; L.status = 'error'; L.err = e.message; }
  }
  if (s.terrain && TERRAINS[s.terrain.kind]) setTerrain(s.terrain.kind, s.terrain.seed);
  if (s.radio) {
    if (RADIO_LINKS[s.radio.kind]) radioCfg.kind = s.radio.kind;
    for (const k of ['rate', 'ratio', 'power', 'extra', 'channel', 'lr', 'sta', 'baud', 'half', 'medium', 'tether', 'kbps', 'peers', 'peerCh']) if (s.radio[k] != null && isFinite(s.radio[k])) radioCfg[k] = +s.radio[k];
    { const f = radioPhraseOk(s.radio.fleet); if (f) radioCfg.fleet = f; }
    const ph = radioPhraseOk(s.radio.bind); if (ph) radioCfg.bind = ph;
  }
  if (s.radio2) {                                                    // the second link (none: kind '')
    radioCfg2.kind = RADIO_LINKS[s.radio2.kind] ? s.radio2.kind : '';
    for (const k of ['rate', 'ratio', 'power', 'extra', 'channel', 'lr', 'sta', 'baud', 'half', 'medium', 'tether', 'kbps']) if (s.radio2[k] != null && isFinite(s.radio2[k])) radioCfg2[k] = +s.radio2[k];
  }
  if (s.cfg && Array.isArray(s.cfg.comps) && s.cfg.comps.length) {
    cfg.frame.mass = s.cfg.frame.mass; setFrameShape(s.cfg.frame); cfg.comps = s.cfg.comps; cfg.tuning = tuneFix(s.cfg.tuning); cfg.programs = fixPrograms(s.cfg.programs); cfg.apps = fixApps(s.cfg.apps); cfg.software = typeof fixSoftware === 'function' ? fixSoftware(s.cfg.software) : null; if (s.cfg.computers) cfg.computers = fixComputers(s.tlmV ? s.cfg.computers : computersWithRadio(s.cfg.computers)); uid = Math.max(0, ...cfg.comps.map(c => c.id)) + 1; mode = ['level', 'mixed'].includes(s.mode) ? s.mode : 'tilt';
    sensing = s.sensing === 'truth' ? 'truth' : 'sensors';
    if (typeof s.keepLearning === 'boolean') learnPrefs.keep = s.keepLearning;
    if (s.holdPulses === false) learnPrefs.holdPulses = false;
    if (isFinite(s.mixShare)) steerMix.share = +s.mixShare;
    if (s.allocPrefs) for (const k of ['allowance', 'efficiency', 'servoMove']) if (isFinite(s.allocPrefs[k])) allocPrefs[k] = +s.allocPrefs[k];
    if (s.launch === 'throw') launchMode = 'throw';
    if (s.throwCfg) for (const k of ['height', 'spin']) if (isFinite(s.throwCfg[k]) && !(k === 'height' && !s.throwCfg.v && +s.throwCfg[k] === 4)) throwCfg[k] = +s.throwCfg[k];   // (4 m was the old default: now higher)
    if (s.throwCfg && s.throwCfg.thenCalibrate === false) throwCfg.thenCalibrate = false;
    cfg.comps = migrateComps(cfg.comps);
    cfg.battery = { ...defaultBattery(), ...(s.cfg.battery || {}) };
    flightRestoreEnvironment(s.cfg.environment);
    bootDesign = { cur: s.designCur || null, name: s.designName || '', preset: PRESETS[s.designPreset] ? s.designPreset : null, clean: !!s.designClean, edited: s.designEdited !== false && !(s.designCur && s.designClean) };
    return true;
  }
  return false;
}

/* ───────── theme ───────── */
const onTheme = () => { if (typeof fleet !== 'undefined' && fleet.ready) fleetTheme(); else applyTheme(); renderEnvelope(); };
const mq = window.matchMedia('(prefers-color-scheme: dark)'); mq.addEventListener && mq.addEventListener('change', onTheme);
new MutationObserver(onTheme).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });

/* ───────── boot ───────── */
function boot() {
  UI.hydrate(document);
  buildSp(); buildThrowFields(); buildAllocFields(); buildTuning(); buildComputers(); bindPads();
  const loaded = load(); if (!terrain.ver) setTerrain('parkour', 1); syncTerrainUi();
  if (loaded) setMode(mode, false); else { const p = PRESETS.quadx.build(); cfg.frame.mass = p.frame; cfg.comps = p.comps; setMode(p.mode, false); }
  setSensing(sensing); setLaunch(launchMode, false); for (const r of throwFieldRefs) r(); for (const r of allocFieldRefs) r(); buildMaterials(); applyTheme(); afterLoad(); refreshFormulaStatus();
  initDesigns(bootDesign); syncFlightUi(); buildFlightPhysicsUI();
  let tab = 'air'; try { tab = localStorage.getItem(LS + '-tab') || 'air'; } catch (e) {}
  if (!EDITOR_TABS.some(t => t.key === tab)) tab = 'air';   // (a tab that's gone: Tune, now the FC lab's)
  UI_PANELS.editor.select(tab);
  UI_PANELS.readouts.restore();
  fleetInit();
  mapsInit();worldSoundInit();
  let lastT = performance.now(), envT = 0, uiT = 0, physicsCostPerStep = .1;
  function frame(now) {
    const cpuStart = performance.now(), simStart = fleet.time, rawDt = Math.max(0, (now - lastT) / 1000);
    const dt = Math.min(0.05, rawDt); lastT = now;
    if (liveOn()) liveView();                                        // the real drone: the view from its telemetry
    else if (usbViewOn() && !running) usbViewFrame();                // the board on the USB cable: the view from its telemetry
    else if (running) {
      if (usbViewOn()) usbViewStop(false);                           // (Run ends the board's view)
      // Keep the 0.5 ms integration/control step. Bound work per rendered frame
      // instead of letting a late frame request still more catch-up work.
      const requested = Math.round(dt * speed / PDT), budgeted = Math.max(1, Math.floor(11 / physicsCostPerStep));
      const steps = replaySeekSteps(Math.max(1, Math.floor(30 / physicsCostPerStep))) ?? Math.min(200, requested, budgeted);   // (a replay seeking: as fast as it can)
      fleetStep(steps);
      if (steps > 0) physicsCostPerStep = .9 * physicsCostPerStep + .1 * Math.max(.001, (performance.now() - cpuStart) / steps);
    }
    const physicsMs = performance.now() - cpuStart;
    envT += dt; if (fleet.selected && envT > 1) { envT = 0; refreshEnvelope(); renderMass(); if (!$('#paneForm').hidden) renderComputers(); }
    if (fleet.selected) renderGs();
    uiT += dt; if (uiT > 0.1) { uiT = 0; updateLive(); if (fleet.selected) { drawChart(); if (typeof renderHealth === 'function') renderHealth(); cargoBarSync(); cargoSecSync(); syncRtabAlerts(); syncFolds(); } }
    if (fleet.selected) renderLaunch();
    replayUi();
    worldMotionFrame(dt);fleetScene(); renderer.render(scene, camera); onboardCamRender();
    flightPerf.record(rawDt, performance.now() - cpuStart, physicsMs, Math.max(0, fleet.time - simStart)); requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}
