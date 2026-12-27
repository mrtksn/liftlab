'use strict';
// Sensor models in code (docs/types.md, "Models"). A sensor type may bring its own model: rn code, the flight
// programs' language, that the simulator runs at the sensor's rate:
//   function model(st, p, params, dt) { … return { <its outputs> }; }
// st: its memory between samples; p: what it senses (the probes its type lists, below), with p.t (s) and p.effects (1:
// the world's Sensor effects are on); params: the part's settings (its type's params, numbers; a switch is 0 or 1); dt: s
// since its last sample. randn() draws a standard normal number from the noise seed: the same seeds, the same readings
// (p.noise: eight of them, drawn before it runs). null, or an output that isn't a finite number: no reading that time. A
// model of a built-in quantity returns that quantity's outputs (types.js KIND_OUTPUTS, and KIND_OPTIONAL if it has them)
// and its readings go where the quantity's go; a device of its own (kind dev) gives its outputs to the flight program as
// s.dev.<its name> (rt-program.js). LiftLab's own sensors are models like any other (defaults/types/sensors/): nothing of
// a sensor's behaviour is in the simulator, which only says what is true where it is.

// What a model may sense: the simulator's physics where the sensor is, in its own axes (x forward, y left, z up of its
// mount). [type, what it is]
const PROBES = (() => {
  const { num, rec, arr } = RT, V3 = arr(num, 3);
  return {
    motion: [rec({ gyro: V3, acc: V3 }), 'gyro: rad/s; acc: m/s², specific force (+1 g up when still); both with the motors\' vibration'],
    vibration: [rec({ gyro: V3, acc: V3 }), 'the motors\' vibration alone: that part of motion, rad/s and m/s²'],
    magnetic: [V3, 'the magnetic field: Earth\'s (strength 1) and the motors\''],
    motorField: [V3, 'the motors\' field alone: that part of magnetic'],
    pressure: [rec({ alt: num, pa: num, wash: num }), 'alt: m above the ground origin; pa: air pressure; wash: m/s of prop wash over it'],
    position: [rec({ p: V3, v: V3, sky: num }), 'p: m, v: m/s on the map (x north, y west, z up); sky: 0–1 of the sky it sees'],
    ray: [num, 'm to what is along its −z (down when mounted flat), −1 past 50 m'],
    flow: [rec({ rate: arr(num, 2), quality: num, range: num, zoom: num }), 'rate: rad/s of the ground across its view; quality 0–1; range: m, −1 none; zoom: 1/s the picture grows'],
    air: [rec({ speed: V3, temp: num, rho: num }), 'speed: m/s of the air past it; temp: °C; rho: kg/m³'],
    power: [rec({ volts: num, amps: num }), 'the motors\' pack: V and A'],
  };
})();
const SENSOR_NOISE_N = 8;
const sensorTypeParams = t => Object.entries(t.params || {}).filter(([, v]) => typeof v === 'number' || typeof v === 'boolean').map(([k]) => k);
const typeFields = t => (t.probes || []).filter(p => p.startsWith('field:')).map(p => p.slice(6));
// The names a piece of rn code uses, but for its settings' (params.x) and those in comments: only what a model reads is
// drawn or worked out for it (p.noise, p.effects)
const rnNames = src => new Set(String(src).replace(/\/\*[\s\S]*?\*\/|\/\/[^\n]*/g, ' ').replace(/\bparams\s*\.\s*\w+/g, ' ').match(/[A-Za-z_]\w*/g) || []);
// A type as the simulator runs it: one with no model of its own reads as LiftLab's of the same quantity does, with its own
// settings (and that one's for those it doesn't have).
const SIM_TYPES = new WeakMap();
function simType(t) {
  if (!t || typeof t.model === 'string') return t;
  const B = TYPES_SHIPPED.sensors[t.kind]; if (!B) return t;
  let s = SIM_TYPES.get(t);
  if (!s) SIM_TYPES.set(t, s = { ...t, model: B.model, probes: B.probes, params: { ...B.params, ...t.params } });
  return s;
}
// model's signature for a type
function sensorModelSig(t) {
  const { num, rec, arr, opt, state } = RT, uses = rnNames(t.model);
  const p = { t: num, ...(uses.has('noise') ? { noise: arr(num, SENSOR_NOISE_N) } : {}), ...(uses.has('effects') ? { effects: num } : {}) };
  for (const n of (t.probes || [])) if (PROBES[n]) p[n] = PROBES[n][0];
  const fl = typeFields(t); if (fl.length) p.field = rec(Object.fromEntries(fl.map(f => [f, num])));
  const params = rec(Object.fromEntries(sensorTypeParams(t).map(k => [k, num])));
  const as = n => n > 1 ? arr(num, n) : num;
  const ret = rec({ ...Object.fromEntries(typeOutputs(t).map(([k, n]) => [k, as(n)])), ...Object.fromEntries((KIND_OPTIONAL[t.kind] || []).map(([k, n]) => [k, opt(as(n))])) });
  return { names: ['st', 'p', 'params', 'dt'], args: [state(), rec(p), params, num], ret: opt(ret) };
}
// Compiled models, by what they're made of: { P, f } or { error }
const SENSOR_MODELS = new Map();
function sensorModel(t) {
  const key = JSON.stringify([t.model, t.probes, t.kind, typeOutputs(t), sensorTypeParams(t)]);
  let m = SENSOR_MODELS.get(key);
  if (!m) {
    try {
      const P = rnCompileAll({ model: t.model }, { model: sensorModelSig(t) }, {});
      const e = Object.entries(P.errors)[0];
      if (e) { const w = P.where[e[0]] || {}; m = { error: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || e[1]) }; }
      else { rnVerify(P); P.rand = () => randn(); m = { P, f: P.fns.model, key, noise: rnNames(t.model).has('noise'), effects: rnNames(t.model).has('effects') }; }
    } catch (e) { m = { error: e.message }; }
    if (SENSOR_MODELS.size > 64) SENSOR_MODELS.clear();
    SENSOR_MODELS.set(key, m);
  }
  return m;
}
// What running a type takes, worked out once (an installed type doesn't change): simType, its model and its settings' names
const SIM_MODELS = new WeakMap();
function simModel(T) { let m = SIM_MODELS.get(T); if (!m) { const t = simType(T); SIM_MODELS.set(T, m = { t, ...sensorModel(t), keys: sensorTypeParams(t) }); } return m; }
// A type's model problems (types.js typeErrors).
function sensorModelErrors(t) {
  if (typeof t.model !== 'string' || typeof rnCompileAll !== 'function') return [];
  if (!/\bfunction\s+model\s*\(/.test(t.model)) return ['model: its code needs function model(st, p, params, dt)'];
  const m = sensorModel(t); return [...(m.error ? ['model: ' + m.error] : []), ...(typeof chipErrors === 'function' ? chipErrors(t) : [])];
}

/* ── probes: what the sensor truly experiences, from where it is (sensors.js sensorSpot) ── */
// What its body's motion pushes a sensor's spot with, before any shaking, along that body's axes: +1 g up when still. im: jolts
// it took since its last sample, over dt
function stiffMotion(X, im, dt) {
  const ab = S.mb.acc[X.b] || [0, 0, 0, 0, 0, 0];
  const acl = add(add(bot3(ab), crs(top3(ab), X.Pr)), crs(X.wb, add(bot3(X.vb), crs(X.wb, X.Pr))));
  const fb = add(acl, m3v(m3T(X.Rbw), [0, 0, G]));
  return im ? add(fb, m3v(m3T(X.Rbw), add(scl(im.dv, 1 / dt), crs(scl(im.dw, 1 / dt), m3v(X.R, X.P))))) : fb;
}
// all: 0 for a model that asks p.effects while they are off: the costly effects aren't worked out for it
function probeValue(name, c, X, rt, dt, all = 1) {
  const shake = () => X.vib || (X.vib = vibrationAt(X.P)), onMount = v => m3v(X.MtT, m3v(m3T(X.K.Rb[X.b]), v));   // (frame axes → the sensor's)
  switch (name) {
    case 'motion': {
      if (envr.structure) return structureMotion(c, X, rt, dt);
      const fb = stiffMotion(X, rt.contactImpulse, dt); rt.contactImpulse = null;
      const vi = shake(), RbT = m3T(X.K.Rb[X.b]);
      return { gyro: m3v(X.MtT, add(X.wb, m3v(RbT, vi.w))), acc: m3v(X.MtT, add(fb, m3v(RbT, vi.a))) };
    }
    case 'vibration': return envr.structure ? structureVibration(c) : { gyro: onMount(shake().w), acc: onMount(shake().a) };
    case 'magnetic': return add(m3v(X.RsT, MAG_EARTH), onMount(motorFieldAt(X.P)));
    case 'motorField': return onMount(motorFieldAt(X.P));
    case 'pressure': {
      const a = flightAtmosphere();
      return { alt: X.ps[2], pa: (envr.pressure ?? 101325) * Math.pow(Math.max(0, 1 - 2.25577e-5 * X.ps[2]), 5.25588), wash: all ? extraTimed('sensors', () => nrm(wakeVelocity(X.P, S.rotors || [], a.rho))) : 0 };
    }
    case 'position': return { p: X.ps, v: X.vs, sky: all ? extraTimed('sensors', () => flightSkyVisibility(X.ps, rt)) : 1 };
    case 'ray': { const d = terrainRay(X.ps, m3v(X.Rs, [0, 0, -1]), 50); return isFinite(d) ? d : -1; }
    case 'flow': {
      const d = terrainRay(X.ps, m3v(X.Rs, [0, 0, -1]), 50, 0.2), v = m3v(X.RsT, X.vs), w = m3v(X.MtT, X.wb);
      const f = isFinite(d) && d > 0.01 ? [w[1] - v[0] / d, -w[0] - v[1] / d] : [w[1], -w[0]];
      // how fast the picture grows, over a level floor: coming nearer, and, leaning, gliding over it
      const up = m3v(X.RsT, [0, 0, 1]), zoom = isFinite(d) && d > 0.01 ? (0.5 * (v[0] * up[0] + v[1] * up[1]) - v[2] * up[2]) / (d * Math.max(0.1, up[2])) : 0;
      // the picture's quality: what there is to see, the light, and how far off it is
      return { rate: f, quality: isFinite(d) ? envr.texture * envr.light * clamp(1.25 - d / 8, 0, 1) : 0, range: isFinite(d) ? d : -1, zoom };
    }
    case 'air': return { speed: m3v(X.RsT, sub(windVec(), X.vs)), temp: envr.ambient, rho: flightAtmosphere().rho };
    case 'power': return { volts: S.battV || 0, amps: S.battI || 0 };
  }
  return 0;
}
// One sample of a sensor's model: its outputs ({ name: number | [..] }), or null (no reading, or the model failed:
// rt.modelErr says why).
function sensorModelSample(c, T, rt, dt, X) {
  const m = simModel(T), t = m.t;
  if (m.error) { deviceFails(rt, 'modelErr', 'Sensor model', c.name, m.error); return null; }
  if (rt.modelKey !== m.key) { rt.modelKey = m.key; rt.arena = rnArena(m.P); }   // (a new model: fresh memory)
  const p = { t: S.t }, effects = envr.sensorEffects ? 1 : 0;
  if (m.noise) p.noise = Array.from({ length: SENSOR_NOISE_N }, () => randn());
  if (m.effects) p.effects = effects;
  for (const n of (t.probes || [])) if (PROBES[n]) p[n] = probeValue(n, c, X, rt, dt, m.effects ? effects : 1);
  const fl = typeFields(t); if (fl.length) p.field = Object.fromEntries(fl.map(f => [f, worldFieldAt(f, X.ps)]));
  const A = rt.arena, f = m.f;
  rnWrite(A, f.args[1].addr, f.args[1].t, p); m.keys.forEach((k, i) => { A[f.args[2].addr + i] = partParam(c, t, k); }); A[f.args[3].addr] = dt;
  try { rnRun(m.P, A, 'model'); } catch (e) { deviceFails(rt, 'modelErr', 'Sensor model', c.name, e.message); rt.arena = rnArena(m.P); return null; }   // (a trap: its memory starts again)
  rt.modelErr = '';
  const out = rnRead(A, f.ret.addr, f.ret.t);
  if (out == null) return null;
  for (const v of Object.values(out)) if (v != null && ![].concat(v).every(Number.isFinite)) return null;
  return out;
}
// A part's settings as models, drivers and chips get them (numbers; a switch 0 or 1)
const partParam = (c, t, k) => { const v = c[k] ?? t.params[k]; return +v || 0; };
const partParams = (c, t) => Object.fromEntries(sensorTypeParams(t).map(k => [k, partParam(c, t, k)]));
// A model's outputs as its quantity's readings are kept (sensors.js measure's shapes).
function sensorModelReading(kind, o) {
  switch (kind) {
    case 'imu': return { gyro: o.gyro, accel: o.accel };
    case 'mag': return o.mag;
    case 'baro': return o.alt;
    case 'tof': return { range: o.range };
    case 'flow': return { flow: o.flow, q: o.q, range: o.range, ...(o.zoom != null ? { zoom: o.zoom } : {}) };
    case 'fix': return { p: o.p, v: o.v };
  }
  return o;
}
// Does a sensor take in the frame's contact jolts (its model senses motion)?
const sensorFeelsContact = c => ((simType(sensorTypeOf(c)) || {}).probes || []).includes('motion');

/* ── the design's own devices, for the flight program (s.dev) ── */
// A part's name as a program names it: "Humidity sensor 1" → humiditySensor1
function devName(name) {
  const w = String(name || '').normalize('NFKD').replace(/[^A-Za-z0-9 ]/g, ' ').trim().split(/\s+/).filter(Boolean);
  const s = w.map((x, i) => i ? x[0].toUpperCase() + x.slice(1) : x[0].toLowerCase() + x.slice(1)).join('');
  return /^[A-Za-z]/.test(s) ? s.slice(0, 24) : 'dev' + s.slice(0, 21);
}
// The devices tick gets: the dev sensors wired to the flight controller, in their order, then its joints' motors that say
// something of themselves (motor-drivers.js motorTellers), each named once.
function designDevices(comps = cfg.comps) {
  const core = boardOf('core'); if (!core) return [];
  const seen = new Set(), out = [], add = (c, outputs) => { let n = devName(c.name); if (seen.has(n)) n = (n + c.id).slice(0, 24); seen.add(n); out.push({ c, name: n, outputs }); };
  for (const c of comps) if (c.type === 'sensor' && c.kind === 'dev' && wiredTo(c) === core && sensorTypeOf(c)) add(c, typeOutputs(sensorTypeOf(c)));
  if (typeof motorTellers === 'function') for (const c of motorTellers(comps, core)) add(c, motorOutputs(c));
  return out;
}
// (at: the output its motor is on, for motorAngle and motorSpeed; −1: a sensor)
function rtDesignDevices() { const b = boardOf('core'), chs = b ? runtimeChannels(b) : []; return designDevices().map(d => ({ name: d.name, outputs: d.outputs, at: chs.findIndex(ch => ch.j === d.c) })); }

// s.dev's floats for a compiled program (C.devs, its layout): each device a flag and its outputs, its latest reading
// (none while it's off the drone, unpowered, hasn't read yet or doesn't answer: null).
function devFloats(devs) {
  if (!devs) return [];
  const now = new Map(designDevices().map(d => [d.name, d.c])), out = [];
  for (const d of devs) {
    const c = now.get(d.name), L = c && onBoard(c) && cargo.power && (c.type === 'joint' ? jst.get(c.id)?.fb : sens.get(c.id) && sens.get(c.id).latest);
    out.push(L ? 1 : 0);
    for (const [k, n] of d.outputs) { const v = L ? [].concat(L[k] ?? 0) : []; for (let i = 0; i < n; i++) out.push(+v[i] || 0); }
  }
  return out;
}
/* ── the card: what a sensor with a model of its own reads now (sensors.js keeps its latest) ── */
function sensorReadout(c) { const n = el('p', { class: 'hint core-f sensor-read', 'data-sensor': String(c.id), 'aria-live': 'off' }); sensorReadoutFill(n); return n; }
function sensorReadoutFill(n) {
  const c = cfg.comps.find(x => x.id === +n.dataset.sensor), t = c && sensorTypeOf(c); if (!t) return;
  const rt = sens.get(c.id), m = t.model ? sensorModel(t) : {}, miss = typeFields(t).filter(f => !worldField(f));
  const fmt = v => Array.isArray(v) ? '[' + v.map(x => +x.toFixed(3)).join(', ') + ']' : +(+v).toFixed(3);
  const units = Object.fromEntries(Object.entries(t.outputs || {}).map(([k, o]) => [k, (o && o.unit) || '']));
  const L = rt && rt.latest, o = L == null ? null : typeof L === 'object' && !Array.isArray(L) ? L : { [typeOutputs(t)[0][0]]: L };
  const text = m.error ? 'Model: ' + m.error : rt && rt.modelErr ? 'Model stopped: ' + rt.modelErr
    : rt && rt.drv && (rt.drvErr || rt.chipErr) ? (rt.drvErr ? 'Driver stopped: ' + rt.drvErr : 'Its chip in the simulator stopped: ' + rt.chipErr)
    : miss.length ? 'The map has no ' + miss.join(', ') + ' field (Map editor → Environment → Fields): it reads 0'
    : o ? Object.entries(o).map(([k, v]) => k + ' ' + fmt(v) + (units[k] ? ' ' + units[k] : '')).join(' · ') : 'no reading yet';
  n.classList.toggle('bad', !!(m.error || (rt && (rt.modelErr || (rt.drv && (rt.drvErr || rt.chipErr))))));
  if (n.textContent !== text) n.textContent = text;
}
if (typeof setInterval === 'function' && typeof document !== 'undefined') setInterval(() => { for (const n of document.querySelectorAll('.sensor-read[data-sensor]')) sensorReadoutFill(n); }, 250);
if (typeof module !== 'undefined') module.exports = { sensorReadout, PROBES, sensorModelSig, sensorModel, sensorModelErrors, sensorModelSample, sensorModelReading, devName, designDevices, rtDesignDevices, devFloats };
