'use strict';
// Sensor models in code (docs/types.md, "Models"). A sensor type may bring its own model: rn code, the flight
// programs' language, that the simulator runs at the sensor's rate:
//   function model(st, p, params, dt) { … return { <its outputs> }; }
// st: its memory between samples; p: what it senses (the probes its type lists, below), with p.t (s) and p.noise (8
// standard normal draws, from the noise seed: the same seeds, the same readings); params: the part's settings (its
// type's params, numbers; a switch is 0 or 1); dt: s since its last sample. An output that isn't a finite number gives
// no reading that time. A model of a built-in quantity returns that quantity's outputs (types.js KIND_OUTPUTS) and its
// readings go where the quantity's go; a device of its own (kind dev) gives its outputs to the flight program as
// s.dev.<its name> (rt-program.js).

// What a model may sense: the simulator's physics where the sensor is, in its own axes (x forward, y left, z up of its
// mount). [type, what it is]
const PROBES = (() => {
  const { num, rec, arr } = RT, V3 = arr(num, 3);
  return {
    motion: [rec({ gyro: V3, acc: V3 }), 'gyro: rad/s; acc: m/s², specific force (+1 g up when still); both with the motors\' vibration'],
    magnetic: [V3, 'the magnetic field: Earth\'s (strength 1) and the motors\''],
    pressure: [rec({ alt: num, pa: num, wash: num }), 'alt: m above the ground origin; pa: air pressure; wash: m/s of prop wash over it'],
    position: [rec({ p: V3, v: V3, sky: num }), 'p: m, v: m/s in the world (x north, y west, z up); sky: 0–1 of the sky it sees'],
    ray: [num, 'm to what is along its −z (down when mounted flat), −1 past 50 m'],
    flow: [rec({ rate: arr(num, 2), quality: num, range: num }), 'rate: rad/s of the ground across its view; quality 0–1; range: m, −1 none'],
    air: [rec({ speed: V3, temp: num, rho: num }), 'speed: m/s of the air past it; temp: °C; rho: kg/m³'],
    power: [rec({ volts: num, amps: num }), 'the motors\' pack: V and A'],
  };
})();
const SENSOR_NOISE_N = 8;
const sensorTypeParams = t => Object.entries(t.params || {}).filter(([, v]) => typeof v === 'number' || typeof v === 'boolean').map(([k]) => k);
const typeFields = t => (t.probes || []).filter(p => p.startsWith('field:')).map(p => p.slice(6));
// model's signature for a type
function sensorModelSig(t) {
  const { num, rec, arr, state } = RT;
  const p = { t: num, noise: arr(num, SENSOR_NOISE_N) };
  for (const n of (t.probes || [])) if (PROBES[n]) p[n] = PROBES[n][0];
  const fl = typeFields(t); if (fl.length) p.field = rec(Object.fromEntries(fl.map(f => [f, num])));
  const params = rec(Object.fromEntries(sensorTypeParams(t).map(k => [k, num])));
  const ret = rec(Object.fromEntries(typeOutputs(t).map(([k, n]) => [k, n > 1 ? arr(num, n) : num])));
  return { names: ['st', 'p', 'params', 'dt'], args: [state(), rec(p), params, num], ret };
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
      else { rnVerify(P); m = { P, f: P.fns.model, key }; }
    } catch (e) { m = { error: e.message }; }
    if (SENSOR_MODELS.size > 64) SENSOR_MODELS.clear();
    SENSOR_MODELS.set(key, m);
  }
  return m;
}
// A type's model problems (types.js typeErrors).
function sensorModelErrors(t) {
  if (typeof t.model !== 'string' || typeof rnCompileAll !== 'function') return [];
  if (!/\bfunction\s+model\s*\(/.test(t.model)) return ['model: its code needs function model(st, p, params, dt)'];
  const m = sensorModel(t); return m.error ? ['model: ' + m.error] : [];
}

/* ── probes: what the sensor truly experiences, from where it is (sensors.js sensorSpot) ── */
function probeValue(name, c, X, rt, dt) {
  switch (name) {
    case 'motion': {
      const ab = S.mb.acc[X.b] || [0, 0, 0, 0, 0, 0];
      const acl = add(add(bot3(ab), crs(top3(ab), X.Pr)), crs(X.wb, add(bot3(X.vb), crs(X.wb, X.Pr))));
      let fb = add(acl, m3v(m3T(X.Rbw), [0, 0, G]));
      if (rt.contactImpulse) { const im = rt.contactImpulse; fb = add(fb, m3v(m3T(X.Rbw), add(scl(im.dv, 1 / dt), crs(scl(im.dw, 1 / dt), m3v(X.R, X.P))))); rt.contactImpulse = null; }
      const vi = vibrationAt(X.P), RbT = m3T(X.K.Rb[X.b]);
      return { gyro: m3v(X.MtT, add(X.wb, m3v(RbT, vi.w))), acc: m3v(X.MtT, add(fb, m3v(RbT, vi.a))) };
    }
    case 'magnetic': return add(m3v(X.RsT, MAG_EARTH), m3v(X.MtT, m3v(m3T(X.K.Rb[X.b]), motorFieldAt(X.P))));
    case 'pressure': {
      const a = flightAtmosphere();
      return { alt: X.ps[2], pa: (envr.pressure ?? 101325) * Math.pow(Math.max(0, 1 - 2.25577e-5 * X.ps[2]), 5.25588), wash: nrm(wakeVelocity(X.P, S.rotors || [], a.rho)) };
    }
    case 'position': return { p: X.ps, v: X.vs, sky: flightSkyVisibility(X.ps, rt) };
    case 'ray': { const d = terrainRay(X.ps, m3v(X.Rs, [0, 0, -1]), 50); return isFinite(d) ? d : -1; }
    case 'flow': {
      const d = terrainRay(X.ps, m3v(X.Rs, [0, 0, -1]), 50, 0.2), v = m3v(X.RsT, X.vs), w = m3v(X.MtT, X.wb);
      const f = isFinite(d) && d > 0.01 ? [w[1] - v[0] / d, -w[0] - v[1] / d] : [w[1], -w[0]];
      return { rate: f, quality: isFinite(d) ? envr.texture * envr.light * clamp(1.25 - d / 8, 0, 1) : 0, range: isFinite(d) ? d : -1 };
    }
    case 'air': return { speed: m3v(X.RsT, sub(windVec(), X.vs)), temp: envr.ambient, rho: flightAtmosphere().rho };
    case 'power': return { volts: S.battV || 0, amps: S.battI || 0 };
  }
  return 0;
}
// One sample of a sensor's own model: its outputs ({ name: number | [..] }), or null (no reading, or the model failed:
// rt.modelErr says why).
function sensorModelSample(c, t, rt, dt, X) {
  const m = sensorModel(t);
  if (m.error) { rt.modelErr = m.error; return null; }
  if (rt.modelKey !== m.key) { rt.modelKey = m.key; rt.arena = rnArena(m.P); }   // (a new model: fresh memory)
  const p = { t: S.t, noise: Array.from({ length: SENSOR_NOISE_N }, () => randn()) };
  for (const n of (t.probes || [])) if (PROBES[n]) p[n] = probeValue(n, c, X, rt, dt);
  const fl = typeFields(t); if (fl.length) p.field = Object.fromEntries(fl.map(f => [f, worldFieldAt(f, X.ps)]));
  const params = partParams(c, t);
  const A = rt.arena, f = m.f;
  rnWrite(A, f.args[1].addr, f.args[1].t, p); rnWrite(A, f.args[2].addr, f.args[2].t, params); A[f.args[3].addr] = dt;
  try { rnRun(m.P, A, 'model'); } catch (e) { rt.modelErr = e.message; rt.arena = rnArena(m.P); return null; }   // (a trap: its memory starts again)
  rt.modelErr = '';
  const out = rnRead(A, f.ret.addr, f.ret.t);
  for (const v of Object.values(out)) if (![].concat(v).every(Number.isFinite)) return null;
  return out;
}
// A part's settings as models, drivers and chips get them (numbers; a switch 0 or 1)
const partParams = (c, t) => Object.fromEntries(sensorTypeParams(t).map(k => { const v = c[k] ?? t.params[k]; return [k, typeof v === 'boolean' ? +v : +v || 0]; }));
// A model's outputs as its quantity's readings are kept (sensors.js measure's shapes).
function sensorModelReading(kind, o) {
  switch (kind) {
    case 'imu': return { gyro: o.gyro, accel: o.accel };
    case 'mag': return o.mag;
    case 'baro': return o.alt;
    case 'tof': return { range: o.range };
    case 'flow': return { flow: o.flow, q: o.q, range: o.range };
    case 'fix': return { p: o.p, v: o.v };
  }
  return o;
}
// Does a sensor take in the frame's contact jolts (its model senses motion)?
const sensorFeelsContact = c => c.kind === 'imu' || ((sensorTypeOf(c) || {}).probes || []).includes('motion') && !!(sensorTypeOf(c) || {}).model;

/* ── the design's own devices, for the flight program (s.dev) ── */
// A part's name as a program names it: "Humidity sensor 1" → humiditySensor1
function devName(name) {
  const w = String(name || '').normalize('NFKD').replace(/[^A-Za-z0-9 ]/g, ' ').trim().split(/\s+/).filter(Boolean);
  const s = w.map((x, i) => i ? x[0].toUpperCase() + x.slice(1) : x[0].toLowerCase() + x.slice(1)).join('');
  return /^[A-Za-z]/.test(s) ? s.slice(0, 24) : 'dev' + s.slice(0, 21);
}
// The devices tick gets: the dev sensors wired to the flight controller, in their order, each named once. driver: the
// part's chosen driver when it is code (below), with what it is compiled with.
function designDevices(comps = cfg.comps) {
  const core = boardOf('core'); if (!core) return [];
  const seen = new Set(), out = [], C = computers();
  for (const c of comps) {
    if (c.type !== 'sensor' || c.kind !== 'dev' || wiredTo(c) !== core) continue;
    const t = sensorTypeOf(c); if (!t) continue;
    let n = devName(c.name); if (seen.has(n)) n = (n + c.id).slice(0, 24); seen.add(n);
    const hp = hardwarePart(C, c, comps), dv = sensorDrivers(c)[hp.driver], params = partParams(c, t);
    const driver = dv && typeof dv.code === 'string' ? { id: hp.driver, code: dv.code, chip: dv.chip, addr: hp.address, params, ms: driverMs(params.rate) } : null;
    out.push({ c, name: n, outputs: typeOutputs(t), driver });
  }
  return out;
}
const rtDesignDevices = () => designDevices().map(d => ({ name: d.name, outputs: d.outputs, driver: d.driver && { code: d.driver.code, addr: d.driver.addr, params: d.driver.params, ms: d.driver.ms } }));

/* ── drivers: code that reads the real chip, on the drone and, the same image, in the simulator ──
 * A sensor type's driver may be rn code (types.md "Drivers"):
 *   function driver(st, dt) { … return { <its outputs> }; }   or null: no reading this time
 * run in the flight program's image every 1/rate s on the flight controller's I²C bus: i2cRead(addr, reg, n) gives n
 * bytes (none: it didn't answer), i2cWrite(addr, byte, …) sends them (1 sent). addr: the part's address; params: its
 * settings. In the simulator the bus goes to the driver's chip, rn too:
 *   function chip(st, v, params, x) { … return [bytes]; }
 * v: what the part's model reads now (null before its first reading); x: { write: 1 or 0, reg (−1: none), n: bytes
 * asked for or sent, bytes: those sent, t: s }. A read returns its bytes ([]: it doesn't answer); a write's are ignored. */
const DRIVER_MS_MIN = 5;   // (rt_core.c scan_devs)
const driverMs = rate => Math.max(DRIVER_MS_MIN, Math.round(1000 / (rate > 0 ? rate : 10)));
const DRIVER_BUS_MAX = 32;   // bytes a transfer moves (rn-vm.js RN_BUS_MAX)
function sensorDriverSig(t) {
  const { num, rec, arr, opt, state } = RT;
  return { names: ['st', 'dt'], args: [state(), num], ret: opt(rec(Object.fromEntries(typeOutputs(t).map(([k, n]) => [k, n > 1 ? arr(num, n) : num])))) };
}
function sensorChipSig(t) {
  const { num, rec, arr, opt, list, state } = RT;
  const v = opt(rec(Object.fromEntries(typeOutputs(t).map(([k, n]) => [k, n > 1 ? arr(num, n) : num]))));
  const params = rec(Object.fromEntries(sensorTypeParams(t).map(k => [k, num])));
  const x = rec({ write: num, reg: num, n: num, bytes: list(num, DRIVER_BUS_MAX), t: num });
  return { names: ['st', 'v', 'params', 'x'], args: [state(), v, params, x], ret: list(num, DRIVER_BUS_MAX) };
}
// Compiled (driver's code, or its chip), by what they're made of: { P, f } or { error }
const SENSOR_CODE = new Map();
function sensorCode(t, what, src, consts) {
  const key = JSON.stringify([what, src, typeOutputs(t), sensorTypeParams(t), consts || null]);
  let m = SENSOR_CODE.get(key);
  if (!m) {
    try {
      const P = rnCompileAll({ [what]: src }, { [what]: what === 'chip' ? sensorChipSig(t) : sensorDriverSig(t) }, { consts });
      const e = Object.entries(P.errors)[0];
      if (e) { const w = P.where[e[0]] || {}; m = { error: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || e[1]) }; }
      else { rnVerify(P); m = { P, f: P.fns[what], key }; }
    } catch (e) { m = { error: e.message }; }
    if (SENSOR_CODE.size > 64) SENSOR_CODE.clear();
    SENSOR_CODE.set(key, m);
  }
  return m;
}
// A type's drivers' problems (types.js typeErrors): each driver in code compiles (with its first address and the
// type's params), and so does its chip; a driver in code has a chip to be simulated with.
function sensorDriverErrors(t) {
  const e = [], params = Object.fromEntries(sensorTypeParams(t).map(k => [k, +t.params[k] || 0]));
  for (const [id, d] of Object.entries(t.drivers || {})) {
    if (!d || (d.code == null && d.chip == null)) continue;
    if (typeof d.code !== 'string' || d.code.length > 20000) { e.push('drivers.' + id + '.code: rn code, up to 20000 characters'); continue; }
    if (typeof d.chip !== 'string' || d.chip.length > 20000) { e.push('drivers.' + id + '.chip: rn code, up to 20000 characters (the chip the simulator gives it)'); continue; }
    const addrs = expandAddresses(d.addresses);
    if (!addrs.length || addrs.some(a => !(Number.isInteger(a) && a >= 8 && a <= 119))) e.push('drivers.' + id + '.addresses: I²C addresses, 8–119');
    const dr = sensorCode(t, 'driver', d.code, driverConstsOf({ addr: addrs[0] || 8, params })); if (dr.error) e.push('drivers.' + id + '.code: ' + dr.error);
    const ch = sensorCode(t, 'chip', d.chip); if (ch.error) e.push('drivers.' + id + '.chip: ' + ch.error);
  }
  return e;
}
// The simulated board's bus (board_wasm.c i2c_xfer): the chip of the device at addr answers, if it is on the drone and
// powered. w: the board's exports (its memory). 0 when it answered.
function simChipXfer(w, addr, reg, wr, nw, rd, nr) {
  const d = designDevices().find(x => x.driver && x.driver.addr === addr && typeof x.driver.chip === 'string');
  if (!d || !onBoard(d.c) || !cargo.power) return -1;
  const t = sensorTypeOf(d.c), m = sensorCode(t, 'chip', d.driver.chip); if (m.error) return -1;
  const rt = sens.get(d.c.id); if (!rt) return -1;
  if (rt.chipKey !== m.key) { rt.chipKey = m.key; rt.chipArena = rnArena(m.P); }
  const L = rt.latest, v = L && typeof L === 'object' && !Array.isArray(L) ? L : null;
  const bytes = nw ? Array.from(new Uint8Array(w.memory.buffer, wr, nw)) : [];
  const A = rt.chipArena, f = m.f;
  try {
    rnWrite(A, f.args[1].addr, f.args[1].t, v);
    rnWrite(A, f.args[2].addr, f.args[2].t, d.driver.params);
    rnWrite(A, f.args[3].addr, f.args[3].t, { write: nw ? 1 : 0, reg, n: nw || nr, bytes, t: S.t });
    rnRun(m.P, A, 'chip');
  } catch (e) { rt.chipErr = e.message; rt.chipArena = rnArena(m.P); return -1; }
  rt.chipErr = '';
  if (nw) return 0;
  const out = rnRead(A, f.ret.addr, f.ret.t); if (!out.length) return -1;
  const b = new Uint8Array(w.memory.buffer, rd, nr);
  for (let i = 0; i < nr; i++) b[i] = i < out.length ? Math.max(0, Math.min(255, Math.round(out[i]) || 0)) : 0xff;
  return 0;
}
// s.dev's floats for a compiled program (C.devs, its layout): each device a flag and its outputs, its latest reading
// (none while it's off the drone, unpowered or hasn't read yet: null).
function devFloats(devs) {
  if (!devs) return [];
  const now = new Map(designDevices().map(d => [d.name, d.c])), out = [];
  for (const d of devs) {
    const c = now.get(d.name), L = c && onBoard(c) && cargo.power && sens.get(c.id) && sens.get(c.id).latest;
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
    : miss.length ? 'The world has no ' + miss.join(', ') + ' field (World settings → Fields): it reads 0'
    : o ? Object.entries(o).map(([k, v]) => k + ' ' + fmt(v) + (units[k] ? ' ' + units[k] : '')).join(' · ') : 'no reading yet';
  n.classList.toggle('bad', !!(m.error || (rt && rt.modelErr)));
  if (n.textContent !== text) n.textContent = text;
}
if (typeof setInterval === 'function' && typeof document !== 'undefined') setInterval(() => { for (const n of document.querySelectorAll('.sensor-read[data-sensor]')) sensorReadoutFill(n); }, 250);
if (typeof module !== 'undefined') module.exports = { sensorReadout, PROBES, sensorModelSig, sensorModel, sensorModelErrors, sensorModelSample, sensorModelReading, devName, designDevices, rtDesignDevices, devFloats };
