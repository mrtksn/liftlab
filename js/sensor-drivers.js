'use strict';
// Drivers in code (docs/types.md "Drivers"). A sensor type's driver may be rn code, kept with the chip it is for:
//   function driver(st, dt) { … return { <its outputs> }; }   or null: no reading this time
// It reads the chip on the I²C bus: i2cRead(addr, reg, n) gives n bytes (none: it didn't answer), i2cWrite(addr, byte, …)
// sends bytes (1: sent). addr and params are the part's address and settings, compiled in. An IMU's, barometer's and
// compass's drivers give what the firmware's own do, in the chip's axes before calibration: gyro rad/s and accel m/s²,
// alt m, mag µT; a device of its own gives its outputs.
// On the drone, the drivers go with the flight program (rtUpload) and run on the ESP32's sensor side
// (runner/fc/drv_core.c). In the simulator, every reading goes through them: the part's model reads the world, its
// chip (rn too) turns that into the bytes the real chip would give,
//   function chip(st, v, params, x) { … return [bytes]; }
// v: what the model reads now, in the driver's units (null before its first reading); x: { write: 1 or 0, reg (−1:
// none), n: bytes asked for or sent, bytes: those sent, t: s }. A read returns its bytes ([]: it doesn't answer); a
// write's are ignored. The driver decodes them, and what it gives is the reading.

const DRIVER_KINDS = ['imu', 'baro', 'mag', 'dev'];
const DRIVER_MS_MIN = { imu: 0, baro: 5, mag: 10, dev: 5 };   // (drv_core.h: the IMU's runs every sample)
const DRIVER_BUS_MAX = 32;                                    // bytes a transfer moves (rn-vm.js RN_BUS_MAX)
const DRV_IMG_MAX = 12 * 1024, DRV_ARENA_MAX = 4096;          // (drv_core.h)
// The driver's units per the simulator's: a compass driver gives µT; the simulator's field is Earth's at strength 1 (50 µT)
const DRIVER_UNITS = { mag: { mag: 50 } };
const DRIVER_NONE = 'function driver(st, dt) { return null; }';
const driverMs = (kind, rate) => kind === 'imu' ? 0 : Math.max(DRIVER_MS_MIN[kind] || 5, Math.round(1000 / (rate > 0 ? rate : 10)));
const driverConstsOf = d => ({ addr: d.addr, params: d.params });

/* ── signatures, compiling, checks ── */
function driverOutType(outputs) { const { num, rec, arr } = RT; return rec(Object.fromEntries(outputs.map(([k, n]) => [k, n > 1 ? arr(num, n) : num]))); }
const driverSig = outputs => ({ names: ['st', 'dt'], args: [RT.state(), RT.num], ret: RT.opt(driverOutType(outputs)) });
function chipSig(t) {
  const { num, rec, opt, list, state } = RT;
  const params = rec(Object.fromEntries(sensorTypeParams(t).map(k => [k, num])));
  const x = rec({ write: num, reg: num, n: num, bytes: list(num, DRIVER_BUS_MAX), t: num });
  return { names: ['st', 'v', 'params', 'x'], args: [state(), opt(driverOutType(typeOutputs(t))), params, x], ret: list(num, DRIVER_BUS_MAX) };
}
// Compiled (a driver with its constants, or a chip), by what they're made of: { P, f, key } or { error }
const SENSOR_CODE = new Map();
function sensorCode(t, what, src, consts) {
  const key = JSON.stringify([what, src, typeOutputs(t), sensorTypeParams(t), consts || null]);
  let m = SENSOR_CODE.get(key);
  if (!m) {
    try {
      const P = rnCompileAll({ [what]: src }, { [what]: what === 'chip' ? chipSig(t) : driverSig(typeOutputs(t)) }, { consts });
      const e = Object.entries(P.errors)[0];
      if (e) { const w = P.where[e[0]] || {}; m = { error: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || e[1]) }; }
      else { rnVerify(P); m = { P, f: P.fns[what], key }; }
    } catch (e) { m = { error: e.message }; }
    if (SENSOR_CODE.size > 128) SENSOR_CODE.clear();
    SENSOR_CODE.set(key, m);
  }
  return m;
}
// A type's drivers' problems (types.js typeErrors): each in code compiles (with its first address and the type's
// params), and so does its chip; it has a chip to be simulated with, and addresses.
function sensorDriverErrors(t) {
  const e = [], params = Object.fromEntries(sensorTypeParams(t).map(k => [k, +t.params[k] || 0]));
  for (const [id, d] of Object.entries(t.drivers || {})) {
    if (!d || (d.code == null && d.chip == null)) continue;
    if (!DRIVER_KINDS.includes(t.kind)) { e.push('drivers.' + id + ': drivers in code read an IMU, a barometer, a compass or a device of its own'); continue; }
    if (typeof d.code !== 'string' || d.code.length > 20000) { e.push('drivers.' + id + '.code: rn code, up to 20000 characters'); continue; }
    if (typeof d.chip !== 'string' || d.chip.length > 20000) { e.push('drivers.' + id + '.chip: rn code, up to 20000 characters (the chip the simulator gives it)'); continue; }
    const addrs = expandAddresses(d.addresses);
    if (!addrs.length || addrs.some(a => !(Number.isInteger(a) && a >= 8 && a <= 119))) e.push('drivers.' + id + '.addresses: I²C addresses, 8–119');
    const dr = sensorCode(t, 'driver', d.code, driverConstsOf({ addr: addrs[0] || 8, params })); if (dr.error) e.push('drivers.' + id + '.code: ' + dr.error);
    const ch = sensorCode(t, 'chip', d.chip); if (ch.error) e.push('drivers.' + id + '.chip: ' + ch.error);
  }
  return e;
}

/* ── the parts ── */
// The driver a part uses, when it is code: { t, id, code, chip, addr, board, params, ms }, else null
function partDriver(c, C = computers()) {
  const T = sensorTypeOf(c); if (!T || !DRIVER_KINDS.includes(c.kind)) return null;
  const hp = hardwarePart(C, c, cfg.comps), dv = sensorDrivers(c)[hp.driver];
  if (!dv || typeof dv.code !== 'string') return null;
  const params = partParams(c, T);
  return { t: T, id: hp.driver, code: dv.code, chip: dv.chip, addr: hp.address, board: hp.board, params, ms: driverMs(c.kind, params.rate) };
}
const rtDriverOf = (c, rt) => rt.drv !== undefined ? rt.drv : (rt.drv = partDriver(c));   // (kept until the next reset)
// A reading (measure's shapes) as the driver's outputs, in its units; and back
function driverOutputs(kind, m) {
  if (m == null) return null;
  const u = DRIVER_UNITS[kind] || {}, o = kind === 'imu' ? { gyro: m.gyro, accel: m.accel } : kind === 'mag' ? { mag: m } : kind === 'baro' ? { alt: m } : m;
  for (const k of Object.keys(u)) o[k] = [].concat(o[k]).map(v => v * u[k]);
  return o;
}
function driverReading(kind, o) {
  const u = DRIVER_UNITS[kind] || {};
  for (const k of Object.keys(u)) o[k] = [].concat(o[k]).map(v => v / u[k]);
  return kind === 'dev' ? o : sensorModelReading(kind, o);
}

/* ── the simulated bus ── */
// A board's bus: the chips of its parts with drivers in code, by address (on the drone and powered). op 'r': n bytes
// from reg (null: none answers); 'w': bytes sent (true: one answered).
function simBus(boardId) {
  const chips = new Map();
  for (const c of cfg.comps) {
    if (c.type !== 'sensor') continue;
    const rt = sens.get(c.id); if (!rt) continue;
    const d = rtDriverOf(c, rt); if (!d || d.board !== boardId || typeof d.chip !== 'string' || !onBoard(c) || !cargo.power) continue;
    if (!chips.has(d.addr)) chips.set(d.addr, c);
  }
  return (op, addr, reg, x) => {
    const c = chips.get(addr); if (!c) return op === 'r' ? null : false;
    const b = chipRun(c, op === 'w', reg, op === 'w' ? x.length : x, op === 'w' ? x : []);
    if (op === 'w') return b != null;
    if (!b || !b.length) return null;
    return Array.from({ length: x }, (_, i) => i < b.length ? Math.max(0, Math.min(255, Math.round(b[i]) || 0)) : 0xff);
  };
}
// A part's chip, one transfer: the bytes it gives (a write: []), or null if it failed (rt.chipErr says why)
function chipRun(c, write, reg, n, bytes) {
  const rt = sens.get(c.id), d = rt.drv, m = d.chipM || (d.chipM = sensorCode(d.t, 'chip', d.chip));
  if (m.error) { rt.chipErr = m.error; return null; }
  if (rt.chipKey !== m.key) { rt.chipKey = m.key; rt.chipArena = rnArena(m.P); }
  const A = rt.chipArena, f = m.f;
  try {
    rnWrite(A, f.args[1].addr, f.args[1].t, rt.chipV ?? null);
    rnWrite(A, f.args[2].addr, f.args[2].t, d.params);
    rnWrite(A, f.args[3].addr, f.args[3].t, { write: write ? 1 : 0, reg, n, bytes: bytes.slice(0, DRIVER_BUS_MAX), t: S.t });
    rnRun(m.P, A, 'chip');
  } catch (e) { rt.chipErr = e.message; rt.chipArena = rnArena(m.P); return null; }
  rt.chipErr = '';
  return rnRead(A, f.ret.addr, f.ret.t);
}
// A sample (sensors.js sampleSensors): with a driver in code, the reading is what the driver makes of its chip, which
// gives what the model read (m). Without one: m as it is. null: no reading this time (rt.drvErr says if it failed).
function sensorDriverPass(c, rt, m) {
  const d = rtDriverOf(c, rt); if (!d) return m;
  rt.chipV = driverOutputs(c.kind, m);
  const P = d.codeM || (d.codeM = sensorCode(d.t, 'driver', d.code, driverConstsOf(d)));
  if (P.error) { rt.drvErr = P.error; return null; }
  if (rt.drvKey !== P.key) { rt.drvKey = P.key; rt.drvArena = rnArena(P.P); rt.drvLast = null; }
  const A = rt.drvArena, f = P.f;
  A[f.args[1].addr] = rt.drvLast == null ? (d.ms || 1) / 1000 : S.t - rt.drvLast; rt.drvLast = S.t;
  P.P.bus = simBus(d.board);
  try { rnRun(P.P, A, 'driver'); }
  catch (e) { rt.drvErr = e.message; rt.drvArena = rnArena(P.P); return null; }   // (a trap: it starts again, as on the drone)
  finally { P.P.bus = null; }
  rt.drvErr = '';
  const o = rnRead(A, f.ret.addr, f.ret.t);
  if (o == null || !Object.values(o).every(v => [].concat(v).every(Number.isFinite))) return null;
  return driverReading(c.kind, o);
}

/* ── the drone's drivers: an rn image that goes with the flight program (runner/fc/drv_core.h) ── */
// The design's drivers in code on the flight controller: its IMU's, barometer's and compass's, and its devices' (all of
// them, in order, so s.dev lines up: one without a driver in code is p0, null), if any is code or its motors say something
// too (they come after these in s.dev); else none.
function designDrivers(comps = cfg.comps) {
  const core = boardOf('core'); if (!core) return [];
  const C = computers(), out = [];
  for (const kind of ['imu', 'baro', 'mag']) {
    const c = comps.find(x => x.type === 'sensor' && x.kind === kind && wiredTo(x) === core && partDriver(x, C)); if (!c) continue;
    const d = partDriver(c, C);
    out.push({ key: `${kind}_p${d.ms}`, name: c.name, outputs: typeOutputs(d.t), code: d.code, addr: d.addr, params: d.params });
  }
  const all = designDevices(comps), devs = all.filter(x => x.c.type === 'sensor').map(x => ({ x, d: partDriver(x.c, C) }));
  if (devs.some(v => v.d) || devs.length < all.length) devs.forEach(({ x, d }, k) => out.push({ key: `dev${k}_p${d ? d.ms : 0}`, name: x.c.name, outputs: x.outputs,
    code: d ? d.code : DRIVER_NONE, addr: d ? d.addr : 0, params: d ? d.params : {} }));
  return out;
}
// Their image: { img (null: no drivers), bytes, errors: [{ file, line, reason }] }
function rtDriversImage(list = designDrivers()) {
  if (!list.length) return { img: null, bytes: 0, errors: [] };
  const sources = {}, sigs = {}, constsOf = {};
  for (const d of list) { sources[d.key] = d.code; sigs[d.key] = driverSig(d.outputs); constsOf[d.key] = driverConstsOf(d); }
  const P = rnCompileAll(sources, sigs, { constsOf }), errors = [];
  for (const d of list) if (P.errors[d.key]) { const w = P.where[d.key] || {}; errors.push({ file: 'driver of ' + d.name, line: null, reason: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || P.errors[d.key]) }); }
  if (errors.length) return { img: null, bytes: 0, errors };
  try { rnVerify(P); } catch (e) { return { img: null, bytes: 0, errors: [{ file: 'drivers', line: null, reason: e.message }] }; }
  if (P.arenaSize > DRV_ARENA_MAX) return { img: null, bytes: 0, errors: [{ file: 'drivers', line: null, reason: `the drivers need ${P.arenaSize} numbers of memory; the ESP32 gives them ${DRV_ARENA_MAX}` }] };
  let tests = []; try { tests = rnMakeTests(P, list.map(d => ({ key: d.key, args: [{}, 0.01] })), 800); } catch (e) { tests = []; }
  const img = rnImage(P, { keys: list.map(d => d.key), tests, packState: RT_STATE_MAX });
  if (img.length > DRV_IMG_MAX) return { img: null, bytes: img.length, errors: [{ file: 'drivers', line: null, reason: `the drivers are ${img.length} bytes; the ESP32 takes ${DRV_IMG_MAX}` }] };
  return { img, bytes: img.length, errors: [], keys: list.map(d => d.key) };
}
