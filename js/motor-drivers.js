'use strict';
// Motors on a bus, in code (docs/types.md, "Motors on a bus"). A motor with a controller of its own, on a serial or a CAN
// bus (its type's signal), has two more pieces of rn code beside its model:
//   function driver(st, u, params, dt) { … return { angle, speed, … }; }     or null: it didn't answer
// runs on the board, again and again: u is what the program asks for now, in its command's unit (null: let go), and it
// talks to the motor: serialWrite(bytes) and serialRead(n, ms), canWrite(id, bytes), canWriteExt(top, id, bytes) and
// canRead(ms), crc16(…). It returns what the motor says of itself, by the names of its type's feedback: s.dev.<its name>.
//   function chip(st, v, params, x) { … return { reply, goal }; }
// is the motor's controller as the bus sees it, in the simulator. v: what was sent (serial: its bytes; CAN: a frame { id,
// top, n, data }, top −1 for an 11-bit id); x: how its shaft really is: angle, speed, torque, volts, temp, t. reply: what
// it answers, or none; goal: the numbers it keeps for its model (its type's goal: p.goal there).
// On the drone the drivers go with the flight program (rtUpload) and run in a task of their own (runner/fc/mot_core.c).

const MOTOR_SER_MAX = 64;                      // bytes a serial transfer moves (rn-compile.js RN_SER_MAX)
const MOT_IMG_MAX = 16 * 1024, MOT_ARENA_MAX = 4096, MOT_N = 12, MOT_SAYS = 11;   // (mot_core.h; how many numbers one motor says)
const motorOnBus = c => MOTOR_BUSES.includes((motorTypeOf(c) || {}).signal);
const motorFeedback = t => Object.keys(t.feedback || {});

/* ── signatures, compiling, checks ── */
function motorDriverSig(t) {
  const { num, rec, opt, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num])));
  return { names: ['st', 'u', 'params', 'dt'], args: [state(), opt(num), nums(motorSetNames(t)), num], ret: opt(nums(motorFeedback(t))) };
}
function motorChipSig(t) {
  const { num, rec, opt, list, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num]))), can = t.signal === 'can';
  return { names: ['st', 'v', 'params', 'x'],
    args: [state(), can ? rec({ id: num, top: num, n: num, data: list(num, 8) }) : list(num, MOTOR_SER_MAX), nums(motorSetNames(t)), nums(['angle', 'speed', 'torque', 'volts', 'temp', 't'])],
    ret: rec({ reply: can ? opt(rec({ id: num, top: num, data: list(num, 8) })) : list(num, MOTOR_SER_MAX), goal: opt(nums(motorGoals(t))) }) };
}
const MOTOR_BUS_CODE = new Map(), MOTOR_BUS_OF = new WeakMap();
// A type's driver or chip, compiled: { P, f, key } or { error }
function motorCode(t, what) {
  const own = MOTOR_BUS_OF.get(t) || {}; if (own[what]) return own[what];
  const key = JSON.stringify([what, t[what], t.signal, motorSetNames(t), motorGoals(t), motorFeedback(t)]);
  let m = MOTOR_BUS_CODE.get(key);
  if (!m) {
    try {
      const P = rnCompileAll({ [what]: String(t[what]) }, { [what]: what === 'chip' ? motorChipSig(t) : motorDriverSig(t) }, {}), e = Object.entries(P.errors)[0];
      if (e) { const w = P.where[e[0]] || {}; m = { error: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || e[1]) }; }
      else { rnVerify(P); m = { P, f: P.fns[what], key }; }
    } catch (e) { m = { error: e.message }; }
    if (MOTOR_BUS_CODE.size > 64) MOTOR_BUS_CODE.clear();
    MOTOR_BUS_CODE.set(key, m);
  }
  MOTOR_BUS_OF.set(t, { ...own, [what]: m }); return m;
}
// A type's bus code's problems (motor-models.js motorTypeErrors)
function motorDriverErrors(t) {
  const e = [];
  if (!MOTOR_BUSES.includes(t.signal)) { for (const k of ['driver', 'chip', 'goal']) if (t[k] != null) e.push(k + ': only a motor on a bus has one (signal: serial or can)'); return e; }
  if (!((t.params || {}).busId >= 0)) e.push('params.busId: its number on the bus, as it comes');
  if (!motorFeedback(t).length) e.push('feedback: what its driver gives, { name: unit }');
  else if (motorFeedback(t).length > MOT_SAYS) e.push('feedback: at most ' + MOT_SAYS + ' numbers');
  if (!motorGoals(t).length) e.push('goal: the names of the numbers its chip keeps for its model');
  for (const what of ['driver', 'chip']) {
    if (typeof t[what] !== 'string' || t[what].length > 20000 || !new RegExp('\\bfunction\\s+' + what + '\\s*\\(').test(t[what])) e.push(what + ': rn code, function ' + what + (what === 'chip' ? '(st, v, params, x)' : '(st, u, params, dt)') + ', up to 20000 characters');
    else if (!e.length || what === 'chip') { const m = motorCode(t, what); if (m.error) e.push(what + ': ' + m.error); }
  }
  return e;
}

/* ── the simulated bus ── */
// The motors wired to a board's serial or CAN bus, in the design's order
const busMotors = (b, kind) => joints().filter(j => motorTypeOf(j).signal === kind && wiredTo(j) === b);
const MOTOR_BAUD = { serial: 1e6, can: 1e6 };
// How fast a board's bus runs [bit/s]: its wiring's, else its first motor's type's
const motorBaud = (b, kind, list = busMotors(b, kind), C = computers()) => { const s = hardwareBus(C, b); return (kind === 'can' ? s.canBaud : s.servoBaud) || ((list[0] && motorTypeOf(list[0]).baud) || MOTOR_BAUD[kind]); };
// One motor's controller hears v: what it answers (null: nothing), and its goal kept for its model
function motorChipRun(j, v) {
  const st = jst.get(j.id), B = st && st.bus; if (!B) return null;
  if (!(st.volts > 0.5)) return null;
  const T = motorTypeOf(j), m = motorCode(T, 'chip'); if (m.error) { deviceFails(B, 'chipErr', 'Chip in the simulator', j.name, m.error); return null; }
  if (B.chipKey !== m.key || !B.chip) { B.chipKey = m.key; B.chip = rnArena(m.P); }
  const A = B.chip, f = m.f;
  try {
    rnWrite(A, f.args[1].addr, f.args[1].t, v); rnWrite(A, f.args[2].addr, f.args[2].t, motorParams1(j, T));
    rnWrite(A, f.args[3].addr, f.args[3].t, { angle: st.th - motorSetting(j, 'offset', T) * D2R, speed: st.rate || 0, torque: st.out ? st.out.torque : 0, volts: st.volts, temp: hsOf(j).T, t: S.t });
    rnRun(m.P, A, 'chip');
  } catch (e) { deviceFails(B, 'chipErr', 'Chip in the simulator', j.name, e.message); B.chip = null; return null; }
  B.chipErr = ''; const r = rnRead(A, f.ret.addr, f.ret.t);
  if (r.goal) st.goal = motorGoals(T).map(k => r.goal[k]);
  return r.reply;
}
// A bus motor's settings as its driver and its chip read them (looked up once a step: every motor hears every frame)
function motorParams1(j, T) {
  const B = jst.get(j.id).bus; if (B.set && B.setT === S.t && B.setOf === T) return B.set;
  B.setT = S.t; B.setOf = T; return B.set = Object.fromEntries(motorSetNames(T).map(k => [k, motorSetting(j, k, T)]));
}
// A bus as a driver uses it: every motor on it hears what is sent; a serial bus's answers at the same time spoil each
// other, as two servos with one id do. W.time grows by what each transfer takes.
function motorWireSim(list, kind, baud, W) {
  const byte = b => Math.max(0, Math.min(255, Math.round(b) || 0));
  if (kind === 'serial') { let got = []; return (op, x, ms) => {
    if (op === 'w') {
      W.time += x.length * 10 / baud; got = [];
      for (const j of list) { const r = motorChipRun(j, x); if (r && r.length) got = r.map((b, i) => byte(b) & (got[i] ?? 255)).concat(got.slice(r.length)); }
      W.time += got.length * 10 / baud + 5e-5; return true;
    }
    const out = got.slice(0, x); got = got.slice(x); if (out.length < x) W.time += ms / 1000;
    return out;
  }; }
  const q = [], frame = f => (f.top < 0 ? 47 : 67) * 1.2 / baud + 8 * f.data.length * 1.2 / baud;
  return (op, x) => {   // (x: a frame to send, or how long to wait [ms])
    if (op === 'w') {
      const f = { id: x.id, top: x.top, n: x.data.length, data: Array.from(x.data) }; W.time += frame(f);
      if (!list.some(j => jst.get(j.id)?.volts > 0.5)) return false;   // (nobody there to acknowledge it)
      for (const j of list) { const r = motorChipRun(j, f); if (r) { const a = { id: r.id, top: r.top, data: r.data.map(byte) }; q.push(a); W.time += frame(a); } }
      return true;
    }
    if (!q.length) W.time += x / 1000;
    return q.shift() || null;
  };
}
// One turn of a motor's driver: what it asks for goes out, what it says comes back (st.fb, null: it didn't answer)
function motorDriverRun(j, st, wire, kind) {
  const T = motorTypeOf(j), B = st.bus, m = motorCode(T, 'driver'); if (m.error) { deviceFails(B, 'err', 'Motor driver', j.name, m.error); st.fb = null; return; }
  if (B.drvKey !== m.key || !B.drv) { B.drvKey = m.key; B.drv = rnArena(m.P); B.last = null; }
  const A = B.drv, f = m.f, x = motorCommand(j, T), v = jointCmd(j);
  rnWrite(A, f.args[1].addr, f.args[1].t, Number.isFinite(v) ? clamp(v, x.lo, x.hi) : null); rnWrite(A, f.args[2].addr, f.args[2].t, motorParams1(j, T));
  A[f.args[3].addr] = B.last == null ? 1 / (motorSetting(j, 'busHz', T) || 200) : S.t - B.last; B.last = S.t;
  if (kind === 'can') m.P.can = wire; else m.P.serial = wire;
  try { rnRun(m.P, A, 'driver'); const o = rnRead(A, f.ret.addr, f.ret.t); st.fb = o && Object.values(o).every(Number.isFinite) ? o : null; B.err = ''; }
  catch (e) { deviceFails(B, 'err', 'Motor driver', j.name, e.message); B.drv = null; st.fb = null; }   // (a trap: it starts again, as on the drone)
  finally { m.P.can = m.P.serial = null; }
}
// The board's motor buses for one of its loops (mot_core.c mot_next, mot_run): one task talks to the motors, each in its
// turn, as often as its busHz says and the buses have time for. One that doesn't answer gets a turn only now and then, so
// that waiting for it costs the others little.
const MOT_EARLY = 5e-4, MOT_SILENT_N = 10, MOT_SILENT = 0.1;
function motorBusStep() {
  const b = boardOf('core'), list = joints().filter(j => motorOnBus(j) && wiredTo(j) === b && jst.get(j.id)); if (!list.length) return;
  const Q = brt.mbus || (brt.mbus = { free: 0 }), on = {}, W = { time: 0 };
  if (Q.free > S.t + 1) Q.free = 0;   // (the simulation started again)
  for (const j of list) {
    const st = jst.get(j.id), B = st.bus || (st.bus = { due: 0, silent: 0 }); if (B.due > S.t + 1) B.due = 0;
    if (!(st.volts > 0.5)) B.chip = st.goal = null;   // (no power: silent, and it forgets)
  }
  for (let n = 0; n < 24 && Q.free <= S.t + 1e-9; n++) {
    let next = null, B = null;
    for (const j of list) { const o = jst.get(j.id).bus; if (!next || o.due < B.due) { next = j; B = o; } }
    if (B.due > S.t + MOT_EARLY) break;
    const st = jst.get(next.id), kind = motorTypeOf(next).signal, L = on[kind] || (on[kind] = { list: busMotors(b, kind) });
    L.baud ||= motorBaud(b, kind, L.list); W.time = 0;
    motorDriverRun(next, st, motorWireSim(L.list, kind, L.baud, W), kind);
    B.silent = st.fb ? 0 : B.silent + 1;
    const every = 1 / (motorSetting(next, 'busHz') || 200); B.due = Math.max(B.due + (B.silent >= MOT_SILENT_N ? Math.max(every, MOT_SILENT) : every), S.t);
    Q.free = Math.max(Q.free, S.t - 0.001) + W.time; st.fbT = Q.free;
  }
}

/* ── the robot's drivers: they go with its flight program (runner/fc/mot_core.h) ── */
const MOT_FN_MAX = 8, MOT_BUS = { serial: 4, can: 5 };   // (mot_core.h)
// The flight controller's motors on a bus: [{ name, drive, t, hz, params }]; drive: which of its drives (software.js runtimeChannels)
function designMotorDrivers() {
  const b = boardOf('core'); if (!b) return [];
  return runtimeChannels(b).filter(c => c.kind === 'drive').map((c, drive) => ({ j: c.j, drive })).filter(({ j }) => motorOnBus(j))
    .map(({ j, drive }) => { const t = motorTypeOf(j); return { name: j.name, drive, t, hz: motorSetting(j, 'busHz', t) || 200, params: motorSetNames(t).map(k => +motorSetting(j, k, t) || 0) }; });
}
// Their part of an upload: { img (null: no motors on a bus), bytes, errors: [{ file, line, reason }] }
function rtMotorsImage(list = designMotorDrivers()) {
  if (!list.length) return { img: null, bytes: 0, errors: [] };
  const no = (reason, file = 'motors') => ({ img: null, bytes: 0, errors: [{ file, line: null, reason }] });
  const sources = {}, sigs = {}, keyOf = new Map(), first = {};
  for (const m of list) {   // (one function a type, however many motors)
    const k = JSON.stringify([m.t.driver, m.t.signal, motorSetNames(m.t), motorFeedback(m.t)]);
    if (!keyOf.has(k)) { const key = 'mot' + keyOf.size; keyOf.set(k, key); sources[key] = String(m.t.driver); sigs[key] = motorDriverSig(m.t); first[key] = m.t; }
    m.key = keyOf.get(k);
  }
  const keys = [...keyOf.values()]; if (keys.length > MOT_FN_MAX) return no(`${keys.length} types of motors on the buses; the ESP32 takes ${MOT_FN_MAX}`);
  if (list.length > MOT_N) return no(`${list.length} motors on the buses; the ESP32 drives ${MOT_N}`);
  const P = rnCompileAll(sources, sigs, {}), bad = keys.filter(k => P.errors[k]);
  if (bad.length) return { img: null, bytes: 0, errors: bad.map(k => { const w = P.where[k] || {}; return { file: 'driver of ' + first[k].label, line: null, reason: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || P.errors[k]) }; }) };
  try { rnVerify(P); } catch (e) { return no(e.message); }
  if (P.arenaSize > MOT_ARENA_MAX) return no(`the motors' drivers need ${P.arenaSize} numbers of memory; the ESP32 gives them ${MOT_ARENA_MAX}`);
  let tests = []; try { tests = rnMakeTests(P, keys.map(k => ({ key: k, args: [{}, 0, Object.fromEntries(motorSetNames(first[k]).map(n => [n, +first[k].params[n] || 0])), 0.005] })), 400); } catch (e) { tests = []; }
  const im = rnImage(P, { keys, tests, packState: RT_STATE_MAX });
  if (im.length > MOT_IMG_MAX) return no(`the motors' drivers are ${im.length} bytes; the ESP32 takes ${MOT_IMG_MAX}`);
  const memory = k => { const f = P.fns[k]; return f.state.length > RT_STATE_MAX ? 1 + rnStateBlock(f).size : f.state.reduce((n, s) => n + 1 + rnFieldSize(s.t), 0); };
  const nums = list.reduce((n, m) => n + m.params.length + memory(m.key), 0), out = new Uint8Array(12 + im.length + list.reduce((n, m) => n + 24 + 4 * m.params.length, 0)), dv = new DataView(out.buffer);
  [im.length, list.length, nums].forEach((v, i) => dv.setUint32(4 * i, v, true)); out.set(im, 12); let at = 12 + im.length;
  for (const m of list) {
    out.set([m.drive, MOT_BUS[m.t.signal], keys.indexOf(m.key), m.params.length], at); dv.setUint32(at + 4, Math.max(100, Math.round(1e6 / m.hz)), true);
    let s = String(m.name); while (new TextEncoder().encode(s).length > 15) s = [...s].slice(0, -1).join(''); out.set(new TextEncoder().encode(s), at + 8);
    m.params.forEach((v, i) => dv.setFloat32(at + 24 + 4 * i, v, true)); at += 24 + 4 * m.params.length;
  }
  return { img: out, bytes: out.length, errors: [], keys };
}

/* ── encoders ── */
// A motor whose type has an encoder (encoder: the setting with its counts a turn; 0: none fitted) gives its angle since the
// board started and its speed. The board counts. A count says the shaft is somewhere within one step: the speed is that of a
// filter that runs along with it and is put right only when it would leave that step (off: where it is in it, 0…1), so a
// coarse encoder's speed is steady too (mot_core.c enc_track).
const motorCounts = (c, T = motorTypeOf(c), C) => T && T.encoder ? Math.max(0, motorSetting(c, T.encoder, T, C)) : 0;
const ENC_HZ = 25;
function encTrack(E, count, dt) {
  E.at += E.v * dt - (count - E.last); E.last = count;
  const w = Math.min(0.5, 2 * Math.PI * ENC_HZ * dt), off = E.at < 0 ? E.at : E.at > 1 ? E.at - 1 : 0;
  E.at -= 2 * w * off; E.v -= w * w * off / dt;
}
function motorEncStep(dt) {
  const b = boardOf('core');
  for (const j of joints()) {
    const T = motorTypeOf(j); if (!T.encoder) continue;
    const st = jst.get(j.id), n = motorCounts(j, T); if (!st) continue;
    if (!(n > 0) || wiredTo(j) !== b) { st.enc = null; st.fb = null; continue; }
    const per = 2 * Math.PI / n, E = st.enc || (st.enc = { zero: Math.floor(st.th / per), last: 0, at: 0.5, v: 0 }), count = Math.floor(st.th / per) - E.zero;
    encTrack(E, count, dt); st.fb = { angle: count * per, speed: E.v * per };
  }
}
/* ── what motors say, for the flight program (s.dev) ── */
// What a part gives the program: [[name, size]…] ([]: nothing)
function motorOutputs(c) { const T = motorTypeOf(c); return motorOnBus(c) ? motorFeedback(T).map(k => [k, 1]) : motorCounts(c, T) > 0 ? [['angle', 1], ['speed', 1]] : []; }
// The flight controller's joints whose motors say something, as s.dev has them after its sensors (flight.c): those whose
// encoder the board counts, then those on a bus, each in the design's order
function motorTellers(comps, core) { const L = comps.filter(c => c.type === 'joint' && wiredTo(c) === core && motorOutputs(c).length); return [...L.filter(c => !motorOnBus(c)), ...L.filter(motorOnBus)]; }
const motorGivesUnits = c => { const T = motorTypeOf(c); return motorOnBus(c) ? T.feedback : { angle: 'rad', speed: 'rad/s' }; };
if (typeof module !== 'undefined') module.exports = { motorDriverSig, motorChipSig, motorCode, motorDriverErrors, rtMotorsImage };
