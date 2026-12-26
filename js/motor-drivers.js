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
const MOT_IMG_MAX = 16 * 1024, MOT_ARENA_MAX = 4096, MOT_N = 12;   // (mot_core.h)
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
const motorBaud = (b, kind, list = busMotors(b, kind)) => { const s = hardwareBus(computers(), b); return (kind === 'can' ? s.canBaud : s.servoBaud) || ((list[0] && motorTypeOf(list[0]).baud) || MOTOR_BAUD[kind]); };
// One motor's controller hears v: what it answers (null: nothing), and its goal kept for its model
function motorChipRun(j, v) {
  const st = jst.get(j.id), B = st && st.bus; if (!B) return null;
  if (!(st.volts > 0.5)) return null;
  const T = motorTypeOf(j), m = motorCode(T, 'chip'); if (m.error) { B.err = 'chip: ' + m.error; return null; }
  if (B.chipKey !== m.key || !B.chip) { B.chipKey = m.key; B.chip = rnArena(m.P); }
  const A = B.chip, f = m.f;
  try {
    rnWrite(A, f.args[1].addr, f.args[1].t, v); rnWrite(A, f.args[2].addr, f.args[2].t, motorParams1(j, T));
    rnWrite(A, f.args[3].addr, f.args[3].t, { angle: st.th - motorSetting(j, 'offset', T) * D2R, speed: st.rate || 0, torque: st.out ? st.out.torque : 0, volts: st.volts, temp: hsOf(j).T, t: S.t });
    rnRun(m.P, A, 'chip');
  } catch (e) { B.err = 'chip: ' + e.message; B.chip = null; return null; }
  const r = rnRead(A, f.ret.addr, f.ret.t);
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
  const T = motorTypeOf(j), B = st.bus, m = motorCode(T, 'driver'); if (m.error) { B.err = 'driver: ' + m.error; st.fb = null; return; }
  if (B.drvKey !== m.key || !B.drv) { B.drvKey = m.key; B.drv = rnArena(m.P); B.last = null; }
  const A = B.drv, f = m.f, x = motorCommand(j, T), v = jointCmd(j);
  rnWrite(A, f.args[1].addr, f.args[1].t, Number.isFinite(v) ? clamp(v, x.lo, x.hi) : null); rnWrite(A, f.args[2].addr, f.args[2].t, motorParams1(j, T));
  A[f.args[3].addr] = B.last == null ? 1 / (motorSetting(j, 'busHz', T) || 200) : S.t - B.last; B.last = S.t;
  if (kind === 'can') m.P.can = wire; else m.P.serial = wire;
  B.err = '';
  try { rnRun(m.P, A, 'driver'); const o = rnRead(A, f.ret.addr, f.ret.t); st.fb = o && Object.values(o).every(Number.isFinite) ? o : null; }
  catch (e) { B.err = 'driver: ' + e.message; B.drv = null; st.fb = null; }   // (a trap: it starts again, as on the drone)
  finally { m.P.can = m.P.serial = null; }
}
// The board's motor buses for one of its loops: each motor in its turn (its rate, as often as the bus has time for)
function motorBusStep() {
  if (!cfg.comps.some(c => c.type === 'joint')) return;
  const b = boardOf('core'), buses = brt.mbus || (brt.mbus = {});
  for (const kind of MOTOR_BUSES) {
    const list = busMotors(b, kind); if (!list.length) continue;
    const Q = buses[kind] || (buses[kind] = { free: 0 }), baud = motorBaud(b, kind, list), W = { time: 0 };
    if (Q.free > S.t + 1) Q.free = 0;   // (the simulation started again)
    for (const j of list) { const st = jst.get(j.id); if (st && st.bus && !(st.volts > 0.5)) st.bus.chip = st.goal = null; }   // (no power: silent, and it forgets)
    for (let n = 0; n < 24 && Q.free <= S.t + 1e-9; n++) {
      let next = null, at = S.t + 1e-9;
      for (const j of list) { const st = jst.get(j.id); if (!st) continue; const B = st.bus || (st.bus = { due: 0 }); if (B.due > S.t + 1) B.due = 0; if (B.due <= at) { at = B.due; next = j; } }
      if (!next) break;
      const st = jst.get(next.id), every = 1 / (motorSetting(next, 'busHz') || 200);
      st.bus.due = Math.max(st.bus.due + every, S.t); W.time = 0;
      motorDriverRun(next, st, motorWireSim(list, kind, baud, W), kind);
      Q.free = Math.max(Q.free, S.t - 0.001) + W.time; st.fbT = Q.free;
    }
  }
}

/* ── encoders ── */
// A motor whose type has an encoder (encoder: the setting with its counts a turn; 0: none fitted) gives its angle since the
// board started and its speed. The board counts. A count says the shaft is somewhere within one step: the speed is that of a
// filter that runs along with it and is put right only when it would leave that step (off: where it is in it, 0…1), so a
// coarse encoder's speed is steady too (mot_core.c enc_track).
const motorCounts = (c, T = motorTypeOf(c)) => T && T.encoder ? Math.max(0, motorSetting(c, T.encoder, T)) : 0;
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
const motorGivesUnits = c => { const T = motorTypeOf(c); return motorOnBus(c) ? T.feedback : { angle: 'rad', speed: 'rad/s' }; };
if (typeof module !== 'undefined') module.exports = { motorDriverSig, motorChipSig, motorCode, motorDriverErrors };
