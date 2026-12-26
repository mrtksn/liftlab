'use strict';
// Motors in code (docs/types.md, "Motors"). A motor type says what it turns (a propeller, or a joint), what its wire
// carries, and how it behaves: rn code, the flight programs' language, that the simulator runs every physics step.
//   function model(st, p, params, dt) { … return { torque, watts, … }; }
// st: its memory; params: its settings (numbers; a switch is 0 or 1); dt: s; p: what it has now:
//   cmd, on       what its wire carries: the pulse [µs], the duty (−1…1 on a bridge); on: 0 while nothing drives it (cmd 0)
//   goal          a bus motor's: the numbers its chip was last told (its type's `goal`), 0 before that
//   angle, speed  its shaft's [rad, rad/s], 0 at its middle; a propeller's angle is 0
//   volts, temp   at its supply [V] (0: none); of its windings [°C];  t [s]
// It returns what it does with that at this moment:
//   torque   on its shaft [N·m];  watts  from its supply
// and may return:
//   amps     in its windings;  heat  lost in them [W]
//   damp     how much its torque falls as it turns faster [N·m·s/rad]: a stiff one then stays steady at the fixed step
//   friction what holds it against turning either way [N·m]
//   drive    how hard it is driven, −1…1: shown, and how much it shakes the frame
//   pitch    a propeller whose blades turn: how far, 0…1
//   state    a number its type's `states` puts into words (0: nothing to say)
// LiftLab does the rest, the same for every motor: turns the shaft against its load, warms it up and cools it down,
// drains the pack, shakes the frame, delays its command (lag), sits it a little off (offset), stops it at its ends, and
// breaks it when told to. LiftLab's own motors are types
// like any other (defaults/types/motors/): nothing of a motor's behaviour is in the simulator.

const MOTOR_SIGNALS = { pulse: 'a pulse 50 to 490 times a second [µs]', pwm: 'a duty, one way (0…1)', bridge: 'a duty, both ways (−1…1)', serial: 'a serial bus', can: 'a CAN bus' };
const MOTOR_BUSES = ['serial', 'can'];
const MOTOR_UNITS = { pulse: ['µs'], pwm: ['duty'], bridge: ['duty'], serial: ['rad', 'rad/s', 'N·m', 'duty'], can: ['rad', 'rad/s', 'N·m', 'duty'] };
const MOTOR_STOPS = { zero: 'goes to zero', hold: 'holds', off: 'lets go' };
const MOTOR_GIVES = ['torque', 'watts', 'amps', 'heat', 'damp', 'friction', 'drive', 'pitch', 'state'];
const MOTOR_NONE = Object.freeze(Object.fromEntries(MOTOR_GIVES.map(k => [k, 0])));
const motorSetNames = t => Object.keys(t.params || {}).filter(k => t.params[k] === null || typeof t.params[k] === 'number' || typeof t.params[k] === 'boolean');
const motorGoals = t => Array.isArray(t.goal) ? t.goal : [];

/* ── its model, compiled ── */
function motorModelSig(t) {
  const { num, rec, opt, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num]))), goal = motorGoals(t);
  return { names: ['st', 'p', 'params', 'dt'],
    args: [state(), rec({ t: num, cmd: num, on: num, angle: num, speed: num, volts: num, temp: num, ...(goal.length ? { goal: nums(goal) } : {}) }), nums(motorSetNames(t)), num],
    ret: rec(Object.fromEntries(MOTOR_GIVES.map(k => [k, k === 'torque' || k === 'watts' ? num : opt(num)]))) };
}
// By what they're made of: { P, key, set: where its settings go, at: where each input goes, out: where each result is }, or { error }
const MOTOR_CODE = new Map(), MOTOR_OF_TYPE = new WeakMap();
function motorModel(T) {
  let m = MOTOR_OF_TYPE.get(T); if (m) return m;   // (an installed type doesn't change)
  const key = JSON.stringify([T.model, motorGoals(T), motorSetNames(T)]);
  m = MOTOR_CODE.get(key);
  if (!m) {
    try {
      const P = rnCompileAll({ model: String(T.model) }, { model: motorModelSig(T) }, {}), e = Object.entries(P.errors)[0];
      if (e) { const w = P.where[e[0]] || {}; m = { error: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || e[1]) }; }
      else {
        rnVerify(P); P.rand = () => randn();
        const f = P.fns.model, p = f.args[1], put = Object.fromEntries(rnFields(p.t).map(([k, , o]) => [k, p.addr + o]));
        m = { P, key, names: motorSetNames(T), goals: motorGoals(T).length, set: f.args[2].addr, dt: f.args[3].addr, at: put, out: rnFields(f.ret.t).map(([k, ft, o]) => [k, f.ret.addr + o, ft.k === 'opt']) };
      }
    } catch (e) { m = { error: e.message }; }
    if (MOTOR_CODE.size > 64) MOTOR_CODE.clear();
    MOTOR_CODE.set(key, m);
  }
  MOTOR_OF_TYPE.set(T, m); return m;
}

/* ── a definition's problems (types.js typeErrors) ── */
// What a joint is besides its motor (joints.js): a setting of its motor's can't have these names, as both are kept in the part
const JOINT_OWN = ['id', 'type', 'name', 'pos', 'mode', 'manual', 'mtype', 'parent', 'parentPoint', 'selfPoint', 'mass', 'known', 'on', 'hingeAz', 'hingeEl', 'stop', 'failMode', 'failT', 'failK', 'failHeat'];
function motorTypeErrors(t) {
  const e = [], P = t.params || {}, name = v => typeof v === 'string' && v.replace(/^-/, '') in P, val = v => Number.isFinite(v) || name(v);
  if (!['prop', 'joint'].includes(t.drives)) e.push('drives: prop (a propeller) or joint');
  if (!MOTOR_SIGNALS[t.signal]) e.push('signal: one of ' + Object.keys(MOTOR_SIGNALS).join(', '));
  const L = Array.isArray(t.command) ? t.command : [t.command];
  if (!L.length || L.some(x => !x || typeof x !== 'object')) e.push('command: { unit, lo, hi }, or a list of them its setting by picks from');
  else L.forEach((x, i) => {
    const at = 'command' + (L.length > 1 ? '[' + i + ']' : '');
    if (MOTOR_UNITS[t.signal] && !MOTOR_UNITS[t.signal].includes(x.unit)) e.push(at + '.unit: ' + MOTOR_UNITS[t.signal].join(', '));
    for (const k of ['lo', 'hi', 'zero']) if (x[k] != null && !val(x[k])) e.push(at + '.' + k + ': a number, or the name of one of its settings');
    if (t.drives === 'joint' && !['range', 'free'].includes(x.turns)) e.push(at + '.turns: range (between two ends) or free');
  });
  if (Array.isArray(t.command) && t.command.length > 1 && !('by' in P)) e.push('params.by: which of its commands it takes (0: the first)');
  if (t.stops != null && !(Array.isArray(t.stops) && t.stops.length && t.stops.every(s => MOTOR_STOPS[s]))) e.push('stops: of ' + Object.keys(MOTOR_STOPS).join(', '));
  for (const [k, s] of Object.entries(t.states || {})) if (!/^[1-9]\d?$/.test(k) || !s || typeof s.text !== 'string' || typeof s.word !== 'string') e.push('states.' + k + ': a number above 0, with a word and a text');
  if (motorGoals(t).some(k => !OUT_NAME.test(k)) || t.goal != null && !Array.isArray(t.goal)) e.push('goal: the names of the numbers its chip keeps for the model');
  for (const k of Object.keys(t.feedback || {})) if (!OUT_NAME.test(k)) e.push('feedback.' + k + ': a plain name');
  if (t.drives === 'joint') for (const k of Object.keys(P)) if (JOINT_OWN.includes(k)) e.push('params.' + k + ': a joint has a ' + k + ' of its own, name it another way');
  if (t.encoder != null && !(t.drives === 'joint' && !MOTOR_BUSES.includes(t.signal) && name(t.encoder))) e.push('encoder: the name of the setting with its counts a turn (a joint\'s, not on a bus)');
  if (t.supply != null && !(t.supply >= 3 && t.supply <= 60)) e.push('supply: the volts its own regulator gives it (left out: the pack\'s)');
  if (typeof t.model !== 'string' || t.model.length > 20000 || !/\bfunction\s+model\s*\(/.test(t.model)) e.push('model: rn code, function model(st, p, params, dt), up to 20000 characters');
  else if (typeof rnCompileAll === 'function' && !e.length) { const m = motorModel(t); if (m.error) e.push('model: ' + m.error); }
  if (typeof motorDriverErrors === 'function') e.push(...motorDriverErrors(t));   // (a bus motor's driver and chip: motor-drivers.js)
  return e;
}

/* ── a part's settings ── */
// What a propeller's motor is, from its thrust, its prop and its own figures (flight-physics.js): what its type leaves open
const PROP_MOTOR_SETS = { kv: mp => 9.549296585513721 / mp.Ke, resistance: mp => mp.R, currentLimit: mp => mp.iMax, friction: mp => mp.friction, brushDrop: mp => mp.brushDrop,
  escEfficiency: mp => mp.escEfficiency, idleW: mp => mp.idleW, inertia: mp => mp.J, maxRpm: mp => mp.maxRpm, heatCapacity: mp => mp.thermal.C, cooling: mp => mp.thermal.G };
// Others a type may leave open (null): from the wiring, the pack, or the rest of the design
const MOTOR_ESTIMATES = {
  min: c => motorBus(c).escMin, max: c => motorBus(c).escMax,
  maxDuty: c => (motorWire(c).maxDuty ?? 100) / 100,
  cutoff: c => { const b = battCfg(); return (b.escCut ?? 2.8) * Math.max(1, b.cells - hb.cellsLost); },   // (as many cells as it finds)
  governed: c => isCollective(c) ? GOV * flightMotor(c).Om : 0, rotorTorque: c => isCollective(c) ? collectiveTorque(c) : 0,
  center: c => motorWire(c).center ?? 1500, usPerRad: c => motorWire(c).usPerRad ?? 636.6,
  inertia: c => 0.0005 * Math.max(0.1, motorSetting(c, 'torque')),   // (a gearbox's, bigger for a stronger one)
  heatCapacity: c => 500 * Math.max(0.002, c.mass || 0), cooling: c => 0.5 * Math.max(0.002, c.mass || 0) ** (2 / 3),   // (by its weight, as a propeller motor's: flight-physics.js)
};
const motorWire = c => computers().wiring?.parts?.[c.id] || {};
function motorBus(c) { const C = computers(), b = wiredTo(c) || boardOf('core'); return b ? hardwareBus(C, b) : { escMin: 1000, escMax: 2000, escHz: 400, escStop: 0 }; }
// One of a part's settings, a number: its own, its type's, or LiftLab's estimate
function motorSetting(c, k, T = motorTypeOf(c)) {
  if (c.type === 'motor' && PROP_MOTOR_SETS[k]) return PROP_MOTOR_SETS[k](flightMotor(c));
  const v = (c.type === 'motor' ? c.motorPhysics?.[k] : c[k] ?? c.servoPhysics?.[k]) ?? T.params[k] ?? (MOTOR_ESTIMATES[k] ? MOTOR_ESTIMATES[k](c) : 0);
  return +v || 0;
}
// All of them, in its model's order. A propeller motor's are worked out again only when its figures, the wiring or its pack change.
function motorSettings(c, st, T, names) {
  if (c.type !== 'motor') { const a = st.set || (st.set = []); for (let i = 0; i < names.length; i++) a[i] = motorSetting(c, names[i], T); return a; }
  const K = st.setKey || (st.setKey = {}), mp = flightMotor(c), C = computers(), cells = hb.cellsLost, cut = cfg.battery && cfg.battery.escCut;
  if (K.mp !== mp || K.C !== C || K.T !== T || K.cells !== cells || K.cut !== cut) { Object.assign(K, { mp, C, T, cells, cut }); st.set = names.map(k => motorSetting(c, k, T)); }
  return st.set;
}

/* ── what it is told ── */
// The command a part takes, as its type and its settings say: { unit, lo, hi, zero, turns, label }
function motorCommand(c, T = motorTypeOf(c)) {
  const L = T.command, x = Array.isArray(L) ? L[clamp(motorSetting(c, 'by', T) | 0, 0, L.length - 1)] : L;
  const get = (v, d) => v == null ? d : typeof v === 'number' ? v : v[0] === '-' ? -motorSetting(c, v.slice(1), T) : motorSetting(c, v, T);
  const span = x.unit === 'rad' ? (x.turns === 'free' ? 4 * Math.PI : motorSetting(c, 'range', T) * D2R) : x.unit === 'rad/s' ? motorSetting(c, 'rate', T) * D2R : x.unit === 'N·m' ? motorSetting(c, 'torque', T) : 1;
  return { ...x, lo: get(x.lo, -span), hi: get(x.hi, span), zero: get(x.zero, c.type === 'motor' ? get(x.lo, 0) : 0) };
}
// How a joint's motor turns: 'range' (between two ends) or 'free'
const motorTurns = (c, T = motorTypeOf(c)) => (Array.isArray(T.command) ? T.command[clamp(motorSetting(c, 'by', T) | 0, 0, T.command.length - 1)] : T.command).turns;
// How far a joint turns either side of 0° [°]: its range; a whole circle's half for one that turns on and on. And how far its
// motor could, at most.
const jointSpan = (c, T = motorTypeOf(c)) => motorTurns(c, T) === 'range' ? motorSetting(c, 'range', T) : 180;
const jointSpanMost = (c, T = motorTypeOf(c)) => ((T.fields || []).find(f => f.path && f.path[0] === 'range') || {}).max ?? 90;
// A joint's command as people set and read it: an angle in degrees, a speed in rpm, the share of its power in %, a torque.
// What its wire carries for v of that: zero + per · v. { unit, lo, hi, step, zero, per }
function motorFace(c, T = motorTypeOf(c)) {
  const x = motorCommand(c, T), r = x.turns === 'range' ? motorSetting(c, 'range', T) : 0;
  const [unit, per] = r ? ['°', x.unit === 'µs' ? motorSetting(c, 'usPerRad', T) * D2R : D2R]
    : x.unit === 'µs' ? ['%', (motorSetting(c, x.span, T) || 500) / 100] : x.unit === 'duty' ? ['%', 0.01] : x.unit === 'rad' ? ['°', D2R] : x.unit === 'rad/s' ? ['rpm', Math.PI / 30] : [x.unit, 1];
  const lo = r ? -r : x.unit === 'µs' ? -100 : (x.lo - x.zero) / per, hi = r || (x.unit === 'µs' ? 100 : (x.hi - x.zero) / per), most = Math.max(-lo, hi);
  return { unit, lo, hi, step: most < 1 ? 0.01 : most < 10 ? 0.1 : 1, zero: x.zero, per };
}
// What a joint's motor does when its program stops, or the board does: goes to its zero (its middle, or standing still),
// holds the last angle it was sent, or lets go. Its type's choices (stops), the first unless it says; only an angle can be held.
const motorStops = (c, T = motorTypeOf(c)) => { const L = (T.stops || ['zero']).filter(s => s !== 'hold' || motorTurns(c, T) === 'range'); return L.length ? L : ['off']; };
const motorStop = (c, T = motorTypeOf(c)) => { const L = motorStops(c, T); return L.includes(c.stop) ? c.stop : L[0]; };

/* ── one step ── */
// What a part's motor does now: its model with this on its wire, its shaft here, at these volts. Kept in st.out, over and
// over the same record. A model that fails does nothing, and st.why says how it failed.
function motorRun(c, st, T, cmd, angle, speed, volts, temp, dt) {
  const m = motorModel(T), out = st.out || (st.out = { ...MOTOR_NONE });
  if (m.error) return motorFails(c, st, m.error);
  if (st.modelKey !== m.key) { st.modelKey = m.key; st.arena = rnArena(m.P); st.goalAt = null; }   // (another model: fresh memory)
  const A = st.arena, at = m.at, set = motorSettings(c, st, T, m.names);
  A[at.t] = S.t; A[at.on] = cmd === cmd ? 1 : 0; A[at.cmd] = cmd === cmd ? cmd : 0; A[at.angle] = angle; A[at.speed] = speed; A[at.volts] = volts; A[at.temp] = temp; A[m.dt] = dt;
  if (m.goals) for (let i = 0; i < m.goals; i++) A[at.goal + i] = st.goal ? st.goal[i] || 0 : 0;
  for (let i = 0; i < set.length; i++) A[m.set + i] = set[i];
  try { rnRun(m.P, A, 'model'); } catch (e) { st.arena = rnArena(m.P); return motorFails(c, st, e.message); }   // (a trap: it starts again)
  let sum = 0;
  for (const [k, a, opt] of m.out) { const v = opt ? A[a] ? A[a + 1] : 0 : A[a]; out[k] = v; sum += v; }
  if (!Number.isFinite(sum)) { st.arena = rnArena(m.P); return motorFails(c, st, 'it gave ' + MOTOR_GIVES.filter(k => !Number.isFinite(out[k])).join(', ') + ' that is no number'); }
  if (st.why) st.why = '';
  return out;
}
function motorFails(c, st, why) {
  if (st.why !== why) { st.why = why; globalThis.liftlabConsole?.write('error', 'Motor model', c.name + ': ' + why); }
  return Object.assign(st.out, MOTOR_NONE);
}
// The command it gets now: what was sent, after its delay (lag); NaN: nothing drives it
function motorCmd(c, st, sent, lag) {
  if (!(lag > 0)) return sent ?? NaN;
  const q = st.dq || (st.dq = []); q.push([S.t, sent]);
  while (q.length > 1 && q[1][0] <= S.t - lag + 1e-9) q.shift();
  return q[0][1] ?? NaN;
}

/* ── what it says of itself ── */
// A part's state in words, its type's (states): { word, text, tone }, or null
function motorSays(c) {
  const st = (c.type === 'motor' ? act : jst).get(c.id), T = motorTypeOf(c), s = st && st.out && (T.states || {})[st.out.state]; if (!s) return null;
  const n = k => +motorSetting(c, k, T).toFixed(2);
  return { word: s.word, text: s.text.replace(/\{(\w+)\}/g, (m, k) => k in T.params ? String(n(k)) : m), tone: s.tone || 'warn' };
}
// Those that waited or stopped themselves this step: one line for all of them that say the same
function motorNews(list) {
  const by = new Map();
  for (const c of list) { const s = motorSays(c); if (s && s.tone === 'bad') by.set(s.text, [...(by.get(s.text) || []), c.name]); }
  for (const [text, names] of by) healthEvent(names.join(', ') + ': ' + text, 'bad');
}
// The propeller motors sent a throttle that don't start yet, and why ('' when none)
function motorsWait(parts) {
  const by = new Map();
  for (const c of parts) { const s = motorSays(c); if (s && s.tone === 'warn') by.set(s.text, [...(by.get(s.text) || []), c.name || 'M' + c.id]); }
  return [...by].map(([text, names]) => names.join(', ') + ': ' + text).join('. ');
}
if (typeof module !== 'undefined') module.exports = { MOTOR_SIGNALS, MOTOR_GIVES, motorModelSig, motorModel, motorTypeErrors };
