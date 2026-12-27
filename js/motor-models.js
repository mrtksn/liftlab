'use strict';
// Motors in code (docs/types.md, "Motors"). A motor type says what it turns (a propeller, or a joint), what its wire
// carries, and how it behaves: rn code, the flight programs' language, that the simulator runs every physics step.
//   function model(st, p, params, dt) { … return { torque, watts, … }; }
// st: its memory; params: its settings (numbers; a switch is 0 or 1); dt: s; p: what it has now:
//   cmd, on       what its wire carries: the pulse [µs], the duty (−1…1 on a bridge); on: 0 while it is let go (cmd 0)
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
// A bridge's inputs (its chip's, in its type's drivers): what they're called, which of the ESP32's drives runs them
// (runner/fc/esp32/main/hw.h HW_DRIVE_…), and how many of them take PWM
const BRIDGE_INPUTS = { 'in-in': { kind: 1, lines: ['IN1', 'IN2'], pwm: 2 }, 'pwm-dir': { kind: 2, lines: ['PWM', 'DIR'], pwm: 1 }, 'pwm-in-in': { kind: 3, lines: ['PWM', 'IN1', 'IN2'], pwm: 1 },
  pwm: { kind: 2, lines: ['PWM'], pwm: 1 } };   // (one way: a MOSFET)
const BRIDGE_PLAIN = { label: 'H-bridge', inputs: 'in-in' };   // (a type on a bridge that names no chips)
const MOTOR_GIVES = ['torque', 'watts', 'amps', 'heat', 'damp', 'friction', 'drive', 'pitch', 'state'];
const MOTOR_NONE = Object.freeze(Object.fromEntries(MOTOR_GIVES.map(k => [k, 0])));
const motorSetNames = t => Object.keys(t.params || {}).filter(k => t.params[k] === null || typeof t.params[k] === 'number' || typeof t.params[k] === 'boolean');
// Those a piece of its code reads: only they are worked out for it, each time it runs
const setNamesIn = (code, t) => { const used = new Set(String(code).replace(/\/\*[\s\S]*?\*\/|\/\/[^\n]*/g, ' ').match(/[A-Za-z_]\w*/g)); return motorSetNames(t).filter(k => used.has(k)); };
const motorModelNames = t => setNamesIn(t.model, t);
const motorGoals = t => Array.isArray(t.goal) ? t.goal : [];

/* ── its model, compiled ── */
function motorModelSig(t) {
  const { num, rec, opt, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num]))), goal = motorGoals(t);
  return { names: ['st', 'p', 'params', 'dt'],
    args: [state(), rec({ t: num, cmd: num, on: num, angle: num, speed: num, volts: num, temp: num, ...(goal.length ? { goal: nums(goal) } : {}) }), nums(motorModelNames(t)), num],
    ret: rec(Object.fromEntries(MOTOR_GIVES.map(k => [k, k === 'torque' || k === 'watts' ? num : opt(num)]))) };
}
// A type's model, a motor's or a power source's: { P, key, names: its settings', set: where they go, at: where each input
// goes, dt, out: where each result is }, or { error }. Kept in `code` by what it's made of (key(): asked only for a type that is new
// here, as this runs at every step). fn: its function, when it isn't the type's model (a motor's vibration: structure.js).
function modelOf(code, T, key, sig, names, fn = 'model') {
  let m = code.of.get(T); if (m) return m;   // (an installed type doesn't change)
  key = key(); m = code.made.get(key);
  if (!m) {
    try {
      const G = sig(), P = rnCompileAll({ [fn]: String(T[fn]) }, { [fn]: G }, {}), e = Object.entries(P.errors)[0];
      if (e) { const w = P.where[e[0]] || {}; m = { error: (w.line ? 'line ' + w.line + ': ' : '') + (w.reason || e[1]) }; }
      else {
        rnVerify(P); P.rand = () => randn();
        const f = P.fns[fn], arg = n => f.args[G.names.indexOf(n)], p = arg('p'), put = Object.fromEntries(rnFields(p.t).map(([k, , o]) => [k, p.addr + o]));
        m = { P, key, fn, names: names(T), set: arg('params').addr, dt: (arg('dt') || {}).addr, at: put, out: rnFields(f.ret.t).map(([k, ft, o]) => [k, f.ret.addr + o, ft.k === 'opt']) };
      }
    } catch (e) { m = { error: e.message }; }
    if (code.made.size > 64) code.made.clear();
    code.made.set(key, m);
  }
  code.of.set(T, m); return m;
}
// Runs it once on st.arena, its results into out by name (one it left out: 0). Returns '', or how it failed: its memory
// starts again then.
function modelRun(m, st, out) {
  const A = st.arena;
  try { rnRun(m.P, A, m.fn); } catch (e) { st.arena = rnArena(m.P); return e.message; }
  let sum = 0;
  for (const [k, a, opt] of m.out) { const v = opt ? A[a] ? A[a + 1] : 0 : A[a]; out[k] = v; sum += v; }
  if (Number.isFinite(sum)) return '';
  st.arena = rnArena(m.P); return 'it gave ' + m.out.map(o => o[0]).filter(k => !Number.isFinite(out[k])).join(', ') + ' that is no number';
}
// Its memory, kept in st: fresh with another model
function deviceArena(st, m) { if (st.modelKey !== m.key) { st.modelKey = m.key; st.arena = rnArena(m.P); } return st.arena; }
// How a run went (why; '': well): its results, or null
function deviceSays(st, what, name, why) { if (why) { deviceFails(st, 'why', what, name, why); return null; } st.why = ''; return st.out; }

/* ── the sensors built into a motor or a pack (sensors) ── */
// { id: { label, rate: times a second, gives: [names], model } }. A part is fitted with one by a setting of that name.
//   function model(st, p, params, dt) { … return { <what it gives> }; }
// p: t; temp, how hot the part is [°C]; a motor's speed [rad/s] and amps too. params: the part's settings. LiftLab's own are
// written the same way (defaults/types/motors/, power/); health.js runs those a part has, as often as each reads.
const SENSE_CODE = { made: new Map(), of: new WeakMap() }, senseTakes = T => ['t', 'temp', ...(T.drives ? ['speed', 'amps'] : [])];
function senseModel(T, s) {
  const { num, rec, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num])));
  return modelOf(SENSE_CODE, s, () => JSON.stringify([s.model, s.gives, senseTakes(T), motorSetNames(T)]), () => ({ names: ['st', 'p', 'params', 'dt'], args: [state(), nums(senseTakes(T)), nums(motorSetNames(T)), num], ret: nums(s.gives) }), () => motorSetNames(T));
}
function senseErrors(t) {
  if (t.sensors == null) return [];
  if (typeof t.sensors !== 'object' || Array.isArray(t.sensors) || !(t.drives === 'prop' || t.kind === 'battery')) return ['sensors: { id: { label, rate, gives, model } }, those a propeller\'s motor or a pack may have in it'];
  return Object.entries(t.sensors).flatMap(([id, s]) => {
    const at = 'sensors.' + id + '.'; if (!OUT_NAME.test(id) || !s || typeof s !== 'object') return ['sensors.' + id + ': a plain name, with { label, rate, gives, model }'];
    const e = [(typeof s.label !== 'string' || !s.label.trim()) && at + 'label', !(s.rate >= 0.1 && s.rate <= 1000) && at + 'rate: 0.1 to 1000 times a second',
      (!Array.isArray(s.gives) || !s.gives.length || s.gives.some(k => !OUT_NAME.test(k))) && at + 'gives: the names of what it says', (typeof s.model !== 'string' || s.model.length > 20000) && at + 'model: rn code, function model(st, p, params, dt)'].filter(Boolean);
    if (e.length || typeof rnCompileAll !== 'function') return e;
    const m = senseModel(t, { ...s }); return m.error ? [at + 'model: ' + m.error] : [];
  });
}
// What one says now, into st.out, or null if its model failed. now: { temp, speed, amps }; of: its part, set(of, k, T): a setting
function senseRun(st, T, s, name, now, of, set, dt) {
  const m = senseModel(T, s), out = st.out || (st.out = {}); if (m.error) return deviceSays(st, 'Built-in sensor', name, m.error);
  const A = deviceArena(st, m); A[m.at.t] = S.t; A[m.dt] = dt;
  for (const k in now) if (m.at[k] != null) A[m.at[k]] = now[k];
  for (let i = 0; i < m.names.length; i++) A[m.set + i] = set(of, m.names[i], T);
  m.P.rand = hrandn; return deviceSays(st, 'Built-in sensor', name, modelRun(m, st, out));
}

const MOTOR_CODE = { made: new Map(), of: new WeakMap() };
const motorModel = T => modelOf(MOTOR_CODE, T, () => JSON.stringify([T.model, motorGoals(T), motorSetNames(T)]), () => motorModelSig(T), motorModelNames);

/* ── a definition's problems (types.js typeErrors) ── */
// What a joint is besides its motor (joints.js): a setting of its motor's can't have these names, as both are kept in the part
const JOINT_OWN = ['id', 'type', 'name', 'pos', 'mode', 'manual', 'mtype', 'parent', 'parentPoint', 'selfPoint', 'mass', 'known', 'on', 'hingeAz', 'hingeEl', 'stop', 'body', 'cog', 'points', 'failMode', 'failT', 'failK', 'failHeat'];
function motorTypeErrors(t) {
  const e = [], P = t.params || {}, name = v => typeof v === 'string' && v.replace(/^-/, '') in P, val = v => Number.isFinite(v) || name(v);
  if (!['prop', 'joint'].includes(t.drives)) e.push('drives: prop (a propeller) or joint');
  if (!MOTOR_SIGNALS[t.signal]) e.push('signal: one of ' + Object.keys(MOTOR_SIGNALS).join(', '));
  else if (t.drives === 'prop' && !['pulse', 'pwm'].includes(t.signal)) e.push('signal: a propeller\'s motor takes pulse or pwm');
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
  e.push(...typeStateErrors(t), ...senseErrors(t));
  if (motorGoals(t).some(k => !OUT_NAME.test(k)) || t.goal != null && !Array.isArray(t.goal)) e.push('goal: the names of the numbers its chip keeps for the model');
  for (const k of Object.keys(t.feedback || {})) if (!OUT_NAME.test(k)) e.push('feedback.' + k + ': a plain name');
  if (t.drives === 'joint') for (const k of Object.keys(P)) if (JOINT_OWN.includes(k)) e.push('params.' + k + ': a joint has a ' + k + ' of its own, name it another way');
  if (t.encoder != null && !(t.drives === 'joint' && !MOTOR_BUSES.includes(t.signal) && name(t.encoder))) e.push('encoder: the name of the setting with its counts a turn (a joint\'s, not on a bus)');
  if (t.drivers != null) e.push(...bridgeErrors(t));
  if (t.amps != null && !(t.drives === 'joint' && name(t.amps))) e.push('amps: the name of the setting with the most current it takes (a joint\'s)');
  if (t.presets != null) e.push(...typePresetErrors(t));
  if (typeof shakeErrors === 'function') e.push(...shakeErrors(t));   // (what it shakes the frame with: structure.js)
  if (t.drives === 'joint' && t.body && Object.keys(t.body).length) e.push(...motorBodyErrors(t.body));
  if (t.supply != null && !(t.supply >= 3 && t.supply <= 60)) e.push('supply: the volts its own regulator gives it (left out: the pack\'s)');
  if (typeof t.model !== 'string' || t.model.length > 20000 || !/\bfunction\s+model\s*\(/.test(t.model)) e.push('model: rn code, function model(st, p, params, dt), up to 20000 characters');
  else if (typeof rnCompileAll === 'function' && !e.length) { const m = motorModel(t); if (m.error) e.push('model: ' + m.error); }
  if (typeof motorDriverErrors === 'function') e.push(...motorDriverErrors(t));   // (a bus motor's driver and chip: motor-drivers.js)
  return e;
}

// A joint's motor's case (body): how big it is, where its shaft is, whether it's round (joints.js jointCase)
const motorBodyErrors = b => [!(Array.isArray(b.size) && b.size.length === 3 && b.size.every(v => v >= 0.001 && v <= 1)) && 'body.size: three sizes, 1 mm to 1 m: along what it carries, across, along its shaft',
  b.shaft != null && !(Math.abs(b.shaft) <= 1) && 'body.shaft: how far its shaft is from its middle [m]', b.round != null && typeof b.round !== 'boolean' && 'body.round: true or false'].filter(Boolean);
// The models a type comes in (presets): { label, choices: { id: { label, values } } }
function typePresetErrors(t) {
  const D = t.presets.choices; if (!D || typeof D !== 'object' || !Object.keys(D).length) return ['presets: { label, choices: { id: { label, values } } }'];
  return Object.entries(D).flatMap(([id, p]) => !p || typeof p.label !== 'string' || !p.label.trim() ? ['presets.' + id + '.label'] : p.body != null && motorBodyErrors(p.body).length ? motorBodyErrors(p.body).map(m => 'presets.' + id + '.' + m) :
    Object.entries(p.values || {}).filter(([k, v]) => !(k === 'mass' || k in (t.params || {})) || !Number.isFinite(v)).map(([k]) => 'presets.' + id + '.values.' + k + ': a number for one of its settings, or its mass'));
}
// What its model's states say (states)
const typeStateErrors = t => Object.entries(t.states || {}).filter(([k, s]) => !/^[1-9]\d?$/.test(k) || !s || typeof s.text !== 'string' || typeof s.word !== 'string').map(([k]) => 'states.' + k + ': a number above 0, with a word and a text');
// Its driver chips' (drivers)
function bridgeErrors(t) {
  const e = [], P = t.params || {}, D = t.drivers; if (t.signal !== 'bridge') return ['drivers: only a motor on a bridge has a choice of them (signal: bridge)'];
  if (typeof D !== 'object' || Array.isArray(D) || !Object.keys(D).length) return ['drivers: { id: { label, inputs } }, at least one'];
  for (const [id, d] of Object.entries(D)) {
    const at = 'drivers.' + id; if (!TYPE_ID.test(id)) e.push(at + ': lowercase letters, digits and -');
    if (!d || typeof d.label !== 'string' || !d.label.trim() || d.short != null && typeof d.short !== 'string') { e.push(at + '.label'); continue; }
    if (!Object.hasOwn(BRIDGE_INPUTS, d.inputs)) e.push(at + '.inputs: one of ' + Object.keys(BRIDGE_INPUTS).join(', '));
    for (const k of ['values', 'only']) for (const [p, v] of Object.entries(d[k] || {})) if (!(p in P) || !(Number.isFinite(v) || typeof v === 'boolean')) e.push(at + '.' + k + '.' + p + ': a number, true or false for one of its settings');
    if (d.letsGo != null && typeof d.letsGo !== 'boolean') e.push(at + '.letsGo: false, if all its inputs low brake the motor');
    if (d.amps != null && !(d.amps > 0)) e.push(at + '.amps: what it carries');
    if (d.supply != null && !(Array.isArray(d.supply) && d.supply.length === 2 && d.supply[0] >= 0 && d.supply[0] < d.supply[1])) e.push(at + '.supply: the lowest and the highest volts it takes');
    if (d.pwmHz != null && !(d.pwmHz >= 1000)) e.push(at + '.pwmHz: how fast it switches at most, 1000 Hz or more');
  }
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
  imbalance: c => 2000 * propR(c) ** 3, propHeight: c => 350 * propR(c),   // (g·mm and mm, by the prop's size: docs/simulation-physics.md, "Vibration")
  governed: c => isCollective(c) ? GOV * flightMotor(c).Om : 0, rotorTorque: c => isCollective(c) ? collectiveTorque(c) : 0,
  center: c => motorWire(c).center ?? 1500, usPerRad: c => motorWire(c).usPerRad ?? 636.6,
  inertia: c => 0.0005 * Math.max(0.1, motorSetting(c, 'torque')),   // (a gearbox's, bigger for a stronger one)
  heatCapacity: c => 500 * Math.max(0.002, c.mass || 0), cooling: c => 0.5 * Math.max(0.002, c.mass || 0) ** (2 / 3),   // (by its weight, as a propeller motor's: flight-physics.js)
};
// (C: the design's computers and their wiring, another than the open one's while an edit of it is looked at)
const motorWire = (c, C = computers()) => C.wiring?.parts?.[c.id] || {};
function motorBus(c) { const C = computers(), b = wiredTo(c) || boardOf('core'); return b ? hardwareBus(C, b) : { escMin: 1000, escMax: 2000, escHz: 400, escStop: 0 }; }
// The chip a part's bridge is (its type's drivers): the one its wiring says, or the first. null: it isn't on one
const motorChipId = (c, T = motorTypeOf(c), C) => { const D = T.drivers; if (!D) return null; const w = motorWire(c, C).driver; return Object.hasOwn(D, w) ? w : Object.keys(D)[0]; };
const motorChip = (c, T = motorTypeOf(c), C) => T.signal !== 'bridge' ? null : T.drivers ? T.drivers[motorChipId(c, T, C)] : BRIDGE_PLAIN;
// One of a part's settings, a number: what its bridge leaves no choice of, its own, its bridge's, its type's, or LiftLab's estimate
const motorSetting = (c, k, T = motorTypeOf(c), C) => motorSetOf(c, k, T, motorChip(c, T, C));
function motorSetOf(c, k, T, chip) {
  if (c.type === 'motor' && PROP_MOTOR_SETS[k]) return PROP_MOTOR_SETS[k](flightMotor(c));
  const v = chip?.only?.[k] ?? (c.type === 'motor' ? c.motorPhysics?.[k] : c[k] ?? c.servoPhysics?.[k]) ?? chip?.values?.[k] ?? T.params[k] ?? (MOTOR_ESTIMATES[k] ? MOTOR_ESTIMATES[k](c) : 0);
  return +v || 0;
}
// All of them, in its model's order. A propeller motor's are worked out again only when its figures, the wiring or its pack change.
function motorSettings(c, st, T, names) {
  if (c.type !== 'motor') { const a = st.set || (st.set = []), chip = motorChip(c, T); for (let i = 0; i < names.length; i++) a[i] = motorSetOf(c, names[i], T, chip); return a; }
  const K = st.setKey || (st.setKey = {}), mp = flightMotor(c), C = computers(), cells = hb.cellsLost, cut = cfg.battery && cfg.battery.escCut;
  if (K.mp !== mp || K.C !== C || K.T !== T || K.cells !== cells || K.cut !== cut) { Object.assign(K, { mp, C, T, cells, cut }); st.set = names.map(k => motorSetting(c, k, T)); }
  return st.set;
}

/* ── what it is told ── */
// The command a part takes, as its type and its settings say: { unit, lo, hi, zero, turns, label }
function motorCommand(c, T = motorTypeOf(c), C) {
  const chip = motorChip(c, T, C), set = k => motorSetOf(c, k, T, chip), L = T.command, x = Array.isArray(L) ? L[clamp(set('by') | 0, 0, L.length - 1)] : L;
  const get = (v, d) => v == null ? d : typeof v === 'number' ? v : v[0] === '-' ? -set(v.slice(1)) : set(v);
  const span = x.unit === 'rad' ? (x.turns === 'free' ? 4 * Math.PI : set('range') * D2R) : x.unit === 'rad/s' ? set('rate') * D2R : x.unit === 'N·m' ? set('torque') : 1;
  const lo = get(x.lo, -span);
  return { ...x, lo: chip && chip.inputs === 'pwm' ? Math.max(0, lo) : lo, hi: get(x.hi, span), zero: get(x.zero, c.type === 'motor' ? get(x.lo, 0) : 0) };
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
// holds the last angle it was sent, or lets go. Its type's choices (stops), the first unless it says; only an angle can be held,
// and some bridges can't let go: with all their inputs low they brake.
const motorLetsGo = (c, T = motorTypeOf(c), C) => motorChip(c, T, C)?.letsGo !== false;
const motorStops = (c, T = motorTypeOf(c), C) => { const L = (T.stops || ['zero']).filter(s => s === 'hold' ? motorTurns(c, T) === 'range' : s !== 'off' || motorLetsGo(c, T, C)); return L.length ? L : ['zero']; };
const motorStop = (c, T = motorTypeOf(c), C) => { const L = motorStops(c, T, C); return L.includes(c.stop) ? c.stop : L[0]; };

/* ── choosing one ── */
// The types a part can have: a propeller's motor, or a joint's: [[id, label]…]
const motorChoices = c => Object.entries(TYPES.motors).filter(([, T]) => T.drives === (c.type === 'motor' ? 'prop' : 'joint')).map(([id, T]) => [id, T.label]);
// Which of its type's models a part is (presets): the one whose values it has (get(k); it may weigh something else), or 'custom'
const typePresetOf = (T, get) => (Object.entries(T.presets?.choices || {}).find(([, p]) => Object.entries(p.values).every(([k, v]) => k === 'mass' || Math.abs(get(k) - v) <= 1e-6 * Math.abs(v))) || ['custom'])[0];
const motorPresetOf = (c, T = motorTypeOf(c)) => typePresetOf(T, k => motorSetting(c, k, T));
// It (or a latch) gets one of them: its values, what it weighs, how big it is
function motorPreset(c, id, T = motorTypeOf(c)) {
  const p = T.presets?.choices[id], { mass, ...values } = p?.values || {}; if (!p) return;
  if (mass > 0) c.mass = mass; if (p.body) c.body = { ...p.body }; else delete c.body;
  for (const [k, v] of Object.entries(values)) motorSet(c, k, v);
}
const motorSet = (c, k, v) => { if (c.type === 'motor') (c.motorPhysics ||= {})[k] = v; else c[k] = v; };
// The number a motor gets on its bus: its type's, or else the lowest no other motor on such a bus has
function motorFreeId(c, T, comps) {
  const f = (T.fields || []).find(f => f.path && f.path[0] === 'busId') || {}, first = T.params.busId, has = new Set(comps.filter(x => x !== c && x.type === 'joint' && motorTypeOf(x).signal === T.signal).map(x => motorSetting(x, 'busId')));
  if (has.has(first)) for (let i = Math.max(1, f.min ?? 1); i <= (f.max ?? 127); i++) if (!has.has(i)) return i;
  return first;
}
// A part gets a motor of type id. What it was set to for the one before goes, its wires too (parts: the design's wiring's):
// the new one starts as its type comes. A propeller's motor on LiftLab's own types is told apart by its wiring alone.
function motorUse(c, id, parts, comps) {
  const T = motorType(id), was = motorTypeOf(c), w = { ...parts[c.id] }; if (!T) return;
  parts[c.id] = w;
  if (c.type === 'motor') {
    for (const k of Object.keys(was.params)) if (c.motorPhysics && !(k in PROP_MOTOR_SETS)) delete c.motorPhysics[k];
    if (typeSource('motors', id) === 'builtin') delete c.mtype; else { c.mtype = id; delete c.motorPhysics; c.mass = T.mass; }   // (one of yours is a motor of its own figures)
    w.driver = T.signal === 'pwm' ? 'brushed' : 'pwm'; return;
  }
  for (const k of Object.keys(was.params)) if (!JOINT_OWN.includes(k)) delete c[k];
  for (const k of ['servoPhysics', 'stop', 'body']) delete c[k];
  for (const k of ['driver', 'pin', 'pinB', 'pinC', 'encA', 'encB', 'center', 'usPerRad']) delete w[k];
  Object.assign(c, { mtype: id, mass: T.mass, manual: 0 });
  if ('busId' in T.params) { const n = motorFreeId(c, T, comps); if (n !== T.params.busId) c.busId = n; }
}

/* ── one step ── */
// What a part's motor does now: its model with this on its wire, its shaft here, at these volts. Kept in st.out, over and
// over the same record. A model that fails does nothing, and st.why says how it failed.
function motorRun(c, st, T, cmd, angle, speed, volts, temp, dt) {
  const m = motorModel(T), out = st.out || (st.out = { ...MOTOR_NONE });
  if (m.error) return motorFails(c, st, m.error);
  if (st.modelKey !== m.key) { st.modelKey = m.key; st.arena = rnArena(m.P); st.goalAt = null; }   // (another model: fresh memory)
  const A = st.arena, at = m.at, set = motorSettings(c, st, T, m.names);
  A[at.t] = S.t; A[at.on] = cmd === cmd || !motorLetsGo(c, T) ? 1 : 0; A[at.cmd] = cmd === cmd ? cmd : 0; A[at.angle] = angle; A[at.speed] = speed; A[at.volts] = volts; A[at.temp] = temp; A[m.dt] = dt;
  if (at.goal != null) for (let i = motorGoals(T).length; i--;) A[at.goal + i] = st.goal ? st.goal[i] || 0 : 0;
  for (let i = 0; i < set.length; i++) A[m.set + i] = set[i];
  const why = modelRun(m, st, out); if (why) return motorFails(c, st, why);
  if (st.why) st.why = '';
  return out;
}
function motorFails(c, st, why) {
  deviceFails(st, 'why', 'Motor model', c.name, why);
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
