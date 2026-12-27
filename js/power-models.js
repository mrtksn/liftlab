'use strict';
// Power in code (docs/types.md, "Power"). A type is a battery (a part of the airframe, with cells and a charge), a supply
// (off the drone, through a cable), a converter (it makes a board's 5 V from a source) or a monitor (what the drone reads a
// source's volts and amps with), and says how it behaves: rn code, the flight programs' language. A source's and a
// converter's run every physics step.
//   function model(st, p, params, dt) { … return { volts, … }; }
// st: its memory; params: its settings (numbers; a switch is 0 or 1); dt: s; p: what it has now:
//   t [s];  amps  drawn from it [A]
//   and a battery's:  charge  0…1, a little under 0 past empty;  temp [°C];  cells  in series that still work;
//   fade  the share of its capacity it has lost for good, 0…1
// It returns what it gives with that at this moment:
//   volts    at its terminals;  a battery also:  drain  how fast its charge falls [1/s]
// and may return:
//   state    a number its type's `states` puts into words (0: nothing to say); one with `off` shuts it off
//   and a battery:  heat  lost inside it [W];  wear  how fast it loses capacity for good [1/s]
// A converter's gets the volts its source gives it now, and in amps what is asked of it; it returns amps: what it draws from
// its source. least and most: the volts it takes. One that shuts off (a state with `off`) takes what it feeds with it.
// A monitor's runs as often as it reads (its setting rate, times a second), once for each channel: p is t and the volts and
// amps of the source that channel is on, as they are; params are that channel's settings. It returns what it measures of them
// (measures: volts, amps or both). bus says what it's on: i2c, a chip with drivers of its own (sensor-drivers.js), the choices
// for the flight controller's power monitor; adc, an analog pin of its own; none, nothing. What reads each source of a design:
// hardware.js sourceGauges.
// LiftLab does the rest, the same for every source: what each consumer draws, a pack's charge (the language's numbers are
// 32 bits, as on the ESP32: too few to take one step's draw from it), the few milliseconds its volts take to settle
// through what hangs on it, warming a pack up and cooling it down, saying when it's flat or asked for more than its
// rating, and breaking it when told to. LiftLab's own sources are types like any other (defaults/types/power/): nothing of
// a source's behaviour is in the simulator.

const POWER_SIDES = { battery: 'a battery, on the airframe', supply: 'off the drone, through a cable', converter: 'makes 5 V from a source', monitor: 'reads the volts and amps of others' };
const POWER_GIVES = { battery: { volts: 1, drain: 1, heat: 0, wear: 0, state: 0 }, supply: { volts: 1, state: 0 }, converter: { amps: 1, state: 0 } };   // (1: it must)
const MONITOR_MEASURES = ['volts', 'amps'], MONITOR_BUSES = { i2c: 'a chip on the I²C bus', adc: 'an analog pin', none: 'nothing' };
const powerGives = t => t.kind === 'monitor' ? Object.fromEntries(t.measures.map(k => [k, 1])) : POWER_GIVES[t.kind];
const POWER_TAKES = { battery: ['charge', 'temp', 'fade', 'cells'], supply: [], converter: ['volts'], monitor: ['volts'] };   // (after t and amps)
// The settings LiftLab reads itself, whatever the type
const POWER_NEEDS = {
  battery: { cells: 'in series', capacity: '[Ah]', startSoc: 'its charge at take-off, 0…1', maxA: 'the most it gives [A] (null: its cells\' rating)', tmaxC: 'where heat starts to damage it [°C]' },
  supply: { volts: 'what it gives [V]', maxA: 'the most it gives [A]' },
  converter: { volts: 'what it gives [V]', least: 'the least volts it takes [V]', most: 'the most it takes [V]' },
  monitor: { rate: 'how often it reads [times a second]' },
};
const powerSetNames = t => motorSetNames(t);

/* ── its model, compiled ── */
function powerModelSig(t) {
  const { num, rec, opt, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num])));
  return { names: ['st', 'p', 'params', 'dt'], args: [state(), nums(['t', 'amps', ...POWER_TAKES[t.kind]]), nums(powerSetNames(t)), num],
    ret: rec(Object.fromEntries(Object.entries(powerGives(t)).map(([k, must]) => [k, must ? num : opt(num)]))) };
}
const POWER_CODE = { made: new Map(), of: new WeakMap() };
const powerModel = T => modelOf(POWER_CODE, T, () => JSON.stringify([T.model, T.kind, T.measures, powerSetNames(T)]), () => powerModelSig(T), powerSetNames);

/* ── a definition's problems (types.js typeErrors) ── */
function powerTypeErrors(t) {
  const e = [], P = t.params || {}, c = t.cell || {}, num = (v, lo, hi) => Number.isFinite(v) && v >= lo && v <= hi;
  if (!POWER_SIDES[t.kind]) return ['kind: battery (on the airframe), supply (off the drone), converter (it makes 5 V from a source) or monitor (it reads one)'];
  for (const [k, what] of Object.entries(POWER_NEEDS[t.kind])) if (!(k in P)) e.push('params.' + k + ': ' + what);
  if (t.kind === 'battery') {
    if (!num(c.full, 0.5, 100) || !num(c.flat, 0.1, c.full)) e.push('cell.flat, cell.full: the volts of a cell, empty and full');
    else for (const k of ['rated', 'ref', 'low']) if (!num(c[k], c.flat, c.full)) e.push('cell.' + k + ': ' + { rated: 'its rated volts', ref: 'the volts a motor\'s thrust is rated at, for each cell', low: 'where a flight should end, under load' }[k]);
    if (!num(c.mass, 0.001, 10)) e.push('cell.mass: what a cell weighs for each Ah [kg]');
    if (c.leads != null && !num(c.leads, 0, 10)) e.push('cell.leads: what its leads and wrap weigh [kg]');
    if (P.maxA == null && !num(c.rating, 0.1, 500)) e.push('cell.rating: how many times its capacity it gives (20C: 20), as params.maxA is left out');
  }
  if (t.kind === 'converter' && !e.length && !(num(P.volts, 1, 60) && num(P.least, 0, P.most) && num(P.most, 0.1, 1000))) e.push('params.volts, least, most: what it gives, and the least and the most volts it takes');
  if (t.kind === 'monitor') {
    if (!Array.isArray(t.measures) || !t.measures.length || t.measures.some(k => !MONITOR_MEASURES.includes(k))) return [...e, 'measures: ' + MONITOR_MEASURES.join(', ') + ' or both'];
    if (!Object.hasOwn(MONITOR_BUSES, t.bus)) e.push('bus: ' + Object.keys(MONITOR_BUSES).join(', '));
    if ('rate' in P && !num(P.rate, 0.1, 1000)) e.push('params.rate: 0.1 to 1000 times a second');
    if (!(Number.isInteger(t.channels) && t.channels >= 1 && t.channels <= (t.bus === 'i2c' ? 3 : 1))) e.push('channels: how many sources it reads, ' + (t.bus === 'i2c' ? '1 to 3' : '1'));
    if (t.shuntV != null && !(num(t.shuntV, 1e-4, 10) && P.shunt > 0)) e.push('shuntV: the most volts it reads across its shunt, with params.shunt: the shunt it comes with [Ω]');
    if (t.maxV != null && !num(t.maxV, 1, 1000)) e.push('maxV: the most volts it takes');
    if (t.bus === 'i2c' && !e.length && typeof monitorDriverErrors === 'function') e.push(...monitorDriverErrors(t));
  }
  if (t.presets != null) e.push(...typePresetErrors(t));
  e.push(...typeStateErrors(t), ...senseErrors(t));
  if (typeof t.model !== 'string' || t.model.length > 20000 || !/\bfunction\s+model\s*\(/.test(t.model)) e.push('model: rn code, function model(st, p, params, dt), up to 20000 characters');
  else if (typeof rnCompileAll === 'function' && !e.length) { const m = powerModel(t); if (m.error) e.push('model: ' + m.error); }
  return e;
}

/* ── a source's settings ── */
// One of them, a number: its own (x), its type's, or, for what neither says, its cells' rating
const POWER_SANE = { cells: v => v >= 1, capacity: v => v > 0, maxA: v => v > 0, volts: v => v > 0, startSoc: v => v > 0 && v <= 1 };
function powerSetting(T, k, x) {
  const v = x[k], own = typeof v === 'boolean' ? +v : v, ok = POWER_SANE[k];
  if (Number.isFinite(own) && (!ok || ok(own))) return own;
  return T.params[k] != null ? +T.params[k] : k === 'maxA' ? powerSetting(T, 'capacity', x) * T.cell.rating : 0;
}
// All of them, and what its volts are: { T, type, …its params, vmin, vmax, vrated }
function powerSpec(T, x) {
  const P = { T, type: T.id }; for (const k of powerSetNames(T)) P[k] = powerSetting(T, k, x);
  const [lo, hi, mid] = T.kind === 'battery' ? [P.cells * T.cell.flat, P.cells * T.cell.full, P.cells * T.cell.rated] : [P.volts * (1 - (P.within || 0)), P.volts * (1 + (P.within || 0)), P.volts];
  return Object.assign(P, { vmin: lo, vmax: hi, vrated: mid });
}
// What a pack of this size weighs [kg]
const packMass = (T, cells, capacity) => T.cell.mass * cells * capacity + (T.cell.leads || 0);
// The sizes a type comes in: [[id, label, values]…]
const powerPresets = T => Object.entries(T.presets?.choices || {}).map(([id, p]) => [id, p.label, p.values]);

/* ── one step ── */
// A pack's charge after a step: it can be driven a little past empty, where its volts collapse
const powerCharge = (soc, drain, dt) => clamp(soc - drain * dt, -0.08, 1);
// What a monitor's channel says of a source with these volts and amps, into st.out, or null if its model failed. set: the
// channel's settings; dt: since it read last
function monitorRun(st, T, name, set, volts, amps, dt) {
  const m = powerModel(T), out = st.out || (st.out = {}); if (m.error) return deviceSays(st, 'Power monitor', name, m.error);
  const A = deviceArena(st, m), at = m.at; A[at.t] = S.t; A[at.volts] = volts; A[at.amps] = amps; A[m.dt] = dt;
  for (let i = 0; i < m.names.length; i++) A[m.set + i] = powerSetting(T, m.names[i], set);
  m.P.rand = hrandn; return deviceSays(st, 'Power monitor', name, modelRun(m, st, out));
}
// What a converter draws from its source at these volts to give so many amps, into st.out, or null if its model failed
function converterPut(m, A, T, set, t, amps, volts, dt) {
  const at = m.at; A[at.t] = t; A[at.volts] = volts; A[at.amps] = amps; A[m.dt] = dt;
  for (let i = 0; i < m.names.length; i++) A[m.set + i] = powerSetting(T, m.names[i], set);
}
function converterRun(st, T, name, set, amps, volts, dt) {
  const m = powerModel(T), out = st.out || (st.out = {}); if (m.error) return deviceSays(st, 'Converter', name, m.error);
  converterPut(m, deviceArena(st, m), T, set, S.t, amps, volts, dt); return deviceSays(st, 'Converter', name, modelRun(m, st, out));
}
// The same for the plan [A], its model run once: to give so many watts from these volts
function converterAmps(T, set, watts, volts) {
  const m = powerModel(T), st = {}, out = {}, plain = watts / Math.max(1, volts); if (m.error || !(watts > 0)) return plain;
  converterPut(m, deviceArena(st, m), T, set, 0, watts / powerSetting(T, 'volts', set), volts, 0); return modelRun(m, st, out) ? plain : out.amps;
}
// The settings each channel of a monitor has its own of: those its card shows (fields), by their names in the code
const monitorEach = T => (T.fields || []).map(f => f.path ? f.path[0] : f.id);
// What a source gives now, with this drawn from it [A]. st: its charge (soc) and its model's memory; x: its settings; b: a
// battery's temperature, wear and cells still working. Kept in st.out, over and over the same record. A model that fails
// gives nothing, and st.why says how it failed.
const POWER_FRESH = Object.freeze({ temp: 25, fade: 0, cells: 0 });
const POWER_NONE = Object.freeze({ volts: 0, drain: 0, heat: 0, wear: 0, state: 0 });
const powerAgain = st => { st.modelKey = null; };   // (plugged in again: its memory starts again)
function powerRun(st, T, name, x, amps, b, dt) {
  const m = powerModel(T), out = st.out || (st.out = { ...POWER_NONE });
  if (m.error) return powerFails(st, name, m.error);
  const A = deviceArena(st, m), at = m.at;
  A[at.t] = S.t; A[at.amps] = amps; A[m.dt] = dt;
  if (T.kind === 'battery') { A[at.charge] = st.soc; A[at.temp] = b.temp; A[at.fade] = b.fade; A[at.cells] = b.cells; }
  for (let i = 0; i < m.names.length; i++) A[m.set + i] = powerSetting(T, m.names[i], x);
  const why = modelRun(m, st, out); if (why) return powerFails(st, name, why);
  if (st.why) st.why = '';
  return out;
}
function powerFails(st, name, why) { deviceSays(st, 'Power model', name, why); return Object.assign(st.out, POWER_NONE); }
// What a source says of itself now, its type's words for its state: { word, text, tone, off }, or null
function powerSays(T, st, x) {
  const s = st && st.out && (T.states || {})[st.out.state]; if (!s) return null;
  const at = k => k === 'amps' ? (st.I || 0).toFixed(2) : k in T.params ? String(+powerSetting(T, k, x).toFixed(2)) : null;
  return { word: s.word, text: s.text.replace(/\{(\w+)\}/g, (m, k) => at(k) ?? m), tone: s.tone || 'warn', off: !!s.off };
}
if (typeof module !== 'undefined') module.exports = { POWER_SIDES, converterRun, converterAmps, powerModel, powerTypeErrors, powerSpec, packMass };
