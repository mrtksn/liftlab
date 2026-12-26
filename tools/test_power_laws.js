// LiftLab's own power sources are models in code in their definitions (defaults/types/power/, run by js/power-models.js).
// A LiPo pack, a USB port and a bench supply do what the simulator did when their laws were written into it: those laws
// are below, as they were.
//   node tools/test_power_laws.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
const said = [];
Object.assign(global, { window: { addEventListener() {} }, S: { t: 0 }, liftlabConsole: { write: (tone, who, m) => said.push(m) } });
for (const f of ['math.js', 'laws.js', 'defaults-data.js', 'types.js', 'motor-models.js', 'power-models.js']) vm.runInThisContext(JS(f), { filename: f });

/* ── the laws, as js/laws.js and js/health.js had them ── */
function batteryModel(st, current, dt, p) {
  st.soc = clamp(st.soc - current * dt / Math.max(1, p.capacity), -0.08, 1);
  const curve = [[-0.08, 2.0], [-0.04, 2.8], [0, 3.2], [0.05, 3.45], [0.1, 3.6], [0.15, 3.67], [0.2, 3.71], [0.3, 3.75], [0.4, 3.79],
    [0.5, 3.83], [0.6, 3.87], [0.7, 3.92], [0.8, 3.98], [0.9, 4.06], [0.95, 4.13], [1, 4.2]];
  let ocv = curve[curve.length - 1][1];
  for (let i = 1; i < curve.length; i++) { const a = curve[i - 1], b = curve[i]; if (st.soc <= b[0]) { ocv = a[1] + (b[1] - a[1]) * (st.soc - a[0]) / (b[0] - a[0]); break; } }
  const r = p.rInt * (1 + 1.5 * clamp((0.2 - st.soc) / 0.2, 0, 1.4));
  return Math.max(0, p.cells * ocv - r * current);
}
const battParams = (b, hb) => ({ cells: Math.max(0, b.cells - hb.cellsLost), capacity: b.capacity * 3600 * (1 - hb.fade), rInt: b.rInt * clamp(Math.exp(0.015 * (25 - hb.T)), 0.6, 3) * (1 + 2 * hb.fade) });

/* ── the same runs, through both ── */
let k = 11; const R = (a, b) => { k = Math.imul(k, 1103515245) + 12345 >>> 0; return a + (b - a) * (k / 4294967296); };
const DT = 0.0005, L = powerType('lipo'); let steps = 0, empty = 0, worst = 0;
const close = (a, b, what, scale) => { const d = Math.abs(a - b) / scale; assert.ok(d < 1e-5, `${what}: ${a} now, ${b} before`); worst = Math.max(worst, d); };
for (let run = 0; run < 60; run++) {
  const b = { cells: 1 + Math.floor(R(0, 8)), capacity: R(0.05, 3), rInt: R(0.005, 0.2), startSoc: R(0.05, 1), tmaxC: 60 }, hb = { T: 25, fade: 0, cellsLost: 0 }, was = { soc: b.startSoc }, st = { soc: b.startSoc }, st2 = {};
  for (let n = 0; n < 3000; n++) {
    S.t = n * DT; if (n % 300 === 0) { hb.T = R(-20, 90); hb.fade = run % 3 ? 0 : R(0, 0.8); hb.cellsLost = run % 5 ? 0 : Math.floor(R(0, b.cells + 0.99)); }
    const amps = R(0, 120), dt = n ? DT * (run % 4 ? 1 : 400) : 0;   // (some run flat, and past it)
    const p = battParams(b, hb), V = batteryModel(was, amps, dt, p), at = { temp: hb.T, fade: hb.fade, cells: p.cells }, on = powerRun(st, L, 'Pack', b, amps, at, dt);
    st.soc = powerCharge(st.soc, on.drain, dt); steps++; if (st.soc < 0) empty++;
    close(st.soc, was.soc, `run ${run} step ${n}: charge`, 1); close(on.heat, amps * amps * p.rInt, `run ${run} step ${n}: heat`, 1 + amps * amps * p.rInt); close(on.wear, 0.0004 * Math.max(0, hb.T - 60), 'wear', 1);
    st2.soc = was.soc; close(powerRun(st2, L, 'Pack', b, amps, at, dt).volts, V, `run ${run} step ${n}: volts`, 4 * b.cells);   // (the law took the step's draw off first)
  }
}
assert.ok(empty > 1000);
console.log(`LiPo: ${steps} steps, charge, volts and heat as the law gave them (at most ${worst.toExponential(1)} off), ${empty} of them past empty`);
// A small draw counts too: an hour at 0.1 A, in the simulator's steps' share of it
{ const x = { cells: 1, capacity: 1 }, st = { soc: 0.9 }; for (let n = 0; n < 20000; n++) st.soc = powerCharge(st.soc, powerRun(st, L, 'Pack', x, 0.1, { temp: 25, fade: 0, cells: 1 }, DT).drain, DT); assert.ok(Math.abs(0.9 - st.soc - 0.1 * 20000 * DT / 3600) < 1e-10); }

// A USB port holds 5 V and shuts off once asked for more than 1.2 × its rating for 0.3 s; a bench supply limits its current
{
  const U = powerType('usb'), x = { volts: 5, maxA: 0.5 }, st = {}, tries = [[0.6, 2000, 0], [0.61, 597, 0], [0.1, 1, 0], [0.61, 597, 0], [0.61, 6, 1], [0, 100, 1]]; let n = 0;
  for (const [a, steps, off] of tries) for (let i = 0; i < steps; i++) { S.t = n++ * DT; const on = powerRun(st, U, 'USB', x, a, POWER_FRESH, DT); if (i === steps - 1) { assert.equal(on.state, off, `${a} A for ${steps} steps`); assert.equal(on.volts, off ? 0 : 5); } }
  st.I = 0.61; assert.deepEqual(powerSays(U, st, x), { word: 'shut off', text: 'shut off: asked for 0.61 A, more than its 0.5 A', tone: 'bad', off: true });
  const B = powerType('bench'), bs = {}; for (const a of [0, 2.9, 3, 3.1, 12]) assert.ok(Math.abs(powerRun(bs, B, 'Bench', { volts: 12, maxA: 3 }, a, POWER_FRESH, DT).volts - (a > 3 ? 12 * 3 / a : 12)) < 1e-5);
  const V = T => { const P = powerSpec(T, {}); return [P.vmin, P.vmax]; }; assert.deepEqual(V(U), [4.75, 5.25]); assert.deepEqual(V(B), [5, 5]); assert.deepEqual(V(L), [12, 16.8]);
}
// What LiftLab works out itself: the most it gives from its rating, its mass
assert.equal(powerSpec(L, { capacity: 1.8 }).maxA, 36); assert.equal(powerSpec(L, { capacity: 1.8, maxA: 20 }).maxA, 20); assert.ok(Math.abs(packMass(L, 1, 1.8) - 0.0408) < 1e-9);
assert.equal(powerSpec(L, { cells: 0, capacity: -1, startSoc: 3, rInt: 'x' }).cells, 4, 'what can\'t be is its type\'s');

// Nothing of a source is left in the simulator: every built-in type has its model and passes the checks a person's own do
for (const t of Object.values(TYPES_SHIPPED.power)) assert.deepEqual(typeErrors('power', t), [], t.id);
for (const f of ['laws.js', 'health.js', 'sim.js', 'hardware.js']) assert.ok(!/batteryModel|LIPO_|\b4\.2\b/.test(JS(f)), f + ' knows a battery');
const err = (o, id = 'lipo') => typeErrors('power', { ...powerType(id), ...o }).join('; '), without = (o, k) => Object.fromEntries(Object.entries(o).filter(([x]) => x !== k));
assert.match(err({ kind: 'sun' }), /kind: battery/); assert.match(err({ params: without(L.params, 'capacity') }), /params\.capacity: \[Ah\]/); assert.match(err({ cell: { ...L.cell, flat: 5 } }), /cell\.flat, cell\.full/);
assert.match(err({ cell: { ...L.cell, low: 1 } }), /cell\.low/); assert.match(err({ cell: without(L.cell, 'rating') }), /cell\.rating/); assert.match(err({ states: { 0: { word: 'x', text: 'y' } } }), /states\.0/);
assert.match(err({ model: 'function model(st, p, params, dt) {\n  return { volts: p.cells };\n}' }), /model: line 2.*drain/); assert.match(err({ model: 'function model(st, p, params, dt) {\n  return { volts: p.charge };\n}' }, 'usb'), /model: line 2/);
assert.match(err({ presets: { label: 'x', choices: { a: { label: 'A', values: { nothing: 1 } } } } }), /presets\.a\.values\.nothing/);
// A model that fails: the source gives nothing, the console says how, and it starts again
{
  const mine = { ...powerType('bench'), id: 'mine', model: 'function model(st, p, params, dt) { const a = [12, 5]; return { volts: a[p.amps] }; }' }, st = {};
  assert.deepEqual(typeErrors('power', mine), []); assert.equal(powerRun(st, mine, 'Mine', {}, 1, POWER_FRESH, DT).volts, 5); said.length = 0;
  for (let i = 0; i < 3; i++) assert.equal(powerRun(st, mine, 'Mine', {}, 7, POWER_FRESH, DT).volts, 0); assert.equal(said.length, 1); assert.match(said[0], /^Mine: /);
  assert.equal(powerRun(st, mine, 'Mine', {}, 0, POWER_FRESH, DT).volts, 12); assert.equal(st.why, '');
}
console.log('USB port and bench supply as before; the checks of a definition; a model that fails gives nothing and says so');
