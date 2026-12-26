// Latches are models in code in their definitions (defaults/types/latches/, run by js/cargo.js). Here: the hook goes as the law it had
// written in; the electromagnet holds, lets go and takes as much as its figures say; one of your own, the models a type comes in,
// what a design carries, and code that fails. (What falls and what is picked up: test_payload_collisions.cjs, test_part_models.cjs.)
//   node tools/test_latches.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), DT = 0.0005, said = []; let ids = 0, rail = 5;
Object.assign(global, { window: { addEventListener() {} }, localStorage: { getItem: () => null, setItem() {} }, S: { t: 0, acc: [0, 0, 0] }, cfg: { comps: [] }, pend: new Map(), base: o => Object.assign({ id: ++ids }, o),
  isUnder: (c, a) => c.parent === a.id, servoV: () => rail, liftlabConsole: { write: (tone, who, m) => said.push(who + ' ' + m) } });
for (const f of ['math.js', 'laws.js', 'defaults-data.js', 'types.js', 'rt-program.js', 'motor-models.js', 'cargo.js']) vm.runInThisContext(JS(f), { filename: f });
vm.runInThisContext("this.cargo = cargo;");
const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a}, not ${b}`), ev = [], times = k => ev.filter(e => e[0] === k).map(e => e[1]);
let reach = null;   // what is within its reach: a mass [kg], or nothing
global.cargoRelease = l => { const n = cargo.extra.length; cargo.extra = []; cargo.rev++; ev.push(['drops', S.t, n]); return n; };
global.cargoGrab = l => { ev.push(['reaches', S.t]); if (reach == null) return false; cargo.extra.push({ id: ++ids, type: 'mass', mass: reach, parent: l.id }); cargo.rev++; reach = null; ev.push(['takes', S.t]); return true; };
// A latch with a load on it [N], or none, flown for some seconds: at(t) changes what it is told
function fly(l, load, seconds, at = () => {}, see = () => {}) {
  cfg.comps = [l]; cargo.lat.clear(); cargo.extra = load > 0 ? [{ id: ++ids, type: 'mass', mass: load / G, parent: l.id }] : []; cargo.rev++; cargo.loose = []; cargo.log = []; cargo.power = true; S.t = 0; S.acc = [0, 0, 0]; ev.length = 0; reach = null; rail = 5;
  const st = latchState(l); for (let n = 1; n <= Math.round(seconds / DT); n++) { S.t = n * DT; at(S.t, st); cargoStep(DT); see(S.t, st); } return st;
}

/* ── the hook, against the law js/cargo.js had ── */
{
  const l = mkLatch('Hook', 0, 0, 0); assert.equal(l.mass, 0.02); assert.deepEqual(latchHook(l), [0, 0, -0.018]); assert.equal(latchTypeId(l), 'hook'); assert.equal('reach' in l, false, 'its settings are its type\'s until you set them');
  let k = 7, worst = 0, steps = 0; const R = (a, b) => { k = Math.imul(k, 1103515245) + 12345 >>> 0; return a + (b - a) * (k / 4294967296); };
  for (const travel of [undefined, 0.05, 0.6, 0.001]) {
    if (travel != null) l.travel = travel; const law = { pos: 1, drive: null, holds: true, out: [] }; let next = 0.1;
    fly(l, 2, 20, (t, st) => { if (t >= next) { next = t + R(0.01, 0.8); st.drive = law.drive = R(0, 1) < 0.5 ? 0 : 1; } }, (t, st) => {
      const was = law.pos, step = DT / Math.max(0.01, travel ?? 0.15); if (law.drive != null) law.pos = Math.min(1, Math.max(0, law.pos + Math.min(step, Math.max(-step, law.drive - law.pos))));
      if (was >= 0.5 && law.pos < 0.5) { law.holds = false; law.out.push(['drops', t]); } if (law.pos >= 0.999 && !law.holds) { law.holds = true; law.out.push(['reaches', t]); }
      worst = Math.max(worst, Math.abs(st.pos - law.pos)); assert.ok(worst < 2e-4, `at ${t} s ${st.pos}, by the law ${law.pos}`); const far = law.drive == null ? 0 : Math.abs(law.drive - was); if (Math.abs(far - 0.01) > 3e-4) assert.equal(st.out.watts, far > 0.01 ? 2 : 0, 'it draws while it moves'); steps++;
    });
    // (32-bit numbers: it may pass a half a step or two earlier or later; what it did, in the same order)
    const mine = ev.filter(e => e[0] !== 'takes'); assert.ok(law.out.length > 6, 'enough of it'); assert.deepEqual(mine.map(e => e[0]), law.out.map(e => e[0])); mine.forEach((e, i) => near(e[1], law.out[i][1], 2.1 * DT, e[0]));
  }
  console.log(`The hook: ${steps} steps as the law had it (at most ${worst.toExponential(1)} off).`); delete l.travel;
  // What it could not do before: one open at take-off takes something the first time it closes; with its board or its rail dead it stays where it is
  l.closed = false; fly(l, 0, 1, (t, st) => { if (t > 0.2) { st.drive = 1; if (!times('takes').length) reach = 0.1; } }); assert.equal(times('takes').length, 1); near(times('takes')[0], 0.35, 3 * DT, 'once it is shut'); l.closed = true;
  for (const dead of [() => { cargo.power = false; }, () => { rail = 0; }]) near(fly(l, 2, 1, (t, st) => { st.drive = 0; if (t > 0.05) dead(); }).pos, 1 - 0.05 / 0.15, 0.01, 'half way, and it stays');
  // Closing on nothing: said once
  fly(l, 0, 1, (t, st) => { st.drive = t < 0.3 ? 0 : 1; }); assert.deepEqual(cargo.log.map(x => x.msg), ['Hook: nothing in reach.']);
}

/* ── the electromagnet ── */
{
  const l = mkLatch('Magnet', 0, 0, 0, { ltype: 'magnet' }), T = latchTypeOf(l); assert.equal(T.id, 'magnet'); near(l.mass, 0.034, 1e-9, 'its mass');
  // It holds what it is rated for, less on low volts (by their square), and draws what it is rated for (the same)
  for (const [volts, load, holds] of [[5, 9.8, true], [5, 10.3, false], [4, 6.2, true], [4, 6.6, false], [3, 3.5, true], [3, 3.7, false], [7, 9.8, true], [7, 10.3, false]]) {
    const st = fly(l, load, 1, () => { rail = volts; }); assert.equal(times('drops').length > 0, !holds, `${load} N at ${volts} V`); if (holds) near(st.out.watts, 2 * Math.min(1, volts / 5) ** 2, 1e-5, 'it draws'); }
  // A knock of a millisecond doesn't tear a load off, ten of them do
  for (const [ms, n] of [[1, 0], [10, 1]]) { fly(l, 5, 0.5, t => { S.acc = [0, 0, t > 0.2 && t < 0.2 + ms / 1000 ? 5 * G : 0]; }); assert.equal(times('drops').length, n, ms + ' ms at 6 g'); }
  // Told to let go, or with no power: its field falls, and the load with it a few milliseconds later. It takes nothing while it is off
  for (const off of [(t, st) => { st.drive = 0; }, () => { cargo.power = false; }, () => { rail = 0; }]) {
    const st = fly(l, 5, 1, (t, s) => { if (t >= 0.2) { off(t, s); reach = 0.1; } }); assert.equal(times('drops').length, 1); near(times('drops')[0], 0.2 + 0.02 * Math.log(Math.SQRT2), 0.002, 'it lets go'); assert.deepEqual(times('takes'), []); assert.equal(st.out.watts, 0);
  }
  // On again: it takes what is in its reach once its field is up, and holds it
  fly(l, 0, 1, (t, st) => { st.drive = t < 0.2 ? 0 : 1; if (t < 0.2 + DT) reach = 0.6; }); assert.equal(times('takes').length, 1); near(times('takes')[0], 0.2 + 0.02 * Math.log(10), 0.002, 'its field is up'); assert.deepEqual(times('drops').filter(t => t > 0.2), [], 'and it stays');
  // Weightless, a load still falls off one that is off
  fly(l, 5, 1, (t, st) => { S.acc = [0, 0, -G]; if (t > 0.2) st.drive = 0; }); assert.equal(times('drops').length, 1);
  // Torn off, it isn't taken back at once
  fly(l, 5, 2, t => { S.acc = [0, 0, t > 0.2 && t < 0.25 ? 5 * G : 0]; if (times('drops').length && !times('takes').length) reach = 0.5; }); assert.equal(times('drops').length, 1); near(times('takes')[0] - times('drops')[0], 0.55, 0.05, 'out of its reach for half a second');
  // On with nothing near, it says so once, and takes what comes by later
  for (const [from, says] of [[0.2, ['Magnet: nothing in reach.']], [0, []]]) {   // (one that is on at take-off needn't)
    fly(l, 0, 3, (t, st) => { st.drive = t < from ? 0 : 1; if (t > 2 && !times('takes').length) reach = 0.1; }); assert.deepEqual(cargo.log.map(x => x.msg), says); near(times('takes')[0], 2, 3 * DT, 'something came by'); }

  // The models it comes in: their figures, their size
  assert.deepEqual(Object.keys(T.presets.choices), ['grove', 'p20', 'p25']); assert.equal(typePresetOf(T, k => latchSetting(l, k, T)), 'grove');
  motorPreset(l, 'p25', T); assert.deepEqual([l.force, l.watts, l.volts, l.mass, latchBody(l).size[2], latchHook(l)[2]], [50, 1.5, 5, 0.055, 0.02, -0.01]); fly(l, 45, 0.5); assert.equal(times('drops').length, 0, '4.6 kg'); l.force = 40; assert.equal(typePresetOf(T, k => latchSetting(l, k, T)), 'custom');
  motorPreset(l, 'grove', T); assert.equal(l.body, undefined); assert.deepEqual(latchBody(l).size, T.body.size);
  // Another type: what it was set to for this one goes
  l.reach = 0.02; latchSwap(l, 'hook'); assert.deepEqual(['ltype', 'force', 'watts', 'volts', 'lag', 'reach', 'body'].filter(k => k in l), []); assert.equal(l.mass, 0.02); assert.equal(latchSetting(l, 'reach'), 0.08); latchSwap(l, 'magnet'); assert.equal(l.ltype, 'magnet'); latchSwap(l, 'gone'); assert.equal(l.ltype, 'magnet');
}

/* ── one of your own ── */
{
  // Two jaws on a screw: slow, and it holds wherever it stops; heavier loads slow it down
  const own = { ...latchTypeOf({}), id: 'gripper', label: 'Gripper', tag: 'Grip', mass: 0.06, params: { reach: 0.05, turns: 6, rpm: 240 }, fields: [{ id: 'rpm', label: 'Speed', path: ['rpm'], min: 60, max: 600, step: 10, u: 'rpm', dp: 0 }],
    model: 'function model(st, p, params, dt) {\n  if (st.pos == null) st.pos = p.start;\n  const was = st.pos, slow = 1 / (1 + p.load / 10), step = params.rpm / 60 / params.turns * slow * dt;\n  if (p.on > 0) st.pos = clamp(was + clamp(p.cmd - was, -step, step), 0, 1);\n  return { pos: st.pos, holds: st.pos > 0.2 ? 1 : 0, grabs: st.pos >= 1 && was < 1 ? 1 : 0, watts: p.on * 0.1 + (st.pos == was ? 0 : 3) };\n}\n' };
  assert.deepEqual(typeErrors('latch', own), []);
  for (const [change, why] of [[{ params: { turns: 1 } }, /params\.reach/], [{ params: { ...own.params, mass: 1 } }, /a mass of its own/], [{ mass: 0 }, /^mass/], [{ body: { shape: 'cube' } }, /body\.shape/], [{ body: { hangs: 2 } }, /body\.hangs/], [{ model: 'x' }, /^model: rn code/],
    [{ model: 'function model(st, p, params, dt) { return { pos: 1 }; }' }, /^model: .*holds/], [{ model: own.model.replace('p.load', 'p.weight') }, /^model: line 3/], [{ presets: { choices: { a: { label: 'A', values: { nope: 1 } } } } }, /presets\.a\.values\.nope/]])
    assert.match(typeErrors('latch', { ...own, ...change }).join('\n'), why, JSON.stringify(change));
  assert.deepEqual([...typesAddDesign({ latches: { gripper: own } }).errors], []);
  const l = mkLatch('Claw', 0, 0, 0, { ltype: 'gripper' }); assert.equal(l.mass, 0.06); fly(l, 0, 3, (t, st) => { st.drive = 0; }); near(times('drops')[0], 0.8 * 6 / 4, 0.01, 'its jaws open'); fly(l, 10, 3, (t, st) => { st.drive = 0; }); near(times('drops')[0], 2 * 0.8 * 6 / 4, 0.01, 'loaded, half as fast');
  l.rpm = 480; near(fly(l, 0, 0.3, (t, st) => { st.drive = 0; }).pos, 1 - 0.3 * 8 / 6, 0.01, 'set faster'); near(fly(l, 0, 1).out.watts, 0.1, 1e-6, 'it draws a little, still');
  const used = typesUsedBy({}, [l, mkLatch('Hook', 0, 0, 0)], null); assert.deepEqual(Object.keys(used.latches), ['gripper'], 'a design carries it');
  // Code that fails as it runs: it stays as it was, holding what it held, and says why once
  assert.deepEqual([...typesAddDesign({ latches: { broken: { ...own, id: 'broken', model: 'function model(st, p, params, dt) { const a = [1, 0]; return { pos: a[p.t > 0.5 ? 2 : 0], holds: 1 }; }' } } }).errors], []);
  const b = mkLatch('Broken', 0, 0, 0, { ltype: 'broken' }), st = fly(b, 5, 2); assert.equal(st.holds, true); assert.equal(st.pos, 1); assert.equal(times('drops').length, 0); assert.equal(said.length, 1, said.join('\n')); assert.match(said[0], /^Latch Broken: /);
}
console.log('Latches: the hook and the magnet as they should be, one of your own, their models, code that fails.');
