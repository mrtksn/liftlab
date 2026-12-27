// How a drone knows its volts and amps: power monitors, voltage dividers and the plain gauge are models in code in their
// definitions (defaults/types/power/, run by js/power-models.js), and so are the sensors built into its motors and its pack
// (a type's `sensors`, js/motor-models.js). Here: what each chip reads, in its own steps; which of them is heard for what
// (js/hardware.js sourceGauges); and js/health.js sampling them all in flight, held against the laws it had written in.
//   node tools/test_power_monitors.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
const said = [], MP = { R: 0.1, Ke: 0.01, J: 1e-5, iMax: 30, friction: 0, brushDrop: 0, Om: 1500, tau: 0.03, idle: 0, ratedQ: 0.1, ratedThrust: 5, thermal: { G: 0.2, C: 10 } }, FC = { id: 1, kind: 'esp32', name: 'Flight controller', tasks: ['core'] };
Object.assign(global, {
  window: { addEventListener() {} }, S: { t: 0, battV: 16, battI: 0, packs: new Map() }, envr: { ambient: 25 }, cfg: { comps: [] }, sens: new Map(), act: new Map(),
  cargo: { power: true, pmap: null }, onBoard: () => true, computers: () => global.C, boardOf: () => FC, wiredTo: () => FC, worldSeeds: { noise: 7 }, flightBatteryThermalMass: 0, flightMotor: () => MP, isCollective: () => false,
  liftlabConsole: { write: (tone, who, m) => said.push(m) }, C: { ground: { kind: 'mac' }, boards: [FC], wiring: { parts: {}, boards: {} } }, isBattery: c => c.type === 'mass' && !!c.battery,
});
for (const f of ['math.js', 'laws.js', 'defaults-data.js', 'types.js', 'board-hardware.js', 'rt-program.js', 'motor-models.js', 'power-models.js', 'motor-drivers.js', 'motor-wiring.js', 'sensor-models.js', 'sensor-drivers.js', 'hardware.js', 'health.js'])
  vm.runInThisContext(JS(f), { filename: f });
vm.runInThisContext("var BOARD_KINDS = typesTable('boardKinds'); var seedHash = (a, b) => a * 7919 + b.length; var actuators = () => cfg.comps.filter(c => c.type === 'motor'), propR = c => c.prop ?? 0.1;");
const near = (a, b, tol, what) => assert.ok(a != null && Math.abs(a - b) <= tol, `${what}: ${a}, not ${b}`), once = (T, set, volts, amps, st = {}) => ({ ...monitorRun(st, T, 'It', set, volts, amps, 0.05) });

/* ── what each chip reads ── */
// Its data sheet's steps: across the shunt and behind it, and the most it reads across it
for (const [id, across, behind, most] of [['ina3221', 40e-6, 8e-3, 0.16376], ['ina219', 10e-6, 4e-3, 0.32], ['ina226', 2.5e-6, 1.25e-3, 0.08192]]) {
  const T = powerType(id); let k = 5; const R = (a, b) => { k = Math.imul(k, 1103515245) + 12345 >>> 0; return a + (b - a) * (k / 4294967296); };
  for (let n = 0; n < 400; n++) {
    const shunt = [0.005, 0.01, 0.1][n % 3], amps = R(-1, 1) * 1.3 * most / shunt, volts = R(3, 25), o = once(T, { shunt }, volts, amps), v = Math.max(-most, Math.min(most, amps * shunt));
    near(o.amps, v / shunt, (0.51 * across + 2e-8) / shunt, id + ': amps'); near(o.volts, Math.max(0, volts - amps * shunt), 0.51 * behind + 4e-6, id + ': volts');
    near(o.amps * shunt / across, Math.round(o.amps * shunt / across), 0.02, id + ': a whole number of its steps');
  }
}
// A divider: the converter's millivolts at its pin, up to about 3.1 V, each reading a fifth of the way (hw.c hw_battery_read)
{
  const T = powerType('divider'), st = {}, quiet = { ratio: 11, noise: 0 }; near(once(T, quiet, 16, 0, st).volts, 16, 0.006, 'its first reading'); let was = 16;
  for (let n = 0; n < 12; n++) { was += (12 - was) * 0.2; near(once(T, quiet, 12, 9, st).volts, was, 0.012, 'reading ' + n); }
  near(once(T, { ratio: 2, noise: 0 }, 16, 0).volts, 6.2, 1e-4, 'more than the pin can read'); assert.equal(once(T, quiet, 12, 9).amps, undefined, 'it says no amps');
}

/* ── which is heard for what ── */
const M = (id, o = {}) => ({ id, type: 'motor', name: 'M' + id, pos: [0, 0, 0], tmax: 5, ...o }), pack = (id, name) => ({ id, type: 'mass', battery: true, name, pack: { cells: 3, capacity: 1 } }), main = pack(10, 'Battery'), second = pack(11, 'Board pack');
const comps = [M(1), M(2), main, second], board = o => { C.wiring = { parts: {}, boards: { 1: o }, power: { 'board:1': 11, 'motor:1': 10, 'motor:2': 10 } }; };
const heard = plain => sourceGauges(C, comps, 10, plain).map(g => `${g.T.id}${g.drv ? ' in code' : ''}: ${g.reads.map(r => `${r.id} ${r.says.join('+') || '−'}`).join(', ')}`).join('; ');
const two = [{ source: 10, shunt: 0.005 }, {}, { source: 11, shunt: 0.1 }];
for (const [o, want] of [
  [{}, 'gauge: 10 volts+amps; gauge: 11 volts+amps'],
  [{ batteryPin: 34, batteryDivider: 11 }, 'divider: 10 volts; gauge: 10 amps; gauge: 11 volts+amps'],
  [{ batteryPin: 34, batteryDivider: 11, batteryPin2: 35, batteryDivider2: 11 }, 'divider: 10 volts; divider: 11 volts; gauge: 10 amps; gauge: 11 amps'],
  [{ pmonChip: 'ina3221', pmonCh: two }, 'ina3221: 10 volts+amps, 11 volts+amps'],
  [{ pmonChip: 'ina3221', pmonDriver: 'code', pmonCh: two }, 'ina3221 in code: 10 volts+amps, 11 volts+amps'],
  [{ batteryPin: 34, batteryDivider: 11, pmonChip: 'ina3221', pmonCh: two }, 'divider: 10 volts; ina3221: 10 amps, 11 volts+amps'],   // (as the firmware: a pin's volts first)
  [{ pmonChip: 'ina219', pmonCh: [{ source: 11, shunt: 0.1 }] }, 'ina219: 11 volts+amps; gauge: 10 volts+amps'],
  [{ pmonChip: 'ina219', pmonCh: [{}] }, 'gauge: 10 volts+amps; gauge: 11 volts+amps'],
]) { board(o); assert.equal(heard(null), want, JSON.stringify(o)); }
board({ batteryPin: 34, batteryDivider: 11, pmonChip: 'ina3221', pmonCh: two }); assert.deepEqual([10, 11].map(id => sourceReadBy(C, comps, id)), ['Voltage divider, INA3221 channel 1', 'INA3221 channel 3']);
board({}); assert.equal(sourceReadBy(C, comps, 10), ''); assert.equal(sourceGauges(C, comps, null).map(g => g.reads.map(r => String(r.id)).join()).join('; '), 'null; 11', 'no motors\' pack: its volts are read as they are, none');

/* ── a person's own ── */
for (const [text, list] of [['0x40–0x43, 0x48', ['64-67', 72]], ['0x38', [56]]]) { assert.deepEqual(addressParse(text), list); assert.equal(addressText(list), text); }
assert.deepEqual(addressParse(' 0x40 - 0x43  72'), ['64-67', 72]); for (const bad of ['', 'x', '0x43-0x40', '-5', '0x40-', '1.5']) assert.equal(addressParse(bad), null, bad);
// A chip of one's own needs its driver, in code; a gauge on an analog pin needs none; a plain gauge with noise of its own
const design = t => assert.deepEqual([...typesAddDesign({ power: { [t.id]: t } }).errors], [], t.id);
const own = { ...powerType('ina219'), id: 'mine', label: 'My chip', channels: 2, drivers: { x: { ...powerType('ina219').drivers.code, addresses: [16, 17], rate: 50,
  code: 'function driver(st, dt) {\n  const b = i2cRead(addr, 1, 4);\n  if (b.length !== 4) return null;\n  return { volts: [b[0] / 10, b[1] / 10], amps: [b[2] / params.shunt[0], b[3] / params.shunt[1]] };\n}\n',
  chip: 'function chip(st, v, params, x) {\n  if (x.write || v == null) return [];\n  return [v.volts[0] * 10, v.volts[1] * 10, v.amps[0] * params.shunt[0], v.amps[1] * params.shunt[1]];\n}\n' } } };
assert.deepEqual(typeErrors('power', own), []); assert.match(typeErrors('power', { ...own, drivers: {} }).join(), /at least one, in code/);
design(own); design({ ...powerType('gauge'), id: 'quiet', params: { rate: 10, voltNoise: 0, ampNoise: 0 } });
design({ ...powerType('divider'), id: 'hall', measures: ['amps'], params: { rate: 100, perAmp: 0.04 }, fields: [], model: 'function model(st, p, params, dt) { return { amps: Math.round((1.65 + p.amps * params.perAmp) * 1000 - 1650) / 1000 / params.perAmp }; }' });
assert.deepEqual(typeErrors('power', powerType('hall')), []);
board({ pmonChip: 'mine', pmonAddress: 17, pmonCh: [{ source: 10, shunt: 1 }, { source: 11, shunt: 2 }] });
assert.equal(pmonSetting(C, comps), 'pmon=1,17,1,1,2,2,0,0.1'); assert.deepEqual([...pmonIssues(C, comps).errors], []); assert.equal(heard(null), 'mine in code: 10 volts+amps, 11 volts+amps');
{ const D = designDrivers(comps), I = rtDriversImage(D); assert.deepEqual(D.map(d => d.key), ['power_p20']); assert.deepEqual(I.errors, []); assert.equal(I.power, true); }
board({ batteryPin: 34, batteryDivider: 11, batteryGauge: 'hall' }); assert.equal(heard('quiet'), 'hall: 10 amps; quiet: 10 volts; quiet: 11 volts+amps');

/* ── in flight ── */
// The time goes on in the simulator's steps; the map is what cargo.js builds
const DT = 0.0005, DEV = global.S; let steps = 0;
function fly(o, { plain = null, seconds = 2, at = () => {}, see = () => {}, battery = {} } = {}) {
  board(o); cfg.comps = comps; cfg.battery = { cells: 4, capacity: 1, ...battery }; if (plain) cfg.battery.gauge = plain;
  const srcs = new Map([[10, { src: { id: 10, kind: 'battery', name: 'Battery' }, spec: { cells: 4 } }], [11, { src: { id: 11, kind: 'battery', name: 'Board pack' }, spec: { cells: 3 } }]]);
  cargo.pmap = { main: 10, core: 11, srcs, board: new Map(), gauges: sourceGauges(C, comps, 10, cfg.battery.gauge) }; cargo.power = true; S.t = 0; S.battV = 16; S.battI = 10; S.packs = new Map([[11, { V: 12, I: 0.5 }]]); resetHealth();
  for (let n = 1; n <= seconds / DT; n++) { S.t = n * DT; at(S.t); healthStep(); see(S.t); steps++; }
}
const B = () => hread.b, P2 = () => hread.src.get(11), quiet = { ampNoise: 0, noise: 0 };
fly({}); near(B().V, 16, 0.1, 'the plain gauge\'s volts'); near(B().I, 10, 1, 'its amps'); near(P2().volts, 12, 0.1, 'the second pack\'s');
fly({}, { battery: { vsens: false } }); assert.equal(B().V, null, 'a pack without a voltage sensor'); near(B().I, 10, 1, 'its amps'); fly({}, { battery: { isens: false } }); assert.equal(B().I, null);
fly({ batteryPin: 34, batteryDivider: 11 }, { battery: { vsens: false, isens: false } }); near(B().V, 16, 0.12, 'a divider is there, whatever the plain gauge has'); assert.equal(B().I, null);
// The firmware's own driver and the one in code read the same, each at its own pace (in code: a register every 8 ms,
// so what it says of the first is 32 ms old when the last is in)
for (const [drv, period, late] of [['ina', 0.05, 0.05], ['code', 0.04, 0.072]]) {
  const set = { pmonChip: 'ina3221', pmonDriver: drv, pmonCh: two }; let first = 0, changes = 0, last = null;
  fly(set, { at: t => { S.battI = 10 + 4 * t; }, see: t => { if (B().I !== last) { last = B().I; changes++; if (!first && last != null) first = t; } if (last != null && t > 0.3) assert.ok(10 + 4 * t - last < 4 * (late + DT) + 0.01 && last <= 10 + 4 * t + 0.01, `${drv}: at ${t} s ${last} A`); } });
  assert.ok(first < 0.15, `${drv}: its first reading after ${first} s`); near(changes, 2 / period, 5, drv + ': readings in 2 s'); near(B().V, 16 - 18 * 0.005, 0.03, drv + ': the volts behind its shunt'); near(P2().amps, 0.5, 0.001, drv + ': the other pack\'s amps'); near(P2().volts, 12 - 0.05, 0.008, 'its volts');
}
// The chip has no power, or isn't at that address: nothing half a second later, and again once it is back
{
  let gone = 0, back = 0; fly({ pmonChip: 'ina3221', pmonDriver: 'code', pmonCh: two }, { seconds: 5, at: t => { cargo.power = !(t > 1 && t < 2.5); }, see: t => { if (t > 1 && !gone && B().V == null) gone = t; if (gone && !back && B().V != null) back = t; } });
  assert.ok(gone > 1.45 && gone < 1.6, `it says nothing from ${gone} s`); assert.ok(back > 2.5 && back < 3.7, `it is back at ${back} s`);
}
// Code that fails: nothing is read, and it's said once for each it is on, whatever numbers are in it; now and then, it says so again only later
{
  const bad = (id, volts) => design({ ...powerType('gauge'), id, model: `function model(st, p, params, dt) { const a = new Array(2).fill(0), k = Math.floor(p.t * 50); return { volts: ${volts}, amps: 1 }; }` });
  bad('broken', 'a[k + 2]'); said.length = 0; fly({}, { plain: 'broken', seconds: 6 }); assert.equal(B().V, null); assert.equal(B().I, null); assert.deepEqual(said.map(m => m.split(':')[0]), ['Battery', 'Board pack'], said.join('\n'));
  bad('shaky', 'a[k % 2 * 2]'); said.length = 0; fly({}, { plain: 'shaky', seconds: 6 }); assert.equal(said.length, 4, 'every other reading fails: ' + said.join('\n'));
  const T = powerType('ina219'); design({ ...T, id: 'stops', drivers: { x: { ...T.drivers.code, code: T.drivers.code.code.replace('st.at = 0;\n  return {', 'st.at = 0;\n  const a = [1, 2];\n  return { volts: a[b[1] + 2], amps: 0 };\n  return {') } } });
  said.length = 0; fly({ pmonChip: 'stops', pmonCh: [{ source: 10, shunt: 0.005 }] }, { seconds: 3 }); assert.equal(B().V, null); assert.equal(said.length, 1, said.join('\n')); assert.match(said[0], /^Power monitor: .*outside/);
}

/* ── the built-in sensors, and the plain gauge, against the laws js/health.js had ── */
{
  comps[0].tsens = comps[0].telem = comps[1].telem = true; const T = [40, 60], sp = [900, 1200], A = [5, 7], was = new Map(), oldB = {}, next = {}; let seed = 0, worst = 0, compared = 0;
  const rnd = () => { const keep = hSeed; hSeed = seed; const v = hrandn(); seed = hSeed; hSeed = keep; return v; }, tick = (k, rate) => { const n = next[k] ?? 0; if (S.t + 1e-9 < n) return false; next[k] = n + 1 / rate; return true; };
  const law = dt => {
    comps.slice(0, 2).forEach((c, i) => {
      const r = was.get(c.id) || {}; was.set(c.id, r); r.lagT = (r.lagT ?? T[i]) + (T[i] - (r.lagT ?? T[i])) * Math.min(1, dt / 1.5);
      if (c.tsens && tick('t' + c.id, 10)) r.temp = r.lagT + 0.3 * rnd(); if (!c.tsens) r.temp = null;
      if (c.telem && tick('e' + c.id, 50)) { r.rpm = sp[i] * 60 / (2 * Math.PI) * (1 + 0.005 * rnd()); r.amps = A[i] + 0.1 * rnd(); }
    });
    oldB.lagT = (oldB.lagT ?? hb.T) + (hb.T - (oldB.lagT ?? hb.T)) * Math.min(1, dt / 5);
    if (tick('bv', 50)) { oldB.V = S.battV + 0.02 * rnd(); oldB.I = S.battI + 0.2 * rnd(); } if (tick('bt', 2)) oldB.temp = oldB.lagT + 0.3 * rnd();
  };
  comps.length = 3; fly({}, { battery: { tsens: true }, seconds: 6, at: t => {
    if (t < 1.5 * DT) seed = hSeed; T[0] = 40 + 30 * Math.sin(t / 5); hsOf(comps[0]).T = T[0]; hsOf(comps[1]).T = T[1]; hb.T = 25 + t; sp[0] = 900 + 300 * Math.sin(3 * t); S.battI = 10 + 5 * Math.sin(5 * t); S.battV = 16 - 0.05 * S.battI;
    act.set(1, { Omega: sp[0], i: A[0] }); act.set(2, { Omega: sp[1], i: A[1] }); law(DT);
  }, see: () => {
    for (const c of comps.slice(0, 2)) { const r = hread.m.get(c.id), o = was.get(c.id); for (const k of ['rpm', 'amps']) { const d = Math.abs(r[k] - o[k]) / Math.abs(o[k]); worst = Math.max(worst, d); assert.ok(d < 1e-6, `${c.name} at ${S.t} s: ${k} ${r[k]}, ${o[k]} by the law`); } if (c.tsens) near(r.temp, o.temp, 0.7, 'its temperature'); else assert.equal(r.temp ?? null, null); }
    near(B().V, oldB.V, 1e-5, 'V'); near(B().I, oldB.I, 1e-5, 'I'); near(B().temp, oldB.temp, 0.7, 'the pack\'s temperature'); compared++;
  } });
  console.log(`Built-in sensors and the plain gauge: ${compared} steps as the laws gave them, draw for draw (at most ${worst.toExponential(1)} off; temperatures within 0.7 °C as they change).`);
  // Taken off: null at once
  comps[0].tsens = false; healthStep(); assert.equal(hread.m.get(1).temp, null); assert.notEqual(hread.m.get(1).rpm, null);
}
console.log(`Power monitors: three chips in their data sheets' steps, dividers, plain gauges and one's own; ${steps} steps of flight.`);
