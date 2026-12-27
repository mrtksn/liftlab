// A converter (what makes a board's or the servos' 5 V from a source) is a model in code in its definition (defaults/types/power/, kind
// converter, run by js/power-models.js). Here: LiftLab's two draw what the fixed efficiencies did, in the plan and in flight; which
// boards share one; one of your own that shuts off, and code that fails; the servos' volts.
//   node tools/test_converters.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), said = [], events = [];
Object.assign(global, { window: { addEventListener() {} }, localStorage: { getItem: () => null, setItem() {} }, FlightPhysics: require('../js/flight-physics.js'), S: { t: 0, battV: 16, battI: 0, packs: new Map(), convs: new Map(), acc: [0, 0, 0] },
  envr: { ambient: 25 }, cfg: { comps: [], battery: {} }, pend: new Map(), act: new Map(), jst: new Map(), sens: new Map(), base: o => o, isUnder: () => false, worldSeeds: { noise: 7 }, isCollective: () => false, wiredTo: c => c.board === undefined ? C.boards[0] : null,
  computers: () => C, boardOf: () => C.boards[0], C: { ground: { kind: 'mac' }, boards: [], wiring: {} }, liftlabConsole: { write: (tone, who, m) => said.push(who + ' ' + m) } });
for (const f of ['math.js', 'laws.js', 'defaults-data.js', 'types.js', 'board-hardware.js', 'rt-program.js', 'motor-models.js', 'power-models.js', 'motor-drivers.js', 'motor-wiring.js', 'sensor-models.js', 'sensor-drivers.js', 'hardware.js', 'joints.js', 'health.js', 'cargo.js', 'sim-extras.js', 'flight-model.js'])
  vm.runInThisContext(JS(f), { filename: f });
vm.runInThisContext("var BOARD_KINDS = typesTable('boardKinds'), seedHash = (a, b) => a * 7919 + b.length; this.cargo = cargo;"); global.healthEvent = (m, tone) => events.push(m);
const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a}, not ${b}`); let k = 5; const R = (a, b) => { k = Math.imul(k, 1103515245) + 12345 >>> 0; return a + (b - a) * (k / 4294967296); };

/* ── LiftLab's two, against the fixed efficiencies js/hardware.js had ── */
assert.deepEqual(converterTypes().map(T => T.id), ['boost5', 'reg5']);
for (const [id, eff] of [['boost5', 0.85], ['reg5', 0.9]]) {
  const T = converterType(id), st = {}; assert.deepEqual(typeErrors('power', { ...T }), []);
  for (let i = 0; i < 500; i++) {
    const own = i % 3 ? null : R(0.6, 0.99), set = own ? { efficiency: own } : {}, V = R(1.3, 30), w = R(0, 12); S.t = i * 5e-4; const on = converterRun(st, T, 'It', set, w / 5, V, 5e-4), law = w / (own ?? eff);
    near(on.amps * V, law, 1e-5 * Math.max(1, law), id + ': watts from its source'); near(converterAmps(T, set, w, V), law / V, 1e-5 * Math.max(1, law / V), id + ': in the plan');
  }
}

/* ── a design: a 4S pack for the motors and the servos, a 1S pack for the boards ── */
const pack = (id, name, cells) => ({ id, type: 'mass', battery: true, name, mass: 0.1, pack: { cells, capacity: 1 } }), main = pack(10, 'Battery', 4), small = pack(11, 'Board pack', 1), M = id => ({ id, type: 'motor', name: 'M' + id, tmax: 5 });
const FC = { id: 1, kind: 'esp32', name: 'Flight controller', tasks: ['core'] }, PI = { id: 2, kind: 'pizero', name: 'Pi', tasks: ['nav'] }, latch = { id: 20, type: 'latch', name: 'Hook', closed: true }, video = { id: 30, type: 'mass', name: 'Video', mass: 0.01, deviceW: 1.2 };
function design(boards = {}, power = {}, battery = {}, comps = [M(3), M(4), main, small, latch, video]) {
  C.boards = [FC, PI]; C.wiring = { parts: {}, boards, power: { 'board:1': 11, 'board:2': 11, 'motor:3': 10, 'motor:4': 10, servos: 10, 'part:30': 11, ...power } }; cfg.comps = comps; cfg.battery = { cells: 4, capacity: 1, avionicsW: 0, ...battery };
  cargo.off.clear(); cargo.extra = []; cargo.lat.clear(); cargo.log = []; S.t = 0; S.battV = 16; S.packs = new Map(); S.convs = new Map(); events.length = said.length = 0;
  cargo.pmap = buildPowerMap(); for (const [id, e] of cargo.pmap.srcs) if (id !== cargo.pmap.main) S.packs.set(id, { V: e.spec.vrated ?? 5, I: 0, soc: 1 }); cargo.power = designPowered(); return cargo.pmap;
}
const convs = m => [...m.convs].map(([key, x]) => `${x.T.id} on ${x.src}: ${x.rail ? 'servos' : x.on.join('+')}`).join('; ');
const draws = (n = 1) => { let on = {}; for (let i = 0; i < n; i++) { on = {}; S.t += 5e-4; flightDevicePower((id, w) => { on[id] = (on[id] || 0) + w; }, 5e-4); } return on; };
{
  const w = [boardWatts(C, FC), boardWatts(C, PI)], sum = w[0] + w[1]; let m = design();
  assert.equal(convs(m), 'boost5 on 11: Flight controller+Pi; reg5 on 10: servos', 'the boards share one, the servos have theirs'); near(draws()[11], sum / 0.85 + 1.2, 1e-5, 'the boards\' pack: both through one converter, and the part on it'); assert.equal(draws()[10] || 0, 0);
  m = design({ 2: { conv: { efficiency: 0.95 } } }); assert.equal(convs(m), 'boost5 on 11: Flight controller; boost5 on 11: Pi; reg5 on 10: servos', 'one set otherwise is another'); near(draws()[11], w[0] / 0.85 + w[1] / 0.95 + 1.2, 1e-5, 'each its own');
  m = design({}, { 'board:2': 10 }); assert.equal(convs(m), 'boost5 on 11: Flight controller; reg5 on 10: Pi; reg5 on 10: servos'); near(draws()[10], w[1] / 0.9, 1e-5, 'the Pi on the motors\' pack');
  m = design({ 1: { supply: 'board', supplyFrom: 2 } }, { 'board:2': 10 }); assert.equal(convs(m), 'reg5 on 10: Flight controller+Pi; reg5 on 10: servos', 'on the Pi\'s 5 V pin: through the Pi\'s converter'); near(draws()[10], sum / 0.9, 1e-5, 'both from there');
  m = design({ 1: { supply: 'direct' } }); assert.equal(convs(m), 'boost5 on 11: Pi; reg5 on 10: servos'); near(draws()[11], w[0] + w[1] / 0.85 + 1.2, 1e-5, 'straight on its pack: no loss');
  // a latch as it moves, through the servos' converter
  design(); latchState(latch).drive = 0; cargoStep(5e-4); near(draws()[10], 2 / 0.9, 1e-5, 'the hook opening'); design({}, {}, { becEfficiency: 0.75 }); latchState(latch).drive = 0; cargoStep(5e-4); near(draws()[10], 2 / 0.75, 1e-5, 'set in the Battery settings');
  assert.equal(convs(design({}, {}, {}, [M(3), main, small])), 'boost5 on 11: Flight controller+Pi', 'nothing on the servos\' rail: no converter for it');
}
/* ── the servos' and latches' volts ── */
{
  design(); assert.equal(servoV(), 5); assert.equal(servoV(6), 6, 'one that says what it takes'); S.battV = 5.2; near(servoV(), 5, 0, 'still over 5 V'); S.battV = 4.6; near(servoV(), 4.6, 0, 'its source is down to that'); S.battV = 0; assert.equal(servoV(), 0); S.battV = 16; S.convs.set('servos', { cut: true }); assert.equal(servoV(), 0);
  design({}, {}, { bec: 'gone' }); assert.equal(cargo.pmap.convs.get('servos').T.id, 'reg5', 'one that is no more: LiftLab\'s');
}

/* ── one of your own: a small regulator that gets worse with its load, and shuts off over 0.5 A for 20 ms ── */
{
  const own = { ...converterType('reg5'), id: 'tiny', label: 'Tiny regulator', params: { volts: 5, least: 6, most: 28, best: 0.92, quiet: 0.01, limit: 0.5 }, fields: [{ id: 'limit', label: 'Shuts off over', path: ['limit'], min: 0.1, max: 5, step: 0.1, u: 'A', dp: 1 }],
    states: { 1: { word: 'near its limit', text: 'near its {limit} A limit', tone: 'warn' }, 2: { word: 'off', text: 'gave {amps} A, over its {limit} A, and shut off', tone: 'bad', off: true } },
    model: 'function model(st, p, params, dt) {\n  if (st.over == null) st.over = 0;\n  st.over = p.amps > params.limit ? st.over + dt : 0;\n  const eff = params.best - 0.1 * p.amps / params.limit;\n  return { amps: params.quiet + params.volts * p.amps / (eff * p.volts), state: st.over > 0.02 ? 2 : p.amps > 0.8 * params.limit ? 1 : 0 };\n}\n' };
  assert.deepEqual(typeErrors('power', own), []);
  for (const [change, why] of [[{ params: { ...own.params, least: 30 } }, /params\.volts, least, most/], [{ model: 'function model(st, p, params, dt) { return { volts: 5 }; }' }, /^model/], [{ model: own.model.replace('p.volts)', 'p.charge)') }, /^model: line 5/], [{ kind: 'inverter' }, /^kind/]]) assert.match(typeErrors('power', { ...own, ...change }).join('\n'), why, JSON.stringify(change));
  assert.deepEqual([...typesAddDesign({ power: { tiny: own } }).errors], []); assert.deepEqual(converterTypes().map(T => T.id), ['boost5', 'reg5', 'tiny']);
  const w = boardWatts(C, PI), a = w / 5, eff = 0.92 - 0.1 * a / 0.5, pi = { 2: { supply: 'tiny' } }; let m = design(pi, { 'board:2': 10 }); assert.equal(convs(m), 'boost5 on 11: Flight controller; tiny on 10: Pi; reg5 on 10: servos'); near(draws()[10], (0.01 + 5 * a / (eff * 16)) * 16, 1e-5, 'its own law');
  near(converterAmps(converterType('tiny'), {}, w, 16), 0.01 + 5 * a / (eff * 16), 1e-6, 'in the plan too'); assert.deepEqual(powerIssues(C, cfg.comps).errors, []); C.wiring.power['board:2'] = 11; assert.match(powerIssues(C, cfg.comps).errors.join(), /Pi: the Tiny regulator takes 6–28 V, not Board pack, 1S \(.*\)\. Use a 5 V boost converter\./);
  assert.deepEqual(Object.keys(typesUsedBy(C, cfg.comps, cfg.battery).power), ['tiny'], 'the design carries it');
  // Near its limit it says so once; over it, it shuts off: what is on it is dead, the rest flies on
  design({ 2: { supply: 'tiny', watts: 2.2 } }, { 'board:2': 10 }); draws(100); assert.deepEqual(events, ['Pi\'s Tiny regulator: near its 0.5 A limit']);
  design({ 2: { supply: 'tiny', watts: 2.2, conv: { limit: 0.4 } } }, { 'board:2': 10 }); assert.equal(draws(10)[10] > 0, true); assert.equal(draws(60)[10] || 0, 0, 'it draws no more'); assert.equal(events.at(-1), 'Pi\'s Tiny regulator gave 0.44 A, over its 0.4 A, and shut off: Pi is off'); assert.equal(cargo.power, true); assert.equal(events.length, 2);
  // On the flight controller, that is the end of the power
  design({ 1: { supply: 'tiny', watts: 3 } }, { 'board:1': 10 }); draws(60); assert.equal(cargo.power, false); assert.match(events.at(-1), /^Flight controller's Tiny regulator gave .* shut off: Flight controller is off\. The motors stop\.$/); assert.equal(designPowered(), false); assert.equal(powerWhy(), 'Flight controller\'s Tiny regulator shut off, so Flight controller is off');
  // For the servos: their volts are gone, the latch stays where it is
  typesAddDesign({ power: { strong: { ...own, id: 'strong', label: 'Strong regulator', params: { ...own.params, volts: 6, limit: 0.3 } } } }); design({}, {}, { bec: 'strong' }); assert.equal(servoV(), 6); latchState(latch).drive = 0; for (let i = 0; i < 100; i++) { cargoStep(5e-4); draws(); }
  assert.equal(servoV(), 0); near(latchState(latch).pos, 1 - 0.0215 / 0.15, 0.01, 'it stopped on its way'); assert.match(events.at(-1), /^The servos' Strong regulator gave .* shut off: the servos let go, the latches have no power$/); assert.equal(cargo.power, true);
  assert.deepEqual(Object.keys(typesUsedBy(C, cfg.comps, cfg.battery).power), ['strong'], 'carried by the Battery settings');
  // Code that fails as it runs: it gives nothing, said once; the plan takes it as lossless
  typesAddDesign({ power: { bad: { ...own, id: 'bad', label: 'Bad', states: {}, model: 'function model(st, p, params, dt) { const a = [1, 2]; return { amps: a[p.amps > 0 ? 2 : 0] }; }' } } });
  design({ 2: { supply: 'bad' } }, { 'board:2': 10 }); draws(50); assert.equal(said.length, 1, said.join('\n')); assert.match(said[0], /^Converter Pi's Bad: /); assert.deepEqual(events, ['Pi\'s Bad stopped working: Pi is off']); near(converterAmps(converterType('bad'), {}, 1.6, 16), 0.1, 1e-9, 'the plan');
}
/* ── old designs: what they were set to is read as it was ── */
{ const w = boardWatts(C, PI); for (const [supply, id] of [['boost5', 'boost5'], ['reg5', 'reg5'], ['auto', 'boost5'], [undefined, 'boost5']]) { design({ 2: supply ? { supply } : {} }); assert.equal([...cargo.pmap.convs.values()].find(x => x.on.includes('Pi')).T.id, id, String(supply)); } for (const s of ['usb', 'direct5']) { design({ 2: { supply: s } }); near(draws()[11], w + boardWatts(C, FC) / 0.85 + 1.2, 1e-5, s); } }
console.log('Converters: LiftLab\'s as the fixed efficiencies were, shared by boards, the servos\' volts, one of your own that shuts off, code that fails.');
