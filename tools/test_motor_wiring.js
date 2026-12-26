'use strict';
// How the joints' motors are wired (js/motor-wiring.js): the pins they get by themselves, chosen ones, the buses; what is
// wrong with a wiring; the ESP32's settings lines, in the order it takes them; and its answers to them.
const assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm');
const ctx = vm.createContext({ console, atob, window: { addEventListener() {} }, LAWS: {}, RN_TASK_FORMULAS: {}, Map, Set });
for (const f of ['math', 'defaults-data', 'types', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'board-hardware', 'motor-models', 'power-models', 'motor-drivers', 'motor-wiring', 'hardware', 'driver-presets', 'boards', 'link', 'part-geometry', 'designs', 'software', 'board-pinouts']) vm.runInContext(fs.readFileSync('js/' + f + '.js', 'utf8'), ctx, { filename: f });
vm.runInContext('this.A = { hardwarePlan, hardwareSettings, hardwarePart, hardwarePinClaims, hardwareOverview, wiringRefusal, jointWiring, ESP_PROFILES, motorType, TYPES, typeErrors, typesSetLayer, propDriver, motorChoices, motorPresetOf, motorUse, motorTypeId, jointWired, chipName };', ctx);
const A = ctx.A, plain = x => JSON.parse(JSON.stringify(x));
const joint = (id, mtype, more = {}) => ({ id, type: 'joint', name: 'J' + id, pos: [0, 0, 0], ...(mtype ? { mtype } : {}), ...more });
const prop = id => ({ id, type: 'motor', name: 'M' + id, pos: [0, 0, 0] });
const design = (kind, parts = {}, board = {}) => ({ boards: [{ id: 1, kind, name: 'FC', tasks: ['core'] }], wiring: { parts, boards: { 1: board } } });
const plan = (C, comps) => A.hardwarePlan(C, comps, C.boards[0]);
const lines = (C, comps) => { const p = plan(C, comps); assert.deepEqual([...p.errors], []); return [...A.hardwareSettings(p)]; };
const pins = (C, c, comps) => { const p = A.hardwarePart(C, c, comps); return ['pin', 'pinB', 'pinC', 'encA', 'encB'].map(k => p[k]).filter(x => x !== undefined); };
const CLEARS = ['drives=', 'enc_counts=', 'servo_stop=', 'servo_bus=-1', 'can=-1'];
const OWN = /^(drive|enc_|servo_stop|servo_bus|can=)/;

/* ── a rover: two gear motors on a DRV8833 each, their encoders counted ── */
{
  const R = [joint(1, 'gearmotor', { counts: 1632 }), joint(2, 'gearmotor', { counts: 1632 })];
  let C = design('esp32'), L = lines(C, R);
  assert.deepEqual(L.slice(0, 5), CLEARS, 'first everything of another design is cleared');
  assert.deepEqual([pins(C, R[0], R), pins(C, R[1], R)], [[13, 4, 34, 35], [33, 32, 36, 39]], 'encoders get the pins that only listen');
  assert.deepEqual(L.filter(l => OWN.test(l)).slice(5), ['drive_a=13,33', 'drive_b=4,32', 'drive_lo=-1,-1', 'drive_hi=1,1', 'drive_stop=0,0', 'drive_brake=3,3', 'enc_a=34,36', 'enc_b=35,39', 'drives=1,1', 'enc_counts=1632,1632'], 'a drive is told its kind last, an encoder its counts');
  assert.ok(L.indexOf('i2c=21,22') < L.indexOf('drive_a=13,33') && L.includes('motors=') && L.includes('servos='));
  assert.equal(plan(C, R).warnings.filter(w => /made for|carries|needs/.test(w)).length, 0, 'no battery: nothing to say of its volts');
  // the chip decides the inputs, what the setting may be and the PWM's speed
  C = design('esp32', { 1: { driver: 'tb6612' }, 2: { driver: 'l293d' } }); L = lines(C, R);
  assert.deepEqual([pins(C, R[0], R), pins(C, R[1], R)], [[13, 4, 33, 34, 35], [32, 14, 27, 36, 39]]);
  assert.ok(L.includes('drives=3,3') && L.includes('drive_c=33,27') && L.includes('drive_brake=3,2') && L.includes('brushed_hz=5000'), L.join(' '));
  C = design('esp32', { 1: { driver: 'mosfet' }, 2: { driver: 'drv8838' } }); L = lines(C, R);
  assert.ok(L.includes('drives=2,2') && L.includes('drive_a=13,4') && L.includes('drive_b=-1,33') && L.includes('drive_lo=0,-1'), 'a MOSFET: one way, one pin; ' + L.join(' '));
  assert.ok(L.includes('brushed_hz=20000'));
  // what it does when its program stops, and its duty limit
  assert.ok(lines(design('esp32'), [{ ...R[0], stop: 'off', maxDuty: 0.7, brakes: false }, R[1]]).join(' ').includes('drive_lo=-0.7,-1 drive_hi=0.7,1 drive_stop=2,0 drive_brake=2,3'));
  assert.ok(lines(design('esp32', { 1: { driver: 'l9110s' } }), [{ ...R[0], stop: 'off' }, R[1]]).includes('drive_stop=0,0'), 'an L9110S can\'t let go');
}
/* ── pins: a part added at the end moves none; a chosen pin moves only the one it is taken from ── */
{
  const L = Array.from({ length: 4 }, (_, i) => joint(i + 1, 'gearmotor')), of = (C, comps) => comps.map(c => pins(C, c, comps));
  const three = of(design('s3'), L.slice(0, 3)), four = of(design('s3'), L);
  assert.deepEqual(four.slice(0, 3), three); assert.equal(new Set(four.flat()).size, 8);
  for (const g of four.flat()) assert.ok(A.ESP_PROFILES.s3.pins.includes(g) && ![17, 18].includes(g), 'usable, and not the I²C pins');
  const C = design('s3', { 4: { pin: four[0][0] } }), now = of(C, L);
  assert.equal(now[3][0], four[0][0]); assert.deepEqual([now[0][1], now[1], now[2], now[3][1]], [four[0][1], four[1], four[2], four[3][1]]);
  assert.ok(!four.flat().slice(0, -2).includes(now[0][0]) && now[0][0] !== now[3][0], 'the first one moved to a free pin: ' + now[0]);
  assert.deepEqual([...plan(C, L).errors], []);
  // something else on the board takes one: a battery input, a servo bus's direction
  const bat = design('s3', {}, { batteryPin: four[0][0], batteryDivider: 11 }); assert.deepEqual([...plan(bat, L).errors], []); assert.notEqual(of(bat, L)[0][0], four[0][0]);
  assert.deepEqual(of(bat, L).slice(1), four.slice(1));
  // propellers and hobby servos keep the board's own pins for them
  const both = [prop(11), prop(12), joint(13), joint(14), ...L.slice(0, 1)], D = design('s3');
  assert.deepEqual(both.slice(0, 4).map(c => A.hardwarePart(D, c, both).pin), [4, 5, 12, 13]); assert.ok(!pins(D, L[0], both).some(g => [4, 5, 12, 13].includes(g)));
  // more servos than the board has servo pins for: free ones
  const many = Array.from({ length: 5 }, (_, i) => joint(20 + i)); assert.deepEqual(many.slice(0, 2).map(c => A.hardwarePart(D, c, many).pin), [12, 13]);
  assert.deepEqual([...plan(D, many).errors], []); assert.equal(new Set(many.map(c => A.hardwarePart(D, c, many).pin)).size, 5);
  // one moved to another board has its pin still to be chosen; a chosen pin twice is an error
  assert.ok(plan(design('s3', { 20: { board: 1, pin: -1 } }), many).errors.length, 'no pin: said');
  assert.ok(plan(design('s3', { 1: { pin: 21 }, 2: { pinB: 21 } }), L).errors.some(e => /GPIO 21: .*J1 IN1.*J2 IN2.*overlap/.test(e)), plan(design('s3', { 1: { pin: 21 }, 2: { pinB: 21 } }), L).errors.join('|'));
  // only pins the header brings out
  const mini = design('s3mini'), hdr = new Set(vm.runInContext('(C => modelPins(boardModel(C, C.boards[0])).map(p => p.gpio))', ctx)(mini)); for (const g of of(mini, L).flat()) assert.ok(hdr.has(g), 'on the header: ' + g);
}
/* ── buses ── */
{
  const B = [joint(1, 'sts3215', { busId: 1 }), joint(2, 'sts3215', { busId: 2, by: 1 }), joint(3, 'damiao', { busId: 1 }), joint(4)];
  let C = design('esp32'), L = lines(C, B);
  assert.deepEqual(L.filter(l => OWN.test(l)).slice(5), ['drive_lo=-3.1416,-5.4454,-3.1416', 'drive_hi=3.1416,5.4454,3.1416', 'drive_stop=1,0,1', 'drive_brake=3,3,3', 'servo_bus=4,13,-1,1000000', 'can=32,33,1000', 'drives=4,4,5'], L.join(' '));
  assert.ok(L.indexOf('servo_bus=4,13,-1,1000000') < L.indexOf('drives=4,4,5') && L.includes('servos=16'));
  C = design('esp32', {}, { servoTx: 27, servoRx: 34, servoDir: 14, servoBaud: 500000, canBaud: 250000 }); L = lines(C, B);
  assert.ok(L.includes('servo_bus=27,34,14,500000') && L.some(l => /^can=\d+,\d+,250$/.test(l)), L.join(' '));
  const err = (C, comps, re) => assert.ok(plan(C, comps).errors.some(e => re.test(e)), re + ': ' + plan(C, comps).errors.join(' | '));
  const warn = (C, comps, re) => assert.ok(plan(C, comps).warnings.some(e => re.test(e)), re + ': ' + plan(C, comps).warnings.join(' | '));
  err(design('esp32'), [B[0], { ...B[1], busId: 1 }], /J1 and J2 are both number 1 on the Servo bus/);
  assert.deepEqual([...plan(design('esp32'), [B[2], joint(5, 'robstride', { busId: 1 })]).errors], [], 'on CAN, two makes may share a number');
  err(design('esp32'), [B[2], { ...B[2], id: 5, name: 'J5' }], /both number 1 on the CAN bus/);
  err(design('esp32', {}, { servoTx: 34 }), B, /Servo bus TX: GPIO 34 can't drive/);
  err(design('esp32', {}, { canBaud: 300000 }), B, /CAN bus: 125, 250, 500 or 1000/);
  warn(design('esp32'), [B[0], joint(5, 'dynamixel-x', { busId: 2 })], /Servo bus: J1 comes set to 1000000 bit\/s, J5 to 57600/);
  assert.ok(!plan(design('esp32', {}, { servoBaud: 57600 }), [B[0], joint(5, 'dynamixel-x', { busId: 2 })]).warnings.some(w => /comes set/.test(w)), 'a speed that was chosen');
  assert.deepEqual([...A.hardwarePinClaims(C, B, C.boards[0])].filter(x => x.bus).map(x => [x.key, x.pin]), [['servoRx', 34], ['servoTx', 27], ['servoDir', 14], ['canRx', 33], ['canTx', 32]]);
}
/* ── what a board can't do ── */
{
  const G = n => Array.from({ length: n }, (_, i) => joint(i + 1, 'gearmotor', { counts: 500 })), err = (C, comps) => plan(C, comps).errors.join(' | ');
  assert.match(err(design('c3'), G(1)), /1 encoders; ESP32-C3.* counts none/); assert.match(err(design('s3'), G(5)), /10 PWM outputs; .* has 8/); assert.match(err(design('s3'), G(5)), /5 encoders; .* counts 4/);
  assert.match(err(design('esp32'), Array.from({ length: 9 }, (_, i) => joint(i + 1))), /9 servos; it drives 8/);
  assert.match(err(design('esp32'), Array.from({ length: 13 }, (_, i) => joint(i + 1, 'sts3215', { busId: i + 1 }))), /13 motors on bridges and buses; it drives 12/);
  // an older board type of one's own, from before encoders and CAN were asked for: its chip's
  const mine = { ...plain(A.TYPES.boards.s3), id: 'mine' }; delete mine.firmware.encoders; delete mine.firmware.can; assert.deepEqual([...A.typeErrors('board', mine)], []);
  A.typesSetLayer('library', { boards: { mine } }); assert.equal(A.ESP_PROFILES.mine.encoders, 4); assert.equal(A.ESP_PROFILES.mine.can, true); A.typesSetLayer('library', {});
}
/* ── against what it runs on ── */
{
  const pack = (cells, id = 9) => ({ id, type: 'mass', battery: true, name: 'Pack', mass: 0.1, pos: [0, 0, 0], pack: { cells, capacity: 1, rInt: 0.05, maxA: 20 } });
  const say = (cells, j, parts = {}) => { const p = plan(design('esp32', parts), [j, pack(cells)]); return [...p.errors, ...p.warnings].filter(s => /made for|carries|takes|needs|gives/.test(s)).join(' | '); };
  const g = joint(1, 'gearmotor');
  assert.match(say(3, g), /J1 is made for 6 V; Pack gives it up to 12\.6 V.*|Pack gives up to 12\.6 V; its DRV8833 takes 10\.8 V/); assert.match(say(3, g), /its DRV8833 takes 10\.8 V/);
  assert.equal(say(2, { ...g, maxDuty: 0.7 }), '', 'a duty limit keeps it to its volts'); assert.match(say(2, g), /made for 6 V; Pack gives it up to 8\.4 V/);
  assert.match(say(1, g, { 1: { driver: 'l293d' } }), /its L293D needs 4\.5 V/); assert.match(say(2, { ...g, stallAmps: 3 }, { 1: { driver: 'l9110s' } }), /takes 3 A when it stalls; its L9110S carries 0\.8 A/);
  assert.match(say(3, joint(1, 'sts3215', { busId: 1 })), /J1 is made for 7\.4 V; Pack gives it up to 12\.6 V/); assert.equal(say(2, joint(1, 'sts3215', { busId: 1 })), ''); assert.match(say(1, joint(1, 'damiao', { busId: 1 })), /made for 24 V; Pack gives it 4\.2 V at most/);
}
/* ── a propeller motor's driver: its own type's signal, else its wiring's ── */
{
  const m = { ...prop(1), mtype: 'brushed' }, C = design('s3'); assert.equal(A.propDriver(C, m), 'brushed'); assert.equal(A.propDriver(C, prop(1)), 'pwm'); assert.equal(A.propDriver(design('s3', { 1: { driver: 'brushed' } }), prop(1)), 'brushed');
  assert.ok(lines(C, [m]).includes('motor_driver=1'));
}
/* ── in the lists and drawings ── */
{
  const R = [joint(1, 'gearmotor', { counts: 1632 }), joint(2, 'sts3215', { busId: 3 }), joint(3), joint(4, 'damiao', { busId: 1 })], C = { ...design('esp32', { 1: { driver: 'l293d' } }), ground: { kind: 'mac', name: 'Ground' } };
  const rows = plain(A.hardwareOverview(C, R)).groups.find(g => g.id === 1).rows.filter(r => /^J|bus$/.test(r.device)).map(r => [r.device, r.connection, r.note]);
  assert.deepEqual(rows, [['J1', 'GPIO 13 → PWM; GPIO 4 → IN1; GPIO 33 → IN2', 'L293D · 5000 Hz PWM'], ['J1 encoder', 'GPIO 34 ← A; GPIO 35 ← B', '1632 counts a turn · no pull-ups on these pins: it needs its own'], ['J2', 'Servo bus, ID 3', 'Feetech STS3215 bus servo'],
    ['J3', 'GPIO 16 → servo signal', '50 Hz PWM'], ['J4', 'CAN bus, ID 1', 'Damiao joint motor'], ['Servo bus', 'GPIO 32 ← RX; GPIO 14 → TX', '1 Mbit/s · through a servo adapter: one wire to the motors'], ['CAN bus', 'GPIO 27 ← RX; GPIO 26 → TX', '1 Mbit/s · through a 3.3 V CAN transceiver, 120 Ω at both ends']]);
  const uses = vm.runInContext('(C, comps) => boardPinUses(C, comps, C.boards[0])', ctx)(C, R), say = k => (uses.get(k) || []).map(u => u.text + ' (' + u.kind + ')').join('; ');
  assert.deepEqual([13, 35, 32, 26, '3v3', '5v'].map(say), ['L293D PWM → J1 (pwm)', 'Encoder B ← J1 (signal)', 'Servo bus RX ← J2 (rx)', 'CAN bus TX → J4 (tx)', '3.3 V → J1 encoder, CAN transceiver (v33)', '5 V → J3 (v5)']);
  // a pin chosen in a drawing goes to its own place in the design
  const W = plain(C); vm.runInContext(fs.readFileSync('js/hardware-ui.js', 'utf8').match(/^function applyPinChanges[^]*?^}/m)[0] + '\nthis.pick = applyPinChanges;', ctx);
  ctx.pick(W, new Map([['a', { field: { board: 1, key: 'part1' }, value: 26 }], ['b', { field: { board: 1, key: 'part1.pinC' }, value: 27 }], ['c', { field: { board: 1, key: 'part1.encA' }, value: 25 }], ['d', { field: { board: 1, key: 'servoTx' }, value: 17 }]]));
  assert.deepEqual(plain(W.wiring), { parts: { 1: { driver: 'l293d', pin: 26, pinC: 27, encA: 25 } }, boards: { 1: { servoTx: 17 } } });
}
/* ── choosing a motor: its type, the model of it; what the one before was set to goes, its wires too ── */
{
  const R = [joint(1, null, { range: 30, rate: 500, mass: 0.02, manual: 12, servoPhysics: { stallW: 8 }, stop: 'hold', hingeAz: 90 }), joint(2, 'sts3215'), joint(3, 'sts3215', { busId: 2 }), prop(4)];
  const W = { 1: { board: 1, pin: 5, center: 1480 }, 4: { pin: 1, driver: 'pwm' } }, C = design('esp32', W); ctx.cfg = { comps: R, computers: C };
  assert.deepEqual(plain(A.motorChoices(R[0])).map(x => x[0]).sort(), ['damiao', 'dynamixel-x', 'gearmotor', 'robstride', 'servo', 'servo360', 'sts3215']);
  assert.deepEqual(plain(A.motorChoices(R[3])).map(x => x[0]).sort(), ['brushed', 'brushless']);
  A.motorUse(R[0], 'sts3215', W, R);
  assert.deepEqual(plain(R[0]), { id: 1, type: 'joint', name: 'J1', pos: [0, 0, 0], mtype: 'sts3215', mass: 0.055, manual: 0, hingeAz: 90, busId: 3 }, 'as its type comes, with a number no other has');
  assert.deepEqual(plain(W[1]), { board: 1 }); assert.equal(A.motorPresetOf(R[0]), '7v4');
  Object.assign(R[0], plain(A.TYPES.motors.sts3215.presets.choices['12v'].values)); assert.equal(A.motorPresetOf(R[0]), '12v'); R[0].mass = 0.06; assert.equal(A.motorPresetOf(R[0]), '12v', 'it may weigh something else'); R[0].torque = 2; assert.equal(A.motorPresetOf(R[0]), 'custom');
  A.motorUse(R[0], 'gearmotor', W, R); assert.equal(R[0].busId, undefined); assert.equal(R[0].torque, undefined); assert.equal(A.motorPresetOf(R[0]), 'tt'); assert.deepEqual(plain(A.jointWired(C, R, R[0])), { ok: true, text: 'DRV8833 · GPIO 13, GPIO 4', facts: [['Pins', 'GPIO 13, GPIO 4'], ['Driver', 'DRV8833']] });
  assert.deepEqual(plain(A.jointWired(C, R, R[1])), { ok: true, text: 'Servo bus, ID 1', facts: [['Bus', 'Servo bus'], ['ID', '1']] });
  A.motorUse(R[3], 'brushed', W, R); assert.deepEqual([R[3].mtype, plain(W[4])], [undefined, { pin: 1, driver: 'brushed' }]); assert.equal(A.propDriver(C, R[3]), 'brushed'); assert.equal(A.motorTypeId(R[3]), 'brushed');
  A.motorUse(R[3], 'brushless', W, R); assert.equal(A.motorTypeId(R[3]), 'brushless');
}
/* ── the board's answers ── */
{
  const none = [...CLEARS, 'tof=-1', 'motors=4'], robot = [...CLEARS, 'drive_a=4', 'drives=1', 'enc_a=5', 'enc_counts=100', 'servo_bus=1,2,-1,1000000', 'tof=82'], no = (L, s) => { const r = A.wiringRefusal(L, s); return r && (r.needs || r.says); };
  for (const k of ['drives', 'enc_counts', 'servo_stop', 'servo_bus', 'can', 'tof']) assert.equal(no(none, 'unknown setting ' + k), null, 'an older firmware has nothing to clear: ' + k);
  assert.equal(no(robot, 'set drives=1'), null); assert.equal(no(robot, 'saved; reboot to use them'), null);
  assert.equal(no(robot, 'unknown setting drives'), 'Motors on a bridge or a bus need updated flight firmware'); assert.equal(no(robot, 'unknown setting drive_a'), 'Motors on a bridge or a bus need updated flight firmware');
  assert.equal(no(robot, 'unknown setting enc_a'), 'Encoders need updated flight firmware'); assert.equal(no(robot, 'unknown setting servo_bus'), 'A servo bus needs updated flight firmware'); assert.equal(no(robot, 'unknown setting tof'), 'TOF250 needs updated flight firmware');
  assert.equal(no(robot, 'unknown setting can'), null); assert.equal(no(robot, 'drive 1: GPIO 4 is used twice'), 'drive 1: GPIO 4 is used twice'); assert.equal(no(none, 'unknown setting motors'), 'unknown setting motors');
}
console.log('Motor wiring checks passed: automatic and chosen pins, bridges\' chips, encoders, both buses, limits, volts and amps, the lines and the board\'s answers.');
