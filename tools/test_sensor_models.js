// Sensor models in code and world fields (js/sensor-models.js, js/world-fields.js), and a design's own devices in the
// flight program (s.dev: js/rt-program.js, runner/fc/rt_core.c through the simulator's board.wasm).
//   node tools/test_sensor_models.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
const copy = x => JSON.parse(JSON.stringify(x));
// What the models read from the simulator, stood in for
Object.assign(global, {
  window: { addEventListener() {} }, envr: { ambient: 21, pressure: 101325, texture: 0.8, light: 1, wind: 0, windDir: 0, fields: [] }, S: { t: 0, battV: 11.1, battI: 3 },
  windVec: () => [2, 0, 0], flightAtmosphere: () => ({ rho: 1.2 }), cfg: { comps: [] }, sens: new Map(), cargo: { power: true }, onBoard: () => true,
});
for (const f of ['math.js', 'defaults-data.js', 'types.js', 'rt-program.js', 'world-fields.js', 'sensor-models.js']) vm.runInThisContext(JS(f), { filename: f });
global.randn = (() => { let k = 0; return () => [0.5, -1, 0.25, 0, 0, 0, 0, 0][k++ % 8]; })();

// The shipped device: a valid type, its model compiles; a dev needs outputs and a model; a broken model says where
const dev = sensorType('dev');
assert.deepEqual(typeErrors('sensor', dev), []);
assert.deepEqual(copy(typeOutputs(dev)), [['humidity', 1], ['temperature', 1]]);
assert.ok(typeErrors('sensor', { ...dev, outputs: {} }).some(e => /outputs/.test(e)));
assert.ok(typeErrors('sensor', { ...dev, model: undefined }).some(e => /needs a model/.test(e)));
assert.ok(typeErrors('sensor', { ...dev, probes: ['smell'] }).some(e => /probes/.test(e)));
assert.ok(typeErrors('sensor', { ...dev, model: 'function model(st, p, params, dt) {\n  return { humidity: p.nothing, temperature: 0 };\n}' }).some(e => /^model: line 2/.test(e)), 'a model error says its line');
assert.ok(typeErrors('sensor', { ...sensorType('baro'), model: 'function model(st, p, params, dt) { return { alt: p.pressure.alt }; }', probes: ['pressure'] }).length === 0, 'a barometer of its own model');
console.log('Device types: outputs, probes and models checked, errors with their line passed.');

// World fields: a number or a formula of x, y, z, t; checked; read where the sensor is; a map's are checked
envr.fields = [{ name: 'humidity', unit: '%', expr: '50 + z * 2 + t' }, { name: 'gas', unit: 'ppm', expr: '400' }];
S.t = 3; assert.equal(worldFieldAt('humidity', [0, 0, 1.5]), 56); assert.equal(worldFieldAt('gas', [9, 9, 9]), 400); assert.equal(worldFieldAt('none', [0, 0, 0]), 0);
assert.ok(worldFieldErrors({ name: 'x', expr: '1; }' }).length && worldFieldErrors({ name: '9x', expr: '1' }).length && worldFieldErrors({ name: 'ok', expr: 'q + 1' }).length);
assert.deepEqual(copy(worldFieldsDecode([{ name: 'a', unit: '', expr: 'x * 2' }])), [{ name: 'a', unit: '', expr: 'x * 2' }]);
assert.throws(() => worldFieldsDecode([{ name: 'a', expr: '1' }, { name: 'a', expr: '2' }]));
console.log('World fields: formulas, values where the sensor is, checks and map files passed.');

// One sample of the shipped device's model: it reads the field and the air where it is, with its noise and settings;
// its memory lags the change; a model that fails says why and reads nothing
const part = { id: 7, type: 'sensor', kind: 'dev', name: 'Humidity sensor 1', pos: [0, 0, 0], mount: [0, 0, 0], ...copy(dev.params), noise: 2, tau: 1 };
const I = [1, 0, 0, 0, 1, 0, 0, 0, 1], X = { ps: [0, 0, 0], vs: [0, 0, 0], Rs: I, RsT: I }, rt = {};
let o = sensorModelSample(part, dev, rt, 0.1, X);
assert.equal(+o.humidity.toFixed(4), 53 + 2 * 0.5); assert.equal(+o.temperature.toFixed(4), 21 + 0.2 * -1);
envr.fields = [{ name: 'humidity', unit: '%', expr: '80' }];
o = sensorModelSample(part, dev, rt, 0.1, X);
assert.ok(o.humidity > 53 && o.humidity < 60, 'it follows the air slowly: ' + o.humidity);
const bad = { ...dev, model: 'function model(st, p, params, dt) {\n  const a = new Array(4).fill(0);\n  return { humidity: a[9], temperature: 0 };\n}' };
assert.equal(sensorModelSample(part, bad, {}, 0.1, X), null);
const rt2 = {}; sensorModelSample(part, bad, rt2, 0.1, X); assert.ok(rt2.modelErr, 'its error is kept');
assert.deepEqual(copy(sensorModelReading('mag', { mag: [1, 2, 3] })), [1, 2, 3]);
assert.equal(devName('Humidity sensor 1'), 'humiditySensor1'); assert.equal(devName('2nd gas'), 'dev2ndGas'); assert.equal(devName('CO₂ meter'), 'cO2Meter');
console.log('Models: probes, world fields, noise, settings and memory; a failing model; readings by quantity; names passed.');

// The flight program: s.dev only when it reads it (so old programs are as they were), the oldest runtime that takes it
const devs = [{ name: 'hum', outputs: [['humidity', 1], ['temperature', 1]] }, { name: 'wind', outputs: [['v', 3]] }];
const project = { panel: { knobs: [{ name: 'arm', kind: 'switch' }], show: ['h', 'n'] }, constants: {},
  files: { tick: `function tick(st, s, knobs, dt) {
  const h = s.dev.hum != null ? s.dev.hum.humidity : -1;
  const n = s.dev.wind != null ? s.dev.wind.v[2] : -1;
  return { out: [1000], show: { h: h, n: n }, panic: 0 };
}` } };
const C = rtCompile(project, { devices: devs });
assert.deepEqual(C.errors, []); assert.equal(C.layout.s, 33 + 3 + 4);
const plain = rtCompile({ ...project, files: { tick: 'function tick(st, s, knobs, dt) { return { out: [1000], show: { h: s.t, n: 0 }, panic: 0 }; }' } }, { devices: devs });
assert.equal(plain.layout.s, 21); assert.equal(plain.devs, null);
assert.ok(/no devices of its own/.test(rtCompile(project, { devices: [] }).errors[0].reason));
assert.ok(/runtime takes 31/.test(rtCompile(project, { devices: Array.from({ length: 9 }, (_, i) => ({ name: 'd' + i, outputs: [['v', 3]] })) }).errors[0].reason));
const im = rtImage(C); assert.ok(im.tests > 0, 'its self-test runs with every device null');
console.log('Programs: s.dev compiles only when read, its layout and limits, the self-test passed.');

// On the simulator's board (the ESP32's runtime, built to WebAssembly): the values arrive; none sent: null
vm.runInThisContext(JS('board-wasm.js'), { filename: 'board-wasm.js' });
const cstr = (w, p, max) => { const b = new Uint8Array(w.memory.buffer, p, max); let n = 0; while (n < max && b[n]) n++; return Buffer.from(b.slice(0, n)).toString(); };
const w = new WebAssembly.Instance(new WebAssembly.Module(Buffer.from(BOARD_WASM_B64, 'base64')), { env: { i2c_xfer: () => -1, pow: Math.pow, atan2: Math.atan2, sin: Math.sin, cos: Math.cos, tan: Math.tan, asin: Math.asin, acos: Math.acos, atan: Math.atan, exp: Math.exp, log: Math.log } }).exports;
new Float32Array(w.memory.buffer, w.fr_ptr(), 3).set([1000, 500, 2500]); w.rt_setup(1, 0, 0.001);
new Uint8Array(w.memory.buffer, w.img_ptr(), im.img.length).set(im.img);
{ const e = w.rt_load(im.img.length); assert.equal(e, 0, 'it loads: ' + (e && w.txt_ptr ? cstr(w, w.txt_ptr(), 128) : '')); }
const io = new Float32Array(w.memory.buffer, w.rtio_ptr(), 40 + 16 + 31);
const tick = (t, dv) => { io.fill(0, 0, 40); io.set([t, 0, 0, 0, 0, 0, 9.8, 1], 0); io[18] = 0.001; io[31] = dv.length; io.set(dv, 56); w.rt_tick(); const n = w.rt_tel(), T = new Float32Array(w.memory.buffer, w.fr_ptr(), n); return [T[n - 2], T[n - 1]]; };
tick(0.001, []); assert.deepEqual(tick(0.002, []), [-1, -1], 'no driver: every device null');
assert.deepEqual(tick(0.003, [1, 61.5, 22, 1, 0, 0, 7]), [61.5, 7], 'the values arrive');
assert.deepEqual(tick(0.004, [0, 0, 0, 1, 0, 0, 3]), [-1, 3], 'one without a reading: null');
console.log('Board: device values reach the program through the runtime; none, or no reading: null passed.');

// Drivers in code (phase 5): the bus steps on the step runner. A read gives n bytes or none; a bad address, register or
// byte never reaches the bus; without a bus nothing answers.
{
  const src = `function f(st, a, r) {
  const b = i2cRead(a, r, 3);
  const ok = i2cWrite(a, 0x10, b.length, 255);
  return { n: b.length, b0: b.length ? b[0] : -1, b2: b.length ? u16(b[1], b[2]) : -1, ok: ok, s: s16(0xFF, 0xFE), k: bits(0xB4, 4, 4), y: byteAt(0x1234, 1) };
}`;
  const { num, rec, state } = RT;
  const P = rnCompileAll({ f: src }, { f: { names: ['st', 'a', 'r'], args: [state(), num, num], ret: rec({ n: num, b0: num, b2: num, ok: num, s: num, k: num, y: num }) } }, {});
  assert.deepEqual(P.errors, {}); rnVerify(P);
  const f = P.fns.f, run = (a, r) => { const A = rnArena(P); A[f.args[1].addr] = a; A[f.args[2].addr] = r; rnRun(P, A, 'f'); return rnRead(A, f.ret.addr, f.ret.t); };
  const sent = [];
  P.bus = (op, a, r, x) => op === 'r' ? (a === 0x38 ? [7, 1, 2] : null) : (sent.push([a, ...x]), true);
  assert.deepEqual(copy(run(0x38, 5)), { n: 3, b0: 7, b2: 258, ok: 1, s: -2, k: 11, y: 0x12 });
  assert.deepEqual(sent, [[0x38, 0x10, 3, 255]]);
  assert.equal(run(0x40, 5).n, 0, 'nothing at that address: no bytes');
  assert.equal(run(0x38, 300).n, 0); assert.equal(run(128, 0).ok, 0); assert.equal(run(56.5, 0).ok, 0);
  P.bus = (op, a, r, n) => op === 'r' ? [1, 2] : true; assert.equal(run(0x38, 0).n, 0, 'too few bytes: none');
  P.bus = (op, a, r, n) => op === 'r' ? [1, 2, 256] : true; assert.equal(run(0x38, 0).n, 0, 'not bytes: none');
  P.bus = null; assert.deepEqual([run(0x38, 0).n, run(0x38, 0).ok], [0, 0], 'no bus');
  assert.ok(/1 to 32/.test(rnCompileAll({ f: 'function f(st, a, r) { const b = i2cRead(a, r, a); return { n: 0, b0: 0, b2: 0, ok: 0, s: 0, k: 0, y: 0 }; }' }, { f: P.fns.f && { names: ['st', 'a', 'r'], args: [state(), num, num], ret: rec({ n: num, b0: num, b2: num, ok: num, s: num, k: num, y: num }) } }, {}).errors.f), 'n is written in the code');
  console.log('Bus steps: reads, writes, byte helpers, bad addresses, registers and bytes, no bus passed.');
}

// The shipped AHT20: its driver and chip compile; a broken one says where; in a program its errors are its device's
{
  const d = dev.drivers.aht20;
  assert.ok(typeof d.code === 'string' && typeof d.chip === 'string');
  const broken = { ...dev, drivers: { aht20: { ...d, code: d.code.replace('u16(b[4], b[5])', 'u16(b[4], b[5], q)') } } };
  assert.ok(typeErrors('sensor', broken).some(e => /^drivers\.aht20\.code: line \d+/.test(e)), typeErrors('sensor', broken).join('; '));
  assert.ok(typeErrors('sensor', { ...dev, drivers: { aht20: { ...d, chip: undefined } } }).some(e => /chip/.test(e)));
  assert.ok(typeErrors('sensor', { ...dev, drivers: { aht20: { ...d, addresses: [200] } } }).some(e => /addresses/.test(e)));
  const params = { ...copy(dev.params) }, drv = { code: d.code, addr: 0x38, params, ms: driverMs(params.rate) };
  const D = [{ name: 'hum', outputs: [['humidity', 1], ['temperature', 1]], driver: drv }, devs[1]];
  const C2 = rtCompile(project, { devices: D });
  assert.deepEqual(C2.errors, []); assert.deepEqual(C2.devKeys, ['dev0p100', 'dev1p0']);
  const E = rtCompile(project, { devices: [{ ...D[0], driver: { ...drv, code: broken.drivers.aht20.code } }, devs[1]] }).errors[0];
  assert.equal(E.file, 'driver of hum', JSON.stringify(E)); assert.ok(E.line == null && /^line \d+: /.test(E.reason), JSON.stringify(E));

  // On the simulator's board: the driver in the image reads the chip the simulator gives it (sensor-models.js
  // simChipXfer), as it reads the real one on the drone; what the model reads arrives, in the chip's 20-bit steps
  const part2 = { id: 9, type: 'sensor', kind: 'dev', name: 'Humidity sensor 1' };
  global.designDevices = () => [{ c: part2, name: 'hum', outputs: D[0].outputs, driver: { ...drv, chip: d.chip } }];
  global.sensorTypeOf = () => dev;
  sens.set(9, { latest: { humidity: 61.5, temperature: 22 } });
  const xfers = [];
  let wb = null; const env = { i2c_xfer: (...a) => { xfers.push(a[0]); return simChipXfer(wb, ...a); }, pow: Math.pow, atan2: Math.atan2, sin: Math.sin, cos: Math.cos, tan: Math.tan, asin: Math.asin, acos: Math.acos, atan: Math.atan, exp: Math.exp, log: Math.log };
  wb = new WebAssembly.Instance(new WebAssembly.Module(Buffer.from(BOARD_WASM_B64, 'base64')), { env }).exports;
  new Float32Array(wb.memory.buffer, wb.fr_ptr(), 3).set([1000, 500, 2500]); wb.rt_setup(1, 0, 0.001);
  const im2 = rtImage(C2); new Uint8Array(wb.memory.buffer, wb.img_ptr(), im2.img.length).set(im2.img);
  assert.equal(wb.rt_load(im2.img.length), 0, 'the program with its driver loads');
  const io2 = new Float32Array(wb.memory.buffer, wb.rtio_ptr(), 40 + 16 + 31);
  const tick2 = (t, dv) => { S.t = t; io2.fill(0, 0, 40); io2.set([t, 0, 0, 0, 0, 0, 9.8, 1], 0); io2[18] = 0.001; io2[31] = dv.length; io2.set(dv, 56); wb.rt_tick(); const n = wb.rt_tel(), T = new Float32Array(wb.memory.buffer, wb.fr_ptr(), n); return [T[n - 2], T[n - 1]]; };
  let r = null; const host = [1, 99, 99, 1, 0, 0, 5];   // (what the host gives: the driver's reading is over it)
  for (let k = 1; k <= 150; k++) { r = tick2(k * 0.001, host); if (k === 50) assert.deepEqual(r, [-1, 5], 'no reading before a measurement is done'); }
  assert.ok(xfers.length >= 2 && xfers.every(a => a === 0x38));
  assert.ok(r[0] === -1, 'measuring: still none at 150 ms ' + r);
  for (let k = 151; k <= 260; k++) r = tick2(k * 0.001, host);
  assert.ok(Math.abs(r[0] - 61.5) < 1e-3 && r[1] === 5, 'the chip\'s humidity, through the driver: ' + r);
  sens.get(9).latest = { humidity: 40, temperature: 22 };
  for (let k = 261; k <= 480; k++) r = tick2(k * 0.001, host);
  assert.ok(Math.abs(r[0] - 40) < 1e-3, 'it follows: ' + r);
  global.designDevices = () => [];                     // the chip gone (the part off the drone): null again
  for (let k = 481; k <= 800; k++) r = tick2(k * 0.001, host);
  assert.equal(r[0], -1, 'no chip: null');
  console.log('Drivers: the AHT20 type checks, errors in a program as its device\'s, and on the board against its simulated chip passed.');
}
