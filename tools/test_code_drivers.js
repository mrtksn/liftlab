// Drivers in code (js/sensor-drivers.js): every shipped driver reads its simulated chip back to what the model gave it,
// the design's drivers image, the upload with them, and the ESP32's size line. With a folder, it leaves there what the
// drivers did on the bus (drv_replay.txt), which the firmware's driver core replays (tools/test_drv_core.c).
//   node tools/test_code_drivers.js [folder]
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
Object.assign(global, {
  window: { addEventListener() {} }, envr: { ambient: 21, pressure: 101325, fields: [] }, S: { t: 0 },
  cfg: { comps: [] }, sens: new Map(), cargo: { power: true }, onBoard: () => true,
});
for (const f of ['math.js', 'defaults-data.js', 'types.js', 'rt-program.js', 'world-fields.js', 'sensor-models.js', 'sensor-drivers.js']) vm.runInThisContext(JS(f), { filename: f });
const OUT = process.argv[2];

// The shipped types: valid, each driver in code the firmware's driver 4
for (const k of ['imu', 'baro', 'mag', 'dev']) assert.deepEqual(typeErrors('sensor', sensorType(k)), [], k);
const P = typesTable('deviceProfiles');
for (const [k, id] of [['imu', 'mpu_code'], ['baro', 'bmp280_code'], ['baro', 'bmp180_code'], ['mag', 'hmc_code'], ['mag', 'qmc7983_code'], ['dev', 'aht20']]) assert.equal(P[k][id].id, 4, k + '.' + id);
assert.equal(P.imu.mpu.id, 1, 'the native drivers stay');
assert.ok(typeErrors('sensor', { ...sensorType('tof'), drivers: { x: { label: 'x', addresses: [41], code: DRIVER_NONE, chip: 'function chip(st, v, params, x) { return []; }' } } }).some(e => /IMU, a barometer, a compass or a device/.test(e)));
console.log('Types: the shipped drivers in code check, each the firmware\'s driver 4; the native ones stay passed.');

// Each through its simulated chip: what the model read comes back, in the chip's steps. The bus is recorded for the
// C replay: every transfer and what came back, and the driver's own reading.
const rec = [];   // { key, role, k, calls: [{ t, xfers, out }] }
let bus = null;   // (the transfers of the call under way)
const simBus0 = simBus;
global.simBus = b => { const f = simBus0(b); return (op, a, r, x) => { const res = f(op, a, r, x); bus.push(op === 'r' ? { op, a, r, n: x, b: res } : { op, a, bytes: Array.from(x), ok: res ? 1 : 0 }); return res; }; };
function through(kind, id, v, { n = 40, period = 0.02, check, change } = {}) {
  const t = sensorType(kind), d = t.drivers[id], c = { id: 1, type: 'sensor', kind, name: kind };
  const params = Object.fromEntries(sensorTypeParams(t).map(k => [k, +t.params[k] || 0]));
  const drv = { t, id, code: d.code, chip: d.chip, addr: d.addresses[0], board: 7, params, ms: kind === 'imu' ? 0 : Math.round(period * 1000) };
  global.partDriver = () => drv;
  cfg.comps = [c]; sens.clear(); const rt = {}; sens.set(1, rt);
  const m = sensorCode(t, 'driver', d.code, driverConstsOf(drv)), calls = [];
  let last = null, got = 0;
  for (let i = 0; i < n; i++) {
    S.t = Math.round((i + 1) * period * 1e6) / 1e6; bus = [];
    if (change && i === change.at) v = change.v;
    const r = sensorDriverPass(c, rt, v);
    assert.ok(!rt.drvErr && !rt.chipErr, kind + '.' + id + ': ' + (rt.drvErr || rt.chipErr));
    const o = rnRead(rt.drvArena, m.f.ret.addr, m.f.ret.t);
    calls.push({ t: S.t, xfers: bus, out: o == null ? null : typeOutputs(t).flatMap(([k]) => [].concat(o[k])) });
    if (r != null) { last = r; got++; }
  }
  assert.ok(got > 0, kind + '.' + id + ': no reading');
  check(last, got);
  rec.push({ kind, id, calls, drv });
  return last;
}
const near = (a, b, tol, what) => [].concat(a).forEach((x, i) => assert.ok(Math.abs(x - [].concat(b)[i]) <= tol, `${what}: ${a} vs ${b}`));
{
  const v = { gyro: [0.1, -0.2, 0.3], accel: [0.5, -0.3, 9.7] };
  through('imu', 'mpu_code', v, { n: 10, period: 0.002, check: (r, got) => {
    assert.equal(got, 9, 'a reading every sample once it is set up');
    near(r.gyro, v.gyro, 2000 * Math.PI / 180 / 32768, 'gyro'); near(r.accel, v.accel, 8 * 9.80665 / 32768, 'accel');
  } });
}
through('baro', 'bmp280_code', 0, { change: { at: 5, v: 5 }, check: r => near(r, 5, 0.05, 'BMP280 5 m up') });
through('baro', 'bmp180_code', 0, { n: 60, change: { at: 20, v: 5 }, check: (r, got) => { assert.ok(got > 20, 'BMP180: a reading every 2nd or 3rd call ' + got); near(r, 5, 0.3, 'BMP180 5 m up'); } });
const M = [0.5, 0.05, -0.866];
through('mag', 'hmc_code', M, { check: r => near(r, M, 1.5 / 1090 * 100 / 50, 'HMC5883L') });
through('mag', 'qmc7983_code', M, { check: r => near(r, M, 1.5 / 30 / 50, 'QMC7983') });
through('dev', 'aht20', { humidity: 61.5, temperature: 22 }, { period: 0.1, check: r => { near(r.humidity, 61.5, 1e-3, 'humidity'); near(r.temperature, 22, 1e-3, 'temperature'); } });
// Off the drone, or no power: nothing answers; the driver gives nothing
{
  const t = sensorType('mag'), d = t.drivers.hmc_code, c = { id: 1, type: 'sensor', kind: 'mag', name: 'm' };
  global.partDriver = () => ({ t, id: 'hmc_code', code: d.code, chip: d.chip, addr: 30, board: 7, params: {}, ms: 20 });
  cfg.comps = [c]; sens.clear(); const rt = {}; sens.set(1, rt); cargo.power = false;
  for (let i = 0; i < 5; i++) { S.t += 0.02; bus = []; assert.equal(sensorDriverPass(c, rt, M), null); }
  cargo.power = true;
}
console.log('Simulator: the MPU6050, BMP280, BMP180, HMC5883L, QMC7983 and AHT20 read their chips back to what the models gave; no power: nothing passed.');

// The design's drivers: its sensors', in an image; its devices each in place (p0 for one without a driver in code)
{
  const core = { id: 7, tasks: ['core'] }, parts = [
    { id: 1, type: 'sensor', kind: 'imu', name: 'IMU' }, { id: 2, type: 'sensor', kind: 'mag', name: 'Compass' },
    { id: 3, type: 'sensor', kind: 'dev', name: 'Air' }, { id: 4, type: 'sensor', kind: 'dev', name: 'Other' }];
  const drvOf = { 1: rec[0].drv, 2: rec[3].drv, 3: rec[5].drv };
  Object.assign(global, { boardOf: () => core, wiredTo: () => core, computers: () => ({}), partDriver: c => drvOf[c.id] || null,
    designDevices: () => parts.filter(c => c.kind === 'dev').map(c => ({ c, name: c.name.toLowerCase(), outputs: c.id === 3 ? [['humidity', 1], ['temperature', 1]] : [['v', 2]] })) });
  const L = designDrivers(parts);
  assert.deepEqual(L.map(d => d.key), ['imu_p0', 'mag_p20', 'dev0_p100', 'dev1_p0']);
  const im = rtDriversImage(L);
  assert.deepEqual(im.errors, []); assert.ok(im.img.length < DRV_IMG_MAX, im.bytes);
  assert.deepEqual(rtDriversImage([]), { img: null, bytes: 0, errors: [] });
  const bad = rtDriversImage([{ ...L[0], code: L[0].code.replace('s16(b[8], b[9])', 's16(b[8])') }]);
  assert.equal(bad.errors[0].file, 'driver of IMU'); assert.ok(bad.errors[0].line == null && /^line \d+: /.test(bad.errors[0].reason), JSON.stringify(bad.errors[0]));
  Object.assign(global, { designDevices: () => [] });
  assert.deepEqual(designDrivers(parts.slice(0, 1)).map(d => d.key), ['imu_p0'], 'no devices: none of theirs');
  global.partDriver = () => null; assert.deepEqual(designDrivers(parts), [], 'none in code: no drivers');
  Object.assign(global, { designDevices: () => [{ c: parts[3], name: 'other', outputs: [['v', 2]] }, { c: { id: 5, type: 'joint', name: 'Hip' }, name: 'hip', outputs: [['angle', 1]] }] });
  assert.deepEqual(designDrivers(parts).map(d => d.key), ['dev0_p0'], 'a motor that says something comes after the devices: each device has its place');

  // What goes to the ESP32: the program, then its drivers; only to a firmware that takes them
  const prog = Uint8Array.from({ length: 40 }, (_, i) => i), up = rtUpload(prog, im.img);
  assert.equal(up.length, 40 + im.img.length + 8); assert.equal(rtUpload(prog, null), prog);
  const dv = new DataView(up.buffer); assert.equal(dv.getUint32(up.length - 4, true), 0x31565244); assert.equal(dv.getUint32(up.length - 8, true), im.img.length);
  const z = rtSizeFrom('runtime size: 2048 words of steps, 7168 numbers of memory, 40960-byte images; 64 knobs; esp32, PSRAM 0 KB; drivers 12288-byte images, 4096 numbers');
  assert.equal(z.drivers, 12288); assert.equal(z.driverArena, 4096); assert.equal(z.img, 40960);
  assert.equal(rtSizeFrom('runtime size: 2048 words of steps, 7168 numbers of memory, 40960-byte images; 64 knobs; esp32, PSRAM 0 KB').drivers, 0);
  assert.ok(/flash the new firmware/.test(rtDriversWhy(im.img, { drivers: 0 }))); assert.ok(/flash the new firmware/.test(rtDriversWhy(im.img, null)));
  assert.equal(rtDriversWhy(im.img, z), ''); assert.equal(rtDriversWhy(null, null), '');
  console.log('Drone: the design\'s drivers in order, their image and its errors, the upload with them, the firmware that takes them passed.');

  if (OUT) {   // two images (one sensor of a kind in each), and what every driver did on the bus
    const im2 = rtDriversImage([{ key: 'baro_p20', name: 'b', outputs: [['alt', 1]], code: rec[2].drv.code, addr: 119, params: rec[2].drv.params },
      { key: 'mag_p20', name: 'q', outputs: [['mag', 3]], code: rec[4].drv.code, addr: 45, params: rec[4].drv.params },
      { key: 'imu_p0', name: 'i', outputs: [['gyro', 3], ['accel', 3]], code: rec[0].drv.code, addr: 104, params: rec[0].drv.params }]);
    const im1 = rtDriversImage([{ key: 'baro_p20', name: 'b', outputs: [['alt', 1]], code: rec[1].drv.code, addr: 118, params: rec[1].drv.params }, ...L.filter(d => d.key !== 'imu_p0')]);
    assert.deepEqual(im1.errors, []); assert.deepEqual(im2.errors, []);
    const hex = b => b == null ? '-' : b.length ? Buffer.from(b).toString('hex') : '.';
    const lines = [`upload ${hex(up)} ${prog.length}`];
    const role = { imu: 1, baro: 2, mag: 3, dev: 4 };
    const run = (img, which) => {
      lines.push(`image ${hex(img)}`);
      for (const r of which) {
        lines.push(`driver ${role[r.kind]} 0 ${r.calls.length}`);
        for (const c of r.calls) {
          lines.push(`call ${Math.round(c.t * 1e6)} ${c.xfers.length} ${c.out ? c.out.length : 0}`);
          for (const x of c.xfers) lines.push(x.op === 'r' ? `r ${x.a} ${x.r} ${x.n} ${hex(x.b)}` : `w ${x.a} ${hex(x.bytes)} ${x.ok}`);
          if (c.out) lines.push('out ' + c.out.map(v => Math.fround(v).toPrecision(9)).join(' '));
        }
      }
    };
    run(im1.img, [rec[1], rec[3], rec[5]]);   // BMP280, HMC5883L, AHT20 (dev0)
    run(im2.img, [rec[2], rec[4], rec[0]]);   // BMP180, QMC7983, MPU6050
    fs.writeFileSync(path.join(OUT, 'drv_replay.txt'), lines.join('\n') + '\n');
    console.log('Replay: what the drivers did on the bus, for the C driver core, in ' + path.join(OUT, 'drv_replay.txt'));
  }
}
