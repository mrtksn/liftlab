// LiftLab's own sensors are models in code in their definitions (defaults/types/sensors/, run by js/sensor-models.js).
// What they read is what the simulator read when their models were written into it: the laws below, kept as they were,
// draw for draw from the same noise seed; and with the world's Sensor effects, on and off.
//   node tools/test_sensor_laws.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
Object.assign(global, { window: { addEventListener() {} }, envr: { sensorEffects: false }, S: { t: 0 }, cfg: { comps: [] }, sens: new Map(), cargo: { power: true }, onBoard: () => true });
for (const f of ['math.js', 'defaults-data.js', 'types.js', 'sensor-models.js']) vm.runInThisContext(JS(f), { filename: f });

/* ── the laws, as js/laws.js had them ── */
function imuModel(w, f, vib, p, st, dt) {
  if (!st.bg) {
    st.bg = [0, 1, 2].map(() => randn() * p.gyroBias); st.ba = [0, 1, 2].map(() => randn() * p.accBias);
    const mis = () => { const e = [0, 1, 2].map(() => randn() * (p.misalign || 0)); return [1, -e[2], e[1], e[2], 1, -e[0], -e[1], e[0], 1]; };
    st.Mg = mis().map((v, k) => k % 4 === 0 ? 1 + randn() * (p.scaleErr || 0) : v); st.Ma = mis().map((v, k) => k % 4 === 0 ? 1 + randn() * (p.scaleErr || 0) : v);
  }
  w = m3v(st.Mg, w); f = m3v(st.Ma, f);
  for (let i = 0; i < 3; i++) st.bg[i] += randn() * p.gyroDrift * Math.sqrt(dt);
  const gyro = [0, 1, 2].map(i => clamp(w[i] + vib.w[i] + st.bg[i] + randn() * p.gyroNoise, -p.gyroRange, p.gyroRange));
  const accel = [0, 1, 2].map(i => clamp(f[i] + vib.a[i] + st.ba[i] + randn() * p.accNoise, -p.accRange, p.accRange));
  return { gyro, accel };
}
function magModel(b, interference, p, st) {
  if (!st.hi) { st.hi = [0, 1, 2].map(() => randn() * p.hardIron); st.si = [0, 1, 2].flatMap(i => [0, 1, 2].map(j => (i === j ? 1 : 0) + randn() * (p.softIron || 0))); }
  const bb = m3v(st.si, b);
  return [0, 1, 2].map(i => bb[i] + st.hi[i] + interference[i] + randn() * p.noise);
}
function baroModel(alt, p, st, dt) { if (st.drift === undefined) st.drift = 0; st.drift += randn() * p.drift * Math.sqrt(dt); return alt + st.drift + randn() * p.noise; }
function posFixModel(pos, vel, p, st, dt) {
  if (!st.e) st.e = [0, 1, 2].map(() => randn() * p.wander);
  const a = Math.exp(-dt / 30), s = p.wander * Math.sqrt(1 - a * a);
  st.e = st.e.map(x => a * x + s * randn());
  return { p: [0, 1, 2].map(i => pos[i] + st.e[i] * (i === 2 ? 1.5 : 1) + randn() * p.noise), v: [0, 1, 2].map(i => vel[i] + randn() * p.velNoise) };
}
function flowModel(f, q, p, st) {
  if (!st.s) st.s = [1 + randn() * p.scale, 1 + randn() * p.scale];
  if (q < 0.15) return [0, 0, 0];
  if (Math.hypot(f[0], f[1]) > p.maxRate) return [0, 0, 0];
  const sd = p.noise / q;
  return [f[0] * st.s[0] + randn() * sd, f[1] * st.s[1] + randn() * sd, q];
}
function rangeModel(d, p) { return !(d >= p.minRange && d <= p.maxRange) ? -1 : d + randn() * p.noise * (1 + d); }
// and what sensors.js gave them, of a part c and what is true there (T)
const LAW = {
  imu: (c, T, st, dt) => imuModel(T.w, T.f, { a: scl(T.shakeA, c.vib), w: scl(T.shakeW, c.vib) }, { gyroNoise: c.gyroNoise * D2R, gyroBias: c.gyroBias * D2R, gyroDrift: c.gyroDrift * D2R, gyroRange: c.gyroRange * D2R,
    accNoise: c.accNoise, accBias: c.accBias, accRange: c.accRange * G, scaleErr: c.scaleErr, misalign: c.misalign * D2R }, st, dt),
  mag: (c, T, st) => magModel(T.earth, scl(T.motors, c.interference), c, st),
  baro: (c, T, st, dt) => baroModel(T.alt - Math.min(5, .05 * (envr.sensorEffects ? T.wash : 0) ** 2 / (2 * G)), c, st, dt),
  tof: (c, T) => { const d = T.d > c.maxRange ? Infinity : T.d, r = rangeModel(d, { noise: c.rangeNoise, minRange: c.minRange, maxRange: c.maxRange }); return { range: r < 0 ? -1 : Math.round(clamp(r, c.minRange, c.maxRange) * 100) / 100 }; },
  flow: (c, T, st) => { const fl = flowModel(T.rate, T.q, c, st); return { zoom: T.zoom, flow: [fl[0], fl[1]], q: fl[2], range: rangeModel(T.d, { noise: c.rangeNoise, minRange: c.minRange, maxRange: c.maxRange }) }; },
  fix: (c, T, st, dt) => {
    if (envr.sensorEffects && (c.quality === 'gps' || c.quality === 'rtk')) {
      if (T.sky < .4) return null;
      const k = 1 + 3 * (1 - T.sky); return posFixModel(T.p, T.v, { noise: c.noise * k, wander: c.wander * k, velNoise: c.velNoise * k }, st, dt);
    }
    return posFixModel(T.p, T.v, c, st, dt);
  },
};
// The same truth as the simulator's probes give it
const PROBE = {
  motion: T => ({ gyro: add(T.w, T.shakeW), acc: add(T.f, T.shakeA) }), vibration: T => ({ gyro: T.shakeW, acc: T.shakeA }), magnetic: T => add(T.earth, T.motors), motorField: T => T.motors,
  pressure: (T, all) => ({ alt: T.alt, pa: 101325, wash: all ? T.wash : 0 }), position: (T, all) => ({ p: T.p, v: T.v, sky: all ? T.sky : 1 }), ray: T => T.d > 50 ? -1 : T.d,
  flow: T => ({ rate: T.rate, quality: T.q, range: T.d > 50 ? -1 : T.d, zoom: T.zoom }),
};
let truth = null; probeValue = (name, c, X, rt, dt, all) => PROBE[name](truth, all);

let k = 7; const R = (a, b) => { k = Math.imul(k, 1103515245) + 12345 >>> 0; return a + (b - a) * (k / 4294967296); }, V = s => [R(-s, s), R(-s, s), R(-s, s)];   // (the truth: apart from the noise's draws)
const flat = o => o == null ? [] : Array.isArray(o) ? o.flatMap(flat) : typeof o === 'object' ? Object.keys(o).sort().flatMap(q => flat(o[q])) : [o];
let checked = 0, none = 0, worst = 0;
for (const kind of Object.keys(LAW)) for (let part = 0; part < 60; part++) {
  const T = sensorType(kind), c = { id: 1, type: 'sensor', kind, ...JSON.parse(JSON.stringify(T.params)) };
  if (part % 3) for (const f of T.fields) if (f.path && !['rate', 'latency'].includes(f.path[0]) && f.id !== 'baroWash') c[f.path[0]] = R(f.min, f.max);   // (its settings all over their ranges; every third as shipped)
  if (kind === 'fix') { c.quality = ['gps', 'rtk', 'mocap', 'custom'][part % 4]; c.needsSky = c.quality === 'gps' || c.quality === 'rtk'; }
  const st = {}, rt = {}, dt = 1 / (kind === 'imu' ? 1000 : [5, 10, 50, 100][part % 4]);
  envr.sensorEffects = part % 2 === 1;
  for (let n = 0; n < 40; n++) {
    truth = { w: V(8), f: V(40), shakeW: V(.15), shakeA: V(4), earth: V(.8), motors: V(.2), alt: R(-1, 90), wash: R(0, 15), d: R(0, 4) ** 3, rate: [R(-6, 6), R(-6, 6)], q: R(0, 1), zoom: R(-2, 2), p: V(60), v: V(8), sky: Math.round(R(0, 5)) / 5 };
    const seed = seedHash(12345, kind, part, n);
    const was = withRng(seed, () => LAW[kind](c, truth, st, dt)), now = withRng(seed, () => { const o = sensorModelSample(c, T, rt, dt, {}); return o && sensorModelReading(kind, o); });
    assert.equal(rt.modelErr, '', kind + ' stopped: ' + rt.modelErr);
    assert.equal(now == null, was == null, `${kind} ${part}.${n}: ${JSON.stringify(now)}, not ${JSON.stringify(was)}`);
    if (was == null) { none++; continue; }
    const a = flat(was), b = flat(now); assert.equal(a.length, b.length, kind);
    a.forEach((v, i) => { const off = Math.abs(v - b[i]) / (1 + Math.abs(v)); worst = Math.max(worst, off); assert.ok(off < 2e-5, `${kind} ${part}.${n}[${i}]: ${b[i]}, not ${v}`); checked++; });
  }
}
console.log(`Built-in sensors in code: ${checked} numbers as the simulator's own laws gave them (at most ${worst.toExponential(1)} off, 32-bit rounding), ${none} times no fix passed.`);

// Nothing of a sensor is left in the simulator: every built-in type has its model, and what a type of the person's own
// without one reads is that of its quantity, with its settings
for (const t of Object.values(TYPES_SHIPPED.sensors)) { assert.equal(typeof t.model, 'string', t.id); assert.deepEqual(typeErrors('sensor', t), [], t.id); }
{
  const mine = { ...sensorType('baro'), id: 'mine', params: { rate: 50, latency: 0, noise: 0, drift: 0 } }; delete mine.model; delete mine.probes;
  truth = { alt: 12.5, wash: 10 }; envr.sensorEffects = false;
  assert.deepEqual(sensorModelSample({ kind: 'baro' }, mine, {}, .02, {}), { alt: 12.5 });
  envr.sensorEffects = true; assert.ok(sensorModelSample({ kind: 'baro' }, mine, {}, .02, {}).alt < 12.3, 'the wash, with that type\'s own setting for it');
}
// p.noise is still there for a model that uses it, and an optional output may be left out
{
  const own = { ...sensorType('flow'), model: 'function model(st, p, params, dt) { return { flow: [p.noise[0], p.noise[7]], q: 1, range: 2 }; }' }, rt = {};
  assert.deepEqual(typeErrors('sensor', own), []);
  truth = { rate: [0, 0], q: 1, d: 2, zoom: 0 };
  const want = withRng(5, () => Array.from({ length: 8 }, () => randn())), got = withRng(5, () => sensorModelSample({ kind: 'flow' }, own, rt, .01, {}));
  assert.ok(Math.abs(got.flow[0] - want[0]) < 1e-6 && Math.abs(got.flow[1] - want[7]) < 1e-6); assert.ok(!('zoom' in sensorModelReading('flow', got)));
}
console.log('Types without a model of their own, p.noise and optional outputs passed.');
