'use strict';
// Sensors. The physical side works out what each sensor truly experiences at its position and
// mount (rotation, lever-arm acceleration, motor vibration, magnetic interference) and samples it
// through the imperfection models in laws.js at the sensor's rate, delivering readings after its delay.
// The flight computers (boards.js) get the delivered readings and do the estimating.

const MAG_EARTH = [0.5, 0, -0.866];        // Earth's field, strength 1, pointing north (+X) and 60° down
const VIB_FREQ = 380;                       // motor rotation frequency at full thrust [Hz]
const VIB_ACC = 4, VIB_GYRO = 0.15;         // vibration at a motor at full thrust [m/s², rad/s]
const VIB_REACH = 0.12;                     // vibration falls off over this distance [m]
const MAG_INTERF = 0.3, MAG_REACH = 0.05;   // motor field at the motor at full thrust (Earth = 1), fall-off [m]

// The sensor types (types.js, defaults/types/sensors/): each says what it measures (its kind), what its settings start at
// (params), what it weighs, and how its card, drawing and wiring look. These tables are views of them.
const SENSOR_KINDS = typesTable('sensorKinds');      // type id → label
const SENSOR_MASS = typesTable('sensorMass');        // type id → what the board weighs [kg]
const FIX_QUALITY = typesTable('fixQuality');        // the position fix's presets: GPS, RTK GPS, motion capture
// A type's preset (the position fix's GPS, RTK, motion capture): the settings it fills.
function sensorPresetValues(id, preset) { const P = (sensorType(id) || {}).presets; return P && P.choices[preset] ? { ...P.choices[preset].values } : {}; }
function fixDefaults(q) { return sensorPresetValues('fix', q); }
// A sensor part of a type (by its id: a built-in's is its kind), at x, y, z, with its type's settings.
function mkSensor(id, name, x, y, z, o = {}) {
  const t = sensorType(id); if (!t) throw new Error('No sensor type ' + id);
  return base(Object.assign({ type: 'sensor', kind: t.kind, ...(id !== t.kind ? { stype: id } : {}), name, pos: [x, y, z], mount: [0, 0, 0], known: true, mass: t.mass }, JSON.parse(JSON.stringify(t.params)), o));
}
const defaultSensors = () => [
  mkSensor('imu', 'IMU', 0, 0, 0.01),
  mkSensor('mag', 'Compass', -0.03, 0, 0.07),
  mkSensor('baro', 'Baro', 0.03, 0.02, 0.005),
  mkSensor('fix', 'GPS', 0, 0, 0.09),
];

/* ───────── runtime ───────── */
let sens = new Map();   // sensor id -> { st, acc, queue, latest, fresh }
let vib = new Map();    // motor id -> { ph, u, um }
let est = { drv: {}, flowState: null };   // drv: what the boards have of each sensor now
const sensorsOf = kind => cfg.comps.filter(c => c.type === 'sensor' && c.kind === kind);
const allSensors = () => cfg.comps.filter(c => c.type === 'sensor');

function syncSensors() {
  const ids = new Set(cfg.comps.map(c => c.id));
  for (const k of [...sens.keys()]) if (!ids.has(k)) sens.delete(k);
  for (const k of [...vib.keys()]) if (!ids.has(k)) vib.delete(k);
  for (const c of allSensors()) if (!sens.has(c.id)) sens.set(c.id, { st: {}, acc: 0, queue: [], latest: null, fresh: false, n: 0 });
  for (const c of actuators()) if (!vib.has(c.id)) {
    const a = c.id * 2.39996;                                  // each motor shakes in its own direction
    vib.set(c.id, { ph: withRng(seedHash(worldSeeds.noise, 'vib', c.id), rand) * 6.283, u: unit([Math.cos(a), Math.sin(a), 0.35]), um: unit([Math.sin(a), Math.cos(a), 0.5]) });
  }
}

// What the sensor truly experiences, before imperfections.
function vibrationAt(pos) {
  let a = [0, 0, 0], w = [0, 0, 0];
  for (const c of actuators()) {
    const v = vib.get(c.id), st = act.get(c.id); if (!v || !st) continue;
    const s = hs.get(c.id), stub = s && s.prop ? 0.8 * clamp((st.Omega || 0) * propR(c) / 180, 0, 1.3) : 0;   // a broken prop's stub is badly out of balance
    const k = (st.T * motorEff(c) / c.tmax + stub) * Math.exp(-nrm(sub(pos, posNow(c))) / VIB_REACH) * Math.sin(v.ph);
    a = add(a, scl(v.u, VIB_ACC * k)); w = add(w, scl(v.u, VIB_GYRO * k));
  }
  return { a, w };
}
function motorFieldAt(pos) {
  let b = [0, 0, 0];
  for (const c of actuators()) {
    const v = vib.get(c.id), st = act.get(c.id); if (!v || !st) continue;
    const d = nrm(sub(pos, posNow(c)));
    b = add(b, scl(v.um, MAG_INTERF * (st.T / c.tmax) / (1 + (d / MAG_REACH) ** 2)));
  }
  return b;
}
function advanceVibration(dt) {
  for (const c of actuators()) { const v = vib.get(c.id), st = act.get(c.id); if (v && st) v.ph += 2 * Math.PI * VIB_FREQ * clamp((st.Omega || 0) * propR(c) / 180, 0, 1.3) * dt; }   // follows the prop speed
}
// Where a sensor is and how it moves: it rides on a body of the airframe (the frame, or a servo's output and what's on
// it) and feels that body's motion at its own spot: rotation of the frame plus every joint above it, and the
// acceleration there including the joints swinging it.
function sensorSpot(c) {
  if (!S.mb || !MB) S.mb = { K: mbKinematics(cat6(S.w, m3v(m3T(qmat(S.q)), S.v))), acc: MB.bodies.map(() => [0, 0, 0, 0, 0, 0]) };
  const K = S.mb.K, b = Math.min(MB.of.get(c.id) || 0, K.v.length - 1), Pr = sub(c.pos, MB.bodies[b].pivot);   // spot on its body, body axes
  const R = qmat(S.q), Rbw = m3m(R, K.Rb[b]);                                    // body b → world
  const Mt = eulerR(c.mount[0], c.mount[1], c.mount[2]), MtT = m3T(Mt);           // sensor → body b
  const vb = K.v[b], wb = top3(vb);
  const P = add(K.ob[b], m3v(K.Rb[b], Pr));                                       // where it is now, frame axes
  const ps = add(S.p, m3v(R, P)), vs = m3v(Rbw, add(bot3(vb), crs(wb, Pr)));      // world position and velocity
  const Rs = m3m(Rbw, Mt);                                                        // sensor → world
  return { K, b, Pr, R, Rbw, Mt, MtT, vb, wb, P, ps, vs, Rs, RsT: m3T(Rs) };
}
function measure(c, rt, dt) {
  const X = sensorSpot(c), { K, b, Pr, R, Rbw, MtT, vb, wb, P, ps, vs, Rs, RsT } = X;
  const T = sensorTypeOf(c);
  if (T && T.model) { const o = sensorModelSample(c, T, rt, dt, X); return o && sensorModelReading(c.kind, o); }   // its own model (sensor-models.js)
  if (c.kind === 'dev') return null;   // (a device of its own reads only through its model)
  if (c.kind === 'imu') {
    const ab = S.mb.acc[b] || [0, 0, 0, 0, 0, 0];
    const acl = add(add(bot3(ab), crs(top3(ab), Pr)), crs(wb, add(bot3(vb), crs(wb, Pr))));   // ordinary acceleration of that spot
    let fb = add(acl, m3v(m3T(Rbw), [0, 0, G]));                                // minus gravity: what an accelerometer reads
    if(rt.contactImpulse){
      const impulse=rt.contactImpulse;
      const a=add(scl(impulse.dv,1/dt),crs(scl(impulse.dw,1/dt),m3v(R,P)));
      fb=add(fb,m3v(m3T(Rbw),a));rt.contactImpulse=null;
    }
    const vi = vibrationAt(P);
    const p = { gyroNoise: c.gyroNoise * D2R, gyroBias: c.gyroBias * D2R, gyroDrift: c.gyroDrift * D2R, gyroRange: c.gyroRange * D2R, accNoise: c.accNoise, accBias: c.accBias, accRange: c.accRange * G, scaleErr: c.scaleErr ?? 0.005, misalign: (c.misalign ?? 0.2) * D2R };
    const RbT = m3T(K.Rb[b]);   // vibration is described in frame axes
    return imuModel(m3v(MtT, wb), m3v(MtT, fb), { a: m3v(MtT, m3v(RbT, scl(vi.a, c.vib))), w: m3v(MtT, m3v(RbT, scl(vi.w, c.vib))) }, p, rt.st, dt);
  }
  if (c.kind === 'mag') return magModel(m3v(RsT, MAG_EARTH), m3v(MtT, m3v(m3T(K.Rb[b]), scl(motorFieldAt(P), c.interference))), { noise: c.noise, hardIron: c.hardIron, softIron: c.softIron ?? 0.03 }, rt.st);
  if (c.kind === 'tof') {
    const d = terrainRay(ps, m3v(Rs, [0, 0, -1]), c.maxRange);
    const range = rangeModel(d, { noise: c.rangeNoise, minRange: c.minRange, maxRange: c.maxRange }, rt.st);
    return { range: range < 0 ? -1 : Math.round(clamp(range, c.minRange, c.maxRange) * 100) / 100 };
  }
  if (c.kind === 'flow') {
    const down = m3v(Rs, [0, 0, -1]);
    const d = terrainRay(ps, down, 50, 0.2);                          // distance to the ground (or a roof, or a wall) along the boresight
    const v = m3v(RsT, vs), w = m3v(MtT, wb);
    const f = isFinite(d) && d > 0.01 ? [w[1] - v[0] / d, -w[0] - v[1] / d] : [w[1], -w[0]];
    const q = isFinite(d) ? envr.texture * envr.light * clamp(1.25 - d / 8, 0, 1) : 0;   // image quality: texture, light, height
    const fl = flowModel(f, q, { noise: c.noise, scale: c.scale, maxRate: c.maxRate }, rt.st, dt);
    // how fast the picture grows [1/s], over a level floor: coming nearer, and, leaning, gliding over it
    const up = m3v(RsT, [0, 0, 1]), zoom = isFinite(d) && d > 0.01 ? (0.5 * (v[0] * up[0] + v[1] * up[1]) - v[2] * up[2]) / (d * Math.max(0.1, up[2])) : 0;
    return { zoom, flow: [fl[0], fl[1]], q: fl[2], range: rangeModel(d, { noise: c.rangeNoise, minRange: c.minRange, maxRange: c.maxRange }, rt.st) };
  }
  if (c.kind === 'baro') {
    const wash = envr.sensorEffects ? nrm(wakeVelocity(P, S.rotors || [], flightAtmosphere().rho)) : 0;
    const bias = -Math.min(5, (c.baroWash ?? .05) * wash * wash / (2 * G));
    return baroModel(ps[2] + bias, { noise: c.noise, drift: c.drift }, rt.st, dt);
  }
  if (envr.sensorEffects && c.kind === 'fix' && (c.quality === 'gps' || c.quality === 'rtk')) {
    const sky = flightSkyVisibility(ps, rt);
    if (sky < .4) return null;
    const degradation = 1 + 3 * (1 - sky);
    return posFixModel(ps, vs, { noise: c.noise * degradation, wander: c.wander * degradation, velNoise: c.velNoise * degradation }, rt.st, dt);
  }
  return posFixModel(ps, vs, { noise: c.noise, wander: c.wander, velNoise: c.velNoise }, rt.st, dt);
}
// Each sensor's noise is its own: from the noise seed, which sensor it is (its kind and its place among them, so a
// part swapped for another keeps its noise) and which sample. Readings skipped (no fix, out of range) skip nothing else.
function noisyMeasure(c, rt, dt) {
  const k = sensorsOf(c.kind).indexOf(c);
  return withRng(seedHash(worldSeeds.noise, c.kind, k, rt.n++), () => measure(c, rt, dt));
}
function sampleSensors(dt) {
  advanceVibration(dt);
  for (const c of allSensors()) {
    const rt = sens.get(c.id); if (!rt || !onBoard(c) || !cargo.power) continue;   // (it fell off, or nothing powers it: no readings)
    if(S.contactImpulse && sensorFeelsContact(c)){
      // Integrate every 0.5 ms contact, even on ticks when this IMU does not sample.
      // Sampling only instantaneous spikes would alias support into false free fall.
      const impulse=rt.contactImpulse || {dv:[0,0,0],dw:[0,0,0]};
      impulse.dv=add(impulse.dv,S.contactImpulse.dv);
      impulse.dw=add(impulse.dw,m3v(qmat(S.q),S.contactImpulse.dw));rt.contactImpulse=impulse;
    }
    const period = 1 / Math.max(1, c.rate);
    rt.acc += dt; if (rt.acc + 1e-9 < period) continue;
    rt.acc = rt.acc % period;
    if (c.kind === 'fix' && c.dropout) continue;              // no fix while dropped out
    const measured = sensorDriverPass(c, rt, noisyMeasure(c, rt, period));   // (a driver in code: what it makes of its chip)
    if (measured != null) rt.queue.push({ t: S.t + c.latency / 1000, ts: S.t, m: measured });
    if (rt.queue.length > 400) rt.queue.shift();
  }
}
function primeSensors() { // one immediate reading from every sensor, so the estimators can align at reset
  for (const c of allSensors()) {
    const rt = sens.get(c.id); if (!rt || (c.kind === 'fix' && c.dropout)) continue;
    rt.latest = noisyMeasure(c, rt, 1 / Math.max(1, c.rate)); rt.ts = S.t; rt.fresh = true;
  }
}

/* ───────── what the boards receive ───────── */
// The sensor drivers' part: readings that have arrived (after each sensor's delay), turned into body axes by the mount
// the design gives, several of a kind averaged (est.drv). What to make of them is the flight program's.
// A sensor whose mount isn't known is taken to be unrotated.
const knownMount = c => c.known ? m3m(poseOf(c, restAngle).R, eulerR(c.mount[0], c.mount[1], c.mount[2])) : [1, 0, 0, 0, 1, 0, 0, 0, 1];
function mean3(list) { const s = list.reduce((a, b) => add(a, b), [0, 0, 0]); return scl(s, 1 / list.length); }

function readSensors() {
  for (const rt of sens.values()) while (rt.queue.length && rt.queue[0].t <= S.t + 1e-9) { const q = rt.queue.shift(); rt.latest = q.m; rt.ts = q.ts; rt.fresh = true; }
  const ready = kind => sensorsOf(kind).filter(c => onBoard(c) && sens.get(c.id) && sens.get(c.id).latest);   // (a sensor that fell off reads nothing)
  const core = boardOf('core');
  const drv = est.drv;
  const mags = ready('mag').filter(c => wiredTo(c) === core && core);
  drv.mag = mags.length ? mean3(mags.map(c => m3v(knownMount(c), sens.get(c.id).latest))) : null;
  const baros = ready('baro').filter(c => wiredTo(c) === core && core);
  if (baros.length) { const fr = baros.filter(c => sens.get(c.id).fresh); if (fr.length) { drv.baro = { alt: fr.reduce((s, c) => s + sens.get(c.id).latest, 0) / fr.length }; drv.baroTs = Math.max(...fr.map(c => sens.get(c.id).ts)); } }
  else drv.baro = null;
  const fix = ready('fix').filter(c => !c.dropout)[0];
  drv.fix = fix ? { c: fix, p: sens.get(fix.id).latest.p, v: sens.get(fix.id).latest.v, ts: sens.get(fix.id).ts } : null;
  if (drv.fix && S.t - drv.fix.ts > 1) drv.fix = null;   // a fix that stopped coming
  const flow = ready('flow')[0];
  est.flowState = sensorsOf('flow').length ? 'none' : null;
  if (flow) {
    // as dfb_pi feeds the navigation: the range from a downward rangefinder (TOF250) on the camera's board when there
    // is one, else the flow sensor's own; out of its reach (-1) the flow still counts (the navigation scales it by the
    // height it fused); a frame below quality 0.2 gives the height only
    const L = sens.get(flow.id).latest, tof = ready('tof').find(c => wiredTo(c) === wiredTo(flow));
    const range = tof ? sens.get(tof.id).latest.range : L.range, q = L.q >= 0.2 ? L.q : 0;
    drv.flow = range > 0 || q > 0 ? { c: flow, flow: L.flow, zoom: L.zoom, range: range > 0 ? range : -1, q, ts: sens.get(flow.id).ts } : null;
    est.flowState = !(range > 0) ? (q > 0 ? 'tracking, above the rangefinder' : 'out of range') : q > 0 ? 'tracking' : 'range only';
  }
  else drv.flow = null;
}
function sensorsDone() { for (const rt of sens.values()) rt.fresh = false; }
function resetSensors() {
  seedRng(seedHash(worldSeeds.noise, 'reset'));
  sens.clear(); vib.clear(); syncSensors();
  est.drv = {}; est.flowState = null;
  S.acc = [0, 0, 0]; S.wdot = [0, 0, 0];
  primeSensors();
}
