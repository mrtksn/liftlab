'use strict';
// Integration of the physical models with the editor and simulated flight boards.
let flightBatteryThermalMass = 0;
let flightAirTemp = NaN, flightAirPressure = NaN, flightAir = FlightPhysics.atmosphere();
function flightAtmosphere() {
  if (envr.ambient !== flightAirTemp || envr.pressure !== flightAirPressure) {
    flightAirTemp = envr.ambient; flightAirPressure = envr.pressure;
    flightAir = FlightPhysics.atmosphere(envr.ambient, envr.pressure);
  }
  return flightAir;
}
// The pack voltage the motors' thrust ratings and the flight control's tables are for: its type's for each cell (a LiPo's
// 4 V: 16 V for 4S). The flight control gets it too (fc_vref; the boards' vref= setting).
const designVref = () => packType(cfg.battery).cell.ref * clamp(Math.round(cfg.battery?.cells || 4), 1, 14);
function flightMotor(c) {
  let mp = flightMotorCache.get(c);
  if (!mp || mp.refVoltage !== designVref()) { mp = FlightPhysics.motor(motorAsTyped(c), designVref()); flightMotorCache.set(c, mp); }
  return mp;
}
// The part with what its type says of its motor where the part itself says nothing: a type with a KV is one fixed motor.
function motorAsTyped(c) {
  const T = typeof motorTypeOf === 'function' ? motorTypeOf(c) : null; if (!T) return c;
  const given = Object.fromEntries(Object.entries(T.params).filter(([, v]) => typeof v === 'number'));
  return { ...c, motorPhysics: { ...given, ...c.motorPhysics, ...(given.kv ? { kind: T.signal === 'pwm' || given.brushDrop > 0 ? 'brushed' : 'brushless' } : {}) } };
}
// A motor measured on a scale (Tune → Motor thrust, thrust-test-ui.js): its record while the card still says what the
// test fitted (the prop thrust coefficient of a fixed motor, the thrust of a generic one, at the same reference
// voltage); null once the card has been changed since, or never measured. The record's bend is what the flight
// controller is told, and the simulator takes the card as this very motor (no hidden spread in its thrust).
function motorMeasured(c) {
  const m = c && c.thrustTest; if (!m || !(m.tmax > 0) || m.vref !== designVref() || c.propPhysics?.rows) return null;
  const kind = c.motorPhysics?.kind;
  if (kind === 'brushless' || kind === 'brushed') return m.ct != null && c.propPhysics?.ct === m.ct ? m : null;
  return m.ct == null && Math.abs((c.tmax || 0) - m.tmax) < 1e-9 ? m : null;
}
function flightPrepare() {
  flightMotorCache = new WeakMap();
  FlightPhysics.batteryMass(cfg.comps, battCfg(), typeof packSpec === 'function' ? c => packSpec(computers(), c, cfg.comps) : null);
  flightBatteryThermalMass = mainPack(computers(), cfg.comps)?.mass || 0;   // (the pack S.batt is; the others are sources of their own)
  for (const c of actuators()) {
    if (c.propPhysics?.rows && c.propPhysics.radius && Math.abs(c.propPhysics.radius - propR(c)) > 1e-8) delete c.propPhysics.rows;
    const mp = flightMotor(c); if (mp.kind !== 'generic' || mp.table) c.tmax = mp.ratedThrust;
  }
}
function flightDuty(c) {
  const C = computers();
  return propDriver(C, c) === 'brushed' ? clamp((C.wiring?.parts?.[c.id]?.maxDuty ?? 100) / 100, 0, 1) : 1;
}
// The thrust a motor gives for a throttle, from its curve: how far it bends (0: straight), as a program's mixer takes it
let flightMotorCache = new WeakMap();
const BEND_PRIOR = 0.7;   // a typical brushless prop curve (thrust grows faster than throttle); pitch control is close to linear
const curveHat = c => c.pitch === 'collective' ? 0 : motorMeasured(c) ? motorMeasured(c).bend : BEND_PRIOR;   // (measured on a scale: its own)
function flightAvailable(c, voltage = S.battV || designVref()) {
  const mp = heatParams(c, flightMotor(c)), air = flightAtmosphere();
  if (isCollective(c)) {
    const load = collectiveLoad(c, mp, 1);
    const point = FlightPhysics.equilibrium({...mp, table: null, kT: load.kT, kQ: load.kQ, rhoRef: 1.225}, flightDuty(c), voltage, air.rho, air.sound);
    return load.kT * Math.min(load.Og, point.Omega) ** 2 * air.rho / 1.225;
  }
  return FlightPhysics.equilibrium(mp, flightDuty(c), voltage, air.rho, air.sound).T;
}
// What the electronics draw, onto their sources (addW(source id, watts)): each board its own draw, through its converter if it
// has one, the Battery settings' other electronics (sensors, receiver, LEDs) on the flight controller's source, each part with
// a draw on its source, the servos and latches through theirs. Returns the total [W].
function flightDevicePower(addW = () => {}, dt = 0) {
  const b = battCfg(), m = cargo.pmap; let total = 0, servoW = 0;
  const put = (id, w) => { if (!(w > 0)) return; total += w; addW(id, w); };
  if (m) for (const x of m.board.values()) if (!x.via) put(x.src, x.w);
  if (m) for (const [key, x] of m.convs) if (key !== 'servos') put(x.src, converterStep(key, x, x.w, dt));
  put(m ? m.core : null, b.avionicsW ?? 8);
  for (const c of liveComps()) {
    if (c.deviceW > 0) put(m && m.part.has(c.id) ? m.part.get(c.id) : m ? m.core : null, c.deviceW);
    if (c.type === 'joint') {   // (as its model says)
      const st = jst.get(c.id);
      if (st && st.out && !jointOnServoRail(c)) put(m ? m.motor.get(c.id) : null, st.out.watts);
      else if (st && st.out && wiredTo(c) === boardOf('core')) servoW += st.out.watts;
    } else if (c.type === 'latch') {
      const st = cargo.lat.get(c.id); if (st && st.out && st.out.watts > 0) servoW += st.out.watts;
    }
  }
  const bec = m && m.convs.get('servos'); if (bec) put(bec.src, converterStep('servos', bec, servoW, dt));
  S.deviceW = total;
  return total;
}
function flightEnvironment() { return { ambient: envr.ambient, pressure: envr.pressure ?? 101325, sensorEffects: !!envr.sensorEffects, rotorSamples: envr.rotorSamples }; }
function flightRotorWake(ro, rotors, rho) {
  const others = rotors.filter(o => o !== ro), center = wakeVelocity(ro.p, others, rho);
  if (envr.rotorSamples !== 5 || !others.length) return center;
  if (S.steps % 8) return flightWakeAcross(ro, others, center, rho);
  const t = performance.now(), mean = flightWakeAcross(ro, others, center, rho); extraTook('wakes', t, 8); return mean;
}
function flightWakeAcross(ro, others, center, rho) {
  // Sample only where a nearby wake could intersect this disk. Crosswind drift
  // follows the same approximation as wakeVelocity; ordinary separated quads
  // retain their single query. Five fixed points bound work for coaxial designs.
  let overlap = false;
  for (const source of others) {
    if (!(source.T > 0)) continue;
    const rel = sub(ro.p, source.p), downstream = -dot(rel, source.d);
    if (downstream < -source.R) continue;
    const vi = Math.sqrt(source.T / (2 * rho * Math.PI * source.R * source.R));
    const flow = source.va || [0, 0, 0], drift = scl(sub(flow, scl(source.d, dot(flow, source.d))), Math.max(0, downstream) / (1.5 * vi));
    const radius = source.R * (downstream > 0 ? .71 + .29 * Math.exp(-downstream / source.R) : 1);
    if (nrm(sub(add(rel, scl(source.d, downstream)), drift)) < ro.R + 1.1 * radius) { overlap = true; break; }
  }
  if (!overlap) return center;
  const a = unit(crs(ro.d, Math.abs(ro.d[2]) > .9 ? [1, 0, 0] : [0, 0, 1])), b = crs(ro.d, a);
  let mean = center;
  for (const axis of [a, b]) for (const direction of [-1, 1]) mean = add(mean, wakeVelocity(add(ro.p, scl(axis, direction * .7 * ro.R)), others, rho));
  return scl(mean, .2);
}
const flightSkyDirections = [[0, 0, 1], [.8, 0, .6], [-.8, 0, .6], [0, .8, .6], [0, -.8, .6]];
function flightSkyVisibility(position, rt) {
  if (rt.skyTime == null || S.t < rt.skyTime || S.t - rt.skyTime >= .1) {
    let clear = 0;
    for (const direction of flightSkyDirections) if (!Number.isFinite(terrainRay(position, direction, 200))) clear++;
    rt.sky = clear / flightSkyDirections.length; rt.skyTime = S.t;
  }
  return rt.sky;
}
function flightRestoreEnvironment(e) {
  if (!e) return;
  envr.ambient = FlightPhysics.bounded(e.ambient, -50, 80, 25);
  envr.pressure = FlightPhysics.bounded(e.pressure, 20000, 120000, 101325);
  envr.sensorEffects = !!e.sensorEffects;
  envr.rotorSamples = e.rotorSamples === 1 ? 1 : 5;
  flightAirTemp = NaN; if (typeof syncSp === 'function') syncSp();
}
// Frame CPU cost and actual rAF pacing, with fixed-size storage. GPU execution is
// asynchronous and is not represented by the CPU timer.
const flightPerf = { at: 0, count: 0, dt: new Float64Array(240), cpu: new Float64Array(240), physics: new Float64Array(240), sim: new Float64Array(240), extras: SIM_EXTRAS.map(() => new Float64Array(240)),
  record(dt, cpu, physics, sim) {
    const i = this.at++ % 240; this.count = Math.min(240, this.count + 1); this.dt[i] = dt; this.cpu[i] = cpu; this.physics[i] = physics; this.sim[i] = sim;
    SIM_EXTRAS.forEach((x, k) => { this.extras[k][i] = extraSpent[x.id]; extraSpent[x.id] = 0; });
  },
  // How long a second of flight takes [s], over the pictures that flew, and how much of that each extra did (SIM_EXTRAS); null: none did
  second() {
    let sim = 0, all = 0; const each = SIM_EXTRAS.map(() => 0);
    for (let i = 0; i < this.count; i++) if (this.sim[i] > 0) { sim += this.sim[i]; all += this.physics[i]; this.extras.forEach((a, k) => { each[k] += a[i]; }); }
    return sim > 0 ? { all: all / 1000 / sim, each: each.map(v => v / 1000 / sim) } : null;
  },
  read() {
    const n = this.count; if (!n) return null;
    const q = a => { const s = Array.from(a.subarray(0, n)).sort((a, b) => a - b); return s[Math.min(n - 1, Math.floor(n * .95))]; };
    let wall = 0, sim = 0; for (let i = 0; i < n; i++) { wall += this.dt[i]; sim += this.sim[i]; }
    return { fps: wall > 0 ? n / wall : 0, realtime: wall > 0 ? sim / wall : 0, cpu95: q(this.cpu), physics95: q(this.physics), interval95: q(this.dt) * 1000 };
  } };
