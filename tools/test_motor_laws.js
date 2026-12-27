// LiftLab's own motors are models in code in their definitions (defaults/types/motors/, run by js/motor-models.js). A
// speed controller with its brushless motor, a brushed motor on a MOSFET, both on a collective rotor too, and a hobby
// servo do what the simulator did when their laws were written into it: those laws are below, as they were.
//   node tools/test_motor_laws.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
const said = [];
Object.assign(global, { FlightPhysics: require('../js/flight-physics.js'), window: { addEventListener() {} }, S: { t: 0, battV: 16 }, cfg: { comps: [], battery: { cells: 4, escCut: 2.8 } },
  propR: c => c.prop ?? 0.1, computers: () => global.C, C: { wiring: { parts: {} } }, hb: { cellsLost: 0 }, battCfg: () => cfg.battery, wiredTo: () => ({}), boardOf: () => ({}), hardwareBus: () => global.bus,
  flightMotor: c => c.mp, act: new Map(), jst: new Map(), healthEvent: m => said.push(m), GOV: 0.85, isCollective: c => c.pitch === 'collective',
  collectiveTorque: c => Math.max(1e-4, c.mp.ratedQ / Math.max(1e-6, c.mp.ratedThrust)) * c.tmax });
for (const f of ['math.js', 'laws.js', 'defaults-data.js', 'types.js', 'motor-models.js']) vm.runInThisContext(JS(f), { filename: f });

/* ── the laws, as js/laws.js, js/sim.js, js/health.js and js/software.js had them ── */
function motorDynamics(Omega, u, V, p, dt) {
  const drop = u > 0 ? (p.brushDrop || 0) : 0;
  const i = clamp((u * V - drop - p.Ke * Omega) / p.R, -0.5 * p.iMax, p.iMax);
  const tau = p.Ke * i;
  const scale = (p.rho || 1.225) / (p.rhoRef || 1.225), qf = p.qFactor ?? 1, tf = p.tFactor ?? 1;
  const load = p.table ? FlightPhysics.loadAt(p, Omega, p.rho, qf, tf).Q : p.kQ * Omega * Omega * scale * qf;
  const friction = Omega > 0 ? (p.friction || 0) : Math.min(p.friction || 0, Math.max(0, tau));
  const damping = p.Ke * p.Ke / p.R + 2 * load / Math.max(1, Omega);
  const O = Math.max(0, Omega + (tau - load - friction) * dt / (p.J + dt * damping));
  const T = p.table ? FlightPhysics.loadAt(p, O, p.rho, qf, tf).T : p.kT * O * O * scale * tf;
  return { Omega: O, i, tau, T };
}
const heat = (mp, T) => ({ ...mp, R: mp.R * (1 + 0.0039 * (T - 25)), Ke: mp.Ke * Math.max(0.5, 1 - 0.0012 * (T - 25)) });
function collective(c, mp, col) { const Og = GOV * mp.Om, kT = c.tmax / (Og * Og), kQf = collectiveTorque(c) / (Og * Og); return { Og, kT: kT * col, kQ: kQf * (0.3 + 0.7 * col ** 1.5) }; }
// One step of a motor: { Omega, i, tau, T, watts }. ceiling: the most duty its driver gives
function was(c, st, mp, V, u, off, ceiling, dt) {
  let md, esc = 0;
  if (off) {
    const load = FlightPhysics.loadAt(mp, st.Omega), damping = 2 * load.Q / Math.max(1, st.Omega), O = Math.max(0, st.Omega - (load.Q + mp.friction) * dt / (mp.J + dt * damping));
    md = { Omega: O, i: 0, tau: 0, T: FlightPhysics.loadAt(mp, O).T };
  } else if (!isCollective(c)) md = motorDynamics(st.Omega, esc = u, V, mp, dt);
  else {
    st.col = (st.col ?? 0) + (u - (st.col ?? 0)) * Math.min(1, dt / 0.03);
    const L = collective(c, mp, clamp(st.col, 0, 1)), e = (L.Og - st.Omega) / L.Og;
    st.gi = clamp((st.gi || 0) + 4 * e * dt, -0.3, 0.3);
    esc = clamp((mp.Ke * L.Og + mp.R * L.kQ * L.Og * L.Og / mp.Ke) / Math.max(1, V) + 3 * e + st.gi, 0, ceiling);
    md = motorDynamics(st.Omega, esc, V, { ...mp, table: null, kT: L.kT, kQ: L.kQ }, dt);
  }
  return { ...md, watts: Math.max(0, esc * V * md.i) / mp.escEfficiency + (V > 0.5 ? mp.idleW : 0) };
}
const servoTorque = (err, rate, p) => p.stall * (clamp(err / p.band, -1, 1) - rate / p.speed);
const servoWatts = (p, tq, rate, stall) => p.idleW + p.stallW * clamp(Math.abs(tq) / Math.max(.01, stall), 0, 1) ** 2 + Math.abs(tq * rate) / p.efficiency;

/* ── the same runs, through both ── */
let k = 7; const R = (a, b) => { k = Math.imul(k, 1103515245) + 12345 >>> 0; return a + (b - a) * (k / 4294967296); };
const DT = 0.0005; let worst = 0, steps = 0;
const close = (a, b, what, scale = 1) => { const d = Math.abs(a - b) / (scale + Math.abs(b)); assert.ok(d < 2e-5, `${what}: ${a} now, ${b} before`); worst = Math.max(worst, d); };
for (let run = 0; run < 90; run++) {
  const kind = ['esc', 'mosfet'][run % 2], pitch = run % 5 === 4 ? 'collective' : 'fixed', own = run % 3;
  const c = { id: run + 1, type: 'motor', name: 'M' + run, tmax: R(0.3, 30), prop: 0, fm: R(0.4, 0.8), tau: R(0.01, 0.08), mass: 0.03, pitch };
  c.prop = 0.035 * Math.sqrt(c.tmax);
  if (own) { const g = FlightPhysics.motor(c); c.motorPhysics = { kind: own === 1 ? 'brushless' : 'brushed', kv: 60 / (2 * Math.PI * g.Ke) * R(0.7, 1.3), resistance: g.R * R(0.6, 1.6), currentLimit: g.iMax * R(0.5, 1.2), inertia: g.J * R(0.6, 1.5), friction: R(0, 0.002), brushDrop: R(0, 1), idleW: R(0, 2), escEfficiency: R(0.7, 1) }; }
  if (own === 2 && pitch === 'fixed') { const g = FlightPhysics.motor(c); c.propPhysics = { rows: Array.from({ length: 12 }, (_, i) => { const o = g.Om * (i + 1) / 12 * 1.2; return [o * 60 / (2 * Math.PI), g.kT * o * o, g.kQ * o * o]; }) }; }
  c.mp = FlightPhysics.motor(c);
  const lo = 1000 + 70 * (run % 2), hi = lo + R(700, 1000), most = kind === 'mosfet' ? [1, 0.6][run % 4 > 1 ? 1 : 0] : 1;
  global.bus = { escMin: lo, escMax: hi }; global.C = { wiring: { parts: { [c.id]: kind === 'mosfet' ? { driver: 'brushed', maxDuty: most * 100 } : {} } } };
  assert.equal(motorTypeId(c), kind === 'mosfet' ? 'brushed' : 'brushless');
  const T = motorTypeOf(c), a = { Omega: 0 }, b = { Omega: 0, Omg: 0 }; act.set(c.id, b);
  let V = 16, temp = 25, armed = 0, weak = 0, cut = false, th = 0, cmd = 0;
  for (let n = 0; n < 8000; n++) {
    S.t = n * DT;
    if (n % 400 === 0) { V = run % 7 === 3 ? R(9, 13) : R(12, 17); temp = R(10, 140); th = n < 2200 ? 0 : [0, 1, R(0, 1), R(0, 1)][(n / 400 + run) % 4 | 0]; if (run % 11 === 5 && n > 4000 && n < 4400) V = 0; }
    cmd = kind === 'mosfet' ? Math.min(th, most) : th > 0 ? lo + th * (hi - lo) : lo;
    // before: the program's step armed the ESC and made the pulse a throttle, the pack's cutoff stopped it
    let u = Math.fround(cmd);
    if (kind === 'esc') { u = armed >= 1 - 1e-6 && u > lo ? Math.min(1, (u - lo) / (hi - lo)) : 0; if (cmd <= lo + 25) armed += DT; if (V <= 0.5) armed = 0; }
    if (kind === 'esc') { if (!(u > 0)) { weak = 0; cut = false; } else { weak = V < 11.2 ? weak + DT : 0; if (weak > 1.5) cut = true; } }
    const near = kind === 'esc' && (Math.abs(armed - 1) < 0.002 || Math.abs(weak - 1.5) < 0.002);   // (its clock adds up in 32 bits: it may switch a step earlier or later)
    const off = !(V > 0.5) || cut || isCollective(c) && !(u > 0), mp = heat(c.mp, temp);
    const x = was(c, a, mp, V, u, off, most, DT);
    const on = motorRun(c, b, T, Math.fround(cmd), 0, a.Omega, V, temp, DT);
    if (!near) {
      steps++; const at = `run ${run} (${kind}, ${pitch}) step ${n}`, tq = c.mp.ratedQ;
      close(on.torque, x.tau, at + ' torque', tq); close(on.amps, x.i, at + ' current', c.mp.ratedCurrent); close(on.watts, x.watts, at + ' power', 1 + 16 * c.mp.ratedCurrent); close(on.heat, x.i * x.i * mp.R, at + ' heat', c.mp.ratedCurrent ** 2 * mp.R);
      assert.equal(on.state, cut ? 2 : kind === 'esc' && armed < 1 && Math.fround(cmd) > lo ? 1 : 0, at + ' state');
      // and the shaft: turned by one formula, whatever drives it
      const L = isCollective(c) ? { ...c.mp, table: null, ...collective(c, c.mp, clamp(on.pitch, 0, 1)) } : c.mp, s = shaftStep(a.Omega, on, L, DT);
      if (!off || !isCollective(c)) { close(s.Omega, x.Omega, at + ' speed', c.mp.Om); close(s.T, x.T, at + ' thrust', c.tmax); }   // (a collective rotor let go: its blades flatten now, they used to give a fixed one's thrust)
    }
    a.Omega = x.Omega; if (off && isCollective(c)) a.col = on.pitch;   // (the blades it starts again with)
  }
}
console.log(`Motors: ${steps} steps of a speed controller and a MOSFET, on fixed and collective rotors, as the laws gave them (at most ${worst.toExponential(1)} off)`);

worst = 0; steps = 0; global.C = { wiring: { parts: {} } };
for (let run = 0; run < 60; run++) {
  const j = { id: 200 + run, type: 'joint', name: 'S' + run, range: R(10, 90), rate: R(30, 900), torque: R(0.05, 5), lag: run % 3 ? R(0, 0.06) : 0, offset: R(-6, 6), ...(run % 2 ? { servoPhysics: { idleW: R(0, 1), stallW: R(0, 9), efficiency: R(0.3, 1) } } : {}) };
  const pin = run % 4 ? {} : { center: Math.round(R(1300, 1700)), usPerRad: R(400, 900) }; global.C = { wiring: { parts: { [j.id]: pin } } };
  const center = pin.center ?? 1500, per = pin.usPerRad ?? 636.6, T = motorTypeOf(j), st = {}, q = [], Rg = j.range * D2R, phys = { idleW: .15, stallW: 5, efficiency: .65, ...j.servoPhysics };
  assert.equal(motorTypeId(j), 'servo'); assert.equal(motorTurns(j), 'range');
  let us = center;
  for (let n = 0; n < 3000; n++) {
    S.t = n * DT; if (n % 137 === 0) us = Math.fround(clamp(center + R(-1.8, 1.8) * per, 500, 2500));
    const angle = Math.fround(R(-1.5, 1.5)), rate = Math.fround(R(-8, 8));
    q.push([S.t, clamp((us - center) / per, -Rg, Rg)]); while (q.length > 1 && q[1][0] <= S.t - j.lag + 1e-9) q.shift();
    const t = servoTorque(q[0][1] + j.offset * D2R - angle, rate, { stall: j.torque, speed: Math.max(1, j.rate) * D2R, band: 3 * D2R });
    const on = motorRun(j, st, T, motorCmd(j, st, us, motorSetting(j, 'lag')), angle - motorSetting(j, 'offset') * D2R, rate, 5, 25, DT);   // (mounted off by a little: its own angle is that much less)
    close(on.torque, t, `servo ${run} step ${n} torque`, j.torque); close(on.watts, servoWatts(phys, t, rate, j.torque), `servo ${run} step ${n} power`, 1 + 8 * j.torque); steps++;
    assert.equal(on.damp, 0); assert.equal(on.friction, 0);
  }
  const limp = motorRun(j, st, T, 0, 0.2, 0, 5, 25, DT), dead = { ...motorRun(j, st, T, center, 0.2, 0, 0, 25, DT) };   // no pulses; no power
  assert.equal(limp.torque, 0); assert.ok(limp.friction > 0); assert.equal(dead.torque, 0); assert.equal(dead.watts, 0); assert.ok(dead.friction > 0);
}
console.log(`Servos: ${steps} steps as the law gave them (at most ${worst.toExponential(1)} off); with no pulses or no power only their gears hold`);

// Nothing of a motor is left in the simulator: every built-in type has its model and passes the checks a person's own do
for (const t of Object.values(TYPES_SHIPPED.motors)) assert.deepEqual(typeErrors('motor', t), [], t.id);
const err = o => typeErrors('motor', { ...motorType('servo'), ...o }).join('; ');
assert.match(err({ model: 'function model(st, p, params, dt) {\n  return { torque: q, watts: 0 };\n}' }), /model: line 2/);
assert.match(err({ model: 'let a = 1;' }), /function model\(st, p, params, dt\)/); assert.match(err({ drives: 'wing' }), /drives:/); assert.match(err({ signal: 'smoke' }), /signal:/);
assert.match(err({ command: { unit: 'rad', turns: 'range' } }), /unit: µs/); assert.match(err({ command: { unit: 'µs', lo: 'nothing', hi: 1, turns: 'range' } }), /lo: a number, or the name/);
assert.match(err({ command: { unit: 'µs', lo: 0, hi: 1 } }), /turns:/); assert.match(err({ stops: ['explodes'] }), /stops:/); assert.match(err({ states: { 0: { word: 'x', text: 'y' } } }), /states\.0/);
// A model that fails: the motor does nothing, its card says how, and it starts again
{
  const c = { id: 999, type: 'joint', name: 'Bad', torque: 1 }, st = {}, mine = { ...motorType('servo'), id: 'mine', model: 'function model(st, p, params, dt) { const a = [1, 2]; return { torque: a[p.cmd], watts: 0 }; }' };
  assert.deepEqual(typeErrors('motor', mine), []);
  assert.equal(motorRun(c, st, mine, 1, 0, 0, 5, 25, DT).torque, 2); assert.equal(motorRun(c, st, mine, 7, 0, 0, 5, 25, DT).torque, 0); assert.match(st.why, /model/); assert.equal(motorRun(c, st, mine, 0, 0, 0, 5, 25, DT).torque, 1); assert.equal(st.why, '');
  const nan = { ...mine, model: 'function model(st, p, params, dt) { return { torque: Math.sqrt(p.cmd), watts: 1 }; }' };
  assert.equal(motorRun(c, st, nan, -1, 0, 0, 5, 25, DT).watts, 0); assert.match(st.why, /torque that is no number/);
}
// What it says of itself, once for all that say the same
{
  global.bus = { escMin: 1100, escMax: 1900 }; global.C = { wiring: { parts: {} } }; const cs = [1, 2].map(i => ({ id: 900 + i, type: 'motor', name: 'M' + i, tmax: 6, prop: .1, fm: .6, tau: .03, mass: .03, mp: null }));
  for (const c of cs) { c.mp = FlightPhysics.motor(c); act.set(c.id, { out: { ...MOTOR_NONE, state: 2 } }); }
  motorNews(cs); assert.deepEqual(said, ['M1, M2: cut off, the pack stayed under 11.2 V']);
  act.get(901).out.state = act.get(902).out.state = 1; assert.equal(motorsWait(cs), 'M1, M2: waits for 1 s of its lowest pulse (1100 µs) before it starts'); act.get(901).out.state = act.get(902).out.state = 0; assert.equal(motorsWait(cs), '');
}
// Friction holds a joint against a load under it, drags on one that turns, and lets a stronger load through
{
  const swing = load => { const st = {}, I = 0.002; let th = 0, w = 0; for (let n = 0; n < 4000; n++) { const f = jointFriction(st, 0.1, th, w, 0.0004, DT); w += (load + f) / I * DT; th += w * DT; } return { th, w }; };
  const held = swing(0.09), slips = swing(0.15); assert.ok(Math.abs(held.th) < 0.002 && Math.abs(held.w) < 1e-6, 'held: ' + JSON.stringify(held)); assert.ok(Math.abs(slips.w - (0.05 / 0.002) * 2) < 0.5, 'slips: ' + JSON.stringify(slips));
  const st = {}; let th = 0, w = 5; for (let n = 0; n < 4000; n++) { w += jointFriction(st, 0.1, th, w, 0.0004, DT) / 0.002 * DT; th += w * DT; } assert.ok(Math.abs(w) < 1e-6 && Math.abs(th - 5 * 5 / (2 * 50)) < 0.01, 'coasts to rest: ' + th);
}
console.log('Their checks, a failing model, their own words and friction passed.');
