// The flight program (defaults/programs/flight-pi.json) on the bench (js/fc-bench.js), for its tests
// (tools/test_flight_pi.js) and for trying it by hand: `node tools/flight_pi_bench.js` arms, takes off, holds, lands
// and prints what it said and how it went.
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });
const D = 180 / Math.PI;
const PROJ = process.env.FLIGHT_PROJECT || path.join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json');

// A flight on the bench. opt: constants { name: value } to change, bench { field: value } to change (the bench file's,
// rope off unless given), calibrated (default true: the level kept in the constants), limits (true: the program's own floorMin and floorMax), project (another file than the default).
function flightBench(opt = {}) {
  const proj = JSON.parse(fs.readFileSync(opt.project || PROJ, 'utf8'));
  const consts = { ...JSON.parse(proj.constants), ...(opt.calibrated === false ? {} : { levelZ: [0, 0, 1], levelX: [1, 0, 0] }), ...(opt.constants || {}) };
  proj.constants = JSON.stringify(consts);
  const C = rtCompile(proj);
  if (C.errors.length) throw new Error('compile: ' + JSON.stringify(C.errors));
  const bench = { ...JSON.parse(proj.bench), rope: { on: false }, ...(opt.bench || {}) };
  const B = new FcBench(benchConfig(bench)); B.load(C, proj.files); B.run.traces = B.piRun.traces = false; B.ctl('clear');
  if (opt.piLag) piLag(B, opt.piLag);
  const names = C.panel.knobs.map(k => k.name), def = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
  // (the height limits out of the way, unless opt.limits: most of these flights are about something else)
  const F = { B, C, proj, consts, k: opt.limits ? {} : { floorMin: 0.6, floorMax: 2 }, logs: 0, each: null };
  const fcShow = C.panel.show, piShow = C.panel.pi.show, phaseAt = piShow.indexOf('phase');
  F.show = () => { const o = {}; for (let i = 0; i < fcShow.length; i++) o[fcShow[i]] = +B.show[i]; for (let i = 0; i < piShow.length; i++) o[piShow[i]] = +(B.pi.show[i] ?? 0); return o; };
  F.page = true;   // false: the page went quiet
  F.knobs = () => F.page ? names.map(n => F.k[n] ?? def[n]) : null;
  F.run = (sec, each) => { const n = Math.round(sec * B.cfg.rate); for (let i = 0; i < n; i++) { B.tick(F.knobs()); if (each) each(); if (F.each) F.each(); } };
  F.set = o => Object.assign(F.k, o);
  F.press = name => { F.k[name] = 1; F.run(0.05); F.k[name] = 0; F.run(0.05); };
  F.until = (cond, max, each) => { const n = Math.round(max * B.cfg.rate); for (let i = 0; i < n; i++) { B.tick(F.knobs()); if (each) each(); if (F.each) F.each(); if (cond()) return B.drone.t; } return -1; };
  F.phase = () => +(B.pi.show[phaseAt] ?? 0);
  F.z = () => B.drone.p[2];
  F.lean = () => { const a = B.drone.attitude(); return Math.max(Math.abs(a.roll), Math.abs(a.pitch)) * D; };
  F.motors = () => B.sent.map(us => Math.max(0, (us - consts.escMin) / (consts.escMax - consts.escMin)));
  F.text = l => { const site = (l.pi ? C.pi.sites : C.sites)[l.site]; let k = 0; return (l.pi ? 'pi: ' : '') + site.parts.map(p => p.label != null ? p.label : fmtV(l.vals[k++])).join(' '); };
  F.said = () => B.logs.slice(F.logs).map(F.text);
  F.mark = () => { F.logs = B.logs.length; };
  F.saidAny = re => F.said().some(x => re.test(x));
  return F;
}
// The real drone as measured in flight (2026-12-16): 420 g on 5 N, roll 720 and pitch 440 rad/s² for each unit of push,
// motors 20 ms, 10 ms dead. o: knobs, constants, bench, piLag as for flightBench; dead: that many ms instead.
function realDrone(o = {}) {
  const G = flightBench({ piLag: 0.015, ...o, bench: { mass: 0.42, inertia: [0.00071, 0.00117, 0.00223], lag: 0.02, gyroNoise: 0.01, ...(o.bench || {}) } });
  const q = [], step = G.B.drone.step; G.B.drone.step = function (us, dt) { q.push(us.slice()); step.call(this, q.length > (o.dead ?? 10) ? q.shift() : us.map(() => 1000), dt); };
  G.set({ kp: 0.16, ki: 0.1, kd: 0.04, gyroHz: 68, dHz: 59, ...(o.knobs || {}) }); return G;
}
// It, standing on its feet: the weight cog [m ahead, left] off the middle, on a ramp [degrees it rises ahead, left],
// each motor's power (1: as the others)
// (rocks: degrees it rocks ahead and back, on a belly that reaches lower than its feet)
const onFeet = ({ cog = [0, 0], ramp = [0, 0], power = [1, 1, 1, 1], grip = 0.6, rocks = 0, ...o } = {}) => realDrone({ ...o, bench: { legs: { x: 0.06, y: 0.06, h: 0.05, grip,
  ...(rocks ? { feet: [[1, 1], [0, 1], [-1, 1], [-1, -1], [0, -1], [1, -1]].map(([a, b]) => [a * 0.06, b * 0.06, 0.05 + (a ? 0 : 0.06 * Math.tan(rocks / D))]) } : {}) }, cog, ramp,
  motors: BENCH_DEFAULT.motors.map((m, i) => ({ ...m, power: power[i] })), ...(o.bench || {}) } });
// The rangefinder reading wrongly from now on: fn(the true range, s since now) → what it says (0: nothing), 10 times a
// second as the real one; between, its last reading stays.
function rangeFault(B, fn) {
  const t0 = B.drone.t; let flow = B.drone.flow, said = flow[10], at = -1;
  Object.defineProperty(B.drone, 'flow', { configurable: true, get: () => flow, set(v) {
    if (this.t - at >= 0.1) { at = this.t; said = fn(v[10], this.t - t0); }
    flow = v.slice(); flow[10] = said;
  } });
}
// The air and the camera as they are: frames late s old and noisy (rad/s), a draught that wanders (wind, m/s² RMS).
// Returns { on } to start and stop the draught. The same seed blows the same wind.
function roughAir(B, { late = 0.045, noise = 0.06, wind = 0.35, seed = 1 } = {}) {
  const rnd = () => { seed = (seed + 0x6D2B79F5) | 0; let t = Math.imul(seed ^ (seed >>> 15), 1 | seed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  const gauss = () => Math.sqrt(-2 * Math.log(rnd() + 1e-9)) * Math.cos(2 * Math.PI * rnd());
  const D = B.drone, frames = [D.flow], step = D.step, a = [0, 0], air = { on: false };
  Object.defineProperty(D, 'flow', { configurable: true,
    get() { while (frames.length > 1 && frames[1][1] <= this.t - late) frames.shift(); return frames[0]; },
    set(v) { v = v.slice(); if (v[0]) { v[2] += noise * gauss(); v[3] += noise * gauss(); } else v[1] = this.t; frames.push(v); } });
  D.step = function (us, dt) {
    step.call(this, us, dt); if (!air.on) return;
    for (let k = 0; k < 2; k++) { a[k] += -a[k] * dt / 1.5 + wind * Math.sqrt(2 * dt / 1.5) * gauss(); this.v[k] += a[k] * dt; this.a[k] += a[k]; }
  };
  return air;
}
// The camera's readings held up while closed(s since now): the one before stays (after roughAir, when both are used)
function frameGate(B, closed) {
  const D = B.drone, d = Object.getOwnPropertyDescriptor(D, 'flow'), t0 = D.t; let now = D.flow, last = now;
  const get = d.get ? () => d.get.call(D) : () => now, set = d.set ? v => d.set.call(D, v) : v => { now = v; };
  Object.defineProperty(D, 'flow', { configurable: true, get() { if (!closed(this.t - t0)) last = get(); return last; }, set });
}
// The camera mounted 90° from where the design has it (after roughAir, when both are used)
function cameraTurned(B) {
  const D = B.drone, d = Object.getOwnPropertyDescriptor(D, 'flow'); let flow = D.flow;
  Object.defineProperty(D, 'flow', { configurable: true, get: () => d.get ? d.get.call(D) : flow, set(v) { v = v.slice(); [v[2], v[3]] = [v[3], -v[2]]; if (d.set) d.set.call(D, v); else flow = v; } });
}
// The link between the Pi and the flight controller, lag s each way (the bench has none): the Pi sees the flight
// controller's show as it was lag ago, and what it sets reaches the flight controller lag later.
function piLag(B, lag) {
  const seen = [], due = [], piTick = B.piTick.bind(B);
  let now = B.pi.out.slice();
  B.piTick = function (knobs) {
    const t = this.drone.t, show = this.show;
    seen.push({ t, show: show.slice() });
    while (seen.length > 1 && seen[1].t <= t - lag) seen.shift();
    this.show = seen[0].show;
    const before = this.pi.out;
    piTick(knobs);
    this.show = show;
    if (this.pi.out !== before) due.push({ t: t + lag, out: this.pi.out.slice() });
    while (due.length && due[0].t <= t + 1e-9) now = due.shift().out;
    this.pi.out = now;
  };
}
const fmtV = v => ArrayBuffer.isView(v) || (v && typeof v === 'object' && !Array.isArray(v)) ? (v.length === 1 || Object.keys(v).length === 1 ? fmtV(v[0]) : fmtV(Array.from(Object.values(v)))) : Array.isArray(v) ? '[' + v.map(fmtV).join(', ') + ']' : typeof v === 'number' ? (Math.abs(v) >= 100 || Number.isInteger(v) ? String(Math.round(v * 100) / 100) : v.toFixed(3)) : JSON.stringify(v);

// The motors starting together, as in the flight of 2026-12-16 17:22: for 0.3 s the gyro reads up to 5 rad/s, with a mean that isn't
// there, the accelerometer up to 25 m/s², some readings missed; then idling, and in the air, it shakes as it did.
function motorShake(B) {
  const d = B.drone, was = d.sensors; let from = -1, seed = 5;
  const r = () => (seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296, g = () => Math.sqrt(-2 * Math.log(r() + 1e-9)) * Math.cos(2 * Math.PI * r());
  d.sensors = function (...a) {
    const s = was.apply(this, a), add = (w, f) => { for (let i = 0; i < 3; i++) { s[1 + i] += w[i] * g(); s[4 + i] += f[i] * g(); } };
    if (from < 0 && B.sent && B.sent[0] > 1080) from = this.t;
    if (from < 0) return s;
    if (this.t - from < 0.32) { add([0, 1.8, 0], [7, 3, 4]); s[2] += 1; if (r() < 0.04) for (let i = 1; i < 8; i++) s[i] = 0; }
    else if (this.p[2] < 0.1) add([0, 0.29, 0], [1.1, 0.5, 0.8]);
    else add([0.09, 0.15, 0], [0.8, 0, 2.5]);
    return s;
  };
}

if (typeof module !== 'undefined') module.exports = { motorShake, realDrone, onFeet, rangeFault, roughAir, frameGate, cameraTurned, flightBench, D };

if (require.main === module) {
  const F = flightBench();
  F.run(0.5);
  F.set({ arm: 1 }); F.run(5.5);
  console.log('after arming: phase', F.phase(), 'motors', F.motors().map(x => x.toFixed(2)).join(' '));
  F.set({ fly: 1 });
  let top = 0;
  F.run(8, () => { top = Math.max(top, F.z()); });
  const s = F.show();
  console.log(`flying: phase ${s.phase}, ${F.z().toFixed(2)} m (estimate ${s.height.toFixed(2)}, top ${top.toFixed(2)}), lean ${F.lean().toFixed(1)}°, hold ${s.holdState}, collective ${s.collective.toFixed(2)}`);
  F.set({ fly: 0 }); F.run(8);
  console.log(`landed: phase ${F.phase()}, ${F.z().toFixed(2)} m`);
  for (const l of F.said()) console.log('  ' + l);
}
