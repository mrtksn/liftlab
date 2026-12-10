// The flight program (examples/fc-ide/flight-pi.json) on the bench (js/fc-bench.js), for its tests
// (tools/test_flight_pi.js) and for trying it by hand: `node tools/flight_pi_bench.js` arms, takes off, holds, lands
// and prints what it said and how it went.
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });
const D = 180 / Math.PI;
const PROJ = path.join(__dirname, '..', 'examples', 'fc-ide', 'flight-pi.json');

// A flight on the bench. opt: constants { name: value } to change, bench { field: value } to change (the bench file's,
// rope off unless given), calibrated (default true: the level kept in the constants).
function flightBench(opt = {}) {
  const proj = JSON.parse(fs.readFileSync(PROJ, 'utf8'));
  const consts = { ...JSON.parse(proj.constants), ...(opt.calibrated === false ? {} : { levelZ: [0, 0, 1], levelX: [1, 0, 0] }), ...(opt.constants || {}) };
  proj.constants = JSON.stringify(consts);
  const C = rtCompile(proj);
  if (C.errors.length) throw new Error('compile: ' + JSON.stringify(C.errors));
  const bench = { ...JSON.parse(proj.bench), rope: { on: false }, ...(opt.bench || {}) };
  const B = new FcBench(benchConfig(bench)); B.load(C, proj.files); B.ctl('clear');
  if (opt.piLag) piLag(B, opt.piLag);
  const names = C.panel.knobs.map(k => k.name), def = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
  const F = { B, C, proj, consts, k: {}, logs: 0, each: null };
  F.show = () => ({ ...Object.fromEntries(C.panel.show.map((n, i) => [n, +B.show[i]])), ...Object.fromEntries(C.panel.pi.show.map((n, i) => [n, +(B.pi.show[i] ?? 0)])) });
  F.page = true;   // false: the page went quiet
  F.knobs = () => F.page ? names.map(n => F.k[n] ?? def[n]) : null;
  F.run = (sec, each) => { const n = Math.round(sec * B.cfg.rate); for (let i = 0; i < n; i++) { B.tick(F.knobs()); if (each) each(); if (F.each) F.each(); } };
  F.set = o => Object.assign(F.k, o);
  F.press = name => { F.k[name] = 1; F.run(0.05); F.k[name] = 0; F.run(0.05); };
  F.until = (cond, max, each) => { const n = Math.round(max * B.cfg.rate); for (let i = 0; i < n; i++) { B.tick(F.knobs()); if (each) each(); if (F.each) F.each(); if (cond()) return B.drone.t; } return -1; };
  F.phase = () => F.show().phase;
  F.z = () => B.drone.p[2];
  F.lean = () => { const a = B.drone.attitude(); return Math.max(Math.abs(a.roll), Math.abs(a.pitch)) * D; };
  F.motors = () => B.sent.map(us => Math.max(0, (us - consts.escMin) / (consts.escMax - consts.escMin)));
  F.text = l => { const site = (l.pi ? C.pi.sites : C.sites)[l.site]; let k = 0; return (l.pi ? 'pi: ' : '') + site.parts.map(p => p.label != null ? p.label : fmtV(l.vals[k++])).join(' '); };
  F.said = () => B.logs.slice(F.logs).map(F.text);
  F.mark = () => { F.logs = B.logs.length; };
  F.saidAny = re => F.said().some(x => re.test(x));
  return F;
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

if (typeof module !== 'undefined') module.exports = { flightBench, D };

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
