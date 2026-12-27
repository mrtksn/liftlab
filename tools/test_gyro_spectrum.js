// The gyro's recording, end to end: the flight program's own lines (Record vibration) on the bench with the motors
// shaking it, put together by js/gyro-spectrum.js; the frequency and size found; and what it says the filters leave
// against what the program's filters do leave, for every slider.
'use strict';
const G = require('../js/gyro-spectrum.js'), { flightBench, D } = require('./flight_pi_bench.js');
let bad = 0; const CHECK = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) bad++; };
// The motors shake the gyro: size °/s at hz, as strong as they push (standing, nothing)
function shake(F, hz, size) {
  const dr = F.B.drone, was = dr.sensors;
  dr.sensors = function (...a) { const r = was.apply(this, a), on = Math.min(1, this.T.reduce((x, y) => x + y, 0) / (this.cfg.mass * 4.9)); for (let i = 0; i < 3; i++) r[1 + i] += on * size / D * Math.sin(2 * Math.PI * hz * this.t + 2 * i); return r; };
}
const hover = (hz, size, k = {}) => { const F = flightBench(); if (hz) shake(F, hz, size); F.set({ autoFilter: 0, ...k }); F.run(0.5); F.set({ arm: 1 }); F.run(5.5); F.set({ fly: 1 }); F.run(5); return F; };
// Its lines since, as a page gets them
const lines = F => F.B.logs.slice(F.logs).filter(l => !l.pi).map(l => { const s = F.C.sites[l.site]; let k = 0; return rtSamples(rtDecode(s, () => l.vals[k++])); }).filter(Boolean);
const record = F => { F.mark(); F.press('recordGyro'); F.run(2.2); let r = null; for (const l of lines(F)) r = G.add(r, l); return r; };

{
  const F = hover(183, 20), r = record(F), L = lines(F);
  CHECK(L.length === 40 && L.every(l => l.name === 'gyro' && l.values.length === 150) && r.n === 2000 && r.rate === 1000, `Record vibration: ${L.length} lines, ${r && r.n} samples at ${r && r.rate} a second`);
  CHECK(F.said().filter(x => /recording the gyro/.test(x)).length === 1, 'it says once that it records');
  const S = G.spectrum(r), p = G.peak(S);
  CHECK(!!p && Math.abs(p.hz - 183) <= 2, `the motors' shaking is found: ${p && p.hz} Hz (it is at 183)`);
  CHECK(Math.abs(p.size - 20 * Math.sqrt(3)) < 6, `its size: ${p.size.toFixed(1)} °/s over the three axes (34.6 put in)`);
  CHECK(p.wide >= 30 && p.wide <= 60, `a notch ${p.wide} Hz wide covers it`);
  // a fifth of the lines lost on the way
  let q = null; L.forEach((l, i) => { if (i % 13 !== 5) q = G.add(q, l); });
  const p2 = G.peak(G.spectrum(q));
  CHECK(q.n < 2000 && !!p2 && Math.abs(p2.hz - 183) <= 3, `with lines lost (${q.n} samples came): ${p2 && p2.hz} Hz`);
  CHECK(G.spectrum({ rate: 1000, parts: new Map([[0, L[0].values], [100, L[2].values]]) }) === null, 'next to nothing came: no picture');
  // recorded again: a new one
  const again = L.reduce((a, l) => G.add(a, l), r); CHECK(again !== r && again.n === 2000, 'recorded again: a new recording, not more of the old one');
}
{
  const F = hover(0, 0), S = G.spectrum(record(F));
  CHECK(G.peak(S) === null, 'nothing shakes: nothing found');
}
// What is left of a shake after the program's filters (its st.w and st.wD, here from the filter function on its own) is what
// response() says, at each slider
{
  const src = JSON.parse(require('fs').readFileSync(require('path').join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json'), 'utf8')).files;
  const add = (a, b) => a.map((x, i) => x + b[i]), sub = (a, b) => a.map((x, i) => x - b[i]), scl = (a, k) => a.map(x => x * k), clamp = (x, a, b) => Math.min(b, Math.max(a, x));
  const f = new Function('add', 'sub', 'scl', 'clamp', src.notch + src.followShake + src.gyroFilter + '; return gyroFilter;')(add, sub, scl, clamp);
  let worst = 0, late = 0;
  for (const set of [{ gyroHz: 80, dHz: 160 }, { gyroHz: 40, dHz: 30 }, { gyroHz: 160, dHz: 160, notchHz: 183, notchWide: 50 }, { gyroHz: 100, dHz: 60, notchHz: 60, notchWide: 100 }, { gyroHz: 160, dHz: 160 }])
    for (const hz of [5, 30, 61, 120, 183, 250, 400]) {
      const k = { notchHz: 0, notchWide: 50, notchFollow: 0, ...set }, F = { notch: k.notchHz, width: k.notchWide, lowpass2: k.gyroHz, dterm: k.dHz };
      const st = { shake: { n: 0 }, w: [0, 0, 0], wLp: [0, 0, 0], wD: [0, 0, 0], notch: { hz: 0, wide: 0, b: 1, a1: 0, a2: 0, p: [0, 0, 0], q: [0, 0, 0] } };
      const m = [[0, 0], [0, 0]], N = 2000;
      for (let i = 0; i < 2 * N; i++) {
        const ph = 2 * Math.PI * hz * i / 1000; f(st, [Math.sin(ph), 0, 0], k, 0.001, 0.001);
        if (i >= N) [st.w[0], st.wD[0]].forEach((y, j) => { m[j][0] += 2 / N * y * Math.sin(ph); m[j][1] += 2 / N * y * Math.cos(ph); });
      }
      for (const j of [0, 1]) { const H = G.response(F, hz, 1000, !!j); worst = Math.max(worst, Math.hypot(H[0] - m[j][0], H[1] - m[j][1])); if (hz === 5) late = Math.max(late, Math.abs(G.delay(F, 1000, !!j) - -Math.atan2(m[j][1], m[j][0]) / (2 * Math.PI * 5) * 1000)); }
    }
  CHECK(worst < 0.005 && late < 0.05, `what it says the filters leave is what the program's leave: off by ${worst.toFixed(4)} at most, the delay by ${late.toFixed(3)} ms`);
  CHECK(Math.abs(G.delay({ lowpass2: 160 }, 1000)) < 0.1 && G.delay({ lowpass2: 80 }, 1000) > 1.5, `off costs no delay, 80 Hz ${G.delay({ lowpass2: 80 }, 1000).toFixed(1)} ms, 40 Hz ${G.delay({ lowpass2: 40 }, 1000).toFixed(1)} ms, a notch at 183 ${G.delay({ notch: 183, width: 50 }, 1000).toFixed(1)} ms`);
}
// In flight: the notch takes the motors' jitter out, every filter at its ends still flies level, and moving them in the
// hover doesn't jump
const jitter = F => { let n = 0, sum = 0, was = null, lean = 0; F.run(3, () => { const u = F.motors(); if (was) { sum += Math.abs(u[0] - was[0]); n++; } was = u; lean = Math.max(lean, F.lean()); }); return { j: 100 * sum / n, lean, cuts: F.show().guardCuts }; };
{
  const F = hover(180, 60), a = jitter(F); F.set({ notchHz: 180 }); const b = jitter(F);
  CHECK(b.j < a.j / 20 && b.lean < 1.5 && F.show().phase === 5, `shaking at 180 Hz: a notch there, put in while it hovers, takes the motors' jitter from ${a.j.toFixed(2)} to ${b.j.toFixed(2)} % a loop, level (${b.lean.toFixed(1)}°)`);
}
for (const [what, k] of [['the lowest low-passes and the widest notch at its lowest', { gyroHz: 40, dHz: 30, notchHz: 50, notchWide: 100 }], ['every filter off', { gyroHz: 160, dHz: 160 }]]) {
  const F = hover(0, 0); F.set(k); const r = jitter(F);
  CHECK(F.show().phase === 5 && r.lean < 1.5 && r.cuts === 0, `${what}, set in the hover: it flies on level (${r.lean.toFixed(1)}° at most)`);
}
// The notch that follows the motors (followShake): on the program's own function first. Each: the shaking there [Hz] over time, its size
{
  const pr = JSON.parse(require('fs').readFileSync(require('path').join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json'), 'utf8')), C = JSON.parse(pr.constants);
  const add = (a, b) => a.map((x, i) => x + b[i]), sub = (a, b) => a.map((x, i) => x - b[i]), scl = (a, k) => a.map(x => x * k), dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0), clamp = (x, a, b) => Math.min(b, Math.max(a, x));
  const follow = new Function('add', 'sub', 'scl', 'dot', 'clamp', 'C', pr.files.followShake + '; return followShake;')(add, sub, scl, dot, clamp, C);
  // (under it the flying: 60 °/s at 1.5 Hz and 15 at 6)
  const go = (hzAt, size, T, from) => { const f = { c: Math.cos(2 * Math.PI * 0.2), size: 0, n: 0, x: [0, 0, 0], u1: [0, 0, 0], u2: [0, 0, 0] }; let ph = 0, worst = 0, at = 0;
    for (let i = 0; i < T * 1000; i++) { const t = i / 1000; ph += 2 * Math.PI * hzAt(t) / 1000; at = follow(f, [0, 1, 2].map(k => (size * Math.sin(ph + k) + 60 * Math.sin(2 * Math.PI * 1.5 * t + k) + 15 * Math.sin(2 * Math.PI * 6 * t + k)) / D), 0.001); if (t >= from) worst = Math.max(worst, Math.abs(at - hzAt(t))); } return { worst, at }; };
  for (const hz of [90, 150, 250, 390]) { const r = go(() => hz, 5, 1, 0.25); CHECK(r.worst < 4, `it finds ${hz} Hz within a quarter second, off by ${r.worst.toFixed(1)} Hz`); }
  const j = go(t => t < 1 ? 150 : 230, 5, 2, 1.15), j0 = go(t => t < 1 ? 150 : 230, 5, 0.9, 0.25), sw = go(t => 200 + 40 * Math.sin(2 * Math.PI * t), 5, 3, 0.5);
  CHECK(j.worst < 4 && j0.worst < 4, `the motors jump from 150 to 230 Hz: on it again 0.15 s later (${j.worst.toFixed(1)} Hz off)`);
  CHECK(sw.worst < 12, `they go between 160 and 240 Hz every second: ${sw.worst.toFixed(1)} Hz behind at most`);
  const still = go(() => 300, 0, 3, 0); CHECK(Math.abs(still.at - 200) < 5, `only the flying, no shaking: it stays where it was (${still.at.toFixed(0)} Hz)`);
}
// and in flight, each motor shaking at its own speed (as the root of its thrust; 190 Hz in the hover): up, forward, down
function shakeByMotor(F, size) {
  const dr = F.B.drone, was = dr.sensors, ph = [0, 1, 2, 3]; let t0 = null; F.hz = 0;
  dr.sensors = function (...a) { const r = was.apply(this, a), dt = t0 == null ? 0 : this.t - t0; t0 = this.t; const h = this.cfg.mass * 9.81 / 4;
    const f = this.T.map(T => 190 * Math.sqrt(Math.max(0, T) / h)); F.hz = f.reduce((x, y) => x + y, 0) / 4;
    this.T.forEach((T, m) => { ph[m] += 2 * Math.PI * f[m] * dt; for (let i = 0; i < 3; i++) r[1 + i] += size / D * Math.max(0, T) / h * Math.sin(ph[m] + i * (1 + m)); }); return r; };
}
{
  const fly = k => { const F = flightBench(); shakeByMotor(F, 15); F.set({ autoFilter: 0, ...k }); F.run(0.5); F.set({ arm: 1 }); F.run(5.5); F.set({ fly: 1 }); F.run(5); F.mark();
    const hover = jitter(F); let off = 0, lean = 0, n = 0, sum = 0, was = null; const at = () => { const l = lines(F).filter(x => x.name === 'notch'); return l.length ? l[l.length - 1].values[0] : 0; }, hz = at(), hoverHz = F.hz;
    const watch = () => { const u = F.motors(); if (was) { sum += Math.abs(u[0] - was[0]); n++; } was = u; lean = Math.max(lean, F.lean()); };
    F.set({ climb: 1 }); F.run(1, watch); F.set({ climb: 0, pitch: 0.6 }); F.run(1.5, watch); F.set({ pitch: 0, climb: -1 }); F.run(1, watch); F.set({ climb: 0 }); F.run(1.5, watch);
    const r = { hover, hz, hoverHz, moving: 100 * sum / n, lean, phase: F.show().phase, cuts: F.show().guardCuts, lines: lines(F).filter(x => x.name === 'notch').length };
    F.set({ fly: 0 }); F.run(12); r.down = F.show().phase; return r; };
  const off = fly({}), on = fly({ notchFollow: 1 }), fixed = fly({ notchHz: 190 });
  CHECK(Math.abs(on.hz - on.hoverHz) < 6, `in the hover it says it is at ${on.hz.toFixed(0)} Hz (the motors: ${on.hoverHz.toFixed(0)}), ${on.lines} times in 8 s`);
  CHECK(on.hover.j < off.hover.j / 5 && on.moving < off.moving / 2.5, `the motors' jitter: hovering ${off.hover.j.toFixed(2)} % a loop without, ${on.hover.j.toFixed(2)} with it; climbing and moving ${off.moving.toFixed(2)} and ${on.moving.toFixed(2)} (a fixed notch: ${fixed.hover.j.toFixed(2)}, ${fixed.moving.toFixed(2)})`);
  CHECK(on.hover.lean < 1.5 && on.phase === 5 && on.cuts === 0 && on.lean < off.lean + 2 && on.down === 2, `it flies as before (level to ${on.hover.lean.toFixed(1)}°, ${on.lean.toFixed(0)}° at most moving), and lands`);
  const F = hover(0, 0); F.set({ notchFollow: 1 }); const r = jitter(F); CHECK(r.lean < 1.5 && F.show().phase === 5 && r.cuts === 0, 'switched on in the hover with nothing shaking: it flies on level');
}
// Where what shakes faster than half the recording's rate shows, and the marks over it
{
  const at = [[145, 145], [500, 500], [507, 493], [563.9, 436.1], [1000, 0], [1290, 290], [1720, 280]].map(([hz, f]) => Math.abs(G.fold(hz, 1000) - f));
  CHECK(Math.max(...at) < 1e-9, 'a frequency over half the rate folds down');
  const b = G.brackets([{ name: 'motors', hz: 152 }, { name: 'motors', hz: 140 }, { name: 'motors', hz: 148 }, { name: 'motors', hz: 210 }, { name: 'arms', hz: 446 }, { name: 'arms', hz: 564 }, { name: 'arms', hz: 530 }, { name: 'blades', hz: 145 }], 1000);
  CHECK(JSON.stringify(b.map(x => [x.name, x.from, x.to, x.folded, x.all.length])) === JSON.stringify([['motors', 140, 152, false, 3], ['blades', 145, 145, false, 1], ['motors', 210, 210, false, 1], ['arms', 436, 436, true, 1], ['arms', 446, 446, false, 1], ['arms', 470, 470, true, 1]]), 'marks close together are one bracket, folded ones by themselves');
  CHECK(G.brackets([], 1000).length === 0, 'nothing marked: no brackets');
}
console.log(bad ? bad + ' FAILED' : 'gyro spectrum: ok'); process.exit(bad ? 1 : 0);
