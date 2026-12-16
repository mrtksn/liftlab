'use strict';
// The floor stitched from the downward camera's pictures (js/floor-match.js): how far the drone has drifted, read off floors
// of many kinds; none made up where there is nothing to tell by (plain, tiles, planks); and the flight program on the bench,
// hovering for minutes with a camera that creeps, with and without it.
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
const { flightBench } = require('./flight_pi_bench.js');
for (const f of ['floor-match.js', 'space.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });
const { floorPlace, floorNew, floorStep, floorFix, spacePose, spaceAt } = vm.runInThisContext('({ floorPlace, floorNew, floorStep, floorFix, spacePose, spaceAt })');
let bad = 0; const CHECK = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) bad++; };
let seed = 5; const rnd = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296, gauss = () => Math.sqrt(-2 * Math.log(rnd() + 1e-12)) * Math.cos(6.2832 * rnd()), cm = x => (100 * x).toFixed(0) + ' cm';

// Floors: how bright at x, y
const H = (i, j, k) => { let h = (Math.imul(i, 374761393) + Math.imul(j, 668265263) + k * 974711) | 0; h = Math.imul(h ^ h >>> 13, 1274126177); return ((h ^ h >>> 16) >>> 0) / 4294967296; };
const grain = (x, y, k) => { const i = Math.floor(x), j = Math.floor(y), a = x - i, b = y - j, u = a * a * (3 - 2 * a), w = b * b * (3 - 2 * b); return (H(i, j, k) * (1 - u) + H(i + 1, j, k) * u) * (1 - w) + (H(i, j + 1, k) * (1 - u) + H(i + 1, j + 1, k) * u) * w - 0.5; };
const mod = (a, n) => ((a % n) + n) % n;
const carpet = (x, y) => 110 + 60 * grain(x / 0.05, y / 0.05, 1) + 50 * grain(x / 0.17, y / 0.17, 2);
const laminate = (x, y) => { const j = Math.floor(y / 0.19), b = mod(y, 0.19), a = mod(x + H(j, 3, 4) * 1.3, 1.3); return (b < 0.006 || a < 0.006 ? 70 : 120) + 34 * grain(x / 0.45, y / 0.025, 3 + j) + 22 * grain(x / 0.12, y / 0.03, 9 + j); };
const faint = (x, y) => 110 + 10 * grain(x / 0.04, y / 0.04, 1) + 14 * grain(x / 0.15, y / 0.15, 2);
const plain = () => 110, tiles = (x, y) => (mod(x, 0.3) < 0.012 || mod(y, 0.3) < 0.012 ? 60 : 130), planks = (x, y) => (mod(y, 0.12) < 0.008 ? 70 : 120);
// Its picture from T { x, y, h, yaw, up }: M the mount, bend a lens that isn't a pinhole, own a cable hanging in it, light
function shoot(tex, T, o = {}) {
  const w = 80, h = 60, rad = 0.02, M = o.M || [0, 1, -1, 0], grey = new Uint8Array(w * h), [ux, uy] = T.up, uz = Math.sqrt(1 - ux * ux - uy * uy), sP = -ux, cP = Math.sqrt(1 - ux * ux), sR = uy / cP, cR = uz / cP, c = Math.cos(T.yaw), s = Math.sin(T.yaw);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    let v = 0;   // (a pixel sees all it covers: nine spots of it)
    for (let q = 0; q < 9; q++) {
    let a = (x + (q % 3 + 0.5) / 3 - w / 2) * rad, b = (h / 2 - y - ((q / 3 | 0) + 0.5) / 3) * rad; const k = 1 + (o.bend || 0) * (a * a + b * b); a *= k; b *= k;
    const f = M[0] * a + M[1] * b, l = M[2] * a + M[3] * b, X = cP * f + sP * sR * l - sP * cR, Y = cR * l + sR, Z = -sP * f + cP * sR * l - cP * cR, t = -T.h / Z;
    v += tex(T.x + t * (c * X - s * Y), T.y + t * (s * X + c * Y)) / 9;
    }
    v *= o.light ? o.light(x / w, y / h) : 1; if (o.own && Math.abs(x - 56) < 2.5 + y * 0.05 && y > 27) v = 40;
    grey[y * w + x] = Math.max(0, Math.min(255, v + (o.noise ?? 3) * gauss()));
  }
  return { w, h, grey, rad: [rad, rad], M, pos: [0, 0, 0], level: 1 };
}

// Flown about for 80 s, what it thinks drifting off: every match against the truth
function fly(tex, o = {}) {
  const P = floorNew(), W = {}, errs = []; let x = 0, y = 0, was = null, dyaw = 0, off = 0, end = 0; const jump = o.jump || 0;   // (x, y: where it thinks it is, its steps laid off by the heading it thinks it has)
  for (let k = 0; k < (o.n || 240); k++) {
    const t = k / 3, T = { x: 0.9 * Math.sin(t / 9), y: 0.7 * Math.sin(t / 6.1), h: 1 + 0.15 * Math.sin(t / 5), yaw: 0.5 * Math.sin(t / 14), up: [0.08 * Math.sin(t * 1.3), 0.08 * Math.cos(t * 1.1)] };
    if (was) { const c = Math.cos(dyaw), s = Math.sin(dyaw), a = T.x - was.x, b = T.y - was.y; x += c * a + s * b + 0.004 * gauss() - (k === 100 ? jump : 0); y += c * b - s * a + 0.004 * gauss() - 0.001; } was = T; dyaw += o.turn ?? 0.0003;
    const A = { t, x, y, above: T.h + 0.01 * gauss(), floor: 0, yaw: T.yaw - dyaw, up: T.up.map(u => u + 0.006 * gauss()), turn: 0, speed: 0 };
    const r = floorStep(P, shoot(k > (o.from ?? 1e9) ? o.then : tex, T, { ...o, light: (u, v) => 1 - 0.4 * ((u - 0.5) ** 2 + (v - 0.5) ** 2) + 0.15 * Math.sin(t / 20) }), A); W[r.what] = (W[r.what] || 0) + 1;
    if (r.what === 'match') { const c = Math.cos(P.yaw), s = Math.sin(P.yaw), [a, b] = floorPlace(P, x, y), e = Math.hypot(a + c * r.err[0] - s * r.err[1] - T.x, b + s * r.err[0] + c * r.err[1] - T.y); errs.push(e / r.sure); W.worst = Math.max(W.worst || 0, e); if (o.fix !== false) { x += 0.4 * r.err[0]; y += 0.4 * r.err[1]; } }
    { const [a, b] = floorPlace(P, x, y); end = Math.hypot(a - T.x, b - T.y); off = Math.max(off, end); }
  }
  errs.sort((a, b) => a - b); return { ...W, match: W.match || 0, worst: W.worst || 0, sure: errs[Math.floor(errs.length * 0.68)] || 0, end, off };
}
for (const [name, tex, o] of [['carpet', carpet], ['laminate', laminate], ['laminate, the camera mounted another way round', laminate, { M: [0, -1, 1, 0] }], ['laminate, mirrored', laminate, { M: [0, 1, 1, 0] }], ['laminate, a cable in the picture and a lens that bends', laminate, { own: 1, bend: 0.08 }]]) {
  const r = fly(tex, o); CHECK(r.match > 165 && r.worst < 0.1 && r.end < 0.05 && r.sure < 2, `${name}: ${r.match} of 240 pictures matched, within ${cm(r.worst)} (it says ${r.sure.toFixed(1)} of its own doubt); drift left ${cm(r.end)}`);
}
{ const r = fly(faint); CHECK(r.worst < 0.12 && r.end < 0.1, `a faint floor: ${r.match} matched, within ${cm(r.worst)}`); }
{ const r = fly(laminate, { turn: 0.0077 }); CHECK(r.match > 165 && r.worst < 0.1 && r.end < 0.06, `its heading drifting 106° on the way: ${r.match} matched, within ${cm(r.worst)}`); }
{ const r = fly(carpet, { jump: 0.3 }); CHECK(r.match > 200 && r.end < 0.05, `drifted 30 cm at once: found again (${cm(r.end)} left)`); }
for (const [name, tex] of [['a plain floor', plain], ['tiles all alike', tiles], ['planks all alike', planks]]) { const r = fly(tex); CHECK(r.worst < 0.15, `${name}: ${r.match} matched, none wrong (worst ${cm(r.worst)})`); }
{ const r = fly(carpet, { from: 120, then: laminate }); CHECK(r.worst < 0.12 && r.match > 125 && r.end < 0.35, `the floor changed halfway: sewn anew, ${r.match} matched, within ${cm(r.worst)}`); }

// On the bench: the flight program, its camera's flow creeping, pictures and answers late as over Wi-Fi
function hover(tex, seconds, drift = 0) {
  const G = flightBench({ piLag: 0.03, limits: true, bench: { flow: { quality: 1, creep: [0.01, -0.006] } } }), D = G.B.drone, panel = G.C.panel, P = floorNew(), ring = [], pics = [], said = []; let n = 0, fixes = 0, worst = 0, p0 = null;
  G.run(0.5); G.set({ arm: 1, liftHeight: 1, stickSpeed: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(6); p0 = [...D.p]; D.cfg.gyroBias[2] += drift;
  G.each = () => {
    n++; if (p0) worst = Math.max(worst, Math.hypot(D.p[0] - p0[0], D.p[1] - p0[1]));
    if (n % 40 === 0) { const a = D.attitude(), q = G.show(), s = { time: D.t, gyro: D.w.map(x => x * 57.3), attitude: { roll: a.roll * 57.2958, pitch: a.pitch * 57.2958, yaw: q.yaw }, goals: rtGoals(panel, panel.show.map(k => [k, q[k]]), { show: panel.pi.show.map(k => q[k]), out: [] }) }, A = spacePose(s, Math.round(D.t * 1000)); if (A) ring.push(A); }
    if (tex && n % 333 === 0) { const a = D.attitude(); pics.push([D.t, shoot(tex, { x: D.p[0], y: D.p[1], h: D.p[2], yaw: a.yaw, up: [-Math.sin(a.pitch), Math.cos(a.pitch) * Math.sin(a.roll)] })]); }
    if (pics.length && D.t - pics[0][0] > 0.25) { const [t, p] = pics.shift(), A = spaceAt(ring, Math.round(t * 1000)); if (A) { const f = floorFix(P, floorStep(P, p, A), A.t); if (f) said.push([D.t + 0.1, f]); } }
    if (said.length && D.t > said[0][0]) { const f = said.shift()[1]; fixes++; G.B.space({ fix: [f.x, f.y, 0, f.sure] }); }
  };
  G.run(seconds); return { worst, end: Math.hypot(D.p[0] - p0[0], D.p[1] - p0[1]), fixes, phase: G.phase(), turned: D.attitude().yaw * 57.3 };
}
const blind = hover(null, 45), seen = hover(laminate, 45), bare = hover(plain, 45);
CHECK(blind.end > 0.4 && seen.fixes > 20 && seen.worst < 0.12 && seen.phase === 5, `hovering 45 s with a camera that creeps: ${cm(blind.end)} off by the end; with the floor matched within ${cm(seen.worst)} all along (${seen.fixes} fixes)`);
CHECK(Math.abs(bare.end - blind.end) < 0.15, `over a plain floor as without: ${cm(bare.end)}`);
// (the heading drifting as the real drone's did with the compass beside its power cable: 34° in 26 s)
{ const r = hover(laminate, 45, -0.023); CHECK(Math.abs(r.turned) > 45 && r.worst < 0.15 && r.fixes > 20 && r.phase === 5, `its heading drifting ${Math.abs(r.turned).toFixed(0)}° meanwhile: within ${cm(r.worst)} of its spot (${r.fixes} fixes)`); }
console.log(bad ? `${bad} FAILED` : 'all passed'); process.exit(bad ? 1 : 0);
