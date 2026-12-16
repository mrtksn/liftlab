'use strict';
// The space around the drone, on the ground side (docs/flight-program.md, "The space around it"). The drone's own map
// (the flight program's space()) is small and light: 16 by 16 squares that move along with it, and forget. This keeps
// the whole floor of a flight, finer, from what its telemetry says (rtGoals' map), and sends back what the drone has
// forgotten as it comes near it again: `space floor X Y Z …` (runner/pi/space_in.h). What it sends is advice; without
// this page the drone flies on its own map.
// One frame, the drone's: 0, 0, 0 where it lifted off; x ahead and y left as it faced when it armed; z up [m].
const SPACE = { cell: 0.1, least: 3, every: 0.5, most: 10, reach: 1.6, even: 0.12 };
const spaceNew = () => ({ cells: new Map(), up: false, n: 0, at: null, baro0: null, baro: null, baroT: null, way: [], pi: new Map(), sendT: -1e9 });
// The drone's map as the page knows it: its squares' width, how many, how long it remembers (the program's constants)
const spacePi = C => ({ cell: +C?.mapCell || 0.25, n: 16, keep: +C?.mapKeep || 120 });
const spaceKey = (x, y, cell) => [Math.floor(x / cell), Math.floor(y / cell)];
const spaceSlot = (i, j, n) => (i - n * Math.floor(i / n)) + n * (j - n * Math.floor(j / n));

// A telemetry sample into it. Returns the space.
function spaceStep(P, s, pi = spacePi()) {
  const m = s?.goals?.map; if (!m) return P;
  const t = s.time, D = Math.PI / 180, a = s.attitude || {}, roll = (a.roll || 0) * D, pitch = (a.pitch || 0) * D, yaw = (m.yaw ?? a.yaw ?? 0) * D, c = Math.cos(yaw), q = Math.sin(yaw);
  const up = m.x !== 0 || m.y !== 0 || m.above !== 0;
  if (up && !P.up) { P.cells.clear(); P.pi.clear(); P.way.length = 0; }   // (lifted off: another start, another map. Landed, the last one stays to look at)
  P.up = up;
  // the barometer from where it stood, its noise (decimetres) calmed
  if (Number.isFinite(s.baro)) {
    const dt = P.baroT == null ? 0 : Math.max(0, Math.min(1, t - P.baroT)), b = P.baroT == null ? s.baro : P.baro; P.baroT = t;
    P.baro = b + (s.baro - b) * Math.min(1, dt / 1.5);
    if (!up) P.baro0 = P.baro0 == null ? s.baro : P.baro0 + (s.baro - P.baro0) * Math.min(1, dt / 5);
  }
  P.at = { x: m.x, y: m.y, z: m.above, yaw, floor: m.floor, near: m.near, seen: m.seen > 0, t };
  if (!up) return P;
  const w = P.way; if (!w.length || Math.hypot(w[w.length - 1][0] - m.x, w[w.length - 1][1] - m.y) > 0.05) { w.push([m.x, m.y]); if (w.length > 2000) w.splice(0, 500); }
  if (!(m.seen > 0)) return P;
  // where the beam met the floor, and how high that is. What the drone itself doubts is left out: it says when it is another floor
  const range = s.goals.range > 0 ? s.goals.range : 0, upX = -Math.sin(pitch), upY = Math.sin(roll), upZ = Math.sqrt(Math.max(0, 1 - upX * upX - upY * upY));
  const z = range ? m.above - range * upZ : m.floor; if (Math.abs(z - m.floor) > SPACE.even) return P;
  const bx = range * upX, by = range * upY, x = m.x + c * bx - q * by, y = m.y + q * bx + c * by, [i, j] = spaceKey(x, y, SPACE.cell), k = i + ',' + j, o = P.cells.get(k);
  if (!o || Math.abs(o.z - z) > SPACE.even) P.cells.set(k, { i, j, z, n: 1, t }); else { o.n = Math.min(50, o.n + 1); o.z += (z - o.z) / o.n; o.t = t; }
  P.n++;
  { const [pi0, pj0] = spaceKey(x, y, pi.cell); P.pi.set(spaceSlot(pi0, pj0, pi.n), { id: pi0 + ',' + pj0, t }); }
  return P;
}
// What the drone has forgotten (or overwritten) near it, as the command's lines: [] when there is nothing to say. Each of
// its squares gets the highest of the finer ones in it that were read often enough.
function spaceBack(P, t, pi = spacePi()) {
  if (!P.up || !P.at || t - P.at.t > 1) return [];
  const S = new Map();
  for (const o of P.cells.values()) {
    if (o.n < SPACE.least) continue;
    const x = (o.i + 0.5) * SPACE.cell, y = (o.j + 0.5) * SPACE.cell; if (Math.max(Math.abs(x - P.at.x), Math.abs(y - P.at.y)) > SPACE.reach) continue;
    const [i, j] = spaceKey(x, y, pi.cell), id = i + ',' + j, was = P.pi.get(spaceSlot(i, j, pi.n)); if (was && was.id === id && t - was.t < pi.keep) continue;
    const e = S.get(id); if (!e) S.set(id, { i, j, z: o.z }); else e.z = Math.max(e.z, o.z);
  }
  const near = [...S.values()].map(e => ({ ...e, x: (e.i + 0.5) * pi.cell, y: (e.j + 0.5) * pi.cell })).sort((a, b) => Math.hypot(a.x - P.at.x, a.y - P.at.y) - Math.hypot(b.x - P.at.x, b.y - P.at.y)).slice(0, SPACE.most);
  for (const e of near) P.pi.set(spaceSlot(e.i, e.j, pi.n), { id: e.i + ',' + e.j, t });
  return near.length ? ['space floor ' + near.map(e => `${+e.x.toFixed(3)} ${+e.y.toFixed(3)} ${e.z.toFixed(2)}`).join(' ')] : [];
}
// The floor along a line through the drone, forward (its nose's way): [[forward m, height or null] …] each step m
function spaceCut(P, half, step = SPACE.cell) {
  const A = P.at, out = []; if (!A) return out;
  const c = Math.cos(A.yaw), s = Math.sin(A.yaw);
  for (let f = -half; f <= half + 1e-9; f += step) {
    let best = null;
    for (const l of [0, 0.1, -0.1, 0.2, -0.2]) { const [i, j] = spaceKey(A.x + c * f - s * l, A.y + s * f + c * l, SPACE.cell), o = P.cells.get(i + ',' + j); if (o) { best = o.z; break; } }
    out.push([f, best]);
  }
  return out;
}
// Its height for the gauges and the card: above the floor, as the drone has it; a program that doesn't say: the
// rangefinder, or the barometer (whose zero is anywhere).
function heightNow(s) {
  const g = s?.goals; if (g?.height !== undefined) return g.height;
  return s?.baro ?? s?.height;
}

/* ── the page's: the drone connected, or the simulated one ── */
const SPACE_NOW = { P: spaceNew(), asked: 0, deaf: false };   // deaf: the Pi's software is older than `space`
function spaceSay(line) {
  if (typeof droneOn === 'function' && droneOn()) { if (!SPACE_NOW.deaf && dlCommand(line)) SPACE_NOW.asked++; return; }
  const pi = brt?.rt?.pi; if (pi) { const v = line.split(' ').slice(2).map(Number); for (let i = 0; i + 2 < v.length; i += 3) (pi.tiles ||= []).push(v.slice(i, i + 3)); }
}
// Its answers, kept from the card's list: true when it was one
function spaceHears(reply) {
  if (/^space: \d+ pieces of floor taken/.test(reply)) return true;
  if (!SPACE_NOW.asked || !reply.startsWith('? status')) return false;
  SPACE_NOW.asked = 0; SPACE_NOW.deaf = true; return true;
}
if (typeof TELEMETRY !== 'undefined') TELEMETRY.listeners.add(s => {
  if (!s) { SPACE_NOW.P = spaceNew(); SPACE_NOW.asked = 0; SPACE_NOW.deaf = false; return; }
  const C = rtNow()?.C, pi = spacePi(C?.constants), P = spaceStep(SPACE_NOW.P, s, pi);
  if (TELEMETRY.source.log || s.time - P.sendT < SPACE.every) return;   // (a log replayed: nobody to tell)
  P.sendT = s.time; for (const l of spaceBack(P, s.time, pi)) spaceSay(l);
});
if (typeof module !== 'undefined') module.exports = { SPACE, spaceNew, spaceStep, spaceBack, spaceCut, spacePi, heightNow };
