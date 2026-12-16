'use strict';
// Where the drone is on the floor, from the pictures of its downward camera: each is laid flat on the floor where the drone
// thinks it is, matched against what was stitched there before, and added to it. What is sewn in first stays as it is, so a
// match says how far the drone has drifted since it first saw that place. Made on the ground computer (js/space.js feeds it
// and sends the result back, `space fix`); the drone flies on without it. Pure: no page, no clock. tools/test_floor_match.js.
//
// The stitched floor: squares of FLOOR.cell in tiles of 64 by 64, in the drone's frame (space.js): v the picture with its slow
// shades taken out and its contrast evened (what is matched: light and shadow change), g its grey (what is shown), n how
// often it was seen.
const FLOOR = {
  cell: 0.02, tile: 64, keep: 10,    // [m], squares a side, sightings after which a square stays as it is
  view: 0.62,                        // how far off the camera's middle it looks (tangent): past it the lens bends
  shade: 0.16,                       // [m] shades wider than this are light, not floor
  lean: 0.42, turn: 1.2, fast: 2,    // most lean (sine), turning [rad/s] and speed [m/s] for a picture worth using
  low: 0.35, high: 2.6,              // [m] above the floor
  slack: [0.1, 0.8], grow: 0.04,     // [m] how far off it looks: at least, at most; [m/s] growing while nothing matches
  swing: 6,                          // [deg] each way
  like: 0.45, apart: 0.12, edge: 0.03,   // the least likeness (−1 to 1), how much better than anywhere else, and than 6 cm beside it
  other: 0.55,                       // nowhere more alike than this: another floor than the one it has
  cover: 0.4,                        // the part of the picture that must lie on known floor
  level: 0.015,                      // [rad] how far off its lean may be at the moment of a picture: that much of its height aside
  calm: [0.1, 0.35],                 // it starts only from a picture this level and this still (sine, rad/s)
  young: 6, soon: 2,               // a floor fewer pictures than this have matched is given up after so long [s]: it began on a bad one
  lost: 12,                          // [s] seen before and nothing alike: the floor itself has changed, sewn anew
};
const floorNew = () => ({ T: new Map(), yaw: 0, off: [0, 0], slack: FLOOR.slack[0], t: null, at: null, miss: 0, jump: null, own: null, errs: [], hold: -1e9, sentT: -1e9, good: 0 });

// The drone's heading drifts too, and turns its map with it, under the drone. How that lies on the stitched floor: turned by
// yaw [rad], moved by off. From the drone's map to the floor, and a step on the floor in the drone's axes
const floorPlace = (P, x, y) => { const c = Math.cos(P.yaw), s = Math.sin(P.yaw); return [c * x - s * y + P.off[0], s * x + c * y + P.off[1]]; };
const floorBack = (P, v) => { const c = Math.cos(P.yaw), s = Math.sin(P.yaw); return [c * v[0] + s * v[1], c * v[1] - s * v[0]]; };
function floorTurn(P, by, x, y) { const [a, b] = floorPlace(P, x, y); P.yaw += by; const [c, d] = floorPlace(P, x, y); P.off[0] += a - c; P.off[1] += b - d; }

// A picture's lens: for each pixel the direction it looks in, on the drone (forward and left for one down), those outside
// FLOOR.view left out
function floorLens(p) {
  const key = [p.w, p.h, ...p.rad, ...p.M].join(); if (floorLens.key === key) return floorLens.L;
  const at = [], f = [], l = [];
  for (let y = 0; y < p.h; y++) for (let x = 0; x < p.w; x++) {
    const a = (x + 0.5 - p.w / 2) * p.rad[0], b = (p.h / 2 - y - 0.5) * p.rad[1]; if (x < 2 || y < 2 || x > p.w - 3 || y > p.h - 3 || Math.hypot(a, b) > FLOOR.view) continue;
    at.push(y * p.w + x); f.push(p.M[0] * a + p.M[1] * b); l.push(p.M[2] * a + p.M[3] * b);
  }
  floorLens.key = key; return floorLens.L = { at: Int32Array.from(at), f: Float32Array.from(f), l: Float32Array.from(l) };
}
// The picture with its slow shades out and its contrast even: what a floor looks like whatever the light. Returns [v, how much
// there is to see]. small, wide: half widths [px]; own: pixels that count for nothing
function floorEven(p, small, wide, own) {
  const { w, h, grey } = p, W = w + 1, A = new Float64Array(W * (h + 1)), B = new Float64Array(W * (h + 1)), C = new Float64Array(W * (h + 1)), v = new Float32Array(w * h);
  for (let y = 0; y < h; y++) for (let x = 0, a = 0, b = 0, c = 0; x < w; x++) { const g = grey[y * w + x]; if (!own || !own[y * w + x]) { a += g; b += g * g; c++; } C[(y + 1) * W + x + 1] = C[y * W + x + 1] + c; A[(y + 1) * W + x + 1] = A[y * W + x + 1] + a; B[(y + 1) * W + x + 1] = B[y * W + x + 1] + b; }
  const noise = 2.5 * Math.max(1, p.level || 1) ** 0.5; let much = 0;
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const box = r => { const x0 = Math.max(0, x - r), x1 = Math.min(w, x + r + 1), y0 = Math.max(0, y - r), y1 = Math.min(h, y + r + 1), sum = S => S[y1 * W + x1] - S[y0 * W + x1] - S[y1 * W + x0] + S[y0 * W + x0], n = sum(C) || 1; return [sum(A) / n, sum(B) / n]; };
    if (own && own[y * w + x]) continue;
    const [m, sq] = box(wide), sd = Math.sqrt(Math.max(0, sq - m * m)), d = (small ? box(small)[0] : grey[y * w + x]) - m;
    v[y * w + x] = Math.max(-2.5, Math.min(2.5, d / (sd + noise))); much += sd;
  }
  return [v, much / (w * h) / noise];
}
const floorTile = (P, i, j, make) => {
  const N = FLOOR.tile, a = Math.floor(i / N), b = Math.floor(j / N), key = a + ',' + b; let T = P.T.get(key);
  if (!T && make) P.T.set(key, T = { a, b, v: new Float32Array(N * N), g: new Float32Array(N * N), n: new Uint8Array(N * N), dirty: true });
  return T;
};
// The stitched floor around a place as one grid, squares of `by` cells: its values, NaN where it hasn't seen
function floorWindow(P, x, y, half, by) {
  const c = FLOOR.cell * by, n = 2 * Math.ceil(half / c) + 1, i0 = Math.round(x / c) - (n >> 1), j0 = Math.round(y / c) - (n >> 1), V = new Float32Array(n * n), K = new Float32Array(n * n), N = FLOOR.tile;
  const a0 = Math.floor(i0 * by / N), a1 = Math.floor(((i0 + n) * by - 1) / N), b0 = Math.floor(j0 * by / N), b1 = Math.floor(((j0 + n) * by - 1) / N);
  for (let b = b0; b <= b1; b++) for (let a = a0; a <= a1; a++) {
    const T = P.T.get(a + ',' + b); if (!T) continue;
    for (let q = 0; q < N; q++) { const j = Math.floor((b * N + q) / by) - j0; if (j < 0 || j >= n) continue;
      for (let r = 0; r < N; r++) { const i = Math.floor((a * N + r) / by) - i0; if (i < 0 || i >= n || !T.n[q * N + r]) continue; V[j * n + i] += T.v[q * N + r]; K[j * n + i]++; } }
  }
  for (let k = 0; k < V.length; k++) V[k] = K[k] * 2 >= by * by ? V[k] / K[k] : NaN;
  return { V, n, i0, j0, c };
}
// How alike the picture's points (px, py from the window's frame, values v) and the window are, shifted by whole squares
function floorLike(G, I, v, step, di, dj, least) {
  const { V, n } = G; let k = 0, a = 0, b = 0, aa = 0, bb = 0, ab = 0; const o = dj * n + di;
  for (let q = 0; q < v.length; q += step) { const at = I[q]; if (at < 0) continue; const m = V[at + o]; if (m !== m || m === undefined) continue; const x = v[q]; k++; a += x; b += m; aa += x * x; bb += m * m; ab += x * m; }
  if (k < least) return -1;
  const va = aa - a * a / k, vb = bb - b * b / k; return va > 1e-6 && vb > 1e-6 ? (ab - a * b / k) / Math.sqrt(va * vb) : -1;
}

// A picture: { w, h, grey, rad: [across, up] a pixel, M: the mount (picture right, up → forward, left), pos, level }, taken where
// the drone says it was: A { t [s], x, y, above, floor, yaw [rad, + left], up: [x, y] (the sine of its lean), turn [rad/s], speed, spot: [x, y] it
// holds, if any: that stays where it is on the floor as its heading drifts }.
// Returns { what: 'new' floor, 'match', 'plain' (nothing to see), 'unsure', 'moving', 'high'; and for a match err: [x, y] how far the
// drone is from where it says (its map's axes), sure [m], like, yaw }
function floorStep(P, p, A) {
  const dt = P.t == null ? 0 : Math.max(0, Math.min(5, A.t - P.t)); P.t = A.t;
  const gone = P.at ? Math.hypot(A.x - P.at[0], A.y - P.at[1]) : 0; P.at = [A.x, A.y];
  P.slack = Math.min(FLOOR.slack[1], P.slack + FLOOR.grow * dt + 0.06 * Math.min(1, gone));
  const ux = A.up[0], uy = A.up[1], uz = Math.sqrt(Math.max(0, 1 - ux * ux - uy * uy)), high = A.above - A.floor;
  if (Math.hypot(ux, uy) > FLOOR.lean || (A.turn || 0) > FLOOR.turn || (A.speed || 0) > FLOOR.fast) return { what: 'moving' };
  if (!(high > FLOOR.low && high < FLOOR.high)) return { what: 'high' };
  if (!P.T.size && (Math.hypot(ux, uy) > FLOOR.calm[0] || (A.turn || 0) > FLOOR.calm[1])) return { what: 'moving' };
  // laid flat: where each pixel meets the floor, from right under the drone, ahead and left as it faces
  const L = floorLens(p), N = L.at.length, X = new Float32Array(N), Y = new Float32Array(N), pos = p.pos || [0, 0, 0];
  const sP = -ux, cP = Math.sqrt(1 - ux * ux), sR = uy / cP, cR = uz / cP;
  const R = [cP, sP * sR, sP * cR, 0, cR, -sR, -sP, cP * sR, cP * cR], ox = R[0] * pos[0] + R[1] * pos[1] + R[2] * pos[2], oy = R[3] * pos[0] + R[4] * pos[1] + R[5] * pos[2], oz = R[6] * pos[0] + R[7] * pos[1] + R[8] * pos[2];
  for (let k = 0; k < N; k++) {
    const f = L.f[k], l = L.l[k], z = -(R[6] * f + R[7] * l - R[8]), s = z > 0.3 ? (high + oz) / z : NaN;
    X[k] = ox + s * (R[0] * f + R[1] * l - R[2]); Y[k] = oy + s * (R[3] * f + R[4] * l - R[5]);
  }
  const px = Math.abs(p.rad[1]) * high, own = floorOwn(P, p, A), [E, much] = floorEven(p, Math.min(4, Math.round(0.3 * FLOOR.cell / px)), Math.max(3, Math.min(24, Math.round(FLOOR.shade / px))), own), v = new Float32Array(N);
  for (let k = 0; k < N; k++) { v[k] = E[L.at[k]]; if (own && own[L.at[k]]) X[k] = NaN; }

  const yaw0 = A.yaw + P.yaw, [x, y] = floorPlace(P, A.x, A.y), seen = floorSeen(P, X, Y, x, y, yaw0); let out;
  if (P.T.size && P.good < FLOOR.young && P.miss > FLOOR.soon) { P.T.clear(); P.good = P.miss = 0; P.slack = FLOOR.slack[0]; P.jump = null; return { what: 'unsure', like: P.why }; }
  if (seen < FLOOR.cover) { out = { what: 'new', cover: seen }; floorSew(P, p, L, v, X, Y, x, y, yaw0, false); P.miss = 0; }
  else if (much < 0.8) { out = { what: 'plain', much }; floorSew(P, p, L, v, X, Y, x, y, yaw0, false); }
  else {
    const m = floorFind(P, X, Y, v, x, y, yaw0);
    const near = m && (Math.hypot(...m.err) < 0.15 || (P.jump && A.t - P.jump.t < 3 && Math.hypot(m.err[0] - P.jump.err[0], m.err[1] - P.jump.err[1]) < 0.08));
    if (m && !near) P.jump = { err: m.err, t: A.t };   // (far off: believed once the next picture says the same)
    if (m && near) {
      P.jump = null; P.miss = 0; P.good++; P.slack = Math.max(FLOOR.slack[0], Math.min(P.slack, Math.hypot(...m.err) + 3 * m.sure));
      floorSew(P, p, L, v, X, Y, x + m.err[0], y + m.err[1], yaw0 + m.yaw, true);
      m.err = floorBack(P, m.err); floorTurn(P, 0.5 * m.yaw, ...(A.spot || [A.x, A.y])); m.sure = Math.hypot(m.sure, FLOOR.level * high); out = { what: 'match', ...m };
    } else {
      if (P.best < FLOOR.other) P.miss += dt;   // (alike in several places is no other floor)
      out = { what: 'unsure', like: m ? m.like : P.why };
      if (P.miss > FLOOR.lost) { floorSew(P, p, L, v, X, Y, x, y, yaw0, true, true); P.miss = 0; P.slack = FLOOR.slack[0]; out.what = 'new'; }
    }
  }
  return out;
}
// How much of the picture lies on floor seen before
function floorSeen(P, X, Y, x, y, yaw) {
  const c = Math.cos(yaw), s = Math.sin(yaw), N = FLOOR.tile; let k = 0, all = 0;
  for (let q = 0; q < X.length; q += 7) { if (X[q] !== X[q]) continue; all++; const i = Math.floor((x + c * X[q] - s * Y[q]) / FLOOR.cell), j = Math.floor((y + s * X[q] + c * Y[q]) / FLOOR.cell), T = floorTile(P, i, j); if (T && T.n[(j - T.b * N) * N + i - T.a * N]) k++; }
  return all ? k / all : 0;
}
// Where the picture fits best, near where the drone says it is: coarse (4 cm, every turn), then fine. Null when nothing is
// alike enough, or something else is as alike (tiles, planks: P.why says)
function floorFind(P, X, Y, v, x, y, yaw) {
  let far = 0; for (let q = 0; q < X.length; q += 5) if (X[q] === X[q]) far = Math.max(far, Math.abs(X[q]), Math.abs(Y[q]));
  far *= 1.3; const D = Math.PI / 180, lay = (G, th, step) => {   // the points' squares in the window, the drone at x, y, turned by th
    const c = Math.cos(yaw + th), s = Math.sin(yaw + th), I = new Int32Array(X.length).fill(-1);
    for (let q = 0; q < X.length; q += step) { if (X[q] !== X[q]) continue; const i = Math.floor((x + c * X[q] - s * Y[q]) / G.c) - G.i0, j = Math.floor((y + s * X[q] + c * Y[q]) / G.c) - G.j0; I[q] = j * G.n + i; } return I; };
  const valid = X.reduce((k, a) => k + (a === a), 0), few = Math.max(1, Math.floor(valid / 900)) | 1, least = FLOOR.cover * 0.8 * valid / few;
  const G = floorWindow(P, x, y, far + P.slack + 0.12, 2), r = Math.ceil((P.slack + 0.08) / G.c), all = []; let best = { s: -1 };
  for (let a = -FLOOR.swing; a <= FLOOR.swing; a += 2) { const I = lay(G, a * D, few); for (let j = -r; j <= r; j++) for (let i = -r; i <= r; i++) { const s = floorLike(G, I, v, few, i, j, least); all.push(s, i, j, a); if (s > best.s) best = { s, i, j, a }; } }
  P.why = P.best = best.s; if (best.s < FLOOR.like * 0.6) return null;
  // the likeliest few places, each looked at finely: the coarse squares blur a fine grain
  const near = 0.13, places = [], order = []; for (let k = 0; k < all.length; k += 4) if (all[k] > best.s - 0.3) order.push(k); order.sort((a, b) => all[b] - all[a]);
  for (const k of order) { if (places.length === 6) break; if (places.every(p => Math.hypot(p.i - all[k + 1], p.j - all[k + 2]) * G.c > near)) places.push({ i: all[k + 1], j: all[k + 2], a: all[k + 3] }); }
  const F = floorWindow(P, x, y, far + P.slack + 0.24, 1), step = Math.max(1, Math.floor(valid / 2500)), need = FLOOR.cover * 0.8 * valid / step; let top = { s: -1 }, other = -1;
  const I = new Map(), like = (i, j, a) => { let L = I.get(a); if (!L) I.set(a, L = lay(F, a * D, step)); return floorLike(F, L, v, step, i, j, need); };
  for (const p of places) {
    let t = { s: -1 }; for (let a = p.a - 2; a <= p.a + 2; a += 1) for (let j = -2; j <= 2; j++) for (let i = -2; i <= 2; i++) { const s = like(2 * p.i + i, 2 * p.j + j, a); if (s > t.s) t = { s, i: 2 * p.i + i, j: 2 * p.j + j, a }; }
    if (t.s > top.s) { other = Math.max(other, top.s); top = t; } else other = Math.max(other, t.s);
  }
  P.best = Math.max(P.best, top.s); if (top.s - other < FLOOR.apart) { P.why = 0; return null; }
  if (top.s < FLOOR.like) { P.why = top.s; return null; }
  const peak = (a, b, c) => { const d = a - 2 * b + c; return d < -1e-6 ? Math.max(-0.5, Math.min(0.5, 0.5 * (a - c) / d)) : 0; };
  const di = peak(like(top.i - 1, top.j, top.a), top.s, like(top.i + 1, top.j, top.a)), dj = peak(like(top.i, top.j - 1, top.a), top.s, like(top.i, top.j + 1, top.a)), da = peak(like(top.i, top.j, top.a - 1), top.s, like(top.i, top.j, top.a + 1));
  // (along planks or a cable's shadow it slides: as alike 6 cm on one way)
  let edge = 2; for (const [i, j] of [[3, 0], [2, 2], [0, 3], [-2, 2], [-3, 0], [-2, -2], [0, -3], [2, -2]]) edge = Math.min(edge, top.s - like(top.i + i, top.j + j, top.a));
  if (edge < FLOOR.edge) { P.why = 0; return null; }
  return { err: [(top.i + di) * FLOOR.cell, (top.j + dj) * FLOOR.cell], yaw: (top.a + da) * D, like: top.s, edge, apart: top.s - other, sure: Math.max(0.015, Math.min(0.1, 0.012 * (1.2 - top.s) / edge)) };
}
// Sew the picture in, the drone at x, y facing yaw. over: also where the floor is known already (a square seen FLOOR.keep times
// stays as it is); anew: what is there is wrong, and goes
function floorSew(P, p, L, v, X, Y, x, y, yaw, over, anew) {
  const c = Math.cos(yaw), s = Math.sin(yaw), N = FLOOR.tile, S = new Map();
  for (let q = 0; q < X.length; q++) {
    if (X[q] !== X[q]) continue; const i = Math.floor((x + c * X[q] - s * Y[q]) / FLOOR.cell), j = Math.floor((y + s * X[q] + c * Y[q]) / FLOOR.cell), k = (i + 50000) * 100000 + j + 50000, e = S.get(k);
    if (e) { e.v += v[q]; e.g += p.grey[L.at[q]]; e.n++; } else S.set(k, { i, j, v: v[q], g: p.grey[L.at[q]], n: 1 });
  }
  for (const e of S.values()) {
    const T = floorTile(P, e.i, e.j, true), k = (e.j - T.b * N) * N + e.i - T.a * N, n = anew ? 0 : T.n[k]; if (n && (!over || n >= FLOOR.keep)) continue;
    T.n[k] = n + 1; T.v[k] += ((e.v / e.n) - T.v[k]) / (n + 1); T.g[k] += ((e.g / e.n) - T.g[k]) / (n + 1); T.dirty = true;
  }
}
// What is in the picture wherever it flies is the drone's own (a leg, the cable it hangs on): left out. Null until it has been
// about enough to tell; else 1 for each pixel that is. Once it knows more of it, the floor is sewn afresh, without
function floorOwn(P, p, A) {
  const n = p.w * p.h, key = [p.w, p.h, ...p.M].join(); let O = P.own; if (!O || O.key !== key) O = P.own = { key, n: 0, a: new Float32Array(n), b: new Float32Array(n), mask: null, size: 0, at: null };
  if (O.at && Math.hypot(A.x - O.at[0], A.y - O.at[1]) < 0.2 && Math.abs(A.yaw - O.at[2]) < 0.4) return O.mask;
  O.at = [A.x, A.y, A.yaw]; O.n++; const f = 1 / Math.min(O.n, 30), v = floorEven(p, 1, 14)[0]; for (let k = 0; k < n; k++) { O.a[k] += f * (v[k] - O.a[k]); O.b[k] += f * (v[k] * v[k] - O.b[k]); }
  if (O.n < 8) return O.mask;
  const is = new Uint8Array(n), mask = new Uint8Array(n); let size = 0; for (let k = 0; k < n; k++) is[k] = O.a[k] * O.a[k] > 0.55 * O.b[k] + 0.05 ? 1 : 0;
  for (let y = 1; y < p.h - 1; y++) for (let x = 1; x < p.w - 1; x++) { let k = 0; for (let j = -1; j <= 1; j++) for (let i = -1; i <= 1; i++) k += is[(y + j) * p.w + x + i]; if (k > 2) { mask[y * p.w + x] = 1; size++; } }
  if (size > 0.5 * n) return O.mask;   // (it can't be: it hasn't moved as it says)
  if (size > O.size + 0.01 * n) { P.T.clear(); P.good = 0; O.size = size; } O.mask = size ? mask : null; return O.mask;
}

// What to send the drone, from the matches since the last time: { x, y, sure } once two of them agree, at most every 0.7 s; then
// nothing is made of the pictures taken before it can have heard (a fix must not count twice). Null: nothing yet.
function floorFix(P, r, t) {
  if (r.what !== 'match' || t < P.hold) return null;
  P.errs = P.errs.filter(e => t - e.t < 2); P.errs.push({ t, err: r.err, sure: r.sure });
  const E = P.errs; if (E.length < 2 || t - P.sentT < 0.7) return null;
  const x = E.reduce((a, e) => a + e.err[0], 0) / E.length, y = E.reduce((a, e) => a + e.err[1], 0) / E.length;
  if (E.some(e => Math.hypot(e.err[0] - x, e.err[1] - y) > 0.06)) { E.shift(); return null; }
  P.sentT = t; P.hold = t + 0.4; P.errs = []; return { x, y, sure: Math.max(0.015, Math.max(...E.map(e => e.sure))) };
}
if (typeof module !== 'undefined') module.exports = { FLOOR, floorPlace, floorNew, floorStep, floorFix };
