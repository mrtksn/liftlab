'use strict';
// How the frame gives and rings, while that is switched on (sim-extras.js; docs/simulation-physics.md, "Vibration").
// The drone flies as stiff bodies on hinges (multibody.js). This adds how its arms, its rods and the pads under its sensors
// bend as its motors shake them, and so what a sensor feels: beams (Timoshenko's, with the stiffness and the damping of what
// they're made of: materials.js) and springs between the masses of its parts, every joint standing where it is at rest,
// nothing holding the drone. Of all the ways that rings (its modes) it keeps those a motor can excite and a sensor feels,
// and steps each exactly, STRUCTURE_SUBS times a physics step: fast enough for what a sensor's chip filters, and for what
// one that samples slower folds down.
//
// What a motor shakes with is code in its type:
//   function vibration(p, params) { … return { lines: [{ turns, across, along, twist, at }, …], noise: { across, along, twist, at } }; }
// and what a sensor's chip makes of what it feels, before it samples:
//   function filter(st, p, params, dt) { … return { gyro, acc }; }
// Nothing here pushes back on the flight: what bends stays small beside the drone.
const STRUCTURE = LL_DEFAULTS.settings.structure;   // the arms and rods a design doesn't describe, and what screws and joints damp
const STRUCTURE_SUBS = 4, STRUCTURE_HZ = 3000, STRUCTURE_MODES = 24;
const STRUCTURE_LEAST = 0.008;   // a beam shorter than this is as good as stiff [m]
const STRUCTURE_FLOAT = 3;       // the drone's own motion under its shaking, over this [Hz]: slower is the flight's

/* ── what bends ── */
// A frame that is one flat plate: its arms are cut from it
const framePlate = () => { const d = frameDims(); return !frameWing() && d[2] * 10 < Math.min(d[0], d[1]); };
// The arms as they are made: { shape, d, wall, w, h, from: where they start to bend, from the frame's middle [m] (none: at its
// edge), material }: what the design says, else cut from its plate, else LiftLab's usual ones (defaults/settings.json)
function armsSpec(own = cfg.frame.arms || {}) {
  const D = STRUCTURE.arms, h = frameDims()[2], plate = framePlate() ? { shape: 'bar', w: +(3 * h).toPrecision(4), h } : {}, { auto, fill, ...as } = cfg.frame.material || {};   // (how full the hub is, is the hub's)
  return { ...D, ...plate, ...own, material: own.material || (as.type ? as : plate.shape ? { type: 'carbon-plate' } : D.material) };
}
// The design's arms changed by v: only what is set is kept (null: as usual)
function armsSet(v) {
  const a = { ...cfg.frame.arms, ...v }, other = (a.shape || armsSpec({}).shape) === 'tube' ? ['w', 'h'] : ['d', 'wall'];
  for (const k of Object.keys(a)) if (a[k] == null || other.includes(k)) delete a[k];
  cfg.frame.arms = Object.keys(a).length ? a : undefined;
}
const sectionPlain = ({ shape, d, wall, w, h }) => (shape === 'tube' ? { shape, d, wall } : { shape, w, h });   // (a section by itself)
function rodSet(c, v) { c.section = sectionPlain({ ...rodSection(c), ...v }); }
const rodSection = c => ({ ...STRUCTURE.rods, ...c.section, material: c.material || STRUCTURE.rods.material });
// What a beam is made of there; a material that isn't installed: LiftLab's usual one
const beamMaterial = (x, hz) => materialAt(x, hz) || materialAt(STRUCTURE.arms, hz);
// An arm goes out to each motor, joint or rod that sits on the frame itself, past its edge: [{ c, a: where it starts to bend, b }]
function frameArms(comps = liveComps(), spec = armsSpec()) {
  const half = frameDims().map(v => v / 2), RT = m3T(frameRot()), flat = framePlate(), out = [];
  for (const c of comps) {
    if (!['motor', 'joint', 'link'].includes(c.type) || parentOf(c)) continue;
    const o = partMountOrigin(c), u = sub(c.pos, o), L = nrm(u); if (L < STRUCTURE_LEAST) continue;
    const ob = m3v(RT, o), ub = m3v(RT, u);   // in the frame's box: where the way out leaves it
    let t = ob.some((v, k) => Math.abs(v) > half[k] + 1e-6) ? 0 : Math.min(...ub.map((v, k) => Math.abs(v) < 1e-9 ? Infinity : (Math.sign(v) * half[k] - ob[k]) / v));
    if (t >= 1 && !flat) continue;            // (on the hub itself)
    if (spec.from > 0) t = spec.from / L; else if (t >= 1) t = 1 / 3;
    if (L * (1 - t) >= STRUCTURE_LEAST) out.push({ c, a: add(o, scl(u, t)), b: c.pos.slice(), at: L * t });
  }
  return out;
}
const beamLength = b => nrm(sub(b.b, b.a));
// What the arms weigh together [kg]
function armsMass(comps = cfg.comps) {
  const spec = armsSpec(), M = beamMaterial(spec, 100); if (!M || !sectionOk(spec)) return 0;
  return M.density * sectionOf(spec).A * frameArms(comps, spec).reduce((s, b) => s + beamLength(b), 0);
}

/* ── the model: nodes that move, beams and springs between them, masses on them ── */
// A square pad's stiffness squeezed: its faces are held, so one that can't give way in volume bulges only at its sides and is
// stiffer the thinner it is (Gent and Lindley 1959: E (1 + 2 k S²), S its loaded area over its free one); one that can, no
// stiffer than when it is squeezed in a box
function padModulus(M, side, thick) {
  const S = side / (4 * thick), nu = clamp(M.stiffness / (2 * M.shear) - 1, 0, 0.4999), more = 1.6 * S * S;
  const room = (1 - nu) / ((1 + nu) * (1 - 2 * nu)) - 1; return M.stiffness * (1 + (room > 0 ? more * room / (more + room) : 0));
}
const PAD_LIMITS = { side: [0.001, 0.1], thick: [0.0002, 0.05] };
const padOk = p => !!p && Object.entries(PAD_LIMITS).every(([k, [lo, hi]]) => p[k] >= lo && p[k] <= hi);
// A sensor on pads: how stiff they hold it along its own axes and turning about them, how much they take of a swing, how heavy
// it is on them, and how fast it bobs up and down on them [Hz]. null: it is screwed down
function padOf(c) {
  const p = c.pad; if (!padOk(p) || !materialOf(p)) return null;
  const a = p.side, t = p.thick, n = p.count === 4 ? 4 : 1, size = (sensorTypeOf(c)?.body || {}).size || [0.02, 0.02, 0.005], m = c.mass;
  const sx = n === 4 ? Math.max(0, size[0] - a) / 2 : 0, sy = n === 4 ? Math.max(0, size[1] - a) / 2 : 0;
  let hz = 100, P = null;
  for (let i = 0; i < 4; i++) {   // (a material that is stiffer the faster it is shaken: at the speed it bobs at)
    const M = materialAt(p, hz); if (!M) return null;
    const E = padModulus(M, a, t), kz = E * a * a / t, ks = 1 / (t / (M.shear * a * a) + t ** 3 / (M.stiffness * a ** 4)), kb = E * a ** 4 / 12 / t, kt = M.shear * 0.1406 * a ** 4 / t;
    P = { k: [n * ks, n * ks, n * kz, n * (kb + kz * sy * sy), n * (kb + kz * sx * sx), n * (kt + ks * (sx * sx + sy * sy))], loss: M.loss, m, size };
    P.hz = hz = Math.sqrt(P.k[2] / m) / (2 * Math.PI);
  }
  return P;
}
// How fast an arm of this section, held at its root, swings a mass at its end [Hz]: the textbook's beam with a mass on its end,
// its own mass counted at 33/140, giving way in shear too
function beamHz(sec, M, L, tip, side = false) {
  const S = sectionOf(sec), k = 1 / (L ** 3 / (3 * M.stiffness * (side ? S.Iz : S.Iy)) + L / ((side ? S.ky : S.kz) * M.shear * S.A));
  return Math.sqrt(k / (tip + 33 / 140 * M.density * S.A * L)) / (2 * Math.PI);
}
// What sways at the end of an arm or a rod: what is fixed there and all that carries (a cable's load swings by itself, a rod's own weight is along it)
const tipMass = c => [c, ...descendants(c)].reduce((s, x) => s + (x.type === 'hang' || x === c && c.type === 'link' ? 0 : x.mass || 0), 0);
// So for beams [{ sec, holder: what has their material, L, tip }]: the slowest and the fastest of their swings, up and down and
// sideways [Hz], or null
function beamSwings(list) {
  const hz = list.flatMap(({ sec, holder, L, tip }) => { const M = beamMaterial(holder, 100); return M && sectionOk(sec) && L >= STRUCTURE_LEAST && tip > 0 ? [beamHz(sec, M, L, tip), beamHz(sec, M, L, tip, true)] : []; });
  return hz.length ? [Math.min(...hz), Math.max(...hz)] : null;
}
const armsSwing = (comps = cfg.comps, spec = armsSpec()) => beamSwings(frameArms(comps, spec).map(b => ({ sec: spec, holder: spec, L: beamLength(b), tip: tipMass(b.c) + (b.c.type === 'link' ? b.c.mass : 0) })));
const rodSwing = (c, s = rodSection(c)) => beamSwings([{ sec: s, holder: s, L: c.length, tip: tipMass(c) }]);
// A motor as a solid drum of its weight, as motors are built: 2200 kg/m³, 1.76 times as tall as its radius
function motorDrumI(c) {
  const r = Math.cbrt(c.mass / (2200 * Math.PI * 1.76)), h = 1.76 * r, d = actDir(c), ax = c.mass * r * r / 2, ac = c.mass * (3 * r * r + h * h) / 12;
  return [0, 1, 2].flatMap(i => [0, 1, 2].map(j => (i === j ? ac : 0) + (ax - ac) * d[i] * d[j]));
}
function structureMesh() {
  const nodes = [[0, 0, 0]], beams = [], springs = [], lumps = [], on = new Map(), rods = new Map(), comps = liveComps().filter(c => c.type !== 'hang'), spec = armsSpec();
  const usual = { ...STRUCTURE.arms }, armSec = sectionOk(spec) ? spec : usual, arms = new Map(frameArms(comps, spec).map(b => [b.c.id, b]));
  // A beam from point a of a node to b, in n pieces: the nodes it makes, from its start to its end. `kg`: what it weighs, when that is given
  const beam = (from, a, b, sec, up, what, holder, tip, kg = 0, least = 3) => {
    const L = nrm(sub(b, a)), n = clamp(Math.round(L / 0.08), least, 8), S = sectionOf(sec); let M = beamMaterial(holder, 100); M = beamMaterial(holder, beamHz(sec, M, L, tip));
    const x = scl(sub(b, a), 1 / L); let z = sub(up, scl(x, dot(up, x))); z = nrm(z) > 1e-3 ? unit(z) : unit(crs(x, Math.abs(x[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0]));
    const y = crs(z, x), line = kg > 0 ? kg / L : M.density * S.A, list = [from]; let last = from, pa = a;
    for (let i = 1; i <= n; i++) { const pb = add(a, scl(x, L * i / n)), k = nodes.push(pb) - 1; beams.push({ i: last, j: k, a: pa, b: pb, R: [...x, ...y, ...z], S, M, line, what }); list.push(k); last = k; pa = pb; }
    return list;
  };
  const ride = c => {   // the node a part is fixed to
    if (on.has(c.id)) return on.get(c.id); on.set(c.id, 0);
    const p = parentOf(c), arm = arms.get(c.id); let n = 0;
    if (p) { n = ride(p); const R = rods.get(p.id); if (R) n = R.reduce((best, k) => nrm(sub(nodes[k], c.pos)) < nrm(sub(nodes[best], c.pos)) - 1e-9 ? k : best, R[R.length - 1]); }
    else if (arm) n = beam(0, arm.a, arm.b, armSec, [0, 0, 1], 'arms', spec, tipMass(c) + (c.type === 'link' ? c.mass : 0)).at(-1);
    if (c.type === 'link' && c.length >= STRUCTURE_LEAST) {
      const s = rodSection(c), sec = sectionOk(s) ? s : STRUCTURE.rods, F = rodFrameOf(c);
      rods.set(c.id, beam(n, c.pos, linkTip(c), sec, [F[2], F[5], F[8]], c.id, s, tipMass(c), c.mass));
    }
    on.set(c.id, n); return n;
  };
  for (const c of comps) ride(c);
  const armsKg = beams.reduce((s, b) => s + (b.what === 'arms' ? b.line * nrm(sub(b.b, b.a)) : 0), 0), thin = Math.min(1, 0.7 * cfg.frame.mass / Math.max(1e-9, armsKg));   // (arms heavier than most of what the frame weighs: as light as they must be)
  for (const b of beams) if (b.what === 'arms') b.line *= thin;
  const hub = cfg.frame.mass - armsKg * thin; lumps.push({ n: 0, m: hub, p: partMassRest(cfg.frame), I: frameI().map(v => v * hub / cfg.frame.mass) });
  for (const c of comps) {
    if (rods.has(c.id)) continue;   // (its weight is along it)
    let n = on.get(c.id), m = c.mass; const pad = c.type === 'sensor' ? padOf(c) : null;
    if (pad) { const k = nodes.push(c.pos.slice()) - 1; springs.push({ i: n, j: k, p: c.pos.slice(), R: m3T(partRot(c)), k: pad.k, loss: pad.loss, what: c.id }); on.set(c.id, n = k); m = pad.m; }
    const I = c.type === 'motor' ? motorDrumI(c) : c.type === 'joint' ? jointI(c) : c.type === 'mass' ? shapeI(c) : c.type === 'link' ? rodI(c) : c.type === 'wheel' ? wheelI(c)
      : c.type === 'sensor' ? (B => m3m(m3m(B, boxI(m, ...((sensorTypeOf(c)?.body || {}).size || [0.02, 0.02, 0.005]))), m3T(B)))(partRot(c)) : null;
    if (m > 0) lumps.push({ n, m, p: partMassRest(c), I });
  }
  return { nodes, beams, springs, lumps, on, rods };
}
// Adds an end-to-end matrix E (two ends, six ways each, in axes R's rows) between points a of node i and b of node j into G
function structureAdd(G, N, E, R, i, a, xi, j, b, xj) {
  // An end moves as its node does, and as far as that turns it: u = u_n + θ × r
  const B = new Float64Array(144), end = (o, r) => {
    for (let q = 0; q < 3; q++) {
      const [x, y, z] = [R[q * 3], R[q * 3 + 1], R[q * 3 + 2]], w = [r[1] * z - r[2] * y, r[2] * x - r[0] * z, r[0] * y - r[1] * x];   // (row · (θ × r) = θ · (r × row))
      for (let k = 0; k < 3; k++) { B[(o + q) * 12 + o + k] = [x, y, z][k]; B[(o + q) * 12 + o + 3 + k] = w[k]; B[(o + 3 + q) * 12 + o + 3 + k] = [x, y, z][k]; }
    }
  };
  end(0, sub(a, xi)); end(6, sub(b, xj));
  const T = new Float64Array(144), at = k => (k < 6 ? i * 6 + k : j * 6 + k - 6);
  for (let r = 0; r < 12; r++) for (let k = 0; k < 12; k++) { const e = E[r * 12 + k]; if (e) for (let c = 0; c < 12; c++) T[r * 12 + c] += e * B[k * 12 + c]; }
  for (let r = 0; r < 12; r++) for (let c = 0; c < 12; c++) { let s = 0; for (let k = 0; k < 12; k++) s += B[k * 12 + r] * T[k * 12 + c]; G[at(r) * N + at(c)] += s; }
}
// A beam's own two matrices, along its axes (x along it, z the way its height stands)
function beamMatrices(e, L) {
  const { S, M, line } = e, K = new Float64Array(144), W = new Float64Array(144), put = (A, r, c, v) => { A[r * 12 + c] += v; if (r !== c) A[c * 12 + r] += v; };
  const ea = M.stiffness * S.A / L, gj = M.shear * S.J / L, m = line * L, spin = line / S.A * (S.Iy + S.Iz) * L;
  for (const [o, k, w] of [[0, ea, m], [3, gj, spin]]) { put(K, o, o, k); put(K, o + 6, o + 6, k); put(K, o, o + 6, -k); put(W, o, o, w / 3); put(W, o + 6, o + 6, w / 3); put(W, o, o + 6, w / 6); }
  for (const [v, t, I, shear, s] of [[1, 5, S.Iz, S.ky, 1], [2, 4, S.Iy, S.kz, -1]]) {   // sideways, then up and down
    const EI = M.stiffness * I, f = 12 * EI / (M.shear * S.A * shear * L * L), k = EI / (L ** 3 * (1 + f)), w = m / 420;
    put(K, v, v, 12 * k); put(K, v + 6, v + 6, 12 * k); put(K, v, v + 6, -12 * k); put(K, t, t, (4 + f) * L * L * k); put(K, t + 6, t + 6, (4 + f) * L * L * k); put(K, t, t + 6, (2 - f) * L * L * k);
    put(K, v, t, 6 * L * k * s); put(K, v, t + 6, 6 * L * k * s); put(K, v + 6, t, -6 * L * k * s); put(K, v + 6, t + 6, -6 * L * k * s);
    put(W, v, v, 156 * w); put(W, v + 6, v + 6, 156 * w); put(W, v, v + 6, 54 * w); put(W, t, t, 4 * L * L * w); put(W, t + 6, t + 6, 4 * L * L * w); put(W, t, t + 6, -3 * L * L * w);
    put(W, v, t, 22 * L * w * s); put(W, v, t + 6, -13 * L * w * s); put(W, v + 6, t, 13 * L * w * s); put(W, v + 6, t + 6, -22 * L * w * s);
  }
  return [K, W];
}
// The values (from the smallest) and the vectors (each a row) of a symmetric matrix: Householder's reflections to three
// diagonals, then QL steps with implicit shifts (the public-domain tred2 and tql2 of EISPACK and JAMA)
function symEigen(A, n) {
  const V = Float64Array.from(A), d = new Float64Array(n), e = new Float64Array(n), at = (r, c) => c * n + r;   // (V kept by columns: each is a vector in the end)
  for (let j = 0; j < n; j++) d[j] = V[at(n - 1, j)];
  for (let i = n - 1; i > 0; i--) {
    let scale = 0, h = 0; for (let k = 0; k < i; k++) scale += Math.abs(d[k]);
    if (scale === 0) { e[i] = d[i - 1]; for (let j = 0; j < i; j++) { d[j] = V[at(i - 1, j)]; V[at(i, j)] = V[at(j, i)] = 0; } }
    else {
      for (let k = 0; k < i; k++) { d[k] /= scale; h += d[k] * d[k]; }
      let f = d[i - 1], g = f > 0 ? -Math.sqrt(h) : Math.sqrt(h); e[i] = scale * g; h -= f * g; d[i - 1] = f - g;
      for (let j = 0; j < i; j++) e[j] = 0;
      for (let j = 0; j < i; j++) {
        f = d[j]; V[at(j, i)] = f; g = e[j] + V[at(j, j)] * f; const o = j * n;
        for (let k = j + 1; k < i; k++) { g += V[o + k] * d[k]; e[k] += V[o + k] * f; } e[j] = g;
      }
      f = 0; for (let j = 0; j < i; j++) { e[j] /= h; f += e[j] * d[j]; }
      const hh = f / (h + h); for (let j = 0; j < i; j++) e[j] -= hh * d[j];
      for (let j = 0; j < i; j++) { f = d[j]; g = e[j]; const o = j * n; for (let k = j; k < i; k++) V[o + k] -= f * e[k] + g * d[k]; d[j] = V[at(i - 1, j)]; V[at(i, j)] = 0; }
    }
    d[i] = h;
  }
  for (let i = 0; i < n - 1; i++) {
    V[at(n - 1, i)] = V[at(i, i)]; V[at(i, i)] = 1; const h = d[i + 1], o = (i + 1) * n;
    if (h !== 0) {
      for (let k = 0; k <= i; k++) d[k] = V[o + k] / h;
      for (let j = 0; j <= i; j++) { let g = 0; const q = j * n; for (let k = 0; k <= i; k++) g += V[o + k] * V[q + k]; for (let k = 0; k <= i; k++) V[q + k] -= g * d[k]; }
    }
    for (let k = 0; k <= i; k++) V[o + k] = 0;
  }
  for (let j = 0; j < n; j++) { d[j] = V[at(n - 1, j)]; V[at(n - 1, j)] = 0; } V[at(n - 1, n - 1)] = 1;
  for (let i = 1; i < n; i++) e[i - 1] = e[i]; e[n - 1] = 0;
  let f = 0, tst = 0; const eps = 2 ** -52;
  for (let l = 0; l < n; l++) {
    tst = Math.max(tst, Math.abs(d[l]) + Math.abs(e[l])); let m = l; while (m < n - 1 && Math.abs(e[m]) > eps * tst) m++;
    if (m > l) for (let it = 0; it < 60; it++) {
      let g = d[l], p = (d[l + 1] - g) / (2 * e[l]), r = Math.hypot(p, 1); if (p < 0) r = -r;
      d[l] = e[l] / (p + r); d[l + 1] = e[l] * (p + r); const dl1 = d[l + 1]; let h = g - d[l]; for (let i = l + 2; i < n; i++) d[i] -= h; f += h;
      p = d[m]; let c = 1, c2 = 1, c3 = 1, s = 0, s2 = 0; const el1 = e[l + 1];
      for (let i = m - 1; i >= l; i--) {
        c3 = c2; c2 = c; s2 = s; g = c * e[i]; h = c * p; r = Math.hypot(p, e[i]); e[i + 1] = s * r; s = e[i] / r; c = p / r; p = c * d[i] - s * g; d[i + 1] = h + s * (c * g + s * d[i]);
        const a = i * n, b = a + n; for (let k = 0; k < n; k++) { h = V[b + k]; V[b + k] = s * V[a + k] + c * h; V[a + k] = c * V[a + k] - s * h; }
      }
      p = -s * s2 * c3 * el1 * e[l] / dl1; e[l] = s * p; d[l] = c * p; if (Math.abs(e[l]) <= eps * tst) break;
    }
    d[l] += f; e[l] = 0;
  }
  const order = Array.from(d, (v, i) => i).sort((a, b) => d[a] - d[b]);
  return { values: order.map(i => d[i]), vectors: order.map(i => V.slice(i * n, i * n + n)) };
}
// How it rings: { hz, zeta, x: how each node moves in it, for a unit of modal mass, share: whose bending it is }, from the slowest,
// after the six ways it moves as one
function structureRings(mesh) {
  const { nodes, beams, springs, lumps } = mesh, N = nodes.length * 6, K = new Float64Array(N * N), M = new Float64Array(N * N), parts = [];
  for (const b of beams) {
    const [k, w] = beamMatrices(b, nrm(sub(b.b, b.a))), E = { what: b.what, loss: b.M.loss, k, R: b.R, i: b.i, j: b.j, a: b.a, b: b.b }; parts.push(E);
    structureAdd(K, N, k, b.R, b.i, b.a, nodes[b.i], b.j, b.b, nodes[b.j]); structureAdd(M, N, w, b.R, b.i, b.a, nodes[b.i], b.j, b.b, nodes[b.j]);
  }
  for (const s of springs) {
    const k = new Float64Array(144); for (let q = 0; q < 6; q++) { k[q * 13] = k[(q + 6) * 13] = s.k[q]; k[q * 12 + q + 6] = k[(q + 6) * 12 + q] = -s.k[q]; }
    parts.push({ what: s.what, loss: s.loss, k, R: s.R, i: s.i, j: s.j, a: s.p, b: s.p }); structureAdd(K, N, k, s.R, s.i, s.p, nodes[s.i], s.j, s.p, nodes[s.j]);
  }
  for (const l of lumps) {   // a mass at r from its node: it moves as u + θ × r
    const o = l.n * 6, r = sub(l.p, nodes[l.n]), m = l.m, X = [0, r[2], -r[1], -r[2], 0, r[0], r[1], -r[0], 0], rr = dot(r, r);
    for (let i = 0; i < 3; i++) {
      M[(o + i) * N + o + i] += m;
      for (let j = 0; j < 3; j++) { M[(o + i) * N + o + 3 + j] += m * X[i * 3 + j]; M[(o + 3 + j) * N + o + i] += m * X[i * 3 + j]; M[(o + 3 + i) * N + o + 3 + j] += (l.I ? l.I[i * 3 + j] : 0) + m * ((i === j ? rr : 0) - r[i] * r[j]); }
    }
  }
  // K x = λ M x, as A y = λ y with M = L Lᵀ, x = L⁻ᵀ y
  const L = new Float64Array(N * N);
  for (let j = 0; j < N; j++) for (let i = j; i < N; i++) { let s = M[i * N + j]; for (let k = 0; k < j; k++) s -= L[i * N + k] * L[j * N + k]; if (i === j && !(s > 0)) return null; L[i * N + j] = i === j ? Math.sqrt(s) : s / L[j * N + j]; }
  const low = X => { for (let c = 0; c < N; c++) for (let i = 0; i < N; i++) { let s = X[i * N + c]; for (let k = 0; k < i; k++) s -= L[i * N + k] * X[k * N + c]; X[i * N + c] = s / L[i * N + i]; } };
  const flip = X => { const T = new Float64Array(N * N); for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) T[j * N + i] = X[i * N + j]; return T; };
  low(K); const A = flip(K); low(A); for (let i = 0; i < N; i++) for (let j = 0; j < i; j++) A[i * N + j] = A[j * N + i] = (A[i * N + j] + A[j * N + i]) / 2;
  const { values, vectors } = symEigen(A, N), out = [];
  for (let q = 0; q < N; q++) {
    const y = vectors[q], x = new Float64Array(N), w2 = Math.max(0, values[q]), hz = Math.sqrt(w2) / (2 * Math.PI); if (q >= 6 && hz > STRUCTURE_HZ) break;
    for (let i = N - 1; i >= 0; i--) { let s = y[i]; for (let k = i + 1; k < N; k++) s -= L[k * N + i] * x[k]; x[i] = s / L[i * N + i]; }
    const share = new Map(); let loss = 0, all = 0;
    if (q >= 6) for (const p of parts) { const E = structureStrain(p, x, nodes); all += E; loss += E * p.loss; share.set(p.what, (share.get(p.what) || 0) + E); }
    for (const [k, v] of share) share.set(k, v / all);
    out.push({ hz, zeta: q < 6 ? 1 : STRUCTURE.joints + loss / all / 2, x, share, stiff: q < 6 });
  }
  return out;
}
// The energy a piece holds while the nodes move by x
function structureStrain(p, x, nodes) {
  const u = new Float64Array(12), end = (o, n, at) => {
    const t = [x[n * 6 + 3], x[n * 6 + 4], x[n * 6 + 5]], d = add([x[n * 6], x[n * 6 + 1], x[n * 6 + 2]], crs(t, sub(at, nodes[n])));
    for (let q = 0; q < 3; q++) { const r = [p.R[q * 3], p.R[q * 3 + 1], p.R[q * 3 + 2]]; u[o + q] = dot(r, d); u[o + 3 + q] = dot(r, t); }
  };
  end(0, p.i, p.a); end(6, p.j, p.b);
  let s = 0; for (let r = 0; r < 12; r++) for (let c = 0; c < 12; c++) s += u[r] * p.k[r * 12 + c] * u[c]; return s / 2;
}
/* ── what shakes it: each motor's own code ── */
const SHAKE_TAKES = ['speed', 'thrust', 'torque', 'radius', 'own', 'broken'], SHAKE_LINE = ['turns', 'across', 'along', 'twist', 'at'], SHAKE_LINES = 8;
const SHAKE_CODE = { made: new Map(), of: new WeakMap() };
// A motor's type as it shakes: one that doesn't say shakes as LiftLab's own does
const shakeType = T => typeof T.vibration === 'string' ? T : TYPES_SHIPPED.motors.brushless;
// Its settings that its code reads
const shakeNames = T => setNamesIn(T.vibration, T);
const shakeModel = T => modelOf(SHAKE_CODE, T, () => JSON.stringify([T.vibration, motorSetNames(T)]), () => {
  const { num, rec, list } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num])));
  return { names: ['p', 'params'], args: [nums(SHAKE_TAKES), nums(shakeNames(T))], ret: rec({ lines: list(nums(SHAKE_LINE), SHAKE_LINES), noise: nums(SHAKE_LINE.slice(1)) }) };
}, shakeNames, 'vibration');
const shakeErrors = t => t.vibration == null ? [] : typeof t.vibration !== 'string' || t.vibration.length > 20000 || !/\bfunction\s+vibration\s*\(/.test(t.vibration) ? ['vibration: rn code, function vibration(p, params), up to 20000 characters']
  : typeof rnCompileAll === 'function' && shakeModel(t).error ? ['vibration: ' + shakeModel(t).error] : [];
// How far out of balance this motor's prop is beside an average one: its own, by its number and the map's parts seed (1 with no differences)
function shakeOwn(c) {
  const R = mulberry32(seedHash(worldSeeds.parts, 'balance', c.id)), n = Math.sqrt(-2 * Math.log(R() + 1e-12)) * Math.cos(2 * Math.PI * R());
  return { own: Math.exp(0.5 * (envr.spread ?? 1) * clamp(n, -2, 2)), ph: 2 * Math.PI * R() };
}
// What a motor's code says now, into K: its lines (each made up for what straight steps between samples lose), its noise
function shakeAsk(K, ro, h) {
  const c = ro.c, T = shakeType(motorTypeOf(c)), m = shakeModel(T), st = K.st; K.lines = 0; K.noise.fill(0);
  if (m.error) { deviceSays(st, 'Motor vibration', c.name, m.error); return; }
  const A = deviceArena(st, m), at = m.at, s = hs.get(c.id); if (K.spread !== envr.spread || K.seed !== worldSeeds.parts) { K.own = shakeOwn(c).own; K.spread = envr.spread; K.seed = worldSeeds.parts; }
  A[at.speed] = ro.Om; A[at.thrust] = Math.max(0, ro.ae.T); A[at.torque] = Math.abs(ro.tauM); A[at.radius] = ro.R; A[at.own] = K.own; A[at.broken] = s && s.prop ? 1 : 0;
  for (let i = 0; i < m.names.length; i++) A[m.set + i] = motorSetOf(c, m.names[i], T, null);
  if (!deviceSays(st, 'Motor vibration', c.name, modelRun(m, st, st.out ||= {}))) return;
  let o = m.out[0][1]; const n = A[o++];
  for (let i = 0; i < n; i++, o += 5) {
    const a = A[o] * ro.Om * h / 2; if (!(Math.abs(a) < 1.4) || !Number.isFinite(A[o + 1] + A[o + 2] + A[o + 3] + A[o + 4])) continue;   // (faster than its steps can follow)
    const k = Math.abs(a) < 1e-6 ? 1 : (a / Math.sin(a)) ** 2, q = K.lines++ * 6; K.line[q] = A[o]; K.line[q + 1] = A[o + 1] * k; K.line[q + 2] = A[o + 2] * k; K.line[q + 3] = A[o + 3] * k; K.line[q + 4] = A[o + 4]; K.line[q + 5] = 1 - 1 / k;
  }
  const w = m.out[1][1], up = 1 / Math.sqrt(2 * h); for (let i = 0; i < 4; i++) { const v = A[w + i]; K.noise[i] = Number.isFinite(v) ? i < 3 ? v * up : v : 0; }
}

/* ── what a sensor's chip makes of it, before it samples ── */
const CHIP_CODE = { made: new Map(), of: new WeakMap() };
// A sensor's type as its chip filters: one that doesn't say does as LiftLab's own of what it measures. null: that has none
const chipType = T => { const t = simType(T); if (!t || !(t.probes || []).includes('motion')) return null; if (typeof t.filter === 'string') return t; const B = TYPES_SHIPPED.sensors[t.kind]; return B && typeof B.filter === 'string' ? B : null; };
const chipModel = T => modelOf(CHIP_CODE, T, () => JSON.stringify([T.filter, sensorTypeParams(T)]), () => {
  const { num, rec, arr, state } = RT, V3 = arr(num, 3), M = () => rec({ gyro: V3, acc: V3 });
  return { names: ['st', 'p', 'params', 'dt'], args: [state(), rec({ motion: M(), vibration: M() }), rec(Object.fromEntries(sensorTypeParams(T).map(k => [k, num]))), num], ret: M() };
}, sensorTypeParams, 'filter');
const chipErrors = t => t.filter == null ? [] : typeof t.filter !== 'string' || t.filter.length > 20000 || !/\bfunction\s+filter\s*\(/.test(t.filter) ? ['filter: rn code, function filter(st, p, params, dt), up to 20000 characters']
  : !(t.probes || []).includes('motion') ? ['filter: only for a sensor that feels motion (probes)'] : typeof rnCompileAll === 'function' && chipModel(t).error ? ['filter: ' + chipModel(t).error] : [];

/* ── as it flies ── */
let struct = null;   // the open drone's, while this is on: its modes, how each stands and moves, its motors, its sensors' chips
const STRUCT_NOISE = (() => { const R = mulberry32(20261227), a = new Float64Array(4096); for (let i = 0; i < a.length; i++) a[i] = Math.sqrt(-2 * Math.log(R() + 1e-12)) * Math.cos(2 * Math.PI * R()); return a; })();
// Its modes that matter: from what each way it rings does at the motors and at the sensors. Vectors are in the frame's axes at
// the motors (a push there and a turn), in the sensor's own at the sensors (how it moves and how it turns)
function structureModel(mesh, rings) {
  const at = (r, n, P, B) => {   // [along the three axes B's rows are, then about them], at P of node n
    const t = [r.x[n * 6 + 3], r.x[n * 6 + 4], r.x[n * 6 + 5]], u = add([r.x[n * 6], r.x[n * 6 + 1], r.x[n * 6 + 2]], crs(t, sub(P, mesh.nodes[n]))); return B ? [...m3v(B, u), ...m3v(B, t)] : [...u, ...t];
  };
  const motors = liveMotors().filter(c => mesh.on.has(c.id)), felt = allSensors().filter(c => onBoard(c) && mesh.on.has(c.id));
  for (const r of rings) {
    r.m = motors.map(c => at(r, mesh.on.get(c.id), c.pos)); r.s = felt.map(c => at(r, mesh.on.get(c.id), c.pos, m3T(partRot(c))));
    const push = Math.max(0, ...r.m.map(a => Math.hypot(a[0], a[1], a[2]) + 0.02 * Math.hypot(a[3], a[4], a[5]))); r.moves = push * Math.max(0, ...r.s.map(a => Math.hypot(a[0], a[1], a[2]))); r.turns = push * Math.max(0, ...r.s.map(a => Math.hypot(a[3], a[4], a[5])));
  }
  const bent = rings.filter(r => !r.stiff), most = k => Math.max(1e-12, ...bent.map(r => r[k])), M = most('moves'), W = most('turns');
  for (const r of bent) r.felt = Math.max(r.moves / M, r.turns / W);
  const kept = [...rings.filter(r => r.stiff), ...bent.filter(r => r.felt > 1e-3).sort((a, b) => b.felt - a.felt).slice(0, STRUCTURE_MODES).sort((a, b) => a.hz - b.hz)], n = kept.length, h = PDT / STRUCTURE_SUBS;
  const co = new Float64Array(n * 10);   // one step h of x'' + 2ζω x' + ω² x = f, f going straight from f0 to f1: x and v from x, v, f0 and f1; then 2ζω and ω²
  kept.forEach((r, q) => {
    const w = 2 * Math.PI * (r.stiff ? STRUCTURE_FLOAT : r.hz), z = Math.min(0.999, r.zeta), wd = w * Math.sqrt(1 - z * z), e = Math.exp(-z * w * h), c = Math.cos(wd * h), s = Math.sin(wd * h);
    const a11 = e * (c + z * w / wd * s), a12 = e * s / wd, a21 = -w * w * a12, a22 = e * (c - z * w / wd * s), lag = 2 * z / (w ** 3 * h), rate = 1 / (h * w * w);
    co.set([a11, a12, a21, a22, -a11 * (1 / (w * w) + lag) + a12 * rate + lag, a11 * lag - a12 * rate + 1 / (w * w) - lag, -a21 * (1 / (w * w) + lag) + a22 * rate - rate, a21 * lag - a22 * rate + rate, 2 * z * w, w * w], q * 10);
  });
  const grid = (i, k) => { const a = new Float64Array(n * 6); kept.forEach((r, q) => a.set(r[k][i], q * 6)); return a; };
  return { n, stiff: rings.filter(r => r.stiff).length, co, kept, rings: bent, motors: new Map(motors.map((c, i) => [c.id, grid(i, 'm')])), sensors: new Map(felt.map((c, i) => [c.id, grid(i, 's')])) };
}
// The structure of the drone as it is now, worked out again when what it's made of changed. null: nothing bends, or it can't be
function structureNow() {
  if (struct && struct.rev === designRevision && struct.mb === MB && struct.types === typesRev && struct.air === envr.ambient) return struct;
  const mesh = structureMesh(), key = JSON.stringify([mesh, [...mesh.on], allSensors().map(c => [c.id, c.pos, c.mount]), envr.ambient], (k, v) => (typeof v === 'number' ? +v.toPrecision(9) : v));
  if (struct && struct.key === key) { Object.assign(struct, { rev: designRevision, mb: MB, types: typesRev, air: envr.ambient }); structureChips(struct); return struct; }
  const rings = structureRings(mesh), M = rings && structureModel(mesh, rings), was = struct, n = M ? M.n : 0;
  struct = { key, rev: designRevision, mb: MB, types: typesRev, air: envr.ambient, mesh, M, n, x: new Float64Array(n), v: new Float64Array(n), a: new Float64Array(n), f: new Float64Array(n), g: new Float64Array(n), o: new Float64Array(n),
    motors: new Map(), chips: was ? was.chips : new Map(), dice: was ? was.dice : seedHash(worldSeeds.noise, 'structure') | 1, fresh: true, asleep: false };
  if (M) for (const [id, P] of M.motors) {
    const old = was && was.motors.get(id), c = compById(id), o = old ? { own: old.own, ph: old.ph } : shakeOwn(c);
    struct.motors.set(id, { P, B: new Float64Array(n * 6), d: null, e1: null, e2: null, ph: o.ph, own: o.own, spread: envr.spread, seed: worldSeeds.parts, Om: 0, st: old ? old.st : {}, lines: 0, line: new Float64Array(SHAKE_LINES * 6), noise: new Float64Array(4), q0: new Float64Array(6), q1: new Float64Array(6), L: new Float64Array(6), over: new Float64Array(6) });
  }
  structureChips(struct); return struct;
}
// The sensors whose chips filter what they feel
function structureChips(R) {
  const keep = new Map(); if (R.M) for (const [id, P] of R.M.sensors) {
    const c = compById(id), T = chipType(sensorTypeOf(c)); if (!T) continue; const k = R.chips.get(id);
    keep.set(id, k && k.T === T ? Object.assign(k, { c, P }) : { c, P, T, st: {}, w: null, f: null, out: { gyro: [0, 0, 0], acc: [0, 0, 0] } });
  }
  R.chips = keep;
}
// One physics step. The drone's own motion is stepped already (dynamics), its rotors' loads are the step's (S.rotors).
function structureStep(dt) {
  const R = structureNow(), M = R.M; if (!M) return;
  const n = M.n, stiff = M.stiff, h = dt / STRUCTURE_SUBS, co = M.co, { x, v, a, f, g, o: over } = R; let turning = 0; const mots = [];
  for (const ro of S.rotors || []) {
    const K = R.motors.get(ro.c.id); if (!K || !ro.ae) continue; mots.push(K); turning = Math.max(turning, ro.Om);
    if (!K.d || K.d[0] !== ro.d[0] || K.d[1] !== ro.d[1] || K.d[2] !== ro.d[2]) {   // (its shaft swung: the modes along and across it)
      K.d = ro.d.slice(); K.e1 = unit(crs(ro.d, Math.abs(ro.d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])); K.e2 = crs(K.d, K.e1); const P = K.P, B = K.B;
      for (let q = 0; q < n; q++) for (const o of [0, 3]) { const j = q * 6 + o; [K.e1, K.e2, K.d].forEach((e, i) => { B[j + i] = P[j] * e[0] + P[j + 1] * e[1] + P[j + 2] * e[2]; }); }
    }
    if (S.steps % 4 === 0 || R.fresh) shakeAsk(K, ro, h);
    const H = ro.ae.H, tq = ro.tqReact || [0, 0, 0]; K.q0.set(K.q1); K.q1.set([dot(H, K.e1), dot(H, K.e2), ro.ae.T + dot(H, K.d), dot(tq, K.e1), dot(tq, K.e2), dot(tq, K.d)]); if (R.fresh) K.q0.set(K.q1);
    K.way = spinOf(ro.c) < 0 ? -1 : 1; K.from = K.Om; K.Om = ro.Om;
  }
  if (R.fresh) {   // (it starts bent as its loads hold it, not swinging)
    R.fresh = false; for (let q = stiff; q < n; q++) { let s = 0; for (const K of mots) for (let i = 0; i < 6; i++) s += K.B[q * 6 + i] * K.q1[i]; f[q] = s; x[q] = s / co[q * 10 + 9]; }
  }
  R.asleep = turning < 1 && (R.asleep || !v.some(u => Math.abs(u) > 1e-6));   // (nothing turns and it has rung out)
  const chips = [...R.chips.values()].filter(k => onBoard(k.c) && cargo.power); for (const k of chips) structureCarried(k, dt);
  for (let s = 1; s <= STRUCTURE_SUBS; s++) {
    const u = s / STRUCTURE_SUBS;
    if (!R.asleep) {
      g.fill(0); over.fill(0);
      for (const K of mots) {
        const L = K.L, O = K.over, B = K.B, Q0 = K.q0, Q1 = K.q1, N = K.noise, Z = STRUCT_NOISE; L.fill(0); O.fill(0); K.ph += (K.from + (K.Om - K.from) * u) * h;
        for (let i = 0; i < K.lines; i++) {
          const o = i * 6, l = K.line, t = l[o] * K.ph, cs = Math.cos(t), sn = Math.sin(t) * K.way, X = l[o + 1] * cs, Y = l[o + 1] * sn, U = l[o + 2] * cs, W = l[o + 3] * cs, at = l[o + 4], k = l[o + 5];
          L[0] += X; L[1] += Y; L[2] += U; L[3] -= at * Y; L[4] += at * X; L[5] += W; O[0] += k * X; O[1] += k * Y; O[2] += k * U; O[3] -= k * at * Y; O[4] += k * at * X; O[5] += k * W;
        }
        if (N[0] || N[1] || N[2]) {
          let r = R.dice; r ^= r << 13; r ^= r >>> 17; r ^= r << 5; const w = r >>> 0; r ^= r << 13; r ^= r >>> 17; r ^= r << 5; R.dice = r;   // (a xorshift: two draws, four numbers)
          const F1 = N[0] * Z[w & 4095], F2 = N[0] * Z[(w >>> 12) & 4095]; L[0] += F1; L[1] += F2; L[2] += N[1] * Z[(r >>> 0) & 4095]; L[3] -= N[3] * F2; L[4] += N[3] * F1; L[5] += N[2] * Z[(r >>> 12) & 4095];
        }
        for (let q = 0, j = 0; q < n; q++, j += 6) {
          if (q === stiff) for (let i = 0; i < 6; i++) L[i] += Q0[i] + (Q1[i] - Q0[i]) * u;   // (its lift and pull bend it too; how that moves it as one is the flight's)
          const b0 = B[j], b1 = B[j + 1], b2 = B[j + 2], b3 = B[j + 3], b4 = B[j + 4], b5 = B[j + 5];
          g[q] += b0 * L[0] + b1 * L[1] + b2 * L[2] + b3 * L[3] + b4 * L[4] + b5 * L[5]; over[q] += b0 * O[0] + b1 * O[1] + b2 * O[2] + b3 * O[3] + b4 * O[4] + b5 * O[5];
        }
      }
      for (let q = 0, o = 0; q < n; q++, o += 10) {
        const x0 = x[q], v0 = v[q], f0 = f[q], f1 = g[q]; const x1 = co[o] * x0 + co[o + 1] * v0 + co[o + 4] * f0 + co[o + 5] * f1, v1 = co[o + 2] * x0 + co[o + 3] * v0 + co[o + 6] * f0 + co[o + 7] * f1;
        x[q] = x1; v[q] = v1; f[q] = f1; a[q] = f1 - over[q] - co[o + 8] * v1 - co[o + 9] * x1;   // (the push itself, without what makes up for its steps)
      }
    }
    for (const k of chips) structureChipStep(R, k, u, h);
  }
}
// What the bending adds at a sensor, along its own axes, into out: how fast it turns there, and what that pushes it with
function structureAt(R, P, out) {
  const { n, v, a } = R; let gx = 0, gy = 0, gz = 0, ax = 0, ay = 0, az = 0;
  for (let q = 0, j = 0; q < n; q++, j += 6) { const V = v[q], A = a[q]; ax += P[j] * A; ay += P[j + 1] * A; az += P[j + 2] * A; gx += P[j + 3] * V; gy += P[j + 4] * V; gz += P[j + 5] * V; }
  out[0] = gx; out[1] = gy; out[2] = gz; out[3] = ax; out[4] = ay; out[5] = az; return out;
}
// How a chip is carried by the drone's own motion, this step and the last, along its own axes
function structureCarried(k, dt) {
  const X = sensorSpot(k.c), I = S.contactImpulse, fb = stiffMotion(X, I && { dv: I.dv, dw: m3v(X.R, I.dw) }, dt);
  const w = m3v(X.MtT, X.wb), f = m3v(X.MtT, fb); k.w0 = k.w || w; k.f0 = k.f || f; k.w = w; k.f = f;
}
const STRUCT_AT = new Float64Array(6);
function structureChipStep(R, k, u, h) {
  const m = chipModel(k.T), V = structureAt(R, k.P, STRUCT_AT); if (m.error) { deviceSays(k.st, 'Sensor filter', k.c.name, m.error); return; }
  const A = deviceArena(k.st, m), p = m.at.motion, z = m.at.vibration, { w, f, w0, f0 } = k;
  for (let i = 0; i < 3; i++) { A[p + i] = w0[i] + (w[i] - w0[i]) * u + V[i]; A[p + 3 + i] = f0[i] + (f[i] - f0[i]) * u + V[3 + i]; A[z + i] = V[i]; A[z + 3 + i] = V[3 + i]; }
  if (u === 1 || !k.set) { k.set = true; for (let i = 0; i < m.names.length; i++) A[m.set + i] = partParam(k.c, k.T, m.names[i]); A[m.dt] = h; }
  const why = modelRun(m, k.st, k.st.out ||= {}); if (!deviceSays(k.st, 'Sensor filter', k.c.name, why)) { k.set = false; return; }
  const o = m.out[0][1], q = m.out[1][1], B = k.st.arena, g = k.out.gyro, a = k.out.acc; for (let i = 0; i < 3; i++) { g[i] = B[o + i]; a[i] = B[q + i]; }
}
// What a sensor feels while this is on (sensor-models.js, its probes motion and vibration), along its own axes: what its chip
// let through, or where it has none, all of it as it is that moment
function structureFelt(c) { const P = struct && struct.M && struct.M.sensors.get(c.id), V = P ? structureAt(struct, P, STRUCT_AT) : [0, 0, 0, 0, 0, 0]; return { gyro: [V[0], V[1], V[2]], acc: [V[3], V[4], V[5]] }; }
function structureMotion(c, X, rt, dt) {
  const k = struct && struct.chips.get(c.id), im = rt.contactImpulse; rt.contactImpulse = null;
  if (k && k.st.arena) return { gyro: k.out.gyro.slice(), acc: k.out.acc.slice() };
  const V = structureFelt(c), fb = stiffMotion(X, im, dt); return { gyro: add(m3v(X.MtT, X.wb), V.gyro), acc: add(m3v(X.MtT, fb), V.acc) };
}
// What shakes it at this moment and what rings in it, for a picture of what a sensor feels: its motors { id, hz: turns a second,
// turns: where each one's code puts its lines, in turns }, and its modes { hz, felt: beside the one felt most, of: what bends in it }
function structureMarks() {
  const M = envr.structure && struct && struct.M; if (!M) return null;
  return { motors: [...struct.motors].map(([id, K]) => ({ id, hz: K.Om / (2 * Math.PI), turns: Array.from({ length: K.lines }, (_, i) => K.line[i * 6]) })),
    rings: M.kept.filter(r => !r.stiff).map(r => ({ hz: r.hz, felt: r.felt, of: [...r.share].reduce((a, b) => (b[1] > a[1] ? b : a))[0] })) };
}
const structureVibration = c => struct && struct.chips.get(c.id)?.st.arena ? { gyro: [0, 0, 0], acc: [0, 0, 0] } : structureFelt(c);   // (its filter had the pickup's say in it)
if (typeof module !== 'undefined') module.exports = { structureMarks, armsSet, rodSet, armsSwing, rodSwing, framePlate, armsSpec, rodSection, frameArms, armsMass, padModulus, padOf, beamHz, structureMesh, structureRings, structureModel, structureStep, structureMotion, structureVibration, shakeErrors, chipErrors, symEigen };
