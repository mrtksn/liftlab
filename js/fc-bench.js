'use strict';
// The FC lab's bench (docs/fc-runtime.md): the program on a simulated drone in the browser, before it goes to the
// real one. The drone is the project's `bench` file (its mass, inertia, motors, ESCs, sensors' noise, a rope); the
// program runs on the JavaScript step runner (js/rn-vm.js, the one the ESP32's C runner is checked against) with the
// runtime's rules (fc/rt_core.c): it gets s, knobs and dt each loop, its outputs go out only while not panicked, a trap
// or a number that isn't one stops it. Each step's log() lines and its calls (the trace) are kept; breakpoints on
// lines stop it mid-step.
// Needs js/rn-*.js and js/rt-program.js loaded first.

// The real drone's figures as LiftLab has them (docs/fc-lab.md): edit the project's bench file for another.
const BENCH_DEFAULT = {
  mass: 0.297,                        // [kg]
  inertia: [0.00087, 0.00159, 0.00223],   // [kg m²] about the body's x (forward), y (left), z (up)
  motors: [                           // in the wiring's order: where [m] and which way the propeller turns seen from above
    { name: 'front left', x: 0.085, y: 0.085, spin: 'cw' },
    { name: 'rear left', x: -0.085, y: 0.085, spin: 'ccw' },
    { name: 'rear right', x: -0.085, y: -0.085, spin: 'cw' },
    { name: 'front right', x: 0.085, y: -0.085, spin: 'ccw' },
  ],
  thrustMax: 1.25,                    // [N] a motor's thrust at full throttle
  bend: 0.3,                          // thrust = max × ((1 − bend)·u + bend·u²)
  lag: 0.03,                          // [s] the motor's response
  yawDrag: 0.016,                     // [m] a propeller's turning reaction per newton of thrust
  esc: { min: 1000, max: 2000, armS: 1.0 },   // [µs]; an ESC runs only after armS seconds at its minimum pulse
  imu: [1, 0, 0, 0, 1, 0, 0, 0, 1],   // the chip's axes from the body's (row by row): chip = M · body
  gyroNoise: 0.003, accNoise: 0.05, gyroBias: [0.002, -0.001, 0.0005],   // [rad/s], [m/s²], [rad/s]
  // (c.legs { x, y, h, grip }: it stands on four feet, so far ahead and to the side of the motors' middle and so far below
  // [m], that grip (0.6 of the load); or on legs.feet, [ahead, left, below] each: uneven ones rock; left out, the ground holds it level. With feet: ramp [ahead, left], the wedge it
  // starts on [degrees]. cog [ahead, left]: the weight off the motors' middle [m]. A motor's power: 1, or what it has left)
  baroNoise: 0.32, baroDrift: 0.05,   // [m] one reading's (the GY-87's as measured, 2026-12-16); [m in a second] how it wanders
  boxes: [],                          // what stands on the floor: { x, y, w, d, h } [m], its middle, along x, along y, its height
  mag: null,                          // a compass: { field: [x, y, z] the earth's [µT, the room's axes: x north-ish, z up], noise [µT], hz }
  vbatt: 11.6,                        // [V]
  rope: { on: true, length: 0.4, stiff: 80, damp: 4 },   // [m] from a point on the ground under it: it can't go further (a stretchy rope: N/m, N s/m)
  rate: 1000,                         // [Hz] the loop
};

/* ── the drone ── */
const bq = {
  mul: (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2], a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]],
  norm: q => { const m = Math.hypot(...q) || 1; return q.map(x => x / m); },
  mat: q => { const [w, x, y, z] = q; return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]; },
  euler: (roll, pitch, yaw) => { const cr = Math.cos(roll / 2), sr = Math.sin(roll / 2), cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2), cy = Math.cos(yaw / 2), sy = Math.sin(yaw / 2); return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]; },
};
const m3vb = (M, v) => [M[0] * v[0] + M[1] * v[1] + M[2] * v[2], M[3] * v[0] + M[4] * v[1] + M[5] * v[2], M[6] * v[0] + M[7] * v[1] + M[8] * v[2]];
const m3tvb = (M, v) => [M[0] * v[0] + M[3] * v[1] + M[6] * v[2], M[1] * v[0] + M[4] * v[1] + M[7] * v[2], M[2] * v[0] + M[5] * v[1] + M[8] * v[2]];
let benchSeed = 1;
const benchRand = () => { benchSeed = (benchSeed * 1664525 + 1013904223) >>> 0; return benchSeed / 4294967296; };
const gaussB = () => { let u = 0, v = 0; while (u === 0) u = benchRand(); v = benchRand(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); };

function benchConfig(b) {
  const c = JSON.parse(JSON.stringify(BENCH_DEFAULT));
  const src = typeof b === 'string' ? JSON.parse(b || '{}') : (b || {});
  for (const [k, v] of Object.entries(src)) {
    if (v && typeof v === 'object' && !Array.isArray(v) && c[k] && typeof c[k] === 'object' && !Array.isArray(c[k])) Object.assign(c[k], v); else c[k] = v;
  }
  if (!(c.mass > 0) || !Array.isArray(c.inertia) || c.inertia.length !== 3 || !c.inertia.every(x => x > 0)) throw new Error('bench: mass and inertia [3] must be positive');
  if (!Array.isArray(c.motors) || !c.motors.length || c.motors.length > 16) throw new Error('bench: motors: 1 to 16 of { x, y, spin }');
  for (const m of c.motors) { if (!Number.isFinite(m.x) || !Number.isFinite(m.y)) throw new Error('bench: each motor needs x and y [m]'); m.s = m.spin === 'ccw' ? -1 : 1; }
  if (!Array.isArray(c.imu) || c.imu.length !== 9) throw new Error('bench: imu is a 3×3 matrix, row by row');
  return c;
}

class BenchDrone {
  constructor(cfg) { this.cfg = cfg; this.reset(); }
  reset() {
    const n = this.cfg.motors.length;
    this.p = [0, 0, 0]; this.v = [0, 0, 0]; this.q = [1, 0, 0, 0]; this.w = [0, 0, 0]; this.a = [0, 0, 0];
    this.T = new Array(n).fill(0); this.escArm = new Array(n).fill(0); this.us = new Array(n).fill(0);
    this.t = 0; this.baroT = 0; this.baroOff = 0; this.seed2 = 7; this.baro = null; this.baroNew = 0; this.ropeTaut = 0;
    this.flowT = -1; this.flow = new Array(12).fill(0); this.saw = [0, 0, 0]; this.grew = this.zoom = 0;
    this.magT = -1; this.mag = null; this.magAdd = [0, 0, 0];   // (magAdd: a disturbance in the drone's axes [µT], for tests)
    benchSeed = 1; this.load = 0; if (this.cfg.legs) this.stand();
  }
  // (the barometer's wander and the camera's growth have their own noise: the other sensors' stays as it was without them)
  gauss2() { const r = () => (this.seed2 = ((this.seed2 ?? 7) * 1664525 + 1013904223) >>> 0) / 4294967296; return Math.sqrt(-2 * Math.log(r() + 1e-10)) * Math.cos(2 * Math.PI * r()); }
  // The floor's height at a place: the top of a box there, else 0
  floor(x, y) { let h = 0; for (const b of this.cfg.boxes || []) if (Math.abs(x - b.x) <= b.w / 2 && Math.abs(y - b.y) <= b.d / 2) h = Math.max(h, b.h); return h; }
  // Its feet [m, from the weight's middle] and the motors seen from there: the weight sits c.cog [ahead, left] of the motors' middle
  feet() { const c = this.cfg, L = c.legs, o = c.cog || [0, 0]; return (L.feet || [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([a, b]) => [a * L.x, b * L.y, L.h])).map(([x, y, h]) => [x - o[0], y - o[1], -h]); }
  // The ground under a foot: the boxes, or the wedge it starts on (c.ramp [ahead, left], degrees it rises that way; 0.3 m
  // across, its lowest corner on the floor)
  ground(x, y) {
    const r = this.cfg.ramp, h = this.floor(x, y); if (!r || Math.abs(x) > 0.15 || Math.abs(y) > 0.15) return h;
    const a = Math.tan(r[0] / 57.29578), b = Math.tan(r[1] / 57.29578); return Math.max(h, 0.15 * (Math.abs(a) + Math.abs(b)) + a * x + b * y);
  }
  // Set down on its feet, along the ramp
  stand() {
    const r = this.cfg.ramp || [0, 0]; this.q = bq.norm(bq.euler(Math.atan(Math.tan(r[1] / 57.29578)), -Math.atan(Math.tan(r[0] / 57.29578)), 0));
    const R = bq.mat(this.q), low = this.feet().map(f => { const a = m3vb(R, f); return this.ground(a[0], a[1]) - a[2]; });
    this.p[2] = Math.max(...low); this.grip = this.feet().map(() => null);
    if (this.cfg.legs.feet && !this.settled) {   // (uneven ones: it comes to rest on some of them, before anything starts)
      this.settled = true; for (let i = 0; i < 3000; i++) { this.step([], 0.001); if (i < 2000) this.w = this.w.map(x => 0.98 * x); }
      const { q, p } = this; this.reset(); this.settled = false; this.q = q; this.p = [0, 0, p[2]];
    }
  }
  // What the ground does to its feet (c.legs): a stiff spring under each that touches, and grip up to c.legs.grip of the
  // load. Adds to acc and tau: it tips about the feet that still stand while the others are off the ground.
  stands(R, acc, tau) {
    const c = this.cfg, k = 1500, kd = 20, kt = 1500, mu = c.legs.grip ?? 0.6; this.load = 0;
    this.feet().forEach((f, i) => {
      const at = m3vb(R, f), wr = m3vb(R, [this.w[1] * f[2] - this.w[2] * f[1], this.w[2] * f[0] - this.w[0] * f[2], this.w[0] * f[1] - this.w[1] * f[0]]);
      const x = [this.p[0] + at[0], this.p[1] + at[1], this.p[2] + at[2]], v = [this.v[0] + wr[0], this.v[1] + wr[1], this.v[2] + wr[2]];
      const deep = this.ground(x[0], x[1]) - x[2]; if (deep <= 0) { this.grip[i] = null; return; }
      const N = Math.max(0, k * deep - kd * v[2]); this.load += N;
      // (grip: it holds where it stands, and slides once that takes more than the load allows)
      const g = this.grip[i] || (this.grip[i] = [x[0], x[1]]); const F = [-kt * (x[0] - g[0]) - 8 * v[0], -kt * (x[1] - g[1]) - 8 * v[1], N];
      const pull = Math.hypot(F[0], F[1]); if (pull > mu * N) { const s = mu * N / pull; F[0] *= s; F[1] *= s; g[0] = x[0] + F[0] / kt; g[1] = x[1] + F[1] / kt; }
      for (let j = 0; j < 3; j++) acc[j] += F[j] / c.mass;
      const b = m3tvb(R, F); tau[0] += f[1] * b[2] - f[2] * b[1]; tau[1] += f[2] * b[0] - f[0] * b[2]; tau[2] += f[0] * b[1] - f[1] * b[0];
    });
  }
  // Where the camera and the rangefinder look: how far along the beam straight out of its belly to what is there [m]
  beam(R) {
    const p = this.p, top = p[2] / Math.max(0.1, R[8]); let far = top;
    for (const b of this.cfg.boxes || []) {
      const t = (p[2] - b.h) / Math.max(0.1, R[8]); if (t < 0) continue;
      if (Math.abs(p[0] - R[2] * t - b.x) <= b.w / 2 && Math.abs(p[1] - R[5] * t - b.y) <= b.d / 2) far = Math.min(far, t);
    }
    return far;
  }
  // The outputs for this step (µs per channel; missing: no pulse), then dt of physics.
  step(us, dt) {
    const c = this.cfg, g = 9.81, n = c.motors.length;
    let F = 0; const tau = [0, 0, 0], cog = c.cog || [0, 0];
    for (let i = 0; i < n; i++) {
      const u0 = us[i]; this.us[i] = u0 ?? 0;
      // an ESC runs once it has had its minimum pulse for armS (and forgets that without pulses)
      if (u0 == null || !(u0 >= 500)) this.escArm[i] = 0;
      else if (u0 <= c.esc.min + 25) this.escArm[i] += dt;
      const armed = this.escArm[i] >= c.esc.armS;
      const u = armed ? Math.min(1, Math.max(0, (u0 - c.esc.min) / (c.esc.max - c.esc.min))) : 0;
      const Tw = c.thrustMax * (c.motors[i].power ?? 1) * ((1 - c.bend) * u + c.bend * u * u);
      this.T[i] += (Tw - this.T[i]) * Math.min(1, dt / c.lag);
      const m = c.motors[i], T = this.T[i];
      F += T; tau[0] += (m.y - cog[1]) * T; tau[1] -= (m.x - cog[0]) * T; tau[2] += m.s * c.yawDrag * T;
    }
    const push = [0, 0, 0]; if (c.legs) this.stands(bq.mat(this.q), push, tau);
    const J = c.inertia, w = this.w;
    const Jw = [J[0] * w[0], J[1] * w[1], J[2] * w[2]];
    const gyro = [w[1] * Jw[2] - w[2] * Jw[1], w[2] * Jw[0] - w[0] * Jw[2], w[0] * Jw[1] - w[1] * Jw[0]];
    for (let k = 0; k < 3; k++) this.w[k] += (tau[k] - gyro[k] - 0.0004 * w[k]) / J[k] * dt;
    this.q = bq.norm(this.q.map((x, i) => x + 0.5 * bq.mul(this.q, [0, ...this.w])[i] * dt));
    const R = bq.mat(this.q), up = m3vb(R, [0, 0, F / c.mass]);
    const acc = [up[0] - 0.1 * this.v[0] / c.mass, up[1] - 0.1 * this.v[1] / c.mass, up[2] - g - 0.1 * this.v[2] / c.mass];
    for (let k = 0; k < 3; k++) acc[k] += push[k];
    // the rope: from the ground under where it started, no further than its length
    this.ropeTaut = 0;
    if (c.rope && c.rope.on) {
      const d = Math.hypot(...this.p), L = c.rope.length;
      if (d > L) {
        const u = this.p.map(x => x / d), vr = this.v[0] * u[0] + this.v[1] * u[1] + this.v[2] * u[2];
        const f = c.rope.stiff * (d - L) + c.rope.damp * vr;   // (it pulls, it never pushes)
        if (f <= 0) { this.ropeTaut = 0; } else
        { for (let k = 0; k < 3; k++) acc[k] -= f * u[k] / c.mass; this.ropeTaut = 1; }
      }
    }
    const v0 = this.v.slice();
    for (let k = 0; k < 3; k++) { this.v[k] += acc[k] * dt; this.p[k] += this.v[k] * dt; }
    // the ground: it stands on it, level, until the thrust lifts it (with c.legs: on its feet, above)
    const floor = this.floor(this.p[0], this.p[1]);
    if (!c.legs && this.p[2] <= floor) {
      this.p[2] = floor; if (this.v[2] < 0) this.v[2] = 0;
      if (F < c.mass * g) {
        this.v[0] *= 1 - Math.min(1, 20 * dt); this.v[1] *= 1 - Math.min(1, 20 * dt);
        const yaw = Math.atan2(R[3], R[0]); this.q = bq.euler(0, 0, yaw); this.w = [0, 0, 0];
      }
    }
    this.a = this.v.map((x, k) => (x - v0[k]) / dt);
    this.t += dt;
    // what the camera sees go by (sensors): a frame's flow is how far the picture moved since the one before
    const seen = m3tvb(R, this.v), far = Math.max(0.05, this.beam(R));
    this.saw[0] += (this.w[1] - seen[0] / far) * dt; this.saw[1] += (-this.w[0] - seen[1] / far) * dt; this.saw[2] += dt; this.grew += (0.5 * (seen[0] * R[6] + seen[1] * R[7]) - seen[2] * R[8]) / (far * Math.max(0.1, R[8])) * dt;   // (the floor is level: leaning, its far side is further, and gliding over it grows the picture too)
    this.baroNew = 0;
    if (this.t - this.baroT >= 0.04) { this.baroT = this.t; this.baroOff += (c.baroDrift || 0) * 0.2 * this.gauss2(); this.baro = 100 + this.p[2] + this.baroOff + c.baroNoise * gaussB(); this.baroNew = 1; }
  }
  // s, as the runtime fills it (fc/rt_core.c fill_s): the chip's axes
  sensors(panic, outputs) {
    const c = this.cfg, R = bq.mat(this.q);
    const body = m3tvb(R, [this.a[0], this.a[1], this.a[2] + 9.81]);
    const gyro = m3vb(c.imu, this.w.map((x, k) => x + c.gyroBias[k] + c.gyroNoise * gaussB()));
    const acc = m3vb(c.imu, body.map(x => x + c.accNoise * gaussB()));
    // A downward-facing camera at the hub, 30 frames a second: its flow is the mean since the last frame, rotation
    // included. It needs the rangefinder's
    // distance, which reads from flow.minRange (0.05 m unless the bench says; the real drone's ToF from about 0.5 m)
    // to 2.5 m.
    if (this.t - this.flowT >= 1 / 30) {
      this.flowT = this.t;
      const range = this.beam(R);
      const saw = this.saw[2] > 0 ? this.saw : [0, 0, 1];
      this.saw = [0, 0, 0]; this.zoom = saw[2] ? this.grew / saw[2] + (c.zoomNoise ?? 0.03) * this.gauss2() : 0; this.grew = 0;
      this.flow = c.flow && range >= (c.flow.minRange ?? 0.05) && range <= 2.5 && R[8] > 0
        ? [1, this.t, saw[0] / saw[2] + (c.flow.creep?.[0] || 0), saw[1] / saw[2] + (c.flow.creep?.[1] || 0), ...gyro, 0, 0, 0, range, c.flow.quality ?? 1]
        : new Array(12).fill(0);
    }
    // The compass, as the flight controller gives it: the drone's axes [µT], hz times a second (between, the last one)
    if (c.mag && this.t - this.magT >= 1 / (c.mag.hz || 10)) {
      this.magT = this.t;
      this.mag = m3tvb(R, c.mag.field).map((x, k) => x + this.magAdd[k] + (c.mag.noise || 0) * gaussB());
    }
    return [this.t, ...gyro, ...acc, 1, ...(this.mag ? [1, ...this.mag] : [0, 0, 0, 0]), this.baro != null ? 1 : 0, this.baro ?? 0, this.baroNew, 0, 0, c.vbatt, panic ? 1 : 0, 0, outputs, ...this.flow];
  }
  attitude() { const R = bq.mat(this.q); return { roll: Math.atan2(R[7], R[8]), pitch: -Math.asin(Math.max(-1, Math.min(1, R[6]))), yaw: Math.atan2(R[3], R[0]) }; }
}

/* ── lines: which step each line of a file starts at ── */
function benchLines(C, files, key = 'tick') {
  const P = key === 'pi' ? C.pi.P : C.P, f = P.fns[key], lineAt = {};
  for (const [name, src] of Object.entries(files)) { const nl = [0]; for (let i = 0; i < src.length; i++) if (src[i] === '\n') nl.push(i + 1); lineAt[name] = nl; }
  const line = (file, pos) => { const nl = lineAt[file]; if (!nl || pos == null) return null; let lo = 0, hi = nl.length - 1; while (lo < hi) { const m = (lo + hi + 1) >> 1; if (nl[m] <= pos) lo = m; else hi = m - 1; } return lo + 1; };
  const at = new Map(), starts = new Map();   // pc → { file, line }; "file:line" → [pcs where it starts]
  let prev = '';
  for (let pc = f.entry; pc < f.end; pc += 1 + RN_OPS[P.code[pc]][1].length) {
    const file = P.fileAt.get(pc), l = line(file, P.posAt.get(pc));
    if (l == null) continue;
    at.set(pc, { file, line: l });
    const k = file + ':' + l;
    if (k !== prev) { if (!starts.has(k)) starts.set(k, []); starts.get(k).push(pc); }
    prev = k;
  }
  return { at, starts, line };
}

/* ── the program, with the runtime's rules ── */
const benchNumbers = (A, at, n) => { const o = new Array(n); for (let i = 0; i < n; i++) o[i] = A[at + i]; return o; };
class BenchRun {
  // key: 'tick' (the flight controller's) or 'pi' (the Pi's)
  constructor(C, files, key = 'tick') {
    this.C = C; this.key = key; this.P = key === 'pi' ? C.pi.P : C.P; this.f = this.P.fns[key]; this.A = rnArena(this.P); this.lines = benchLines(C, files, key);
    this.more = key === 'pi' && tsize(this.f.args[1].t) > RT_PI_S_BASE + RT_SHOW_MAX; this.around = this.more && tsize(this.f.args[1].t) > RT_PI_S_BASE + RT_SHOW_MAX + RT_PI_S_MORE;
    this.nKnobs = tsize(this.f.args[2].t); this.nShow = key === 'pi' ? C.panel.pi.show.length : C.panel.show.length;
    this.list = key === 'pi' ? rtPiOutList(C.panel) : RT_OUT_MAX;   // (the size of its out list)
    this.stopped = 0; this.paused = null; this.rec = null;
    this.traces = true;   // (false: log and mark only, for the tests: a step's traces are most of its work)
    this.P.dbg = (kind, site, A, tbl, n, steps) => {
      if (kind === 'trace' && !this.traces) return;
      const vals = []; for (let k = 0; k < n / 2; k++) { const a = A[tbl + 2 * k], m = A[tbl + 2 * k + 1]; vals.push(A.slice(a, a + m)); }
      if (this.rec) this.rec.push({ kind: kind === 'log' ? 0 : kind === 'trace' ? 1 : 2, site, steps, vals });
    };
  }
  restart() { this.A = rnArena(this.P); this.stopped = 0; this.paused = null; }
  // Write the inputs, run (or go on from a breakpoint). Returns 'paused', or { out, show, panic } or { error }.
  run(s, knobs, dt, rec) {
    const A = this.A, f = this.f;
    if (!this.paused) {
      { const n = tsize(f.args[1].t), v = s.slice(0, n); while (v.length < n) v.push(0); A.set(v, f.args[1].addr); }   // (what the bench doesn't have, s.dev: null)
      for (let i = 0; i < this.nKnobs; i++) A[f.args[2].addr + i] = knobs[i] ?? 0;
      A[f.args[3].addr] = dt;
      this.rec = rec;
    }
    let r;
    try { r = rnRun(this.P, A, this.key, null, this.paused ? this.paused : undefined); }
    catch (e) { this.paused = null; return { error: e.message, pc: e.pc }; }
    if (r < 0) { this.paused = this.P.paused; return 'paused'; }
    this.paused = null; this.steps = r;
    const ra = f.ret.addr, len = A[ra];
    if (!(len >= 0) || len > this.list) return { error: 'out has more values than outputs' };
    const out = benchNumbers(A, ra + 1, len);
    if (out.some(x => !Number.isFinite(x))) return { error: 'an output that isn\'t a finite number' };
    const show = benchNumbers(A, ra + 1 + this.list, this.nShow), panic = A[ra + 1 + this.list + this.nShow];
    if (!Number.isFinite(panic)) return { error: 'panic isn\'t a number' };
    return { out, show, panic: panic !== 0 };
  }
  // tick's memory as the program has it: { name: value }
  memory() {
    const o = {};
    for (const st of this.f.state) { if (!this.A[st.flag]) continue; o[st.name] = st.t ? rtValue(st.t, this.A, st.addr) : null; }
    return o;
  }
}

/* ── the bench: the drone and the program, step by step ── */
const BENCH_HB = 0.5;   // [s] no knobs this long: the runtimes panic (rt_hb, pi_rt.h PI_RT_HB)
class FcBench {
  constructor(cfg) { this.cfg = cfg; this.drone = new BenchDrone(cfg); this.run = null; this.reset(); }
  reset() {
    this.drone.reset(); this.step = 0; this.panic = true; this.why = 'the bench: Ready, motors stopped until you press Run';
    this.out = []; this.sent = this.safe(); this.show = []; this.logs = []; this.traces = [];
    this.knobs = []; this.pageT = this.fcT = 0;
    this.cur = null; if (this.run) this.run.restart();
    this.piReset();
  }
  // A base's advice, as dfb_pi's `space` takes it: fix [x, y, z, sure], floor [[x, y, z], …]
  space({ fix, floor }) { if (fix) this.fix = fix; if (floor) this.tiles.push(...floor); }
  // The Pi's program: its state, as the Pi's runtime keeps it (runner/pi/pi_rt.h)
  piReset() {
    this.fix = null; this.tiles = [];
    const L = this.piRun ? this.piRun.C.pi.layout : null;
    this.pi = { panic: true, why: this.piRun ? 'program loaded: Ready until you press Run' : 'no program', next: 0, step: 0, flowT: -1,
                out: L ? L.sets.map(x => x.safe) : [], show: [], stopped: 0 };
    if (this.piRun) this.piRun.restart();
  }
  safe() {
    const esc = this.cfg.esc;
    return this.cfg.motors.map(() => esc.stop > 0 ? esc.stop : esc.min);
  }
  load(C, files) {
    this.run = new BenchRun(C, files); this.why = 'program loaded (fresh memory)';
    this.piRun = C.pi ? new BenchRun(C, files, 'pi') : null; this.piReset();
  }
  ctl(cmd) {
    const P = this.pi;
    if (cmd === 'panic') { if (!this.panic) { this.panic = true; this.why = 'panic: from the IDE'; } if (!P.panic) { P.panic = true; P.why = 'panic: from the IDE'; } }
    else if (cmd === 'clear') {
      if (!this.run) this.why = 'still panicked: no program';
      else if (this.run.stopped) this.why = 'still panicked: the program stopped (restart it)';
      else { this.panic = false; this.why = 'cleared: the program\'s outputs go out'; }
      if (this.piRun) { if (P.stopped) P.why = 'still panicked: the program stopped (restart it)'; else { P.panic = false; P.why = 'cleared: its values go to the flight controller'; } }
    } else if (cmd === 'restart') {
      if (this.run) { this.run.restart(); this.why = 'restarted from a fresh memory'; }
      if (this.piRun) { this.piRun.restart(); P.stopped = 0; P.why = 'restarted from a fresh memory'; }
    }
  }
  // One step of the Pi's program, when it's due: what it gets (rt_core.c fill_pi), what it sets.
  piTick(knobs) {
    const R = this.piRun, P = this.pi, L = R.C.pi.layout, d = this.drone;
    if (d.t + 1e-9 < P.next) return;
    const dt = 1 / L.hz; P.next = (P.next || d.t) + dt; P.step++;
    // (its program stopped in flight: its frames go on, for the ESP32 to come down by itself: pi_rt.h PI_RT_DOWN)
    if (this.covering()) P.air = true;
    else if (!P.panic && !P.stopped) P.air = false;
    if (P.stopped) return;
    const f = d.flow, s0 = this.cur.s, fresh = f[0] && f[1] !== P.flowT;
    if (f[0]) P.flowT = f[1];
    const flow = f[0] ? [1, f[2], f[3], f[10], f[11], f[7], f[8], f[9], d.t - f[1], fresh ? 1 : 0] : new Array(10).fill(0);
    const fcShow = R.C.panel.show.map((_, i) => this.show[i] ?? 0);
    // the page quiet (tick(null)): as pi_rt.h, the program flies on without it while it says it flies (cover), the
    // sticks let go; else half a second of it panics
    const age = d.t - this.pageT, cover = this.covering();
    if (!cover && age > BENCH_HB && !P.panic) { P.panic = true; P.why = 'panic: the knobs stopped coming'; P.out = L.sets.map(x => x.safe); }
    if (cover && age > 0.3) for (const x of L.cover.rest) this.knobs[x.index] = x.value;
    knobs = this.knobs;
    const s = [d.t, age, P.panic ? 1 : 0, ...flow, f[0] ? 1 : 0, f[0] ? f[10] : 0,
               0, this.panic ? 1 : 0, this.panic || !this.run || this.run.stopped ? 0 : 1, ...s0.slice(1, 4), ...s0.slice(4, 7), ...fcShow];
    if (R.more) {   // (zoom, and what a base sent: space_in.h)
      const fix = this.fix, tile = this.tiles.shift(); this.fix = null;
      s.push(...new Array(RT_SHOW_MAX - fcShow.length).fill(0), f[0] ? 1 : 0, f[0] ? d.zoom : 0, ...(fix ? [1, ...fix] : [0, 0, 0, 0, 0]), ...(tile ? [1, ...tile] : [0, 0, 0, 0]));
      if (R.around) { const n = this.near ? this.near.step(P.show || [], d.t) : null; s.push(...(n ? [1, ...n] : new Array(RT_PI_S_NEAR).fill(0))); }   // (near.js)
    }
    const recs = [], res = R.run(s, knobs, dt, recs);
    if (res === 'paused') { R.paused = null; return; }   // (breakpoints stop the flight controller's program only)
    for (const r of recs) if (r.kind === 0) this.logs.push({ step: P.step, t: d.t, site: r.site, vals: r.vals, pi: true });
    if (res.error) { P.stopped = 1; P.panic = true; P.why = 'stopped: ' + res.error; P.out = L.sets.map(x => x.safe); return; }
    P.show = res.show;
    if (res.panic && !P.panic) { P.panic = true; P.why = 'panic: the program asked'; if (!this.panic) { this.panic = true; this.why = 'panic: the Pi\'s program asked'; } }
    P.out = L.sets.map((x, i) => !P.panic && i < res.out.length ? Math.min(x.hi, Math.max(x.lo, res.out[i])) : x.safe);
  }
  // Whether the Pi's program flies on without the page now (pi_rt.h pi_rt_cover)
  covering() {
    const P = this.pi, c = this.piRun && this.piRun.C.pi.layout.cover;
    return !!c && !P.panic && !P.stopped && (!c.seconds || this.drone.t - this.pageT <= c.seconds) && c.is.includes(P.show[c.at]);
  }
  // Whether the ESP32's program flies on without the link (rt_core.c flies)
  fcCovers() {
    const c = this.piRun && this.piRun.C.pi.layout.fc;
    return !!c && !!this.run && !this.run.stopped && this.drone.t - this.fcT < 120 && c.is.includes(this.show[c.at]);
  }
  // One loop (or the rest of one, from a breakpoint). knobs: the page's, or null: nothing from the page (the link gone). Returns 'paused' if it stopped at a breakpoint.
  tick(knobs) {
    const c = this.cfg, dt = 1 / c.rate, R = this.run;
    if (!this.cur) {
      this.step++;
      const t = this.drone.t;
      if (knobs) { this.knobs = Array.from(knobs); this.pageT = t; if (!this.piOff) this.fcT = t; }
      else if (this.piRun && !this.piOff && (t - this.pageT < 0.15 || this.covering() || this.pi.air)) this.fcT = t;   // (the Pi's own frames go on)
      if (t - this.fcT > BENCH_HB && !this.panic && !this.fcCovers()) { this.panic = true; this.why = 'panic: the knobs stopped coming'; }
      this.cur = { step: this.step, t: this.drone.t, recs: [], s: this.drone.sensors(this.panic, c.motors.length) };
      this.cur.s[19] = Math.max(this.cur.s[19], t - this.fcT);   // (s.linkAge)
    }
    let res = null;
    knobs = this.knobs;
    if (this.piRun && !this.piOff && !this.cur.piDone) {   // the Pi first: what it sets goes into the knobs (dfb_pi puts them into the frames it relays)
      this.piTick(knobs); this.cur.piDone = true;
    }
    if (this.piRun) { knobs = knobs.slice(); this.piRun.C.pi.layout.sets.forEach((x, i) => { knobs[x.index] = this.pi.out[i]; }); }
    if (R && !R.stopped) {
      res = R.run(this.cur.s, knobs, dt, this.cur.recs);
      if (res === 'paused') return 'paused';
      if (res.error) { R.stopped = 1; this.panic = true; this.why = 'stopped: ' + res.error; this.stopAt = res.pc != null ? R.lines.at.get(res.pc) : null; }
      else { this.show = res.show; this.out = res.out; if (res.panic && !this.panic) { this.panic = true; this.why = 'panic: the program asked'; } }
    }
    const safe = this.safe();
    this.sent = safe.map((s, i) => (!this.panic && res && !res.error && i < res.out.length) ? Math.min(2480, Math.max(500, res.out[i])) : s);
    const cur = this.cur; cur.out = this.sent.slice(); cur.show = this.show.slice(); cur.panic = this.panic; this.cur = null;
    this.traces.push(cur); if (this.traces.length > 600) this.traces.shift();
    for (const r of cur.recs) if (r.kind === 0) this.logs.push({ step: cur.step, t: cur.t, site: r.site, vals: r.vals });
    if (cur.recs.some(r => r.kind === 2)) this.marked = cur.step;
    this.drone.step(this.sent, dt);
    return cur;
  }
  // Breakpoints: { 'file:line': true } → the steps they start at
  setBreaks(lines) {
    if (!this.run) return;
    const S = new Set(); for (const k of Object.keys(lines)) for (const pc of this.run.lines.starts.get(k) || []) S.add(pc);
    this.breaks = S; this.run.P.brk = S.size ? S : undefined;
  }
  // Every line start: for stepping a line at a time.
  stepLines() { const S = new Set(); for (const pcs of this.run.lines.starts.values()) for (const pc of pcs) S.add(pc); return S; }
  where() { const p = this.run && this.run.paused; return p ? this.run.lines.at.get(p.pc) : null; }
}

if (typeof module !== 'undefined') module.exports = { BENCH_DEFAULT, benchConfig, BenchDrone, BenchRun, FcBench, benchLines };
