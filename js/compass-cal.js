'use strict';
// The compass's calibration, the maths and the judging (compass-cal-ui.js shows it; Computers → Calibration).
//
// The drone is turned one whole turn flat on a table, disarmed, props off. Turning about the vertical, the earth's field
// turns the other way in the drone's axes: its readings go round a circle (an ellipse, if something soft-iron bends it).
//   - Its centre is what the drone itself adds (the motors' magnets, steel, the board: hard iron): taken off as
//     mag_bias.
//   - The way it faces is up as the compass sees it. The gyro knows the axis it turned about, in the drone's axes (the
//     IMU's mount), so the angle between them is the compass mounted tilted against the design's mount: put right in
//     its mount. (The gyro's axis and not the accelerometer: on a table that isn't level the drone turns about the
//     table's up, and gravity in its axes wobbles round it.) (How
//     it is turned about the vertical changes nothing: the flight program takes its heading from the start.)
//   - An ellipse's two widths, when the compass's own axes lie along the drone's: its gains (mag_scale).
// The gyro says which way and how far it turned: the circle's side follows from that, and the compass's headings after
// the calibration are checked against the gyro's.
//
// Readings come from the drone's telemetry: the compass as the ESP32 gives it (its mag_matrix, mag_bias, mag_scale
// applied: the design's, which must be on the drone), the gyro and the accelerometer in the IMU chip's axes.

const CompassCal = (() => {
  const D = (typeof LL_DEFAULTS !== 'undefined' ? LL_DEFAULTS : require('./defaults-data.js')).settings.calibration.compass;   // (defaults/settings.json)
  const BINS = D.bins;            // the turn in that many slices, each with READINGS readings at least
  const READINGS = D.readings;
  const FLAT = D.flat;            // tilted further than this from how it stands [°]: lifted, not counted
  const AGREE = D.agree;          // its headings and the gyro's further apart than this [°] (rms): not to be trusted
  const FIELD = D.field;          // a level field under this [µT]: steel too near, or no compass
  const SCALE_OFF = D.scaleOff;   // gains further off than this: something moved near it, not the compass
  const TILTED = D.tilted;        // a mount tilted further than this [°] against the design: the design is wrong, said

  const v3 = (M, v) => [M[0] * v[0] + M[1] * v[1] + M[2] * v[2], M[3] * v[0] + M[4] * v[1] + M[5] * v[2], M[6] * v[0] + M[7] * v[1] + M[8] * v[2]];
  const T = M => [M[0], M[3], M[6], M[1], M[4], M[7], M[2], M[5], M[8]];
  const mm = (A, B) => { const C = []; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C.push(A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j]); return C; };
  const dt3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cr3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const len = a => Math.hypot(a[0], a[1], a[2]);
  const un = a => { const n = len(a); return n > 1e-12 ? a.map(x => x / n) : [0, 0, 1]; };
  const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
  const deg = r => r * 180 / Math.PI;

  // A run: imu (the IMU's mount: chip → drone)
  const start = imu => ({ imu, t: -1, h: 0, up: null, axis: [0, 0, 0], upN: 0, last: null, pts: [], bins: new Array(BINS).fill(0), lifted: 0 });
  // One telemetry record: { t [s], gyro [rad/s] and acc [m/s²] in the chip's axes, mag [µT] in the drone's or null }
  function feed(R, s) {
    const w = v3(R.imu, s.gyro), a = v3(R.imu, s.acc), dt = R.t < 0 ? 0 : Math.min(0.1, Math.max(0, s.t - R.t)); R.t = s.t;
    if (!R.up && len(a) > 5) R.up = un(a);   // (how it stands, the first reading)
    if (!R.up) return;
    const tilt = deg(Math.acos(Math.max(-1, Math.min(1, dt3(un(a), R.up)))));
    const flat = tilt < FLAT && Math.abs(len(a) - 9.81) < 1.5;
    R.h += dt3(w, R.up) * dt;                // the gyro's heading, + left
    if (!flat) { R.lifted++; return; }
    const sg = Math.sign(dt3(w, R.up)); R.axis = R.axis.map((x, i) => x + sg * w[i] * dt); R.upN++;
    const m = s.mag; if (!m || !m.every(Number.isFinite) || len(m) < 1) return;
    if (R.last && m.every((x, i) => x === R.last[i])) return;   // (the same reading again: telemetry comes faster than the compass)
    R.last = m.slice();
    R.pts.push({ m: m.slice(), h: R.h });
    const b = Math.floor(((R.h / (2 * Math.PI)) % 1 + 1) % 1 * BINS); R.bins[Math.min(BINS - 1, b)]++;
  }
  // How far it is: the share of the turn covered (0–1), the turn so far [°], the readings
  const progress = R => ({ covered: R.bins.filter(n => n >= READINGS).length / BINS, turned: deg(R.h), readings: R.pts.length, lifted: R.lifted });
  const done = R => R.bins.every(n => n >= READINGS);

  let fitRun = null;   // (the run solve fits: its gyro's headings)
  // Least squares: rows of [x…] = y
  function lsq(rows, ys) {
    const n = rows[0].length, A = Array.from({ length: n }, () => new Array(n + 1).fill(0));
    rows.forEach((r, k) => { for (let i = 0; i < n; i++) { for (let j = 0; j < n; j++) A[i][j] += r[i] * r[j]; A[i][n] += r[i] * ys[k]; } });
    for (let c = 0; c < n; c++) {
      let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
      [A[c], A[p]] = [A[p], A[c]]; if (Math.abs(A[c][c]) < 1e-12) return null;
      for (let r = 0; r < n; r++) if (r !== c) { const f = A[r][c] / A[c][c]; for (let j = c; j <= n; j++) A[r][j] -= f * A[c][j]; }
    }
    return A.map((r, i) => r[n] / r[i]);
  }
  // The heading a field m [drone axes] gives, standing with up u: as the flight program has it (+ left)
  const heading = (m, u) => -Math.atan2(u[2] * m[1] - u[1] * m[2], m[0] - u[0] * dt3(u, m));
  // How far a set of headings is from the gyro's, the constant between them taken out: rms [°]
  function against(R, hs) {
    let s = 0, c = 0; hs.forEach((x, i) => { const e = wrap(x - R.pts[i].h); s += Math.sin(e); c += Math.cos(e); });
    const off = Math.atan2(s, c);
    return deg(Math.sqrt(hs.reduce((t, x, i) => t + wrap(x - R.pts[i].h - off) ** 2, 0) / hs.length));
  }

  // The result: what the drone adds, how the compass is tilted, its gains; or { why } (not good enough). old: what the
  // ESP32 has now { matrix (raw → drone), bias, scale (raw) }.
  function solve(R, old) {
    if (!done(R) || R.upN < 10) return { why: 'not a whole turn yet' };
    fitRun = R;
    const P = R.pts, u = un(R.axis), M = old.matrix;   // (u: the turn's axis, the gyro's: up for the drone where it stands)
    // what the ESP32 gives (read with old) once it has st: fix · M · ((raw − bias) ⊙ scale)
    const through = (st, m) => { const raw = v3(T(M), m).map((x, i) => x / old.scale[i] + old.bias[i]); return v3(st.matrix, raw.map((x, i) => (x - st.bias[i]) * st.scale[i])); };
    const f1 = fit(P.map(p => p.m)); if (f1.why) return f1;
    // the gains, along the circle's two widths, onto the compass's own axes when those lie along them
    const gx = f1.r / f1.rx, gy = f1.r / f1.ry, rawOf = e => { const v = v3(T(M), e); return [0, 1, 2].find(j => Math.abs(v[j]) > 0.97); };
    const jx = rawOf(f1.e1), jy = rawOf(f1.e2), off = Math.max(Math.abs(gx - 1), Math.abs(gy - 1));
    const gains = jx != null && jy != null && jx !== jy && off <= SCALE_OFF;
    const scale = old.scale.slice(); if (gains) { scale[jx] *= gx; scale[jy] *= gy; }
    const st1 = { matrix: M, scale, bias: old.bias.map((x, i) => x + v3(T(M), f1.centre)[i] / old.scale[i]) };
    // again, as it reads with those: which way it faces now, what is left of the centre
    const f2 = fit(P.map(p => through(st1, p.m))); if (f2.why) return f2;
    const a = f2.a, tilt = deg(Math.acos(Math.max(-1, Math.min(1, dt3(a, u)))));
    // the tilt put right: the least turn from a to u (upside down exactly: half a turn about the front)
    const ax0 = cr3(a, u), flip = len(ax0) < 1e-6 && dt3(a, u) < 0, s = len(ax0), c = dt3(a, u);
    const fix = flip ? (() => { const [x, y, z] = f2.e1; return [2 * x * x - 1, 2 * x * y, 2 * x * z, 2 * y * x, 2 * y * y - 1, 2 * y * z, 2 * z * x, 2 * z * y, 2 * z * z - 1]; })()
      : s < 1e-9 ? [1, 0, 0, 0, 1, 0, 0, 0, 1] : (() => { const [x, y, z] = ax0.map(v => v / s), C = 1 - c;
      return [c + x * x * C, x * y * C - z * s, x * z * C + y * s, y * x * C + z * s, c + y * y * C, y * z * C - x * s, z * x * C - y * s, z * y * C + x * s, c + z * z * C]; })();
    const st = { matrix: mm(fix, M), scale, bias: st1.bias.map((x, i) => x + v3(T(M), f2.centre)[i] / scale[i]) };
    const before = against(R, P.map(p => heading(p.m, u))), after = against(R, P.map(p => heading(through(st, p.m), u)));
    const res = { ...st, tilt, centre: f1.centre, field: f1.r, ellipse: Math.max(f1.rx, f1.ry) / Math.min(f1.rx, f1.ry) - 1, gains, before, after, readings: P.length };
    if (f1.r < FIELD) return { ...res, why: `the level field is only ${f1.r.toFixed(1)} µT: steel too near it, or it reads wrongly` };
    if (off > SCALE_OFF) return { ...res, why: 'the readings are a squashed circle: something magnetic moved near it, or it wasn\'t flat; turn it again, away from metal' };
    if (after > AGREE) return { ...res, why: `its headings are ${after.toFixed(1)}° from the gyro's even so: turn it again, slowly, away from metal` };
    res.say = tilt > TILTED ? `the compass sits ${tilt.toFixed(0)}° tilted against the design's mount` : '';
    return res;
  }
  // The circle the readings ms [drone axes] go round, turning with R's gyro: which way it faces (a: up as the compass
  // sees it; the field turns against the drone, so the turn's axis is down), its centre (across a: along a is the
  // field's own), its half-widths along the drone's front and left (rx, ry), the circle as big (r); or { why }
  function fit(ms) {
    const P = fitRun.pts, mean = [0, 1, 2].map(i => ms.reduce((t, m) => t + m[i], 0) / ms.length);
    let n = [0, 0, 0];
    for (let i = 1; i < ms.length; i++) {
      const dh = P[i].h - P[i - 1].h; if (Math.abs(dh) < 1e-4) continue;
      const c = cr3(ms[i - 1].map((x, k) => x - mean[k]), ms[i].map((x, k) => x - mean[k]));
      n = n.map((x, k) => x - Math.sign(dh) * c[k]);
    }
    if (len(n) < 1e-9) return { why: 'the compass readings don\'t turn' };
    const a = un(n), e1 = un([1, 0, 0].map((x, k) => x - a[k] * a[0])), e2 = cr3(a, e1);
    const xy = ms.map(m => [dt3(m, e1), dt3(m, e2)]);
    // an ellipse along e1, e2: A x² + B y² + C x + E y = 1
    const f = lsq(xy.map(([x, y]) => [x * x, y * y, x, y]), xy.map(() => 1));
    if (!f || !(f[0] > 0) || !(f[1] > 0)) return { why: 'the readings aren\'t a circle: something magnetic moved near it, or it wasn\'t flat' };
    const cx = -f[2] / (2 * f[0]), cy = -f[3] / (2 * f[1]), k = 1 + f[0] * cx * cx + f[1] * cy * cy;
    if (!(k > 0)) return { why: 'the readings aren\'t a circle' };
    const rx = Math.sqrt(k / f[0]), ry = Math.sqrt(k / f[1]);
    return { a, e1, e2, centre: e1.map((x, i) => cx * x + cy * e2[i]), rx, ry, r: Math.sqrt(rx * ry) };
  }
  // The ESP32's lines for it (hardware.js writes the design's the same way)
  const settings = r => ({ bias: r.bias.map(x => +x.toFixed(3)).join(','), scale: r.scale.map(x => +x.toFixed(4)).join(','), matrix: r.matrix.map(x => +x.toFixed(5)) });

  return { BINS, READINGS, start, feed, progress, done, solve, settings, heading };
})();
if (typeof module !== 'undefined') module.exports = CompassCal;
