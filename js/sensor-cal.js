'use strict';
// Sensor calibration: the IMU's mount and its accelerometer's offsets and gains, from a few still poses (Tune →
// Sensor calibration, sensor-cal-ui.js). Each pose is a second's average as the chip reads it, in its own axes, before
// any calibration (the firmware's "imucal", the simulator's the same): acceleration [m/s²] and rotation [rad/s].
//
// Lying still, an accelerometer reads 1 g straight up. A cheap one reads it a little off: an offset and a gain an axis
// (0.9 g one way up, 1.1 g the other). Poses that turn every axis up and down pin those six numbers: the fit makes
// every pose read exactly 1 g, |s ∘ (a − o)| = g (Gauss–Newton). With fewer poses, one gain for all three makes the
// level pose read 1 g, as the firmware does by itself at power-up.
// The mount: lying level, the reading is the body's up (Z) in the sensor's axes; nose up, what it gains besides up is
// the body's forward (X). Y = Z × X. That's the whole turn, the board's heading too (gravity alone can't tell it).
// The gyro's offset: its average over the still poses. Level again, last: six poses fit six numbers exactly whatever
// they read, so a seventh is what shows a pose that moved (it reads off 1 g after the fit); and it must agree with the
// first level pose, which the mount rests on.

const SensorCal = (() => {
  const D = (typeof LL_DEFAULTS !== 'undefined' ? LL_DEFAULTS : require('./defaults-data.js')).settings.calibration.imu;   // (defaults/settings.json)
  // The poses in the order asked. need: the two the mount comes from; up: the body axis each points up, roughly
  // (checked against what the poses measured, so a pose taken the wrong way round is caught).
  const POSES = [
    { id: 'flat', label: 'Level, right way up', how: 'Set it down level on a table, the right way up, and let go.', up: [0, 0, 1], need: true },
    { id: 'nose', label: 'Nose up', how: 'Lift the front: nose up, anywhere from 30° to straight up. Hold it there: a little sway is fine.', up: [1, 0, 0], need: true },
    { id: 'tail', label: 'Nose down', how: 'Now the other way: nose down (tail up), as steep as you can. Hold it there: a little sway is fine.', up: [-1, 0, 0] },
    { id: 'left', label: 'Left side down', how: 'Roll it onto its left side (the right side up). Hold it there: a little sway is fine.', up: [0, -1, 0] },
    { id: 'right', label: 'Right side down', how: 'Roll it onto its right side (the left side up). Hold it there: a little sway is fine.', up: [0, 1, 0] },
    { id: 'upside', label: 'Upside down', how: 'Turn it upside down. Hold it there: a little sway is fine.', up: [0, 0, -1] },
    { id: 'again', label: 'Level again', how: 'Set it back on the table exactly as in the first pose, and let go.', up: [0, 0, 1] },
  ];
  const MIN_TILT = D.minTilt;        // [°] the nose-up pose at least this far from level
  const MAX_RES = D.maxOff;       // a pose more than this far from 1 g after the fit [fraction of g]: something moved
  const SPAN = D.span;           // each axis must swing this far (as a fraction of g, top to bottom) for the fit

  const norm = a => Math.hypot(a[0], a[1], a[2]);
  const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const unit3 = a => { const n = norm(a); return [a[0] / n, a[1] / n, a[2] / n]; };

  // Parses the drone's answer "imucal AX AY AZ GX GY GZ" (mm/s², 0.1 mrad/s: whole numbers to fit a radio message).
  // A pose, or { error } for the drone's refusal ("imucal: moving ..."), or null for anything else.
  function parseAnswer(text) {
    const s = String(text || '').replace(/^esp32:\s*/, '').trim();
    const m = /^imucal((?:\s+-?\d+){6})\s*$/.exec(s);
    if (m) { const v = m[1].trim().split(/\s+/).map(Number); return { acc: v.slice(0, 3).map(x => x / 1000), gyro: v.slice(3).map(x => x / 1e4) }; }
    if (/^disarm first\b/.test(s)) return { error: 'disarm it first' };   // (the flight controller's answer to any setting while armed)
    const e = /^imucal:\s*(.+)$/.exec(s);
    return e ? { error: e[1] } : null;
  }

  // The six numbers that make every reading 1 g: offset o and gain s an axis. null when the poses don't swing every
  // axis both ways (too few, or too alike).
  function fitAccel(accs, g = G) {
    if (accs.length < 6) return null;
    for (let i = 0; i < 3; i++) {
      const u = accs.map(a => a[i] / norm(a));
      if (Math.max(...u) - Math.min(...u) < SPAN) return null;
    }
    const gain0 = g / (accs.reduce((t, a) => t + norm(a), 0) / accs.length);
    let o = [0, 0, 0], s = [gain0, gain0, gain0], lam = 1e-3, cost = Infinity;
    const resid = (o, s) => accs.map(a => norm([s[0] * (a[0] - o[0]), s[1] * (a[1] - o[1]), s[2] * (a[2] - o[2])]) - g);
    for (let it = 0; it < 60; it++) {
      const r = resid(o, s); cost = r.reduce((t, x) => t + x * x, 0);
      const H = Array.from({ length: 6 }, () => Array(6).fill(0)), b = Array(6).fill(0);
      accs.forEach((a, k) => {
        const v = [0, 1, 2].map(i => s[i] * (a[i] - o[i])), n = norm(v) || 1;
        const J = [0, 1, 2].map(i => -s[i] * v[i] / n).concat([0, 1, 2].map(i => (a[i] - o[i]) * v[i] / n));   // ∂r/∂o, ∂r/∂s
        for (let p = 0; p < 6; p++) { b[p] -= J[p] * r[k]; for (let q = 0; q < 6; q++) H[p][q] += J[p] * J[q]; }
      });
      for (let p = 0; p < 6; p++) H[p][p] *= 1 + lam;
      const d = solveLin(H, b);
      if (!d || d.some(x => !Number.isFinite(x))) return null;
      const o2 = o.map((x, i) => x + d[i]), s2 = s.map((x, i) => x + d[3 + i]);
      const c2 = resid(o2, s2).reduce((t, x) => t + x * x, 0);
      if (c2 < cost) { o = o2; s = s2; lam = Math.max(lam / 3, 1e-9); if (cost - c2 < 1e-14) break; } else lam *= 10;
    }
    if (s.some(x => !(x > 0.7 && x < 1.4)) || o.some(x => Math.abs(x) > 4)) return null;
    return { bias: o, scale: s };
  }

  // The poses taken ({ id: { acc, gyro } }) → the calibration, or { error } saying what's missing or wrong.
  // mount: sensor → body (a reading turned into body axes: R · v), rows the body's X, Y, Z in the sensor's axes.
  function solve(poses, g = G) {
    const got = POSES.filter(p => poses[p.id]);
    for (const p of POSES) if (p.need && !poses[p.id]) return { error: `measure "${p.label}" first` };
    const accs = got.map(p => poses[p.id].acc);
    const fit = fitAccel(accs, g);
    const uni = g / norm(poses.flat.acc);
    const bias = fit ? fit.bias : [0, 0, 0], scale = fit ? fit.scale : [uni, uni, uni];
    const cal = a => [0, 1, 2].map(i => scale[i] * (a[i] - bias[i]));
    const z = unit3(cal(poses.flat.acc)), n = cal(poses.nose.acc);
    const side = n.map((x, i) => x - dot3(n, z) * z[i]), tilt = Math.asin(Math.min(1, norm(side) / norm(n))) * R2D;
    if (!(tilt >= MIN_TILT)) return { error: `nose up is only ${tilt.toFixed(0)}° from level: lift the front at least ${MIN_TILT}° and measure it again` };
    const x = unit3(side), y = cross3(z, x), mount = [...x, ...y, ...z];
    const res = got.map(p => {
      const c = cal(poses[p.id].acc), b = [dot3(x, c), dot3(y, c), dot3(z, c)];
      return { id: p.id, label: p.label, err: norm(c) / g - 1, agrees: dot3(unit3(b), p.up) > 0.3 };
    });
    const wrong = res.find(r => !r.agrees);
    if (wrong) return { error: `"${wrong.label}" doesn't point the way its name says (was it taken the wrong way round?): measure it again` };
    if (poses.again) {
      const d = Math.acos(Math.max(-1, Math.min(1, dot3(z, unit3(cal(poses.again.acc)))))) * R2D;
      if (d > 2) return { error: `the two level poses differ by ${d.toFixed(1)}°: level the same way both times (on a table) and measure them again` };
    }
    const worst = res.reduce((m, r) => Math.abs(r.err) > Math.abs(m.err) ? r : m, res[0]);
    const lay = got.filter(p => poses[p.id].gyro);          // (a pose held by hand has none: the hand turns it a little)
    const gyro = [0, 1, 2].map(i => lay.reduce((t, p) => t + poses[p.id].gyro[i], 0) / (lay.length || 1));
    return {
      mount, bias, scale, gyro, fitted: !!fit, residuals: res, worst,
      ok: Math.abs(worst.err) <= MAX_RES,
      note: fit ? (poses.again ? '' : 'Level again, last, checks the others.') : got.length < 6 ? 'With all six poses the offset and gain of each axis are measured; with these only one gain for all three.' : 'The poses don\'t swing every axis up and down: one gain for all three.',
    };
  }

  // The guide's check of one reading for a pose, before it's taken: { ok, msg, deg }. Level first takes any still
  // reading (it's the reference); nose up needs 30° from level; the others, once the mount is known from those two,
  // must point their way within 45° (upside down 30°, level again 1.8°: the solve wants them within 2°). deg: how
  // far there is to go (0 when ok).
  const GUIDE_TILT = D.noseUp;
  function check(poses, id, a) {
    const p = POSES.find(q => q.id === id); if (!p) return { ok: false, msg: 'no such pose', deg: 0 };
    if (id === 'flat') return { ok: true, msg: '', deg: 0 };
    if (!poses.flat) return { ok: false, msg: 'measure Level, right way up first', deg: 0 };
    const z = unit3(poses.flat.acc), u = unit3(a.acc), fromLevel = Math.acos(Math.max(-1, Math.min(1, dot3(z, u)))) * R2D;
    if (id === 'nose') return fromLevel >= GUIDE_TILT ? { ok: true, msg: '', deg: 0 } : { ok: false, deg: GUIDE_TILT - fromLevel, msg: `lift the front more: ${fromLevel.toFixed(0)}° now, ${GUIDE_TILT}° or more` };
    if (id === 'again') return fromLevel <= D.againWithin ? { ok: true, msg: '', deg: 0 } : { ok: false, deg: fromLevel, msg: `${fromLevel.toFixed(1)}° from the first level pose: set it down level, as then` };
    if (!poses.nose) return { ok: false, msg: 'measure Nose up first', deg: 0 };
    const r = solve({ flat: poses.flat, nose: poses.nose }); if (r.error) return { ok: false, msg: r.error, deg: 0 };
    const M = r.mount, b = [dot3(M.slice(0, 3), u), dot3(M.slice(3, 6), u), dot3(M.slice(6), u)];   // which way is up, in the body's axes
    const off = Math.acos(Math.max(-1, Math.min(1, dot3(b, p.up)))) * R2D, lim = id === 'upside' ? D.upsideWithin : D.within;
    if (off <= lim) return { ok: true, msg: '', deg: 0 };
    const wrong = dot3(b, p.up) < 0 && id !== 'upside';
    return { ok: false, deg: off - lim, msg: wrong ? 'the other way round' : `turn it further: ${(off - lim).toFixed(0)}° to go` };
  }

  // ── Poses held by hand, from the drone's telemetry (its IMU many times a second; imucal's own limit, 0.15 m/s² and
  // 1.7 °/s, is for a drone put down: no hand is that still) ──
  // The calibration the flight controller has now, from its answer to "show": the telemetry's acceleration is after
  // it, (raw − bias) × scale × gain, and the poses need it as the chip reads it. null if the text doesn't say.
  function parseShow(text) {
    const three = k => { const m = new RegExp('\\b' + k + '=([^\\s]+)').exec(text), v = m ? m[1].split(',').map(Number) : []; return v.length === 3 && v.every(Number.isFinite) ? v : null; };
    const bias = three('acc_bias'), scale = three('acc_scale'), g = /\baccelerometer [^;]*?\bgain (\d+(?:\.\d+)?)/.exec(text), gain = g ? +g[1] : 0;
    return bias && scale && scale.every(x => x > 0) && gain > 0 ? { bias, scale, gain } : null;
  }
  const raw = (acc, K) => acc.map((x, i) => x / (K.scale[i] * K.gain) + K.bias[i]);
  // The last HOLD seconds of samples ({ t [s], acc, gyro }, oldest first) as a pose: { acc, ready, steady, span }. The
  // hand's sway averages out; what may not be is turning on (the two halves apart), or shaking hard.
  const HAND = { hold: D.hold, gyro: D.handTurn, acc: D.handShake, drift: D.handDrift }, HOLD = HAND.hold;   // [s], [rad/s] and [m/s²] rms, [°]
  const STAND = { hold: D.stand, gyro: D.standTurn, acc: D.standShake, drift: D.standDrift };   // (the same, standing by itself)
  function hold(samples, L = HAND) {
    const end = samples.length ? samples[samples.length - 1].t : 0, w = samples.filter(q => end - q.t <= L.hold), n = w.length;
    if (n < 5) return { acc: null, ready: false, steady: true, span: 0 };
    const mean = (a, k) => [0, 1, 2].map(i => a.reduce((t, q) => t + q[k][i], 0) / a.length);
    const rms = (k, m) => Math.sqrt(w.reduce((t, q) => t + q[k].reduce((u, x, i) => u + (x - m[i]) ** 2, 0), 0) / n);
    const acc = mean(w, 'acc'), span = end - w[0].t, h = n >> 1, a = unit3(mean(w.slice(0, h), 'acc')), b = unit3(mean(w.slice(h), 'acc'));
    const steady = rms('gyro', [0, 0, 0]) < L.gyro && rms('acc', acc) < L.acc && Math.acos(Math.max(-1, Math.min(1, dot3(a, b)))) * R2D < L.drift;
    return { acc, steady, span, ready: steady && span >= L.hold * 0.9 };
  }
  return { POSES, MIN_TILT, MAX_RES, HOLD, STAND, parseAnswer, parseShow, raw, hold, fitAccel, solve, check };
})();
if (typeof module !== 'undefined') module.exports = SensorCal;
