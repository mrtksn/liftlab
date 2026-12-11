'use strict';
// The optical flow's calibration, the maths and the judging (flow-cal-ui.js shows it; Computers → Calibration). For any
// sensor that measures flow: a camera with a program that follows the floor, or a chip that does it by itself.
//
// Turning alone sweeps the floor past the sensor by exactly the angle turned. So with the drone tilted by hand over a
// patterned floor, the Pi fits the readings against the gyro (runner/pi/flow_in.c): how the sensor is turned about its
// axis, whether it reads mirrored, how many times the real rate it reads, and its delay. The gyro comes in its
// board's own axes, so the Pi is given the IMU's mount first, and the angle comes out against the drone's front.
// The hand also moves the sensor a little, and near the floor that looks like more (or less) turning: it spoils the
// scale by some 10–20%, but not the angle. So the scale is only changed when it's clearly another one.

const FlowCal = (() => {
  const D = (typeof LL_DEFAULTS !== 'undefined' ? LL_DEFAULTS : require('./defaults-data.js')).settings.calibration.flow;   // (defaults/settings.json)
  const TURNED = D.turned;         // how much turning about each axis is enough: Σ rate² over the readings [(rad/s)²]
  const READINGS = D.readings;
  const MIN_R2 = D.fit, MAX_SKEW = D.skew, STEADY = D.steady;   // the fit; the angle's spread over the last polls [°]
  const SCALE_OFF = D.scaleOff;    // a scale further off than this isn't the hand's doing

  // dfb_pi's "flowcal data: …" (flow_in.h), or null for anything else
  function parse(text) {
    const m = /^flowcal data:((?:\s+-?[\d.]+(?:e[-+]?\d+)?){13})\s*$/.exec(String(text || '').trim()); if (!m) return null;
    const v = m[1].trim().split(/\s+/).map(Number); if (!v.every(Number.isFinite)) return null;
    const [on, n, rx, ry, r2, turn, skew, lag, scale, mirror, mounted, age, quality] = v;
    return { on: !!on, n, rx, ry, r2, turn, skew, lag, scale, mirror: !!mirror, mounted: !!mounted, age, quality };
  }
  // A matrix as `flowcal start` takes it
  const startLine = M => 'flowcal start ' + M.map(x => (Math.abs(x) < 5e-6 ? 0 : x).toFixed(5)).join(' ');

  const wrap = a => { const x = ((a + 180) % 360 + 360) % 360 - 180; return x === -180 ? 180 : x; };
  // How far it has got (each 0–1), from the poll
  const progress = d => ({ nose: Math.min(1, d.n * d.ry * d.ry / TURNED), side: Math.min(1, d.n * d.rx * d.rx / TURNED), readings: Math.min(1, d.n / READINGS) });
  // The polls so far (oldest first) → { done, say, tone }: what to do next, or done
  function judge(polls) {
    const d = polls[polls.length - 1], p = progress(d);
    if (d.age < 0 || d.age > 1) return { done: false, tone: 'bad', say: d.age < 0 ? 'The Pi hears nothing from the flow sensor.' : 'The flow sensor\'s readings stopped.' };
    if (d.quality < D.quality) return { done: false, tone: 'warn', say: 'The flow sensor can\'t follow the floor: more light, or a floor with more pattern, half a metre or more below.' };
    if (p.nose < 1) return { done: false, tone: '', say: 'Tilt the nose up and down, again and again, the sensor staying over the same spot.' };
    if (p.side < 1) return { done: false, tone: '', say: 'Now tilt it side to side, again and again, the sensor staying over the same spot.' };
    if (p.readings < 1) return { done: false, tone: '', say: 'Good. Keep tilting it, both ways.' };
    if (d.r2 < MIN_R2) return { done: false, tone: 'warn', say: 'The flow doesn\'t follow the tilts well: turn the drone about the sensor, without carrying it sideways, half a metre or more above the floor.' };
    if (d.skew > MAX_SKEW) return { done: false, tone: 'warn', say: 'The two tilts don\'t agree: hold it higher and turn it about the sensor. If that doesn\'t help, the IMU\'s mount is off (step 1) or the sensor doesn\'t look straight down.' };
    const last = polls.slice(-5), spread = Math.max(...last.map(x => Math.abs(wrap(x.turn - d.turn))));
    if (last.length < 5 || spread > STEADY) return { done: false, tone: '', say: 'Nearly there: keep tilting it, both ways.' };
    return { done: true, tone: 'ok', say: 'Measured.' };
  }
  // What to keep: the sensor's turn (whole degrees), mirrored or not, and its scale, the one it has (was) unless it's
  // clearly another
  function result(d, was = 1) {
    const changed = d.scale > 0 && Math.abs(d.scale / was - 1) > SCALE_OFF;
    return { turn: wrap(Math.round(d.turn)) || 0, r2: d.r2, skew: d.skew, lag: d.lag, measured: d.scale, scale: changed ? +d.scale.toFixed(3) : was, scaleChanged: changed, mirror: d.mirror };
  }
  // Readings as the sensor gives them → the drone's forward and left rates [m, row by row, 2×2 in a 3×3]: the mirroring
  // and the scale undone, then the mount M (sensor → body, looking straight down). As drone.dnc carries it for dfb_pi.
  function matrix(M, scale = 1, mirror = false) {
    const k = 1 / scale, fx = mirror ? -k : k;
    return [M[0] * fx, M[1] * k, M[2], M[3] * fx, M[4] * k, M[5], M[6], M[7], M[8]];
  }

  return { parse, startLine, progress, judge, result, matrix };
})();
