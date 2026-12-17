'use strict';
// One calibration for everything that flies by it: what the measuring steps find (sensor-cal, flow-cal, the motors:
// calibration-ui.js) as changes to a program's constants, the bench and the wiring. No page here.
//
// The IMU's mount M (board → body, row by row) is in the design, which the simulator and the gauge take. A flight
// program that levels itself keeps the same thing in its constants: levelZ and levelX, the body's up and forward in the
// board's axes, so M's third and first rows. The FC lab's bench has it the other way round (imu: body → board).

const Calibration = (() => {
  const T = M => [0, 3, 6, 1, 4, 7, 2, 5, 8].map(i => M[i]);
  const round = (a, d = 5) => a.map(x => +x.toFixed(d) || 0);
  // Constants (JSON text) with these values, only for names the program has: the text, the same text if nothing
  // changes, or null if it has none of them (or isn't JSON)
  function withConstants(text, values) {
    let c; try { c = JSON.parse(text || '{}'); } catch (e) { return null; }
    const names = Object.keys(values).filter(n => c && Object.hasOwn(c, n)); if (!names.length) return null;
    if (names.every(n => JSON.stringify(c[n]) === JSON.stringify(values[n]))) return text;
    for (const n of names) c[n] = values[n];
    return JSON.stringify(c, null, 2) + '\n';
  }
  const levelValues = M => ({ levelZ: round(M.slice(6, 9)), levelX: round(M.slice(0, 3)) });
  // The bench's file (JSON text) with its drone's IMU sitting so; as it was if it can't be read
  function withBenchMount(text, M) {
    try { const b = JSON.parse(text); if (!b || typeof b !== 'object') return text; b.imu = round(T(M)); return JSON.stringify(b, null, 2) + '\n'; } catch (e) { return text; }
  }

  // The flight program's own calibration as a mount (board → body), from its constants levelZ and levelX (the body's up
  // and forward in the board's axes: Set level, Set nose up), or null if it has none
  function programMount(constants) {
    let c = constants; try { if (typeof c === 'string') c = JSON.parse(c || '{}'); } catch (e) { return null; }
    const ok = a => Array.isArray(a) && a.length === 3 && a.every(Number.isFinite) && Math.hypot(...a) > 0.5;
    if (!c || !ok(c.levelZ) || !ok(c.levelX)) return null;
    const unit = a => { const n = Math.hypot(...a); return a.map(x => x / n); }, z = unit(c.levelZ);
    const k = c.levelX[0] * z[0] + c.levelX[1] * z[1] + c.levelX[2] * z[2], f = c.levelX.map((x, i) => x - k * z[i]);
    if (Math.hypot(...f) < 0.1) return null;
    const x = unit(f), y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
    return [...x, ...y, ...z];
  }
  // The mount with the drone standing level as it is now, its front where it was: M the mount so far, acc [any unit] the
  // accelerometer in the board's axes. null if that is so far off (45°) that the front can't be told.
  function leveled(M, acc) {
    if (!(tilt(M, acc) < 45)) return null;
    const n = Math.hypot(...acc); return programMount({ levelZ: acc.map(x => x / n), levelX: M.slice(0, 3) });
  }
  // The angle between two mounts [°]
  const between = (A, B) => Math.acos(Math.max(-1, Math.min(1, (A.reduce((t, x, i) => t + x * B[i], 0) - 1) / 2))) * 180 / Math.PI;
  // How far from level the design thinks the drone is [°], from the accelerometer in the board's axes
  function tilt(M, acc) { const n = Math.hypot(...acc); return n > 1 ? Math.acos(Math.max(-1, Math.min(1, (M[6] * acc[0] + M[7] * acc[1] + M[8] * acc[2]) / n))) * 180 / Math.PI : null; }

  // The motors. motors: the design's, in the flight controller's output order: { pin, x (forward), y (left), cw (from
  // above) }. picks[k]: output k spun the motor seen at motors[spot]'s place, turning cw or not. The design's motors stay
  // where they are; each gets the pin of the output that spun there. { pins, cw, moved, spins, why (not yet), warn }
  function motors(list, picks) {
    const n = list.length, got = list.map((_, k) => picks[k]), missing = got.findIndex(p => !p || p.spot == null || p.cw == null);
    if (missing >= 0) return { why: `Output ${missing + 1} of ${n} is next.` };
    if (new Set(got.map(p => p.spot)).size !== n) return { why: 'Two outputs are at the same place: do those again.' };
    const pins = [], cw = []; got.forEach((p, k) => { pins[p.spot] = list[k].pin; cw[p.spot] = p.cw; });
    const r = { pins, cw, moved: pins.filter((p, i) => p !== list[i].pin).length, spins: cw.filter((c, i) => c !== list[i].cw).length, warn: '' };
    if (n === 4) {
      const q = quad(list);
      if (q && !(cw[q.fl] === cw[q.rr] && cw[q.fr] === cw[q.rl] && cw[q.fl] !== cw[q.fr])) r.warn = 'On a quad the motors diagonally across turn the same way, and neighbours opposite ways. These don\'t, so it can\'t hold its heading: check the directions, or swap two of the three wires of a motor that turns the wrong way.';
      else if (q) r.yawSign = cw[q.fl] ? 1 : -1;   // (the flight program's constant: 1, the front left turns clockwise)
    }
    return r;
  }
  // A quad's corners among four motors, by index, or null if they aren't one in each
  function quad(list) {
    const at = (f, l) => list.findIndex(m => (m.x > 0) === f && (m.y > 0) === l), q = { fl: at(true, true), fr: at(true, false), rl: at(false, true), rr: at(false, false) };
    return Object.values(q).some(i => i < 0) ? null : q;
  }
  // What a place is called
  const place = m => { const r = Math.hypot(m.x, m.y) || 1, f = m.x / r > 0.38 ? 'front' : m.x / r < -0.38 ? 'rear' : '', s = m.y / r > 0.38 ? 'left' : m.y / r < -0.38 ? 'right' : ''; return [f, s].filter(Boolean).join(' ') || 'middle'; };

  return { programMount, leveled, between, tilt, withConstants, levelValues, withBenchMount, motors, quad, place, transpose: T };
})();
