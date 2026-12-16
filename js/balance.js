'use strict';
// Where a drone's weight really sits, from how hard each motor works while it flies level: the middle of their thrusts is
// right under the centre of mass, whatever the design says (a battery put in a little off, a weak motor: both show).
// The Airframe gauge draws it (flight-views.js fvAirframeFrame).
const BAL_TAU = 3, BAL_LEAST = 0.4, BAL_TURN = 60;   // [s] it averages over, [s] before it says anything, [°/s] turning faster doesn't count
class Balance {
  constructor() { this.reset(); }
  reset() { this.x = this.y = this.sec = 0; this.t = null; this.up = false; }
  // One reading. motors: [{ r: [ahead, left] from the design's centre of mass [m], F: full thrust, bend: its curve's }];
  // u: their commands, 0 to 1; flying: off the ground
  add(t, motors, u, flying, gyro) {
    const dt = this.t == null ? 0 : t - this.t; this.t = t;
    if (dt < 0) { this.reset(); this.t = t; return; }
    if (!flying) { this.up = false; return; }                 // (landed: what it found stays, until it flies again)
    if (!this.up) { this.up = true; this.sec = 0; }
    if (!u || u.length !== motors.length || !(dt > 0 && dt < 0.5)) return;
    if (gyro && Math.hypot(gyro[0], gyro[1]) > BAL_TURN) return;   // (tumbling, the motors push it round, not just up)
    let T = 0, x = 0, y = 0;
    motors.forEach((m, i) => { const b = m.bend || 0, v = Math.max(0, Math.min(1, u[i])), f = m.F * ((1 - b) * v + b * v * v); T += f; x += f * m.r[0]; y += f * m.r[1]; });
    if (!(T > 0)) return;
    this.sec += dt; const k = Math.min(1, dt / Math.min(this.sec, BAL_TAU)); this.x += k * (x / T - this.x); this.y += k * (y / T - this.y);
  }
  // [ahead, left] of the design's centre of mass [m], or null until it has flown a moment
  get at() { return this.sec >= BAL_LEAST ? [this.x, this.y] : null; }
}
// In words: "8 mm ahead, 2 mm right"
function balanceSays(at) {
  const mm = at.map(x => Math.round(x * 1000)), w = [mm[0] && `${Math.abs(mm[0])} mm ${mm[0] > 0 ? 'ahead' : 'behind'}`, mm[1] && `${Math.abs(mm[1])} mm ${mm[1] > 0 ? 'left' : 'right'}`].filter(Boolean);
  return w.length ? w.join(', ') : 'as designed';
}
// Off the ground? LiftLab's flight programs say so (mode 4: flying); else by the height, when there is one
function balanceFlying(s) {
  const v = Object.fromEntries(s.show || []);
  return 'mode' in v && 'collective' in v ? v.mode === 4 : s.height > 0.15;
}
if (typeof module !== 'undefined') module.exports = { Balance, balanceSays, balanceFlying };
