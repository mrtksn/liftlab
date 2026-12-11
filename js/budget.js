'use strict';
// Flight budget: what the flight software alone costs on the drone's own computer. The simulator's physics
// isn't counted; only what runs inside the control step (estimation, learning, control, allocation and the
// code around them) plus the throw's background refinement.
//
// How it's counted: the math helpers (math.js) add up the arithmetic they do while a control step runs;
// formulas with loops of their own are counted from their sizes (FLIGHT_COST below). A multiply-add counts
// 2 operations, a square root or trig call about 15. Memory is measured by counting the numbers the flight
// software keeps between steps, at 4 bytes each (32-bit floats). Time assumes plain C in 32-bit floats.


// Operations per call for formulas with their own loops, from their argument sizes.
const FLIGHT_COST = {
  attitudeEstimator: () => 420,
  flowVelocity: () => 50,
  servoPredictor: () => 12,
  positionEstimator: (st, R, accel, baro, fix, flow) => 180 + (fix ? 60 : 0) + (flow ? 40 : 0) + (baro ? 15 : 0) + (!fix && !(flow && flow.v) ? 60 : 0),
  positionControl: () => 45,
  fleetProgram: () => 900,
  stickInput: () => 20,
  groundAlerts: () => 30,
  thrustAxisTarget: () => 60,
  attitudeError: () => 110,
  attitudeControl: () => 70,
  forceDemand: () => 12,
  thrustLinearization: () => 25,
  jointRotation: () => 60,
  allocationPreferences: inputs => 30 * inputs.length,
  identifyEffectiveness: (st, u, f, w, r, dt, init, memory, lags, mot) => {
    const n = u.length, m = mot ? 2 * n : n; return 5 * m * m + 30 * m + (mot ? 40 * n : 20 * n) + 150;
  },
  identifyThrow: (st, u, f, w, vb, dt, solve) => {
    const n = u.length, nr = 2 * n + 4, nf = 3 * n + 7, T = 7;
    if (solve === true) return T * (2 * nf ** 3 / 3 + 5 * nf * nf + 3 * (2 * nr ** 3 / 3 + 3 * nr * nr) + 6 * nr * nr);
    if (solve === 'refine' || !(dt > 0)) return 0;                              // background: counted from what it reports
    return T * (n * 45 + 2 * nr * nr + 6 * nr + 6 * (n + 5) ** 2) + 80;
  },
  identifyMotorResponse: wins => { const N = wins.reduce((s, w) => s + w.u.length, 0), np = 4 + wins.length; return 10 * (N * (2 * np * np + 25) + 2 * np ** 3 / 3 + 3 * np * np); },
  identifyServoResponse: wins => { const N = wins.reduce((s, w) => s + w.y.length, 0), np = 1 + wins.length; return 90 * (N * (2 * np * np + 40) + 2 * np ** 3 / 3); },
};
// Occasional fits that run once (at the end of a test, or at the moment a throw is solved), not every step.
const isOneOff = (key, args) => key === 'identifyMotorResponse' || key === 'identifyServoResponse' || (key === 'identifyThrow' && args[6] === true);

let budget = {
  chip: (() => { try { return localStorage.getItem('dfb-chip') || 'esp32'; } catch (e) { return 'esp32'; } })(),
  keys: {}, sum: {}, steps: 0, total: 0, peakWin: 0, peakKeys: null, peaks: [], flightMax: 0, flightMaxKeys: null,
  oneOffs: [], memPeak: 0, lastRender: 0,
};

// Called from run() for every formula call while a control step is being counted.
// On the step runner, the cost is what the runner measured: its steps plus its kernels' arithmetic.
function budgetCall(key, args, fn, viaRunner) {
  const model = FLIGHT_COST[key], n0 = OPS.n;
  let out;
  if (viaRunner) { OPS.on = false; try { out = fn(); } finally { OPS.on = true; } if (out !== undefined) OPS.n += RN.lastWork; }
  else if (model) { OPS.on = false; try { out = fn(); } finally { OPS.on = true; } OPS.n += model(...args); }
  else out = fn();
  const spent = OPS.n - n0;
  if (isOneOff(key, args)) {
    budget.keys.__once = (budget.keys.__once || 0) + spent;
    budget.oneOffs.unshift({ key, ops: spent, t: S.t }); budget.oneOffs.length = Math.min(budget.oneOffs.length, 6);
  } else budget.keys[key] = (budget.keys[key] || 0) + spent;
  return out;
}
function budgetReset() {
  Object.assign(budget, { sum: {}, steps: 0, total: 0, peakWin: 0, peakKeys: null, peaks: [], flightMax: 0, flightMaxKeys: null, oneOffs: [], memPeak: 0 });
}


