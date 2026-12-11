'use strict';
// Fly to a point: a target, a route through a map, Home, the AI's flying. One autopilot for them all, in the simulator:
// it moves the program's own sticks (the panel's sliders with a "stick", pilot.js pilotSticks) as a pilot would while the
// program holds its position, from where the simulated drone is in the World. A key or pad takes it back.
// The drone it flies keeps it: routeRun { points: [{ p: [x, y, z], yaw? [rad] }], index, what, map? }, routeMessage.
const FLY_TO = { near: 0.08, slow: 0.15, settle: 0.4, accel: 0.8, gain: 1.4, turn: 2.5, wait: 25 };   // there: within near [m], slower than slow [m/s], for settle [s]; how it speeds up and slows down; wait: the longest a point may take beyond its flying time [s]
const FLY_MAP_SPEED = 0.45;   // [m/s] at most along a map's route: its clearance allows for this
function roomWorldVersion() { return terrain.ver + '/' + worldObjects.ver; }
function routeCell(grid, p) {
  const q = p.map((v, k) => Math.floor((v - grid.origin[k]) / grid.res));
  return q.every((v, k) => v >= 0 && v < grid.n[k]) ? q[0] + grid.n[0] * (q[1] + grid.n[1] * q[2]) : -1;
}
function flyStick(R, role) { return R.C.panel.knobs.find(k => k.stick === role); }
// Why it can't fly to a point now ('' when it can)
function flyToUnavailable() {
  if (droneOn()) return 'Only the simulated drone flies to a point: disconnect from the drone first.';
  const R = brt.rt;
  if (S.crashed || !R) return 'The simulated drone isn\'t flying.';
  if (!flyStick(R, 'roll') || !flyStick(R, 'pitch') || !R.pi || !R.C.panel.pi.show.includes('holdState')) return 'This program has no position hold with sticks to move it. LiftLab\'s flight program has.';
  if (R.pi.panic || R.pi.stopped || R.pi.show[R.C.panel.pi.show.indexOf('holdState')] !== 2) return 'Take off first, and wait until it holds its position.';
  return '';
}
function flyStart(points, what, map) {
  const why = flyToUnavailable(); if (why) return why;
  Object.assign(fleet.active, { routeRun: { points, what, map, R: brt.rt, index: 0, t: 0, settled: 0 }, routeMessage: '' });
  return '';
}
// To x, y, z [m] in the World, facing yaw [rad] (null: as it is)
function flyTo(x, y, z, yaw = null, what = 'Target') { return flyStart([{ p: [x, y, z], yaw }], what); }
function flyHome() { return flyTo(spawnAt[0], spawnAt[1], S.p[2], null, 'Home'); }   // (over where it started, as high as it is)
function startRoomFlight(grid, planner, route, version, radius) {
  const why = flyToUnavailable(); if (why) return why;
  if (version !== roomWorldVersion() || radius !== mapperRadius()) return 'Reload the map after World or clearance changes.';
  if (routeCell(grid, S.p) !== route.turns[0]) return 'Choose Start at drone and select a destination.';
  return flyStart(route.waypoints.map(p => ({ p, yaw: null })), 'Route', { grid, planner, version, radius });
}
function endFlyTo(reason) {
  const d = fleet.active, run = d?.routeRun; if (!run) return;
  d.routeRun = null; d.routeMessage = reason; run.R.auto = null;   // (its sticks back to the middle: the program holds there)
}
function stepFlyTo(dt) {
  const d = fleet.active, run = d?.routeRun; if (!run) return;
  const { R, map } = run, knob = (n, v) => +(R.knobs[n] ?? v);
  if (R !== brt.rt) return endFlyTo('Stopped: the flight started again.');
  if (map && (map.version !== roomWorldVersion() || map.radius !== mapperRadius())) return endFlyTo('Route stopped after a change to the map.');
  if (pilot.held.size) return endFlyTo('You took over.');
  const why = flyToUnavailable(); if (why) return endFlyTo('Stopped: it no longer holds its position.');
  if (map && !(map.planner.trackingFree || map.planner.free)[routeCell(map.grid, S.p)]) return endFlyTo('Stopped outside the planned clearance.');
  const to = run.points[run.index], e = to.p.map((v, k) => v - S.p[k]), far = Math.hypot(e[0], e[1]);
  const Q = qmat(S.q), yaw = Math.atan2(Q[3], Q[0]), turn = to.yaw == null ? 0 : Math.atan2(Math.sin(to.yaw - yaw), Math.cos(to.yaw - yaw));
  // the speed to come at it: as fast as it can still stop from, up to the flying level's share of the stick's speed
  const reach = pilotSpeed(pilot.level).stick, pace = (dist, most) => Math.min(most, FLY_TO.gain * dist, Math.sqrt(2 * FLY_TO.accel * dist));
  const full = knob('stickSpeed', 1), climb = knob('stickClimb', 1), spin = knob('stickTurn', 90) * D2R;
  const v = pace(far, Math.min(reach * full, map ? FLY_MAP_SPEED : Infinity));
  run.need ??= FLY_TO.wait + 3 * Math.hypot(...e) / Math.min(reach * full, map ? FLY_MAP_SPEED : 9);
  if ((run.t += dt) > run.need) return endFlyTo(`Stopped: ${Math.hypot(...e).toFixed(1)} m short of it after ${Math.round(run.need)} s.`);
  const near = Math.hypot(...e) < FLY_TO.near && Math.abs(turn) < 0.06;
  run.settled = near && Math.hypot(...S.v) < FLY_TO.slow ? run.settled + dt : 0;
  if (run.settled > FLY_TO.settle) {
    if (++run.index === run.points.length) return endFlyTo(run.what === 'Home' ? 'Back where it started, holding.' : run.what + ' reached, holding.');
    run.t = run.settled = 0; run.need = undefined; return;
  }
  const c = Math.cos(yaw), s = Math.sin(yaw), ux = far > 1e-6 ? e[0] / far : 0, uy = far > 1e-6 ? e[1] / far : 0, put = far > FLY_TO.near * 0.6 ? v / full : 0;
  // (a program leaves a stick's first few percent alone: what is asked is always past that)
  const past = (x, on) => on && Math.abs(x) > 1e-3 ? Math.sign(x) * Math.min(1, Math.abs(x) + 0.05) : 0, small = FLY_TO.near * 0.6;
  R.auto = { pitch: past(put * (c * ux + s * uy), put), roll: past(put * (s * ux - c * uy), put),
    climb: past(Math.sign(e[2]) * pace(Math.abs(e[2]), climb) / climb, Math.abs(e[2]) > small), yaw: past(clamp(-turn * FLY_TO.turn / spin, -1, 1), Math.abs(turn) > 0.03) };
}
