'use strict';
// Fly to a point: a target, a route through a map, Home, the AI's flying. One autopilot for them all, in the simulator:
// it moves the program's own sticks (the panel's sliders with a "stick", pilot.js pilotSticks) as a pilot would while the
// program holds its position, from where the simulated drone is in the World. A key or pad takes it back.
// What is in the way it goes round: the map around it is laid out in cells, and room-route.js finds the way (flyWay).
// The drone it flies keeps it: routeRun { points: [{ p: [x, y, z], yaw? [rad] }], index, what, map? }, routeMessage, and
// where it was sent (goal) or is to go once it is up (goNext).
const FLY_TO = { near: 0.08, slow: 0.15, settle: 0.4, accel: 0.8, gain: 1.4, turn: 2.5, wait: 25, pass: 0.12, turnBy: 0.12, back: 1.4, again: 6, hung: 1.5 };   // there: within near [m], slower than slow [m/s], for settle [s]; how it speeds up and slows down; wait: the longest a point may take beyond its flying time [s]. On a route: near enough to a turn to go on [m], the slowest it turns [m/s], how it comes back to the line; how often it looks for another way; how long it may hang where the program goes no higher or lower [s]
function roomWorldVersion() { return terrain.ver + '/' + worldObjects.ver; }
function routeCell(grid, p) {
  const q = p.map((v, k) => Math.floor((v - grid.origin[k]) / grid.res));
  return q.every((v, k) => v >= 0 && v < grid.n[k]) ? q[0] + grid.n[0] * (q[1] + grid.n[1] * q[2]) : -1;
}
// The drone's radius (its farthest prop tip, across) and a margin: how close a route comes to what's mapped
const ROUTE_MAP = LL_DEFAULTS.settings.routeMap;   // [m] the map's reach around the drone, its height, the margin; cells: how many it has at most; over: the highest thing it is flown over; ways: how far off the line it may be (allow [m]) at what speed [m/s], the roomy first;
// knobs: the program's own names for what its full sticks ask for, and for how near the floor and how far above it it flies
const FLY_MAP_SPEED = ROUTE_MAP.ways[0].speed;     // [m/s] at most along a map's route: its clearance allows for this
const FLY_SLOW = Math.min(...ROUTE_MAP.ways.map(w => w.speed));   // and over furniture
function routeRadius() {
  let r = 0.1;
  for (const c of cfg.comps) if (c.type === 'motor' && Array.isArray(c.pos)) r = Math.max(r, Math.hypot(c.pos[0], c.pos[1]) + (c.prop || 0));
  return r + ROUTE_MAP.margin;
}
// The closed room around a point, if it is in one: a solid that shuts it in, or the space a survey has seen (world-objects.js
// objectRoom: solid or not where its shell ends, nobody knows what is past it)
function roomAround(p) {
  for (const b of terrainIndex()) { const R = b.room || (meshShuts(b.mesh || b.body?.mesh || {}) ? b : null); if (R && nearBox(p, 0, R) && !insideBox(p, R)) return R; }
  return undefined;
}
// The map around p0 (and p1) as cells (0 unknown, 1 free, 2 occupied), as a Room Survey map
function worldGrid(p0, p1 = p0) {
  const { extent, height } = ROUTE_MAP, cellFor = (a, b) => Math.max(0.05, Math.ceil(Math.cbrt((b[0] - a[0]) * (b[1] - a[1]) * (b[2] - a[2]) / ROUTE_MAP.cells) * 100) / 100);
  let from = [0, 1].map(k => Math.min(p0[k], p1[k]) - extent).concat(0), to = [0, 1].map(k => Math.max(p0[k], p1[k]) + extent).concat(Math.max(height, p0[2] + 2, p1[2] + 2));
  // Shut in a room, the room is what is mapped: all of it, unless it is so big that its cells would be too coarse.
  const room = roomAround(p0);
  if (room) {
    const lo = [room.lo[0], room.lo[1], Math.max(0, room.lo[2])];
    if (cellFor(lo, room.hi) <= ROUTE_MAP.coarse) { from = lo; to = room.hi.slice(); }
    else for (let k = 0; k < 3; k++) { from[k] = Math.max(from[k], room.lo[k]); to[k] = Math.min(to[k], room.hi[k]); }
  }
  const size = sub(to, from), res = cellFor(from, to);
  const n = size.map(s => Math.max(1, Math.round(s / res))), origin = from.map((v, k) => k === 2 ? v : v + (size[k] - n[k] * res) / 2), cells = new Uint8Array(n[0] * n[1] * n[2]).fill(1);
  const at = (v, k) => Math.max(0, Math.min(n[k] - 1, v));
  const middle = scl(add(from, to), 0.5), reach = nrm(size) / 2 + 1, near = terrainNear(middle, reach);
  // (a surveyed room: its whole shell, which has the surfaces that are solid in it)
  const shells = [...new Set(terrainIndex().map(b => b.room).filter(R => R && nearBox(middle, reach, R)))];
  for (const b of [...near.filter(b => !(b.mesh && b.room)), ...shells]) {
    if ([0, 1, 2].some(k => b.hi[k] <= origin[k] || b.lo[k] >= origin[k] + n[k] * res)) continue;
    if (b.mesh) meshTouches(b, res, p => { const i = p.map((v, k) => Math.floor((v - origin[k]) / res)); if (i.every((v, k) => v >= 0 && v < n[k])) cells[i[0] + n[0] * (i[1] + n[1] * i[2])] = 2; });
    if (b.mesh && !b.mesh.closed) continue;   // (an open surface has no inside)
    const lo = [0, 1, 2].map(k => at(Math.floor((b.lo[k] - origin[k]) / res), k)), hi = [0, 1, 2].map(k => at(Math.ceil((b.hi[k] - origin[k]) / res) - 1, k));
    for (let z = lo[2]; z <= hi[2]; z++) for (let y = lo[1]; y <= hi[1]; y++) for (let x = lo[0]; x <= hi[0]; x++) {
      if ((b.body || b.mesh) && !insideBox([origin[0] + (x + 0.5) * res, origin[1] + (y + 0.5) * res, origin[2] + (z + 0.5) * res], b)) continue;   // (a turned or meshed object: its cells by their centres)
      cells[x + n[0] * (y + n[1] * z)] = 2;
    }
  }
  return { cells, res, n, origin, room };
}
// A setting of the program's that says how it flies, by what it means (routeMap.knobs)
const flyKnob = (R, what, v) => { const n = ROUTE_MAP.knobs[what], x = R?.knobs[n] ?? R?.C.panel.knobs.find(k => k.name === n)?.value; return Number.isFinite(+x) && x != null ? +x : v; };
// How near the floor and how far above it the program flies, whatever it is asked for [m], a little inside that
const flyBand = R => { const low = flyKnob(R, 'low', -Infinity), high = flyKnob(R, 'high', Infinity); return { low: low + 0.05, high: Math.max(low + 0.1, high - 0.05) }; };
// The cells the program would fly in: that high over what stands under them. It sees that from above, a little to the sides
// too (0.25 m), and keeps its distance to the highest of it. low: nothing under this height [m]. dear: those over furniture
// and the like, more than 0.2 m over the floor most of the map has. The program tells its height from what is under it, and
// takes a surface that rises slowly for itself sinking: over those it drifts up or down. Nothing higher than `over` is
// crossed at all, but what the drone is over already (stand: how high that is).
function heightsAllowed({ n, res, origin, cells }, band, low, stand) {
  const layer = n[0] * n[1], under = new Float32Array(cells.length), near = new Float32Array(cells.length), side = Math.round(0.25 / res), may = new Uint8Array(cells.length), dear = new Uint8Array(cells.length), floors = new Map();
  for (let i = 0; i < cells.length; i++) under[i] = i < layer ? origin[2] : cells[i - layer] === 2 ? origin[2] + Math.floor(i / layer) * res : under[i - layer];
  const spread = (from, to, step, len, at) => { for (let i = 0; i < from.length; i++) { const p = at(i); let m = -Infinity; for (let j = Math.max(-side, -p); j <= Math.min(side, len - 1 - p); j++) m = Math.max(m, from[i + j * step]); to[i] = m; } };
  const half = new Float32Array(cells.length); spread(under, half, 1, n[0], i => i % n[0]); spread(half, near, n[0], n[1], i => Math.floor(i / n[0]) % n[1]);
  for (let i = 0; i < cells.length; i++) { const z = origin[2] + (Math.floor(i / layer) + 0.5) * res; may[i] = z >= low && z >= near[i] + band.low && z <= under[i] + band.high ? 1 : 0; if (may[i]) { const f = Math.round(under[i] * 10); floors.set(f, (floors.get(f) || 0) + 1); } }
  const floor = [...floors].reduce((a, b) => b[1] > a[1] ? b : a, [0, 0])[0] / 10; for (let i = 0; i < cells.length; i++) { dear[i] = near[i] > floor + 0.2 ? 1 : 0; if (near[i] > floor + ROUTE_MAP.over && Math.abs(near[i] - stand) > 0.3) may[i] = 0; }
  return { may, dear, floor };
}
// The map the ways are found in, kept until something in it changes or a place outside it is asked for: { grid, ways:
// [{ planner, speed, over }], free (where the drone may be at all) }. The ways over the open floor come first; those over
// furniture are for what can't be reached without.
let flyMapKept = null;
function flyMap(a, b) {
  const version = roomWorldVersion(), radius = routeRadius(), K = flyMapKept, band = flyBand(brt.rt), stand = surfaceBelow(a), tall = floor => stand > floor + ROUTE_MAP.over ? Math.round(stand * 5) : null, low = Math.min(a[2], b[2], radius + ROUTE_MAP.ways[0].allow);
  const holds = p => K.grid.room ? roomAround(p) === K.grid.room || routeCell(K.grid, p) >= 0 : [0, 1].every(k => p[k] > K.from[k] + 2 && p[k] < K.to[k] - 2) && p[2] < K.to[2] - 1;
  if (K && K.version === version && K.radius === radius && K.band.low === band.low && K.band.high === band.high && K.tall === tall(K.floor) && (K.grid.room ? roomAround(a) === K.grid.room : !roomAround(a) && holds(a) && holds(b) && K.low <= low + 0.02 && K.low >= low - 0.3)) return K;
  const grid = worldGrid(a, b), open = !grid.room, far = roomClearance(grid, radius + ROUTE_MAP.ways[0].allow, open), { may, dear, floor: base } = heightsAllowed(grid, band, open ? low : -Infinity, stand), any = roomPlanner(grid, radius, { far });
  return flyMapKept = { version, radius, band, grid, low, floor: base, tall: tall(base), from: grid.origin, to: grid.origin.map((v, k) => v + grid.n[k] * grid.res), dear,
    ways: [Uint8Array.from(may, (v, i) => v && !dear[i] ? 1 : 0), null].flatMap(floor => ROUTE_MAP.ways.map(w => ({ over: !floor, planner: roomPlanner(grid, radius + w.allow, { far, ...(floor ? { may: floor } : { may, dear }) }), speed: w.speed }))), free: any.free, clear: (a, b) => a >= 0 && b >= 0 && any.straight(a, b) };
}
// The way from a to b [m] round what is in the map: { points, speed, map, short: how far from b it ends [m], aside: across the floor }. null: with
// nothing near the straight way, that is the way. A text: why there is none.
function flyWay(a, b) {
  const d = sub(b, a), L = nrm(d), reach = routeRadius() + 1;
  let near = false; for (let s = 0; s <= L && !near; s += 1) near = terrainNear(add(a, scl(d, L ? s / L : 0)), reach).length > 0;
  if (!near && !terrainNear(b, reach).length) return null;
  const M = flyMap(a, b), { grid } = M, at = routeCell(grid, a), known = Uint8Array.from(grid.cells, v => v === 1 ? 1 : 0); let best = null;
  if (at < 0) return 'It is outside the map.';
  for (const w of M.ways) {
    const P = w.planner, start = P.free[at] ? at : P.nearest(a, -1, 1.2), open = i => P.straight(at, i, known);
    if (start < 0 || (start !== at && !open(start))) continue;
    const to = routeCell(grid, b), goal = to >= 0 && P.free[to] && P.partOf(to) === P.partOf(start) ? to : P.nearest(b, start, Infinity, 0.4), end = P.metres(goal), off = goal === to ? [0, 0, 0] : sub(end, b), short = nrm(off), aside = Math.hypot(off[0], off[1]), miss = Math.hypot(aside, 0.4 * off[2]);
    if (!best || miss < best.miss - (w.over && !best.w.over ? 0.5 : 0.15)) best = { w, P, start, goal, short, aside, miss };
    if (!short) break;
  }
  if (!best) return `Too close to things to set off from here: it needs ${M.radius.toFixed(2)} m clear on every side.`;
  const { w, P, start, goal, short, aside } = best; if (start === goal && aside > 0.3) return `It is as near as it gets: it doesn't fit through from here, ${aside.toFixed(1)} m short.`;
  const way = P.plan(start, goal), points = way.waypoints.slice(start === at ? 1 : 0); if (!short) { points.pop(); points.push(b.slice()); }
  return { points, speed: w.speed, map: { grid, free: M.free, clear: M.clear, dear: M.dear, version: M.version, radius: M.radius }, short, aside };
}
// Points over a mesh's surface, closer together than its cells are wide: what it touches is taken, however thin
function meshTouches(b, res, visit) {
  const walk = m => {
    if (!m.tris) { walk(m.left); walk(m.right); return; }
    for (const { v } of m.tris) {
      const u = sub(v[1], v[0]), w = sub(v[2], v[0]), steps = Math.max(1, Math.ceil(Math.max(nrm(u), nrm(w), nrm(sub(w, u))) / (res * 0.6)));
      for (let i = 0; i <= steps; i++) for (let j = 0; j <= steps - i; j++) visit(add(b.origin, add(v[0], add(scl(u, i / steps), scl(w, j / steps)))));
    }
  };
  walk(b.mesh);
}
function flyStick(R, role) { return R.C.panel.knobs.find(k => k.stick === role); }
// The simulated drone's program can be flown to a point: position hold, with sticks to move it
const flyToFits = R => !!(R && R.pi && flyStick(R, 'roll') && flyStick(R, 'pitch') && R.C.panel.pi.show.includes('holdState'));
const flyShow = (R, name) => R.pi.show[R.C.panel.pi.show.indexOf(name)];   // (undefined: the program has no such value)
// Why it isn't holding its place ('' when it is): what flying to a point needs, all the way there
function flyToLost() {
  if (droneOn()) return 'Only the simulated drone flies to a point: disconnect from the drone first.';
  const R = brt.rt;
  if (S.crashed || !R) return 'The simulated drone isn\'t flying.';
  if (!flyToFits(R)) return 'This program has no position hold with sticks to move it. LiftLab\'s flight program has.';
  if (R.pi.panic || R.pi.stopped || flyShow(R, 'holdState') !== 2) return 'Take off first, and wait until it holds its position.';
  return '';
}
// Why it can't set off from where it is ('' when it can): it holds its place before its take-off is over (phase 4), and
// where it is then is not where it will be.
function flyToUnavailable() { return flyToLost() || (flyShow(brt.rt, 'phase') === 4 ? 'Still climbing: wait until it holds its height.' : ''); }
function flyStart(points, what, map, more = {}) {
  const why = flyToLost(); if (why) return why;
  Object.assign(fleet.active, { routeRun: { points, what, map, R: brt.rt, index: 0, t: 0, settled: 0, from: S.p.slice(), ...more }, routeMessage: '', goNext: null });
  return '';
}
// To x, y, z [m] on the map, facing yaw [rad] (null: as it is): straight, or round what is in the way
function flyTo(x, y, z, yaw = null, what = 'Target') {
  const lost = flyToLost(); if (lost) return lost;
  const to = [x, y, z], way = flyWay(S.p, to); if (typeof way === 'string') return way;
  fleet.active.goal = to;
  if (!way) {   // (in the open: as high as the program goes)
    const floor = surfaceBelow(to), band = flyBand(brt.rt), h = clamp(z, floor + band.low, floor + band.high);
    return flyStart([{ p: [x, y, h], yaw }], what, null, { short: Math.abs(z - h) });
  }
  const points = way.points.map(p => ({ p, yaw })); if (!points.length) points.push({ p: S.p.slice(), yaw });
  return flyStart(points, what, { ...way.map, speed: way.speed, to, yaw }, { short: what === 'Spot' ? way.aside : way.short });   // (a spot is a place on the floor: how high is up to it)
}
function flyHome() { return flyTo(spawnAt[0], spawnAt[1], S.p[2], null, 'Home'); }   // (over where it started, as high as it is)
function startRoomFlight(grid, planner, route, version, radius) {
  const why = flyToUnavailable(); if (why) return why;
  if (version !== roomWorldVersion() || radius !== routeRadius()) return 'This map or the clearance changed: choose Use this map again.';
  if (routeCell(grid, S.p) !== route.turns[0]) return 'Choose Start at drone and select a destination.';
  fleet.active.goal = route.waypoints.at(-1);
  return flyStart(route.waypoints.map(p => ({ p, yaw: null })), 'Route', { grid, free: planner.trackingFree || planner.free, clear: (a, b) => planner.straight(a, b, planner.trackingFree || planner.free), version, radius, speed: FLY_MAP_SPEED }, { clear: true });
}
// Sent to a spot by a person: at once when it can go; from the ground it takes off first
function goTo(p) {
  if (liveGoes()) return liveGoal(p);   // (Navigation: the drone finds the way itself, by the live map)
  const d = fleet.active, R = brt.rt, wait = flyToUnavailable(); if (!wait) return flyTo(...p, null, 'Spot');
  if (droneOn()) return 'Take off first.';
  if (S.crashed || !flyToFits(R)) return S.crashed ? 'It has crashed: Reset starts it again.' : flyToLost();
  const phase = flyShow(R, 'phase') || 0;
  if (phase < 3 && !R.launch && !simLaunch()) return wait;
  if (phase > 5) return wait;
  endFlyTo(''); d.goal = p.slice(); d.goNext = { p: p.slice(), R, t: 0 }; d.routeMessage = ''; return '';
}
function endFlyTo(reason) {
  const d = fleet.active; if (!d) return; d.goNext = null;
  const run = d.routeRun; if (!run) return;
  d.routeRun = null; d.routeMessage = reason; run.R.auto = null;   // (its sticks back to the middle: the program holds there)
}
// Something changed, or it was pushed off its way: another one from here. '' when it goes on.
function flyAgain(run) {
  if (!run.map.to || (run.again = (run.again || 0) + 1) > FLY_TO.again) return 'x';
  const again = run.again, why = flyTo(...run.map.to, run.map.yaw, run.what); if (!why) fleet.active.routeRun.again = again; return why;
}
function stepFlyTo(dt) {
  const d = fleet.active; if (d?.goNext) goNextStep(d, dt);
  const run = d?.routeRun; if (!run) return;
  const { R, map } = run;
  if (R !== brt.rt) return endFlyTo('Stopped: the flight started again.');
  if (map && (map.version !== roomWorldVersion() || map.radius !== routeRadius())) { if (flyAgain(run)) endFlyTo('Route stopped after a change to the map.'); return; }
  if (pilot.held.size) return endFlyTo('You took over.');
  const why = flyToLost(); if (why) return endFlyTo('Stopped: it no longer holds its position.');
  if (map) {   // (set off beside something, it is on its way to clear space at first)
    const clear = !!map.free[routeCell(map.grid, S.p)]; if (clear) run.clear = true; else if (run.clear) { if (flyAgain(run)) endFlyTo('Stopped outside the planned clearance.'); return; }
  }
  const to = run.points[run.index], e = to.p.map((v, k) => v - S.p[k]), far = Math.hypot(e[0], e[1]), last = run.index === run.points.length - 1;
  const Q = qmat(S.q), yaw = Math.atan2(Q[3], Q[0]), turn = to.yaw == null ? 0 : Math.atan2(Math.sin(to.yaw - yaw), Math.cos(to.yaw - yaw));
  // the speed to come at it: as fast as it can still stop from, up to the flying level's share of the stick's speed
  const reach = pilotSpeed(pilot.level).stick, pace = (dist, most) => Math.min(most, FLY_TO.gain * dist, Math.sqrt(2 * FLY_TO.accel * dist));
  const full = flyKnob(R, 'speed', 1), climb = flyKnob(R, 'climb', 1), spin = flyKnob(R, 'turn', 90) * D2R, most = Math.min(reach * full, map ? (map.dear?.[routeCell(map.grid, S.p)] ? Math.min(map.speed, FLY_SLOW) : map.speed) : Infinity);
  run.need ??= FLY_TO.wait + 3 * Math.hypot(...e) / Math.min(most, 9);
  if ((run.t += dt) > run.need) return endFlyTo(`Stopped: ${Math.hypot(...e).toFixed(1)} m short of it after ${Math.round(run.need)} s.`);
  const next = (from = to.p) => { run.from = from; run.index++; run.hung = 0; run.t = run.settled = 0; run.need = undefined; };
  let vx, vy, vz;
  if (map) {
    // Along the line from the last turn to this one, back to it when it is off, and through the turn as fast as its angle allows
    const line = sub(to.p, run.from), L = Math.hypot(...line), u = L > 1e-6 ? scl(line, 1 / L) : [0, 0, 0], left = L > 1e-6 ? dot(e, u) : Math.hypot(...e), off = sub(e, scl(u, left));
    const on = last ? 0 : sub(run.points[run.index + 1].p, to.p), through = last ? 0 : Math.max(FLY_TO.turnBy, most * Math.min(1, dot(u, unit(on)) ** 3));
    if (!last && (Math.hypot(...e) < FLY_TO.pass || left < 0.02)) return next();
    let v = add(scl(u, Math.sign(left) * Math.max(Math.min(through, most), Math.min(most, FLY_TO.gain * Math.abs(left) + through, Math.sqrt(through ** 2 + 2 * FLY_TO.accel * Math.abs(left))))), scl(off, FLY_TO.back));
    const over = Math.max(Math.hypot(v[0], v[1]) / most, Math.abs(v[2]) / Math.min(climb, most), 1); [vx, vy, vz] = scl(v, 1 / over);
  } else {
    const v = pace(far, most); vx = far > 1e-6 ? v * e[0] / far : 0; vy = far > 1e-6 ? v * e[1] / far : 0; vz = Math.sign(e[2]) * pace(Math.abs(e[2]), climb);
  }
  // Over the spot, but the program goes no higher or lower there (it has seen something under it that the map hasn't): that is it
  run.hung = far < FLY_TO.pass && Math.abs(e[2]) > FLY_TO.near * 0.6 && Math.abs(e[2]) < 0.8 && Math.hypot(...S.v) < 0.06 ? (run.hung || 0) + dt : 0;
  if (run.hung > FLY_TO.hung) {
    if (last) return endFlyTo(`${run.what} reached, holding ${Math.abs(e[2]).toFixed(1)} m ${e[2] > 0 ? 'lower' : 'higher'}: the program goes no ${e[2] > 0 ? 'higher' : 'lower'} there.`);
    if (map.clear(routeCell(map.grid, S.p), routeCell(map.grid, run.points[run.index + 1].p))) return next(S.p.slice());
  }
  if (last || !map) {
    const near = Math.hypot(...e) < FLY_TO.near && Math.abs(turn) < 0.06;
    run.settled = near && Math.hypot(...S.v) < FLY_TO.slow ? run.settled + dt : 0;
    if (run.settled > FLY_TO.settle) {
      if (last) return endFlyTo(run.what === 'Home' ? 'Back where it started, holding.' : run.short > 0.3 ? `As near as it can get, ${run.short.toFixed(1)} m short of it, holding.` : run.what + ' reached, holding.');
      return next();
    }
  }
  const c = Math.cos(yaw), s = Math.sin(yaw), small = FLY_TO.near * 0.6, move = !last || far > small, rise = !last || Math.abs(e[2]) > small;
  // (a program leaves a stick's first few percent alone: what is asked is always past that)
  const past = (x, on) => on && Math.abs(x) > 1e-3 ? Math.sign(x) * Math.min(1, Math.abs(x) + 0.05) : 0;
  R.auto = { pitch: past((c * vx + s * vy) / full, move), roll: past((s * vx - c * vy) / full, move),
    climb: past(vz / climb, rise), yaw: past(clamp(-turn * FLY_TO.turn / spin, -1, 1), Math.abs(turn) > 0.03) };
}
// Up first, then there: once it holds its height
function goNextStep(d, dt) {
  const N = d.goNext, over = why => { d.goNext = null; d.routeMessage = why; };
  if (N.R !== brt.rt || S.crashed) return over('Stopped: the flight started again.');
  if (pilot.held.size) return over('You took over.');
  if ((N.t += dt) > 45) return over('It didn\'t get off the ground to go there.');
  if (flyToUnavailable()) return;
  const why = goTo(N.p); if (why) over(why); else d.goNext = null;
}
