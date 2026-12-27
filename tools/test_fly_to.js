'use strict';
// Fly to a point (js/fly-to.js) with the flight program (defaults/programs/flight-pi.json) on the bench: a target with
// a height and a heading, a route through a map, Home, and what ends it.
const { flightBench } = require('./flight_pi_bench.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
let bad = 0; const CHECK = (ok, what) => { if (!ok) bad++; console.log((ok ? 'ok   ' : 'FAIL ') + what); };
const F = flightBench(), B = F.B, d = {}, D2R = Math.PI / 180;
const rt = { C: F.C, pi: B.pi, knobs: F.k }, qz = () => { const y = B.drone.attitude().yaw; return [Math.cos(y), 0, 0, Math.sin(y)]; };
const pilotSrc = fs.readFileSync(path.join(__dirname, '../js/pilot.js'), 'utf8'), cut = (s, from = pilotSrc.indexOf('function ' + s + '(')) => pilotSrc.slice(from, pilotSrc.indexOf('\n}\n', from) + 3), sticks = cut('stickAct') + cut('pilotSticks');
// (the map: boxes, as terrain.js has them)
const boxes = [], maths = vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../js/math.js'), 'utf8') + '\n;({ sub, add, scl, dot, nrm, unit })'), { roomPlanner, roomClearance } = require('../js/room-route.js');
const terrainNear = (p, r) => boxes.filter(b => p.every((v, k) => v > b.lo[k] - r && v < b.hi[k] + r));
const terrainIndex = () => boxes, nearBox = () => true;
const ctx = vm.createContext({ ...maths, roomPlanner, roomClearance, terrainNear, terrainIndex, nearBox, surfaceBelow: () => 0, meshShuts: () => false, insideBox: () => false, fleet: { active: d, selected: d }, terrain: { ver: 1 }, worldObjects: { ver: 0 }, S: B.drone, spawnAt: [0, 0, 0], brt: { rt }, D2R, cfg: { comps: [{ type: "motor", pos: [0.1, 0, 0] }] },
  droneOn: () => false, pilot: { held: new Map(), level: 'normal' }, pilotSpeed: () => ({ stick: 0.5 }), isHeld: () => false, clamp: (v, a, b) => Math.max(a, Math.min(b, v)), qmat: qz, STICK_THROTTLE_RATE: 0.5 });
vm.runInContext(fs.readFileSync(path.join(__dirname, '../js/defaults-data.js'), 'utf8'), ctx);
vm.runInContext(fs.readFileSync(path.join(__dirname, '../js/fly-to.js'), 'utf8') + sticks, ctx);
const go = sec => { for (let i = 0; i < sec / 0.02 && d.routeRun; i++) { ctx.stepFlyTo(0.02); ctx.pilotSticks(rt, 0.02); F.run(0.02); } ctx.pilotSticks(rt, 0.02); };
const off = p => Math.hypot(...p.map((v, k) => v - B.drone.p[k])), at = () => [...B.drone.p].map(v => v.toFixed(2)).join(', ');
CHECK(/Take off/.test(ctx.flyTo(1, 0, 1)), 'on the ground: take off first');
F.run(0.5); F.set({ sequential: 0, arm: 1 }); F.until(() => F.phase() === 2, 10); F.set({ fly: 1 }); F.until(() => F.show().holdState === 2, 20);
CHECK(F.phase() === 4 && /climbing/.test(ctx.flyToUnavailable()), `holding its place, still climbing (${at()}): no setting off from there: ${ctx.flyToUnavailable()}`);
ctx.flyTo(0.5, 0, F.z()); go(0.1); CHECK(F.phase() === 4 && !!d.routeRun, `but a target of its own is flown to: ${d.routeMessage || 'on its way'}`); ctx.endFlyTo(''); go(0);
F.until(() => F.phase() === 5, 20); CHECK(ctx.flyToUnavailable() === '', `at its height: ${at()}`); F.run(1);
CHECK(ctx.flyTo(1.5, -1, 1.3, 90 * D2R) === '', 'holding: it goes'); go(60);
CHECK(/^Target reached/.test(d.routeMessage) && off([1.5, -1, 1.3]) < 0.12 && Math.abs(B.drone.attitude().yaw - Math.PI / 2) < 0.1, `a target, its height and heading: ${d.routeMessage} at ${at()} facing ${(B.drone.attitude().yaw / D2R).toFixed(0)}°`);
F.run(3); CHECK(off([1.5, -1, 1.3]) < 0.15, `and stays there: ${at()}`);
ctx.flyHome(); go(60);
CHECK(/^Back where/.test(d.routeMessage) && Math.hypot(B.drone.p[0], B.drone.p[1]) < 0.12, `Home, facing as it did: ${at()}`);
// Round what is in the way, without stopping at each turn; as near as it fits; and another way when the map changes on it
const wall = (lo, hi) => { boxes.push({ lo, hi }); ctx.terrain.ver++; }, gap = p => Math.min(9, ...boxes.map(b => Math.hypot(...p.map((v, k) => Math.max(b.lo[k] - v, 0, v - b.hi[k])))));
const watch = sec => { let least = 9, stops = 0, was = 1; for (let i = 0; i < sec / 0.02 && d.routeRun; i++) { ctx.stepFlyTo(0.02); ctx.pilotSticks(rt, 0.02); F.run(0.02); least = Math.min(least, gap([...B.drone.p])); const v = Math.hypot(...B.drone.v); if (v < 0.04 && was >= 0.04 && i > 100) stops++; was = v; } return { least, stops }; };
wall([1, -1.5, 0], [1.2, 1.5, 6]);
CHECK(ctx.flyTo(2.4, 0, F.z()) === '' && d.routeRun.points.length >= 3, `a wall in the way: ${d.routeRun?.points.length} points round it`);
let w = watch(90); CHECK(/^Target reached/.test(d.routeMessage) && off([2.4, 0, B.drone.p[2]]) < 0.12 && w.least > ctx.routeRadius() - 0.1 && w.stops <= 1, `${d.routeMessage} at ${at()}, never nearer the wall than ${w.least.toFixed(2)} m, ${w.stops} stops`);
ctx.flyHome(); go(4); wall([1, -4, 0], [1.2, -1.5, 6]); wall([1, 1.5, 0], [1.2, 2.6, 6]); w = watch(120);
CHECK(/^Back where/.test(d.routeMessage) && w.least > ctx.routeRadius() - 0.1, `the map changed on the way: ${d.routeMessage} at ${at()}, ${w.least.toFixed(2)} m from the walls at least`);
wall([1.8, -0.4, 0], [2.6, 0.4, 6]); ctx.flyTo(2.2, 0, F.z()); w = watch(120);
CHECK(/^As near as it can get/.test(d.routeMessage) && w.least > ctx.routeRadius() - 0.1, `a spot inside something: ${d.routeMessage}`);
boxes.length = 0; ctx.terrain.ver++; ctx.flyHome(); go(60);
const grid = { n: [41, 41, 21], res: 0.1, origin: [-2.05, -2.05, 0], cells: new Uint8Array(41 * 41 * 21).fill(1) }, planner = require('../js/room-route.js').roomPlanner(grid, ctx.routeRadius());
const a = ctx.routeCell(grid, [...B.drone.p]), route = planner.plan(a, a + 5 + 41 * (4 + 41 * -3));
CHECK(ctx.startRoomFlight(grid, planner, route, ctx.roomWorldVersion(), ctx.routeRadius()) === '', 'a route that also changes height starts'); go(90);
CHECK(/^Route reached/.test(d.routeMessage) && off(route.waypoints.at(-1)) < 0.12, `${route.turns.length} points: ${d.routeMessage} at ${at()}`);
ctx.flyTo(0, 0, 1); go(1); ctx.pilot.held.set('fwd', 1); go(1); ctx.pilot.held.clear();
CHECK(d.routeMessage === 'You took over.' && rt.auto === null && F.k.pitch === 0, 'a key ends it, and its sticks go back to the middle');
F.run(2); ctx.flyTo(6, 0, 1); go(0.5); B.cfg.flow.quality = 0.02; go(0.3);
CHECK(!!d.routeRun, 'the camera gone for a moment: it flies on'); go(8);
CHECK(/no longer holds/.test(d.routeMessage), 'gone for longer, it no longer knows its speed: it ends');
console.log(bad ? bad + ' FAILED' : 'all ok'); process.exit(bad ? 1 : 0);
