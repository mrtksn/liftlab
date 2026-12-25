'use strict';
// Flying by the live map (the flight program's nav, defaults/programs/flight-pi.json, with runner/nav/near_core.c as the
// page has it, js/near.js) on the bench: a room of boxes, its light map sent as the base sends it. The sticks at a wall,
// along it, into what nobody has seen, a goal behind a wall, a goal nobody can reach, and the map that stops coming.
const { flightBench, realDrone } = require('./flight_pi_bench.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['near-wasm.js', 'near.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });
let bad = 0; const CHECK = (ok, what) => { if (!ok) bad++; console.log((ok ? 'ok   ' : 'FAIL ') + what); };
const LETTERS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_', N = 48, CELL = 0.15, BODY = 0.3;

function flight(F, boxes, unseen = () => false, look = 0) {
  const B = F.B, show = F.C.panel.pi.show, near = B.near = new NearMap(), at = n => show.indexOf(n);
  const W = { F, near, boxes, sending: true, least: 9, fastest: 0 };
  near.line(`space body ${BODY} 0.12 ${at('mapX')} ${at('mapY')} ${at('aboveStart')} ${at('heading')} ${look}`, 0);
  // (its own frame: as it knows its place, from where it lifted off)
  W.send = () => {
    const me = F.show(), p = B.drone.p, off = [p[0] - me.mapX, p[1] - me.mapY, p[2] - me.aboveStart], ox = Math.floor(me.mapX / CELL) - N / 2, oy = Math.floor(me.mapY / CELL) - N / 2;
    for (let k = Math.floor((me.aboveStart - 0.4) / CELL); k <= Math.floor((me.aboveStart + 0.4) / CELL); k++) {
      let s = '', was = -1, run = 0; const put = () => { while (run > 0) { const n = Math.min(79, run); s += n < 16 ? LETTERS[was << 4 | n - 1] : LETTERS[was << 4 | 15] + LETTERS[n - 16]; run -= n; } };
      for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) {
        const x = (i + ox) * CELL + off[0], y = (j + oy) * CELL + off[1], z = k * CELL + off[2];
        const v = boxes.some(b => x < b[1][0] && x + CELL > b[0][0] && y < b[1][1] && y + CELL > b[0][1] && z < b[1][2] && z + CELL > b[0][2]) ? 2 : unseen(x, y) ? 0 : 1;
        if (v !== was) { put(); was = v; run = 0; } run++;
      }
      put(); near.line(`space map ${CELL * 100} ${k} ${ox} ${oy} ${s}`, B.drone.t);
    }
  };
  let next = 0; W.gap = () => Math.min(9, ...boxes.map(b => Math.hypot(...[0, 1].map(k => Math.max(b[0][k] - B.drone.p[k], 0, B.drone.p[k] - b[1][k])))));
  F.each = () => { if (W.sending && B.drone.t >= next && F.phase() >= 3) { next = B.drone.t + 0.3; W.send(); if (W.to) near.line(W.to, B.drone.t); } if (F.phase() === 5) { W.least = Math.min(W.least, W.gap()); W.fastest = Math.max(W.fastest, Math.hypot(B.drone.v[0], B.drone.v[1])); } };
  W.goal = (x, y) => { const me = F.show(), p = B.drone.p; near.line(W.to = `space goal ${(x - p[0] + me.mapX).toFixed(3)} ${(y - p[1] + me.mapY).toFixed(3)}`, B.drone.t); };   // (said again with the map, as the base does)
  W.own = () => { const me = F.show(), p = B.drone.p; return [p[0] - me.mapX, p[1] - me.mapY]; };   // (how far off its own place is)
  W.reset = () => { W.least = 9; W.fastest = 0; F.mark(); };
  F.run(0.5); F.set({ sequential: 0, arm: 1 }); F.until(() => F.phase() === 2, 10); F.set({ fly: 1 }); W.up = F.until(() => F.phase() === 5 && F.show().holdState === 2, 30); F.run(1); W.reset();
  return W;
}
const wall = (x0, y0, x1, y1) => [[x0, y0, 0], [x1, y1, 3]], ROOM = [wall(-3, -3, 3.4, -2.8), wall(-3, 2.8, 3.4, 3), wall(-3, -3, -2.8, 3), wall(3.2, -3, 3.4, 3)];
const at = F => [...F.B.drone.p].map(v => v.toFixed(2)).join(', ');

for (const [name, make] of [['the default drone', flightBench], ['the toy drone as measured', realDrone]]) {
  console.log(name);
  const F = make(), W = flight(F, [...ROOM, wall(1.5, -3, 1.7, 1.2)]); CHECK(W.up > 0 && F.B.near.have, `up, holding, a map around it: ${at(F)}`);
  F.set({ pitch: 1, stickSpeed: 4 }); F.run(4); const fast = W.fastest;
  CHECK(W.least > BODY - 0.12 && F.B.drone.p[0] > 0.9 && fast > 0.4 && F.phase() === 5, `the stick full ahead at a wall 1.5 m away: ${fast.toFixed(2)} m/s, it stops ${W.least.toFixed(2)} m before it, at ${at(F)}`);
  CHECK(F.saidAny(/navigation: held back/), 'and says so: ' + F.said().filter(x => /navigation/.test(x)).join(' | '));
  W.reset(); F.set({ pitch: 1, roll: 0.5 }); const y0 = F.B.drone.p[1]; F.run(3);
  CHECK(y0 - F.B.drone.p[1] > 0.5 && W.least > BODY - 0.12, `pushed at it aslant it glides along: ${(y0 - F.B.drone.p[1]).toFixed(2)} m, never nearer than ${W.least.toFixed(2)} m`);
  F.set({ pitch: 0, roll: 0 }); F.run(2); W.goal(-0.5, 0); F.run(12); W.reset(); W.goal(2.5, -1); const o = W.own(); F.run(30);
  // (by its own reckoning, which drifts a few decimetres on the way: here nothing puts that right, as the map does in flight)
  const e = W.own(), p = F.B.drone.p.map((v, i) => v - (i < 2 ? e[i] - o[i] : 0)); CHECK(Math.hypot(p[0] - 2.5, p[1] + 1) < 0.25 && Math.hypot(e[0] - o[0], e[1] - o[1]) < 0.6 && W.least > BODY - 0.1, `a goal behind the wall: round it to ${at(F)}, never nearer to anything than ${W.least.toFixed(2)} m, ${W.fastest.toFixed(2)} m/s`);
  CHECK(F.saidAny(/navigation: there/), F.said().filter(x => /navigation/.test(x)).join(' | '));
  W.reset(); W.boxes.push(wall(1.5, 1.2, 1.7, 3)); W.goal(0, 0); F.run(20);
  CHECK(F.B.drone.p[0] > 1.9 && W.least > BODY - 0.12 && F.saidAny(/navigation: no way there/), `the way shut meanwhile: it waits at ${at(F)}: ${F.said().filter(x => /navigation/.test(x)).join(' | ')}`);
}
{ const F = flightBench(), W = flight(F, ROOM, x => x > 0.6); W.goal(2, 0); F.run(8);
  CHECK(F.B.drone.p[0] < 0.75, `nobody has looked beyond 0.6 m: a goal there isn't flown to: ${at(F)}`);
  W.near.line('space goal none', F.B.drone.t); W.to = null; W.reset(); F.set({ pitch: 1 }); F.run(3); CHECK(F.B.drone.p[0] > 0.9 && W.fastest < 0.55, `with the stick it goes in, slowly: ${W.fastest.toFixed(2)} m/s`); }
// Cameras 70° across, looking ahead, behind, or both: they have seen what was in front of them, up to the first thing there
for (const [what, ways, bits] of [['a camera that looks ahead', [0], 1], ['one that looks behind', [180], 256], ['one ahead and one behind', [0, 180], 257]]) {
  const seen = new Set(), key = (x, y) => Math.round(x / CELL) + ',' + Math.round(y / CELL); let F = null, W = null;
  const look = () => { const p = F.B.drone.p, yaw = -F.show().heading * Math.PI / 180; for (const way of ways) for (let a = way - 35; a <= way + 35; a += 1.5) for (let d = 0; d < 4; d += CELL / 2) { const x = p[0] + d * Math.cos(yaw + a * Math.PI / 180), y = p[1] + d * Math.sin(yaw + a * Math.PI / 180); seen.add(key(x, y)); if (W && W.boxes.some(b => x > b[0][0] && x < b[1][0] && y > b[0][1] && y < b[1][1])) break; } for (let i = -2; i <= 2; i++) for (let j = -2; j <= 2; j++) seen.add(key(p[0] + i * CELL, p[1] + j * CELL)); };
  F = flightBench(); const boxes = [...ROOM, wall(-1.2, -3, -1, 1)]; W = flight(F, boxes, (x, y) => { let n = 0; for (const a of [0, 1]) for (const b of [0, 1]) if (seen.has(key(x + a * CELL, y + b * CELL))) n++; return n < 1; }, bits); let turned = 0, was = null;
  const each = F.each; let next = 0; F.each = () => { if (F.B.drone.t >= next) { next = F.B.drone.t + 0.25; look(); } each(); const h = F.show().heading; if (was != null) turned += Math.abs(((h - was + 540) % 360) - 180); was = h; };
  F.run(1); W.reset(); turned = 0; W.goal(-2.2, -1.5); F.run(45); const p = F.B.drone.p;
  CHECK(Math.hypot(p[0] + 2.2, p[1] + 1.5) < 0.3 && W.least > BODY - 0.1, `${what}, a goal behind the drone and behind a wall: it gets to ${at(F)}, turning ${turned.toFixed(0)}° in all, never nearer than ${W.least.toFixed(2)} m: ${F.said().filter(x => /navigation/.test(x)).join(' | ')}`); }
{ const F = flightBench(), W = flight(F, ROOM); W.goal(-2.4, -2.4); F.run(0.6); W.sending = false; F.run(6); const p = [...F.B.drone.p], far = Math.hypot(p[0] + 2.4, p[1] + 2.4); W.sending = true; W.to = null; F.run(6); const q = F.B.drone.p;
  CHECK(far < 3 && far > 0.6 && Math.hypot(q[0] - p[0], q[1] - p[1]) < 0.25, `the base silent on the way to a goal, then only its map again: it stays, ${far.toFixed(1)} m from it (6 s later ${Math.hypot(q[0] + 2.4, q[1] + 2.4).toFixed(1)})`); }
{ const F = flightBench(), W = flight(F, ROOM); W.sending = false; F.set({ pitch: 1 }); F.run(3.2); F.set({ pitch: 0 }); F.run(1); const says = F.saidAny(/the map no longer comes/), words = F.said().filter(x => /navigation/.test(x)).join(' | '); W.reset(); F.set({ pitch: -1 }); F.run(3);
  CHECK(W.fastest < 0.45 && says, `the map stopped coming: ${W.fastest.toFixed(2)} m/s at most: ${words}`);
  F.run(14); CHECK(W.least > BODY - 0.1, `and still not into the wall it knew of: ${W.least.toFixed(2)} m`);
  F.set({ pitch: 0 }); W.near.line('space off', F.B.drone.t); F.run(1); CHECK(F.saidAny(/navigation off/), 'off'); }
{ const F = flightBench(), W = flight(F, ROOM); W.sending = false; W.near.line('space off', F.B.drone.t); F.set({ pitch: 0.5 }); F.run(1); CHECK(W.fastest > 0.8, `off, it flies as it always did: ${W.fastest.toFixed(2)} m/s`); }
console.log(bad ? bad + ' FAILED' : 'all ok'); process.exit(bad ? 1 : 0);
