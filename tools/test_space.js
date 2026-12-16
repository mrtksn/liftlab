'use strict';
// The ground's side of the space around the drone (js/space.js): the flight program flown on the bench over tables, its
// telemetry as the page has it; the page's finer floor is right, and what the drone forgot comes back to it.
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
const { flightBench } = require('./flight_pi_bench.js');
for (const f of ['floor-match.js', 'space.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });
const { spaceNew, spaceStep, spaceBack, spaceCut, spacePi, heightNow } = vm.runInThisContext('({ spaceNew, spaceStep, spaceBack, spaceCut, spacePi, heightNow })');
let bad = 0; const CHECK = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) bad++; };

const boxes = [{ x: 1.5, y: 0, w: 1, d: 3, h: 0.4 }], G = flightBench({ piLag: 0.03, limits: true, bench: { boxes } }), D = G.B.drone, panel = G.C.panel, pi = spacePi(G.C.constants), P = spaceNew();
let n = 0, lines = [], answer = false;
const sample = () => { const s = G.show(); const a = D.attitude(); return { time: D.t, baro: D.baro, attitude: { roll: a.roll * 57.2958, pitch: a.pitch * 57.2958, yaw: s.yaw }, goals: rtGoals(panel, panel.show.map(k => [k, s[k]]), { show: panel.pi.show.map(k => s[k]), out: [] }) }; };
G.each = () => {
  if (n++ % 40) return; const s = sample(); spaceStep(P, s, pi);
  if (n % 520 === 1) for (const l of spaceBack(P, s.time, pi)) { lines.push(l); if (answer) { const v = l.split(' ').slice(2).map(Number), f = []; for (let i = 0; i < v.length; i += 3) f.push(v.slice(i, i + 3)); G.B.space({ floor: f }); } }
};
G.run(3); CHECK(P.baro0 != null && !P.cells.size && !P.up, 'standing: no floor yet, the barometer\'s zero taken');
G.set({ arm: 1, liftHeight: 1, stickSpeed: 1 }); G.run(5.5); G.set({ fly: 1 }); G.run(8);
const go = (pitch, s) => { G.set({ pitch }); G.run(s); G.set({ pitch: 0 }); G.run(1.5); };
go(0.5, 4); go(0.5, 6);
const worst = () => Math.max(...[...P.cells.values()].filter(o => { const x = (o.i + 0.5) / 10; return o.n > 2 && Math.abs(x - 1) > 0.12 && Math.abs(x - 2) > 0.12; }).map(o => Math.abs(o.z - D.floor((o.i + 0.5) / 10, (o.j + 0.5) / 10))));
CHECK(D.p[0] > 4.5 && P.cells.size > 30 && worst() < 0.08, `flown ${D.p[0].toFixed(1)} m ahead: ${P.cells.size} squares of 10 cm, each right within ${(100 * worst()).toFixed(0)} cm`);
CHECK(Math.abs(P.baro - P.baro0 - D.p[2]) < 0.6 && Math.abs(heightNow(sample()) - (D.p[2] - D.floor(D.p[0], D.p[1]))) < 0.03, `its heights: ${heightNow(sample()).toFixed(2)} m above the floor, the barometer says ${(P.baro - P.baro0).toFixed(2)}`);
{ const cut = spaceCut(P, 2); CHECK(cut.length === 41 && cut.filter(x => x[0] < -0.2 && x[1] != null).length > 10 && cut.filter(x => x[0] > 0.6).every(x => x[1] == null), 'the cut along its nose: known behind it, unknown ahead'); }
CHECK(!lines.length, `nothing sent while the drone still knows it (${lines.length})`);
// back over the table: its 16 squares of 25 cm hold 4 m, so the start of the way is gone, and comes back from here
answer = true; G.run(1); let near = 0; go(-0.5, 5); go(-0.5, 5); near = D.p[0];
CHECK(near < 1 && lines.length > 0 && lines.every(l => l.length < 300 && /^space floor( -?\d+(\.\d+)?){3,}$/.test(l)), `back to ${near.toFixed(1)} m: ${lines.length} lines of what it had forgotten, the longest ${Math.max(...lines.map(l => l.length))} characters`);
{ const told = lines.flatMap(l => { const v = l.split(' ').slice(2).map(Number), o = []; for (let i = 0; i < v.length; i += 3) o.push(v.slice(i, i + 3)); return o; }); CHECK(told.some(x => x[2] > 0.3) || told.every(x => Math.abs(x[2]) < 0.1), `it told of ${told.length} squares, the highest ${Math.max(...told.map(x => x[2])).toFixed(2)} m`); }
CHECK(G.phase() === 5, 'and it flies on'); const cells = P.cells.size;
G.set({ fly: 0 }); G.run(9); CHECK(!P.up && P.cells.size >= cells, 'landed: the floor stays to look at');
G.set({ fly: 1 }); G.run(6); CHECK(P.up && P.cells.size < cells / 2, 'the next lift-off: another start, another floor');
CHECK(spaceBack(spaceNew(), 0).length === 0 && spaceStep(spaceNew(), { time: 1, goals: {} }).at === null && heightNow({ baro: 3 }) === 3 && heightNow({ height: 1, baro: 3, goals: { height: 0.5 } }) === 0.5, 'a program that doesn\'t say where it is: no floor, the height as before');
console.log(bad ? `${bad} FAILED` : 'all checks passed'); process.exit(bad ? 1 : 0);
