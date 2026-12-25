// Where the program wants the drone and where it thinks it is (js/rt-program.js rtGoals), and the 3D view that follows
// the real drone by it (js/drone-follow.js followStep): the flight program flown on the bench, its telemetry as the
// drone link publishes it (50 a second, with gaps), against where the bench's drone really is. Also a program from
// before it showed its speed and its lean.
//   node tools/test_drone_follow.js
'use strict';
const fs = require('fs'), path = require('path'), vm = require('vm');
const { flightBench, roughAir, D } = require('./flight_pi_bench.js');
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const read = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
const link = read('drone-link.js'), quat = link.slice(link.indexOf('function eulerQuat'), link.indexOf('function dlRenderBtn'));
const { followStep, followNew } = vm.runInThisContext(`(() => { ${read('math.js')}\n${quat}\nconst TELEMETRY = { listeners: new Set() }, module = { exports: {} };\n${read('drone-follow.js').replace("'use strict';", '')}\nreturn module.exports; })()`);

/* ── the goals by their names ── */
{
  const P = rtPanel({ show: ['height'], pi: { show: ['holdState', 'forwardM', 'leftM', 'heightGoal'] }, knobs: [{ name: 'leanRoll', from: 'pi' }, { name: 'leanPitch', from: 'pi' }] });
  const at = (pi, show = [['height', 0.7]]) => rtGoals(P, show, pi), out = [0.1, -0.05], g = at({ show: [2, 0.1, -0.2, 0.8], out });
  CHECK(g.place.forward === 0.1 && g.place.left === -0.2 && Math.abs(g.climb - 0.1) < 1e-9 && !('speed' in g) && Math.abs(g.lean.roll - Math.asin(0.1) * D) < 1e-6, 'holding: its place off the spot, the height still to go, the lean its Pi sets');
  for (const hold of [0, 1, 3, 4]) { const x = at({ show: [hold, 0, 0, 0.8], out }); CHECK(x.hold === hold && !x.place && !x.lean, `${RT_HOLD[hold]}: no place (its zeros aren't "on the spot"), no lean it can't know`); }
  CHECK(!at(null).place && at(null).climb === undefined && !at({ show: [2, NaN, NaN, 0.8], out }).place, 'the Pi not heard, or values left out of the telemetry: nothing made up');
  const U = rtPanel({ show: [], pi: { show: ['holdState', 'forwardM', 'leftM', 'holdSure'] } });
  CHECK(rtGoals(U, [], { show: [2, 0, 0, 0.6], out: [] }).sure === 0.6 && rtGoals(U, [], { show: [3, 0, 0, 0], out: [] }).sure === undefined, 'how sure it is of its place, while it holds one');
  const Q = rtPanel({ show: ['fx', 'fy'], goals: { forward: 'fx', left: 'fy' } });
  CHECK(rtGoals(Q, [['fx', 1], ['fy', 2]], null).place.left === 2 && rtHoldsPlace(Q) && !rtHoldsPlace(rtPanel({ show: ['roll'] })), 'a program of your own: its names, from the panel\'s goals');
  const bad = p => { try { rtPanel(p); return ''; } catch (e) { return e.message; } };
  CHECK(/not one of/.test(bad({ show: ['a'], goals: { nope: 'a' } })) && /isn't in show/.test(bad({ show: ['a'], goals: { forward: 'b' } })), 'goals: an unknown one, or a value not shown, is refused');
}

/* ── flown ── */
// The bench's flight as telemetry, each reading given to the follower. gaps: one in so many seconds 0.3 s long
function followed(G, { gaps = 0 } = {}) {
  const F = followNew(), d = G.B.drone, P = G.C.panel; let next = 0, quiet = 0;
  G.each = () => {
    if (d.t < next) return; next = d.t + 0.02;
    if (gaps && d.t % gaps < 0.3) { quiet++; return; }
    const show = P.show.map((n, i) => [n, +G.B.show[i]]), v = Object.fromEntries(show), a = d.attitude();
    G.last = { time: d.t, attitude: { roll: v.roll, pitch: v.pitch, yaw: a.yaw * D }, motors: G.motors(), goals: rtGoals(P, show, G.B.pi.show.length ? G.B.pi : null) };
    followStep(F, G.last);
  };
  return F;
}
const off = (F, G, p0, f0) => Math.hypot(F.x - f0[0] - (G.B.drone.p[0] - p0[0]), F.y - f0[1] - (G.B.drone.p[1] - p0[1]));
function flight(what, opt, gaps, most) {
  const G = flightBench(opt), F = followed(G, { gaps }), d = G.B.drone; G.run(0.5); G.set({ arm: 1, sequential: 0, liftHeight: 1 }); G.until(() => G.phase() === 2, 8);
  G.set({ fly: 1 }); G.run(0.6); const lift = G.last.goals.climb;
  G.until(() => G.show().holdState === 2 && G.phase() === 5, 15); G.run(2);
  const p0 = [...d.p], f0 = [F.x, F.y]; let worst = 0, high = 0;
  CHECK(Math.abs(F.spot[0] - F.x) < 0.1 && Math.abs(F.want - 1) < 0.04, `${what}: hovering, the target is the spot it holds, at 1 m (${F.want.toFixed(2)})`);
  const go = (k, s) => { G.set(k); G.run(s, () => { worst = Math.max(worst, off(F, G, p0, f0)); high = Math.max(high, Math.abs(F.h - d.p[2])); }); };
  go({ pitch: 0.4 }, 1.5); go({ pitch: 0 }, 2); go({ yaw: 0.6 }, 1.5); go({ yaw: 0 }, 1.5); go({ pitch: 0.4, roll: 0.3 }, 1.2); go({ pitch: 0, roll: 0 }, 2.5);
  const far = Math.hypot(d.p[0] - p0[0], d.p[1] - p0[1]);
  CHECK(far > 1 && worst < most, `${what}: flown ${far.toFixed(1)} m and turned by the sticks, the view is at most ${(100 * worst).toFixed(0)} cm from the drone`);
  CHECK(high < 0.15, `${what}: its height within ${(100 * high).toFixed(0)} cm`);
  return { G, F, lift };
}
{
  const { G, F, lift } = flight('the flight program', {}, 0, 0.2);
  CHECK(lift > 0.8, `lifting off it wants to go up (${lift.toFixed(2)} m)`);
  const N = followNew(), late = { ...G.last, attitude: { ...G.last.attitude, yaw: 0 } }; followStep(N, { ...late, goals: {} }); followStep(N, late);   // (its program is known a moment later; the page counts its turns from now on)
  const apart = Math.hypot(N.x - F.x, N.y - F.y, N.h - F.h), way = q => Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)) * D, turned = Math.abs(((way(N.q) - way(F.q) + 540) % 360) - 180);
  CHECK(Math.hypot(N.x, N.y) > 1 && Math.abs(way(F.q)) > 20 && apart < 0.15 && turned < 5, `a page opened while it flies shows it ${Math.hypot(N.x, N.y).toFixed(1)} m from its start and turned ${way(N.q).toFixed(0)}°, as the one that was there (${(100 * apart).toFixed(0)} cm and ${turned.toFixed(1)}° apart)`);
  // a stick while it doesn't hold its place: the lean asked for is the stick's, and the drone takes it
  G.press('holdPosition'); G.run(1); G.set({ roll: 0.5 }); G.run(0.8); const g = G.last.goals;
  CHECK(g.hold === 0 && !g.place && g.lean.roll > 5 && Math.abs(G.last.attitude.roll - g.lean.roll) < 2, `position hold off, the stick to the right: asked to lean ${g.lean.roll.toFixed(1)}°, leans ${G.last.attitude.roll.toFixed(1)}°`);
  const p1 = [...G.B.drone.p], f1 = [F.x, F.y]; G.run(0.7); G.set({ roll: 0 }); G.run(0.5); const went = Math.hypot(G.B.drone.p[0] - p1[0], G.B.drone.p[1] - p1[1]);
  CHECK(went > 0.3 && off(F, G, p1, f1) < 0.15 && F.spot === null, `no spot to hold: no target, and the view still follows by the drone's own map (${went.toFixed(1)} m on, ${(100 * off(F, G, p1, f1)).toFixed(0)} cm off)`);
  G.press('holdPosition'); G.run(4); G.set({ fly: 0 }); G.until(() => G.phase() === 6, 2); G.run(0.5); CHECK(G.last.goals.climb < -0.5, `landing, it wants the floor (${G.last.goals.climb.toFixed(2)} m)`);
}
flight('with gaps in the telemetry', {}, 2, 0.8);   // (15 to 73 cm, by which moment of the move a gap falls on)
{   // a program from before: no speed, no lean shown
  const proj = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json'), 'utf8')), p = JSON.parse(proj.panel), gone = ['rollGoal', 'pitchGoal', 'speedFwd', 'speedLeft', 'holdSure'];
  p.pi.show = p.pi.show.filter(n => !gone.includes(n)); proj.panel = JSON.stringify(p); proj.files.pi = proj.files.pi.replace(/,\s*\/\/ the lean asked for[\s\S]*?holdSure: [^\n]*\}/, ' }');
  const old = path.join(require('os').tmpdir(), `flight-pi-old-${process.pid}.json`); fs.writeFileSync(old, JSON.stringify(proj));
  try {
    const { G } = flight('a program that shows no speed', { project: old }, 0, 0.6), g = G.last.goals;
    CHECK(!g.speed && g.lean && g.place, 'it still has its place and, holding, its lean');
  } finally { fs.unlinkSync(old); }
}
{   // blown about: the gauge says what the drone does, as the drone knows it
  const G = flightBench({ bench: { lag: 0.05 } }), F = followed(G), d = G.B.drone, air = roughAir(G.B, { seed: 77 }); G.run(0.5); G.set({ arm: 1, sequential: 0, liftHeight: 1 }); G.until(() => G.phase() === 2, 8); G.set({ fly: 1 }); G.run(9); air.on = true;
  const p0 = [...d.p], f0 = [F.x, F.y]; G.run(10); d.v[1] += 0.8; G.run(0.4);
  CHECK(G.last.goals.place.left > 0.08 && G.last.goals.speed && G.last.goals.lean.roll > 1, `shoved to the left in a draught: ${(100 * G.last.goals.place.left).toFixed(0)} cm left of its spot, and it leans right (${G.last.goals.lean.roll.toFixed(1)}°) to come back`);
  G.run(4); CHECK(off(F, G, p0, f0) < 0.5, `14 s in the draught: ${(100 * off(F, G, p0, f0)).toFixed(0)} cm between the view and the drone`);
}
console.log(fails ? `${fails} FAILED` : 'all passed'); process.exit(fails ? 1 : 0);
