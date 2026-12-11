// Flying by commands (defaults/programs/position-hold-pi.json, the Pi's flyCommands) on the bench (js/fc-bench.js):
// three channels, each on its own: turn (degrees at a speed, then it holds there), forward/back and sideways (a speed
// for some seconds, along the drone's own axes). A new command on a channel replaces what it was doing, one of 0 ends
// it, Stop ends all three. A turn and a forward move together fly an arc; ending the move mid-turn lets the turn go on.
//   node tools/test_fly_commands.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
for (const f of ['rt-program.js', 'fc-bench.js']) vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8'), { filename: f });

let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };
const D = 180 / Math.PI;

const proj = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'position-hold-pi.json'), 'utf8'));
const C = rtCompile(proj);
CHECK(!C.errors.length, 'it compiles: ' + JSON.stringify(C.errors || []));
if (C.errors.length) process.exit(1);
CHECK(C.P.code.length <= 3072 && C.panel.knobs.length <= RT_KNOB_MAX,
  `the flight controller's side fits an older firmware too: ${C.P.code.length}/3072 words; ${C.panel.knobs.length}/${RT_KNOB_MAX} knobs`);
const cons = JSON.parse(proj.constants);

// A bench drone, hovering about 0.6 m up on a pilot's throttle, holding position.
function flight() {
  const bench = JSON.parse(proj.bench); bench.rope = { on: false };
  const B = new FcBench(benchConfig(bench)); B.load(C, proj.files); B.ctl('clear');
  const names = C.panel.knobs.map(k => k.name), def = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
  const F = { B, sliders: {}, pilot: false, logs: 0 };
  F.show = () => ({ ...Object.fromEntries(C.panel.show.map((n, i) => [n, +B.show[i]])), ...Object.fromEntries(C.panel.pi.show.map((n, i) => [n, +B.pi.show[i]])) });
  F.run = (sec, each) => {
    for (let i = 0; i < sec * B.cfg.rate; i++) {
      const k = { ...F.sliders, ...(F.down || {}) };
      if (F.pilot) k.throttle = Math.min(0.85, Math.max(0.4, 0.655 + 0.25 * (0.6 - B.drone.p[2]) - 0.25 * B.drone.v[2]));
      B.tick(names.map(n => k[n] ?? def[n])); if (each) each();
    }
  };
  F.press = (name, sliders = {}) => { Object.assign(F.sliders, sliders); F.down = { [name]: 1 }; F.run(0.05); F.down = null; F.run(0.05); };
  F.said = label => B.logs.slice(F.logs).some(l => ((l.pi ? C.pi.sites : C.sites)[l.site].parts[0].label || '').startsWith(label));
  F.mark = () => { F.logs = B.logs.length; };
  F.yaw = () => B.drone.attitude().yaw * D;                       // + left, as the drone's own heading
  F.xy = () => [B.drone.p[0], B.drone.p[1]];
  F.lean = () => { const a = B.drone.attitude(); return Math.max(Math.abs(a.roll), Math.abs(a.pitch)) * D; };
  F.run(0.3); F.press('setLevel');
  const c = 0.5, s = Math.sqrt(3) / 2; B.cfg.imu = [c, 0, s, 0, 1, 0, -s, 0, c]; F.run(0.2); F.press('setNose');
  B.cfg.imu = [1, 0, 0, 0, 1, 0, 0, 0, 1]; F.run(0.3);
  return F;
}
const takeOff = F => { F.sliders.throttle = 0.05; F.press('startHover'); F.run(1.2); F.sliders.throttle = 0.72; F.run(1.0); F.pilot = true; F.run(2); };
const hold = F => { F.press('holdPosition'); F.run(1.5); };
// the angle from a to b (deg), and a displacement in the drone's axes as they were at heading yaw (deg): [forward, right]
const turned = (a, b) => ((b - a + 540) % 360) - 180;
const along = (p0, p1, yaw) => { const dx = p1[0] - p0[0], dy = p1[1] - p0[1], c = Math.cos(yaw / D), s = Math.sin(yaw / D); return [dx * c + dy * s, dx * s - dy * c]; };

// 1. Not flying: refused, and says why. Hovering without Hold position: a move turns position hold on, and starts
// once it holds (a second of good flow). Over a floor the camera can't see: after C.moveWait s it says why.
{
  const F = flight(); F.mark(); F.press('turn'); F.run(0.2);
  CHECK(F.said('command refused: hover first'), 'on the ground: a command is refused (hover first)');
  takeOff(F); F.mark();
  const y = F.yaw(), p0 = F.xy();
  F.press('forward', { fwdSpeed: 0.4, moveTime: 2 });
  const asked = F.show().holdState; F.run(8);
  const d = along(p0, F.xy(), y);
  CHECK(asked === 1 && F.said('  position hold first') && F.show().holdState === 2 && Math.abs(d[0] - 0.4 * cons.moveSpeed * 2) < 0.06,
    `hovering without Hold position: Forward turns it on (state ${asked}), and moves once it holds: ${(d[0] * 100).toFixed(0)} cm`);
  F.press('holdPosition'); F.run(0.5);
  F.B.cfg.flow.quality = 0.05; F.mark(); const p1 = F.xy();
  F.press('sideways', { sideSpeed: 0.4, moveTime: 2 }); F.run(cons.moveWait + 1);
  const said = F.B.logs.slice(F.logs).find(l => l.pi && (C.pi.sites[l.site].parts[0].label || '').startsWith('move refused: no position hold'));
  CHECK(!!said && F.show().moveRight === 0 && F.show().holdState !== 2,
    'a dark floor: no hold, and after ' + cons.moveWait + ' s it says why (' + (said ? Array.from(said.vals).map(v => +(+v).toFixed(2)).join(' ') : 'nothing') +
    `: the wait, flow quality and what it needs, range and what it needs); the move never starts (drifted ${(Math.hypot(F.xy()[0] - p1[0], F.xy()[1] - p1[1]) * 100).toFixed(0)} cm, unheld)`);
}

// 2. Turn 90° right at 0.5 (30°/s): about 45° after 1.5 s, there after 3 s, and it holds there; it stays put meanwhile.
{
  const F = flight(); takeOff(F); hold(F);
  const y0 = F.yaw(), p0 = F.xy(); let far = 0;
  F.press('turn', { turnDeg: 90, turnSpeed: 0.5 });
  F.run(1.4, () => { far = Math.max(far, Math.hypot(F.xy()[0] - p0[0], F.xy()[1] - p0[1])); });
  const half = -turned(y0, F.yaw());
  let over = 0;
  F.run(4, () => { over = Math.max(over, -turned(y0, F.yaw()) - 90); far = Math.max(far, Math.hypot(F.xy()[0] - p0[0], F.xy()[1] - p0[1])); });
  const end = -turned(y0, F.yaw());
  CHECK(Math.abs(half - 45) < 12 && Math.abs(end - 90) < 3 && over < 6,
    `turn 90° right at 0.5: ${half.toFixed(0)}° after 1.5 s, ${end.toFixed(1)}° after 5.5 s (past it by ${Math.max(0, over).toFixed(1)}° at most)`);
  CHECK(Math.abs(F.show().heading - end) < 3 && Math.abs(F.show().headingGoal - 90) < 0.5 && far < 0.15 && F.lean() < 3,
    `it reads ${F.show().heading.toFixed(1)}° (goal ${F.show().headingGoal.toFixed(0)}°), stayed within ${(far * 100).toFixed(0)} cm, level within ${F.lean().toFixed(1)}°`);
  F.run(3);
  CHECK(Math.abs(-turned(y0, F.yaw()) - 90) < 2, `and holds there: ${(-turned(y0, F.yaw())).toFixed(1)}° 3 s later`);
}

// 3. Forward at 0.4 for 2.1 s (0.2 m/s: 0.42 m), then it holds there. Sideways right at 0.4 for 2 s: 0.4 m right.
{
  const F = flight(); takeOff(F); hold(F);
  let y = F.yaw(), p0 = F.xy();
  F.press('forward', { fwdSpeed: 0.4, moveTime: 2.1 }); F.run(6);
  let d = along(p0, F.xy(), y);
  const p1 = F.xy(); F.run(3); const still = Math.hypot(F.xy()[0] - p1[0], F.xy()[1] - p1[1]);
  const want = 0.4 * cons.moveSpeed * 2.1;
  CHECK(Math.abs(d[0] - want) < 0.06 && Math.abs(d[1]) < 0.06 && still < 0.03,
    `forward at 0.4 for 2.1 s: ${(d[0] * 100).toFixed(0)} cm forward (${(want * 100).toFixed(0)}), ${(d[1] * 100).toFixed(0)} cm aside, then held within ${(still * 100).toFixed(0)} cm`);
  y = F.yaw(); p0 = F.xy();
  F.press('sideways', { sideSpeed: 0.4, moveTime: 2 }); F.run(6);
  d = along(p0, F.xy(), y);
  CHECK(Math.abs(d[1] - 0.4 * cons.moveSpeed * 2) < 0.06 && Math.abs(d[0]) < 0.06,
    `sideways right at 0.4 for 2 s: ${(d[1] * 100).toFixed(0)} cm right, ${(d[0] * 100).toFixed(0)} cm forward`);
  F.press('forward', { fwdSpeed: -0.4, moveTime: 2 }); p0 = F.xy(); F.run(4);
  d = along(p0, F.xy(), y);
  CHECK(d[0] < -0.3, `back (forward speed −0.4): ${(d[0] * 100).toFixed(0)} cm`);
}

// 4. An arc: forward at 0.4 for 6 s, and 1 s in, turn 90° right at 0.5. It flies on along its nose, so it ends up
// going right: forward of where it started, and right of it, facing right.
{
  const F = flight(); takeOff(F); hold(F);
  const y0 = F.yaw(), p0 = F.xy();
  F.press('forward', { fwdSpeed: 0.4, moveTime: 6 }); F.run(1);
  F.press('turn', { turnDeg: 90, turnSpeed: 0.5 }); F.run(3.5);
  const mid = along(p0, F.xy(), y0);
  F.run(1.5);
  const p1 = F.xy(); F.run(0.5); const v = along(p1, F.xy(), y0);
  CHECK(Math.abs(-turned(y0, F.yaw()) - 90) < 4 && mid[0] > 0.25 && mid[1] > 0.1 && v[1] > 0.06 && Math.abs(v[0]) < 0.03,
    `forward, then turn 90° right on the way: an arc (${(mid[0] * 100).toFixed(0)} cm on, ${(mid[1] * 100).toFixed(0)} cm right at the turn's end), then on to the right (${(v[1] * 200).toFixed(0)} cm/s right, ${(v[0] * 200).toFixed(0)} cm/s on)`);
  F.run(3); const p2 = F.xy(); F.run(2);
  CHECK(Math.hypot(F.xy()[0] - p2[0], F.xy()[1] - p2[1]) < 0.05, 'the move over: it holds there');
}

// 5. Moving and turning, the move ended mid-turn (forward at speed 0): it stops, and the turn goes on to its end.
{
  const F = flight(); takeOff(F); hold(F);
  const y0 = F.yaw();
  F.press('forward', { fwdSpeed: 0.4, moveTime: 8 }); F.press('turn', { turnDeg: 180, turnSpeed: 0.3 }); F.run(1.5);
  F.press('forward', { fwdSpeed: 0 }); F.run(1.5);
  const p1 = F.xy(); F.run(8); const moved = Math.hypot(F.xy()[0] - p1[0], F.xy()[1] - p1[1]);
  CHECK(moved < 0.08 && Math.abs(Math.abs(turned(y0, F.yaw())) - 180) < 4 && F.show().moveFwd === 0,
    `forward ended mid-turn: it stopped (moved ${(moved * 100).toFixed(0)} cm after), the turn went on to ${Math.abs(turned(y0, F.yaw())).toFixed(0)}°`);
}

// 6. A turn replaced: 180° right at 0.3, and 2 s in (about 36°), a turn of 0: it stops there. Then 45° left: from there.
{
  const F = flight(); takeOff(F); hold(F);
  const y0 = F.yaw();
  F.press('turn', { turnDeg: 180, turnSpeed: 0.3 }); F.run(1.95);
  const at = -turned(y0, F.yaw());
  F.press('turn', { turnDeg: 0 });
  const goal = F.show().headingGoal; F.run(3);
  const stop = -turned(y0, F.yaw());
  CHECK(at > 25 && at < 45 && Math.abs(stop - at) < 4 && Math.abs(goal - stop) < 1,
    `a turn of 0 mid-turn: it stops about where it was (${at.toFixed(1)}°): ${stop.toFixed(1)}°, its goal ${goal.toFixed(1)}°`);
  F.press('turn', { turnDeg: -45, turnSpeed: 0.5 }); F.run(4);
  CHECK(Math.abs(-turned(y0, F.yaw()) - (goal - 45)) < 3, `then 45° left from there: ${(-turned(y0, F.yaw())).toFixed(1)}° (${(goal - 45).toFixed(1)}°)`);
}

// 7. Stop ends all three: a move and a turn, then Stop: it holds where it is, facing where it had turned to.
{
  const F = flight(); takeOff(F); hold(F);
  const y0 = F.yaw();
  F.press('forward', { fwdSpeed: 0.4, moveTime: 8 }); F.press('sideways', { sideSpeed: 0.3, moveTime: 8 }); F.press('turn', { turnDeg: 180, turnSpeed: 0.3 });
  F.run(1.5); F.mark(); F.press('stop'); const goal = F.show().headingGoal; F.run(1.5);
  const p1 = F.xy(), h1 = F.yaw(); F.run(3);
  const moved = Math.hypot(F.xy()[0] - p1[0], F.xy()[1] - p1[1]);
  CHECK(F.said('stop') && moved < 0.05 && Math.abs(turned(h1, F.yaw())) < 2 && goal < 60 && F.show().moveFwd === 0 && F.show().moveRight === 0,
    `Stop: it holds (moved ${(moved * 100).toFixed(0)} cm, turned ${Math.abs(turned(h1, F.yaw())).toFixed(1)}° after), facing ${(-turned(y0, F.yaw())).toFixed(0)}°`);
}

// 8. Tracking lost while moving: the move ends and it says so; it levels and holds its heading. Light again: holds.
{
  const F = flight(); takeOff(F); hold(F);
  F.press('forward', { fwdSpeed: 0.4, moveTime: 8 }); F.run(1);
  F.mark(); F.B.cfg.flow.quality = 0.05; F.run(1);
  CHECK(F.said('move ended: position hold lost') && F.show().moveFwd === 0 && F.lean() < 5, `dark mid-move: the move ends, it says so, level within ${F.lean().toFixed(1)}°`);
  F.B.cfg.flow.quality = 1; F.run(2);
  CHECK(F.show().holdState === 2 && F.show().moveFwd === 0, 'light again: it holds where it is, not moving on');
}

// Follow a two-leg level route through the actual position-hold Pi program.
// The bench pilot maintains altitude as in the movement tests above.
{
  const F=flight(); takeOff(F); hold(F);
  const B=F.B, d={}, rt={C,pi:B.pi,knobs:Object.fromEntries(C.panel.knobs.map(k=>[k.name,k.value]))};
  const ctx=vm.createContext({fleet:{active:d,selected:d},live:{state:'off'},terrain:{ver:1},worldObjects:{ver:0},
    S:B.drone,brt:{ready:true,rt},runtimeOn:()=>true,mapperRadius:()=>.1,
    pilot:{held:new Map()},clamp:(v,a,b)=>Math.max(a,Math.min(b,v)),
    qmat:()=>{const y=B.drone.attitude().yaw;return [Math.cos(y),0,0,Math.sin(y)];}});
  vm.runInContext(fs.readFileSync(path.join(__dirname,'../js/route-flight.js'),'utf8'),ctx);
  const grid={n:[41,41,13],res:.1,origin:[-2.05,-2.05,B.drone.p[2]-.65],cells:new Uint8Array(41*41*13).fill(1)};
  const planner=require('../js/room-route.js').roomPlanner(grid,.1);
  const a=ctx.routeCell(grid,B.drone.p), route=planner.plan(a,a+5+41*4);
  CHECK(!ctx.startRoomFlight(grid,planner,route,ctx.roomWorldVersion(),.1),'start simulated Pi route');
  const tick=B.piTick.bind(B);
  B.piTick=kv=>{
    if (B.drone.t+1e-9>=B.pi.next) ctx.applyRoomCommand(rt,kv);
    tick(kv);
  };
  for(let i=0;i<500 && d.routeRun;i++){ctx.stepRoomFlight(.05);F.run(.05);}
  const goal=route.waypoints.at(-1);
  CHECK(d.routeMessage?.startsWith('Route complete') && Math.hypot(...F.xy().map((v,k)=>v-goal[k]))<.1,
    'Pi route through two legs: '+d.routeMessage+' at '+F.xy().map(v=>v.toFixed(2)));
}

console.log(fails ? `${fails} FAILED` : 'flying by commands: ok');
process.exit(fails ? 1 : 0);
