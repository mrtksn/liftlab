'use strict';
// Where the weight sits, read off the motors (js/balance.js): on the flight program's bench, heavy on one side or with a
// weak motor, through lift-off, moving about and landing.
const { Balance, balanceSays, balanceFlying } = require('../js/balance.js');
const { onFeet } = require('./flight_pi_bench.js');
let bad = 0; const CHECK = (ok, what) => { console.log((ok ? 'ok   ' : 'FAIL ') + what); if (!ok) bad++; };
const D = 180 / Math.PI;
const fly = (o, then) => {
  const G = onFeet(o), b = new Balance(), M = BENCH_DEFAULT.motors.map(m => ({ r: [m.x, m.y], F: 1, bend: 0.3 })); let n = 0;
  const feed = () => { if (n++ % 20) return; const s = G.show(); b.add(G.B.drone.t, M, G.motors(), balanceFlying({ show: Object.entries(s) }), [s.gx * D, s.gy * D, s.gz * D]); };
  G.run(0.5, feed); G.set({ arm: 1 }); G.run(5.5, feed); const before = b.at; G.set({ fly: 1 }); G.run(10, feed); const up = b.at; if (then) then(G, feed); return { G, b, before, up, feed };
};
for (const cog of [[0, 0], [0.0064, 0], [-0.004, 0.005]]) {
  const r = fly({ cog }), off = Math.hypot(r.up[0] - cog[0], r.up[1] - cog[1]);
  CHECK(r.before === null && off < 0.0008, `weight ${balanceSays(cog)}: it finds ${balanceSays(r.up)}, ${(1000 * off).toFixed(1)} mm off (nothing said before it flew)`);
}
{
  const r = fly({ cog: [0.005, 0] }, (G, feed) => { G.set({ pitch: 1 }); G.run(1.5, feed); G.set({ pitch: 0 }); G.run(1, feed); }), mid = r.b.at; CHECK(Math.abs(mid[0] - 0.005) < 0.0015 && Math.abs(mid[1]) < 0.0015, `flown about hard: still ${balanceSays(mid)}`);
  r.G.set({ fly: 0 }); r.G.run(10, r.feed); CHECK(r.G.phase() === 2 && Math.abs(r.b.at[0] - 0.005) < 0.002, `landed: it keeps what it found (${balanceSays(r.b.at)})`);
}
{ const r = fly({ power: [0.85, 1, 1, 1] }); CHECK(r.up[0] < -0.002 === false && r.up[0] > 0.002 && r.up[1] > 0.002, `a weak front left motor looks like weight there: ${balanceSays(r.up)}`); }
{ const b = new Balance(), M = [{ r: [0.1, 0], F: 1 }, { r: [-0.1, 0], F: 1 }]; for (let t = 0; t < 3; t += 0.02) b.add(t, M, [0.6, 0.4], true); const a = b.at; b.add(1, M, [0.6, 0.4], true); CHECK(Math.abs(a[0] - 0.02) < 1e-6 && b.at === null, 'the time goes back (a log played again): it starts anew'); }
CHECK(balanceSays([0.0081, -0.0017]) === '8 mm ahead, 2 mm right' && balanceSays([0.0002, 0]) === 'as designed', 'its words');
console.log(bad ? `${bad} FAILED` : 'the balance: ok'); process.exit(bad ? 1 : 0);
