#!/usr/bin/env node
'use strict';
// How much longer a physics step takes with each kind of extra physics (js/sim-extras.js): flown on and off in turns, in one
// page (off, on, on, off: what comes and goes falls on both alike). The Quad X's are the shares in that file.
// It says the mean, ± its standard error (the browser clears its memory every 600 steps or so: a median jumps with that).
//   node tools/benchmark_extras.cjs [layouts] [rounds] [map]      quadx,hex,tiltquad 25 open
// Needs Playwright and Chrome, as the browser tests do (tools/browser.cjs).
const { serve, launch, flying } = require('./browser.cjs');
const keys = (process.argv[2] || 'quadx,hex,tiltquad').split(','), rounds = +(process.argv[3] || 25), map = process.argv[4] || 'open', STEPS = 1300;
const mean = a => a.reduce((s, v) => s + v, 0) / a.length, error = a => { const m = mean(a); return Math.sqrt(a.reduce((s, v) => s + (v - m) ** 2, 0) / (a.length - 1) / a.length); };
(async () => {
  const server = serve(); await new Promise(r => server.listen(0, '127.0.0.1', r)); const browser = await launch({ args: ['--enable-gpu'] });
  try {
    const page = await browser.newPage({ viewport: { width: 500, height: 400 } }), errors = []; page.on('pageerror', e => errors.push(e.message));
    await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort()); await page.addInitScript(flying);
    await page.addInitScript(() => { const raf = window.requestAnimationFrame; window.requestAnimationFrame = f => f.name === 'frame' && window.noFrames ? setTimeout(() => window.requestAnimationFrame(f), 300) : raf.call(window, f); });   // (its pictures would count too)
    await page.goto('http://127.0.0.1:' + server.address().port, { waitUntil: 'commit', timeout: 60000 }); await page.waitForFunction(() => typeof brt !== 'undefined' && brt.ready && fleet.ready, null, { timeout: 60000 });
    for (const key of keys) for (const id of await page.evaluate(() => SIM_EXTRAS.map(x => x.id))) {
      const got = await page.evaluate(async ({ key, id, rounds, STEPS, map }) => {
        window.noFrames = true; running = false; setTerrain(map, 1); await testLift(key); for (const x of SIM_EXTRAS) envr[x.key] = x.off; await testFly(4);
        const X = SIM_EXTRAS.find(x => x.id === id), out = { on: [], off: [] }, run = n => { const t = performance.now(); fleetStep(n); return (performance.now() - t) / n * 1000; };
        for (let r = 0; r < 2 * (rounds + 2); r++) for (const k of r % 2 ? ['on', 'off'] : ['off', 'on']) {
          envr[X.key] = X[k]; run(40); const v = run(STEPS); if (r >= 4) out[k].push(v);
          if (!(r % 8)) await new Promise(r => setTimeout(r, 0));
        }
        return { ...out, flying: !S.crashed && S.p[2] > 0.3 };
      }, { key, id, rounds, STEPS, map });
      const more = Array.from({ length: rounds }, (_, i) => (got.on[2 * i] + got.on[2 * i + 1] - got.off[2 * i] - got.off[2 * i + 1]) / 2), base = mean(got.off);
      console.log(`${key.padEnd(10)} ${id.padEnd(10)} ${base.toFixed(1)} µs a step, with it ${mean(more) >= 0 ? '+' : ''}${mean(more).toFixed(1)} ± ${error(more).toFixed(1)} µs: ${(100 * mean(more) / base).toFixed(1)} ± ${(100 * error(more) / base).toFixed(1)} %${got.flying ? '' : '  (not in the air)'}`);
    }
    if (errors.length) throw Error(errors.join('\n'));
  } finally { await browser.close(); server.close(); }
})().catch(e => { console.error(e.message); process.exit(1); });
