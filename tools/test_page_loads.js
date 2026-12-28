#!/usr/bin/env node
'use strict';
// The page's scripts load, all of them, and a robot of each kind still starts and moves: the quick look at a change to the page
// (the long flights only run again when the physics or a program changes: PAGE in headless.js).
const assert = require('assert');
(async () => {
  const run = await require('./headless')({ layout: 'quadx', whole: true });
  assert.deepStrictEqual(run.failed.filter(f => !/NodeFilter|health-ui/.test(f)), [], 'a script did not load')   // (those want a real page as they load: browser_look has one);
  const go = (layout, s) => run((layout, s) => {
    loadPreset(layout); doReset(); fleetStep(Math.round(0.5 / PDT)); runtimeCtl('run'); fleetStep(Math.round(0.1 / PDT)); brt.rt.knobs.arm = 1; fleetStep(Math.round(s / PDT));
    return { err: brt.err || null, said: brt.rt.logs.map(l => l.text).join(' | '), crashed: S.crashed || null, ok: [...S.p, ...S.v].every(Number.isFinite) };
  }, layout, s);
  for (const layout of ['quadx', 'rover', 'strider']) { const r = go(layout, 1.5); assert(!r.err && !r.crashed && r.ok && /arm(ed|ing)/.test(r.said), layout + ': ' + JSON.stringify(r)); }
  console.log('the page loads; a quadcopter, the rover and the strider arm'); process.exit(0);
})().catch(e => { console.error(e.message); process.exit(1); });
