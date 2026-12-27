#!/usr/bin/env node
'use strict';
// The robot on two wheeled legs, in the page as a person has it: taken from the gallery, stood up with Arm on the view, its own
// buttons there (the panel's "view") pressed, driven with the keys, sat down again. Another robot has none of those buttons, nor
// has a view whose buttons the person arranged. On a phone they fit.
//   node tools/test_strider.cjs [--enable-gpu]
const assert = require('assert'), { serve, launch, flying } = require('./browser.cjs');
const server = serve(), SHOT = process.env.TEST_SCREENSHOTS;
(async () => { await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
try {
  browser = await launch({ args: process.argv.includes('--enable-gpu') ? ['--use-angle=metal', '--enable-gpu', '--ignore-gpu-blocklist'] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] }); const errors = [];
  const open = async (width, height, more = {}) => {
    const page = await (await browser.newContext({ viewport: { width, height }, ...more })).newPage(); page.on('pageerror', e => errors.push(e.stack)); await page.addInitScript(flying); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    await page.goto('http://127.0.0.1:' + server.address().port, { waitUntil: 'load' }); await page.waitForFunction(() => typeof fleet !== 'undefined' && fleet.ready && brt.ready); await page.evaluate(() => { setTerrain('open', 1); envr.turb = 0; }); return page;
  };
  const own = page => page.evaluate(() => [...document.querySelectorAll('.vb[id^="knob-"]')].filter(n => n.checkVisibility()).map(n => n.innerText.trim())), mode = (page, m) => page.waitForFunction(m => Object.fromEntries(fvShow()).mode === m, m, { timeout: 40000 });
  const clear = page => page.evaluate(() => { const L = [...document.querySelectorAll('.vb')].filter(n => n.checkVisibility() && !n.closest('#viewBar')).map(n => [n.id, n.getBoundingClientRect()]), hits = []; for (const [i, a] of L) for (const [j, b] of L) if (i < j && a.left < b.right - 1 && b.left < a.right - 1 && a.top < b.bottom - 1 && b.top < a.bottom - 1) hits.push(i + ' on ' + j); return hits.filter(h => /knob-/.test(h)); });

  const page = await open(1440, 900); assert.deepStrictEqual(await own(page), [], 'a drone\'s program has none of its own');
  await page.click('#droneGalleryBtn'); const card = page.locator('[data-drone-item="p:strider"]'); await card.scrollIntoViewIfNeeded(); await page.waitForFunction(() => droneGallery.cards.get('p:strider')?.figure);
  assert.match((await card.innerText()).replace(/\s+/g, ' '), /Wheels 2, 2 driven/i); await page.click('[data-drone-add="p:strider"]');
  await page.waitForFunction(() => !droneGallery.node && fleet.drones.length === 2 && brt.ready && document.documentElement.dataset.robotKind === 'ground' && document.querySelector('#knob-hop')?.checkVisibility());
  assert.deepStrictEqual(await own(page), ['Show', 'Hop']); assert.deepStrictEqual(await clear(page), [], 'on nothing else');
  await page.waitForFunction(() => /Balances/.test(document.querySelector('#tileAir').innerText));
  await page.click('#armBtn'); await mode(page, 2); if (SHOT) await page.screenshot({ path: SHOT + '-stands.png' });
  await page.click('#knob-hop'); await page.waitForFunction(() => ['ok', 'no'].includes(PRESS.state.hop?.s)); assert.equal(await page.evaluate(() => PRESS.state.hop.s), 'ok', 'its hop is answered'); await mode(page, 6); await mode(page, 2);
  assert.equal(await page.evaluate(() => pilotSpeed('normal').stick), 0.85, 'the keys go as far as the robot says'); await page.evaluate(() => { window.X0 = S.p.slice(); }); await page.keyboard.down('w'); await page.waitForFunction(() => Math.hypot(S.p[0] - X0[0], S.p[1] - X0[1]) > 0.5, null, { timeout: 40000 }); await page.keyboard.up('w'); await mode(page, 2);
  await page.click('#knob-show'); await mode(page, 5); await page.waitForTimeout(2500); if (SHOT) await page.screenshot({ path: SHOT + '-show.png' });
  await page.click('#holdBtn'); await mode(page, 2);
  // knocked over it gets up by itself, and the page says so instead of asking for a Reset
  await page.evaluate(() => { S.w[1] += 14; }); await mode(page, 1); await page.waitForFunction(() => qmat(S.q)[8] < 0.2); await page.waitForTimeout(300); if (SHOT) await page.screenshot({ path: SHOT + '-fell.png' });
  assert.deepStrictEqual(await page.evaluate(() => [$('#liftoff').hidden, /Getting up/.test($('#tileFly').innerText), S.crashed]), [true, true, null], 'it says that it gets up'); await mode(page, 2); assert(await page.evaluate(() => qmat(S.q)[8] > 0.95), 'and stands again');
  await page.click('#armBtn'); await mode(page, 0); assert(await page.evaluate(() => qmat(S.q)[8] > 0.98 && !S.crashed), 'it sat down, upright');
  console.log('From the gallery: stood up, hopped, driven, its show, knocked over and up again, sat down');

  // the buttons as the person arranged them are left alone; the drone chosen again has none
  await page.evaluate(() => { vbChange(l => l.filter(x => x.act !== 'knob:hop')); }); assert.deepStrictEqual(await own(page), ['Show'], 'one taken away stays away');
  await page.evaluate(() => vbUse(null)); assert.deepStrictEqual(await own(page), ['Show', 'Hop']);
  await page.evaluate(() => { const s = $('#droneSelect'); s.value = [...s.options].find(o => o.value === String(fleet.drones[0].id)).value; s.dispatchEvent(new Event('change', { bubbles: true })); });
  await page.waitForFunction(() => document.documentElement.dataset.robotKind === 'fly' && !document.querySelector('#knob-hop')); await page.context().close();

  const phone = await open(390, 844, { hasTouch: true, isMobile: true }); await phone.evaluate(async () => { loadPreset('strider'); await testReady(); }); await phone.waitForFunction(() => document.querySelector('#knob-hop')?.checkVisibility()); await phone.waitForTimeout(700);
  assert.deepStrictEqual(await clear(phone), [], 'on a phone too'); assert(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth && ['#knob-show', '#knob-hop'].every(s => { const r = $(s).getBoundingClientRect(); return r.x >= 0 && r.right <= innerWidth; }))); if (SHOT) await phone.screenshot({ path: SHOT + '-phone.png' });
  await phone.tap('#armBtn'); await mode(phone, 2); console.log('On a phone: its buttons fit, and it stands up');
  assert.deepStrictEqual(errors, []); console.log('strider in the page: ok');
} finally { if (browser) await browser.close(); server.close(); }
})().catch(e => { console.error(e); server.close(); process.exitCode = 1; });
