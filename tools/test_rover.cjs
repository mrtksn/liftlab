#!/usr/bin/env node
'use strict';
// A robot that drives, in the page as a person has it: taken from the gallery and put beside a drone, armed with the button on the
// view, driven with the keys, sent home; in no tab a word of flying, and all of them back for the drone. On a phone too.
//   node tools/test_rover.cjs [--enable-gpu]
const assert = require('assert'), { serve, launch, flying } = require('./browser.cjs');
const server = serve(), SHOT = process.env.TEST_SCREENSHOTS;
const FLIES = /\b(fl(y|ies|ying|ight|ights|own)|drones?|hover\w*|take[ -]?off|lands?|landing|airframe|thrust|propell?ers?|props?|altitude|climb\w*|in the air|rotors?|pilot)\b/i;
// what may say so all the same: a chart is hovered over with the pointer; a slope is climbed; the names a person or LiftLab gave
const FINE = /^Hover a chart|Hover over|\bclimb(s|ed)?\b.*\b(slope|°)|slope.*\bclimb/i;
(async () => { await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
try {
  browser = await launch({ args: process.argv.includes('--enable-gpu') ? ['--use-angle=metal', '--enable-gpu', '--ignore-gpu-blocklist'] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] }); const errors = [];
  const open = async (width, height, more = {}) => {
    const page = await (await browser.newContext({ viewport: { width, height }, ...more })).newPage(); page.on('pageerror', e => errors.push(e.stack)); await page.addInitScript(flying); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    await page.goto('http://127.0.0.1:' + server.address().port, { waitUntil: 'load' }); await page.waitForFunction(() => typeof fleet !== 'undefined' && fleet.ready && brt.ready); await page.evaluate(() => { setTerrain('open', 1); envr.turb = 0; }); return page;
  };
  const seen = (page, sel) => page.evaluate(s => { const n = document.querySelector(s); return !!n && n.checkVisibility(); }, sel), kind = page => page.evaluate(() => document.documentElement.dataset.robotKind);
  const shot = (page, name) => SHOT && page.screenshot({ path: `${SHOT}-${name}.png` });
  // every word on the screen now, and what says something on being pointed at, that is about flying
  const words = page => page.evaluate(([re, fine]) => {
    const RE = new RegExp(re, 'i'), FINE = new RegExp(fine, 'i'), out = new Set(), w = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT | NodeFilter.SHOW_ELEMENT);
    while (w.nextNode()) {
      const n = w.currentNode, e = n.nodeType === 1 ? n : n.parentElement; if (!e || /^(SCRIPT|STYLE|TEMPLATE|OPTION|OPTGROUP)$/.test(e.tagName) || !e.checkVisibility()) continue;
      for (const t of n.nodeType === 1 ? ['title', 'aria-label', 'placeholder'].map(a => n.getAttribute(a)) : [n.textContent.trim()]) if (t && RE.test(t) && !FINE.test(t)) out.add(t.slice(0, 160));
    }
    return [...out];
  }, [FLIES.source, FINE.source]);

  /* ── on a computer ── */
  const page = await open(1440, 900);
  assert.strictEqual(await kind(page), 'fly'); assert(await seen(page, '#flyBtn'), 'a drone has Take off'); assert.match(await page.locator('#liveBtn').innerText(), /Connect to drone/);
  await page.click('#droneGalleryBtn'); const card = page.locator('[data-drone-item="p:rover"]'); await card.scrollIntoViewIfNeeded(); await page.waitForFunction(() => droneGallery.cards.get('p:rover')?.figure);
  assert.match((await card.innerText()).replace(/\s+/g, ' '), /Wheels 3, 2 driven.*Speed 0\.9 m\/s/i); assert(!/Thrust/i.test(await card.innerText()), 'its card has no thrust');
  await page.click('[data-drone-add="p:rover"]'); await page.waitForFunction(() => !droneGallery.node && fleet.drones.length === 2 && brt.ready && document.documentElement.dataset.robotKind === 'ground');
  assert(!await seen(page, '#flyBtn') && await seen(page, '#armBtn') && await seen(page, '#homeBtn') && await seen(page, '#padRUp') && await seen(page, '#padLLeft') && !await seen(page, '#padLUp') && !await seen(page, '#padRLeft'), 'its buttons: ahead, back and turning, no Take off, no climbing, nothing sideways'); assert.match(await page.locator('#liveBtn').innerText(), /Connect to robot/);

  // the view comes near one this small, has no drone's target over it, and without Follow looks at the ground where it started
  await page.waitForFunction(() => cam.dist < 1.6 && Math.hypot(cam.target.x - S.p[0], cam.target.y - S.p[1]) < 0.05 && !spMarker.visible, null, { timeout: 60000 });
  await page.evaluate(() => vbDo('follow')); await page.waitForTimeout(1500); assert(await page.evaluate(() => !view.follow && Math.abs(cam.target.z - spawnAt[2]) < 0.05), 'without Follow the view stays on it'); await page.evaluate(() => vbDo('follow'));

  // Arm runs its program; W drives it ahead, A turns it left, let go it stands; Home brings it back
  await page.evaluate(() => { window.D0 = S.p.slice(); });
  const state = () => page.evaluate(() => $('#hudCmd').textContent), at = () => page.evaluate(() => { const M = qmat(S.q); return { x: S.p[0] - D0[0], y: S.p[1] - D0[1], yaw: Math.atan2(M[3], M[0]) * R2D, v: Math.hypot(S.v[0], S.v[1]), told: runtimeState()[0], crashed: S.crashed }; });
  await page.click('#armBtn'); await page.waitForFunction(() => running && runtimeState()[0] === 'Running' && $('#armBtn .vb-t').textContent === 'Armed', null, { timeout: 60000 });
  await page.keyboard.down('w'); await page.waitForFunction(() => Math.hypot(S.p[0] - D0[0], S.p[1] - D0[1]) > 0.5, null, { timeout: 90000 }); await shot(page, 'drives'); await page.keyboard.up('w');
  const ahead = await at(); assert(ahead.x > 0.45 && Math.abs(ahead.y) < 0.05 && Math.abs(ahead.yaw) < 2 && !ahead.crashed, 'W: ahead ' + JSON.stringify(ahead));
  await page.keyboard.down('a'); await page.waitForFunction(() => { const M = qmat(S.q); return Math.atan2(M[3], M[0]) > 0.8; }, null, { timeout: 90000 }); await page.keyboard.up('a');
  await page.waitForFunction(() => fvShow().mode === 1 && Math.hypot(S.v[0], S.v[1]) < 0.01, null, { timeout: 60000 }).catch(() => {}); const there = await at(); assert(there.v < 0.01, 'let go, it stands: ' + JSON.stringify(there));
  await page.click('#homeBtn'); await page.waitForFunction(() => Math.hypot(S.p[0] - D0[0], S.p[1] - D0[1]) < 0.06 && Math.abs(Math.atan2(qmat(S.q)[3], qmat(S.q)[0])) < 0.05, null, { timeout: 120000 }); assert(!(await at()).crashed);
  console.log('Armed, driven with the keys and sent home with the buttons on the view');

  // no tab speaks of flying
  const tabs = await page.evaluate(() => [...document.querySelectorAll('[role=tab]')].filter(b => b.checkVisibility()).length); assert(tabs > 4); const said = new Map(), walked = [];
  for (let i = 0; i < 40; i++) {
    const name = await page.evaluate(i => { const L = [...document.querySelectorAll('[role=tab]')].filter(b => b.id && b.checkVisibility()), b = L.find(b => !b.dataset.walked); if (!b) return ''; b.dataset.walked = 1; b.click(); return b.id; }, i); if (!name) break;
    walked.push(name); await page.waitForTimeout(700);   // (a tab just opened catches up within a moment)
    for (const t of await words(page)) if (!said.has(t)) said.set(t, name);
  }
  assert(walked.length >= 6, 'its tabs: ' + walked); assert(!said.size, 'words of flying:\n' + [...said].map(([t, n]) => n + ': ' + t).join('\n'));
  console.log(`No word of flying in ${walked.length} tabs`);

  // the drone chosen again: all as it was
  await page.evaluate(() => { const s = $('#droneSelect'); s.value = [...s.options].find(o => +o.value === fleet.drones[0].id || o.value === String(fleet.drones[0].id)).value; s.dispatchEvent(new Event('change', { bubbles: true })); });
  await page.waitForFunction(() => document.documentElement.dataset.robotKind === 'fly'); await page.waitForTimeout(300); assert(await seen(page, '#flyBtn') && await page.evaluate(() => spMarker.visible), 'Take off is back, and its target'); assert.match(await page.locator('#liveBtn').innerText(), /Connect to drone/);
  assert((await words(page)).length > 0, 'and its words'); await page.context().close();

  /* ── on a phone ── */
  const phone = await open(390, 844, { hasTouch: true, isMobile: true }); await phone.evaluate(async () => { loadPreset('rover'); await testReady(); }); await phone.waitForFunction(() => document.documentElement.dataset.robotKind === 'ground'); await phone.waitForTimeout(700);
  const fits = await phone.evaluate(() => ({ wide: document.documentElement.scrollWidth <= innerWidth, off: ['#armBtn', '#homeBtn'].filter(s => { const r = $(s).getBoundingClientRect(); return !$(s).checkVisibility() || r.x < 0 || r.right > innerWidth; }) })); assert(fits.wide && !fits.off.length, 'on a phone: ' + JSON.stringify(fits)); assert(!await seen(phone, '#flyBtn')); await shot(phone, 'phone');
  { const w = await words(phone); assert(!w.length, 'words of flying on a phone:\n' + w.join('\n')); }
  await phone.tap('#armBtn'); await phone.waitForFunction(() => $('#armBtn .vb-t').textContent === 'Armed', null, { timeout: 60000 }); console.log('On a phone: its buttons fit, and arm it');
  assert.deepStrictEqual(errors, []);
  console.log('rover in the page: ok');
} finally { if (browser) await browser.close(); server.close(); }
})().catch(e => { console.error(e); server.close(); process.exitCode = 1; });
