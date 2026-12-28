'use strict';
// The page's look, quickly: every view and tab in a wide window, a narrow one and a phone, light and dark. Nothing fails, nothing
// sticks out sideways, no button's words are cut off, no row of buttons is stretched, and the 3D view fills the window or has its own.
//   node tools/test_look.cjs [FOLDER]     (FOLDER: pictures of what it saw go there)
const assert = require('assert'), path = require('path'), { serve, launch } = require('./browser.cjs'), out = process.argv[2];
const SIZES = { wide: [1440, 900, 'light'], narrow: [1200, 800, 'dark'], phone: [390, 844, 'light'] };
// What is wrong with what can be seen now, a line each
function wrong(where) {
  const bad = [], box = n => n.getBoundingClientRect(), seen = n => { const r = box(n); return r.width > 0 && r.height > 0; }, name = n => n.id || n.textContent.trim().slice(0, 30) || n.className;
  if (document.documentElement.scrollWidth > innerWidth + 1) bad.push('the page scrolls sideways');
  for (const n of document.querySelectorAll('.seg,.ui-tabs,.dock-tabs')) {
    const kids = [...n.children].filter(seen); if (!seen(n) || !kids.length) continue;
    const spare = box(n).right - Math.max(...kids.map(k => box(k).right)); if (spare > 12) bad.push(`${name(n)}: ${Math.round(spare)} px empty at its end`);
  }
  const R = document.createRange();   // (a button's own words, not the badge on its corner)
  for (const n of document.querySelectorAll('button.btn,.seg button,.ui-tab>span')) if (seen(n) && [...n.childNodes].some(t => t.nodeType === 3 && t.data.trim() && (R.selectNodeContents(t), R.getBoundingClientRect().right > box(n).right + 1))) bad.push(`${name(n)}: its words are cut off`);
  return bad.map(b => where + ': ' + b);
}
(async () => {
  const server = serve(); await new Promise(r => server.listen(0, '127.0.0.1', r)); const browser = await launch(), errors = [], bad = [];
  await Promise.all(Object.entries(SIZES).map(async ([size, [width, height, colorScheme]]) => {
    const page = await browser.newPage({ viewport: { width, height }, colorScheme, isMobile: size === 'phone', hasTouch: size === 'phone' });
    page.setDefaultTimeout(25000); page.on('pageerror', e => errors.push(`${size}: ${e.stack}`)); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    await page.goto('http://127.0.0.1:' + server.address().port); await page.waitForFunction(() => typeof fleet !== 'undefined' && fleet.ready && brt.ready);
    const look = async where => { await page.evaluate(() => new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)))); bad.push(...await page.evaluate(`(${wrong})(${JSON.stringify(`${size}, ${where}`)})`)); if (out) await page.screenshot({ path: path.join(out, `${size}-${where}.png`.replace(/[ &]+/g, '-')) }); };
    const tabs = async view => { for (const id of await page.$$eval('.dock-tabs .ui-tab', l => l.filter(n => n.offsetWidth).map(n => n.id))) { await page.evaluate(id => document.getElementById(id).click(), id); await look(`${view} ${id}`); } };
    await tabs('Simulator');
    await page.click('#tSettings'); for (const t of ['View', 'Buttons', 'Keys']) if (await page.isVisible('#setTab' + t)) { await page.click('#setTab' + t); await look('Settings ' + t); } await page.click('#setTabView');
    if (size === 'wide') for (const [room, wide] of [['window', false], ['full', true]]) { await page.click(`[data-room=${room}]`); assert.deepStrictEqual(await page.evaluate(() => [sceneRoom.wide, $('#viewport').offsetWidth === innerWidth]), [wide, wide], 'the 3D view: ' + room); }
    await page.click('#setClose');
    await page.click('#viewWorld'); await tabs('Map editor');
    await page.click('#viewLab'); await page.waitForFunction(() => document.querySelector('#fcLabOverlay iframe')?.contentDocument?.querySelector('#dockTabs')); await look('FC lab');
  }));
  await browser.close(); server.close(); assert.deepStrictEqual([errors, bad], [[], []]); console.log('every view and tab, wide, narrow and on a phone: nothing cut off, stretched or failing');
})().catch(e => { console.error(e.message.slice(0, 4000)); process.exit(1); });
