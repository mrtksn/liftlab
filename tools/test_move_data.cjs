#!/usr/bin/env node
'use strict';
// LiftLab's saved data from one address to the other, and through a file (js/move-data.js, move.html): two addresses
// here, the old one's drone, design, map, program and 3D file arrive at the new one, the AI key doesn't.
const assert = require('assert'), fs = require('fs'), path = require('path'), { serve, launch, root } = require('./browser.cjs');
const ports = {}, asMoved = at => at === '/js/defaults-data.js' ? Buffer.from(fs.readFileSync(path.join(root, 'js/defaults-data.js'), 'utf8').replace('https://liftlab.fly/app"', `http://127.0.0.1:${ports.new}"`).replace('https://mrtksn.github.io/liftlab"', `http://127.0.0.1:${ports.old}"`)) : null;
const A = serve(asMoved), B = serve(asMoved);
(async () => {
  for (const [k, s] of [['old', A], ['new', B]]) { await new Promise(r => s.listen(0, '127.0.0.1', r)); ports[k] = s.address().port; }
  const was = `http://127.0.0.1:${ports.old}/`, now = `http://127.0.0.1:${ports.new}/`; let browser;
  try {
    browser = await launch({ args: ['--enable-gpu'] });
    const context = await browser.newContext({ acceptDownloads: true }), page = await context.newPage(), errors = [];
    context.on('page', p => p.on('pageerror', e => errors.push(e.message))); page.on('pageerror', e => errors.push(e.message));
    await context.route(/goatcounter|gc\.zgo/, r => r.abort());
    const ready = p => p.waitForFunction(() => typeof fleet !== 'undefined' && fleet.ready && brt.ready && maps.ready).then(() => p.addScriptTag({ url: 'js/program-shelf.js' }));   // (the FC lab's shelf)
    await page.goto(was); await ready(page);
    await page.evaluate(async () => {
      fleet.selected.name = 'Moved quad'; writeLocal([{ id: 'd1', name: 'My design', design: designOf() }]);
      await mapDbDo('readwrite', s => s.put({ id: 'm1', name: 'My room', world: mapSnapshot(), files: [], sounds: [] })); await PROGRAM_SHELF.put('My program', { files: { tick: 'x' } });
      await worldFilePut({ id: 'f1', name: 'box', files: [{ name: 'box.stl', data: new Uint8Array([1, 2, 250]).buffer }] });
      localStorage.setItem('dfb-agent-key', 'secret'); localStorage.setItem('another-page', 'not ours'); fleetSave();
    });
    await page.locator('#droneGalleryBtn').click(); await page.locator('#droneBackup').click(); assert(await page.locator('#moveTo').isVisible(), 'no Copy to at the old address');
    const [there] = await Promise.all([context.waitForEvent('page'), page.locator('#moveTo').click()]);
    await there.locator('#put').click({ timeout: 10000 }); await there.locator('#go').waitFor();
    const check = async (p, how) => {
      await p.locator('#go').click(); await ready(p);
      const r = await p.evaluate(async () => ({ drone: fleet.drones.map(d => d.name), design: localDesigns().map(d => d.name), map: maps.list.map(m => m.name), program: (await PROGRAM_SHELF.list()).map(x => x.name), file: [...new Uint8Array((await worldFileGet('f1')).files[0].data)], key: localStorage.getItem('dfb-agent-key'), other: localStorage.getItem('another-page') }));
      assert.deepStrictEqual(r, { drone: ['Moved quad'], design: ['My design'], map: ['My room'], program: ['My program'], file: [1, 2, 250], key: null, other: null }, how);
    };
    await check(there, 'copied'); await there.locator('#droneGalleryBtn').click(); await there.locator('#droneBackup').click(); assert(await there.locator('#moveTo').isHidden(), 'the new address offers to copy to itself');
    assert.deepStrictEqual(await page.evaluate(() => localDesigns().length), 1, 'the old copy changed');
    // through a file, in a browser that has nothing; and over what is there, with LiftLab open in another tab
    const [file] = await Promise.all([page.waitForEvent('download'), page.locator('#moveFile').click()]), at = await file.path();
    const fresh = await browser.newContext(); await fresh.route(/goatcounter|gc\.zgo/, r => r.abort()); const other = await fresh.newPage(); await other.goto(now + 'move.html');
    await other.locator('#file').setInputFiles({ name: 'x.json', mimeType: 'application/json', buffer: Buffer.from('{"liftlab":1}') }); await other.getByText(/isn't a file of everything/).waitFor(); assert(await other.locator('#put').isHidden());
    await other.locator('#file').setInputFiles(at); await other.getByText('1 saved design').waitFor(); assert(await other.locator('#here').isHidden()); await other.locator('#put').click(); await other.locator('#go').waitFor(); await check(other, 'from a file');
    const again = await fresh.newPage(); await again.goto(now + 'move.html'); await again.locator('#file').setInputFiles(at); await again.getByText(/This replaces what is here now/).waitFor();
    await again.locator('#put').click(); await again.getByText(/open in another tab/).waitFor(); await other.close(); await again.locator('#put').click(); await again.locator('#go').waitFor();
    assert.deepStrictEqual(errors, []); console.log('Saved data: copied to the new address and through a file, no key, nothing of other pages, what is there asked about first');
  } finally { await browser?.close(); A.close(); B.close(); }
})().catch(e => { console.error(e); process.exitCode = 1; });
