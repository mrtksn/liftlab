#!/usr/bin/env node
'use strict';
// The dock (js/dock.js): tabs dragged along a strip, between panels and to an edge for a panel of their own; the ⋮
// menu (tabs shown and hidden, the float switch, reset); one panel; the floating 3D view; kept over a reload; the world view; the narrow layout;
// the Map editor's own tabs and layout beside the Simulator's.
const assert = require('assert');
const { serve, launch } = require('./browser.cjs');
const server = serve();
(async () => {
  await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
  try {
    browser = await launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
    const page = await browser.newPage({ viewport: { width: 2000, height: 1000 } }), errors = [];
    page.on('pageerror', e => { errors.push(e.stack); console.error(e.stack); }); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    const url = 'http://127.0.0.1:' + server.address().port, ready = () => page.waitForFunction(() => typeof fleet !== 'undefined' && fleet.ready && brt.ready);
    await page.goto(url, { waitUntil: 'networkidle' }); await ready();
    const L = () => page.evaluate(() => UI_PANELS.layout());
    const tabs = async () => Object.fromEntries(Object.entries((await L()).panels).map(([k, v]) => [k, v.tabs.join(',')]));
    const undoHere = () => page.evaluate(() => !('dockAway' in $('#sidebarHistory').dataset));   // (it shows once there is something to undo)
    const box = async sel => page.locator(sel).boundingBox();
    const drag = async (from, x, y) => { const b = await box(from); await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2); await page.mouse.down(); await page.mouse.move(b.x + b.width / 2 + 20, b.y + b.height / 2 + 5, { steps: 3 }); await page.mouse.move(x, y, { steps: 8 }); await page.mouse.up(); await page.waitForTimeout(80); };

    // as it starts: the design's tabs on the left, the readouts on the right, the tabs in even rows
    assert.deepStrictEqual((await L()).cols, ['airframe', 'view', 'telemetry']);
    assert.deepStrictEqual(await page.$$eval('.panel:not([hidden]) > .dock-head .dock-tabs', l => l.map(n => n.style.getPropertyValue('--tab-cols'))), ['2', '2']);

    // the 3D view's room (Settings, View): the full window or one between the panels, kept, and no preset changes it
    const room = () => page.evaluate(() => [sceneRoom.wide, document.documentElement.classList.contains('scene-wide'), $('#viewport').offsetWidth === innerWidth, $('#setPaneView [data-room][aria-pressed=true]').dataset.room]);
    assert.deepStrictEqual(await room(), [true, true, true, 'full']);
    await page.click('#tSettings'); await page.click('[data-room=window]'); assert.deepStrictEqual(await room(), [false, false, false, 'window']);
    await page.click('[data-preset=All]'); await page.click('[data-preset=Defaults]'); assert.strictEqual((await room())[0], false, 'a preset changed the view\'s room');
    await page.reload({ waitUntil: 'networkidle' }); await ready(); assert.deepStrictEqual(await room(), [false, false, false, 'window'], 'not kept');
    await page.click('#tSettings'); await page.click('[data-room=full]'); assert.deepStrictEqual(await room(), [true, true, true, 'full']); await page.click('#setClose');

    // along its strip: Control before Flight
    const fl = await box('#rtab-flight'); await drag('#rtab-control', fl.x + 4, fl.y + fl.height / 2);
    assert.strictEqual((await tabs()).telemetry, 'control,flight,health,environment');
    assert(await page.evaluate(() => !$('#rpane-flight').hidden), 'reordering changed the tab shown');

    // onto the "+" slot that opens between the view and the readouts: Health, a panel of its own there
    const tel = await box('#telemetry'); await drag('#rtab-health', tel.x - 5, tel.y + 400);
    assert(!await page.locator('.dock-slot').count(), 'the slots stayed after the drop');
    let lay = await L(); assert.strictEqual(lay.cols.length, 4); const p2 = lay.cols[2];
    assert.strictEqual(lay.panels[p2].tabs.join(), 'health'); assert(await page.evaluate(() => !$('#rpane-health').hidden));
    assert.strictEqual(await page.locator(`#${p2} .section-nav`).count(), 1, 'the new panel has no section navigation');

    // onto another panel's strip: Tuning beside Health, shown there; the design's panel shows its neighbour
    await page.evaluate(() => UI_PANELS.select('tuning'));
    const hb = await box('#rtab-health'); await drag('#tabTuning', hb.x + hb.width - 4, hb.y + hb.height / 2);
    assert.strictEqual((await tabs())[p2], 'health,tuning');
    assert(await page.evaluate(id => $('#paneTuning').parentElement.id === id && !$('#paneTuning').hidden && !$('#paneNavigation').hidden, p2));

    // a click is still a click; Escape drops nothing
    await page.locator('#tabAir').click(); assert(await page.evaluate(() => !$('#paneAir').hidden));
    const before = JSON.stringify(await L()); const ab = await box('#tabAir');
    await page.mouse.move(ab.x + 20, ab.y + 10); await page.mouse.down(); await page.mouse.move(tel.x + 100, tel.y + 300, { steps: 6 }); await page.keyboard.press('Escape'); await page.mouse.up();
    assert.strictEqual(JSON.stringify(await L()), before, 'Escape still moved the tab'); assert(!await page.locator('.dock-ghost').count());

    // its only tab dragged out: the panel goes
    const fb = await box('#rtab-flight'); await drag('#rtab-health', fb.x + 4, fb.y + fb.height / 2); await drag('#tabTuning', fb.x + 4, fb.y + fb.height / 2);
    lay = await L(); assert.strictEqual(lay.cols.length, 3); assert(!(p2 in lay.panels)); assert.strictEqual(await page.locator('#' + p2).count(), 0);

    // one panel: the readouts' tabs dragged into the design's strip, their panel gone; Undo and Redo still in the page
    for (const t of ['#rtab-flight', '#rtab-health', '#rtab-control', '#rtab-environment', '#tabTuning']) { const a = await box('#tabAi'); await drag(t, a.x + a.width - 3, a.y + a.height / 2); }
    lay = await L(); assert.deepStrictEqual(lay.cols, ['airframe', 'view'], JSON.stringify(lay)); assert.strictEqual(lay.panels.airframe.tabs.length, 10);

    // ⋮: untick a tab to hide it (its pane stays in the page, hidden), tick it under Hidden to show it here again
    await page.locator('#airframe .dock-more').click();
    await page.getByRole('menuitemcheckbox', { name: 'Navigation' }).click();
    lay = await L(); assert.deepStrictEqual(lay.hidden, ['navigation']); assert(!lay.panels.airframe.tabs.includes('navigation'));
    assert(await page.evaluate(() => $('#paneNavigation').isConnected && $('#paneNavigation').hidden && !$('#tabNavigation').closest('.dock-tabs')));
    assert(await page.locator('.dock-menu').evaluate(m => m.matches(':popover-open')), 'ticking closed the menu');
    assert.strictEqual(await page.getByRole('menuitemcheckbox', { name: 'Navigation' }).getAttribute('aria-checked'), 'false');
    await page.getByRole('menuitemcheckbox', { name: 'Navigation' }).click();
    lay = await L(); assert.deepStrictEqual(lay.hidden, []); assert.strictEqual(lay.panels.airframe.active, 'navigation');
    // the switch: the 3D view floats, and back
    await page.getByRole('menuitemcheckbox', { name: 'Float 3D view' }).click(); assert(await page.evaluate(() => UI_PANELS.floating));
    await page.getByRole('menuitemcheckbox', { name: 'Float 3D view' }).click(); assert(await page.evaluate(() => !UI_PANELS.floating));
    // hidden, then asked for by the app: back, shown
    await page.getByRole('menuitemcheckbox', { name: 'AI agent' }).or(page.getByRole('menuitemcheckbox', { name: 'AI', exact: true })).click(); await page.keyboard.press('Escape');
    assert.deepStrictEqual((await L()).hidden, ['ai']); await page.evaluate(() => UI_PANELS.select('ai'));
    assert(await page.evaluate(() => !$('#paneAi').hidden && UI_PANELS.layout().hidden.length === 0));
    await page.evaluate(() => UI_PANELS.select('air')); assert(await undoHere());
    await page.evaluate(() => UI_PANELS.select('flight')); assert(!await undoHere()); assert(await page.locator('.src-legend').isVisible());

    // the floating view: the panel takes the whole width; moved by its bar, sized from its corner; it docks back
    await page.locator('#tFloat').click();
    assert(await page.evaluate(() => UI_PANELS.floating && $('.work > .view').classList.contains('view-float')));
    assert(Math.abs((await box('#airframe')).width - (await box('.work')).width) < 2, 'the panel does not take the whole width');
    let v = await box('.work > .view'); const mv = await box('.float-move');
    await page.mouse.move(mv.x + 60, mv.y + 10); await page.mouse.down(); await page.mouse.move(mv.x - 240, mv.y - 300, { steps: 6 }); await page.mouse.up();
    let v2 = await box('.work > .view'); assert(Math.abs(v2.x - (v.x - 300)) < 2 && Math.abs(v2.y - (v.y - 310)) < 2, 'the bar did not move it');
    const sz = await box('.float-size'); await page.mouse.move(sz.x + 10, sz.y + 10); await page.mouse.down(); await page.mouse.move(sz.x - 190, sz.y - 90, { steps: 6 }); await page.mouse.up();
    v = await box('.work > .view'); assert(Math.abs(v.width - (v2.width + 200)) < 2 && Math.abs(v.height - (v2.height + 100)) < 2, 'the corner did not size it');
    await page.waitForFunction(() => { const c = $('#viewport canvas'); return Math.abs(c.clientWidth - $('#viewport').clientWidth) < 2; });

    // kept over a reload
    const kept = JSON.stringify(await L()); await page.reload({ waitUntil: 'networkidle' }); await ready();
    assert.strictEqual(JSON.stringify(await L()), kept); assert(await page.evaluate(() => UI_PANELS.floating));

    // no drone selected: no panels, so nothing to float over
    const id = await page.evaluate(() => fleet.selected.id); await page.selectOption('#droneSelect', '');
    assert(await page.evaluate(() => !UI_PANELS.floating && $('#airframe').hidden && $('.float-bar').hidden));
    await page.evaluate(id => fleetSelect(id), id); assert(await page.evaluate(() => UI_PANELS.floating && !$('#airframe').hidden));

    // narrow: the panels under the view, no grips
    await page.setViewportSize({ width: 900, height: 900 }); await page.waitForTimeout(200);
    assert(await page.evaluate(() => [...document.querySelectorAll('.side-grip')].every(g => g.hidden)));
    await page.setViewportSize({ width: 2000, height: 1000 }); await page.waitForTimeout(200);
    assert.strictEqual(JSON.parse(JSON.stringify(await L())).float.w, JSON.parse(kept).float.w, 'a narrow window shrank the floating view for good');

    // ⋮ Reset: as it started, docked
    await page.locator('#airframe .dock-more').click(); await page.getByRole('menuitem', { name: 'Reset workspace' }).click();
    lay = await L(); assert.deepStrictEqual(lay.cols, ['airframe', 'view', 'telemetry']); assert(!lay.float.on);
    assert.strictEqual((await tabs()).telemetry, 'flight,health,control,environment');
    assert(await page.evaluate(() => $('.src-legend').parentElement.id === 'telemetry'));

    // a grip sets a width, kept
    const grip = await box('.side-grip[data-side="left"]'); await page.mouse.move(grip.x + 4, grip.y + 300); await page.mouse.down(); await page.mouse.move(grip.x + 84, grip.y + 300, { steps: 5 }); await page.mouse.up();
    assert(Math.abs((await L()).panels.airframe.w - 520) < 3, 'the grip did not set the width: ' + (await L()).panels.airframe.w);

    // the Map editor: its own tabs and layout; the Simulator's stay as they were, over a reload too
    const sim = JSON.stringify(await L()); await page.locator('#viewWorld').click();
    lay = await L(); assert.deepStrictEqual(lay.cols, ['worldSide', 'view', 'worldObject']);
    assert.deepStrictEqual(lay.panels.worldSide.tabs, ['world-map', 'world-objects', 'world-environment', 'world-seeds']);
    assert.deepStrictEqual(lay.panels.worldObject.tabs, ['world-transform', 'world-collision', 'world-animation']);
    assert(await page.evaluate(() => $('#airframe').hidden && $('#telemetry').hidden && !$('#worldSide').hidden && !$('#worldObject').hidden));
    // Environment is a tab of both: its one pane is in the panel of the view on screen, with the same values
    const env = () => page.evaluate(() => { const p = $('#paneWorldEnvironment'); return [p.closest('.panel')?.id, p.offsetHeight > 0, p.getAttribute('aria-labelledby')].join(); });
    await page.locator('#tabWorldEnvironment').click(); assert.strictEqual(await env(), 'worldSide,true,tabWorldEnvironment');
    await page.locator('#viewSim').click(); await page.locator('#rtab-environment').click(); assert.strictEqual(await env(), 'telemetry,true,rtab-environment');
    await page.locator('#sp-wind-n').fill('3'); await page.locator('#sp-wind-n').press('Enter'); assert.strictEqual(await page.evaluate(() => envr.wind), 3);
    await page.evaluate(() => UI_PANELS.select('flight')); await page.locator('#viewWorld').click();
    assert.strictEqual(await env(), 'worldSide,true,tabWorldEnvironment'); assert.strictEqual(await page.locator('#sp-wind-n').inputValue(), '3');
    await page.evaluate(() => UI_PANELS.move('world-map', $('#worldObject'))); const world = JSON.stringify(await L());
    assert((await L()).panels.worldObject.tabs.includes('world-map'), 'the Map tab did not move');
    await page.locator('#viewSim').click(); assert.strictEqual(JSON.stringify(await L()), sim, 'the Map editor changed the Simulator layout');
    await page.reload({ waitUntil: 'networkidle' }); await ready(); assert.strictEqual(JSON.stringify(await L()), sim);
    await page.locator('#viewWorld').click(); assert.strictEqual(JSON.stringify(await L()), world, 'the Map editor layout was not kept');

    assert.deepStrictEqual(errors, []);
    console.log('dock ok');
  } finally { await browser?.close(); server.close(); }
})().catch(e => { console.error(e); process.exit(1); });
