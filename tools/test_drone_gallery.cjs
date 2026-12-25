#!/usr/bin/env node
'use strict';
// The Drones window (js/drone-gallery.js) and the top bar's one row: what a card says is what the simulator would fly,
// looking changes nothing, and from it a drone is added, shared, opened from a code and taken off the map.
const assert = require('assert'), { serve, launch, flying } = require('./browser.cjs');
const server = serve(), SHOT = process.env.TEST_SCREENSHOTS;
// A green box as a binary glTF, 1 m wide.
function greenBox() {
  const V = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], F = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
  const pos = Buffer.from(new Float32Array(V.flat()).buffer), idx = Buffer.from(new Uint16Array(F).buffer), bin = Buffer.concat([pos, idx]);
  const json = Buffer.from(JSON.stringify({ asset: { version: '2.0' }, buffers: [{ byteLength: bin.length }], bufferViews: [{ buffer: 0, byteOffset: 0, byteLength: pos.length, target: 34962 }, { buffer: 0, byteOffset: pos.length, byteLength: idx.length, target: 34963 }],
    accessors: [{ bufferView: 0, componentType: 5126, count: 8, type: 'VEC3', min: [0, 0, 0], max: [1, 1, 1] }, { bufferView: 1, componentType: 5123, count: 36, type: 'SCALAR' }],
    materials: [{ pbrMetallicRoughness: { baseColorFactor: [0, 1, 0, 1], metallicFactor: 0 } }], meshes: [{ primitives: [{ attributes: { POSITION: 0 }, indices: 1, material: 0 }] }], nodes: [{ mesh: 0 }], scenes: [{ nodes: [0] }], scene: 0 }));
  const text = Buffer.concat([json, Buffer.alloc((4 - json.length % 4) % 4, 32)]), head = (n, type) => { const b = Buffer.alloc(8); b.writeUInt32LE(n, 0); b.writeUInt32LE(type, 4); return b; }, top = Buffer.alloc(12);
  top.write('glTF', 0); top.writeUInt32LE(2, 4); top.writeUInt32LE(28 + text.length + bin.length, 8);
  return Buffer.concat([top, head(text.length, 0x4e4f534a), text, head(bin.length, 0x004e4942), bin]);
}
(async () => { await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
try {
  browser = await launch({ args: ['--enable-gpu'] });
  const page = await browser.newPage({ viewport: { width: 1440, height: 900 } }), errors = [];
  page.on('pageerror', e => { errors.push(e.stack); console.error(e.stack); });
  await page.addInitScript(flying); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
  const open = async () => { await page.goto(process.env.LIVE_URL || 'http://127.0.0.1:' + server.address().port, { waitUntil: 'networkidle' }); await page.waitForFunction(() => fleet.ready && brt.ready); };
  const gallery = async () => { await page.locator('#droneAdd').click(); await page.waitForFunction(() => droneGallery.node && [...droneGallery.cards.values()].every(c => !c.stage.shown || c.figure)); };
  const shot = name => SHOT && page.screenshot({ path: `${SHOT}-${name}.png` });
  await open(); await page.evaluate(() => { running = false; });

  // One row, the same in every view; nothing of it off the page.
  const bar = () => page.evaluate(() => ['.brand h1', '.view-tabs', '#droneSelect', '#droneAdd', '#droneSource', '#liveBtn', '#terrainSel', '[data-console-open]', '#hdrStop'].map(s => { const b = $('#topBar ' + s).getBoundingClientRect(); return { s, x: Math.round(b.x), y: Math.round(b.y + b.height / 2), right: Math.round(b.right) }; }));
  for (const width of [1280, 1440, 1700]) {
    await page.setViewportSize({ width, height: 900 }); await page.waitForTimeout(150);
    const sim = await bar(); assert(sim.every(b => Math.abs(b.y - sim[0].y) <= 2), `More than one row at ${width}: ` + JSON.stringify(sim));
    for (let i = 1; i < sim.length; i++) assert(sim[i].x >= sim[i - 1].right, `${sim[i].s} is over ${sim[i - 1].s} at ${width}`);
    assert(sim.at(-1).right <= width && await page.evaluate(() => { const n = $('#droneSource'); return n.scrollWidth <= n.clientWidth; }), `The bar is cut short at ${width}`);
    await page.locator('#viewLab').click(); await page.waitForTimeout(150); assert.deepStrictEqual(await bar(), sim, 'The bar moved in the FC lab');
    await page.locator('#viewWorld').click(); await page.waitForTimeout(150); assert.deepStrictEqual(await bar(), sim, 'The bar moved in the Map editor');
    assert(!await page.locator('#droneAdd').isVisible() && !await page.locator('#terrainSel').isVisible(), 'The Map editor shows the drone or the map in the bar');
    await page.locator('#viewSim').click();
  }
  for (const width of [390, 768, 1100]) {
    await page.setViewportSize({ width, height: 900 }); await page.waitForTimeout(200);
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth && ['#droneSelect', '#droneAdd', '#liveBtn', '#terrainSel', '#hdrStop'].every(s => { const b = $(s).getBoundingClientRect(); return b.width > 20 && b.x >= 0 && b.right <= innerWidth; })), `Something of the bar is off the page at ${width}`);
  }
  await page.setViewportSize({ width: 1440, height: 900 }); await page.waitForTimeout(150);
  console.log('The bar: one row from 1280 px, the same in every view, all of it in reach down to a phone');

  // Every layout has its picture and its figures, and they are the simulator's; the drone on screen hears nothing of it.
  const state = () => page.evaluate(() => JSON.stringify([fleetSnapshot().drones, uid, designRevision, undo.i, undo.stack.length, S.p, fleet.active === fleet.selected, objectLibrary.list.length, envr]));
  const before = await state(); await gallery();
  await page.evaluate(async () => { for (const c of droneGallery.cards.values()) { c.node.scrollIntoView(); for (let i = 0; i < 100 && !c.figure; i++) await new Promise(r => setTimeout(r, 20)); if (!c.figure || c.failed) throw Error('No picture of ' + c.it.name); } });
  assert.strictEqual(await state(), before, 'Looking at the drones changed the one on the map');
  assert.deepStrictEqual(await page.evaluate(() => [...document.querySelectorAll('[data-set=layouts] .object-card__name')].map(n => n.textContent).length), await page.evaluate(() => Object.keys(PRESETS).length));
  assert(await page.evaluate(() => [...droneGallery.cards.values()].every(c => { const g = c.stage.canvas.getContext('2d'), d = g.getImageData(0, 0, c.stage.canvas.width, c.stage.canvas.height).data; let n = 0; for (let i = 3; i < d.length; i += 4) n += d[i] > 0; return n > d.length / 4 * 0.02; })), 'A picture is empty');
  await shot('layouts');
  const said = await page.evaluate(() => Object.fromEntries(Object.keys(PRESETS).map(k => { const s = droneGalleryRead(droneGallery.cards.get('p:' + k).it).stats; return [k, [s.mass, s.motors, s.tw]]; })));
  await page.locator('#droneGalleryClose').click(); assert(await page.evaluate(() => !droneGallery.node && !objectGl.renderer && !objectGl.stages.size), 'The window left its pictures behind');
  const flown = await page.evaluate(() => { const out = {}; for (const k of Object.keys(PRESETS)) { const d = fleetCreate(k), s = droneDesignStats(); out[k] = [s.mass, s.motors, s.tw]; setEditMode(false); running = false; fleetRemove(d.id); } return out; });
  for (const k in said) said[k].forEach((v, i) => assert(Math.abs(v - flown[k][i]) < 1e-9, `${k}: the card says ${said[k]}, the simulator ${flown[k]}`));
  console.log('Pictures and figures of every layout: the simulator’s own; looking changes nothing');

  // Added with Add, or by clicking its picture; the keyboard goes back to flying.
  await gallery(); await page.locator('[data-drone-add="p:hex"]').click();
  assert(await page.evaluate(() => !droneGallery.node && fleet.drones.length === 2 && actuators().length === 6 && document.activeElement.id !== 'droneAdd'), 'Add did not add the hexacopter');
  await gallery(); await page.locator('[data-drone-item="p:tri"] canvas').click();
  assert(await page.evaluate(() => !droneGallery.node && fleet.drones.length === 3 && designs.preset === 'tri'), 'Its picture did not add it');

  // A saved design has a card of its own, and can be shared as it was saved.
  await page.evaluate(async () => { cfg.frame.mass = 0.777; recomputeProps(); save(); $('#designName').value = 'My tri'; await saveDesign(true); cfg.frame.mass = 0.4; recomputeProps(); save(); });
  await gallery(); assert.strictEqual(await page.locator('[data-set=mine] .object-card__name').textContent(), 'My tri'); await shot('mine');
  await page.locator('[data-set=mine] .drone-share').click(); await page.waitForFunction(() => $('#shareDlg').open);
  const saved = await page.evaluate(() => $('#shareLink').value); assert.strictEqual(await page.evaluate(async l => (await readDesignCode(l)).design.frame, saved), 0.777, 'The saved design was not shared as saved'); await shot('share');
  await page.locator('#shareDlg [data-close-dialog]').click(); assert(await page.evaluate(() => !!droneGallery.node), 'Closing the link closed the window');
  // One on the map is shared as it is now, whichever is selected.
  await page.locator('[data-drone-item="m:' + await page.evaluate(() => fleet.drones[1].id) + '"] .drone-share').click(); await page.waitForFunction(() => $('#shareDlg').open);
  assert.strictEqual(await page.evaluate(async () => (await readDesignCode($('#shareLink').value)).design.comps.filter(c => c.type === 'motor').length), 6, 'Shared another drone than the one asked for');
  await page.locator('#shareDlg [data-close-dialog]').click();

  // A shared one: a wrong code says so and nothing is lost; a right one is added, and the selected drone stays as it is.
  const ours = await page.evaluate(() => JSON.stringify(fleet.drones.map(d => d.state.cfg.frame.mass)));
  await page.locator('#droneShared').click(); await page.locator('#shareIn').fill('nonsense'); await page.locator('#shareOpen').click();
  await page.waitForFunction(() => /isn't|that/.test($('#shareOpenMsg').textContent)); assert(await page.evaluate(() => $('#shareInDlg').open && !!droneGallery.node && fleet.drones.length === 3));
  await page.locator('#shareIn').fill(saved); await page.locator('#shareOpen').click(); await page.waitForFunction(() => fleet.drones.length === 4);
  assert(await page.evaluate(ours => !droneGallery.node && !document.querySelector('dialog[open]') && cfg.frame.mass === 0.777 && fleet.selected.name === 'My tri' && JSON.stringify(fleet.drones.slice(0, 3).map(d => d.state.cfg.frame.mass)) === ours, ours), 'A shared design was not added beside the others');
  console.log('Added by button and picture; shared from the map and as saved; opened from a code');

  // Selected by its picture; taken off the map, the selected one too; the last one stays.
  await gallery(); const first = await page.evaluate(() => fleet.drones[0].id); await page.locator(`[data-drone-item="m:${first}"] canvas`).click(); assert(await page.evaluate(id => fleet.selected.id === id && !droneGallery.node, first), 'Its picture did not select it');
  await gallery(); page.once('dialog', d => d.dismiss()); await page.locator(`[data-drone-remove="${first}"]`).click(); assert.strictEqual(await page.evaluate(() => fleet.drones.length), 4, 'Removed without a yes');
  page.on('dialog', d => d.accept());
  for (let n = 3; n; n--) { await page.locator('[data-drone-remove]').first().click(); assert.strictEqual(await page.evaluate(() => fleet.drones.length), n); assert.strictEqual(await page.locator('[data-set=here] .drone-row').count(), n); assert(await page.evaluate(() => fleet.active === fleet.selected && cfg === fleet.selected.state.cfg)); }
  assert(await page.locator('[data-drone-remove]').isDisabled(), 'The last drone can be taken away');
  // Refused, the window stays and says why.
  await page.evaluate(() => { agent.busy = true; }); await page.locator('[data-drone-add="p:hex"]').click();
  assert(await page.evaluate(() => fleet.drones.length === 1 && !!droneGallery.node) && await page.locator('#droneGalleryDlg [data-design-note]').isVisible(), 'A refused drone closed the window or gave no reason'); await page.evaluate(() => { agent.busy = false; });
  await page.keyboard.press('Escape'); await page.waitForFunction(() => !droneGallery.node && !objectGl.renderer);
  console.log('Selected and taken off the map; the last one stays; a refusal says why');

  // A part of an imported model: in its own colours, the picture made after the design was put away again; without its file, its size.
  await page.locator('#addPart').click(); await page.locator('#partModelImport').click();
  await page.locator('#partModelFile').setInputFiles({ name: 'green.glb', mimeType: 'model/gltf-binary', buffer: greenBox() }); await page.waitForFunction(() => partImport.draft && !partImport.busy);
  await page.locator('#partImportSize').fill('.2'); await page.locator('#partImportSize').dispatchEvent('change'); await page.locator('#objectConfirm').click(); await page.waitForFunction(() => !partImport.active);
  const model = await page.evaluate(async () => { $('#designName').value = 'With a model'; await saveDesign(true); fleetCreate('blank'); setEditMode(false); return designs.list.find(d => d.name === 'With a model').id; });
  const green = () => page.evaluate(id => { const c = droneGallery.cards.get('d:' + id).stage.canvas, d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 0; i < d.length; i += 4) n += d[i + 3] > 0 && d[i + 1] > 60 && d[i + 1] > 2 * d[i] && d[i + 1] > 2 * d[i + 2]; return n; }, model);
  await gallery(); await page.waitForTimeout(400); assert(await green() > 40, 'An imported part is not in the picture: ' + await green()); await shot('model');
  await page.locator('#droneGalleryClose').click();
  await page.evaluate(id => { const c = designs.list.find(d => d.id === id).design.comps.find(c => c.model); const gone = Promise.reject(Error('gone')); gone.catch(() => {}); partModels.set(c.model.fileId + ':' + c.model.up, gone); }, model);
  await gallery(); await page.waitForTimeout(400); assert.strictEqual(await green(), 0); assert(await page.evaluate(id => { const c = droneGallery.cards.get('d:' + id); let box = 0; c.figure.traverse(x => { box += x.material === objectMats().ownMass; }); return !c.failed && box > 0; }, model), 'A part whose file is gone left a hole'); await shot('model-gone');
  await page.locator('#droneGalleryClose').click(); await page.evaluate(() => { fleetRemove(fleet.selected.id); });
  console.log('An imported part, with its file and without');

  // From the FC lab, with no drone selected, and on a phone in the dark.
  await page.locator('#viewLab').click(); await gallery(); await page.locator('[data-drone-add="p:quadx"]').click(); assert(await page.evaluate(() => labOpen() && fleet.drones.length === 2 && LAB.id === fleet.selected.id), 'The FC lab did not take the drone added from it'); await page.locator('#viewSim').click();
  await page.selectOption('#droneSelect', ''); await gallery(); assert.strictEqual(await page.locator('[data-set=here] .cur').count(), 0); await page.locator('[data-drone-add="d:' + await page.evaluate(() => designs.list.find(d => d.name === 'My tri').id) + '"]').click(); assert(await page.evaluate(() => fleet.selected?.name === 'My tri' && !!designs.cur), 'A saved design was not added with none selected');
  await page.setViewportSize({ width: 390, height: 844 }); await page.evaluate(() => { document.documentElement.dataset.theme = 'dark'; }); await page.waitForTimeout(200); await gallery();
  assert(await page.evaluate(() => { const d = droneGallery.node.getBoundingClientRect(), box = droneGallery.node.querySelector('.drone-gallery'); return d.width <= innerWidth && box.scrollWidth <= box.clientWidth && [...box.querySelectorAll('button:not([hidden] *)')].every(b => { const r = b.getBoundingClientRect(); return !r.width || r.x >= 0 && r.right <= innerWidth && r.width >= 24; }); }), 'The window does not fit a phone');
  for (const s of ['.drone-share', '[data-drone-remove]']) assert(await page.locator('.drone-row ' + s).first().evaluate(b => { const r = b.getBoundingClientRect(), c = b.closest('.drone-row').getBoundingClientRect(); return r.top >= c.top && r.bottom <= c.bottom && r.right <= c.right; }), s + ' is out of its row on a phone');
  await shot('phone'); await page.locator('#droneGalleryClose').click();
  assert.deepStrictEqual(errors, []);
  console.log('From the FC lab, from no selection, and on a phone');
} finally { await browser?.close(); server.close(); } })().catch(e => { console.error(e); process.exitCode = 1; });
