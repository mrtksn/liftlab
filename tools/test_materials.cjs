'use strict';
// What parts are made of, and the frame that rings, in the page. The cards: a frame, its arms, a rod and a solid part, their
// mass that follows and the one that stays, undone and redone; a type of one's own from a card. The Library's Materials. The
// switches of the extra physics, with what each costs; an IMU on soft pads. The gyro's spectrum: from "Let the frame vibrate"
// to a notch that takes the hump out. What is kept: over a reload, in a link, and old maps and replays as they were.
//   node tools/test_materials.cjs [--enable-gpu]
const assert = require('node:assert'), { serve, launch, flying } = require('./browser.cjs'), server = serve();
(async () => {
  await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
  try {
    browser = await launch({ args: process.argv.slice(2) });
    const page = await (await browser.newContext({ viewport: { width: 1400, height: 1000 } })).newPage(), errors = []; page.on('pageerror', e => errors.push(e.message));
    await page.addInitScript(flying); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    const at = 'http://127.0.0.1:' + server.address().port, open = async () => { await page.goto(at, { waitUntil: 'networkidle' }); await page.waitForFunction(() => fleet.ready && brt.ready); await page.evaluate(() => { running = false; }); }; await open();
    const fill = async (sel, v) => { await page.fill(sel, String(v)); await page.locator(sel).blur(); }, st = (f, a) => page.evaluate(f, a), near = (got, want, share, what) => assert(Math.abs(got / want - 1) <= share, `${what}: ${got}, not ${want}`);
    const shown = sel => page.locator(sel).isVisible(), text = sel => page.locator(sel).innerText(), swings = async sel => (await text(sel)).match(/([\d.]+)(?:–([\d.]+))? Hz/).slice(1).map(Number);

    // ── the frame ──
    await st(() => { loadPreset('quadx'); running = false; UI_PANELS.select('air'); }); await page.click('#frameHead');
    assert.deepStrictEqual([await page.inputValue('#frame-material'), await page.locator('#frame-matauto').count()], ['', 0], 'A frame has a material before one is picked');
    assert.deepStrictEqual(await page.locator('#frame-material option').allInnerTexts(), ['Not set', ...await st(() => Object.values(TYPES.materials).map(t => t.label))]);
    await page.selectOption('#frame-material', 'pla'); assert.strictEqual(await page.inputValue('#frameMass-n'), '0.45', 'Picking a material changed a mass that was set'); assert(!await page.isChecked('#frame-matauto'));
    await page.check('#frame-matauto'); assert.strictEqual(await page.inputValue('#frameMass-n'), '0.45', 'It starts from what it weighed'); const full = +await page.inputValue('#frame-matfill-n'); assert(full > 1 && full < 100);
    await fill('#frame-matfill-n', 2 * full); const twice = +await page.inputValue('#frameMass-n'); assert(twice > 0.6 && twice < 0.9, 'Twice as full it weighs ' + twice);
    await page.selectOption('#frame-material', 'aluminium'); assert(+await page.inputValue('#frameMass-n') > 1.5 * twice, 'Aluminium is no heavier than PLA');
    await fill('#frameMass-n', 0.5); assert(!await page.isChecked('#frame-matauto'), 'A mass set by hand still follows its material'); await page.selectOption('#frame-material', 'foam'); assert.strictEqual(await st(() => cfg.frame.mass), 0.5);
    await st(() => undoStep()); assert.strictEqual(await page.inputValue('#frame-material'), 'aluminium'); await st(() => { undoStep(); }); assert(await page.isChecked('#frame-matauto'), 'Undo did not give the mass back to its material'); await st(() => { redoStep(); redoStep(); }); assert.deepStrictEqual(await st(() => [cfg.frame.material, cfg.frame.mass]), [{ type: 'foam', ...await st(() => ({ fill: cfg.frame.material.fill })) }, 0.5]);
    // all its settings, and its type, a copy of one's own from here
    assert(!await shown('#frame-mat-density'), 'A figure few change is in view'); await page.click('#frameMore'); assert(await shown('#frame-mat-density')); await fill('#frame-mat-density-n', 40); await page.click('#moreDlgSave'); assert.strictEqual(await st(() => cfg.frame.material.density), 40);
    await page.click('#frameMore'); await page.click('#frame-matcode'); assert.strictEqual(await text('#typeLibTitle'), 'Foam (EPP): your own copy'); await fill('#tlib-label', 'Packing foam'); await fill('#tlib-def-density', 25); await page.click('#typeSave'); await page.click('#moreDlgSave');
    assert.deepStrictEqual(await st(() => [cfg.frame.material.type, typeSource('materials', 'packing-foam'), !!computers().types.materials['packing-foam']]), ['packing-foam', 'library', true]);

    // ── its arms, in their fold ──
    await page.selectOption('#frame-material', ''); assert.strictEqual(await page.locator('#frame-matauto').count(), 0); const line = () => text('#frameArms summary'); assert.match(await line(), /^Arms · carbon tube.* · tube 14 × 1 mm · \d+(–\d+)? Hz$/);
    await page.click('#frameArms summary'); const thin = await swings('#frameArms summary'); assert.strictEqual(await page.locator('#frame-arm-usual').count(), 0);
    await fill('#frame-arm-d-n', 20); assert((await swings('#frameArms summary'))[0] > 1.4 * thin[0], 'Thicker arms do not swing faster'); await page.selectOption('#frame-arm-material', 'petg'); assert((await swings('#frameArms summary'))[0] < 0.4 * thin[0], 'PETG arms swing as fast as carbon'); assert.match(await line(), /PETG.* · tube 20 × 1 mm/);
    await page.selectOption('#frame-arm-shape', 'bar'); assert(await shown('#frame-arm-h') && !await page.locator('#frame-arm-d').count()); await fill('#frame-arm-w-n', 12); await fill('#frame-arm-h-n', 12); assert.deepStrictEqual(await st(() => cfg.frame.arms), { material: { type: 'petg' }, shape: 'bar', w: 0.012, h: 0.012 });
    const box = await st(() => { let m = null; drone.traverse(o => { if (!m && o.geometry?.type === 'BoxGeometry' && o.userData.compId === actuators()[0].id) m = [o.geometry.parameters.height, o.geometry.parameters.depth, '#' + o.material.color.getHexString()]; }); return [m, TYPES.materials.petg.color]; }); assert.deepStrictEqual(box[0], [0.012, 0.012, box[1]], 'The arms are not drawn as they are made');
    await page.click('#frame-arm-usual'); assert.deepStrictEqual([await st(() => cfg.frame.arms), (await swings('#frameArms summary'))[0]], [undefined, thin[0]]); assert(await shown('#frame-arm-shape'), 'Its fold closed as it was reset');

    // ── a rod and a solid part ──
    const [rod, block] = await st(() => { const r = mkLink('Boom', 0, 0, 0.05, { length: 0.3 }), b = mkMass('Block', 0, 0, 0.1, { size: [0.05, 0.05, 0.05], mass: 0.1 }); cfg.comps.push(r, b); structural(); return [r.id, b.id]; }), f = (id, k) => `#f-${id}-${k}`, card = id => page.click(`.comp[data-id="${id}"] .comp-head`);
    await card(rod); await page.selectOption(f(rod, 'material'), 'aluminium'); await page.check(f(rod, 'matauto')); await fill(f(rod, 'matfill-n'), 100); await page.click('#more-' + rod); await page.selectOption(f(rod, 'sec-shape'), 'bar'); await fill(f(rod, 'sec-w-n'), 10); await fill(f(rod, 'sec-h-n'), 5); await page.click('#moreDlgSave');
    near(await st(id => compById(id).mass, rod), 0.01 * 0.005 * 0.3 * 2700, 1e-4, 'A rod\'s mass from its material'); await fill(f(rod, 'llen-n'), 0.6); near(await st(id => compById(id).mass, rod), 0.01 * 0.005 * 0.6 * 2700, 1e-4, 'Twice as long');
    await card(block); await page.selectOption(f(block, 'material'), 'wood'); await page.check(f(block, 'matauto')); await fill(f(block, 'matfill-n'), 50); assert.strictEqual(+await page.inputValue(f(block, 'mass-n')), +(0.5 * 0.125e-3 * await st(() => TYPES.materials.wood.params.density)).toFixed(3), 'A half-full block of wood');
    await fill(f(block, 'mass-n'), 0.2); assert(!await page.isChecked(f(block, 'matauto'))); assert(await st(id => { const b = cfg.comps.find(c => c.type === 'mass' && c.id !== id); return !document.querySelector(`#f-${b.id}-material`); }, block), 'A battery asks what it is made of');
    console.log('Cards: a frame, its arms, a rod, a solid part; masses that follow and stay; undo; a material of one\'s own');

    // ── the Library ──
    await st(() => UI_PANELS.select('form')); await page.click('#compLibrary'); await page.click('[data-tlib-tab="materials"]'); assert.strictEqual(await page.locator('#typeLibDlg .tlib-row:visible').count(), await st(() => Object.keys(TYPES.materials).length)); assert.match(await text('[data-type="materials:petg"]'), /kg\/m³ · [\d.]+ GPa/);
    await page.click('#tlibNew'); assert.deepStrictEqual(await page.locator('#typeLibDlg .dissue').allInnerTexts(), [], 'A new material is not valid as it comes'); await fill('#tlib-label', 'Nylon'); await fill('#tlib-def-stiffness', 1.7); await fill('#tlib-from-stiffness', 'Measured: a bar, its first swing');
    const code = await page.inputValue('#tlib-model'); await fill('#tlib-model', code.replace('params.density', 'params.weight')); assert.match((await page.locator('#typeLibDlg .dissue').allInnerTexts()).join(), /model: .*weight/); assert(await page.locator('#typeSave').isDisabled()); await fill('#tlib-model', code); await page.click('#typeSave');
    assert(await shown('[data-type="materials:nylon"]')); await page.click('#tlibClose'); assert.deepStrictEqual(await st(() => [TYPES.materials.nylon.sources.stiffness, materialRun(TYPES.materials.nylon, k => TYPES.materials.nylon.params[k]).stiffness]), ['Measured: a bar, its first swing', 1.7e9]);
    await st(() => { archOpen(); typeLibraryOpen({ add: true }); }); assert.strictEqual(await page.locator('[data-tlib-tab="materials"]').count(), 0, 'A material can be added as a part'); await page.click('#tlibClose'); await st(() => $('#archDlg').close());
    console.log('The Library: its materials, one of one\'s own, a mistake said');

    // ── the switches ──
    await st(() => { loadPreset('quadx'); running = false; UI_PANELS.select('form'); }); const imu = await st(() => cfg.comps.find(c => c.type === 'sensor' && chipType(sensorTypeOf(c))).id);
    await st(id => compFocus({ kind: 'device', id }), imu); assert.strictEqual(await page.locator(f(imu, 'mount')).count(), 0, 'An IMU\'s pads are there with nothing that shakes them');
    await page.click('#rtab-environment'); assert.deepStrictEqual(await st(() => SIM_EXTRAS.map(x => [x.id, $('#extra-' + x.id).checked])), [['structure', false], ['wakes', true], ['sensors', false]]);
    assert.strictEqual(await text('label[for=extra-structure] + output'), await st(() => `≈ ${Math.round(100 * SIM_EXTRAS[0].share)} %`)); await page.check('#extra-structure'); assert(await st(() => envr.structure && extraOn('structure'))); await page.waitForSelector(f(imu, 'mount'));
    await page.selectOption(f(imu, 'mount'), 'silicone'); const bob = async () => +(await text(f(imu, 'padhz'))).match(/at (\d+) Hz/)[1], stiff = await bob(); await fill(f(imu, 'padthick-n'), 6); assert(await bob() < 0.8 * stiff, 'Thicker pads do not bob slower'); await page.selectOption(f(imu, 'padcount'), '1'); assert(await bob() < 0.5 * stiff);
    assert(await st(id => Math.abs(structureRings(structureMesh()).filter(r => r.share.get(id) > 0.9 && !r.stiff).length - 6) < 1, imu), 'The IMU does not move six ways on its pad'); await page.selectOption(f(imu, 'mount'), ''); assert.strictEqual(await st(id => compById(id).pad, imu), undefined);
    // what it takes, as measured here
    await st(async () => { await testLift(); await testFly(1); for (let i = 0; i < 12; i++) { const t = performance.now(), was = fleet.time; fleetStep(200); flightPerf.record(16, 5, performance.now() - t, fleet.time - was); } EXTRAS_UI.now(); }); assert.match(await text('label[for=extra-structure] + output'), /^\+\d+ %$/, 'What it takes is not said'); assert.match(await text('#extrasTook'), /^0\.\d+ s$/);
    await page.uncheck('#extra-wakes'); await page.check('#extra-sensors'); assert.deepStrictEqual(await st(() => [envr.rotorSamples, envr.sensorEffects]), [1, true]); await page.check('#extra-wakes'); await page.uncheck('#extra-sensors');
    console.log('The switches: off at first, what each takes, an IMU on pads');

    // ── the gyro's spectrum: from nothing, to a hump, to a notch that takes it out ──
    await st(async () => { userAction('set', ['env', 'structure', false]); loadPreset('quadx'); armsSet({ shape: 'bar', w: 0.012, h: 0.012, material: { type: 'petg' } }); structural(); await testLift(); await testFly(5); }); await page.click('#tabTuning');
    const record = async () => { await st(async () => { runtimeKnob(tuneRt().C.panel.knobs.find(k => k.filter === 'record').name, 1); await testFly(3); }); await page.waitForFunction(() => TUNE_UI.spec); }, says = want => page.waitForFunction(w => new RegExp(w).test($('#tuneVibSay').textContent), want, { timeout: 8000 }).catch(async () => assert.fail(`Not "${want}": ${await text('#tuneVibSay')}`));
    await record(); await says('^Nothing shakes it enough'); assert.strictEqual(await page.locator('.tune-vib.has-marks').count(), 0); await page.click('#tuneShake'); assert(await st(() => envr.structure && !TUNE_UI.rec && $('#extra-structure').checked), 'The spectrum\'s button is not the same switch'); assert.strictEqual(await page.locator('#tuneShake').count(), 0);
    await st(() => testFly(3)); await record(); const { p, marks } = await st(() => ({ p: GyroSpectrum.peak(TUNE_UI.spec), marks: TUNE_UI.rec.marks.map(m => [m.name, m.hz]) })); assert(p.size > 3, 'Soft arms do not shake the gyro: ' + JSON.stringify(p));
    assert(marks.some(([n, hz]) => n === 'motors' && Math.abs(hz - p.hz) < 5), 'Its hump is not at a motor: ' + JSON.stringify([p, marks])); await says(`at ${p.hz} Hz, and the filters take it out`); assert.strictEqual(await page.locator('.tune-vib.has-marks').count(), 1);
    const cv = await page.locator('#tuneVib').boundingBox(); await page.mouse.move(cv.x + 30 + (cv.width - 38) * p.hz / 500, cv.y + 60); await page.waitForFunction(() => /°\/s.* · .*M\d/.test($('#tuneVibAt').textContent)); await page.mouse.move(5, 5);
    await st(() => { for (const k of tuneRt().C.panel.knobs) if (['auto', 'follow'].includes(k.filter)) runtimeKnob(k.name, 0); return testFly(0.5); }); await says(`at about ${p.hz} Hz. A notch there`); await page.click('#tuneNotch'); await st(() => testFly(2)); await says(`at ${p.hz} Hz, and the filters take it out`); assert(await st(() => !S.crashed && S.p[2] > 0.3), 'It does not fly on with it');
    console.log(`The spectrum: ${p.size.toFixed(1)} °/s at ${p.hz} Hz, named; a notch set there takes it out`);

    // ── what is kept ──
    await st(id => { const c = cfg.comps.find(c => c.type === 'sensor' && chipType(sensorTypeOf(c))); c.pad = { material: { type: 'gel' }, side: 0.006, thick: 0.004, count: 4 }; cfg.frame.material = { type: 'nylon', auto: true, fill: 0.3 }; structural(); save(); }); const design = () => st(() => [cfg.frame.material, cfg.frame.arms, cfg.frame.mass, cfg.comps.find(c => c.pad).pad]), was = await design();
    const link = await st(async () => shareBase() + '#' + SHARE_KEY + await designCode('Shaky')); await open(); assert.deepStrictEqual(await design(), was, 'A reload lost what it is made of'); assert.deepStrictEqual(await st(() => [envr.structure, $('#extra-structure').checked]), [true, true], 'A reload lost the switch');
    const other = await (await browser.newContext({ viewport: { width: 1400, height: 1000 } })).newPage(); other.on('pageerror', e => errors.push(e.message)); await other.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort()); await other.goto(link, { waitUntil: 'networkidle' }); await other.waitForFunction(() => fleet.ready && cfg.frame.material);
    assert.deepStrictEqual(await other.evaluate(() => [cfg.frame.material, cfg.frame.arms, cfg.frame.mass, cfg.comps.find(c => c.pad).pad]), was, 'A link lost what it is made of'); assert.deepStrictEqual(await other.evaluate(() => [typeSource('materials', 'nylon'), envr.structure]), ['design', false], 'Its material did not come along'); await other.close();
    assert.deepStrictEqual(await st(() => { const env = { ...DEFAULT_ENVIRONMENT }; delete env.structure; envr.structure = true; applyWorld({ environment: env }); return [envr.structure, $('#extra-structure').checked]; }), [false, false], 'An old replay\'s world has it on');
    assert.deepStrictEqual(errors, []); console.log('Kept over a reload and in a link; an old replay flies as it did. No page errors');
  } finally { if (browser) await browser.close(); server.close(); }
})().catch(e => { console.error(e); server.close(); process.exitCode = 1; });
