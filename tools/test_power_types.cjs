'use strict';
// Power sources by type, in the page: a pack's size and type on its card (its Battery settings, mass and undo follow), a
// USB port that shuts off when it's asked for too much and works again after a repair, a type of one's own, the
// assistant's battery settings, and a design that brings its type along.
//   node tools/test_power_types.cjs [--enable-gpu]
const assert = require('node:assert'), { serve, launch, flying } = require('./browser.cjs'), server = serve();
(async () => {
  await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
  try {
    browser = await launch({ args: process.argv.slice(2) });
    const page = await browser.newPage({ viewport: { width: 1400, height: 900 } }), errors = []; page.on('pageerror', e => errors.push(e.message));
    await page.addInitScript(flying); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    await page.goto('http://127.0.0.1:' + server.address().port, { waitUntil: 'networkidle' }); await page.waitForFunction(() => fleet.ready && brt.ready);
    console.log(await page.evaluate(async () => {
      const check = (v, m) => { if (!v) throw Error(m); }, near = (a, b, m) => check(Math.abs(a - b) < 1e-6, m + ': ' + a + ', not ' + b), wait = ms => new Promise(r => setTimeout(r, ms));
      const pick = (sel, v) => { const s = $(sel); check(s, 'No ' + sel); s.value = v; s.dispatchEvent(new Event('change', { bubbles: true })); s.blur(); };
      loadPreset('quadx'); running = false; await wait(100); UI_PANELS.select('form');
      const pack = () => cfg.comps.find(c => c.battery), show = id => compFocus({ kind: 'power', id });
      // a size: its settings, the Battery settings and its mass
      show(pack().id); check($('#pw-preset-' + pack().id).value === 'custom', 'The layout\'s pack is no size on the list');
      check(!$('#pw-type-' + pack().id), 'A type to choose with only one'); pick('#pw-preset-' + pack().id, 'lipo3s1300');
      near(battCfg().maxA, 97, 'its rating'); near(battCfg().cells, 3, 'its cells'); near(pack().mass, 0.18 * 3 / 4, 'its mass'); near(designVref(), 12, 'the motors\' reference volts');
      undoStep(); near(battCfg().cells, 4, 'undo: its cells'); near(pack().mass, 0.18, 'undo: its mass');
      // a type of one's own: the pack takes it, its card has its own limits, and the design carries it
      const L = JSON.parse(JSON.stringify(TYPES_SHIPPED.power.lipo)); delete L.presets;
      Object.assign(L, { id: 'life', label: 'LiFePO4 battery', cell: { ...L.cell, full: 3.6, rated: 3.2, ref: 3.2, low: 2.8, flat: 2.5, rating: 10, mass: 0.028 }, model: 'function model(st, p, params, dt) {\n  return { volts: p.cells * (2.5 + 1.1 * p.charge) - params.rInt * p.amps, drain: p.amps / (3600 * params.capacity), heat: params.rInt * p.amps * p.amps };\n}' });
      check(!typeErrors('power', L).length, typeErrors('power', L).join()); typeLibrarySave('power', L); show(null); show(pack().id); pick('#pw-type-' + pack().id, 'life');
      check(pack().pack.type === 'life' && battCfg().type === 'life', 'The pack did not take its type'); near(battCfg().low, 2.8, 'its own low limit'); near(designVref(), 12.8, 'its reference volts');
      near(pack().mass, 0.028 * 4 * 1.3 + 0.003, 'its mass by its type'); near(sourceSpec(computers(), powerSources(computers(), cfg.comps)[0], cfg.comps).maxA, 13, '10C'); check(+$('#batt-low').max === 3.4, 'The limit goes past a full cell: ' + $('#batt-low').max);
      doReset(); near(+S.battV.toFixed(2), 14.37, 'a full pack, half an amp drawn');
      check(computers().types.power && computers().types.power.life, 'The design does not carry the type');
      const file = JSON.stringify({ format: FILE_FORMAT, version: 1, name: 't', design: JSON.parse(designSnap()) }); undoStep(); check(!battCfg().type && battCfg().low === 3.3, 'Undo did not bring the LiPo back');
      typeLibraryRemove('power', 'life'); check(!powerType('life'), 'Still in the library'); applyDesign(readDesignFile(file).design); afterLoad(); check(powerType('life') && battType().id === 'life', 'A design file lost its type');
      // the assistant: a type by its id, its fields checked
      let said = ''; try { AGENT_TOOLS.set_frame.run({ battery: { type: 'sun' } }); } catch (e) { said = e.message; } check(/battery\.type: one of lipo, life/.test(said), said);
      AGENT_TOOLS.set_frame.run({ battery: { type: 'lipo', cells: 2, capacity: 1 } }); check(!battCfg().type && pack().pack.cells === 2, 'The assistant\'s battery'); near(battCfg().maxA ?? packSpec(computers(), pack(), cfg.comps).maxA, 20, '20C of 1 Ah');
      return 'Packs: sizes, types of one\'s own, mass, limits, undo, design files and the assistant follow the type';
    }));
    console.log(await page.evaluate(async () => {
      const check = (v, m) => { if (!v) throw Error(m); }, wait = ms => new Promise(r => setTimeout(r, ms));
      loadPreset('quadx'); running = false; await wait(100); compAddPick('power:usb'); await wait(100); check($('#ap-kind').value === 'usb' && $('#ap-preset').value === 'usb2', 'Add power does not open on the USB port'); $('[data-add-power-go]').click(); await wait(100);
      if ($('#archDlg').open) $('#archDlg').close();
      const pi = computers().boards.find(b => !b.tasks.includes('core')), id = computers().wiring.sources[0].id; setPowered('board:' + pi.id, id); editWiring(w => { w.boards[pi.id] = { ...w.boards[pi.id], watts: 4 }; }, 'test'); doReset();
      const st = () => S.packs.get(id), step = s => { for (let i = 0; i < s / PDT; i++) physStep(); };
      step(0.1); check(st().V === 5 && !st().cut, 'It gives 5 V: ' + st().V); step(0.5); check(st().cut && st().V === 0, 'It did not shut off at ' + st().I + ' A');
      check(sup.log.some(l => /shut off: asked for 0\.8\d A, more than its 0\.5 A: Pi Zero is off/.test(l.msg)), 'It does not say why: ' + sup.log.map(l => l.msg).join(' | '));
      editWiring(w => { w.boards[pi.id].watts = 1; }, 'test'); repairAll(); step(0.6); check(!st().cut && st().V > 4.9, 'Repaired, it is still off');
      return 'A USB port shuts off over its rating, says so, and works again after a repair';
    }));
    assert.deepStrictEqual(errors, []); console.log('No page errors');
  } finally { if (browser) await browser.close(); server.close(); }
})().catch(e => { console.error(e); server.close(); process.exitCode = 1; });
