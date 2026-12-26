'use strict';
// Motors in the page. The library: a motor of one's own, from another one, with a setting, a model and code of its own, put on
// the airframe from + Add; a part's own type edited in place. The cards: every joint motor by its Type, its model, command and
// stop, what its driver chip decides, where it's wired. A robot with each of them: its starter moves them all, what they say of
// themselves reaches the program, and they stop as set. The assistant sets one too, and the FC lab's reference names every output.
//   node tools/test_robot_motors.cjs [--enable-gpu]
const assert = require('node:assert'), { serve, launch, flying } = require('./browser.cjs'), server = serve();
(async () => {
  await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
  try {
    browser = await launch({ args: process.argv.slice(2) });
    const page = await browser.newPage({ viewport: { width: 1400, height: 1000 } }), errors = []; page.on('pageerror', e => errors.push(e.message));
    await page.addInitScript(flying); await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    await page.goto('http://127.0.0.1:' + server.address().port, { waitUntil: 'networkidle' }); await page.waitForFunction(() => fleet.ready && brt.ready);
    const fill = async (sel, v) => { await page.fill(sel, String(v)); await page.locator(sel).blur(); }, bad = () => page.locator('#typeLibDlg .dissue').allInnerTexts();
    await page.evaluate(() => { loadPreset('quadx'); running = false; UI_PANELS.select('form'); });

    // ── the library ──
    await page.click('#compLibrary'); await page.click('[data-tlib-tab="motors"]');
    assert.strictEqual(await page.locator('#typeLibDlg .tlib-row:visible').count(), 9, 'LiftLab\'s motors aren\'t all there');
    await page.click('#tlibNew'); assert.deepStrictEqual(await bad(), [], 'A new motor is not valid as it comes');
    await fill('#tlib-label', 'Winch'); await page.selectOption('#tlib-start', 'gearmotor'); assert.strictEqual(await page.inputValue('#tlib-label'), 'Winch', 'Starting as another lost its name');
    await fill('#tlib-set-name', 'slip'); await page.click('#tlib-set-add'); await fill('#tlib-def-slip', 0.25); await page.check('#tlib-core-slip');
    await fill('#tlib-max-slip', 100); assert.deepStrictEqual(await page.evaluate(() => { const f = TLIB.draft.fields.at(-1); return [f.max, f.step, f.dp]; }), [100, 0.1, 1], 'Its slider did not follow its limits');
    await fill('#tlib-max-slip', 1); const code = await page.inputValue('#tlib-model');
    await fill('#tlib-model', code.replace('params.nothing', '').replace('return { torque: kt * amps,', 'return { torque: kt * amps * params.nope,')); assert.match((await bad()).join(), /model: line \d+: .*nope/, 'A mistake in its code is not said');
    assert(await page.locator('#typeSave').isDisabled(), 'It can be saved with a mistake in it');
    await fill('#tlib-model', code.replace('return { torque: kt * amps,', 'return { torque: kt * amps * (1 - params.slip),')); assert.deepStrictEqual(await bad(), []);
    // While it is typed: the mistake is said within a moment, no saving, the cursor stays; mended, it is gone
    const typed = () => page.evaluate(() => { const a = document.activeElement, b = document.getElementById('typeIssues').getBoundingClientRect(), d = document.getElementById('typeLibDlg').getBoundingClientRect(); return [a.id, a.selectionStart, document.getElementById('typeSave').disabled, b.height > 0 && b.top >= d.top && b.bottom <= d.bottom]; });
    const at = await page.locator('#tlib-model').evaluate(x => { const n = x.value.indexOf('return'); x.focus(); x.setSelectionRange(n, n); x.scrollIntoView({ block: 'end' }); return n; });
    await page.keyboard.type('oops '); await page.waitForFunction(() => document.querySelector('#typeIssues .dissue')); assert.match((await bad()).join(), /model: line \d+: .*oops/); assert.deepStrictEqual(await typed(), ['tlib-model', at + 5, true, true], 'A mistake while typing');
    for (let i = 0; i < 5; i++) await page.keyboard.press('Backspace'); await page.waitForFunction(() => document.getElementById('typeIssues').hidden); assert.deepStrictEqual(await typed(), ['tlib-model', at, false, false], 'Mended while typing');
    await page.click('#tlib-m-add'); await fill('#tlib-m-m1', 'Big one'); await fill('#tlib-m-m1-torque', 0.5); await fill('#tlib-m-m1-size', '60, 30, 30');
    await page.selectOption('#tlib-m-also', 'slip'); await fill('#tlib-m-m1-slip', 0.1); await fill('#tlib-chip-l298n-only', 'brakes no'); assert.deepStrictEqual(await bad(), []);
    // The JSON edited, Save pressed straight from it: broken, it is said and not saved; right, the edit is in what is saved
    await page.click('#typeLibDlg summary:has-text("Definition (JSON)")'); const J = await page.inputValue('#tlib-json');
    await page.fill('#tlib-json', J.slice(0, 40)); await page.click('#typeSave', { force: true }); await page.waitForFunction(() => /^JSON: /.test((document.querySelector('#typeIssues .dissue') || {}).textContent)); assert(!await page.evaluate(() => TYPES.motors.winch));
    await page.fill('#tlib-json', JSON.stringify({ ...JSON.parse(J), note: 'Winds a rope' })); await page.locator('#tlib-json').blur(); assert.deepStrictEqual(await bad(), []);
    await page.fill('#tlib-json', JSON.stringify({ ...JSON.parse(J), note: 'Winds a long rope' }));
    await page.click('#typeSave'); assert(await page.locator('[data-type="motors:winch"]').isVisible()); await page.click('#tlibClose'); assert.strictEqual(await page.evaluate(() => TYPES.motors.winch.note), 'Winds a long rope');
    assert.deepStrictEqual(await page.evaluate(() => { const T = motorType('winch'), m = T.presets.choices.m1; return [T.params.slip, m.label, m.values.torque, m.values.slip, m.body.size, T.drivers.l298n.only.brakes]; }), [0.25, 'Big one', 0.5, 0.1, [0.06, 0.03, 0.03], false]);
    // + Add puts it on the airframe, its card open there
    await page.evaluate(() => { archOpen(); typeLibraryOpen({ add: true }); }); await page.click('[data-tlib-tab="motors"]'); await page.click('[data-tlib-add="winch"]');
    const id = await page.evaluate(() => joints()[0].id), f = k => `#f-${id}-${k}`, card = `.comp[data-id="${id}"]`;
    assert(await page.locator(f('slip')).isVisible(), 'Its own setting is not on its card'); assert.strictEqual(await page.evaluate(id => motorSetting(compById(id), 'slip'), id), 0.25);
    assert(await page.evaluate(() => !!computers().types.motors.winch), 'The design does not carry the motor');
    await page.selectOption(f('model'), 'm1'); assert.deepStrictEqual(await page.evaluate(id => { const c = compById(id), K = jointCase(c); return [motorSetting(c, 'slip'), motorSetting(c, 'torque'), K.size, K.solid]; }, id), [0.1, 0.5, [0.06, 0.03, 0.03], true]);

    // ── its type, from its own card: a built-in one becomes a copy that it uses, with what it was set to ──
    await page.selectOption(f('mtype'), 'sts3215'); await page.selectOption(f('model'), '12v'); await page.evaluate(id => { const c = compById(id); c.range = 70; edited(c, 'range'); }, id);
    await page.click(card + ' [data-more]'); await page.click(f('code')); assert.strictEqual(await page.innerText('#typeLibTitle'), 'Feetech STS3215: your own copy');
    await fill('#tlib-label', 'My servo'); await page.click('#typeSave'); assert(!await page.locator('#typeLibDlg').isVisible()); await page.click('#moreDlgSave');
    assert.deepStrictEqual(await page.evaluate(id => { const c = compById(id); return [c.mtype, c.range, motorPresetOf(c), typeSource('motors', 'my-servo')]; }, id), ['my-servo', 70, '12v', 'library'], 'The copy lost what it was set to');
    await page.evaluate(() => undoStep()); assert.strictEqual(await page.evaluate(id => compById(id).mtype, id), 'sts3215', 'Undo did not give its own type back');

    // ── the cards ──
    const seen = () => page.evaluate(id => [...document.querySelectorAll(`.comp[data-id="${id}"] .comp-body > .core-f`)].filter(n => n.checkVisibility()).map(n => (n.querySelector('label')?.textContent || n.textContent).trim()), id);
    const wants = { servo: ['Turns ±'], servo360: [], gearmotor: ['Model', 'Speed without a load', 'Encoder counts a turn (0: none)'], sts3215: ['Version', 'Command', 'Turns ±'], 'dynamixel-x': ['Model', 'Command', 'Turns ±'], damiao: ['Model', 'Command', 'Turns ±'], robstride: ['Model', 'Command', 'Turns ±'] };
    for (const [t, want] of Object.entries(wants)) {
      await page.selectOption(f('mtype'), t); const got = await seen(), wiring = await page.innerText(f('wiring'));
      for (const w of ['Type', 'Wiring', ...want]) assert(got.some(g => g.startsWith(w)), t + ' shows no ' + w + ': ' + got.join(', '));
      assert(!/No board|no pin/i.test(wiring) || t === 'servo', t + ' is not wired: ' + wiring); assert(!await page.evaluate(() => /No program/.test($('#tileCode').innerText)), 'No program with ' + t);
    }
    await page.selectOption(f('by'), '1'); assert(!(await seen()).some(g => g.startsWith('Turns ±')), 'A motor told a speed still has a range'); assert.match(await page.innerText(card + ' .comp-sum'), /on and on/);
    // its driver chip decides what there is to set, and whether it can let go
    await page.selectOption(f('mtype'), 'gearmotor'); const has = k => page.locator(f(k)).count(); assert.deepStrictEqual([await has('brakes'), await has('stop')], [1, 1]);
    await page.evaluate(id => editWiring(w => { (w.parts[id] ||= {}).driver = 'l9110s'; }, 'chip'), id); assert.deepStrictEqual([await has('brakes'), await has('stop')], [0, 0], 'The L9110S always brakes');
    await page.evaluate(id => editWiring(w => { w.parts[id].driver = 'drv8833'; }, 'chip'), id); assert.deepStrictEqual([await has('brakes'), await has('stop')], [1, 1]);
    await page.click(f('wiring')); assert(await page.locator('#hw-chip-' + id).isVisible(), 'Its wiring does not open from its card');
    console.log('Library and cards: a motor of one\'s own, models, chips, wiring, undo');

    // ── the assistant, and the program's reference ──
    const ai = await page.evaluate(id => {
      const set = a => AGENT_TOOLS.set_motor.run({ id, ...a }), at = undo.i, was = set({}), looked = undo.i === at, r = set({ type: 'gearmotor', model: 'n20-100', settings: { counts: 700, brakes: false, nope: 1, rate: -5 }, stop: 'hold' }), m = set({ type: 'damiao', command: 2, stop: 'off' });
      return { was, looked, r, m, c: { ...compById(id) }, shown: document.querySelector(`#f-${id}-mtype`)?.value, wrong: (() => { try { AGENT_TOOLS.set_motor.run({ id: cfg.comps.find(c => c.type === 'sensor').id }); } catch (e) { return e.message; } })(), prop: AGENT_TOOLS.set_motor.run({ id: actuators()[0].id }),
        ref: rtContext(softwareOf().project, 'tick').find(g => g[0] === 'It returns')[1].filter(r => /^out\[/.test(r[0])), pi: rtContext(softwareOf().project, 'pi').find(g => g[0] === 'It returns')?.[1].filter(r => /^out\[/.test(r[0])).length || 0 };
    }, id);
    assert(ai.looked, 'Looking at a motor made an undo step'); assert.deepStrictEqual([ai.was.type, ai.was.can_be.types.damiao, ai.was.settings.brakes.is], ['gearmotor', 'Damiao', true]);
    assert.deepStrictEqual([ai.r.model, ai.r.settings.counts.is, ai.r.settings.brakes.is, ai.r.not_set.length], ['n20-100', 700, false, 3], JSON.stringify(ai.r.not_set)); assert.match(ai.r.not_set.join('; '), /nope.*rate.*stop/);
    assert.deepStrictEqual([ai.m.type, ai.m.gets.unit, ai.m.turns, ai.m.stop, ai.m.not_set, ai.c.by, ai.shown], ['damiao', 'N·m', 'on and on', 'off', undefined, 2, 'damiao']); assert.match(ai.wrong, /has no motor/); assert.strictEqual(ai.prop.type, 'brushless');
    assert.strictEqual(ai.ref.length, 5, JSON.stringify(ai.ref)); assert.match(ai.ref[0][1], /^M1 · µs, 1000 to 2000, 1000: stopped$/); assert.match(ai.ref[4][1], /· N·m, -7 to 7, 0: stopped$/); assert.strictEqual(ai.pi, 0);
    console.log('The assistant sets one, says what it could not; the reference names every output');

    // ── a robot of them ──
    const L = [[2, [['servo', 30], ['servo360', 50], ['gearmotor', 60, { counts: 1440 }], ['sts3215', -40], ['sts3215', 20, { by: 1, busId: 2 }]]], [3, [['dynamixel-x', 60]]], [6, [['damiao', 45], ['damiao', 60, { by: 1, busId: 2, master: 18 }], ['damiao', 0.5, { by: 2, busId: 3, master: 19 }]]], [12, [['robstride', -45]]]];
    for (const [cells, list] of L) {
      const out = await page.evaluate(async ([cells, list]) => {
        running = false; setTerrain('open', 1); envr.turb = 0; loadPreset('blank'); running = false; cfg.frame.mass = 8; battCfg().cells = cells;
        const fly = s => { for (const end = fleet.time + s; fleet.time < end;) fleetStep(100); };
        list.forEach(([t, , o], i) => { const j = mkJoint('J' + (i + 1), 0.05 * i - 0.1, 0, 0.1, { hingeAz: 90 }); cfg.comps.push(j); motorUse(j, t, ((computers().wiring ||= {}).parts ||= {}), cfg.comps); Object.assign(j, o); cfg.comps.push(mkLink('Rod ' + (i + 1), 0.05 * i - 0.1, 0, 0.1, { parent: j.id, length: 0.05, mass: 0.01 })); });
        structural(); doReset(); running = false; for (let i = 0; i < 200 && !brt.ready; i++) await new Promise(r => setTimeout(r, 20)); fly(0.3);
        const knobs = JSON.parse(cfg.software.project.panel).knobs; runtimeCtl('run'); fly(0.2); knobs.forEach((k, i) => { brt.rt.knobs[k.name] = list[i][1]; }); fly(2);
        const now = () => joints().map(j => { const st = jst.get(j.id); return { th: st.th * R2D, rpm: (st.rate || 0) * 30 / Math.PI, says: st.fb && { ...st.fb }, err: (st.bus || {}).err || st.why || '' }; }), moved = now();
        runtimeCtl('stop'); fly(1); return { moved, stopped: now(), crashed: S.crashed, err: brt.err };
      }, [cells, list]);
      assert(!out.crashed && !out.err, JSON.stringify(out.err));
      list.forEach(([t, want, o = {}], i) => {
        const m = out.moved[i], s = out.stopped[i], who = t + ' ' + i + ': ' + JSON.stringify([m, s]), turns = o.by || t === 'servo360' || t === 'gearmotor'; assert.strictEqual(m.err, '', who);
        if (!turns) { assert(Math.abs(m.th - want) < 3, who); assert(Math.abs(s.th - (t === 'servo' ? 0 : want)) < 4, 'Stopped: ' + who); }
        else { assert(m.rpm > 5, who); assert(Math.abs(s.rpm) < (o.by === 2 ? 0.1 * m.rpm : 1), 'Stopped: ' + who); }   // (one told a torque runs out)
        if (m.says) assert(Math.abs(m.says.angle * 180 / Math.PI - m.th) < 6 || turns, 'It says another angle: ' + who);
        assert.strictEqual(!!m.says, !['servo', 'servo360'].includes(t), 'What it says: ' + who);
      });
    }
    assert.deepStrictEqual(errors, []); console.log('A robot of each joint motor: moved by its program, heard by it, stopped as set. No page errors');
  } finally { if (browser) await browser.close(); server.close(); }
})().catch(e => { console.error(e); server.close(); process.exitCode = 1; });
