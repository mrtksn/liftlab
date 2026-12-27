'use strict';
// A robot with no propeller in the page: a two-joint arm built from a bare frame. Its program comes by itself (a
// slider for each joint) and follows its parts until someone edits it; Run sends the sliders' angles to the servos,
// Stop does what each is set to (holds, goes to its middle, lets go); a servo "moved by me" stands where it's set; the
// airframe check doesn't scold it for not flying; an old design's set angle stays.
//   node tools/test_robot.cjs [--enable-gpu]
const assert = require('assert'), { serve, launch, flying } = require('./browser.cjs');
const server = serve();
(async () => {
  await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
  try {
    browser = await launch({ args: process.argv.includes('--enable-gpu') ? ['--enable-gpu'] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
    const page = await browser.newPage(), errors = []; page.on('pageerror', e => errors.push(e.message));
    await page.addInitScript(flying);
    await page.route(/fonts\.google|goatcounter|gc\.zgo/, r => r.abort());
    await page.goto('http://127.0.0.1:' + server.address().port, { waitUntil: 'networkidle' });
    await page.waitForFunction(() => typeof fleet !== 'undefined' && fleet.ready && brt.ready);
    await page.evaluate(() => {
      running = false; setTerrain('open', 1); envr.turb = 0;
      window.settle = async () => { for (let i = 0; i < 200 && !brt.ready; i++) await new Promise(r => setTimeout(r, 20)); };
      window.knobNames = () => JSON.parse(cfg.software.project.panel).knobs.map(k => k.name);
      window.fly = s => { for (const end = fleet.time + s; fleet.time < end;) fleetStep(100); };
      window.angles = () => joints().map(j => +(jst.get(j.id).th * R2D).toFixed(1));
    });

    // From a bare frame: no motor, no program; the first servo brings one, the next is added to it
    const built = await page.evaluate(async () => {
      loadPreset('blank'); running = false; cfg.frame.mass = 2; const out = { bare: [cfg.software, brt.err] };
      const sh = addComp('joint'); sh.name = 'Shoulder'; Object.assign(sh, { pos: [0, 0, 0.03], hingeAz: 90, range: 60 }); structural(); out.one = knobNames();
      const up = mkLink('Upper arm', 0, 0, 0.03, { az: 0, el: 90, length: 0.12, mass: 0.02, parent: sh.id }), el = mkJoint('Elbow', 0, 0, 0.15, { hingeAz: 90, range: 60, parent: up.id });
      cfg.comps.push(up, el, mkLink('Forearm', 0, 0, 0.15, { az: 0, el: 0, length: 0.10, mass: 0.015, parent: el.id })); structural(); doReset(); running = false; await settle(); fly(0.1);
      window.arm = { sh, el }; out.two = knobNames(); out.ready = brt.ready; out.state = runtimeState();
      out.rows = [...document.querySelectorAll('#acts .an')].map(x => x.textContent);
      const env = envelopeCalc(); out.check = [env.verdict, env.title]; return out;
    });
    assert.deepStrictEqual(built.bare, [null, 'no motors yet']);
    assert.deepStrictEqual([built.one, built.two], [['shoulder'], ['shoulder', 'elbow']], 'a slider for each joint, as they come');
    assert(built.ready, JSON.stringify(built.state)); assert.strictEqual(built.state[0], 'Ready');
    assert.deepStrictEqual(built.rows, ['Shoulder', 'Elbow'], 'a row for each servo, with no motor there');
    assert.deepStrictEqual(built.check, ['', 'Stays on the ground']);

    // Run: the sliders move the servos. Stop: a new one holds; one set to goes to its middle, or gets no pulses at all
    const moved = await page.evaluate(async () => {
      const set = async (a, b) => { arm.sh.stop = a; arm.el.stop = b; structural(); doReset(); running = false; await settle(); };
      const go = () => { fly(0.2); runtimeCtl('run'); fly(0.2); brt.rt.knobs.shoulder = 30; brt.rt.knobs.elbow = -45; fly(1.5); const run = angles(); runtimeCtl('stop'); fly(1.5); return [run, angles(), joints().map(j => jst.get(j.id).cmd)]; };
      const kinds = [arm.sh.stop, arm.el.stop], hold = go(); await set('zero', 'off'); const mixed = go(); await set('hold', 'hold');
      return { kinds, hold, mixed, crashed: S.crashed };
    });
    assert(!moved.crashed, moved.crashed);
    assert.deepStrictEqual(moved.kinds, ['hold', 'hold'], 'a new servo holds on Stop');
    const close = (a, b) => a.every((x, i) => Math.abs(x - b[i]) < 3);
    assert(close(moved.hold[0], [30, -45]), 'Run: the servos go where the sliders say: ' + moved.hold[0]);
    assert(close(moved.hold[1], [30, -45]), 'Stop: they hold: ' + moved.hold[1]);
    assert(Math.abs(moved.mixed[1][0]) < 3 && moved.mixed[2][0] === 1500 && Number.isNaN(moved.mixed[2][1]), 'Stop: one to its middle, the other let go: ' + JSON.stringify(moved.mixed));

    // Moved by me: where it's set, whatever the program sends. Its wired centre is the servo's middle.
    const mine = await page.evaluate(async () => {
      arm.el.mode = 'manual'; arm.el.manual = 20; const C = JSON.parse(JSON.stringify(computers())); C.wiring ||= { parts: {}, boards: {} }; (C.wiring.parts ||= {})[arm.sh.id] = { ...C.wiring.parts[arm.sh.id], center: 1400 };
      setComputers(C, 'test'); save(); running = false; await settle(); fly(0.2); runtimeCtl('run'); fly(1.5); const at0 = angles(), zero = JSON.parse(cfg.software.project.constants).zero;
      brt.rt.knobs.shoulder = 30; brt.rt.knobs.elbow = -45; fly(1.5); return { at0, zero, set: angles() };
    });
    assert(Math.abs(mine.set[1] - 20) < 3, 'moved by me: ' + mine.set);
    assert.strictEqual(mine.zero[0], 1400, 'the starter takes the servo\'s own middle pulse');
    assert(Math.abs(mine.at0[0]) < 3 && Math.abs(mine.set[0] - 30) < 3, 'a servo whose middle is 1400 µs stands straight at 0 and turns as told: ' + [mine.at0, mine.set]);

    // Edited, the program is the person's: another servo leaves it alone. Taken out untouched, it goes with the last servo.
    const own = await page.evaluate(async () => {
      const p = JSON.parse(JSON.stringify(cfg.software.project)); p.files.tick += '\n// mine'; setSoftware(p, 'software'); addComp('joint'); const kept = cfg.software.project.files.tick.endsWith('// mine') && knobNames().length === 2;
      const add4 = async () => { loadPreset('blank'); running = false; const was = cfg.software; for (let i = 0; i < 4; i++) { const m = mkMotor('M' + (i + 1), 0.2 * Math.cos(Math.PI / 4 + i * Math.PI / 2), 0.2 * Math.sin(Math.PI / 4 + i * Math.PI / 2), 0.02, { spin: i % 2 ? -1 : 1 }); cfg.comps.push(m); } structural(); return [was, knobNames().includes('throttle') || knobNames().includes('arm')]; };
      return { kept, quad: await add4() };
    });
    assert(own.kept, 'an edited program stays as it is when a servo is added');
    assert.deepStrictEqual(own.quad, [null, true], 'propellers on a bare frame: LiftLab\'s flight program');

    // A design saved before the program moved every servo: one with nothing to steer stood at its set angle, and still does
    const old = await page.evaluate(() => {
      const a = mkJoint('Flap', 0, 0, 0, { manual: 25 }), b = mkJoint('Tail', 0, 0, 0, { manual: 25 }), m = mkMotor('M', 0, 0, 0, { parent: b.id }), c = mkJoint('Now', 0, 0, 0, { manual: 25 });
      delete a.mtype; delete b.mtype; migrateComps([a, b, m, c, ...defaultSensors()]); return [a.mode, b.mode, c.mode];
    });
    assert.deepStrictEqual(old, ['manual', 'auto', 'auto']);

    // A robot on supplies, with no battery and no sensors: opened again it has none still, and its motor turns. A supply asked for too much says so
    const bench = await page.evaluate(async () => {
      loadPreset('blank'); running = false; const C = computers(), b = boardOf('core'), W = C.wiring ||= {}; cfg.comps.length = 0; const j = mkJoint('Motor', 0.05, 0, 0.03, { hingeAz: 90 }); cfg.comps.push(j); motorUse(j, 'gearmotor', W.parts ||= {}, cfg.comps);
      W.sources = [{ id: 's1', kind: 'usb', name: 'The computer\'s USB', maxA: 0.5 }, { id: 's2', kind: 'bench', name: 'Motor supply', volts: 5, maxA: 2 }]; W.power = { ['board:' + b.id]: 's1', ['motor:' + j.id]: 's2' }; battCfg().avionicsW = 0; structural();
      applyDesign(JSON.parse(designSnap())); afterLoad(); running = false; for (let i = 0; i < 200 && !brt.ready; i++) await new Promise(r => setTimeout(r, 20));
      const fly = s => { for (const end = fleet.time + s; fleet.time < end;) fleetStep(100); }, id = joints()[0].id, sensors = cfg.comps.filter(c => c.type === 'sensor').length;
      fly(0.4); runtimeCtl('run'); fly(0.2); brt.rt.knobs.motor = 60; fly(1.5); for (let i = 0; i < 100 && !/supply/.test($('#tileBatt').innerText); i++) await new Promise(r => setTimeout(r, 100)); const rpm = (jst.get(id).rate || 0) * 30 / Math.PI, tile = $('#tileBatt').innerText;
      battCfg().avionicsW = 8; doReset(); running = false; fly(0.6); return { sensors, rpm, tile, off: simWaits(), knobs: Object.keys(brt.rt ? brt.rt.knobs : {}) };
    });
    assert.strictEqual(bench.sensors, 0, 'opening it gave it sensors'); assert(bench.rpm > 30, 'its motor does not turn: ' + JSON.stringify(bench));
    assert.match(bench.tile, /No battery\s+On The computer's USB, Motor supply/); assert.strictEqual(bench.off[0], 'No power'); assert.match(bench.off[1], /^The computer's USB shut off: asked for 1\.\d+ A, more than its 0\.5 A, so .* is off\. Reset/);
    // Nothing stands where it has nothing: no motor test without a propeller or a wheel, no empty boxes where the sticks' names would be. Opened from a link, the view comes near it
    const bare = await page.evaluate(async () => {
      const v = document.querySelector('.view'), wait = ms => new Promise(r => setTimeout(r, ms)), drawn = n => { const was = v.getAttribute('data-sky'); v.setAttribute('data-sky', was || 'day'); const c = getComputedStyle(n).backgroundColor; if (was == null) v.removeAttribute('data-sky'); return c !== 'rgba(0, 0, 0, 0)'; };
      const see = async () => { await wait(700); return { test: $('#fvTestSec').checkVisibility(), parts: $('#compCount').textContent, boxes: [...document.querySelectorAll('.vb-label')].filter(n => n.checkVisibility() && drawn(n)).map(n => n.textContent) }; };
      setEditMode(false); const its = await see(), code = await designCode('Motor bench', JSON.parse(designSnap())); loadPreset('quadx'); running = false; const quad = await see(); designLoaded(null, ''); designSettle(); cam.anim = null; cam.dist = 3.6;
      await openDesignCode(code, 'a shared link'); await wait(1200); return { its, quad, name: fleet.selected.name, dist: cam.dist };
    });
    assert.deepStrictEqual(bare.its, { test: false, parts: '1 joint', boxes: [] }); assert(bare.quad.test && bare.quad.boxes.length === 2, 'the quadcopter has both: ' + JSON.stringify(bare.quad));
    assert(bare.name === 'Motor bench' && bare.dist < 1.6, 'opened from a link, seen from near: ' + JSON.stringify(bare));
    assert.deepStrictEqual(errors, []);
    console.log('robot: ok');
  } finally { if (browser) await browser.close(); server.close(); }
})().catch(e => { console.error(e); server.close(); process.exitCode = 1; });
