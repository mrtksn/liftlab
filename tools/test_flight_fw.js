// What LiftLab sends a robot's flight controller (its wiring, its program, its motors' and its power monitor's drivers), as the
// pages make it, for tools/test_flight_fw.c to give to the whole firmware: one robot with a motor of every kind and an INA3221 on
// its two packs, on each board (a C3 has the pins for all but the wheel). And the shipped robot that drives, from its own page: its
// wiring, its program, its controls, and what its wheels are. And the one that balances, likewise.
//   node tools/test_flight_fw.js FILE
'use strict';
const assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm');
const ctx = vm.createContext({ console, atob, TextEncoder, battCfg: () => ({ cells: 2, capacity: 1 }), window: { addEventListener() {} }, LAWS: {}, RN_TASK_FORMULAS: {}, cfg: { comps: [] }, actuators: () => ctx.cfg.comps.filter(c => c.type === 'motor') });
for (const f of ['math', 'defaults-data', 'types', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'board-hardware', 'motor-models', 'power-models', 'motor-drivers', 'motor-wiring', 'hardware', 'driver-presets', 'boards', 'joints', 'link', 'sensor-models', 'sensor-drivers', 'part-geometry', 'designs', 'software'])
  vm.runInContext(fs.readFileSync(`js/${f}.js`, 'utf8'), ctx, { filename: f + '.js' });
vm.runInContext('this.A = { hardwarePlan, hardwareSettings, runtimeChannels, rtDesignDevices, rtCompile, rtImage, rtPacked, rtDriversImage, rtMotorsImage, rtDevFloats };', ctx);
const A = ctx.A, out = [], hex = b => Buffer.from(b).toString('hex');

const joint = (id, name, mtype, more = {}) => ({ id, type: 'joint', name, pos: [0, 0, 0], ...(mtype ? { mtype } : {}), ...more });
// (the board's order: the servo, then the others as the design has them)
const robot = enc => [joint(1, 'Wheel', 'gearmotor', { counts: enc ? 1632 : 0 }), joint(2, 'Fan', 'gearmotor', { stop: 'off' }), joint(3, 'Grip'),
  joint(4, 'Hip', 'sts3215', { busId: 1, stop: 'hold' }), joint(5, 'Knee', 'sts3215', { busId: 2, by: 1, stop: 'zero' }),
  joint(6, 'Yaw', 'damiao', { busId: 1, master: 17, stop: 'off' }), joint(7, 'Arm', 'damiao', { busId: 2, master: 18, by: 1, stop: 'zero' })];
const PARTS = { 2: { driver: 'mosfet' } };
const PACKS = [{ id: 20, type: 'mass', battery: true, name: 'Battery', pack: { cells: 2, capacity: 1 } }, { id: 21, type: 'mass', battery: true, name: 'Board pack', pack: { cells: 2, capacity: 0.5 } }];
const MONITOR = { pmonChip: 'ina3221', pmonDriver: 'code', pmonAddress: 65, pmonCh: [{ source: 20, shunt: 0.01 }, {}, { source: 21, shunt: 0.1 }] };

// The program: every output is its knob, or let go; it shows what the motors say (−99: nothing), its pack's volts, and counts; early: how long
// it heard one of them in its first 0.9 s, which it spends beside the program before it (id: a memory of its own)
function program(chs, devs, id) {
  const knobs = chs.flatMap((c, i) => [{ name: 'v' + i, kind: 'slider', min: -3000, max: 3000, step: 0.0001, value: c.kind === 'servo' ? 1500 : 0 }, { name: 'off' + i, kind: 'switch' }]);
  const says = devs.flatMap(d => d.outputs.map(([k]) => [d.name + '_' + k, `s.dev.${d.name} == null ? -99 : s.dev.${d.name}.${k}`]));
  const tick = `function tick(st, s, knobs, dt) {
  if (st.n == null) st.n = 0;
  st.n += 1;
  if (st.age${id} == null) { st.age${id} = 0; st.early${id} = 0; }
  st.age${id} += dt;${devs.length ? `
  if (st.age${id} < 0.9 && s.dev.${devs.at(-1).name} != null) st.early${id} += dt;` : ''}
  return { out: [${chs.map((c, i) => `knobs.off${i} > 0.5 ? OFF : knobs.v${i}`).join(', ')}], show: { n: st.n, early: st.early${id}, pack: s.vbatt${says.map(([k, e]) => `, ${k}: ${e}`).join('')} }, panic: 0 };
}`;
  return { panel: { knobs, show: ['n', 'early', 'pack', ...says.map(s => s[0])] }, constants: {}, files: { tick } };
}
// A design on a board as it goes to the board: its lines, its upload, and the names the test knows its numbers by
function give(kind, name, motors, { pi = false, prog = null, monitor = MONITOR } = {}) {
  const comps = ctx.cfg.comps = [...motors, ...PACKS];
  const C = { boards: [{ id: 1, kind, name: 'FC', tasks: ['core'] }, ...(pi ? [{ id: 2, kind: 'pi4', name: 'Pi', tasks: ['pi'] }] : [])], wiring: { parts: PARTS, boards: { 1: { ...(pi ? { fcLinkTx: 17, fcLinkRx: 39 } : {}), ...monitor } } } };
  ctx.cfg.computers = C; const b = C.boards[0], plan = A.hardwarePlan(C, comps, b); assert.deepEqual([...plan.errors], [], name + ' on ' + kind);
  const chs = [...A.runtimeChannels(b)], devs = [...A.rtDesignDevices()], P = A.rtCompile(prog ? prog(program(chs, devs, 'P' + out.length)) : program(chs, devs, 'P' + out.length)); assert.deepEqual([...P.errors], []);
  const im = A.rtImage(P); assert.equal(im.tests, 1);
  const { up, why } = A.rtPacked(P, im.img, A.rtDriversImage(), A.rtMotorsImage(), { code: 7168, arena: 2048, img: 40960, knobs: 64, drivers: 16384, drvArena: 4096, motors: 16384, motorArena: 4096 }); assert.equal(why, '');
  out.push(`design ${kind} ${name}`, ...[...A.hardwareSettings(plan)].map(l => 'set ' + l), ...chs.map(c => `out ${(c.j || c.c).name} ${c.kind}`),
    ...plan.joints.drives.map(d => `drive ${d.c.name} ${d.kind} ${d.pins.join(' ')}`), 'devs ' + (P.devs ? A.rtDevFloats(P.devs) : 0), ...[...P.panel.show].map(s => 'show ' + s), 'up ' + hex(up));
  return up;
}
for (const [kind, enc, pi] of [['s3', true, false], ['esp32', true, true], ['c3', false, false]]) {
  const R = robot(enc).filter(c => kind !== 'c3' || c.name !== 'Wheel'), same = give(kind, 'robot', R, { pi });
  // the same motors with other settings (its drivers are others), another program with the same drivers, one with none
  const stiff = give(kind, 'stiffer', R.map(c => c.name === 'Yaw' ? { ...c, kp: 90 } : c), { pi }); assert.notDeepEqual(same, stiff);
  give(kind, 'counts-by-two', R, { pi, prog: p => { p.files.tick = p.files.tick.replace('st.n += 1', 'st.n += 2'); return p; } });
  give(kind, 'no-buses', R.filter(c => c.id < 4), { pi, monitor: {} });
  // its drives in another order: not how this board is wired
  give(kind, 'other-order', [R.find(c => c.name === 'Hip'), ...R.filter(c => c.name !== 'Hip')], { pi });
}
const kinds = out.filter(l => l.startsWith('up ')).length;
(async () => {
  const run = await require('./headless')({ layout: 'rover' });
  for (const [name, size] of [['rover', 1], ['strider', 0]]) {
  const { lines, why } = run((name, size) => {
    loadPreset(name);
    const b = boardOf('core'), plan = hardwarePlan(computers(), cfg.comps, b), project = rtFromDesign(softwareOf().project, designValues()), level = { ...JSON.parse(project.constants), levelZ: [0, 0, 1], levelX: [1, 0, 0] }, P = rtCompile({ ...project, constants: JSON.stringify(level) }), one = s => s.replaceAll(' ', '_'), W = drivenWheels(b).filter(Boolean), D = designValues(), L = D['leg.body'] ? { leg: { body: D['leg.body'], weights: D['leg.weights'], bones: D['leg.bones'] } } : null, tyre = wheels().find(w => w.parent === W[0].j.id);
    // (its IMU calibrated: it lies level, facing ahead)
    if (plan.errors.length || P.errors.length) return { why: JSON.stringify([...plan.errors, ...P.errors]) };
    // (the rover's classic ESP32 may take the middle size only)
    const { up, why } = rtPacked(P, rtImage(P).img, rtDriversImage(), rtMotorsImage(), { ...RT_SIZES[size], drivers: 16384, drvArena: 4096, motors: 16384, motorArena: 4096 });
    return { why, lines: ['design ' + b.kind + ' ' + name, ...hardwareSettings(plan).map(l => 'set ' + l), ...runtimeChannels(b).map(c => `out ${one((c.j || c.c).name)} ${c.kind}`), ...plan.joints.drives.map(d => `drive ${one(d.c.name)} ${d.kind} ${d.pins.join(' ')}`),
      'devs 0', ...P.panel.show.map(s => 'show ' + s), ...P.panel.knobs.map(k => `knob ${k.name} ${k.value}`), 'cover ' + rtFcCoverArg(P.panel),
      ...P.sites.flatMap((s, i) => s.parts?.[0]?.label ? [`log ${i} ${s.parts[0].label}`] : []),   // (what its log lines begin with)
      // what it stands on. The rover: its wheels' radius and how far apart they are [m], how fast their motors turn at which duty [rad/s], the counts of their encoders
      // Strider: its body [kg, m ahead of and over its hips, kg·m²], a knee, an axle and what turns with it, its legs' bones [m, rad], its wheels [m], which way they turn, the speed their motors' messages go up to [rad/s]
      L ? `balances ${[...L.leg.body, ...L.leg.weights, L.leg.bones[0], L.leg.bones[1] * D2R, tyre.radius, Math.sign(W[0].ahead), W[0].j.spanSpeed].join(' ')}` : `wheels ${tyre.radius} ${Math.abs(W[0].turn * 2 * tyre.radius)} ${motorTop(W[0].j)} ${W[0].full} ${W[0].j.counts} ${wheelsAbout()}`, 'up ' + Array.from(up, v => v.toString(16).padStart(2, '0')).join('')] };
  }, name, size);
  assert.equal(why, ''); out.push(...lines);
  }
  fs.writeFileSync(process.argv[2] || '/dev/stdout', out.join('\n') + '\n');
  if (process.argv[2]) console.log(`A robot with a motor of every kind, for three boards: ${kinds} uploads. The shipped rover and Strider, each for its own.`);
  process.exit(0);
})().catch(e => { console.error(e.message); process.exit(1); });
