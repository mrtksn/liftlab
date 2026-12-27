'use strict';
// Materials (js/materials.js, defaults/types/materials/): each shipped one whole, with where its figures are from; a mass that
// follows from one, and one that was set, which stays; what comes in with a file kept valid; a design that carries its own; code of
// one's own for what a motor shakes with and what a chip filters; the switch, and maps from before it; the assistant's tool.
//   node tools/test_materials.js
const assert = require('node:assert/strict'), near = (got, want, share, what) => assert(Math.abs(got / want - 1) <= share, `${what}: ${got}, not ${want}`);
(async () => {
  const run = await require('./headless')({ layout: 'quadx' });

  // ── LiftLab's own ──
  const shipped = run(() => Object.values(TYPES_SHIPPED.materials).map(t => ({ id: t.id, errors: typeErrors('material', t), params: t.params, fields: t.fields.map(f => f.path[0]), sources: t.sources, is: materialRun(t, k => t.params[k]) })));
  for (const id of ['carbon-plate', 'carbon-tube', 'pla', 'petg', 'aluminium', 'wood', 'foam']) assert(shipped.some(t => t.id === id), 'no ' + id);
  for (const t of shipped) {
    assert.deepEqual(t.errors, [], t.id); assert.deepEqual(Object.keys(t.params).sort(), t.fields.slice().sort(), t.id + ': each setting has its field');
    for (const k of Object.keys(t.params)) assert(t.sources[k]?.length > 15, `${t.id}: no word on where its ${k} is from`);
    near(t.is.density, t.params.density, 1e-6, t.id + '\'s density'); assert(t.is.stiffness > t.is.shear && t.is.loss > 0 && t.is.loss < 1.5, t.id + ' makes no sense: ' + JSON.stringify(t.is));
  }
  const by = Object.fromEntries(shipped.map(t => [t.id, t.is])); assert(by['carbon-tube'].stiffness > 10 * by.pla.stiffness && by.pla.stiffness > 10 * by.tpu.stiffness && by.tpu.stiffness > 10 * by.silicone.stiffness, 'from stiff to soft');
  assert(by.aluminium.loss < by.pla.loss && by.pla.loss < by.gel.loss, 'from what rings on to what takes it');

  // ── one with a mistake says which ──
  const wrong = run(() => { const P = TYPES_SHIPPED.materials.pla, of = o => typeErrors('material', { ...JSON.parse(JSON.stringify(P)), id: 'mine', ...o }).join(' | '); return [
    of({}), of({ model: P.model.replace('params.density', 'params.weight') }), of({ params: { ...P.params, density: 0 } }), of({ params: { ...P.params, fill: 1 } }), of({ color: 'grey' }), of({ sources: { colour: 'a book' } }), of({ model: 'const x = 1;' }), of({ model: 'function model(p, params) { return { density: 1 }; }' })]; });
  assert.equal(wrong[0], ''); for (const [i, say] of [/weight/, /density, stiffness or shear over 0/, /fill/, /color/, /sources/, /function model/, /stiffness/].entries()) assert.match(wrong[i + 1], say);

  // ── a mass that follows from it ──
  const mass = run(() => {
    loadPreset('quadx'); const box = mkMass('Box', 0, 0, 0.1, { size: [0.08, 0.05, 0.03], mass: 0.2 }), ball = mkMass('Ball', 0, 0, 0.2, { shape: 'sphere', radius: 0.03 }), can = mkMass('Can', 0, 0, 0.3, { shape: 'cylinder', radius: 0.02, length: 0.1 }), rod = mkLink('Rod', 0, 0, 0, { length: 0.2 });
    rod.section = { shape: 'tube', d: 0.01, wall: 0.001 }; const out = {}; for (const [k, c] of Object.entries({ box, ball, can, rod })) { c.material = { type: 'aluminium' }; out[k] = materialMass(c); }
    box.material = { type: 'pla' }; cfg.comps.push(box); recomputeProps(); out.set = box.mass;                       // (a material alone: the mass that was set stays)
    box.mass = 0.1; materialAuto(box, true); recomputeProps(); out.first = [box.mass, box.material.fill];              // (as full as that makes it)
    box.size = [0.16, 0.05, 0.03]; recomputeProps(); out.longer = box.mass; box.material.fill = 1; recomputeProps(); out.full = box.mass; box.material.density = 620; recomputeProps(); out.half = box.mass;
    box.mass = 5; materialAuto(box, true); recomputeProps(); out.heavier = [box.mass, box.material.fill]; materialAuto(box, false); box.mass = 0.3; recomputeProps(); out.off = box.mass;
    const frame = () => +cfg.frame.mass.toFixed(6); cfg.frame.material = { type: 'pla' }; recomputeProps(); out.frameSet = frame(); materialAuto(cfg.frame, true); recomputeProps(); out.frameFirst = frame(); const d = frameDims(), hub = d[0] * d[1] * d[2] * 1240 * cfg.frame.material.fill, arms = armsMass(); out.frameIs = hub + arms;
    armsSet({ shape: 'bar', w: 0.015, h: 0.004, material: { type: 'aluminium' } }); recomputeProps(); out.arms = [armsMass(), 0.015 * 0.004 * 2700 * frameArms(cfg.comps).reduce((s, b) => s + beamLength(b), 0), frame() - hub]; return out;
  });
  near(mass.box, 0.08 * 0.05 * 0.03 * 2700, 1e-5, 'a box'); near(mass.ball, 4 / 3 * Math.PI * 0.03 ** 3 * 2700, 1e-5, 'a ball'); near(mass.can, Math.PI * 0.02 ** 2 * 0.1 * 2700, 1e-5, 'a cylinder'); near(mass.rod, Math.PI * (0.005 ** 2 - 0.004 ** 2) * 0.2 * 2700, 1e-5, 'a rod');
  assert.equal(mass.set, 0.2); assert.equal(mass.first[0], 0.1); near(mass.first[1], 0.1 / (0.08 * 0.05 * 0.03 * 1240), 1e-5, 'as full as its mass makes it'); near(mass.longer, 0.2, 1e-4, 'twice as long'); near(mass.full, 0.2976, 1e-4, 'solid'); near(mass.half, 0.1488, 1e-4, 'its own density');
  near(mass.heavier[0], 0.1488, 1e-4, 'heavier than solid: solid'); assert.equal(mass.heavier[1], undefined); assert.equal(mass.off, 0.3);
  assert.equal(mass.frameSet, 0.45); assert.equal(mass.frameFirst, 0.45); near(mass.frameIs, 0.45, 1e-4, 'its hub and its arms'); near(mass.arms[0], mass.arms[1], 1e-5, 'the arms'); near(mass.arms[2], mass.arms[1], 2e-3, 'the arms in the frame\'s mass');

  // ── how it holds on the ground: as what it is made of does, unless the part says it itself ──
  assert.deepEqual(run(() => { loadPreset('quadx'); const b = mkMass('Box', 0, 0, 0.1), out = [gripOf(b)]; b.material = { type: 'pla' }; out.push(gripOf(b)); b.material.grip = 0.45; out.push(gripOf(b)); b.grip = 0.9; out.push(gripOf(b)); const w = mkWheel('W', 0, 0, 0), g = wheelTypeOf(w).params.grip; w.material = { type: 'pla' }; out.push(gripOf(w) === g); return out; }), [0.6, by.pla.grip ?? 0.3, 0.45, 0.9, true]);

  // ── what a file brings is kept valid ──
  assert.deepEqual(run(() => [
    partMadeFix({ type: 'mass', material: { type: 'pla', fill: 0.4, auto: true, density: '9', evil: null } }), partMadeFix({ type: 'mass', material: 'pla' }), partMadeFix({ type: 'mass', material: { type: '../x' } }),
    partMadeFix({ type: 'link', section: { shape: 'tube', d: 0.01, wall: -1, w: 9 } }), partMadeFix({ type: 'link', section: 'round' }), partMadeFix({ type: 'sensor', pad: { material: { type: 'gel' }, side: 0.005, thick: 0.003, count: 7, extra: 1 } }), partMadeFix({ type: 'sensor', pad: { material: { type: 'gel' }, side: 5, thick: 0.003 } }), partMadeFix({ type: 'sensor', material: 3, section: 2, pad: 4 }),
    armsFix({ shape: 'bar', w: 0.01, h: 99, from: 0.05, material: { type: 'abs' }, x: 1 }), armsFix({}), armsFix(null)].map(v => JSON.parse(JSON.stringify(v ?? null)))), [
    { type: 'mass', material: { type: 'pla', auto: true, fill: 0.4 } }, { type: 'mass' }, { type: 'mass' }, { type: 'link', section: { shape: 'tube', d: 0.01 } }, { type: 'link' },
    { type: 'sensor', pad: { material: { type: 'gel' }, side: 0.005, thick: 0.003, count: 1 } }, { type: 'sensor' }, { type: 'sensor', material: 3, section: 2, pad: 4 }, { shape: 'bar', w: 0.01, from: 0.05, material: { type: 'abs' } }, null, null]);

  // ── a design carries its own materials, and one without any is as it was ──
  const carried = run(() => {
    loadPreset('quadx'); const plain = designSnap(); const mine = id => { const t = { ...JSON.parse(JSON.stringify(TYPES_SHIPPED.materials.pla)), id, label: id }; if (!typeLibrarySave('materials', t).ok) throw Error('not saved: ' + id); return { type: id }; };
    cfg.frame.material = { ...mine('mine-hub'), fill: 0.5 }; armsSet({ material: mine('mine-arms'), shape: 'bar', w: 0.012, h: 0.005 }); const box = mkMass('Box', 0, 0, 0.1); box.material = mine('mine-box'); const rod = mkLink('Rod', 0, 0, 0, { length: 0.1 }); rod.material = mine('mine-rod'); rod.section = { shape: 'bar', w: 0.01, h: 0.004 };
    const imu = cfg.comps.find(c => c.type === 'sensor' && chipType(sensorTypeOf(c))); imu.pad = { material: mine('mine-pad'), side: 0.006, thick: 0.004, count: 4 }; cfg.comps.push(box, rod); mine('mine-unused'); structural(); const file = JSON.parse(JSON.stringify(readDesignFile(designSnap()).design));
    for (const id of ['mine-hub', 'mine-arms', 'mine-box', 'mine-rod', 'mine-pad', 'mine-unused']) typeLibraryRemove('materials', id); TYPE_LAYERS.design.materials = {}; typesRebuild(); const gone = !materialType('mine-hub'); loadPreset('hex'); applyDesign(file); recomputeProps();
    const back = k => cfg.comps.find(c => c.name === k); return { plain: /material|"arms"|"pad"|section/.test(plain), carries: Object.keys(file.computers.types.materials).sort(), gone, frame: cfg.frame.material, arms: cfg.frame.arms, box: back('Box').material, rod: [back('Rod').material, back('Rod').section], pad: back(imu.name).pad, known: ['mine-hub', 'mine-pad'].map(id => typeSource('materials', id)) };
  });
  assert.deepEqual(JSON.parse(JSON.stringify(carried)), { plain: false, carries: ['mine-arms', 'mine-box', 'mine-hub', 'mine-pad', 'mine-rod'], gone: true, frame: { type: 'mine-hub', fill: 0.5 }, arms: { shape: 'bar', w: 0.012, h: 0.005, material: { type: 'mine-arms' } }, box: { type: 'mine-box' }, rod: [{ type: 'mine-rod' }, { shape: 'bar', w: 0.01, h: 0.004 }], pad: { material: { type: 'mine-pad' }, side: 0.006, thick: 0.004, count: 4 }, known: ['design', 'design'] });

  // ── a motor that shakes, and a chip that filters, in code of one's own ──
  const code = run(() => {
    loadPreset('quadx'); const B = TYPES_SHIPPED.motors.brushless, I = TYPES_SHIPPED.sensors.imu, m = o => typeErrors('motor', { ...B, id: 'mine', ...o }).join(' | '), s = o => typeErrors('sensor', { ...I, id: 'mine', ...o }).join(' | ');
    const out = { motors: Object.values(TYPES_SHIPPED.motors).flatMap(shakeErrors), sensors: Object.values(TYPES_SHIPPED.sensors).flatMap(chipErrors), said: [m({ vibration: B.vibration.replace('p.thrust', 'p.push') }), s({ filter: I.filter.replace('params.lowpass', 'params.low') }), m({ vibration: 'let x;' })] };
    const cog = { ...JSON.parse(JSON.stringify(B)), id: 'cogging', label: 'Cogging', vibration: 'function vibration(p, params) { return { lines: [{ turns: 7, across: 0.05, along: 0, twist: 0, at: 0 }], noise: { across: 0, along: 0, twist: 0, at: 0 } }; }' }; out.added = typesAddDesign({ motors: { cogging: cog } });
    actuators()[0].mtype = 'cogging'; structural(); envr.structure = true; S.rotors = actuators().map(c => ({ c, d: actDir(c), T: 2, R: propR(c), Om: 600, tauM: 0.03, ae: { T: 2, H: [0, 0, 0] }, tqReact: [0, 0, 0] })); S.q = [1, 0, 0, 0]; for (let i = 0; i < 8; i++) { S.steps++; structureStep(PDT); } out.turns = structureMarks().motors.map(m => m.turns); envr.structure = false; out.off = structureMarks(); return out;
  });
  assert.deepEqual([code.motors, code.sensors, code.added.errors], [[], [], []]); for (const [i, say] of [/vibration: .*push/, /filter: .*low/, /function vibration/].entries()) assert.match(code.said[i], say);
  assert.deepEqual([code.turns[0], code.turns[1], code.off], [[7], [1, 2, 4], null]);

  // ── the switch, and what is from before it ──
  const old = run(() => {
    const map = env => ({ format: MAP_FORMAT, version: 1, name: 'x', world: { map: { kind: 'open', seed: 1 }, seeds: Object.fromEntries(SEED_KEYS.map(k => [k, 1])), environment: env, objects: [] }, files: [] }), { structure, ...before } = DEFAULT_ENVIRONMENT, take = env => { try { return mapDecode(map(env)).world.environment.structure; } catch (e) { return e.message; } };
    envr.structure = true; const extras = SIM_EXTRAS.map(x => [x.id, x.key in DEFAULT_ENVIRONMENT, [x.on, x.off].includes(DEFAULT_ENVIRONMENT[x.key]), x.share > 0 && x.share < 1, !!x.note]); const on = extraOn('structure'); envr.structure = false; return { extras, on, off: extraOn('structure'), first: DEFAULT_ENVIRONMENT.structure, maps: [take(before), take({ ...before, structure: true }), take({ ...before, structure: 1 })] };
  });
  for (const x of old.extras) assert.deepEqual(x.slice(1), [true, true, true, true], x[0]); assert.deepEqual([old.on, old.off, old.first, old.maps[0], old.maps[1]], [true, false, false, false, true]); assert.match(old.maps[2], /environment: structure/);

  // ── the assistant ──
  const tool = run(() => {
    loadPreset('quadx'); const T = AGENT_TOOLS.set_material, use = a => { try { return JSON.parse(JSON.stringify(T.run(a))); } catch (e) { return e.message; } };
    return [use({ id: 'frame' }), use({ id: 'frame', material: 'wood', auto: true }), use({ id: 'arms', material: 'pla', section: { shape: 'bar', w: 0.018, h: 0.008 } }), use({ id: 'arms', section: { h: 0.012 } }), use({ id: 'IMU', pads: { material: 'gel' } }), use({ id: 'IMU', pads: { thick: 0.006 } }), use({ id: 'IMU', pads: null }), use({ id: 'frame', material: '' }), use({ id: 'frame', material: 'cheese' }), use({ id: 'IMU', material: 'pla' }), use({ id: 'M1', pads: {} }), use({ id: 'frame', section: { d: 0.01 } })];
  });
  assert.deepEqual([tool[0].material, tool[0].mass], [null, 0.45]); assert.equal(tool[1].material.type, 'wood'); assert(tool[1].mass < 0.45 && tool[1].mass > 0.2); assert.deepEqual(tool[2].section, { shape: 'bar', w: 0.018, h: 0.008 }); assert(tool[3].swings_hz[0] > 1.4 * tool[2].swings_hz[0], 'Higher arms do not swing faster');
  assert(tool[5].bobs_hz < 0.8 * tool[4].bobs_hz, 'Thicker pads do not bob slower'); assert.equal(tool[6].pads, null); assert.equal(tool[7].material, null); for (const [i, say] of [[8, /no such material: one of .*petg/], [9, /a sensor has pads/], [10, /only a sensor that feels motion/], [11, /only a rod or the arms/]]) assert.match(tool[i], say);

  console.log(`Materials: ${shipped.length} of LiftLab's, each figure with its source; masses that follow and masses that stay; designs that carry their own.`); process.exit(0);
})().catch(e => { console.error(e); process.exit(1); });
