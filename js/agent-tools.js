'use strict';
// The agent's tools (agent.js): each a JSON-schema description for the model and a function over the simulator's own
// code, the same calls the buttons and fields make. Airframe and computer changes go into the undo history; a formula
// change can be undone from its line in the chat. Nothing here reaches outside the simulator.

const PART_TYPES = ['motor', 'tilt', 'joint', 'link', 'mass', 'hang', 'wing', 'latch', 'drive', 'wheel', 'caster', 'imu', 'mag', 'baro', 'fix', 'flow', 'tof'];
const ENV_RANGE = { wind: [0, 15], windDir: [-180, 180], turb: [0, 1], spread: [0, 3], texture: [0, 1], grip: [0, 1.5], light: [0, 1], ambient: [-10, 45] };
const num = (x, d) => (typeof x === 'number' && isFinite(x) ? x : d);
const obj = (props, req = []) => ({ type: 'object', properties: props, required: req, additionalProperties: false });
const kindOf = c => c.type === 'sensor' ? c.kind : c.type === 'mass' && isWing(c) ? 'wing' : c.type;
const partBrief = c => ({ id: c.id, type: kindOf(c), name: c.name, on: parentOf(c) ? parentOf(c).id : 'frame', pos: c.pos.map(v => Math.round(v * 1000) / 1000), mass: c.mass,
  ...(c.type === 'motor' ? { max_thrust_N: c.tmax, spin: c.spin > 0 ? 'CCW' : 'CW', pusher: !!c.push, tilt: c.tilt || 0, az: c.az || 0, prop_m: propR(c) * 2 } : {}),
  ...(c.type === 'joint' ? { mode: c.mode, motor: c.mtype, ...(motorTurns(c) === 'range' ? { range: jointSpan(c) } : { turns: 'on and on' }), hinge_az: c.hingeAz, hinge_el: c.hingeEl } : {}),
  ...(c.type === 'mass' ? { shape: c.shape, size: c.size, aero: c.aero, battery: c.battery || undefined, camera: cameraSpec(c) || undefined } : {}), ...(c.type === 'wheel' ? { wheel: wheelTypeId(c), radius: wheelSetting(c, 'radius'), turned_by: wheelDrive(c)?.id ?? 'nothing: it turns freely' } : {}), ...(c.type === 'sensor' ? { kind: c.kind } : {}) });
// A part's motor, as set_motor gives it: what it is, and what it can be set to
function agentMotor(c) {
  const T = motorTypeOf(c), joint = c.type === 'joint', x = motorCommand(c, T), L = Array.isArray(T.command) ? T.command : [T.command], chip = motorChip(c, T), F = (T.fields || []).filter(f => !(chip && chip.only && (f.check ? f.id : f.path[0]) in chip.only)), at = v => +(+v).toPrecision(5);
  return { id: c.id, name: c.name, type: motorTypeId(c), label: T.label, ...(T.presets ? { model: motorPresetOf(c, T) } : {}), mass: c.mass, gets: { unit: x.unit, lo: at(x.lo), hi: at(x.hi), zero: at(x.zero) }, ...(joint ? { turns: motorTurns(c, T) === 'free' ? 'on and on' : `±${jointSpan(c, T)}°`, stop: motorStop(c, T) } : {}),
    settings: Object.fromEntries(F.map(f => { const k = f.check ? f.id : f.path[0], v = motorSetting(c, k, T); return [k, { is: f.check ? !!v : at(v), what: f.check || f.label + (f.u ? ` [${f.u}]` : ''), ...(f.choices ? { choices: Object.fromEntries(f.choices) } : f.check ? {} : { from: f.hmin ?? f.min, to: f.hmax ?? f.max }) }]; })),
    can_be: { types: Object.fromEntries(motorChoices(c)), ...(T.presets ? { models: Object.fromEntries(Object.entries(T.presets.choices).map(([k, p]) => [k, p.label])) } : {}), ...(L.length > 1 ? { commands: L.map(q => q.label) } : {}), ...(joint ? { stops: motorStops(c, T) } : {}) } };
}
function partOf(id) { const c = cfg.comps.find(x => x.id === +id || x.name === id); if (!c) throw new Error(`no part ${JSON.stringify(id)} (get_airframe lists them)`); return c; }

// Run the simulation for a while, at its speed (or as fast as it goes), stopping early on a crash, a condition, or Stop.
async function agentRun(seconds, o = {}) {
  const t0 = S.t, until = S.t + clamp(num(seconds, 2), 0.05, 120);
  let test = null;
  if (o.until) { test = triggerTest({ id: 'until:' + o.until, kind: 'expr', expr: o.until }); if (!test) throw new Error('until: ' + triggerFn.get('until:' + o.until).err); }
  const win = { altMin: Infinity, altMax: -Infinity, errMax: 0, tiltMax: 0 }, note = s => {
    win.altMin = Math.min(win.altMin, s.alt); win.altMax = Math.max(win.altMax, s.alt); win.errMax = Math.max(win.errMax, s.err || 0); win.tiltMax = Math.max(win.tiltMax, s.tilt); };
  let why = 'time', last = performance.now();
  const sig = agent.abort && agent.abort.signal;
  while (S.t < until - 1e-9) {
    if (sig && sig.aborted) { why = 'stopped by the person'; break; }
    if (S.crashed) { why = 'crashed: ' + S.crashed; break; }
    if (editMode) setEditMode(false);
    const s = agentSample(); note(s);
    if (test) { let hit = false; try { hit = !!test(s); } catch (e) {} if (hit) { why = 'until: ' + o.until; break; } }
    if (o.fast || document.hidden) {   // (a hidden page draws no frames: it's stepped here)
      if (running) { running = false; renderRun(); }
      const now = performance.now(), dt = o.fast ? 0.25 : Math.min(0.25, (now - last) / 1000 * speed); last = now;
      const n = Math.max(1, Math.round(Math.min(dt, until - S.t) / PDT));
      for (let i = 0; i < n && !S.crashed; i++) { if (typeof fleet !== 'undefined' && fleet.ready) fleetStep(1); else { if (i % 20 === 0) pilotStep(20 * PDT); physStep(); } }
    } else if (!running) { running = true; renderRun(); }
    await new Promise(r => setTimeout(r, o.fast ? 0 : 40));
  }
  if (S.t >= until - 1e-9 && running && agent.cfg.pauseThinking) { running = false; renderRun(); }
  const s = agentSample(); note(s);
  return { ran_s: r2(S.t - t0), ended: why, now: s,
    over_that_time: { alt_min: r2(win.altMin), alt_max: r2(win.altMax), max_distance_to_target: robotFlies() ? r2(win.errMax) : undefined, max_tilt_deg: r1(win.tiltMax) },
    events: agentEvents(6).filter(e => parseFloat(e) >= t0 - 1e-6) };
}

// Ask the person in the chat before doing something (a formula change, when Settings say so).
function agentConfirm(item, text) {
  return new Promise(resolve => {
    item.confirm = { text, resolve: ok => { item.confirm = null; item.answered = ok ? 'applied' : 'declined'; agentRenderFeed(); resolve(ok); } };
    agentRenderFeed();
    const sig = agent.abort && agent.abort.signal; if (sig) sig.addEventListener('abort', () => item.confirm && item.confirm.resolve(false), { once: true });
  });
}

const AGENT_TOOLS = {
  get_state: { desc: 'The simulation now: time, flight phase, position, velocity, attitude, target, battery, wind, the airframe check, edited or stopped formulas, latches, recent events.',
    params: obj({}), run: () => agentState() },
  get_history: { desc: 'Recorded telemetry of the last seconds (up to 120 s), sampled every `every` seconds. Fields: t x y alt vx vy climb speed roll pitch yaw tilt tx ty tz heading err (distance to target; these five for one that flies) batt volts crashed phase flying moving aero.',
    params: obj({ seconds: { type: 'number' }, every: { type: 'number' }, fields: { type: 'array', items: { type: 'string' } } }),
    run: a => {
      const from = S.t - clamp(num(a.seconds, 10), 0.1, 120), every = Math.max(0.1, num(a.every, 0.5)), f = a.fields && a.fields.length ? ['t', ...a.fields.filter(k => k !== 't')] : null;
      const out = []; let next = -Infinity;
      for (const s of agent.rec) if (s.t >= from && s.t <= S.t + 1e-6 && s.t >= next - 1e-6) { next = s.t + every; out.push(f ? f.map(k => s[k]) : s); }
      return f ? { columns: f, rows: out } : { samples: out };
    } },

  get_airframe: { desc: 'The airframe: frame mass and shape, battery, and every part (id, type, name, what it is on, position in body axes [m], mass [kg]). Layouts that can be loaded too.',
    params: obj({}),
    run: () => ({ frame_mass: cfg.frame.mass, frame_shape: frameShapeOf(), battery: battCfg(), parts: cfg.comps.map(partBrief),
      layouts: Object.fromEntries(Object.entries(PRESETS).map(([k, p]) => [k, p.label])) }) },
  get_part: { desc: 'Every field of one part (by id or name). A joint\'s motor, with all it can be set to: set_motor.', params: obj({ id: { type: ['integer', 'string'] } }, ['id']), run: a => { const c = partOf(a.id), K = TYPED[c.type], T = K && K.of(c); return K ? { ...T.params, [K.key]: T.id, ...(T.presets ? { model: typePresetOf(T, k => K.get(c, k, T)) } : {}), ...c } : c; } },
  set_part: { desc: 'Change fields of a part (any field get_part shows except id, type, parent; same kind of value). `pos` is [x,y,z] in body axes. Moving or turning a joint or rod carries what is on it. A motor\'s settings: set_motor. A latch\'s kind: ltype (hook, magnet, or one of the user\'s own), a wheel\'s: wtype (tyre, caster, ball, omni, mecanum, or one of the user\'s own), its model if its kind has some, and its kind\'s settings; hingeAz and hingeEl [°] point a free wheel\'s axle (90, 0: it rolls ahead). A rigid mass can carry a camera: camera {fov (horizontal °, 20–170), w, h (px), fps, tilt (° up, −90 straight down), pan (° left)}, looking along the part\'s +X; the view shows its picture (Settings → Onboard camera). Missing camera fields take their defaults; camera null removes it.',
    params: obj({ id: { type: ['integer', 'string'] }, fields: { type: 'object' } }, ['id', 'fields']),
    run: a => {
      const c = partOf(a.id), F = a.fields || {}, bad = [];
      for (const [k, v] of Object.entries(F)) {
        if (['id', 'type', 'parent'].includes(k)) { bad.push(`${k}: can't be set (attach_part moves a part)`); continue; }
        if (k === 'camera') {   // (a camera on a rigid mass: added, changed or removed)
          if (c.type !== 'mass') { bad.push('camera: only a rigid mass carries one'); continue; }
          if (v === null || v === false) { delete c.camera; continue; }
          if (!v || typeof v !== 'object' || Array.isArray(v) || Object.entries(v).some(([f, x]) => !(f in CAMERA_DEFAULTS) || (f === 'lens' ? !CAMERA_LENSES[x] : typeof x !== 'number' || !isFinite(x)))) { bad.push('camera: an object of numbers: fov, w, h, fps, tilt, pan (or null to remove)'); continue; }
          c.camera = { ...CAMERA_DEFAULTS, ...(c.camera || {}), ...v }; c.camera = cameraSpec(c); continue;
        }
        const K = TYPED[c.type], T = K && K.of(c);   // (a latch or a wheel: its kind, its model, its kind's settings)
        if (K && k === K.key) { if (TYPES[K.table][v]) K.swap(c, v); else bad.push(`${k}: one of ` + Object.keys(TYPES[K.table]).join(', ')); continue; }
        if (K && k === 'model') { const L = Object.keys((T.presets || {}).choices || {}); if (L.includes(v)) motorPreset(c, v, T); else bad.push('model: ' + (L.length ? 'one of ' + L.join(', ') : 'none for this kind')); continue; }
        const own = K ? T.params[k] : undefined; if (!(k in c) && own === undefined) { bad.push(`${k}: no such field`); continue; }
        const o = c[k] ?? own ?? 0, f = K && (T.fields || []).find(f => typeParam(f) === k), lo = f && (f.hmin ?? f.min), hi = f && (f.hmax ?? f.max);
        if (typeof v === 'number' && (v < lo || v > hi)) { bad.push(`${k}: ${lo} to ${hi}`); continue; }
        if (Array.isArray(o) ? !(Array.isArray(v) && v.length === o.length && v.every(x => typeof x === typeof o[0] && (typeof x !== 'number' || isFinite(x)))) : typeof v !== typeof o || (typeof v === 'number' && !isFinite(v))) { bad.push(`${k}: expected ${Array.isArray(o) ? 'an array of ' + o.length : typeof o}`); continue; }
        c[k] = Array.isArray(v) ? v.slice() : v; if (k === 'mass' && c.material?.auto) materialAuto(c, false);   // (set: it no longer follows its material)
      }
      if (isHolder(c)) carryAlong(c); if (c.type === 'hang') reseatPend(c);
      undoKey = null; structural();
      return { part: partOf(c.id), ...(bad.length ? { not_set: bad } : {}) };
    } },
  set_motor: { desc: 'The motor of a joint (or of a propeller): its type, model, what it is told, its settings, and what it does when its program stops. With only `id`: what it is now and what there is to choose. A new type starts as it comes, its pins picked again.',
    params: obj({ id: { type: ['integer', 'string'] }, type: { type: 'string' }, model: { type: 'string' }, command: { type: 'integer' }, settings: { type: 'object', additionalProperties: { type: ['number', 'boolean'] } }, stop: { type: 'string', enum: Object.keys(MOTOR_STOPS) } }, ['id']),
    run: a => {
      const c = partOf(a.id), bad = [], joint = c.type === 'joint', nope = (k, v, list) => bad.push(`${k}: ${JSON.stringify(v)} isn't one of ${list.join(', ')}`); if (!joint && c.type !== 'motor') throw new Error(`${c.name} has no motor: a motor or a joint does`);
      const types = motorChoices(c).map(([id]) => id);
      if (a.type != null) { if (types.includes(a.type)) motorSwap(c, a.type); else nope('type', a.type, types); }
      const T = motorTypeOf(c), models = Object.keys(T.presets?.choices || {}), chip = motorChip(c, T), fixed = (chip && chip.only) || {}, fields = new Map((T.fields || []).map(f => [f.check ? f.id : f.path[0], f]));
      if (a.model != null) { if (models.includes(a.model)) motorPreset(c, a.model, T); else nope('model', a.model, models.length ? models : ['none: this type has no models']); }
      if (a.command != null) { if (joint && Array.isArray(T.command) && T.command[a.command]) Object.assign(c, { by: a.command, manual: 0 }); else bad.push('command: this motor takes ' + (Array.isArray(T.command) ? '0 to ' + (T.command.length - 1) : 'one only')); }
      for (const [k, v] of Object.entries(a.settings || {})) {
        const f = fields.get(k), lo = f && (f.hmin ?? f.min), hi = f && (f.hmax ?? f.max);
        if (!f) nope('settings.' + k, v, [...fields.keys()]);
        else if (k in fixed) bad.push(`settings.${k}: its driver chip (${chip.label}) decides it`);
        else if (f.choices ? !f.choices.some(([x]) => +x === +v) : !f.check && !(Number.isFinite(+v) && (lo == null || +v >= lo) && (hi == null || +v <= hi))) bad.push(`settings.${k}: ` + (f.choices ? f.choices.map(([x, t]) => `${x} (${t})`).join(', ') : `${lo} to ${hi}`));
        else motorSet(c, k, +v);
      }
      if (a.stop != null) { const S1 = joint ? motorStops(c, T) : []; if (S1.includes(a.stop)) c.stop = a.stop; else nope('stop', a.stop, S1.length ? S1 : ['none: a propeller\'s stops']); }
      undoKey = null; if (Object.keys(a).length > 1) { doReset(); structural(); renderComputers(true); }
      return { ...agentMotor(c), ...(bad.length ? { not_set: bad } : {}) };
    } },
  set_material: { desc: 'What something is made of, how it is shaped across, how it is held. id: a part, "frame", or "arms" (the frame\'s). material: ' + Object.keys(TYPES_SHIPPED.materials).join(', ') + ', one of the user\'s own, or "" for none; fill: how much of its shape is material, 0.01…1; auto: its mass follows from it (the frame, a rod, a solid part); figures: its own in place of the material\'s, { density, stiffness, … }; section: a rod\'s or the arms\': { shape: "tube", d, wall } or { shape: "bar", w, h } [m]; pads: soft ones under a sensor that feels motion, { material, side, thick [m], count: 1 or 4 }, or null: screwed down. With only `id`: what it is now, and how fast it swings [Hz].',
    params: obj({ id: { type: ['integer', 'string'] }, material: { type: 'string' }, fill: { type: 'number' }, auto: { type: 'boolean' }, figures: { type: 'object', additionalProperties: { type: 'number' } },
      section: obj({ shape: { type: 'string', enum: ['tube', 'bar'] }, d: { type: 'number' }, wall: { type: 'number' }, w: { type: 'number' }, h: { type: 'number' } }), pads: { type: ['object', 'null'] } }, ['id']),
    run: a => {
      const arms = a.id === 'arms', c = arms || a.id === 'frame' ? cfg.frame : partOf(a.id), solid = c === cfg.frame || ['link', 'mass'].includes(c.type), beam = arms || c.type === 'link';
      const kind = id => { if (!materialType(id)) throw new Error('no such material: one of ' + Object.keys(TYPES.materials).join(', ')); return id; };
      if (!solid && ['material', 'fill', 'auto', 'figures'].some(k => a[k] != null)) throw new Error('only the frame, its arms, a rod or a solid part has a material; a sensor has pads');
      if (a.section && !beam) throw new Error('only a rod or the arms have a section'); if (a.pads && !(c !== cfg.frame && chipType(sensorTypeOf(c)))) throw new Error('only a sensor that feels motion sits on pads');
      if (solid) {
        let m = arms ? cfg.frame.arms?.material : c.material; const was = m;
        if (a.material != null) m = a.material ? { type: kind(a.material), ...(m?.fill ? { fill: m.fill } : {}), ...(m?.auto ? { auto: true } : {}) } : undefined;
        if (!m && (a.fill != null || a.auto || a.figures)) { if (!arms) throw new Error('it has no material yet: give one'); m = { ...armsSpec().material }; }
        if (m) { m = { ...m }; if (a.fill != null) m.fill = clamp(num(a.fill, 1), 0.01, 1); for (const [k, v] of Object.entries(a.figures || {})) { if (!materialSetNames(materialType(m.type)).includes(k)) throw new Error(k + ': it has ' + materialSetNames(materialType(m.type)).join(', ')); m[k] = num(v, m[k]); } }
        if (JSON.stringify(m) !== JSON.stringify(was)) { if (arms) armsSet({ material: m || null }); else if (m) c.material = m; else delete c.material; }
        if (a.auto != null && !arms && c.material) { const f = c.material.fill; materialAuto(c, a.auto); if (a.fill != null) c.material.fill = f; }
      }
      if (a.section) { const s = sectionFix(a.section); if (!s) throw new Error('section: sizes in metres'); if (arms) armsSet({ shape: armsSpec().shape, ...s }); else rodSet(c, s); }
      if (a.pads !== undefined && c.type === 'sensor') { const p = a.pads; if (!p) delete c.pad; else { const x = { ...PAD_FIRST, ...c.pad, ...p, material: { ...(p.material ? {} : c.pad?.material), type: kind(p.material || c.pad?.material.type || 'gel') } }; if (!padOk(x)) throw new Error('pads: side and thick in metres'); c.pad = x; partMadeFix(c); } }
      if (Object.keys(a).length > 1) { undoKey = null; structural(); frameMassField.refresh(); renderFrameShape(); }
      const m = arms ? armsSpec().material : c.material, r2 = v => v.map(x => Math.round(x)), sw = arms ? armsSwing() : c.type === 'link' ? rodSwing(c) : null, P = c.type === 'sensor' ? padOf(c) : null;
      return { id: a.id, ...(solid ? { material: m || null } : {}), ...(arms ? {} : { mass: c.mass }), ...(beam ? { section: sectionPlain(arms ? armsSpec() : rodSection(c)) } : {}), ...(sw ? { swings_hz: r2(sw) } : {}), ...(c.type === 'sensor' ? { pads: c.pad || null } : {}), ...(P ? { bobs_hz: Math.round(P.hz) } : {}) };
    } },
  add_part: { desc: 'Add a part: on the frame (default), on a joint/rod/latch (`on`: its id), or, for joint, link or latch, `between` a part (its id) and what it hangs on, which keeps that part in place. Then `fields` as set_part. Types: motor, tilt (a motor on a joint), joint (it turns what it carries: a servo, or any motor set_motor gives it), link (rod), mass, hang (mass on a cable), wing, latch, drive (a wheel on a gear motor; on a joint that turns on and on, the wheel alone), wheel (it turns freely), caster, imu, mag, baro, fix (position fix), flow.',
    params: obj({ type: { type: 'string', enum: PART_TYPES }, on: { type: ['integer', 'string'] }, between: { type: ['integer', 'string'] }, fields: { type: 'object' } }, ['type']),
    run: a => {
      let place = null;
      if (a.on != null && a.on !== 'frame') { const h = partOf(a.on); if (!isHolder(h)) throw new Error(`${h.name} can't carry parts: only a joint, rod or latch`); place = { on: h }; }
      if (a.between != null) { if (!INSERTABLE.has(a.type)) throw new Error('only a joint, link or latch goes between'); place = { above: partOf(a.between) }; }
      const c = addComp(a.type, place);
      return a.fields ? AGENT_TOOLS.set_part.run({ id: c.id, fields: a.fields }) : { part: c };
    } },
  remove_part: { desc: 'Remove a part. What was on it moves to what it was on.', params: obj({ id: { type: ['integer', 'string'] } }, ['id']),
    run: a => { const c = partOf(a.id); for (const x of cfg.comps) if (x.parent === c.id) x.parent = c.parent ?? null; cfg.comps = cfg.comps.filter(x => x !== c); openSet.delete(c.id); structural(); return { removed: c.name }; } },
  attach_part: { desc: 'Attach a part to a joint, rod or latch (`to`: its id), or to the frame (`to`: "frame").', params: obj({ id: { type: ['integer', 'string'] }, to: { type: ['integer', 'string'] } }, ['id', 'to']),
    run: a => {
      const c = partOf(a.id), h = a.to === 'frame' || a.to == null ? null : partOf(a.to);
      if (h && !canAttach(c, h)) throw new Error(`${c.name} can't go on ${h.name}`);
      attachTo(c, h); if (c.type === 'hang') reseatPend(c); structural();
      return { part: partBrief(c) };
    } },
  set_frame: { desc: 'The frame and the drone as a whole: frame_mass [kg], battery fields (type: a battery type\'s id, lipo unless you change it; cells, capacity [Ah], rInt [ohm], startSoc 0…1…).',
    params: obj({ frame_mass: { type: 'number' }, battery: { type: 'object' } }),
    run: a => {
      if (a.frame_mass != null) { cfg.frame.mass = clamp(num(a.frame_mass, cfg.frame.mass), 0.002, 50); if (cfg.frame.material?.auto) materialAuto(cfg.frame, false); frameMassField.refresh(); renderFrameShape(); }
      if (a.battery) {
        const { type, ...set } = a.battery, kinds = Object.values(TYPES.power).filter(t => t.kind === 'battery').map(t => t.id), pack = asSource(mainPack(computers(), cfg.comps));
        if (type != null && !kinds.includes(type)) throw new Error('battery.type: one of ' + kinds.join(', '));
        if (type != null && type !== battType().id) { if (pack) swapSource(pack, type); else cfg.battery = defaultBattery(type); }
        const b = battCfg(), P = battType().params; for (const [k, v] of Object.entries(set)) if (k in b || k in P) { if (typeof v === typeof (b[k] ?? P[k] ?? 0)) b[k] = v; }
        battEdited(); renderBattery();
      }
      undoKey = null; recomputeProps(); refreshEnvelope(); renderMass(); structural();
      return { frame_mass: cfg.frame.mass, battery: battCfg() };
    } },
  load_layout: { desc: 'Replace the airframe with a layout (get_airframe lists them). The person can undo it.', params: obj({ layout: { type: 'string', enum: Object.keys(PRESETS) } }, ['layout']),
    run: a => { if (!PRESETS[a.layout]) throw new Error('no such layout'); loadPreset(a.layout); camMeet(); return { loaded: PRESETS[a.layout].label, parts: cfg.comps.map(partBrief) }; } },

  get_computers: { desc: 'The architecture: each computer on the drone and the ground one, its kind and the tasks (jobs) it does; what each task needs, which goes with which, what is wrong or simulated only, and what the drone does when the ground isn\'t heard.',
    params: obj({}),
    run: () => ({ boards: computers().boards.map(b => ({ id:b.id,name: b.name, kind: b.kind, tasks: b.tasks, ...(b.tasks.includes('core')?{flight_loop_hz:boardTaskHz(b,'core')}:{}) })), ground:computers().ground,
      tasks: Object.fromEntries(Object.entries(TASKS).map(([k, T]) => [k, `${T.label}${T.hz ? `, ${T.hz} Hz` : ''}, must react within ${jobTime(T.react)}${T.mcuOnly ? ', microcontroller only' : ', Linux only'}${T.needs === 'depth' ? ' and fast enough for the depth of a picture (the ground, or a strong board)' : ''}${T.ground ? ', may be on the ground' : ''}: ${T.what}${JOBS.filter(j => j.with === k).map(j => ` With it goes: ${j.label}.`).join('')}`])),
      own_jobs: jobsOwn().map(j => `${j.id}: ${j.label}, on ${spotName(jobAt(j.id))}`), setup: setupNow()?.label || 'their own', problems: [...Object.keys(TASKS), ...jobsOwn().map(j => j.id)].map(k => [k, jobState(k)]).filter(([, s]) => s.says).map(([k, s]) => `${k}: ${s.says}`), ground_not_heard: quietSays(),
      board_kinds: Object.fromEntries(Object.entries(BOARD_KINDS).filter(([, k]) => !k.groundOnly).map(([k, B]) => [k, `${B.label}: ${B.note}`])),
      ground_board_kinds:Object.fromEntries(Object.entries(BOARD_KINDS).map(([k,B])=>[k,B.label])) }) },
  set_computers: { desc: 'Replace the drone board list (1–4). Include each existing board id from get_computers to preserve wiring, even when renaming/reordering. Omit id for a new board; an exact unique existing name also preserves its id. Removed boards leave explicit connections disconnected. Assign core exactly once to a microcontroller; the other tasks at most once, on a board or in ground.tasks (nav, map and place may be on the ground; what is left out goes where it fits). Optional ground changes the ground computer: its kind, name and tasks. Restarts flight.',
    params: obj({ boards: { type: 'array', items: obj({ id:{type:'integer'},name: { type: 'string' }, kind: { type: 'string' }, tasks: { type: 'array', items: { type: 'string' } } }, ['kind', 'tasks']) },ground:obj({kind:{type:'string'},name:{type:'string'},tasks:{type:'array',items:{type:'string'}}}) }, ['boards']),
    run: a => agentSetComputers(a) },

  simulation: { desc: 'Control the simulation: reset (start the flight again), pause, run, speed (0.25, 0.5, 1).',
    params: obj({ action: { type: 'string', enum: ['reset', 'pause', 'run', 'speed'] }, speed: { type: 'number', enum: [0.25, 0.5, 1] } }, ['action']),
    run: a => {
      if (editMode) setEditMode(false);
      switch (a.action) {
        case 'reset': doReset(); break;
        case 'pause': running = false; renderRun(); agent.wasRunning = false; break;
        case 'run': running = true; renderRun(); agent.wasRunning = true; break;
        case 'speed': setSpeed([0.25, 0.5, 1].includes(a.speed) ? a.speed : 1); break;
      }
      return { done: a.action, time: r2(S.t), simulation: running ? 'running' : 'paused', speed };
    } },
  wait: { desc: 'Run the simulation for some seconds (up to 120) and report: the state at the end, the range of height, distance to target and tilt over that time, and events. `until`: stop early when this expression is true (fields as get_history, e.g. "err < 0.1"). `fast`: as fast as the computer goes instead of real time. Stops on a crash.',
    params: obj({ seconds: { type: 'number' }, until: { type: 'string' }, fast: { type: 'boolean' } }, ['seconds']),
    run: a => agentRun(a.seconds, a) },
  fly: { desc: 'Fly the simulated drone with its program: takeoff (Run, Arm and Take off, then it holds its position), land, goto (a target x, y, z [m] from the origin, and heading [deg], each optional: unchanged when left out; it must hold its position already; it goes round what is in the way, and as near as it fits), hold (where it is), home (over where it started), or level (how far the keys move the sticks, and how fast goto flies: gentle, normal, sport). takeoff, land, goto and home take time: run, then read flying_to in the answer or get_state. For a robot that drives, takeoff is Run and Arm, land takes Arm off; stick and program_run move it.',
    params: obj({ action: { type: 'string', enum: ['takeoff', 'land', 'goto', 'hold', 'home', 'level'] }, x: { type: 'number' }, y: { type: 'number' }, z: { type: 'number' }, heading: { type: 'number' }, level: { type: 'string', enum: ['gentle', 'normal', 'sport'] } }, ['action']),
    run: a => {
      if (a.action === 'level') { setPilotLevel(a.level || 'normal'); return { level: pilot.level }; }
      let why = '';
      if (a.action === 'takeoff') why = simLaunch() ? '' : 'this design has no program with Arm and Take off';
      else if (a.action === 'land') { const k = rtPilotKnob('fly') || (robotFlies() ? null : rtPilotKnob('arm')); if (!k) why = 'this program has no Take off switch'; else { endFlyTo('Landing.'); k.R.knobs[k.k.name] = k.k.min ?? 0; } }
      else if (a.action === 'hold') pilotHold();
      else if (a.action === 'home') why = rtPilotKnob('home') ? (pilotHome(), '') : flyHome();
      else {
        setpoint.x = num(a.x, setpoint.x); setpoint.y = num(a.y, setpoint.y);
        setpoint.z = Math.max(0.15, num(a.z, setpoint.z));
        if (a.heading != null) setpoint.yaw = ((num(a.heading, 0) + 180) % 360 + 360) % 360 - 180;
        fleet.active.goal = null; why = flyTo(setpoint.x, setpoint.y, setpoint.z, a.heading != null ? setpoint.yaw * D2R : null); syncSp();
      }
      if (why) throw new Error(why);
      const d = fleet.active;
      return { flying_to: d.routeRun?.what || null, message: d.routeMessage || '', target: { x: r2(setpoint.x), y: r2(setpoint.y), z: r2(setpoint.z), heading: Math.round(setpoint.yaw) }, phase: agentPhase() };
    } },
  latch: { desc: 'Work a latch in the simulator (index from get_state): open (drop what it holds) or close (grab what is within its reach).',
    params: obj({ latch: { type: 'integer' }, action: { type: 'string', enum: ['open', 'close'] } }, ['latch', 'action']),
    run: a => {
      const l = latches()[a.latch]; if (!l) throw new Error('no such latch');
      const why = latchSet(a.latch, a.action === 'open' ? 0 : 1); if (why) throw new Error(why);
      return { done: a.action, latch: l.name };
    } },
  environment: { desc: 'The map and its environment: wind [m/s], windDir (where it blows toward, deg), turb (turbulence 0…1), spread (motor and prop differences, × typical), texture (ground, for optical flow 0…1), grip (of the ground, for wheels and whatever stands on it: 1 a dry floor, 0.1 ice), light 0…1, ambient [°C]; terrain: open, parkour or city (changing it restarts the flight). extras: extra physics, each on or off: ' + SIM_EXTRAS.map(x => `${x.id} (${x.label.toLowerCase()})`).join(', ') + '.',
    params: obj({ wind: { type: 'number' }, windDir: { type: 'number' }, turb: { type: 'number' }, spread: { type: 'number' }, texture: { type: 'number' }, grip: { type: 'number' }, light: { type: 'number' }, ambient: { type: 'number' }, terrain: { type: 'string', enum: ['open', 'parkour', 'city'] }, extras: obj(Object.fromEntries(SIM_EXTRAS.map(x => [x.id, { type: 'boolean' }]))) }),
    run: a => {
      for (const [k, [lo, hi]] of Object.entries(ENV_RANGE)) if (a[k] != null) envr[k] = clamp(num(a[k], envr[k]), lo, hi);
      for (const x of SIM_EXTRAS) if (typeof a.extras?.[x.id] === 'boolean') userAction('set', ['env', x.key, a.extras[x.id] ? x.on : x.off]);
      if (a.terrain && a.terrain !== terrain.kind) applyTerrain(a.terrain, terrain.seed);
      syncSp();
      return { ...Object.fromEntries(Object.keys(ENV_RANGE).map(k => [k, envr[k]])), terrain: terrain.kind, extras: Object.fromEntries(SIM_EXTRAS.map(x => [x.id, extraOn(x.id)])) };
    } },
  break_part: { desc: 'Make a part fail while it runs, to test the robot: a motor (mode: stop, loss, prop), a joint (jam, limp), the battery (id "battery"; mode: cell, cut), or the link to the ground (id "link"). Until the next reset or repair_all.',
    params: obj({ id: { type: ['integer', 'string'] }, mode: { type: 'string' } }, ['id']),
    run: a => {
      if (a.id === 'battery') { breakBattery(a.mode === 'cut' ? 'cut' : 'cell', 'broken by the AI agent'); return { broke: 'battery' }; }
      if (a.id === 'link') { breakLink('cut by the AI agent'); return { broke: 'link' }; }
      const c = partOf(a.id); if (c.type !== 'motor' && c.type !== 'joint') throw new Error('only a motor, a joint or the battery');
      breakDevice(c, a.mode || c.failMode, 'broken by the AI agent'); return { broke: c.name, mode: a.mode || c.failMode };
    } },
  repair_all: { desc: 'Repair every broken part (as the Health panel\'s Repair all).', params: obj({}), run: () => { repairAll(); renderHealth(true); refreshEnvelope(); return { repaired: true }; } },
};
