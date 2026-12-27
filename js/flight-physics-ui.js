'use strict';
// Optional physical profiles and compact live diagnostics; refreshed at the UI rate.
const flightBatteryFieldRefs = [];
function flightPhysicsEdited(c) {
  undoKey = `physics:${c?.id ?? 'battery'}`;
  recomputeProps(); cPts = contactPoints(); rebuildDrone(); refreshEnvelope(); renderMass(); save();
  if (c) refreshCard(c); buildActRows();
}
function flightRerenderParts() {
  const open = [...document.querySelectorAll('#compList details[open][id], #moreDlgBody details[open][id]')].map(node => node.id);
  keepFocus(() => { renderComps1(); for (const id of open) { const node = document.getElementById(id); if (node) node.open = true; } });
}
function flightNumber(owner, key, label, min, max, step, unit, fallback, changed, prefix = 'physics') {
  const field = numField(`${prefix}-${key}`, {label, min, max, hard: true, step, u: unit, dp: key === 'inertia' ? 8 : step < .001 ? 6 : step < .01 ? 4 : step < 1 ? 2 : 0},
    () => owner[key] ?? (typeof fallback === 'function' ? fallback() : fallback), v => { owner[key] = v; changed(); });
  if (owner === envr) spRefs.push(field.refresh);
  if (prefix === 'battery-physics') flightBatteryFieldRefs.push(field.refresh);
  return field.node;
}
function flightCurveEditor(owner, key, title, header, validate, changed, prefix) {
  const area = el('textarea', {rows: 5, class: 'flight-curve', 'aria-label': title, placeholder: header});
  area.value = owner[key] ? owner[key].map(r => r.join(', ')).join('\n') : '';
  const status = el('p', {class: 'hint', role: 'status', text: owner[key] ? 'Imported data; check its units and test conditions.' : 'No imported data. Generic model in use.'});
  const apply = UI.button({type: 'button', class: 'btn sm', text: 'Apply data'});
  apply.addEventListener('click', () => {
    try {
      const rows = validate(area.value); owner[key] = rows;
      status.textContent = `${rows.length} rows applied.`; changed(true);
    } catch (e) { status.textContent = e.message; }
  });
  const clear = UI.button({type: 'button', class: 'btn sm', text: 'Use generic model'});
  clear.addEventListener('click', () => { delete owner[key]; area.value = ''; status.textContent = 'No imported data. Generic model in use.'; changed(false); });
  const source = el('input', {type: 'text', id: `${prefix}-source`, maxlength: 160, value: owner.source || ''});
  source.addEventListener('change', () => { owner.source = source.value; changed(false); });
  return UI.details({title, id: `${prefix}-${key}-fold`, class: 'fold sub'}, el('p', {class: 'hint', text: header}), area,
    el('div', {class: 'addrow'}, apply, clear), status,
    el('div', {class: 'field'}, el('label', {for: source.id, text: 'Data source / test conditions'}), source));
}
function flightFixedMotor(c, kind) {
  const mp = flightMotor(c);
  c.motorPhysics = {...c.motorPhysics, kind, kv: 60 / (2 * Math.PI * mp.Ke), resistance: mp.R,
    currentLimit: mp.iMax, inertia: mp.J, friction: mp.friction, brushDrop: kind === 'brushed' ? .6 : 0};
}
function flightPhysicsFields(c, onChanged) {
  let changed = onChanged || (() => flightPhysicsEdited(c)); const prefix = `physics-${c.id}`;
  const box = UI.details({title: 'Physical model', id: `${prefix}-fold`, class: 'fold sub'});
  const num = (owner, key, label, min, max, step, unit, fallback) => flightNumber(owner, key, label, min, max, step, unit, fallback, changed, prefix);
  if (c.type === 'motor') {
    const mp = flightMotor(c), prop = c.propPhysics || {}; let p = c.motorPhysics || {};
    changed = () => { c.motorPhysics = Object.assign(c.motorPhysics || p, p); c.propPhysics = prop; flightPhysicsEdited(c); };   // (its type's own settings are kept there too: ui.js motorFields)
    const select = UI.select({id: `${prefix}-kind`, 'aria-label': 'Motor model'});
    for (const [v, label] of [['generic', 'Generic motor (estimated)'], ['brushless', 'Fixed brushless motor'], ['brushed', 'Fixed brushed motor']]) select.append(el('option', {value: v, text: label}));
    select.value = mp.kind;
    select.addEventListener('change', () => { if (select.value === 'generic') { p.kind = 'generic'; delete prop.rows; } else { flightFixedMotor(c, select.value); p = c.motorPhysics; } changed(); flightRerenderParts(); });
    box.append(el('div', {class: 'field'}, el('label', {for: select.id, text: 'Motor model'}), select));
    box.append(el('p', {class: 'hint', text: mp.kind === 'generic' ? 'KV, resistance and inertia are estimated from thrust and prop size. Select a fixed motor to keep its electrical traits when changing props.' : 'Max thrust is derived at the design\'s reference voltage (' + designVref() + ' V) and 1.225 kg/m³. Changing the prop changes load on this motor. Initial values are estimates; enter measured motor specifications. Reset to load the new controller description.'}));
    if (mp.kind !== 'generic') box.append(
      num(p, 'kv', 'Motor KV', 10, 20000, 10, 'RPM/V', 60 / (2 * Math.PI * mp.Ke)),
      num(p, 'resistance', 'Equivalent winding resistance', .005, 20, .005, 'Ω', mp.R),
      num(p, 'currentLimit', 'Winding current limit', .1, 500, .5, 'A', mp.iMax),
      num(p, 'inertia', 'Motor + prop inertia', 1e-8, .1, .000001, 'kg·m²', mp.J),
      num(p, 'friction', 'Mechanical friction torque', 0, 1, .001, 'N·m', 0),
      num(prop, 'ct', 'Generic prop thrust coefficient', .01, .5, .005, '', .1));
    if (mp.kind === 'brushed') box.append(num(p, 'brushDrop', 'Brush voltage drop', 0, 3, .05, 'V', .6));
    box.append(num(p, 'escEfficiency', 'ESC / driver efficiency', .5, 1, .01, '', .97),
      num(p, 'idleW', 'ESC idle draw', 0, 20, .05, 'W', .1),
      num(p, 'maxRpm', 'Manufacturer RPM limit (0: unknown)', 0, 200000, 100, 'RPM', 0),
      num(p, 'heatCapacity', 'Motor heat capacity', .1, 10000, .1, 'J/K', mp.thermal.C),
      num(p, 'cooling', 'Full-speed thermal conductance', .001, 100, .01, 'W/K', mp.thermal.G));
    box.append(flightCurveEditor(prop, 'rows', 'Measured fixed-pitch prop data', 'RPM, thrust N, torque N·m; 2–64 increasing RPM rows. Data applies to this prop radius. Changing radius clears it. Static data does not identify forward-flight or compressibility behavior.', text => {
      if (isCollective(c)) throw new Error('Use fixed pitch for static prop data. Collective pitch needs a pitch-dependent map.');
      return FlightPhysics.parsePropTable(text);
    }, applied => { const switchModel = applied && mp.kind === 'generic'; if (applied) { if (switchModel) { flightFixedMotor(c, 'brushless'); p = c.motorPhysics; } prop.radius = propR(c); } changed(); if (switchModel) flightRerenderParts(); }, prefix));
    box.append(num(prop, 'referenceDensity', 'Prop test air density', .3, 2, .005, 'kg/m³', 1.225));
    const summary = el('p', {class: 'hint'}), refresh = () => {
      const current = flightMotor(c);
      setText(summary, `Reference RPM: ${Math.round(current.Om * 60 / (2 * Math.PI))}; ${current.kind === 'generic' ? 'estimated ' : ''}KV: ${Math.round(60 / (2 * Math.PI * current.Ke))}. Sonic tip RPM here: ${Math.round(flightAtmosphere().sound * 60 / (2 * Math.PI * propR(c)))}. Sonic speed is not a safe operating limit. RPM limits generate a warning.`);
    };
    refresh(); cardRefresh.get(c.id)?.push(refresh); box.append(summary);
  } else if (c.type === 'mass') {
    if (c.battery) {
      const check = UI.input({type: 'checkbox', id: `${prefix}-auto`}); check.checked = c.batteryAutoMass !== false;
      check.addEventListener('change', () => { c.batteryAutoMass = check.checked; delete c.batterySizing; changed(); });
      box.append(el('label', {class: 'check', for: check.id}, check, 'Scale battery mass with capacity and cell count'),
        el('p', {class: 'hint', text: 'Scaling starts from this pack’s saved mass, capacity and cell count. Editing mass switches to a manual weight.'}));
    }
    if (isWing(c)) box.append(flightPolarEditor(c, changed, prefix));
    else box.append(num(c, 'dragCd', 'Body drag coefficient', .05, 3, .05, '', 1.05));
  }
  const draw = num(c, 'deviceW', 'Additional powered-device draw', 0, 200, .1, 'W', 0); box.append(draw); box.deviceDraw = draw.node || draw;   // (electrical, not physical: Computers shows it with the part)
  return box;
}
function flightPolarEditor(c, changed, prefix) {
  return flightCurveEditor(c, 'polar', 'Wing coefficient data', 'Angle degrees, Cl, Cd; 2–64 increasing angles. Outside the supplied range, blend to the generic stall model over 10°.', text => {
    const rows = text.trim().split(/\r?\n/).filter(s => s.trim() && !s.trim().startsWith('#'));
    if (/^\s*(alpha|angle)\b/i.test(rows[0] || '')) rows.shift();
    return FlightPhysics.polar(rows.map(s => s.trim().split(/[\s,;]+/).map(Number)));
  }, changed, prefix);
}
// The servos' and latches' 5 V: which converter makes it, and its type's settings (hardware.js servoBec)
function servoBecFields(b) {
  if (!cfg.comps.some(c => c.type === 'latch' || c.type === 'joint' && jointOnServoRail(c))) return [];
  const {T, set} = servoBec(b), use = id => { b.bec = id; battEdited(); renderBattery(); }, C = computers(), src = consumerSource(C, cfg.comps, 'servos'), P = src && sourceSpec(C, src, cfg.comps);
  const lo = powerSetting(T, 'least', set), hi = powerSetting(T, 'most', set), off = b.bec && P && (P.vmin < lo || P.vmax > hi);
  const own = d => { const k = d.path ? d.path[0] : d.id, key = becKey(k), put = v => { b[key] = v; battEdited(); };
    if (d.check || d.choices) return hardwareTypeField('Servo BEC', 'battery-physics-' + key, d, powerSetting(T, k, set), put);
    const n = numField('battery-physics-' + key, {...d, label: 'Servo BEC: ' + d.label.toLowerCase()}, () => powerSetting(T, k, servoBec(b).set), put); flightBatteryFieldRefs.push(n.refresh); return n.node; };
  return [UI.field({label: 'Servo BEC'}, UI.choice({label: 'Servo BEC', id: 'batt-bec', value: T.id, options: converterTypes().map(t => [t.id, t.label]), onChange: use})),
    off ? el('p', {class: 'hint bad', text: `It takes ${+lo.toFixed(1)}–${+hi.toFixed(1)} V, not ${P.vmin.toFixed(1)}–${P.vmax.toFixed(1)} V.`}) : null,
    ...(T.fields || []).map(own), typeEditBtn('power', T.id, t => use(t.id), 'type-edit-bec')].filter(Boolean);
}
function flightBatteryFields(b) {
  const T = battType(), f = (key, label, lo, hi, step, unit, fallback) => flightNumber(b, key, label, lo, hi, step, unit, fallback, battEdited, 'battery-physics');
  return UI.details({title: 'Electrical and thermal model', class: 'fold sub'},
    f('avionicsW', 'Other electronics on the flight controller (sensors, receiver, LEDs; each board draws its own: Computers → Power)', 0, 200, .1, 'W', 8),
    ...servoBecFields(b),
    f('heatCapacity', 'Battery heat capacity', 1, 10000, 1, 'J/K', () => T.params.heatCapacity ?? 900 * battMass()),
    f('cooling', 'Battery thermal conductance', .01, 100, .05, 'W/K', () => T.params.cooling ?? 1.4 * (battMass() / .2) ** (2 / 3)));
}
function buildFlightPhysicsUI() {
  const readout = el('dl', {id: 'flightPhysicsKv', class: 'kv'}), performance = el('dl', {id: 'flightPerformanceKv', class: 'kv'});
  $('#paneAir').append(el('section', {class: 'sec', id: 'flightPhysicsSec'}, el('h2', {}, el('span', {text: 'Flight physics', 'data-robot-text': 'Power'})), readout,
    el('p', {class: 'hint', 'data-robot': 'fly', text: 'Thrust per watt is a lifting metric, not propulsive efficiency. Disk loading uses weight and summed rotor area; overlapping/tilted disks are not corrected. Generic tip losses start above Mach 0.7; Mach 0.6 is not a universal optimum.'}),
    UI.details({title: 'Frame timing', id: 'flightTimingFold', class: 'fold'}, performance, el('p', {class: 'hint', text: 'Rolling 240 frames. CPU includes scene submission and UI; GPU execution is asynchronous. Real-time rate is simulated seconds per wall second. Playback slows when estimated physics work exceeds an 11 ms frame budget; integration accuracy stays at the same fixed step.'}))));
  buildFlightEnvironmentFields(); robotWords($('#flightPhysicsSec'));
}
function buildFlightEnvironmentFields() {
  $('#spAir').append(flightNumber(envr, 'pressure', 'Air pressure', 20000, 120000, 100, 'Pa', 101325, () => { refreshEnvelope(); renderMass(); save(); }, 'air'));
  buildExtras();
}
// Extra physics (sim-extras.js): a switch each, how much longer a step takes with it (as measured here while it ran, else as on
// the Quad X), and how long a second of flight takes with all that is on
const EXTRAS_UI = { rows: [], now: null, t: 0 };
const extraShare = (v, known) => v < 0.01 ? '< 1 %' : (known ? '+' : '≈ ') + Math.round(100 * v) + ' %';
function buildExtras() {
  const took = el('output', {id: 'extrasTook'}), base = el('i', {}), more = el('b', {});
  EXTRAS_UI.rows = SIM_EXTRAS.map(x => {
    const id = 'extra-' + x.id, on = UI.input({type: 'checkbox', id}), cost = el('output', {for: id});
    on.addEventListener('change', () => { userAction('set', ['env', x.key, on.checked ? x.on : x.off]); EXTRAS_UI.now(); });
    return { x, on, cost, node: el('div', {class: 'extra', title: x.note, ...(x.flies ? {'data-robot': 'fly'} : x.ground ? {'data-robot-title': x.ground[1]} : {})}, el('label', {class: 'check', for: id}, on, el('span', {text: x.label, ...(x.ground ? {'data-robot-text': x.ground[0]} : {})})), cost) };
  });
  $('#spExtras').replaceChildren(...EXTRAS_UI.rows.map(r => r.node), el('div', {class: 'extra-time', title: 'How long LiftLab works on a simulated second, everything on the map together. The grey part is the extra physics. Past one second it runs in slow motion.'},
    el('span', {text: 'A simulated second takes'}), el('span', {class: 'ui-meter'}, base, more), took)); robotWords($('#spExtras'));
  const sync = () => { for (const {x, on, cost} of EXTRAS_UI.rows) { on.checked = envr[x.key] === x.on; cost.classList.toggle('off', !on.checked); } };
  EXTRAS_UI.now = () => {
    sync(); EXTRAS_UI.t = performance.now(); const T = flightPerf.second(); let extra = 0;
    EXTRAS_UI.rows.forEach(({x, on, cost}, k) => {
      const v = on.checked && T ? T.each[k] : 0; extra += v; setText(cost, v > 0 ? extraShare(v / Math.max(1e-9, T.all - v), true) : extraShare(x.share, false));
    });
    setText(took, T ? T.all.toFixed(T.all < 0.095 ? 3 : 2) + ' s' : '–'); base.style.width = 100 * Math.min(1, T ? T.all - extra : 0) + '%'; more.style.width = 100 * Math.min(1, extra) + '%';
  };
  spRefs.push(sync); EXTRAS_UI.now();
}
function extrasRender() { if (EXTRAS_UI.now && performance.now() - EXTRAS_UI.t > 1000 && !paneAsleep('paneWorldEnvironment')) EXTRAS_UI.now(); }
function renderFlightPhysics() {
  extrasRender();
  const box = $('#flightPhysicsKv'); if (!box || !truth) return;
  const acts = actuators().filter(onBoard), air = flightAtmosphere();
  let area = 0, thrust = 0, mach = 0, rpm = 0, warnings = [];
  for (const c of acts) {
    const st = act.get(c.id) || {}; area += Math.PI * propR(c) ** 2; thrust += st.Teff || 0;
    const r = (st.Omega || 0) * 60 / (2 * Math.PI); rpm = Math.max(rpm, r); mach = Math.max(mach, st.mach || 0);
    if (st.overspeed) warnings.push(`${c.name}: manufacturer RPM exceeded`);
    if (st.outsidePropData) warnings.push(`${c.name}: extrapolating prop data`);
  }
  const watts = Math.max(0, (S.battI || 0) * (S.battV || 0));
  const mass = truth.m + liveComps().filter(c => c.type === 'hang').reduce((s, c) => s + c.mass, 0);
  if (!robotFlies()) syncKv(box, [['Battery current', `${(S.battI || 0).toFixed(2)} A`], ['Battery power', `${watts.toFixed(1)} W`], ['Motors and devices', `${(S.deviceW || 0).toFixed(1)} W`]]);
  else syncKv(box, [['Battery current', `${(S.battI || 0).toFixed(2)} A`], ['Battery power', `${watts.toFixed(1)} W`],
    ['Motor electrical / shaft power', `${(S.motorW || 0).toFixed(1)} / ${(S.shaftW || 0).toFixed(1)} W`], ['Devices + servo input', `${(S.deviceW || 0).toFixed(1)} W`],
    ['Rotor thrust per battery watt', watts > 1 ? `${(thrust / watts).toFixed(3)} N/W` : '—'],
    ['Weight / summed disk area', area > 0 ? `${(mass * G / area).toFixed(1)} N/m²` : '—'], ['Air density', `${air.rho.toFixed(3)} kg/m³`],
    ['Highest prop RPM / tip Mach', `${Math.round(rpm)} / ${mach.toFixed(3)}`], ['Prop warnings', warnings.join('; ') || (mach >= .7 ? 'Generic compressibility loss active' : 'None')]]);
  const p = $('#flightTimingFold')?.open ? flightPerf.read() : null; if (p) syncKv($('#flightPerformanceKv'), [['FPS / real-time rate', `${p.fps.toFixed(1)} / ${p.realtime.toFixed(2)}×`],
    ['Frame CPU p95', `${p.cpu95.toFixed(2)} ms`], ['Physics CPU p95', `${p.physics95.toFixed(2)} ms`], ['Frame interval p95', `${p.interval95.toFixed(2)} ms`]]);
}
