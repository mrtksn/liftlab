'use strict';
// The Battery settings (Computers → Power, the main pack) and the Health panel: every motor, servo and the battery with its true
// state and temperature, what the drone's sensors say, a way to break each one mid-flight, and what happened.

/* ───────── battery settings ───────── */
function battEdited() {
  { const m = typeof mainPack === 'function' ? mainPack(computers(), cfg.comps) : null, b = battCfg();   // (the main pack's own specs follow the Battery settings)
    if (m && ownSpec(m)) m.pack = packOwn(b); }
  { const x = cargo.pmap && cargo.pmap.convs.get('servos'); if (x) Object.assign(x, servoBec(battCfg())); }   // (a flight goes on with it)
  undoKey = 'battery'; recomputeProps(); refreshEnvelope(); renderMass(); save(); renderBattSmall(); for (const refresh of flightBatteryFieldRefs) refresh(); }
function renderBattSmall() { const n = $('#battSmall'); if (n) n.textContent = `${battCfg().cells}S · ${battCfg().capacity.toFixed(1)} Ah · ${(battMass() * 1000).toFixed(0)} g`; }
// The main pack's settings (Computers → Power, the main pack): its size and charge in view; its limits, sensors, how it
// fails and its heat under Detailed settings. Built fresh each time its view is drawn; renderBattery redraws the one shown.
function batteryFields() {
  flightBatteryFieldRefs.length = 0;
  const box = el('div', { id: 'battFields' });
  const b = battCfg(), T = battType(), val = key => key in T.params ? powerSetting(T, key, battCfg()) : battCfg()[key], view = [], core = n => { view.push(n); return n; };
  const num = (key, d, id = key) => { const f = numField('batt-' + id, d, () => val(key), v => { battCfg()[key] = d.int ? Math.round(v) : v; battEdited(); }); flightBatteryFieldRefs.push(f.refresh); return f.node; };
  const chk = (key, label, as = key) => { const id = 'batt-' + as, i = UI.input( { type: 'checkbox', id }); i.checked = !!val(key); i.addEventListener('change', () => { battCfg()[key] = i.checked; battEdited(); }); return el('label', { class: 'check', for: id }, i, label); };
  const pick = (key, label, options, value, as = key) => UI.field({ label, control: UI.choice({ label, id: 'batt-' + as, options, value, onChange: v => { battCfg()[key] = v; battEdited(); } }) });
  // a setting of its type
  const own = f => {
    const key = f.path ? f.path[0] : f.id; if (f.check) return chk(key, f.check, f.id); if (!f.choices) return num(key, f, f.id);
    return pick(key, f.label, f.choices, val(key), f.id);
  };
  const sel = UI.select( { id: 'batt-failMode' });
  for (const [v, t] of [['cell', 'It loses a cell'], ['cut', 'It cuts out']]) { const o = el('option', { value: v, text: t }); if (b.failMode === v) o.selected = true; sel.append(o); }
  sel.addEventListener('change', () => { battCfg().failMode = sel.value; battEdited(); });
  // the plain gauge, while nothing on a board measures this pack (Voltage and current sensing, below)
  const C = computers(), m = mainPack(C, cfg.comps), plain = sourceGauges(C, cfg.comps, m ? m.id : null).filter(g => g.T.bus === 'none' && g.reads[0].id === (m ? m.id : null)), gauges = Object.values(TYPES.power).filter(t => t.kind === 'monitor' && t.bus === 'none');
  box.append(...[
    el('p', { class: 'dmeta', id: 'battSmall' }),
    ...T.fields.filter(f => f.core).map(f => core(own(f))),
    core(num('low', { label: 'Land below (under load; 0: never)', min: 0, max: +(0.95 * T.cell.full).toFixed(1), step: 0.05, u: 'V/cell', dp: 2 })),
    ...T.fields.filter(f => !f.core).map(own),
    num('escCut', { label: 'ESC low-voltage cutoff (0: off)', min: 0, max: 3.5, step: 0.05, u: 'V/cell', dp: 2 }),
    ...(plain.length ? [chk('vsens', 'Voltage sensor (the flight controller corrects the throttle for sag)'), chk('isens', 'Current sensor')] : []), plain.length && gauges.length > 1 ? pick('gauge', 'Gauge', gauges.map(t => [t.id, t.label]), b.gauge || 'gauge') : null,
    ...Object.entries(T.sensors || {}).map(([id, s]) => chk(id, s.label)),
    chk('failHeat', 'Overheating damages it'),
    el('div', { class: 'field' }, el('label', { for: 'batt-failMode', text: 'When it fails' }), sel),
    el('p', { class: 'hint', text: 'Battery mass parts scale from their saved mass with capacity and cell count; editing a part’s mass selects manual weight. A design without a battery mass part uses an estimated thermal mass only. Pack current includes motors, ESC losses, avionics and servos; with a pack of its own for the boards (Computers → Power), the avionics and device draw comes from that pack instead. The battery heats through internal resistance; wear reduces capacity and increases resistance. Near empty its voltage drops. Low-voltage cutoff stops the motors after 1.5 s below the per-cell threshold; zero throttle resets it.' }),
    flightBatteryFields(b)].filter(Boolean));
  // in view: its type's core settings and when to land; the rest under Detailed settings (ui-components.js MORE)
  for (const n of box.children) if (n.id !== 'battSmall' && !view.includes(n)) n.classList.add('more-f');
  queueMicrotask(renderBattSmall);
  return box;
}
function renderBattery() { const n = $('#battFields'); if (n) n.replaceWith(batteryFields()); renderBattSmall(); }

/* ───────── health panel ───────── */
const HEALTH = { sig: '', rows: new Map() };
function tempColor(f) { return f < 0.75 ? 'var(--good)' : f < 1 ? 'var(--warn)' : 'var(--bad)'; }
function breakMenu(options, onPick, label, key) {   // a menu: nothing breaks until you pick what
  return menuButton({ text: 'Break', label, title: label, key: 'break-' + key, items: () => options.map(([value, text]) => ({ value, label: text })),
    onPick: v => { onPick(v); renderHealth(true); } }).node;
}
// Anything broken or damaged (what Repair all undoes)?
const anyBroken = () => !!sup.lost || [...hs.values()].some(s => s.loss > 0.004 || s.dead || s.prop || s.jam != null || s.limp) || hb.fade > 0.005 || hb.cellsLost > 0 || hb.cut || [...(S.convs || new Map()).values()].some(s => s.cut);
function healthRow(key, name, menu) {
  const bar = el('i'), temp = el('span', { class: 'h-temp' }), state = el('span', { class: 'h-state' }), sub = el('span', { class: 'h-sub' });
  const dot = el('i', { class: 'h-dot' });
  const row = el('div', { class: 'h-row' }, el('span', { class: 'h-name', title: 'Its true temperature and state (simulated)' }, dot, name), el('span', { class: 'h-bar ui-meter', title: 'Temperature, up to its limit' }, bar), temp, state, menu || el('span'), sub);
  HEALTH.rows.set(key, { row, bar, temp, state, sub, dot });
  return row;
}
function buildHealth() { keepFocus(buildHealth1); }
function buildHealth1() {
  const box = $('#healthBody'); box.textContent = ''; HEALTH.rows.clear(); HEALTH.logSig = null;
  const repair = HEALTH.repair = UI.button( { class: 'btn', type: 'button', id: 'repairAll', text: 'Repair all' });
  repair.addEventListener('click', () => { if (repair.getAttribute('aria-disabled') === 'true') return; repairAll(); renderHealth(true); });
  const how = UI.details({ class: 'h-how', title: 'How to read this' },
    el('p', { class: 'hint', text: 'Each row is a part: the dot and the words are its true state (simulated), the bar its temperature up to its limit; the line under it, what its own sensors read. Break a part to see what your program does.' }));
  box.append(el('div', { class: 'h-top' }, el('span', { class: 'h-count', id: 'hCount' }), repair), how);
  const list = el('div', { class: 'h-list' }), group = t => list.append(el('span', { class: 'h-group ui-label', text: t }));
  if (actuators().length) group('Motors');
  for (const c of actuators()) list.append(healthRow(c.id, c.name, breakMenu([['stop', 'Stop it'], ['loss', `Lose ${c.failLoss ?? 50}% thrust`], ['prop', 'Break its prop']], v => breakDevice(c, v), 'Break ' + c.name, c.id)));
  if (joints().length) group('Joints');
  for (const j of joints()) list.append(healthRow(j.id, j.name, breakMenu([['jam', 'Jam it'], ['limp', 'Make it go limp']], v => breakDevice(j, v), 'Break ' + j.name, j.id)));
  group('Power');
  const pm = cargo.pmap, others = pm ? [...pm.srcs].filter(([id]) => id !== pm.main) : [];
  list.append(healthRow('batt', others.length && pm.main != null ? pm.srcs.get(pm.main).src.name : 'Battery', breakMenu([['cell', 'Lose a cell'], ['cut', 'Cut out']], v => breakBattery(v), 'Break the battery', 'batt')));
  for (const [id, e] of others) list.append(healthRow('src' + id, e.src.name, breakMenu([['cut', e.src.kind === 'battery' ? 'Cut out' : 'Shut off']], () => breakSource(id), 'Break ' + e.src.name, 'src' + id)));   // every other source
  if (runtimeOn()) { group('Link'); list.append(healthRow('link', 'To the ground', breakMenu([['lost', 'Lose it']], () => breakLink(), 'Lose the link to the ground', 'link'))); }
  box.append(list, el('span', { class: 'lbl', text: 'What happened' }), el('ol', { class: 'h-log', id: 'supLog' }));
  HEALTH.sig = healthSig();
}
const healthSig = () => actuators().map(c => c.id + c.name + (c.failLoss ?? 50)).join(',') + '|' + joints().map(j => j.id + j.name).join(',') + '|' + (cargo.pmap ? [...cargo.pmap.srcs].map(([id, e]) => id + e.src.name).join(',') + ':' + cargo.pmap.main : '') + '|' + runtimeOn();
function repairAll() {
  sup.lost = false; hs.forEach(s => Object.assign(s, { loss: 0, dead: false, prop: false, jam: null, limp: false, cause: '', failT: null, mode: null }));
  Object.assign(hb, { fade: 0, cellsLost: 0, cut: false, cause: '', failT: null });
  for (const st of [S.batt, ...(S.packs || new Map()).values(), ...(S.convs || new Map()).values()]) { st.cut = false; powerAgain(st); }   // (a source or a converter that was cut or shut off, connected again; a flat pack stays flat)
  cargo.power = designPowered();
  refreshEnvelope();
  healthEvent('Everything repaired.', 'good');
}
function renderHealth(force) {
  if (!$('#healthBody')) return;
  if (force === true || HEALTH.sig !== healthSig() || !HEALTH.rows.size) buildHealth();
  const put = (key, frac, tempTxt, stateTxt, tone, subTxt) => {
    const r = HEALTH.rows.get(key); if (!r) return;
    r.bar.style.width = (clamp(frac, 0, 1.2) / 1.2 * 100).toFixed(1) + '%'; r.bar.style.background = tempColor(frac);
    setText(r.temp, tempTxt); setText(r.state, stateTxt); const sc = 'h-state ' + (tone || ''); if (r.state.className !== sc) r.state.className = sc;
    const dc = 'h-dot ' + (tone || 'good'); if (r.dot.className !== dc) r.dot.className = dc;
    // the line under: [source, text] parts, each with its dot (sources.js); rebuilt only when it changes
    const sk = JSON.stringify(subTxt); if (r.subKey === sk) return; r.subKey = sk; r.sub.textContent = '';
    for (const [src, t] of subTxt) if (t) r.sub.append(el('span', { class: 'src-part' }, srcDot(src), t));
  };
  const says = c => { const s = cargo.power ? motorSays(c) : null; return s && [s.word, s.tone, s.text]; };   // (what the motor says of itself: its type's states)
  actuators().forEach(c => {
    const s = hs.get(c.id) || { T: ambient(), loss: 0 }, lim = c.tmaxC ?? 120, r = hread.m.get(c.id) || {}, own = says(c);
    const truth = s.prop ? ['prop broken', 'bad'] : s.dead ? ['stopped', 'bad'] : s.loss > 0.004 ? [`−${Math.round(s.loss * 100)}% thrust${s.cause === 'burned out' || s.T > lim ? ' (heat)' : ''}`, 'warn'] : own || ['working', ''];
    const seen = truth === own ? [['sim', own[2]]] : r.temp != null && (truth[1] || Math.abs(r.temp - s.T) >= 3) ? [['sensor', `reads ${Math.round(r.temp)}°`]] : [];   // (worth a line only when it's off the truth, or the part's in trouble)
    put(c.id, (s.T - ambient()) / Math.max(10, lim - ambient()), `${Math.round(s.T)}°`, truth[0], truth[1], seen);
  });
  joints().forEach(j => {
    const s = hs.get(j.id) || {}, own = says(j) || ['working', '', ''], T = motorTypeOf(j), temp = s.T ?? ambient(), warms = 'heatCapacity' in T.params;   // (one that says what it loses)
    put(j.id, warms ? (temp - ambient()) / Math.max(10, motorSetting(j, 'tmaxC', T) - ambient()) : 0, warms ? `${Math.round(temp)}°` : '', s.limp ? 'limp' : s.jam != null ? 'jammed' : own[0], s.limp || s.jam != null ? 'bad' : own[1], own[2] ? [['sim', own[2]]] : []);
  });
  {
    const b = battCfg(), r = hread.b, soc = S.batt && S.batt.soc != null ? S.batt.soc : 1;
    const truth = hb.cut ? ['cut out', 'bad'] : hb.cellsLost ? [`${hb.cellsLost} cell${hb.cellsLost > 1 ? 's' : ''} lost`, 'bad'] : hb.fade > 0.005 ? [`worn ${Math.round(hb.fade * 100)}%`, 'warn'] : ['working', ''];
    const seen = [r.V != null ? `${r.V.toFixed(1)} V` : 'no voltage sensor', r.I != null ? `${+r.I.toFixed(Math.abs(r.I) < 10 ? 1 : 0) + 0} A` : '', r.temp != null ? `${Math.round(r.temp)}°` : ''].filter(Boolean).join(' · ');
    put('batt', (hb.T - ambient()) / Math.max(10, b.tmaxC - ambient()), `${Math.round(hb.T)}°`, truth[0], truth[1],
      [['sim', `${Math.round(Math.max(0, soc) * 100)}%`], ['sensor', seen]]);
  }
  if (cargo.pmap) for (const [id, e] of cargo.pmap.srcs) {   // every other source: its charge, voltage and current
    if (id === cargo.pmap.main) continue;
    const st = S.packs && S.packs.get(id) || { soc: 1, V: 0, I: 0 }, bat = e.src.kind === 'battery';
    put('src' + id, 0, '', st.cut ? (bat ? 'cut out' : 'shut off') : st.flat ? 'flat' : 'working', st.cut || st.flat ? 'bad' : bat && (st.soc ?? 1) < 0.25 ? 'warn' : '',
      [['sim', `${bat ? Math.round(Math.max(0, st.soc ?? 1) * 100) + '% · ' : ''}${(st.V || 0).toFixed(2)} V · ${((st.I || 0) * 1000).toFixed(0)} mA`]]);
  }
  put('link', 0, '', sup.lost ? 'lost' : linkLost() ? 'none on' : 'working', linkLost() ? 'bad' : '', []);
  {   // Repair all: only when something is broken (aria-disabled, so it keeps the focus after a repair)
    const b = HEALTH.repair, off = !anyBroken();
    if (b && b.getAttribute('aria-disabled') !== String(off)) { b.setAttribute('aria-disabled', String(off)); b.title = off ? 'Nothing is broken or damaged' : 'Undo every failure and damage; it goes on from where it is'; }
  }
  const log = $('#supLog');
  const all = sup.log.slice().sort((a, b) => b.t - a.t).slice(0, 8);
  const lsig = all.map(l => l.t + l.msg + l.tone).join('|');
  if (HEALTH.logSig !== lsig) {   // rebuilt only when it changes (so a line can be selected)
    HEALTH.logSig = lsig; log.textContent = '';
    for (const l of all) log.append(el('li', { class: l.tone }, el('b', { text: `${l.t.toFixed(1)} s` }), ' ' + l.msg));
    if (!all.length) log.append(el('li', { class: 'muted', text: 'Nothing yet.' }));
  }
  {
    const n = [...hs.values()].filter(x => x.loss > 0.004 || x.dead || x.prop || x.jam != null || x.limp).length + (hb.cut || hb.cellsLost ? 1 : 0) + (runtimeOn() && linkLost() ? 1 : 0) + actuators().concat(joints()).filter(c => (says(c) || [])[1] === 'bad').length;
    const t = n ? `${n} part${n > 1 ? 's' : ''} in trouble` : 'all working'; setText($('#hCount'), t); $('#hCount').className = 'h-count' + (n ? ' bad' : '');
  }
}
renderBattery();
