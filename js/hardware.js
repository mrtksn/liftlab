'use strict';
// Saved hardware connections. Pure planning functions are also used by regression tests.
// The drivers each sensor type has (types.js: a sensor type's drivers): {label, id the firmware knows it by (-1: none, a
// simulated sensor only), addresses it may be at (0: found by itself), check: what to look at when it says nothing}.
const DEVICE_PROFILES = typesTable('deviceProfiles');
// (a sensor whose type isn't installed keeps its place in the design, with no device to drive it)
const SENSOR_NOT_INSTALLED = Object.freeze({ none: Object.freeze({ id: -1, label: 'Type not installed', addresses: Object.freeze([]) }) });
const sensorDrivers = c => DEVICE_PROFILES[sensorTypeId(c)] || SENSOR_NOT_INSTALLED;
const tofBoardSupported = b => !!boardLinux(b.kind) || (!!ESP_PROFILES[b.kind] && b.tasks.includes('core'));
// ESC configurations: how a flight board's PWM ESCs want their signal. One configuration per flight board: its ESC
// outputs share one timer (runner/fc/esp32/main/outputs.c). Pulse widths are in µs at escHz; escStop > 0 is a stop
// pulse below the running range (sent at zero throttle instead of escMin), as some toy-drone ESCs want; escCellsMin/Max
// is the pack the ESC takes (checked against the battery). A preset only fills these fields; any can be edited.
const ESC_PRESETS = LL_DEFAULTS.hardware.esc;   // (defaults/hardware.json)
const ESC_FIELDS = ['escHz', 'escMin', 'escMax', 'escStop', 'escCellsMin', 'escCellsMax'];
const escPresetOf = bus => Object.keys(ESC_PRESETS).find(k => ESC_FIELDS.every(f => ESC_PRESETS[k][f] === bus[f])) || 'custom';
const escDutyPct = (us, hz) => us * hz / 1e4;   // high time as a share of the period [%]
function escSummary(bus) { return bus.escHz + ' Hz · ' + (bus.escStop > 0 ? 'stop ' + bus.escStop + ' µs · ' : '') + bus.escMin + '–' + bus.escMax + ' µs'; }
function hardwareOwner(C, c) {
  const p = C.wiring && C.wiring.parts && C.wiring.parts[c.id];
  if (p && Object.prototype.hasOwnProperty.call(p,'board')) return C.boards.find(b => b.id === p.board) || null;
  const task = c.type === 'sensor' ? (sensorTypeOf(c) || {}).board || 'core' : 'core';   // (where its type says it goes at first)
  // (the ground does it: its camera and GPS still sit on the drone, on a Linux computer if there is one)
  return C.boards.find(b => b.tasks.includes(task)) || (task === 'nav' && C.boards.find(b => boardLinux(b.kind))) || null;
}
// How a propeller motor is driven: as its own type says (one that takes a duty: a MOSFET), else as its wiring does
const propDriver = (C, c) => { const T = c.mtype && motorType(c.mtype); return T ? (T.signal === 'pwm' ? 'brushed' : 'pwm') : C.wiring?.parts?.[c.id]?.driver || 'pwm'; };
function hardwarePart(C, c, comps) {
  const owner = hardwareOwner(C,c), saved = C.wiring && C.wiring.parts && C.wiring.parts[c.id] || {};
  const p = owner && ESP_PROFILES[owner.kind];
  if (c.type === 'joint') {   // (its pins, and its bridge's chip: motor-wiring.js)
    const T = motorTypeOf(c), at = owner && jointWiring(C, comps, owner).parts.get(c.id);
    return { ...saved, board: owner ? owner.id : null, pin: Number.isInteger(saved.pin) ? saved.pin : -1, ...at, driver: motorChipId(c, T, C) || (MOTOR_BUSES.includes(T.signal) ? T.signal : 'pwm'), address: 0 };
  }
  const list = comps.filter(x => x.type === c.type && (c.type !== 'sensor' || x.kind === c.kind));
  const index = list.findIndex(x => x.id === c.id);
  const choices = c.type === 'sensor' && sensorDrivers(c);
  const driver = c.type==='motor' ? propDriver(C,c) : c.type==='latch' ? (saved.driver || (index<2?'pwm':'gpio')) : saved.driver && choices && choices[saved.driver] ? saved.driver : choices ? Object.keys(choices)[0] : 'pwm';
  return { ...saved, board: owner ? owner.id : null, pin: Number.isInteger(saved.pin) ? saved.pin : c.type==='latch' ? [18,19,17,27,22,23,24,25][index]??-1 : p && c.type === 'motor' ? p.motors[index] ?? -1 : -1,
    driver, address: Number.isInteger(saved.address) ? saved.address : choices ? choices[driver].addresses[0] || 0 : 0 };
}
// Power: where the drone's power comes from (its sources) and what each source powers (its consumers).
// A source is a battery (a rigid mass marked as a battery: it's on the airframe and weighs what it weighs) or, off the
// drone, a USB port, a bench supply (wiring.sources: { id, kind: its type, name, and its type's settings }). A battery is
// connected unless the design says otherwise (wiring.parts[id].power === false).
// A consumer is a board (through its 5 V supply), a motor's ESC or MOSFET stage, the servos and latches, or a part with
// a draw of its own (a camera board, LEDs). Each takes its power from one source: wiring.power[key] = the source's id
// ('' : none). Keys: 'board:ID', 'motor:ID', 'servos', 'part:ID'. A board fed from another board's 5 V pin draws on
// that board's source. Designs from before the power list (or a consumer it doesn't name) fall back to the old rule:
// the motors on the first connected pack that feeds them, the boards on the pack they chose (wiring.boards[id].pack) or
// the first that feeds boards (wiring.parts[id].feeds: 'all', 'motors' or 'boards').
const batteryParts = comps => comps.filter(c => c.type === 'mass' && c.battery);
const batteryWired = (C, c) => { const p = C.wiring && C.wiring.parts && C.wiring.parts[c.id]; return !(p && p.power === false); };
// What a source is comes from its type (types.js, power-models.js): how it behaves, its settings, the sizes it comes in.
const extraSources = C => (C.wiring && Array.isArray(C.wiring.sources) ? C.wiring.sources : []).filter(s => s && s.kind && s.kind !== 'battery');
function powerSources(C, comps) {
  return [...batteryParts(comps).map(asSource), ...extraSources(C).map(s => ({ id: s.id, kind: 'supply', name: s.name || supplyType(s.kind).label, src: s }))];
}
const sourceById = (C, comps, id) => powerSources(C, comps).find(s => s.id === id) || null;
const sourceOn = (C, s) => !!s && (s.kind !== 'battery' || batteryWired(C, s.part));
// Old designs: what a pack feeds (wiring.parts[id].feeds), still read for consumers the power list doesn't name.
const PACK_FEEDS = { all: { short: 'motors and boards' }, motors: { short: 'motors' }, boards: { short: 'boards' } };
const packWiring = (C, c) => (C.wiring && C.wiring.parts && C.wiring.parts[c.id]) || {};
const packFeeds = (C, c) => { const f = packWiring(C, c).feeds; return PACK_FEEDS[f] ? f : 'all'; };
const packFeedsMotors = (C, c) => packFeeds(C, c) !== 'boards', packFeedsBoards = (C, c) => packFeeds(C, c) !== 'motors';
const asSource = c => c ? { id: c.id, kind: 'battery', name: c.name, part: c } : null;
// The pack the first motor runs on (by the power list, or the old rule): the main pack, whose cells, capacity and
// limits are the Battery settings, and the one the flight controller's battery input reads (battery=).
function motorPack(C, comps) {
  const m = comps.find(c => c.type === 'motor'), s = m && consumerSource(C, comps, 'motor:' + m.id);
  if (s && s.kind === 'battery') return s.part;
  return m && s ? null : batteryParts(comps).find(c => batteryWired(C, c) && packFeedsMotors(C, c)) || null;
}
function mainPack(C, comps) { const bats = batteryParts(comps); return motorPack(C, comps) || bats.find(c => packFeedsMotors(C, c)) || bats[0] || null; }
// A pack's settings: its part's own (pack: { type, and its type's: cells, capacity, … }), or for a pack without them (a
// design from before, or the first battery) the Battery settings. The Battery settings follow the main pack: when it has
// settings of its own they're copied there (syncMainPack), and edits there go back to it.
const ownSpec = c => !!(c && c.pack && Number.isInteger(c.pack.cells) && c.pack.cells >= 1);
const isMainPack = (C, c, comps) => !c || c === mainPack(C, comps);
function packKept(C, c, comps) {
  const b = typeof battCfg === 'function' ? battCfg() : { cells: 1, capacity: 1 }, own = ownSpec(c) && c.pack;
  return !own ? b : isMainPack(C, c, comps) && packType(b) === packType(own) ? { ...b, ...own } : own;
}
const packSpec = (C, c, comps) => { const x = packKept(C, c, comps); return { ...powerSpec(packType(x), x), main: isMainPack(C, c, comps) }; };
// As many cells as an ESC would count in it: they're rated in LiPo cells
const ESC_CELL = TYPES_SHIPPED.power.lipo.cell, escCells = P => Math.max(1, Math.round(P.vmax / ESC_CELL.full));
// A pack's settings as its part keeps them: its type, but for a LiPo's, and those that are set (the rest are its type's)
function packOwn(x) {
  const T = packType(x);
  return { ...(T === packType() ? {} : { type: T.id }), ...Object.fromEntries(powerSetNames(T).filter(k => x[k] != null).map(k => [k, powerSetting(T, k, x)])) };
}
// The main pack's own settings into the Battery settings (what the main pack's model, the thrust tables' voltage and the
// ESC checks read).
function syncMainPack(C, comps) {
  const m = mainPack(C, comps); if (!ownSpec(m) || typeof battCfg !== 'function') return;
  const b = battCfg(), was = packOwn(b), T = packType(b);
  for (const c of batteryParts(comps)) if (!ownSpec(c)) c.pack = { ...was };   // (the others that read the Battery settings keep what they were)
  const P = packOwn(packKept(C, m, comps)), N = packType(P); if (N !== T && b.low === T.cell.low) b.low = N.cell.low;
  for (const k of new Set(['type', ...powerSetNames(T), ...powerSetNames(N)])) if (k in P || k in N.params && N.params[k] != null) b[k] = P[k] ?? N.params[k]; else delete b[k];
}
// A source's settings, with the volts it gives: a pack from flat to full, a USB port within its tolerance.
const sourceSpec = (C, s, comps) => s.kind === 'battery' ? { ...packSpec(C, s.part, comps), onboard: true } : { ...powerSpec(supplyType(s.src.kind), s.src), onboard: false };
const sourceLabel = (C, s, comps) => { const P = sourceSpec(C, s, comps); return s.kind === 'battery' ? P.cells + 'S ' + Math.round(P.capacity * 1000) + ' mAh · ' + P.vmin.toFixed(1) + '–' + P.vmax.toFixed(1) + ' V' : P.volts + ' V · ' + P.maxA + ' A'; };
// A joint whose motor runs off the servos' 5 V (its type's supply); others have a driver of their own on a source, as ESCs do.
const jointOnServoRail = c => typeof motorTypeOf !== 'function' || !!(motorTypeOf(c) || {}).supply;
const onEsc = k => k.kind === 'motor' && k.part.type === 'motor';   // (a propeller's; a joint's motor has its bridge, or its own electronics)
const onJoint = k => k.kind === 'motor' && !onEsc(k);
// Some consumers in words: '4 ESCs (M1, M2, M3, M4)', '2 joint motors (Hip, Knee)', and the others by name
function consumersSay(ks) {
  const some = (L, one) => L.length ? [L.length + ' ' + one + (L.length > 1 ? 's' : '') + ' (' + L.map(k => k.part.name).join(', ') + ')'] : [];
  return [...some(ks.filter(onEsc), 'ESC'), ...some(ks.filter(onJoint), 'joint motor'), ...ks.filter(k => k.kind === 'board').map(k => k.name + '\'s supply'), ...ks.filter(k => k.kind !== 'motor' && k.kind !== 'board').map(k => k.name)];
}
// What draws power: each board, each motor's ESC or driver, the servos and latches, each part with a draw of its own.
function powerConsumers(C, comps) {
  const out = C.boards.map(b => ({ key: 'board:' + b.id, kind: 'board', name: b.name, board: b }));
  for (const c of comps.filter(c => c.type === 'motor')) out.push({ key: 'motor:' + c.id, kind: 'motor', name: c.name + '\'s ESC', part: c });
  for (const c of comps.filter(c => c.type === 'joint' && !jointOnServoRail(c))) out.push({ key: 'motor:' + c.id, kind: 'motor', name: c.name + '\'s motor', part: c });
  if (comps.some(c => c.type === 'joint' && jointOnServoRail(c) || c.type === 'latch')) out.push({ key: 'servos', kind: 'servos', name: 'Servos and latches' });
  for (const c of comps.filter(c => c.type === 'mass' && !c.battery && c.deviceW > 0)) out.push({ key: 'part:' + c.id, kind: 'part', name: c.name, part: c });
  return out;
}
// The source a consumer takes its power from, or null (none, or its source is unplugged). A board on USB in an old
// design: its own USB port, as a source of its own.
function consumerSource(C, comps, key, seen = new Set()) {
  const board = key.startsWith('board:') ? C.boards.find(b => 'board:' + b.id === key) : null;
  if (key.startsWith('board:') && !board) return null;
  const s = board ? hardwareBus(C, board) : null;
  if (board && s.supply === 'board') {   // from another board's 5 V pin: that board's source
    if (seen.has(board)) return null; seen.add(board);
    const f = C.boards.find(x => x.id === s.supplyFrom && x !== board); return f ? consumerSource(C, comps, 'board:' + f.id, seen) : null;
  }
  const want = C.wiring && C.wiring.power && Object.prototype.hasOwnProperty.call(C.wiring.power, key) ? C.wiring.power[key] : undefined;
  if (want !== undefined) { const src = want === '' || want == null ? null : sourceById(C, comps, want); return src && sourceOn(C, src) ? src : null; }
  if (board && s.supply === 'usb') return { id: 'usb:' + board.id, kind: 'supply', name: board.name + '\'s USB port', src: { kind: 'usb' }, own: true };
  const wired = batteryParts(comps).filter(c => batteryWired(C, c));
  if (board) { const bs = wired.filter(c => packFeedsBoards(C, c)); return asSource(bs.find(c => c.id === s.pack) || bs[0]); }
  if (key.startsWith('motor:')) return asSource(wired.find(c => packFeedsMotors(C, c)));
  if (key === 'servos') return asSource(wired.find(c => packFeedsMotors(C, c)));
  const core = C.boards.find(b => b.tasks.includes('core'));   // a part's draw: on the flight controller's source, as the avionics
  return core ? consumerSource(C, comps, 'board:' + core.id) : asSource(wired[0]);
}
// The pack a board draws on (null: none, or not a battery).
function boardPack(C, b, comps) { const s = consumerSource(C, comps, 'board:' + b.id); return s && s.kind === 'battery' ? s.part : null; }
// The pack a second sense input reads (battery2=, on the flight controller): the flight controller's board's pack when
// it isn't the main one, else the first other connected pack; null: there's no second pack.
function sensedPack2(C, comps) {
  const mp = mainPack(C, comps), core = C.boards.find(b => b.tasks.includes('core')), P = core && boardPack(C, core, comps);
  return P && P !== mp ? P : batteryParts(comps).find(c => c !== mp && batteryWired(C, c)) || null;
}
// What a board draws at 5 V [W]: its own figure (wiring.boards[id].watts), else its kind's typical draw.
const boardWatts = (C, b) => { const w = hardwareBus(C, b).watts; return w >= 0 && w <= 50 ? +w : (BOARD_KINDS[b.kind] && BOARD_KINDS[b.kind].watts) || 0.5; };
// What feeds each board's 5 V (wiring.boards[id].supply): a converter from its source, a power type (kind converter; its own
// settings in wiring.boards[id].conv), or a wire. 'auto': picked from its source's voltage: a boost converter below 5 V, a 5 V
// regulator above, straight in from a 5 V source. 'board' takes another board's 5 V pin (wiring.boards[id].supplyFrom), as a
// Pi's 5 V feeds an ESP32's VIN. 'usb': its own USB port (old designs).
const SUPPLY_WIRES = {
  direct5: { label: 'Its source straight to its 5 V pin (a 5 V source)', short: 'straight in (5 V)' },
  board: { label: 'Another board\'s 5 V pin', short: 'another board' },
  direct: { label: 'The battery straight to its 5 V / VIN pin', short: 'the battery, direct' },
  usb: { label: 'Its USB port (on the bench)', short: 'USB' },
};
const supplyOf = kind => { const T = converterType(kind); return T ? { label: T.label + ' from its source', short: T.label } : SUPPLY_WIRES[kind]; };
const supplyAuto = spec => spec.vmin >= 4.7 && spec.vmax <= 5.3 ? 'direct5' : spec.vmax < 5 ? 'boost5' : 'reg5';
// spec: its source's ({ vmin, vmax }). T: its converter's type, or null; set: that converter's own settings
function boardSupply(C, b, spec) {
  const s = hardwareBus(C, b), want = supplyOf(s.supply) ? s.supply : 'auto', kind = want !== 'auto' ? want : supplyAuto(spec);
  return { kind, T: converterType(kind), set: s.conv || {}, auto: want === 'auto', from: kind === 'board' ? C.boards.find(x => x.id === s.supplyFrom && x !== b) || null : null };
}
// A board's supply from the source it's on (its spec decides the automatic converter).
function boardSupplyOf(C, b, comps) {
  const src = consumerSource(C, comps, 'board:' + b.id), spec = src ? sourceSpec(C, src, comps) : packSpec(C, mainPack(C, comps), comps);
  return { ...boardSupply(C, b, spec), src, spec };
}
// The supply that feeds a board in the end: its own, or that of the board whose 5 V pin it is on. Boards on the same converter
// from the same source, set the same, share one (supplyKey).
function boardFeed(C, b, comps) {
  let S = boardSupplyOf(C, b, comps); const seen = new Set([b]);
  while (S.kind === 'board' && S.from && !seen.has(S.from)) { seen.add(S.from); S = boardSupplyOf(C, S.from, comps); }
  return S;
}
const supplyKey = S => S.T ? [S.kind, S.src ? S.src.id : '', JSON.stringify(S.set)].join(':') : '';
// The servos' and the latches' converter (Battery settings: bec, a power type; its settings beside it, becEfficiency and so on)
const becKey = k => 'bec' + k[0].toUpperCase() + k.slice(1);
function servoBec(battery) {
  const T = converterType((battery || {}).bec) || converterType('reg5');
  return { T, set: Object.fromEntries(Object.keys(T.params).filter(k => (battery || {})[becKey(k)] != null).map(k => [k, battery[becKey(k)]])) };
}
// How much a consumer draws from its source at the source's nominal voltage [A], roughly: a board through its supply,
// a part its draw; a motor at its winding current limit when its model gives one, a joint's stalled (null: unknown).
function consumerAmps(C, comps, k, spec) {
  const v = spec.vrated;
  if (k.kind === 'board') {
    const S = boardSupplyOf(C, k.board, comps), w = boardWatts(C, k.board); return S.kind === 'board' ? 0 : S.T ? converterAmps(S.T, S.set, w, v) : w / Math.max(1, v);
  }
  if (k.kind === 'part') return (k.part.deviceW || 0) / Math.max(1, v);
  if (k.kind === 'motor') { const c = k.part, T = c.type === 'joint' && motorTypeOf(c), L = T ? T.amps && motorSetting(c, T.amps, T, C) : c.motorPhysics && c.motorPhysics.currentLimit; return L > 0 ? +L : null; }
  return 0.3;   // servos idling
}
// The power wiring's problems: a consumer with no source, a supply that can't make 5 V from its source, a board fed
// straight from a pack, more draw than a source gives, a source off the drone, a divider that would put too much on an
// ADC pin (or too little).
const VIN_MOST = 5.5;   // [V] what an ESP32 board's 5 V pin takes
function powerIssues(C, comps) {
  const errors = [], warnings = [], srcs = powerSources(C, comps), many = srcs.length > 1;
  if (!srcs.length) return { errors, warnings };
  const load = new Map();   // source id → { src, boards [A], motors [A] (null: unknown), names }
  for (const k of powerConsumers(C, comps)) {
    if (k.kind === 'board' && hardwareBus(C, k.board).supply === 'board') continue;   // (on another board's pin: checked below)
    const s = consumerSource(C, comps, k.key);
    if (!s) { (k.kind === 'motor' || k.kind === 'board' ? errors : warnings).push(k.name + ': no power source. Pick one in its source\'s "Powers" list.'); continue; }
    const L = load.get(s.id) || { src: s, other: 0, motors: 0, nMotors: 0, names: [] }; load.set(s.id, L);
    const a = consumerAmps(C, comps, k, sourceSpec(C, s, comps));
    if (k.kind === 'motor') { L.nMotors++; L.motors += a || 0; } else { L.other += a; L.names.push(k.name); }
  }
  for (const L of load.values()) {
    const P = sourceSpec(C, L.src, comps);
    if (L.other > P.maxA) errors.push(L.src.name + ': ' + L.names.join(', ') + ' draw about ' + L.other.toFixed(2) + ' A; it gives at most ' + P.maxA + ' A.');
    else if (L.motors > 0 && L.other + L.motors > P.maxA) warnings.push(L.src.name + ': flat out its motors could draw up to ' + (L.other + L.motors).toFixed(1) + ' A with the rest (their current limits); it gives at most ' + P.maxA + ' A.');
    if (!P.onboard && !L.src.own) warnings.push(L.src.name + ' isn\'t on the drone: fine on the bench, not in flight.');
    if (L.src.kind !== 'battery' && L.nMotors && P.maxA < 3) warnings.push(L.src.name + ': ' + P.maxA + ' A won\'t spin the motors; USB ports shut off when overloaded.');
  }
  for (const b of C.boards) {
    const S = boardSupplyOf(C, b, comps), esp = !!ESP_PROFILES[b.kind], P = S.spec, src = S.src;
    const range = P.vmin.toFixed(1) + '–' + P.vmax.toFixed(1) + ' V', what = (src && many ? src.name + ', ' : '') + (P.cells ? P.cells + 'S (' + range + ')' : range);
    if (S.T) {   // (the volts its converter takes, as its type says)
      const lo = powerSetting(S.T, 'least', S.set), hi = powerSetting(S.T, 'most', S.set), better = supplyAuto(P), v = x => +x.toFixed(1);
      if (P.vmin < lo || P.vmax > hi) errors.push(b.name + ': the ' + S.T.label + ' takes ' + v(lo) + '–' + v(hi) + ' V, not ' + what + '.' + (better === 'direct5' ? ' Feed it straight in.' : better !== S.kind ? ' Use a ' + supplyOf(better).short + '.' : ''));
    }
    if (S.kind === 'direct5' && (P.vmin < 4.7 || P.vmax > 5.3)) errors.push(b.name + ': straight to its 5 V pin wants 4.75–5.25 V, not ' + what + '. Use a converter.');
    if (S.kind === 'direct' && !esp) errors.push(b.name + ': its 5 V pin wants 4.75–5.25 V, not the battery\'s ' + range + '. Feed it 5 V from a converter.');
    if (S.kind === 'direct' && esp && P.vmin < 4.3 && P.vmax <= VIN_MOST) warnings.push(b.name + ': from ' + range + ' its own 3.3 V regulator (about 1 V of dropout) gives too little as the pack drains, and it resets. Feed it 5 V.');
    if (S.kind === 'direct' && esp && P.vmax > VIN_MOST) errors.push(b.name + ': ' + P.vmax.toFixed(1) + ' V on its VIN overheats or destroys its linear 3.3 V regulator. Feed it 5 V.');
    if (S.kind === 'board' && !S.from) errors.push(b.name + ': choose which board\'s 5 V pin feeds it');
    if (S.kind === 'board' && S.from) { const F = boardSupplyOf(C, S.from, comps); if (F.kind === 'board' && F.from === b) errors.push(b.name + ' and ' + S.from.name + ' feed each other: one of them needs a supply of its own'); else if (F.kind === 'usb') warnings.push(b.name + ': fed from ' + S.from.name + ', which is on USB: fine on the bench, not in flight'); }
    if (S.kind === 'usb') warnings.push(b.name + ': on USB it works on the bench only. Give it a supply from the battery to fly.');
  }
  // a part that is also a board: its draw would count twice
  for (const c of comps.filter(c => c.type === 'mass' && !c.battery && c.deviceW > 0)) {
    const b = C.boards.find(b => { const n = s => String(s).toLowerCase().replace(/[^a-z0-9]/g, ''); return n(c.name).includes(n(b.name)) || n(c.name).includes(n(BOARD_KINDS[b.kind] ? BOARD_KINDS[b.kind].label : b.kind)) || n(BOARD_KINDS[b.kind] ? BOARD_KINDS[b.kind].label : '').includes(n(c.name)); });
    if (b) warnings.push(c.name + ' has a draw of its own (' + c.deviceW + ' W) and the ' + b.name + ' board draws ' + boardWatts(C, b) + ' W: if the part is that board, set the part\'s draw to 0 (Flight physics), or it counts twice.');
  }
  // the voltage sensors: battery= reads the main pack (the flight controller corrects the throttle for its sag),
  // battery2= a second pack (reported only)
  const core = C.boards.find(b => b.tasks.includes('core')), bus = core && hardwareBus(C, core);
  const divider = (name, { cells, vmax }, ratio) => {
    const v = vmax / ratio, best = Math.max(1, Math.ceil(vmax / 2.2 * 2) / 2);
    if (v > 3.3) errors.push(name + ': at full charge the ADC pin would see ' + v.toFixed(2) + ' V, more than the chip takes (3.3 V). Use a divider ratio of at least ' + best + '.');
    else if (v > 2.45) warnings.push(name + ': at full charge the ADC pin sees ' + v.toFixed(2) + ' V; the ESP32 reads accurately only up to about 2.45 V. A ratio of ' + best + ' keeps it in range.');
    else if (v < 1.2) warnings.push(name + ': at full charge the ADC pin sees only ' + v.toFixed(2) + ' V of its range, so it reads coarsely. A ratio of ' + best + ' suits a ' + cells + 'S pack.');
  };
  if (core && ESP_PROFILES[core.kind] && bus.batteryPin >= 0 && bus.batteryDivider >= 1) divider('Battery voltage', packSpec(C, mainPack(C, comps), comps), bus.batteryDivider);
  if (core && ESP_PROFILES[core.kind] && bus.batteryPin2 >= 0) {
    const P2 = sensedPack2(C, comps);
    if (!P2) warnings.push('Second pack voltage: there is no second connected pack for it to read.');
    else if (bus.batteryDivider2 >= 1) divider(P2.name + ' voltage', packSpec(C, P2, comps), bus.batteryDivider2);
  }
  return { errors, warnings };
}
// What each source carries [A]: { other (boards, parts, servos), motors (their current limits; 0 if unknown), nMotors }.
function sourceLoads(C, comps) {
  const load = new Map();
  for (const k of powerConsumers(C, comps)) {
    if (k.kind === 'board' && hardwareBus(C, k.board).supply === 'board') continue;
    const s = consumerSource(C, comps, k.key); if (!s) continue;
    const L = load.get(s.id) || { other: 0, motors: 0, nMotors: 0, motorsKnown: true }; load.set(s.id, L);
    const a = consumerAmps(C, comps, k, sourceSpec(C, s, comps));
    if (k.kind === 'motor') { L.nMotors++; if (a == null) L.motorsKnown = false; else L.motors += a; } else L.other += a;
  }
  return load;
}
// A power monitor on the flight controller's I²C bus (firmware pmon=): a power type that is one (kind monitor, bus i2c), an
// INA219 or INA226 (one channel), an INA3221 (three) or one's own. Each channel watches one power source, an INA's through a
// shunt resistor in its + lead: the source's voltage (on the shunt's load side), its current, and the charge used since power-up. The flight
// controller uses the channel on the motors' pack as its battery voltage when battery= has no pin, and the one on a
// second pack as battery2='s; every channel goes into the telemetry ("power") and to the Pi (dfb_pi's "power").
// wiring.boards[flight controller]: pmonChip (its type, '' none), pmonDriver (which of its type's drivers; left out: the first),
// pmonAddress, pmonCh [{ source: a power source's id, and that channel's settings (its type's fields): shunt [Ω] }].
const PMON_CHIPS = typesTable('monitors');
// Its type with one of its drivers' own facts: { …the type's, driver, id (the firmware's number for the chip; 1: in code, 0: none), addresses, … }
function pmonDef(bus) {
  const T = PMON_CHIPS[bus.pmonChip]; if (!T) return null;
  const driver = T.drivers[bus.pmonDriver] ? bus.pmonDriver : Object.keys(T.drivers)[0]; return { ...T, ...T.drivers[driver], label: T.label, driver };
}
// The power monitor as set: { core, chip, driver, def, address, channels: [{ k, src (a power source, null: nothing), set (its
// settings), shunt, use (firmware: 0 nothing, 1 the motors' pack, 2 a second pack, 3 another), maxA (its range), gone (its
// source was removed) }] }, or null (none, or no flight controller).
function powerMonitor(C, comps) {
  const core = C.boards.find(b => b.tasks.includes('core')); if (!core) return null;
  const bus = hardwareBus(C, core), def = pmonDef(bus); if (!def) return null;
  const srcs = powerSources(C, comps), main = mainPack(C, comps), p2 = sensedPack2(C, comps);
  const channels = Array.from({ length: def.channels }, (_, k) => {
    const c = (bus.pmonCh || [])[k] || {}, given = c.source != null && c.source !== '';
    const src = given ? srcs.find(s => String(s.id) === String(c.source)) || null : null;
    const set = Object.fromEntries(monitorEach(def).map(n => [n, c[n] != null && c[n] !== '' && Number.isFinite(+c[n]) ? +c[n] : def.params[n]]));
    const use = !src ? 0 : src.part && src.part === main ? 1 : src.part && src.part === p2 ? 2 : 3;
    return { k, src, set, shunt: set.shunt, use, maxA: def.shuntV ? def.shuntV / set.shunt : Infinity, gone: given && !src };
  });
  return { core, chip: bus.pmonChip, driver: def.driver, def, address: bus.pmonAddress ?? def.addresses[0], channels };
}
// What its address pin goes to, for an address (a0: a word for each of its first addresses)
const pmonPin = (def, a) => { const w = def.a0 && def.a0[def.addresses.indexOf(a)]; return w ? ' (A0 → ' + w + ')' : ''; };
// The power monitor's channel on a source (null: none watches it).
const pmonChannelOf = (C, comps, id) => { const M = powerMonitor(C, comps); return M && M.channels.find(ch => ch.src && String(ch.src.id) === String(id)) || null; };
// What's wrong with the power monitor's setup: its address, its channels, a source over the chip's voltage, a shunt
// whose range is smaller than what its source carries or that loses much voltage. sensors: the plan's I²C sensors.
function pmonIssues(C, comps, sensors = {}) {
  const errors = [], warnings = [], M = powerMonitor(C, comps); if (!M) return { errors, warnings };
  const nm = 'Power monitor (' + M.def.label.replace(/ \(.*/, '') + ')', hex = a => '0x' + a.toString(16);
  if (!M.def.addresses.includes(M.address)) errors.push(nm + ': it answers at ' + hex(M.def.addresses[0]) + '–' + hex(M.def.addresses.at(-1)) + ' (its address pins), not ' + hex(M.address));
  for (const s of Object.values(sensors)) if (s && s.address === M.address) errors.push(nm + ' and ' + s.name + ' use the same I²C address (' + hex(M.address) + ')');
  if (!M.channels.some(ch => ch.src)) errors.push(nm + ': pick the source each channel watches (a channel per pack)');
  const names = monitorEach(M.def), lim = f => [f.hmin ?? f.min, f.hmax ?? f.max];
  const seen = new Map(), loads = sourceLoads(C, comps);
  for (const ch of M.channels) {
    const cn = nm + ' channel ' + (ch.k + 1);
    if (ch.gone) { errors.push(cn + ': its source was removed. Pick another, or Nothing.'); continue; }
    if (!ch.src) continue;
    const bad = (M.def.fields || []).find((f, i) => f.min != null && !(ch.set[names[i]] >= lim(f)[0] && ch.set[names[i]] <= lim(f)[1]));
    if (bad) { errors.push(cn + ': ' + bad.label.replace(' · hidden', '').toLowerCase() + ' ' + lim(bad).map(v => +(v * (bad.k || 1)).toPrecision(6)).join('–') + ' ' + (bad.u || '')); continue; }
    if (seen.has(ch.src.id)) errors.push(cn + ' and channel ' + (seen.get(ch.src.id) + 1) + ' both watch ' + ch.src.name + ': one channel a source');
    seen.set(ch.src.id, ch.k);
    const P = sourceSpec(C, ch.src, comps);
    if (M.def.maxV && P.vmax > M.def.maxV) errors.push(cn + ': ' + ch.src.name + ' reaches ' + P.vmax.toFixed(1) + ' V; the ' + M.def.label.replace(/ \(.*/, '') + ' takes at most ' + M.def.maxV + ' V on its inputs');
    if (!M.def.shuntV) continue;
    const L = loads.get(ch.src.id), peak = L ? L.other + (L.motorsKnown ? L.motors : 0) : 0, mohm = +(ch.shunt * 1000).toPrecision(3);
    if (peak > ch.maxA) warnings.push(cn + ' (' + ch.src.name + '): its ' + mohm + ' mΩ shunt reads up to ' + ch.maxA.toFixed(1) + ' A, but ' + ch.src.name + ' can carry about ' + peak.toFixed(1) + ' A' + (L.nMotors ? ' at full throttle' : '') + '. Readings above clip: use a smaller shunt (' + Math.max(0.5, Math.floor(M.def.shuntV / peak / 1.3 * 2000) / 2) + ' mΩ or less).');
    else if (peak * ch.shunt > 0.1) warnings.push(cn + ' (' + ch.src.name + '): the ' + mohm + ' mΩ shunt loses about ' + (peak * ch.shunt).toFixed(2) + ' V at ' + peak.toFixed(1) + ' A, taken from what it powers. A smaller one loses less.');
  }
  return { errors, warnings };
}
// The firmware's pmon= line, once the design has ever set a monitor (older firmware doesn't know the key): the chip's
// number (1: its driver in code, always three channels), its address, then per channel what it watches and its shunt; pmon=-1 for none.
function pmonSetting(C, comps) {
  const core = C.boards.find(b => b.tasks.includes('core')); if (!core || hardwareBus(C, core).pmonChip === undefined) return null;
  const M = powerMonitor(C, comps); if (!M || !M.channels.some(ch => ch.src)) return 'pmon=-1';
  const ch = M.channels.map(ch => [ch.use, Number((ch.shunt || 0.1).toFixed(6))]); while (M.def.id === 1 && ch.length < 3) ch.push([0, 0.1]);
  return 'pmon=' + [M.def.id, M.address, ...ch.flat()].join(',');
}
// What the drone reads its sources' volts and amps with, in the simulator as on the board: a pack's divider first, then the
// power monitor; the plain gauge (plain: its type), for the motors' pack (main: its id, null for one that is no part) and a second one,
// when the design doesn't say.
// [{ T: its type, name, rate, drv: its driver in code or null, reads: [{ id: a source's, k: the channel on it, set: its settings, says: of
// volts and amps, those it is heard for }] }…]
function sourceGauges(C, comps, main, plain = null) {
  const core = C.boards.find(b => b.tasks.includes('core')), bus = core && ESP_PROFILES[core.kind] ? hardwareBus(C, core) : {}, two = sensedPack2(C, comps), M = powerMonitor(C, comps), heard = new Set(), out = [];
  const add = (T, name, reads, drv = null) => {
    const L = reads.map(r => ({ ...r, says: T.measures.filter(k => !heard.has(r.id + k) && heard.add(r.id + k)) }));
    if (L.some(r => r.says.length)) out.push({ T, name, reads: L, drv, rate: drv ? 1000 / drv.ms : powerSetting(T, 'rate', {}) });
  };
  const gauge = (id, own, on) => { const T = powerType(id); return T && T.kind === 'monitor' && T.bus === on ? T : powerType(own); };
  if (bus.batteryPin >= 0) add(gauge(bus.batteryGauge, 'divider', 'adc'), 'Battery ADC', [{ id: main, k: 0, set: { ratio: bus.batteryDivider } }]);
  if (bus.batteryPin2 >= 0 && two) add(gauge(bus.batteryGauge2, 'divider', 'adc'), 'Second pack ADC', [{ id: two.id, k: 0, set: { ratio: bus.batteryDivider2 } }]);
  if (M) add(powerType(M.chip), 'Power monitor', M.channels.filter(ch => ch.src).map(ch => ({ id: ch.src.id, k: ch.k, set: ch.set })), monitorDriver(M));
  for (const [id, name] of [[main, 'Battery'], ...(two ? [[two.id, two.name]] : [])]) add(gauge(plain, 'gauge', 'none'), name, [{ id, k: 0, set: {} }]);
  return out;
}
// What on the drone measures a source, in words ('' when nothing does)
function sourceReadBy(C, comps, id) {
  const m = mainPack(C, comps);
  return sourceGauges(C, comps, m ? m.id : null).filter(g => g.T.bus !== 'none').flatMap(g => g.reads.filter(r => r.id === id && r.says.length).map(r => g.T.label.replace(/ \(.*/, '') + (g.T.channels > 1 ? ' channel ' + (r.k + 1) : ''))).join(', ');
}
// Resistors for a divider ratio: R1 (battery + to the midpoint) 100 kΩ, R2 (midpoint to GND) to suit, both in kΩ.
const dividerResistors = r => ({ r1: 100, r2: r > 1 ? Math.round(100 / (r - 1) * 10) / 10 : Infinity });
// The links between onboard boards: every other board with a job talks to the flight control's board over a serial
// link (921600 baud). On a Linux board: its UART (the type's linux.uart: a Pi's GPIO 14/15, /dev/serial0) or a USB
// serial adapter, to the ESP's UART0.
const LINK_CARRIES = { nav: 'navigation: attitude and sensors up 100 times a second, the levels it wants down' };
function boardLinks(C, comps = typeof cfg !== 'undefined' ? cfg.comps : []) {
  const core = C.boards.find(b => b.tasks.includes('core')); if (!core) return [];
  const wired = b => comps.some(c => ['motor', 'joint', 'sensor', 'latch'].includes(c.type) && hardwareOwner(C, c) === b);   // (a board with only devices on it: a sensor board)
  return C.boards.filter(b => b !== core && (b.tasks.length || wired(b))).map(b => {
    const fl = fcLinkPins(C, core), link = fl && [fl.tx, fl.rx], bus = hardwareBus(C, b), L = boardLinux(b.kind), pi = !!L;
    const port = bus.linkPort || (L ? L.uart.port : '/dev/serial0'), gpio = !!L && port === L.uart.port;
    const ends = !pi ? null : [
      { board: core, text: link ? fl.uart + ' · GPIO ' + link[0] + ' (TX), GPIO ' + link[1] + ' (RX)' : 'no UART pins for this chip' },
      { board: b, text: gpio ? port + ' · GPIO ' + L.uart.tx + ' (TX), GPIO ' + L.uart.rx + ' (RX)' : port + ' · USB serial adapter (no Pi GPIO)' }];
    const nm = (x, g) => (typeof boardGpioName === 'function' && boardGpioName(C, x, g)) || 'GPIO ' + g;   // (the board's own name for it, with the header pin)
    const wires = !pi || !link ? [] : gpio ? [core.name + ' ' + nm(core, link[0]) + ' TX → ' + b.name + ' ' + nm(b, L.uart.rx) + ' RX', b.name + ' ' + nm(b, L.uart.tx) + ' TX → ' + core.name + ' ' + nm(core, link[1]) + ' RX', 'GND ↔ GND']
      : [core.name + ' GPIO ' + link[0] + ' (TX) → adapter RX', 'adapter TX → ' + core.name + ' GPIO ' + link[1] + ' (RX)', 'adapter GND ↔ ' + core.name + ' GND', 'adapter USB → ' + b.name + ' (' + port + ')'];
    return { a: core, b, pi, port, ends, wires, baud: 921600, carries: [...b.tasks.map(t => LINK_CARRIES[t]).filter(Boolean), ...(wired(b) && comps.some(c => c.type === 'sensor' && hardwareOwner(C, c) === b) ? ['sensor readings: the topics of the sensors wired to it, as the other board asks for them'] : [])],
      supported: pi && !!link, note: !pi ? 'A link between two microcontrollers is simulated; there is no wiring recipe for it yet.' : !link ? core.name + ' has no UART pins for the link.' : '' };
  });
}
function hardwareBus(C,b) {
  const p = ESP_PROFILES[b.kind], L = boardLinux(b.kind), s = C.wiring && C.wiring.boards && C.wiring.boards[b.id] || {};
  const i2c = p ? p.i2c : L && L.i2c || [2, 3];
  return { sda: i2c[0], scl: i2c[1], brushedHz:20000, escHz: 400, escMin: 1000, escMax: 2000, escStop: 0, escCellsMin: 1, escCellsMax: 8, batteryPin:-1, batteryDivider:11, batteryDivider2:2, fcLinkTx:-1, fcLinkRx:-1,
    ...s };
}
// The flight controller's end of the companion's serial link: UART0 (the chip's fixed pins; shared with the USB port,
// unless the board's USB is the chip's own: its type's firmware.usb), or a UART of its own on pins you pick (fcLinkTx/fcLinkRx; firmware link_uart=TX,RX), so the wires can take
// the shortest way and USB stays free for the console. {tx, rx, own, uart}, or null for a chip without a link profile.
function fcLinkPins(C, core) {
  const p = core && ESP_PROFILES[core.kind]; if (!p) return null;
  const s = hardwareBus(C, core), own = !!p.linkUart && s.fcLinkTx >= 0 && s.fcLinkRx >= 0;
  return own ? { tx: s.fcLinkTx, rx: s.fcLinkRx, own: true, uart: 'UART1' } : { tx: p.link[0], rx: p.link[1], own: false, uart: p.usbOwn ? 'UART0' : 'UART0 (shared with USB)' };
}
function hardwareInputPins(kind) { const p=ESP_PROFILES[kind];return p?[...p.pins,...p.inOnly]:boardGpio(kind); }   // (outputs, and the pins that are only inputs)
// What takes each of a board's pins: [{ pin, name, key }]. joints: its joints' motors' (motor-wiring.js); null: all but those
function hardwarePinClaims(C,comps,b,joints=jointWiring(C,comps,b)) {
  const bus=hardwareBus(C,b),claims=[];
  if(ESP_PROFILES[b.kind]) claims.push({pin:bus.sda,name:'I²C SDA',key:'sda'},{pin:bus.scl,name:'I²C SCL',key:'scl'},{pin:bus.batteryPin,name:'Battery ADC',key:'battery'},{pin:bus.batteryPin2??-1,name:'Second pack ADC',key:'battery2'});
  if(ESP_PROFILES[b.kind]&&b.tasks.includes('core')){const fl=fcLinkPins(C,b);if(fl.own)claims.push({pin:fl.tx,name:'Companion link TX',key:'fcLinkTx'},{pin:fl.rx,name:'Companion link RX',key:'fcLinkRx'});}
  else { const L=boardLinux(b.kind)||{uart:{port:'/dev/serial0',tx:14,rx:15},spi:{sck:11,mosi:10,miso:9,ce:[8,7]}},U=L.uart,P=L.spi;   // (the board's own serial port and SPI pins)
    if(comps.some(c=>sensorOnI2c(c) && hardwareOwner(C,c)===b)) claims.push({pin:bus.sda,name:'I²C SDA',key:'sda'},{pin:bus.scl,name:'I²C SCL',key:'scl'});
    if(b.tasks.includes('nav') && (!bus.linkPort || bus.linkPort===U.port)) claims.push({pin:U.tx,name:'Flight-controller serial TX',key:'linkTx'},{pin:U.rx,name:'Flight-controller serial RX',key:'linkRx'});
    for(const c of comps.filter(c=>c.type==='sensor'&&c.kind==='fix')){const p=hardwarePart(C,c,comps);if(p.board===b.id && p.port===U.port)claims.push({pin:U.tx,name:c.name+' UART TX',key:'gpsTx'+c.id},{pin:U.rx,name:c.name+' UART RX',key:'gpsRx'+c.id});}
    if(b.tasks.includes('nav'))for(const l of linksOn(C)){
      const name=LINK_KINDS[l.kind].label;
      if(l.port===U.port)claims.push({pin:U.tx,name:name+' TX',key:'radioTx',link:l.kind},{pin:U.rx,name:name+' RX',key:'radioRx',link:l.kind});
      if(l.port?.startsWith('/dev/spidev')&&P)[[P.sck,'SCK'],[P.mosi,'MOSI'],[P.miso,'MISO'],[P.ce[l.port.endsWith('.1')?1:0],'CSN'],[l.ce,'CE']].forEach(([pin,n])=>claims.push({pin,name:name+' '+n,key:'radio'+n,link:l.kind}));
    }
  }
  for(const c of comps) {
    if(c.type==='motor') { const p=hardwarePart(C,c,comps);if(p.board===b.id)claims.push({pin:p.pin,name:c.name,key:'part'+c.id}); }
    else if(joints&&joints.parts.has(c.id))claims.push(...jointClaims(C,joints,c));
  }
  if(joints)claims.push(...motorBusClaims(joints));
  if(ESP_PROFILES[b.kind]) for(const c of comps.filter(c=>c.type==='sensor'&&c.kind==='imu')) { const p=hardwarePart(C,c,comps);if(p.board===b.id&&Number.isInteger(p.powerPin)&&p.powerPin>=0)claims.push({pin:p.powerPin,name:c.name+' power',key:'imupow'+c.id}); }
  for(const c of comps.filter(c=>c.type==='sensor')){const own=sensorOwnPins(c);if(!own.length)continue;const p=hardwarePart(C,c,comps);if(p.board!==b.id)continue;   // (a sensor's own GPIO lines: its interrupt, shutdown …)
    for(const P of own){const g=(p.pins||{})[P.name];if(Number.isInteger(g)&&g>=0)claims.push({pin:g,name:c.name+' '+P.name,key:'spin'+c.id+'.'+P.name,role:P.role});}}
  return claims.filter(x=>x.pin>=0);
}
// The GPIOs a sensor's own pin can go to on a board: an input, an output or an analog input (ADC).
function sensorPinChoices(b,role){
  const prof=ESP_PROFILES[b.kind];
  if(role==='adc')return prof?[...prof.adc]:[];
  if(role==='in')return hardwareInputPins(b.kind);
  return prof?[...prof.pins]:boardGpio(b.kind);
}
function hardwarePlan(C, comps, b) {
  const profile = ESP_PROFILES[b.kind], bus = hardwareBus(C,b), errors = [], warnings = [], motors = [], servos = [], sensors = {};
  const servoConfigs=[],motorConfigs=[];
  const devAt = [];
  const core = C.boards.find(x => x.tasks.includes('core'));
  for (const c of comps.filter(x => ['motor','joint','sensor'].includes(x.type))) {
    const p = hardwarePart(C,c,comps);
    if (c.type === 'sensor' && c.kind === 'flow' && p.flowScale != null && !(p.flowScale > 0.05 && p.flowScale < 20)) errors.push(c.name + ': flow scale: 0.05 to 20 (Calibration measures it)');
    if (c.type === 'motor' || c.type === 'joint') {
      if (!core || p.board !== core.id) errors.push(c.name + ': motor/servo output must be on the flight-core board; distributed outputs are not implemented');
      const pulse = c.type === 'joint' && motorTypeOf(c).signal === 'pulse'; if (c.type === 'motor') motors.push(p.pin); else if (pulse) servos.push(p.pin);
      if(c.type==='motor'){const maxDuty=p.maxDuty??100;if(!['pwm','brushed'].includes(p.driver))errors.push(c.name+': unsupported motor driver');if(!Number.isInteger(maxDuty)||maxDuty<1||maxDuty>100)errors.push(c.name+': duty limit must be an integer from 1–100%');motorConfigs.push({driver:p.driver,maxDuty});}
      if(pulse) { const center=p.center??1500,scale=p.usPerRad??(500/(Math.PI/4)); if(!Number.isFinite(center) || center<800 || center>2200 || !Number.isFinite(scale) || Math.abs(scale)<100 || Math.abs(scale)>2000) errors.push(c.name+': invalid servo pulse calibration');servoConfigs.push({center,scale}); }
    } else if (p.board === b.id && !sensorTypeOf(c)) warnings.push(c.name + ': its type (' + sensorTypeId(c) + ') isn\'t installed: left unwired');
    else if (p.board === b.id) {
      if (c.kind === 'dev') {
        const dv = sensorDrivers(c)[p.driver] || {};
        if (typeof dv.code !== 'string') warnings.push(c.name + ': simulation only: the firmware has no driver for it yet (on the drone, s.dev.' + (typeof devName === 'function' ? devName(c.name) : 'its name') + ' stays null)');
        else if (b.id !== core?.id) errors.push(c.name + ': its driver in code runs on the flight controller: wire it to the flight-core board');
        else { if (!(dv.addresses || []).includes(p.address)) errors.push(c.name + ': address is not supported by the chosen driver'); devAt.push([c.name, p.address]); }
      }
      else if (sensors[c.kind]) errors.push(c.name + ': real firmware supports one sensor per kind on this bus');
      if (c.kind !== 'dev') sensors[c.kind] = { ...p, name:c.name, stype:sensorTypeId(c), bus:(sensorTypeOf(c)||{}).bus, matrix: typeof knownMount==='function'?knownMount(c):[1,0,0,0,1,0,0,0,1] };
      if(p.driver==='custom') warnings.push(c.name+': rebuild firmware with this board’s exported custom_sensors.h before installation');
      for(const P of sensorOwnPins(c)){const g=(p.pins||{})[P.name];
        if(Number.isInteger(g)&&g>=0){if(!sensorPinChoices(b,P.role).includes(g))errors.push(c.name+' '+P.name+': GPIO '+g+(P.role==='adc'?' isn\'t an analog input on '+b.name:P.role==='in'?' can\'t read a signal on '+b.name:' can\'t drive a signal on '+b.name));}
        else if(!P.optional)warnings.push(c.name+': its '+P.name+' pin isn\'t wired');}
      if (c.kind === 'tof') {
        if (!tofBoardSupported(b)) errors.push(c.name + ': assign TOF250 to a Raspberry Pi or the flight-core ESP32');
      } else if (c.kind !== 'dev' && sensorOnI2c(c) && b.id !== core?.id) errors.push(c.name + ': this sensor driver runs on the flight-core board');
      if(c.kind==='fix' && (ESP_PROFILES[b.kind] || !b.tasks.includes('nav'))) errors.push(c.name+': real NMEA GPS needs the navigation Pi');
      if (c.kind === 'flow' && p.driver !== 'picam') warnings.push(c.name + ': simulation only: choose Pi camera for a camera on the navigation\'s Pi');
      if (c.kind === 'flow' && p.driver === 'picam') {
        if (!boardLinux(b.kind) || !b.tasks.includes('nav')) errors.push(c.name + ': the Pi camera\'s flow (dfb_flow) runs on the Pi with the navigation');
        const r = Number(p.radPx ?? 0.004), f = Number(p.fps ?? 30);
        if (!(r > 0.0002 && r < 0.05)) errors.push(c.name + ': lens: radians per pixel 0.0002 to 0.05 (0.004 is a start; Calibration puts the readings right)');
        if (!(f >= 5 && f <= 90)) errors.push(c.name + ': frames a second: 5 to 90');
      }
      if (c.kind === 'mag' && p.driver === 'none') warnings.push(c.name + ': simulated compass only; choose HMC5883L or QMC7983 for hardware');
      if(c.kind==='mag' && p.driver!=='none') { for(const [key,dflt] of [['bias','0,0,0'],['scale','1,1,1']]) { const v=String(p[key]||dflt).split(',').map(Number);if(v.length!==3 || v.some(n=>!Number.isFinite(n) || (key==='scale' && (n<0.01 || n>100)))) errors.push(c.name+': invalid compass '+key); } }
      if (c.kind === 'imu' && p.driver === 'lis') warnings.push(c.name + ': LIS3DH has no gyro and cannot arm for flight');
      if (c.kind === 'imu' && p.level != null && p.level !== 'boot' && p.level !== 'off') { const v=String(p.level).split(',').map(Number), D=Math.PI/180; if (v.length!==2 || v.some(n=>!Number.isFinite(n)) || Math.abs(v[0])>180 || Math.abs(v[1])>90 || Math.acos(Math.cos(v[0]*D)*Math.cos(v[1]*D))/D>170) errors.push(c.name+': level trim: roll,pitch in degrees (roll −180…180, pitch −90…90, at most 170° from straight up)'); }
      if (c.kind === 'imu' && Number.isInteger(p.powerPin) && p.powerPin >= 0 && (!profile || !profile.pins.includes(p.powerPin))) errors.push(c.name+': power switch: choose an available output GPIO');
      if (c.kind === 'imu' && p.powerLevel != null && p.powerLevel !== 0 && p.powerLevel !== 1) errors.push(c.name+': power switch: the level that powers it is 1 or 0');
      if (c.kind === 'imu' && p.levelYaw != null && !(Number.isFinite(Number(p.levelYaw)) && Math.abs(Number(p.levelYaw)) <= 180)) errors.push(c.name+': level yaw: degrees, −180…180');
      if (c.kind === 'imu' && p.cal != null && !sensorCalOk(p.cal)) errors.push(c.name+': calibration: numbers out of range (clear it on its card, and calibrate on the drone: the FC lab’s Calibrate IMU)');
    }
  }
  const addresses = new Set();
  for (const [kind, s] of Object.entries(sensors)) if ((s.bus || (sensorType(kind) || {}).bus) === 'i2c') {
    const def = DEVICE_PROFILES[s.stype || kind][s.driver];
    if (!def.addresses.includes(s.address)) errors.push(s.name + ': address is not supported by the chosen driver');
    if (def.id >= 0 && s.address) {
      if (addresses.has(s.address)) errors.push('Two sensors use the same I²C address');
      addresses.add(s.address);
    }
  }
  for (const [name, a] of devAt) {   // (devices with drivers in code: their own addresses, on the same bus)
    if (addresses.has(a)) errors.push(name + ': another sensor uses I²C address 0x' + a.toString(16));
    addresses.add(a);
  }
  const joints = profile && b.tasks.includes('core') ? jointPlan(C, comps, b, motors.length) : null;
  if (joints) {
    errors.push(...joints.errors); warnings.push(...joints.warnings);
    try { checkBoardWiring({...profile,i2c:[bus.sda,bus.scl]},motors.join(','),servos.join(','),motors.length,servos.length); } catch(e) { errors.push(e.message); }
    if (!profile.pins.includes(bus.sda) || !profile.pins.includes(bus.scl) || bus.sda === bus.scl) errors.push('I²C needs two distinct available GPIOs');
    if(bus.batteryPin>=0 && !profile.adc.includes(bus.batteryPin))errors.push('Battery voltage: choose an available ADC1 GPIO');
    if(!Number.isFinite(bus.batteryDivider)||bus.batteryDivider<1||bus.batteryDivider>30)errors.push('Battery voltage: divider ratio must be 1–30');
    if(bus.batteryPin2>=0 && !profile.adc.includes(bus.batteryPin2))errors.push('Second pack voltage: choose an available ADC1 GPIO');
    if(bus.batteryPin2>=0 && (!Number.isFinite(bus.batteryDivider2)||bus.batteryDivider2<1||bus.batteryDivider2>30))errors.push('Second pack voltage: divider ratio must be 1–30');
    { const I = pmonIssues(C, comps, sensors); errors.push(...I.errors); warnings.push(...I.warnings); }
    if (sensors.tof) for (const kind of ['imu', 'baro', 'mag']) {
      const s = sensors[kind];
      if (s && s.address === 0 && DEVICE_PROFILES[s.stype||kind][s.driver].id >= 0 && DEVICE_PROFILES[s.stype||kind][s.driver].addresses.includes(sensors.tof.address)) {
        errors.push(sensors.tof.name + ': I²C address reserved by automatic ' + kind + ' detection');
      }
    }
    if(!Number.isInteger(bus.brushedHz)||bus.brushedHz<1000||bus.brushedHz>30000)errors.push('Brushed PWM frequency must be 1000–30000 Hz');
    if (!Number.isInteger(bus.escHz) || bus.escHz<50 || bus.escHz>490) errors.push('ESC signal frequency: a whole number, 50–490 Hz (it is '+bus.escHz+')');
    else if (!Number.isFinite(bus.escMin) || !Number.isFinite(bus.escMax) || bus.escMin<800 || bus.escMax>2200) errors.push('ESC pulses: start pulse at least 800 µs, full-throttle pulse at most 2200 µs (they are '+bus.escMin+' and '+bus.escMax+')');
    else if (bus.escMax-bus.escMin<500) errors.push('ESC pulses: full throttle needs to be at least 500 µs above the start pulse ('+bus.escMin+'→'+bus.escMax+' is '+(bus.escMax-bus.escMin)+' µs)');
    else if (bus.escMax>1000000/bus.escHz-100) errors.push('ESC pulses: at '+bus.escHz+' Hz the period is '+Math.round(1e6/bus.escHz)+' µs, so the full-throttle pulse can be at most '+Math.floor(1000000/bus.escHz-100)+' µs (it is '+bus.escMax+'): lower the frequency or the pulse');
    if ((bus.fcLinkTx>=0)!==(bus.fcLinkRx>=0)) errors.push('Companion link pins: choose both TX and RX, or neither (UART0)');
    else if (bus.fcLinkTx>=0 && !profile.linkUart) errors.push('Companion link pins: '+profile.label+' has no spare UART; the link stays on the USB port\'s UART0');
    else if (bus.fcLinkTx>=0 && (!profile.pins.includes(bus.fcLinkTx) || !hardwareInputPins(b.kind).includes(bus.fcLinkRx) || bus.fcLinkTx===bus.fcLinkRx)) errors.push('Companion link pins: TX needs a free output GPIO, RX a free input GPIO');
    if (bus.escStop!==0 && (!Number.isInteger(bus.escStop) || bus.escStop<300 || bus.escStop>bus.escMin-100)) errors.push('ESC stop pulse: 0 (none) or 300 µs to 100 µs under the minimum');
    if (!Number.isInteger(bus.escCellsMin) || !Number.isInteger(bus.escCellsMax) || bus.escCellsMin<1 || bus.escCellsMax>14 || bus.escCellsMin>bus.escCellsMax) errors.push('ESC cells: whole numbers, 1–14S, minimum not above maximum');
    else if (motorConfigs.some(m=>m.driver==='pwm') && typeof battCfg==='function') { const P=powerSpec(packType(battCfg()),battCfg()), n=escCells(P); if (n<bus.escCellsMin || n>bus.escCellsMax) warnings.push('The battery is '+(P.cells===n?'':'like ')+n+'S, but '+b.name+'’s ESC configuration takes '+(bus.escCellsMin===bus.escCellsMax?bus.escCellsMin+'S':bus.escCellsMin+'–'+bus.escCellsMax+'S')); }
  }
  const used=new Map();for(const claim of hardwarePinClaims(C,comps,b)){if(used.has(claim.pin))errors.push('GPIO '+claim.pin+': '+used.get(claim.pin)+' and '+claim.name+' overlap');used.set(claim.pin,claim.name);}
  if(typeof boardModel==='function'){const M=boardModel(C,b);if(M){const on=new Set(modelPins(M).map(p=>p.gpio));for(const [pin,name] of used)if(!on.has(pin))warnings.push(name+': GPIO '+pin+' isn\'t on '+b.name+'\'s header ('+M.label+'): pick another pin, or fix the board\'s pinout');}}
  if(b.tasks.includes('core'))for(const c of comps.filter(c=>c.type==='latch'))warnings.push(c.name+': a latch works in the simulator only');
  const ports=new Map();
  if(!profile && b.tasks.includes('nav'))ports.set(bus.linkPort||((boardLinux(b.kind)||{}).uart||{port:'/dev/serial0'}).port,'Flight-controller link');
  if(!profile && b.tasks.includes('nav'))for(const l of linksOn(C))if(l.port){const name=LINK_KINDS[l.kind].label;if(ports.has(l.port))errors.push(name+': '+l.port+' is already used by '+ports.get(l.port));ports.set(l.port,name);}
  for(const c of comps.filter(c=>c.type==='sensor'&&c.kind==='fix')){const p=hardwarePart(C,c,comps);if(p.board===b.id){const port=p.port||'/dev/ttyUSB0';if(ports.has(port))errors.push(c.name+': '+port+' is already used by '+ports.get(port));ports.set(port,c.name);}}
  for(const c of comps.filter(c=>c.type==='sensor'&&c.kind==='fix')){const p=hardwarePart(C,c,comps);if(p.board===b.id && p.port && !/^\/[A-Za-z0-9_./-]+$/.test(p.port))errors.push(c.name+': use a serial device path such as /dev/ttyUSB0');}
  if(bus.linkPort && !/^\/[A-Za-z0-9_./-]+$/.test(bus.linkPort))errors.push('Flight-controller link: use a serial device path such as /dev/serial0');
  const pmonLine = profile && b.tasks.includes('core') ? pmonSetting(C, comps) : null;
  return {bus,motors,motorConfigs,servos,servoConfigs,joints,sensors,pmonLine,errors:[...new Set(errors)],warnings:[...new Set(warnings)]};
}
// What a link needs wired on the drone's Pi (Ground → Links has its settings): on its board's serial port and SPI pins
// (the navigation's board unless another is given)
function linkWiringRow(l, b = typeof boardOf === 'function' ? boardOf('nav') : null) {
  const K=LINK_KINDS[l.kind],L=b&&boardLinux(b.kind)||{},U=L.uart,P=L.spi,uart=!!U&&l.port===U.port,spi=!!P&&!!l.port?.startsWith('/dev/spidev');
  return {pinKeys:uart?['radioTx','radioRx']:spi?['radioSCK','radioMOSI','radioMISO','radioCSN','radioCE']:[],
    device:K.label,connection:l.broker?'Broker '+l.broker:!l.port?'No wiring':uart?'GPIO '+U.tx+' (TX), GPIO '+U.rx+' (RX)':spi?'GPIO '+P.sck+' (SCK), '+P.mosi+' (MOSI), '+P.miso+' (MISO), '+P.ce[l.port.endsWith('.1')?1:0]+' (CSN), '+l.ce+' (CE)':l.port+(/^\/dev\/(serial|spidev)/.test(l.port)?'':' · USB'),note:K.wire};
}
// An IMU calibration as Tuning → Calibration saves it (wiring.parts[imu].cal): three numbers each, in the ranges
// the firmware takes (config.c acc_bias, acc_scale, gyro_bias).
const sensorCalOk = k => !!k && [['accBias', x => Math.abs(x) <= 4], ['accScale', x => x > 0.7 && x < 1.4], ['gyroBias', x => Math.abs(x) <= 0.35]]
  .every(([f, ok]) => Array.isArray(k[f]) && k[f].length === 3 && k[f].every(x => Number.isFinite(x) && ok(x)));
// The flight board's settings lines (runner/fc/esp32/main/config.c hw_set): what is wired where. The ESP32 runs the
// runtime alone (docs/fc-runtime.md), so nothing here says how to fly: no radio, level, mode or pack voltage (the
// project's program has those); the firmware answers those keys "not used any more".
function hardwareSettings(plan) {
  const csv=values=>values.map(v=>Number(Number(v).toFixed(6))).join(',');
  const {bus,motors,servos,sensors,motorConfigs,joints}=plan;
  const lines=[...JOINT_CLEARS,'tof=-1','servos=','motors=','battery=-1',...(bus.fcLinkTx>=0||bus.fcLinkReset?['link_uart=-1']:[]),'imu=-1,0','baro=-1,0','mag=-1,0','i2c='+bus.sda+','+bus.scl,'motors='+motors.join(','),'servos='+servos.join(','),'esc_hz=50','esc_us='+bus.escMin+','+bus.escMax+(bus.escStop>0?','+bus.escStop:''),'esc_hz='+bus.escHz];
  lines.push('motor_driver='+motorConfigs.map(m=>m.driver==='brushed'?1:0).join(','),'motor_max='+motorConfigs.map(m=>m.maxDuty).join(','),'brushed_hz='+(joints?joints.pwmHz:bus.brushedHz));   // (no faster than a bridge's chip takes)
  if(bus.batteryPin>=0)lines.push('battery='+bus.batteryPin+','+bus.batteryDivider);
  // a second pack's voltage (flight firmware with wiring version 15): only once set, so a design without one still installs on older firmware
  if(bus.batteryPin2>=0)lines.push('battery2='+bus.batteryPin2+','+bus.batteryDivider2);else if(bus.batteryPin2===-1)lines.push('battery2=-1');
  // the power monitor (flight firmware with wiring version 18): only once set, as battery2=
  if(plan.pmonLine)lines.push(plan.pmonLine);
  if(bus.fcLinkTx>=0 && bus.fcLinkRx>=0)lines.push('link_uart='+bus.fcLinkTx+','+bus.fcLinkRx);
  for (const kind of ['imu','baro','mag']) { const s=sensors[kind], def=s && DEVICE_PROFILES[s.stype||kind][s.driver]; lines.push(kind+'='+(def ? def.id : -1)+','+(s ? s.address : 0)); }
  if (sensors.tof) lines.push('tof=' + sensors.tof.address);
  if(plan.servoConfigs.length) lines.push('servo_center='+csv(plan.servoConfigs.map(s=>s.center)),'servo_us_per_rad='+csv(plan.servoConfigs.map(s=>s.scale)));
  // the IMU's supply on a GPIO (wiring version 19): only once set, so a design without one still installs on older firmware
  if(sensors.imu && Number.isInteger(sensors.imu.powerPin)) lines.push(sensors.imu.powerPin>=0?'imu_power='+sensors.imu.powerPin+(sensors.imu.powerLevel===0?',0':''):'imu_power=-1');
  // the IMU's calibration (wiring version 20; Tuning → Calibration): only once measured, so a design without one still installs on older firmware
  if(sensors.imu && sensorCalOk(sensors.imu.cal)) lines.push('acc_bias='+csv(sensors.imu.cal.accBias),'acc_scale='+csv(sensors.imu.cal.accScale),'gyro_bias='+csv(sensors.imu.cal.gyroBias));
  if(joints) lines.push(...jointSettings(joints));
  const mag=sensors.mag;if(mag) lines.push('mag_matrix='+csv(mag.matrix),'mag_bias='+csv(String(mag.bias||'0,0,0').split(',')),'mag_scale='+csv(String(mag.scale||'1,1,1').split(',')));
  return lines;
}
// What a board's answer to one of these lines says is wrong, or null: { says, needs (what an older firmware can't do yet, if
// that's all) }. Every design clears what it doesn't use; a firmware from before that has nothing to clear.
const WIRING_CLEARS = { tof: 'tof=-1', ...Object.fromEntries(JOINT_CLEARS.map(l => [l.split('=')[0], l])) };
const WIRING_NEEDS = { tof: 'TOF250 needs', drives: 'Motors on a bridge or a bus need', enc_counts: 'Encoders need', servo_stop: 'Servos that hold or let go need', servo_bus: 'A servo bus needs', can: 'A CAN bus needs' };
function wiringRefusal(lines, says) {
  if (/^(set |saved)/.test(says)) return null;
  const key = (/^unknown setting (\w+)$/.exec(says) || [])[1], mine = lines.filter(l => l.startsWith(key + '='));
  if (WIRING_CLEARS[key] && mine.length && mine.every(l => l === WIRING_CLEARS[key])) return null;
  const what = WIRING_NEEDS[key] || (/^drive_/.test(key) ? WIRING_NEEDS.drives : /^enc_/.test(key) ? WIRING_NEEDS.enc_counts : '');
  return { says, needs: what && what + ' updated flight firmware' };
}
const partWiring = c => hardwarePart(computers(),c,cfg.comps);
const boardWiringPlan = b => hardwarePlan(computers(),cfg.comps,b);
function editWiring(mutator,key) {
  const C=JSON.parse(JSON.stringify(computers())); C.wiring ||= {parts:{},boards:{}}; C.wiring.parts ||= {}; C.wiring.boards ||= {};
  mutator(C.wiring); cfg.computers=fixComputers(C); undoKey='wiring:'+key; doReset(); save(); renderComputers(true);
  if(typeof renderComps==='function')renderComps();   // (a motor's card says where it is wired, and its chip decides what there is to set)
}
// The boards a part can be wired to, and wiring it: a board's id, 'off' (to none), 'auto' (to whichever does the job it is for)
// (its pins stay behind: a motor's and a servo's is to be chosen there, a joint's others are picked for it)
const pinsGo=q=>{for(const k of ['pin','pinB','pinC','encA','encB'])delete q[k];return q;};
const partBoards=(C,c)=>c.type==='sensor'&&c.kind==='tof'?C.boards.filter(b=>b===hardwareOwner(C,c)||tofBoardSupported(b)):C.boards;
function partToBoard(c,v){
  editWiring(w=>{const q={...w.parts[c.id]};pinsGo(q);if(v==='auto')delete q.board;else{q.board=v==='off'?null:Number(v);if(c.type!=='sensor')q.pin=-1;}w.parts[c.id]=q;},c.id);
}
function use10Dof(b) {
  const C=JSON.parse(JSON.stringify(computers())); C.wiring ||= {parts:{},boards:{}}; C.wiring.parts ||= {};
  const defs={imu:['mpu',0x68],baro:['bmp180',0x77],mag:['hmc',0x1e]};
  for(const [kind,[driver,address]] of Object.entries(defs)) {
    let c=sensorsOf(kind)[0]; if(!c) { c=mkSensor(kind,SENSOR_KINDS[kind],0,0,0.01); cfg.comps.push(c); }
    C.wiring.parts[c.id]={board:b.id,driver,address};
    c.pos=[0,0,0.01]; c.mount=[0,0,0]; c.known=true;
  }
  cfg.computers=fixComputers(C); undoKey='wiring:10dof'; structural(); doReset(); renderComputers(true);
}
if(typeof module!=='undefined') module.exports={PMON_CHIPS,powerMonitor,sourceGauges,sourceReadBy,pmonChannelOf,pmonIssues,pmonSetting,sourceLoads,DEVICE_PROFILES,hardwareOwner,hardwarePart,hardwareBus,hardwarePlan,hardwareSettings,batteryParts,batteryWired,boardSupply,powerIssues,dividerResistors,PACK_FEEDS,packFeeds,motorPack,mainPack,packSpec,boardPack,sensedPack2,powerSources,sourceSpec,powerConsumers,consumerSource,boardSupplyOf,boardWatts,packOwn,packKept,syncMainPack};

// Read-only connection list derived from the same saved assignments as Install.
function hardwareOverview(C, comps) {
  const core=C.boards.find(b=>b.tasks.includes('core'));
  const groups=C.boards.map(b=>({id:b.id,name:b.name,kind:b.kind,rows:[]})),unassigned=[];
  {   // power first: what feeds everything else
    const bats=batteryParts(comps),g={id:'power',name:'Power',kind:'',rows:[]},srcs=powerSources(C,comps),ks=powerConsumers(C,comps);
    for(const s of srcs){
      if(!sourceOn(C,s)){g.rows.push({device:s.name,connection:'Not connected',note:'Unplugged: it powers nothing'});continue;}
      const what=consumersSay(ks.filter(k=>(consumerSource(C,comps,k.key)||{}).id===s.id));
      g.rows.push({device:s.name,connection:'+ / − → '+(what.length?what.join(', '):'nothing'),note:sourceLabel(C,s,comps)+' · '+(srcs.length>1?'its − joins the common ground':'Share GND with every board')+(s.kind==='battery'?'':' · off the drone')});
    }
    if(srcs.some(s=>sourceOn(C,s)))for(const b of C.boards){const S=boardSupplyOf(C,b,comps);g.rows.push({device:b.name+' supply',connection:S.kind==='board'?(S.from?S.from.name+'\'s 5 V pin':'choose a board'):supplyOf(S.kind).label+(S.src&&srcs.length>1?' ('+S.src.name+')':''),note:(S.auto?'automatic for its source · ':'')+boardWatts(C,b)+' W at 5 V'});}
    if(!bats.length)g.rows.push({device:'Battery',connection:'None on the drone',note:'Nothing powers it: add a battery in Airframe'});
    else if(!bats.some(c=>batteryWired(C,c)))g.rows.push({device:'Power',connection:'No battery connected',note:'The drone doesn\'t turn on'});
    groups.unshift(g);
  }
  const pin=n=>Number.isInteger(n)&&n>=0?'GPIO '+n:'Not connected';
  const jrows=new Map(),jointsOf=b=>jrows.get(b.id)||jrows.set(b.id,jointRows(C,comps,b)).get(b.id);
  const jointRow=(r,b)=>({device:r.device,connection:r.pins.length?r.pins.map(q=>pin(q.pin)+(q.role==='in'?' ← ':' → ')+q.line).join('; '):r.how,pinKeys:r.pins.map(q=>q.key),
    note:(r.pins.some(q=>q.pin<0)?'Choose a GPIO':r.note)+(b.id===core?.id?'':' · Hardware assignment unsupported')});
  for(const c of comps.filter(c=>['motor','joint','sensor'].includes(c.type))){
    const p=hardwarePart(C,c,comps),b=hardwareOwner(C,c),row={device:c.name,connection:'',note:''};
    if(!b){row.connection='No board';row.note='Disconnected or task has no board';unassigned.push(row);continue;}
    const bus=hardwareBus(C,b),esp=ESP_PROFILES[b.kind];
    if(c.type==='joint'){
      for(const r of jointsOf(b).filter(r=>r.c===c))groups.find(g=>g.id===b.id).rows.push(jointRow(r,b));
      continue;
    }
    if(c.type==='motor'){
      row.pinKeys=['part'+c.id];
      row.connection=pin(p.pin)+' → '+(p.driver==='brushed'?'MOSFET gate':'ESC signal');
      row.note=p.driver==='brushed'?boardPwmHz(C,comps,b)+' Hz duty PWM · limit '+(p.maxDuty??100)+'%':escSummary(bus);
      if(p.pin<0)row.note='Choose a GPIO';
      if(b.id!==core?.id)row.note+=' · Hardware assignment unsupported';
    }else if(sensorOnI2c(c)){
      row.pinKeys=['sda','scl'];
      row.connection=pin(bus.sda)+' → SDA; '+pin(bus.scl)+' → SCL';
      row.note=(sensorDrivers(c)[p.driver]?.label||p.driver)+' · '+(p.address?'address 0x'+p.address.toString(16):'auto address');
      if (c.kind === 'tof' ? !tofBoardSupported(b) : !esp || b.id !== core?.id || p.driver === 'none') row.note += ' · Hardware driver unsupported';
    }else if(c.kind==='fix'){
      const port=p.port||'/dev/ttyUSB0',U=(boardLinux(b.kind)||{}).uart;row.connection=U&&port===U.port?'GPIO '+U.rx+' (RX) ← GPS TX; GPIO '+U.tx+' (TX) → GPS RX':port+' · USB adapter RX ← GPS TX';
      row.note='NMEA serial · GPS RX optional';if(esp||!b.tasks.includes('nav'))row.note+=' · Hardware assignment unsupported';
    }else{row.connection='No physical connection';row.note='Simulation only · driver not implemented';}
    groups.find(g=>g.id===b.id).rows.push(row);
  }
  for(const b of C.boards){
    const g=groups.find(g=>g.id===b.id),bus=hardwareBus(C,b),esp=ESP_PROFILES[b.kind];
    for(const r of jointsOf(b).filter(r=>!r.c))g.rows.push(jointRow(r,b));
    if(esp&&b.id===core?.id&&(bus.batteryPin2>=0||batteryParts(comps).length>1)){const P2=sensedPack2(C,comps);g.rows.push({pinKeys:['battery2'],device:(P2?P2.name:'Second pack')+' voltage',connection:pin(bus.batteryPin2??-1)+(bus.batteryPin2>=0?' ← resistor divider midpoint':''),note:bus.batteryPin2>=0?'Divider ratio '+bus.batteryDivider2+' · divider GND → board GND · reported only':'Optional ADC input for the second pack'});}
    if(esp&&b.id===core?.id){const M=powerMonitor(C,comps);if(M){   // the power monitor: on the sensors' bus, a channel per source
      const chip=M.def.label.replace(/ \(.*/,''),hex='0x'+M.address.toString(16);
      g.rows.push({pinKeys:['sda','scl'],device:'Power monitor ('+chip+')',connection:pin(bus.sda)+' → SDA; '+pin(bus.scl)+' → SCL; 3.3 V → VS; GND → GND',note:'I²C address '+hex+pmonPin(M.def,M.address)+' · shared with the sensors'});
      for(const ch of M.channels)if(ch.src){const what=powerConsumers(C,comps).filter(k=>{const s=consumerSource(C,comps,k.key);return s&&s.id===ch.src.id;}).map(k=>k.name);
        g.rows.push({device:chip+' channel '+(ch.k+1)+' · '+ch.src.name,connection:M.def.shuntV?ch.src.name+' + → IN+; IN− → '+(what.length?what.length>3?what.length+' consumers':what.join(', '):'what it powers')+' +':ch.src.name+' → channel '+(ch.k+1),note:(M.def.shuntV?'Shunt '+(+(ch.shunt*1000).toPrecision(3))+' mΩ · reads up to '+ch.maxA.toFixed(1)+' A · ':'')+'its − stays on the common ground'});}
    }}
    if(esp&&b.id===core?.id)g.rows.push({pinKeys:['battery'],device:'Battery voltage',connection:pin(bus.batteryPin)+(bus.batteryPin>=0?' ← resistor divider midpoint':''),note:bus.batteryPin>=0?'Divider ratio '+bus.batteryDivider+' · divider GND → board GND':'Optional ADC input'});
    const U=(boardLinux(b.kind)||{}).uart;
    if(U){   // a Linux board: its serial port to the flight controller
      const port=bus.linkPort||U.port,fl=fcLinkPins(C,core),link=fl&&[fl.tx,fl.rx];
      g.rows.push({pinBoard:core?.id,pinKeys:['fcLinkTx','fcLinkRx'],device:'Link to '+(core?.name||'flight controller'),connection:port===U.port&&link?'GPIO '+U.tx+' (TX) → '+core.name+' GPIO '+link[1]+' (RX); GPIO '+U.rx+' (RX) ← '+core.name+' GPIO '+link[0]+' (TX)':port+' · serial link',note:!core?'No flight-core board':port===U.port&&!link?'Target UART pins unavailable':port===U.port?'Share board GND':'USB serial adapter; no Pi GPIO'});
      if(core&&link)groups.find(x=>x.id===core.id).rows.push({pinKeys:['fcLinkTx','fcLinkRx'],device:'Link to '+b.name,connection:port===U.port?'GPIO '+link[1]+' (RX) ← '+b.name+' GPIO '+U.tx+' (TX); GPIO '+link[0]+' (TX) → '+b.name+' GPIO '+U.rx+' (RX)':'GPIO '+link[1]+' (RX) ← USB adapter TX; GPIO '+link[0]+' (TX) → USB adapter RX',note:port===U.port?fl.uart+' · share board GND':'Pi '+port+' · USB-to-UART adapter · share GND'});
    }else if(esp&&b.id!==core?.id&&b.tasks.length)g.rows.push({device:'Flight-controller link',connection:'Hardware routing not implemented',note:'Inter-board link is simulated; no supported wiring recipe'});
    if(U&&b.tasks.includes('nav'))for(const l of linksOn(C))g.rows.push(linkWiringRow(l,b));
  }
  if(C.ground)groups.push({id:'ground',name:C.ground.name,kind:C.ground.kind,rows:linksOn(C).map(l=>({device:LINK_KINDS[l.kind].label,connection:l.ground||'This computer\'s Wi-Fi',note:l.ground?LINK_KINDS[l.kind].wire:''}))});
  return {groups,unassigned};
}
