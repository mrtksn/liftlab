'use strict';
// Board, sensor, motor, latch, wheel, power, radio and material types (docs/types.md): what a computer, a sensor, a motor or a battery is, as data and code. The built-ins
// ship in defaults/types/ and are written exactly as a user's own are; nothing about a particular device lives in
// LiftLab's code. Types come in layers, later ones over earlier ones: built-in, the user's library, the open design's own
// (a shared design brings the types it uses). The tables the rest of LiftLab reads (BOARD_KINDS, ESP_PROFILES, BENCH_BODY,
// SENSOR_KINDS, SENSOR_MASS, FIX_QUALITY, DEVICE_PROFILES) are views of the merged types: the same objects always,
// refilled in place when a layer changes.
//
// A sensor part keeps its type's id in stype, or none for a built-in (whose id is its kind, so designs saved before types
// need nothing). Its kind is the quantity it measures, which says where its readings go: imu, mag, baro, fix, flow, tof.
const TYPE_TABLES = [['board', 'boards'], ['sensor', 'sensors'], ['motor', 'motors'], ['latch', 'latches'], ['wheel', 'wheels'], ['power', 'power'], ['radio', 'radios'], ['material', 'materials']];   // what a definition is of, and its table
const typeTables = f => Object.fromEntries(TYPE_TABLES.map(([, k]) => [k, f ? f(k) : {}]));
const TYPES_SHIPPED = (typeof LL_DEFAULTS !== 'undefined' ? LL_DEFAULTS : require('./defaults-data.js')).types;
const SENSOR_QUANTITIES = ['imu', 'mag', 'baro', 'fix', 'flow', 'tof', 'dev'];   // (dev: a device with outputs of its own, from its model)
// What a model of a built-in quantity returns (its readings fill that quantity's place: sensors.js readSensors), and
// what a model may sense: the simulator's probes (sensor-models.js), or a world field (field:<name>).
const KIND_OUTPUTS = { imu: [['gyro', 3], ['accel', 3]], mag: [['mag', 3]], baro: [['alt', 1]], tof: [['range', 1]], flow: [['flow', 2], ['q', 1], ['range', 1]], fix: [['p', 3], ['v', 3]] };
const KIND_OPTIONAL = { flow: [['zoom', 1]] };   // and may return: how fast the picture grows [1/s]
const PROBE_NAMES = ['motion', 'vibration', 'magnetic', 'motorField', 'pressure', 'position', 'ray', 'flow', 'air', 'power'];
const OUT_NAME = /^[A-Za-z][A-Za-z0-9_]{0,23}$/;
// A sensor type's outputs: [[name, size]…]: its quantity's, or its own (a dev's).
const typeOutputs = t => t.kind === 'dev' ? Object.entries(t.outputs || {}).map(([k, o]) => [k, (o && o.size) || 1]) : KIND_OUTPUTS[t.kind] || [];
const TYPE_LAYERS = { builtin: TYPES_SHIPPED, library: typeTables(), design: typeTables() };
const TYPE_VIEWS = { boardKinds: {}, espProfiles: {}, benchBody: {}, sensorKinds: {}, sensorMass: {}, deviceProfiles: {}, fixQuality: {}, monitors: {}, radios: {} };
const typesTable = name => TYPE_VIEWS[name];

// An address list: numbers, and 'a-b' for every address from a to b, in order, each once (the first is the default).
function expandAddresses(list) {
  const out = [];
  for (const x of list || []) {
    if (typeof x === 'string') { const [a, b] = x.split('-').map(Number); for (let i = a; i <= b; i++) if (!out.includes(i)) out.push(i); }
    else if (!out.includes(x)) out.push(x);
  }
  return out;
}
// Such a list as people write it, 0x40–0x43, 0x48, and back (null: it isn't one)
const addressText = list => (list || []).map(x => String(x).split('-').map(a => '0x' + (+a).toString(16)).join('–')).join(', ');
function addressParse(text) {
  const out = text.trim().replace(/\s*[–-]\s*/g, '-').split(/[\s,]+/).filter(Boolean).map(x => {
    const p = x.split('-'), a = p.map(Number); return p.length > 2 || p.includes('') || !a.every(Number.isInteger) || a[0] > a[a.length - 1] ? null : a.length > 1 ? a.join('-') : a[0];
  });
  return out.length && !out.includes(null) ? out : null;
}
function typesMerged() {
  const m = typeTables();
  for (const L of Object.values(TYPE_LAYERS)) for (const k in m) Object.assign(m[k], L[k] || {});
  return m;
}
let TYPES = typesMerged();
const boardType = kind => TYPES.boards[kind] || null;
const sensorType = id => TYPES.sensors[id] || null;
const sensorTypeId = c => c.stype || c.kind;
const sensorTypeOf = c => sensorType(sensorTypeId(c));
// A motor's or a joint's type: its own (mtype), or, for a motor saved before motors had types, the one its wiring says:
// on an ESC, or on a MOSFET. A part whose type isn't installed runs as LiftLab's own of that sort.
const motorType = id => TYPES.motors[id] || null;
const motorTypeDefault = c => c.type === 'joint' ? 'servo' : typeof computers === 'function' && computers().wiring?.parts?.[c.id]?.driver === 'brushed' ? 'brushed' : 'brushless';
const motorTypeId = c => c.mtype || motorTypeDefault(c);
const motorTypeOf = c => motorType(motorTypeId(c)) || motorType(motorTypeDefault(c));
// A power source's type: a battery's is among its settings (type; a LiPo unless they say), a supply's is what its design
// calls it (kind). One that isn't installed runs as LiftLab's own of that sort.
const powerType = id => TYPES.power[id] || null;
const powerTypeOr = (id, or) => { const T = powerType(id), D = powerType(or); return T && T.kind === D.kind ? T : D; };
const packType = x => powerTypeOr(x && x.type, 'lipo');
const supplyType = kind => powerTypeOr(kind, 'bench');
const converterType = id => { const T = powerType(id); return T && T.kind === 'converter' ? T : null; };   // (what makes a board's 5 V: null, not one)
const converterTypes = () => Object.values(TYPES.power).filter(T => T.kind === 'converter');
// A latch's type (ltype; LiftLab's hook unless it says), a wheel's (wtype; a tyre). A radio's: a link's kind
const latchTypeId = c => c.ltype && TYPES.latches[c.ltype] ? c.ltype : 'hook';
const latchTypeOf = c => TYPES.latches[latchTypeId(c)];
const wheelTypeId = c => c.wtype && TYPES.wheels[c.wtype] ? c.wtype : 'tyre';
const wheelTypeOf = c => TYPES.wheels[wheelTypeId(c)];
const radioType = id => TYPES.radios[id] || null;
// What a board can do, from its type: its Linux side (dfb_pi, the header's GPIOs, the serial port, the camera) or null;
// its loop rate; the GPIOs it has.
const boardLinux = kind => (boardType(kind) || {}).linux || null;
const boardLoopHz = kind => (boardType(kind) || {}).loopHz || 1000;
function boardGpio(kind) {
  const t = boardType(kind); if (!t) return [];
  return t.pins ? [...new Set([...t.pins.out, ...(t.pins.inOnly || [])])].sort((a, b) => a - b) : t.linux ? t.linux.gpio.slice() : [];
}
// The I²C sensors: their driver runs on a board's I²C bus (the firmware's or the Pi's).
const sensorOnI2c = c => c.type === 'sensor' && (sensorTypeOf(c) || {}).bus === 'i2c';

// What a shipped board with the same chip says of it, for a board type from before a fact was asked for
const chipFacts = chip => (Object.values(TYPES_SHIPPED.boards).find(t => t.firmware && t.firmware.chip === chip) || { firmware: {} }).firmware;

let typesRev = 0;   // counts their changes (a view of them is drawn again)
function typesRebuild() {
  TYPES = typesMerged(); typesRev++;
  for (const v of Object.values(TYPE_VIEWS)) for (const k of Object.keys(v)) delete v[k];
  for (const [id, t] of Object.entries(TYPES.boards)) {
    TYPE_VIEWS.boardKinds[id] = { label: t.label, note: t.note || '', mcu: !!t.mcu, ...(t.groundOnly ? { groundOnly: true } : {}), ...(t.watts != null ? { watts: t.watts } : {}), ...(t.depthTime > 0 ? { depthTime: t.depthTime } : {}), loopHz: t.loopHz || 1000 };
    if (t.firmware && t.pins) {
      const f = t.firmware, p = t.pins;
      TYPE_VIEWS.espProfiles[id] = { chip: f.chip, chipName: f.chipName, label: t.label, imageId: f.imageId, boot: f.boot, outputs: f.outputs, rate: t.loopHz || 1000,
        encoders: f.encoders ?? chipFacts(f.chip).encoders ?? 0, can: f.can ?? chipFacts(f.chip).can ?? false,
        motors: p.motors, servos: p.servos, i2c: p.i2c, link: p.uart0, linkUart: !!f.linkUart, usbOwn: f.usb === 'own', pins: p.out, inOnly: p.inOnly || [], adc: p.adc };
    }
    const b = t.body || {};
    TYPE_VIEWS.benchBody[id] = { size: b.size || [0.05, 0.03, 0.01], mass: b.mass ?? 0.01, plate: b.color || '#22303f', ...(b.fixedSize ? { fixedSize: true } : {}), ...(b.zeroCamera ? { zeroCamera: true } : {}), ...(b.bareChip ? { bareChip: true } : {}) };
  }
  for (const [id, t] of Object.entries(TYPES.sensors)) {
    TYPE_VIEWS.sensorKinds[id] = t.label;
    TYPE_VIEWS.sensorMass[id] = t.mass;
    TYPE_VIEWS.deviceProfiles[id] = Object.fromEntries(Object.entries(t.drivers || {}).map(([k, d]) => [k, { ...d, ...(typeof d.code === 'string' ? { id: 4 } : {}), addresses: expandAddresses(d.addresses) }]));   // (in code: the firmware's driver 4)
  }
  for (const [id, t] of Object.entries(TYPES.power)) if (t.kind === 'monitor' && t.bus === 'i2c') TYPE_VIEWS.monitors[id] = { label: t.label, channels: t.channels, shuntV: t.shuntV, maxV: t.maxV, fields: t.fields,
    params: t.params, drivers: Object.fromEntries(Object.entries(t.drivers || {}).map(([k, d]) => [k, { ...d, id: typeof d.code === 'string' ? 1 : d.id || 0, addresses: expandAddresses(d.addresses) }])) };   // (id: the firmware's chip number for it; 1: in code)
  for (const [id, t] of Object.entries(TYPES.radios)) TYPE_VIEWS.radios[id] = { label: t.label, wire: t.wire || '', ...(t.ends ? { ends: t.ends } : {}), settings: (t.fields || []).filter(f => f.choices).map(f => ({ key: f.path ? f.path[0] : f.id, label: f.label, options: f.choices })) };
  const fix = TYPES.sensors.fix;
  if (fix && fix.presets) for (const [k, p] of Object.entries(fix.presets.choices)) TYPE_VIEWS.fixQuality[k] = { label: p.label, ...p.values };
}

// A type's calibrations (cal-protocol.js): a built-in procedure's id, or its own, built from the standard controls.
const CAL_CONTROLS = ['text', 'steps', 'reading', 'measure', 'value', 'clear', 'custom'];
const CAL_NAME = /^[A-Za-z][\w]{0,31}$/;
// A type's calibrations' problems (types.js typeErrors).
function calErrors(list) {
  const e = []; if (list == null) return e;
  if (!Array.isArray(list)) return ['calibrations: a list'];
  for (const x of list) {
    if (typeof x === 'string') { if (!/^[a-z][a-z0-9-]{0,31}$/.test(x)) e.push('calibrations: ' + x + ' is not a procedure id'); continue; }
    if (!x || !CAL_NAME.test(x.id || '')) { e.push('calibrations: each needs an id'); continue; }
    const at = 'calibrations.' + x.id + ': ';
    if (typeof x.label !== 'string' || !x.label.trim()) e.push(at + 'label');
    if (!Array.isArray(x.controls) || !x.controls.length) { e.push(at + 'controls'); continue; }
    for (const k of x.controls) {
      if (!k || !CAL_CONTROLS.includes(k.type)) { e.push(at + 'control types: ' + CAL_CONTROLS.join(', ')); continue; }
      if ((k.type === 'measure' || k.type === 'value') && !CAL_NAME.test(k.into || k.name || '')) e.push(at + k.type + ' needs the name of the value it keeps (into)');
      if (k.type === 'measure' && !(k.seconds > 0 && k.seconds <= 120)) e.push(at + 'measure: seconds, up to 120');
      if (k.type === 'measure' && k.stat && !['mean', 'std', 'min', 'max', 'range'].includes(k.stat)) e.push(at + 'measure: stat is mean, std, min, max or range');
      if (k.type === 'custom' && (typeof k.html !== 'string' && typeof k.js !== 'string' || (k.html || '').length + (k.js || '').length > 65536)) e.push(at + 'custom: html and js, 64 KB at most');
    }
  }
  return e;
}

// A sensor's pins: what each does. Its bus and supply pins follow the board's (the I²C pair, the serial port, the 3.3 V
// and ground rails); a pin to a GPIO of its own (an interrupt, a shutdown or chip-select line, an analog output) is wired
// on its card.
const PIN_NAME = /^[A-Za-z][A-Za-z0-9_]{0,11}$/;
const PIN_ROLES = { power: '3.3 V supply', ground: 'ground', sda: 'I²C data', scl: 'I²C clock', tx: 'serial out', rx: 'serial in', csi: 'camera ribbon',
  in: 'signal to the board (a GPIO input)', out: 'signal from the board (a GPIO output)', adc: 'analog output (an ADC input)' };
const PIN_OWN = ['in', 'out', 'adc'];
const sensorOwnPins = c => ((sensorTypeOf(c) || {}).pins || []).filter(p => PIN_OWN.includes(p.role));
// A type's settings on its part's card (fields): each names one of its params
function fieldErrors(t, num) {
  if (!Array.isArray(t.fields)) return ['fields: the settings its card shows'];
  const e = [];
  for (const f of t.fields) {
    if (!f || typeof f.id !== 'string' || !/^[A-Za-z][\w]{0,31}$/.test(f.id)) { e.push('fields: each needs an id'); continue; }
    if (f.check) continue;
    if (f.choices) { if (!Array.isArray(f.choices) || !f.choices.length) e.push('fields.' + f.id + ': choices'); continue; }
    if (!Array.isArray(f.path) || !(f.path[0] in (t.params || {}))) e.push('fields.' + f.id + ': path names one of params');
    if (!(num(f.min, -1e9, 1e9) && num(f.max, f.min, 1e9))) e.push('fields.' + f.id + ': min and max');
  }
  return e;
}
// A definition's problems (empty: it can be used). The checks are what the code relies on; docs/types.md has the format.
const TYPE_ID = /^[a-z][a-z0-9-]{0,31}$/;
function typeErrors(what, t) {
  const e = [], num = (v, lo, hi) => typeof v === 'number' && Number.isFinite(v) && v >= lo && v <= hi;
  const ints = (a, lo, hi) => Array.isArray(a) && a.every(x => Number.isInteger(x) && x >= lo && x <= hi);
  if (!t || typeof t !== 'object') return ['not a definition'];
  if (!TYPE_ID.test(t.id || '')) e.push('id: lowercase letters, digits and -, starting with a letter, at most 32');
  if (typeof t.label !== 'string' || !t.label.trim() || t.label.length > 40) e.push('label: 1 to 40 characters');
  const body = t.body || {};
  if (what !== 'motor' && body.size && !(Array.isArray(body.size) && body.size.length === 3 && body.size.every(v => num(v, 0.001, 1)))) e.push('body.size: three sizes, 1 mm to 1 m');
  if (what === 'board') {
    if (typeof t.mcu !== 'boolean') e.push('mcu: true for a microcontroller, false for a Linux computer');
    if (t.loopHz != null && !num(t.loopHz, 50, 8000)) e.push('loopHz: 50 to 8000');
    if (t.watts != null && !num(t.watts, 0, 50)) e.push('watts: 0 to 50');
    if (t.depthTime != null && !num(t.depthTime, 0, 600)) e.push('depthTime: how long the depth of one picture takes it, 0 to 600 s');
    if (t.firmware) {
      const f = t.firmware, p = t.pins || {};
      if (!['esp32', 'esp32s3', 'esp32c3'].includes(f.chip)) e.push('firmware.chip: esp32, esp32s3 or esp32c3 (the chips LiftLab has firmware for)');
      if (f.usb != null && !['uart0', 'own'].includes(f.usb)) e.push('firmware.usb: uart0 (a USB-to-UART chip on UART0) or own (the chip\'s own USB)');
      if (!Number.isInteger(f.outputs) || f.outputs < 1 || f.outputs > 16) e.push('firmware.outputs: 1 to 16');
      if (f.encoders != null && !(Number.isInteger(f.encoders) && f.encoders >= 0 && f.encoders <= (chipFacts(f.chip).encoders ?? 0))) e.push('firmware.encoders: how many it can count, up to its chip\'s ' + (chipFacts(f.chip).encoders ?? 0));
      if (f.can != null && typeof f.can !== 'boolean') e.push('firmware.can: true with a CAN controller');
      for (const k of ['out', 'adc', 'motors', 'servos']) if (!ints(p[k], 0, 48)) e.push('pins.' + k + ': GPIO numbers');
      if (!ints(p.i2c, 0, 48) || p.i2c.length !== 2) e.push('pins.i2c: SDA and SCL');
      if (!ints(p.uart0, 0, 48) || p.uart0.length !== 2) e.push('pins.uart0: TX and RX');
    }
    if (t.linux && !ints(t.linux.gpio, 0, 64)) e.push('linux.gpio: GPIO numbers');
    if (typeof t.headers === 'string') { if (typeof (TYPES_SHIPPED.boards[t.headers] || {}).headers !== 'object') e.push('headers: its pinouts, or the id of a built-in board with the same ones'); }
    else for (const [id, m] of Object.entries(t.headers || {})) {
      if (!TYPE_ID.test(id)) e.push('headers.' + id + ': lowercase letters, digits and -');
      if (!m || typeof m !== 'object') e.push('headers.' + id + ': { label, layout, top, hold, cols }');
      else if (typeof boardModelErrors === 'function') e.push(...boardModelErrors(m).map(x => 'headers.' + id + ': ' + x));   // (board-pinouts.js)
    }
    if (t.mcu && !t.firmware) e.push('a microcontroller needs firmware (its chip and pins)');
  } else if (what === 'motor') {
    if (!num(t.mass, 0.0001, 100)) e.push('mass: 0.1 g to 100 kg');
    if (!t.params || typeof t.params !== 'object') e.push('params: its settings and their starting values (null: LiftLab\'s estimate)');
    e.push(...fieldErrors(t, num));
    if (typeof motorTypeErrors === 'function') e.push(...motorTypeErrors(t));   // (what it drives and is driven by, its code: motor-models.js)
  } else if (what === 'power' || what === 'latch' || what === 'wheel' || what === 'radio') {
    if (!t.params || typeof t.params !== 'object') return [...e, 'params: its settings and their starting values'];
    if ((what === 'latch' || what === 'wheel') && !num(t.mass, 0.0001, 100)) e.push('mass: 0.1 g to 100 kg');
    e.push(...fieldErrors(t, num));
    const more = what === 'power' ? typeof powerTypeErrors === 'function' && powerTypeErrors : what === 'latch' ? typeof latchTypeErrors === 'function' && latchTypeErrors : what === 'wheel' ? typeof wheelTypeErrors === 'function' && wheelTypeErrors : typeof radioTypeErrors === 'function' && radioTypeErrors;
    if (more) e.push(...more(t));   // (what it is and its code: power-models.js, cargo.js, wheels.js, link.js)
  } else if (what === 'material') {
    if (!t.params || typeof t.params !== 'object') return [...e, 'params: its settings and their starting values'];
    e.push(...fieldErrors(t, num)); if (typeof materialTypeErrors === 'function') e.push(...materialTypeErrors(t));   // (its code: materials.js)
  } else {
    if (!SENSOR_QUANTITIES.includes(t.kind)) e.push('kind: what it measures, one of ' + SENSOR_QUANTITIES.join(', '));
    if (!num(t.mass, 0.0001, 1)) e.push('mass: 0.1 g to 1 kg');
    if (!['i2c', 'serial', 'camera', 'none'].includes(t.bus)) e.push('bus: i2c, serial, camera or none');
    if (!['core', 'nav'].includes(t.board)) e.push('board: core or nav, the job whose board it is wired to at first');
    if (!t.params || typeof t.params !== 'object') e.push('params: its settings and their starting values');
    else if (!num(t.params.rate, 0.1, 10000)) e.push('params.rate: samples a second');
    e.push(...fieldErrors(t, num));
    if (!t.drivers || !Object.keys(t.drivers).length) e.push('drivers: at least one (one with id −1 is simulation only)');
    if (t.probes != null && (!Array.isArray(t.probes) || t.probes.some(p => !(PROBE_NAMES.includes(p) || /^field:[A-Za-z][A-Za-z0-9_]{0,23}$/.test(p)))))
      e.push('probes: a list of ' + PROBE_NAMES.join(', ') + ' and field:<name>');
    if (t.kind === 'dev') {
      const o = t.outputs;
      if (!o || typeof o !== 'object' || !Object.keys(o).length) e.push('outputs: what it gives, { name: { unit, size } }');
      else for (const [k, v] of Object.entries(o)) {
        if (!OUT_NAME.test(k)) e.push('outputs.' + k + ': a plain name');
        if (!v || typeof v !== 'object' || (v.size != null && ![1, 2, 3].includes(v.size))) e.push('outputs.' + k + ': size 1, 2 or 3');
      }
      if (typeof t.model !== 'string') e.push('model: a device of its own needs a model (rn code: model(st, p, params, dt))');
    }
    if (t.model != null) {
      if (typeof t.model !== 'string' || t.model.length > 20000) e.push('model: rn code, up to 20000 characters');
      else if (typeof sensorModelErrors === 'function') e.push(...sensorModelErrors(t));
    }
    if (typeof sensorDriverErrors === 'function') e.push(...sensorDriverErrors(t));
    if (t.pins != null) {
      if (!Array.isArray(t.pins)) e.push('pins: a list');
      else { const seen = new Set(); for (const p of t.pins) {
        if (!p || !PIN_NAME.test(p.name || '')) { e.push('pins: each needs a name (letters, digits, _; up to 12)'); continue; }
        if (seen.has(p.name)) e.push('pins.' + p.name + ': named twice'); seen.add(p.name);
        if (!Object.hasOwn(PIN_ROLES, p.role)) e.push('pins.' + p.name + ': role is one of ' + Object.keys(PIN_ROLES).join(', '));
      } }
    }
  }
  e.push(...calErrors(t.calibrations));
  return e;
}
// Put a layer's types in (library or design) and rebuild the views. Types with problems are left out: { ok, errors }.
function typesSetLayer(layer, defs) {
  if (layer === 'builtin' || !TYPE_LAYERS[layer]) throw new Error('No such type layer: ' + layer);
  const L = typeTables(), errors = [];
  for (const [what, k] of TYPE_TABLES) for (const t of Object.values((defs && defs[k]) || {})) {
    const e = typeErrors(what, t);
    if (e.length) errors.push((t && t.label || t && t.id || what) + ': ' + e.join('; '));
    else if (TYPES_SHIPPED[k][t.id]) errors.push(t.label + ': ' + t.id + ' is a built-in type\'s id');
    else L[k][t.id] = JSON.parse(JSON.stringify(t));
  }
  TYPE_LAYERS[layer] = L; typesRebuild();
  return { ok: !errors.length, errors };
}
typesRebuild();

// A design's own types: what it brought (a shared design, a file), kept for the session so a drone that uses one keeps
// it while another is selected. Types already installed (built-in or in the library) aren't added.
function typesAddDesign(defs) {
  const L = TYPE_LAYERS.design, add = typeTables(k => ({ ...L[k] }));
  let n = 0;
  for (const k in add) for (const [id, t] of Object.entries((defs && defs[k]) || {})) if (!TYPES_SHIPPED[k][id] && !TYPE_LAYERS.library[k][id]) { add[k][id] = t; n++; }
  return n ? typesSetLayer('design', add) : { ok: true, errors: [] };
}
// A device's code that fails as it runs (its model, its driver, its chip in the simulator) says why in the console: once, and
// again for another reason, or after it went well for a while. st[key] keeps why; '' there: it goes well.
function deviceFails(st, key, what, name, why) {
  const plain = why.replace(/[\d.]+/g, ''), on = key + 'Said', last = st[on], still = !!st[key]; st[key] = why;
  if (last && last.plain === plain && (still || S.t - last.t < 5)) return;   // (a number in it that changes is no other reason)
  st[on] = { plain, t: S.t }; globalThis.liftlabConsole?.write('error', what, name + ': ' + why);
}
// The types a drone uses that aren't built in, as a design carries them (computers.types), table by table, or null.
// battery: its Battery settings, for one whose pack is no part of it. frame: its frame, for what that and its arms are made of.
function typesUsedBy(C, comps, battery, frame) {
  const out = typeTables(), take = (k, id) => { if (id && !TYPES_SHIPPED[k][id] && TYPES[k][id]) out[k][id] = TYPES[k][id]; };
  for (const b of [...((C && C.boards) || []), ...(C && C.ground ? [C.ground] : [])]) take('boards', b.kind);
  for (const c of comps || []) if (c.type === 'sensor') take('sensors', c.stype); else if (c.type === 'motor' || c.type === 'joint') take('motors', c.mtype); else if (c.type === 'latch') take('latches', c.ltype); else if (c.type === 'wheel') take('wheels', c.wtype); else if (c.pack) take('power', c.pack.type);
  for (const x of [frame, frame && frame.arms, ...(comps || []).flatMap(c => [c, c.pad])]) if (x && x.material) take('materials', x.material.type);
  for (const s of (C && C.wiring && C.wiring.sources) || []) take('power', s && s.kind);
  for (const b of Object.values((C && C.wiring && C.wiring.boards) || {})) for (const k of ['pmonChip', 'batteryGauge', 'batteryGauge2', 'supply']) take('power', b && b[k]);
  for (const k of ['type', 'gauge', 'bec']) take('power', battery && battery[k]);
  for (const l of (C && C.links) || []) if (l && l.on) take('radios', l.kind);
  return Object.values(out).some(x => Object.keys(x).length) ? JSON.parse(JSON.stringify(out)) : null;
}
// Where a type comes from: 'builtin', 'library' (the user's, kept in this browser) or 'design' (only in a design).
const typeSource = (k, id) => TYPES_SHIPPED[k][id] ? 'builtin' : TYPE_LAYERS.library[k][id] ? 'library' : TYPE_LAYERS.design[k][id] ? 'design' : null;
// The user's library, kept in this browser's storage (read at start, before any design, so its parts find their types).
const TYPE_LIBRARY_KEY = 'liftlab-type-library';
function typeLibrarySave(k, t) {
  const L = typeTables(x => ({ ...TYPE_LAYERS.library[x] }));
  L[k][t.id] = t;
  const r = typesSetLayer('library', L);
  if (r.ok) try { localStorage.setItem(TYPE_LIBRARY_KEY, JSON.stringify(TYPE_LAYERS.library)); } catch (e) {}
  return r;
}
// Taking a type out of the library: one the design in use needs (used) stays with it, as a design type.
function typeLibraryRemove(k, id, used) {
  const t = TYPE_LAYERS.library[k][id]; if (!t) return;
  const L = typeTables(x => ({ ...TYPE_LAYERS.library[x] }));
  delete L[k][id]; typesSetLayer('library', L);
  if (used) typesSetLayer('design', { ...TYPE_LAYERS.design, [k]: { ...TYPE_LAYERS.design[k], [id]: t } });
  try { localStorage.setItem(TYPE_LIBRARY_KEY, JSON.stringify(TYPE_LAYERS.library)); } catch (e) {}
}
if (typeof localStorage !== 'undefined') try { const saved = JSON.parse(localStorage.getItem(TYPE_LIBRARY_KEY) || 'null'); if (saved) typesSetLayer('library', saved); } catch (e) {}

if (typeof module !== 'undefined') module.exports = { KIND_OUTPUTS, PROBE_NAMES, typeOutputs, PIN_ROLES, PIN_OWN, sensorOwnPins, TYPE_LAYERS, typesAddDesign, typesUsedBy, typeSource, typeLibrarySave, typeLibraryRemove, TYPES_SHIPPED, SENSOR_QUANTITIES, typesTable, typesSetLayer, typeErrors, addressText, addressParse, converterType, latchTypeOf, radioType, boardType, sensorType, sensorTypeId, sensorTypeOf, motorType, motorTypeId, motorTypeOf, powerType, packType, supplyType, TYPE_TABLES, boardLinux, boardLoopHz, boardGpio, sensorOnI2c, expandAddresses };
