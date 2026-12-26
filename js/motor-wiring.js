'use strict';
// How the joints' motors are wired to the board that drives them (docs/hardware-wiring.md): each one's pins, its bridge's
// chip, its encoder, the buses; what's wrong with that; and the settings lines that tell the ESP32 (config.c: drives=,
// enc_counts=, servo_stop=, servo_bus=, can=). Propeller motors, a servo's pulses and the rest of a board: hardware.js.
//
// wiring.parts[a joint's id]: pin, pinB, pinC (a servo's signal; a bridge's inputs, in its chip's order), encA, encB (its
// encoder's two signals), driver (its bridge's chip: one of its type's drivers). A bus is its board's, wiring.boards[id]:
// servoRx, servoTx, servoDir (turns an RS-485 adapter round; −1: none), servoBaud; canRx, canTx, canBaud [bit/s].

const JOINT_PINS = ['pin', 'pinB', 'pinC'], JOINT_STOPS = ['zero', 'hold', 'off'];   // (config.c drive_a=, drive_b=, drive_c=; drive_stop= 0, 1, 2)
const JOINTS_MOST = { servos: 8, drives: 12, outputs: 16 };                          // (hw.h HW_MAX_SERVOS, HW_MAX_DRIVES, HW_MAX_OUTPUTS)
const MOTOR_BUS_PINS = { serial: { name: 'Servo bus', baud: 'servoBaud', pins: [['servoRx', 'RX', 'in'], ['servoTx', 'TX', 'out']] },
  can: { name: 'CAN bus', baud: 'canBaud', pins: [['canRx', 'RX', 'in'], ['canTx', 'TX', 'out']] } };
const CAN_BAUDS = [125e3, 250e3, 500e3, 1e6];

/* ── pins ── */
// The pins a joint's motor takes: [{ key (in its wiring), line (what it is called, '' for a servo's one), role: out | in }]
function motorPins(c, C) {
  const T = motorTypeOf(c), lines = T.signal === 'pulse' ? [''] : T.signal === 'pwm' ? ['PWM'] : T.signal === 'bridge' ? BRIDGE_INPUTS[motorChip(c, T, C).inputs].lines : [];
  return [...lines.map((line, i) => ({ key: JOINT_PINS[i], line, role: 'out' })),
    ...(motorCounts(c, T, C) > 0 ? [{ key: 'encA', line: 'encoder A', role: 'in' }, { key: 'encB', line: 'encoder B', role: 'in' }] : [])];
}
// The pins of board b's joints and of their buses, as chosen or picked here (−1: none left):
// { parts: Map(joint's id → { pin, pinB, … }), buses: Set(serial, can), bus: { servoRx, … } }.
// A pin you haven't chosen goes by the design's order: a servo gets the board's next servo pin, the others its other pins,
// an encoder first those that only listen. So it stays where it is when something is added after it, or another pin is
// chosen; only when that pin itself is chosen for something else does it move, to the next free one.
function jointWiring(C, comps, b) {
  const P = ESP_PROFILES[b.kind], S = hardwareBus(C, b), all = comps.filter(c => c.type === 'joint'), pulses = all.filter(c => motorTypeOf(c).signal === 'pulse');
  const W = { parts: new Map(), buses: new Set(), bus: {} }, needs = [];
  const need = (at, key, role, own, fixed) => { if (P || own >= 0) needs.push({ at, key, role, own: own >= 0 ? own : null, fixed: fixed != null, home: fixed }); else at[key] = -1; };
  for (const c of all) {
    if (hardwareOwner(C, c)?.id !== b.id) continue;
    const w = motorWire(c, C), at = {}, T = motorTypeOf(c), B = MOTOR_BUS_PINS[T.signal], servo = T.signal === 'pulse' ? P?.servos[pulses.indexOf(c)] : null; W.parts.set(c.id, at);
    for (const { key, role } of motorPins(c, C)) {
      if (T.signal === 'pulse' && key === 'pin' && w.pin < 0) at.pin = -1;   // (moved to this board: its pin is still to be chosen)
      else need(at, key, role, w[key], key === 'pin' ? servo : null);
    }
    if (!B || W.buses.has(T.signal)) continue;
    W.buses.add(T.signal); for (const [key] of B.pins) need(W.bus, key, 'out', S[key]);   // (RX too: it wants a pull-up, which the pins that only listen haven't)
    if (T.signal === 'serial') W.bus.servoDir = S.servoDir >= 0 ? S.servoDir : -1;
  }
  if (!needs.length) return W;
  // where each would be if none had been chosen
  const M = P && typeof boardModel === 'function' ? boardModel(C, b) : null, there = M && new Set(modelPins(M).map(p => p.gpio)), fits = g => !P.i2c.includes(g) && (!there || there.has(g));
  const props = comps.filter(c => c.type === 'motor').length, outs = P ? [...P.pins.filter(g => !P.motors.includes(g) && !P.servos.includes(g)), ...P.motors.slice(props).reverse(), ...P.servos.slice().reverse(), ...P.motors.slice(0, props)].filter(fits) : [];
  const ins = P ? [...P.inOnly.filter(fits), ...outs] : [], pool = n => n.role === 'in' ? ins : outs, homes = new Set(needs.filter(n => n.fixed).map(n => n.home));
  for (const n of needs) if (!n.fixed) { n.home = pool(n).find(g => !homes.has(g)) ?? null; if (n.home != null) homes.add(n.home); }
  // and where they are, clear of what is
  const taken = new Set(hardwarePinClaims(C, comps, b, null).map(x => x.pin)); if (W.bus.servoDir >= 0) taken.add(W.bus.servoDir);
  for (const n of needs) if (n.own != null) taken.add(n.own);
  const held = new Set(needs.filter(n => n.own == null && n.home != null && (n.fixed || !taken.has(n.home))).map(n => n.home));
  for (const n of needs) {
    n.at[n.key] = n.own ?? (held.has(n.home) ? n.home : pool(n).find(g => !taken.has(g) && !held.has(g))) ?? -1;
    if (n.own == null) held.add(n.at[n.key]);
  }
  return W;
}
// What they take of the board's pins, a joint's (c) and the buses' (hardware.js hardwarePinClaims)
const jointKey = (id, key) => 'part' + id + (key === 'pin' ? '' : '.' + key);
const jointClaims = (C, W, c) => motorPins(c, C).map(q => ({ pin: W.parts.get(c.id)[q.key], name: c.name + (q.line ? ' ' + q.line : ''), key: jointKey(c.id, q.key), part: c.id, line: q.line, role: q.role }));
const motorBusClaims = W => [...W.buses].flatMap(k => { const B = MOTOR_BUS_PINS[k];
  return [...B.pins.map(([key, line, role]) => ({ pin: W.bus[key], name: B.name + ' ' + line, key, bus: k, line, role })), ...(k === 'serial' ? [{ pin: W.bus.servoDir, name: B.name + ' direction', key: 'servoDir', bus: k, line: 'direction', role: 'out' }] : [])]; });

// How fast a board's bridges and MOSFETs switch: as its wiring says, and no faster than one of its joints' chips takes
const boardPwmHz = (C, comps, b) => Math.min(hardwareBus(C, b).brushedHz, ...comps.filter(c => c.type === 'joint' && hardwareOwner(C, c)?.id === b.id).map(c => (motorChip(c, motorTypeOf(c), C) || {}).pwmHz || Infinity));

/* ── in words, for the lists and the drawings ── */
const chipName = chip => chip.short || chip.label;
const baudName = v => v >= 1e6 ? +(v / 1e6).toFixed(2) + ' Mbit/s' : +(v / 1000).toFixed(1) + ' kbit/s';
// What one of a joint's pins is, by its claim: 'servo signal', 'DRV8833 IN1', 'encoder A'
function jointSignal(C, c, line) { const T = motorTypeOf(c), chip = motorChip(c, T, C); return !line ? 'servo signal' : line.startsWith('encoder') ? line : (chip ? chipName(chip) : 'MOSFET') + ' ' + line; }
const busJoints = (C, comps, b, kind) => comps.filter(c => c.type === 'joint' && motorTypeOf(c).signal === kind && hardwareOwner(C, c)?.id === b.id);
// Everything wired to board b for its joints: each one's wires, its encoder's, then the buses':
// [{ c (null: a bus), device, pins: [{ pin, line, role, key }], how, note }]
function jointRows(C, comps, b) {
  const W = jointWiring(C, comps, b), S = hardwareBus(C, b), rows = [], hz = boardPwmHz(C, comps, b), names = L => L.map(q => q.line).join(', ');
  for (const c of comps) {
    if (!W.parts.has(c.id)) continue;
    const T = motorTypeOf(c), L = jointClaims(C, W, c), out = L.filter(q => q.role === 'out'), enc = L.filter(q => q.role === 'in'), chip = motorChip(c, T, C), B = MOTOR_BUS_PINS[T.signal];
    if (B) rows.push({ c, device: c.name, pins: [], how: `${B.name}, ID ${motorSetting(c, 'busId', T, C)}`, note: T.label });
    else if (T.signal === 'pulse') rows.push({ c, device: c.name, pins: out.map(q => ({ ...q, line: 'servo signal' })), how: 'Servo', note: '50 Hz PWM' });
    else { const name = chip ? chipName(chip) : 'MOSFET'; rows.push({ c, device: c.name, pins: out, how: `${name}: ${names(out)}`, note: `${name} · ${hz} Hz PWM` }); }
    if (enc.length) rows.push({ c, device: c.name + ' encoder', pins: enc.map(q => ({ ...q, line: q.line.slice(8) })), how: 'Encoder: A, B', note: `${+motorCounts(c, T, C).toPrecision(7)} counts a turn` + (enc.some(q => (ESP_PROFILES[b.kind]?.inOnly || []).includes(q.pin)) ? ' · no pull-ups on these pins: it needs its own' : '') });
  }
  const claims = motorBusClaims(W);
  for (const k of W.buses) {
    const pins = claims.filter(q => q.bus === k && (q.key !== 'servoDir' || q.pin >= 0)), rate = baudName(motorBaud(b, k, busJoints(C, comps, b, k), C));
    rows.push({ c: null, device: MOTOR_BUS_PINS[k].name, pins, how: names(pins), note: rate + (k === 'can' ? ' · through a 3.3 V CAN transceiver, 120 Ω at both ends' : S.servoDir >= 0 ? ' · through a transceiver the direction pin turns round' : ' · through a servo adapter: one wire to the motors') });
  }
  return rows;
}
// One joint's wiring for its row and its card: { ok, text, facts [[name, value]…] }. short: what a pin is called there
function jointWired(C, comps, c, short = p => 'GPIO ' + p) {
  const b = hardwareOwner(C, c); if (!b) return { ok: false, text: 'no board', facts: [] };
  const T = motorTypeOf(c), chip = motorChip(c, T, C), B = MOTOR_BUS_PINS[T.signal], at = jointWiring(C, comps, b).parts.get(c.id), L = motorPins(c, C), id = B && motorSetting(c, 'busId', T, C);
  const pins = role => L.filter(q => q.role === role).map(q => at[q.key]), said = P => P.some(p => p < 0) ? 'choose a pin' : P.map(short).join(', '), out = pins('out'), enc = pins('in'), ok = !L.some(q => at[q.key] < 0);
  if (B) return { ok, text: `${B.name}, ID ${id}`, facts: [['Bus', B.name], ['ID', String(id)]] };
  return { ok, text: (chip ? chipName(chip) + ' · ' : '') + said(out), facts: [[out.length > 1 ? 'Pins' : 'Signal', said(out)], ['Driver', T.signal === 'pulse' ? 'PWM servo' : chip ? chipName(chip) : 'MOSFET'], ...(enc.length ? [['Encoder', said(enc)]] : [])] };
}
// One claim as a board's drawing says it: { text, kind }
function jointUse(C, comps, b, cl) {
  const to = cl.role === 'in' ? ' ← ' : ' → ';
  if (cl.bus) return { text: cl.name + to + busJoints(C, comps, b, cl.bus).map(c => c.name).join(', '), kind: { TX: 'tx', RX: 'rx' }[cl.line] || 'signal' };
  const c = comps.find(c => c.id === cl.part), s = jointSignal(C, c, cl.line); return { text: s[0].toUpperCase() + s.slice(1) + to + c.name, kind: cl.role === 'in' ? 'signal' : 'pwm' };
}

/* ── the plan ── */
// What a board's joints need set on it, and what's wrong with that: { W, drives, encoders, stops (its servos'), serial, can,
// pwmHz, errors, warnings }. motors: how many propeller motors it drives.
function jointPlan(C, comps, b, motors = 0) {
  const P = ESP_PROFILES[b.kind], W = jointWiring(C, comps, b), J = { W, drives: [], encoders: [], stops: [], serial: null, can: null, pwmHz: boardPwmHz(C, comps, b), errors: [], warnings: [] };
  const mine = comps.filter(c => W.parts.has(c.id)), bad = s => J.errors.push(s); let pwm = motors;
  for (const c of mine) {
    const T = motorTypeOf(c), at = W.parts.get(c.id), chip = motorChip(c, T, C), I = chip && BRIDGE_INPUTS[chip.inputs], counts = motorCounts(c, T, C), stop = JOINT_STOPS.indexOf(motorStop(c, T, C));
    for (const { key, line, role } of motorPins(c, C)) if (line) {
      if (at[key] < 0) bad(`${c.name}: no pin left for its ${line}`);
      else if (!(role === 'in' ? hardwareInputPins(b.kind) : P.pins).includes(at[key])) bad(`${c.name} ${line}: GPIO ${at[key]} can't ${role === 'in' ? 'read' : 'drive'} a signal on ${b.name}`);
    }
    if (T.signal === 'pulse') { J.stops.push(stop); pwm++; }
    else {
      const x = motorCommand(c, T, C), brakes = k => !(k in T.params) || motorSetting(c, k, T, C) > 0;
      J.drives.push({ c, kind: I ? I.kind : T.signal === 'pwm' ? BRIDGE_INPUTS.pwm.kind : MOT_BUS[T.signal], pins: JOINT_PINS.map(k => at[k] ?? -1), lo: x.lo, hi: x.hi, stop, brake: (brakes('brakes') ? 1 : 0) | (brakes('brakesAt0') ? 2 : 0) });
      pwm += I ? I.pwm : T.signal === 'pwm' ? 1 : 0;
      powerChecks(C, comps, c, T, chip, x, J);
    }
    if (counts > 0) J.encoders.push({ c, a: at.encA, b: at.encB, counts });
  }
  for (const k of W.buses) J[k] = motorBusPlan(C, b, k, mine.filter(c => motorTypeOf(c).signal === k), W, J);
  if (J.stops.length > JOINTS_MOST.servos) bad(`${b.name}: ${J.stops.length} servos; it drives ${JOINTS_MOST.servos}`);
  if (J.drives.length > JOINTS_MOST.drives) bad(`${b.name}: ${J.drives.length} motors on bridges and buses; it drives ${JOINTS_MOST.drives}`);
  if (J.drives.length && motors + J.stops.length + J.drives.length > JOINTS_MOST.outputs) bad(`${b.name}: ${motors + J.stops.length + J.drives.length} motors and servos; it drives ${JOINTS_MOST.outputs}`);
  if (J.drives.length && pwm > P.outputs) bad(`${b.name}: its motors, servos and bridges need ${pwm} PWM outputs; ${P.label} has ${P.outputs}`);
  if (J.encoders.length > P.encoders) bad(`${b.name}: ${J.encoders.length} encoders; ${P.label} counts ${P.encoders || 'none'}`);
  return J;
}
// A motor and its bridge's chip against each other and against what they run on (x: its command, a duty's most included)
function powerChecks(C, comps, c, T, chip, x, J) {
  const set = k => k in T.params ? motorSetting(c, k, T, C) : 0, src = consumerSource(C, comps, 'motor:' + c.id), V = src && sourceSpec(C, src, comps), made = T.supply ? 0 : set('volts');
  if (made > 0 && V) {
    const most = (V.vmax - set('drop')) * (x.unit === 'duty' ? x.hi : 1);
    if (most > 1.35 * made) J.warnings.push(`${c.name} is made for ${made} V; ${src.name} gives it up to ${most.toFixed(1)} V`);
    else if (most < 0.5 * made) J.warnings.push(`${c.name} is made for ${made} V; ${src.name} gives it ${most.toFixed(1)} V at most`);
  }
  if (!chip) return;
  const name = chipName(chip), amps = T.amps ? set(T.amps) : 0;
  if (chip.amps && amps > chip.amps) J.warnings.push(`${c.name} takes ${+amps.toFixed(2)} A when it stalls; its ${name} carries ${chip.amps} A`);
  if (!chip.supply || !V) return;
  if (V.vmax > chip.supply[1] + 0.05) J.errors.push(`${c.name}: ${src.name} gives up to ${V.vmax.toFixed(1)} V; its ${name} takes ${chip.supply[1]} V`);
  else if (V.vmin < chip.supply[0] - 0.05) J.warnings.push(`${c.name}: ${src.name} falls to ${V.vmin.toFixed(1)} V; its ${name} needs ${chip.supply[0]} V`);
}
// A bus with its motors (list)
function motorBusPlan(C, b, kind, list, W, J) {
  const P = ESP_PROFILES[b.kind], S = hardwareBus(C, b), B = MOTOR_BUS_PINS[kind], baud = motorBaud(b, kind, list, C), at = Object.fromEntries(B.pins.map(([key, line]) => [line, W.bus[key]])), seen = new Map();
  if (kind === 'can' && !P.can) J.errors.push(`${b.name} has no CAN`);
  for (const [key, line, role] of B.pins) {
    if (W.bus[key] < 0) J.errors.push(`${B.name}: no pin left for its ${line}`);
    else if (!(role === 'in' ? hardwareInputPins(b.kind) : P.pins).includes(W.bus[key])) J.errors.push(`${B.name} ${line}: GPIO ${W.bus[key]} can't ${role === 'in' ? 'read' : 'drive'} a signal on ${b.name}`);
  }
  if (kind === 'serial' && W.bus.servoDir >= 0 && !P.pins.includes(W.bus.servoDir)) J.errors.push(`${B.name} direction: GPIO ${W.bus.servoDir} can't drive a signal on ${b.name}`);
  if (kind === 'can' ? !CAN_BAUDS.includes(baud) : !(baud >= 9600 && baud <= 4e6)) J.errors.push(`${B.name}: ${kind === 'can' ? '125, 250, 500 or 1000 kbit/s' : '9600 to 4000000 bit/s'}`);
  for (const c of list) {
    const T = motorTypeOf(c), id = motorSetting(c, 'busId', T, C), who = (kind === 'can' ? motorTypeId(c) + ' ' : '') + id;   // (on CAN, types tell each other's frames apart)
    if (seen.has(who)) J.errors.push(`${seen.get(who)} and ${c.name} are both number ${id} on the ${B.name}: give one another`); else seen.set(who, c.name);
  }
  if (!S[B.baud]) { const other = list.find(c => motorTypeOf(c).baud && motorTypeOf(c).baud !== baud); if (other) J.warnings.push(`${B.name}: ${list[0].name} comes set to ${baud} bit/s, ${other.name} to ${motorTypeOf(other).baud}. Set them to one speed, and the bus to it.`); }
  return { tx: at.TX, rx: at.RX, dir: kind === 'serial' ? W.bus.servoDir : -1, baud };
}

/* ── the ESP32's settings lines ── */
// First what clears it all, so nothing of another design stays. Then a drive is looked at once it has a kind, an encoder
// once it has counts, and a bus comes before what is on it: so in this order.
const JOINT_CLEARS = ['drives=', 'enc_counts=', 'servo_stop=', 'servo_bus=-1', 'can=-1'];
function jointSettings(J) {
  const D = J.drives, E = J.encoders, num = v => +(+v.toPrecision(5)).toFixed(6), L = (key, list, on = list.length) => on ? [key + '=' + list.join(',')] : [];
  return [...JOINT_PINS.flatMap((k, i) => L('drive_' + 'abc'[i], D.map(d => d.pins[i]), D.some(d => d.pins[i] >= 0))),
    ...L('drive_lo', D.map(d => num(d.lo))), ...L('drive_hi', D.map(d => num(d.hi))), ...L('drive_stop', D.map(d => d.stop)), ...L('drive_brake', D.map(d => d.brake)),
    ...L('enc_a', E.map(e => e.a)), ...L('enc_b', E.map(e => e.b)), ...L('servo_stop', J.stops, J.stops.some(Boolean)),
    ...(J.serial ? [`servo_bus=${J.serial.tx},${J.serial.rx},${J.serial.dir},${J.serial.baud}`] : []), ...(J.can ? [`can=${J.can.tx},${J.can.rx},${J.can.baud / 1000}`] : []),
    ...L('drives', D.map(d => d.kind)), ...L('enc_counts', E.map(e => +e.counts.toPrecision(7)))];
}
if (typeof module !== 'undefined') module.exports = { motorPins, jointWiring, jointPlan, jointSettings };
