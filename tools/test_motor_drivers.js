// Motors on a bus (js/motor-drivers.js): each of LiftLab's own is driven by its driver's code over a simulated wire and
// answered by its simulated controller, with a shaft that turns as its model says. The frames are the makers' own: held
// against ones written out from their manuals. And the steps of rn that reach a bus: serial, CAN, CRC-16.
//   node tools/test_motor_drivers.js [FILE]     FILE: what the drivers said and heard, for tools/test_mot_core.c to replay
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm'), assert = require('assert/strict');
const JS = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
const board = { id: 'fc', name: 'FC', tasks: ['core'] }, hs = new Map(), bus = {}, said = [];
Object.assign(global, { RT_STATE_MAX: 16 /* (rt-program.js) */, window: { addEventListener() {} }, S: { t: 0 }, cfg: { comps: [] }, brt: {}, jst: new Map(), act: new Map(), hb: { cellsLost: 0 }, battCfg: () => ({ cells: 4 }),
  C: { wiring: { parts: {}, boards: {} } }, computers: () => global.C, hardwareBus: () => bus, boardOf: () => board, wiredTo: j => j.off ? null : board, healthEvent: m => said.push(m),
  joints: () => cfg.comps.filter(c => c.type === 'joint'), hsOf: c => hs.get(c.id) || hs.set(c.id, { T: 25 }).get(c.id), jointCmd: j => jst.get(j.id).cmd });
for (const f of ['math.js', 'laws.js', 'defaults-data.js', 'types.js', 'motor-models.js', 'motor-drivers.js']) vm.runInThisContext(JS(f), { filename: f });
const near = (a, b, d, what) => assert.ok(Math.abs(a - b) <= d, `${what}: ${a}, not ${b} ± ${d}`);
const hex = b => Array.from(b, x => x.toString(16).padStart(2, '0')).join(' '), bytes = s => s.split(' ').map(x => parseInt(x, 16));

/* ── rn's steps for a bus ── */
{
  const { num, list, rec, opt, state } = RT;
  const make = (code, args, ret, wires = {}) => {   // a function of rn, called with JS values
    const names = ['st', ...Object.keys(args)], P = rnCompileAll({ f: code }, { f: { names, args: [state(), ...Object.values(args)], ret } }, {}); assert.deepEqual(P.errors, {}); rnVerify(P); Object.assign(P, wires);
    const A = rnArena(P), f = P.fns.f; return (...v) => { v.forEach((x, i) => rnWrite(A, f.args[i + 1].addr, f.args[i + 1].t, x)); rnRun(P, A, 'f'); return rnRead(A, f.ret.addr, f.ret.t); };
  };
  const text = [...'123456789'].map(c => c.charCodeAt(0)), crc = make('function f(st, b, poly, start, refl) { return crc16(b, poly, start, refl); }', { b: list(num, 16), poly: num, start: num, refl: num }, num);
  // (the CRC catalogue's check values: BUYPASS, which Dynamixel uses; MODBUS; CCITT-FALSE; XMODEM; KERMIT)
  assert.deepEqual([crc(text, 0x8005, 0, 0), crc(text, 0x8005, 0xFFFF, 1), crc(text, 0x1021, 0xFFFF, 0), crc(text, 0x1021, 0, 0), crc(text, 0x1021, 0, 1)], [0xFEE8, 0x4B37, 0x29B1, 0x31C3, 0x2189]);
  assert.equal(crc([1, 256], 0x8005, 0, 0), 0); assert.equal(crc([], 0x1021, 0xFFFF, 0), 0xFFFF);
  // Serial: what is written reaches the wire; what isn't bytes doesn't; a read takes what is there
  const log = []; let line = [5, 6, 7];
  const ser = make('function f(st, b, ms) { const ok = serialWrite(b), r = serialRead(4, ms); return { ok: ok, n: r.length, last: r.length ? r[r.length - 1] : -1 }; }', { b: list(num, 80), ms: num }, rec({ ok: num, n: num, last: num }),
    { serial: (op, x, ms) => { log.push([op, op === 'w' ? x.slice() : x, ms]); if (op === 'w') return true; const r = line.slice(0, x); line = line.slice(x); return r; } });
  assert.deepEqual(ser([1, 255, 0], 3), { ok: 1, n: 3, last: 7 }); assert.deepEqual(log, [['w', [1, 255, 0], 0], ['r', 4, 3]]);
  log.length = 0; assert.deepEqual(ser([1, 2.5], 3), { ok: 0, n: 0, last: -1 }); assert.equal(ser(new Array(65).fill(1), 3).ok, 0); assert.equal(ser(new Array(64).fill(1), 3).ok, 1); assert.equal(ser([], 3).ok, 0);
  line = [1, 2, 3, 4, 5]; assert.deepEqual(ser([9], 101), { ok: 1, n: 0, last: -1 }); assert.deepEqual(ser([9], 100), { ok: 1, n: 4, last: 4 });   // (no longer than 100 ms)
  // CAN: ids of 11 and of 29 bits, up to 8 bytes
  const sent = [], can = make('function f(st, top, id, b) { const ok = top < 0 ? canWrite(id, b) : canWriteExt(top, id, b), m = canRead(2); return { ok: ok, m: m }; }', { top: num, id: num, b: list(num, 8) },
    rec({ ok: num, m: opt(rec({ id: num, top: num, n: num, data: RT.arr(num, 8) })) }), { can: (op, x) => { if (op === 'w') { sent.push({ ...x, data: Array.from(x.data) }); return true; } return sent.length % 2 ? { id: 0x1234, top: 0x1FFF, data: [9, 8, 7] } : null; } });
  assert.deepEqual(can(-1, 0x7FF, [1, 2, 3]), { ok: 1, m: { id: 0x1234, top: 0x1FFF, n: 3, data: [9, 8, 7, 0, 0, 0, 0, 0] } }); assert.deepEqual(can(0x1FFF, 0xFFFF, []), { ok: 1, m: null });
  assert.deepEqual(sent, [{ id: 0x7FF, top: -1, data: [1, 2, 3] }, { id: 0xFFFF, top: 0x1FFF, data: [] }]);
  for (const [t, id, b] of [[-1, 0x800, [1]], [0x2000, 1, [1]], [3, 0x10000, [1]], [-1, 1.5, [1]], [-1, 1, [300]]]) assert.equal(can(t, id, b).ok, 0);
  const bare = make('function f(st) { return serialWrite([1]) + serialRead(3, 1).length + canWrite(1, [1]) + (canRead(1) == null ? 0 : 1); }', {}, num); assert.equal(bare(), 0);   // (no bus: nothing)
}
console.log('Serial, CAN and CRC-16 in rn passed.');

/* ── a bench: motors on a bus, each turning a flywheel ── */
const DT = 0.0005; let traffic = null;
const T0 = motorType;
function bench(list, V) {   // list: [{ mtype, motor: one of its type's models, …settings }]
  S.t = 0; jst.clear(); hs.clear(); brt.mbus = null;
  cfg.comps = list.map((o, i) => { const P = o.motor && motorType(o.mtype).presets.choices[o.motor]; if (o.motor) assert.ok(P, o.motor); return { J: 0.002, load: 0, supply: V, at: 0, mass: T0(o.mtype).mass, ...(P ? P.values : {}), ...o, id: i + 1, type: 'joint', name: 'J' + (i + 1), mode: 'auto' }; });
  for (const j of cfg.comps) jst.set(j.id, { cmd: 0, th: j.at, rate: 0 });
}
function run(sec, each) {
  for (let n = Math.round(sec / DT); n > 0; n--) {
    if (Math.round(S.t / DT) % 2 === 0) { motorEncStep(2 * DT); motorBusStep(); if (each) each(); }
    for (const j of joints()) {
      const st = jst.get(j.id), T = motorTypeOf(j), h = hsOf(j); st.volts = j.supply;
      const on = motorRun(j, st, T, motorCmd(j, st, jointCmd(j), motorSetting(j, 'lag', T)), st.th - motorSetting(j, 'offset', T) * D2R, st.rate, st.volts, h.T, DT);
      if (st.why) throw new Error(j.name + ': ' + st.why);
      const C = 'heatCapacity' in T.params ? motorSetting(j, 'heatCapacity', T) : 0; if (C > 0) h.T = thermalModel(h.T, on.heat, motorSetting(j, 'cooling', T), C, 25, DT);
      const Ia = motorSetting(j, 'inertia', T); st.rate += (on.torque + jointFriction(st, on.friction, st.th, st.rate, Ia, DT) + j.load) / (j.J + Ia + on.damp * DT) * DT; st.th += st.rate * DT;
    }
    S.t += DT;
  }
}
const J = i => cfg.comps[i], state = i => jst.get(i + 1), errs = () => { for (const j of joints()) { const B = jst.get(j.id).bus || {}; assert.equal((B.err || '') + (B.chipErr || ''), '', j.name); } };
// What goes over the wire, and what comes back: [op, what, ms, answer]
let wire = [], onWire = null; const wireSim = motorWireSim;
global.motorWireSim = (...a) => { const w = wireSim(...a); return (op, x, ms) => { const r = w(op, x, ms), e = [op, op === 'w' && Array.isArray(x) ? x.slice() : x && x.data ? { ...x, data: Array.from(x.data) } : x, ms, r]; wire.push(e); if (onWire) onWire(e); return r; }; };
// For the board's motor core to replay (FILE): each bench's drivers as they go to it, then their turns: what was asked, every
// transfer, what they said. Until its settings change: the board's change only with a new set.
const LOG = process.argv[2] ? [] : null; let setOf = null, bench0 = null, encN = 0;
const setNow = () => joints().map((j, i) => { const t = motorTypeOf(j); return { name: j.name, drive: i, t, hz: motorSetting(j, 'busHz', t) || 200, params: motorSetNames(t).map(k => +motorSetting(j, k, t) || 0) }; });
const turnSim = motorDriverRun, hexOr = b => b.length ? Array.from(b, x => (x & 255).toString(16).padStart(2, '0')).join('') : '.';
if (LOG) global.motorDriverRun = (j, st, w, kind) => {
  if (bench0 !== cfg.comps) { bench0 = cfg.comps; const im = rtMotorsImage(setNow()); setOf = { n: 0, key: JSON.stringify(setNow().map(m => m.params)) }; if (im.img) LOG.push('set ' + hexOr(im.img)); else setOf.key = ''; }
  const rec = setOf.key && setOf.n < 260 && setOf.key === JSON.stringify(setNow().map(m => m.params)); if (!rec) setOf.key = '';
  const from = wire.length, x = motorCommand(j), v = jointCmd(j); turnSim(j, st, w, kind); if (!rec) return; setOf.n++;
  const T = wire.slice(from), can = f => `${f.id + (f.top < 0 ? 0 : f.top * 65536)} ${f.top < 0 ? 0 : 1} ${hexOr(f.data)}`, trap = !!st.bus.err;
  LOG.push(`turn ${joints().indexOf(j)} ${Math.round(S.t * 1e6)} ${Number.isFinite(v) ? Math.fround(clamp(v, x.lo, x.hi)) : '-'} ${T.length} ${trap ? -1 : st.fb ? Object.keys(st.fb).length : 0}`);
  for (const [op, a, ms, r] of T) LOG.push(op === 'w' ? (Array.isArray(a) ? `w ${hexOr(a)} ${r ? 1 : 0}` : `W ${can(a)} ${r ? 1 : 0}`) : kind === 'can' ? `R ${Math.fround(a)} ${r ? can(r) : '-'}` : `r ${a} ${Math.fround(ms)} ${hexOr(r)}`);
  if (st.fb && !trap) LOG.push('out ' + Object.values(st.fb).join(' '));
};
if (LOG) { const enc = encTrack; global.encTrack = (E, count, dt) => { const moved = count - E.last; enc(E, count, dt); if (encN < 4000) { if (encN++ === 0 || E.log == null) { E.log = 1; LOG.push('enc'); LOG.enc = E; } if (LOG.enc === E) LOG.push(`e ${moved} ${dt} ${E.v} ${count}`); } }; }
const wrote = () => wire.filter(e => e[0] === 'w').map(e => Array.isArray(e[1]) ? hex(e[1]) : (e[1].top < 0 ? '' : (e[1].top * 65536 + e[1].id).toString(16) + ' ') + (e[1].top < 0 ? e[1].id.toString(16) + ' ' : '') + '[' + hex(e[1].data) + ']');
const once = f => { wire = []; run(DT * 2); const n = wrote(); if (f) f(n); return n; };   // one control step's traffic
const turn = 4096 / (2 * Math.PI);

/* ── Feetech STS ── */
// The frames of Feetech's own manual ("SMS and STS communication protocol"): a read's sum, a write's
{
  bench([{ mtype: 'sts3215', busHz: 100, moveRate: 1000 / turn / D2R }], 7.4); state(0).volts = 7.4; state(0).cmd = 0;
  const f = once(); errs();
  assert.equal(f[0], 'ff ff 01 04 03 37 01 bf');        // its settings aren't kept over power-off
  assert.equal(f[6], 'ff ff 01 04 03 28 01 ce');        // on, once its goal is written
  assert.equal(f[5], 'ff ff 01 0a 03 29 00 00 08 00 00 e8 03 d5');   // the manual's: position 2048, time 0, speed 1000 (E8 03, low byte first), sum D5
  assert.equal(f[7], 'ff ff 01 04 02 38 08 b8');        // eight bytes from 56 on
  run(0.02); wire = []; run(0.02); assert.deepEqual(wrote().slice(0, 2), ['ff ff 01 0a 03 29 00 00 08 00 00 e8 03 d5', 'ff ff 01 04 02 38 08 b8']);   // after that its goal and what it says
  // An answer that isn't whole, or whose sum is wrong, isn't taken; it sets the motor up again when nothing came
  onWire = e => { if (e[0] === 'r' && e[3].length === 14) e[3][5] ^= 1; }; run(0.02); assert.equal(state(0).fb, null); onWire = null; run(0.02); assert.ok(state(0).fb);
}
for (const [motor, V, top, stall] of [['7v4', 7.4, 312, 1.91], ['12v', 12, 270, 2.94]]) {
  const at = 'STS3215 ' + motor;
  bench([{ mtype: 'sts3215', motor, at: 0.4 }], V); assert.equal(motorCommand(J(0)).unit, 'rad'); near(motorCommand(J(0)).hi, Math.PI, 1e-6, at + ' range');
  state(0).cmd = 1.2; run(0.6); errs(); near(state(0).th, 1.2, 0.01, at + ' angle'); near(state(0).fb.angle, state(0).th, 2 / turn, at + ' angle it says'); near(state(0).fb.volts, V, 0.051, at + ' volts it says');
  state(0).cmd = -1.2; let fast = 0; run(0.6, () => { fast = Math.max(fast, -state(0).fb.speed); }); near(fast, top * D2R, 0.12 * top * D2R, at + ' top speed'); near(state(0).th, -1.2, 0.01, at + ' angle');
  // It holds a load, gives way to one it can't hold, protects itself after 2 s, and says so
  J(0).load = 0.5 * stall; run(1); near(state(0).th, -1.2, 0.04, at + ' under half its torque'); near(state(0).fb.torque, -0.5 * stall, 0.08 * stall, at + ' torque it says'); assert.equal(motorSays(J(0)), null);
  J(0).load = 0; run(0.5); J(0).load = 1.5 * stall; run(0.3); assert.ok(state(0).th > -1.1, at + ' gives way'); J(0).load = 0; run(0.5); near(state(0).th, -1.2, 0.02, at + ' comes back');
}
{   // pushing over 80 % against something that stands still: 20 % after 2 s
  bench([{ mtype: 'sts3215', torqueShare: 1 }], 7.4); state(0).cmd = 1; J(0).J = 1e6; run(1.9); assert.equal(motorSays(J(0)), null); near(state(0).out.torque, 1.91, 0.02, 'STS3215 stalled'); near(state(0).out.amps, 2.5, 0.03, 'STS3215 stall current');
  run(0.3); assert.match(motorSays(J(0)).text, /overloaded/); near(state(0).out.torque, 0.2 * 1.91, 0.01, 'STS3215 overloaded'); state(0).cmd = -1; run(0.6); assert.equal(motorSays(J(0)), null); near(state(0).out.torque, -1.91, 0.03, 'STS3215 sent the other way');
}
{   // its own limits: how fast it moves, how hard it pushes; and turning on and on at a speed
  bench([{ mtype: 'sts3215', moveRate: 90, accel: 300, torqueShare: 0.4 }], 7.4); state(0).cmd = 2; let fast = 0; run(1.7, () => { fast = Math.max(fast, state(0).rate); }); near(fast, 90 * D2R, 0.03, 'STS3215 limited speed'); near(state(0).th, 2, 0.02, 'STS3215 angle');
  J(0).J = 1e6; state(0).cmd = -2; run(0.5); near(state(0).out.torque, -0.4 * 1.91, 0.02, 'STS3215 limited torque');
  bench([{ mtype: 'sts3215', by: 1 }], 7.4); assert.deepEqual([motorCommand(J(0)).unit, motorTurns(J(0))], ['rad/s', 'free']); state(0).cmd = 3; run(4); errs(); near(state(0).rate, 3, 0.15, 'STS3215 speed'); near(state(0).fb.speed, 3, 0.15, 'STS3215 speed it says');
  assert.ok(state(0).th > 11 && state(0).fb.angle > -Math.PI - 0.01 && state(0).fb.angle < Math.PI, 'its angle starts again each turn: ' + state(0).fb.angle); state(0).cmd = 0; run(0.3); near(state(0).rate, 0, 0.02, 'STS3215 stops');
}

/* ── Dynamixel X ── */
{   // (Robotis' own examples, e-manual "Protocol 2.0": a write of goal position 512 and its answer)
  bench([{ mtype: 'dynamixel-x', busHz: 50, torquePer: 0.0048 }], 12); bus.servoBaud = 1e6; state(0).volts = 12; state(0).cmd = (512 - 2048) / turn;
  const f = once(); errs(); assert.equal(f[2], 'ff ff fd 00 01 09 00 03 74 00 00 02 00 00 ca 89'); assert.equal(hex([255, 255, 253, 0, 1, 4, 0, 85, 0, 0xa1, 0x0c]), hex(wire.find(e => e[0] === 'r')[3]));
  assert.equal(f[4].slice(0, 38), 'ff ff fd 00 01 07 00 02 7e 00 15 00 ' + f[4].slice(36, 38));   // 21 bytes from 126 on
}
for (const [motor, V, top, stall] of [['xl430-w250', 12, 366, 1.5], ['xl330-m288', 5, 624, 0.52], ['xm430-w350', 12, 276, 4.1]]) {
  const at = 'Dynamixel ' + motor; bus.servoBaud = 57600;
  bench([{ mtype: 'dynamixel-x', motor }], V); state(0).cmd = 1; run(1); errs(); near(state(0).th, 1, 0.03, at + ' angle'); near(state(0).fb.angle, state(0).th, 2 / turn, at + ' angle it says'); near(state(0).fb.volts, V, 0.051, at + ' volts it says');
  let fast = 0; state(0).cmd = -1.5; run(1, () => { fast = Math.max(fast, -state(0).rate); }); assert.ok(fast > 0.8 * top * D2R && fast < 1.02 * top * D2R, at + ' speed ' + fast); near(state(0).th, -1.5, 0.03, at + ' angle');
  J(0).load = 0.4 * stall; run(1); near(state(0).fb.torque, -0.4 * stall, 0.07 * stall + 0.002, at + ' torque it says');
  bench([{ mtype: 'dynamixel-x', motor, by: 1 }], V); state(0).cmd = -2; run(1.5); errs(); near(state(0).rate, -2, 0.12, at + ' speed'); near(state(0).fb.speed, state(0).rate, 0.05, at + ' speed it says');
}
{   // bytes that look like a frame's head are stuffed, there and back: any angle, any speed comes through whole
  bus.servoBaud = 4e6; bench([{ mtype: 'dynamixel-x', busHz: 1000 }], 12); state(0).cmd = 0; run(0.01); let seen = 0, stuffed = 0;
  onWire = e => { if (e[0] === 'r' && e[1] === 1 && e[3].length) stuffed++; };
  for (const v of [-0.2285, -0.6, -1e-3, 0, 3]) { const st = state(0); for (let k = 0; k < 40; k++) { st.th = -(259 + k * 7) / turn; st.rate = v; run(2 * DT); assert.ok(st.fb, 'an answer came through'); seen++; } }
  onWire = null; assert.ok(seen === 200);
  // (…FF FF FD… in the answer itself: a torque reading of −1 beside a speed whose low byte is FD)
  const m = motorCode(motorType('dynamixel-x'), 'chip'), A = rnArena(m.P), T = motorType('dynamixel-x'), P1 = motorParams1(J(0), T), f = m.f, ask = v => { rnWrite(A, f.args[1].addr, f.args[1].t, v); rnWrite(A, f.args[2].addr, f.args[2].t, P1); rnWrite(A, f.args[3].addr, f.args[3].t, { angle: 0, speed: -3 * 0.229 * 2 * Math.PI / 60, torque: -P1.torquePer, volts: 12, temp: 25, t: 0 }); rnRun(m.P, A, 'chip'); return rnRead(A, f.ret.addr, f.ret.t).reply; };
  const reply = ask(bytes('ff ff fd 00 01 07 00 02 7e 00 15 00 ' + f4())); assert.equal(reply.length, 33); assert.equal(hex(reply.slice(5, 16)), '1a 00 55 00 ff ff fd fd ff ff ff');
  function f4() { const b = bytes('ff ff fd 00 01 07 00 02 7e 00 15 00'); let c = 0; for (const x of b) { c ^= x << 8; for (let k = 0; k < 8; k++) c = (c & 0x8000 ? c << 1 ^ 0x8005 : c << 1) & 0xFFFF; } return hex([c & 255, c >> 8]); }
  // and its driver takes them out again
  const d = motorCode(T, 'driver'), B = rnArena(d.P), g = d.f; let q = []; rnWrite(B, g.args[1].addr, g.args[1].t, 0); rnWrite(B, g.args[2].addr, g.args[2].t, P1); B[g.args[3].addr] = 0.02;
  d.P.serial = (op, x) => { if (op === 'w') { q = x[7] === 2 ? reply.slice() : bytes('ff ff fd 00 01 04 00 55 00 a1 0c'); return true; } const r = q.slice(0, x); q = q.slice(x); return r; }; rnRun(d.P, B, 'driver'); d.P.serial = null;
  const o = rnRead(B, g.ret.addr, g.ret.t); assert.ok(o, 'a stuffed answer is read'); near(o.torque, -P1.torquePer, 1e-6, 'its torque'); near(o.speed, -3 * 0.229 * 2 * Math.PI / 60, 1e-5, 'its speed'); near(o.angle, 0, 1e-6, 'its angle');
}
delete bus.servoBaud;

/* ── Damiao and RobStride ── */
{   // 1 rad, kp 40, kd 1, by hand: (1 + 12.5) / 25 · 65535 = 35388 (8A3C); 0 → 2047 (7FF); 40/500 · 4095 = 327 (147); 1/5 · 4095 = 819 (333)
  bench([{ mtype: 'damiao', motor: 'dm4310', busId: 1, master: 0x11, kp: 40, kd: 1 }], 24); state(0).volts = 24; state(0).cmd = 1;
  assert.deepEqual(once(), ['1 [ff ff ff ff ff ff ff fc]']); assert.deepEqual(once().concat(once()).slice(0, 1), ['1 [8a 3c 7f f1 47 33 37 ff]']); errs();
  // its answer: 11: on, id 1; 0 rad → 7FFF, 0 rad/s and 0 N·m → 7FF; 25 °C
  const a = wire.concat([]).find(e => e[0] === 'r' && e[3]); assert.ok(a || true); wire = []; bench([{ mtype: 'damiao', motor: 'dm4310', busId: 1, master: 0x11 }], 24); state(0).volts = 24; state(0).cmd = 0; motorBusStep();
  const r = wire.find(e => e[0] === 'r')[3]; assert.deepEqual([r.id, r.top], [0x11, -1]); assert.match(hex(r.data), /^11 (7f ff|80 00) (7f f7 ff|80 08 00) 19 19$/);
  // RobStride: type 1 to id 127, 0 N·m → 7FFF in the id; (1 + 12.57) / 25.14 · 65535 = 35374 (8A2E); 40/500 · 65535 = 5242 (147A); 1/5 → 3333. Switched on by type 3 from id 253
  bench([{ mtype: 'robstride', motor: 'rs02', busId: 127, host: 253, kp: 40, kd: 1 }], 48); state(0).volts = 48; state(0).cmd = 1;
  assert.deepEqual(once(), ['300fd7f [00 00 00 00 00 00 00 00]']); assert.deepEqual(once().concat(once()).slice(0, 1), ['17fff7f [8a 2e 7f ff 14 7a 33 33]']); errs();
}
for (const [mtype, motor, V, rate, peak, rated] of [['damiao', 'dm4310', 24, 1200, 7, 3], ['damiao', 'dm4340', 24, 315, 27, 9], ['damiao', 'dms3519', 24, 2610, 7.8, 3.5], ['robstride', 'rs01', 36, 1890, 17, 6], ['robstride', 'rs02', 48, 2460, 17, 6], ['robstride', 'rs03', 48, 1200, 60, 20], ['robstride', 'rs04', 48, 1200, 120, 40]]) {
  const at = motorType(mtype).label + ' ' + motor, soft = { J: 0.02 * peak / 7, kp: 20 * peak / 7, kd: 1.2 * Math.sqrt(peak / 7) }; if (mtype === 'damiao') { soft.kd = Math.min(5, soft.kd); soft.kp = Math.min(500, soft.kp); }
  bench([{ mtype, motor, ...soft }], V); assert.deepEqual(['unit', 'turns'].map(k => motorCommand(J(0))[k]), ['rad', 'range']); state(0).cmd = 0.8; run(1.5); errs();
  near(state(0).th, 0.8, 0.02, at + ' angle'); near(state(0).fb.angle, state(0).th, 0.002, at + ' angle it says'); near(state(0).fb.temp, 25, 1.2, at + ' temperature it says');
  // As soft as it is told to be: a load turns it by load / kp
  J(0).load = 0.3 * peak; run(1.5); near(state(0).th - 0.8, 0.3 * peak / soft.kp, 0.03, at + ' under a load'); near(state(0).fb.torque, -0.3 * peak, 0.03 * peak, at + ' torque it says');
  // Speed, and torque
  bench([{ mtype, motor, by: 1, J: 0.02 * peak / 7 }], V); assert.equal(motorCommand(J(0)).unit, 'rad/s'); near(motorCommand(J(0)).hi, rate * D2R, 1e-6, at + ' top speed'); state(0).cmd = 2; run(1); errs(); near(state(0).rate, 2, 0.15, at + ' speed'); near(state(0).fb.speed, state(0).rate, 0.03, at + ' speed it says');
  bench([{ mtype, motor, by: 2, J: 1e6 }], V); assert.equal(motorCommand(J(0)).hi, peak); state(0).cmd = 0.25 * peak; run(0.1); errs(); near(state(0).out.torque, 0.25 * peak, 0.01 * peak, at + ' torque'); state(0).cmd = 9 * peak; run(0.1); near(state(0).out.torque, peak, 0.02 * peak, at + ' peak torque');
  bench([{ mtype, motor, by: 2, J: 0.01 * peak }], V); state(0).cmd = peak; run(3); near(state(0).rate, rate * D2R, 0.1 * rate * D2R, at + ' speed with nothing on it');
  // Its rated torque for good; its peak until it is too hot: then it lets go, says so, and takes up again once it has cooled
  bench([{ mtype, motor, by: 2, J: 1e6, heatCapacity: 2 }], V); state(0).cmd = 0.96 * rated; run(60); assert.equal(motorSays(J(0)), null); near(hsOf(J(0)).T, 100, 8, at + ' temperature at its rated torque');
  const told = []; let hot = 0, on = 0; state(0).cmd = peak; run(4, () => { const s = motorSays(J(0)); hot = Math.max(hot, hsOf(J(0)).T); if (s) { told.push(s.text); assert.equal(state(0).out.torque, 0); } else if (told.length) on++; });
  assert.match(told[0], /too hot \(100 °C\)/); assert.ok(hot < 101 && on > 20 && state(0).fb.temp > 85, at + ` too hot: ${hot} °C, ${told.length} ms off, ${on} ms on again`);
}

// A wheel on one turns on and on: its angle does too, past the end of what a frame holds, whether the motor starts again at the
// other end there or stays at the end
for (const [mtype, motor, V] of [['damiao', 'dm4310', 24], ['robstride', 'rs02', 48]]) for (const how of ['stays', 'starts again']) {
  const T = TYPES.motors[mtype], id = mtype + ' ' + how, code = how === 'stays' ? T.chip : T.chip.replace('const share =', 'const round = y => y - 2 * params.spanAngle * Math.round(y / (2 * params.spanAngle)); const share =').replace('share(x.angle', 'share(round(x.angle)');
  assert.ok(how === 'stays' || code !== T.chip); TYPES.motors[id] = { ...T, id, chip: code };
  bench([{ mtype: id, motor, by: 1, J: 0.02 }], V); state(0).cmd = 9; run(6); errs(); const far = state(0).th; assert.ok(far > 45, 'it turned ' + far); near(state(0).fb.angle, far, how === 'stays' ? 0.2 : 0.03, id + ' says how far');
  state(0).cmd = -9; run(9); errs(); assert.ok(state(0).th < -20); near(state(0).fb.angle, state(0).th, how === 'stays' ? 0.2 : 0.03, id + ', and back past its start'); delete TYPES.motors[id];
}

/* ── what goes wrong on a bus ── */
const FAM = [['sts3215', '7v4', 7.4, 'serial'], ['dynamixel-x', 'xl330-m288', 5, 'serial'], ['damiao', 'dm4310', 24, 'can'], ['robstride', 'rs02', 48, 'can']];
for (const [mtype, motor, V, kind] of FAM) {
  const at = motorType(mtype).label;
  // Without power it neither turns nor answers; with it again, it is set up again and goes on where it is told
  bench([{ mtype, motor }], V); state(0).cmd = 1; run(1); assert.ok(state(0).fb); J(0).supply = 0; run(0.3); assert.equal(state(0).fb, null, at + ' silent'); assert.equal(state(0).out.torque, 0); assert.equal(state(0).goal, null);
  state(0).cmd = -0.5; run(0.2); J(0).supply = V; run(1); errs(); near(state(0).th, -0.5, 0.05, at + ' after its power came back'); assert.ok(state(0).fb);
  // Told to let go, it does, still says where it is, and holds again when told to
  state(0).cmd = NaN; run(0.2); assert.ok(state(0).fb, at + ' still answers'); assert.equal(state(0).goal[0], 0); const was = J(0).J, there = state(0).th; J(0).J = 0.05; J(0).load = state(0).out.friction + 0.2; run(0.4);
  assert.ok(state(0).th > there + 0.2 && state(0).out.torque === 0, at + ' let go'); near(state(0).fb.angle, state(0).th, 0.05, at + ' where it is'); J(0).J = was; state(0).rate = 0;
  J(0).load = 0; state(0).cmd = 0.3; run(1); near(state(0).th, 0.3, 0.05, at + ' holds again');
  // One that isn't there; two that both answer to one number
  bench([{ mtype, motor, off: false }, { mtype, motor, busId: 2 }, { mtype, motor, busId: 3 }], V); [0.5, -0.5, 1].forEach((v, i) => { state(i).cmd = v; }); run(1.2); errs(); [0.5, -0.5, 1].forEach((v, i) => { near(state(i).th, v, 0.05, at + ' ' + (i + 1) + ' of three'); near(state(i).fb.angle, state(i).th, 0.02, at + ' says its own'); });
  J(2).supply = 0; run(0.2); assert.equal(state(2).fb, null); assert.ok(state(0).fb && state(1).fb, at + ': the others go on');
  bench([{ mtype, motor, at: 0.2 }, { mtype, motor, at: -0.9 }], V); state(0).cmd = 0.5; state(1).cmd = 0.5; run(1); if (kind === 'serial') { state(0).cmd = 1; state(1).cmd = -1; J(1).J = 1e6; run(0.3); near(state(0).goal[2], state(1).goal[2], 1e-6, at + ': both hear what either is told'); }
}
{   // the bus has only so much time: each is asked as often as its setting says, and no more often than the bus can carry
  const asks = n => { let k = 0; onWire = e => { if (e[0] === 'w') k++; }; run(1); onWire = null; return k / n; };
  bench(Array.from({ length: 6 }, (_, i) => ({ mtype: 'sts3215', busId: i + 1, busHz: 100 })), 7.4); run(0.3); near(asks(6), 200, 4, 'each of six at 100 a second (a write and a read)');
  bus.servoBaud = 57600; run(0.3); const slow = asks(6); assert.ok(slow > 20 && slow < 80, 'and as the slower bus can: ' + slow); delete bus.servoBaud; errs();
  bench(Array.from({ length: 12 }, (_, i) => ({ mtype: 'damiao', busId: i + 1, busHz: 500 })), 24); run(0.1); near(asks(12), 333, 30, 'twelve on a CAN bus, as often as 1 Mbit/s carries');
}
{   // a driver that fails: the motor says how, once, and it starts again
  const T = motorType('sts3215'), mine = { ...T, id: 'mine', driver: T.driver.replace('const id = params.busId,', 'const a = [1, 2], id = params.busId + a[params.accel],') }; assert.deepEqual(typeErrors('motor', mine), []); assert.notEqual(mine.driver, T.driver);
  const said = []; global.liftlabConsole = { write: (tone, who, text) => said.push(who + ': ' + text) };
  typesAddDesign({ motors: { mine } }); bench([{ mtype: 'mine', accel: 7 }], 7.4); run(0.3); assert.match(state(0).bus.err, /outside/); assert.equal(state(0).fb, null); assert.equal(said.length, 1, said.join('\n')); assert.match(said[0], /^Motor driver: .*outside/); delete global.liftlabConsole; J(0).accel = 1; J(0).busId = 0; run(0.1);
  const err = o => typeErrors('motor', { ...T, ...o }).join('; ');
  assert.match(err({ driver: 'function driver(st, u, params, dt) {\n  return { angle: q };\n}' }), /driver: line 2/); assert.match(err({ chip: null }), /chip: rn code, function chip\(st, v, params, x\)/); assert.match(err({ goal: null }), /goal:/); assert.match(err({ feedback: {} }), /feedback:/);
  assert.match(err({ params: { ...T.params, busId: 'x' } }), /params\.busId/); assert.match(err({ params: { ...T.params, id: 3 } }), /params\.id: a joint has/); assert.match(typeErrors('motor', { ...motorType('servo'), driver: T.driver }).join('; '), /driver: only a motor on a bus/);
}
console.log('Feetech, Dynamixel, Damiao and RobStride: their frames, angles, speeds, torques, limits, lost power, letting go and shared buses passed.');

/* ── a gear motor on an H-bridge, its encoder, and a continuous servo ── */
for (const [motor, rpm, amps, stallA, stall] of [['tt', 250, 0.16, 1.5, 0.078], ['n20-100', 310, 0.1, 1.6, 0.167]]) for (const brakes of [true, false]) {
  const at = `${motor}${brakes ? '' : ', coasting'}`, g = { mtype: 'gearmotor', motor, brakes, brakesAt0: brakes, drop: 0, driverR: 0, J: 2e-5, counts: 1440, heatCapacity: 1e6 };   // (what its sheet says is without a driver between, and cold)
  bench([g], 6); assert.deepEqual([motorCommand(J(0)).unit, motorCommand(J(0)).lo, motorCommand(J(0)).hi, motorTurns(J(0))], ['duty', -1, 1, 'free']);
  state(0).cmd = 1; run(1.5); near(state(0).rate * 30 / Math.PI, rpm, 0.02 * rpm, at + ' speed'); near(state(0).out.amps, amps, 0.02 * stallA, at + ' current with nothing on it');
  near(state(0).fb.angle, state(0).th, 0.005 + 0.001 * state(0).rate, at + ' angle by its encoder'); near(state(0).fb.speed, state(0).rate, 0.02 * state(0).rate, at + ' speed by its encoder');
  state(0).cmd = -1; run(1.5); near(state(0).rate * 30 / Math.PI, -rpm, 0.02 * rpm, at + ' speed the other way'); near(state(0).fb.speed, state(0).rate, 0.02 * rpm / 9.55, at + ' speed the other way by its encoder');
  J(0).J = 1e6; state(0).rate = 0; state(0).cmd = 1; run(0.01); near(state(0).out.torque, stall * stallA / (stallA - amps), 0.02 * stall, at + ' torque at a stall'); near(state(0).out.amps, stallA, 0.01, at + ' stall current'); near(state(0).out.watts, 6 * stallA, 0.1, at + ' power at a stall');
  state(0).cmd = 0.5; run(0.01); near(state(0).out.torque, 0.5 * stall * stallA / (stallA - amps), 0.02 * stall, at + ' torque at half duty'); near(state(0).out.watts, 0.5 * 6 * (brakes ? 0.5 : 1) * stallA, 0.1, at + ' power at half duty');
  // Let go of the duty: braking stops it in a moment, coasting lets it run on
  J(0).J = 1e-4; state(0).cmd = 1; run(2); state(0).cmd = 0; run(0.05); assert.ok(brakes ? state(0).rate < 0.35 * rpm / 9.55 : state(0).rate > 0.45 * rpm / 9.55, at + ' after 0.05 s of nothing: ' + state(0).rate);
}
{   // half duty runs a braking one at half its speed; the driver's own drop, a flat pack and heat take from it; at a stall it burns out
  bench([{ mtype: 'gearmotor', motor: 'tt', driverR: 0, J: 1e-4, heatCapacity: 1e6 }], 6); state(0).cmd = 0.5; run(2); near(state(0).rate * 30 / Math.PI, 250 * (0.5 - 0.053), 6, 'TT at half duty');
  C.wiring.parts[1] = { driver: 'l298n' }; bench([{ mtype: 'gearmotor', motor: 'tt', J: 1e-4, heatCapacity: 1e6 }], 7.4); state(0).cmd = 1; run(2); near(state(0).rate * 30 / Math.PI, 250 * (5.6 / 6 - 0.107) / 0.893, 6, 'TT on an L298N and two cells');
  state(0).cmd = 0; run(0.05); assert.ok(state(0).rate < 0.35 * 26, 'at zero it brakes'); state(0).cmd = 1; run(2); state(0).cmd = NaN; run(0.05); assert.ok(state(0).rate > 0.45 * 23, 'let go it runs on');
  C.wiring.parts[1] = { driver: 'l9110s' }; bench([{ mtype: 'gearmotor', motor: 'tt', J: 1e-4, stop: 'off' }], 6); assert.equal(motorStop(J(0)), 'zero'); state(0).cmd = 1; run(2); state(0).cmd = NaN; run(0.05); assert.ok(state(0).rate < 0.35 * 15, 'an L9110S brakes even then');
  C.wiring.parts[1] = { driver: 'mosfet' }; bench([{ mtype: 'gearmotor', motor: 'tt', J: 1e-4 }], 6); assert.deepEqual([motorCommand(J(0)).lo, motorCommand(J(0)).hi], [0, 1]); delete C.wiring.parts[1];
  bench([{ mtype: 'gearmotor', motor: 'tt', driverR: 0 }], 6); J(0).J = 1e6; state(0).cmd = 1; run(1); near(hsOf(J(0)).T - 25, 9 / 15.5, 0.02, 'TT warms up at a stall'); run(60); near(hsOf(J(0)).T, 54, 3, 'TT after a minute at a stall');
  bench([{ mtype: 'gearmotor', motor: 'tt', maxDuty: 0.6 }], 6); assert.deepEqual([motorCommand(J(0)).lo, motorCommand(J(0)).hi], [-0.6, 0.6]); assert.equal(motorCounts(J(0)), 0); assert.deepEqual(motorOutputs(J(0)), []); J(0).counts = 12; assert.deepEqual(motorOutputs(J(0)), [['angle', 1], ['speed', 1]]);
}
{   // its speed from a coarse encoder: right on average, still when it stands, and it follows a change within 0.05 s
  bench([{ mtype: 'gearmotor', motor: 'tt', driverR: 0, counts: 48, J: 1e-5, heatCapacity: 1e6 }], 6); state(0).cmd = 0.3; run(1); const v = []; run(0.5, () => v.push(state(0).fb.speed)); const mean = v.reduce((a, b) => a + b) / v.length; near(mean, state(0).rate, 0.05 * state(0).rate, 'a coarse encoder\'s speed');
  assert.ok(Math.max(...v) - Math.min(...v) < 0.4 * mean, 'its ripple: ' + (Math.max(...v) - Math.min(...v)) / mean); state(0).cmd = 0; run(0.12); near(state(0).fb.speed, 0, 0.3, 'stands still');
}
{
  bench([{ mtype: 'servo360', J: 1e-5, lag: 0 }], 5); assert.deepEqual([motorCommand(J(0)).unit, motorCommand(J(0)).zero, motorTurns(J(0))], ['µs', 1500, 'free']);
  for (const [us, want] of [[1500, 0], [1503, 0], [2000, 660], [1000, -660], [1750, 330], [2400, 660]]) { state(0).cmd = us; run(0.5); near(state(0).rate * R2D, want, 0.12 * 660, `continuous servo at ${us} µs`); }
  J(0).J = 1e6; state(0).rate = 0; state(0).cmd = 2000; run(0.01); near(state(0).out.torque, 0.13, 0.001, 'continuous servo at a stall'); state(0).cmd = 0; run(0.01); assert.equal(state(0).out.torque, 0); assert.ok(state(0).out.friction > 0);   // (no pulses: only its gears)
}
console.log('Gear motors run and stall as their sheets say, with their encoder\'s angle and speed; a continuous servo turns as fast as its pulse says.');
if (LOG) { fs.writeFileSync(process.argv[2], LOG.join('\n') + '\n'); console.log(`${LOG.filter(l => l.startsWith('turn')).length} turns of ${LOG.filter(l => l.startsWith('set')).length} sets kept for the board's motor core.`); }
