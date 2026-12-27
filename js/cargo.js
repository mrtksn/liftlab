'use strict';
// Cargo: latches that hold parts and let them go, loose parts in the world, and picking them up again.
//
// A latch is a part like any other (a hook, a gripper, an electromagnet), mounted on the frame, a rod or a servo,
// and anything can hang from it: a parcel, a cable payload, a whole arm, a motor, the battery. Its type (defaults/types/latches/,
// docs/types.md) says how it behaves, in rn code that runs every physics step. When it no longer holds, everything under it falls
// away as one loose body. When it grabs, it takes the nearest loose body within its reach: the body snaps under it (in the
// drone's axes), and the drone carries it from then on.
//
// The design (cfg.comps) is what you built and stays as it is. What's on the drone now is an overlay on it:
// design parts that fell off (cargo.off) and copies of the parts picked up (cargo.extra, each with its own id).
// The physics flies liveComps(); the editor, the boards' wiring and the exports keep the design.
//
// Power: a rigid mass marked as a battery and wired to the power distribution (Computers → Power) powers the
// drone. With none (no battery, none wired, or the last one dropped) the motors stop, the boards go dark (their
// latches stay where they are) and the radio goes quiet, until the next reset.

function mkLatch(name, x, y, z, o = {}) {
  const T = latchTypeOf(o); return base(Object.assign({ type: 'latch', name, pos: [x, y, z], mass: T.mass, closed: true, known: true }, o));
}
const latches = () => cfg.comps.filter(c => c.type === 'latch');
const latchBody = l => ({ ...latchTypeOf(l).body, ...l.body });   // its shape and size: its type's, or those of the model it is (motor-models.js motorPreset)
const latchHook = l => [0, 0, -(latchBody(l).hangs ?? 0.018)];   // where a load hangs from, below the latch's middle
const hookOf = l => add(l.pos, latchHook(l));      // at rest, body axes

/* ───────── what a latch does: its type's code ───────── */
//   function model(st, p, params, dt) { … return { pos, holds, grabs, watts }; }
// p: t; start (how it is at take-off: 0 open, 1 closed); cmd (what it is told: 0 open, 1 close; start until then); on (1: its board
// drives it); volts on the servos' rail; load, what hangs from it pulls with [N]. It returns pos (0 open … 1 closed, as shown),
// holds (1: what hangs from it stays; going to 0 it falls), and may return grabs (1: it takes what is within its reach) and watts
// (what it draws).
const LATCH_CODE = { made: new Map(), of: new WeakMap() }, LATCH_TAKES = ['t', 'start', 'cmd', 'on', 'volts', 'load'], LATCH_GIVES = { pos: 1, holds: 1, grabs: 0, watts: 0 };   // (1: it must)
// What a latch is besides its type: a setting can't have these names, as both are kept in the part
const LATCH_OWN = ['id', 'type', 'name', 'pos', 'ltype', 'closed', 'known', 'parent', 'parentPoint', 'selfPoint', 'mass', 'body', 'cog', 'points', 'deviceW'];
const latchSetNames = T => Object.keys(T.params || {}).filter(k => !Array.isArray(T.params[k]));
const latchSetting = (l, k, T = latchTypeOf(l)) => +(l[k] ?? T.params[k]) || 0;
const latchModel = T => modelOf(LATCH_CODE, T, () => JSON.stringify([T.model, latchSetNames(T)]), () => {
  const { num, rec, opt, state } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num])));
  return { names: ['st', 'p', 'params', 'dt'], args: [state(), nums(LATCH_TAKES), nums(latchSetNames(T)), num], ret: rec(Object.fromEntries(Object.entries(LATCH_GIVES).map(([k, must]) => [k, must ? num : opt(num)]))) };
}, latchSetNames);
function latchTypeErrors(t) {
  const e = [], P = t.params;
  if (!(P.reach > 0 && P.reach <= 5)) e.push('params.reach: how close a thing must be for it to grab it [m]');
  for (const k of Object.keys(P)) if (LATCH_OWN.includes(k)) e.push('params.' + k + ': a latch has a ' + k + ' of its own, name it another way');
  if (t.presets != null) e.push(...typePresetErrors(t));
  if (t.body && t.body.shape != null && !['hook', 'disc'].includes(t.body.shape)) e.push('body.shape: hook or disc');
  if (t.body && t.body.hangs != null && !(t.body.hangs >= 0 && t.body.hangs <= 1)) e.push('body.hangs: how far below its middle a load hangs [m]');
  if (typeof t.model !== 'string' || t.model.length > 20000 || !/\bfunction\s+model\s*\(/.test(t.model)) e.push('model: rn code, function model(st, p, params, dt), up to 20000 characters');
  else if (typeof rnCompileAll === 'function' && !e.length) { const m = latchModel(t); if (m.error) e.push('model: ' + m.error); }
  return e;
}
// What hangs from it pulls with [N]: rigid parts by their weight as the drone accelerates, a cable payload by its cable
function latchLoad(l, st) {
  if (st.rev !== cargo.rev) { st.rev = cargo.rev; st.under = liveUnder(l); }
  if (!st.under.length) return 0;
  const a = Math.hypot(S.acc[0], S.acc[1], S.acc[2] + G); return st.under.reduce((F, c) => F + ((c.type === 'hang' && pend.get(c.id) || {}).Tn ?? (c.mass || 0) * a), 0);
}
// One step of it, into st.out, or null if its model failed (it stays as it was)
function latchRun(l, st, dt) {
  const T = latchTypeOf(l), m = latchModel(T), out = st.out || (st.out = {}); if (m.error) return deviceSays(st, 'Latch', l.name, m.error);
  const A = deviceArena(st, m), at = m.at; A[at.t] = S.t; A[at.start] = l.closed ? 1 : 0; A[at.cmd] = st.drive ?? A[at.start]; A[at.on] = cargo.power ? 1 : 0; A[at.volts] = servoV(); A[at.load] = latchLoad(l, st); A[m.dt] = dt;
  for (let i = 0; i < m.names.length; i++) A[m.set + i] = latchSetting(l, m.names[i], T);
  return deviceSays(st, 'Latch', l.name, modelRun(m, st, out));
}
// A part gets a latch of another type: what it was set to for the one before goes
function latchSwap(l, id) {
  const was = latchTypeOf(l), T = TYPES.latches[id]; if (!T || T === was) return;
  for (const k of [...Object.keys(was.params), 'body', 'sense']) delete l[k];
  if (id === 'hook') delete l.ltype; else l.ltype = id; l.mass = T.mass;
}
// How far a part's top sits above its own position, so it hangs under a hook rather than through it.
function topOf(c) {
  if (c.model) return Math.max(...partBoxes(c).flatMap(b => boxCorners([0, 0, 0], partBoxSize(b), massRot(c)).map(p => add(m3v(massRot(c), partBoxCenter(b)), p)[2])));
  if (c.type === 'mass') return c.shape === 'box' ? c.size[2] / 2 : c.shape === 'sphere' ? c.radius : c.length / 2;
  if (c.type === 'hang') return 0;
  if (c.type === 'wheel') return wheelBody(c).shape === 'tyre' ? wheelShape(c).R : wheelHeld(c)[2];
  if (c.type === 'motor' || c.type === 'link') return 0;
  return 0.012;
}

/* ───────── what's on the drone now ───────── */
let cargo = {
  off: new Set(),        // design parts not on the drone now
  extra: [],             // parts picked up: copies with their own ids, attached to a latch
  loose: [],             // loose bodies in the world
  lat: new Map(),        // latch id -> { pos: 0 open … 1 closed, drive: what it's told (1 close, 0 open, null: nothing yet), holds, moves }, its model's memory
  rev: 0,                // counts changes to what's on board (the view rebuilds the drone)
  power: true,
  log: [],
  powerT: null,          // when the power went
};
const liveComps = () => cargo.off.size || cargo.extra.length ? cfg.comps.filter(c => !cargo.off.has(c.id)).concat(cargo.extra) : cfg.comps;
const onBoard = c => !cargo.off.has(c.id);
const latchFresh = l => ({ pos: l.closed ? 1 : 0, drive: null, holds: !!l.closed, grabs: !!l.closed, moves: false });
const latchState = l => { let st = cargo.lat.get(l.id); if (!st) cargo.lat.set(l.id, st = latchFresh(l)); return st; };   // (one added since the reset: as the design has it)
const liveMotors = () => liveComps().filter(c => c.type === 'motor' && !c.cargo);   // (a motor picked up isn't wired to anything)
const liveJoints = () => liveComps().filter(c => c.type === 'joint');
const liveUnder = a => liveComps().filter(c => c !== a && isUnder(c, a));
const isBattery = c => c.type === 'mass' && !!c.battery;
// The power map, built at reset and whenever parts come off (a battery that fell off powers nothing): which source each
// consumer is on (hardware.js), each source's specs, the main pack (the Battery settings: S.batt), what each board draws at
// 5 V [W], and the converters between: { T, set, src, w: what is asked of it [W], on: what it feeds }, by key (health.js
// converterStep). A board with none (via: null) is straight on its source.
function buildPowerMap() {
  const C = computers(), comps = cfg.comps.filter(onBoard), main = mainPack(C, comps), core = C.boards.find(b => b.tasks.includes('core'));
  syncMainPack(C, cfg.comps);
  const srcs = new Map(), at = key => { const s = consumerSource(C, comps, key); if (!s) return null; if (!srcs.has(s.id)) srcs.set(s.id, { src: s, spec: sourceSpec(C, s, comps) }); return s.id; };
  const m = { main: main && batteryWired(C, main) ? main.id : null, motor: new Map(), board: new Map(), part: new Map(), convs: new Map(), srcs, core: null, servos: null };
  for (const c of comps.filter(c => c.type === 'motor' || (c.type === 'joint' && !jointOnServoRail(c)))) m.motor.set(c.id, at('motor:' + c.id));
  for (const b of C.boards) {
    const F = boardFeed(C, b, comps), src = at('board:' + b.id), w = boardWatts(C, b), via = supplyKey(F) || null;
    m.board.set(b.id, { src, w, via, name: b.name }); if (!via) continue;
    const x = m.convs.get(via); if (x) { x.w += w; x.on.push(b.name); } else m.convs.set(via, { T: F.T, set: F.set, src, w, on: [b.name] });
  }
  for (const c of comps.filter(c => c.type === 'mass' && !c.battery && c.deviceW > 0)) m.part.set(c.id, at('part:' + c.id));
  m.servos = at('servos'); m.core = core ? (m.board.get(core.id) || {}).src ?? null : m.main; m.coreVia = core ? m.board.get(core.id).via : null;
  if (comps.some(c => c.type === 'latch' || c.type === 'joint' && jointOnServoRail(c))) m.convs.set('servos', { ...servoBec(battCfg()), src: m.servos, w: 0, on: [], rail: true });
  if (m.main != null && !srcs.has(m.main)) srcs.set(m.main, { src: { id: main.id, kind: 'battery', name: main.name, part: main }, spec: sourceSpec(C, { kind: 'battery', part: main }, comps) });
  m.gauges = sourceGauges(C, comps, m.main, battCfg().gauge);
  for (const g of m.gauges) for (const { id } of g.reads) if (id != null && !srcs.has(id)) { const s = powerSources(C, comps).find(s => s.id === id); if (s) srcs.set(id, { src: s, spec: sourceSpec(C, s, comps) }); }   // (one that is read, with nothing on it)
  return m;
}
// A source that has run flat, been cut or shut off (an overloaded USB port): what's on it has no power.
const sourceDown = id => { if (id == null) return true; const st = S.packs && S.packs.get(id); return !!(st && (st.flat || st.cut)); };
const converterDown = key => !!(key && S.convs && (S.convs.get(key) || {}).cut);
// Powered: the flight controller's board has a source, and neither that nor its converter has run flat, been cut or shut off.
// (A motor whose source is gone only stops that motor.)
function designPowered() {
  const m = cargo.pmap; if (!m) return false;
  if (!m.srcs.size) return false;
  return !sourceDown(m.core) && !converterDown(m.coreVia);
}
// Why there's no power, in a few words (null when there is).
function powerWhy() {
  if (cargo.power) return null;
  const C = computers(), bats = cfg.comps.filter(isBattery), core = C.boards.find(b => b.tasks.includes('core')), m = cargo.pmap, fc = core ? core.name : 'the flight controller';
  const others = powerSources(C, cfg.comps).filter(s => s.kind !== 'battery');
  if (!bats.length && !others.length) return 'no battery on the ' + robotWord();
  if (!others.length && !bats.some(c => batteryWired(C, c))) return bats.length > 1 ? 'no pack is connected' : 'the battery isn\'t connected';
  if (!others.length && !bats.some(c => batteryWired(C, c) && onBoard(c))) return `the battery is off the ${robotWord()}`;
  if (m && m.core == null) return 'nothing powers ' + fc;
  const src = m && m.srcs.get(m.core), st = S.packs && S.packs.get(m.core);
  if (src && st && st.cut) return src.src.name + ' ' + (st.why || (src.src.kind === 'battery' ? 'cut out' : 'shut off')) + ', so ' + fc + ' is off';
  if (src && st && st.flat) return src.src.name + ' is flat, so ' + fc + ' is off';
  if (m && converterDown(m.coreVia)) return converterName(m.convs.get(m.coreVia)) + ' shut off, so ' + fc + ' is off';
  return `the battery is off the ${robotWord()}`;
}
function cargoLog(msg, tone = 'info') { cargo.log.unshift({ t: S.t, msg, tone }); if (cargo.log.length > 10) cargo.log.pop(); }

/* ───────── things in the world to pick up ───────── */
// Set in the Cargo section (right panel), kept in this browser. Positions are from the start point; each starts
// resting on whatever is under it. They're there only when the airframe has a latch.
const CARGO_LS = 'drone-force-bench-cargo';
const cargoWorld = { items: [{ name: 'Parcel', mass: 0.25, size: [0.1, 0.1, 0.08], at: [1.2, 0.6] }] };
try { const s = JSON.parse(localStorage.getItem(CARGO_LS) || 'null'); if (s && Array.isArray(s.items)) cargoWorld.items = s.items.slice(0, 8); } catch (e) {}
function cargoWorldSave() { try { localStorage.setItem(CARGO_LS, JSON.stringify(cargoWorld)); } catch (e) {} }

/* ───────── loose bodies ───────── */
// A loose body is rigid: its parts' positions at rest, relative to its grab point (a dropped load: the hook it hung
// from; an item: the middle of its top). Its state is its centre of mass p, v, attitude q (world from its own
// axes) and spin w (world axes). A cable payload that falls is a ball of its own.
const payloadRad = c => 0.025 + 0.035 * Math.cbrt(c.mass);
function looseBody(name, parts, kind = 'rigid') {
  const items = [], pts = [], rolling = [];
  for (const c of parts) {
    const ball = 0.4 * c.mass * 0.015 * 0.015, I0 = [ball, 0, 0, 0, ball, 0, 0, 0, ball];   // (a point mass still has some size)
    if (c.type === 'mass') items.push({ m: c.mass, r: partMassRest(c), I: shapeI(c) });
    else if (c.type === 'link') items.push({ m: c.mass, r: partMassRest(c), I: rodI(c) });
    else if (c.type === 'wheel') items.push({ m: c.mass, r: partMassRest(c), I: wheelI(c) });
    else items.push({ m: c.mass || 0.01, r: partMassRest(c), I: c.type === 'joint' && jointI(c) || I0 });
    const put = (r, rad) => pts.push({ r, rad, c });
    if (c.type === 'mass') {
      if (c.model) for (const p of partSolidContacts(c)) put(p.rest, p.r);
      else if (c.shape === 'box') for (const p of boxPoints(c.pos, c.size, massRot(c))) put(p.rest, p.r);
      else if (c.shape === 'sphere') put(c.pos.slice(), c.radius);
      else { put(add(c.pos, [0, 0, c.length / 2 - c.radius]), c.radius); put(add(c.pos, [0, 0, -c.length / 2 + c.radius]), c.radius); }
    } else if (c.type === 'link') { put(c.pos.slice(), 0.006); put(linkTip(c), 0.009); }
    else if (c.type === 'hang') put(c.pos.slice(), payloadRad(c));
    else if (c.type === 'motor') { put(c.pos.slice(), 0.018); put(add(c.pos, [0, 0, 0.02]), Math.min(0.03, propR(c) * 0.3)); }
    else if (c.type === 'joint' && jointCase(c).solid) for (const p of jointContacts(c)) put(p.rest, p.r);
    else if (c.type === 'wheel') { for (const p of wheelRim(c)) put(p.rest, p.r - 0.0005); rolling.push(wheelTouching(c)); }   // (what it lies on when it has fallen over; its tyre, a hair further out, rolls: wheels.js)
    else put(c.pos.slice(), c.type === 'joint' ? 0.015 : 0.01);
  }
  let m = 0, cm = [0, 0, 0]; for (const it of items) { m += it.m; cm = add(cm, scl(it.r, it.m)); } cm = scl(cm, 1 / Math.max(1e-6, m));
  const J = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  for (const it of items) { for (let i = 0; i < 9; i++) J[i] += it.I[i]; const d = sub(it.r, cm), dd = dot(d, d); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) J[i * 3 + j] += it.m * ((i === j ? dd : 0) - d[i] * d[j]); }
  const wide = Math.max(...pts.map(p => nrm(sub(p.r, cm)) + p.rad)), small = Math.min(1, wide / 0.08), reach = Math.max(0.05, wide);   // (the air slows a parcel's fall and turning; what is smaller, by its size)
  return { id: uid++, name, parts, kind, m: Math.max(1e-3, m), cm, Ic: J, pts, wheels: rolling, reach, air: [0.03 * small ** 2, 0.0005 * small ** 4], p: [0, 0, 0], v: [0, 0, 0], q: [1, 0, 0, 0], w: [0, 0, 0],
    still: 0, asleep: false, near: [], nearT: 0, battery: parts.some(isBattery) };
}
const looseR = L => qmat(L.q);
const looseAt = (L, r) => add(L.p, m3v(looseR(L), sub(r, L.cm)));   // a point of the body (its own rest axes) in the world
const looseGrab = L => looseAt(L, [0, 0, 0]);
// The world items, as loose bodies resting where they're set.
function spawnItems() {
  for (const it of cargoWorld.items) {
    const sz = (it.size || [0.1, 0.1, 0.08]).map(v => Math.max(0.005, +v || 0.05));   // (any size or mass you type; above zero)
    const box = mkMass(it.name || 'Parcel', 0, 0, -sz[2] / 2, { mass: Math.max(0.001, +it.mass || 0.2), size: sz, known: false, cargo: true });
    const L = looseBody(box.name, [box]), x = it.at ? +it.at[0] || 0 : 1, y = it.at ? +it.at[1] || 0 : 0;
    const ground = terrain.boxes.length ? surfaceBelow([x, y, 100]) : 0;
    L.p = [x, y, ground + sz[2] / 2 + 0.002]; L.asleep = true; L.box = null;
    cargo.loose.push(L);
  }
}

/* ───────── reset ───────── */
function cargoReset() {
  cargo.off.clear(); cargo.extra = []; cargo.loose = []; cargo.lat.clear(); cargo.log = []; cargo.rev++; cargo.powerT = null;
  for (const l of latches()) cargo.lat.set(l.id, latchFresh(l));
  cargo.pmap = buildPowerMap(); cargo.power = designPowered();
  if (latches().length) spawnItems();   // (only for an airframe that could pick them up: the others' world stays as it was)
}
// Something came off or went on: the drone's bodies, mass and contacts again, and its power.
function cargoChanged() {
  const acc0 = S.mb && S.mb.acc ? S.mb.acc[0] : [0, 0, 0, 0, 0, 0];
  recomputeProps(); cPts = contactPoints(); truth = massProps('truth');
  S.mb = { K: mbKinematics(cat6(S.w, m3v(m3T(qmat(S.q)), S.v))), acc: MB.bodies.map((_, i) => i ? [0, 0, 0, 0, 0, 0] : acc0) };
  cargo.rev++;
  const was = cargo.power; cargo.pmap = buildPowerMap(); cargo.power = designPowered();
  if (was && !cargo.power) { cargo.powerT = S.t; cargoLog('No battery on board: the power is off. The motors stop and the boards go dark.', 'bad'); }
}

/* ───────── letting go ───────── */
function cargoRelease(l) {
  const under = liveUnder(l); if (!under.length) return 0;
  const R = qmat(S.q), P = poseOf(l), hookB = add(P.p, m3v(P.R, latchHook(l))), Rw = m3m(R, P.R);
  const vAt = rb => add(S.v, m3v(R, crs(S.w, rb))), wW = m3v(R, S.w);
  const hookRest = hookOf(l), ids = new Map();
  for (const c of under) ids.set(c.id, uid++);
  const rigid = [], dropped = [];
  for (const c of under) {
    const k = JSON.parse(JSON.stringify(c));
    k.id = ids.get(c.id); k.origin = c.origin ?? c.id; k.cargo = true;
    k.parent = c.parent === l.id || !ids.has(c.parent) ? null : ids.get(c.parent);
    if (c.type === 'hang') {   // a cable payload falls as a ball of its own, from where it swung
      const st = pend.get(c.id); k.pos = [0, 0, 0]; k.parent = null;
      const L = looseBody(c.name, [k], 'hang');
      L.p = st ? st.p.slice() : add(S.p, m3v(R, posNow(c))); L.v = st ? st.v.slice() : S.v.slice();
      cargo.loose.push(L); dropped.push(c.name);
    } else { k.pos = sub(c.pos, hookRest); if (c.type === 'wheel') setDirAzEl(k, wheelAxle(c), 'hingeAz', 'hingeEl'); rigid.push(k); }
  }
  if (rigid.length) {
    const L = looseBody(rigid.filter(k => k.parent == null).map(k => k.name).join(' + ') || rigid[0].name, rigid);
    L.q = matToQuat(Rw); L.p = add(add(S.p, m3v(R, hookB)), m3v(Rw, L.cm));
    L.w = wW; L.v = vAt(add(hookB, m3v(P.R, L.cm)));
    cargo.loose.push(L); dropped.push(L.name);
  }
  for (const c of under) {
    if (c.cargo) cargo.extra = cargo.extra.filter(x => x !== c); else cargo.off.add(c.id);
    pend.delete(c.id);
    const st = c.type === 'motor' && act.get(c.id); if (st) Object.assign(st, { Omega: 0, T: 0, i: 0 });   // (its spin no longer shakes the frame)
  }
  cargoLog(`${l.name} let go: ${dropped.join(', ')} fell away.`, 'warn');
  cargoChanged();
  return under.length;
}

/* ───────── picking up ───────── */
// The loose body nearest a latch's hook, and how far its grab point is (a cable payload: from the ball's surface).
function cargoNearest(l) {
  if (!onBoard(l)) return null;
  const R = qmat(S.q), P = poseOf(l), hook = add(S.p, m3v(R, add(P.p, m3v(P.R, latchHook(l)))));
  let best = null;
  for (const L of cargo.loose) {
    const d = Math.max(0, nrm(sub(looseGrab(L), hook)) - (L.kind === 'hang' ? payloadRad(L.parts[0]) : 0));
    if (!best || d < best.d) best = { L, d, hook };
  }
  if (best) best.ok = best.d <= latchSetting(l, 'reach');
  return best;
}
function cargoGrab(l) {
  if (liveUnder(l).length) return false;                   // (it still holds something)
  const n = cargoNearest(l); if (!n || !n.ok) return false;
  const L = n.L, hook = hookOf(l);
  for (const k of L.parts) { if (k.parent == null) k.parent = l.id; k.pos = add(hook, L.kind === 'hang' ? [0, 0, 0] : k.pos); cargo.extra.push(k); }
  // momentum: the drone and its new load move on together
  const M = truth.m; S.v = scl(add(scl(S.v, M), scl(L.v, L.m)), 1 / (M + L.m));
  cargo.loose = cargo.loose.filter(x => x !== L);
  cargoChanged();
  if (L.kind === 'hang') { const k = L.parts[0], st = pend.get(k.id); if (st) { st.p = L.p.slice(); st.v = L.v.slice(); } }
  cargoLog(`${l.name} took ${L.name} (${(L.m * 1000).toFixed(0)} g).`, 'good');
  return true;
}

/* ───────── each physics step ───────── */
// Each latch does what its code says. (A part hanging from one that is open at take-off stays until it has closed and opened.)
function cargoStep(dt) {
  for (const l of latches()) {
    const st = latchState(l); if (!onBoard(l)) continue;
    const on = latchRun(l, st, dt); if (!on) { st.moves = false; continue; }
    const was = st.pos, held = st.holds, took = st.grabs; st.pos = clamp(on.pos, 0, 1); st.moves = Math.abs(st.pos - was) > 1e-6; st.holds = on.holds > 0.5; st.grabs = on.grabs > 0.5;
    if (held && !st.holds) cargoRelease(l);
    else if (st.grabs && !st.under.length && !cargoGrab(l) && !took) cargoLog(`${l.name}: nothing in reach.`);
  }
  for (const L of cargo.loose) looseStep(L, dt);
}
// Open or close a latch by hand: how: 0 open, 1 close, 2 the other way. Why it can't, or ''.
function latchSet(i, how) {
  const l = latches()[i], st = l && latchState(l);
  if (!l || !onBoard(l)) return `it came off the ${robotWord()}`;
  if (!cargo.power) return 'no power';
  st.drive = how === 2 ? ((st.drive ?? st.pos) >= 0.5 ? 0 : 1) : how; st.moves = Math.abs(st.drive - st.pos) > 0.001; return '';
}

// A loose thing at rest is solid to the drone and to other falling things, as a box round it (the drone can stand on
// a parcel or knock its props on it; it doesn't push it about). terrainContacts takes these like the buildings.
function looseBox(L) {
  if (L.box) return L.box;
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const pt of L.pts) { const p = looseAt(L, pt.r); for (let i = 0; i < 3; i++) { lo[i] = Math.min(lo[i], p[i] - pt.rad); hi[i] = Math.max(hi[i], p[i] + pt.rad); } }
  return (L.box = { lo, hi, what: L.name });
}
const looseCollisionCache=new WeakMap();
function looseCollisionShapes(L,bounds) {
  const cached=looseCollisionCache.get(L);if(cached?.bounds===bounds)return cached.shapes;
  const shapes=[],bodyR=looseR(L);
  const box=(center,size,R)=>{const corners=boxCorners(center,size,R);shapes.push({lo:[0,1,2].map(k=>Math.min(...corners.map(p=>p[k]))),hi:[0,1,2].map(k=>Math.max(...corners.map(p=>p[k]))),what:L.name});};
  for(const c of L.parts){const R=m3m(bodyR,c.type==='mass'?massRot(c):[1,0,0,0,1,0,0,0,1]),origin=looseAt(L,c.pos);
    if(c.model?.collision==='mesh') {
      const triangles=[];for(let i=0;i<c.model.triangles.length;i+=3)triangles.push(...m3v(R,c.model.triangles.slice(i,i+3)));
      const mesh=collisionMesh(triangles);shapes.push({lo:add(origin,mesh.lo),hi:add(origin,mesh.hi),mesh,origin,what:L.name});
    }else if(c.model)for(const b of partBoxes(c))box(add(origin,m3v(R,partBoxCenter(b))),partBoxSize(b),R);
    else if(c.type==='mass')box(origin,c.shape==='box'?c.size:c.shape==='sphere'?[2*c.radius,2*c.radius,2*c.radius]:[2*c.radius,2*c.radius,c.length],R);
    else if(c.type==='link'){const dir=linkDir(c);box(looseAt(L,add(c.pos,scl(dir,c.length/2))),[.018,.018,c.length],m3m(bodyR,frameFrom(dir,[1,0,0])));}
    else if(c.type==='wheel')for(const size of wheelBoxes(c))box(origin,size,m3m(bodyR,wheelRot(c)));
    else box(origin,c.type==='motor'?[.04,.04,.06]:[.03,.03,.03],bodyR);
  }
  looseCollisionCache.set(L,{bounds,shapes});return shapes;
}
function cargoSolids(p, r, except = null, excludeCableBalls = false) {
  const out = [];
  for (const L of cargo.loose) {
    if (!L.asleep || L === except || (excludeCableBalls && L.kind === 'hang')) continue;
    const b = looseBox(L);
    if(L.parts.some(c=>c.model?.collision==='mesh')) {
      for(const shape of looseCollisionShapes(L,b))if(nearBox(p,r,shape))out.push(shape);
      continue;
    }
    if (p[0] > b.lo[0] - r && p[0] < b.hi[0] + r && p[1] > b.lo[1] - r && p[1] < b.hi[1] + r && p[2] > b.lo[2] - r && p[2] < b.hi[2] + r) out.push(b);
  }
  return out;
}
// A rigid body under gravity and air drag, resting on the ground, the buildings and things already at rest through
// contact springs at its corners (stiff enough that a drop from 10 m doesn't sink in) and the friction there, which holds
// until it slips. It falls asleep once it has stopped.
function looseStep(L, dt) {
  if(L.asleep&&L.motionVer!==(terrain.motionVer||0)){L.motionVer=terrain.motionVer||0;if(terrainNear(L.p,L.reach+.05).some(b=>b.pose&&(nrm(b.pose.v)||nrm(b.pose.w)))){L.asleep=false;L.still=0;L.nearT=0;}}
  if (L.asleep) return;
  const R = looseR(L), m = L.m;
  let F = add([0, 0, -m * G], scl(sub(windVec(), L.v), L.air[0])), T = scl(L.w, -L.air[1]);
  if (--L.nearT <= 0||L.motionVer!==(terrain.motionVer||0)) { const r = L.reach + 0.3 + nrm(L.v) * 0.05; L.near = (terrain.boxes.length ? terrainNear(L.p, r) : []).concat(cargoSolids(L.p, r, L)); L.nearT = 20;L.motionVer=terrain.motionVer||0; }
  const Iw = m3m(m3m(R, L.Ic), m3T(R)), Iinv = m3inv(Iw), law = { stiffness: CONTACT.loose.stiffness * m, damping: CONTACT.loose.damping * m }, touching = [];
  for (const pt of L.pts) {
    const rw = m3v(R, sub(pt.r, L.cm)), pw = add(L.p, rw);
    if (pw[2] > pt.rad && !L.near.length) { pt.prev = pw; pt.held = null; continue; }
    const hits = terrainContacts(pw, pt.rad, L.near, pt.prev, pt); pt.prev = pw; if (!hits.length) { pt.held = null; continue; }
    const held = heldAt(pt, hits);
    hits.forEach((h, i) => touching.push({ pt, rw: sub(rw, scl(h.n, pt.rad - h.depth)), h, held: held[i] }));   // (where it touches, not its middle: a ball rolls)
  }
  for (const w of L.wheels) wheelTouches(w, add(L.p, m3v(R, sub(w.rest, L.cm))), m3v(R, w.axle), L.near, touching);
  for (const t of touching) {   // (as a robot's own: sim.js contactPush)
    const rw = t.rw || sub(t.Q, L.p), gives = u => { const r = crs(rw, u); return 1 / (1 / m + dot(r, m3v(Iinv, r))) / touching.length; }, turns = u => 1 / dot(u, m3v(Iinv, u)) / touching.length;
    const { f, c } = contactPush(t, add(L.v, crs(L.w, rw)), L.w, gives, turns, law, dt); F = add(F, f); T = add(T, crs(rw, f)); if (c) T = add(T, c);
  }
  L.v = add(L.v, scl(F, dt / m)); L.p = add(L.p, scl(L.v, dt));
  L.w = add(L.w, scl(m3v(Iinv, sub(T, crs(L.w, m3v(Iw, L.w)))), dt));
  const dq = qmul([0, L.w[0], L.w[1], L.w[2]], L.q); L.q = qnorm(L.q.map((x, i) => x + 0.5 * dq[i] * dt));
  if (L.p[2] < -0.5) { L.p[2] = 0.05; L.v = [0, 0, 0]; }   // (never lost under the ground)
  L.still = touching.length && nrm(L.v) < 0.02 && nrm(L.w) < 0.08 ? L.still + dt : 0;
  if (L.still > 0.4) { L.asleep = true; L.v = [0, 0, 0]; L.w = [0, 0, 0]; L.box = null; }
}
