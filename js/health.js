'use strict';
// Heat, failures and the health sensors.
//
// The real drone (physics): every motor and the battery heat up from the current through their resistance
// and cool into the air (faster when the prop is spinning). Heat changes how they work: a hot winding has
// more resistance and a weaker magnet, a warm battery sags less. Past its limit a part is damaged for good
// (magnets lose strength, a battery loses capacity and gains resistance) and further past it, it fails the
// way its card says. Anything can also be broken on demand.
//
// What the drone can know about it: the sensors its motors and its pack have in them (temperature, ESC telemetry), and what
// reads its sources' volts and amps, each as its definition says (motor-models.js, power-models.js).
//
/* ───────────────────────── the real drone ───────────────────────── */
let hs = new Map();   // id -> { T, loss, dead, jam, limp, cause, failT }, for motors and servos
let hb = { T: 25, fade: 0, cellsLost: 0, cut: false, cause: '' };
const ambient = () => (envr.ambient ?? 25);
function hsOf(c) {
  let s = hs.get(c.id);
  if (!s) { s = { T: ambient(), loss: 0, dead: false, prop: false, jam: null, limp: false, cause: '', failT: null }; hs.set(c.id, s); }
  return s;
}
// Thrust a motor really delivers, as a share of its card's max: its health, any damage, 0 if dead or its prop is broken.
const motorEff = c => { const s = hs.get(c.id); return c.health / 100 * (s ? (s.dead || s.prop ? 0 : 1 - s.loss) : 1); };
// The Battery settings: the main pack's (its type's, as they start), and where a flight should end [V a cell, under load],
// where the ESCs let go [V a cell], its sensors and how it fails.
const defaultBattery = (type = 'lipo') => { const T = packType({ type }); return { ...(T.id === 'lipo' ? {} : { type }), low: T.cell.low, ...Object.fromEntries(Object.entries(T.params).filter(([, v]) => v != null)), failHeat: true, failMode: 'cell', vsens: true, isens: true, tsens: true, escCut: 2.8 }; };
const initializedBatteries = new WeakSet();
function battCfg() {
  if (!cfg.battery) cfg.battery = defaultBattery();
  if (!initializedBatteries.has(cfg.battery)) {
    for (const [k, v] of Object.entries(defaultBattery(cfg.battery.type))) if (cfg.battery[k] === undefined) cfg.battery[k] = v;
    initializedBatteries.add(cfg.battery);
  }
  return cfg.battery;
}
const battType = () => packType(battCfg());
// The main pack with this drawn from it [A]: its volts now, as its type's model says (power-models.js). Its charge falls, it
// warms up, wears and fails.
function battStep(amps, dt) {
  const b = battCfg(), T = battType(), st = S.batt; st.I = hb.cut ? 0 : amps;
  const on = hb.cut ? POWER_NONE : powerRun(st, T, 'Battery', b, amps, { temp: hb.T, fade: hb.fade, cells: Math.max(0, b.cells - hb.cellsLost) }, dt), says = hb.cut ? null : powerSays(T, st, b);
  st.soc = powerCharge(st.soc, on.drain, dt);
  if (dt > 0) heatBattery(on, T, b, dt);
  if (says && says.off) breakBattery('cut', says.text);
  else if (says && says.word !== st.said) healthEvent('Battery: ' + says.text, says.tone);
  st.said = says ? says.word : ''; return on.volts;
}
function battReset() { S.batt = { soc: clamp(battCfg().startSoc, 0.02, 1) }; S.battV = battStep(0.5, 0); }
// Every source but the main pack (that one is S.batt, with its heat and wear): its charge, voltage and current, in
// S.packs by source id, as its type's model says (power-models.js). A pack is flat at its type's volts a cell under load.
// Whatever is on a source that's down has no power; on the flight controller's source, the drone is off.
const sourceRun = (st, { src, spec }, dt) => powerRun(st, spec.T, src.name, spec, st.I, { ...POWER_FRESH, cells: spec.cells }, dt);
function sourceInit(id, e) {
  const st = { soc: e.src.kind === 'battery' ? clamp(e.spec.startSoc, 0.02, 1) : 1, V: 0, I: 0, overT: 0 };
  st.V = sourceRun(st, e, 0).volts; S.packs.set(id, st); return st;
}
function sourcesReset() { const m = cargo.pmap; if (m) for (const [id, e] of m.srcs) if (id !== m.main) sourceInit(id, e); }
function sourceStep(id, watts, dt) {
  const m = cargo.pmap, e = m && m.srcs.get(id); if (!e) return;
  const st = S.packs.get(id) || sourceInit(id, e);   // (a source that turned up mid-flight)
  const { src, spec } = e;
  if (st.cut || st.flat) { st.V = 0; st.I = 0; return; }
  st.I = watts / Math.max(1, st.V);
  const on = sourceRun(st, e, dt), says = powerSays(spec.T, st, spec);
  st.V += (on.volts - st.V) * Math.min(1, dt / 0.002);
  if (says && says.off) { st.cut = true; st.why = says.text; st.V = 0; sourceOff(id, says.text); return; }
  if (src.kind === 'battery') { st.soc = powerCharge(st.soc, on.drain, dt); if (st.V / spec.cells < spec.T.cell.flat) { st.flat = true; sourceOff(id, 'is flat'); return; } }
  if (says && says.word !== st.said) healthEvent(src.name + ': ' + says.text, says.tone);
  st.said = says ? says.word : '';
  st.overT = st.I > spec.maxA ? st.overT + dt : 0;
  if (st.overT > 0.3 && !st.overSaid) { st.overSaid = true; healthEvent(`${src.name}: drawing ${st.I.toFixed(1)} A, more than its ${spec.maxA} A rating`, 'warn'); }
}
// The volts a source gives now (the main pack's S.battV), 0 when it's down or there's none.
function sourceV(id) { const m = cargo.pmap; if (id == null || !m) return 0; if (id === m.main) return S.battV; const e = m.srcs.get(id); if (!e) return 0; const st = S.packs.get(id) || sourceInit(id, e); return !st.cut && !st.flat ? st.V : 0; }
// What makes 5 V from a source, as its type's model says (power-models.js): a board's, or several boards' on the same one, and
// the servos' and latches'. What it draws [W] to give so much, its state in S.convs. One that shuts off, or whose model fails,
// gives nothing: what is on it has no power.
const converterName = x => (x.rail ? 'The servos\'' : x.on.join(' and ') + '\'s') + ' ' + x.T.label;
function converterStep(key, x, watts, dt) {
  const V = sourceV(x.src); let st = S.convs.get(key); if (!st) S.convs.set(key, st = {}); if (st.cut || !(V > 0)) return 0;
  st.I = watts / powerSetting(x.T, 'volts', x.set); const on = converterRun(st, x.T, converterName(x), x.set, st.I, V, dt);   // (I: what it gives)
  const says = on && powerSays(x.T, st, x.set); if (!on || says && says.off) { st.cut = true; converterOff(key, x, on ? says.text : 'stopped working'); return 0; }
  if (says && says.word !== st.said) healthEvent(converterName(x) + ': ' + says.text, says.tone);
  st.said = says ? says.word : ''; return on.amps * V;
}
function converterOff(key, x, why) {
  const core = key === cargo.pmap.coreVia; if (core) { cargo.power = false; cargo.powerT = S.t; }
  healthEvent(`${converterName(x)} ${why}: ${x.rail ? 'the servos let go, the latches have no power' : x.on.join(' and ') + (x.on.length > 1 ? ' are' : ' is') + ' off'}${core ? '. The motors stop.' : ''}`, 'bad');
}
// The volts on the servos' and latches' rail, for one that takes so many (else what their converter gives): less when its source
// is under the volts it takes, none once it is off
function servoV(want) {
  const m = cargo.pmap, x = m && m.convs.get('servos'), V = x ? sourceV(x.src) : 0; if (!(V > 0) || converterDown('servos')) return 0;
  const to = want ?? powerSetting(x.T, 'volts', x.set); return V >= powerSetting(x.T, 'least', x.set) ? to : Math.min(to, V);
}
function sourceOff(id, why) {
  const m = cargo.pmap, e = m && m.srcs.get(id), name = e ? e.src.name : 'A source', on = [...m.board.values()].filter(b => b.src === id).map(b => b.name);
  if (id === m.core) { cargo.power = false; cargo.powerT = S.t; }
  healthEvent(`${name} ${why}: ${on.length ? on.join(' and ') + (on.length > 1 ? ' are' : ' is') + ' off' : 'what it powers stops'}${id === m.core ? '. The motors stop.' : ''}`, 'bad');
  if (typeof cargoLog === 'function') cargoLog(`${name} ${why}.`, 'bad');
}
function breakSource(id) { const st = S.packs.get(id); if (!st || st.cut) return; st.cut = true; st.V = 0; sourceOff(id, 'cut out'); }
const battMass = () => { const b = battCfg(); return flightBatteryThermalMass || packMass(battType(), b.cells, b.capacity); };
// The motor as it is at its temperature, for what it could still give (flightAvailable): copper resistance +0.39 %/K,
// magnet strength −0.12 %/K.
function heatParams(c, mp) {
  const s = hs.get(c.id); if (!s) return mp;
  const d = s.T - 25;
  return { ...mp, R: mp.R * (1 + 0.0039 * d), Ke: mp.Ke * Math.max(0.5, 1 - 0.0012 * d) };
}
// P: what its windings lose now [W], as its model says
function heatMotor(c, st, P, mp, dt) {
  const s = hsOf(c), th = mp.thermal, x = clamp((st.Omega || 0) / Math.max(1, mp.Om), 0, 1.2);
  s.T = thermalModel(s.T, P, th.G * (c.cool ?? 1) * (0.3 + 0.7 * x), th.C, ambient(), dt);
  s.P = P;
  if (c.failHeat === false) return;
  const lim = c.tmaxC ?? 120;
  if (s.T > lim && !s.dead) s.loss = Math.min(0.9, s.loss + dt * 0.0006 * (s.T - lim));   // magnets weaken for good
  if (s.T > lim + 35 && !s.dead && !s.failT) breakDevice(c, c.failMode || 'stop', 'burned out');
}
// A joint's motor, one that says what it loses: past its limit by 35 °C it burns out, and its joint turns loose.
function heatJoint(j, T, P, dt) {
  if (!('heatCapacity' in T.params)) return;
  const s = hsOf(j), C = motorSetting(j, 'heatCapacity', T); s.T = thermalModel(s.T, P, motorSetting(j, 'cooling', T), C, ambient(), dt); s.P = P;
  if (j.failHeat !== false && !s.failT && s.T > motorSetting(j, 'tmaxC', T) + 35) breakDevice(j, 'limp', 'burned out');
}
// on: what the pack's model says it loses as heat [W], and how fast it wears [1/s]
function heatBattery(on, T, b, dt) {
  const m = battMass(); hb.P = on.heat;
  hb.T = thermalModel(hb.T, hb.P, b.cooling ?? T.params.cooling ?? 1.4 * (m / 0.2) ** (2 / 3), b.heatCapacity ?? T.params.heatCapacity ?? 900 * m, ambient(), dt);
  if (b.failHeat === false) return;
  hb.fade = Math.min(0.8, hb.fade + dt * on.wear);   // (its model says what a worn pack does)
  if (hb.T > b.tmaxC + 25 && !hb.failT) breakBattery(b.failMode || 'cell', 'overheated');
}
// Break something on demand, or as a result of overheating.
function breakDevice(c, mode, cause = 'broken on demand') {
  const s = hsOf(c); s.cause = cause; s.failT = S.t;
  if (c.type === 'motor') {
    if (mode === 'prop') { s.prop = true; s.mode = 'prop'; healthEvent(`${c.name}: prop broke (${cause})`, 'bad'); if (typeof refreshEnvelope === 'function') refreshEnvelope(); return; }
    if (mode === 'loss') s.loss = Math.max(s.loss, (c.failLoss ?? 50) / 100); else s.dead = true; s.mode = mode === 'loss' ? 'loss' : 'stop';
  }
  else if (c.type === 'joint') { const st = jst.get(c.id); if (mode === 'limp') s.limp = true; else s.jam = st ? st.th : 0; s.mode = mode === 'limp' ? 'limp' : 'jam'; }
  healthEvent(`${c.name}: ${c.type === 'motor' ? (s.dead ? 'stopped' : `lost ${Math.round(s.loss * 100)}% of its thrust`) : (s.limp ? 'went limp' : 'jammed')} (${cause})`, 'bad');
  if (typeof refreshEnvelope === 'function') refreshEnvelope();
}
function breakBattery(mode, cause = 'broken on demand') {
  hb.cause = cause; hb.failT = S.t;
  if (mode === 'cut') hb.cut = true; else hb.cellsLost = Math.min(battCfg().cells, hb.cellsLost + 1);
  healthEvent(`Battery: ${hb.cut ? 'cut out' : 'lost a cell'} (${cause})`, 'bad');
}
// The link to the ground, lost on demand, or none switched on (link.js): then nothing the page says reaches the robot (software.js
// runtimeStep), nor a part of its program that runs on the ground
const linkLost = () => !!sup.lost || !groundLinks().some(l => l.on);
function breakLink(cause = 'broken on demand') { sup.lost = true; healthEvent(`Link: lost (${cause})`, 'bad'); }
// A failed joint's torque: a jammed one holds its angle hard, a limp one has only a little friction; null while it works. As it
// will be at the step's end (damp: how much of it goes with how fast it turns then), so the lightest thing on it, a small wheel, is held as steadily as an arm.
function jointFault(j, st, dt) {
  const s = hs.get(j.id), rate = st.rate || 0; if (!s) return null;
  if (s.limp) return { torque: -0.004 * rate, damp: 0.004 };
  return s.jam != null ? { torque: -60 * (st.th + rate * dt - s.jam) - 1.5 * rate, damp: 1.5 + 60 * dt } : null;
}

/* ───────────────────────── sensors ───────────────────────── */
// What the drone's electronics say. m: of each motor, by its id, what its sensors give; b: of the motors' pack (V, I, and what its
// own sensors give); src: of each source that is read, by its id (volts, amps); g: what reads them, as it stands (of: the list;
// plain: whether the plain gauge reads the motors' pack's volts, amps)
const hreadNew = () => ({ m: new Map(), b: {}, src: new Map(), g: [], of: null, plain: {} });
let hread = hreadNew();
// Their own noise, seeded apart from the flight sensors', so fitting health sensors doesn't change the rest.
let hSeed = 0x9e3779b9;
function hrandn() {
  const u = () => { hSeed = (hSeed + 0x6D2B79F5) | 0; let t = Math.imul(hSeed ^ (hSeed >>> 15), 1 | hSeed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  return Math.sqrt(-2 * Math.log(u() + 1e-12)) * Math.cos(2 * Math.PI * u());
}
// Does it read now? st.at: when it does next
function readDue(st, rate) { if (S.t + 1e-9 < st.at) return false; st.at += 1 / rate; if (st.at < S.t) st.at = S.t + 1 / rate; return true; }
// The sensors a part's type builds in, those the part is fitted with (own[id]): what they give, into r. x: what they sense; set: the
// part's settings (senseRun)
function senseOwn(r, T, own, name, x, set) {
  for (const id in T.sensors) {
    const s = T.sensors[id], fit = r.fit || (r.fit = {}); let st = fit[id];
    if (!own[id]) { if (st) { fit[id] = null; for (const k of s.gives) r[k] = null; } continue; }
    if (!st) st = fit[id] = { at: 0 };
    if (!readDue(st, s.rate)) continue;
    const out = senseRun(st, T, s, name, x, own, set, 1 / s.rate); for (const k of s.gives) r[k] = out ? out[k] : null;
  }
}
const NO_GAUGES = [], senseNow = { temp: 0, speed: 0, amps: 0 }, packNow = { temp: 0 }, packSet = (b, k, T) => powerSetting(T, k, b);
// A gauge's turn (g: hardware.js sourceGauges; st: its state): what its channels say, in st.volts and st.amps; false: nothing
function gaugeTurn(g, st, main) {
  const n = g.T.channels, now = st.now || (st.now = { volts: new Array(n).fill(0), amps: new Array(n).fill(0) }), ch = st.ch || (st.ch = []); let ok = true;
  for (const r of g.reads) {
    const own = r.id === main, out = monitorRun(ch[r.k] || (ch[r.k] = {}), g.T, g.name, r.set, own ? S.battV : sourceV(r.id), (own ? S.battI : (S.packs.get(r.id) || {}).I) || 0, 1 / g.rate);
    if (out) { now.volts[r.k] = out.volts ?? 0; now.amps[r.k] = out.amps ?? 0; } else ok = false;
  }
  if (!g.drv) { st.volts = now.volts; st.amps = now.amps; return ok; }
  st.drv = g.drv;
  const o = driverRun(st, !ok ? null : n > 1 ? now : { volts: now.volts[0], amps: now.amps[0] });
  if (o) { st.said = S.t; st.volts = [].concat(o.volts); st.amps = [].concat(o.amps); }
  return !!st.volts && S.t - st.said < 0.5;   // (between its readings, the last one: for half a second, as on the drone)
}
function sampleHealth() {
  for (const c of actuators()) {
    const T = motorTypeOf(c), st = act.get(c.id); let r = hread.m.get(c.id); if (!r) hread.m.set(c.id, r = {});
    senseNow.temp = hsOf(c).T; senseNow.speed = st && st.Omega || 0; senseNow.amps = st && st.i || 0; senseOwn(r, T, c, c.name, senseNow, motorSetting);
  }
  const m = cargo.pmap, L = (m && m.gauges) || NO_GAUGES, main = m ? m.main : null, b = battCfg(), B = hread.b;
  if (hread.of !== L) {   // (read another way now)
    hread.of = L; hread.g = L.map(() => ({ at: 0 })); hread.src = new Map([[main, {}]]);
    hread.plain = Object.fromEntries(MONITOR_MEASURES.map(k => [k, L.some(g => g.T.bus === 'none' && g.reads.some(r => r.id === main && r.says.includes(k)))]));
  }
  for (let i = 0; i < L.length; i++) {
    const g = L[i], st = hread.g[i]; if (!readDue(st, g.rate)) continue;
    const ok = gaugeTurn(g, st, main);
    for (const r of g.reads) { let to = hread.src.get(r.id); if (!to) hread.src.set(r.id, to = {}); for (const k of r.says) to[k] = ok ? st[k][r.k] : null; }
  }
  const seen = hread.src.get(main);
  B.V = hread.plain.volts && !b.vsens ? null : seen.volts ?? null; B.I = hread.plain.amps && !b.isens ? null : seen.amps ?? null;
  packNow.temp = hb.T; senseOwn(B, battType(), b, 'Battery', packNow, packSet);
}

/* ───────────────────────── what happened ───────────────────────── */
// The simulator's own events (a part breaking, a restart), shown in the Health panel.
let sup = { log: [] };
function healthEvent(msg, tone = 'info') {
  sup.log.unshift({ t: S.t, msg, tone });
  if (sup.log.length > 12) sup.log.pop();
  globalThis.liftlabConsole?.write(tone === 'bad' ? 'error' : tone === 'warn' ? 'warning' : 'info', 'Simulator health', msg);
}
function healthStep() { sampleHealth(); }
function resetHealth() {
  hs.clear(); Object.assign(hb, { T: ambient(), fade: 0, cellsLost: 0, cut: false, cause: '', failT: null, P: 0 });
  hread = hreadNew(); hSeed = seedHash(worldSeeds.noise, 'health') | 0;
  sup.log = []; sup.lost = false;
}
