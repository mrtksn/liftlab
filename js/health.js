'use strict';
// Heat, failures and the health sensors.
//
// The real drone (physics): every motor and the battery heat up from the current through their resistance
// and cool into the air (faster when the prop is spinning). Heat changes how they work: a hot winding has
// more resistance and a weaker magnet, a warm battery sags less. Past its limit a part is damaged for good
// (magnets lose strength, a battery loses capacity and gains resistance) and further past it, it fails the
// way its card says. Anything can also be broken on demand.
//
// What the drone can know about it: optional sensors (winding and battery temperature, battery voltage and
// current, ESC telemetry with rpm and current), each with its own rate, noise and delay.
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
  if (says && says.off) { st.cut = true; st.V = 0; sourceOff(id, says.text); return; }
  if (src.kind === 'battery') { st.soc = powerCharge(st.soc, on.drain, dt); if (st.V / spec.cells < spec.T.cell.flat) { st.flat = true; sourceOff(id, 'is flat'); return; } }
  if (says && says.word !== st.said) healthEvent(src.name + ': ' + says.text, says.tone);
  st.said = says ? says.word : '';
  st.overT = st.I > spec.maxA ? st.overT + dt : 0;
  if (st.overT > 0.3 && !st.overSaid) { st.overSaid = true; healthEvent(`${src.name}: drawing ${st.I.toFixed(1)} A, more than its ${spec.maxA} A rating`, 'warn'); }
}
// The volts a source gives now (the main pack's S.battV), 0 when it's down or there's none.
function sourceV(id) { const m = cargo.pmap; if (id == null || !m) return 0; if (id === m.main) return S.battV; const e = m.srcs.get(id); if (!e) return 0; const st = S.packs.get(id) || sourceInit(id, e); return !st.cut && !st.flat ? st.V : 0; }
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
// A failed joint's torque: a jammed one holds its angle hard, a limp one has only a little friction; null while it works.
function jointFault(j, st) {
  const s = hs.get(j.id); if (!s) return null;
  if (s.limp) return -0.004 * (st.rate || 0);
  return s.jam != null ? -60 * (st.th - s.jam) - 1.5 * (st.rate || 0) : null;
}

/* ───────────────────────── sensors ───────────────────────── */
// What the drone's electronics report: each with its rate, noise and delay. A temperature sensor sits on
// the stator or the pack, so it trails the true temperature.
let hread = { m: new Map(), b: {}, next: {} };
// Their own noise, seeded apart from the flight sensors', so fitting health sensors doesn't change the rest.
let hSeed = 0x9e3779b9;
function hrandn() {
  const u = () => { hSeed = (hSeed + 0x6D2B79F5) | 0; let t = Math.imul(hSeed ^ (hSeed >>> 15), 1 | hSeed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  return Math.sqrt(-2 * Math.log(u() + 1e-12)) * Math.cos(2 * Math.PI * u());
}
function readTick(key, rate) { const n = hread.next[key] ?? 0; if (S.t + 1e-9 < n) return false; hread.next[key] = n + 1 / rate; return true; }
function sampleHealth(dt) {
  for (const c of actuators()) {
    const s = hsOf(c), st = act.get(c.id), r = hread.m.get(c.id) || {}; hread.m.set(c.id, r);
    r.lagT = (r.lagT ?? s.T) + (s.T - (r.lagT ?? s.T)) * Math.min(1, dt / 1.5);
    if (c.tsens && readTick('t' + c.id, 10)) r.T = r.lagT + 0.3 * hrandn();
    if (!c.tsens) r.T = null;
    if (c.telem && st && readTick('e' + c.id, 50)) { r.rpm = (st.Omega || 0) * 60 / (2 * Math.PI) * (1 + 0.005 * hrandn()); r.I = (st.i || 0) + 0.1 * hrandn(); r.at = S.t; }
    if (!c.telem) { r.rpm = null; r.I = null; }
  }
  const b = battCfg(), r = hread.b;
  r.lagT = (r.lagT ?? hb.T) + (hb.T - (r.lagT ?? hb.T)) * Math.min(1, dt / 5);
  if (readTick('bv', 50)) { r.V = b.vsens ? S.battV + 0.02 * hrandn() : null; r.I = b.isens ? (S.battI || 0) + 0.2 * hrandn() : null; }
  if (readTick('bt', 2)) r.T = b.tsens ? r.lagT + 0.3 * hrandn() : null;
}

/* ───────────────────────── what happened ───────────────────────── */
// The simulator's own events (a part breaking, a restart), shown in the Health panel.
let sup = { log: [] };
function healthEvent(msg, tone = 'info') {
  sup.log.unshift({ t: S.t, msg, tone });
  if (sup.log.length > 12) sup.log.pop();
  globalThis.liftlabConsole?.write(tone === 'bad' ? 'error' : tone === 'warn' ? 'warning' : 'info', 'Simulator health', msg);
}
function healthStep(dt) { sampleHealth(dt); }
function resetHealth() {
  hs.clear(); Object.assign(hb, { T: ambient(), fade: 0, cellsLost: 0, cut: false, cause: '', failT: null, P: 0 });
  hread.m.clear(); hread.b = {}; hread.next = {}; hSeed = seedHash(worldSeeds.noise, 'health') | 0;
  sup.log = [];
}
