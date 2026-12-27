'use strict';
// The 3D view follows the real drone while this page is connected to it. The simulation waits (drone-link.js), and the
// selected drone takes the real one's pose from the telemetry: its attitude, its height, its motors, and its place over
// the floor as far as the drone itself knows it (its position hold's speed and spot: rtGoals). While it holds no place
// nothing says where it goes, so it stays over the same point. It starts from the simulated drone's start point. The
// target marker is the spot it holds. Run flies the simulation again, from where that was; Pause follows again.
const FOLLOW = { tau: 0.06, fast: 4, gap: 0.5 };   // how softly the view goes from one reading to the next [s]; a faster move of the place is the spot's jump, not the drone's [m/s]; the longest time between readings it goes on over [s]
const follow = { on: false, drone: null, kept: null, p: null, trail: [], at: null };
const followNew = () => ({ t: null, x: 0, y: 0, h: 0, vx: 0, vy: 0, vh: 0, off: null, spot: null, want: null, q: null, motors: null, range: undefined, floor: null, baro0: null, map: null, known: false, turn: 0, base: 0, down: typeof robotFlies === 'function' && !robotFlies() });   // down: it may be lower than it started (it drove down there; one that flies stands on its floor)
// Whether the drone now installed is the one that follows
const followOn = () => follow.on && fleet.active === follow.drone;

/* ── where it is, reading by reading ── */
function followStep(F, s) {
  const dt = F.t == null ? 0 : clamp(s.time - F.t, 0, FOLLOW.gap), a = s.attitude, g = s.goals || {}, m = g.map, on = !!m && (m.x !== 0 || m.y !== 0 || m.above !== 0), own = (a?.yaw || 0) * D2R; F.t = s.time;
  // (this page came while it flew: it lifted off at the start point, facing as it faces there, and knows itself how far it has turned since. The page counts turns from when it came)
  if (m && !F.known) { F.known = true; if (on) { F.map = { x: 0, y: 0 }; F.turn = m.yaw === undefined ? 0 : m.yaw * D2R - own; } }
  const yaw = own + F.turn, c = Math.cos(yaw), z = Math.sin(yaw), world = p => [c * p.forward - z * p.left, z * p.forward + c * p.left];
  if (a) F.q = eulerQuat({ roll: a.roll * D2R, pitch: a.pitch * D2R, yaw });
  F.motors = s.motors; F.range = s.range;
  // its place: where it has itself on its own map (rtGoals' map), from where that was when it began: exact through gaps in
  // the telemetry. Else its own speed, or (a program that doesn't show it) how its offset from the spot changes
  let v = [0, 0];
  if (m) {
    const d = yaw - (m.yaw ?? yaw / D2R) * D2R, cd = Math.cos(d), sd = Math.sin(d), at = [cd * m.x - sd * m.y, sd * m.x + cd * m.y];
    if (!F.map || (F.map.on && !on)) F.map = { x: F.x - at[0], y: F.y - at[1] };   // (begun, or landed: the next flight starts from here)
    F.map.on = on; F.x = F.map.x + at[0]; F.y = F.map.y + at[1]; if (g.speed) v = world(g.speed);
  } else F.map = null;
  if (g.place) {
    const off = world(g.place);
    if (g.speed) v = world(g.speed);
    else if (F.off && dt > 0) { const m = world(g.spot || { forward: 0, left: 0 }), d = [0, 1].map(k => (off[k] - F.off[k]) / dt + m[k]); if (Math.hypot(...d) < FOLLOW.fast) v = d; }
    if (!m) { F.x += v[0] * dt; F.y += v[1] * dt; } F.off = off; F.spot = [F.x - off[0], F.y - off[1]];
  } else F.off = F.spot = null;
  F.vx = v[0]; F.vy = v[1];
  // its height: the program's, else the rangefinder's beam upright, else the barometer from there
  const was = F.h, up = a ? Math.cos(a.roll * D2R) * Math.cos(a.pitch * D2R) : 1;
  if (m) { if (!F.map.on) F.base = -m.floor; F.h = m.above + F.base; }   // (above where it lifted off; hanging there, above the floor)
  else if (g.height !== undefined) F.h = g.height;
  else if (s.range > 0) {
    const h = s.range * up; if (h < 0.4 && !s.motors?.some(u => u > 0)) F.floor = h;   // (standing: how high the sensor sits)
    F.h = h - (F.floor ?? 0); F.baro0 = Number.isFinite(s.baro) ? s.baro - F.h : null;
  } else if (Number.isFinite(s.baro)) { F.baro0 ??= s.baro - F.h; F.h = s.baro - F.baro0; }
  if (!F.down) F.h = Math.max(0, F.h); F.vh = dt > 0 ? F.vh + (clamp((F.h - was) / dt, -5, 5) - F.vh) * Math.min(1, dt / 0.2) : 0;
  F.want = g.climb === undefined ? null : Math.max(0, F.h + g.climb);
  return F;
}
TELEMETRY.listeners.add(s => {
  if (TELEMETRY.source !== DL_TELEMETRY) return;
  if (!s) { if (follow.at) follow.at.t = follow.at.off = null; return; }   // (the ESP32 started again)
  followStep(follow.at ||= followNew(), s); follow.at.ms = s.ms ?? Math.round(s.time * 1000);
});

/* ── the simulated drone, taken and given back ── */
function followKeep() { return { q: S.q, p: S.p, v: S.v, w: S.w, crashed: S.crashed, trail: trail.slice(), act: new Map([...act].map(([k, a]) => [k, { ...a }])), pend: new Map([...pend].map(([k, a]) => [k, { ...a }])), jst: new Map([...jst].map(([k, a]) => [k, { ...a }])) }; }
function followEnd() {
  const { kept: K, drone: d } = follow; if (follow.on) {
    follow.on = false; follow.kept = null; follow.drone = null;
    if (fleet.drones.includes(d)) withDrone(d, () => {
      if (S.p !== follow.p) return;   // (reset meanwhile: it is the simulation's again)
      Object.assign(S, { q: K.q, p: K.p, v: K.v, w: K.w, crashed: K.crashed }); trail.length = 0; trail.push(...K.trail);
      for (const [k, a] of K.act) if (act.has(k)) Object.assign(act.get(k), a);
      for (const [k, a] of K.pend) if (pend.has(k)) Object.assign(pend.get(k), a);
      for (const [k, a] of K.jst) if (jst.has(k)) Object.assign(jst.get(k), a);
    });
    $('#crash').hidden = !S.crashed;
  }
  if (!droneOn()) { follow.at = null; follow.trail = []; }
}
// Back over the start point (Reset while it follows)
function followHome() { if (follow.at) Object.assign(follow.at, { x: 0, y: 0, off: null }); follow.trail = []; }
// ui.js, each frame while connected and the simulation waits
function followFrame(dt) {
  const F = follow.at, d = fleet.selected || follow.drone;
  if (!droneOn() || editMode || !d || !F?.q || !fleet.drones.includes(d)) { followEnd(); return; }
  if (follow.on && d !== follow.drone) followEnd();
  withDrone(d, () => {
    if (!follow.on || S.p !== follow.p) {   // (taken now, or the simulation put it somewhere: an edit of the design resets it)
      follow.kept = followKeep();
      S.crashed = null; $('#crash').hidden = true; trail.length = 0; trail.push(...follow.trail);
      Object.assign(follow, { on: true, drone: d }); dt = 1;
    }
    const k = 1 - Math.exp(-dt / FOLLOW.tau), home = spawnAt || [0, 0, 0], at = [home[0] + F.x, home[1] + F.y, home[2] + F.h], Q = qmat(F.q), yaw = Math.atan2(Q[3], Q[0]), L = livePose(at, yaw), to = L ? L.p : at;   // (Navigation: where the map has it, live-map.js)
    const half = L ? (L.yaw - yaw) / 2 : 0, q = L ? qmul([Math.cos(half), 0, 0, Math.sin(half)], F.q) : F.q, side = S.q.reduce((n, x, i) => n + x * q[i], 0) < 0 ? -1 : 1;
    follow.now = { p: to, q, ms: F.ms };   // (as of its last word, not eased: a simulated camera of it looks from there)
    const p0 = S.p, q0 = S.q; S.q = qnorm(S.q.map((x, i) => x + (side * q[i] - x) * k)); S.p = follow.p = S.p.map((x, i) => x + (to[i] - x) * k); wheelsRolled(p0, q0);
    S.v = [F.vx, F.vy, F.vh]; S.w = [0, 0, 0];
    actuators().forEach((c, j) => { const a = act.get(c.id), u = F.motors?.[j] || 0; if (a) { a.u = a.v = u; a.T = u * u * c.tmax; a.Omega = u * 900; } });
    for (const c of liveComps()) if (c.type === 'hang' && pend.has(c.id)) { const at = add(S.p, m3v(qmat(S.q), posNow(c))); Object.assign(pend.get(c.id), { p: [at[0], at[1], at[2] - c.length], v: [0, 0, 0] }); }
    const last = follow.trail[follow.trail.length - 1];
    if (!last || Math.hypot(...sub(S.p, last)) > 0.02) { const p = S.p.slice(); follow.trail.push(p); trail.push(p); if (trail.length > 6000) { trail.shift(); follow.trail.shift(); } }
  });
}
// The spot it holds, at the height it wants: [x, y, z] in the World, or null
function followTarget() { const F = follow.at, h = spawnAt || [0, 0, 0]; return F?.spot ? [h[0] + F.spot[0], h[1] + F.spot[1], h[2] + (F.want ?? F.h)] : null; }

if (typeof module !== 'undefined') module.exports = { followStep, followNew };
