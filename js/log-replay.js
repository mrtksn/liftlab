'use strict';
// A flight log replayed in the simulator (flight-log.js reads it, the card in the Flight tab opens it; docs/flight-log.md).
// As it flew: the simulation waits, and the drone in the 3D view, the airframe, the gauges, the charts, the Control
// tab's program and the downward camera's pictures show what the log says at the bar's moment. Its attitude is
// reckoned as the drone link does it (drone-link.js dlAttitude), its height is the rangefinder's (the barometer's
// where that reads nothing), and its place over the floor is the flow camera's, where that saw enough.
// Its inputs: the person's switches, sliders, buttons, Run and Stop become a recording (replay.js), which the
// simulated drone flies with the design's program as it is now.

const logReplay = { E: null, t: 0, play: false, ended: false, i: -1, rt: null, kept: null, shown: {} };
const logReplayOn = () => !!logReplay.E;
const LOG_TELEMETRY = { label: 'Flight log', live: true, log: true };   // (log: its moment is the bar's, so it never grows old)
const LOG_FLOW = { quality: 0.2, hold: 0.3, far: 8 };   // the least a camera reading counts at; how long its speed is kept without one [s]; a faster one is wrong [m/s]
const LOG_FILL = 305;   // the charts' longest window, filled after a jump [s]

/* ── where it was: worked out once, when the log opens ── */
// mount: the IMU's, its chip's axes to the drone's (from the log, else the design's). → per telemetry row: roll, pitch
// and yaw [°] (NaN: not known), height over where it stood, x and y [m], and whether the camera gave its place
// chans: the log's outputs (its note's), so a joint's motor isn't taken for a propeller's. A robot that knows its place itself
// (its program shows it: rtGoals' map), with no flow camera: that
async function logPath(L, panel, mount, chans = null, slice = flSlicer()) {
  const n = L.fc.v.length, P = { roll: new Float32Array(n), pitch: new Float32Array(n), yaw: new Float32Array(n), h: new Float32Array(n), x: new Float32Array(n), y: new Float32Array(n), placed: 0, flown: 0, ranged: false, own: false }, flies = !chans || !chans.length || chans.some(flProp);
  const R = { C: { panel }, mount }, D = Math.PI / 180, pos = L.mount && L.mount[0] ? L.mount.slice(1) : [0, 0, 0], gyro = [];
  let ri = -1, fi = 0, h = 0, ground = null, rest = [], baro0 = null, vx = 0, vy = 0, vt = -9, x = 0, y = 0, range = -1, rangeT = -9, before = 0, map = null;
  for (let i = 0; i < n; i++) {
    const f = L.fc.v[i], t = L.fc.t[i], s = f.subarray(FL_T.S, FL_T.S + FL_T.SN), nOut = f[FL_T.NOUT] | 0, base = FL_T.S + FL_T.SN, dt = i ? Math.min(0.1, t - before) : 0; before = t;
    let off = true; for (let k = 0; k < nOut; k++) if (flies ? flProp(chans && chans[k]) && flTurns(f[base + k]) : Math.abs(f[base + k] - (chans[k]?.zero ?? 0)) > 1e-6) off = false;
    const show = panel.show.slice(0, f[FL_T.NSHOW] | 0).map((name, k) => [name, f[base + nOut + k]]), a = dlAttitude(R, f, s, show, off);
    P.roll[i] = a ? a.roll ?? NaN : NaN; P.pitch[i] = a ? a.pitch ?? NaN : NaN; P.yaw[i] = a ? a.yaw ?? 0 : NaN;
    // height: the rangefinder's beam, upright; nothing in reach: the barometer carries it on from the last reading
    while (ri + 1 < L.range.t.length && L.range.t[ri + 1] <= t) { const r = L.range.v[++ri][0]; if (r > 0) { range = r; rangeT = L.range.t[ri]; } }
    const tilt = a ? Math.cos((a.roll || 0) * D) * Math.cos((a.pitch || 0) * D) : 1, r = range > 0 && t - rangeT < 0.2 ? range : !L.range.t.length && s[15] && s[16] > 0 ? s[16] : -1;
    if (r > 0 && tilt > 0.5) {
      const up = r * tilt; P.ranged = true;
      if (off && up < 0.4 && rest.length < 400) { rest.push(up); ground = rest.slice().sort((p, q) => p - q)[rest.length >> 1]; }
      h = up - (ground ?? 0); baro0 = s[12] ? s[13] - h : null;
    } else if (s[12]) { if (baro0 == null) baro0 = s[13] - h; h += (s[13] - baro0 - h) * Math.min(1, dt / 0.3); }
    if (h < 0) h = 0;
    P.h[i] = h;
    const m = !L.flow.t.length && show.length === panel.show.length ? rtGoals(panel, show, null).map : null;
    if (m) {   // (its program started again: from where that was)
      if (!map || (m.x === 0 && m.y === 0 && (map.x || map.y))) map = { x: 0, y: 0, x0: x, y0: y, h0: map ? P.h[i - 1] : 0 };
      map.x = m.x; map.y = m.y; P.own = true; P.x[i] = x = map.x0 + m.x; P.y[i] = y = map.y0 + m.y; P.h[i] = map.h0 + m.above; if (!(i & 127)) await slice(); continue;
    }
    // place: each camera reading's speed over the floor, the turning taken out with the gyro over the same moments
    const M = mount, w0 = m3v(M, [s[1], s[2], s[3]]), b = R.tilt ? R.tilt.bias : [0, 0, 0];
    gyro.push([t, w0[0] - b[0], w0[1] - b[1], w0[2] - b[2]]); while (gyro.length > 2 && gyro[0][0] < t - 0.5) gyro.shift();
    while (fi < L.flow.t.length && L.flow.t[fi] <= t) {
      const v = L.flow.v[fi], at = L.flow.t[fi++] - v[0]; if (!(v[4] >= LOG_FLOW.quality) || !(r > 0) || off || !(v[1] > 0)) continue;
      let k = 0; const w = [0, 0, 0]; for (const g of gyro) if (g[0] >= at - v[1] && g[0] <= at + 0.005) { w[0] += g[1]; w[1] += g[2]; w[2] += g[3]; k++; }
      if (!k) { const g = gyro[gyro.length - 1]; w[0] = g[1]; w[1] = g[2]; w[2] = g[3]; k = 1; }
      for (let j = 0; j < 3; j++) w[j] /= k;
      const lever = crs(w, pos), fx = r * (w[1] - v[5]) - lever[0], fy = r * (-w[0] - v[6]) - lever[1];
      if (Math.hypot(fx, fy) < LOG_FLOW.far) { vx = fx; vy = fy; vt = t; }
    }
    if (!off) { P.flown += dt; if (t - vt < LOG_FLOW.hold) { const c = Math.cos((P.yaw[i] || 0) * D), z = Math.sin((P.yaw[i] || 0) * D); x += (c * vx - z * vy) * dt; y += (z * vx + c * vy) * dt; P.placed += dt; } }
    P.x[i] = x; P.y[i] = y;
    if (!(i & 127)) await slice();
  }
  return P;
}
// A propeller's output, by its kind in the log's note (none there: it may be one)
const flProp = c => !c || c.kind === 'esc' || c.kind === 'brushed';
// An output that turns a motor: an ESC's pulse over its stop, or a brushed motor's duty (its kind isn't needed)
const flTurns = v => v > 1010 || (v > 0.005 && v <= 1);
// Each motor's command 0 to 1 at a row, in actuators() order: by the outputs the log says it had, else the design's
function logMotorU(E, f) {
  const ch = E.meta.design && E.meta.design.channels, base = FL_T.S + FL_T.SN, n = f[FL_T.NOUT] | 0; if (!ch || !ch.length) return dlMotorU(f);
  if (!robotFlies()) { const J = robotMotors(), at = J.map(j => ch.findIndex(c => c.id === j.id)); return at.every(k => k >= 0) ? J.map((j, i) => at[i] < n ? jointPart(j, f[base + at[i]]) : undefined) : dlMotorU(f); }
  const u = ch.map((c, i) => i >= n || !flProp(c) ? undefined : c.kind === 'esc' ? clamp((f[base + i] - c.min) / (c.max - c.min), 0, 1) : clamp(f[base + i], 0, 1));
  const acts = actuators(), byId = acts.map(a => ch.findIndex(c => c.id === a.id)), known = byId.every(k => k >= 0), motors = u.filter((_, i) => flProp(ch[i]));
  return acts.map((a, i) => known ? u[byId[i]] : motors[i]);
}

/* ── opened, played, closed ── */
// E: a log on the page (flight-log-ui.js). Returns why it can't play, or ''
async function logReplayOpen(E) {
  if (!fleet.ready || !fleet.selected) return 'Select a drone first: the replay moves it.';
  if (droneOn()) return robotSays('Disconnect from the drone first.');
  if (logReplay.opening) return ''; logReplay.opening = true;
  try {
    if (!E.path) {
      flogSay('Loading…');
      const imu = fvImu(), panel = (E.C || DL_NOPANEL).panel, m = E.meta.design && E.meta.design.imuMount;
      E.path = await logPath(E.L, panel, Array.isArray(m) && m.length === 9 && m.every(Number.isFinite) ? m : imu ? Array.from(knownMount(imu)) : [1, 0, 0, 0, 1, 0, 0, 0, 1], E.meta.design && E.meta.design.channels);
      E.words = flWords(E.L, E.C); E.power = E.L.power.v.map(flPower);
      E.whys = E.words.flatMap(([t, who, s]) => { const x = who !== 'ESP32' ? null : /^runtime: (?:PANIC|running); [^;]+; (.+?); step \d+/.exec(s); return x ? [[t, x[1]]] : who === 'ESP32' && /^(panic|stopped|cleared|program|restart)/i.test(s) ? [[t, s]] : []; });
      E.whyT = E.whys.map(w => w[0]); E.wordT = E.words.map(w => w[0]); E.picT = E.L.pics.map(p => p.t);
    }
  } catch (e) { console.error(e); return `It can't be played: ${e.message}.`; } finally { logReplay.opening = false; }
  if (droneOn()) return robotSays('Disconnect from the drone first.');   // (connected meanwhile)
  logReplayClose(); if (rec.on) recordStop(); replayClose(); if (editMode) setEditMode(false); worldTabSet(false);
  const C = E.C || DL_NOPANEL;
  Object.assign(logReplay, { E, t: 0, play: true, ended: false, i: -1, drone: fleet.selected, shown: {},
    kept: { q: S.q.slice(), p: S.p.slice(), v: S.v.slice(), w: S.w.slice(), t: S.t, crashed: S.crashed, trail: trail.slice(), running, act: new Map([...act].map(([k, a]) => [k, { ...a }])), jst: new Map([...jst].map(([k, a]) => [k, { ...a }])) },
    rt: { log: true, C, files: E.meta.program && E.meta.program.files, knobs: Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value])), pulses: new Set(), logs: [], why: '', tel: null, pi: C.panel.pi ? { show: [], stopped: 0, panic: true, why: '' } : null } });
  S.crashed = null; $('#crash').hidden = true; running = false; renderRun(); document.querySelector('.view').classList.add('live');
  telemetrySelect(LOG_TELEMETRY); logReplaySeek(0); replayUi(true); flogRender(); if (typeof syncPilotButtons === 'function') syncPilotButtons();
  return '';
}
// resume: false leaves the simulation as the caller sets it
function logReplayClose(resume = true) {
  if (!logReplay.E) return;
  const K = logReplay.kept, d = logReplay.drone; logReplay.E = null; logReplay.rt = null; logReplay.play = false;
  if (fleet.drones.includes(d)) withDrone(d, () => { Object.assign(S, { q: K.q, p: K.p, v: K.v, w: K.w, t: K.t, crashed: K.crashed }); trail.length = 0; trail.push(...K.trail); for (const [k, a] of K.act) if (act.has(k)) Object.assign(act.get(k), a); for (const [k, a] of K.jst) if (jst.has(k)) Object.assign(jst.get(k), a); });
  document.querySelector('.view').classList.remove('live'); $('#crash').hidden = !S.crashed;
  if (resume) { running = K.running; renderRun(); }
  if (TELEMETRY.source === LOG_TELEMETRY) { telemetrySelect(TELEMETRY_SIM); fvSample(); }
  replayUi(true); flogRender(); if (typeof syncPilotButtons === 'function') syncPilotButtons();
}
function logReplayToggle() { if (logReplay.ended) { logReplaySeek(0); logReplay.play = true; } else logReplay.play = !logReplay.play; replayUi(true); }
function logReplaySeek(t) { logReplay.t = clamp(t, 0, logReplay.E.L.seconds); logReplay.i = -1; logReplay.jump = true; logReplay.ended = false; }
// ui.js, each frame
function logReplayFrame(dt) {
  const X = logReplay, E = X.E, L = E.L, P = E.path;
  if (fleet.selected !== X.drone) { logReplayClose(); return; }
  if (X.play && !X.jump) { X.t += dt * speed; if (X.t >= L.seconds) { X.t = L.seconds; X.play = false; X.ended = true; } }
  const i = flAt(L.fc.t, X.t);
  if (X.jump || i < X.i) {   // (a jump: the charts afresh, up to here, and the path behind it)
    X.jump = false; telemetrySelect(LOG_TELEMETRY); trail.length = 0; FV.tNow = X.t;
    let last = -9; for (let k = Math.max(0, flAt(L.fc.t, X.t - LOG_FILL)); k <= i; k++) if (L.fc.t[k] - last >= 0.0195) { last = L.fc.t[k]; telemetryPublish(LOG_TELEMETRY, logSample(k)); }
    for (let k = 0, t = -9; k <= i; k++) if (L.fc.t[k] - t >= 0.1) { t = L.fc.t[k]; logTrail(P, k); }
  } else for (let k = X.i + 1; k <= i; k++) { telemetryPublish(LOG_TELEMETRY, logSample(k)); if ((L.fc.t[k] * 10 | 0) !== (L.fc.t[k - 1] * 10 | 0)) logTrail(P, k); }
  if (i !== X.i) { X.i = i; logRuntime(i); }
  // the drone, between two rows
  const k = Math.max(0, i), n = Math.min(L.fc.t.length - 1, k + 1), span = L.fc.t[n] - L.fc.t[k], u = span > 0 ? clamp((X.t - L.fc.t[k]) / span, 0, 1) : 0, mix = a => a[k] + (a[n] - a[k]) * u, p0 = S.p, q0 = S.q;
  if (Number.isFinite(P.roll[k]) && Number.isFinite(P.pitch[k])) {
    const D = Math.PI / 180, turn = a => { let d = a[n] - a[k]; d -= 360 * Math.round(d / 360); return (a[k] + (Number.isFinite(d) ? d : 0) * u) * D; };
    S.q = qnorm(eulerQuat({ roll: turn(P.roll), pitch: turn(P.pitch), yaw: turn(P.yaw) }));
  }
  const home = X.kept.home ||= spawnAt ? spawnAt.slice() : [0, 0, 0];
  S.p = [home[0] + mix(P.x), home[1] + mix(P.y), home[2] + mix(P.h)]; const Q = qmat(S.q), yaw = Math.atan2(Q[3], Q[0]), at = livePose(S.p, yaw); if (at) { const d = (at.yaw - yaw) / 2; S.p = at.p; S.q = qmul([Math.cos(d), 0, 0, Math.sin(d)], S.q); }   // (Navigation: where the map has it, live-map.js)
  S.v = span > 0 ? [(P.x[n] - P.x[k]) / span, (P.y[n] - P.y[k]) / span, (P.h[n] - P.h[k]) / span] : [0, 0, 0]; S.w = [0, 0, 0]; wheelsRolled(p0, q0);
  const m = L.fc.v[k] ? logMotorU(E, L.fc.v[k]) : []; actuators().forEach((c, j) => { const a = act.get(c.id); if (a) { const x = m[j] || 0; a.u = a.v = x; a.T = x * x * c.tmax; a.Omega = x * 900; } });
  logPicture(); logFloor(L);
}
function logTrail(P, k) { const h = logReplay.kept.home ||= spawnAt ? spawnAt.slice() : [0, 0, 0]; trail.push([h[0] + P.x[k], h[1] + P.y[k], h[2] + P.h[k]]); if (trail.length > 6000) trail.shift(); }
// A row as the charts and the gauges take it (telemetry.js)
function logSample(k) {
  const E = logReplay.E, L = E.L, P = E.path, f = L.fc.v[k], t = L.fc.t[k], s = f.subarray(FL_T.S, FL_T.S + FL_T.SN), R2 = 180 / Math.PI, panel = logReplay.rt.C.panel, base = FL_T.S + FL_T.SN + (f[FL_T.NOUT] | 0);
  const thr = panel.knobs.findIndex(q => q.stick === 'throttle'), kn = L.knobs.v[flAt(L.knobs.t, t)], pw = flAt(L.power.t, t), packs = pw >= 0 && t - L.power.t[pw] < 3 ? E.power[pw] : [], pack = second => { const p = packs.find(q => /second/.test(q.name) === second); return p && p.volts > 0 ? p : undefined; };
  const ri = flAt(L.range.t, t), r = ri >= 0 && t - L.range.t[ri] < 0.3 ? L.range.v[ri][0] : undefined, fi = flAt(L.flow.t, t), fl = fi >= 0 && t - L.flow.t[fi] < 0.5 ? L.flow.v[fi] : null;
  const show = panel.show.slice(0, f[FL_T.NSHOW] | 0).map((name, j) => [name, f[base + j]]), pk = flAt(L.pi.t, t), pi = pk >= 0 && t - L.pi.t[pk] < 1 ? dlPiParts(L.pi.v[pk], panel) : null;
  return { time: t, attitude: Number.isFinite(P.roll[k]) ? { roll: P.roll[k], pitch: P.pitch[k], yaw: P.yaw[k] } : undefined,
    gyro: [s[1] * R2, s[2] * R2, s[3] * R2], accel: [s[4], s[5], s[6]], mag: s[8] ? [s[9], s[10], s[11]] : undefined, motors: logMotorU(E, f),
    throttle: thr >= 0 && kn && thr < kn.length ? (kn[thr] - panel.knobs[thr].min) / (panel.knobs[thr].max - panel.knobs[thr].min) : undefined,
    battery: pack(false) || (s[17] > 0 ? { volts: s[17] } : undefined), battery2: pack(true),
    baro: s[12] ? s[13] : undefined, range: r > 0 ? r : r === undefined && s[15] ? s[16] : undefined, flow: fl ? { x: fl[2], y: fl[3], quality: fl[4] } : undefined,
    state: logState(f)[0], show, goals: rtGoals(panel, show, pi), raw: () => [[0x8B, f], ...(pi ? [[0xA4, L.pi.v[pk]]] : [])] };
}
const logState = f => { const x = f[FL_T.FLAGS] | 0; return !(x & 4) ? ['No program'] : x & 2 ? ['Error'] : x & 1 ? ['Ready'] : ['Running']; };
// The Control tab's runtime at this row (software.js rtNow): its telemetry, its knobs, its words
function logRuntime(i) {
  const { E, t, rt: R } = logReplay, L = E.L; R.tel = i >= 0 ? L.fc.v[i] : null;
  const kn = L.knobs.v[flAt(L.knobs.t, t)]; if (kn) R.C.panel.knobs.forEach((k, j) => { if (j < kn.length && k.kind !== 'button') R.knobs[k.name] = kn[j]; });
  const y = flAt(E.whyT, t), w = flAt(E.wordT, t); R.why = y >= 0 ? E.whys[y][1] : '';
  if (w !== logReplay.word) { logReplay.word = w; R.logs = E.words.slice(Math.max(0, w - 30), w + 1).map(([at, who, s]) => ({ step: at.toFixed(2) + ' s', file: who, text: s })); }
  const p = R.pi && L.pi.v[flAt(L.pi.t, t)]; if (p) { const b = FL_T.S + FL_T.SN + (p[FL_T.NOUT] | 0), x = p[FL_T.FLAGS] | 0; R.pi.show = Array.from(p.subarray(b, b + (p[FL_T.NSHOW] | 0))); R.pi.stopped = x & 2; R.pi.panic = !!(x & 1); }
}
// What the card says under its lists while one plays: the camera's picture, and how the place is known
function logReplayView() {
  const box = document.getElementById('flogView'); if (!box) return; const E = logReplay.E; if (box.hidden !== !E) box.hidden = !E; if (!E || box._E === E) return; box._E = E;
  const P = E.path, pics = E.L.pics, seen = P.flown ? Math.round(100 * P.placed / P.flown) : 0, missing = [];
  if (!E.C) missing.push(E.meta.program ? 'Its program doesn\'t compile: values unnamed.' : 'No program in it: values unnamed.');
  if (P.own) missing.push('Place and height: as its program had them.');
  else missing.push(!P.ranged ? 'Height: barometer.' : 'Height: rangefinder.', !E.L.flow.v.length ? 'Position: unknown (no flow camera).' : P.flown < 0.5 ? '' : seen < 5 ? 'Position: unknown (flow too poor).' : `Position: flow camera, ${seen}% of the flight.`);
  box.replaceChildren(el('h3', { text: 'Playing: ' + E.name }), ...(pics.length ? [el('canvas', { class: 'flog-pic', id: 'flogPic', width: pics[0].w, height: pics[0].h, role: 'img', 'aria-label': 'The downward camera' }), el('p', { class: 'hint steady', id: 'flogPicSays' })] : []), el('p', { class: 'hint', text: missing.join(' ') })); logReplay.shown.pic = -1;
}
// The floor stitched from its pictures, as it would have been live (space.js; nobody is told)
function logFloor(L) {
  logMore(L);
  const X = logReplay, k = flAt(X.E.picT, X.t), p = L.pics[k]; if (!p || k === X.shown.floor) return; const was = X.shown.floorT; X.shown.floor = k;
  if (was != null && p.t >= was && p.t - was < 0.9 / spacePic().hz) return; X.shown.floorT = p.t;
  const M = X.E.camera ??= flCamera(L) || false, f = L.flow.v[Math.max(0, flAt(L.flow.t, p.t))], lens = f && f[13] > 0 ? f[13] : 0; if (!lens || !M) return;   // [rad] a pixel of the camera's 640 across
  spacePicture({ w: p.w, h: p.h, level: p.level, rad: [lens * 640 / p.w, lens * 640 / p.w], M, pos: L.mount ? L.mount.slice(1) : [0, 0, 0], grey: flPic(L, p) }, Math.round(p.t * 1000));
}
// The other cameras' pictures, for Navigation: the newest of each (their place and lens: the design's, camera-source.js)
function logMore(L) {
  const X = logReplay; if (!L.more.length || !live.on) return; const T = X.E.moreT ??= L.more.map(p => p.t), k = flAt(T, X.t), S = X.shown.more ??= new Map();
  for (let i = k, seen = new Set(); i >= 0 && X.t - T[i] < 1; i--) { const p = L.more[i]; if (seen.has(p.cam)) continue; seen.add(p.cam); const was = S.get(p.cam); if (was === i || was != null && p.t >= T[was] && p.t - T[was] < 0.9 / spacePic().hz) continue; S.set(p.cam, i); spacePicture({ n: p.cam, w: p.w, h: p.h, level: p.level, rad: [0, 0], M: null, pos: null, grey: flPic(L, p) }, Math.round(p.t * 1000)); }
}
function logPicture() {
  const X = logReplay, E = X.E, k = flAt(E.picT, X.t), cv = E.L.pics.length ? document.getElementById('flogPic') : null; if (!cv || k === X.shown.pic || !cv.offsetParent) return; X.shown.pic = k;
  const g = cv.getContext('2d'), p = E.L.pics[k]; if (!p) { g.clearRect(0, 0, cv.width, cv.height); setText(document.getElementById('flogPicSays'), 'The camera\'s first picture comes later.'); return; }
  if (cv.width !== p.w || cv.height !== p.h) { cv.width = p.w; cv.height = p.h; }
  const im = g.createImageData(p.w, p.h), b = flPic(E.L, p); for (let i = 0, j = 0; i < b.length; i++, j += 4) { im.data[j] = im.data[j + 1] = im.data[j + 2] = b[i]; im.data[j + 3] = 255; } g.putImageData(im, 0, 0);
  setText(document.getElementById('flogPicSays'), `${p.t.toFixed(1)} s · exposure ${p.exposure.toFixed(1)} ms, gain ${p.gain.toFixed(1)}${p.level > 1.05 ? `, brightened ${p.level.toFixed(1)}×` : ''}`);
}

/* ── the bar (replay.js's, over the view) ── */
function logReplayBar() {
  const X = logReplay, E = X.E, bar = $('#rpBar'), time = $('#rpTime'), end = Math.max(0.1, E.L.seconds);
  if (bar.hidden || !bar.classList.contains('log')) {
    bar.hidden = false; bar.classList.add('log'); vb.replaying = true; vbSync(); vbPlace();
    if (!$('#rpFly')) { const b = UI.button({ class: 'btn sm', type: 'button', id: 'rpFly', text: 'Fly its inputs', title: 'The simulated drone, with the design\'s program as it is now, gets the same switches, sliders and buttons at the same moments' }); b.addEventListener('click', () => { const why = logFlyInputs(logReplay.E); if (why) flogSay(why, true); }); $('#rpMenuSlot2').append(el('b', { id: 'rpLog' }), b); }
  }
  setText($('#rpLog'), 'Flight log, ' + E.name); const max = String(Math.round(end * 100)); if (time.max !== max) time.max = max; time.style.setProperty('--lead', '0%');
  const at = X.t; if (!X.drag) time.value = String(Math.round(at * 100)); time.style.setProperty('--at', (100 * at / end).toFixed(2) + '%');
  setText($('#rpClock'), `${fmtT(at)} / ${fmtT(end)}`); setText($('#rpState'), X.ended ? 'ended' : logState(X.rt.tel || [0, 0, 0])[0].toLowerCase());
  const pb = $('#rpPlay'); pb.classList.toggle('paused', !X.play); pb.setAttribute('aria-label', X.play ? 'Pause' : 'Play'); pb.title = X.play ? 'Pause' : X.ended ? 'Play again from the start' : 'Play';
  logReplayView();
}
// replayUi, after one closed: the bar as the recordings use it
function logReplayBarOff() { const b = $('#rpBar'); if (b.classList.contains('log')) { b.classList.remove('log'); logReplay.drag = false; } const v = document.getElementById('flogView'); if (v && !v.hidden) { v.hidden = true; v._E = null; } }

/* ── its inputs, flown by the simulated drone ── */
// The person's knobs by name (the Pi's program sets its own), each change on its step, with Run and Stop: a recording
function logInputs(L, panel) {
  const ev = [], at = t => Math.round((t + 0.05) / PDT), push = (t, kind, arg) => ev.push([at(t), 'd', kind, arg]); let was = null;   // (a moment in: the program has started)
  const runs = flRuns(L), all = [];
  L.knobs.v.forEach((r, i) => {
    const d = {}; let any = false;
    panel.knobs.forEach((k, j) => { if (j >= r.length || k.kind === 'pi' || k.from === 'pi') return; const v = r[j]; if (k.kind === 'button' ? v > 0.5 && !(was && was[j] > 0.5) : !was || was[j] !== v) { d[k.name] = v; any = true; } });
    was = r; if (any) all.push([L.knobs.t[i], 'knobs', d]);
  });
  if (all.length) all[0][0] = 0;
  for (const [a, b] of runs) { all.push([a, 'run', null]); if (b < L.seconds - 0.05) all.push([b, 'stop', null]); }
  const order = { knobs: 0, run: 1, stop: 2 }; all.sort((p, q) => p[0] - q[0] || order[p[1]] - order[q[1]]); for (const [t, kind, arg] of all) push(t, kind, arg);
  return ev;
}
function logFlyInputs(E) {
  if (!E.C) return robotSays('The program that flew isn\'t in the log, so which knob is which isn\'t known: it can\'t be flown again.');
  if (!runtimeOn()) return 'The design has no program of its own (the FC lab) to take the inputs.';
  const ev = logInputs(E.L, E.C.panel), have = new Set((softwareOf() ? rtCompile(softwareOf().project).panel?.knobs || [] : []).map(k => k.name)), lost = [...new Set(ev.flatMap(e => e[2] === 'knobs' ? Object.keys(e[3]) : []))].filter(n => !have.has(n));
  if (!ev.some(e => e[2] === 'run')) return robotSays('The program never ran in this log: there is nothing to fly.');
  logReplayClose(false);
  const d = fleet.selected, id = d.id; for (const e of ev) e[1] = id;
  const r = { v: 1, id: 'log' + E.n, name: E.name, at: Date.now(), world: worldSnapshot(), drones: [{ id, name: fleetName(d), setpoint: { ...setpoint }, level: pilot.level }], sel: id, ev, end: Math.round((E.L.seconds + 0.05) / PDT) };
  if (!replayStart(r)) return 'The simulator can\'t start a replay now.';
  flogSay(lost.length ? `The design's program has no ${lost.slice(0, 4).join(', ')}${lost.length > 4 ? ` and ${lost.length - 4} more` : ''}: those inputs do nothing.` : '');
  return '';
}

if (typeof module !== 'undefined') module.exports = { logPath, logInputs };
