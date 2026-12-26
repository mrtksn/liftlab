'use strict';
// Navigation: the room mapped while the drone flies in it, and the drone kept off what is in the way
// (docs/map-navigation.md, "The live map"). Three computers share the work:
//   the drone   sends what it knows of itself and its cameras' pictures, and flies by the light map (the flight program's nav)
//   Room Survey on this computer hears the drone, finds its place by the pictures, lays their depth into surfaces, and tells it the
//               light map around it and where to go (survey/live_drone.py). It has its own line to the connected drone, by the bridge:
//               it needs no page for that
//   this page   says what the drone doesn't (liveBrief: the design), gives the goal, and draws the surfaces as they grow and what
//               the drone keeps off
// The simulated drone and a flight log are in this page: it passes on what they say, in the datagrams a real one's Pi sends, and what is
// said to the simulated one. (A log is told nothing.) To Room Survey they are all the same.
// Any number of cameras, looking any way (camera-source.js: where each one's pictures come from). One that looks down sees a thing as
// high as the drone only from close by: with others the drone also sees what is ahead, and turns so that one of them looks where it flies.
// A flight's map begins when it lifts off: its frame is the drone's own (space.js).
const LIVE_TALK = 3;   // of what this page and Room Survey say to each other (survey/live_flight.py VERSION)
const LIVE = LL_DEFAULTS.settings.liveMap;   // hz, width, quality: the pictures (JPEGs', 0: as they are); clear [m]: kept free around the drone's own size; tall [m]: and over and under it; look [s]: how often the surfaces are asked for; say [s]: how often a goal and its size are said again; tell, ask [s]: how often a drone of this page is passed on, and the connected one asked for
const LIVE_MADE = 100;   // the numbers of the cameras whose pictures this page makes (survey/live_drone.py MADE)
const live = { on: false, talk: null, drone: false, id: null, says: 'off', why: '', out: [], line: 0, frame: 0, brief: '', numbers: new Map(), word: null, busy: false, sent: -1e9, timer: 0, goals: 0, near: null, r: null, at: null, votes: 0, age: -1, asked: 0, asking: false, G: null, blocks: new Map(), own: null, held: null, laid: null, lay: null, shift: null, was: [], goal: null, look: 0, n: 0, begun: 0, late: 0, since: 0, cams: {}, heard: [], stray: null };   // drone: the connected one's; id: its flight's map; line: the last line heard; numbers: camera → its number; laid: where a page that was here before showed this map (heading, x, y, z); lay: where this one does, to be said
const liveBase = () => surveyCompanionOrigin();
const liveLog = () => !!TELEMETRY.source?.log;
const liveTheirs = () => droneOn() && !liveLog();   // the connected drone's, not one of this page
// What the pictures made here should be like (space.js): the live map wants them bigger than the floor's stitching does
const livePictures = () => { if (!live.on) return null; const { w, hz } = jobPictures(); return { w, hz, quality: LIVE.quality }; };   // (as the link has room: jobs.js)

/* ── on and off ── */
async function liveSet(on) {
  if (on === live.on) return;
  if (!on) { const { talk } = live; if (!liveLog()) spaceSay('space off'); liveLeave(); if (talk) livePost('/live/stop', { talk }).catch(() => {}); return; }
  live.on = true; vbSync(); await liveBegin();
}
// This page has no more to do with it. (The connected drone's goes on without: Room Survey has its line)
function liveLeave() { liveFresh(); Object.assign(live, { on: false, says: 'off', r: null, goal: null }); clearInterval(live.timer); vbSync(); }
const livePost = async (path, body) => {
  const raw = body instanceof Uint8Array, r = await fetch(liveBase() + path, { method: 'POST', headers: { 'Content-Type': raw ? 'application/octet-stream' : 'application/json' }, body: raw ? body : JSON.stringify(body) });
  const o = await r.json().catch(() => ({})); if (!r.ok) throw Object.assign(Error(o.error || r.statusText), { answered: true }); return o;
};
// Nothing known yet: of a drone, and of a flight (another start, another map)
function liveFresh() { live.begun++; Object.assign(live, { talk: null, drone: false, says: 'starting', why: '', out: [], line: 0, brief: '', word: null, sent: -1e9, cams: {}, heard: [], stray: null, late: 0, since: performance.now() / 1000 }); liveFlight(null); }
function liveFlight(id) { Object.assign(live, { id, r: null, at: null, votes: 0, age: -1, own: null, held: null, laid: null, lay: null, shift: null, was: [], goal: null, near: new NearMap() }); liveClear(); live.n++; }
function liveOn(talk, theirs) { Object.assign(live, { on: true, talk, drone: theirs }); clearInterval(live.timer); live.timer = setInterval(liveTell, 1000 * LIVE.tell); vbSync(); }
async function liveBegin() {
  liveFresh(); const turn = live.begun, theirs = liveTheirs(), gone = () => turn !== live.begun || !live.on;
  if (!liveLog()) spaceSay('space off');
  if (!theirs) { await new Promise(r => setTimeout(r, 150)); if (gone()) return; }   // (a log's slider dragged begins many)
  try {
    const brief = JSON.stringify(liveBrief()), o = await livePost('/live/start', { brief: JSON.parse(brief), ...(theirs ? { bridge: DL.url } : {}) }); if (gone()) return;
    if (o.version !== LIVE_TALK) { liveLeave(); pressNote('Navigation', o.version > LIVE_TALK ? 'Reload this page: Room Survey is newer.' : 'Restart Room Survey: it is older than this page.', 'warn'); return; }
    live.brief = brief; liveOn(o.talk, theirs); liveHear(o);
  } catch (e) {
    if (gone()) return; liveLeave();
    pressNote('Navigation', !e.answered ? 'Room Survey isn\'t running on this computer. It makes the map.' : /connected drone/.test(e.message) ? e.message + '.' : 'Restart Room Survey: it is older than this page.', 'warn');
  }
}
// The telemetry comes from elsewhere now, or began again (telemetry.js telemetrySelect)
function liveSource() {
  const theirs = liveTheirs();
  if (live.on && live.drone) { if (!theirs) liveLeave(); }   // (the drone disconnected: its map goes on for it)
  else if (live.on) liveBegin();
  else if (theirs) liveFind();
}
// The connected drone's Navigation may be on: this page was closed, or loaded again
async function liveFind() {
  const o = await fetch(liveBase() + '/live/state').then(r => r.ok ? r.json() : null, () => null);
  if (!o?.talk || !o.drone || o.version !== LIVE_TALK || live.on || !liveTheirs()) return; liveFresh(); liveOn(o.talk, true); liveHear(o);
}

/* ── what the drone doesn't say of itself: the design (survey/live_drone.py Brief) ── */
function liveBrief() {
  const panel = rtNow()?.C?.panel, show = panel?.show || [], pi = panel?.pi?.show || [], A = panel?.attitude, theirs = liveTheirs(), of = (L, n) => { const i = L.indexOf(n); return i < 0 ? null : i; }, at = k => of(pi, panel.goals?.[k] ?? RT_GOALS[k]);
  const cams = [], sits = c => { const M = cameraMount(c), l = cameraLens(M.s); return { cam: String(c.id), rad: +l.wide.toFixed(5), k: l.k, turn: M.X.flat().map(v => +v.toFixed(5)), at: M.pos.map(v => +v.toFixed(4)) }; }, made = c => cams.push({ ...sits(c), n: LIVE_MADE + cams.length, k: null });
  // The one that looks down says itself how it sits. The simulator's cameras see straight lines straight, whatever their lens
  const flow = { n: 0, cam: 'flow' }, all = camerasOn(); if (theirs || liveLog()) { cams.push(flow); for (const c of all) if (cameraFrom(c) === 'pi') cams.push({ ...sits(c), n: cameraNumber(c) }); if (theirs) all.filter(c => cameraFrom(c) === 'sim').forEach(made); }
  else { cams.push({ ...flow, k: null }); all.filter(c => !cameraIsFlow(c)).forEach(made); }
  live.numbers = new Map(cams.map(c => [c.cam, c.n]));
  return { room: [+(routeRadius() - ROUTE_MAP.margin + LIVE.clear).toFixed(3), LIVE.tall], ...rangeMount(), cams, streams: theirs ? cameraStreams() : [], program: theirs && DL.prog?.id || null,
    shows: panel?.pi && A ? { fc: show.length, pi: pi.length, roll: of(show, A.roll), pitch: of(show, A.pitch), unit: A.units === 'rad' ? 1 : Math.PI / 180, when: A.when ? [of(show, A.when.show), A.when.is] : null, x: at('mapX'), y: at('mapY'), z: at('above'), heading: at('headingNow'), range: at('range'), sure: at('sure') } : null,
    ...(({ hz, w }) => ({ hz, width: w }))(jobPictures()), quality: LIVE.quality, on: groundLinks().filter(l => l.pictures && linkOf(linkCarrier(l)) === l).map(linkCarrier), say: LIVE.say };
}

/* ── the drone of this page: what it says, as a real one's Pi does (runner/pi/lab_tap.h, cam_live.h) ── */
function liveWord(s) {
  if (!live.talk || live.drone || !s.raw) return; const ms = s.ms ?? Math.round(s.time * 1000), W = s.raw(); if (!W.length || live.word !== null && Math.abs(ms - live.word) < 19) return; live.word = ms;   // (50 a second, as from the Pi)
  const b = new Uint8Array(4 + W.reduce((n, [, f]) => n + 8 + f.byteLength, 0)), v = new DataView(b.buffer); b.set([0x62, W.length]); let k = 4;
  for (const [type, f] of W) { b[k] = type; v.setUint16(k + 2, f.byteLength, true); v.setUint32(k + 4, ms, true); b.set(new Uint8Array(f.buffer, f.byteOffset, f.byteLength), k + 8); k += 8 + f.byteLength; }
  liveOut(b);
}
// A picture taken at ms: of the flow camera, of one of the Pi's others (n: its number), or one made here (cam: the part)
function livePicture(p, ms) {
  const n = p.cam ? live.numbers.get(p.cam) : p.n || 0; if (!live.talk || n === undefined || live.drone && n < LIVE_MADE) return;
  const b = new Uint8Array(64 + p.grey.length), v = new DataView(b.buffer); b.set([0x56, 0, 1, n]); v.setUint32(4, ms, true); v.setUint32(8, ++live.frame, true); v.setUint16(12, p.w, true); v.setUint16(14, p.h, true);
  [0, 0, p.level || 1, ...p.rad, ...(p.M || [0, 0, 0, 0]), ...(p.pos || [0, 0, 0])].forEach((x, i) => v.setFloat32(16 + 4 * i, x, true)); b.set(p.grey, 64); liveOut(b);
}
function liveOut(b) { live.out.push(b); if (live.out.length > 300) live.out.splice(0, 100); }

/* ── told, and heard ── */
async function liveTell() {
  const now = performance.now() / 1000; if (!live.on || !live.talk || live.busy || !live.out.length && now - live.sent < LIVE.ask) return;
  live.busy = true; live.sent = now; const turn = live.begun, brief = JSON.stringify(liveBrief()), out = live.out; live.out = [];
  try {
    const text = new TextEncoder().encode(JSON.stringify({ talk: live.talk, since: live.line, ...(brief !== live.brief ? { brief: JSON.parse(brief) } : {}), ...(live.lay ? { laid: live.lay } : {}) })), b = new Uint8Array(4 + text.length + out.reduce((n, d) => n + 4 + d.length, 0)), v = new DataView(b.buffer);
    v.setUint32(0, text.length, true); b.set(text, 4); let k = 4 + text.length; for (const d of out) { v.setUint32(k, d.length, true); b.set(d, k + 4); k += 4 + d.length; }
    const r = await livePost('/live/say', b); if (turn === live.begun && live.on) { live.brief = brief; live.lay = null; liveHear(r); }
  } catch (e) { if (turn === live.begun && live.on) await liveLost(e, turn); } finally { live.busy = false; }
}
async function liveLost(e, turn) {
  if (!e.answered) { live.says = 'gone'; return; }
  if (!/ended/.test(e.message)) { live.says = 'wrong'; live.why = e.message; return; }
  const o = await fetch(liveBase() + '/live/state').then(r => r.json(), () => null); if (turn !== live.begun || !live.on) return;
  if (o?.talk) { liveLeave(); pressNote('Navigation', 'Off here: another LiftLab page maps now.', 'warn'); } else liveBegin();   // (Room Survey was started again)
}
// How it is now, and what was said to the drone since the last time
function liveHear(r) {
  if (r.n < live.line) return; const now = performance.now() / 1000, tell = !live.drone && !liveLog();   // (an answer that was overtaken)
  if (r.flight !== live.id) liveFlight(r.flight);
  for (const [n, l] of r.lines) { if (n <= live.line) continue; live.near.line(l, now); if (tell) spaceSay(l); }
  const fresh = r.at && r.at.t !== live.at; if (fresh || r.lines.length) live.n++;
  live.line = r.n; live.says = r.says; live.why = r.why; live.look = r.look; live.heard = r.heard; live.stray = r.stray; live.late = r.late; live.laid = r.laid; live.cams = r.cams || {}; live.r = r.yaw === undefined ? null : r; if (!live.goals) live.goal = r.goal;
  if (fresh) { live.at = r.at.t; livePlace(r.at); }
  if (live.r && (r.votes !== live.votes || r.age !== live.age) && now - live.asked > LIVE.look && !live.asking) liveLook(now);
}

/* ── where its frame is in the view ── */
// The way from the drone's own frame to the world. The simulated drone is where it is, and the map goes along with what it
// thinks, eased. A real one, or a log's, is known by its own reckoning alone, which drifts: there the map stays where it was
// begun (held: from the map to the world, by the drone's own word, for its frame is the map's too at the start: live_track.py anchor. Room
// Survey keeps it for a page that comes back, laid), and the drone is shown where the map has it (livePose). at: the drone at the picture answered.
function livePlace(at) {
  const A = SPACE_NOW.P.at, r = live.r; if (!A) return;
  if ((droneOn() || liveLog()) && (live.held || r.metres && !r.apart)) {
    if (r.state === 'tracking' && !r.apart && at) {
      const w = live.was.findLast(w => w.t <= at.t + 0.02), m = liveFrom([at.x, at.y, at.above], r), yaw = at.yaw + r.yaw;
      if (w) {
        if (!live.held && live.laid) live.held = { yaw: live.laid[0], away: live.laid.slice(1) };
        else if (!live.held) { const h = w.yaw - at.yaw, q = liveFrom([at.x, at.y, at.above], { yaw: h, away: [0, 0, 0] }); live.held = { yaw: h, away: w.p.map((v, i) => v - q[i]) }; live.lay = [live.id, h, ...live.held.away]; }
        const p = liveFrom(m, live.held), now = liveShift(w.p), k = Math.hypot(...p.map((v, i) => v - now.p[i])) < 1 ? 0.3 : 1, d = yaw + live.held.yaw - w.yaw - now.yaw;
        live.shift = { at: w.p, to: now.p.map((v, i) => v + k * (p[i] - v)), yaw: now.yaw + k * Math.atan2(Math.sin(d), Math.cos(d)) };
      }
    }
    if (live.held) { live.own = { yaw: live.held.yaw + r.yaw, away: liveFrom(r.away, live.held) }; return; }
  }
  const Q = qmat(S.q), yaw = Math.atan2(Q[3], Q[0]) - A.yaw, O = live.own, k = O ? 0.15 : 1, was = O ? O.yaw : yaw, y = was + k * Math.atan2(Math.sin(yaw - was), Math.cos(yaw - was)), c = Math.cos(y), s = Math.sin(y);
  const to = [S.p[0] - (c * A.x - s * A.y), S.p[1] - (s * A.x + c * A.y), S.p[2] - A.z];
  live.own = { yaw: y, away: O && Math.hypot(...to.map((v, i) => v - O.away[i])) < 1 ? O.away.map((v, i) => v + k * (to[i] - v)) : to };
}
// (F: { yaw, away }, a frame's way to another: own.. to the view's world, r's to the map's)
const liveFrom = (p, F) => { const c = Math.cos(F.yaw), s = Math.sin(F.yaw); return [F.away[0] + c * p[0] - s * p[1], F.away[1] + s * p[0] + c * p[1], F.away[2] + p[2]]; };
const liveTo = (p, F) => { const c = Math.cos(F.yaw), s = Math.sin(F.yaw), x = p[0] - F.away[0], y = p[1] - F.away[1]; return [c * x + s * y, -s * x + c * y, p[2] - F.away[2]]; };
// A followed drone's place, as its page has it (p, yaw), put right by the map: { p, yaw }, or null (drone-follow.js,
// log-replay.js). While the map has lost its place it goes on from the last one it knew, as the page has it move.
const liveShift = p => { const F = live.shift; if (!F) return { p, yaw: 0 }; const c = Math.cos(F.yaw), s = Math.sin(F.yaw), x = p[0] - F.at[0], y = p[1] - F.at[1]; return { p: [F.to[0] + c * x - s * y, F.to[1] + s * x + c * y, F.to[2] + p[2] - F.at[2]], yaw: F.yaw }; };
function livePose(p, yaw) {
  const A = SPACE_NOW.P.at; if (!live.on || !A) return null; const W = live.was, t = A.ms / 1000; if (W.length && t < W[W.length - 1].t) W.length = 0;   // (its Pi's clock, as `at` has it)
  W.push({ t, p: p.slice(), yaw }); if (W.length > 400) W.splice(0, 200); if (!live.held) return null;
  const o = liveShift(p); return { p: o.p, yaw: yaw + o.yaw };
}
const liveFromWorld = p => liveFrom(liveTo(p, live.own), live.r), liveToWorld = p => liveFrom(p, live.own);

/* ── a goal: the drone finds the way itself ── */
const liveGoes = () => live.on && SPACE_NOW.P.up && !(S.crashed && !droneOn());   // (it flies, by the live map)
// It is kept on the map, by Room Survey, which says it in the drone's own frame, for that drifts. None: said from here too, at once.
function liveGoal(p) {
  if (p && !(live.r?.metres && live.own)) return 'It doesn\'t know the room yet: a moment.';
  live.goal = p ? liveFromWorld(p) : null; if (!p && !liveLog()) spaceSay('space goal none');
  const turn = live.begun, here = () => turn === live.begun && live.on; live.goals++;
  livePost('/live/goal', { talk: live.talk, at: live.goal, since: live.line }).then(r => { live.goals--; if (here()) liveHear(r); }, e => { live.goals--; if (here() && p) { live.goal = null; pressNote('Go to', e.answered ? e.message : 'Room Survey doesn\'t answer.', 'warn'); } });
  return '';
}
// What to know before it is sent somewhere (go-spot.js, ground-map.js)
const liveGoNote = () => live.look ? '' : ' · only where it has flown: no camera looks level';
// The way it means to go, for the view: to its next turn and on to the goal
function liveWay() {
  if (!live.on || !live.goal || !live.own) return null; const N = liveNear(); if (!N || !(N[NEAR.way] > 0)) return null;
  const { to } = live.near.slice(), p = liveToWorld([to[0], to[1], SPACE_NOW.P.at.z]), end = [...liveToWorld(liveTo(live.goal, live.r)).slice(0, 2), S.p[2]];
  return Math.hypot(p[0] - end[0], p[1] - end[1]) < 0.1 ? [end] : [p, end];
}
// What the drone makes of it now, by the same map: near.js's values, or null
function liveNear() { const A = SPACE_NOW.P.at; return live.on && live.near?.have && A && SPACE_NOW.P.up ? live.near.at(A.x, A.y, A.z, A.yaw, performance.now() / 1000) : null; }

/* ── the surfaces, as they come ── */
async function liveLook(now) {
  live.asked = now; live.asking = true; const turn = live.begun;
  try {
    const r = await fetch(`${liveBase()}/live/surfaces?id=${live.id}&since=${live.age < 0 ? 0 : live.votes}&age=${live.age}`); if (!r.ok) return;
    const b = await r.arrayBuffer(); if (turn === live.begun && live.on) liveBlocks(b);
  } catch {} finally { live.asking = false; }
}
function liveGroup() {
  if (live.G) return live.G;
  const G = live.G = new THREE.Group(); G.userData.noPick = G.userData.aid = true; scene.add(G);   // (aid: no camera of the simulation sees it)
  live.ink = new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
  live.rim = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.28, depthWrite: false, side: THREE.DoubleSide });
  live.cells = new THREE.InstancedMesh(new THREE.PlaneGeometry(1, 1), live.rim, 48 * 48); live.cells.frustumCulled = false; live.cells.renderOrder = 22; live.cells.count = 0; live.cells.raycast = () => {}; live.cells.userData.aid = true; scene.add(live.cells);
  return G;
}
function liveBlocks(buf) {
  const v = new DataView(buf); if (buf.byteLength < 8 || v.getUint32(0, false) !== 0x4c4d5331) return;
  const n = v.getUint32(4, true), H = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 8, n))), G = liveGroup(); let k = 8 + n;
  if (H.age !== live.age) { liveClear(); live.age = H.age; }
  for (const [x, y, z, nv, nf] of H.blocks) {
    const key = x + ',' + y + ',' + z, old = live.blocks.get(key); if (old) { G.remove(old); old.geometry.dispose(); live.blocks.delete(key); }
    if (!nv) continue;
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(buf, k, 3 * nv), 3)); k += 12 * nv;
    g.setAttribute('color', new THREE.BufferAttribute(new Uint8Array(buf, k, 3 * nv), 3, true)); k += 3 * nv + 3 & ~3;
    g.setIndex(new THREE.BufferAttribute(new Uint16Array(buf, k, 3 * nf), 1)); k += 6 * nf + 3 & ~3;
    const m = new THREE.Mesh(g, live.ink); m.raycast = () => {}; live.blocks.set(key, m); G.add(m);
  }
  live.votes = H.votes; live.age = H.age;
}
function liveClear() { for (const m of live.blocks.values()) { live.G.remove(m); m.geometry.dispose(); } live.blocks.clear(); if (live.cells) live.cells.count = 0; live.shown = null; }
// Each frame: the map where the drone has it, and at its height what it keeps off
function liveScene() {
  const box = $('#liveMap'), show = live.on && !editMode && !worldTabOn(); if (box.hidden === show) box.hidden = !show;
  if (live.G) live.G.visible = live.cells.visible = show && !!live.own;
  if (!show) return;
  setText(box, liveSays()); box.dataset.tone = live.says in LIVE_SAYS ? 'warn' : '';
  if (!live.own || !live.G || !live.r) return;
  // map → the drone's frame → the world
  const r = live.r, O = live.own, H = live.held, a = H ? H.yaw : O.yaw - r.yaw, c = Math.cos(a), s = Math.sin(a), [x, y, z] = r.away;
  live.G.rotation.set(0, 0, a); live.G.position.set(...(H ? H.away : [O.away[0] - (c * x - s * y), O.away[1] - (s * x + c * y), O.away[2] - z]));
  if (live.shown === live.n) return; live.shown = live.n;
  const N = liveNear(); if (!N) { live.cells.count = 0; return; }
  const L = live.near.slice(), M = new THREE.Matrix4(), q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), O.yaw), up = SPACE_NOW.P.at.z, size = new THREE.Vector3(L.cell * 0.92, L.cell * 0.92, 1); let n = 0;
  for (let i = 0; i < L.flat.length; i++) if (L.flat[i] === 2) live.cells.setMatrixAt(n++, M.compose(new THREE.Vector3(...liveToWorld([(i % 48 + L.ox + 0.5) * L.cell, (Math.floor(i / 48) + L.oy + 0.5) * L.cell, up])), q, size));
  live.cells.count = n; live.cells.instanceMatrix.needsUpdate = true; live.rim.color.copy(colorOf('--bad'));
}
// In a few words what it is at. LIVE_SAYS: what is amiss, by its name (survey/live_drone.py says)
const LIVE_SAYS = { gone: 'Room Survey doesn\'t answer', away: '', wrong: '', silent: 'No word from the drone', mute: 'Its program doesn\'t say where it is', other: 'The drone runs another program than this page has', deaf: 'The drone\'s Pi software is from before Navigation: install the new one', without: 'The drone doesn\'t answer: it flies without the map', apart: 'Lost its place: looking for one it knows', lost: 'Lost its place: looking for one it knows' };
function liveSays() {
  if (live.says in LIVE_SAYS) return LIVE_SAYS[live.says] || live.why;
  if (live.says === 'starting' && !live.talk) return 'Starting the map…';
  if (live.says === 'ready' || !SPACE_NOW.P.up) return 'Maps the room once it flies';
  if (!live.r || live.says === 'waiting') return live.stray ? `Camera ${live.stray} on the Pi is no part of the design` : !live.heard.length && !(live.drone && cameraStreams().length) && performance.now() / 1000 - live.since > 4 ? 'No camera: nothing to map from' : 'Waiting for pictures';
  if (!live.r.metres) return 'Finding its place';
  const N = liveNear();
  if (N && N[NEAR.way] > 0) return { 1: `On its way: ${N[NEAR.left].toFixed(1)} m`, 2: 'There', 3: `No way there: ${N[NEAR.left].toFixed(1)} m off`, 4: live.look ? 'Looking for a way on' : 'No camera looks level: it goes only where it has flown' }[N[NEAR.way]];
  return N && N[NEAR.nearest] < 1 ? `Mapping. Nearest thing: ${N[NEAR.nearest].toFixed(1)} m` : 'Mapping';
}
if (typeof TELEMETRY !== 'undefined') TELEMETRY.listeners.add(() => { if (live.goal && typeof pilot !== 'undefined' && pilot.held.size) liveGoal(null); });   // (you took over)
