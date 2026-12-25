'use strict';
// Navigation: the room mapped while the drone flies in it, and the drone kept off what is in the way
// (docs/map-navigation.md, "The live map"). Three computers share the work:
//   the drone   sends what it knows of itself and its cameras' pictures, and flies by the light map (the flight program's nav)
//   Room Survey on this computer (survey/live_flight.py) finds the drone's place by them, lays their depth into surfaces, and
//               makes the light map around the drone
//   this page   passes both on, and draws the surfaces as they grow and what the drone keeps off
// Any number of cameras, looking any way (camera-source.js: where each one's pictures come from). The pictures of about one
// moment go together. One that looks down sees a thing as high as the drone only from close by: with others the drone also sees
// what is ahead, and turns so that one of them looks where it flies.
// The same for the drone connected, the simulated one and a flight log played (nobody is told then).
// A flight's map begins when it lifts off: its frame is the drone's own (space.js).
const LIVE_TALK = 2;   // of what this page and Room Survey say to each other (survey/live_flight.py VERSION)
const LIVE = LL_DEFAULTS.settings.liveMap;   // hz, width, quality: the pictures (JPEGs', 0: as they are); clear [m]: kept free around the drone's own size; tall [m]: and over and under it; look [s]: how often the surfaces are asked for; say [s]: how often a goal and its size are said again
const live = { on: false, id: null, says: 'off', why: '', busy: false, pics: new Map(), heard: new Map(), told: null, sent: -1e9, near: null, r: null, votes: 0, age: -1, asked: 0, asking: false, G: null, blocks: new Map(), own: null, held: null, shift: null, was: [], goal: null, goalSaid: false, bodyT: -1e9, goalT: -1e9, n: 0, begun: 0, late: 0, since: 0, cams: {} };
const liveBase = () => surveyCompanionOrigin();
const liveLog = () => !!TELEMETRY.source?.log;
// What the pictures should be like now (space.js): the live map wants them bigger than the floor's stitching does
const livePictures = () => live.on ? { w: LIVE.width, hz: LIVE.hz, quality: LIVE.quality } : null;

/* ── on and off ── */
async function liveSet(on) {
  if (on === live.on) return;
  if (!on) {
    const id = live.id; Object.assign(live, { on: false, id: null, says: 'off', r: null, goal: null, own: null, held: null, shift: null, was: [] }); live.begun++; live.pics.clear(); live.heard.clear();
    if (!liveLog()) spaceSay('space off'); if (id) livePost('/live/stop', { id }).catch(() => {});
    liveClear(); vbSync(); return;
  }
  live.on = true; live.says = 'starting'; vbSync();
  await liveBegin();
}
const livePost = async (path, body) => {
  const raw = body instanceof Uint8Array, r = await fetch(liveBase() + path, { method: 'POST', headers: { 'Content-Type': raw ? 'application/octet-stream' : 'application/json' }, body: raw ? body : JSON.stringify(body) });
  const o = await r.json().catch(() => ({})); if (!r.ok) throw Object.assign(Error(o.error || r.statusText), { answered: true }); return o;
};
// A new flight, a new map
async function liveBegin() {
  if (!live.on) return;
  const turn = ++live.begun; Object.assign(live, { id: null, says: 'starting', told: null, sent: -1e9, r: null, votes: 0, age: -1, own: null, held: null, shift: null, was: [], near: new NearMap(), bodyT: -1e9, goalT: -1e9 }); live.pics.clear(); live.heard.clear(); liveClear();
  if (!liveLog()) spaceSay('space off');
  try {
    const o = await livePost('/live/start', {}); if (turn !== live.begun || !live.on) return;
    if (o.version !== LIVE_TALK) { live.on = false; live.says = 'off'; vbSync(); pressNote('Navigation', o.version > LIVE_TALK ? 'Reload this page: Room Survey is newer.' : 'Restart Room Survey: it is older than this page.', 'warn'); return; }
    live.id = o.id; live.says = 'ready'; live.since = performance.now() / 1000;
  }
  catch (e) {
    if (turn !== live.begun || !live.on) return;
    live.on = false; live.says = 'off'; vbSync();
    pressNote('Navigation', e.answered ? 'Restart Room Survey: it is from before Navigation.' : 'Room Survey isn\'t running on this computer. It makes the map.', 'warn');
  }
}

/* ── the pictures out, the light map in ── */
// A picture, with where the drone was then (space.js spaceLook): kept until those of its moment go. A newer one of the same
// camera takes its place.
function livePicture(p, A) {
  if (!live.on || !live.id) return; let X = p.X, pos = p.pos, rad = p.rad, k = p.k, cam = p.cam || 'flow';
  if (p.n > 0) {   // (one of the Pi's others: the design has where it is, and its lens if the Pi doesn't say)
    const c = cameraOfPi(p.n); if (!c) { live.stray = p.n; return; } const M = cameraMount(c), l = cameraLens(M.s), r = rad[1] > 0 ? rad[1] : l.wide / p.w; cam = String(c.id); X = M.X; pos = M.pos; k = l.k; rad = [rad[0] < 0 ? -r : r, r];
  }
  const [a, b, c, d] = p.M || [1, 0, 0, 1], size = X ? 1 : Math.hypot(a, c) || 1, mirrored = rad[0] < 0, m = (mirrored ? -1 : 1) / size;
  X ||= [[a * m, -b / size, 0], [c * m, -d / size, 0], [0, 0, -1]];   // (the camera's right, down and ahead, in the drone's axes. The flow camera looks down)
  let grey = p.grey; if (mirrored) { grey = new Uint8Array(p.w * p.h); for (let y = 0; y < p.h; y++) for (let x = 0; x < p.w; x++) grey[y * p.w + x] = p.grey[y * p.w + p.w - 1 - x]; }
  if (live.pics.has(cam)) live.late++;
  live.heard.set(cam, performance.now() / 1000);
  live.pics.set(cam, { A, X, grey, head: { cam, t: A.t, w: p.w, h: p.h, rad: Math.abs(rad[1]) * size, ...(p.plain ? { k: null } : k === undefined ? {} : { k }), turn: X.flat().map(v => +v.toFixed(6)), at: pos.map(v => +v.toFixed(4)) } });
}
// The streams go straight to Room Survey: here they are only named. None for the simulated drone, nor for a log
function liveStreams() { return droneOn() && !liveLog() ? cameraStreams() : []; }
// With each word of the drone's: whether the pictures of a moment are together. Those of all cameras heard lately, or what there
// is after a while (one got lost on the way); with streams alone, as often as pictures are wanted
function liveTick() {
  if (!live.on || !live.id || live.busy) return; const now = performance.now() / 1000, streams = liveStreams(), each = 1 / LIVE.hz;
  if (live.pics.size) {
    const all = [...live.heard].every(([cam, t]) => live.pics.has(cam) || now - t > 4 * each); live.held0 ||= now;
    if (!all && now - live.held0 < 0.6 * each) return;
  } else if (!streams.length || now - live.sent < each) return;
  live.held0 = 0; live.sent = now; liveSend(streams);
}
// Its way since the last time, as Room Survey takes it (survey/live_cameras.py Ways)
function liveWays() {
  const rows = []; for (const A of SPACE_NOW.ring) { if (live.told !== null && (A.ms - live.told | 0) <= 0) continue; const ux = A.up[0], uy = A.up[1], uz = Math.sqrt(Math.max(0, 1 - ux * ux - uy * uy)); rows.push([+(A.ms / 1000).toFixed(3), ...[Math.atan2(uy, uz), Math.asin(-ux), A.yaw, A.x, A.y, A.above].map(v => +v.toFixed(5)), A.sure === false ? 0 : 1]); }
  return rows.slice(-200);
}
async function liveSend(streams) {
  const N = [...live.pics.values()], ring = SPACE_NOW.ring, last = ring[ring.length - 1]; if (!last) return; live.pics.clear(); live.busy = true;
  const turn = live.begun, A = N.length ? N.reduce((a, b) => b.A.t > a.A.t ? b : a).A : { ...last, t: last.ms / 1000 }, ways = liveWays(), told = last.ms;
  live.look = liveLooks([...N.map(p => p.head).map(h => ({ ...h, rad: h.rad * h.w })), ...streams]);
  try {
    const head = { id: live.id, t: A.t, now: +(last.ms / 1000 + (performance.now() - SPACE_NOW.heard) / 1000).toFixed(4), ways, range: A.range > 0 ? +A.range.toFixed(3) : null, ...rangeMount(), pictures: N.map(p => p.head), streams };
    const text = new TextEncoder().encode(JSON.stringify(head)), body = new Uint8Array(4 + text.length + N.reduce((n, p) => n + p.grey.length, 0)); let k = 4 + text.length;
    new DataView(body.buffer).setUint32(0, text.length, true); body.set(text, 4); for (const p of N) { body.set(p.grey, k); k += p.grey.length; }
    const r = await livePost('/live/see', body); if (turn === live.begun && live.on) { live.told = told; if (r.state === 'waiting') { if (!live.r) live.cams = r.cams; } else liveHear(r, { t: A.t, x: A.x, y: A.y, above: A.above, yaw: A.yaw }); live.cams = r.cams; }
  } catch (e) {
    if (turn === live.begun && live.on) { if (e.answered && /ended/.test(e.message)) liveBegin(); else { live.says = 'away'; live.why = e.message; } }
  } finally { live.busy = false; }
}
function liveHear(r, at) {
  live.r = r; live.n++; live.says = r.apart ? 'apart' : r.state;
  const t = brt?.rt?.t ?? 0, now = performance.now() / 1000, tell = !liveLog();
  if (now - live.bodyT > LIVE.say) { live.bodyT = now; const l = liveBody(); if (l) { live.near.line(l, now); if (tell) spaceSay(l); } }
  for (const l of r.lines) { live.near.line(l, now); if (tell) spaceSay(l); }
  livePlace(at); liveGoalSay(now);
  if ((r.votes !== live.votes || r.age !== live.age) && now - live.asked > LIVE.look && !live.asking) liveLook(now);
}
// Which way its cameras look, level: a bit for each of the 16 directions round its nose (runner/nav/near_core.h `body`), those
// well inside a picture. On its way the drone turns until one of them sees where it flies.
function liveLooks(cams) {
  let bits = 0;
  for (const { turn: T, rad, k } of cams) {
    const half = k === null ? Math.atan(rad / 2) : rad / 2, most = Math.max(0.2, half - 0.6);
    for (let i = 0; i < 16; i++) { const a = i * Math.PI / 8, c = Math.cos(a), s = Math.sin(a), z = c * T[2] + s * T[5]; if (z > 0.1 && Math.abs(Math.atan2(c * T[0] + s * T[3], z)) < most && Math.abs(Math.atan2(c * T[1] + s * T[4], z)) < 0.7 * half) bits |= 1 << i; }
  }
  return bits;
}
// How much room it needs and which of its program's values say where it is (runner/nav/near_core.h `body`)
function liveBody() {
  const C = rtNow()?.C, show = C?.panel.pi.show; if (!show) return null;
  const at = ['mapX', 'mapY', 'above', 'headingNow'].map(k => show.indexOf(C.panel.goals?.[k] ?? RT_GOALS[k])); if (at.some(i => i < 0)) return null;
  return `space body ${(routeRadius() - ROUTE_MAP.margin + LIVE.clear).toFixed(2)} ${LIVE.tall.toFixed(2)} ${at.join(' ')} ${live.look || 0}`;
}

/* ── where its frame is in the view ── */
// The way from the drone's own frame to the world. The simulated drone is where it is, and the map goes along with what it
// thinks, eased. A real one, or a log's, is known by its own reckoning alone, which drifts: there the map stays where it was
// begun (held: from the map to the world), and the drone is shown where the map has it (livePose). at: the drone at the picture answered.
function livePlace(at) {
  const A = SPACE_NOW.P.at, r = live.r; if (!A) return;
  if ((droneOn() || liveLog()) && (live.held || r.metres && !r.apart)) {
    if (r.state === 'tracking' && !r.apart && at) {
      const w = live.was.findLast(w => w.t <= at.t + 0.02), m = liveFrom([at.x, at.y, at.above], r), yaw = at.yaw + r.yaw;
      if (w) {
        if (!live.held) { const h = w.yaw - yaw, F = { yaw: h, away: [0, 0, 0] }, q = liveFrom(m, F); live.held = { yaw: h, away: w.p.map((v, i) => v - q[i]) }; }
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
  const A = SPACE_NOW.P.at; if (!live.on || !A) return null; const W = live.was; if (W.length && A.t < W[W.length - 1].t) W.length = 0;
  W.push({ t: A.t, p: p.slice(), yaw }); if (W.length > 400) W.splice(0, 200); if (!live.held) return null;
  const o = liveShift(p); return { p: o.p, yaw: yaw + o.yaw };
}
const liveFromWorld = p => liveFrom(liveTo(p, live.own), live.r), liveToWorld = p => liveFrom(p, live.own);

/* ── a goal: the drone finds the way itself ── */
const liveGoes = () => live.on && SPACE_NOW.P.up && !(S.crashed && !droneOn());   // (it flies, by the live map)
// It is kept on the map, and said in the drone's own frame, which drifts, again and again.
function liveGoal(p) {
  if (p && !live.r?.metres) return 'It doesn\'t know the room yet: a moment.';
  live.goal = p ? liveFromWorld(p) : null; live.goalT = -1e9; if (!p) { live.near?.line('goal none', 0); if (!liveLog()) spaceSay('space goal none'); } else liveGoalSay(performance.now() / 1000); return '';
}
function liveGoalSay(now) {
  if (!live.goal || !live.r || liveLog() || now - live.goalT < LIVE.say / 5) return; live.goalT = now;
  const [x, y] = liveTo(live.goal, live.r), l = `space goal ${x.toFixed(2)} ${y.toFixed(2)}`; live.near.line(l, now); spaceSay(l);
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
  setText(box, liveSays()); box.dataset.tone = /^(away|lost|apart|unsure)$/.test(live.says) ? 'warn' : '';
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
// In a few words what it is at
function liveSays() {
  const N = liveNear();
  if (live.says === 'away') return 'Room Survey doesn\'t answer';
  if (live.says === 'starting' && !live.id) return 'Starting the map…';
  if (!SPACE_NOW.P.up) return liveBody() ? 'Maps the room once it flies' : 'Its program doesn\'t say where it is';
  if (!live.r) return !live.heard.size && !liveStreams().length && live.id && performance.now() / 1000 - live.since > 4 ? 'No camera: nothing to map from' : 'Waiting for pictures';
  if (live.says === 'apart' || live.says === 'lost') return 'Lost its place: looking for one it knows';
  if (!live.r.metres) return 'Finding its place';
  if (N && N[NEAR.way] > 0) return { 1: `On its way: ${N[NEAR.left].toFixed(1)} m`, 2: 'There', 3: `No way there: ${N[NEAR.left].toFixed(1)} m off`, 4: live.look ? 'Looking for a way on' : 'No camera looks level: it goes only where it has flown' }[N[NEAR.way]];
  return N && N[NEAR.nearest] < 1 ? `Mapping. Nearest thing: ${N[NEAR.nearest].toFixed(1)} m` : 'Mapping';
}
if (typeof TELEMETRY !== 'undefined') TELEMETRY.listeners.add(() => { if (live.goal && typeof pilot !== 'undefined' && pilot.held.size) liveGoal(null); });   // (you took over)
