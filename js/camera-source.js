'use strict';
// Where the pictures of each of the drone's cameras come from, and how each sits on it. Navigation (live-map.js) takes any number of
// them, looking any way. The simulated drone's are the simulator's. The connected one's come from where each camera's own settings say
// (Pictures from: c.camera.from), in any mix:
//   pi      a camera plugged into the drone's Pi: camera number n of its programs (dfb_flow --camera N, docs/pi-suite.md), by the drone's own link
//   http    a video board or a network camera that streams by itself, over a link of its own: its address. Room Survey reads it
//           (survey/live_cameras.py), since a page may not read another computer's pictures, and finds out how late it is
//   sim     the simulator, from where the drone is shown: a camera it doesn't have, looking at the map here
// The flow sensor's camera needs none of this: it is the Pi's, and always there.
const CAMERA_FROM = { none: 'Not connected', pi: 'The drone\'s Pi', http: 'A video stream', sim: 'The simulator' };
const cameraFrom = c => Object.hasOwn(CAMERA_FROM, c.camera?.from || '') ? c.camera.from : 'none';
const cameraNumber = c => Math.max(1, Math.round(+c.camera?.n || 1));
// A camera part on the drone: ahead, left and up of its view in the drone's axes (R's columns), and where it is
function cameraMount(c) {
  const s = cameraSpec(c), P = poseOf(c, angleTrue), R = m3m(m3m(P.R, massRot(c)), eulerR(0, -s.tilt, s.pan));
  return { s, R, pos: P.p, X: [[-R[1], -R[2], R[0]], [-R[4], -R[5], R[3]], [-R[7], -R[8], R[6]]] };   // (X: its right, down and ahead)
}
// Its lens, for a picture one wide: the angle at its middle, and how it bends (k: r = f a (1 + k a²); null: straight lines stay straight)
function cameraLens(s) {
  const a = s.fov * D2R; return s.lens === 'equidistant' ? { wide: a, k: 0 } : s.lens === 'equisolid' ? { wide: 4 * Math.sin(a / 4), k: -1 / 24 } : s.lens === 'stereographic' ? { wide: 4 * Math.tan(a / 4), k: 1 / 12 } : { wide: 2 * Math.tan(Math.min(s.fov, 170) * D2R / 2), k: null };
}
// The flow sensor's own camera, drawn as a part too: its pictures are the flow sensor's
function cameraIsFlow(c, flow = cfg.comps.find(s => s.type === 'sensor' && s.kind === 'flow')) {
  if (!flow) return false; const { R, pos } = cameraMount(c); return R[6] < -0.97 && Math.hypot(...pos.map((v, i) => v - (flow.pos?.[i] || 0))) < 0.12;
}
// Those parts that are on the drone now
const camerasOn = () => cameraParts().filter(c => typeof onBoard !== 'function' || onBoard(c));
// The streams of the connected drone's cameras, as Room Survey takes them
function cameraStreams() {
  return camerasOn().filter(c => cameraFrom(c) === 'http' && c.camera.url).map(c => { const M = cameraMount(c), l = cameraLens(M.s); return { cam: String(c.id), url: c.camera.url, rad: +l.wide.toFixed(5), k: l.k, turn: M.X.flat().map(v => +v.toFixed(6)), at: M.pos.map(v => +v.toFixed(4)) }; });
}
// Cameras to draw a picture for, the drone at p turned by q: the simulated one's all (flow: its flow sensor's part, if it has one), or
// only those the connected one's settings give to the simulator. As space.js draws them: where it is, its right, up and back.
function cameraShots(p, q, flow, only) {
  const B = qmat(q), out = [], F = flow && sensorSpot(flow);
  if (F) { const M = knownMount(flow); out.push({ cam: 'flow', ps: F.ps, Rs: F.Rs, across: 1.6, M: [M[0], M[1], M[3], M[4]], pos: flow.pos || [0, 0, 0] }); }
  for (const c of camerasOn()) {
    if (only && cameraFrom(c) !== only) continue; const { s, R, pos, X } = cameraMount(c);
    if (!only && cameraIsFlow(c)) continue;
    out.push({ cam: String(c.id), ps: add(p, m3v(B, pos)), Rs: m3m(B, [-R[1], R[2], -R[0], -R[4], R[5], -R[3], -R[7], R[8], -R[6]]), across: 2 * Math.tan(Math.min(s.fov, LIVE.across) * D2R / 2), X, pos });
  }
  return out;
}
// The rangefinder the drone tells its height by (as sensors.js has it: the one on the flow camera's board, else the flow camera's own), as
// Room Survey takes it: where it is on the drone, and which way it looks. {}: the design has none
function rangeMount() {
  const flow = sensorsOf('flow')[0], c = sensorsOf('tof').find(t => !flow || wiredTo(t) === wiredTo(flow)) || flow; if (!c) return {};
  const M = knownMount(c); return { sits: (c.pos || [0, 0, 0]).map(v => +v.toFixed(4)), beam: [-M[2], -M[5], -M[8]].map(v => +v.toFixed(5)) };
}
// The part whose pictures the Pi sends as its camera n
const cameraOfPi = n => camerasOn().find(c => cameraFrom(c) === 'pi' && cameraNumber(c) === n);

/* ── a stream looked at: its settings try it, and the corner of the view shows it ── */
const streamSee = new Map();   // address → { img, says, at, busy, asked }
function streamLook(url, hz = 5) {
  let v = streamSee.get(url); if (!v) streamSee.set(url, v = { img: null, about: null, says: 'Connecting', at: -1e9, busy: false, n: 0 });
  const now = performance.now(); if (v.busy || now - v.at < 1000 / hz) return v; v.busy = true; v.at = now;
  livePost('/live/camera', { url }).then(r => { v.about = r; v.says = r.says || (r.picture ? '' : 'Connecting'); if (r.picture) { const i = new Image(); i.onload = () => { v.img = i; v.n++; }; i.src = 'data:image/jpeg;base64,' + r.picture; } },
    e => { v.says = e.answered ? (/Unknown|Expected|Invalid command/.test(e.message) ? 'Restart Room Survey: it is from before this' : e.message) : 'Room Survey reads it: start it on this computer'; }).finally(() => { v.busy = false; });
  return v;
}
// In a few words: how it comes
function streamSays(v) {
  const a = v.about; if (v.says || !a) return v.says || 'Connecting';
  return [a.size && `${a.size[0]}×${a.size[1]}`, a.hz && `${Math.round(a.hz)} a second`, a.late != null ? `${Math.max(0, a.late).toFixed(2)} s late` : ''].filter(Boolean).join(' · ');
}
// What flying with it found, where that isn't what the design says: how it sits (live-map.js), how wide it sees
function cameraFinds(c) {
  const off = live.cams?.[String(c.id)]?.off, s = cameraSpec(c), a = cameraFrom(c) === 'http' && streamSee.get(c.camera.url)?.about, by = a && a.fit > 0.8 ? a.scale : 1, l = cameraLens(s), wide = 2 * Math.atan(l.wide / by / 2) / D2R;
  return [off >= 3 && `Navigation finds it turned ${off.toFixed(0)}° from how it sits here.`, Math.abs(by - 1) > 0.2 && l.k === null && `By its turns it sees about ${wide.toFixed(0)}° across, not ${s.fov.toFixed(0)}°.`].filter(Boolean).join(' ');
}
// The part's settings (ui.js, computers-ui.js)
function cameraSourceFields(c, changed, rerender) {
  const flow = cfg.comps.find(s => s.type === 'sensor' && s.kind === 'flow'); if (cameraIsFlow(c, flow) && hardwarePart(computers(), flow, cfg.comps).driver === 'picam') return [el('p', { class: 'hint', text: 'The flow sensor\'s camera. Its pictures come by the drone\'s own link.' })];
  const o = c.camera, from = cameraFrom(c), id = `f-${c.id}-camFrom`, pick = UI.select({ id }, ...Object.entries(CAMERA_FROM).map(([k, text]) => el('option', { value: k, text }))), out = [];
  pick.value = from; pick.addEventListener('change', () => { if (pick.value === 'none') delete o.from; else o.from = pick.value; changed(); rerender(); });
  out.push(el('div', { class: 'field' }, el('label', { for: id, text: 'Pictures from' }), pick));
  if (from === 'pi') {
    const n = UI.input({ type: 'number', id: id + 'N', min: 1, max: 15, step: 1, value: cameraNumber(c) }); n.addEventListener('change', () => { o.n = clamp(Math.round(+n.value) || 1, 1, 15); n.value = o.n; changed(); });
    out.push(el('div', { class: 'field' }, el('label', { for: id + 'N', text: 'Camera number on the Pi' }), n));
  }
  if (from === 'http') {
    const u = UI.input({ type: 'url', id: id + 'Url', value: o.url || '', placeholder: 'http://192.168.4.1:81/stream', spellcheck: 'false', autocomplete: 'off' }), says = el('p', { class: 'hint steady', role: 'status' }), pic = el('img', { alt: 'What it shows now', hidden: true, class: 'cam-try' });
    u.addEventListener('change', () => { o.url = u.value.trim().slice(0, 300); if (!o.url) delete o.url; changed(); });
    u.setAttribute('aria-label', 'Its address'); out.push(hardwareField('Its address', u), pic, says);
    let was = null; const tick = setInterval(() => { if (!says.isConnected) return clearInterval(tick); if (!says.offsetParent) return;
      if (!o.url) { setText(says, 'http, https or rtsp'); pic.hidden = true; return; } const v = streamLook(o.url, 3); setText(says, streamSays(v)); pic.hidden = !v.img || !!v.says; if (v.img && v.img !== was) { was = v.img; pic.src = v.img.src; } }, 200);
  }
  if (from !== 'none') { const p = el('p', { class: 'hint', hidden: true }), tick = setInterval(() => { if (!p.isConnected) return clearInterval(tick); const t = cameraFinds(c); if (p.hidden !== !t) p.hidden = !t; setText(p, t); }, 500); out.push(p); }
  out.push(el('p', { class: 'hint', text: { none: 'For the connected drone. The simulated one\'s come from the simulator.', pi: 'Its program on the Pi says the same number: dfb_flow --camera N.', http: 'A video board or a network camera, by its own link. Room Survey reads it.', sim: 'Drawn here, from where the connected drone is shown.' }[from] }));
  return out;
}
