'use strict';
// The ground map: the room from above as the drone has seen it while Navigation is on, a card of the Navigation tab (or over the
// 3D view, if it is put there: card-over.js). Room Survey draws it from the pictures of all its cameras (survey/live_ground.py);
// here the drone, its way, its goal and what it keeps off are drawn over it. A click sends the drone there, as Go to does.
// The wheel, a pinch and dragging zoom and move it, as maps do. Until then it shows all of itself, or what fits around the
// drone; ⌖ goes back to that.
const GROUND = LL_DEFAULTS.settings.groundMap;   // look [s]: how often its pieces are asked for; draw [s]: and drawn; least, most [m]: across, at least and at most; stands [m]: from this high over the floor a thing stands on it; tint: how much of its colour that gives way to; closest [m]: across, as near as it zooms; step: a zoom button's; wheel: the wheel's, a px of it
const ground = { tiles: new Map(), votes: 0, age: -1, id: null, side: 1.28, asked: -1e9, asking: false, drawn: -1e9, el: null, path: [], fit: null, hand: null, reach: null };   // fit: { x, y: what is in the middle [m], k [px a metre] }; hand: { k, at } while zoomed or moved by hand, at: null while it still goes along with the drone; reach: all there is to see

const groundOn = () => live.on && !!live.id && !editMode && !worldTabOn() && !!fleet.selected && !(typeof bench !== 'undefined' && bench.on);

async function groundAsk(now) {
  ground.asked = now; ground.asking = true; const id = live.id;
  try {
    const r = await fetch(`${liveBase()}/live/ground?id=${id}&since=${ground.age < 0 ? 0 : ground.votes}&age=${ground.age}`); if (!r.ok) return;
    const b = await r.arrayBuffer(); if (id === live.id) groundTake(b);
  } catch {} finally { ground.asking = false; }
}
// "LMG1", the length of a JSON head { votes, age, n: squares a side, side [m], step [m], tiles: [[i, j], …] }, it; then each piece's
// colours (n × n × 3) and heights (n × n: 0 not seen, 1 the floor, and so many steps over it), row by row from its low y
function groundTake(buf) {
  const v = new DataView(buf); if (buf.byteLength < 8 || v.getUint32(0, false) !== 0x4c4d4731) return;
  const len = v.getUint32(4, true), H = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 8, len))), n = H.n, stands = 1 + GROUND.stands / H.step; let k = 8 + len;
  const first = !ground.tiles.size;
  if (H.age !== ground.age) { ground.tiles.clear(); ground.age = H.age; }
  const c = colorOf('--accent'), ink = [c.r, c.g, c.b].map(v => 255 * v);
  for (const [i, j] of H.tiles) {
    const rgb = new Uint8Array(buf, k, 3 * n * n), high = new Uint8Array(buf, k + 3 * n * n, n * n); k += 4 * n * n;
    const T = document.createElement('canvas'); T.width = T.height = n; const g = T.getContext('2d'), im = g.createImageData(n, n);
    for (let y = 0, a = 0; y < n; y++) for (let x = 0; x < n; x++, a++) {
      const h = high[a], o = 4 * ((n - 1 - y) * n + x); if (!h) continue; const t = h > stands ? GROUND.tint : 0, edge = t && [a - 1, a + 1, a - n, a + n].some((b, q) => (q > 1 || (q ? x < n - 1 : x > 0)) && high[b] && high[b] <= stands) ? 1 : t;
      for (let q = 0; q < 3; q++) im.data[o + q] = rgb[3 * a + q] * (1 - edge) + ink[q] * edge; im.data[o + 3] = 255;
    }
    g.putImageData(im, 0, 0); ground.tiles.set(i + ',' + j, { i, j, T });
  }
  ground.votes = H.votes; ground.side = H.side; if (first) ground.fit = null;
}
// The card: under the Navigation tab's first. Without Navigation, how to begin
{
  const map = overWatch(el('canvas', { role: 'img', 'aria-label': 'The room from above, as the drone has seen it' })), says = el('small'), none = el('p', { class: 'hint gs-none' }, 'The room from above, drawn as the drone flies. ', UI.button({ class: 'btn sm', type: 'button', text: 'Turn on Navigation', onclick: () => vbFn('navigate').press() })), key = (text, title, onclick) => UI.button({ class: 'btn', type: 'button', text, title, 'aria-label': title, onclick }), follow = key('⌖', 'All of it, along with the drone', () => { ground.hand = null; ground.drawn = -1e9; });
  const shot = el('div', { class: 'gs-shot', hidden: true }, map, el('div', { class: 'map-keys' }, key('+', 'Closer', () => groundStep(GROUND.step)), key('−', 'Farther', () => groundStep(1 / GROUND.step)), follow));
  const box = UI.section({ class: 'sec gs-picture', id: 'groundMapSec' }, el('h2', {}, 'Ground map ', says), none, shot); document.querySelector('#paneNavigation > section').before(box); robotWords(box);
  const at = e => { const r = map.getBoundingClientRect(), F = ground.fit; return F && [F.x + (e.clientX - r.left - r.width / 2) / F.k, F.y - (e.clientY - r.top - r.height / 2) / F.k]; };
  map.addEventListener('click', e => { const p = at(e); if (!p || slid) return; const why = liveGoes() ? userAction('goto', [...p, S.p[2]].map(v => +v.toFixed(3))) : robotFlies() ? 'It flies there once it is up.' : 'It goes there once its program runs.'; if (why) pressNote('Go to', why, 'warn'); });
  // One finger or the mouse moves it, two zoom it: what was under their middle stays under it
  const down = new Map(), mid = () => { const r = map.getBoundingClientRect(), P = [...down.values()], x = P.reduce((s, p) => s + p[0], 0) / P.length, y = P.reduce((s, p) => s + p[1], 0) / P.length; return { x: x - r.left - r.width / 2, y: y - r.top - r.height / 2, wide: P.length > 1 ? Math.hypot(P[0][0] - P[1][0], P[0][1] - P[1][1]) : 0 }; };
  let slid = false, from = null, wheelT = -1e9, wheelOurs = false;
  map.addEventListener('pointerdown', e => { if (e.button !== 0) return; if (!down.size) { slid = false; from = [e.clientX, e.clientY]; } down.set(e.pointerId, [e.clientX, e.clientY]); map.setPointerCapture(e.pointerId); if (down.size > 1) slid = true; });
  map.addEventListener('pointermove', e => {
    if (!down.has(e.pointerId)) return; if (!slid && Math.hypot(e.clientX - from[0], e.clientY - from[1]) < 5) return; if (!slid) { slid = true; down.set(e.pointerId, from); map.classList.add('is-held'); }
    const a = mid(); down.set(e.pointerId, [e.clientX, e.clientY]); const b = mid(); groundMove(a, b, a.wide > 10 && b.wide > 10 ? b.wide / a.wide : 1);
  });
  const up = e => { down.delete(e.pointerId); if (!down.size) map.classList.remove('is-held'); }; map.addEventListener('pointerup', up); map.addEventListener('pointercancel', up);
  // (a scroll through the tab that comes by the map goes on: only one begun on it zooms)
  document.addEventListener('wheel', e => { if (e.timeStamp - wheelT > 250) wheelOurs = e.target === map; wheelT = e.timeStamp; }, { capture: true, passive: true });
  map.addEventListener('wheel', e => { if (!wheelOurs && !e.ctrlKey) return; e.preventDefault(); const r = map.getBoundingClientRect(), p = { x: e.clientX - r.left - r.width / 2, y: e.clientY - r.top - r.height / 2 }; groundMove(p, p, Math.exp(-e.deltaY * [1, 16, r.height][e.deltaMode] * GROUND.wheel * (e.ctrlKey ? 6 : 1))); }, { passive: false });
  map.addEventListener('pointermove', e => { const p = !down.size && at(e); map.title = p ? `Go here · ${Math.hypot(p[0] - S.p[0], p[1] - S.p[1]).toFixed(1)} m${liveGoNote()}` : ''; });
  ground.el = { box, map, says, none, shot, follow };
}
// What is at a (from the middle of the map [px]) comes to b, and all of it z times as big
function groundMove(a, b, z) {
  const F = ground.fit, R = ground.reach; if (!F || !R) return; const k = clamp(F.k * z, R.least, R.most), x = F.x + a.x / F.k - b.x / k, y = F.y - a.y / F.k + b.y / k;
  ground.hand = { k, at: [clamp(x, R.lo[0], R.hi[0]), clamp(y, R.lo[1], R.hi[1])] }; ground.drawn = -1e9;
}
// A zoom button: about the middle, or about the drone while it goes along with it
function groundStep(z) { const F = ground.fit, R = ground.reach; if (!F || !R) return; ground.hand = { k: clamp((ground.hand?.k ?? F.k) * z, R.least, R.most), at: ground.hand?.at || null }; ground.drawn = -1e9; }
// Each frame (ui.js)
function groundFrame() {
  const E = ground.el; if (E.shot.hidden === live.on) { E.shot.hidden = !live.on; E.none.hidden = live.on; setText(E.says, ''); }
  if (!groundOn()) return;
  const now = performance.now() / 1000;
  if (ground.id !== live.id) { Object.assign(ground, { id: live.id, votes: 0, age: -1, fit: null, path: [], hand: null, reach: null }); ground.tiles.clear(); }
  if (now - ground.drawn < GROUND.draw) return; ground.drawn = now;
  const P = ground.path, last = P[P.length - 1]; if (SPACE_NOW.P.up && (!last || Math.hypot(last[0] - S.p[0], last[1] - S.p[1]) > 0.08)) { P.push([S.p[0], S.p[1]]); if (P.length > 3000) P.splice(0, 1000); }
  if (!overSeen(E.map)) return;   // (its way is kept, seen or not)
  if (live.r?.metres && now - ground.asked > GROUND.look && !ground.asking) groundAsk(now);
  const w = E.map.clientWidth, h = E.map.clientHeight, dpr = Math.min(2, devicePixelRatio || 1); if (w < 20 || h < 20) return;
  if (E.map.width !== Math.round(w * dpr) || E.map.height !== Math.round(h * dpr)) { E.map.width = Math.round(w * dpr); E.map.height = Math.round(h * dpr); }
  groundDraw(E, w, h, dpr);
}
// The map's frame → the world, as the surfaces have it (live-map.js liveScene)
function groundFrameOf() { const r = live.r, O = live.own, M = live.held; if (!r || !O) return null; if (M) return M; const a = O.yaw - r.yaw, c = Math.cos(a), s = Math.sin(a), [x, y] = r.away; return { yaw: a, away: [O.away[0] - (c * x - s * y), O.away[1] - (s * x + c * y), 0] }; }
function groundDraw(E, w, h, dpr) {
  const g = E.map.getContext('2d'), M = groundFrameOf(), side = ground.side, css = n => getComputedStyle(E.box).getPropertyValue(n).trim() || '#888';
  g.setTransform(1, 0, 0, 1, 0, 0); g.clearRect(0, 0, E.map.width, E.map.height);
  setText(E.says, !live.r?.metres ? 'once it knows the room' : ground.tiles.size ? '' : 'no floor seen yet');
  // all of it, the drone in it; what doesn't fit goes along with the drone
  let lo = [S.p[0] - 0.5, S.p[1] - 0.5], hi = [S.p[0] + 0.5, S.p[1] + 0.5]; const c = M ? Math.cos(M.yaw) : 1, s = M ? Math.sin(M.yaw) : 0, to = (x, y) => [M.away[0] + c * x - s * y, M.away[1] + s * x + c * y];
  if (M) for (const { i, j } of ground.tiles.values()) for (const [a, b] of [[0, 0], [1, 0], [0, 1], [1, 1]]) { const p = to((i + a) * side, (j + b) * side); for (const q of [0, 1]) { lo[q] = Math.min(lo[q], p[q]); hi[q] = Math.max(hi[q], p[q]); } }
  const hand = ground.hand, span = [0, 1].map(q => clamp(hi[q] - lo[q], GROUND.least, GROUND.most)), all = Math.min(w / Math.max(span[0], hi[0] - lo[0]), h / Math.max(span[1], hi[1] - lo[1])), k = hand?.k ?? Math.min(w / span[0], h / span[1]), mid = hand?.at || [w, h].map((n, q) => { const half = n / k / 2, m = (lo[q] + hi[q]) / 2; return hi[q] - lo[q] <= 2 * half ? m : clamp(S.p[q], lo[q] + half, hi[q] - half); }), was = ground.fit, ease = was && !hand ? 0.2 : 1; ground.reach = { lo, hi, least: all / 2, most: w / GROUND.closest };
  if (E.follow.hidden === !!hand) E.follow.hidden = !hand;
  const F = ground.fit = { k: was ? was.k + ease * (k - was.k) : k, x: was ? was.x + ease * (mid[0] - was.x) : mid[0], y: was ? was.y + ease * (mid[1] - was.y) : mid[1] }, X = p => w / 2 + (p[0] - F.x) * F.k, Y = p => h / 2 - (p[1] - F.y) * F.k;
  if (M) for (const { i, j, T } of ground.tiles.values()) {
    const o = to(i * side, (j + 1) * side), z = F.k * side / T.width; g.setTransform(dpr * z * c, -dpr * z * s, dpr * z * s, dpr * z * c, dpr * X(o), dpr * Y(o)); g.imageSmoothingEnabled = z > 1; g.drawImage(T, 0, 0, T.width + 0.3 / z, T.height + 0.3 / z);
  }
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const line = (P, ink, wide) => { if (P.length < 2) return; g.strokeStyle = ink; g.lineWidth = wide; g.lineJoin = 'round'; g.beginPath(); P.forEach((p, n) => n ? g.lineTo(X(p), Y(p)) : g.moveTo(X(p), Y(p))); g.stroke(); };
  // what it keeps off at its height, the path flown, the way it goes
  const N = live.near?.have && live.own && liveNear() ? live.near.slice() : null;
  if (N) { g.fillStyle = css('--bad'); g.globalAlpha = 0.35; const z = Math.max(1.5, N.cell * F.k); for (let i = 0; i < N.flat.length; i++) if (N.flat[i] === 2) { const p = liveToWorld([(i % 48 + N.ox + 0.5) * N.cell, (Math.floor(i / 48) + N.oy + 0.5) * N.cell, 0]); g.fillRect(X(p) - z / 2, Y(p) - z / 2, z, z); } g.globalAlpha = 1; }
  line(ground.path, css('--panel'), 3); line(ground.path, css('--ink-2'), 1.25);
  const way = liveWay(); if (way) { line([S.p, ...way], css('--panel'), 4); line([S.p, ...way], css('--mark'), 2); const e = way[way.length - 1]; g.strokeStyle = css('--mark'); g.lineWidth = 2; g.beginPath(); g.arc(X(e), Y(e), 5, 0, 7); g.stroke(); }
  const Q = qmat(S.q), yaw = Math.atan2(Q[3], Q[0]), dir = [Math.cos(yaw), -Math.sin(yaw)], x = X(S.p), y = Y(S.p), r = 8; g.beginPath(); g.moveTo(x + r * dir[0], y + r * dir[1]);
  for (const a of [2.5, Math.PI, -2.5]) { const q = a === Math.PI ? 0.35 * r : r; g.lineTo(x + q * (dir[0] * Math.cos(a) - dir[1] * Math.sin(a)), y + q * (dir[0] * Math.sin(a) + dir[1] * Math.cos(a))); }
  g.closePath(); g.fillStyle = css('--mark'); g.strokeStyle = css('--panel'); g.lineWidth = 1.5; g.fill(); g.stroke();
}
