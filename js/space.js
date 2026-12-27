'use strict';
// The space around the drone, on the ground side (docs/flight-program.md, "The space around it"). The drone's own map
// (the flight program's space()) is small and light: 16 by 16 squares that move along with it, and forget. This keeps
// the whole floor of a flight, finer, from what its telemetry says (rtGoals' map), and sends back what the drone has
// forgotten as it comes near it again: `space floor X Y Z …` (runner/pi/space_in.h). What it sends is advice; without
// this page the drone flies on its own map.
// One frame, the drone's: 0, 0, 0 where it lifted off; x ahead and y left as it faced when it armed; z up [m].
const SPACE = { cell: 0.1, least: 3, every: 0.5, most: 10, reach: 1.6, even: 0.12 };
const spaceNew = () => ({ cells: new Map(), up: false, n: 0, at: null, baro0: null, baro: null, baroT: null, way: [], pi: new Map(), sendT: -1e9 });
// The drone's map as the page knows it: its squares' width, how many, how long it remembers (the program's constants)
const spacePi = C => ({ cell: +C?.mapCell || 0.25, n: 16, keep: +C?.mapKeep || 120 });
const spaceKey = (x, y, cell) => [Math.floor(x / cell), Math.floor(y / cell)];
const spaceSlot = (i, j, n) => (i - n * Math.floor(i / n)) + n * (j - n * Math.floor(j / n));

// A telemetry sample into it. Returns the space.
function spaceStep(P, s, pi = spacePi()) {
  const m = s?.goals?.map; if (!m) return P;
  const t = s.time, D = Math.PI / 180, a = s.attitude || {}, roll = (a.roll || 0) * D, pitch = (a.pitch || 0) * D, yaw = (m.yaw ?? a.yaw ?? 0) * D, c = Math.cos(yaw), q = Math.sin(yaw);
  const up = m.x !== 0 || m.y !== 0 || m.above !== 0;
  if (up && !P.up) { P.cells.clear(); P.pi.clear(); P.way.length = 0; }   // (lifted off: another start, another map. Landed, the last one stays to look at)
  P.up = up;
  // the barometer from where it stood, its noise (decimetres) calmed
  if (Number.isFinite(s.baro)) {
    const dt = P.baroT == null ? 0 : Math.max(0, Math.min(1, t - P.baroT)), b = P.baroT == null ? s.baro : P.baro; P.baroT = t;
    P.baro = b + (s.baro - b) * Math.min(1, dt / 1.5);
    if (!up) P.baro0 = P.baro0 == null ? s.baro : P.baro0 + (s.baro - P.baro0) * Math.min(1, dt / 5);
  }
  P.at = { x: m.x, y: m.y, z: m.above, yaw, floor: m.floor, near: m.near, seen: m.seen > 0, t, ms: s.ms ?? Math.round(t * 1000) };
  if (!up) return P;
  const w = P.way; if (!w.length || Math.hypot(w[w.length - 1][0] - m.x, w[w.length - 1][1] - m.y) > 0.05) { w.push([m.x, m.y]); if (w.length > 2000) w.splice(0, 500); }
  if (!(m.seen > 0)) return P;
  // where the beam met the floor, and how high that is. What the drone itself doubts is left out: it says when it is another floor
  const range = s.goals.range > 0 ? s.goals.range : 0, upX = -Math.sin(pitch), upY = Math.sin(roll), upZ = Math.sqrt(Math.max(0, 1 - upX * upX - upY * upY));
  const z = range ? m.above - range * upZ : m.floor; if (Math.abs(z - m.floor) > SPACE.even) return P;
  const bx = range * upX, by = range * upY, x = m.x + c * bx - q * by, y = m.y + q * bx + c * by, [i, j] = spaceKey(x, y, SPACE.cell), k = i + ',' + j, o = P.cells.get(k);
  if (!o || Math.abs(o.z - z) > SPACE.even) P.cells.set(k, { i, j, z, n: 1, t }); else { o.n = Math.min(50, o.n + 1); o.z += (z - o.z) / o.n; o.t = t; }
  P.n++;
  { const [pi0, pj0] = spaceKey(x, y, pi.cell); P.pi.set(spaceSlot(pi0, pj0, pi.n), { id: pi0 + ',' + pj0, t }); }
  return P;
}
// What the drone has forgotten (or overwritten) near it, as the command's lines: [] when there is nothing to say. Each of
// its squares gets the highest of the finer ones in it that were read often enough.
function spaceBack(P, t, pi = spacePi()) {
  if (!P.up || !P.at || t - P.at.t > 1) return [];
  const S = new Map();
  for (const o of P.cells.values()) {
    if (o.n < SPACE.least) continue;
    const x = (o.i + 0.5) * SPACE.cell, y = (o.j + 0.5) * SPACE.cell; if (Math.max(Math.abs(x - P.at.x), Math.abs(y - P.at.y)) > SPACE.reach) continue;
    const [i, j] = spaceKey(x, y, pi.cell), id = i + ',' + j, was = P.pi.get(spaceSlot(i, j, pi.n)); if (was && was.id === id && t - was.t < pi.keep) continue;
    const e = S.get(id); if (!e) S.set(id, { i, j, z: o.z }); else e.z = Math.max(e.z, o.z);
  }
  const near = [...S.values()].map(e => ({ ...e, x: (e.i + 0.5) * pi.cell, y: (e.j + 0.5) * pi.cell })).sort((a, b) => Math.hypot(a.x - P.at.x, a.y - P.at.y) - Math.hypot(b.x - P.at.x, b.y - P.at.y)).slice(0, SPACE.most);
  for (const e of near) P.pi.set(spaceSlot(e.i, e.j, pi.n), { id: e.i + ',' + e.j, t });
  return near.length ? ['space floor ' + near.map(e => `${+e.x.toFixed(3)} ${+e.y.toFixed(3)} ${e.z.toFixed(2)}`).join(' ')] : [];
}
// The floor along a line through the drone, forward (its nose's way): [[forward m, height or null] …] each step m
function spaceCut(P, half, step = SPACE.cell) {
  const A = P.at, out = []; if (!A) return out;
  const c = Math.cos(A.yaw), s = Math.sin(A.yaw);
  for (let f = -half; f <= half + 1e-9; f += step) {
    let best = null;
    for (const l of [0, 0.1, -0.1, 0.2, -0.2]) { const [i, j] = spaceKey(A.x + c * f - s * l, A.y + s * f + c * l, SPACE.cell), o = P.cells.get(i + ',' + j); if (o) { best = o.z; break; } }
    out.push([f, best]);
  }
  return out;
}
// Its height for the gauges and the card: above the floor, as the drone has it; a program that doesn't say: the
// rangefinder, or the barometer (whose zero is anywhere).
function heightNow(s) {
  const g = s?.goals; if (g?.height !== undefined) return g.height;
  return s?.baro ?? s?.height;
}

// Where the drone was at a moment (ms of the pictures' clock), from the samples kept around it; null: not known well enough
function spacePose(s, ms) {
  const m = s.goals?.map, a = s.attitude, D = Math.PI / 180; if (!m || !a || !(m.x !== 0 || m.y !== 0 || m.above !== 0)) return null;
  const r = (a.roll || 0) * D, p = (a.pitch || 0) * D, g = s.gyro || [0, 0, 0], v = s.goals.speed;
  const yaw = (m.yaw ?? a.yaw ?? 0) * D, h = s.goals.hold === undefined || s.goals.hold === 2 ? s.goals.place : null, c = Math.cos(yaw), q = Math.sin(yaw);
  return { ms, t: ms / 1000, spot: h ? [m.x - c * h.forward + q * h.left, m.y - q * h.forward - c * h.left] : null, x: m.x, y: m.y, above: m.above, floor: m.floor, even: Math.abs(m.near - m.floor) < 0.1 && m.seen > 0, yaw, up: [-Math.sin(p), Math.cos(p) * Math.sin(r)], range: s.goals.range > 0 ? s.goals.range : 0, sure: !(s.goals.knows < 0.3), turn: Math.hypot(...g) * D, speed: v ? Math.hypot(v.forward, v.left) : 0 };
}
function spaceAt(ring, ms) {
  const after = (a, b) => (a - b) | 0; let k = ring.length - 1; if (k < 1 || after(ring[k].ms, ms) < 0) return null;
  while (k > 0 && after(ring[k].ms, ms) > 0) k--;
  const A = ring[k], B = ring[k + 1] || A, gap = after(B.ms, A.ms); if (after(ms, A.ms) < 0 || gap > 250) return null;
  const u = gap > 0 ? after(ms, A.ms) / gap : 0, mix = (a, b) => a + (b - a) * u, turn = Math.atan2(Math.sin(B.yaw - A.yaw), Math.cos(B.yaw - A.yaw));
  if (Math.hypot(B.x - A.x, B.y - A.y) > 0.6) return null;   // (its map was put right meanwhile, or it started again)
  return { t: ms / 1000, spot: B.spot, x: mix(A.x, B.x), y: mix(A.y, B.y), above: mix(A.above, B.above), floor: B.floor, even: A.even && B.even, yaw: A.yaw + turn * u, up: [mix(A.up[0], B.up[0]), mix(A.up[1], B.up[1])], range: B.range, sure: spaceSure(ring, ms), turn: Math.max(A.turn, B.turn), speed: Math.max(A.speed, B.speed) };
}
// Whether it knew its speed all along, for as long as a picture's way goes back [0.5 s]
function spaceSure(ring, ms) { for (let k = ring.length - 1; k >= 0; k--) { const d = ms - ring[k].ms | 0; if (d > 500) break; if (d >= 0 && ring[k].sure === false) return false; } return true; }

/* ── the page's: the drone connected, or the simulated one ── */
const SPACE_NOW = { P: spaceNew(), asked: 0, deaf: false, F: floorNew(), ring: [], pics: [], part: null, says: null, saysT: -1e9 };   // deaf: the Pi's software is older than `space`. F: the stitched floor (floor-match.js)
const SPACE_PIC = (({ width: w, ...o }) => ({ w, ...o }))(typeof LL_DEFAULTS !== 'undefined' ? LL_DEFAULTS.settings.floorPictures : { width: 80, hz: 3, quality: 80 });   // (small: they match as well as ones twice as wide. quality: the JPEGs', 0: as they are)
// The pictures, live, for as long as a page asks (runner/pi/cam_live.h): said with each hello, when the link is to carry them
const spacePic = () => (typeof livePictures === 'function' && livePictures()) || SPACE_PIC;   // (the live map's are bigger: live-map.js)
const spaceLive = () => typeof live !== 'undefined' && live.on;
const spaceWatch = () => { const { hz, w, quality } = spacePic(); if (DL.info?.flags & 256 && dlLink().pictures && !spaceLive()) dlRaw(new Uint8Array([0x76, hz, w & 255, w >> 8, 0, quality])); };   // (with Navigation Room Survey asks for them itself: survey/live_drone.py)
// A piece of a picture ('V'): the whole of it once all are here; one with a piece lost is left
function spacePiece(b, dv) {
  if (b.length < 13 || spaceLive()) return; const k = b[1], n = b[2], cam = b[3], ms = dv.getUint32(4, true), id = dv.getUint32(8, true), parts = SPACE_NOW.part ||= new Map(); let W = parts.get(cam);   // (cam: 0 the flow camera, else one of the Pi's others)
  if (!W || W.id !== id || W.n !== n) parts.set(cam, W = { id, n, got: 0, d: [] });
  if (!W.d[k]) { W.d[k] = b.slice(12); W.got++; } if (W.got < n) return;
  parts.delete(cam); const all = new Uint8Array(W.d.reduce((a, d) => a + d.length, 0)); let at = 0; for (const d of W.d) { all.set(d, at); at += d.length; }
  const v = new DataView(all.buffer), w = v.getUint16(0, true), h = v.getUint16(2, true), f = i => v.getFloat32(4 + 4 * i, true), d = all.subarray(52); if (!w || !h || d.length > w * h) return;
  const there = grey => spacePicture({ n: cam, w, h, level: f(2), rad: [f(3), f(4)], M: [f(5), f(6), f(7), f(8)], pos: [f(9), f(10), f(11)], grey }, ms);
  if (d.length === w * h) there(d); else if (d[0] === 0xFF && d[1] === 0xD8) SPACE_NOW.unpack = (SPACE_NOW.unpack || Promise.resolve()).then(() => spaceGrey(d, w, h)).then(g => { if (SPACE_NOW.part === parts) there(g); }).catch(() => {});   // (one after the other, as they came; none once the drone is another)
}
// The grey bytes of a JPEG (runner/pi/grey_jpeg.c)
async function spaceGrey(d, w, h) {
  const b = await createImageBitmap(new Blob([d], { type: 'image/jpeg' }), { colorSpaceConversion: 'none' }), c = spaceGrey.c ||= document.createElement('canvas'); c.width = w; c.height = h;
  const g = c.getContext('2d', { willReadFrequently: true }); g.drawImage(b, 0, 0, w, h); b.close(); const p = g.getImageData(0, 0, w, h).data, o = new Uint8Array(w * h); for (let i = 0; i < o.length; i++) o[i] = p[4 * i]; return o;
}
// A picture taken at ms: matched once the telemetry of that moment is here. With Navigation it is the live map's, which knows the place better
function spacePicture(p, ms) { if (spaceLive()) { livePicture(p, ms); return; } const Q = SPACE_NOW.pics, mine = q => (q.p.cam || q.p.n || 0) === (p.cam || p.n || 0); Q.push({ p, ms }); if (Q.filter(mine).length > 4) Q.splice(Q.findIndex(mine), 1); spaceLook(); }
// The gauge's word on it, while pictures come
function spaceMatch() {
  const r = SPACE_NOW.says; if (!r || performance.now() / 1000 - SPACE_NOW.saysT > 5) return undefined;
  return r.what === 'match' ? `±${Math.round(100 * r.sure)} cm` : { new: 'New floor', plain: 'Plain floor', unsure: 'Unsure', moving: 'Too quick', high: 'Too high or low', uneven: 'Uneven floor' }[r.what];
}
function spaceLook() {
  const N = SPACE_NOW, last = N.ring[N.ring.length - 1];
  while (N.pics.length && last && ((last.ms - N.pics[0].ms) | 0) >= 0) {
    const { p, ms } = N.pics.shift(), A = spaceAt(N.ring, ms); if (!A) continue;
    if (p.n || p.cam && p.cam !== 'flow') continue;
    const r = A.even ? floorStep(N.F, p, A) : { what: 'uneven' }; N.says = r; N.saysT = performance.now() / 1000;
    const fix = floorFix(N.F, r, A.t); if (fix && !TELEMETRY.source.log) spaceSay(`space fix ${fix.x.toFixed(3)} ${fix.y.toFixed(3)} 0 ${fix.sure.toFixed(3)}`);
  }
}
function spaceSay(line) {
  if (typeof droneOn === 'function' && droneOn()) { if (!SPACE_NOW.deaf && dlCommand(line)) SPACE_NOW.asked++; return; }
  const pi = brt?.rt?.pi; if (pi && /^space (map|body|goal|off)\b/.test(line)) { (pi.near ||= new NearMap()).line(line, brt.rt.t); return; }
  if (pi) { const v = line.split(' ').slice(2).map(Number); if (line.startsWith('space fix')) pi.fix = v; else for (let i = 0; i + 2 < v.length; i += 3) (pi.tiles ||= []).push(v.slice(i, i + 3)); }
}
// Its answers, kept from the card's list: true when it was one
function spaceHears(reply) {
  if (/^space: (\d+ pieces of floor taken|fix taken|goal taken|no goal|navigation off|not taken)/.test(reply)) return true;
  if (!SPACE_NOW.asked || !reply.startsWith('? status')) return false;
  SPACE_NOW.asked = 0; SPACE_NOW.deaf = true; return true;
}
// The simulated drone's cameras: the world from where they sit, small and grey as dfb_flow makes it, without what is only drawn
// for you (onboard-cam.js onboardHideAids), and with a grain on every surface, the ground too: the map's own are plain. The
// grain lies on the surfaces themselves, so it moves in the picture as they do: that is what the maps are made from. As much of
// it as the map's setting Floor texture says; how it looks: simCamera in defaults/settings.json. shade: how bright a white
// surface is (a white one leaves no room for a grain); grain: how strong; sizes: [m, how much of it], from sand to stains, so
// that there is something to see from near and far.
const SPACE_SIM = { rt: null, cam: null, next: 0, d: null, lens: null };
const glslNum = v => { const t = String(+v); return /[.e]/.test(t) ? t : t + '.0'; };
const spaceLens = ({ shade, grain, sizes }) => `precision highp float; precision highp int; uniform sampler2D tC, tZ; uniform mat4 there; uniform vec2 size; uniform float grain, light; uniform int seed; in vec2 vUv; out vec4 o;
  const int SIZES = ${sizes.length}; const vec2 S[SIZES] = vec2[SIZES](${sizes.map(z => `vec2(${z.map(glslNum)})`)});
  float H(int i, int j, int k) { uint h = uint(i) * 374761393u + uint(j) * 668265263u + uint(k) * 974711u; h = (h ^ (h >> 13)) * 1274126177u; return float((h ^ (h >> 16)) >> 8) / 16777216.0; }
  float N(vec2 p, int k) { vec2 f = fract(p), u = f * f * (3.0 - 2.0 * f); ivec2 i = ivec2(floor(p)); return mix(mix(H(i.x, i.y, k), H(i.x + 1, i.y, k), u.x), mix(H(i.x, i.y + 1, k), H(i.x + 1, i.y + 1, k), u.x), u.y) - 0.5; }
  void main() {
    float z = texture(tZ, vUv).r, g = 0.0; vec4 p = there * vec4(2.0 * vec3(vUv, z) - 1.0, 1.0), e = there * vec4(2.0 * vUv - 1.0, -1.0, 1.0); vec3 at = p.xyz / p.w, eye = e.xyz / e.w, way = at - eye, c = texture(tC, vUv).rgb; ivec2 k = ivec2(vUv * size);
    bool thing = z < 1.0; if (!thing && eye.z > 0.0 && way.z < -1e-4 * length(way)) { at = eye - way * eye.z / way.z; thing = true; }   // (the ground is drawn into no depth: where the look meets it)
    vec2 q = at.xy + vec2(0.73, 0.41) * at.z; float wide = length(fwidth(at));   // (a pixel there [m]: what is finer than that is a blur)
    if (thing) for (int i = 0; i < SIZES; i++) g += S[i].y * N(q / S[i].x, i + 1) * (1.0 - smoothstep(0.35 * S[i].x, S[i].x, wide));
    o = vec4(vec3((c.r + 2.0 * c.g + c.b) / 4.0 * (thing ? ${glslNum(shade)} * (1.0 + ${glslNum(grain)} * grain * g) : 1.0) * light + 6.0 / 255.0 * (H(k.x, k.y, seed) - 0.5)), 1.0);
  }`;
function spaceSimLens(w, h) {
  const X = SPACE_SIM; if (X.rt && X.rt.width === w) return X; X.rt?.depthTexture.dispose(); X.rt?.dispose(); X.out?.dispose();
  X.rt = new THREE.WebGLRenderTarget(w, h); X.rt.depthTexture = new THREE.DepthTexture(w, h, THREE.UnsignedIntType); X.out = new THREE.WebGLRenderTarget(w, h, { depthBuffer: false }); X.d = new Uint8Array(4 * w * h); X.cam ||= new THREE.PerspectiveCamera(60, 1, 0.01, 60);
  X.lens ||= (() => { const mat = new THREE.ShaderMaterial({ glslVersion: THREE.GLSL3, depthTest: false, depthWrite: false, uniforms: { tC: { value: null }, tZ: { value: null }, there: { value: new THREE.Matrix4() }, size: { value: new THREE.Vector2() }, grain: { value: 0 }, light: { value: 1 }, seed: { value: 1 } }, vertexShader: 'out vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }', fragmentShader: spaceLens(LL_DEFAULTS.settings.simCamera) });
    const s = new THREE.Scene(), q = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), mat); q.frustumCulled = false; s.add(q); return { mat, s, cam: new THREE.Camera() }; })();
  const u = X.lens.mat.uniforms; u.tC.value = X.rt.texture; u.tZ.value = X.rt.depthTexture; u.size.value.set(w, h); return X;
}
function spaceSimPicture(s, ms = Math.round(s.time * 1000)) {
  const X = SPACE_SIM, P = spacePic(), F = typeof est !== 'undefined' && est.drv?.flow?.c, own = TELEMETRY.source === TELEMETRY_SIM, on = spaceLive(); if (s.time < X.next - 1) X.next = X.seed = 0;   // (a new start: the same grain again, so the same flight)
  if (s.time < X.next || typeof renderer === 'undefined' || !SPACE_NOW.P.up) return; X.next = s.time + 1 / P.hz;
  // (the simulated drone's: all of them for the live map, else the flow camera; the connected one's: those its settings give to the simulator)
  const now = own ? { p: S.p, q: S.q } : on && !TELEMETRY.source.log && follow.now; if (!now) return;
  const cams = own ? cameraShots(now.p, now.q, F, on ? '' : 'flow') : cameraShots(now.p, now.q, null, 'sim');
  for (const c of cams) { const w = P.w, h = w * 3 / 4, rad = c.across / w; spacePicture({ w, h, level: 1, rad: [rad, rad], M: c.M, X: c.X, pos: c.pos, cam: c.cam, plain: true, grey: spaceSimShot(w, h, rad, c) }, own ? ms : now.ms); }
}
function spaceSimShot(w, h, rad, { ps, Rs }) {
  const X = SPACE_SIM; spaceSimLens(w, h); const C = X.cam, u = X.lens.mat.uniforms, col = k => new THREE.Vector3(Rs[k], Rs[3 + k], Rs[6 + k]), was = drone.visible, shade = shadowMesh?.visible;
  C.fov = 2 * Math.atan(h / 2 * rad) * 180 / Math.PI; C.aspect = w / h; C.updateProjectionMatrix(); C.position.set(...ps); C.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(col(0), col(1), col(2))); C.updateMatrixWorld();
  u.there.value.multiplyMatrices(C.matrixWorld, C.projectionMatrixInverse); u.grain.value = envr.texture; u.light.value = Math.min(1, envr.light); u.seed.value = X.seed = (X.seed || 1) + 1 | 0;
  onboardHideAids(true, true); drone.visible = false; if (shadowMesh) shadowMesh.visible = false;   // (the disc under it is the view's, not in the world)
  try {
    dayPlain(() => { renderer.setRenderTarget(X.rt); renderer.clear(); renderer.render(scene, C); });
    renderer.setRenderTarget(X.out); renderer.render(X.lens.s, X.lens.cam); renderer.readRenderTargetPixels(X.out, 0, 0, w, h, X.d);
  } finally { renderer.setRenderTarget(null); drone.visible = was; if (shadowMesh) shadowMesh.visible = shade; onboardHideAids(false); }
  const grey = new Uint8Array(w * h); for (let y = 0, i = 0; y < h; y++) for (let x = 0, k = 4 * (h - 1 - y) * w; x < w; x++, k += 4) grey[i++] = X.d[k];
  return grey;
}
if (typeof TELEMETRY !== 'undefined') TELEMETRY.listeners.add(s => {
  const N = SPACE_NOW; if (!s) { Object.assign(N, { P: spaceNew(), asked: 0, deaf: false, F: floorNew(), ring: [], pics: [], part: null, says: null }); if (typeof liveSource === 'function') liveSource(); return; }
  const C = rtNow()?.C, pi = spacePi(C?.constants), was = N.P.up, P = spaceStep(N.P, s, pi);
  if (P.up && !was) { N.F = floorNew(); N.ring.length = N.pics.length = 0; }   // (another start, another floor)
  const A = spacePose(s, s.ms ?? Math.round(s.time * 1000)); if (A) { N.ring.push(A); if (N.ring.length > 300) N.ring.splice(0, 100); spaceLook(); }
  if (spaceLive()) liveWord(s);
  if (TELEMETRY.source === TELEMETRY_SIM || spaceLive()) spaceSimPicture(s);
  if (TELEMETRY.source.log || s.time - P.sendT < SPACE.every) return;   // (a log replayed: nobody to tell)
  P.sendT = s.time; if (C?.panel.slow !== false) for (const l of spaceBack(P, s.time, pi)) spaceSay(l);   // (a program without a part on the Pi has nobody to keep it)
});
if (typeof module !== 'undefined') module.exports = { spacePose, spaceAt, SPACE, spaceNew, spaceStep, spaceBack, spaceCut, spacePi, heightNow };
