'use strict';
// Daylight, drawn: the sky with its sun, moon, stars and clouds, the ground, the light and the shadows, rain, snow and
// haze. Settings → View switches it (the layer "day"), and has the hour and the weather. Off, the view is the plain one:
// the same lights, colours and background as without this file.
// The numbers come from daylight-model.js. It reads the map's environment and changes nothing of it: a flight is the
// same with it on, off, at night or in a storm. What a simulated sensor sees of the view is drawn plain (dayPlain).
//   day.live   it is what the view draws now (it steps aside while a design is edited, if that's ticked)
//   day.tone   the sky is 'light' or 'dark': what is drawn over it (lines, arrows, the drone) takes that palette
// The walls and the ground take the theme's own colours (--day-… in css/tokens.css), light or dark.

const DAY_LS = 'liftlab.daylight';
const day = { ...DAY_DEF.start, live: false, tone: null, now: null, to: null, sig: '', off: [0, 0, 0, 0], fall: [0, 0, 0], drift: [0, 0, 0], wind: [0, 0], flash: 0, flashAt: 0, snowed: 0, wetted: 0, t: 0, sweep: 0, humT: 0, hum: 50, city: -1 };
{
  let s = null; try { s = JSON.parse(localStorage.getItem(DAY_LS) || 'null'); } catch (e) {}
  if (s && Number.isFinite(s.hour)) day.hour = dayClamp(s.hour, 0, 24 - DAY_STEP / 60);
  if (s && (s.weather === 'auto' || Object.hasOwn(DAY_DEF.weathers, s.weather))) day.weather = s.weather;
  if (s && typeof s.plainEdit === 'boolean') day.plainEdit = s.plainEdit;
}
function daySet(o) {   // { hour, weather, plainEdit }: any of them
  if (Number.isFinite(o.hour)) day.hour = dayClamp(o.hour, 0, 24 - DAY_STEP / 60);
  if (o.weather === 'auto' || Object.hasOwn(DAY_DEF.weathers, o.weather ?? '')) day.weather = o.weather;
  if (typeof o.plainEdit === 'boolean') day.plainEdit = o.plainEdit;
  try { localStorage.setItem(DAY_LS, JSON.stringify({ hour: day.hour, weather: day.weather, plainEdit: day.plainEdit })); } catch (e) {}
  document.dispatchEvent(new Event('daylight'));
}
const dayEditing = () => editMode || (typeof bench !== 'undefined' && bench.on) || (typeof partImport !== 'undefined' && partImport.active);
const dayWanted = () => !!view.day && !(day.plainEdit && dayEditing());
const dayTheme = () => document.documentElement.dataset.theme || (matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light');
const dayStill = matchMedia('(prefers-reduced-motion: reduce)');
// The map's environment, as far as it shows. Its humidity is a field, a number or a formula of the place: read where the view looks.
function dayEnv() {
  const now = performance.now();
  if (now - day.humT > 500) { day.humT = now; day.hum = typeof worldField === 'function' && worldField('humidity') ? worldFieldAt('humidity', cam.target.toArray()) : 50; }
  return { wind: envr.wind, light: envr.light, texture: envr.texture, ambient: envr.ambient, pressure: envr.pressure, humidity: day.hum };
}

/* ───────── what the shaders share ───────── */
const dayU = Object.fromEntries(Object.entries({ Zenith: 3, Horizon: 3, Glow: 3, SunC: 3, MoonC: 3, Cloud: 3, Shade: 3, Sun: 3, Moon: 3, Grass: 3, Grass2: 3, Pave: 3, Water: 3, Window: 3 })
  .map(([k]) => ['d' + k, { value: new THREE.Vector3() }]));
for (const k of ['GlowK', 'Disc', 'MoonK', 'Cover', 'Stars', 'Flash', 'Fog', 'Far', 'Lit', 'Snow', 'Wet', 'WaterK', 'Grain', 'Extent', 'Scale', 'T']) dayU['d' + k] = { value: 0 };
dayU.dDrift = { value: new THREE.Vector4() }; dayU.dNoise = { value: null };
const DAY_GLSL_AIR = `
uniform vec3 dZenith, dHorizon, dGlow, dSun; uniform float dGlowK, dFog, dFar;
vec3 dayAir(vec3 d) {   // the air that way, no clouds: the horizon's colour, the zenith's above it, and the sun's glow low down
  float h = max(d.z, 0.0), a = max(dot(normalize(d.xy + vec2(1e-5)), normalize(dSun.xy + vec2(1e-5))), 0.0);
  vec3 c = mix(dHorizon, dZenith, 1.0 - exp(-h * 3.4));
  return mix(c, dGlow, clamp(dGlowK * (0.12 + 0.88 * a * a * a) * exp(-h * 5.5), 0.0, 1.0));
}
float dayHaze(float far) { float f = far * dFog; return max(1.0 - exp(-f * f), smoothstep(0.45, 0.97, far / dFar)); }
float dayHash(vec2 p) { vec3 q = fract(vec3(p.xyx) * 0.1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }`;

// One tile of noise, made once: R clouds (its values spread evenly, so a cover of 0.4 covers 0.4), G and B finer ones
function dayNoise() {
  const N = 512, R = mulberry32(20261223), d = new Uint8Array(4 * N * N);
  const field = (from, octaves, fall) => {
    const out = new Float32Array(N * N);
    for (let o = 0, n = from, amp = 1; o < octaves; o++, n *= 2, amp *= fall) {
      const g = Float32Array.from({ length: n * n }, R), xs = new Int32Array(N), ks = new Float32Array(N);
      for (let i = 0; i < N; i++) { const x = i * n / N, k = x - Math.floor(x); xs[i] = Math.floor(x); ks[i] = k * k * k * (k * (k * 6 - 15) + 10); }
      for (let y = 0, at = 0; y < N; y++) {
        const j = xs[y] * n, j1 = (xs[y] + 1) % n * n, v = ks[y];
        for (let x = 0; x < N; x++, at++) { const i = xs[x], i1 = (i + 1) % n, u = ks[x], a = g[j + i] + (g[j + i1] - g[j + i]) * u, b = g[j1 + i] + (g[j1 + i1] - g[j1 + i]) * u; out[at] += amp * (a + (b - a) * v); }
      }
    }
    return out;
  };
  [field(4, 6, 0.52), field(16, 5, 0.6), field(64, 3, 0.8)].forEach((f, c) => {   // (evenly: a value becomes its rank)
    let lo = Infinity, hi = -Infinity; for (const v of f) { if (v < lo) lo = v; if (v > hi) hi = v; }
    const bins = new Float64Array(4097), k = 4096 / (hi - lo); for (const v of f) bins[Math.floor((v - lo) * k)]++;
    for (let i = 1; i < bins.length; i++) bins[i] += bins[i - 1];
    for (let i = 0; i < f.length; i++) d[4 * i + c] = 255 * bins[Math.floor((f[i] - lo) * k)] / f.length;
  });
  const t = new THREE.DataTexture(d, N, N, THREE.RGBAFormat); t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.magFilter = THREE.LinearFilter; t.minFilter = THREE.LinearMipmapLinearFilter; t.generateMipmaps = true; t.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy()); t.needsUpdate = true;
  return t;
}

/* ───────── the sky ───────── */
const dayG = new THREE.Group(); dayG.visible = false; scene.add(dayG);
const dayOwn = m => { m.raycast = () => {}; m.userData.noPick = true; m.frustumCulled = false; dayG.add(m); return m; };
function dayBuildSky() {
  const mat = new THREE.ShaderMaterial({ depthTest: false, depthWrite: false, fog: false, side: THREE.BackSide, uniforms: { ...dayU, dProj: { value: new THREE.Matrix4() } },
    vertexShader: 'uniform mat4 dProj; varying vec3 vD; void main() { vD = position; gl_Position = dProj * vec4(mat3(viewMatrix) * position, 1.0); }',
    fragmentShader: `${DAY_GLSL_AIR}
uniform vec3 dSunC, dMoon, dMoonC, dCloud, dShade; uniform float dDisc, dMoonK, dCover, dStars, dFlash; uniform vec4 dDrift; uniform sampler2D dNoise; varying vec3 vD;
void main() {
  vec3 d = normalize(vD), c = dayAir(d); float s = max(dot(d, dSun), 0.0), m = dot(d, dMoon), up = smoothstep(-0.005, 0.02, d.z);
  if (dStars > 0.01 && d.z > 0.0) {
    vec3 p = d * 62.0, cell = floor(p); float h = dayHash(cell.xy + cell.z * 17.0);
    if (h > 0.93) { float r = length(fract(p) - 0.5); c += dStars * smoothstep(0.0, 0.25, d.z) * smoothstep(0.2 * fract(h * 977.0) * fract(h * 977.0) + 0.05, 0.0, r) * 1.3 * mix(vec3(0.75, 0.83, 1.0), vec3(1.0, 0.92, 0.8), fract(h * 341.0)); }
  }
  c += dSunC * dDisc * up * (1.6 * smoothstep(0.99955, 0.99975, s) + 0.55 * pow(s, 700.0) + 0.16 * pow(s, 45.0));
  if (dMoonK > 0.0 && m > 0.9) { float r = acos(min(m, 1.0)) / 0.021; c += dMoonC * dMoonK * (1.15 * smoothstep(1.0, 0.94, r) * (0.72 + 0.28 * texture2D(dNoise, d.xy * 5.0).r) + 0.2 * exp(-r * 0.45)); }
  if (d.z > 0.002) {   // the clouds: a flat layer, thicker overhead
    vec2 q = d.xy / (d.z + 0.14); float fine = texture2D(dNoise, q * 0.21 + dDrift.zw).g - 0.5;
    float n = texture2D(dNoise, q * 0.047 + dDrift.xy).r + 0.26 * fine, edge = 1.06 - dCover * 1.3, a = smoothstep(edge, edge + 0.3, n);
    float to = texture2D(dNoise, q * 0.047 + dDrift.xy + normalize(dSun.xy + vec2(1e-5)) * 0.012).r, thick = smoothstep(edge + 0.05, edge + 0.85, n), lit = clamp(0.62 + (n - to) * 2.4 + 0.25 * fine, 0.0, 1.0);
    vec3 k = mix(dShade, dCloud, clamp(lit * (1.0 - 0.55 * thick) + 0.12, 0.0, 1.0)); k += dSunC * dDisc * pow(s, 14.0) * 0.4 * (1.0 - thick) + dFlash * vec3(0.55, 0.6, 0.78) * (0.5 + 0.7 * fine + 0.4 * thick);
    c = mix(c, k, a * smoothstep(0.0, 0.16, d.z) * 0.96);
  }
  c += dFlash * 0.12;
  gl_FragColor = vec4(c + (dayHash(gl_FragCoord.xy) - 0.5) / 160.0, 1.0);
}` });
  const m = dayOwn(new THREE.Mesh(new THREE.SphereGeometry(1, 32, 20), mat)); m.renderOrder = -1000;
  // (orthographic: every ray is parallel, so the sky is drawn as the perspective camera on the same orbit sees it)
  m.onBeforeRender = (r, sc, c) => { mat.uniforms.dProj.value.copy(c.isOrthographicCamera ? perspCam.projectionMatrix : c.projectionMatrix); mat.uniformsNeedUpdate = true; };
  // (the sphere is 1 m round the eye: in front of the near plane of every camera here; only which way it is counts)
  return m;
}

/* ───────── the ground, and the city's walls: three.js's own material, with a colour worked out from the place ───────── */
const DAY_GLSL_HAZED = `{ vec3 v = vDayP - cameraPosition; float l = length(v); gl_FragColor.rgb = mix(gl_FragColor.rgb, dayAir(v / max(l, 1e-4)) + dFlash * 0.06, dayHaze(l)); }`;
function dayPatch(mat, { uses, vertex = '', vary = '', colour, rough = '', normal = '', glow = '' }) {
  mat.onBeforeCompile = sh => {
    Object.assign(sh.uniforms, dayU);
    sh.vertexShader = sh.vertexShader.replace('#include <common>', `#include <common>\nvarying vec3 vDayP; ${vary}\n${vertex ? 'attribute vec3 dayWin;' : ''}`).replace('#include <begin_vertex>', `#include <begin_vertex>\nvDayP = (modelMatrix * vec4(position, 1.0)).xyz; ${vertex}`);
    sh.fragmentShader = sh.fragmentShader.replace('#include <common>', `#include <common>\nvarying vec3 vDayP; ${vary}\n${DAY_GLSL_AIR}\nuniform sampler2D dNoise; uniform float dFlash, dSnow, dWet, dT, dScale; ${uses}`)
      .replace('#include <color_fragment>', `#include <color_fragment>\n${colour}`).replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>\n${rough}`)
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>\n${normal}`).replace('#include <emissivemap_fragment>', `#include <emissivemap_fragment>\n${glow}`).replace('#include <fog_fragment>', DAY_GLSL_HAZED);
  };
  mat.customProgramCacheKey = () => 'day' + colour.length + uses;
  return mat;
}
function dayBuildGround() {
  const mat = dayPatch(new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 1, metalness: 0, depthTest: false, depthWrite: false, fog: false }), {
    uses: 'uniform vec3 dGrass, dGrass2, dPave, dWater; uniform float dGrain, dExtent, dWaterK;',
    colour: `vec2 dp = vDayP.xy; float dn = max(1.0, dScale > 2.0 ? 3.0 : 1.0), dBig = texture2D(dNoise, dp / (57.0 * dn)).r, dMid = texture2D(dNoise, dp / (9.0 * dn)).g, dFine = texture2D(dNoise, dp / (1.3 * dn)).b;
  float dTown = dExtent > 0.0 ? 1.0 - smoothstep(-0.6, 0.6, (max(abs(dp.x), abs(dp.y)) - dExtent) / dn + (dMid - 0.5) * 1.6) : 0.0;
  vec3 dc = mix(mix(dGrass, dGrass2, smoothstep(0.35, 0.95, dBig * 0.7 + dMid * 0.45)), dPave * (0.97 + 0.06 * dBig), dTown);
  dc *= 1.0 + dGrain * ((dFine - 0.5) * mix(0.34, 0.09, dTown) + (dMid - 0.5) * mix(0.24, 0.05, dTown));
  float dPool = clamp(max(dWaterK, dWet * smoothstep(0.62, 0.72, dBig * 0.55 + dMid * 0.45)), 0.0, 1.0), dRing = 0.0; vec2 dTilt = vec2(0.0);
  dc *= 1.0 - 0.3 * dWet; dc = mix(dc, dWater, dPool * mix(0.75, 1.0, dWaterK));
  float dSnowy = smoothstep(1.0 - dSnow * 1.15, 1.25 - dSnow * 1.15, dMid * 0.6 + dFine * 0.4) * step(0.001, dSnow) * (1.0 - dWaterK); dc = mix(dc, vec3(0.93, 0.95, 0.98), dSnowy); dPool *= 1.0 - dSnowy;
  if (dWet > 0.01) {   // rain on it: rings that grow and fade
    vec2 g = dp / (0.22 * dn), id = floor(g); float h = dayHash(id), t = fract(dT * 1.4 + h), r = length(g - id - 0.5 - (vec2(dayHash(id + 7.1), dayHash(id + 3.7)) - 0.5) * 0.4);
    dRing = dWet * (1.0 - t) * smoothstep(0.07, 0.0, abs(r - t * 0.28)) * smoothstep(26.0 * dn, 8.0 * dn, length(vDayP - cameraPosition));
  }
  if (dWaterK > 0.0) dTilt = (vec2(texture2D(dNoise, dp / (2.9 * dn) + dT * 0.021).g, texture2D(dNoise, dp / (2.3 * dn) - dT * 0.017).g) - 0.5) * 0.16 * dWaterK;
  if (dPool > 0.0) { vec3 v = normalize(vDayP - cameraPosition), rf = reflect(v, normalize(vec3(dTilt, 1.0))); dc = mix(dc, dayAir(vec3(rf.xy, abs(rf.z))), dPool * (0.12 + 0.88 * pow(1.0 - clamp(-v.z, 0.0, 1.0), 4.0))); }
  diffuseColor.rgb = dc + dRing * 0.13;`,
    rough: 'roughnessFactor = mix(mix(1.0, 0.72, dWet), 0.16, dPool);', normal: 'normal = normalize(normal + (viewMatrix * vec4(dTilt, 0.0, 0.0)).xyz);' });
  const m = dayOwn(new THREE.Mesh(new THREE.CircleGeometry(1, 72), mat)); m.receiveShadow = true;
  // Drawn first and into no depth: what is under it (a marker, a line on the ground, a hole somebody dug) shows as it does without it
  m.renderOrder = -900; return m;
}
// The city's blocks: each one of three stones, its walls with windows, some lit after sunset
let dayWall = null, dayEdge = null;
function dayWalls() {
  if (dayWall) return;
  dayWall = dayPatch(new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, roughness: 0.92, fog: false, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }), {
    uses: 'uniform vec3 dWindow; uniform float dLit;', vary: 'varying vec3 vDayW; varying vec3 vDayN;', vertex: 'vDayW = dayWin; vDayN = mat3(modelMatrix) * normal;',
    colour: `float dGlass = 0.0, dOn = 0.0, dTop = step(0.5, vDayN.z);
  diffuseColor.rgb *= 0.98 + 0.04 * texture2D(dNoise, (vDayP.xy + vDayP.zz) / (3.1 * max(1.0, dScale))).g;
  if (vDayW.z > 0.0) {
    vec2 id = floor(vDayW.xy), f = fract(vDayW.xy), w = max(fwidth(vDayW.xy), vec2(1e-4)), e = smoothstep(vec2(0.24, 0.26) - w, vec2(0.24, 0.26) + w, f) * (1.0 - smoothstep(vec2(0.76, 0.8) - w, vec2(0.76, 0.8) + w, f));
    dGlass = mix(e.x * e.y, 0.28, smoothstep(0.35, 0.9, max(w.x, w.y))) * step(1.0, id.y + 0.5);
    float h = dayHash(id + floor(vDayW.z * 512.0 + 0.5)); dOn = dGlass * step(h, dLit) * (0.55 + 0.45 * fract(h * 97.0));
    diffuseColor.rgb = mix(diffuseColor.rgb, diffuseColor.rgb * 0.42 + dZenith * 0.16, dGlass * 0.85);
  }
  diffuseColor.rgb *= 1.0 - 0.22 * dWet; diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.93, 0.95, 0.98), dTop * min(1.0, dSnow * 1.2));
`,
    rough: 'roughnessFactor = mix(mix(roughnessFactor, 0.6, dWet), 0.24, dGlass);', glow: 'totalEmissiveRadiance += dWindow * dOn * 0.95;' });
  day.plainWall = new THREE.MeshStandardMaterial({ roughness: 0.95, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });   // (as view3d.js makes it)
  dayEdge = new THREE.LineBasicMaterial({ color: 0xffffff }); dayEdge.userData.base = new THREE.Color();
}
// What a block's walls need: its stone (a colour), and on each wall how many windows across and up (js/view3d.js buildCity)
function dayBlock(geo, b) {
  const p = geo.attributes.position, n = geo.attributes.normal, S = Math.max(1, terrain.scale), house = b.what === 'a building', H = [0, 1, 2].map(i => (b.hi[i] - b.lo[i]) / 2), id = Math.abs(Math.sin(b.lo[0] * 12.9898 + b.lo[1] * 78.233 + b.lo[2] * 37.7) * 43758.5453) % 1;
  const stones = ['--day-bldg', '--day-bldg-2', '--day-bldg-3'].map(colorOf), c = stones[house ? Math.floor(id * 3) : 2], t = 0.94 + 0.12 * (id * 7 % 1), col = new Float32Array(p.count * 3), win = new Float32Array(p.count * 3);
  for (let i = 0; i < p.count; i++) {
    col.set([c.r * t, c.g * t, c.b * t], 3 * i); if (!house || Math.abs(n.getZ(i)) > 0.5) continue;
    const across = Math.abs(n.getX(i)) > 0.5 ? 1 : 0, nu = Math.max(1, Math.round(2 * H[across] / (0.42 * S))), nv = Math.max(1, Math.round(2 * H[2] / (0.4 * S)));
    win.set([(across ? p.getY(i) + H[1] : p.getX(i) + H[0]) / (2 * H[across]) * nu, (p.getZ(i) + H[2]) / (2 * H[2]) * nv, 0.2 + id + 0.13 * across + 0.07 * (n.getX(i) + n.getY(i))], 3 * i);
  }
  geo.setAttribute('color', new THREE.BufferAttribute(col, 3)); geo.setAttribute('dayWin', new THREE.BufferAttribute(win, 3));
}

// The grid lies on the ground, so it fades with distance instead of ending in a dark band before the horizon. The plain
// one waits beside it, for dayPlain.
function dayGrid(size, lines) {
  const mat = grid.material, p = day.plainGrid = new THREE.GridHelper(size, lines, new THREE.Color(tok('--grid-strong')), new THREE.Color(tok('--grid'))); p.rotation.copy(grid.rotation); p.visible = false; p.userData.noPick = true; scene.add(p);
  mat.transparent = true; mat.depthWrite = false;
  mat.onBeforeCompile = sh => {
    sh.uniforms.dScale = dayU.dScale;
    sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nvarying float vDayD;').replace('#include <project_vertex>', '#include <project_vertex>\nvDayD = -mvPosition.z;');
    sh.fragmentShader = sh.fragmentShader.replace('#include <common>', '#include <common>\nvarying float vDayD; uniform float dScale;')
      .replace('#include <color_fragment>', '#include <color_fragment>\ndiffuseColor.a *= 1.0 - smoothstep(3.0, 24.0, vDayD / (dScale > 2.0 ? 14.0 : 1.0));');
  };
}

/* ───────── rain and snow: a box of air round what you look at, its drops falling through it ───────── */
const DAY_DROPS = 3200;
const dayFallU = { fMid: { value: new THREE.Vector3() }, fBox: { value: new THREE.Vector3(1, 1, 1) }, fOff: { value: new THREE.Vector3() }, fTail: { value: new THREE.Vector3() }, fCol: { value: new THREE.Vector3() }, fA: { value: 0 }, fPx: { value: 1 }, fT: { value: 0 } };
const DAY_FALL_AT = `uniform vec3 fMid, fBox, fOff, fTail; uniform float fT; varying float vA; varying float vZ;
vec3 dayFall() { vec3 lo = fMid - 0.5 * fBox; return mod(position * fBox + fOff - lo, fBox) + lo; }
float dayEdgeA(vec3 p) { vec3 e = abs(p - fMid) / fBox * 2.0; return 1.0 - smoothstep(0.7, 1.0, max(e.x, max(e.y, e.z))); }`;
function dayBuildFall() {
  const R = mulberry32(7), rain = new Float32Array(DAY_DROPS * 6), tail = new Float32Array(DAY_DROPS * 2), snow = new Float32Array(DAY_DROPS * 3);
  for (let i = 0; i < DAY_DROPS; i++) { const p = [R(), R(), R()]; rain.set(p, 6 * i); rain.set(p, 6 * i + 3); tail[2 * i + 1] = 1; snow.set(p, 3 * i); }
  const fragment = more => `uniform vec3 fCol; uniform float fA; varying float vA; varying float vZ; void main() { if (vZ < 0.0) discard; float a = fA * vA; ${more} gl_FragColor = vec4(fCol, a); }`;
  const mat = (vertexShader, more) => new THREE.ShaderMaterial({ transparent: true, depthWrite: false, fog: false, uniforms: dayFallU, vertexShader: DAY_FALL_AT + vertexShader, fragmentShader: fragment(more) });
  const g1 = new THREE.BufferGeometry(); g1.setAttribute('position', new THREE.BufferAttribute(rain, 3)); g1.setAttribute('tail', new THREE.BufferAttribute(tail, 1));
  const g2 = new THREE.BufferGeometry(); g2.setAttribute('position', new THREE.BufferAttribute(snow, 3));
  day.rain = dayOwn(new THREE.LineSegments(g1, mat('attribute float tail; void main() { vec3 p = dayFall(); vA = dayEdgeA(p) * (1.0 - tail); p -= fTail * tail; vZ = p.z; gl_Position = projectionMatrix * viewMatrix * vec4(p, 1.0); }', '')));
  day.snow = dayOwn(new THREE.Points(g2, mat('uniform float fPx; void main() { vec3 p = dayFall(); float k = fract(position.x * 57.0) * 6.283; p.xy += 0.012 * fBox.x * vec2(sin(fT * 1.3 + k), cos(fT * 1.1 + k * 1.7)); vZ = p.z; vec4 v = viewMatrix * vec4(p, 1.0); vA = dayEdgeA(p) * smoothstep(0.1, 0.6, -v.z); gl_Position = projectionMatrix * v; gl_PointSize = clamp((projectionMatrix[2][3] < 0.0 ? 1.0 / max(-v.z, 0.05) : 0.3) * fPx * (0.6 + 0.8 * fract(k * 3.1)), 1.5, 14.0); }',
    'a *= smoothstep(0.5, 0.15, length(gl_PointCoord - 0.5));')));
  day.rain.renderOrder = day.snow.renderOrder = 15;
}

/* ───────── on, off, and the colours that go with it ───────── */
function dayBuild() {
  if (day.sky) return;
  dayU.dNoise.value = dayNoise(); day.sky = dayBuildSky(); day.ground = dayBuildGround(); dayBuildFall();
}
const DAY_PLAIN = { hemi: hemiLight.clone(), sun: sunLight.clone() };
function dayLightsPlain() {
  hemiLight.color.copy(DAY_PLAIN.hemi.color); hemiLight.groundColor.copy(DAY_PLAIN.hemi.groundColor); hemiLight.intensity = DAY_PLAIN.hemi.intensity; hemiLight.position.copy(DAY_PLAIN.hemi.position);
  sunLight.color.copy(DAY_PLAIN.sun.color); sunLight.intensity = DAY_PLAIN.sun.intensity; sunLight.position.copy(DAY_PLAIN.sun.position); sunLight.target.position.set(0, 0, 0); sunLight.target.updateMatrixWorld(); sunLight.castShadow = false;
}
// How dark the view is, a whole: the sky and the ground together. It takes a clear change to turn it (no flicker at dusk).
function dayToneOf(L) { const g = dayLum(dayLevel(L)) * 0.5, l = 0.5 * dayLum(dayMix(L.zenith, L.horizon, 0.5)) + 0.5 * g; return l < (day.tone === 'dark' ? 0.4 : 0.34) ? 'dark' : 'light'; }
const dayAim = () => { day.to = dayLook({ hour: day.hour, weather: day.weather, env: dayEnv(), scale: terrain.scale, theme: dayTheme() }); };
// The words on the view get something behind them while there is a sky (css: .view[data-sky]). Edit begins: gone at once (editor.js)
function dayVeil() { const v = document.querySelector('.view'); if (day.live && dayWanted()) v.dataset.sky = day.tone; else delete v.dataset.sky; }
// Before the view's materials are made (applyTheme, fleetTheme): what they are to be made for
function dayMaterials() {
  day.live = dayWanted(); dayAim(); day.tone = dayToneOf(day.to); day.theme = dayTheme(); if (!day.live) day.now = null;
  dayVeil();
  if (!day.live) { dayG.visible = false; scene.fog = null; dayLightsPlain(); document.dispatchEvent(new Event('daylight')); return; }
  dayBuild(); dayWalls(); dayG.visible = true;
  for (const [u, n] of [['dGrass', '--day-ground'], ['dGrass2', '--day-ground-2'], ['dPave', '--day-pave'], ['dWater', '--day-water'], ['dWindow', '--day-window']]) dayU[u].value.fromArray(colorOf(n).toArray());
  dayEdge.userData.base.copy(colorOf('--day-bldg-edge')); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap; renderer.shadowMap.autoUpdate = false;
  if (!scene.fog) scene.fog = new THREE.FogExp2(0xffffff, 0);
  const size = phoneMode() ? 1024 : 2048; if (sunLight.shadow.mapSize.x !== size) { sunLight.shadow.mapSize.set(size, size); sunLight.shadow.map?.dispose(); sunLight.shadow.map = null; }
  document.dispatchEvent(new Event('daylight'));
}
// Each frame, before the scene is laid out: on, off or another palette? Then every material is made again.
function daySwitch() {
  const on = dayWanted(); if (on) dayAim();
  if (on !== day.live || (on && (dayToneOf(day.to) !== day.tone || day.theme !== dayTheme()))) onTheme();
}
// The view exactly as it is without daylight, for as long as fn draws: what a simulated sensor is given. The drone finds its
// place by these pictures, so a colour left in one would change its flight (tools/test_daylight.cjs flies both).
const DAY_TOKENS = ['ink', 'ink-2', 'muted', 'thrust', 'lift', 'drag', 'grav', 'torque', 'wind', 'cable', 'goal', 'cargo', 'sensor', 'swing', 'mass', 'frame', 'wing', 'ax-x', 'ax-y', 'ax-z', 'good', 'warn', 'bad', 'bldg', 'bldg-edge'];
function dayPlain(fn) {
  if (!day.live) return fn();
  const hex = n => new THREE.Color(tok(n)).getHex(), undo = [], seen = new Set(), put = (o, k, v) => { undo.push([o, k, o[k]]); o[k] = v; }, colour = (c, h) => { const was = c.clone(); undo.push(() => c.copy(was)); c.setHex(h); };
  // From the sky's palette, and the daylight's own stones, to the theme's plain colours
  const to = new Map(DAY_TOKENS.map(n => [hex(`--palette-${n}-${day.tone}`), hex('--' + n)])); for (const n of ['--day-bldg', '--day-bldg-3']) to.set(hex(n), hex('--bldg'));
  scene.traverse(o => { for (const m of [].concat(o.material || [])) if (m.color && !seen.has(m)) { seen.add(m); const h = to.get(m.color.getHex()); if (h != null) colour(m.color, h); } });
  if (shadowMesh) colour(shadowMesh.material.color, hex('--ink')); colour(dayEdge.color, hex('--bldg-edge'));
  day.plainWall.color.setHex(hex('--bldg')); for (const B of bldg) if (B.m.material === dayWall) put(B.m, 'material', day.plainWall);
  if (day.plainGrid) { put(day.plainGrid, 'visible', grid.visible); put(grid, 'visible', false); }
  const was = renderer.getClearColor(new THREE.Color()).clone(); put(dayG, 'visible', false); put(scene, 'fog', null);
  for (const l of [hemiLight, sunLight]) { for (const c of [l.color, l.groundColor]) if (c) colour(c, c.getHex()); put(l, 'intensity', l.intensity); const p = l.position.clone(); undo.push(() => l.position.copy(p)); }
  const at = sunLight.target.position.clone(), casts = sunLight.castShadow; dayLightsPlain(); renderer.setClearColor(new THREE.Color(tok('--viewport')), 1);
  try { return fn(); } finally { for (const u of undo.reverse()) if (typeof u === 'function') u(); else u[0][u[1]] = u[2]; sunLight.target.position.copy(at); sunLight.target.updateMatrixWorld(); sunLight.castShadow = casts; renderer.setClearColor(was, 1); }
}
// What throws a shadow and takes one: everything solid that is lit. (A room seen from inside doesn't: its walls would put it in the dark.)
function dayShadows() {
  const each = g => g.traverse(o => {
    if (!o.isMesh || o.userData.noPick) return; const m = Array.isArray(o.material) ? o.material[0] : o.material, lit = !!m && (m.isMeshStandardMaterial || m.isMeshPhongMaterial || m.isMeshLambertMaterial);
    o.castShadow = lit && m.visible !== false && (!m.transparent || m === mats.bldgFade || m === worldObjMats.fade); o.receiveShadow = lit;
  });
  each(city); for (const o of worldObjects.list) if (o.g) { if (worldObjRoom(o)) o.g.traverse(m => { m.castShadow = false; m.receiveShadow = false; }); else each(o.g); }
  if (fleet.ready) for (const d of fleet.drones) { each(d === fleet.visual ? drone : d.graphics.drone); each(d === fleet.visual ? worldFx : d.graphics.worldFx); } else { each(drone); each(worldFx); }
}
const dayInRoom = p => worldObjects.list.some(o => o.wb?.room && p.x > o.wb.lo[0] && p.x < o.wb.hi[0] && p.y > o.wb.lo[1] && p.y < o.wb.hi[1] && p.z > o.wb.lo[2] && p.z < o.wb.hi[2]);
const daySnap = new THREE.Vector3(), dayRight = new THREE.Vector3(), dayUp = new THREE.Vector3(), dayTo = new THREE.Vector3();

/* ───────── each frame, once the camera and the drones stand where they are drawn ───────── */
function dayFrame(dt) {
  if (!day.live) return;
  const to = day.to, first = !day.now, k = first ? 1 : 1 - Math.exp(-dt * 5), L = day.now = first ? { ...to } : day.now;
  for (const n in to) L[n] = typeof to[n] === 'string' ? to[n] : first ? to[n] : dayMix(L[n], to[n], k);
  for (const n of ['sunDir', 'moonDir']) { const v = L[n], l = Math.hypot(...v) || 1; L[n] = v.map(x => x / l); }
  // The weather's clock: the simulator's (slowed with it, stopped with it), or real time while the real drone or a log is shown
  const run = running ? dt * speed : droneOn() || follow.on || (logReplayOn() && logReplay.play) ? dt : 0; day.t += run;
  const gust = fleet.selected ? S.gust || [0, 0, 0] : [0, 0, 0], kw = first ? 1 : 1 - Math.exp(-run * 1.5), big = bigWorld(), n3 = big ? 3 : 1;
  day.wind = dayMix(day.wind, [envr.wind * Math.cos(envr.windDir * D2R) + gust[0], envr.wind * Math.sin(envr.windDir * D2R) + gust[1]], kw);
  const drift = [envr.wind * Math.cos(envr.windDir * D2R), envr.wind * Math.sin(envr.windDir * D2R)].map(v => (v * 0.00035 + 0.0002) * run);   // (the clouds: the steady wind, a breath of their own without any)
  day.off = [(day.off[0] - drift[0]) % 1, (day.off[1] - drift[1]) % 1, (day.off[2] - drift[0] * 5.1) % 1, (day.off[3] - drift[1] * 5.1) % 1];
  const settle = (v, on, up, down) => first ? (on ? 1 : 0) : dayClamp(v + (on ? run / up : -run / down)); day.snowed = settle(day.snowed, to.settled, 14, 8); day.wetted = settle(day.wetted, to.wet, 5, 14);
  // Lightning: a double flicker now and then, never more than one in six seconds, and none for who asked for less motion
  if (to.storm && !dayStill.matches && run > 0) { if (day.t > day.flashAt) { day.flashAt = day.t + 6 + 12 * Math.random(); if (!first) day.flash = 1; } } day.flash = Math.max(0, day.flash - run * 2.6);
  const flash = day.flash > 0 ? day.flash * (day.flash > 0.72 || day.flash < 0.55 ? 1 : 0.35) : 0;

  const U = dayU, V = (u, a) => U[u].value.fromArray(a), far = perspCam.far;
  V('dZenith', L.zenith); V('dHorizon', L.horizon); V('dGlow', L.glow); V('dSunC', L.sunC); V('dMoonC', L.moonC); V('dCloud', L.cloud); V('dShade', L.shade); V('dSun', L.sunDir); V('dMoon', L.moonDir);
  U.dGlowK.value = L.glowK; U.dDisc.value = L.disc; U.dMoonK.value = dayClamp(L.moonI * 2.2) * dayClamp(1.25 - L.cover); U.dCover.value = L.cover; U.dStars.value = L.stars; U.dFlash.value = flash; U.dFog.value = 1.7 / L.view; U.dFar.value = far; U.dLit.value = L.windows;
  U.dSnow.value = day.snowed; U.dWet.value = day.wetted; U.dWaterK.value = L.water; U.dGrain.value = L.grain; U.dScale.value = Math.max(1, terrain.scale); U.dT.value = day.t % 3600; U.dDrift.value.set(...day.off);
  U.dExtent.value = terrain.city.length ? 24.5 * terrain.scale : 0;
  const eye = camera.position; day.ground.position.set(eye.x, eye.y, 0); day.ground.scale.setScalar(far * 0.985);

  // The light: the sun's or, once it is down, the moon's; the sky's from above, the ground's back from below
  hemiLight.position.set(0, 0, 1); hemiLight.color.setRGB(...L.amb); hemiLight.groundColor.setRGB(...L.gnd); hemiLight.intensity = L.ambI + flash * 0.7;
  const byDay = L.sunI > 0.001 && L.sunDir[2] > -0.03, dir = byDay ? L.sunDir : L.moonDir, I = byDay ? L.sunI : L.moonI;
  sunLight.color.setRGB(...(byDay ? L.sunC : L.moonC)); sunLight.intensity = I;
  // Its shadows cover what you look at: as wide as the view is far, in steps, and moved by whole dots of the shadow, so they stand still
  const half = Math.pow(2, Math.ceil(Math.log2(dayClamp(cam.dist * 2.1, 4, big ? 420 : 40)) * 2) / 2), reach = big ? 700 : 90, sh = sunLight.shadow, sc = sh.camera, dot1 = 2 * half / sh.mapSize.x;
  daySnap.set(dir[0], dir[1], Math.max(dir[2], 0.05)).normalize(); dayRight.crossVectors(Z, daySnap).normalize(); dayUp.crossVectors(daySnap, dayRight);
  const a = Math.round(cam.target.dot(dayRight) / dot1) * dot1, b = Math.round(cam.target.dot(dayUp) / dot1) * dot1, c = cam.target.dot(daySnap);
  dayTo.set(0, 0, 0).addScaledVector(dayRight, a).addScaledVector(dayUp, b).addScaledVector(daySnap, c);
  sunLight.target.position.copy(dayTo); sunLight.target.updateMatrixWorld(); sunLight.position.copy(dayTo).addScaledVector(daySnap, reach); sc.up.copy(Z);
  if (sc.right !== half || sc.far !== reach * 2) { sc.left = sc.bottom = -half; sc.right = sc.top = half; sc.near = 0.5; sc.far = reach * 2; sc.updateProjectionMatrix(); }
  sh.normalBias = dot1 * 1.6; sh.bias = -0.0004; sh.radius = 1.6; sunLight.castShadow = I > 0.015; renderer.shadowMap.needsUpdate = true;
  if ((day.sweep -= dt) <= 0 || day.city !== cityVer) { day.sweep = 0.25; day.city = cityVer; dayShadows(); }

  // What isn't lit (the grid, the blocks' edges, the haze over the drone) goes with the light
  const lv = dayLevel(L).map(v => dayClamp(v + flash * 0.5, 0, 1.15)), air = dayMix(L.horizon, L.zenith, 0.15);
  if (grid) { grid.material.color.setRGB(...lv); grid.material.opacity = 0.55 * (1 - 0.75 * day.snowed); }
  dayEdge.color.setRGB(...lv).multiply(dayEdge.userData.base);
  scene.fog.color.setRGB(...air); scene.fog.density = U.dFog.value;
  renderer.setClearColor(scene.fog.color, 1);

  // Rain and snow, round the point between the eye and what it looks at
  const size = dayClamp(cam.dist * 2.4, 6, 110), out = !dayInRoom(cam.target) && !dayInRoom(eye) && !dayEditing(), F = dayFallU, down = L.rain > L.snow ? 7.5 : 1.1;
  day.rain.visible = out && L.rain > 0.02; day.snow.visible = out && L.snow > 0.02;
  if (day.rain.visible || day.snow.visible) {
    const v = [day.wind[0], day.wind[1], -down], box = [size, size, size * 0.8], mid = [0, 1, 2].map(i => cam.target.getComponent(i) * 0.55 + eye.getComponent(i) * 0.45);
    day.fall = day.fall.map((x, i) => (x + v[i] * run) % box[i]); F.fMid.value.fromArray(mid); F.fBox.value.fromArray(box); F.fOff.value.fromArray(day.fall); F.fT.value = day.t % 1000;
    F.fTail.value.fromArray(v).multiplyScalar(0.022 * dayClamp(size / 8, 1, 6)); const g = dayClamp(dayLum(lv) * 0.55 + 0.32 + flash * 0.4);
    F.fCol.value.set(g * 0.95, g, g * 1.06).multiplyScalar(day.snow.visible ? 1.25 : 1.15); F.fA.value = day.snow.visible ? 0.9 * dayClamp(L.snow * 1.4) : 0.8; F.fPx.value = 0.02 * size / 8 * vpEl.clientHeight * renderer.getPixelRatio() * 0.5 + 2;
    day.rain.geometry.setDrawRange(0, 2 * Math.round(DAY_DROPS * dayClamp(L.rain))); day.snow.geometry.setDrawRange(0, Math.round(DAY_DROPS * dayClamp(L.snow)));
  }
}
