'use strict';
// Materials (docs/types.md, "Materials"). What a part is made of is a definition too (defaults/types/materials/): its figures,
// each with where it comes from (sources), and in code what they come to for one part:
//   function model(p, params) { … return { density, stiffness, shear, loss }; }
// p: hz, how fast it is shaken; temp [°C]; fill, how much of the part's shape is material (0…1). It returns its density
// [kg/m³], how stiff it is, bent or pulled (Young's modulus) and sheared [Pa], and its loss factor: the share of a swing's
// energy it takes, over 2π. It is asked when LiftLab works a part out, never as it flies, so it keeps nothing.
//
// The frame, its arms, a rod, a solid part and a sensor's pads can have one, in `material`: { type, fill, auto: its mass follows
// from it, and what its card sets of the type's own settings }. Friction on the floor is a figure of it too (params.grip).
const MATERIAL_CODE = { made: new Map(), of: new WeakMap() }, MATERIAL_ST = new WeakMap();
const MATERIAL_TAKES = ['hz', 'temp', 'fill'], MATERIAL_GIVES = ['density', 'stiffness', 'shear', 'loss'];
const materialType = id => TYPES.materials[id] || null;
const materialOf = x => x && x.material ? materialType(x.material.type) : null;   // (null: it has none, or one that isn't installed)
const materialSetNames = T => Object.keys(T.params || {}).filter(k => typeof T.params[k] === 'number');
const materialSetting = (x, k, T = materialOf(x)) => x?.material?.[k] ?? T?.params[k];
const materialModel = T => modelOf(MATERIAL_CODE, T, () => JSON.stringify([T.model, materialSetNames(T)]), () => {
  const { num, rec } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num])));
  return { names: ['p', 'params'], args: [nums(MATERIAL_TAKES), nums(materialSetNames(T))], ret: nums(MATERIAL_GIVES) };
}, materialSetNames);
// What a type's code says of it, set by get(name): { density, stiffness, shear, loss }, or null when it fails or makes no sense
function materialRun(T, get, { hz = 100, temp = envr.ambient ?? 25, fill = 1 } = {}) {
  const m = materialModel(T); let st = MATERIAL_ST.get(T); if (!st) MATERIAL_ST.set(T, st = { out: {} });
  if (m.error) return deviceSays(st, 'Material', T.label, m.error);
  const A = deviceArena(st, m), p = { hz, temp, fill }; for (const k of MATERIAL_TAKES) A[m.at[k]] = p[k];
  for (let i = 0; i < m.names.length; i++) A[m.set + i] = get(m.names[i]);
  const out = deviceSays(st, 'Material', T.label, modelRun(m, st, st.out)); if (!out) return null;
  return out.density > 0 && out.stiffness > 0 && out.shear > 0 && out.loss >= 0 ? { ...out } : deviceSays(st, 'Material', T.label, 'its density, stiffness and shear are to be over 0');
}
const materialFill = x => clamp(+(x?.material?.fill ?? 1) || 0, 0.01, 1);
// The figures of what a part is made of, shaken so fast (hz)
const materialAt = (x, hz = 100, fill = materialFill(x)) => { const T = materialOf(x); return T && materialRun(T, k => materialSetting(x, k, T), { hz, fill }); };
function materialTypeErrors(t) {
  const e = [], P = t.params;
  for (const [k, v] of Object.entries(P)) if (typeof v !== 'number' || !Number.isFinite(v)) e.push('params.' + k + ': a number');
  if ('grip' in P && !(P.grip >= 0 && P.grip <= 5)) e.push('params.grip: friction on a dry, hard floor, 0 to 5');
  for (const k of ['type', 'fill', 'auto']) if (k in P) e.push('params.' + k + ': a part has a ' + k + ' of its own, name it another way');
  if (t.sources != null && (typeof t.sources !== 'object' || Array.isArray(t.sources) || Object.entries(t.sources).some(([k, v]) => !(k in P) || typeof v !== 'string' || v.length > 400))) e.push('sources: { a setting\'s name: where its figure is from }');
  if (t.color != null && !/^#[0-9a-f]{6}$/i.test(t.color)) e.push('color: like #2b2f36');
  if (typeof t.model !== 'string' || t.model.length > 20000 || !/\bfunction\s+model\s*\(/.test(t.model)) e.push('model: rn code, function model(p, params), up to 20000 characters');
  else if (typeof rnCompileAll === 'function' && !e.length) {
    const m = materialModel(t); if (m.error) e.push('model: ' + m.error);
    else if (!materialRun(t, k => P[k])) e.push('model: with its settings as they are it gives no density, stiffness or shear over 0');
  }
  return e;
}

/* ── how a long part is shaped across: a tube, or a solid bar ── */
// { shape: 'tube', d, wall } or { shape: 'bar', w, h } [m]; w lies flat, h stands up. An arm's or a rod's (`section`).
const SECTION_LIMITS = { d: [0.001, 0.3], wall: [0.0001, 0.05], w: [0.0005, 0.5], h: [0.0005, 0.5] };
const sectionOk = s => !!s && (s.shape === 'tube' ? ['d', 'wall'] : s.shape === 'bar' ? ['w', 'h'] : ['none']).every(k => SECTION_LIMITS[k] && s[k] >= SECTION_LIMITS[k][0] && s[k] <= SECTION_LIMITS[k][1]);
// What that comes to: its area, how it resists bending up and down (Iy) and sideways (Iz), being twisted (J) [m⁴], and how
// much of its area carries shear (ky, kz: Cowper 1966 for a tube, 5/6 for a bar)
function sectionOf(s) {
  if (s.shape === 'tube') {
    const R = s.d / 2, r = Math.max(0, R - s.wall), I = Math.PI / 4 * (R ** 4 - r ** 4), n = 0.3, m2 = (r / R) ** 2;
    const k = 6 * (1 + n) * (1 + m2) ** 2 / ((7 + 6 * n) * (1 + m2) ** 2 + (20 + 12 * n) * m2);
    return { A: Math.PI * (R * R - r * r), Iy: I, Iz: I, J: 2 * I, ky: k, kz: k };
  }
  const { w, h } = s, a = Math.max(w, h), b = Math.min(w, h);
  return { A: w * h, Iy: w * h ** 3 / 12, Iz: h * w ** 3 / 12, J: a * b ** 3 * (1 / 3 - 0.21 * b / a * (1 - b ** 4 / (12 * a ** 4))), ky: 5 / 6, kz: 5 / 6 };
}
const sectionText = s => s.shape === 'tube' ? `tube ${+(s.d * 1000).toFixed(1)} × ${+(s.wall * 1000).toFixed(2)} mm` : `bar ${+(s.w * 1000).toFixed(1)} × ${+(s.h * 1000).toFixed(1)} mm`;

/* ── a mass that follows from it ── */
const AIRFOIL_AREA = 0.685;   // (a symmetric airfoil's section, of its chord times its thickness: NACA 00xx)
// How much room a part's shape takes [m³]: a solid part, a rod; null: it isn't one of those
function partVolume(c) {
  if (c.type === 'link') return sectionOf(rodSection(c)).A * c.length;
  if (c.type !== 'mass') return null;
  if (c.model) return partSolidMass(c).volume;
  if (c.shape === 'sphere') return 4 / 3 * Math.PI * c.radius ** 3;
  if (c.shape === 'cylinder') return Math.PI * c.radius ** 2 * c.length;
  return c.size[0] * c.size[1] * c.size[2] * (isWing(c) ? AIRFOIL_AREA : 1);
}
// What it weighs, made of its material as full as it is told [kg]; null: no material, or nothing to work it out from. The frame:
// its hub (or its wing) and its arms, which have a material of their own (structure.js frameArms).
function materialMass(c) {
  const M = materialAt(c); if (!M) return null;
  if (c !== cfg.frame) { const V = partVolume(c); return V > 0 ? V * M.density : null; }
  const d = frameDims();
  return d[0] * d[1] * d[2] * (frameWing() ? AIRFOIL_AREA : 1) * M.density + armsMass();
}
// The mass of those that follow it, before the drone's is added up. True when one changed.
function materialsWeigh(comps = cfg.comps) {
  let any = false;
  for (const c of [cfg.frame, ...comps]) {
    if (!c.material?.auto) continue; const m = materialMass(c); if (!(m > 0)) continue;
    const g = Math.max(1e-5, +m.toPrecision(5)); if (g !== c.mass) { c.mass = g; any = true; }
  }
  return any;
}
// It starts to follow it from what it weighs now: as full as that makes it (heavier than solid: solid)
function materialAuto(c, on) {
  if (!c.material) return; if (!on) { delete c.material.auto; return; }
  delete c.material.fill; const arms = c === cfg.frame ? armsMass() : 0, all = materialMass(c);
  c.material.auto = true; if (all > arms) { const f = (c.mass - arms) / (all - arms); if (f < 1) c.material.fill = +Math.max(0.01, f).toPrecision(7); }
}
// Kept valid as a design comes in (a file, a link): { type, … } with numbers for settings, or nothing
function materialFix(x) {
  const m = x?.material; if (m == null) return x;
  if (typeof m !== 'object' || Array.isArray(m) || typeof m.type !== 'string' || !TYPE_ID.test(m.type)) { delete x.material; return x; }
  const out = { type: m.type }; if (m.auto === true) out.auto = true;
  for (const [k, v] of Object.entries(m)) if (!['type', 'auto'].includes(k) && OUT_NAME.test(k) && Number.isFinite(v)) out[k] = v;
  x.material = out; return x;
}
// So a beam's shape: { shape, d, wall, w, h } within its limits, what's wrong left out
function sectionFix(s, out = {}) {
  if (!s || typeof s !== 'object') return undefined; if (['tube', 'bar'].includes(s.shape)) out.shape = s.shape;
  for (const [k, [lo, hi]] of Object.entries(SECTION_LIMITS)) if (s[k] >= lo && s[k] <= hi) out[k] = +s[k];
  return Object.keys(out).length ? out : undefined;
}
// A frame's arms, and what a rod, a solid part or a sensor on pads is made of
function armsFix(a) { const out = sectionFix(a) || {}; if (a?.from > 0 && a.from <= 5) out.from = +a.from; const m = materialFix({ material: a?.material }).material; if (m) out.material = m; return Object.keys(out).length ? out : undefined; }
function partMadeFix(c) {   // (another part's `material` or `section` is a setting of its type's)
  if (['mass', 'link'].includes(c.type)) materialFix(c); if (c.type === 'link' && c.section != null) { const s = sectionFix(c.section); if (s) c.section = s; else delete c.section; }
  if (c.type === 'sensor' && c.pad && typeof c.pad === 'object') { const p = c.pad, m = materialFix({ material: p?.material }).material; if (m && padOk(p)) c.pad = { material: m, side: +p.side, thick: +p.thick, count: p.count === 4 ? 4 : 1 }; else delete c.pad; }
  return c;
}
if (typeof module !== 'undefined') module.exports = { materialType, materialOf, materialSetting, materialModel, materialRun, materialAt, materialTypeErrors, sectionOf, sectionOk, sectionText, partVolume, materialMass, materialsWeigh, materialAuto, materialFix, sectionFix, armsFix, partMadeFix, MATERIAL_TAKES, MATERIAL_GIVES };
