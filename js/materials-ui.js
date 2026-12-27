'use strict';
// How a part is made, on its card: what of, and whether its mass follows from that (materials.js); how a frame's arms and a rod
// are shaped across and how fast they swing; a sensor, screwed down or on soft pads (structure.js).
const madePick = (id, label, options, value, go) => { const s = UI.choice({ id, label, options, value, commit: true, onChange: go }); return el('div', { class: 'field' }, el('label', { for: s.id, text: label }), s); };
const madeAs = (cls, nodes) => nodes.filter(Boolean).map(n => { n.classList.add(cls); return n; });   // (core-f: in view on the card; more-f: under Detailed settings)
const madeHz = r => (r[1] < 1.04 * r[0] ? r[1].toFixed(0) : r[0].toFixed(0) + '–' + r[1].toFixed(0)) + ' Hz';
const madeRefresh = (c, f) => { if (cardRefresh.has(c.id)) cardRefresh.get(c.id).push(f); };
// The materials to choose from (fits: which), what `none` stands for, and the one it has when that isn't installed
const madeOptions = (none, m, fits = () => true) => [['', none], ...Object.values(TYPES.materials).filter(t => fits(t) || m?.type === t.id).map(t => [t.id, t.label]), ...(m && !materialType(m.type) ? [[m.type, m.type + ' (not installed)']] : [])];
const madeFill = (id, get, set) => numField(id, { label: 'Filled', min: 0.01, max: 1, step: 0.01, u: '%', k: 100, dp: 0, hard: true, hmin: 0.01, hmax: 1 }, get, set);
// Its material's own figures, as this one has them: those its type keeps in view (core), or the rest. x: what has the material; set(name, value)
const madeOwn = (x, pre, core, set, put = f => f.node) => (materialOf(x).fields || []).filter(f => f.path && !!f.core === core).map(f => { const k = f.path[0], id = pre + 'mat-' + f.id;
  return f.choices ? madePick(id, f.label, f.choices, materialSetting(x, k), v => set(k, +v)) : put(numField(id, f, () => materialSetting(x, k), v => set(k, v))); });

// What the frame, a rod or a solid part is made of. changed(key): it was; redraw: its card again
function materialFields(c, pre, changed, redraw) {
  const m = c.material, T = materialOf(c), put = f => { madeRefresh(c, f.refresh); return f.node; }, set = (k, v) => { c.material[k] = v; changed('material'); };
  const pick = madePick(pre + 'material', 'Material', madeOptions('Not set', m), m ? m.type : '', v => {
    if (v) c.material = { type: v, ...(m?.fill ? { fill: m.fill } : {}), ...(m?.auto ? { auto: true } : {}) }; else delete c.material;   // (its own figures were the other one's)
    changed('material'); redraw();
  });
  if (!T) return madeAs('core-f', [pick]);
  const auto = checkRow(pre + 'matauto', 'Mass from its material', !!m.auto, on => { materialAuto(c, on); changed('material'); redraw(); });
  const fill = put(madeFill(pre + 'matfill', () => materialFill(c), v => set('fill', v))); fill.title = 'How much of its shape is material: a print\'s infill, a hub that is mostly air';
  return [...madeAs('core-f', [pick, auto, fill, ...madeOwn(c, pre, true, set, put)]), ...madeAs('more-f', [el('span', { class: 'lbl', text: T.label }), ...madeOwn(c, pre, false, set, put), typeEditBtn('materials', T.id, t => { c.material = { ...c.material, type: t.id }; }, pre + 'matcode')])];
}
// A beam's shape across: get() is how it is made now, put(section) sets it
function sectionFields(pre, get, put, redraw) {
  const s = get(), mm = (k, label, min, max, step, dp = 1) => numField(pre + k, { label, min, max, step, u: 'mm', k: 1000, dp, hard: true, hmin: SECTION_LIMITS[k][0], hmax: SECTION_LIMITS[k][1] }, () => get()[k], v => put({ shape: get().shape, [k]: v }));
  const F = s.shape === 'tube' ? [mm('d', 'Outside', 0.003, 0.03, 0.0005), mm('wall', 'Wall', 0.0002, 0.003, 0.0001, 2)] : [mm('w', 'Width', 0.002, 0.04, 0.0005), mm('h', 'Height', 0.001, 0.02, 0.0005)];
  return { nodes: [madePick(pre + 'shape', 'Shape across', [['tube', 'Tube'], ['bar', 'Bar']], s.shape, v => { put({ shape: v }); redraw(); }), el('div', { class: 'subgrid' }, ...F.map(f => f.node))], refresh: () => F.forEach(f => f.refresh()) };
}
// The frame's arms, in a fold whose line says it all: what of, their shape, how fast they swing with what they hold
function armsFields(changed, redraw) {
  const own = () => cfg.frame.arms, arms = frameArms(cfg.comps); if (!arms.length && !own()) return null;
  const line = () => { const s = armsSpec(), T = materialOf(s), hz = armsSwing(); return ['Arms', T ? T.label.replace(/^[A-Z](?=[a-z])/, x => x.toLowerCase()) : s.material.type, sectionText(s), hz ? madeHz(hz) : 'none'].join(' · '); };
  const set = v => { armsSet(v); changed('arms'); fold.querySelector('summary').textContent = line(); }, m = own()?.material;
  const fold = UI.details({ title: line(), class: 'fold sub', id: 'frameArms', open: armsFields.open, onToggle: on => { armsFields.open = on; } },
    madePick('frame-arm-material', 'Material', madeOptions(cfg.frame.material ? 'As the frame' : 'As usual', m), m ? m.type : '', v => { set({ material: v ? { type: v } : null }); redraw(); }),
    m ? madeFill('frame-arm-fill', () => materialFill(own()), v => set({ material: { ...own().material, fill: v } })).node : null, ...(materialOf(own()) ? madeOwn(own(), 'frame-arm-', true, (k, v) => set({ material: { ...own().material, [k]: v } })) : []), ...sectionFields('frame-arm-', armsSpec, set, redraw).nodes,
    numField('frame-arm-from', { label: 'Start from the middle', min: 0, max: 0.3, step: 0.001, u: 'mm', k: 1000, dp: 0, hard: true, hmin: 0, hmax: 5 }, () => own()?.from ?? arms[0]?.at ?? 0, v => set({ from: v > 0 ? v : null })).node,
    el('div', { class: 'hrow' }, typeEditBtn('materials', materialOf(armsSpec()) ? armsSpec().material.type : STRUCTURE.arms.material.type, t => { armsSet({ material: { ...own()?.material, type: t.id } }); undoKey = 'frame-arms'; }, 'frame-arm-matcode'),
      own() ? UI.button({ class: 'btn sm', id: 'frame-arm-usual', text: 'Reset', title: 'As LiftLab takes them where a design doesn\'t say', onclick: () => { cfg.frame.arms = undefined; changed('arms'); redraw(); } }) : null));
  fold.querySelector('summary').title = 'How they are made, and how fast they swing with what they hold, held where they start'; return fold;
}
// All of a frame's, and its button for the rest
const frameMadeFields = (changed, redraw) => [...materialFields(cfg.frame, 'frame-', changed, redraw), armsFields(changed, redraw)].filter(Boolean);
// A rod's or a solid part's
function partMadeFields(c, redraw) {
  const pre = `f-${c.id}-`, changed = k => edited(c, k); if (c.type === 'mass' && !c.material && (c.battery || partIsElec(c))) return [];   // (a pack, a board: what they weigh is known)
  const out = materialFields(c, pre, changed, redraw); if (c.type !== 'link') return out;
  const line = el('p', { class: 'hint derived', id: pre + 'swings' }), say = () => { const r = rodSwing(c); setText(line, r ? `Swings at ${madeHz(r)} with what it carries.` : 'Nothing on it to swing.'); };
  const sec = sectionFields(pre + 'sec-', () => rodSection(c), v => { rodSet(c, v); changed('section'); say(); }, redraw);
  madeRefresh(c, () => { sec.refresh(); say(); }); say(); return [...out, ...madeAs('more-f', [...sec.nodes, line])];
}
// A sensor that feels motion: how it is held. On pads: what of, how many, how large. What it weighs on them is its own mass
const PAD_FIRST = { side: 0.005, thick: 0.003, count: 4 }, padSoft = t => { const v = materialRun(t, k => t.params[k]); return !!v && v.stiffness < 2e8; };
function padFields(c, redraw) {
  if (!chipType(sensorTypeOf(c)) || !(extraOn('structure') || c.pad)) return [];
  const pre = `f-${c.id}-`, p = c.pad, put = f => { madeRefresh(c, f.refresh); return f.node; }, line = el('p', { class: 'hint derived', id: pre + 'padhz' });
  const say = () => { const P = padOf(c); setText(line, P ? `Its ${gramsOf(c)} bob on them at ${P.hz.toFixed(0)} Hz: shaking over ${(P.hz * Math.SQRT2).toFixed(0)} Hz comes through weaker.` : 'Its material isn\'t installed: as if screwed down.'); }, set = (k, v) => { c.pad[k] = v; edited(c, 'pad'); say(); };
  const how = madePick(pre + 'mount', 'Held by', madeOptions('Screws', p?.material, padSoft).map(([v, t]) => [v, v ? t + ' pads' : t]), p ? p.material.type : '', v => {
    if (v) c.pad = { ...PAD_FIRST, ...p, material: { type: v } }; else delete c.pad; edited(c, 'pad'); redraw(); });
  if (!p) return madeAs('core-f', [how]);
  const T = materialOf(p), own = core => T ? madeOwn(p, pre + 'pad', core, (k, v) => { p.material[k] = v; edited(c, 'pad'); say(); }, put) : [];
  const mm = (k, label, min, max) => put(numField(pre + 'pad' + k, { label, min, max, step: 0.0005, u: 'mm', k: 1000, dp: 1, hard: true, hmin: PAD_LIMITS[k][0], hmax: PAD_LIMITS[k][1] }, () => c.pad[k], v => set(k, v))); madeRefresh(c, say); say();
  return [...madeAs('core-f', [how, madePick(pre + 'padcount', 'Pads', [[4, 'One at each corner'], [1, 'One under it']], p.count, v => set('count', +v)), el('div', { class: 'subgrid' }, mm('side', 'Side', 0.002, 0.03), mm('thick', 'Thickness', 0.0005, 0.01)), ...own(true), line]),
    ...madeAs('more-f', [T && el('span', { class: 'lbl', text: T.label }), ...own(false), typeEditBtn('materials', p.material.type, t => { c.pad.material = { type: t.id }; undoKey = c.id + ':pad'; }, pre + 'padcode')])];
}
