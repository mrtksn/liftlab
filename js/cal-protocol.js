'use strict';
// Calibration as a protocol (docs/types.md, Calibration). A part offers the calibrations its type lists; the Tuning tab
// shows one card for each, in order. An entry is either
//   - the id of a built-in procedure, code in LiftLab registered here (calRegister): the IMU's, the motors', the optical
//     flow's, the compass's. It measures the whole drone, so it shows once however many parts offer it.
//   - a type's own: { id, label, about, controls: [...] }, one card per part, built from the standard controls below, any
//     of which may be { type: 'custom', html, js }: the type's own page, run in a sandboxed frame that can't reach LiftLab,
//     the network or the user's data, and talks to it only through the messages listed at calFrame.
// What a type's own calibration finds is kept in the design with the part's wiring (wiring.parts[id].cals[calId] =
// { at, values }); a control may also set one of the part's own settings (its type's params) from it, so the simulated
// part reads as the measured one.
const CAL_PROCS = {};   // id -> { title, order, fold, body, sum, render(), state() -> [text, done, trouble] }
function calRegister(id, p) { CAL_PROCS[id] = { order: 50, ...p }; }
// Parts LiftLab draws itself, not from a type (yet), and what they offer.
const PART_CALS = { motor: ['motors'] };
const calOffers = c => c.type === 'sensor' ? ((sensorTypeOf(c) || {}).calibrations || []) : PART_CALS[c.type] || [];
// Every card the design calls for, in order: the built-in procedures (those some part offers), then each part's own.
function calCards() {
  const builtin = new Set(), own = [];
  for (const c of cfg.comps) for (const x of calOffers(c)) {
    if (typeof x === 'string') { if (CAL_PROCS[x]) builtin.add(x); }
    else if (x && x.id) own.push({ key: c.id + ':' + x.id, c, cal: x });
  }
  return [...[...builtin].sort((a, b) => CAL_PROCS[a].order - CAL_PROCS[b].order).map(id => ({ key: id, proc: CAL_PROCS[id] })), ...own];
}
/* ── what a part reads, and what its calibrations keep ── */
// The part's latest reading as named numbers: a number is value; a vector x, y, z; an object, each key (vectors: key.x …).
function calReading(c) {
  const rt = typeof sens !== 'undefined' && sens.get(c.id), m = rt && rt.latest, out = {};
  const put = (k, v) => { if (typeof v === 'number' && Number.isFinite(v)) out[k] = v; else if (Array.isArray(v) || ArrayBuffer.isView(v)) [...v].slice(0, 3).forEach((x, i) => put((k ? k + '.' : '') + 'xyz'[i], x)); };
  if (m == null) return null;
  if (typeof m === 'number' || Array.isArray(m) || ArrayBuffer.isView(m)) put(typeof m === 'number' ? 'value' : '', m);
  else if (typeof m === 'object') for (const [k, v] of Object.entries(m)) put(k, v);
  return Object.keys(out).length ? out : null;
}
const calKept = (c, id) => (computers().wiring?.parts?.[c.id]?.cals || {})[id] || null;
function calKeep(c, id, values, param) {   // values: the calibration's, all of them; param: { name: value } for the part's own settings
  editWiring(w => { const p = { ...(w.parts[c.id] || {}) }; p.cals = { ...(p.cals || {}), [id]: values ? { at: Date.now(), values } : undefined }; if (!values) delete p.cals[id]; if (!Object.keys(p.cals).length) delete p.cals; w.parts[c.id] = p; }, c.id + 'cal' + id);
  if (param && Object.keys(param).length) { Object.assign(c, param); edited(c, Object.keys(param)[0]); }
}
// A setting of the part's own that a calibration may set: one of its type's params, a number.
const calParamOk = (c, name, v) => typeof v === 'number' && Number.isFinite(v) && Object.hasOwn((sensorTypeOf(c) || {}).params || {}, name) && typeof c[name] === 'number';

/* ── a type's own calibration: its card ── */
function calOwnCard(card) {
  const { c, cal } = card, refreshers = [], kept = () => calKept(c, cal.id), body = el('div', { class: 'cal-own' });
  const values = () => ({ ...((kept() || {}).values || {}) });
  for (const k of cal.controls) {
    if (k.type === 'text') body.append(el('p', { class: 'hint', text: k.text || '' }));
    else if (k.type === 'steps') body.append(el('ol', { class: 'cal-steps' }, ...(k.items || []).map(t => el('li', { text: t }))));
    else if (k.type === 'reading') {
      const out = el('output', { class: 'cal-reading' });
      refreshers.push(() => { const r = calReading(c), v = r && (k.output ? r[k.output] : Object.values(r)[0]); setText(out, v == null ? '—' : (+v.toFixed(k.dp ?? 3)) + (k.unit ? ' ' + k.unit : '')); });
      body.append(el('div', { class: 'cal-row' }, el('span', { text: k.label || 'Reading' }), out));
    } else if (k.type === 'measure') {
      const into = k.into, msg = el('span', { class: 'hint', role: 'status' });
      const btn = UI.button({ class: 'btn sm primary', 'data-cal-measure': card.key + ':' + into, text: k.label || 'Measure' });
      btn.addEventListener('click', async () => {
        btn.disabled = true; const got = [], t0 = performance.now();
        while (performance.now() - t0 < k.seconds * 1000) {
          const r = calReading(c), v = r && (k.output ? r[k.output] : Object.values(r)[0]); if (v != null) got.push(v);
          setText(msg, Math.ceil(k.seconds - (performance.now() - t0) / 1000) + ' s…'); await new Promise(res => setTimeout(res, 50));
        }
        btn.disabled = false;
        if (!got.length) { setText(msg, 'Nothing read: is it on a board, and the simulation running?'); return; }
        const mean = got.reduce((a, b) => a + b, 0) / got.length, st = k.stat || 'mean';
        const v = st === 'mean' ? mean : st === 'std' ? Math.sqrt(got.reduce((a, b) => a + (b - mean) ** 2, 0) / got.length) : st === 'min' ? Math.min(...got) : st === 'max' ? Math.max(...got) : Math.max(...got) - Math.min(...got);
        const val = +(k.scale != null ? v * k.scale : v).toPrecision(7);
        calKeep(c, cal.id, { ...values(), [into]: val }, k.param && calParamOk(c, k.param, val) ? { [k.param]: val } : null);
        setText(msg, got.length + ' readings');
      });
      body.append(el('div', { class: 'cal-row' }, btn, msg));
    } else if (k.type === 'value') {
      const name = k.into || k.name, i = UI.input({ type: 'number', step: 'any', id: 'cal-' + c.id + '-' + cal.id + '-' + name, 'aria-label': k.label || name });
      i.addEventListener('change', () => { const v = Number(i.value); if (i.value.trim() === '' || !Number.isFinite(v)) return; calKeep(c, cal.id, { ...values(), [name]: v }, k.param && calParamOk(c, k.param, v) ? { [k.param]: v } : null); });
      refreshers.push(() => { if (document.activeElement !== i) i.value = values()[name] ?? ''; });
      body.append(UI.field({ label: (k.label || name) + (k.unit ? ' (' + k.unit + ')' : '') }, i));
    } else if (k.type === 'clear') {
      const b = UI.button({ class: 'btn sm', text: k.label || 'Clear', onclick: () => calKeep(c, cal.id, null) });
      refreshers.push(() => { b.disabled = !kept(); }); body.append(b);
    } else if (k.type === 'custom') { const f = calFrame(card, k); refreshers.push(f.refresh); body.append(f.node); }
  }
  card.refresh = () => refreshers.forEach(f => f());
  card.state = () => { const k = kept(); return k ? ['✓ ' + calWhen(k.at), true] : ['not measured']; };
  return body;
}

/* ── a type's own page, sandboxed ── */
// The frame runs with scripts only: no same origin (it can't read LiftLab or its storage), and a content policy that
// lets it load nothing (no network). It and LiftLab talk by messages, each { cal: kind, ... }:
//   to the frame:   init { part: { name, type, params }, values, at, theme }   values { values, at }   reading { r, t }
//   from the frame: subscribe { on }  (readings, about 10 a second)   save { values } (added to the kept ones)   param { name, value }   height { px }
// The page gets `liftlab` to use them: liftlab.part, .values, .on('init' | 'values' | 'reading', fn), .save(values),
// .setParam(name, value), .subscribe(on).
const CAL_FRAME_PRELUDE = `(()=>{const h={},P=parent;const on=(k,f)=>{(h[k]||(h[k]=[])).push(f);};
const send=m=>P.postMessage(m,'*');window.liftlab={part:null,values:{},at:null,on,save:v=>send({cal:'save',values:v}),setParam:(name,value)=>send({cal:'param',name,value}),subscribe:(o=true)=>send({cal:'subscribe',on:!!o})};
addEventListener('message',e=>{if(e.source!==P)return;const m=e.data||{};if(m.cal==='init'){liftlab.part=m.part;liftlab.values=m.values||{};liftlab.at=m.at;for(const[k,v]of Object.entries(m.theme||{}))document.documentElement.style.setProperty(k,v);}
if(m.cal==='values'){liftlab.values=m.values||{};liftlab.at=m.at;}(h[m.cal]||[]).forEach(f=>f(m.cal==='reading'?m.r:m.cal==='values'?m.values:m));});
new ResizeObserver(()=>send({cal:'height',px:document.documentElement.scrollHeight})).observe(document.documentElement);})();`;
const calEsc = s => String(s).replace(/<\/script/gi, '<\\/script');
function calFrame(card, k) {
  const { c, cal } = card;
  const doc = `<!doctype html><html><head><meta charset="utf-8"><meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:">
<style>html{font:14px/1.4 var(--f-body,system-ui);color:var(--ink,#222);background:transparent}body{margin:0}button{font:inherit}</style></head><body>${k.html || ''}<script>${calEsc(CAL_FRAME_PRELUDE)}</script><script>${calEsc(k.js || '')}</script></body></html>`;
  const f = el('iframe', { class: 'cal-frame', sandbox: 'allow-scripts', title: cal.label, srcdoc: doc });
  f.style.height = (k.height || 120) + 'px';
  let sub = 0, timer = null;
  const post = m => f.contentWindow && f.contentWindow.postMessage(m, '*');
  const kept = () => calKept(c, cal.id) || {};
  const theme = () => { const s = getComputedStyle(document.documentElement), o = {}; for (const v of ['--ink', '--muted', '--panel', '--line', '--accent', '--good', '--bad', '--f-body', '--f-mono']) o[v] = s.getPropertyValue(v).trim(); return o; };
  const init = () => post({ cal: 'init', part: { name: c.name, type: sensorTypeId(c), params: Object.fromEntries(Object.keys((sensorTypeOf(c) || {}).params || {}).map(n => [n, c[n]])) }, values: kept().values || {}, at: kept().at || null, theme: theme() });
  f.addEventListener('load', init);
  const onMsg = e => {
    if (!f.isConnected) { removeEventListener('message', onMsg); clearInterval(timer); return; }
    if (e.source !== f.contentWindow) return;
    const m = e.data || {};
    if (m.cal === 'height' && m.px > 0) f.style.height = Math.min(900, Math.ceil(m.px)) + 'px';
    else if (m.cal === 'subscribe') { clearInterval(timer); timer = m.on ? setInterval(() => { if (!f.isConnected) { clearInterval(timer); return; } const r = calReading(c); if (r) post({ cal: 'reading', r, t: S.t }); }, 100) : null; }
    else if (m.cal === 'save' && m.values && typeof m.values === 'object') {
      const v = Object.fromEntries(Object.entries(m.values).filter(([n, x]) => CAL_NAME.test(n) && typeof x === 'number' && Number.isFinite(x)).slice(0, 64));
      if (Object.keys(v).length) calKeep(c, cal.id, { ...(kept().values || {}), ...v });   // (added to what it keeps: a page saves what it found)
    } else if (m.cal === 'param' && calParamOk(c, m.name, m.value)) calKeep(c, cal.id, kept().values || {}, { [m.name]: m.value });
  };
  addEventListener('message', onMsg);
  let seen = '';
  return { node: f, refresh: () => { const s = JSON.stringify(kept()); if (s !== seen) { seen = s; post({ cal: 'values', values: kept().values || {}, at: kept().at || null }); } } };
}
