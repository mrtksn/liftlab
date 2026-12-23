'use strict';
// World fields (World editor → Environment → Fields): named quantities over the world (humidity, a gas, a radio signal), each a
// number or a formula of x, y, z (m, the world's axes) and t (s), in rn, the flight programs' language. A sensor type
// reads one where the sensor is by listing field:<name> in its probes (sensor-models.js). They are the world's: saved
// with it, in maps and in recordings (envr.fields: [{ name, unit, expr }], replaced whole on every change).

const WORLD_FIELD_NAME = /^[A-Za-z][A-Za-z0-9_]{0,23}$/;
const WORLD_FIELD_MAX = 16;
const WORLD_FIELD_FNS = new Map();   // formula → { P, f, A } or { error }
function worldFieldFn(expr) {
  let m = WORLD_FIELD_FNS.get(expr);
  if (m) return m;
  if (typeof expr !== 'string' || !expr.trim() || expr.length > 400) m = { error: 'a number or a formula, up to 400 characters' };
  else if (/[;{}]/.test(expr)) m = { error: 'one formula: no ; { or }' };
  else try {
    const { num } = RT;
    const P = rnCompileAll({ f: `function f(x, y, z, t) {\nreturn (${expr});\n}` }, { f: { names: ['x', 'y', 'z', 't'], args: [num, num, num, num], ret: num } }, {});
    const e = Object.entries(P.errors)[0];
    if (e) m = { error: (P.where[e[0]] || {}).reason || e[1] };
    else { rnVerify(P); m = { P, f: P.fns.f, A: rnArena(P) }; }
  } catch (e) { m = { error: e.message }; }
  if (WORLD_FIELD_FNS.size > 64) WORLD_FIELD_FNS.clear();
  WORLD_FIELD_FNS.set(expr, m);
  return m;
}
const worldFields = () => Array.isArray(envr.fields) ? envr.fields : [];
const worldField = name => worldFields().find(f => f.name === name) || null;
// A field's problems (empty: fine).
function worldFieldErrors(f, all = worldFields()) {
  const e = [];
  if (!f || !WORLD_FIELD_NAME.test(f.name || '')) e.push('name: letters, digits and _, starting with a letter');
  else if (all.filter(x => x.name === f.name).length > 1) e.push('name: used twice');
  if (f && f.unit != null && (typeof f.unit !== 'string' || f.unit.length > 12)) e.push('unit: up to 12 characters');
  const m = worldFieldFn(f && f.expr); if (m.error) e.push(m.error);
  return e;
}
// A field's value at a world position, now (0: no such field, or its formula fails there).
function worldFieldAt(name, pos, t = S.t) {
  const f = worldField(name); if (!f) return 0;
  const m = worldFieldFn(f.expr); if (m.error) return 0;
  const a = m.f.args, A = m.A;
  A[a[0].addr] = pos[0]; A[a[1].addr] = pos[1]; A[a[2].addr] = pos[2]; A[a[3].addr] = t;
  try { rnRun(m.P, A, 'f'); } catch (e) { return 0; }
  const v = A[m.f.ret.addr]; return Number.isFinite(v) ? v : 0;
}
// A map file's fields (maps.js mapDecode): checked, copied; throws on a bad one.
function worldFieldsDecode(list) {
  if (list == null) return [];
  if (!Array.isArray(list) || list.length > WORLD_FIELD_MAX) throw new Error('fields');
  const out = list.map(f => ({ name: String(f && f.name), unit: String((f && f.unit) || ''), expr: String(f && f.expr) }));
  for (const f of out) if (worldFieldErrors(f, out).length) throw new Error('field ' + f.name);
  return out;
}
// What the design's sensors read from the world that it doesn't have.
function worldFieldsMissing(comps = cfg.comps) {
  const need = new Map();
  for (const c of comps) if (c.type === 'sensor') for (const p of ((sensorTypeOf(c) || {}).probes || [])) if (p.startsWith('field:') && !worldField(p.slice(6))) need.set(p.slice(6), c.name);
  return need;
}

/* ── World editor → Environment → Fields ── */
function worldFieldsSet(fn) {
  const list = worldFields().map(f => ({ ...f })); fn(list); envr.fields = list;
  if (typeof save === 'function') save();
  renderWorldFields();
}
function renderWorldFields() {
  const box = document.getElementById('worldFields'); if (!box) return;
  const list = worldFields(), rows = list.map((f, i) => {
    const inp = (key, label, cls, max) => {
      const n = UI.input({ type: 'text', id: `wf-${key}-${i}`, class: cls, value: f[key] || '', maxlength: String(max), 'aria-label': label + ' of field ' + (i + 1), spellcheck: 'false' });
      n.addEventListener('change', () => worldFieldsSet(L => { L[i][key] = n.value.trim(); }));
      return n;
    };
    const errs = worldFieldErrors(f, list);
    return el('div', { class: 'wf-row' }, inp('name', 'Name', 'wf-name', 24), inp('unit', 'Unit', 'wf-unit', 12), inp('expr', 'Value or formula', 'wf-expr', 400),
      UI.button({ class: 'btn sm', 'aria-label': 'Remove ' + (f.name || 'field'), text: '×', onclick: () => worldFieldsSet(L => { L.splice(i, 1); }) }),
      errs.length ? el('p', { class: 'dissue ui-notice bad wf-err', text: errs.join(' · ') }) : null);
  });
  const missing = worldFieldsMissing();
  box.replaceChildren(...rows,
    ...[...missing].map(([n, who]) => el('p', { class: 'dissue ui-notice', text: `${who} reads ${n}: add it` })),
    el('div', { class: 'hrow' }, UI.button({ class: 'btn sm', id: 'wfAdd', text: '+ Field',
      onclick: () => worldFieldsSet(L => { const n = [...missing.keys()].find(k => !L.some(f => f.name === k)); let k = 1; while (L.some(f => f.name === 'field' + k)) k++; L.push({ name: n || 'field' + k, unit: '', expr: '0' }); }) })),
    el('p', { class: 'hint', text: 'A number, or a formula of x, y, z (m) and t (s): 50 + 10 * Math.sin(t / 60). Sensors read them where they are.' }));
  const add = document.getElementById('wfAdd'); if (add) add.disabled = list.length >= WORLD_FIELD_MAX;
}
if (typeof module !== 'undefined') module.exports = { worldFieldFn, worldFieldErrors, worldFieldAt, worldFieldsDecode, worldFieldsMissing };
