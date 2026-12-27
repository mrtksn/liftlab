// FC lab (fc-ide.html): the panel and the constants as forms, beside their JSON. The form reads the JSON, and each
// change writes it back (two-space JSON, as LiftLab writes it), the file it changes and no other; what it doesn't show
// (a key of its own) stays as it is. Groups, knobs, values shown, the Pi's part, the attitude and the design's settings
// for the panel; for the constants, their values by group, with what each is (the panel's tags have that). Renaming a
// knob or a constant renames knobs.name and C.name in the functions too. Undo and Redo (⌘Z, ⇧⌘Z) take back form edits.
// fc-ide.js makes it: fcFormMake(api), api = { host, read(part), write({ panel, constants, files }), files(), hasPi(),
// problems(), toCode() }.
'use strict';
function fcFormMake(api) {
  const host = api.host;
  const el = (tag, attrs = {}, ...kids) => {
    const e = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs)) {
      if (k === 'class') e.className = v; else if (k === 'text') e.textContent = v;
      else if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
      else if (k === 'value') e.value = v; else if (k === 'checked') e.checked = !!v;
      else if (v != null && v !== false) e.setAttribute(k, v === true ? '' : v);
    }
    for (const c of kids) if (c != null && c !== false) e.append(c);
    return e;
  };
  const fmt = o => JSON.stringify(o, null, 2) + '\n';
  const isObj = v => v && typeof v === 'object' && !Array.isArray(v);
  const num = s => { const t = String(s).trim(); if (!t) return null; const n = Number(t); return Number.isFinite(n) ? n : NaN; };
  const show = v => v == null ? '' : String(v);
  const TABS = { control: 'Control tab', tuning: 'Tuning tab', lab: 'FC lab only' };
  const KINDS = { slider: 'Slider', switch: 'Switch', button: 'Button', pi: 'Set by the Pi' };
  const STICK = { throttle: 'Throttle', roll: 'Roll', pitch: 'Pitch', yaw: 'Yaw', climb: 'Climb' };
  const PILOT = { arm: 'Arm', fly: 'Take off / land', hold: 'Hold here', home: 'Home' };
  const FILTER = { lowpass: 'gyro low-pass', lowpass2: 'second low-pass', dterm: 'D-term low-pass', notch: 'notch', width: 'notch width', follow: 'notch follows the motors', auto: 'the filters tune themselves', record: 'record the gyro' };

  let part = null;            // 'panel' or 'constants': the one shown
  let M = null;               // { panel, constants }: as parsed, edited in place, written back
  let bad = {};               // { panel: why, constants: why }: what doesn't read as JSON
  let find = '';
  const opened = new Set();   // the knobs with their more settings open (by index)
  const H = { panel: { hist: [], redo: [] }, constants: { hist: [], redo: [] } };   // the undo of each, as edited in its form

  /* ── reading, writing, undo ── */
  function parse() {
    M = {}; bad = {};
    for (const p of ['panel', 'constants']) {
      try { const v = JSON.parse(api.read(p) || '{}'); if (!isObj(v)) throw new Error('it is not { … }'); M[p] = v; }
      catch (e) { bad[p] = e.message; M[p] = null; }
    }
  }
  const snap = parts => Object.fromEntries(parts.map(p => [p, p === 'files' ? { ...api.files() } : api.read(p)]));
  // One change: fn edits M (and returns the files it changed, if any); key: changes with the same key within a moment are
  // one step of undo (typing in a field).
  function edit(key, parts, fn, again = false) {
    const before = snap(parts), files = fn();
    if (files === false) return;
    const after = {};
    for (const p of parts) after[p] = p === 'files' ? files || before.files : fmt(M[p]);
    if (parts.every(p => p === 'files' ? JSON.stringify(after.files) === JSON.stringify(before.files) : after[p] === before[p])) { if (again) render(); return; }
    api.write(after);
    const { hist, redo } = H[part], top = hist[hist.length - 1], now = Date.now();
    if (top && key && top.key === key && now - top.t < 1500 && parts.every(p => p in top.after)) { Object.assign(top.after, after); top.t = now; }
    else { hist.push({ key, t: now, before, after }); if (hist.length > 200) hist.shift(); }
    redo.length = 0;
    if (again) render(); else undoShow();
  }
  // (only while what it changed is still as it left it: an edit in the code meanwhile ends the history)
  const still = e => Object.entries(e).every(([p, v]) => p === 'files' ? JSON.stringify(api.files()) === JSON.stringify(v) : api.read(p) === v);
  function back(redoing) {
    const { hist, redo } = H[part], from = redoing ? redo : hist, to = redoing ? hist : redo, e = from.pop(); if (!e) return;
    if (!still(redoing ? e.before : e.after)) { hist.length = redo.length = 0; render(); return; }
    api.write(redoing ? e.after : e.before); to.push(e); e.t = 0; parse(); render();
  }
  const undo = () => back(false), redoIt = () => back(true);
  function undoShow() { const u = host.querySelector('[data-undo]'), r = host.querySelector('[data-redo]'); if (u) u.disabled = !H[part].hist.length; if (r) r.disabled = !H[part].redo.length; }

  /* ── what the functions read ── */
  function uses() {
    const C = new Map(), K = new Map();
    for (const src of Object.values(api.files())) {
      for (const m of String(src).matchAll(/\bC\.([A-Za-z_$][\w$]*)/g)) C.set(m[1], (C.get(m[1]) || 0) + 1);
      for (const m of String(src).matchAll(/\bknobs\.([A-Za-z_$][\w$]*)/g)) K.set(m[1], (K.get(m[1]) || 0) + 1);
    }
    return { C, K };
  }
  const esc = s => s.replace(/[$]/g, '\\$&');
  function renameIn(prefix, from, to) {   // knobs.from / C.from → to, in every function; the files changed
    const re = new RegExp(`\\b${prefix}\\.${esc(from)}(?![\\w$])`, 'g'), out = { ...api.files() };
    for (const k of Object.keys(out)) out[k] = out[k].replace(re, `${prefix}.${to}`);
    return out;
  }
  const usesText = n => n ? `${n} use${n === 1 ? '' : 's'}` : 'not read';

  /* ── fields ── */
  // A text field that writes as it's typed: ok(value) → false when it doesn't do (marked, not written)
  function text(f, value, ok, attrs = {}) {
    const i = el('input', { type: 'text', spellcheck: 'false', autocomplete: 'off', 'data-f': f, value: show(value), ...attrs });
    i.addEventListener('input', () => i.classList.toggle('bad', ok(i.value, false) === false));
    return i;
  }
  // A number field: blank is "left out" when blank says what it is (placeholder), else not a number
  function numField(f, value, set, attrs = {}) {
    const i = el('input', { type: 'text', inputmode: 'decimal', class: 'fm-n', spellcheck: 'false', autocomplete: 'off', 'data-f': f, value: show(value), ...attrs });
    i.addEventListener('input', () => {
      const v = num(i.value), blankOk = attrs.placeholder != null;
      const okay = v === null ? blankOk : !Number.isNaN(v);
      i.classList.toggle('bad', !okay); if (okay) set(v);
    });
    return i;
  }
  // A name: written when it's left (Enter or elsewhere), as renames change the functions too
  function nameField(f, value, rename, taken) {
    const i = el('input', { type: 'text', class: 'fm-name', spellcheck: 'false', autocomplete: 'off', 'data-f': f, value });
    const why = v => !RT_NAME.test(v) ? 'letters, digits and _ only, not starting with a digit' : v !== value && taken(v) ? `there is a ${v} already` : '';
    i.addEventListener('input', () => { const w = why(i.value.trim()); i.classList.toggle('bad', !!w); i.title = w; });
    i.addEventListener('keydown', e => { if (e.key === 'Enter') i.blur(); });
    i.addEventListener('change', () => { const v = i.value.trim(); if (v === value) return; if (why(v)) { i.value = value; i.classList.remove('bad'); i.title = ''; return; } rename(v); });
    return i;
  }
  function select(f, value, options, set, attrs = {}) {
    const s = el('select', { 'data-f': f, ...attrs }, ...Object.entries(options).map(([v, t]) => el('option', { value: v, text: t })));
    s.value = value; s.addEventListener('change', () => set(s.value)); return s;
  }
  const check = (f, on, set, label, title) => el('label', { class: 'fm-chk', title }, el('input', { type: 'checkbox', 'data-f': f, checked: on, onchange: e => set(e.target.checked) }), label);
  const mini = (txt, title, fn, attrs = {}) => el('button', { type: 'button', class: 'fm-mini', title, 'aria-label': title, onclick: fn, ...attrs }, txt);
  const lab = (t, input) => el('label', { class: 'fm-in' }, el('span', { text: t }), input);
  const matches = (...s) => !find || s.some(x => x && String(x).toLowerCase().includes(find));

  /* ── the panel ── */
  const P = () => M.panel;
  const tags = () => Array.isArray(P()?.tags) ? P().tags : [];
  const knobs = () => Array.isArray(P()?.knobs) ? P().knobs : [];
  const kindOf = k => k.from === 'pi' ? 'pi' : k.kind || 'slider';
  function tagConsts(t) { if (Array.isArray(t.constants)) t.constants = Object.fromEntries(t.constants.map(n => [n, ''])); else if (!isObj(t.constants)) t.constants = {}; return t.constants; }
  const tagOf = n => tags().find(t => t && (Array.isArray(t.constants) ? t.constants.includes(n) : isObj(t.constants) && Object.hasOwn(t.constants, n)));
  const tagOptions = () => ({ '': '(no group)', ...Object.fromEntries(tags().filter(t => t && t.name).map(t => [t.name, t.name])) });
  const ensure = (o, k, d) => (o[k] = isObj(o[k]) || Array.isArray(o[k]) ? o[k] : d);
  const rekey = (o, from, to) => Object.fromEntries(Object.entries(o).map(([k, v]) => [k === from ? to : k, v]));

  function groupsSec() {
    const T = tags(), K = knobs(), cn = new Set(Object.keys(M.constants || {}));
    const rows = T.map((t, i) => {
      if (!matches(t.name, t.about)) return null;
      const nk = K.filter(k => k.tag === t.name).length, nc = Object.keys(Array.isArray(t.constants) ? Object.fromEntries(t.constants.map(n => [n, 1])) : t.constants || {}).filter(n => cn.has(n)).length;
      return el('div', { class: 'fm-row fm-tag', 'data-tag': t.name },
        text(`t${i}.name`, t.name, (v, _) => { const n = v.trim(); if (!n || T.some((x, j) => j !== i && x.name === n)) return false;
          edit(`t${i}.name`, ['panel'], () => { for (const k of K) if (k.tag === t.name) k.tag = n; t.name = n; }); }, { class: 'fm-name', 'aria-label': 'The group\'s name', onchange: () => render() }),
        select(`t${i}.tab`, t.tab ?? 'tuning', TABS, v => edit('', ['panel'], () => { t.tab = v; })),
        text(`t${i}.about`, t.about, v => edit(`t${i}.about`, ['panel'], () => { if (v.trim()) t.about = v; else delete t.about; }), { placeholder: 'What it is for', 'aria-label': 'What the group is for' }),
        el('span', { class: 'fm-muted', text: `${nk} knob${nk === 1 ? '' : 's'} · ${nc} constant${nc === 1 ? '' : 's'}` }),
        el('span', { class: 'fm-acts' },
          mini('↑', 'Move up', () => edit('', ['panel'], () => { if (!i) return false; [T[i - 1], T[i]] = [T[i], T[i - 1]]; }, true), { disabled: !i }),
          mini('↓', 'Move down', () => edit('', ['panel'], () => { if (i === T.length - 1) return false; [T[i + 1], T[i]] = [T[i], T[i + 1]]; }, true), { disabled: i === T.length - 1 }),
          mini('×', `Delete the group ${t.name}`, () => {
            if ((nk || nc) && !confirm(`Delete the group ${t.name}?\n\nIts ${nk} knob${nk === 1 ? '' : 's'} and ${nc} constant${nc === 1 ? '' : 's'} stay, in no group (what its constants are goes with it).`)) return;
            edit('', ['panel'], () => { for (const k of K) if (k.tag === t.name) delete k.tag; T.splice(i, 1); }, true);
          })));
    });
    const add = () => edit('', ['panel'], () => {
      let n = 'New group', j = 2; while (T.some(t => t.name === n)) n = `New group ${j++}`;
      ensure(P(), 'tags', []).push({ name: n, tab: 'tuning', about: '' }); focusNext = `t${tags().length - 1}.name`;
    }, true);
    return sec('p.groups', 'Groups', 'Where the knobs and the constants show in LiftLab, and under what heading', [
      T.length ? el('div', { class: 'fm-row fm-tag fm-head' }, ...['Name', 'Shown in', 'What it is for', '', ''].map(t => el('span', { text: t }))) : el('p', { class: 'fm-muted', text: 'No groups: LiftLab puts the knobs in the Control tab and the constants under Constants.' }),
      ...rows], el('button', { type: 'button', class: 'btn xs', onclick: add }, '+ Group'));
  }

  function knobRow(k, i, U) {
    const K = knobs(), kind = kindOf(k), on = opened.has(i), f = `k${i}`;
    const set = (key, fn, again) => edit(key, ['panel'], fn, again);
    const range = [];
    if (kind === 'slider' || kind === 'pi') {
      const d = kind === 'pi' ? { min: -1e6, max: 1e6 } : { min: 0, max: 1 };
      range.push(lab('min', numField(`${f}.min`, k.min, v => set(`${f}.min`, () => { if (v == null) delete k.min; else k.min = v; }), { placeholder: String(d.min) })),
        lab('max', numField(`${f}.max`, k.max, v => set(`${f}.max`, () => { if (v == null) delete k.max; else k.max = v; }), { placeholder: String(d.max) })));
      if (kind === 'slider') range.push(lab('step', numField(`${f}.step`, k.step, v => set(`${f}.step`, () => { if (v == null) delete k.step; else k.step = v; }), { placeholder: String(+(((k.max ?? 1) - (k.min ?? 0)) / 100).toPrecision(3)), title: 'Left out: a hundredth of the range' })));
      range.push(lab('starts', numField(`${f}.value`, k.value, v => set(`${f}.value`, () => { if (v == null) delete k.value; else k.value = v; }), { placeholder: kind === 'pi' ? '0' : String(k.min ?? 0), title: 'Where it starts (left out: at min)' })));
    } else if (kind === 'switch') {
      range.push(check(`${f}.value`, !!k.value, v => set('', () => { k.value = v ? 1 : 0; }), 'starts on'),
        check(`${f}.keep`, k.keep === true, v => set('', () => { if (v) k.keep = true; else delete k.keep; }), 'Stop leaves it', 'A setting: Stop (and a new program) leave it as it is, where other switches go off'));
    } else if (kind === 'button') range.push(el('span', { class: 'fm-muted', text: '1 while it\'s pressed' }));
    if (kind === 'pi') range.push(el('span', { class: 'fm-muted', text: 'the Pi\'s program sets it' }));
    // what else it is: shown as words when folded
    const more = [k.ack && 'must be answered', k.view && 'on the 3D view', k.stick && `stick: ${STICK[k.stick] || k.stick}`, k.test && `motor test: ${k.test}`, k.pilot && `pilot: ${PILOT[k.pilot] || k.pilot}`, k.filter && `filter: ${FILTER[k.filter] || k.filter}`, kind === 'slider' && k.keep === false && 'starts at its value every time', k.with && `only with ${k.with}`].filter(Boolean);
    const n = U.K.get(k.name) || 0;
    const row = el('div', { class: 'fm-row fm-knob' + (on ? ' open' : ''), 'data-knob': k.name },
      nameField(`${f}.name`, k.name, v => edit('', ['panel', 'files'], () => { const files = renameIn('knobs', k.name, v); k.name = v; return files; }, true), v => K.some(x => x.name === v)),
      text(`${f}.label`, k.label, v => set(`${f}.label`, () => { if (v.trim()) k.label = v; else delete k.label; }), { placeholder: k.name, 'aria-label': 'Its label' }),
      select(`${f}.kind`, kind, KINDS, v => set('', () => kindTo(k, v), true)),
      el('span', { class: 'fm-fields' }, ...range, ...(more.length && !on ? [el('span', { class: 'fm-badges' }, ...more.map(t => el('span', { class: 'fm-badge ui-chip', text: t })))] : [])),
      select(`${f}.tag`, k.tag ?? '', tagOptions(), v => set('', () => { if (v) k.tag = v; else delete k.tag; }, true)),
      el('span', { class: 'fm-acts' },
        el('span', { class: 'fm-uses' + (n ? '' : ' none'), text: usesText(n), title: n ? `The functions read knobs.${k.name} in ${n} place${n === 1 ? '' : 's'}` : `No function reads knobs.${k.name}` }),
        kind === 'slider' || kind === 'switch' || kind === 'button' ? mini(on ? '▴' : '⋯', on ? 'Fewer settings' : 'More settings: must be answered, stick, motor test, pilot control, filter, what it needs', () => { if (on) opened.delete(i); else opened.add(i); render(); }, { 'aria-expanded': String(on) }) : null,
        mini('↑', 'Move up (the knobs\' order is the program\'s)', () => move(i, -1)),
        mini('↓', 'Move down', () => move(i, 1)),
        mini('×', `Delete ${k.name}`, () => {
          if (n && !confirm(`Delete the knob ${k.name}?\n\nThe functions read knobs.${k.name} in ${n} place${n === 1 ? '' : 's'}: they won't compile until changed.`)) return;
          opened.clear(); set('', () => { K.splice(i, 1); }, true);
        })));
    if (!on) return row;
    const adv = [check(`${f}.ack`, k.ack === true, v => set('', () => { if (v) k.ack = true; else delete k.ack; }), 'must be answered', 'It shows that it waits until the program logs a line about it, then ✓; or ✕ and why: on "NAME refused: why", or with no answer')];
    if (kind === 'slider') adv.push(
      lab('stick', select(`${f}.stick`, k.stick ?? '', { '': '(none)', ...STICK }, v => set('', () => { if (v) k.stick = v; else delete k.stick; }), { title: 'The pilot\'s keys and pads move it' })),
      lab('motor test', select(`${f}.test`, k.test ?? '', { '': '(no)', motor: 'which motor', throttle: 'its throttle' }, v => set('', () => { if (v) k.test = v; else delete k.test; }), { title: 'LiftLab\'s motor test holds it' })),
      lab('after Stop', select(`${f}.keep`, k.keep === false ? 'false' : '', { '': 'kept where it was', false: 'back at its start' }, v => set('', () => { if (v === 'false') k.keep = false; else delete k.keep; }))));
    if (kind !== 'slider') adv.push(check(`${f}.view`, k.view === true, v => set('', () => { if (v) k.view = true; else delete k.view; }), 'on the 3D view', 'A button of its own over the 3D view, above the others'));
    const pil = Object.fromEntries(Object.entries(PILOT).filter(([p]) => RT_PILOT[p] === kind)), fil = Object.fromEntries(Object.entries(FILTER).filter(([p]) => RT_FILTERS[p] === kind));
    if (Object.keys(pil).length) adv.push(lab('pilot', select(`${f}.pilot`, k.pilot ?? '', { '': '(none)', ...pil }, v => set('', () => { if (v) k.pilot = v; else delete k.pilot; }), { title: 'The simulator\'s control that works it' })));
    if (Object.keys(fil).length) adv.push(lab('filter', select(`${f}.filter`, k.filter ?? '', { '': '(none)', ...fil }, v => set('', () => { if (v) k.filter = v; else delete k.filter; }), { title: 'What it does to the gyro, for LiftLab\'s picture of it' })));
    const consts = Object.keys(M.constants || {}), needs = k.with ?? '';
    if (consts.length) adv.push(lab('only with', select(`${f}.with`, needs, { '': '(always there)', ...(!needs || consts.includes(needs) ? {} : { [needs]: `${needs} (no such constant)` }), ...Object.fromEntries(consts.map(n => [n, n])) }, v => set('', () => { if (v) k.with = v; else delete k.with; }), { title: 'The control is there while that constant isn\'t 0: a design without it has no use for it' })));
    return el('div', { class: 'fm-knob-wrap' }, row, el('div', { class: 'fm-more' }, ...adv));
  }
  function kindTo(k, v) {
    const was = kindOf(k); if (was === v) return false;
    const drop = (...a) => a.forEach(x => delete k[x]);
    if (v === 'pi') { drop('kind', 'step', 'stick', 'test', 'keep', 'pilot', 'filter', 'ack'); k.from = 'pi'; return; }
    if (k.from === 'pi') delete k.from;
    k.kind = v;
    if (v !== 'slider') drop('min', 'max', 'step', 'stick', 'test');
    if (v === 'switch') { k.value = k.value ? 1 : 0; if (k.keep !== true) delete k.keep; }
    if (v === 'button') drop('value', 'keep');
    if (v === 'slider' && k.keep === true) delete k.keep;
    if (k.pilot && RT_PILOT[k.pilot] !== v) delete k.pilot; if (v === 'slider') delete k.view;
    if (k.filter && RT_FILTERS[k.filter] !== v) delete k.filter;
  }
  function move(i, d) {   // up or down among the knobs of its group
    const K = knobs(), tag = K[i].tag ?? '';
    let j = i + d; while (j >= 0 && j < K.length && (K[j].tag ?? '') !== tag) j += d;
    if (j < 0 || j >= K.length) return;
    const oi = opened.has(i), oj = opened.has(j); opened.delete(i); opened.delete(j); if (oi) opened.add(j); if (oj) opened.add(i);
    edit('', ['panel'], () => { [K[i], K[j]] = [K[j], K[i]]; }, true); focusNext = `k${j}.name`;
  }
  function knobsSec(U) {
    const K = knobs(), T = tags(), out = [];
    const groups = [...T.filter(t => t && t.name).map(t => ({ name: t.name, sub: TABS[t.tab ?? 'tuning'] || '' })), { name: '', sub: '' }];
    for (const g of groups) {
      const idx = K.map((k, i) => i).filter(i => (K[i].tag ?? '') === g.name || (!g.name && !T.some(t => t.name === K[i].tag)));
      const shown = idx.filter(i => matches(K[i].name, K[i].label, g.name));
      if (!shown.length && (find || !g.name && !idx.length)) continue;
      out.push(el('div', { class: 'fm-sub' }, el('strong', { text: g.name || (T.length ? 'In no group' : 'Knobs') }), g.sub ? el('span', { class: 'fm-muted', text: g.sub }) : null,
        el('span', { class: 'lab-spacer' }), el('button', { type: 'button', class: 'btn xs', onclick: () => addKnob(g.name) }, '+ Knob')));
      if (!shown.length) out.push(el('p', { class: 'fm-muted fm-empty', text: 'No knobs.' }));
      for (const i of shown) out.push(knobRow(K[i], i, U));
    }
    const head = el('div', { class: 'fm-row fm-knob fm-head' }, ...['Name', 'Label', 'Kind', 'Range and start', 'Group', ''].map(t => el('span', { text: t })));
    return sec('p.knobs', 'Knobs', `The sliders, switches and buttons: knobs.name in the functions · ${K.length} of ${RT_KNOB_MAX}`, [K.length ? head : null, ...out]);
  }
  function addKnob(tag) {
    const K = knobs(); let n = 'knob', j = 1; while (K.some(k => k.name === n + j)) j++; n += j;
    edit('', ['panel'], () => {
      const k = { name: n, ...(tag ? { tag } : {}), kind: 'slider', label: 'New knob', min: 0, max: 1, value: 0 };
      const last = K.map(x => x.tag ?? '').lastIndexOf(tag);
      ensure(P(), 'knobs', []).splice(last < 0 ? K.length : last + 1, 0, k);
      focusNext = `k${knobs().indexOf(k)}.name`;
    }, true);
  }

  // A list of names, as chips: × takes one out, dragging moves one, the field adds one
  function chips(f, list, setList, max, note) {
    const box = el('div', { class: 'fm-chips' }); let from = -1;
    list.forEach((n, i) => {
      const c = el('span', { class: 'fm-chip' + (matches(n) || !find ? '' : ' dim'), draggable: 'true', title: 'Drag to move it' }, el('span', { text: n }), mini('×', `Take ${n} out`, () => setList(list.filter((_, j) => j !== i))));
      c.addEventListener('dragstart', e => { from = i; e.dataTransfer.effectAllowed = 'move'; e.dataTransfer.setData('text/plain', n); });
      c.addEventListener('dragover', e => { if (from >= 0) { e.preventDefault(); c.classList.add('over'); } });
      c.addEventListener('dragleave', () => c.classList.remove('over'));
      c.addEventListener('drop', e => { e.preventDefault(); if (from < 0 || from === i) return; const a = list.slice(), [x] = a.splice(from, 1); a.splice(i, 0, x); from = -1; setList(a); });
      box.append(c);
    });
    const inp = el('input', { type: 'text', class: 'fm-name fm-add', placeholder: list.length >= max ? 'full' : '+ name', 'data-f': `${f}.add`, spellcheck: 'false', autocomplete: 'off', disabled: list.length >= max, 'aria-label': 'Add a name' });
    inp.addEventListener('keydown', e => {
      if (e.key !== 'Enter') return; e.preventDefault();
      const v = inp.value.trim(), why = !RT_NAME.test(v) ? 'letters, digits and _ only' : list.includes(v) ? `${v} is there already` : '';
      if (why) { inp.classList.add('bad'); inp.title = why; return; }
      focusNext = `${f}.add`; setList([...list, v]);
    });
    inp.addEventListener('input', () => { inp.classList.remove('bad'); inp.title = ''; });
    box.append(inp, el('span', { class: 'fm-muted', text: `${list.length} / ${max}${note ? ' · ' + note : ''}` }));
    return box;
  }
  function showSec() {
    const p = P(), list = Array.isArray(p.show) ? p.show : [];
    return sec('p.show', 'Values shown', 'What tick\'s show has, by name, in this order: the console, the scope and LiftLab\'s readouts', [
      chips('show', list, a => edit('', ['panel'], () => { p.show = a; }, true), RT_SHOW_MAX)]);
  }
  function piSec() {
    const p = P(); if (p.pi == null && !api.hasPi()) return null;
    const on = isObj(p.pi), pi = on ? p.pi : {}, list = Array.isArray(pi.show) ? pi.show : [], cov = isObj(pi.cover) ? pi.cover : null;
    const set = (key, fn, again) => edit(key, ['panel'], () => { if (!isObj(p.pi)) p.pi = {}; return fn(p.pi); }, again);
    const body = [el('div', { class: 'fm-in fm-block' }, el('span', { text: 'values its program shows' }), chips('pi.show', list, a => set('', q => { q.show = a; }, true), RT_SHOW_MAX)),
      el('div', { class: 'fm-line' }, lab('runs', numField('pi.hz', pi.hz, v => set('pi.hz', q => { if (v == null) delete q.hz; else q.hz = v; }), { placeholder: String(RT_PI_HZ), title: `1 to ${RT_PI_HZ_MAX}` })), el('span', { class: 'fm-muted', text: 'times a second' }))];
    body.push(el('div', { class: 'fm-line' }, check('pi.cover', !!cov, v => set('', q => { if (v) q.cover = { show: list[0] || '', is: [] }; else { delete q.cover; delete p.cover; } }, true), 'Flies on without the page',
      'While one of the Pi program\'s values is one of these, it flies on when the page goes away; otherwise a quiet link stops the motors after half a second')));
    if (cov) body.push(el('div', { class: 'fm-line fm-indent' },
      lab('while', select('pi.cover.show', cov.show ?? '', { ...(list.includes(cov.show) ? {} : { [cov.show ?? '']: cov.show || '(pick one)' }), ...Object.fromEntries(list.map(n => [n, n])) }, v => set('', q => { q.cover.show = v; }))),
      lab('is one of', text('pi.cover.is', (cov.is || []).join(', '), v => { const a = v.split(/[\s,]+/).filter(Boolean).map(Number); if (!a.length || !a.every(x => Number.isInteger(x) && x >= 0 && x < 32)) return false; set('pi.cover.is', q => { q.cover.is = a; }); }, { class: 'fm-wide', placeholder: '3, 4, 5', title: 'Whole numbers from 0 to 31' })),
      lab('for at most', numField('pi.cover.seconds', cov.seconds, v => set('pi.cover.seconds', q => { if (v == null) delete q.cover.seconds; else q.cover.seconds = v; }), { placeholder: '∞', title: 'Seconds, to 120; left out: as long as it flies' })), el('span', { class: 'fm-muted', text: 's' })));
    // the ESP32's own (cover): its program flies on without the Pi
    const own = isObj(p.cover) ? p.cover : null, has = Array.isArray(p.show) ? p.show : [];
    if (cov) body.push(el('div', { class: 'fm-line' }, check('cover', !!own, v => set('', () => { if (v) p.cover = { show: has[0] || '', is: [] }; else delete p.cover; }, true), 'The ESP32 flies on without the Pi',
      'While one of tick\'s values is one of these, a quiet link doesn\'t stop the motors: its program sees s.linkAge, and should come down by itself')));
    if (cov && own) body.push(coverRow(own, has));
    return sec('p.pi', 'The Pi\'s program', 'What pi shows, and how often it runs', body);
  }
  // The ESP32's program goes on when nothing is heard: which of tick's values says so. at: what it is indented under
  const coverRow = (own, has, ...more) => el('div', { class: 'fm-line fm-indent' },
    lab('while', select('cover.show', own.show ?? '', { ...(has.includes(own.show) ? {} : { [own.show ?? '']: own.show || '(pick one)' }), ...Object.fromEntries(has.map(n => [n, n])) }, v => edit('', ['panel'], () => { P().cover.show = v; }, true))),
    lab('is one of', text('cover.is', (own.is || []).join(', '), v => { const a = v.split(/[\s,]+/).filter(Boolean).map(Number); if (!a.length || !a.every(x => Number.isInteger(x) && x >= 0 && x < 24)) return false; edit('cover.is', ['panel'], () => { P().cover.is = a; }); }, { class: 'fm-wide', placeholder: '3, 4, 6', title: 'Whole numbers from 0 to 23' })), ...more);
  // (a program without a Pi's part: the page itself is what it may lose)
  function quietSec() {
    const p = P(), has = Array.isArray(p.show) ? p.show : []; if (p.pi != null || api.hasPi()) return null;
    const own = isObj(p.cover) ? p.cover : null, body = [el('div', { class: 'fm-line' }, check('cover', !!own, v => edit('', ['panel'], () => { if (v) p.cover = { show: has[0] || '', is: [] }; else delete p.cover; }, true), 'It goes on when the link is quiet',
      `While one of tick's values is one of these, a quiet link doesn't stop the motors: the program sees s.linkAge and does what is safe, for ${RT_COVER_MAX / 60} minutes at most`))];
    if (own) body.push(coverRow(own, has), el('div', { class: 'fm-line fm-indent' }, lab('what it does then', text('cover.says', own.says ?? '', v => edit('cover.says', ['panel'], () => { if (v.trim()) own.says = v.trim(); else delete own.says; }), { class: 'fm-wide', placeholder: 'it stops where it is' }))));
    return sec('p.cover', 'Link lost', 'What it does when nothing is heard', body);
  }
  // Its state, in a word: LiftLab's tile says it
  function stateSec() {
    const p = P(), S = isObj(p.state) ? p.state : null, has = Array.isArray(p.show) ? p.show : [], says = Array.isArray(S?.says) ? S.says : [], word = w => Array.isArray(w) ? w : [w, ''];
    const set = fn => edit('', ['panel'], fn, true), body = [el('div', { class: 'fm-line' }, check('state.on', !!S, v => set(() => { if (v) p.state = { show: has[0] || '', says: ['Ready'] }; else delete p.state; }), 'LiftLab says what it does, by one of the values shown'))];
    if (S) {
      body.push(el('div', { class: 'fm-line fm-indent' }, lab('by', select('state.show', S.show ?? '', { ...(has.includes(S.show) ? {} : { [S.show ?? '']: S.show || '(pick one)' }), ...Object.fromEntries(has.map(n => [n, n])) }, v => set(() => { S.show = v; })))));
      says.forEach((w, i) => body.push(el('div', { class: 'fm-line fm-indent' }, el('span', { class: 'fm-muted', text: i }), text('state.' + i, word(w)[0], v => { if (!v.trim()) return false; edit('state.' + i, ['panel'], () => { S.says[i] = word(S.says[i])[1] ? [v.trim(), word(S.says[i])[1]] : v.trim(); }); }, { class: 'fm-wide', 'aria-label': `The word for ${i}` }),
        select('state.t' + i, word(w)[1] || '', { '': 'as usual', good: 'good', warn: 'a warning', bad: 'bad' }, v => set(() => { S.says[i] = v ? [word(S.says[i])[0], v] : word(S.says[i])[0]; })), i === says.length - 1 && i ? mini('×', `Remove the word for ${i}`, () => set(() => { S.says.pop(); })) : null)));
      body.push(el('button', { type: 'button', class: 'btn xs', onclick: () => set(() => { S.says.push('…'); }) }, '+ Word'));
    }
    return sec('p.state', 'State', 'A word for each of its values, from 0', body);
  }
  function attitudeSec() {
    const p = P(), a = isObj(p.attitude) ? p.attitude : null, list = Array.isArray(p.show) ? p.show : [];
    const opts = (cur, none) => ({ ...(none ? { '': '(none)' } : {}), ...(cur && !list.includes(cur) ? { [cur]: `${cur} (not shown)` } : {}), ...Object.fromEntries(list.map(n => [n, n])) });
    const set = fn => edit('', ['panel'], fn, true);
    const body = [el('div', { class: 'fm-line' }, check('att.on', !!a, v => set(() => { if (v) p.attitude = { roll: list[0] || '', pitch: list[1] || list[0] || '', units: 'deg' }; else delete p.attitude; }), 'LiftLab draws the drone\'s tilt from values shown'))];
    if (a) {
      body.push(el('div', { class: 'fm-line fm-indent' },
        lab('roll', select('att.roll', a.roll ?? '', opts(a.roll), v => set(() => { a.roll = v; }))),
        lab('pitch', select('att.pitch', a.pitch ?? '', opts(a.pitch), v => set(() => { a.pitch = v; }))),
        lab('yaw', select('att.yaw', a.yaw ?? '', opts(a.yaw, true), v => set(() => { if (v) a.yaw = v; else if ('yaw' in a) a.yaw = null; }))),
        lab('in', select('att.units', a.units ?? 'deg', { deg: 'degrees', rad: 'radians' }, v => set(() => { a.units = v; })))));
      const w = isObj(a.when) ? a.when : null;
      body.push(el('div', { class: 'fm-line fm-indent' },
        lab('only while', select('att.when', w ? w.show ?? '' : '', { '': '(always)', ...opts(w?.show) }, v => set(() => { if (v) a.when = { show: v, is: w?.is ?? 1 }; else delete a.when; }))),
        w ? lab('is', numField('att.is', w.is, v => edit('att.is', ['panel'], () => { w.is = v; }))) : null));
    }
    return sec('p.att', 'Attitude', 'The drone\'s roll and pitch, for LiftLab\'s picture of it', body);
  }
  function designSec() {
    const p = P(), d = isObj(p.design) ? p.design : {}, names = Object.keys(M.constants || {});
    const set = fn => edit('', ['panel'], () => { if (!isObj(p.design)) p.design = {}; return fn(p.design); }, true);
    const rows = Object.entries(d).filter(([n, k]) => matches(n, k, RT_DESIGN[k])).map(([n, k]) => el('div', { class: 'fm-row fm-design' },
      select(`d.${n}.c`, n, { ...(names.includes(n) ? {} : { [n]: `${n} (no such constant)` }), ...Object.fromEntries(names.map(x => [x, x])) }, v => set(q => { if (v === n || Object.hasOwn(q, v)) return false; p.design = rekey(q, n, v); })),
      el('span', { class: 'fm-muted', text: 'is' }),
      select(`d.${n}.k`, k, { ...(Object.hasOwn(RT_DESIGN, k) ? {} : { [k]: k }), ...RT_DESIGN }, v => set(q => { q[n] = v; })),
      mini('×', `Unlink ${n}`, () => set(q => { delete q[n]; if (!Object.keys(q).length) delete p.design; }))));
    const free = names.filter(n => !Object.hasOwn(d, n));
    return sec('p.design', 'The design\'s settings', 'Constants that are one of the design\'s own settings: changing either changes both', [...rows,
      free.length ? el('button', { type: 'button', class: 'btn xs', onclick: () => set(q => { q[free[0]] = Object.keys(RT_DESIGN).find(k => !Object.values(q).includes(k)) || Object.keys(RT_DESIGN)[0]; }) }, '+ Link a constant') : null]);
  }

  /* ── the constants ── */
  // set(key, make, again): make(what it is now) → what it becomes
  function valueField(f, v, set) {
    if (typeof v === 'number') return numField(f, v, x => set(f, () => x));
    if (Array.isArray(v) && v.length && v.every(x => typeof x === 'number')) {
      return el('span', { class: 'fm-list' }, ...v.map((x, j) => numField(`${f}.${j}`, x, y => set(`${f}.${j}`, a => a.map((z, i) => i === j ? y : z)), { 'aria-label': `item ${j + 1}` })),
        mini('+', 'One more (as the last)', () => set('', a => a.concat(a[a.length - 1]), true)),
        v.length > 1 ? mini('−', 'One fewer (the last)', () => set('', a => a.slice(0, -1), true)) : null);
    }
    return text(f, JSON.stringify(v), s => { let x; try { x = JSON.parse(s); } catch (e) { return false; } set(f, () => x); }, { class: 'fm-json', title: 'JSON: a number, a list of numbers, or { "name": … }' });
  }
  function constantsView(U) {
    const C = M.constants, T = M.panel ? tags() : [], names = Object.keys(C), d = M.panel && isObj(M.panel.design) ? M.panel.design : {};
    const parts = M.panel ? ['constants', 'panel'] : ['constants'];
    const where = new Map(); for (const t of T) for (const n of Object.keys(Array.isArray(t.constants) ? Object.fromEntries(t.constants.map(x => [x, 1])) : t.constants || {})) if (!where.has(n)) where.set(n, t);
    const row = (n, i) => {
      const t = where.get(n), f = `c${i}`, about = t && isObj(t.constants) ? t.constants[n] : '', uses_ = U.C.get(n) || 0;
      return el('div', { class: 'fm-row fm-const', 'data-const': n },
        nameField(`${f}.name`, n, v => edit('', ['constants', 'files', ...(M.panel ? ['panel'] : [])], () => {
          M.constants = rekey(C, n, v);
          if (t) t.constants = rekey(tagConsts(t), n, v);
          if (Object.hasOwn(d, n)) M.panel.design = rekey(d, n, v);
          for (const k of knobs()) if (k.with === n) k.with = v;
          return renameIn('C', n, v);
        }, true), v => Object.hasOwn(C, v)),
        valueField(`${f}.v`, C[n], (key, make, again) => edit(key, ['constants'], () => { C[n] = make(C[n]); }, again)),
        t ? text(`${f}.about`, about, v => edit(`${f}.about`, ['panel'], () => { tagConsts(t)[n] = v; }), { placeholder: 'What it is', 'aria-label': `What ${n} is` })
          : el('span', { class: 'fm-muted fm-noabout', text: M.panel ? 'in a group, it can say what it is' : '' }),
        M.panel ? select(`${f}.tag`, t ? t.name : '', tagOptions(), v => edit('', ['panel'], () => {
          const a = t && isObj(t.constants) ? t.constants[n] ?? '' : '';
          if (t) delete tagConsts(t)[n];
          const to = T.find(x => x.name === v); if (to) tagConsts(to)[n] = a;
        }, true)) : el('span'),
        el('span', { class: 'fm-acts' },
          Object.hasOwn(d, n) ? el('span', { class: 'fm-badge ui-chip', text: 'the design\'s', title: `${RT_DESIGN[d[n]] || d[n]}: one value, kept in the design and in the program alike` }) : null,
          el('span', { class: 'fm-uses' + (uses_ ? '' : ' none'), text: usesText(uses_), title: uses_ ? `The functions read C.${n} in ${uses_} place${uses_ === 1 ? '' : 's'}` : `No function reads C.${n}` }),
          mini('×', `Delete ${n}`, () => {
            if (uses_ && !confirm(`Delete the constant ${n}?\n\nThe functions read C.${n} in ${uses_} place${uses_ === 1 ? '' : 's'}: they won't compile until changed.`)) return;
            edit('', parts, () => { delete C[n]; if (t) delete tagConsts(t)[n]; if (Object.hasOwn(d, n)) { delete d[n]; if (!Object.keys(d).length) delete M.panel.design; } }, true);
          })));
    };
    const add = t => edit('', parts, () => {
      let n = 'newConstant', j = 2; while (Object.hasOwn(C, n)) n = `newConstant${j++}`;
      // (after the group's last constant, so the file reads in groups too)
      const mine = names.filter(x => where.get(x) === t), at = mine.length ? names.indexOf(mine[mine.length - 1]) + 1 : names.length;
      const e = Object.entries(C); e.splice(at, 0, [n, 0]); M.constants = Object.fromEntries(e);
      if (t) tagConsts(t)[n] = '';
      focusNext = `c${at}.name`;
    }, true);
    const out = [];
    const groups = [...T.filter(t => t && t.name).map(t => ({ t, list: names.filter(n => where.get(n) === t) })), { t: null, list: names.filter(n => !where.has(n)) }];
    for (const { t, list } of groups) {
      const shown = list.filter(n => matches(n, t?.name, t && isObj(t.constants) ? t.constants[n] : ''));
      if (find && !shown.length || !list.length) continue;   // (a group of knobs alone: the group picker of a constant puts one in it)
      const missing = t ? Object.keys(Array.isArray(t.constants) ? Object.fromEntries(t.constants.map(x => [x, 1])) : t.constants || {}).filter(n => !Object.hasOwn(C, n)) : [];
      out.push(sec('c.' + (t ? t.name : ''), t ? t.name : T.length ? 'In no group' : 'Constants', [`${list.length}`, TABS[t?.tab ?? 'tuning'] && t ? TABS[t.tab ?? 'tuning'] : '', t?.about].filter(Boolean).join(' · '),
        [...(shown.length ? shown.map(n => row(n, names.indexOf(n))) : [el('p', { class: 'fm-muted fm-empty', text: 'No constants.' })]),
          missing.length ? el('p', { class: 'fm-muted fm-empty', text: `The group lists ${missing.join(', ')}, which ${missing.length === 1 ? 'isn\'t a constant' : 'aren\'t constants'}.` }) : null],
        null, [el('span', { class: 'lab-spacer' }), subBtn('+ Constant', () => add(t))]));
    }
    if (!names.length) out.push(el('p', { class: 'fm-muted', text: 'No constants yet.' }), el('button', { type: 'button', class: 'btn xs', onclick: () => add(null) }, '+ Constant'));
    if (!M.panel) out.unshift(el('p', { class: 'fm-note ui-notice bad', text: `The panel doesn't read (${bad.panel}), so the constants are shown without their groups.` }));
    return out;
  }

  /* ── the whole of it ── */
  // A section that folds (by its summary), remembered; a find opens them all
  const closed = new Set((() => { try { return JSON.parse(localStorage.getItem('fcide.formClosed') || '[]'); } catch { return []; } })());
  function sec(id, title, hint, body, foot, tools) {
    const d = el('details', { class: 'fm-sec', 'data-sec': id }, el('summary', {}, el('strong', { text: title }), hint ? el('span', { class: 'fm-muted', text: hint, title: hint }) : null, ...(tools || [])), ...body, foot || null);
    d.open = !!find || !closed.has(id);
    d.addEventListener('toggle', () => { if (find) return; if (d.open) closed.delete(id); else closed.add(id); try { localStorage.setItem('fcide.formClosed', JSON.stringify([...closed])); } catch {} });
    return d;
  }
  // (a button in a summary: it does its own thing, the section stays as it is)
  const subBtn = (txt, fn) => el('button', { type: 'button', class: 'btn xs', onclick: e => { e.preventDefault(); fn(); } }, txt);
  let focusNext = null;
  function render() {
    if (!part) return;
    // (the field being typed in, and where the form was, kept across drawing it again)
    const a = document.activeElement, mine = host.contains(a) ? a.dataset.f || null : null, f = focusNext || mine;
    let sel = null; if (f && f === mine) try { sel = a.selectionStart != null ? [a.selectionStart, a.selectionEnd] : null; } catch {}
    const top = host.querySelector('.fm-body')?.scrollTop || 0; focusNext = null;
    host.textContent = '';
    const findIn = el('input', { type: 'search', class: 'fm-find', 'data-f': 'find', value: find, placeholder: part === 'panel' ? 'Find a knob, group or value (⌘I)' : 'Find a constant (⌘I)', 'aria-label': 'Find' });
    findIn.addEventListener('input', () => { find = findIn.value.trim().toLowerCase(); render(); });
    const C = M.constants, summary = part === 'panel' ? (M.panel ? `${knobs().length} knobs · ${tags().length} groups · ${(M.panel.show || []).length} values shown` : '') : C ? `${Object.keys(C).length} constants` : '';
    host.append(el('div', { class: 'fm-bar' }, findIn, el('span', { class: 'fm-muted', text: summary }), el('span', { class: 'lab-spacer' }),
      el('button', { type: 'button', class: 'btn xs', 'data-undo': '', title: 'Undo (⌘Z)', onclick: undo }, 'Undo'),
      el('button', { type: 'button', class: 'btn xs', 'data-redo': '', title: 'Redo (⇧⌘Z)', onclick: redoIt }, 'Redo')),
      el('div', { class: 'fm-problems', 'data-problems': '' }));
    const body = el('div', { class: 'fm-body' });
    if (bad[part]) body.append(el('div', { class: 'fm-note ui-notice bad' }, el('p', { text: `The ${part} isn't JSON the form can read: ${bad[part]}.` }),
      el('button', { type: 'button', class: 'btn xs', onclick: api.toCode }, 'Mend it in Code')));
    else {
      const U = uses();
      if (part === 'panel') body.append(groupsSec(), knobsSec(U), showSec(), piSec() || quietSec() || '', stateSec(), attitudeSec(), designSec());
      else body.append(...constantsView(U));
    }
    host.append(body); body.scrollTop = top;
    undoShow(); paint();
    if (f) { const e = host.querySelector(`[data-f="${CSS.escape(f)}"]`); if (e) { e.focus({ preventScroll: f === mine }); if (sel) try { e.setSelectionRange(...sel); } catch {} else if (f !== mine && e.select) e.select(); } }
  }
  // The problems the compiler has with the panel and the constants: above the form, and on the row they name
  function paint() {
    const box = host.querySelector('[data-problems]'); if (!box) return;
    const list = (api.problems() || []).filter(p => p.file === '#panel' || p.file === '#constants');
    box.textContent = ''; box.hidden = !list.length;
    for (const p of list) box.append(el('p', { text: `${p.file.slice(1)}: ${p.reason.replace(/^panel: /, '')}` }));
    for (const r of host.querySelectorAll('.fm-row.bad')) { r.classList.remove('bad'); r.title = ''; }
    for (const p of list) {
      const k = /knob (\w+)/.exec(p.reason), t = /tag ([^:]+):/.exec(p.reason);
      const r = k ? host.querySelector(`[data-knob="${CSS.escape(k[1])}"]`) : t ? host.querySelector(`[data-tag="${CSS.escape(t[1])}"]`) : null;
      if (r) { r.classList.add('bad'); r.title = p.reason; }
    }
  }
  host.addEventListener('keydown', e => {
    if (!(e.metaKey || e.ctrlKey) || e.altKey || e.key.toLowerCase() !== 'z') return;
    e.preventDefault(); if (e.shiftKey) redoIt(); else undo();
  });
  return {
    show(p) { if (p !== part) { part = p; find = ''; opened.clear(); } parse(); render(); },
    refresh() { if (part) { parse(); render(); } },
    problems: paint,
    find() { host.querySelector('.fm-find')?.focus(); },
    knob(name) {   // its row, open, in sight
      const i = knobs().findIndex(k => k.name === name); if (i < 0) return;
      find = ''; closed.delete('p.knobs'); opened.clear(); opened.add(i); render(); const r = host.querySelector(`[data-knob="${CSS.escape(name)}"]`); if (!r) return;
      r.scrollIntoView({ block: 'center' }); r.classList.add('at'); r.querySelector('input')?.focus({ preventScroll: true });
    },
    hide() { part = null; host.textContent = ''; },
  };
}
if (typeof module !== 'undefined') module.exports = { fcFormMake };
