'use strict';
// Settings, a button on the 3D view: what the view shows and the simulation's speed (View), the buttons over it
// (Buttons: view-buttons.js has them; edited here, and on the view itself by dragging) and the keys (Keys).

const vs = { hist: [], at: -1, last: '', lastT: 0, pos: null, key: null, sheet: false };
const vsPanel = el('div', { class: 'set-panel ui-pop', id: 'viewSettings', role: 'dialog', 'aria-label': 'Settings', hidden: '' },
  el('div', { class: 'set-head', title: 'Drag to move' }, el('b', { text: 'Settings' }), UI.button({ class: 'icon-btn', id: 'setClose', 'aria-label': 'Close Settings', text: '×' })),
  el('div', { class: 'set-tabs', id: 'setTabs' }),
  el('div', { class: 'set-body' }, ...['View', 'Buttons', 'Keys'].map(n => el('div', { class: 'set-pane', id: 'setPane' + n }))));
document.querySelector('.app').append(vsPanel);
const vsTabs = UI.tabs({ root: $('#setTabs'), label: 'Settings', initial: 'view',
  items: ['View', 'Buttons', 'Keys'].map(n => ({ key: n.toLowerCase(), id: 'setTab' + n, panel: 'setPane' + n, label: n })), onChange: () => { vsKeyStop(); vsDraw(); vsPlace(); } });
const vsGroup = (name, ...kids) => el('div', { class: 'show-grp' }, name ? el('span', { class: 'lbl' }, name) : null, ...kids);
const vsSeg = (label, items, attrs = {}) => el('div', { class: 'seg seg-sm', role: 'group', 'aria-label': label, ...attrs }, ...items);

/* ───────── open and closed ───────── */
function vsOpen(on, tab) {
  if (tab) vsTabs.select(tab);
  if (!on && vb.edit) vbEditSet(false);
  vsKeyStop(); vsPanel.hidden = !on; $('#tSettings').setAttribute('aria-expanded', String(!!on));
  if (on) { vsDraw(); vsPlace(); }
}
$('#tSettings').addEventListener('click', () => vsOpen(vsPanel.hidden));
$('#setClose').addEventListener('click', () => vsOpen(false));
document.addEventListener('pointerdown', e => { if (!vsPanel.hidden && !vb.edit && !vsPanel.contains(e.target) && !e.target.closest('#tSettings')) vsOpen(false); });
// Under its button; while the buttons are edited beside the view, if there's room, so it covers none of them. In one
// column (a phone) a sheet at the bottom, under the view.
function vsPlace() {
  if (vsPanel.hidden) return;
  const view = $('.view'), narrow = phoneMode() || innerWidth <= 1100, sheet = narrow && (vb.edit || phoneMode()), st = vsPanel.style;
  vsPanel.classList.toggle('is-sheet', sheet);
  if (sheet) {
    if (vb.edit && !vs.sheet) view.scrollIntoView({ block: 'start' });
    vs.sheet = vb.edit; st.left = st.right = ''; st.maxHeight = ''; st.top = vb.edit ? clamp(view.getBoundingClientRect().bottom + 4, 120, innerHeight - 250) + 'px' : 'auto'; return;
  }
  vs.sheet = false; const w = vsPanel.offsetWidth, v = view.getBoundingClientRect(), b = $('#tSettings').getBoundingClientRect();
  let x = b.right - w, y = b.bottom + 6;
  if (vs.pos) ({ x, y } = vs.pos);
  else if (vb.edit) { if (innerWidth - v.right >= 300) x = innerWidth - w - 8; else if (v.left >= 300) x = 8; y = Math.max(8, v.top); }
  x = clamp(x, 8, Math.max(8, innerWidth - w - 8)); y = clamp(y, 8, innerHeight - 200);
  st.left = x + 'px'; st.right = 'auto'; st.top = y + 'px'; st.maxHeight = innerHeight - y - 8 + 'px';
}
addEventListener('resize', vsPlace);
$('.set-head').addEventListener('pointerdown', e => {
  if (e.button !== 0 || e.target.closest('button') || vsPanel.classList.contains('is-sheet')) return;
  const h = e.currentTarget, r = vsPanel.getBoundingClientRect(), dx = e.clientX - r.left, dy = e.clientY - r.top; h.setPointerCapture(e.pointerId); e.preventDefault();
  const move = ev => { vs.pos = { x: ev.clientX - dx, y: ev.clientY - dy }; vsPlace(); };
  h.addEventListener('pointermove', move); h.addEventListener('lostpointercapture', () => h.removeEventListener('pointermove', move), { once: true });
});
function vsDraw() { if (vsPanel.hidden) return; if (vsTabs.active === 'buttons') vsButtons(); else if (vsTabs.active === 'keys') vsKeys(); else { showApply(); vsDay.sync(); } }

/* ───────── View: daylight and weather (daylight.js): the switch, the hour, the weather ───────── */
function vsDay(sw) {
  const marks = dayMarks(), at = h => h / 24 * 100 + '%', css = c => `rgb(${c.map(v => Math.round(v * 255)).join(',')})`;
  const strip = Array.from({ length: 97 }, (_, i) => { const K = daySky(daySun(i / 4).el); return css(dayMix(dayMix(K.horizon, K.zenith, 0.45), K.glow, 0.35 * K.glowK)) + ` ${(i / 96 * 100).toFixed(1)}%`; });   // (the sky's colour at each hour)
  const range = UI.input({ type: 'range', id: 'dayHour', min: 0, max: 24 * 60 - DAY_STEP, step: DAY_STEP, 'aria-label': 'Time of day' });
  range.addEventListener('input', () => daySet({ hour: +range.value / 60 }));
  const now = el('output', { id: 'dayNow', for: 'dayHour' }), hint = el('p', { class: 'hint', id: 'dayFrom' }), plain = UI.input({ type: 'checkbox', id: 'dayPlainEdit' });
  plain.addEventListener('change', () => daySet({ plainEdit: plain.checked }));
  const pick = (attr, items, on) => el('div', { class: 'show-btns', role: 'group' }, ...items.map(([k, text, title]) => UI.button({ class: 'btn', [attr]: k, 'aria-pressed': 'false', title, text, onclick: () => on(k) })));
  const hours = pick('data-day-mark', marks.map(m => [m.key, m.label, dayClock(m.hour)]), k => daySet({ hour: marks.find(m => m.key === k).hour })); hours.setAttribute('aria-label', 'Times of day');
  const sorts = pick('data-day-weather', [['auto', 'From the map', 'What the map\'s humidity and wind make of it'], ...Object.entries(DAY_DEF.weathers).map(([k, W]) => [k, W.label, null])], k => daySet({ weather: k })); sorts.setAttribute('aria-label', 'Weather');
  const ctl = el('div', { class: 'day-ctl', id: 'dayCtl' },
    el('div', { class: 'show-grp' }, el('div', { class: 'day-now' }, el('span', { text: 'Time of day' }), now),
      el('div', { class: 'day-track' }, el('div', { class: 'day-sky', style: `background:linear-gradient(90deg,${strip.join(',')})` }), ...marks.map(m => el('span', { class: 'day-tick', 'data-day-tick': m.key, style: `left:${at(m.hour)}`, title: `${m.label}, ${dayClock(m.hour)}` })), range), hours),
    vsGroup('Weather', sorts, hint), el('label', { class: 'set-check', for: 'dayPlainEdit' }, plain, 'Plain view while editing a design'));
  // What the map's environment gives it, and where that is set
  const from = () => {
    if (vsPanel.hidden || ctl.hidden) return; const e = dayEnv(), W = DAY_DEF.weathers[dayWeather(day.weather, e)], n = (v, d = 0) => String(+(+v).toFixed(d)), text = `${day.weather === 'auto' ? W.label + ' now. ' : ''}From the map: wind ${n(e.wind, 1)} m/s, humidity ${n(e.humidity)} %, ${n(e.ambient)} °C, light ${n(e.light, 2)}. `;
    if (hint.dataset.of === text) return; hint.dataset.of = text;
    hint.replaceChildren(text + 'Change them in ', UI.button({ class: 'ui-link', id: 'dayEnv', text: 'Environment', title: 'The map\'s wind, air and light: they move the clouds and the rain, and decide on snow, haze and brightness', onclick: () => UI_PANELS.select(worldTabOn() ? 'world-environment' : 'environment') }));
  };
  const sync = () => {
    ctl.hidden = !view.day; const m = Math.round(day.hour * 60), mark = marks.find(k => Math.abs(k.hour * 60 - m) < DAY_STEP / 2); if (+range.value !== m) range.value = m;
    setText(now, `${dayClock(day.hour)} · ${mark?.label || dayName(day.hour)}`); range.setAttribute('aria-valuetext', now.textContent); plain.checked = day.plainEdit;
    for (const b of hours.children) b.setAttribute('aria-pressed', String(b.dataset.dayMark === mark?.key)); for (const t of ctl.querySelectorAll('.day-tick')) t.classList.toggle('is-on', t.dataset.dayTick === mark?.key);
    for (const b of sorts.children) b.setAttribute('aria-pressed', String(b.dataset.dayWeather === day.weather)); from();
  };
  document.addEventListener('daylight', sync); setInterval(from, 500); sync(); vsDay.sync = sync;
  return vsGroup('Sky', el('div', { class: 'show-btns' }, sw), ctl);
}

/* ───────── View: the speed, the camera, the layout, what is drawn ───────── */
(function vsView() {
  const p = $('#setPaneView'), why = el('span', { class: 'hint', id: 'roomWhy' }), rooms = vsSeg('3D view', [['full', 'Full window', 'The 3D view fills the window, the panels float over it'], ['window', 'Windowed', 'The 3D view has a window of its own between the panels']].map(([k, n, t]) => UI.button({ 'data-room': k, 'aria-pressed': 'false', title: t, text: n, onclick: () => sceneRoomSet(k) }))), tog = L => UI.button({ class: 'btn tog', 'data-key': L.key, 'data-robot': L.fly ? 'fly' : null, 'aria-pressed': 'false', title: L.tip, text: L.label, onclick: () => setLayers({ [L.key]: !view[L.key] }) });
  const room = () => {
    const now = sceneRoom.slow ? 'window' : view.room || 'full'; for (const b of rooms.children) b.setAttribute('aria-pressed', String(b.dataset.room === now));
    setText(why, sceneRoomWhy() || (sceneRoom.slow ? 'Windowed here: the full window drew too slowly.' : ''));
  };
  document.addEventListener('sceneroom', room);
  p.append(
    vsGroup('3D view', rooms, why),
    vsGroup('Simulation speed', vsSeg('Simulation speed', [[0.25, 'Quarter speed'], [0.5, 'Half speed'], [1, 'Real time']].map(([v, t]) => UI.button({ 'data-speed': v, 'aria-pressed': String(speed === v), title: t, text: v + 'x', onclick: () => setSpeed(v) })), { id: 'speedSeg' })),
    vsDay(tog(LAYERS.find(L => L.key === 'day'))),
    vsGroup('Camera', el('p', { class: 'hint', text: 'Drag to rotate. Ctrl/Command-drag to pan. Wheel to zoom. Touch: one finger rotates, two fingers pan or pinch to zoom.' }), UI.button({ class: 'btn', id: 'centerView', text: 'Center view', onclick: () => centerCamera() })),
    vsGroup('Layout', el('div', { class: 'show-layout' }, vsSeg('Layout', [['auto', 'Auto', 'Phone when the view is taller than wide, or 640 px wide or less'], ['phone', 'Phone', ''], ['full', 'Full', '']].map(([k, n, t]) => UI.button({ 'data-uimode': k, 'aria-pressed': 'false', title: t || null, text: n, onclick: () => setUiMode(k) }))), el('span', { class: 'hint', id: 'uiNow' }))),
    ...[...new Set(LAYERS.filter(L => L.key !== 'day').map(L => L.group))].map(g => vsGroup(g === 'Flight' ? el('span', { text: g, 'data-robot-text': 'Motion' }) : g, el('div', { class: 'show-btns' }, ...LAYERS.filter(L => L.group === g).map(tog)))),
    el('div', { class: 'show-grp set-end' }, el('span', { class: 'lbl' }, 'Presets ', el('span', { id: 'showChanged' })), el('div', { class: 'show-btns' }, ...Object.keys(SHOW_PRESETS).map(k => UI.button({ class: 'btn', 'data-preset': k, text: k, onclick: () => setLayers(SHOW_PRESETS[k]()) })))));
  room(); robotWords(p); applyUiMode();
})();

/* ───────── a change of the buttons, undone and done again ───────── */
const vsSnap = () => JSON.stringify({ own: vb.own, keys: vb.keys, sticks: vb.sticks });
function vsPush(key = '') {   // (typing in a field, nudging: one step)
  const now = performance.now(), s = vsSnap(); if (vs.hist[vs.at] === s) return;
  if (key && key === vs.last && now - vs.lastT < 1500 && vs.at > 0) vs.hist[vs.at] = s;
  else { vs.hist.length = vs.at + 1; vs.hist.push(s); if (vs.hist.length > 80) vs.hist.shift(); vs.at = vs.hist.length - 1; }
  vs.last = key; vs.lastT = now;
}
function vsStep(d) {
  const s = vs.hist[vs.at + d]; if (!s) return; vs.at += d; vs.last = '';
  const o = JSON.parse(s); Object.assign(vb, { own: o.own, keys: o.keys, sticks: o.sticks });
  if (!vbById(vb.sel)) vb.sel = null; vbKeysChanged(); vsDraw();
}
// fn changes the list of this screen's buttons. key: its field, for one step of undo; quiet: the panel stays as it is
function vbChange(fn, { key = '', quiet = false } = {}) {
  if (!vs.hist.length) vsPush();
  const s = vbScreen(), W = vbLayer().clientWidth, up = vb.lift, own = vb.own[s] ||= { w: 0, items: vbItems().map(x => ({ ...x })) };
  // (kept as it is seen: what was raised for want of room stays where it was put)
  if (up.t || up.b) for (const x of own.items) if (x.at === 'bc') x.y += up.b; else if (x.at === 'tc') x.y += up.t;
  if (W) own.w = W;
  own.items = vbList(fn(own.items) || own.items); vbSave(); vsPush(key); vbRender(); vsGrips();
  if (quiet) vsBarSync(); else vsDraw();
}
const vbEditOne = (id, o, opts) => vbChange(list => list.map(x => { if (x.id !== id) return x; const n = { ...x, ...o }; for (const k in n) if (n[k] === undefined) delete n[k]; return n; }), opts);
function vbUse(items, w = 0) {   // a whole set: a preset's (null: LiftLab's own, as it comes)
  if (!vs.hist.length) vsPush();
  vb.own[vbScreen()] = items && { w, items }; vb.sel = null; vbSave(); vsPush(); vbRender(); vsGrips(); vsDraw();
}
// A new button: in the middle of the view, clear of the others there
function vbAdd(act) {
  const F = vbFn(act); if (!F) return; if (!vb.edit) vbEditSet(true);
  const w = F.stick ? VB_DEF.size.stick : F.bare ? 36 : F.still ? 64 : VB_DEF.size.w, h = F.stick ? VB_DEF.size.stick : F.still ? 20 : VB_DEF.size.h; let y = 0;
  while (vbItems().some(x => x.at === 'mc' && Math.abs(x.y - y) < 10 && Math.abs(x.x) < 40)) y += 40;
  let id = ''; const ids = new Set(vbItems().map(x => x.id)); for (let i = 1; !id; i++) if (!ids.has('vb' + i) && !document.getElementById('vb' + i)) id = 'vb' + i;
  vb.sel = id; vbChange(list => [...list, { id, act, at: 'mc', x: 0, y, w, h, ...(act === 'cmd' ? { cmd: 'status', name: 'Status' } : {}) }]);
}
function vbRemove(id) { vbChange(list => list.filter(x => x.id !== id)); if (vb.sel === id) vbSelect(null); }
function vbSelect(id) { vb.sel = id; for (const [k, n] of vb.nodes) n.classList.toggle('is-sel', vb.edit && k === id); vsGrips(); vsDraw(); }
function vbEditSet(on) {
  on = !!on; if (on === vb.edit || (on && worldTabOn())) return;
  if (on) { if (editMode) setEditMode(false); keysLetGo(); if (vsPanel.hidden) vsOpen(true); vsTabs.select('buttons', false); if (!vs.hist.length) vsPush(); }
  vb.edit = on; vb.sel = null; vb.ask = null; $('.view').classList.toggle('vb-editing', on);
  vbRender(true); vsGrips(); vsDraw(); vsPlace();
}
document.addEventListener('docklayout', () => { if (vb.edit && worldTabOn()) vbEditSet(false); });
document.addEventListener('viewbuttons', () => { if (vb.edit) for (const [k, n] of vb.nodes) n.classList.toggle('is-sel', k === vb.sel); });
document.addEventListener('viewplaced', () => vsGrips());
document.addEventListener('viewprogram', () => { if (vsTabs.active !== 'view') vsDraw(); });

/* ───────── on the view: dragged, sized ───────── */
const vsIn = r => { const b = vbLayer().getBoundingClientRect(); return { x: r.left - b.left, y: r.top - b.top, w: r.width, h: r.height }; };
function vsGrips() {   // the corners of the chosen one
  const layer = vbLayer(), x = vb.edit && !vb.drag && vbById(vb.sel), r = x && x.at !== 'bar' && vb.rects?.get(x.id), have = [...layer.querySelectorAll('.vb-grip')];
  if (!r) { have.forEach(n => n.remove()); return; }
  for (const [i, [gx, gy]] of [[0, 0], [1, 0], [0, 1], [1, 1]].entries()) {
    const n = have[i] || el('span', { class: 'vb-grip', 'data-x': gx, 'data-y': gy, 'aria-hidden': 'true' }); if (!have[i]) layer.append(n);
    n.style.left = r.x + gx * r.w + 'px'; n.style.top = r.y + gy * r.h + 'px'; n.style.cursor = gx === gy ? 'nwse-resize' : 'nesw-resize';
  }
}
// To the edges and middles of the others, to a gap beside them, and to the view's own middle, within a few pixels.
// edges: which of the rectangle's x (0, 0.5, 1) may be moved to a line
function vsSnap1(at, size, edges, lines) {
  let best = null; for (const f of edges) for (const l of lines) { const d = l.at - (at + f * size); if (Math.abs(d) <= 5 && (!best || Math.abs(d) < Math.abs(best.d)) && (l.for === undefined || l.for === f)) best = { d, at: l.at, show: l.show ?? l.at }; }
  return best;
}
function vsLines(id, W, H) {
  const x = [{ at: W / 2, for: 0.5 }, { at: 10, for: 0 }, { at: W - 10, for: 1 }], y = [{ at: H / 2, for: 0.5 }, { at: 12, for: 0 }, { at: H - 12, for: 1 }];
  for (const [k, r] of vb.rects || []) if (k !== id) {
    x.push({ at: r.x }, { at: r.x + r.w / 2, for: 0.5 }, { at: r.x + r.w }, { at: r.x + r.w + VB_GAP, for: 0, show: r.x + r.w }, { at: r.x - VB_GAP, for: 1, show: r.x });
    y.push({ at: r.y }, { at: r.y + r.h / 2, for: 0.5 }, { at: r.y + r.h }, { at: r.y + r.h + VB_GAP, for: 0, show: r.y + r.h }, { at: r.y - VB_GAP, for: 1, show: r.y });
  }
  return { x, y };
}
function vsShowLines(sx, sy) {
  const layer = vbLayer(); layer.querySelectorAll('.vb-line').forEach(n => n.remove());
  if (sx) layer.append(el('span', { class: 'vb-line', style: `left:${sx.show}px;top:0;bottom:0;width:1px` })); if (sy) layer.append(el('span', { class: 'vb-line', style: `top:${sy.show}px;left:0;right:0;height:1px` }));
}
function vsDrag(e, n, grip) {
  const x = vbById(grip ? vb.sel : n.id), layer = vbLayer(), row = $('.tog-row'); if (!x || e.button !== 0) return;
  e.preventDefault(); e.stopPropagation(); if (document.activeElement && document.activeElement !== document.body && vsPanel.contains(document.activeElement)) document.activeElement.blur();
  const node = vb.nodes.get(x.id), r0 = vsIn(node.getBoundingClientRect()), W = layer.clientWidth, H = layer.clientHeight, gx = grip ? +grip.dataset.x : 0, gy = grip ? +grip.dataset.y : 0;
  let g = null, over = false, r = { ...r0 };
  const begin = () => {
    vb.drag = { id: x.id }; vsGrips(); node.classList.add('is-drag'); if (x.at !== 'bar') { g = node; return; }
    g = node.cloneNode(true); g.removeAttribute('id'); g.classList.add('is-drag'); layer.append(g); node.style.visibility = 'hidden'; r.w = Math.round(Math.max(r.w, 30)); r.h = Math.round(Math.max(r.h, 26));
  };
  const move = ev => {
    if (ev.pointerId !== e.pointerId) return; const dx = ev.clientX - e.clientX, dy = ev.clientY - e.clientY;
    if (!g) { if (Math.hypot(dx, dy) < 4) return; begin(); }
    const L = ev.altKey ? { x: [], y: [] } : vsLines(x.id, W, H); let sx, sy;
    if (grip) {
      let w = Math.max(VB_LEAST.w, r0.w + (gx ? dx : -dx)), h = Math.max(VB_LEAST.h, r0.h + (gy ? dy : -dy)); if (x.shape === 'circle') w = h = Math.max(w, h);
      const px = gx ? r0.x + w : r0.x + r0.w - w, py = gy ? r0.y + h : r0.y + r0.h - h;   // the corner that moves
      if (x.shape !== 'circle') { sx = vsSnap1(px, 0, [gx], L.x); sy = vsSnap1(py, 0, [gy], L.y); if (sx) w += gx ? sx.d : -sx.d; if (sy) h += gy ? sy.d : -sy.d; }
      r = { x: gx ? r0.x : r0.x + r0.w - w, y: gy ? r0.y : r0.y + r0.h - h, w, h };
    } else {
      r.x = r0.x + dx; r.y = r0.y + dy; const b = row.getBoundingClientRect(); over = ev.clientX > b.left - 6 && ev.clientX < b.right + 6 && ev.clientY > b.top - 6 && ev.clientY < b.bottom + 6; row.classList.toggle('is-over', over);
      if (!over) { sx = vsSnap1(r.x, r.w, [0, 0.5, 1], L.x); sy = vsSnap1(r.y, r.h, [0, 0.5, 1], L.y); if (sx) r.x += sx.d; if (sy) r.y += sy.d; }
      r.x = clamp(r.x, 0, Math.max(0, W - r.w)); r.y = clamp(r.y, 0, Math.max(0, H - r.h));
    }
    Object.assign(g.style, { left: r.x + 'px', top: r.y + 'px', width: r.w + 'px', height: r.h + 'px' }); g.classList.toggle('tall', r.h >= 38); vsShowLines(sx, sy); last = ev;
  };
  let last = e;
  const end = ev => {
    if (ev.pointerId !== e.pointerId) return; removeEventListener('pointermove', move, true); removeEventListener('pointerup', end, true); removeEventListener('pointercancel', end, true);
    if (!g) { if (!grip) vbSelect(vb.sel === x.id ? null : x.id); return; }
    vb.drag = null; vsShowLines(); row.classList.remove('is-over'); if (g !== node) g.remove(); node.style.visibility = ''; node.classList.remove('is-drag');
    if (ev.type === 'pointercancel') { vbPlace(); return; }
    vb.sel = x.id;
    if (over) {   // into the row, before the one the pointer is left of
      const row1 = vbItems().filter(o => o.at === 'bar' && o.id !== x.id && !vb.nodes.get(o.id).hidden), to = row1.find(o => { const b = vb.nodes.get(o.id).getBoundingClientRect(); return last.clientY < b.bottom && last.clientX < b.left + b.width / 2; });
      vbChange(list => { const me = { ...list.find(o => o.id === x.id), at: 'bar' }, rest = list.filter(o => o.id !== x.id), i = to ? rest.findIndex(o => o.id === to.id) : rest.length; rest.splice(i, 0, me); return rest; });
    } else vbEditOne(x.id, vbHang(r, W, H));
  };
  addEventListener('pointermove', move, true); addEventListener('pointerup', end, true); addEventListener('pointercancel', end, true);
}
$('.view').addEventListener('pointerdown', e => {
  if (!vb.edit) return; const grip = e.target.closest('.vb-grip'), n = e.target.closest('.vb');
  if (grip || n) vsDrag(e, n, grip); else if (vb.sel && e.target.closest('#viewport')) vbSelect(null);
}, true);
// Keys while editing: the arrows move the chosen one, Delete removes it, Escape lets go, then ends
addEventListener('keydown', e => {
  if (vs.key) { vsKeyTake(e); return; }
  if (vsPanel.hidden || labOpen() || document.querySelector('dialog[open]')) return;
  if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); if (vb.edit && vb.sel) vbSelect(null); else if (vb.edit) vbEditSet(false); else { vsOpen(false); $('#tSettings').focus(); } return; }
  if (!vb.edit || typingIn(e.target)) return;
  if ((e.ctrlKey || e.metaKey) && !e.altKey && /^[zy]$/i.test(e.key)) { e.preventDefault(); e.stopPropagation(); vsStep(e.shiftKey || e.key.toLowerCase() === 'y' ? 1 : -1); return; }
  const x = vbById(vb.sel), d = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] }[e.key]; if (!x || e.ctrlKey || e.metaKey || (e.target.closest?.('.set-panel') && d)) return;
  if (d && x.at !== 'bar') {
    e.preventDefault(); e.stopPropagation(); const k = e.shiftKey ? 10 : 1, r = { ...vb.rects.get(x.id) }, W = vbLayer().clientWidth, H = vbLayer().clientHeight;
    r.x = clamp(r.x + d[0] * k, 0, W - r.w); r.y = clamp(r.y + d[1] * k, 0, H - r.h); vbEditOne(x.id, vbHang(r, W, H), { key: 'nudge' + x.id, quiet: true });
  } else if (e.key === 'Delete' || e.key === 'Backspace') { e.preventDefault(); e.stopPropagation(); vbRemove(x.id); }
}, true);

/* ───────── Buttons: the presets, the list, one button's settings ───────── */
function vbOptions(sel, act) {
  const groups = vbActions(), opt = a => el('option', { value: a, text: vbWord(a) });
  if (act && !groups.some(([, acts]) => acts.includes(act))) groups.unshift(['Not in this program', [act]]);
  sel.append(...groups.map(([g, acts]) => el('optgroup', { label: g }, ...acts.map(opt)))); return sel;
}
// Where the program has it: its control on the panel, and the functions that read it. Each opens the FC lab there.
function vsPlaces(F) {
  const files = liftlabLab.project()?.files; if (!F.knobs?.length || !files) return null;
  const go = (text, title, at) => UI.button({ class: 'ui-link mono', 'data-lab': at.knob || at.file, title, text, onclick: () => openFcLab(at) });
  const row = (name, list) => list.length ? el('div', {}, name, ...list.flatMap((n, i) => i ? [', ', n] : [' ', n])) : null, read = new Map();
  for (const k of F.knobs) for (const p of vbPlaces(files, k.name)) if (!read.has(p.file)) read.set(p.file, p);
  return el('div', { class: 'set-places' }, el('span', { class: 'ui-field__label', text: 'In the FC lab' }), el('div', {},
    row('Control', F.knobs.map(k => go(k.name, `${k.label}: its control on the program's panel`, { knob: k.name }))),
    row('Read by', [...read.values()].map(p => go(p.file, `${p.file}, line ${p.line}`, p))) || el('div', { text: 'No function reads it: it does nothing' })));
}
const vsSame = (a, b) => JSON.stringify(a) === JSON.stringify(b);
const vsTitle = x => { const F = vbFn(x.act), w = F.still && !x.name && vbAround(x) ? `Label: ${vbAround(x).replace('\n', ', ')}` : F.word || F.name; return x.name && x.name !== w ? `${x.name} · ${w}` : w; };
function vsButtons() {
  const p = $('#setPaneButtons'), x = vb.edit && vbById(vb.sel), scroll = p.parentElement.scrollTop, was = p.dataset.of; p.textContent = ''; p.dataset.of = x ? x.id : '';
  if (worldTabOn()) { p.append(el('p', { class: 'hint', text: 'These are the Simulator\'s buttons. Go to the Simulator to arrange them.' })); return; }
  if (x) vsOne(p, x); else vsAll(p);
  if (was === p.dataset.of) p.parentElement.scrollTop = scroll; else p.parentElement.scrollTop = 0;
}
function vsBar() {   // undo, redo, done: the same in both
  return el('div', { class: 'set-bar' },
    UI.button({ class: 'btn primary', id: 'vbEdit', text: vb.edit ? 'Done' : 'Edit on the view', title: vb.edit ? 'The buttons work again (Esc)' : 'Drag the buttons on the view, size them by their corners', onclick: () => vbEditSet(!vb.edit) }),
    UI.button({ class: 'btn', id: 'vbUndo', text: 'Undo', onclick: () => vsStep(-1) }), UI.button({ class: 'btn', id: 'vbRedo', text: 'Redo', onclick: () => vsStep(1) }));
}
function vsBarSync() { const u = $('#vbUndo'), r = $('#vbRedo'); if (u) { u.disabled = vs.at < 1; r.disabled = vs.at >= vs.hist.length - 1; } }
function vsAll(p) {
  const items = vbItems(), s = vbScreen(), mine = !!vb.own[s];
  const add = vbOptions(UI.choice({ label: 'Add a button', id: 'vbAdd', options: [['', '+ Add a button…']], value: '', onChange: v => { if (v) vbAdd(v); } }));
  p.append(vsBar(), add, el('p', { class: 'hint', text: vb.edit ? 'Drag a button to move it, also into or out of the row at the top. Click one for its size, shape, colour, title and what it does.' : `The buttons of the ${s === 'phone' ? 'Phone' : 'Full'} layout. ${s === 'phone' ? 'Full' : 'Phone'} has its own.` }));
  const set = (name, about, list, use, del) => el('span', { class: 'set-preset' }, UI.button({ class: 'btn tog', 'aria-pressed': String(vsSame(list, items)), title: about || null, text: name, onclick: use }), del ? UI.button({ class: 'icon-btn', 'aria-label': `Delete the preset ${name}`, title: 'Delete this preset', text: '×', onclick: del }) : null);
  p.append(vsGroup('Presets', el('div', { class: 'show-btns' },
    ...Object.entries(VB_DEF.presets).map(([k, P]) => { const list = vbPreset(k); return set(P.label, P.about, list, () => vbUse(k === VB_DEF.start ? null : list)); }),
    ...vb.saved.map(P => set(P.name, 'Yours', P.items, () => vbUse(P.items.map(o => ({ ...o })), P.w), () => { vb.saved = vb.saved.filter(o => o !== P); vbSave(); vsDraw(); }))),
    mine ? vsSaveAs() : null));
  p.append(vsGroup(`${items.length} buttons`, el('div', { class: 'set-list' }, ...items.map(x => el('div', { class: 'set-row' },
    UI.button({ class: 'set-pick', 'data-vb': x.id, onclick: () => { if (!vb.edit) vbEditSet(true); vbSelect(x.id); } }, el('span', { class: 'set-dot', style: x.color ? `background:${x.color[0] === '#' ? x.color : `var(--${x.color})`}` : null }), el('span', { text: vsTitle(x) }), el('small', { text: x.at === 'bar' ? 'in the row' : vbGone(x) || '' })),
    UI.button({ class: 'icon-btn', 'aria-label': `Remove ${vsTitle(x)}`, title: 'Remove', text: '×', onclick: () => vbRemove(x.id) }))))));
  vsBarSync();
}
function vsSaveAs() {
  const name = UI.input({ type: 'text', id: 'vbSaveName', maxlength: 40, placeholder: 'Name', 'aria-label': 'A name for these buttons, as a preset' });
  const save = () => { const n = name.value.trim(); if (!n) { name.focus(); return; } const o = vb.own[vbScreen()], P = { name: n, w: o.w, items: o.items.map(x => ({ ...x })) }, i = vb.saved.findIndex(q => q.name === n); if (i < 0) vb.saved.push(P); else vb.saved[i] = P; vbSave(); vsDraw(); };
  name.addEventListener('keydown', e => { if (e.key === 'Enter') { e.preventDefault(); save(); } });
  return el('div', { class: 'set-line' }, name, UI.button({ class: 'btn', id: 'vbSave', text: 'Save as a preset', onclick: save }));
}
function vsOne(p, x) {
  const F = vbFn(x.act), set = (o, opts) => vbEditOne(x.id, o, opts), text = (id, label, value, hold, then, more = {}) => { const i = UI.input({ type: 'text', id, value: value ?? '', placeholder: hold || '', maxlength: 40, ...more }); i.addEventListener('input', () => set(then(i.value), { key: id + x.id, quiet: true })); return UI.field({ label, layout: 'row' }, i); };
  const check = (id, label, on, then) => { const i = UI.input({ type: 'checkbox', id }); i.checked = on; i.addEventListener('change', () => then(i.checked)); return el('label', { class: 'set-check', for: id }, i, label); };
  p.append(vsBar(), el('div', { class: 'set-one' }, UI.button({ class: 'ui-link', id: 'vbBack', text: '‹ All buttons', onclick: () => vbSelect(null) })));
  p.append(UI.field({ label: 'Does', layout: 'row' }, (() => { const c = vbOptions(UI.select({ id: 'vbAct' }), x.act); c.value = x.act; c.addEventListener('change', () => { const act = c.value; set({ act, to: undefined, cmd: act === 'cmd' ? 'status' : undefined, on: undefined, confirm: undefined }); }); return c; })()));
  const places = vsPlaces(F); if (places) p.append(places);
  const why = vbGone(x); if (why) p.append(el('p', { class: 'hint warn', text: `Not on the view now: ${why}.` }));
  if (x.act === 'cmd') p.append(text('vbCmd', 'Text it sends', x.cmd, 'status', v => ({ cmd: v }), { maxlength: 400, class: 'mono', spellcheck: 'false' }));
  const slider = !F.stick && F.knobs?.[0]?.kind === 'slider' && F.knobs[0];
  if (slider) p.append(vsNum('vbTo', `Sets it to (${rtFmt(slider.min)} to ${rtFmt(slider.max)})`, vbTo(x, slider), v => set({ to: clamp(v, slider.min, slider.max) }, { key: 'to' + x.id, quiet: true }), { step: 'any' }));
  p.append(text('vbName', 'Title', x.name, F.still ? 'What the sticks around it do' : F.icon && F.bare ? 'The icon alone' : F.name, v => ({ name: v === '' ? undefined : v })));
  if (F.named || (F.knobs && F.on && !F.stick && !F.choice)) p.append(text('vbOn', 'Title while on', x.on, F.named || F.name, v => ({ on: v === '' ? undefined : v })));
  if (!F.still && x.act !== 'cmd') p.append(UI.field({ label: 'Key', layout: 'row', class: 'set-keyrow' }, el('span', {}, vsKeyBtn(x.act))));
  p.append(UI.field({ label: 'Shape', layout: 'row' }, vsSeg('Shape', Object.entries(VB_SHAPES).map(([k, n]) => UI.button({ 'data-shape-is': k, 'aria-pressed': String((x.shape || 'pill') === k), text: n, onclick: () => { const w = Math.max(x.w, x.h); set({ shape: k === 'square' ? undefined : k, ...(k === 'circle' && x.at !== 'bar' ? { w, h: w } : {}) }); } })))));
  const free = UI.input({ type: 'color', id: 'vbColor', value: x.color?.[0] === '#' ? x.color : '#7755cc', 'aria-label': 'Any colour', title: 'Any colour' }); free.addEventListener('input', () => set({ color: free.value }, { key: 'color' + x.id, quiet: true })); free.addEventListener('change', () => vsDraw());
  p.append(UI.field({ label: 'Colour', layout: 'row' }, el('span', { class: 'set-colors', role: 'group', 'aria-label': 'Colour' },
    ...[{ name: 'None', value: '' }, ...VB_DEF.colors].map(c => UI.button({ class: 'set-color', 'data-color-is': c.value || 'none', 'aria-pressed': String((x.color || '') === c.value), 'aria-label': c.name, title: c.name, style: c.value ? `background:var(--${c.value})` : null, onclick: () => set({ color: c.value || undefined }) })), el('span', { class: 'set-free' + (x.color?.[0] === '#' ? ' is-on' : '') }, free))));
  if (x.at !== 'bar') p.append(UI.field({ label: 'Size', layout: 'row' }, el('span', { class: 'set-line' }, ...[['w', 'Width'], ['h', 'Height']].map(([k, n]) => { const i = UI.input({ type: 'number', class: 'num', id: 'vb' + n, min: VB_LEAST[k], max: 600, step: 1, value: x[k], 'aria-label': n + ' in pixels' }); i.addEventListener('change', () => { const v = +i.value; if (i.value !== '' && Number.isFinite(v)) set(x.shape === 'circle' ? { w: v, h: v } : { [k]: v }); else i.value = x[k]; }); return i; }), el('span', { class: 'unit', text: 'px' }))));
  p.append(el('div', { class: 'set-checks' }, check('vbRow', 'In the row at the top', x.at === 'bar', on => set(on ? { at: 'bar' } : { at: 'mc', x: 0, y: 0 })), F.icon ? check('vbIcon', 'Show its icon', x.icon !== false, on => set({ icon: on ? undefined : false })) : null,
    F.still || F.choice || x.act === 'cmd' ? null : check('vbHint', 'Show its key', x.hint ?? (!!F.stick && x.at !== 'bar'), on => set({ hint: on === (!!F.stick && x.at !== 'bar') ? undefined : on }))));
  if (!F.still && !F.down) p.append(UI.field({ label: 'Press twice', layout: 'row' }, UI.choice({ label: 'Press twice', id: 'vbTwice', options: [['never', 'Never'], ['drone', 'For the real drone'], ['always', 'Always']], value: vbCond(x), onChange: v => set({ confirm: v }) })));
  p.append(el('div', { class: 'set-line set-end' }, UI.button({ class: 'btn', id: 'vbCopy', text: 'Duplicate', onclick: () => { let id = ''; for (let i = 1; !id; i++) if (!document.getElementById('vb' + i)) id = 'vb' + i; vb.sel = id; vbChange(list => [...list, { ...x, id, ...(x.at === 'bar' ? {} : { x: x.x + (x.at[1] === 'r' ? -12 : 12), y: x.y + (x.at[0] === 'b' ? -12 : 12) }) }]); } }), UI.button({ class: 'btn danger', id: 'vbDel', text: 'Remove', onclick: () => vbRemove(x.id) })));
  vsBarSync();
}
function vsNum(id, label, value, then, more = {}) {
  const i = UI.input({ type: 'number', class: 'num', id, value, ...more }); i.addEventListener('input', () => { const v = parseFloat(i.value); if (Number.isFinite(v)) then(v); }); return UI.field({ label, layout: 'row' }, i);
}

/* ───────── Keys ───────── */
// A key, as a button: pressed, it waits for the next key (Escape: leave it, Delete: none)
function vsKeyBtn(act) {
  const b = UI.button({ class: 'set-key', 'data-key-for': act, 'aria-label': `Key for ${vbWord(act)}: ${keyOf(act) || 'none'}`, title: 'Click, then press the new key', text: keyOf(act) || 'none' });
  b.addEventListener('click', () => { const same = vs.key?.act === act; vsKeyStop(); if (same) return; vs.key = { act, b }; b.classList.add('is-on'); b.textContent = 'Press a key'; }); return b;
}
function vsKeyStop() { if (!vs.key) return; vs.key.b.classList.remove('is-on'); vs.key.b.textContent = keyOf(vs.key.act) || 'none'; vs.key = null; }
function vsKeyTake(e) {
  e.preventDefault(); e.stopPropagation(); if (e.repeat || /^(Shift|Control|Alt|Meta)/.test(e.key)) return;
  if (e.key === 'Escape') { vsKeyStop(); return; }
  const act = vs.key.act, none = e.key === 'Delete' || e.key === 'Backspace';
  if (!none && (e.ctrlKey || e.metaKey || e.altKey || VB_NO_KEY.test(e.code) || !/^\w{2,20}$/.test(e.code))) { vs.key.b.textContent = 'Not that one'; return; }
  if (!vs.hist.length) vsPush();
  vs.key = null; const lost = keySet(act, none ? null : e.code); vsPush(); vsDraw(); vs.said = lost ? `${lost} had that key: it has none now.` : ''; const n = $('#keySaid'); if (n) n.textContent = vs.said;
}
document.addEventListener('pointerdown', e => { if (vs.key && !e.target.closest('.set-key')) vsKeyStop(); });
// (Flying: what the program has of the configuration's "flight", then LiftLab's)
const vsKeyGroups = () => [[robotFlies() ? 'Flying' : 'Moving', [...Object.keys(VB_DEF.flight).filter(a => vbFn(a).also || !vbFn(a).gone?.()), 'latch', 'stop', ...Object.keys(PILOT_LEVELS).map(k => 'level:' + k), 'poke']], ['Simulation', ['pause', 'reset', 'record']], ['View', ['follow', 'chase', 'center', 'torque', 'sound', 'proj', 'nextview']], ['Building', ['edit']]];
function vsKeys() {
  const p = $('#setPaneKeys'), top = p.parentElement.scrollTop; p.textContent = '';
  const groups = vsKeyGroups(), listed = new Set(groups.flatMap(g => g[1])), yours = keyActs().filter(a => !listed.has(a) && !VB_DEF.flight[a] && keyCode(a) && vbFn(a));
  const row = a => [el('dt', {}, vsKeyBtn(a)), el('dd', { text: vbWord(a), title: robotSays(vbFn(a).what) })], fixed = (keys, text) => [el('dt', {}, ...keys.map(k => el('kbd', { text: k }))), el('dd', { text })];
  p.append(el('p', { class: 'hint', text: 'Click a key to change it. They work while the cursor isn\'t in a field: click the 3D view first.' }),
    vsGroup('Sticks', vsSeg('Sticks', Object.entries(VB_DEF.keyPresets).map(([k, P]) => UI.button({ 'data-keys': k, 'aria-pressed': String(keyLayout === k), title: P.about, text: P.label, onclick: () => { if (!vs.hist.length) vsPush(); setKeyLayout(k); vsPush(); vsDraw(); } }))), keyLayout === 'custom' ? el('span', { class: 'hint', text: 'Your own keys' }) : null),
    el('p', { class: 'hint', id: 'keySaid', role: 'status', text: vs.said || '' }));
  for (const [g, acts] of [...groups, ...(yours.length ? [['Your buttons', yours]] : [])]) p.append(vsGroup(g, el('dl', { class: 'set-keys' }, ...acts.flatMap(row),
    ...(g === 'View' ? [...fixed(['Num 7', '1', '3', '0'], 'from above, the front, the right, isometric (with Ctrl: the opposite side)'), ...fixed(['Num 5'], 'perspective, orthographic')] : []),
    ...(g === 'Building' ? [...fixed(['Esc'], 'let go of the part, then leave edit mode'), ...fixed(['Ctrl', 'Z'], 'undo (⌘ Z on a Mac)'), ...fixed(['Ctrl', 'Shift', 'Z'], 'redo (or Ctrl Y)')] : []))));
  p.append(el('div', { class: 'set-line set-end' }, UI.button({ class: 'btn', id: 'keysReset', text: 'Reset keys', title: 'Every key as LiftLab has it', onclick: () => { if (!vs.hist.length) vsPush(); vb.keys = {}; setKeyLayout('handset'); vsPush(); vs.said = ''; vsDraw(); } })));
  p.parentElement.scrollTop = top;
}
