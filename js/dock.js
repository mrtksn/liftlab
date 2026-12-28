'use strict';
// The dock: the panels beside the 3D view and the tabs in them (ui-shell.js says which tabs there are and what each
// does when it shows). As many panels as wanted, one at least, on either side of the view.
// Each view that has panels (the Simulator, the Map editor) is a space: its own tabs, panels and layout around the
// same 3D view. One is on screen (space()); the others wait in the page, hidden, as they were left. Tabs of two spaces
// can name the same pane (Environment): it is in the panel of the one on screen.
//   Drag a tab along its strip to reorder it; onto another panel's strip or body to move it there; onto one of the
//   "+" slots that open between the columns while it's dragged, for a panel of its own there. A panel whose last tab
//   leaves goes. On a touch screen a tab lifts after a long press. Alt+Shift+←/→ moves the focused tab along its strip.
//   ⋮ on a strip: this panel's tabs, ticked (untick one to hide it), and the hidden ones (tick one to show it here);
//   move the panel; float the 3D view; reset the workspace. A hidden tab asked for by the app comes back where it
//   started.
//   The grip in the gap on a panel's view side sets its width (double-click: its usual width).
//   The 3D view can float: a small window over the panels (moved by its bar, sized from its corner), the panels then
//   sharing the whole width (a grip between two trades width between them). It docks back where it was.
// Each space's layout is kept in this browser (its key).
// spaces: { name: { key, tabs, layout, width(id), newId } }, the first one on screen to start with
function makeDock({ work, view, spaces: defs, onShow, onChange }) {
  const MIN = 240, VIEW_MIN = 320, NEW_W = 340, SLOT = 56;
  const spaces = new Map(Object.entries(defs).map(([name, d]) => [name, { name, ...d, state: null, away: false, park: null }]));   // away: its panels are hidden
  const byKey = new Map();        // every space's tabs
  for (const s of spaces.values()) for (const t of s.tabs) { t.space = s; byKey.set(t.key, t); }
  const dom = new Map();          // panel id → { space, el, head, list, more, grip }
  const followers = [];           // { space, node, tabs, at }: in the panel showing one of these tabs
  const born = [];                // panels made, not yet told (dockpanel)
  let drag = null, clickGuard = false;
  // the space on screen, and the one being worked on: the same, but while a tab of another one is asked for (within)
  let front = spaces.values().next().value, ws = front, depth = 0;
  const within = (space, fn) => { const was = ws; ws = space; depth++; try { return fn(); } finally { depth--; ws = depth ? was : front; } };
  const withTab = (key, fn) => { const t = byKey.get(key); return t ? within(t.space, fn) : null; };
  const own = k => byKey.get(k)?.space === ws;
  const shared = new Set([...byKey.values()].map(t => t.panel).filter((p, i, all) => all.indexOf(p) !== i));
  const holds = t => !shared.has(t.panel) || t.space === front;   // the tab has its pane now
  const ids = () => ws.state.cols.filter(c => c !== 'view');
  const panelOf = key => { for (const id of ids()) if (ws.state.panels[id].tabs.includes(key)) return id; return null; };
  const gapPx = () => parseFloat(getComputedStyle(work).columnGap) || 0;
  const fresh = () => JSON.parse(JSON.stringify(ws.layout));
  // the view floats only while the panels are there to float over (not in the world view, not importing a part)
  const floating = () => ws.state.float.on && !ws.away;
  const viewCols = () => floating() ? ws.state.cols.filter(c => c !== 'view') : ws.state.cols;

  // ---- the layout, kept ----------------------------------------------------------------------------------------
  function clean(s) {
    if (!s || !Array.isArray(s.cols) || !s.panels || typeof s.panels !== 'object') return null;
    const seen = new Set(), out = { cols: [], panels: {} };
    for (const c of s.cols) {
      if (c === 'view') { if (!out.cols.includes('view')) out.cols.push('view'); continue; }
      const p = s.panels[c];
      if (typeof c !== 'string' || !/^[A-Za-z][\w-]*$/.test(c) || out.panels[c] || !p || !Array.isArray(p.tabs)) continue;
      const t = p.tabs.filter(k => own(k) && !seen.has(k)); t.forEach(k => seen.add(k));
      if (!t.length) continue;
      out.panels[c] = { tabs: t, active: t.includes(p.active) ? p.active : t[0], w: Number.isFinite(p.w) && p.w >= MIN ? Math.round(p.w) : null };
      out.cols.push(c);
    }
    if (!out.cols.includes('view')) out.cols.splice(Math.min(1, out.cols.length), 0, 'view');
    out.hidden = (Array.isArray(s.hidden) ? s.hidden : []).filter(k => own(k) && !seen.has(k)); out.hidden.forEach(k => seen.add(k));
    const f = s.float || {}, num = (v, d) => Number.isFinite(v) ? Math.round(v) : d;
    out.float = { on: !!f.on, w: num(f.w, 440), h: num(f.h, 290), r: num(f.r, 16), b: num(f.b, 16) };
    const have = out.cols.filter(c => c !== 'view'); if (!have.length) return null;
    // a tab that's new since: where it starts, if that panel is here, else the first panel
    for (const [home, p] of Object.entries(ws.layout.panels)) for (const k of p.tabs) if (!seen.has(k)) { (out.panels[home] || out.panels[have[0]]).tabs.push(k); seen.add(k); }
    return out;
  }
  function load() { let s = null; try { s = JSON.parse(localStorage.getItem(ws.key)); } catch (e) {} return clean(s) || clean(fresh()); }
  function save() { try { localStorage.setItem(ws.key, JSON.stringify(ws.state)); } catch (e) {} }
  for (const s of spaces.values()) within(s, () => { ws.state = load(); });
  const isStart = () => !ws.state.hidden.length && JSON.stringify(clean(fresh()).cols) === JSON.stringify(ws.state.cols) && ids().every(id => ws.layout.panels[id] && JSON.stringify(ws.layout.panels[id].tabs) === JSON.stringify(ws.state.panels[id].tabs) && ws.state.panels[id].w == null);

  // ---- the tabs: built once, moved between panels ------------------------------------------------------------
  for (const t of byKey.values()) {
    const pane = document.getElementById(t.panel); if (!pane) throw new Error('Missing tab panel ' + t.panel);
    const text = el('span', {}, t.label, t.badge ? el('span', { class: 'count', id: t.badge.id, hidden: '' }) : null);
    const icon = t.icon ? el('span', { class: 'ui-tab__icon', html: t.icon, 'aria-hidden': 'true' }) : null;
    t.pane = pane; t.text = text;
    t.button = UI.button({ class: 'ui-tab', role: 'tab', id: t.id, 'aria-controls': t.panel, 'aria-label': t['aria-label'], title: t.title }, icon, text);
    pane.setAttribute('role', 'tabpanel'); pane.setAttribute('aria-labelledby', t.id); pane.classList.add('ui-tabpanel');
    t.button.addEventListener('click', () => { if (!clickGuard) select(t.key); });
    t.button.addEventListener('pointerdown', e => dragDown(e, t));
    t.button.addEventListener('keydown', e => tabKey(e, t));
  }
  function tabKey(e, t) {
    const id = panelOf(t.key), P = ws.state.panels[id], i = P.tabs.indexOf(t.key);
    const rtl = getComputedStyle(t.button).direction === 'rtl', d = e.key === 'ArrowRight' ? (rtl ? -1 : 1) : e.key === 'ArrowLeft' ? (rtl ? 1 : -1) : 0;
    if (e.altKey && e.shiftKey && d) {   // the tab itself, along its strip
      e.preventDefault(); const j = i + d; if (j < 0 || j >= P.tabs.length) return;
      P.tabs.splice(i, 1); P.tabs.splice(j, 0, t.key); commit([]); t.button.focus(); return;
    }
    if (e.altKey || e.ctrlKey || e.metaKey) return;
    const n = P.tabs.length, next = d ? (i + d + n) % n : e.key === 'Home' ? 0 : e.key === 'End' ? n - 1 : -1;
    if (next < 0) return; e.preventDefault(); select(P.tabs[next]); byKey.get(P.tabs[next]).button.focus();
  }

  // A tab's words for a kind of robot (its own, in t[kind], where it has them: { label, title, icon }), else its usual ones
  function say(kind) {
    for (const t of byKey.values()) {
      const own = t.own ||= { label: t.label, title: t.title, icon: t.icon }, now = { ...own, ...t[kind] };
      if (now.label === t.label && now.title === t.title && now.icon === t.icon) continue;
      Object.assign(t, now); t.text.firstChild.textContent = t.label; t.button.title = t.title || ''; if (t.icon) t.button.querySelector('.ui-tab__icon').innerHTML = t.icon;
    }
    for (const s of spaces.values()) within(s, render); document.dispatchEvent(new Event('docklayout'));
  }

  // ---- panels ----------------------------------------------------------------------------------------------
  const DOTS = '<svg viewBox="0 0 16 16" aria-hidden="true"><circle cx="8" cy="3.5" r="1.4"/><circle cx="8" cy="8" r="1.4"/><circle cx="8" cy="12.5" r="1.4"/></svg>';
  function panelDom(id) {
    if (dom.get(id)) return dom.get(id);
    const node = document.getElementById(id) || el('aside', { class: 'panel', id });
    node.classList.add('dock-panel');
    const list = el('div', { class: 'dock-tabs', role: 'tablist' });
    const more = UI.button({ class: 'dock-more', 'aria-haspopup': 'menu', 'aria-label': 'Panel menu', title: 'Tabs, panel, 3D view…', html: DOTS });
    const head = el('div', { class: 'tabs ftabs ui-tabs dock-head' }, list, more);
    let wasOpen = false;
    more.addEventListener('pointerdown', () => { wasOpen = menu.matches(':popover-open') && menu.dataset.for === id; });
    more.addEventListener('click', () => { if (wasOpen) { wasOpen = false; return; } openMenu(id, more); });
    const grip = el('div', { class: 'side-grip', tabindex: '0', role: 'separator', 'aria-orientation': 'vertical', 'aria-valuemin': String(MIN), title: 'Drag to resize · double-click: the usual width' });
    gripWire(id, grip);
    const d = { space: ws, el: node, head, list, more, grip, glass: el('div', { class: 'panel-glass', hidden: '' }) };
    dom.set(id, d); new ResizeObserver(() => { tabCols(id); placeGrips(); }).observe(node);
    born.push(node);   // (told once it has its strip: render)
    return d;
  }
  const followersAt = (id, at) => followers.filter(f => f.at === at && f.panel === id).map(f => f.node);
  // children in their places, only those out of place moved (a move loses a scroll position and a focus)
  function arrange(parent, nodes) { nodes.forEach((n, i) => { if (parent.children[i] !== n) parent.insertBefore(n, parent.children[i] || null); }); }
  function placeFollowers() {
    for (const f of followers) if (f.space === ws) {   // (not wanted: hidden, but still in a panel that's there, so still in the page)
      const id = ids().find(id => f.tabs.includes(ws.state.panels[id].active));
      f.panel = id || (ids().includes(f.panel) ? f.panel : ids()[0]);
      if (id) delete f.node.dataset.dockAway; else f.node.dataset.dockAway = '';
    }
    for (const id of ids()) arrangePanel(id);
  }
  function arrangePanel(id) {
    const d = dom.get(id), P = ws.state.panels[id];
    arrange(d.list, P.tabs.map(k => byKey.get(k).button));
    arrange(d.el, [...followersAt(id, 'start'), d.head, d.el.querySelector(':scope > .section-nav'), ...P.tabs.map(k => byKey.get(k)).filter(holds).map(t => t.pane), ...followersAt(id, 'end')].filter(Boolean));
  }
  function showActive(id) {
    const P = ws.state.panels[id];
    for (const k of P.tabs) { const t = byKey.get(k), on = k === P.active; t.button.setAttribute('aria-selected', String(on)); t.button.tabIndex = on ? 0 : -1; if (holds(t)) { t.pane.hidden = !on; t.pane.setAttribute('aria-labelledby', t.id); } }
  }
  for (const s of spaces.values()) { s.park = el('div', { class: 'dock-parked', hidden: '' }); work.append(s.park); }
  function render() {
    const want = ids();
    for (const [id, d] of dom) if (d.space === ws && !want.includes(id)) { d.el.remove(); d.grip.remove(); d.glass.remove(); }
    for (const id of want) {
      const d = panelDom(id), labels = ws.state.panels[id].tabs.map(k => byKey.get(k).label);
      d.el.hidden = ws !== front || ws.away; d.el.setAttribute('aria-label', labels.join(', ')); d.list.setAttribute('aria-label', 'Tabs: ' + labels.join(', '));
      if (!d.grip.isConnected) work.append(d.glass, d.grip);
      showActive(id);
    }
    // the panels around the view (never the view itself: it holds the 3D view and the survey's frame)
    const vi = ws.state.cols.indexOf('view'), order = ws.state.cols.map(c => c === 'view' ? view : dom.get(c).el);
    const mine = new Set(want.map(id => dom.get(id).el)), now = [...work.children].filter(n => n === view || mine.has(n));
    if (now.length !== order.length || now.some((n, i) => n !== order[i])) {
      for (const n of order.slice(0, vi)) view.before(n);
      for (const n of order.slice(vi + 1).reverse()) view.after(n);
    }
    // the hidden tabs: still in the page (the app looks their panes up), shown nowhere
    arrange(ws.park, ws.state.hidden.map(k => byKey.get(k)).flatMap(t => holds(t) ? [t.button, t.pane] : [t.button]));
    for (const k of ws.state.hidden) { const t = byKey.get(k); if (holds(t)) t.pane.hidden = true; t.button.setAttribute('aria-selected', 'false'); t.button.tabIndex = -1; }
    placeFollowers(); layout();
    for (const node of born.splice(0)) document.dispatchEvent(new CustomEvent('dockpanel', { detail: node }));
  }

  // ---- widths --------------------------------------------------------------------------------------------------
  const wantW = id => ws.state.panels[id].w || ws.width(id) || NEW_W;
  function widths() {   // as set, or narrower together while the view would have less than VIEW_MIN
    const list = ids(); if (floating()) return new Map(list.map(id => [id, wantW(id)]));   // (shares of the whole width)
    const room = work.clientWidth - gapPx() * (ws.state.cols.length - 1) - VIEW_MIN;
    const sum = list.reduce((a, id) => a + wantW(id), 0), k = sum > room ? Math.max(room, 0) / sum : 1;
    return new Map(list.map(id => [id, Math.max(MIN, Math.round(wantW(id) * k))]));
  }
  const sideBySide = () => !ws.away && getComputedStyle(work).gridTemplateColumns.split(' ').length === viewCols().length && ids().every(id => dom.get(id).el.offsetWidth > 0);
  function layout() {
    if (ws !== front) return;   // (laid out when it comes on screen)
    for (const d of dom.values()) if (d.space !== front) d.grip.hidden = d.glass.hidden = true;
    const fl = floating(), W = widths();
    const v = viewCols().map(c => c === 'view' ? 'minmax(0,1fr)' : fl ? `minmax(${MIN}px,${W.get(c)}fr)` : W.get(c) + 'px').join(' ');
    if (work.style.getPropertyValue('--dock-cols') !== v) work.style.setProperty('--dock-cols', v);
    for (const id of ids()) { tabCols(id); const G = dom.get(id).glass; G.hidden = ws.away; const n = viewCols().indexOf(id) + 1; G.style.gridColumn = `${n} / ${n + 1}`; }   // (what it is made of, over the scene: features.css)
    placeFloat(); placeGrips();
  }
  // as many tabs in a row as fit their names, the rows even (6 tabs: 3 + 3, not 5 + 1); without their icons where that makes fewer rows
  function tabCols(id) {
    const d = dom.get(id), P = ws.state.panels[id]; if (!d || !P || !d.list.clientWidth) return;
    const name = Math.max(...P.tabs.map(k => byKey.get(k).text.scrollWidth)), n = P.tabs.length;
    const cols = ends => Math.ceil(n / Math.ceil(n / Math.max(1, Math.min(n, Math.floor((d.list.clientWidth - 4) / (name + ends + 2))))));
    const bare = cols(10) > cols(32), c = cols(bare ? 10 : 32);   // (its ends; its icon too)
    d.list.classList.toggle('bare', bare);
    if (d.list.style.getPropertyValue('--tab-cols') !== String(c)) d.list.style.setProperty('--tab-cols', String(c));
  }
  function placeGrips() {
    if (ws !== front) return;
    const on = sideBySide(), wr = work.getBoundingClientRect(), g = gapPx(), vi = ws.state.cols.indexOf('view'), fl = floating(), list = ids();
    for (const id of list) {
      const d = dom.get(id), i = ws.state.cols.indexOf(id); d.grip.hidden = !on || (fl && id === list[list.length - 1]); if (d.grip.hidden) continue;
      const r = d.el.getBoundingClientRect(), left = fl || i < vi;   // (floating: the grip between it and the next panel)
      d.grip.dataset.side = left ? 'left' : 'right';
      d.grip.style.left = ((left ? r.right : r.left - g) - wr.left) + 'px';
      d.grip.setAttribute('aria-label', 'Resize the panel: ' + ws.state.panels[id].tabs.map(k => byKey.get(k).label).join(', '));
      d.grip.setAttribute('aria-valuenow', String(Math.round(d.el.offsetWidth)));
      d.grip.setAttribute('aria-valuemax', String(Math.round(fl ? r.width + dom.get(list[list.indexOf(id) + 1]).el.offsetWidth - MIN : maxW(id))));
    }
  }
  // the widest a panel may be: the view keeps VIEW_MIN beside the others
  const maxW = id => Math.max(MIN, work.clientWidth - gapPx() * (ws.state.cols.length - 1) - VIEW_MIN - ids().filter(o => o !== id).reduce((a, o) => a + dom.get(o).el.offsetWidth, 0));
  function setW(id, w) { ws.state.panels[id].w = w == null ? null : Math.round(Math.min(Math.max(w, MIN), maxW(id))); layout(); }
  // Floating, the panels share the width: this one and the next trade it (each its width in px as its share)
  function trade(id, w0, next0, dx) {
    const list = ids(), next = list[list.indexOf(id) + 1]; if (!next) return;
    for (const o of list) ws.state.panels[o].w = dom.get(o).el.offsetWidth;
    const d = Math.min(Math.max(dx, MIN - w0), next0 - MIN); ws.state.panels[id].w = w0 + d; ws.state.panels[next].w = next0 - d; layout();
  }
  function gripWire(id, grip) {
    const toward = () => ws.state.cols.indexOf(id) < ws.state.cols.indexOf('view') ? 1 : -1;   // a panel left of the view grows rightward
    const nextEl = () => { const list = ids(); return dom.get(list[list.indexOf(id) + 1])?.el; };
    let g = null;
    grip.addEventListener('pointerdown', e => {
      if (e.button !== 0) return; e.preventDefault(); grip.setPointerCapture(e.pointerId);
      if (!floating()) { const W = widths(); for (const o of ids()) if (o !== id && wantW(o) > W.get(o)) ws.state.panels[o].w = W.get(o); }   // (the squeezed ones keep what they have)
      g = { x: e.clientX, w: dom.get(id).el.offsetWidth, next: nextEl()?.offsetWidth || 0 }; grip.classList.add('is-dragging'); document.documentElement.classList.add('side-resizing');
    });
    grip.addEventListener('pointermove', e => { if (!g) return; if (floating()) trade(id, g.w, g.next, e.clientX - g.x); else setW(id, g.w + (e.clientX - g.x) * toward()); });
    const end = () => { if (!g) return; g = null; grip.classList.remove('is-dragging'); document.documentElement.classList.remove('side-resizing'); save(); };
    grip.addEventListener('pointerup', end); grip.addEventListener('pointercancel', end); grip.addEventListener('lostpointercapture', end);
    grip.addEventListener('dblclick', () => { if (floating()) { for (const o of ids()) ws.state.panels[o].w = null; layout(); } else setW(id, null); save(); });
    grip.addEventListener('keydown', e => {
      const step = e.shiftKey ? 64 : 16, d = e.key === 'ArrowRight' ? step : e.key === 'ArrowLeft' ? -step : 0;
      if (floating()) { if (!d) return; e.preventDefault(); trade(id, dom.get(id).el.offsetWidth, nextEl()?.offsetWidth || 0, d); save(); return; }
      if (e.key === 'Home' || e.key === 'End') { e.preventDefault(); setW(id, e.key === 'Home' ? MIN : maxW(id)); save(); return; }
      if (!d) return; e.preventDefault(); setW(id, dom.get(id).el.offsetWidth + d * toward()); save();
    });
  }

  // ---- changes ---------------------------------------------------------------------------------------------
  function commit(shown) {
    save(); render();
    for (const k of shown) onShow?.(k);
    if (shown.length) onChange?.(shown[shown.length - 1]);
    document.dispatchEvent(new Event('docklayout'));
  }
  function take(key) {   // out of its panel; the panel shows its neighbour, or goes when it was the last tab
    const id = panelOf(key), P = ws.state.panels[id], i = P.tabs.indexOf(key); P.tabs.splice(i, 1);
    if (!P.tabs.length) { ws.state.cols.splice(ws.state.cols.indexOf(id), 1); delete ws.state.panels[id]; return null; }
    if (P.active === key) { P.active = P.tabs[Math.min(i, P.tabs.length - 1)]; return P.active; }
    return null;
  }
  function moveTab(key, to, index) {
    const from = panelOf(key);
    if (from === to) { const P = ws.state.panels[to]; P.tabs.splice(P.tabs.indexOf(key), 1); P.tabs.splice(index, 0, key); commit([]); return; }
    const shown = take(key), P = ws.state.panels[to]; P.tabs.splice(Math.min(index, P.tabs.length), 0, key); P.active = key;
    commit([shown, key].filter(Boolean));
  }
  function newPanel(key, at) {   // at: the boundary between columns at-1 and at
    const from = panelOf(key);
    if (ws.state.panels[from].tabs.length === 1) {   // its only tab: the panel itself moves
      const i = ws.state.cols.indexOf(from); ws.state.cols.splice(i, 1); ws.state.cols.splice(at > i ? at - 1 : at, 0, from); commit([]); return;
    }
    const free = id => !ws.state.panels[id] && (dom.has(id) || !document.getElementById(id));   // (a panel that went may come back)
    let n = 2; while (!free(ws.newId + n)) n++;
    const id = ws.newId + n, before = ws.state.cols[at];
    const shown = take(key); ws.state.panels[id] = { tabs: [key], active: key, w: null };
    ws.state.cols.splice(before ? ws.state.cols.indexOf(before) : ws.state.cols.length, 0, id);
    commit([shown, key].filter(Boolean));
  }
  function movePanel(id, d) { const i = ws.state.cols.indexOf(id), j = i + d; [ws.state.cols[i], ws.state.cols[j]] = [ws.state.cols[j], ws.state.cols[i]]; commit([]); }
  const shownCount = () => ids().reduce((n, id) => n + ws.state.panels[id].tabs.length, 0);
  function hideTab(key) {   // (never the last tab shown: one panel stays)
    if (shownCount() < 2 || !panelOf(key)) return;
    const shown = take(key); ws.state.hidden.push(key); commit([shown].filter(Boolean));
  }
  function showTab(key, id) {
    const P = ws.state.panels[id]; if (!P || !ws.state.hidden.includes(key)) return;
    ws.state.hidden.splice(ws.state.hidden.indexOf(key), 1); P.tabs.push(key); P.active = key; commit([key]);
  }
  // where a hidden tab goes when the app asks for it: the panel it starts in, if that's here, else the first
  const homeOf = key => { const home = Object.keys(ws.layout.panels).find(id => ws.layout.panels[id].tabs.includes(key)); return ids().includes(home) ? home : ids()[0]; };
  function reset() { const f = ws.state.float; ws.state = clean(fresh()); ws.state.float = { ...f, on: false }; commit(ids().map(id => ws.state.panels[id].active)); }
  // ---- the ⋮ menu ------------------------------------------------------------------------------------------
  // This panel's tabs (ticked: untick to hide), the hidden ones (tick to show here), then the panel and the workspace.
  // Ticking keeps it open, for several at once.
  const svg = (d, w = 1.5) => `<svg viewBox="0 0 16 16" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="${w}" stroke-linecap="round" stroke-linejoin="round">${d}</svg>`;
  const ICON = {
    left: '<path d="M9.5 4 5.5 8l4 4"/>', right: '<path d="m6.5 4 4 4-4 4"/>',
    reset: '<path d="M3.2 6.3A5 5 0 1 1 3 9.6"/><path d="M2.4 3v3.6H6"/>',
    tick: '<path d="m3.5 8.2 3 3 6-6.4"/>',
  };
  const menu = el('div', { class: 'dock-menu ui-pop', role: 'menu', popover: 'auto', 'aria-label': 'Panel' });
  document.body.append(menu);
  let menuBtn = null;
  menu.addEventListener('toggle', e => { menuBtn?.setAttribute('aria-expanded', String(e.newState === 'open')); if (e.newState === 'closed' && menu.contains(document.activeElement)) menuBtn?.focus(); });
  menu.addEventListener('keydown', e => {
    const items = [...menu.querySelectorAll('button:not(:disabled)')], i = items.indexOf(document.activeElement);
    const d = e.key === 'ArrowDown' ? 1 : e.key === 'ArrowUp' ? -1 : 0; if (!d || !items.length) return;
    e.preventDefault(); items[(i + d + items.length) % items.length].focus();
  });
  function menuItems(id) {
    const i = ws.state.cols.indexOf(id), P = ws.state.panels[id], last = shownCount() < 2;
    const item = (attrs, ...kids) => UI.button({ class: 'dock-menu-item ui-menu-item', role: 'menuitem', ...attrs }, ...kids);
    const tabRow = (k, on) => { const t = byKey.get(k), lock = on && last;
      return item({ role: 'menuitemcheckbox', 'aria-checked': String(on), disabled: lock ? '' : null, 'data-tab': k,
        title: lock ? 'The last tab shown' : on ? 'Hide ' + t.label : 'Show ' + t.label + ' in this panel',
        onclick: () => { const at = k; if (on) hideTab(k); else showTab(k, id); refreshMenu(id, at); } },
        el('span', { class: 'dock-check', html: svg(ICON.tick, 2) }), el('span', { class: 'dock-menu-icon', html: t.icon || '' }), t.label); };
    const out = [el('div', { class: 'dock-menu-head ui-menu-head', text: 'Tabs' }), ...P.tabs.map(k => tabRow(k, true))];
    if (ws.state.hidden.length) out.push(el('div', { class: 'dock-menu-head ui-menu-head', text: 'Hidden' }), ...ws.state.hidden.map(k => tabRow(k, false)));
    const go = fn => () => { menu.hidePopover(); fn(); };
    out.push(el('hr', { class: 'dock-menu-sep' }),
      item({ title: 'This panel one place to the left', disabled: i > 0 ? null : '', onclick: go(() => movePanel(id, -1)) }, el('span', { class: 'dock-menu-icon', html: svg(ICON.left) }), 'Move left'),
      item({ title: 'This panel one place to the right', disabled: i < ws.state.cols.length - 1 ? null : '', onclick: go(() => movePanel(id, 1)) }, el('span', { class: 'dock-menu-icon', html: svg(ICON.right) }), 'Move right'),
      item({ role: 'menuitemcheckbox', 'aria-checked': String(ws.state.float.on), class: 'dock-menu-item ui-menu-item dock-menu-switch', title: 'The 3D view in a small window over the panels',
        onclick: () => { setFloat(!ws.state.float.on); refreshMenu(id, 'float'); } }, el('span', { text: 'Float 3D view' }), el('span', { class: 'dock-switch ui-switch', 'aria-hidden': 'true' }, el('i'))),
      el('hr', { class: 'dock-menu-sep' }),
      item({ title: 'The panels and tabs as they start, every tab shown, the 3D view docked', disabled: isStart() && !ws.state.float.on ? '' : null, onclick: go(reset) }, el('span', { class: 'dock-menu-icon', html: svg(ICON.reset) }), 'Reset workspace'));
    return out;
  }
  // after a tick: the same menu, as things are now, the focus where it was (or closed, if its panel went)
  function refreshMenu(id, focus) {
    if (!ws.state.panels[id]) { menu.hidePopover(); return; }
    menu.replaceChildren(...menuItems(id));
    const b = focus === 'float' ? menu.querySelector('.dock-menu-switch') : menu.querySelector(`[data-tab="${focus}"]`);
    (b && !b.disabled ? b : menu.querySelector('button:not(:disabled)'))?.focus();
  }
  function openMenu(id, btn) {
    menu.dataset.for = id; menuBtn = btn;
    menu.replaceChildren(...menuItems(id));
    const r = btn.getBoundingClientRect();
    menu.style.top = Math.round(r.bottom + 4) + 'px'; menu.style.left = ''; menu.style.right = Math.round(Math.max(4, innerWidth - r.right)) + 'px';
    menu.style.maxHeight = Math.round(innerHeight - r.bottom - 12) + 'px';
    menu.showPopover();
    const r2 = menu.getBoundingClientRect(); if (r2.left < 4) { menu.style.right = ''; menu.style.left = '4px'; }
    menu.querySelector('button:not(:disabled)')?.focus();
  }

  // ---- dragging a tab --------------------------------------------------------------------------------------
  const mark = el('div', { class: 'dock-drop', 'aria-hidden': 'true', hidden: '' });
  document.body.append(mark);
  const noScroll = e => { if (drag?.on) e.preventDefault(); };
  function dragDown(e, t) {
    if (e.button !== 0 || ws.away || drag) return;
    drag = { t, id: e.pointerId, x0: e.clientX, y0: e.clientY, on: false, touch: e.pointerType === 'touch', target: null, timer: 0 };
    if (drag.touch) drag.timer = setTimeout(() => { if (drag && !drag.on) lift(drag.x0, drag.y0); }, 400);
    addEventListener('pointermove', dragMove); addEventListener('pointerup', dragUp); addEventListener('pointercancel', dragEnd);
    addEventListener('keydown', dragKey, true); document.addEventListener('touchmove', noScroll, { passive: false });
  }
  function lift(x, y) {
    drag.on = true;
    try { drag.t.button.setPointerCapture(drag.id); } catch (e) {}
    const r = drag.t.button.getBoundingClientRect(), ghost = drag.t.button.cloneNode(true);
    ghost.removeAttribute('id'); ghost.className = 'ui-tab dock-ghost'; ghost.setAttribute('aria-hidden', 'true');
    Object.assign(ghost.style, { width: r.width + 'px', height: r.height + 'px' });
    drag.ghost = ghost; drag.dx = x - r.left; drag.dy = y - r.top; document.body.append(ghost);
    drag.t.button.classList.add('dock-dragging'); document.documentElement.classList.add('dock-dragging-on');
    if (menu.matches(':popover-open')) menu.hidePopover();
    openSlots(); track(x, y);
  }
  function dragMove(e) {
    if (!drag || e.pointerId !== drag.id) return;
    if (!drag.on) {
      const far = Math.hypot(e.clientX - drag.x0, e.clientY - drag.y0) > 6;
      if (!far) return; if (drag.touch) { dragEnd(); return; }   // (a touch that moves first scrolls)
      lift(e.clientX, e.clientY);
    }
    e.preventDefault(); track(e.clientX, e.clientY);
  }
  function track(x, y) {
    drag.ghost.style.transform = `translate(${Math.round(x - drag.dx)}px,${Math.round(y - drag.dy)}px)`;
    drag.target = hit(x, y); showMark(drag.target);
  }
  function dragUp(e) {
    if (!drag || e.pointerId !== drag.id) return;
    const { on, target, t } = drag; dragEnd();
    if (!on) return;
    clickGuard = true; setTimeout(() => { clickGuard = false; }, 0);
    if (!target) return;
    if (target.kind === 'tab') moveTab(t.key, target.id, target.index);
    else if (target.kind === 'panel') moveTab(t.key, target.id, ws.state.panels[target.id].tabs.length);
    else newPanel(t.key, target.at);
    t.button.focus({ preventScroll: true });
  }
  function dragKey(e) { if (e.key === 'Escape' && drag) { e.preventDefault(); e.stopPropagation(); dragEnd(); } }
  function dragEnd() {
    if (!drag) return;
    clearTimeout(drag.timer); drag.ghost?.remove(); drag.t.button.classList.remove('dock-dragging');
    try { drag.t.button.releasePointerCapture(drag.id); } catch (e) {}
    document.documentElement.classList.remove('dock-dragging-on'); mark.hidden = true; for (const n of drag.slots || []) n.el.remove(); drag = null;
    removeEventListener('pointermove', dragMove); removeEventListener('pointerup', dragUp); removeEventListener('pointercancel', dragEnd);
    removeEventListener('keydown', dragKey, true); document.removeEventListener('touchmove', noScroll, { passive: false });
  }
  const inside = (r, x, y) => x >= r.left && x <= r.right && y >= r.top && y <= r.bottom;
  // Where a tab let go here would go: { kind: 'edge', at } (a slot) | { kind: 'tab', id, index, line } | { kind: 'panel', id, box } | null
  function hit(x, y) {
    const key = drag.t.key, from = panelOf(key);
    if (floating() && [view, fbar].some(n => inside(n.getBoundingClientRect(), x, y))) { drag.slots.forEach(S => S.el.classList.remove('is-over')); return null; }   // (over the floating view)
    let over = null;
    for (const S of drag.slots) { const on = !over && inside(S.el.getBoundingClientRect(), x, y); S.el.classList.toggle('is-over', on); if (on) over = S; }
    if (over) return { kind: 'edge', at: over.at };
    for (const id of ids()) {
      const d = dom.get(id); if (!inside(d.head.getBoundingClientRect(), x, y)) continue;
      const keys = ws.state.panels[id].tabs.filter(k => k !== key), R = keys.map(k => byKey.get(k).button.getBoundingClientRect());
      if (!keys.length) { const r = drag.t.button.getBoundingClientRect(); return { kind: 'tab', id, index: 0, line: { x: r.left, top: r.top, h: r.height } }; }
      let row = R.map((r, i) => i).filter(i => y >= R[i].top && y <= R[i].bottom);
      if (!row.length) { const near = R.reduce((b, r, i) => Math.abs(r.top + r.height / 2 - y) < Math.abs(R[b].top + R[b].height / 2 - y) ? i : b, 0); row = R.map((r, i) => i).filter(i => R[i].top === R[near].top); }
      const before = row.find(i => x < R[i].left + R[i].width / 2), last = row[row.length - 1];
      const index = before ?? last + 1, r = R[before ?? last];
      return { kind: 'tab', id, index, line: { x: before != null ? r.left - 2 : r.right + 1, top: r.top, h: r.height } };
    }
    for (const id of ids()) {
      if (id === from) continue;
      const r = dom.get(id).el.getBoundingClientRect(); if (inside(r, x, y)) return { kind: 'panel', id, box: r };
    }
    return null;
  }
  // While a tab is dragged, a "+" slot between each two columns (and at both ends): let go on one for a new panel there.
  // (Not beside its own panel when it's that panel's only tab: it would stay where it is. Not when the panels stack.)
  function openSlots() {
    drag.slots = []; if (!sideBySide()) return;
    const wr = work.getBoundingClientRect(), g = gapPx(), shown = viewCols(), els = shown.map(c => c === 'view' ? view : dom.get(c).el);
    const from = panelOf(drag.t.key), alone = ws.state.panels[from].tabs.length === 1, fi = ws.state.cols.indexOf(from);
    const top = Math.max(wr.top, ...ids().map(id => dom.get(id).head.getBoundingClientRect().bottom)) + 6;   // (under the tab strips: a drop there is for a strip)
    for (let i = 0; i <= els.length; i++) {
      const at = i < els.length ? ws.state.cols.indexOf(shown[i]) : ws.state.cols.length;
      if (alone && (at === fi || at === fi + 1)) continue;
      const bx = i < els.length ? els[i].getBoundingClientRect().left - g / 2 : els[i - 1].getBoundingClientRect().right + g / 2;
      const left = Math.min(Math.max(bx - SLOT / 2, 2), innerWidth - SLOT - 2);
      const n = el('div', { class: 'dock-slot', 'aria-hidden': 'true', title: 'A new panel here' }, el('span', { text: '+' }));
      Object.assign(n.style, { left: Math.round(left) + 'px', top: Math.round(top) + 'px', width: SLOT + 'px', height: Math.round(wr.bottom - top) + 'px' });
      document.body.append(n); drag.slots.push({ el: n, at });
    }
  }
  function showMark(t) {
    mark.hidden = !t || t.kind === 'edge'; if (mark.hidden) return;   // (a slot lights itself)
    mark.className = 'dock-drop dock-drop-' + t.kind;
    const s = t.box ? { left: t.box.left, top: t.box.top, width: t.box.width, height: t.box.height }
      : t.kind === 'edge' ? { left: t.line.x - 5, top: t.line.top, width: 10, height: t.line.h } : { left: t.line.x - 1.5, top: t.line.top, width: 3, height: t.line.h };
    for (const k in s) mark.style[k] = Math.round(s[k]) + 'px';
  }

  // ---- the floating view ------------------------------------------------------------------------------------------
  // Its bar sits just over it, outside it (the view clips what's in it): drag the bar to move it, the corner to size it.
  const BAR = 24, fbar = el('div', { class: 'float-bar', hidden: '' });
  const fsize = el('div', { class: 'float-size', title: 'Drag to size the 3D view', 'aria-hidden': 'true', html: '<svg viewBox="0 0 12 12" aria-hidden="true"><path d="M2 8 8 2M2 4.5 4.5 2" fill="none" stroke="currentColor" stroke-width="1.3" stroke-linecap="round"/></svg>' });
  const fmove = el('div', { class: 'float-move', title: 'Drag to move the 3D view' }, el('span', { text: '3D view' }));
  const fdock = UI.button({ class: 'float-dock', 'aria-label': 'Dock the 3D view', title: 'The 3D view back in its place beside the panels', onclick: () => setFloat(false),
    html: '<svg viewBox="0 0 16 16" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linejoin="round"><rect x="1.5" y="2.5" width="13" height="11" rx="1.5"/><path d="M8 2.5v11"/></svg>' });
  fbar.append(fsize, fmove, fdock); work.append(fbar);
  function fitFloat() {   // inside the window, as far as it was set (kept as set: a smaller screen doesn't shrink it for good)
    const F = ws.state.float, w = Math.round(Math.min(Math.max(F.w, 220), innerWidth - 8)), h = Math.round(Math.min(Math.max(F.h, 140), innerHeight - BAR - 8));
    return { w, h, r: Math.round(Math.min(Math.max(F.r, 0), innerWidth - w)), b: Math.round(Math.min(Math.max(F.b, 0), innerHeight - h - BAR)) };
  }
  function placeFloat() {
    const on = floating();
    view.classList.toggle('view-float', on); fbar.hidden = !on;
    if (!on) { for (const n of [view, fbar]) for (const k of ['right', 'bottom', 'width', 'height']) n.style.removeProperty(k); return; }
    const F = fitFloat();
    Object.assign(view.style, { right: F.r + 'px', bottom: F.b + 'px', width: F.w + 'px', height: F.h + 'px' });
    Object.assign(fbar.style, { right: F.r + 'px', bottom: F.b + F.h + 'px', width: F.w + 'px', height: BAR + 'px' });
  }
  function setFloat(on) { ws.state.float.on = !!on; save(); layout(); document.dispatchEvent(new Event('docklayout')); }
  function floatDrag(handle, move) {
    let g = null;
    handle.addEventListener('pointerdown', e => {
      if (e.button !== 0 || e.target.closest('button')) return; e.preventDefault(); handle.setPointerCapture(e.pointerId);
      g = { x: e.clientX, y: e.clientY, ...fitFloat() }; Object.assign(ws.state.float, fitFloat()); document.documentElement.classList.add('side-resizing');
    });
    handle.addEventListener('pointermove', e => { if (!g) return; const dx = e.clientX - g.x, dy = e.clientY - g.y; move(g, dx, dy); placeFloat(); });
    const end = () => { if (!g) return; g = null; document.documentElement.classList.remove('side-resizing'); save(); };
    handle.addEventListener('pointerup', end); handle.addEventListener('pointercancel', end); handle.addEventListener('lostpointercapture', end);
  }
  floatDrag(fmove, (g, dx, dy) => { ws.state.float.r = g.r - dx; ws.state.float.b = g.b - dy; });
  floatDrag(fsize, (g, dx, dy) => { ws.state.float.w = g.w - dx; ws.state.float.h = g.h - dy; });   // (the top-left corner: the bottom-right stays)
  fmove.addEventListener('dblclick', () => setFloat(false));

  // ---- what the rest of LiftLab uses ---------------------------------------------------------------------------
  function select(key, notify = true) {
    if (ws.state.hidden.includes(key)) { showTab(key, homeOf(key)); return key; }   // (hidden: back where it started, shown)
    const id = panelOf(key); if (!id) return null;
    ws.state.panels[id].active = key; showActive(id); placeFollowers(); save();
    if (notify) { onShow?.(key); onChange?.(key); }
    return key;
  }
  new ResizeObserver(layout).observe(work);
  new MutationObserver(layout).observe(work, { attributes: true, attributeFilter: ['class'] });
  addEventListener('resize', layout);
  for (const s of spaces.values()) within(s, render);
  // Another view's panels on screen, each space's as they were left
  function space(name) {
    const s = spaces.get(name); if (!s || s === front) return;
    dragEnd(); if (menu.matches(':popover-open')) menu.hidePopover();
    front = ws = s;
    for (const d of dom.values()) d.el.hidden = d.space !== front || front.away;
    render(); document.dispatchEvent(new Event('docklayout'));
  }
  // A tab of a space that isn't on screen can be asked for too: it's the one shown when that space comes back.
  return Object.freeze({
    space, say,
    select: (key, notify) => withTab(key, () => select(key, notify)),
    restore() { const shown = ids().map(id => ws.state.panels[id].active); for (const id of ids()) showActive(id); placeFollowers(); for (const k of shown) onShow?.(k); onChange?.(shown[0]); },
    active: key => withTab(key, () => { const id = panelOf(key); return !!id && ws.state.panels[id].active === key; }),   // its pane is the one its panel shows
    tabOf: pane => { const t = [...byKey.values()].filter(t => t.panel === pane), n = t.find(t => t.space === front) || t[0]; return n ? { key: n.key, label: n.label } : null; },   // whose pane it is
    get park() { return front.away ? null : front.park; },   // where the hidden tabs of the space on screen are
    panelOf: key => withTab(key, () => dom.get(panelOf(key))?.el || null),
    elements: (all = false) => [...dom.values()].filter(d => d.el.isConnected && (all || d.space === front)).map(d => d.el),   // the panels on screen, or every space's
    hide(on) { ws.away = !!on; for (const id of ids()) dom.get(id).el.hidden = ws.away; layout(); },   // the space on screen's
    float: on => setFloat(on ?? !ws.state.float.on),
    get floating() { return floating(); },
    follow(node, { tabs: keys, at = 'end' }) { withTab(keys[0], () => { followers.push({ space: ws, node, tabs: keys, at, panel: null }); placeFollowers(); }); },
    layout: () => JSON.parse(JSON.stringify(ws.state)),
    newPanel: (key, at) => withTab(key, () => newPanel(key, at ?? ws.state.cols.indexOf(panelOf(key)) + 1)),
    hideTab: key => withTab(key, () => hideTab(key)),
    showTab: (key, panelEl) => withTab(key, () => showTab(key, [...dom].find(([, d]) => d.el === panelEl)?.[0] ?? homeOf(key))),
    move: (key, panelEl, index) => withTab(key, () => { const id = [...dom].find(([, d]) => d.el === panelEl)?.[0]; if (id && ws.state.panels[id]) moveTab(key, id, index ?? ws.state.panels[id].tabs.length); }),
    reset,
  });
}
