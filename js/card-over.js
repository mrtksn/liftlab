'use strict';
// A card over the 3D view. Every card with a pin (card-pins.js: the tabs' cards; the Ground tab's instruments) can also be
// dragged by its heading onto the 3D view, and stays there whatever tab is open: moved by its heading, sized from its edges
// and corners. Its pin puts it back in its tab, and so does dragging it off the view. (On a touch screen a card in a tab
// lifts after a long press. Keys, on its pin: Alt+Shift+an arrow puts it over the view and moves it there; its corner takes
// the arrows for its size.)
//   The card stays where its code put it in the page. Only its place on the screen changes: absolute in .work, which a panel
// doesn't clip. So what fills it, looks it up or builds it again needn't know. When its tab is closed, all of the pane but
// the card is hidden (.over-path, features.css), and what draws only while its tab is open asks paneAsleep().
//   Its place: { pane, x, y [px] from the view's nearest edges, ax: 'l' or 'r', ay: 't' or 'b', w, h: null while its
// content sets it }. Kept in this browser, for Full and Phone (ui-mode.js) each. A card with data-ratio (a camera's
// picture) keeps that shape: its width sets its height.
const OVER_DEF = LL_DEFAULTS.settings.overView;   // [px] margin: from the view's edges; gap: between two; snap: how near one jumps to them; width: a picture's least and most at first, share: of the view's, read: the least of one to read; least: how small one gets; step: an arrow key's; off: this far off the view it goes back
const OVER = { at: new Map(), els: new Map(), frames: new Map(), drag: null, clicks: true };   // at: name → place, the topmost last
const overKeep = () => 'liftlab.over' + (phoneMode() ? '-phone' : '');
const overHas = key => OVER.at.has(key);
const overView = () => vpEl.parentElement;
const overClamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
// Nothing of this pane shows: it needn't be drawn
function paneAsleep(id) { const p = document.getElementById(id); return !p || p.hidden && ![...OVER.at.values()].some(a => a.pane === id); }
function overSave() { try { localStorage.setItem(overKeep(), JSON.stringify([...OVER.at])); } catch (e) {} }
function overLoad() {
  let s = []; try { s = JSON.parse(localStorage.getItem(overKeep())) || []; } catch (e) {}
  const px = v => Number.isFinite(v) && Math.abs(v) < 1e5;
  OVER.at = new Map((Array.isArray(s) ? s : []).filter(e => Array.isArray(e) && typeof e[0] === 'string' && e[1] && typeof e[1].pane === 'string' && px(e[1].x) && px(e[1].y) && px(e[1].w) && (e[1].h === null || px(e[1].h)))
    .map(([k, { pane, x, y, ax, ay, w, h, auto }]) => [k, { pane, x, y, ax: ax === 'r' ? 'r' : 'l', ay: ay === 'b' ? 'b' : 't', w, h, ...(auto ? { auto: true } : {}) }]));
  overChanged(false);
}
// After a change: kept, shown, and the switches that say it (Settings → View)
function overChanged(keep = true) {
  if (keep) overSave();
  if (typeof cardPinsDecorate === 'function') cardPinsDecorate();
  if (keep && typeof showApply === 'function') showApply();
}

/* ── sizes and places ── */
// A card's size where the view is W × H: what was set, as far as it fits
function overSize(p, sec, W, H) {
  const m = OVER_DEF.margin, most = [Math.max(80, W - 2 * m), Math.max(60, H - 2 * m)], ratio = +sec.dataset.ratio || 0;
  let w = overClamp(p.w, Math.min(OVER_DEF.least[0], most[0]), most[0]);
  if (ratio) { const head = sec.querySelector('h2,h3')?.offsetHeight || 0; w = Math.min(w, Math.max(80, (most[1] - head) * ratio)); }
  return { w: Math.round(w), h: ratio || p.h == null ? null : Math.round(overClamp(p.h, Math.min(OVER_DEF.least[1], most[1]), most[1])), most: Math.round(most[1]) };
}
// Its left and top in the view, wholly in it
const overSpot = (p, w, h, W, H) => [Math.round(overClamp(p.ax === 'l' ? p.x : W - w - p.x, 0, Math.max(0, W - w))), Math.round(overClamp(p.ay === 't' ? p.y : H - h - p.y, 0, Math.max(0, H - h)))];
// A place from its left and top: from the edges it is nearest to, so it keeps to them as the view changes size
function overPlace(p, x, y, w, h, W, H) {
  p.ax = x + w / 2 < W / 2 ? 'l' : 'r'; p.ay = y + h / 2 < H / 2 ? 't' : 'b';
  p.x = Math.round(p.ax === 'l' ? x : W - w - x); p.y = Math.round(p.ay === 't' ? y : H - h - y); return p;
}
// The other cards over the view, as boxes in it
function overOthers(key) {
  const v = overView().getBoundingClientRect();
  return [...OVER.els].filter(([k, n]) => k !== key && overHas(k) && n.getClientRects().length).map(([, n]) => { const r = n.getBoundingClientRect(); return { x: r.left - v.left, y: r.top - v.top, w: r.width, h: r.height }; });
}
// Near an edge of the view or of another card it jumps to it
function overSnap(key, x, y, w, h, W, H) {
  const m = OVER_DEF.margin, g = OVER_DEF.gap, to = (v, L) => L.reduce((b, c) => Math.abs(c - v) < Math.abs(b - v) ? c : b, 1e9), near = (v, L) => { const c = to(v, L); return Math.abs(c - v) <= OVER_DEF.snap ? c : v; }, O = overOthers(key);
  return [near(x, [m, W - w - m, ...O.flatMap(o => [o.x, o.x + o.w - w, o.x + o.w + g, o.x - w - g])]), near(y, [m, H - h - m, ...O.flatMap(o => [o.y, o.y + o.h - h, o.y + o.h + g, o.y - h - g])])];
}
// Where a card goes that wasn't dropped anywhere (Settings, a key): right, under the view's own buttons, or what is there already
function overFree(key, w, h, W, H) {
  const m = OVER_DEF.margin, g = OVER_DEF.gap, v = overView().getBoundingClientRect(), tr = overView().querySelector('.hud-tr')?.getBoundingClientRect(), top = tr?.height ? tr.bottom - v.top + g : m, O = overOthers(key);
  for (let x = W - w - m; x >= m; x -= w + g) for (let y = top; y + h <= H - m;) { const hit = O.find(o => x < o.x + o.w && o.x < x + w && y < o.y + o.h && o.y < y + h); if (!hit) return [x, y]; y = hit.y + hit.h + g; }
  return [W - w - m, top];
}

/* ── onto the view, and back ── */
// How wide one is at first: a picture, a share of the view; one to read, not less than reads well
const overWide = (sec, W) => overClamp(Math.round(W * OVER_DEF.share), sec?.matches('.gs-picture') ? OVER_DEF.width[0] : OVER_DEF.read, OVER_DEF.width[1]);
const overName = key => key.split('|')[1];
const overPaneOf = sec => sec?.closest('[role=tabpanel]')?.id || '';
function overPut(key, place) {
  if (overHas(key)) return;
  const pane = overPaneOf(overFind(key)) || key.split('|')[0];
  if (CARD_PINS.set.delete(key)) CARD_PINS.save();   // (one place at a time)
  if (pane === 'paneGs') gsPins.drop(overName(key));
  OVER.at.set(key, { pane, ...(place || { x: 0, y: 0, ax: 'r', ay: 't', w: 0, h: null, auto: true }) }); overChanged();   // (auto: where there is room, once it is there to be measured: overLayout)
}
function overBack(key) { if (OVER.at.delete(key)) overChanged(); }
const overSet = (key, on) => on ? overPut(key) : overBack(key);
function overRaise(key) { const p = OVER.at.get(key); if (!p || [...OVER.at.keys()].pop() === key) return; OVER.at.delete(key); OVER.at.set(key, p); overSave(); }
// The card of a name, wherever it is
function overFind(key) { const n = OVER.els.get(key); return n?.isConnected ? n : [...document.querySelectorAll('.card-grip')].find(h => h.dataset.card === key)?.parentElement || null; }

// Which cards are over the view (cardPinsDecorate calls this with every card there is, after any part of the page was built again)
function overDecorate(cards) {
  let changed = false; const paths = new Set();
  for (const [key, sec] of cards) {
    const on = overHas(key); OVER.els.set(key, sec);
    if (sec.classList.contains('card-over') !== on) { changed = true; sec.classList.toggle('card-over', on); if (!on) overClear(sec); }
    if (!on) continue;
    const up = []; let p = sec.parentElement; while (p && !p.matches('.panel, .dock-parked')) { up.push(p); p = p.parentElement; }
    if (p?.matches('.dock-parked')) { if (p !== UI_PANELS.park) continue; up.push(p); }   // (its tab is hidden: the card stays. Not another view's)
    up.forEach(n => paths.add(n));
  }
  for (const n of document.querySelectorAll('.over-path')) if (!paths.has(n)) { n.classList.remove('over-path'); changed = true; }
  for (const n of paths) if (!n.classList.contains('over-path')) { n.classList.add('over-path'); changed = true; }
  if (changed) overLayout();
  return changed;
}
function overClear(sec) { for (const k of ['left', 'top', 'width', 'height', 'max-height', 'z-index']) sec.style.removeProperty(k); delete sec.dataset.sized; delete sec.dataset.grip; }

// Each frame (ui.js), before the pictures in them are drawn: where they are and how big, as the view is now
function overLayout() {
  if (!OVER.at.size && !OVER.frames.size) return;
  const view_ = overView(), work = view_.parentElement, v = view_.getBoundingClientRect(), o = work.getBoundingClientRect(), W = v.width, H = v.height, dx = v.left - o.left, dy = v.top - o.top, gone = new Set(OVER.frames.keys());
  const put = (n, k, s) => { if (n.style[k] !== s) n.style[k] = s; };
  let z = view_.classList.contains('view-float') ? 42 : 14;   // (features.css: over the view, docked or floating)
  for (const [key, p] of OVER.at) {
    const sec = OVER.els.get(key); if (!sec?.isConnected || !W || !sec.getClientRects().length) continue;
    if (p.auto) { p.w = overWide(sec, W); put(sec, 'width', p.w + 'px'); const h = Math.min(sec.offsetHeight, H - 2 * OVER_DEF.margin), [x, y] = overFree(key, p.w, h, W, H); overPlace(p, x, y, p.w, h, W, H); p.ay = 't'; p.y = Math.round(y); delete p.auto; overSave(); }
    const s = overSize(p, sec, W, H); put(sec, 'width', s.w + 'px'); put(sec, 'height', s.h == null ? '' : s.h + 'px'); put(sec, 'maxHeight', s.most + 'px');
    if ((s.h != null) !== ('sized' in sec.dataset)) { if (s.h != null) sec.dataset.sized = ''; else delete sec.dataset.sized; }
    const h = sec.offsetHeight, [x, y] = overSpot(p, s.w, h, W, H), left = Math.round(x + dx) + 'px', top = Math.round(y + dy) + 'px';
    put(sec, 'left', left); put(sec, 'top', top); put(sec, 'zIndex', String(z));
    const F = OVER.frames.get(key) || overFrame(key, work); gone.delete(key);
    put(F, 'left', left); put(F, 'top', top); put(F, 'width', s.w + 'px'); put(F, 'height', h + 'px'); put(F, 'zIndex', String(z++));
    const grip = (p.ay === 't' ? 's' : 'n') + (p.ax === 'l' ? 'e' : 'w'); if (sec.dataset.grip !== grip) sec.dataset.grip = grip; if (F.dataset.grip !== grip) { F.dataset.grip = grip; for (const n of F.children) n.tabIndex = n.dataset.e === grip ? 0 : -1; }   // (the corner towards the middle of the view shows)
  }
  for (const k of gone) { OVER.frames.get(k).remove(); OVER.frames.delete(k); }
}

/* ── its size: from its edges and corners ── */
function overFrame(key, work) {
  const F = el('div', { class: 'over-frame' }, ...['n', 's', 'w', 'e', 'nw', 'ne', 'sw', 'se'].map(e => el('i', { 'data-e': e, ...(e.length > 1 ? { role: 'separator', 'aria-label': `Size of ${overName(key)}: the arrow keys` } : {}) })));
  F.addEventListener('pointerdown', e => { const side = e.target.dataset.e; if (e.button !== 0 || !side) return; e.preventDefault(); overRaise(key); overSizing(key, side, e); });
  F.addEventListener('dblclick', e => { const p = OVER.at.get(key); if (p && e.target.dataset.e) { p.h = null; overSave(); } });   // (as high as what is in it, again)
  F.addEventListener('keydown', e => {
    const side = e.target.dataset.e, k = OVER_DEF.step, d = { ArrowLeft: [-k, 0], ArrowRight: [k, 0], ArrowUp: [0, -k], ArrowDown: [0, k] }[e.key]; if (!d || !side || e.altKey || e.metaKey || e.ctrlKey) return;
    e.preventDefault(); e.stopPropagation(); const b = overBox(key); if (b) { overSizeTo(key, side, b, d[0], d[1]); overSave(); overLayout(); }
  });
  work.append(F); OVER.frames.set(key, F); return F;
}
function overBox(key) { const sec = OVER.els.get(key), v = overView().getBoundingClientRect(), r = sec?.getBoundingClientRect(); return r?.width ? { x: r.left - v.left, y: r.top - v.top, w: r.width, h: r.height, W: v.width, H: v.height } : null; }
// b: its box when it began; the side or corner at dx, dy from there. The other side stays
function overSizeTo(key, side, b, dx, dy) {
  const p = OVER.at.get(key), sec = OVER.els.get(key); if (!p || !sec) return;
  const W_ = side.includes('w'), N = side.includes('n'), ew = W_ || side.includes('e'), ns = N || side.includes('s'), ratio = +sec.dataset.ratio || 0, m = OVER_DEF.margin;
  let w = b.w + (ew ? W_ ? -dx : dx : 0), h = b.h + (ns ? N ? -dy : dy : 0);
  if (ratio) { const byH = (h - b.h) * ratio; w = b.w + (!ew || ns && Math.abs(byH) > Math.abs(w - b.w) ? byH : w - b.w); }
  w = overClamp(w, OVER_DEF.least[0], W_ ? b.x + b.w : b.W - b.x); h = overClamp(h, OVER_DEF.least[1], N ? b.y + b.h : b.H - b.y);
  if (ratio) { const head = b.h - b.w / ratio, most = N ? b.y + b.h : b.H - b.y; w = Math.min(w, Math.max(80, (most - head) * ratio)); h = head + w / ratio; }
  w = Math.min(w, b.W - 2 * m); h = Math.min(h, b.H - 2 * m);
  p.w = Math.round(w); if (ns && !ratio) p.h = Math.round(h); else if (!ratio && p.h == null) h = b.h;
  overPlace(p, W_ ? b.x + b.w - w : b.x, N ? b.y + b.h - h : b.y, w, h, b.W, b.H);
}
function overSizing(key, side, e0) {
  const b = overBox(key), was = { ...OVER.at.get(key) }; if (!b) return; const html = document.documentElement; html.classList.add('over-sizing'); html.style.setProperty('--over-cursor', { n: 'ns', s: 'ns', w: 'ew', e: 'ew', nw: 'nwse', se: 'nwse', ne: 'nesw', sw: 'nesw' }[side] + '-resize');
  const move = e => { if (e.pointerId === e0.pointerId) overSizeTo(key, side, b, e.clientX - e0.clientX, e.clientY - e0.clientY); }, end = e => {
    if (e.type === 'keydown') { if (e.key !== 'Escape') return; e.preventDefault(); e.stopPropagation(); if (overHas(key)) OVER.at.set(key, was); } else if (e.pointerId !== e0.pointerId) return;
    html.classList.remove('over-sizing'); removeEventListener('pointermove', move); removeEventListener('pointerup', end); removeEventListener('pointercancel', end); removeEventListener('keydown', end, true); overSave();
  };
  addEventListener('pointermove', move); addEventListener('pointerup', end); addEventListener('pointercancel', end); addEventListener('keydown', end, true);
}

/* ── dragging one by its heading ── */
// In its tab: a few px of the pointer (or a long press) lift it, a label with its name goes along and the view shows it takes
// it. Over the view it is the card itself, at once. Off the view again: back in its tab.
const overStill = e => { if (OVER.drag?.on) e.preventDefault(); };
document.addEventListener('pointerdown', e => {
  const card = e.target.closest?.('.card-over'); if (card) { const h = card.querySelector('.card-grip'); if (h) overRaise(h.dataset.card); }
  const h = e.target.closest?.('.card-grip'); if (!h || e.button !== 0 || OVER.drag || e.target.closest('a, input, select, textarea, .btn, .card-pin, .gs-pin')) return;
  const key = h.dataset.card, r = h.parentElement.getBoundingClientRect(), from = OVER.at.get(key), touch = e.pointerType === 'touch' && !from;
  const D = OVER.drag = { key, id: e.pointerId, x0: e.clientX, y0: e.clientY, x: e.clientX, y: e.clientY, fx: (e.clientX - r.left) / r.width, dy: e.clientY - r.top, dx: e.clientX - r.left, from: from ? { ...from } : null, pinned: h.parentElement.classList.contains('card-pinned') || !!h.closest('.gs-pinned'), touch, on: false };
  if (touch) D.timer = setTimeout(() => { if (OVER.drag === D) overLift(); }, 400);
  addEventListener('pointermove', overMove); addEventListener('pointerup', overDrop); addEventListener('pointercancel', overCancel); addEventListener('keydown', overKey, true); document.addEventListener('touchmove', overStill, { passive: false });
});
function overLift() {
  const D = OVER.drag; D.on = true; getSelection()?.removeAllRanges(); document.documentElement.classList.add('over-dragging');
  document.body.append(D.chip = el('div', { class: 'over-chip', 'aria-hidden': 'true' }, el('b', { text: overName(D.key) }), el('span')));
  const tick = () => { if (OVER.drag !== D) return; overScroll(D); requestAnimationFrame(tick); }; requestAnimationFrame(tick); overTrack();
}
function overMove(e) {
  const D = OVER.drag; if (!D || e.pointerId !== D.id) return; D.x = e.clientX; D.y = e.clientY;
  if (!D.on) { if (Math.hypot(D.x - D.x0, D.y - D.y0) <= 6) return; if (D.touch) { overEnd(); return; } overLift(); }   // (a touch that moves first scrolls)
  e.preventDefault(); overTrack();
}
// The card where the pointer is: over the view, or in its tab
function overTrack() {
  const D = OVER.drag, v = overView().getBoundingClientRect(), slack = overHas(D.key) ? OVER_DEF.off : 0, on = v.width > 0 && D.x >= v.left - slack && D.x <= v.right + slack && D.y >= v.top - slack && D.y <= v.bottom + slack;
  D.chip.hidden = on; D.chip.style.transform = `translate(${Math.round(D.x + 12)}px,${Math.round(D.y + 12)}px)`; document.documentElement.classList.toggle('over-here', on);
  if (!on) { setText(D.chip.lastChild, D.from ? '→ ' + (UI_PANELS.tabOf(D.from.pane)?.label || 'its tab') : ''); if (overHas(D.key)) { D.size = OVER.at.get(D.key); OVER.at.delete(D.key); overChanged(false); } return; }
  if (!overHas(D.key)) { const w = overWide(overFind(D.key), v.width), was = D.size || D.from; overPut(D.key, { x: 0, y: 0, ax: 'l', ay: 't', w: was?.w ?? w, h: was ? was.h : null }); overRaise(D.key); }
  const p = OVER.at.get(D.key), sec = OVER.els.get(D.key); overLayout(); const w = sec.offsetWidth, h = sec.offsetHeight, inX = (x, y) => [overClamp(x, 0, v.width - w), overClamp(y, 0, v.height - h)];
  const [x, y] = inX(D.x - v.left - (D.from ? D.dx : D.fx * w), D.y - v.top - D.dy); overPlace(p, ...inX(...overSnap(D.key, x, y, w, h, v.width, v.height)), w, h, v.width, v.height); overLayout();
}
// The page goes along while a card is held near its edge, until all of the view is in sight (one column: it may be far above)
function overScroll(D) {
  const page = document.scrollingElement, by = D.y < 70 ? -14 : D.y > innerHeight - 70 ? 14 : 0, v = overView().getBoundingClientRect();
  if (!by || page.scrollHeight <= innerHeight || overHas(D.key) && (by < 0 ? v.top >= 0 : v.bottom <= innerHeight)) return;
  const was = page.scrollTop; page.scrollTop += by; if (page.scrollTop !== was) overTrack();
}
function overDrop(e) {
  const D = OVER.drag; if (!D || e.pointerId !== D.id) return; const on = D.on, over = overHas(D.key); overEnd(); if (!on) return;
  OVER.clicks = false; setTimeout(() => { OVER.clicks = true; }, 0);   // (letting go isn't a click on what is under it)
  overChanged();
  if (D.from && !over) { const t = UI_PANELS.tabOf(D.from.pane); if (t) UI_PANELS.select(t.key); requestAnimationFrame(() => overFind(D.key)?.scrollIntoView({ block: 'nearest' })); }   // (put back by hand: there it is)
  else if (!D.from && !over && D.pinned) overRepin(D);
}
const overRepin = D => { if (D.key.startsWith('paneGs|')) gsPins.keep(overName(D.key)); else { CARD_PINS.set.add(D.key); CARD_PINS.save(); cardPinsDecorate(); } };
function overCancel(e) {
  const D = OVER.drag; if (!D || e?.pointerId !== undefined && e.pointerId !== D.id) return; const on = D.on; overEnd(); if (!on) return;
  if (D.from) OVER.at.set(D.key, D.from); else OVER.at.delete(D.key);
  overChanged(); if (!D.from && D.pinned) overRepin(D);
}
function overKey(e) { if (e.key === 'Escape' && OVER.drag?.on) { e.preventDefault(); e.stopPropagation(); overCancel(); } }
function overEnd() {
  const D = OVER.drag; if (!D) return; clearTimeout(D.timer); D.chip?.remove(); OVER.drag = null; document.documentElement.classList.remove('over-dragging', 'over-here');
  removeEventListener('pointermove', overMove); removeEventListener('pointerup', overDrop); removeEventListener('pointercancel', overCancel); removeEventListener('keydown', overKey, true); document.removeEventListener('touchmove', overStill, { passive: false });
}
document.addEventListener('click', e => { if (!OVER.clicks) { e.preventDefault(); e.stopPropagation(); } }, true);
// By keys, from its pin
document.addEventListener('keydown', e => {
  const d = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] }[e.key], b = d && e.altKey && e.shiftKey && e.target.closest?.('.card-pin, .gs-pin'); if (!b) return;
  e.preventDefault(); e.stopPropagation(); const key = b.closest('.card-grip').dataset.card;
  if (!overHas(key)) overPut(key); else { const B = overBox(key), k = OVER_DEF.step; if (B) { overPlace(OVER.at.get(key), overClamp(B.x + k * d[0], 0, B.W - B.w), overClamp(B.y + k * d[1], 0, B.H - B.h), B.w, B.h, B.W, B.H); overSave(); overLayout(); } }
  requestAnimationFrame(() => overFind(key)?.querySelector('.card-pin, .gs-pin')?.focus());
});

/* ── what is in sight ── */
// A picture is only drawn while it can be seen: its tab open and scrolled to it, or over the view
const OVER_SEEN = new WeakMap(), overIO = new IntersectionObserver(L => { for (const e of L) OVER_SEEN.set(e.target, e.isIntersecting); });
const overWatch = n => { overIO.observe(n); return n; }, overSeen = n => !!n?.isConnected && OVER_SEEN.get(n) === true;
