'use strict';
// Pinning cards. Every card (a section with a heading, straight in a tab's pane, in either side panel) gets a pin in
// its heading. A pinned card stays in sight under the panel's own sticky bars while the rest of the pane scrolls;
// several stack in page order. A pinned card shows at the top of its tab at once (CSS order, features.css; it stays
// where its code put it in the page), sticky under the tab's own bars. Remembered on this computer, by tab and heading.
// (The Ground tab's instruments, cards inside a card, have their own strip, gs-ui.js; it stacks with these.)
// A card's heading is also what drags it onto the 3D view (card-over.js): there its pin puts it back.
const CARD_PINS = {
  key: 'liftlab.pins',
  set: (() => { try { return new Set(JSON.parse(localStorage.getItem('liftlab.pins') || '[]')); } catch (e) { return new Set(); } })(),
  save() { try { localStorage.setItem(this.key, JSON.stringify([...this.set])); } catch (e) {} },
  bars: new Map(),   // scroller → its own sticky bars (tabs, section nav…), found again when a tab changes
};
const CARD_SCROLLERS = () => document.querySelectorAll('.work > .panel');   // (the dock's panels, however many)
const CARD_SEL = ['.work > .panel', '.work > .dock-parked'].map(s => `${s} .pane > section > h2, ${s} [role=tabpanel] > section > h2, ${s} #progControls > section > h2`).join(', ');
// A card's name: its heading's own words (not the counts and tags after them). It is remembered by them and its pane, as
// they are for a drone (robot-words.js)
const cardNameNode = h => [...h.childNodes].find(n => n.textContent.trim() && (n.nodeType === 3 || n.nodeType === 1 && !n.matches('.srcs, .src-tag, small, .card-pin')));
function cardPinKey(h) {
  const n = cardNameNode(h), pane = h.parentElement.parentElement;
  return `${pane.id || pane.className}|${n ? robotOwnText(n).trim() : h.parentElement.id}`;
}
function cardPinButton(key, on, name) {
  const b = document.createElement('button');
  b.type = 'button'; b.className = 'card-pin';
  b.innerHTML = '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M6 1.5h4l-.6 4.2 2.6 2.3v1H8.6V14L8 15l-.6-1V9H4V8l2.6-2.3z"/></svg>';
  cardPinShow(b, name, on, false);
  b.addEventListener('click', e => { e.stopPropagation(); e.preventDefault(); cardPinToggle(key); });
  return b;
}
function cardPinShow(b, name, on, over) {
  b.dataset.pin = over ? 'over' : String(on); b.dataset.card = name;
  b.setAttribute('aria-pressed', String(on || over)); b.setAttribute('aria-label', `${on || over ? 'Unpin' : 'Pin'} ${name}`);
  b.title = over ? `Unpin ${name}: back in its tab` : on ? `Unpin ${name}: it scrolls with the rest again` : `Pin ${name}: it stays in sight while this tab scrolls. Or drag it by its name onto the 3D view`;
}
function cardPinToggle(key) {
  if (overHas(key)) { overBack(key); return; }
  if (!CARD_PINS.set.delete(key)) CARD_PINS.set.add(key);
  CARD_PINS.save(); cardPinsDecorate(); cardPinsLayout(true);
}
// Every card's pin, and which cards are pinned (after any part of the page was built again)
function cardPinsDecorate() {
  let changed = false; const cards = [], grip = (h, key) => { if (h.dataset.card !== key) { h.dataset.card = key; h.classList.add('card-grip'); } };
  for (const h of document.querySelectorAll(CARD_SEL)) {
    const sec = h.parentElement, key = cardPinKey(h), over = overHas(key), on = !over && CARD_PINS.set.has(key), name = cardNameNode(h)?.textContent.trim() || sec.id;
    let b = h.querySelector(':scope > .card-pin'); grip(h, key); cards.push([key, sec]);
    if (!b) { b = cardPinButton(key, on, name); h.append(b); }
    if (b.dataset.pin !== (over ? 'over' : String(on)) || b.dataset.card !== name) cardPinShow(b, name, on, over);
    if (sec.classList.contains('card-pinned') !== on) { sec.classList.toggle('card-pinned', on); changed = true; if (!on) sec.style.removeProperty('top'); }
  }
  for (const h of document.querySelectorAll('.gs-instrument-head')) {
    const sec = h.parentElement, key = 'paneGs|' + sec.dataset.pin, name = cardNameNode(h)?.textContent.trim() || sec.dataset.pin, b = h.querySelector('.gs-pin'), over = overHas(key), on = !!sec.closest('.gs-pinned'); grip(h, key); cards.push([key, sec]);
    if (b && (b.dataset.pin !== (over ? 'over' : String(on)) || b.dataset.card !== name)) cardPinShow(b, name, on, over);
  }
  if (overDecorate(cards)) changed = true;
  if (changed) { cardPinsLayout(); document.dispatchEvent(new Event('cardpins')); }
}
// How far down each pinned card sticks: under the panel's own sticky bars, then under the pinned cards before it
const cardPinsRO = typeof ResizeObserver === 'function' ? new ResizeObserver(() => cardPinsLayout()) : null;
function cardPinsLayout(fresh) {
  for (const sc of CARD_SCROLLERS()) {
    if (fresh || !CARD_PINS.bars.has(sc)) CARD_PINS.bars.set(sc, [...sc.querySelectorAll('*')].filter(e => getComputedStyle(e).position === 'sticky' && !e.matches('.card-pinned, .gs-pinned, .tune-bar') && !e.closest('.card-over')));
    let top = 0;
    for (const e of CARD_PINS.bars.get(sc)) if (e.isConnected && e.offsetParent && !e.closest('[hidden]')) top = Math.max(top, (parseFloat(getComputedStyle(e).top) || 0) + e.offsetHeight);
    for (const sec of sc.querySelectorAll('.card-pinned, .gs-pinned:not([hidden])')) {
      if (!sec.offsetParent) continue;
      const t = top + 'px'; if (sec.style.top !== t) sec.style.top = t;
      top += sec.offsetHeight;
      if (cardPinsRO && !sec.dataset.pinWatched) { sec.dataset.pinWatched = '1'; cardPinsRO.observe(sec); }
    }
  }
}
// The page builds and rebuilds its cards as it goes: look again a frame after any change (cheap: a few dozen headings)
(() => {
  let queued = false;
  const later = () => { if (queued) return; queued = true; requestAnimationFrame(() => { queued = false; cardPinsDecorate(); }); };
  const start = () => {
    new MutationObserver(later).observe(document.body, { childList: true, subtree: true });
    document.addEventListener('click', e => { if (e.target.closest('[role=tab], .ui-tab, .section-nav a, .section-nav button')) requestAnimationFrame(() => cardPinsLayout(true)); }, true);
    window.addEventListener('resize', () => cardPinsLayout(true));
    document.addEventListener('robotkind', later);
    document.addEventListener('docklayout', () => requestAnimationFrame(() => cardPinsLayout(true)));
    cardPinsDecorate(); cardPinsLayout(true);
  };
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', start); else start();
})();
