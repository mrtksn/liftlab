'use strict';
// The side panels' widths: a grip in the gap beside each (the airframe on the left, the readouts on the right). Drag it
// to make the panel wider or narrower (the 3D view takes what's left); arrow keys move it too; a double-click puts it
// back to its usual width. The widths are kept in this browser (--left-w, --right-w on .work).
(() => {
  const work = document.querySelector('.work'), left = document.getElementById('airframe'), right = document.getElementById('telemetry');
  if (!work || !left || !right) return;
  const KEY = 'liftlab.sideW', MIN = 240, VIEW_MIN = 320;
  const store = { get() { try { return JSON.parse(localStorage.getItem(KEY)) || {}; } catch (e) { return {}; } },
    set(v) { try { localStorage.setItem(KEY, JSON.stringify(v)); } catch (e) {} } };
  const sides = [
    { side: 'left', panel: left, prop: '--left-w', label: 'Resize the airframe panel' },
    { side: 'right', panel: right, prop: '--right-w', label: 'Resize the readouts panel' },
  ];
  // The widest a panel may be: the 3D view keeps at least VIEW_MIN beside the other panel.
  const gap = () => parseFloat(getComputedStyle(work).columnGap) || 0;
  const maxFor = S => { const other = sides.find(o => o !== S).panel; return Math.max(MIN, work.clientWidth - other.offsetWidth - 2 * gap() - VIEW_MIN); };
  const apply = (S, w) => {
    if (w == null) { work.style.removeProperty(S.prop); return; }
    work.style.setProperty(S.prop, Math.round(Math.min(Math.max(w, MIN), maxFor(S))) + 'px');
  };
  const save = () => { const v = {}; for (const S of sides) { const w = work.style.getPropertyValue(S.prop); if (w) v[S.side] = parseFloat(w); } store.set(v); };
  // three columns side by side (not the narrow layout, the world view or a part import): the grips sit in the gaps
  const sideBySide = () => getComputedStyle(work).gridTemplateColumns.split(' ').length >= 3 && left.offsetWidth > 0 && right.offsetWidth > 0;
  const place = () => {
    const on = sideBySide(), wr = work.getBoundingClientRect(), g = gap();
    for (const S of sides) {
      S.grip.hidden = !on; if (!on) continue;
      const r = S.panel.getBoundingClientRect();
      S.grip.style.left = ((S.side === 'left' ? r.right : r.left - g) - wr.left) + 'px';
      S.grip.setAttribute('aria-valuenow', String(Math.round(S.panel.offsetWidth)));
      S.grip.setAttribute('aria-valuemax', String(Math.round(maxFor(S))));
    }
  };
  for (const S of sides) {
    const grip = S.grip = document.createElement('div');
    Object.assign(grip, { className: 'side-grip', tabIndex: 0, title: 'Drag to resize · double-click: the usual width' });
    grip.setAttribute('role', 'separator'); grip.setAttribute('aria-orientation', 'vertical');
    grip.setAttribute('aria-label', S.label); grip.setAttribute('aria-valuemin', String(MIN)); grip.dataset.side = S.side;
    let drag = null;
    grip.addEventListener('pointerdown', e => {
      if (e.button !== 0) return;
      e.preventDefault(); grip.setPointerCapture(e.pointerId);
      drag = { x: e.clientX, w: S.panel.offsetWidth };
      grip.classList.add('is-dragging'); document.documentElement.classList.add('side-resizing');
    });
    grip.addEventListener('pointermove', e => {
      if (!drag) return;
      const dx = e.clientX - drag.x;
      apply(S, drag.w + (S.side === 'left' ? dx : -dx)); place();
    });
    const end = () => { if (!drag) return; drag = null; grip.classList.remove('is-dragging'); document.documentElement.classList.remove('side-resizing'); save(); };
    grip.addEventListener('pointerup', end); grip.addEventListener('pointercancel', end); grip.addEventListener('lostpointercapture', end);
    grip.addEventListener('dblclick', () => { apply(S, null); save(); requestAnimationFrame(place); });
    grip.addEventListener('keydown', e => {
      const step = e.shiftKey ? 64 : 16, k = e.key;
      let d = k === 'ArrowLeft' ? -step : k === 'ArrowRight' ? step : 0;
      if (k === 'Home' || k === 'End') { apply(S, k === 'Home' ? MIN : maxFor(S)); save(); place(); e.preventDefault(); return; }
      if (!d) return; e.preventDefault();
      apply(S, S.panel.offsetWidth + (S.side === 'left' ? d : -d)); save(); place();
    });
    work.append(grip);
  }
  const saved = store.get();
  for (const S of sides) if (saved[S.side]) work.style.setProperty(S.prop, saved[S.side] + 'px');
  // The window resized: each panel as wide as it was set, as far as the view's room allows (narrower for now, and back
  // when the window grows again). Twice: each one's room depends on the other.
  const fit = () => {
    if (sideBySide()) { const v = store.get(); for (let k = 0; k < 2; k++) for (const S of sides) if (v[S.side]) apply(S, v[S.side]); }
    place();
  };
  new ResizeObserver(fit).observe(work);
  new ResizeObserver(place).observe(left); new ResizeObserver(place).observe(right);
  new MutationObserver(place).observe(work, { attributes: true, attributeFilter: ['class'] });
  requestAnimationFrame(place);
})();
