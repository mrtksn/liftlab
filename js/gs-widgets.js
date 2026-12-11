'use strict';
// Data displays for received telemetry: small widgets the ground station is built from (and any panel may use).
// Each one is { el, set(…), age(now) }: set gives it a value and the time it was received; age(now) greys it out
// when the value is getting old (over 1.5 s) and blanks it when it's stale (over 5 s), so a link that has gone quiet
// can't pass for a drone that holds still.
const GSW = (() => {
  const mk = (tag, cls, txt) => { const e = document.createElement(tag); if (cls) e.className = cls; if (txt != null) e.textContent = txt; return e; };
  const txt = (n, s) => { if (n.textContent !== s) n.textContent = s; };   // (only what changed: a reading stays selectable)
  const tok = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const staleness = (el, t, now) => { const a = t == null ? Infinity : now - t; el.classList.toggle('w-old', a > 1.5 && a <= 5); el.classList.toggle('w-stale', a > 5); return a; };
  const fit = cv => {   // a canvas at the device's pixel ratio, sized by its CSS box
    const dpr = Math.min(window.devicePixelRatio || 1, 2), W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
    const c = cv.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, W, H); return { c, W, H };
  };

  // A number with its label and unit. opts: { unit, dp, fmt(v) → text, tone(v) → '' | 'good' | 'warn' | 'bad' }
  function value(label, opts = {}) {
    const el = mk('div', 'w-value' + (opts.text ? ' w-text' : '')), v = mk('span', 'w-num', '—'), u = mk('span', 'w-unit', opts.unit || '');
    el.append(mk('span', 'w-label', label), mk('span', 'w-read', null)); el.lastChild.append(v, u);
    let t = null, last = null;
    return {
      el,
      set(x, at) { last = x; t = at; txt(v, x == null || !isFinite(x) && typeof x === 'number' ? '—' : opts.fmt ? opts.fmt(x) : (+x).toFixed(opts.dp ?? 1)); el.dataset.tone = opts.tone ? opts.tone(x) : ''; },
      age(now) { if (staleness(el, t, now) > 5) txt(v, '—'); else if (last != null && opts.fmt) txt(v, opts.fmt(last)); },
    };
  }
  // A horizontal bar: opts { min, max, unit, dp, tone(v) }
  function bar(label, opts = {}) {
    const el = mk('div', 'w-bar'), fill = mk('i'), num = mk('span', 'w-num', '—'), track = mk('span', 'w-track');
    track.append(fill); el.append(mk('span', 'w-label', label), track, num);
    let t = null; const lo = opts.min ?? 0, hi = opts.max ?? 1;
    return {
      el,
      set(x, at) { t = at; const f = clamp((x - lo) / (hi - lo), 0, 1); fill.style.width = (f * 100).toFixed(1) + '%'; txt(num, opts.fmt ? opts.fmt(x) : `${(+x).toFixed(opts.dp ?? 0)}${opts.unit || ''}`); el.dataset.tone = opts.tone ? opts.tone(x) : ''; },
      age(now) { if (staleness(el, t, now) > 5) { txt(num, '—'); fill.style.width = '0'; } },
    };
  }
  // A word in a pill (the flight mode).
  function badge() {
    const el = mk('span', 'w-badge', '—'); let t = null;
    return { el, set(text, at, tone) { t = at; txt(el, text); el.dataset.tone = tone || ''; }, age(now) { if (staleness(el, t, now) > 5) txt(el, 'NO DATA'); } };
  }
  // The attitude, round as on a panel: the ball (sky and ground) turns and slides with roll and pitch behind the
  // fixed aircraft symbol; the rim carries the bank scale, the ball's pointer reads it. No words on it: its
  // aria-label says it (bank, nose, heading).
  function horizon() {
    const el = mk('div', 'w-horizon'), cv = mk('canvas');
    cv.setAttribute('role', 'img'); cv.setAttribute('aria-label', 'No attitude'); el.append(cv);
    let a = null, t = null, stale = false;
    const draw = () => {
      const { c, W, H } = fit(cv); if (!W) return;
      const cx = W / 2, cy = H / 2, R = Math.min(W, H) / 2 - 1, r = R - 13;   // the rim, the ball inside it
      const sky = stale ? tok('--panel-2') : tok('--accent-soft'), ground = stale ? tok('--line') : tok('--warn-soft');
      const ink = tok('--ink'), muted = tok('--muted'), mark = tok('--bad'), rim = tok('--panel'), edge = tok('--line-strong');
      const roll = a && !stale ? a.roll : 0, pitch = a && !stale ? a.pitch : 0, ppr = r / 0.7;   // pixels per radian of pitch (±40° fills the ball)
      // the rim and its bank scale (0, 10, 20, 30, 45, 60° each way), fixed
      c.fillStyle = rim; c.beginPath(); c.arc(cx, cy, R, 0, 2 * Math.PI); c.fill();
      c.strokeStyle = edge; c.lineWidth = 1; c.stroke();
      c.strokeStyle = muted; c.lineCap = 'round';
      for (const d of [-60, -45, -30, -20, -10, 10, 20, 30, 45, 60]) {
        const q = -Math.PI / 2 + d * D2R, long = d % 30 === 0, r0 = r + 2, r1 = r + (long ? 11 : 7);
        c.lineWidth = long ? 2 : 1.25; c.beginPath(); c.moveTo(cx + r0 * Math.cos(q), cy + r0 * Math.sin(q)); c.lineTo(cx + r1 * Math.cos(q), cy + r1 * Math.sin(q)); c.stroke();
      }
      c.fillStyle = ink; c.beginPath(); c.moveTo(cx, cy - r - 2); c.lineTo(cx - 5, cy - R + 1); c.lineTo(cx + 5, cy - R + 1); c.closePath(); c.fill();   // (wings level: here)
      // the ball. In the flight control's X-forward, Y-left, Z-up axes, positive roll banks right and positive pitch
      // lowers the nose; the horizon moves the other way from the aircraft, whose symbol stays put.
      c.save(); c.beginPath(); c.arc(cx, cy, r, 0, 2 * Math.PI); c.clip();
      c.translate(cx, cy); c.rotate(-roll);
      c.save(); c.translate(0, -pitch * ppr);
      c.fillStyle = sky; c.fillRect(-2 * R, -4 * R, 4 * R, 4 * R); c.fillStyle = ground; c.fillRect(-2 * R, 0, 4 * R, 4 * R);
      c.strokeStyle = ink; c.lineWidth = 1.5; c.beginPath(); c.moveTo(-2 * R, 0); c.lineTo(2 * R, 0); c.stroke();
      c.strokeStyle = muted; c.lineWidth = 1;
      for (let d = -40; d <= 40; d += 10) if (d) { const y = -d * D2R * ppr, w = d % 20 ? r * 0.12 : r * 0.24; c.beginPath(); c.moveTo(-w, y); c.lineTo(w, y); c.stroke(); }
      c.restore();
      c.fillStyle = ink; c.beginPath(); c.moveTo(0, -r + 1); c.lineTo(-5, -r + 10); c.lineTo(5, -r + 10); c.closePath(); c.fill();   // the bank pointer, with the ball
      c.restore();
      c.strokeStyle = edge; c.lineWidth = 1; c.beginPath(); c.arc(cx, cy, r, 0, 2 * Math.PI); c.stroke();
      // the aircraft, fixed
      const w = r * 0.42;
      c.strokeStyle = mark; c.lineWidth = 3; c.lineCap = 'round'; c.lineJoin = 'round';
      c.beginPath(); c.moveTo(cx - w, cy); c.lineTo(cx - w * 0.3, cy); c.lineTo(cx - w * 0.15, cy + 6); c.moveTo(cx + w, cy); c.lineTo(cx + w * 0.3, cy); c.lineTo(cx + w * 0.15, cy + 6); c.stroke();
      c.fillStyle = mark; c.beginPath(); c.arc(cx, cy, 3, 0, 2 * Math.PI); c.fill();
      let label = 'No attitude';
      if (a && !stale) {
        const bankDeg = Math.round(Math.abs(a.roll) * R2D), noseDeg = Math.round(Math.abs(a.pitch) * R2D);
        const bank = bankDeg ? `Bank ${a.roll < 0 ? 'left' : 'right'} ${bankDeg}°` : 'Wings level';
        const nose = noseDeg ? `Nose ${a.pitch < 0 ? 'up' : 'down'} ${noseDeg}°` : 'Nose level';
        const heading = Number.isFinite(a.yaw) ? `${String((Math.round(-a.yaw * R2D) % 360 + 360) % 360).padStart(3, '0')}°` : '';   // yaw increases toward west
        label = `${bank}. ${nose}${heading ? '. Heading ' + heading : ''}`;
      }
      if (cv.getAttribute('aria-label') !== label) cv.setAttribute('aria-label', label);
    };
    return { el, set(att, at) { a = att; t = at; draw(); }, age(now) { const s = staleness(el, t, now) > 5; if (s !== stale) { stale = s; draw(); } }, draw };
  }
  // Height on a tape: the scale slides behind a fixed pointer that carries the one number; an arrow from it is
  // the climb (where it will be in 2 s), and the ground below shows when a rangefinder sees it.
  function tape() {
    const el = mk('div', 'w-tape'), cv = mk('canvas');
    cv.setAttribute('role', 'img'); cv.setAttribute('aria-label', 'No height'); el.append(cv);
    let h = null, th = null, vz = null, tv = null, rg = null, tr = null, now = 0;
    const fresh = at => at != null && now - at <= 5;
    const draw = () => {
      const { c, W, H } = fit(cv); if (!W) return false;
      const ok = h != null && fresh(th), ink = tok('--ink'), muted = tok('--muted'), edge = tok('--line-strong');
      const span = 4, k = (H - 8) / span, mid = H / 2, x0 = 30, hv = ok ? h : 0, Y = v => mid - (v - hv) * k;   // 4 m tall
      c.fillStyle = tok('--panel'); c.strokeStyle = edge; c.lineWidth = 1;
      c.beginPath(); c.roundRect(x0, 0.5, W - x0 - 0.5, H - 1, 6); c.fill(); c.stroke();
      if (ok && rg != null && fresh(tr)) {   // the ground under it, from the rangefinder
        const yg = Y(hv - rg); if (yg < H) { c.fillStyle = tok('--warn-soft'); c.fillRect(x0 + 1, Math.max(1, yg), W - x0 - 2, H - 1 - Math.max(1, yg)); c.strokeStyle = tok('--warn'); c.lineWidth = 1.5; c.beginPath(); c.moveTo(x0 + 1, yg); c.lineTo(W - 1, yg); c.stroke(); }
      }
      c.save(); c.beginPath(); c.rect(x0, 1, W - x0, H - 2); c.clip();
      c.strokeStyle = muted; c.fillStyle = muted; c.font = '10px ' + tok('--f-mono'); c.textAlign = 'right'; c.textBaseline = 'middle';
      for (let v = Math.ceil((hv - span) * 2) / 2; v <= hv + span; v += 0.5) {
        const y = Y(v), whole = Math.abs(v - Math.round(v)) < 1e-6; c.lineWidth = 1;
        c.beginPath(); c.moveTo(W - 1, y); c.lineTo(W - (whole ? 12 : 7), y); c.stroke();
        if (whole) c.fillText(String(Math.round(v)), W - 15, y);
      }
      c.restore();
      if (ok && vz != null && fresh(tv) && Math.abs(vz) > 0.05) {   // the climb: where it'll be in 2 s
        const y1 = clamp(Y(hv + 2 * vz), 4, H - 4), col = tok('--accent'), dir = Math.sign(mid - y1);
        c.strokeStyle = col; c.fillStyle = col; c.lineWidth = 3; c.beginPath(); c.moveTo(x0 + 6, mid); c.lineTo(x0 + 6, y1 + 5 * dir); c.stroke();
        c.beginPath(); c.moveTo(x0 + 6, y1); c.lineTo(x0 + 1, y1 + 7 * dir); c.lineTo(x0 + 11, y1 + 7 * dir); c.closePath(); c.fill();
      }
      // the pointer, with the height
      c.fillStyle = ok ? ink : muted; c.beginPath(); c.moveTo(0.5, mid - 11); c.lineTo(x0 + 8, mid - 11); c.lineTo(x0 + 16, mid); c.lineTo(x0 + 8, mid + 11); c.lineTo(0.5, mid + 11); c.closePath(); c.fill();
      c.fillStyle = tok('--panel'); c.font = '600 12px ' + tok('--f-mono'); c.textAlign = 'center'; c.textBaseline = 'middle';
      c.fillText(ok ? (Math.abs(h) < 10 ? h.toFixed(1) : String(Math.round(h))) : '—', (x0 + 8) / 2, mid + 0.5);
      const label = ok ? `Height ${h.toFixed(1)} m${vz != null && fresh(tv) ? `, climbing ${vz.toFixed(1)} m/s` : ''}${rg != null && fresh(tr) ? `, ${rg.toFixed(2)} m above the ground` : ''}` : 'No height';
      if (cv.getAttribute('aria-label') !== label) cv.setAttribute('aria-label', label);
      return true;
    };
    let drawn = '';
    return {
      el,
      height(v, at) { h = v; th = at; },
      climb(v, at) { vz = v; tv = at; },
      range(v, at) { rg = v; tr = at; },
      age(t) { now = t; staleness(el, th, t); const key = [h, vz, rg, fresh(th), fresh(tv), fresh(tr)].join(); if (key !== drawn && draw()) drawn = key; },
      draw,
    };
  }
  // A map seen from above: the track, home, the target and the drone, scaled to fit.
  function map() {
    const el = mk('div', 'w-map'), cv = mk('canvas'); el.append(cv);
    let s = { track: [], pos: null, target: null, heading: 0 }, t = null;
    const draw = () => {
      const { c, W, H } = fit(cv); if (!W) return;
      const pts = [[0, 0], ...s.track, ...(s.pos ? [s.pos] : []), ...(s.target ? [s.target] : [])];
      let span = 4; for (const p of pts) span = Math.max(span, Math.abs(p[0]) * 2.4, Math.abs(p[1]) * 2.4);
      const k = Math.min(W, H) / span, X = p => W / 2 - p[1] * k, Y = p => H / 2 - p[0] * k;   // x north up, y west left
      c.strokeStyle = tok('--grid'); c.lineWidth = 1; const g = span > 40 ? 10 : span > 12 ? 5 : 1;
      for (let v = -Math.ceil(span / g) * g; v <= span; v += g) { c.beginPath(); c.moveTo(X([0, v]), 0); c.lineTo(X([0, v]), H); c.moveTo(0, Y([v, 0])); c.lineTo(W, Y([v, 0])); c.stroke(); }
      c.strokeStyle = tok('--accent'); c.lineWidth = 1.5; c.beginPath(); s.track.forEach((p, i) => i ? c.lineTo(X(p), Y(p)) : c.moveTo(X(p), Y(p))); c.stroke();
      c.strokeStyle = tok('--good'); c.lineWidth = 2; c.beginPath(); c.arc(X([0, 0]), Y([0, 0]), 6, 0, 7); c.stroke();
      c.fillStyle = tok('--good'); c.font = '600 10px ' + tok('--f-mono'); c.fillText('H', X([0, 0]) - 3, Y([0, 0]) + 3.5);
      if (s.target) { c.strokeStyle = tok('--warn'); c.lineWidth = 1.5; const x = X(s.target), y = Y(s.target); c.beginPath(); c.moveTo(x - 5, y - 5); c.lineTo(x + 5, y + 5); c.moveTo(x + 5, y - 5); c.lineTo(x - 5, y + 5); c.stroke(); }
      if (s.pos) {
        const x = X(s.pos), y = Y(s.pos), h = s.heading;
        c.fillStyle = tok('--ink'); c.beginPath(); c.moveTo(x - Math.sin(h) * 9, y - Math.cos(h) * 9);
        c.lineTo(x + Math.sin(h + 2.5) * 6, y + Math.cos(h + 2.5) * 6); c.lineTo(x + Math.sin(h - 2.5) * 6, y + Math.cos(h - 2.5) * 6); c.closePath(); c.fill();
      }
      c.fillStyle = tok('--muted'); c.font = '10px ' + tok('--f-mono'); c.textAlign = 'right'; c.fillText(`grid ${g} m`, W - 6, H - 6); c.textAlign = 'left';
    };
    return { el, set(st, at) { s = st; t = at; draw(); }, age(now) { staleness(el, t, now); }, draw };
  }
  // Several bars side by side (motor throttles).
  function columns(label) {
    const el = mk('div', 'w-cols'), row = mk('div', 'w-colrow'); el.append(mk('span', 'w-label', label), row);
    let t = null, cells = [];
    return {
      el,
      set(vals, at, names, marks) {
        t = at;
        if (cells.length !== vals.length) { row.textContent = ''; cells = vals.map((v, i) => { const w = mk('span', 'w-colwrap'), c = mk('span', 'w-col'), f = mk('i'), n = mk('em', null, names ? names[i] : String(i + 1)); c.append(f); w.append(c, n); row.append(w); return { f, c }; }); }
        vals.forEach((v, i) => { const known = Number.isFinite(v); cells[i].f.style.height = known ? (clamp(v, 0, 1) * 100).toFixed(0) + '%' : '0%'; cells[i].c.title = `${names ? names[i] : 'motor ' + (i + 1)}: ${known ? Math.round(v * 100) + '%' : '—'}`;
          const mk2 = marks && marks[i]; cells[i].c.dataset.tone = mk2 == null ? '' : mk2 < 0 ? 'bad' : mk2 < 0.97 ? 'warn' : ''; });
      },
      age(now) { staleness(el, t, now); },
    };
  }
  // A log of messages, newest first; sev as MAVLink (≤3 bad, 4 warn).
  function log(max = 30) {
    const el = mk('ol', 'w-log'); let shown = '';
    return {
      el,
      set(items) {
        const key = items.length + ':' + (items[0] ? items[0].t + items[0].text : ''); if (key === shown) return; shown = key;
        el.textContent = '';
        for (const m of items.slice(0, max)) { const li = mk('li'); li.dataset.tone = m.sev <= 3 ? 'bad' : m.sev === 4 ? 'warn' : ''; li.append(mk('b', null, m.t.toFixed(1) + ' s'), document.createTextNode(' ' + m.text)); el.append(li); }
        if (!items.length) el.append(mk('li', 'muted', 'Nothing yet.'));
      },
      age() {},
    };
  }
  // A short line chart of the last n values: push one, or set them all (a history kept elsewhere).
  function sparkline(label, opts = {}) {
    const el = mk('div', 'w-spark'), cv = mk('canvas'), num = mk('span', 'w-num', '—'); el.append(mk('span', 'w-label', label), cv, num);
    let vals = [], t = null;
    const draw = () => {
      const v = vals[vals.length - 1]; if (v == null) return; txt(num, opts.fmt ? opts.fmt(v) : v.toFixed(opts.dp ?? 0));
      const { c, W, H } = fit(cv); if (!W) return;
      const val = x => typeof x === 'function' ? x() : x, lo = val(opts.min) ?? Math.min(...vals), hi = val(opts.max) ?? Math.max(...vals, lo + 1e-6);
      c.strokeStyle = tok('--accent'); c.lineWidth = 1.5; c.beginPath();
      vals.forEach((x, i) => { const px = i / Math.max(1, (opts.n || 60) - 1) * W, py = H - 2 - clamp((x - lo) / (hi - lo || 1), 0, 1) * (H - 4); i ? c.lineTo(px, py) : c.moveTo(px, py); }); c.stroke();
    };
    return {
      el,
      push(v, at) { t = at; vals.push(v); if (vals.length > (opts.n || 60)) vals.shift(); draw(); },
      set(list, at) { t = at; vals = list.slice(-(opts.n || 60)); draw(); },
      age(now) { if (staleness(el, t, now) > 5) txt(num, '—'); },
    };
  }
  return { value, bar, badge, horizon, tape, map, columns, log, sparkline };
})();
