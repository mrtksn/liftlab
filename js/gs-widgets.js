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

  // A word in a pill (the flight mode).
  function badge() {
    const el = mk('span', 'w-badge ui-chip', '—'); let t = null;
    return { el, set(text, at, tone) { t = at; txt(el, text); el.dataset.tone = tone || ''; }, age(now) { if (staleness(el, t, now) > 5) txt(el, 'NO DATA'); } };
  }
  // The attitude, round as on a panel: the ball (sky and ground) turns and slides with roll and pitch behind the
  // fixed aircraft symbol; the rim carries the bank scale, the ball's pointer reads it. No words on it: its
  // aria-label says it (bank, nose, heading). goal(): the attitude the program asks for, as an outlined aircraft where the
  // drone's is to be: on it, only its wing tips show.
  function horizon() {
    const el = mk('div', 'w-horizon'), cv = mk('canvas');
    cv.setAttribute('role', 'img'); cv.setAttribute('aria-label', 'No attitude'); el.append(cv);
    let a = null, t = null, stale = false, want = null, wt = null, wantOld = false;
    const wings = (c, w) => { c.beginPath(); c.moveTo(-w, 0); c.lineTo(-w * 0.3, 0); c.lineTo(-w * 0.15, 6); c.moveTo(w, 0); c.lineTo(w * 0.3, 0); c.lineTo(w * 0.15, 6); c.stroke(); };
    const draw = () => {
      const { c, W, H } = fit(cv); if (!W) return;
      const cx = W / 2, cy = H / 2, R = Math.min(W, H) / 2 - 1, r = R - 13;   // the rim, the ball inside it
      const sky = stale ? tok('--panel-2') : tok('--sky'), ground = stale ? tok('--line') : tok('--ground');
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
      if (a && !stale && want && !wantOld) { c.save(); c.translate(0, want.pitch * ppr); c.rotate(want.roll); c.strokeStyle = tok('--goal'); c.lineWidth = 2.5; c.lineCap = 'round'; c.lineJoin = 'round'; wings(c, r * 0.58); c.beginPath(); c.arc(0, 0, 6, 0, 2 * Math.PI); c.stroke(); c.restore(); }
      c.restore();
      c.fillStyle = ink; c.beginPath(); c.moveTo(0, -r + 1); c.lineTo(-5, -r + 10); c.lineTo(5, -r + 10); c.closePath(); c.fill();   // the bank pointer, with the ball
      c.restore();
      c.strokeStyle = edge; c.lineWidth = 1; c.beginPath(); c.arc(cx, cy, r, 0, 2 * Math.PI); c.stroke();
      // the aircraft, fixed
      const w = r * 0.42;
      c.strokeStyle = mark; c.lineWidth = 3; c.lineCap = 'round'; c.lineJoin = 'round';
      c.save(); c.translate(cx, cy); wings(c, w); c.restore();
      c.fillStyle = mark; c.beginPath(); c.arc(cx, cy, 3, 0, 2 * Math.PI); c.fill();
      let label = 'No attitude';
      if (a && !stale) {
        const bankDeg = Math.round(Math.abs(a.roll) * R2D), noseDeg = Math.round(Math.abs(a.pitch) * R2D);
        const bank = bankDeg ? `Bank ${a.roll < 0 ? 'left' : 'right'} ${bankDeg}°` : 'Wings level';
        const nose = noseDeg ? `Nose ${a.pitch < 0 ? 'up' : 'down'} ${noseDeg}°` : 'Nose level';
        const heading = Number.isFinite(a.yaw) ? `${String((Math.round(-a.yaw * R2D) % 360 + 360) % 360).padStart(3, '0')}°` : '';   // yaw increases toward west
        label = `${bank}. ${nose}${heading ? '. Heading ' + heading : ''}`;
        if (want && !wantOld) label += `. Target: roll ${Math.round(want.roll * R2D) || 0}°, pitch ${Math.round(want.pitch * R2D) || 0}°`;
      }
      if (cv.getAttribute('aria-label') !== label) cv.setAttribute('aria-label', label);
    };
    return { el, goal(g, at) { want = g; wt = at; },   // (before set, which draws)
      set(att, at) { a = att; t = at; draw(); }, age(now) { const s = staleness(el, t, now) > 5, o = !(wt != null && now - wt <= 1.5); if (s !== stale || o !== wantOld) { stale = s; wantOld = o; draw(); } }, draw };
  }
  // Height on a tape: the scale slides behind a fixed pointer that carries the one number; an arrow from it is
  // the climb (where it will be in 2 s), and the ground below shows when a rangefinder sees it. goal(): how far up from
  // here the program wants it, a line across (at the tape's end when it's further).
  function tape() {
    const el = mk('div', 'w-tape'), cv = mk('canvas');
    cv.setAttribute('role', 'img'); cv.setAttribute('aria-label', 'No height'); el.append(cv);
    let h = null, th = null, vz = null, tv = null, rg = null, tr = null, up = null, tu = null, now = 0;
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
        const y1 = clamp(Y(hv + 2 * vz), 4, H - 4), col = tok('--mark'), dir = Math.sign(mid - y1);
        c.strokeStyle = col; c.fillStyle = col; c.lineWidth = 3; c.beginPath(); c.moveTo(x0 + 6, mid); c.lineTo(x0 + 6, y1 + 5 * dir); c.stroke();
        c.beginPath(); c.moveTo(x0 + 6, y1); c.lineTo(x0 + 1, y1 + 7 * dir); c.lineTo(x0 + 11, y1 + 7 * dir); c.closePath(); c.fill();
      }
      const goal = ok && up != null && fresh(tu);
      if (goal) {
        const y = clamp(Y(hv + up), 5, H - 5), col = tok('--goal'); c.strokeStyle = c.fillStyle = col; c.lineWidth = 2.5;
        c.beginPath(); c.moveTo(x0 + 2, y); c.lineTo(W - 2, y); c.stroke(); c.beginPath(); c.moveTo(W - 9, y); c.lineTo(W - 1, y - 5); c.lineTo(W - 1, y + 5); c.closePath(); c.fill();
      }
      // the pointer, with the height
      c.fillStyle = ok ? ink : muted; c.beginPath(); c.moveTo(0.5, mid - 11); c.lineTo(x0 + 8, mid - 11); c.lineTo(x0 + 16, mid); c.lineTo(x0 + 8, mid + 11); c.lineTo(0.5, mid + 11); c.closePath(); c.fill();
      c.fillStyle = tok('--panel'); c.font = '600 12px ' + tok('--f-mono'); c.textAlign = 'center'; c.textBaseline = 'middle';
      c.fillText(ok ? (Math.abs(h) < 10 ? h.toFixed(1) : String(Math.round(h))) : '—', (x0 + 8) / 2, mid + 0.5);
      const label = ok ? `Height ${h.toFixed(1)} m${vz != null && fresh(tv) ? `, climbing ${vz.toFixed(1)} m/s` : ''}${rg != null && fresh(tr) ? `, ${rg.toFixed(2)} m above the ground` : ''}${goal ? `, target ${Math.abs(up).toFixed(2)} m ${up < 0 ? 'below' : 'above'}` : ''}` : 'No height';
      if (cv.getAttribute('aria-label') !== label) cv.setAttribute('aria-label', label);
      return true;
    };
    let drawn = '';
    return {
      el,
      height(v, at) { h = v; th = at; },
      climb(v, at) { vz = v; tv = at; },
      range(v, at) { rg = v; tr = at; },
      goal(v, at) { up = v; tu = at; },
      age(t) { now = t; staleness(el, th, t); const key = [h, vz, rg, up, fresh(th), fresh(tv), fresh(tr), fresh(tu)].join(); if (key !== drawn && draw()) drawn = key; },
      draw,
    };
  }
  // The place it holds, from above, its nose up: the target in the middle, the drone where it thinks it is, the way it
  // came (trail, newest last), and an arrow to where its speed takes it in 2 s (as the tape's). The outer mark is the
  // heading it wants. The rings are sized to fit. g: { place: { forward, left }, speed, turn [deg, + right] }, or null: it
  // holds no place, so there is nothing to draw but the rings. P: the space around it (space.js), or null: the floor it has
  // seen, coloured by its height from where it lifted off; with no place held, the drone is in the middle. F: that floor as its
  // camera's pictures were stitched (floor-match.js), or null.
  // The floor's colour by its height from where it lifted off: level grey, higher warm, lower cool, stronger the further
  const floorInks = () => {   // (solid: squares overlap by a hair; the theme's colours read once a drawing)
    const on = tok('--panel-2'), C = { level: tok('--muted'), up: tok('--warn'), down: tok('--mark') };
    const mix = (k, a) => `color-mix(in srgb, ${C[k]} ${Math.round(100 * a)}%, ${on})`;
    return z => Math.abs(z) < 0.06 ? mix('level', 0.24) : mix(z > 0 ? 'up' : 'down', 0.3 + 0.5 * Math.min(1, Math.abs(z) / 0.8));
  };
  // A tile of the stitched floor as a picture, its grey stretched so the whole is about mid-grey; kept until it changes
  function floorTint(F) { let a = 0, n = 0; for (const T of F.T.values()) for (let k = 0; k < T.n.length; k += 5) if (T.n[k]) { a += T.g[k]; n++; } return n ? 120 / Math.max(20, a / n) : 1; }
  function floorPicture(T, tint) {
    if (T.cv && !T.dirty && Math.abs(T.tint / tint - 1) < 0.08) return T.cv;
    const N = FLOOR.tile, cv = T.cv || (T.cv = mk('canvas')), g = (cv.width = cv.height = N, cv.getContext('2d')), im = g.createImageData(N, N);
    for (let k = 0; k < N * N; k++) if (T.n[k]) { im.data[4 * k] = im.data[4 * k + 1] = im.data[4 * k + 2] = Math.min(255, T.g[k] * tint); im.data[4 * k + 3] = 255; }
    g.putImageData(im, 0, 0); T.dirty = false; T.tint = tint; return cv;
  }
  const SPANS = [0.25, 0.5, 1, 2, 5, 10, 20, 50];
  function spot() {
    const el = mk('div', 'w-spot'), cv = mk('canvas');
    cv.setAttribute('role', 'img'); cv.setAttribute('aria-label', 'No position'); el.append(cv);
    let g = null, trail = [], t = null, stale = false, P = null, F = null;
    const draw = () => {
      const { c, W, H } = fit(cv); if (!W) return;
      const A = !stale && P && P.at, held = !!(g && g.place), here = held ? g.place : { forward: 0, left: 0 };
      const cx = W / 2, cy = H / 2, R = Math.min(W, H) / 2 - 1, r = R - 13, on = g && (held || A) && !stale;
      const ink = tok('--ink'), muted = tok('--muted'), edge = tok('--line-strong'), goal = tok('--goal'), mark = tok('--bad');
      const far = on ? Math.max(A ? 0.85 : 0, Math.hypot(here.forward, here.left), ...trail.map(p => Math.hypot(p[0], p[1]))) : 0;
      const span = SPANS.find(s => far <= 0.9 * s) ?? SPANS[SPANS.length - 1], k = r / span, at = (f, l) => [cx - l * k, cy - f * k];
      c.lineJoin = c.lineCap = 'round';
      c.fillStyle = tok('--panel'); c.strokeStyle = edge; c.lineWidth = 1; c.beginPath(); c.arc(cx, cy, R, 0, 2 * Math.PI); c.fill(); c.stroke();
      c.fillStyle = tok('--panel-2'); c.beginPath(); c.arc(cx, cy, r, 0, 2 * Math.PI); c.fill(); c.stroke();
      if (A) {   // the floor
        const cs = Math.cos(A.yaw), sn = Math.sin(A.yaw), w = SPACE.cell * k, ink = floorInks(); c.save(); c.beginPath(); c.arc(cx, cy, r, 0, 2 * Math.PI); c.clip();
        const squares = over => { for (const o of P.cells.values()) {
          if (over && Math.abs(o.z) < 0.06) continue;   // (over the picture: only what isn't level)
          const dx = (o.i + 0.5) * SPACE.cell - A.x, dy = (o.j + 0.5) * SPACE.cell - A.y, [x, y] = at(here.forward + cs * dx + sn * dy, here.left - sn * dx + cs * dy);
          if (Math.hypot(x - cx, y - cy) > r + w) continue;
          c.save(); c.translate(x, y); c.rotate(A.yaw); c.fillStyle = ink(o.z); c.fillRect(-w / 2 - 0.5, -w / 2 - 0.5, w + 1, w + 1); c.restore();
        } };
        squares(false);
        if (F && F.T.size) {
          const q = FLOOR.cell, N = FLOOR.tile, tint = floorTint(F), [fx, fy] = floorPlace(F, A.x, A.y), cs = Math.cos(A.yaw + F.yaw), sn = Math.sin(A.yaw + F.yaw); c.save();
          c.transform(k * sn * q, -k * cs * q, -k * cs * q, -k * sn * q, cx - k * (here.left + sn * fx - cs * fy), cy - k * (here.forward - cs * fx - sn * fy));
          for (const T of F.T.values()) c.drawImage(floorPicture(T, tint), T.a * N, T.b * N, N + 0.3, N + 0.3);
          c.restore(); c.globalAlpha = 0.4; squares(true); c.globalAlpha = 1;
        }
        c.restore();
      }
      c.lineWidth = 1; c.beginPath(); c.arc(cx, cy, r / 2, 0, 2 * Math.PI); c.moveTo(cx - r, cy); c.lineTo(cx + r, cy); c.moveTo(cx, cy - r); c.lineTo(cx, cy + r); c.strokeStyle = tok('--line'); c.stroke();
      c.strokeStyle = ink; c.lineWidth = 2.5; c.beginPath(); c.moveTo(cx, cy - r - 2); c.lineTo(cx, cy - R + 2); c.stroke();   // (the nose)
      let label = 'No position';
      if (on) {
        c.fillStyle = muted; c.font = '10px ' + tok('--f-mono'); c.textAlign = 'center'; c.textBaseline = 'bottom';
        const size = s => s < 1 ? `${+(s * 100).toFixed(1)} cm` : `${s} m`;
        c.fillText(size(span / 2), cx, cy + r / 2 - 2); c.fillText(size(span), cx, cy + r - 3);
        if (Number.isFinite(g.turn)) { c.save(); c.translate(cx, cy); c.rotate(g.turn * D2R); c.strokeStyle = goal; c.lineWidth = 2; c.beginPath(); c.moveTo(0, -r - 1); c.lineTo(-6, -R + 2); c.lineTo(6, -R + 2); c.closePath(); c.stroke(); c.restore(); }
        c.save(); c.beginPath(); c.arc(cx, cy, r, 0, 2 * Math.PI); c.clip();
        c.strokeStyle = mark; c.lineWidth = 1.5;
        trail.forEach((p, i) => { if (!i) return; c.globalAlpha = 0.1 + 0.5 * i / trail.length; c.beginPath(); c.moveTo(...at(...trail[i - 1])); c.lineTo(...at(...p)); c.stroke(); }); c.globalAlpha = 1;
        // the target
        if (held) { c.strokeStyle = goal; c.lineWidth = 2.5; c.beginPath(); c.arc(cx, cy, 8, 0, 2 * Math.PI); for (const [x, y] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { c.moveTo(cx + 5 * x, cy + 5 * y); c.lineTo(cx + 12 * x, cy + 12 * y); } c.stroke(); }
        // the drone, and round it how unsure it is of that (a wider haze: it flies on what it last knew)
        const [x, y] = at(here.forward, here.left), v = g.speed, haze = Number.isFinite(g.sure) ? Math.max(0, Math.min(1, 1.15 * (1 - g.sure) - 0.15)) : 0;
        if (haze > 0) { c.globalAlpha = 0.22; c.fillStyle = mark; c.beginPath(); c.arc(x, y, 10 + 0.5 * r * haze, 0, 2 * Math.PI); c.fill(); c.globalAlpha = 1; }
        if (v && Math.hypot(v.forward, v.left) > 0.03) {
          const [x1, y1] = at(here.forward + 2 * v.forward, here.left + 2 * v.left), q = Math.atan2(y1 - y, x1 - x), b = (x - cx) * Math.cos(q) + (y - cy) * Math.sin(q), far = (x - cx) ** 2 + (y - cy) ** 2,
            n = Math.min(Math.hypot(x1 - x, y1 - y), Math.sqrt(Math.max(0, b * b + (r - 2) ** 2 - far)) - b);   // (no further than the rim)
          if (n > 14) { c.save(); c.translate(x, y); c.rotate(q); c.strokeStyle = c.fillStyle = tok('--mark'); c.lineWidth = 2.5; c.beginPath(); c.moveTo(0, 0); c.lineTo(n - 6, 0); c.stroke(); c.beginPath(); c.moveTo(n, 0); c.lineTo(n - 7, -4.5); c.lineTo(n - 7, 4.5); c.closePath(); c.fill(); c.restore(); }
        }
        c.fillStyle = mark; c.strokeStyle = tok('--panel'); c.lineWidth = 1.5; c.beginPath(); c.moveTo(x, y - 9); c.lineTo(x + 7, y + 7); c.lineTo(x, y + 3); c.lineTo(x - 7, y + 7); c.closePath(); c.fill(); c.stroke();
        c.restore();
        const way = (n, a, b) => `${Math.abs(n).toFixed(2)} m ${n < 0 ? b : a}`;
        label = !held ? 'No place held' : `${way(g.place.forward, 'ahead of', 'behind')} and ${way(g.place.left, 'left of', 'right of')} the target`;
        if (v) label += `, moving ${Math.hypot(v.forward, v.left).toFixed(2)} m/s`;
        if (Number.isFinite(g.sure)) label += `, ${Math.round(100 * g.sure)} % sure`;
        if (A && P.cells.size) { const z = [...P.cells.values()].map(o => o.z), m = x => x.toFixed(2); label += `; floor seen from ${m(Math.min(...z))} to ${m(Math.max(...z))} m`; }
      }
      if (cv.getAttribute('aria-label') !== label) cv.setAttribute('aria-label', label);
    };
    return { el, set(goals, way, at, space, floor) { g = goals; trail = way || []; t = at; P = space || null; F = floor || null; draw(); }, age(now) { const s = staleness(el, t, now) > 5; if (s !== stale) { stale = s; draw(); } }, draw };
  }
  // The same from the side, along its nose (ahead to the right): the floor under it and ahead of it, the drone at its
  // height, the height it wants, and between which heights it may fly (limits: { min, max } above the floor [m]; they
  // follow it). Where it lifted off is the thin line.
  function side() {
    const el = mk('div', 'w-side'), cv = mk('canvas'), half = 2;
    cv.setAttribute('role', 'img'); cv.setAttribute('aria-label', 'No height'); el.append(cv);
    let P = null, g = null, lim = null, t = null, stale = false;
    const draw = () => {
      const { c, W, H } = fit(cv); if (!W) return;
      const A = !stale && P && P.at, muted = tok('--muted'), font = '10px ' + tok('--f-mono');
      c.fillStyle = tok('--panel-2'); c.strokeStyle = tok('--line-strong'); c.lineWidth = 1; c.beginPath(); c.roundRect(0.5, 0.5, W - 1, H - 1, 6); c.fill(); c.stroke();
      if (!A) { cv.setAttribute('aria-label', 'No height'); return; }
      const cut = spaceCut(P, half), seen = cut.filter(x => x[1] != null).map(x => x[1]), floor = A.floor, want = Number.isFinite(g?.climb) ? A.z + g.climb : null;
      const zs = [...seen, floor, 0, A.z, want ?? A.z, ...(lim ? [floor + lim.max] : [])], lo = Math.min(...zs) - 0.12, hi = Math.max(...zs, lo + 1.2) + 0.15;
      const X = f => W / 2 + f * (W / 2) / half, Y = z => H - 4 - (z - lo) * (H - 8) / (hi - lo), w = SPACE.cell * (W / 2) / half;
      c.save(); c.beginPath(); c.roundRect(1, 1, W - 2, H - 2, 5); c.clip();
      const earth = `color-mix(in srgb, ${muted} 45%, ${tok('--panel-2')})`, band = tok('--good-soft'), top = tok('--ink');
      for (const [f, z] of cut) {   // each piece of floor, and over it where it may fly (what lies ahead isn't known: only what it has seen)
        if (z == null) continue; const x = X(f) - w / 2;
        if (lim) { c.fillStyle = band; c.fillRect(x, Y(z + lim.max), w + 0.5, Y(z + lim.min) - Y(z + lim.max)); }
        c.fillStyle = earth; c.fillRect(x, Y(z), w + 0.5, H - Y(z)); c.fillStyle = top; c.fillRect(x, Y(z) - 1, w + 0.5, 2);
      }
      c.strokeStyle = muted; c.lineWidth = 1; c.setLineDash([2, 4]); c.beginPath(); c.moveTo(0, Y(0)); c.lineTo(W, Y(0)); c.stroke(); c.setLineDash([]);
      c.font = font; c.textBaseline = 'bottom'; c.fillStyle = muted; c.textAlign = 'left'; c.fillText('start', 6, Y(0) - 2);
      if (want != null) {
        const y = Y(want); c.strokeStyle = c.fillStyle = tok('--goal'); c.lineWidth = 2; c.setLineDash([6, 4]); c.beginPath(); c.moveTo(W / 2 - 46, y); c.lineTo(W / 2 + 46, y); c.stroke(); c.setLineDash([]);
        c.beginPath(); c.moveTo(W / 2 + 46, y); c.lineTo(W / 2 + 54, y - 5); c.lineTo(W / 2 + 54, y + 5); c.closePath(); c.fill();
      }
      // the drone over the floor, and how far that is
      const x = W / 2, y = Y(A.z), y0 = Y(floor); c.strokeStyle = tok('--ink'); c.lineWidth = 1.5; c.beginPath(); c.moveTo(x, y + 5); c.lineTo(x, y0); c.stroke();
      c.fillStyle = tok('--bad'); c.strokeStyle = tok('--panel'); c.lineWidth = 1; c.beginPath(); c.moveTo(x + 12, y); c.lineTo(x - 9, y - 6); c.lineTo(x - 9, y + 6); c.closePath(); c.fill(); c.stroke();
      if (y0 - y > 24) { const s = `${(A.z - floor).toFixed(2)} m`; c.textAlign = 'left'; c.textBaseline = 'middle'; c.font = '600 11px ' + tok('--f-mono'); c.lineWidth = 3; c.strokeStyle = tok('--panel-2'); c.strokeText(s, x + 6, (y + y0) / 2 + 3); c.fillStyle = tok('--ink'); c.fillText(s, x + 6, (y + y0) / 2 + 3); }
      c.restore();
      const label = `${(A.z - floor).toFixed(2)} m above the floor, ${A.z.toFixed(2)} m above the start${want != null ? `, target ${(want - floor).toFixed(2)} m` : ''}${lim ? `, limits ${lim.min.toFixed(2)} to ${lim.max.toFixed(2)} m` : ''}${A.seen ? '' : '; the rangefinder sees no floor'}`;
      if (cv.getAttribute('aria-label') !== label) cv.setAttribute('aria-label', label);
    };
    return { el, set(space, goals, limits, at) { P = space; g = goals; lim = limits; t = at; draw(); }, age(now) { const s = staleness(el, t, now) > 5; if (s !== stale) { stale = s; draw(); } }, draw };
  }
  // A few numbers by name, one above the other: [[key, label], …]; set({ key: text }), '—' for one not given.
  function facts(list) {
    const el = mk('dl', 'w-facts'), out = new Map(); let t = null;
    for (const [k, label] of list) { const d = mk('dd', '', '—'); out.set(k, d); el.append(mk('dt', '', label), d); }
    return { el, set(v, at) { t = at; for (const [k, d] of out) txt(d, v[k] ?? '—'); }, age(now) { if (staleness(el, t, now) > 5) for (const d of out.values()) txt(d, '—'); } };
  }
  // What the colours are: the drone, and where it is to be
  function key() { const el = mk('span', 'w-key'); const now = mk('span', '', 'Drone'); now.dataset.robotText = 'Robot'; el.append(mk('i', 'is-now'), now, mk('i', 'is-goal'), mk('span', '', 'Target')); return el; }
  return { badge, horizon, tape, spot, side, facts, key };
})();
