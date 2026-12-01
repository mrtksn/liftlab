// FC lab's pictures (fc-lab.html): the drone seen from above (its geometry, the motors' commands, the centre of
// mass), the attitude instrument with the heights beside it, and the position map. Plain functions on a canvas, no
// state of their own: fc-lab.js keeps the data and calls them each frame. The geometry's arithmetic is here too
// (fcLabGeometry), so tools can check it without a page.
'use strict';

// ── geometry: each motor's position and spin from its column (lab_tap.h LAB_MODEL) ──
// A motor's column is what it does per full thrust: a = its acceleration [m/s²], al = its angular acceleration
// [rad/s²], body axes (X forward, Y left, Z up). Its force F = m·a, its torque τ = J·al. τ = r × F + k·F, so across the
// thrust its position is r = F × τ / |F|² (along the thrust it can't be told: 0), and k = τ·F / |F|² its drag torque
// per newton (> 0: it turns the body anticlockwise seen from above, so its propeller turns clockwise).
function fcLabMotorFrom(col, m, J) {
  const F = [m * col[0], m * col[1], m * col[2]];
  const t = [0, 1, 2].map(i => J[3 * i] * col[3] + J[3 * i + 1] * col[4] + J[3 * i + 2] * col[5]);
  const f2 = F[0] * F[0] + F[1] * F[1] + F[2] * F[2];
  if (!(f2 > 1e-9)) return null;
  const r = [(F[1] * t[2] - F[2] * t[1]) / f2, (F[2] * t[0] - F[0] * t[2]) / f2, (F[0] * t[1] - F[1] * t[0]) / f2];
  const k = (t[0] * F[0] + t[1] * F[1] + t[2] * F[2]) / f2;
  return { r, F: Math.sqrt(f2), Fv: F, k, cw: k > 0 };
}
// The model as the page gets it, worked out: motors (described and flown), the centre of mass the learned model
// implies, the thrust a hover needs.
function fcLabGeometry(M) {
  if (!M || !M.have || !M.n || !(M.m > 0)) return null;
  const motors = M.motors.map((mo, i) => ({ i, name: (M.names && M.names[i]) || `M${i + 1}`, desc: fcLabMotorFrom(mo.desc, M.m, M.J),
                                            fly: fcLabMotorFrom(mo.fly, M.m, M.J), nb: mo.nb, bend: mo.bend, tau: mo.tau, meas: mo.meas, eff: mo.eff }));
  if (motors.some(mo => !mo.desc)) return null;
  const differs = motors.some(mo => mo.fly && (Math.hypot(mo.fly.r[0] - mo.desc.r[0], mo.fly.r[1] - mo.desc.r[1]) > 0.002 || Math.abs(mo.fly.F - mo.desc.F) / mo.desc.F > 0.01));
  // the learned model's motors sit where they are from the real centre of mass: the same shift for every one of them
  let cog = null;
  if (differs) {
    let w = 0, x = 0, y = 0;
    for (const mo of motors) if (mo.fly) { const k = mo.fly.F; w += k; x += k * (mo.desc.r[0] - mo.fly.r[0]); y += k * (mo.desc.r[1] - mo.fly.r[1]); }
    if (w > 0) cog = [x / w, y / w];
  }
  const upDesc = motors.reduce((a, mo) => a + mo.desc.Fv[2], 0), upFly = motors.reduce((a, mo) => a + (mo.fly ? mo.fly.Fv[2] : 0), 0);
  const reach = Math.max(0.02, ...motors.map(mo => Math.hypot(mo.desc.r[0], mo.desc.r[1])), ...motors.map(mo => mo.fly ? Math.hypot(mo.fly.r[0], mo.fly.r[1]) : 0));
  return { motors, differs, cog, m: M.m, J: M.J, imu: M.imu, reach, useLearned: M.useLearned,
           hoverDesc: upDesc > 0 ? M.m * 9.81 / upDesc : null, hoverFly: upFly > 0 ? M.m * 9.81 / upFly : null };
}
// Where the centre of mass is from how the motors hold it level: in a steady hover their torques about it cancel, so
// it sits at their thrust-weighted centre (the flown model's positions and full thrusts, each at its thrust fraction v).
function fcLabHoverCog(geo, v) {
  if (!geo || !v || v.length < geo.motors.length) return null;
  let w = 0, x = 0, y = 0;
  geo.motors.forEach((mo, i) => { const c = mo.fly || mo.desc, k = Math.max(0, v[i]) * c.F; w += k; x += k * c.r[0]; y += k * c.r[1]; });
  return w > 0 ? [x / w, y / w] : null;
}

// ── drawing helpers ──
const fcCss = (name, fb = '#888') => (getComputedStyle(document.body).getPropertyValue(name) || '').trim() || fb;
function fcCanvas(cv) {
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (!W || !H) return null;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  return { g, W, H };
}
// The centre-of-mass symbol: a circle in quarters, two of them filled.
function fcCogSymbol(g, x, y, r, color, ring) {
  g.save(); g.lineWidth = 2; g.strokeStyle = ring; g.beginPath(); g.arc(x, y, r + 1.5, 0, 2 * Math.PI); g.stroke();
  g.fillStyle = ring; g.beginPath(); g.arc(x, y, r, 0, 2 * Math.PI); g.fill();
  g.fillStyle = color;
  for (const a of [0, Math.PI]) { g.beginPath(); g.moveTo(x, y); g.arc(x, y, r, a - Math.PI / 2, a); g.closePath(); g.fill(); }
  g.lineWidth = 1.5; g.strokeStyle = color; g.beginPath(); g.arc(x, y, r, 0, 2 * Math.PI); g.stroke();
  g.restore();
}
function fcArrow(g, x0, y0, x1, y1, head = 7) {
  const a = Math.atan2(y1 - y0, x1 - x0);
  g.beginPath(); g.moveTo(x0, y0); g.lineTo(x1, y1); g.stroke();
  g.beginPath(); g.moveTo(x1, y1); g.lineTo(x1 - head * Math.cos(a - 0.45), y1 - head * Math.sin(a - 0.45)); g.lineTo(x1 - head * Math.cos(a + 0.45), y1 - head * Math.sin(a + 0.45)); g.closePath(); g.fill();
}
function fcNiceLen(m) { const c = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50]; return c.find(x => x >= m) || 100; }
const fcLenText = m => m < 1 ? `${Math.round(m * 100)} cm` : `${m} m`;

// ── the drone from above ──
// o: { geo, u (motor commands 0–1, the airframe's order), live, colors (css names, one per motor), sel (a motor, or
// -1), hover (the hover's centre of mass, or null), show: { learned, cog, imu } }. Returns the motors' hit circles.
function fcDrawDrone(cv, o) {
  const c = fcCanvas(cv); if (!c) return [];
  const { g, W, H } = c, geo = o.geo, ink = fcCss('--ink'), muted = fcCss('--muted'), line = fcCss('--line-strong'), panel = fcCss('--panel'), panel2 = fcCss('--panel-2');
  if (!geo) {
    g.fillStyle = muted; g.font = `12px ${fcCss('--f-ui', 'sans-serif')}`; g.textAlign = 'center';
    g.fillText(o.why || 'No airframe yet', W / 2, H / 2); return [];
  }
  const n = geo.motors.length, cx = W / 2, cy = H / 2 + 6;
  // spacing between motors sets their size; the scale fits the farthest one with its disc
  let dmin = Infinity;
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) { const a = geo.motors[i].desc.r, b = geo.motors[j].desc.r; dmin = Math.min(dmin, Math.hypot(a[0] - b[0], a[1] - b[1])); }
  if (!Number.isFinite(dmin) || dmin < 1e-3) dmin = geo.reach;
  const fit = Math.min(W, H - 34) / 2 - 6, s0 = fit / (geo.reach + 0.42 * dmin), rDisc = Math.max(12, Math.min(34, 0.36 * dmin * s0)), s = (fit - rDisc) / geo.reach;
  const P = r => [cx - r[1] * s, cy - r[0] * s];   // X forward is up, Y left is left
  // the front
  g.strokeStyle = muted; g.fillStyle = muted; g.lineWidth = 1.5;
  fcArrow(g, cx, cy - geo.reach * s * 0.35, cx, cy - geo.reach * s * 0.62, 7);
  g.font = `10px ${fcCss('--f-mono', 'monospace')}`; g.textAlign = 'center'; g.fillText('front', cx, 12);
  // the arms and the hub
  g.strokeStyle = line; g.lineWidth = 3; g.lineCap = 'round';
  for (const mo of geo.motors) { const [x, y] = P(mo.desc.r); g.beginPath(); g.moveTo(cx, cy); g.lineTo(x, y); g.stroke(); }
  g.fillStyle = panel2; g.strokeStyle = line; g.lineWidth = 1.5; g.beginPath(); g.arc(cx, cy, Math.max(8, rDisc * 0.45), 0, 2 * Math.PI); g.fill(); g.stroke();
  // the learned positions: where the flown model puts each motor from the real centre of mass
  if (o.show.learned && geo.differs) {
    g.setLineDash([3, 3]); g.lineWidth = 1.25;
    for (const mo of geo.motors) {
      if (!mo.fly) continue; const [x0, y0] = P(mo.desc.r), [x1, y1] = P(mo.fly.r);
      g.strokeStyle = muted; g.beginPath(); g.moveTo(x0, y0); g.lineTo(x1, y1); g.stroke();
      g.beginPath(); g.arc(x1, y1, rDisc * Math.sqrt(mo.fly.F / mo.desc.F), 0, 2 * Math.PI); g.stroke();
    }
    g.setLineDash([]);
  }
  // the motors: a ring filled by its command, its spin, its name and command
  const hits = [];
  geo.motors.forEach((mo, i) => {
    const [x, y] = P(mo.desc.r), col = fcCss(o.colors[i] || '--muted'), u = o.live ? Math.max(0, Math.min(1, o.u[i] || 0)) : 0;
    g.fillStyle = panel; g.strokeStyle = i === o.sel ? ink : line; g.lineWidth = i === o.sel ? 2.5 : 1.5;
    g.beginPath(); g.arc(x, y, rDisc, 0, 2 * Math.PI); g.fill(); g.stroke();
    g.globalAlpha = 0.16 + 0.5 * u; g.fillStyle = col; g.beginPath(); g.arc(x, y, rDisc - 5, 0, 2 * Math.PI); g.fill(); g.globalAlpha = 1;
    g.strokeStyle = col; g.lineWidth = 4; g.lineCap = 'butt';
    if (u > 0) { g.beginPath(); g.arc(x, y, rDisc - 2.5, -Math.PI / 2, -Math.PI / 2 + u * 2 * Math.PI); g.stroke(); }
    // its spin: an arc outside the disc, the arrow the way the propeller turns (screen: anticlockwise = from above)
    const sgn = mo.desc.cw ? 1 : -1, a0 = -Math.PI * 0.95, a1 = -Math.PI * 0.55, rr = rDisc + 5;
    g.strokeStyle = muted; g.fillStyle = muted; g.lineWidth = 1.25; g.lineCap = 'round';
    g.beginPath(); g.arc(x, y, rr, a0, a1); g.stroke();
    const ae = sgn > 0 ? a1 : a0, ex = x + rr * Math.cos(ae), ey = y + rr * Math.sin(ae), td = sgn > 0 ? ae + Math.PI / 2 : ae - Math.PI / 2;
    g.beginPath(); g.moveTo(ex + 5 * Math.cos(td), ey + 5 * Math.sin(td)); g.lineTo(ex + 4 * Math.cos(td + 2.2), ey + 4 * Math.sin(td + 2.2)); g.lineTo(ex + 4 * Math.cos(td - 2.2), ey + 4 * Math.sin(td - 2.2)); g.closePath(); g.fill();
    g.fillStyle = ink; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.font = `600 ${rDisc > 22 ? 12 : 10}px ${fcCss('--f-ui', 'sans-serif')}`; g.fillText(mo.name.length > 6 ? `M${i + 1}` : mo.name, x, y - (rDisc > 18 ? 6 : 0));
    if (rDisc > 18) { g.font = `11px ${fcCss('--f-mono', 'monospace')}`; g.fillStyle = muted; g.fillText(o.live ? `${Math.round(u * 100)}%` : '–', x, y + 8); }
    g.textBaseline = 'alphabetic';
    hits.push({ i, x, y, r: rDisc });
  });
  // the IMU
  if (o.show.imu && geo.imu) {
    const [x, y] = P(geo.imu); g.strokeStyle = muted; g.lineWidth = 1.25; g.strokeRect(x - 4, y - 4, 8, 8);
  }
  // the centre of mass: the model's (its origin), the learned model's, the hover's
  if (o.show.cog) {
    const ring = panel;
    fcCogSymbol(g, cx, cy, 6, fcCss('--ink-2', ink), ring);
    if (geo.cog) { const [x, y] = P(geo.cog); fcCogSymbol(g, x, y, 6, fcCss('--s7'), ring); }
    if (o.hover) { const [x, y] = P(o.hover); fcCogSymbol(g, x, y, 6, fcCss('--s4'), ring); }
  }
  // the scale
  const len = fcNiceLen(geo.reach * 0.5), px = len * s;
  g.strokeStyle = muted; g.fillStyle = muted; g.lineWidth = 1.25; g.lineCap = 'butt';
  g.beginPath(); g.moveTo(10, H - 10); g.lineTo(10 + px, H - 10); g.moveTo(10, H - 14); g.lineTo(10, H - 6); g.moveTo(10 + px, H - 14); g.lineTo(10 + px, H - 6); g.stroke();
  g.font = `10px ${fcCss('--f-mono', 'monospace')}`; g.textAlign = 'left'; g.fillText(fcLenText(len), 14 + px, H - 7);
  return hits;
}

// ── the attitude instrument, and the heights beside it ──
// o: { live, roll, pitch, yaw [deg], heights: [{ label, v, color }] (m), target (m, or null), vz }
function fcDrawAttitude(cv, o) {
  const c = fcCanvas(cv); if (!c) return;
  const { g, W, H } = c, ink = fcCss('--ink'), muted = fcCss('--muted'), line = fcCss('--line-strong'), panel = fcCss('--panel');
  const hw = Math.min(W - 110, H - 44), R = hw / 2, cx = 10 + R + Math.max(0, (W - 110 - hw) / 2), cy = 6 + R;
  // the horizon: sky and ground, turned by the roll, moved by the pitch (3 px a degree at this size)
  const ppd = R / 30;
  g.save(); g.beginPath(); g.arc(cx, cy, R, 0, 2 * Math.PI); g.clip();
  g.translate(cx, cy); g.rotate(-(o.live ? o.roll : 0) * Math.PI / 180); g.translate(0, (o.live ? o.pitch : 0) * ppd);
  g.fillStyle = fcCss('--sky', '#cfe3f7'); g.fillRect(-2 * R, -4 * R, 4 * R, 4 * R);
  g.fillStyle = fcCss('--ground', '#e6d6c3'); g.fillRect(-2 * R, 0, 4 * R, 4 * R);
  g.strokeStyle = ink; g.lineWidth = 1.5; g.beginPath(); g.moveTo(-2 * R, 0); g.lineTo(2 * R, 0); g.stroke();
  g.lineWidth = 1; g.fillStyle = ink; g.font = `9px ${fcCss('--f-mono', 'monospace')}`; g.textAlign = 'left'; g.textBaseline = 'middle';
  for (let p = -60; p <= 60; p += 10) {
    if (!p) continue; const y = -p * ppd, w = p % 20 ? R * 0.18 : R * 0.32;
    g.beginPath(); g.moveTo(-w, y); g.lineTo(w, y); g.stroke(); if (!(p % 20)) g.fillText(String(Math.abs(p)), w + 3, y);
  }
  g.restore();
  // the roll scale and its pointer
  g.strokeStyle = muted; g.lineWidth = 1;
  for (const a of [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]) {
    const t = (a - 90) * Math.PI / 180, r1 = R - (a % 30 ? 5 : 9);
    g.beginPath(); g.moveTo(cx + R * Math.cos(t), cy + R * Math.sin(t)); g.lineTo(cx + r1 * Math.cos(t), cy + r1 * Math.sin(t)); g.stroke();
  }
  if (o.live) {
    const t = (-o.roll - 90) * Math.PI / 180; g.fillStyle = ink;
    g.beginPath(); g.moveTo(cx + (R - 10) * Math.cos(t), cy + (R - 10) * Math.sin(t));
    g.lineTo(cx + (R - 18) * Math.cos(t + 0.06), cy + (R - 18) * Math.sin(t + 0.06)); g.lineTo(cx + (R - 18) * Math.cos(t - 0.06), cy + (R - 18) * Math.sin(t - 0.06)); g.closePath(); g.fill();
  }
  // the drone: fixed in the middle
  g.strokeStyle = fcCss('--s2'); g.lineWidth = 3; g.lineCap = 'round';
  g.beginPath(); g.moveTo(cx - R * 0.45, cy); g.lineTo(cx - R * 0.15, cy); g.lineTo(cx - R * 0.08, cy + 6); g.moveTo(cx + R * 0.45, cy); g.lineTo(cx + R * 0.15, cy); g.lineTo(cx + R * 0.08, cy + 6); g.stroke();
  g.fillStyle = fcCss('--s2'); g.beginPath(); g.arc(cx, cy, 2.5, 0, 2 * Math.PI); g.fill();
  g.strokeStyle = line; g.lineWidth = 1.5; g.beginPath(); g.arc(cx, cy, R, 0, 2 * Math.PI); g.stroke();
  // the heading (the gyro's: no compass), under it
  g.fillStyle = ink; g.font = `600 12px ${fcCss('--f-mono', 'monospace')}`; g.textAlign = 'center'; g.textBaseline = 'alphabetic';
  const hd = o.live && o.yaw != null ? ((o.yaw % 360) + 360) % 360 : null;
  g.fillText(o.live ? `roll ${o.roll >= 0 ? '+' : ''}${o.roll.toFixed(1)}°  pitch ${o.pitch >= 0 ? '+' : ''}${o.pitch.toFixed(1)}°` : 'roll –  pitch –', cx, H - 14);
  g.fillStyle = muted; g.font = `11px ${fcCss('--f-mono', 'monospace')}`;
  g.fillText(hd == null ? 'yaw –' : `yaw ${hd.toFixed(0)}° (gyro)`, cx, H - 1);
  // the heights: a scale, each source a marker
  const x0 = W - 80, x1 = W - 8, top = 10, bot = H - 22, hs = (o.heights || []).filter(h => h.v != null && Number.isFinite(h.v));
  let lo = Math.min(0, ...hs.map(h => h.v), o.target != null ? o.target : 0), hi = Math.max(1, ...hs.map(h => h.v), o.target != null ? o.target : 0);
  const pad = (hi - lo) * 0.1; lo -= pad; hi += pad;
  const Y = v => bot - (v - lo) / (hi - lo) * (bot - top);
  g.fillStyle = panel; g.strokeStyle = line; g.lineWidth = 1; g.fillRect(x0 + 18, top, 12, bot - top); g.strokeRect(x0 + 18.5, top + 0.5, 11, bot - top - 1);
  const step = fcNiceLen((hi - lo) / 5); g.fillStyle = muted; g.font = `9px ${fcCss('--f-mono', 'monospace')}`; g.textAlign = 'right'; g.textBaseline = 'middle';
  for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) { const y = Y(v); g.fillText(v.toFixed(step < 1 ? 1 : 0), x0 + 14, y); g.beginPath(); g.moveTo(x0 + 15, y); g.lineTo(x0 + 18, y); g.strokeStyle = muted; g.stroke(); }
  if (o.target != null) { const y = Y(o.target); g.strokeStyle = ink; g.setLineDash([3, 2]); g.beginPath(); g.moveTo(x0 + 16, y); g.lineTo(x1, y); g.stroke(); g.setLineDash([]); }
  g.textAlign = 'left';
  hs.forEach((h, k) => {
    const y = Y(h.v); g.fillStyle = fcCss(h.color); g.beginPath(); g.moveTo(x0 + 30, y); g.lineTo(x0 + 37, y - 5); g.lineTo(x0 + 37, y + 5); g.closePath(); g.fill();
    g.fillStyle = ink; g.font = `10px ${fcCss('--f-mono', 'monospace')}`; g.fillText(h.v.toFixed(2), x0 + 40, y + (k - (hs.length - 1) / 2) * 0);
  });
  g.fillStyle = muted; g.font = `10px ${fcCss('--f-ui', 'sans-serif')}`; g.textAlign = 'center'; g.textBaseline = 'alphabetic';
  g.fillText('height [m]', (x0 + x1) / 2 + 6, H - 6);
}

// ── the position map: the navigation's estimate from above ──
// o: { trail: [[t, x, y]], p: [x, y, z], target: [x, y], yaw [deg], flow: [fx, fy] (rad/s) or null, posOk }
function fcDrawMap(cv, o) {
  const c = fcCanvas(cv); if (!c) return;
  const { g, W, H } = c, ink = fcCss('--ink'), muted = fcCss('--muted'), grid = fcCss('--grid'), gridStrong = fcCss('--grid-strong');
  const pts = o.trail.map(q => [q[1], q[2]]).concat(o.p ? [[o.p[0], o.p[1]]] : [], o.target ? [o.target] : [], [[0, 0]]);
  let x0 = Math.min(...pts.map(q => q[0])), x1 = Math.max(...pts.map(q => q[0])), y0 = Math.min(...pts.map(q => q[1])), y1 = Math.max(...pts.map(q => q[1]));
  const span = Math.max(1, x1 - x0, y1 - y0) * 1.2, mx = (x0 + x1) / 2, my = (y0 + y1) / 2, s = Math.min(W, H) / span;
  const P = (x, y) => [W / 2 - (y - my) * s, H / 2 - (x - mx) * s];   // X (forward at the start) up, Y left
  const step = fcNiceLen(span / 6);
  g.lineWidth = 1;
  for (let v = Math.floor((mx - span) / step) * step; v <= mx + span; v += step) { const [, y] = P(v, 0); g.strokeStyle = Math.abs(v) < 1e-9 ? gridStrong : grid; g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke(); }
  for (let v = Math.floor((my - span) / step) * step; v <= my + span; v += step) { const [x] = P(0, v); g.strokeStyle = Math.abs(v) < 1e-9 ? gridStrong : grid; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke(); }
  // home
  { const [x, y] = P(0, 0); g.strokeStyle = muted; g.lineWidth = 1.5; g.beginPath(); g.moveTo(x - 6, y + 4); g.lineTo(x, y - 4); g.lineTo(x + 6, y + 4); g.closePath(); g.stroke(); }
  // the trail, older fainter
  if (o.trail.length > 1) {
    const col = fcCss('--s1'), tN = o.trail[o.trail.length - 1][0];
    g.strokeStyle = col; g.lineWidth = 2; g.lineCap = 'round';
    for (let k = 1; k < o.trail.length; k++) {
      const a = o.trail[k - 1], b = o.trail[k]; g.globalAlpha = Math.max(0.12, 1 - (tN - b[0]) / 30);
      const [xa, ya] = P(a[1], a[2]), [xb, yb] = P(b[1], b[2]); g.beginPath(); g.moveTo(xa, ya); g.lineTo(xb, yb); g.stroke();
    }
    g.globalAlpha = 1;
  }
  // the target
  if (o.target) { const [x, y] = P(o.target[0], o.target[1]); g.strokeStyle = ink; g.lineWidth = 1.5; g.beginPath(); g.moveTo(x - 5, y - 5); g.lineTo(x + 5, y + 5); g.moveTo(x + 5, y - 5); g.lineTo(x - 5, y + 5); g.stroke(); }
  // the drone, turned by its yaw, and the ground's flow under it
  if (o.p) {
    const [x, y] = P(o.p[0], o.p[1]), a = -(o.yaw || 0) * Math.PI / 180 - Math.PI / 2;
    if (o.flow && Number.isFinite(o.flow[0])) {
      const fx = o.flow[0], fy = o.flow[1], k = 40;   // [px per rad/s]
      g.strokeStyle = fcCss('--s4'); g.fillStyle = fcCss('--s4'); g.lineWidth = 2;
      const ex = x - fy * k, ey = y - fx * k; if (Math.hypot(ex - x, ey - y) > 3) fcArrow(g, x, y, ex, ey, 6);
    }
    g.fillStyle = o.posOk ? fcCss('--s2') : muted; g.strokeStyle = fcCss('--panel'); g.lineWidth = 2;
    g.beginPath(); g.moveTo(x + 9 * Math.cos(a), y + 9 * Math.sin(a)); g.lineTo(x + 6 * Math.cos(a + 2.5), y + 6 * Math.sin(a + 2.5)); g.lineTo(x + 6 * Math.cos(a - 2.5), y + 6 * Math.sin(a - 2.5)); g.closePath(); g.stroke(); g.fill();
  }
  g.fillStyle = muted; g.font = `10px ${fcCss('--f-mono', 'monospace')}`; g.textAlign = 'left'; g.fillText(`grid ${fcLenText(step)}`, 8, H - 8);
  if (o.p) { g.textAlign = 'right'; g.fillText(`x ${o.p[0].toFixed(2)}  y ${o.p[1].toFixed(2)}  z ${o.p[2].toFixed(2)} m`, W - 8, H - 8); }
}

if (typeof module !== 'undefined') module.exports = { fcLabMotorFrom, fcLabGeometry, fcLabHoverCog };
