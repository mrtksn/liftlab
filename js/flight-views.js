'use strict';
// The FC lab's pictures in LiftLab (they were fc-lab.html's, before the lab became the IDE):
// - the charts (Flight readouts → Sensors & motors): grouped, one group at a time, each with its legend keys (click to
//   hide), its scale (Auto or Fixed), a crosshair on every chart at the moment hovered, over the last 5 s, 30 s or
//   5 min. Hovering a chart holds them all still; leaving, they replay quickly up to the present. A click on a chart is
//   the Hold / Go on button;
// - the motor test (Flight readouts): hold a motor's button and it spins at the test throttle, disarmed only; with Keep
//   running on, a press starts it and another stops it. A design
//   with a program runs it through the program's own knobs (a panel slider marked "test": "motor" and one "test":
//   "throttle", as the starter has them), the way it would on the drone; one without (the old flight control) straight
//   to its ESC (simBenchSet);
// - the airframe from above (Ground → Telemetry): the motor layout, spin directions, centre of mass, IMU and scale.
// The simulated drone feeds them (fvSample, from pushHist: 50 times a simulated second, the selected drone only).

// tNow: the moment at the charts' right edge; held: Hold (the button or a click); hovering: a pointer on a chart (it
// holds them too, unless a click said Go on while it was there: hoverGo, until it leaves); seen/wall: the latest sample's
// time and the page's clock at the last frame, for the replay back up to the present.
const FV_WINS = [5, 30, 300];
const FV = { rings: new Map(), lastT: -Infinity, charts: [], builtKey: '', hoverT: null, tNow: 0, held: false, hovering: false, hoverGo: false,
  seen: null, wall: 0, holdBtn: null, group: 'att', win: 30, test: null, testKept: false, testTimer: 0, testR: null, testSet: 0, testIdle: 0, sel: -1, hits: [] };
const fvStore = {
  get(k, d) { try { const v = localStorage.getItem('liftlab.fv.' + k); return v == null ? d : JSON.parse(v); } catch (e) { return d; } },
  set(k, v) { try { localStorage.setItem('liftlab.fv.' + k, JSON.stringify(v)); } catch (e) {} },
};
FV.group = fvStore.get('group', 'att'); FV.gyroView = ['raw', 'filtered', 'both'].includes(fvStore.get('gyroView')) ? fvStore.get('gyroView') : 'both'; FV.marks = []; FV.filterWas = null; FV.win = FV_WINS.includes(fvStore.get('win', 30)) ? fvStore.get('win', 30) : 30;
const fvCss = (n, fb = '#888') => (getComputedStyle(document.body).getPropertyValue(n) || '').trim() || fb;
const fvColor = i => `--s${Math.min(i + 1, 8)}`;   // a motor's colour, the same on the airframe, the charts and the test

/* ── the samples: a ring per channel, on the simulator's clock [s] ── */
const FV_RING = 1 << 14;   // 5 min and a bit at 50 a second (the longest window)
class FvRing {
  constructor() { this.t = new Float64Array(FV_RING); this.v = new Float32Array(FV_RING); this.n = 0; this.i = 0; }
  push(t, v) { this.t[this.i] = t; this.v[this.i] = v; this.i = (this.i + 1) & (FV_RING - 1); if (this.n < FV_RING) this.n++; }
  lastT() { return this.n ? this.t[(this.i - 1) & (FV_RING - 1)] : -Infinity; }
  // How many of the newest samples are later than t (their times only rise, so by halves: the long windows hold 15,000)
  after(t) { let a = 0, b = this.n; while (a < b) { const m = (a + b) >> 1; if (this.t[(this.i - 1 - m) & (FV_RING - 1)] > t) a = m + 1; else b = m; } return a; }
  at(t) { const k = this.after(t); return k < this.n ? this.v[(this.i - 1 - k) & (FV_RING - 1)] : null; }
}
// A trace as the chart draws it: t0 to t1 in cols pixel columns, each column's first, last, lowest and highest value (t
// and v as they came, oldest first), into FV_COLS. The columns stand on the clock, not on the window's edge (column c
// is [c, c+1)·w seconds), so a sample stays in its column as the trace scrolls: no shimmer. Returns how many columns
// have samples; lo and hi over them in FV_COLS too. One pass over the arrays: this runs for every trace at every draw.
const FV_COLS = { c: new Int32Array(8192), a: new Float32Array(8192), z: new Float32Array(8192), lo: new Float32Array(8192), hi: new Float32Array(8192), min: 0, max: 0 };
function fvColumns(r, t0, t1, w) {
  const K = FV_COLS, { c, a, z, lo, hi } = K, M = FV_RING - 1, T = r.t, V = r.v, from = r.after(t1), to = Math.min(r.n, r.after(t0) + 1);   // (one before t0: the line comes in from the edge)
  let n = 0, col = NaN, min = Infinity, max = -Infinity, l = 0, h = 0;
  for (let k = to - 1; k >= from; k--) {
    const j = (r.i - 1 - k) & M, v = V[j], x = Math.floor(T[j] / w);
    if (x !== col) {
      if (n) { lo[n - 1] = l; hi[n - 1] = h; }
      if (n >= c.length) break;
      col = x; c[n] = x; a[n] = v; l = h = v; n++;
    } else if (v < l) l = v; else if (v > h) h = v;
    z[n - 1] = v;
    if (T[j] >= t0) { if (v < min) min = v; if (v > max) max = v; }
  }
  if (n) { lo[n - 1] = l; hi[n - 1] = h; }
  K.min = min; K.max = max;
  return n;
}
const fvPut = (k, t, v) => { if (!Number.isFinite(v)) return; let r = FV.rings.get(k); if (!r) FV.rings.set(k, r = new FvRing()); r.push(t, v); };
function fvClear() { FV.rings.clear(); FV.lastT = -Infinity; FV.marks = []; }
const fvImu = () => cfg.comps.find(c => c.type === 'sensor' && c.kind === 'imu');
// What tick shows (the runtime's telemetry: rt_core.h's layout)
function fvShow() {
  const R = rtNow(); if (!R || !R.tel) return [];
  const f = R.tel, nOut = f[9] | 0, nShow = f[10] | 0, base = 11 + 21 + nOut;
  return R.C.panel.show.slice(0, nShow).map((n, i) => [n, f[base + i]]);
}
// The simulator's earth field is 1: shown as a typical one in µT
const FV_MAG_UT = 50;
function fvSample() {
  if (TELEMETRY.source !== TELEMETRY_SIM) return;
  if (typeof fleet !== 'undefined' && fleet.ready && fleet.active !== fleet.selected) return;   // (the drone shown only)
  const owner = typeof fleet !== 'undefined' ? fleet.selected : null, t = S.t;
  if (TELEMETRY.sample && (owner !== TELEMETRY.sample.owner || t < TELEMETRY.sample.time)) telemetrySelect(TELEMETRY_SIM);
  const R = qmat(S.q);
  const imu = fvImu(), L = imu && sens.get(imu.id);
  const rt = brt.rt, thr = rt?.C.panel.knobs.find(k => k.stick === 'throttle');
  const b = hread?.b, pack2 = sensedPack2(computers(), cfg.comps), other = pack2 && hread?.src.get(pack2.id);
  telemetryPublish(TELEMETRY_SIM, {
    time: t, owner,
    attitude: { roll: Math.atan2(R[7], R[8]) * R2D, pitch: Math.asin(clamp(-R[6], -1, 1)) * R2D, yaw: Math.atan2(R[3], R[0]) * R2D },
    gyro: L?.latest?.gyro.map(x => x * R2D), accel: L?.latest?.accel,
    mag: est.drv?.mag ? est.drv.mag.map(x => x * FV_MAG_UT) : undefined,
    motors: robotMotorsNow(),
    throttle: thr ? (rt.knobs[thr.name] - thr.min) / (thr.max - thr.min) : undefined,
    battery: b?.V > 0 ? { volts: b.V, amps: b.I } : undefined,
    battery2: other?.volts > 0 ? other : undefined,
    height: S.p[2], climb: S.v[2], speed: Math.hypot(S.v[0], S.v[1]), baro: est.drv?.baro?.alt,
    state: S.crashed ? 'Crashed' : rt ? runtimeState()?.[0] : undefined, show: fvShow(),
    goals: rt ? rtGoals(rt.C.panel, fvShow(), rt.pi && !rt.pi.stopped && rt.pi.show.length ? rt.pi : null) : undefined,
    raw: () => rt?.tel ? [[0x8B, Float32Array.from(rt.tel)], ...(rt.pi ? [[0xA4, rtPiTel(rt)]] : [])] : [],   // (as its Pi would send it: live-map.js)
  });
}
// The program's own filtered readings (its panel's filtered), while they mean something (its when): null otherwise
function fvFiltered(show) {
  const F = rtNow()?.C.panel.filtered; if (!F) return null;
  const v = Object.fromEntries(show || []);
  return F.when && v[F.when.show] !== F.when.is ? null : { F, v };
}
// The design's IMU mounting, chip axes to the drone's (sensors.js knownMount; the calibration's, Tuning → Calibration)
const fvMount = () => { const imu = fvImu(); return rtNow()?.mount || (imu ? knownMount(imu) : null); };
function fvReadSample(sample) {
  if (!sample) { fvClear(); return; }
  const { time: t, attitude, gyro, accel, mag, motors, throttle, battery, battery2, height, baro, range, flow, show } = sample;
  if (t - FV.lastT < 0.019) return;   // (at most ~50 a second: the ring holds the 5 min window)
  FV.lastT = t;
  for (const k of ['roll', 'pitch', 'yaw']) fvPut(k, t, attitude?.[k]);
  ['gx', 'gy', 'gz'].forEach((k, i) => fvPut(k, t, gyro?.[i]));
  ['ax', 'ay', 'az'].forEach((k, i) => fvPut(k, t, accel?.[i]));
  ['mx', 'my', 'mz'].forEach((k, i) => fvPut(k, t, mag?.[i]));
  if (mag) fvPut('mb', t, Math.hypot(...mag));
  motors?.forEach((u, i) => fvPut('m' + i, t, u));
  fvPut('thr', t, throttle);
  fvPut('vbatt', t, battery?.volts);
  fvPut('vbatt2', t, battery2?.volts);
  fvPut('amps', t, battery?.amps);
  fvPut('amps2', t, battery2?.amps);
  fvPut('h', t, height);
  fvPut('baro', t, baro);
  fvPut('range', t, range);
  fvPut('fx', t, flow?.x); fvPut('fy', t, flow?.y); fvPut('fq', t, flow?.quality);
  for (const [n, value] of show || []) fvPut('show.' + n, t, value);
  // beside the raw: the gyro in the drone's axes, and what the program made of it and of the height
  const Fv = fvFiltered(show), F = rtNow()?.C.panel.filtered;
  if (F?.gyro && gyro) { const M = fvMount(); if (M) m3v(M, gyro).forEach((x, i) => fvPut('gd' + 'xyz'[i], t, x)); }
  if (Fv?.F.gyro) { const g = Fv.F.gyro, k = (g.units ?? 'rad') === 'rad' ? R2D : 1; ['x', 'y', 'z'].forEach(a => fvPut('gf' + a, t, Fv.v[g[a]] * k)); }
  if (Fv?.F.height) fvPut('hf', t, Fv.v[Fv.F.height]);
  // a filter knob changed (the panel's filter roles): a mark on the gyro chart at that moment, its new value
  const R = rtNow(), fk = R ? R.C.panel.knobs.filter(k => k.filter && k.kind !== 'button') : [];
  const now = Object.fromEntries(fk.map(k => [k.name, +(R.knobs[k.name] ?? k.value)]));
  if (FV.filterWas && FV.filterWas.panel === R?.C.panel) for (const k of fk) if (now[k.name] !== FV.filterWas.v[k.name]) {
    FV.marks.push({ t, text: `${k.name} ${k.kind === 'switch' ? (now[k.name] ? 'on' : 'off') : rtFmt(now[k.name])}` }); if (FV.marks.length > 50) FV.marks.shift();
  }
  FV.filterWas = { panel: R?.C.panel, v: now };
}
TELEMETRY.listeners.add(fvReadSample);

/* ── the charts ── */
const FV_GROUPS = [{ id: 'att', name: 'Attitude & IMU' }, { id: 'mot', name: 'Motors & power' }, { id: 'hgt', name: 'Height & flow' }, { id: 'prog', name: 'Your program' }, { id: 'all', name: 'All' }];
function fvPowerSeries(keys) {
  const labels = ["Motors' pack", 'Second pack'];
  return keys.flatMap((k, i) => i === 0 || FV.rings.has(k) ? [{ k, label: labels[i], color: fvColor(i) }] : []);
}
function fvChartDefs() {
  const xyz = (keys, names) => keys.map((k, i) => ({ k, label: names[i], color: fvColor(i) }));
  const motors = robotMotors().map((c, i) => ({ k: 'm' + i, label: c.name || 'M' + (i + 1), color: fvColor(i) })), both = !robotFlies();   // (a wheel turns both ways)
  const rt = rtNow(), thr = rt && rt.C.panel.knobs.some(k => k.stick === 'throttle'), show = rt ? rt.C.panel.show : [], real = TELEMETRY.source.live, F = rt?.C.panel.filtered;
  const defs = [
    { g: 'att', id: 'att', title: 'Attitude', unit: '°', series: [...xyz(['roll', 'pitch'], ['roll', 'pitch']), { k: 'yaw', label: 'yaw', color: fvColor(2), off: true }],
      empty: real ? 'No attitude from this source' : `The simulated ${robotWord()}'s true attitude` },
    F?.gyro ? { g: 'att', id: 'gyro', title: 'Gyro', unit: '°/s', empty: 'No IMU on the design', views: ['raw', 'filtered', 'both'], marks: true,
        series: [...(FV.gyroView !== 'filtered' ? ['x', 'y', 'z'].map((a, i) => ({ k: 'gd' + a, label: FV.gyroView === 'both' ? a + ' raw' : a, color: fvColor(i), faint: FV.gyroView === 'both' })) : []),
                 ...(FV.gyroView !== 'raw' ? ['x', 'y', 'z'].map((a, i) => ({ k: 'gf' + a, label: a, color: fvColor(i) })) : [])] }
      : { g: 'att', id: 'gyro', title: 'Gyro (the IMU\'s own axes)', unit: '°/s', series: xyz(['gx', 'gy', 'gz'], ['x', 'y', 'z']), empty: 'No IMU on the design' },
    { g: 'att', id: 'acc', title: 'Accelerometer (specific force, the IMU\'s axes)', unit: 'm/s²', series: xyz(['ax', 'ay', 'az'], ['x', 'y', 'z']), empty: 'No IMU on the design' },
    ...(FV.rings.has('mx') ? [{ g: 'att', id: 'mag', title: `Compass (the ${robotWord()}'s axes)`, unit: 'µT',
      series: [...xyz(['mx', 'my', 'mz'], ['x', 'y', 'z']), { k: 'mb', label: 'size', color: fvColor(3) }] }] : []),
    { g: 'mot', id: 'mot', title: 'Motor commands', unit: both ? '−1–1' : '0–1', fixed: [both ? -1 : 0, 1], series: [...motors, ...(thr ? [{ k: 'thr', label: 'throttle stick', ref: true }] : [])] },
    { g: 'mot', id: 'batt', title: 'Battery voltage', unit: 'V', series: fvPowerSeries(['vbatt', 'vbatt2']) },
    ...(FV.rings.has('amps') || FV.rings.has('amps2') ? [
      { g: 'mot', id: 'amps', title: 'Battery current', unit: 'A', series: fvPowerSeries(['amps', 'amps2']) },
    ] : []),
    { g: 'hgt', id: 'h', title: 'Height', unit: 'm', series: [...(real ? [] : [{ k: 'h', label: 'true', color: fvColor(0) }]), { k: 'baro', label: 'barometer', color: fvColor(1) }, ...(real ? [{ k: 'range', label: 'rangefinder', color: fvColor(2) }] : []), ...(F?.height ? [{ k: 'hf', label: 'your program\'s', color: fvColor(3) }] : [])] },
    // the downward camera's optical flow (the Pi's dfb_flow), as it reads it: whether or not it sees anything useful
    ...(real || FV.rings.has('fx') ? [
      { g: 'hgt', id: 'flow', title: 'Optical flow (the camera\'s axes)', unit: 'rad/s', series: xyz(['fx', 'fy'], ['x', 'y']), empty: 'No flow camera readings' },
      { g: 'hgt', id: 'flowq', title: 'Flow quality', unit: '0–1', fixed: [0, 1], series: [{ k: 'fq', label: 'quality', color: fvColor(0) }], empty: 'No flow camera readings' },
    ] : []),
  ];
  if (show.length) defs.push({ g: 'prog', id: 'show', title: 'What tick shows', unit: '', series: show.map((n, i) => ({ k: 'show.' + n, label: n, color: fvColor(i) })) });
  return defs;
}
const fvKey = () => {
  const rt = rtNow();
  return [robotWord(), robotMotors().map(c => c.name).join(), rt ? rt.C.panel.show.join() : '', JSON.stringify(rt?.C.panel.filtered || null), TELEMETRY.source.label,
    FV.group, FV.gyroView, ...['vbatt2', 'amps', 'amps2', 'fx', 'mx'].map(k => FV.rings.has(k))].join('|');
};
function fvBuildCharts() {
  const sec = document.getElementById('fvChartsSec'); if (!sec) return;
  FV.builtKey = fvKey();
  const defs = fvChartDefs(), groups = FV_GROUPS.filter(g => g.id === 'all' || defs.some(d => d.g === g.id));
  if (!groups.some(g => g.id === FV.group)) FV.group = 'att';
  const tabs = sec.querySelector('.fv-tabs'); tabs.textContent = '';
  for (const g of groups) {
    const n = g.id === 'all' ? defs.length : defs.filter(d => d.g === g.id).length;
    tabs.append(el('button', { type: 'button', role: 'tab', 'data-chart-group': g.id, 'aria-selected': String(g.id === FV.group), onclick: () => fvSelectGroup(g.id) }, g.name, el('span', { class: 'n', text: String(n) })));
  }
  const box = sec.querySelector('.fv-charts'); box.textContent = ''; FV.charts = [];
  const hidden = fvStore.get('hidden', {});
  for (const d of defs.filter(d => FV.group === 'all' || d.g === FV.group)) {
    const legend = el('div', { class: 'lab-legend' }), canvas = el('canvas'), wrap = el('div', { class: 'lab-canvas', 'data-empty': d.empty || 'No data yet' }, canvas);
    const note = el('span', { class: 'fv-note' }), tools = el('span', { class: 'lab-chart-tools' }, note);
    const card = el('section', { class: 'lab-chart', 'aria-label': d.title }, el('div', { class: 'lab-chart-head' }, el('h3', { text: d.title }), el('span', { class: 'unit', text: d.unit }), tools), legend, wrap);
    const c = { ...d, card, canvas, note, lock: null, range: null };
    if (d.views) {   // (Raw | Filtered | Both: which of the gyro's readings)
      const seg = el('span', { class: 'fv-views', role: 'group', 'aria-label': d.title + ': which readings' });
      for (const v of d.views) seg.append(el('button', { type: 'button', class: 'lab-scale ui-chip', 'aria-pressed': String(FV.gyroView === v), text: v[0].toUpperCase() + v.slice(1), onclick: () => { FV.gyroView = v; fvStore.set('gyroView', v); fvBuildCharts(); } }));
      tools.prepend(seg);
    }
    fvScaleControls(c, tools);
    for (const s of c.series) {
      const hk = d.id + '.' + s.k, on = hidden[hk] != null ? !hidden[hk] : !s.off, val = el('span', { class: 'val', text: '–' });
      const key = el('button', { class: 'lab-key', type: 'button', 'aria-pressed': String(on), title: 'Show or hide ' + s.label },
        el('span', { class: 'sw' + (s.ref ? ' dash' : ''), style: s.ref ? '' : `background:var(${s.color})${s.faint ? ';opacity:.4' : ''}` }), s.label, val);
      key.addEventListener('click', () => { s.on = !s.on; key.setAttribute('aria-pressed', String(s.on)); const h = fvStore.get('hidden', {}); h[hk] = !s.on; fvStore.set('hidden', h); });
      s.on = on; s.val = val; legend.append(key);
    }
    canvas.addEventListener('pointermove', ev => { const r = canvas.getBoundingClientRect(); FV.hovering = true; FV.hoverT = fvTAtX(c, ev.clientX - r.left); });
    canvas.addEventListener('pointerleave', () => { FV.hoverT = null; FV.hovering = false; FV.hoverGo = false; });
    canvas.addEventListener('click', () => fvHold(!(FV.held || (FV.hovering && !FV.hoverGo))));
    box.append(card); FV.charts.push(c);
  }
}
function fvSelectGroup(group) {
  FV.group = group;
  fvStore.set('group', group);
  fvBuildCharts();
}
function fvOpenPower() {
  UI_PANELS.select('flight');
  fvChartsSection();
  fvSelectGroup('mot');
  const section = document.getElementById('fvChartsSec');
  section.querySelector('[data-chart-group="mot"]').focus({ preventScroll: true });
  section.scrollIntoView({ block: 'start', behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'instant' : 'smooth' });
}
// each chart's vertical scale: Auto (fits what is shown) or Fixed (a range you set; what is beyond it is cut off)
function fvScaleControls(c, tools) {
  const locks = fvStore.get('scale', {}); c.lock = Array.isArray(locks[c.id]) ? locks[c.id] : null;
  const num = v => el('input', { type: 'number', step: 'any', class: 'lab-scale-in', value: v == null ? '' : String(v) });
  const loIn = num(c.lock && c.lock[0]), hiIn = num(c.lock && c.lock[1]);
  loIn.setAttribute('aria-label', c.title + ': bottom of the scale'); hiIn.setAttribute('aria-label', c.title + ': top of the scale');
  const range = el('span', { class: 'lab-scale-range' }, loIn, el('span', { class: 'to', text: '…' }), hiIn);
  const btn = el('button', { type: 'button', class: 'lab-scale ui-chip', title: 'Auto: the scale fits what is shown. Fixed: a range you set, and what is beyond it is cut off.' });
  const save = () => { const L = fvStore.get('scale', {}); if (c.lock) L[c.id] = c.lock; else delete L[c.id]; fvStore.set('scale', L); };
  const show = () => { btn.setAttribute('aria-pressed', String(!c.lock)); btn.textContent = c.lock ? 'Fixed' : 'Auto'; range.hidden = !c.lock; if (c.lock) { loIn.value = String(+c.lock[0].toPrecision(4)); hiIn.value = String(+c.lock[1].toPrecision(4)); } };
  btn.addEventListener('click', () => {
    if (c.lock) c.lock = null;
    else { const [lo, hi] = c.range || c.fixed || [-1, 1], { step } = fvTicks(lo, hi); c.lock = [Math.floor(lo / step + 1e-9) * step, Math.ceil(hi / step - 1e-9) * step].map(v => +v.toPrecision(6)); }
    save(); show();
  });
  const edit = () => {
    const lo = parseFloat(loIn.value), hi = parseFloat(hiIn.value), ok = Number.isFinite(lo) && Number.isFinite(hi) && hi > lo;
    if (ok) { c.lock = [lo, hi]; save(); } loIn.classList.toggle('bad', !ok); hiIn.classList.toggle('bad', !ok);
  };
  for (const i of [loIn, hiIn]) { i.addEventListener('change', edit); i.addEventListener('keydown', e => { if (e.key === 'Enter') { edit(); i.blur(); } }); }
  tools.append(range, btn); show();
}
const FV_PAD = { l: 42, r: 8, t: 6, b: 18 };
function fvTAtX(c, x) { const w = c.canvas.clientWidth - FV_PAD.l - FV_PAD.r; return FV.tNow - FV.win + Math.max(0, Math.min(1, (x - FV_PAD.l) / w)) * FV.win; }
function fvTicks(lo, hi, n = 4) {
  const span = hi - lo || 1, raw = span / n, mag = Math.pow(10, Math.floor(Math.log10(raw))), st = [1, 2, 2.5, 5, 10].map(m => m * mag).find(s => span / s <= n + 0.5) || raw;
  const out = []; for (let v = Math.ceil(lo / st) * st; v <= hi + st * 1e-6; v += st) out.push(Math.abs(v) < st * 1e-9 ? 0 : v);
  return { ticks: out, step: st };
}
function fvDrawChart(c, t1) {
  const cv = c.canvas, dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight, win = FV.win;
  if (!W || !H) return;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const t0 = t1 - win, pw = W - FV_PAD.l - FV_PAD.r, ph = H - FV_PAD.t - FV_PAD.b;
  const w = win / Math.max(1, Math.round(pw));   // a column's seconds: one pixel of the window
  let lo = Infinity, hi = -Infinity, any = false;
  for (const s of c.series) {
    const r = FV.rings.get(s.k); if (!r || !r.n) continue;
    if (!s.on) { any ||= r.after(t0) > r.after(t1); continue; }
    fvColumns(r, t0, t1, w); if (FV_COLS.min <= FV_COLS.max) { any = true; lo = Math.min(lo, FV_COLS.min); hi = Math.max(hi, FV_COLS.max); }
  }
  c.card.classList.toggle('no-data', !any);
  if (c.lock) {
    const over = any && hi > c.lock[1], under = any && lo < c.lock[0];
    setText(c.note, over && under ? '▲▼ beyond the scale' : over ? '▲ above the scale' : under ? '▼ below the scale' : '');
    [lo, hi] = c.lock;
  } else {
    setText(c.note, '');
    if (c.fixed) { lo = Math.min(c.fixed[0], lo); hi = Math.max(c.fixed[1], hi); }
    if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
    if (hi - lo < 1e-3) { lo -= 0.5; hi += 0.5; }
    const pad = c.fixed && lo >= c.fixed[0] && hi <= c.fixed[1] ? 0 : (hi - lo) * 0.08; lo -= pad; hi += pad;
  }
  c.range = [lo, hi];
  const { ticks, step } = fvTicks(lo, hi), X = t => FV_PAD.l + (t - t0) / win * pw, Y = v => FV_PAD.t + (1 - (v - lo) / (hi - lo)) * ph;
  const muted = fvCss('--muted'), grid = fvCss('--grid'), gridS = fvCss('--grid-strong');
  g.font = `10px ${fvCss('--f-mono', 'monospace')}`; g.textBaseline = 'middle'; g.textAlign = 'right';
  for (const v of ticks) {
    const y = Math.round(Y(v)) + 0.5; g.strokeStyle = v === 0 ? gridS : grid; g.lineWidth = 1;
    g.beginPath(); g.moveTo(FV_PAD.l, y); g.lineTo(W - FV_PAD.r, y); g.stroke();
    g.fillStyle = muted; g.fillText(step < 0.1 ? v.toFixed(2) : step < 1 ? v.toFixed(1) : v.toFixed(0), FV_PAD.l - 6, y);
  }
  g.textAlign = 'center'; g.textBaseline = 'alphabetic';
  const xs = win <= 5 ? 1 : win <= 30 ? 5 : 60, lag = FV.seen != null ? FV.seen - t1 : 0;
  for (let s = 0; s <= win; s += xs) { const x = X(t1 - s); g.fillStyle = muted; g.fillText(s ? (s >= 60 ? `−${s / 60} min` : `−${s} s`) : lag > 0.05 ? `−${fvAgo(lag)}` : 'now', Math.min(Math.max(x, FV_PAD.l + 14), W - FV_PAD.r - 14), H - 4); }
  if (!any) return;
  g.save(); g.beginPath(); g.rect(FV_PAD.l, FV_PAD.t - 2, pw, ph + 4); g.clip(); g.lineJoin = 'bevel'; g.lineCap = 'butt';   // (round joins cost several times as much, on thousands of points)
  for (const s of c.series) {
    const r = FV.rings.get(s.k); if (!s.on || !r || !r.n) continue;
    g.strokeStyle = s.ref ? fvCss('--trace-ref') : fvCss(s.color); g.lineWidth = s.ref ? 1.5 : s.faint ? 1.25 : 1.75; g.setLineDash(s.ref ? [5, 4] : []);
    g.globalAlpha = s.faint ? 0.4 : 1;   // (faint: the raw beside the filtered)
    // A gap over half a second (or a 30th of the window) breaks the line. Where many samples share a pixel column (the
    // long windows), the column's lowest and highest are drawn, not every sample.
    const n = fvColumns(r, t0, t1, w), K = FV_COLS, gap = Math.max(0.5, win / 30) / w;
    g.beginPath();
    for (let i = 0; i < n; i++) {
      const x = X((K.c[i] + 0.5) * w), y0 = Y(K.a[i]);
      if (!i || K.c[i] - K.c[i - 1] > gap) { g.moveTo(x, y0); if (i === n - 1 || K.c[i + 1] - K.c[i] > gap) g.lineTo(x + 1, y0); } else g.lineTo(x, y0);
      if (K.hi[i] !== K.lo[i]) { g.lineTo(x, Y(K.hi[i])); g.lineTo(x, Y(K.lo[i])); g.lineTo(x, Y(K.z[i])); }
    }
    g.stroke();
  }
  g.globalAlpha = 1; g.setLineDash([]); g.restore();
  if (c.marks) for (const m of FV.marks) {   // (a filter changed here)
    if (m.t < t0 || m.t > t1) continue;
    const x = Math.round(X(m.t)) + 0.5; g.strokeStyle = fvCss('--mark'); g.lineWidth = 1; g.setLineDash([3, 3]);
    g.beginPath(); g.moveTo(x, FV_PAD.t); g.lineTo(x, FV_PAD.t + ph); g.stroke(); g.setLineDash([]);
    g.fillStyle = fvCss('--mark'); g.font = `10px ${fvCss('--f-mono', 'monospace')}`; g.textAlign = x > W - 90 ? 'right' : 'left'; g.fillText(m.text, x + (x > W - 90 ? -4 : 4), FV_PAD.t + 10);
  }
  if (FV.hoverT != null && FV.hoverT >= t0 && FV.hoverT <= t1) {   // the crosshair: every chart, each trace's value there
    const x = Math.round(X(FV.hoverT)) + 0.5; g.strokeStyle = fvCss('--ink-2'); g.lineWidth = 1; g.globalAlpha = 0.6;
    g.beginPath(); g.moveTo(x, FV_PAD.t); g.lineTo(x, FV_PAD.t + ph); g.stroke(); g.globalAlpha = 1;
    for (const s of c.series) {
      const r = FV.rings.get(s.k); if (!s.on || !r) continue; const v = r.at(FV.hoverT); if (v == null || v < lo || v > hi) continue;
      g.beginPath(); g.arc(x, Y(v), 4, 0, 2 * Math.PI); g.fillStyle = s.ref ? fvCss('--trace-ref') : fvCss(s.color); g.fill(); g.lineWidth = 2; g.strokeStyle = fvCss('--panel'); g.stroke();
    }
    g.fillStyle = fvCss('--ink-2'); g.textAlign = x > W - 70 ? 'right' : 'left'; g.font = `11px ${fvCss('--f-mono', 'monospace')}`;
    const ago = FV.hoverT - (FV.seen ?? t1);
    g.fillText(ago > -60 ? `${ago.toFixed(2)} s` : `−${fvAgo(-ago)}`, x + (x > W - 70 ? -6 : 6), FV_PAD.t + 10);
  }
}
// How long ago: 4.2 s, 2:05 min
const fvAgo = s => s < 60 ? `${s.toFixed(1)} s` : `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')} min`;
// Hold (the button, or a click on a chart) or Go on. Go on while the pointer is on a chart: they go on even so, until
// it leaves and comes back.
function fvHold(on) {
  FV.held = !!on; FV.hoverGo = !on && FV.hovering;
  const b = FV.holdBtn; if (b) { b.setAttribute('aria-pressed', String(FV.held)); b.textContent = FV.held ? 'Go on' : 'Hold'; }
}
const fvStill = () => FV.held || (FV.hovering && !FV.hoverGo);
// The charts' moment this frame: still while held or hovered; otherwise the present, reached by a quick replay when
// they were behind (the gap closes about four times over each second, so any lag takes about a second).
function fvAdvance() {
  const now = performance.now(), away = now - (FV.wall || 0) > 500, dt = Math.min(0.1, (now - (FV.wall || now)) / 1000), live = TELEMETRY.sample?.time ?? 0, was = FV.seen;
  FV.wall = now; FV.seen = live;
  if (fvStill()) return;
  // a new source, a reset, or the charts out of sight a while (no frames drawn): straight to the present
  if (was == null || away || live < was || FV.tNow > live) { FV.tNow = live; return; }
  const behind = (was - FV.tNow) + (live - was);   // (it carries on with the samples, and closes the gap besides)
  FV.tNow = behind < 0.02 ? live : Math.min(live, FV.tNow + (live - was) + Math.max(behind * Math.min(1, dt * 4), dt * 2));
}
function fvLegendValues(c, t1) {
  for (const s of c.series) {
    const r = FV.rings.get(s.k), v = r && r.n ? (FV.hoverT != null ? r.at(FV.hoverT) : r.lastT() > t1 - 1 ? r.at(t1) : null) : null;
    setText(s.val, v == null ? '–' : Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2));
  }
}
function fvChartsSection() {
  const sec = document.getElementById('fvChartsSec'); if (!sec || sec.dataset.built) return;
  sec.dataset.built = '1';
  const winSeg = el('div', { class: 'seg seg-xs', role: 'group', 'aria-label': 'How far back' });
  for (const w of FV_WINS) winSeg.append(el('button', { type: 'button', 'aria-pressed': String(w === FV.win), text: w >= 60 ? w / 60 + ' min' : w + ' s', onclick: e => { FV.win = w; fvStore.set('win', w); for (const b of winSeg.children) b.setAttribute('aria-pressed', String(b === e.currentTarget)); } }));
  const pause = FV.holdBtn = el('button', { class: 'btn sm', type: 'button', 'aria-pressed': 'false', text: 'Hold', title: 'Hold the charts where they are (it runs on); Go on replays quickly up to now. A click on a chart does the same.' });
  pause.addEventListener('click', () => fvHold(!FV.held));
  sec.append(el('div', { class: 'fv-bar' }, el('div', { class: 'lab-tabs fv-tabs', role: 'tablist', 'aria-label': 'Which charts' }), el('span', { class: 'fv-spacer' }), winSeg, pause),
    el('div', { class: 'fv-charts' }), el('p', { class: 'hint', text: 'Hover a chart to hold them all and read every trace at that moment; move off and they replay quickly to now. Click a chart to Hold or Go on; click a legend entry to hide it.' }));
  fvBuildCharts();
}

/* ── the motor test ── */
function fvTestKnobs() {
  const R = rtNow(); if (!R) return null;
  const m = R.C.panel.knobs.find(k => k.test === 'motor'), t = R.C.panel.knobs.find(k => k.test === 'throttle');
  return m && t ? { R, m, t } : null;
}
const fvArmed = () => { const R = rtNow(); return R ? !!R.C.panel.knobs.find(k => k.kind === 'switch' && /arm/i.test(k.name) && R.knobs[k.name] > 0.5) : false; };
const fvTestName = i => i === 'all' ? 'All motors' : robotMotors()[i]?.name || `Motor ${i + 1}`;
// Why a motor kept running (no finger on its button) has to stop by itself, or '': the program changed or went to the
// drone or the simulator, someone let go of its knob (Stop, Esc, a new program), Arm, the program stopped, or it takes
// the test but turns nothing (it refused it, or stopped the motors: its own reason is in the console).
function fvTestOver() {
  if (!FV.testKept) return '';
  if (rtNow() !== FV.testR) return 'the program it ran on changed';
  if (fvArmed()) return 'Arm is on';
  if (!runtimeOn()) return '';
  const K = fvTestKnobs(), now = performance.now(), st = runtimeState(); if (!K) return 'the program has no motor test';
  if (FV.testSet && Math.round(K.R.knobs[K.m.name]) !== FV.testSet) return 'it was let go of (Stop, Esc or a new program)';
  if (st && st[0] !== 'Running' && !(FV.testRan && now - FV.testRan < 1500)) return st[0] === 'Ready' ? 'the program was stopped' : `the program is ${st[0]}${st[1] ? ': ' + st[1] : ''}`;
  const u = TELEMETRY.sample?.motors, live = !TELEMETRY.source.live || telemetryAge() < 1, asked = FV.testSet && +document.getElementById('fvTestThr').value >= 0.02;
  const rests = x => Math.abs(x) < 0.01, still = live && u && asked && (FV.test === 'all' ? u.every(rests) : rests(u[FV.test]));
  if (!still || (typeof droneOn !== 'function' || !droneOn()) && typeof running !== 'undefined' && !running) FV.testIdle = 0;   // (a paused simulation turns nothing)
  else if (now - (FV.testIdle ||= now) > 1500) return 'the program doesn\'t spin it: the console says why';
  return '';
}
function fvTestPush() {
  const i = FV.test; if (i == null) return;
  const over = fvTestOver(); if (over) { fvTestStop(`${fvTestName(i)} stopped: ${over}.`); return; }
  const u = +document.getElementById('fvTestThr').value, n = robotMotors().length;
  const say = (text, level = 'warning') => {
    const note = document.getElementById('fvTestWhy');
    if (text && text !== FV.testWhy && level === 'error') {   // (the console: only what stops the test; the rest stays here)
      const target = typeof droneOn === 'function' && droneOn() ? sentence(robotWord()) : 'Simulator';
      const selection = i === 'all' ? 'All motors' : `Motor ${i + 1}`;
      globalThis.liftlabConsole?.write(level, 'Motor test', text, { detail: `${target} · ${selection} · ${Math.round(u * 100)}% test ${fvTestBy()}` });
    }
    FV.testWhy = text;
    setText(note, text);
  };
  if (runtimeOn()) {
    const st = runtimeState();
    const K = fvTestKnobs();
    if (!K) {
      say(!rtNow() ? `No runtime available for the motor test. ${st?.[1] || 'Load the program first.'}`
        : 'The program has no motor test. Add panel sliders marked "test": "motor" and "test": "throttle", then handle them in tick.', 'error');
      return;
    }
    // Run went with this press: the motor is asked for once the program has run a moment. One asked for already as it
    // starts is refused (a held test doesn't come back with a restart: flight-pi.json testBlocked).
    const now = performance.now(), up = !FV.testRan || (st?.[0] === 'Running' && now - (FV.testUp ||= now) >= 300);
    K.R.knobs[K.m.name] = FV.testSet = !up ? 0 : i === 'all' ? n + 1 : i + 1; K.R.knobs[K.t.name] = clamp(u, K.t.min, K.t.max);
    const starting = FV.testRan && performance.now() - FV.testRan < 800;   // (Run went a moment ago: its state follows)
    say(st && st[0] !== 'Running' && !starting ? `The program is ${st[0]}. ${st[1]}` : fvArmed() ? 'Turn Arm off to test the motors.' : fvTestRuns());
  } else {
    say('This program has no motor test: its panel needs a knob marked for it.');
  }
}
const fvTestBy = () => robotFlies() ? 'throttle' : 'power';
const fvTestRuns = () => FV.testKept ? `${fvTestName(FV.test)} ${FV.test === 'all' ? 'keep' : 'keeps'} running until you press again, or Esc.` : '';
// A program stopped by its panic (Stop, Esc, a link gap) sends nothing to the motors: holding a test button runs it
// for as long as the button is held, then stops it again. A program you ran yourself keeps running; one in error
// (stopped: fix it first) and an armed drone are left alone. keep: it runs on after the press, until fvTestStop.
function fvTestStart(i, keep = false) {
  if (keep && fvArmed()) { setText(document.getElementById('fvTestWhy'), 'Turn Arm off to test the motors.'); return; }
  if (FV.test == null) FV.testRan = FV.testUp = 0;   // (from one motor straight to another: the program this test ran stays the test's to stop)
  FV.testWhy = ''; FV.test = i; FV.sel = i === 'all' ? -1 : i; FV.testKept = keep; FV.testR = rtNow(); FV.testSet = FV.testIdle = 0;
  if (runtimeOn() && fvTestKnobs() && !fvArmed() && ['Ready', 'Halted', 'Sleeping'].includes(runtimeState()?.[0])) {
    FV.testRan = performance.now(); runtimeCtl('run');
  }
  bgTimer.clear(FV.testTimer); FV.testTimer = bgTimer.every(fvTestPush, 100);   // (on pace in a hidden tab: a motor may be kept running)
  fvTestPush(); fvTestShow();
}
function fvTestStop(said = '') {
  if (FV.test == null) return;
  const kept = FV.testKept, R = FV.testR, ran = FV.testRan;
  FV.test = null; FV.testKept = false; FV.testR = null; FV.testRan = 0; bgTimer.clear(FV.testTimer);
  const m = R?.C.panel.knobs.find(k => k.test === 'motor'); if (m) R.knobs[m.name] = 0;   // (on the program it ran on, though another may show by now)
  if (ran && rtNow() === R) runtimeCtl('stop');
  if (kept) setText(document.getElementById('fvTestWhy'), said);
  fvTestShow();
}
// The buttons as the test is: the one spinning lit (and pressed, with Keep running on), what a press does in its title.
function fvTestShow() {
  const sec = document.getElementById('fvTestSec'), sw = document.getElementById('fvTestKeep'); if (!sec || !sw) return;
  const keep = !!fvStore.get('testKeep', false); swSwitchShow(sw, keep);
  for (const b of sec.querySelectorAll('[data-test]')) {
    const on = FV.test != null && String(FV.test) === b.dataset.test, name = b.dataset.name;
    b.classList.toggle('held', on);
    if (keep) b.setAttribute('aria-pressed', String(on)); else b.removeAttribute('aria-pressed');
    b.title = !keep ? `Hold to spin ${name}` : on ? `Stop ${name}` : `Spin ${name} until you press again`;
  }
  const only = robotDrives() ? 'Disarmed only, its wheels off the ground.' : 'Disarmed only.', by = fvTestBy();
  setText(document.getElementById('fvTestHow'), keep
    ? `${only} Press a motor's button to run it at this ${by}, again to stop it; another button moves on to that one. Esc, Stop and Arm stop it too.`
    : `${only} Hold a motor's button and it spins at this ${by}; let go and it stops.`);
}
function fvTestSection() {
  const sec = document.getElementById('fvTestSec'); if (!sec) return;
  const names = robotMotors().map(c => c.name || ''), none = !names.length && robotDrives(), key = [robotWord(), none, ...names].join('|');
  if (sec.dataset.k === key) return;
  fvTestStop(); sec.dataset.k = key; sec.textContent = ''; sec.hidden = !names.length && !none;   // (no propeller, no wheel: nothing for it to turn)
  if (none) sec.append(el('h2', { 'data-src': 'you' }, 'Motor test'), el('p', { class: 'hint', text: 'No motor of the flight controller\'s turns a wheel.' }));
  if (!names.length) return;
  const thr = el('input', { type: 'range', id: 'fvTestThr', min: 0, max: 1, step: LL_DEFAULTS.settings.motorTest.step, value: fvStore.get('testThr', LL_DEFAULTS.settings.motorTest.throttle), 'aria-label': `Motor test ${fvTestBy()}` }), val = el('span', { class: 'rt-v' });
  const showThr = () => { val.textContent = Math.round(+thr.value * 100) + '%'; fvStore.set('testThr', +thr.value); }; thr.addEventListener('input', showThr); showThr();
  const keepSw = UI.button({ class: 'rt-switch', type: 'button', id: 'fvTestKeep', 'aria-label': 'Keep running' },
    el('span', { class: 'rt-switch-track ui-switch', 'aria-hidden': 'true' }, el('i')), el('span', { class: 'rt-switch-lbl' }));
  keepSw.addEventListener('click', () => { const on = !fvStore.get('testKeep', false); if (FV.test != null) fvTestStop(`${fvTestName(FV.test)} stopped.`); fvStore.set('testKeep', on); fvTestShow(); });
  const btns = el('div', { class: 'lab-motor-btns' });
  const hold = (b, i) => {
    const keep = () => !!fvStore.get('testKeep', false); let down = false;
    const go = () => { down = true; fvTestStart(i); }, up = () => { if (down) { down = false; fvTestStop(); } };
    b.addEventListener('click', () => { if (keep()) { if (FV.test === i) fvTestStop(`${fvTestName(i)} stopped.`); else fvTestStart(i, true); } });
    b.addEventListener('pointerdown', e => { if (keep()) return; e.preventDefault(); try { b.setPointerCapture(e.pointerId); } catch (x) {} go(); });
    for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) b.addEventListener(ev, up);
    b.addEventListener('keydown', e => { if (!keep() && (e.key === ' ' || e.key === 'Enter')) { e.preventDefault(); if (!e.repeat) go(); } });
    b.addEventListener('keyup', e => { if (!keep() && (e.key === ' ' || e.key === 'Enter')) { e.preventDefault(); up(); } });
    b.addEventListener('blur', up);
  };
  names.forEach((n, i) => { const b = el('button', { type: 'button', 'data-test': i, 'data-name': n || 'M' + (i + 1) }, el('i', { style: `background:var(${fvColor(i)})` }), n || 'M' + (i + 1), el('small', { text: `motor ${i + 1}` })); hold(b, i); btns.append(b); });
  if (names.length > 1) { const b = el('button', { type: 'button', 'data-test': 'all', 'data-name': 'all of them' }, 'All', el('small', { text: `${names.length} motors` })); hold(b, 'all'); btns.append(b); }
  sec.append(el('h2', { 'data-src': 'you' }, 'Motor test'),
    el('p', { class: 'hint', id: 'fvTestHow' }),
    el('label', { class: 'rt-knob' }, el('span', { text: sentence(fvTestBy()) }), thr, val),
    el('div', { class: 'rt-knob fv-keep' }, el('span', { text: 'Keep running' }), keepSw), btns, el('p', { class: 'hint steady', id: 'fvTestWhy', 'aria-live': 'polite' }));
  fvTestShow();
}

/* ── the airframe from above (Ground → Telemetry) ── */
// The design's geometry: each motor where it sits from the design's centre of mass, its full thrust, which way it spins.
// One that stays on the ground: its wheels, how big each looks from above, the way it rolls (as it stands: a caster trails) and
// which of robotMotors() turns it (-1: none), its frame's plate, and what each wheel carries.
function fvGeometry() {
  if (!model) return null; if (!robotFlies()) return fvWheelGeometry();
  const ms = actuators();
  const c0 = model.c, motors = ms.map((c, i) => {
    const P = rotorNow(c, restAngle), r = sub(P.p, c0);
    return { i, name: c.name || 'M' + (i + 1), r, F: c.tmax * Math.max(0, P.d[2]), bend: curveHat(c), cw: spinOf(c) * P.d[2] < 0 };
  });
  const imu = fvImu(), reach = Math.max(0.02, ...motors.map(m => Math.hypot(m.r[0], m.r[1]))), up = motors.reduce((a, m) => a + m.F, 0);
  return { motors, reach, m: model.m, imu: imu ? sub(imu.pos, c0) : null, hover: up > 0 ? model.m * G / up : null };
}
function fvWheelGeometry() {
  const W = wheels(), ms = robotMotors(), c0 = model.c, size = frameWing() ? null : frameDims(), D = envRes?.drive; if (!W.length) return null;
  const list = W.map(c => { const B = wheelBody(c), R = wheelRot(c), j = wheelDrive(c), p = D?.points.find(p => p.c === c); return { c, name: j?.name || c.name || 'Wheel', r: sub(c.pos, c0), f: [R[0], R[3]], l: 2 * wheelSetting(c, 'radius'), w: B.shape === 'ball' ? 2 * wheelSetting(c, 'radius') : wheelSetting(c, 'width'), ball: B.shape === 'ball', i: ms.indexOf(j), load: p ? p.load : 0 }; });
  const imu = fvImu(), corner = w => Math.hypot(Math.abs(w.r[0]) + w.l / 2, Math.abs(w.r[1]) + w.w / 2), own = list.filter(w => w.i >= 0), span = k => own.length > 1 ? Math.max(...own.map(w => w.r[k])) - Math.min(...own.map(w => w.r[k])) : 0;
  return { wheels: list, plate: size && { r: sub([0, 0, 0], c0), l: size[0], w: size[1] }, reach: Math.max(0.02, ...list.map(corner), ...(size ? [Math.hypot(size[0], size[1]) / 2] : [])), m: model.m, imu: imu ? sub(imu.pos, c0) : null, track: span(1), base: span(0) };
}
function fvNiceLen(m) { return [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10].find(x => x >= m) || 20; }
function fvCog(g, x, y, r, color, ring) {
  g.save(); g.lineWidth = 2; g.strokeStyle = ring; g.beginPath(); g.arc(x, y, r + 1.5, 0, 2 * Math.PI); g.stroke();
  g.fillStyle = ring; g.beginPath(); g.arc(x, y, r, 0, 2 * Math.PI); g.fill(); g.fillStyle = color;
  for (const a of [0, Math.PI]) { g.beginPath(); g.moveTo(x, y); g.arc(x, y, r, a - Math.PI / 2, a); g.closePath(); g.fill(); }
  g.lineWidth = 1.5; g.strokeStyle = color; g.beginPath(); g.arc(x, y, r, 0, 2 * Math.PI); g.stroke(); g.restore();
}
const FV_COG_ZOOM = 4;
function fvDrawAirframe(cv, geo, u, at) {
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight; if (!W || !H) return [];
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const ink = fvCss('--ink'), muted = fvCss('--muted'), line = fvCss('--line-strong'), panel = fvCss('--panel'), panel2 = fvCss('--panel-2');
  if (!geo) { g.fillStyle = muted; g.font = `12px ${fvCss('--f-body', 'sans-serif')}`; g.textAlign = 'center'; g.fillText(robotFlies() ? 'No motors on the design yet' : 'No propellers and no wheels', W / 2, H / 2); return []; }
  if (geo.wheels) return fvDrawWheels(g, geo, u, W, H);
  const n = geo.motors.length, cx = W / 2, cy = H / 2 + 6;
  let dmin = Infinity;
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) { const a = geo.motors[i].r, b = geo.motors[j].r; dmin = Math.min(dmin, Math.hypot(a[0] - b[0], a[1] - b[1])); }
  if (!Number.isFinite(dmin) || dmin < 1e-3) dmin = geo.reach;
  const fit = Math.min(W, H - 34) / 2 - 6, s0 = fit / (geo.reach + 0.42 * dmin), rDisc = Math.max(12, Math.min(34, 0.36 * dmin * s0)), s = (fit - rDisc) / geo.reach;
  const P = r => [cx - r[1] * s, cy - r[0] * s];   // x forward is up, y left is left
  g.strokeStyle = muted; g.fillStyle = muted; g.lineWidth = 1.5;
  const ay0 = cy - geo.reach * s * 0.35, ay1 = cy - geo.reach * s * 0.62;
  g.beginPath(); g.moveTo(cx, ay0); g.lineTo(cx, ay1); g.stroke();
  g.beginPath(); g.moveTo(cx, ay1); g.lineTo(cx - 4.5, ay1 + 7); g.lineTo(cx + 4.5, ay1 + 7); g.closePath(); g.fill();
  g.font = `10px ${fvCss('--f-mono', 'monospace')}`; g.textAlign = 'center'; g.fillText('front', cx, 12);
  g.strokeStyle = line; g.lineWidth = 3; g.lineCap = 'round';
  for (const m of geo.motors) { const [x, y] = P(m.r); g.beginPath(); g.moveTo(cx, cy); g.lineTo(x, y); g.stroke(); }
  g.fillStyle = panel2; g.strokeStyle = line; g.lineWidth = 1.5; g.beginPath(); g.arc(cx, cy, Math.max(8, rDisc * 0.45), 0, 2 * Math.PI); g.fill(); g.stroke();
  const hits = [];
  geo.motors.forEach((m, i) => {
    const [x, y] = P(m.r), col = fvCss(fvColor(i)), known = u && Number.isFinite(u[i]), v = known ? clamp(u[i], 0, 1) : 0, sel = i === FV.sel || FV.test === 'all';
    g.fillStyle = panel; g.strokeStyle = sel ? ink : line; g.lineWidth = sel ? 2.5 : 1.5;
    g.beginPath(); g.arc(x, y, rDisc, 0, 2 * Math.PI); g.fill(); g.stroke();
    g.globalAlpha = 0.16 + 0.5 * v; g.fillStyle = col; g.beginPath(); g.arc(x, y, rDisc - 5, 0, 2 * Math.PI); g.fill(); g.globalAlpha = 1;
    // its command: a ring from the top, clockwise, as far as the command goes (half way round at 50%)
    g.strokeStyle = col; g.lineWidth = 4; g.lineCap = 'butt';
    if (v > 0) { g.beginPath(); g.arc(x, y, rDisc - 2.5, -Math.PI / 2, -Math.PI / 2 + v * 2 * Math.PI); g.stroke(); }
    // its spin: an arc outside the disc, its arrow the way the prop turns seen from above
    const a0 = -Math.PI * 0.95, a1 = -Math.PI * 0.55, rr = rDisc + 5, ae = m.cw ? a1 : a0, ex = x + rr * Math.cos(ae), ey = y + rr * Math.sin(ae), td = m.cw ? ae + Math.PI / 2 : ae - Math.PI / 2;
    g.strokeStyle = muted; g.fillStyle = muted; g.lineWidth = 1.25; g.lineCap = 'round';
    g.beginPath(); g.arc(x, y, rr, a0, a1); g.stroke();
    g.beginPath(); g.moveTo(ex + 5 * Math.cos(td), ey + 5 * Math.sin(td)); g.lineTo(ex + 4 * Math.cos(td + 2.2), ey + 4 * Math.sin(td + 2.2)); g.lineTo(ex + 4 * Math.cos(td - 2.2), ey + 4 * Math.sin(td - 2.2)); g.closePath(); g.fill();
    g.fillStyle = ink; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.font = `600 ${rDisc > 22 ? 12 : 10}px ${fvCss('--f-body', 'sans-serif')}`; g.fillText(m.name.length > 6 ? `M${i + 1}` : m.name, x, y - (rDisc > 18 ? 6 : 0));
    if (rDisc > 18) { g.font = `11px ${fvCss('--f-mono', 'monospace')}`; g.fillStyle = muted; g.fillText(known ? `${Math.round(v * 100)}%` : '–', x, y + 8); }
    g.textBaseline = 'alphabetic';
    hits.push({ i, x, y, r: rDisc });
  });
  if (geo.imu) { const [x, y] = P(geo.imu); g.strokeStyle = muted; g.lineWidth = 1.25; g.strokeRect(x - 4, y - 4, 8, 8); }
  if (at) {   // where the weight really sits, drawn FV_COG_ZOOM times as far off as it is: a few millimetres wouldn't show
    const z = Math.min(FV_COG_ZOOM * s, 0.6 * geo.reach * s / Math.max(1e-6, Math.hypot(at[0], at[1]))), x = cx - at[1] * z, y = cy - at[0] * z;
    g.strokeStyle = muted; g.lineWidth = 1.25; g.beginPath(); g.moveTo(cx - 4, cy); g.lineTo(cx + 4, cy); g.moveTo(cx, cy - 4); g.lineTo(cx, cy + 4); g.moveTo(cx, cy); g.lineTo(x, y); g.stroke();
    fvCog(g, x, y, 6, fvCss('--mark', ink), panel);
  } else fvCog(g, cx, cy, 6, fvCss('--ink-2', ink), panel);
  fvScaleBar(g, geo.reach, s, H);
  return hits;
}
function fvScaleBar(g, reach, s, H) {
  const len = fvNiceLen(reach * 0.5), px = len * s, muted = fvCss('--muted');
  g.strokeStyle = muted; g.fillStyle = muted; g.lineWidth = 1.25; g.lineCap = 'butt';
  g.beginPath(); g.moveTo(10, H - 10); g.lineTo(10 + px, H - 10); g.moveTo(10, H - 14); g.lineTo(10, H - 6); g.moveTo(10 + px, H - 14); g.lineTo(10 + px, H - 6); g.stroke();
  g.font = `10px ${fvCss('--f-mono', 'monospace')}`; g.textAlign = 'left'; g.fillText(len < 1 ? `${Math.round(len * 100)} cm` : `${len} m`, 14 + px, H - 7);
}
// A robot on its wheels, from above: its plate, each wheel as big as it is, and on a driven one its command, from its middle
// towards the way it drives the robot
function fvDrawWheels(g, geo, u, W, H) {
  const ink = fvCss('--ink'), muted = fvCss('--muted'), line = fvCss('--line-strong'), panel = fvCss('--panel'), panel2 = fvCss('--panel-2'), cx = W / 2, cy = H / 2 + 6, s = (Math.min(W * 0.62, H - 40) / 2) / geo.reach, hits = [];
  const P = r => [cx - r[1] * s, cy - r[0] * s], mono = px => `${px}px ${fvCss('--f-mono', 'monospace')}`;
  g.fillStyle = muted; g.font = mono(10); g.textAlign = 'center'; g.fillText('front', cx, 12); g.beginPath(); g.moveTo(cx, 16); g.lineTo(cx - 4.5, 23); g.lineTo(cx + 4.5, 23); g.closePath(); g.fill();
  if (geo.plate) { const [x, y] = P(geo.plate.r); g.fillStyle = panel2; g.strokeStyle = line; g.lineWidth = 1.5; g.beginPath(); g.roundRect(x - geo.plate.w * s / 2, y - geo.plate.l * s / 2, geo.plate.w * s, geo.plate.l * s, 5); g.fill(); g.stroke(); }
  for (const w of geo.wheels) {
    const [x, y] = P(w.r), l = Math.max(10, w.l * s), b = Math.max(6, w.w * s), own = w.i >= 0, col = own ? fvCss(fvColor(w.i)) : muted, sel = own && (w.i === FV.sel || FV.test === 'all'), known = own && u && Number.isFinite(u[w.i]), v = known ? clamp(u[w.i], -1, 1) : 0;
    g.save(); g.translate(x, y); g.rotate(-Math.atan2(w.f[1], w.f[0]));   // (up: the way it rolls)
    g.fillStyle = panel; g.strokeStyle = sel ? ink : own ? col : line; g.lineWidth = sel ? 2.5 : 1.5; g.beginPath(); if (w.ball) g.arc(0, 0, b / 2, 0, 2 * Math.PI); else g.roundRect(-b / 2, -l / 2, b, l, Math.min(4, b / 2)); g.fill(); g.stroke();
    if (own) { g.save(); g.clip(); g.globalAlpha = 0.18; g.fillStyle = col; g.fillRect(-b / 2, -l / 2, b, l); g.globalAlpha = 0.85; g.fillRect(-b / 2, Math.min(0, -v * l / 2), b, Math.abs(v) * l / 2); g.restore(); }
    g.restore();
    const side = w.r[1] > geo.reach * 0.12 ? -1 : w.r[1] < -geo.reach * 0.12 ? 1 : 0, tx = side ? x + side * (b / 2 + 8) : x, ty = side ? y : y + l / 2 + 14;
    g.textAlign = side < 0 ? 'right' : side > 0 ? 'left' : 'center'; g.fillStyle = ink; g.font = `600 11px ${fvCss('--f-body', 'sans-serif')}`; g.fillText(w.name.length > 14 ? w.name.slice(0, 13) + '…' : w.name, tx, ty);
    if (own) { g.font = mono(11); g.fillStyle = muted; g.fillText(known ? `${Math.round(v * 100) || 0}%` : 'off', tx, ty + 14); hits.push({ i: w.i, x, y, r: Math.max(16, l / 2) }); }
  }
  if (geo.imu) { const [x, y] = P(geo.imu); g.strokeStyle = muted; g.lineWidth = 1.25; g.strokeRect(x - 4, y - 4, 8, 8); }
  fvCog(g, cx, cy, 6, fvCss('--ink-2', ink), panel); fvScaleBar(g, geo.reach, s, H);
  return hits;
}
// Ground → Telemetry's Airframe instrument (gs-ui.js puts it first among the instruments)
function fvAirframeNode() {
  const cv = el('canvas', { class: 'fv-airframe', id: 'fvAirframe', role: 'img', 'aria-label': 'Airframe and motor spin directions viewed from above', 'data-robot-label': 'The robot from above, with what its wheels are told' });
  cv.addEventListener('click', e => { const r = cv.getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top, h = FV.hits.find(q => Math.hypot(q.x - x, q.y - y) <= q.r); FV.sel = h ? (FV.sel === h.i ? -1 : h.i) : -1; });
  return el('section', { class: 'gs-instrument fv-airframe-box' }, el('h3', {}, el('span', { text: 'Airframe', 'data-robot-text': 'Robot' })), cv,
    el('div', { class: 'lab-cog-legend' },
      el('span', { class: 'fv-cog-flown', 'data-robot': 'fly', title: 'Where the motors say the weight sits, from the last flight. A weak motor or propeller shows here too.' }, el('i', { style: '--c:var(--mark)' }), `centre of mass in flight (offset ×${FV_COG_ZOOM})`),
      el('span', { class: 'fv-cog-design' }, el('i', { style: '--c:var(--ink-2)' }), 'centre of mass (the design\'s)'), el('span', { class: 'fv-cog-cross' }, el('u', { text: '+' }), 'the design\'s'), el('span', {}, el('s'), 'IMU')),
    el('dl', { class: 'lab-facts', id: 'fvFacts' }));
}
let fvGeoKey = '', fvGeo = null;
const fvBalance = new Balance();
function fvGeoNow() {
  const key = robotFlies() ? JSON.stringify([actuators().map(c => [c.pos, c.tmax, c.spin, c.tilt, c.az, c.push, c.name]), model && model.c, model && model.m])
    : JSON.stringify([designRevision, typesRev, wheels(), robotMotors().map(j => j.name), model && model.c, envRes?.drive?.points.map(p => p.load)]);
  if (key !== fvGeoKey) { fvGeoKey = key; fvGeo = fvGeometry(); fvBalance.reset(); }
  return fvGeo;
}
// (every reading counts, the gauge in sight or not; another source, another drone)
TELEMETRY.listeners.add(s => { if (!s) fvBalance.reset(); else if (s.motors && fvGeoNow()?.motors) fvBalance.add(s.time, fvGeo.motors, s.motors, balanceFlying(s), s.gyro); });
function fvAirframeFrame() {
  const cv = document.getElementById('fvAirframe'); if (!cv || !cv.offsetParent) return;
  fvGeoNow();
  // the motors' commands (0–1) from whichever source shows: the simulator's or the drone's telemetry
  const smp = TELEMETRY.sample, u = smp && (!TELEMETRY.source.live || telemetryAge() < 1) ? smp.motors : null;   // (a real drone's go stale; a paused simulation's stay)
  const at = fvBalance.at; FV.hits = fvDrawAirframe(cv, fvGeo, u, at);
  cv.closest('section').classList.toggle('cog-flown', !!at);
  const dl = document.getElementById('fvFacts'), G0 = fvGeo;
  if (dl && G0?.wheels) {
    const all = G0.wheels.reduce((s, w) => s + w.load, 0), cm = x => `${(x * 100).toFixed(1)} cm`;
    syncKv(dl, [['Mass', `${(G0.m * 1000).toFixed(0)} g`], ...(G0.track > 0.001 ? [['Track', cm(G0.track)]] : []), ...(G0.base > 0.001 ? [['Wheelbase', cm(G0.base)]] : []), ...(all > 0 ? [['Weight on', G0.wheels.map(w => `${w.name} ${Math.round(100 * w.load / all)}%`).join(' · ')]] : [])]);
  } else if (dl) syncKv(dl, G0 ? [['Mass', `${(G0.m * 1000).toFixed(0)} g`], ['Span', `${(G0.reach * 200).toFixed(1)} cm`], ['Hover needs', G0.hover ? `${(G0.hover * 100).toFixed(0)}% of full thrust` : '–'],
    ...(at ? [['Weight sits', balanceSays(at)]] : []), ['Spin', G0.motors.map(m => `${m.name.length > 6 ? 'M' + (m.i + 1) : m.name} ${m.cw ? 'CW' : 'CCW'}`).join(' · ')]] : []);
}

/* ── each frame ── */
// The charts never take more than about a quarter of the page's time: the page also sends the drone its knobs, twenty
// times a second, and answers clicks. A chart is drawn again only when it would look different (it scrolled by half a
// pixel, or something on it changed), only where it can be seen, and the next draw waits three times as long as the last
// one took. What it took is the drawing here and, after a draw, how late the next frame came (the browser's own part).
const FV_REST = 3, FV_REST_MAX = 400;   // [times the last draw], [ms]
FV.pace = { next: 0, frame: 0, drew: false, cost: 0 };
function fvDraw() {
  const P = FV.pace, now = performance.now(), late = now - P.frame; P.frame = now;
  if (P.drew) { P.drew = false; if (late < 1000) { P.cost = Math.max(P.cost, late - 20); P.next = P.start + P.cost + Math.min(FV_REST_MAX, FV_REST * P.cost); } }   // (over a second: a hidden tab, not the drawing)
  if (now < P.next) return;
  const t1 = FV.tNow, dark = document.documentElement.dataset.theme, top = `${FV.win}|${FV.hoverT}|${dark}|${devicePixelRatio}|${FV.seen - t1 > 0.05 ? (FV.seen - t1).toFixed(1) : ''}`;
  for (const c of FV.charts) {
    const r = c.card.getBoundingClientRect(); if (!r.height || r.bottom < 0 || r.top > innerHeight) { c.drawn = ''; continue; }
    const px = FV.win / Math.max(1, r.width), key = `${top}|${Math.round(r.width)}x${Math.round(r.height)}|${c.lock}|${c.series.map(s => +s.on).join('')}`;
    if (c.drawn === key && Math.abs(t1 - c.drawnT) < px / 2) continue;
    c.drawn = key; c.drawnT = t1; P.drew = true;
    fvDrawChart(c, t1);
  }
  if (now - (P.vals || 0) > 100 || FV.hoverT !== P.hoverT) { P.vals = now; P.hoverT = FV.hoverT; for (const c of FV.charts) if (c.drawn) fvLegendValues(c, t1); }   // (ten times a second: as fast as they can be read)
  P.start = now; P.cost = performance.now() - now; P.next = now + P.cost + Math.min(FV_REST_MAX, FV_REST * P.cost);
}
function fvFrame() {
  try {
    const flight = document.getElementById('rpane-flight'), sec = document.getElementById('fvChartsSec');
    if (flight && !flight.hidden && sec) {
      fvChartsSection(); fvTestSection();
      if (fvKey() !== FV.builtKey) fvBuildCharts();
      setText(document.getElementById('fvTelemetrySource'), telemetryTitle());
      fvAdvance();
      fvDraw();
    }
    fvAirframeFrame();
  } catch (e) { console.error(e); }
  requestAnimationFrame(fvFrame);
}
requestAnimationFrame(fvFrame);
// A held button lets go when the window loses the keyboard; a motor kept running goes on, and Esc stops either.
window.addEventListener('blur', () => { if (!FV.testKept) fvTestStop(); });
window.addEventListener('keydown', e => { if (e.key === 'Escape' && FV.test != null) fvTestStop(`${fvTestName(FV.test)} stopped (Esc).`); }, true);
