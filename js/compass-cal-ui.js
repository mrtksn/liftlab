'use strict';
// The compass's calibration (Computers → Calibration, step 4; the maths: compass-cal.js): the drone turned once, slowly,
// flat on a table, props off, away from metal. It follows the drone's telemetry (the compass, the gyro, the
// accelerometer) while the ring fills, then shows what it found: what the drone itself adds to the field (its offsets),
// how the compass really sits (tilted against the design's mount) and its gains, and how far its headings were from the
// gyro's before and after. Apply keeps it in the design: the compass's mount, and with its wiring mag_bias and
// mag_scale (Send wiring puts them on the drone). It reads the compass as the ESP32 gives it, with the design's
// settings: those must be on the drone. Only on the real drone: the simulator's compass reads as the design says.

const ccal = { id: null, on: false, run: 0, R: null, old: null, res: null, msg: '', tone: '', applied: false };
const CCAL_TIME = LL_DEFAULTS.settings.calibration.compass.giveUp;   // given up after [s]
const ccalNote = (msg, tone = '') => { ccal.msg = msg; ccal.tone = tone; renderCompassCal(); };
const calCompass = () => { const C = computers(); return sensorsOf('mag').find(c => hardwarePart(C, c, cfg.comps).driver !== 'none') || null; };   // (the design's compass, if it's a real device)
const ccalPart = () => sensorsOf('mag').find(c => c.id === ccal.id) || null;
// What the ESP32 has for it now, by the design (raw → drone, its offsets and gains)
function ccalOld(c) {
  const p = hardwarePart(computers(), c, cfg.comps), three = (s, d) => { const v = String(s || d).split(',').map(Number); return v.length === 3 && v.every(Number.isFinite) ? v : d.split(',').map(Number); };
  return { matrix: knownMount(c), bias: three(p.bias, '0,0,0'), scale: three(p.scale, '1,1,1') };
}
// Why it can't start now, or ''
function ccalWhyNot() {
  if (!droneOn()) return 'Connect to the drone first (top right): it turns the real compass.';
  if (cardDroneRunning()) return 'The drone\'s program is running: press Stop motors first, props off.';
  if (!scalImu()) return 'This design has no IMU.';
  if (fcalApart()) return '';                          // (said with its button)
  if (typeof tkOff === 'function' && tkOff().has('s:mag')) return 'The compass isn\'t in the telemetry: tick Compass in Control → Telemetry.';
  if (dlAsleep()) return '';                           // (Start wakes it, and looks again)
  const f = DL.rt && DL.rt.tel; if (!f || f.length < DL_T.S + 12) return 'Waiting for the drone\'s telemetry.';
  if (!(f[DL_T.S + 8] > 0.5)) return 'The drone reads no compass: Send wiring with its driver set, and check the ESP32\'s show.';
  return '';
}

async function ccalStart() {
  if (ccal.on || CAL.busy) return;
  if (droneOn() && !await dlAwake()) { ccalNote('The ESP32 doesn\'t wake: is it powered?', 'bad'); return; }
  const c = ccalPart(), why = ccalWhyNot(); if (!c || why || fcalApart()) { ccalNote(why, 'bad'); return; }
  const run = ++ccal.run, R = CompassCal.start(knownMount(scalImu()));
  Object.assign(ccal, { on: true, R, old: ccalOld(c), res: null, applied: false }); ccalNote('Turn it slowly, flat on the table, all the way round.');
  const S = DL_T.S;
  DL.watch = f => { if (ccal.run === run && f.length >= S + 12) CompassCal.feed(R, { t: f[DL_T.TIME], gyro: Array.from(f.subarray(S + 1, S + 4)), acc: Array.from(f.subarray(S + 4, S + 7)), mag: f[S + 8] > 0.5 ? Array.from(f.subarray(S + 9, S + 12)) : null }); };
  const live = () => ccal.on && ccal.run === run, t0 = performance.now();
  const end = (msg, tone) => { if (ccal.run !== run) return; ccal.on = false; DL.watch = null; ccalNote(msg, tone); };
  while (live()) {
    await new Promise(r => setTimeout(r, 250)); if (!live()) return;
    if (!droneOn()) return end('The link to the drone went.', 'bad');
    if (cardDroneRunning()) return end('Stopped: the drone\'s program was started.', 'bad');
    const p = CompassCal.progress(R), t = (performance.now() - t0) / 1000;
    if (CompassCal.done(R)) {
      const r = ccal.res = CompassCal.solve(R, ccal.old);
      return end(r.why ? `Not kept: ${r.why}.` : `Measured.${r.say ? ' ' + r.say[0].toUpperCase() + r.say.slice(1) + ': the mount is put right with it.' : ''} Apply keeps it.`, r.why ? 'bad' : 'ok');
    }
    if (t > 4 && !p.readings) return end('No compass readings come: is it on the telemetry, and wired?', 'bad');
    if (t > CCAL_TIME) return end(`Not a whole turn in ${CCAL_TIME} s: start again, and turn it all the way round.`, 'bad');
    renderCompassCal();
  }
}
function ccalStop() { if (!ccal.on) return; ccal.on = false; ccal.run++; DL.watch = null; ccalNote('Stopped.'); }
function ccalApply() {
  const c = ccalPart(), r = ccal.res; if (!c || !r || r.why) return;
  const s = CompassCal.settings(r);
  // the part's mount, so that its pose on the drone times the mount is the measured one
  c.mount = eulerFromR(m3m(m3T(poseOf(c, restAngle).R), s.matrix)).map(x => +x.toFixed(2) || 0); c.known = true;
  edited(c, 'mount');
  editWiring(w => { w.parts[c.id] = { ...w.parts[c.id], bias: s.bias, scale: s.scale, magCalAt: Date.now() }; }, c.id);
  ccal.applied = true; ccalNote('Saved in the design. Put it on the drone below (Send wiring: its ESP32 restarts).', 'ok'); calRender();
}
function ccalUseProgramMount() {
  const P = fcalProgramMount(); if (!scalImu() || !P) return;
  calSetMount(P, null, true);
  ccalNote('The IMU\'s mount in the design is the flight program\'s calibration now.', 'ok');
}
// The ring: the turn in slices, filled as they're covered; inside, the readings seen from above (the drone's front up)
function ccalDrawing(R) {
  const NS = 'http://www.w3.org/2000/svg', sv = (t, a) => { const n = document.createElementNS(NS, t); for (const [x, v] of Object.entries(a)) n.setAttribute(x, v); return n; };
  const g = sv('svg', { viewBox: '0 0 200 200', class: 'ccal-draw', role: 'img', 'aria-label': `${Math.round(CompassCal.progress(R).covered * 100)}% of the turn covered` });
  const B = CompassCal.BINS, arc = k => { const a0 = 2 * Math.PI * k / B + 0.03, a1 = 2 * Math.PI * (k + 1) / B - 0.03, p = (a, r) => `${100 - r * Math.sin(a)} ${100 - r * Math.cos(a)}`;
    return `M${p(a0, 94)} A94 94 0 0 0 ${p(a1, 94)} L${p(a1, 80)} A80 80 0 0 1 ${p(a0, 80)} Z`; };
  for (let k = 0; k < B; k++) g.append(sv('path', { d: arc(k), class: 'ccal-slice' + (R.bins[k] >= CompassCal.READINGS ? ' is-done' : R.bins[k] ? ' is-some' : '') }));
  const pts = R.pts.slice(-400), big = Math.max(1, ...pts.map(p => Math.hypot(p.m[0], p.m[1])));
  for (const p of pts) g.append(sv('circle', { cx: 100 - p.m[1] / big * 70, cy: 100 - p.m[0] / big * 70, r: 1.6, class: 'ccal-dot' }));
  g.append(sv('circle', { cx: 100, cy: 100, r: 2.5, class: 'ccal-mid' }));
  return g;
}
function renderCompassCal() {
  const box = $('#compassCal'); if (!box) return;
  const c = calCompass(); if (!ccal.on) ccal.id = c ? c.id : null;
  if (!c) { box.textContent = ''; box.append(el('p', { class: 'hint', text: 'This design has no compass with a real device (Computers → its board → the compass\'s Device / driver).' })); return; }
  const focus = document.activeElement && box.contains(document.activeElement) ? document.activeElement.dataset.focusKey : null;
  const r = ccal.res, apart = ccal.on ? 0 : fcalApart(), why = ccal.on || CAL.busy ? '' : ccalWhyNot();
  box.textContent = '';
  box.append(el('p', { class: 'hint', text: `Finds what the drone adds to the compass (${c.name}: the motors' magnets, steel), how it really sits, and its gains, from one slow turn flat on a table. Props off, away from metal. It reads with the compass settings the design has on the drone.` }));
  if (apart) box.append(el('p', { class: 'ui-status warn', text: `The flight program's own calibration and the IMU's mount in the design are ${apart.toFixed(0)}° apart: the compass has to be measured against the program's.` }),
    el('div', { class: 'design-tools' }, UI.button({ class: 'btn sm primary', type: 'button', 'data-focus-key': 'ccal-mount', text: 'Use the program\'s calibration', onclick: ccalUseProgramMount })));
  else if (why) box.append(el('p', { class: 'hint warn', text: why }));
  if (ccal.R && (ccal.on || r)) box.append(ccalDrawing(ccal.R));
  if (ccal.on) { const p = CompassCal.progress(ccal.R); box.append(el('p', { class: 'hint ccal-says', text: `${Math.round(p.covered * 100)}% · ${Math.abs(p.turned).toFixed(0)}° · ${p.readings} readings${p.lifted > 20 ? ' · keep it flat' : ''}` })); }
  if (ccal.msg) box.append(el('p', { class: 'ui-status' + (ccal.tone ? ' ' + (ccal.tone === 'ok' ? 'good' : ccal.tone) : ''), role: 'status', text: ccal.msg }));
  if (r && Number.isFinite(r.after)) {
    const row = (k, v) => el('tr', {}, el('th', { text: k }), el('td', { text: v }));
    box.append(el('table', { class: 'ccal-res' },
      row('Headings off the gyro', `${r.before.toFixed(1)}° → ${r.after.toFixed(1)}°`),
      row('The drone\'s own field', `${Math.hypot(...r.centre).toFixed(1)} µT`),
      row('Tilted against the design', `${r.tilt.toFixed(1)}°`),
      row('Squashed', `${(r.ellipse * 100).toFixed(0)}%${r.gains ? ', gains put right' : r.ellipse > 0.03 ? ' (its axes aren\'t along the drone\'s: left)' : ''}`),
      row('Level field', `${r.field.toFixed(1)} µT`)));
  }
  const tools = el('div', { class: 'design-tools' }, ccal.on
    ? UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'ccal-go', text: 'Stop', onclick: ccalStop })
    : UI.button({ class: 'btn sm' + (r && !r.why || apart ? '' : ' primary'), type: 'button', 'data-focus-key': 'ccal-go', disabled: !!why || !!apart || !!CAL.busy || undefined, text: r ? 'Measure again' : 'Start', onclick: ccalStart }));
  if (r && !r.why && !ccal.on) tools.append(UI.button({ class: 'btn sm' + (ccal.applied ? '' : ' primary'), type: 'button', 'data-focus-key': 'ccal-apply', disabled: ccal.applied || !!CAL.busy || undefined, text: 'Apply', title: 'Keep it in the design', onclick: ccalApply }));
  box.append(tools);
  if (focus) { const f = box.querySelector(`[data-focus-key="${focus}"]`); if (f && !f.disabled) f.focus(); }
}
// While it's open, what stands in the way follows the drone (connected, its program stopped, the compass coming).
{ let seen = ''; setInterval(() => { const f = $('#compassCalFold'); if (!f || !f.open || ccal.on || CAL.busy) return; const w = `${ccalWhyNot()}|${Math.round(fcalApart())}|${droneOn()}`; if (w !== seen) { if (seen && ccal.tone === 'bad') ccal.msg = ''; seen = w; renderCompassCal(); } }, 500); }
