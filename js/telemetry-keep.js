'use strict';
// Which of the drone's telemetry values come to this page (Control → Telemetry). Each value is room on the link: on a
// slow radio fewer of them leave room for the rest. The page tells the Pi in its hello ('h' 2, runner/pi/lab_tap.h):
// a mask for the ESP32's record (its sensors s, its outputs, what tick shows) and one for the Pi program's. The Pi then
// sends records with values left out (LAB_TEL_KEPT, LAB_PI_TEL_KEPT); here they become whole records again, the values
// left out NaN (nothing reads them as numbers: the charts skip them), before anything else hears them. The flight log
// on the Pi keeps every value whatever is chosen.
// The choice is a list of what is left out, by name (so it outlives a change of the program): s:imu and the other
// sensor groups, out (the outputs), show:NAME, pi.s, pi.out, pi.show:NAME. Changing it here changes the stream at
// once; Save makes it the design's (computers().ground.telemetry), which the drone link starts with.

const TK_T = { NOUT: 9, NSHOW: 10, S: 11 }, TK_SN = 21;   // (rt_core.h's telemetry)
// The ESP32's sensors in groups (RT_S_FIELDS): t, panic, linkAge and outputs always go
const TK_SENSORS = [
  { id: 's:imu', label: 'IMU', about: 'gyro and accelerometer: the Gyro and Accelerometer charts, LiftLab\'s own attitude', bits: [1, 2, 3, 4, 5, 6, 7] },
  { id: 's:mag', label: 'Compass', about: 'the magnetometer: the Compass chart', bits: [8, 9, 10, 11] },
  { id: 's:baro', label: 'Barometer', about: 'the Height chart\'s barometer', bits: [12, 13, 14] },
  { id: 's:range', label: 'Rangefinder', about: 'the ESP32\'s own (the Pi\'s comes apart)', bits: [15, 16] },
  { id: 's:battery', label: 'Battery', about: 'the ESP32\'s battery reading', bits: [17] },
];
const TK = { off: null, bytes: 0, since: 0, rate: null };   // off: the choice in use (null: the design's); rate: what came [bytes/s]

const tkSaved = () => { const t = computers().ground.telemetry; return Array.isArray(t?.off) ? t.off.filter(x => typeof x === 'string') : []; };
const tkOff = () => TK.off || new Set(tkSaved());
const tkSame = (a, b) => a.size === b.size && [...a].every(x => b.has(x));
const tkIsSaved = () => tkSame(tkOff(), new Set(tkSaved()));

// The six masks for a panel ({ show, pi: { show } }): the ESP32's s, outputs, show; the Pi program's s, outputs, show.
// A bit set: it goes. Values past the panel's (a program the page doesn't know) go.
function tkMasks(off, panel) {
  const m = new Uint32Array(6).fill(0xFFFFFFFF), clear = (g, i) => { if (i < 32) m[g] &= ~(1 << i) >>> 0; };
  for (const s of TK_SENSORS) if (off.has(s.id)) s.bits.forEach(i => clear(0, i));
  if (off.has('out')) m[1] = 0;
  (panel?.show || []).forEach((n, i) => { if (off.has('show:' + n)) clear(2, i); });
  if (off.has('pi.s')) m[3] = 1;   // (its clock alone)
  if (off.has('pi.out')) m[4] = 0;
  (panel?.pi?.show || []).forEach((n, i) => { if (off.has('pi.show:' + n)) clear(5, i); });
  return m;
}
// The hello's bytes: 'h' 2 HZ FLAGS and the masks when the Pi takes them (its 'i' says 128), else 'h' 1 as ever
function tkHello(hz, flags, info, panel) {
  if (!info || !(info.flags & 128)) return Uint8Array.of(0x68, 1, hz, flags);
  const b = new Uint8Array(28); b.set([0x68, 2, hz, flags]); new Uint32Array(b.buffer, 4, 6).set(tkMasks(tkOff(), panel));
  return b;
}
// A record with values left out (its header, six 16-bit halves of the masks, the values kept) as a whole one; null if it isn't one
function tkWhole(f) {
  if (f.length < TK_T.S + 6) return null;
  const h = new Uint32Array(f.buffer, f.byteOffset + TK_T.S * 4, 6), m = [0, 1, 2].map(g => (h[2 * g] | h[2 * g + 1] << 16) >>> 0);
  const nOut = f[TK_T.NOUT], nShow = f[TK_T.NSHOW], len = [TK_SN, nOut, nShow];
  if (!Number.isInteger(nOut) || !Number.isInteger(nShow) || nOut < 0 || nShow < 0 || nOut > 32 || nShow > 32) return null;
  const out = new Float32Array(TK_T.S + TK_SN + nOut + nShow).fill(NaN); out.set(f.subarray(0, TK_T.S));
  let at = TK_T.S + 6, to = TK_T.S;
  for (let g = 0; g < 3; g++) for (let i = 0; i < len[g]; i++, to++) if (m[g] >>> i & 1) { if (at >= f.length) return null; out[to] = f[at++]; }
  return at === f.length ? out : null;
}
// A batch from the Pi ('b'), its records with values left out made whole (0xA8 → 0x8B, 0xA9 → 0xA4); the bytes that
// came are counted for the rate shown. The same buffer when it has none.
function tkExpand(buf) {
  const b = new Uint8Array(buf); if (b[0] !== 0x62 || b.length < 4) return buf;
  const parts = [], now = performance.now() / 1000; let at = 4, any = false;
  for (let r = 0; r < b[1] && at + 8 <= b.length; r++) {
    const type = b[at], len = b[at + 2] | b[at + 3] << 8, step = 8 + ((len + 3) & ~3); if (at + 8 + len > b.length) break;
    if ([0x8B, 0xA4, 0xA8, 0xA9].includes(type)) TK.bytes += 8 + len;
    let whole = null;
    if ((type === 0xA8 || type === 0xA9) && len % 4 === 0) whole = tkWhole(new Float32Array(buf.slice(at + 8, at + 8 + len)));
    if (whole) {
      const head = b.slice(at, at + 8), n = whole.byteLength; head[0] = type === 0xA8 ? 0x8B : 0xA4; head[2] = n & 255; head[3] = n >> 8;
      parts.push(head, new Uint8Array(whole.buffer)); any = true;
    } else parts.push(b.subarray(at, at + Math.min(step, b.length - at)));
    at += step;
  }
  if (now - TK.since >= 2) { if (TK.since) TK.rate = TK.bytes / (now - TK.since); TK.since = now; TK.bytes = 0; }
  if (!any) return buf;
  const out = new Uint8Array(4 + parts.reduce((s, p) => s + p.length, 0)); out.set(b.subarray(0, 4)); let o = 4;
  for (const p of parts) { out.set(p, o); o += p.length; }
  return out.buffer;
}
// How many values a record has, and of them go, with this choice (the panel's own: a program's shown values, the
// outputs at the design's motors)
function tkCount(off, panel, nOut) {
  const m = tkMasks(off, panel), bits = (x, n) => { let k = 0; for (let i = 0; i < n; i++) k += m[x] >>> i & 1; return k; };
  const show = panel?.show?.length || 0, pi = panel?.slow === false ? null : panel?.pi, pShow = pi?.show?.length || 0, pOut = panel?.piKnobs?.length || 0;
  return { all: TK_SN + nOut + show + (pi ? TK_SN + pOut + pShow : 0),
           kept: bits(0, TK_SN) + bits(1, nOut) + bits(2, show) + (pi ? bits(3, TK_SN) + bits(4, pOut) + bits(5, pShow) : 0) };
}
// The choice changed here: in use at once (the next hello carries it)
function tkSet(id, on) {
  const off = new Set(tkOff()); if (on) off.delete(id); else off.add(id);
  TK.off = off; TK.rate = null; TK.since = 0;
  if (typeof dlHello === 'function' && typeof DL !== 'undefined' && DL.ws && DL.up) dlHello();
}
function tkSave() {
  const C = computers(); C.ground.telemetry = { off: [...tkOff()].sort() }; TK.off = null;
  if (typeof undoKey !== 'undefined') undoKey = 'telemetry'; save();
}

/* ── Control → Telemetry ── */
// The card: a switch for each group of values, how much is chosen, the rate that comes, Save. R: the runtime shown
function tkCard(R) {
  const panel = R?.C?.panel, off = tkOff(), box = el('div', { class: 'tk ui-label' });
  const row = (id, label, about) => {
    const cb = el('input', { type: 'checkbox', 'data-tk': id }); cb.checked = !off.has(id);
    cb.addEventListener('change', () => { tkSet(id, cb.checked); tkSync(); });
    return el('label', { class: 'tk-row' + (about ? '' : ' tk-name'), title: about || label }, cb, el('span', { text: label }));
  };
  const part = (name, ...rows) => rows.length ? el('fieldset', { class: 'tk-part' }, el('legend', { text: name }), ...rows) : null;
  const show = panel?.show || [], pShow = panel?.pi?.show || [];
  box.append(...[
    part('The ESP32\'s sensors', ...TK_SENSORS.map(s => row(s.id, s.label, s.about))),
    part('The ESP32\'s program', row('out', 'Outputs', 'what it sends the motors: the Motor commands chart'), ...show.map(n => row('show:' + n, n))),
    panel?.pi && panel.slow !== false ? part('The Pi\'s program', row('pi.s', 'Its sensors', 'the flow camera and rangefinder as it reads them'), row('pi.out', 'What it sets', 'the knobs it sets on the ESP32'), ...pShow.map(n => row('pi.show:' + n, n))) : null,
  ].filter(Boolean));
  const keep = UI.button({ class: 'rt-keep ui-keep', type: 'button', id: 'tkSave', 'data-state': 'saved' }, el('span', { class: 'rt-keep-lbl', text: 'Saved' }));
  keep.addEventListener('click', () => { if (!tkIsSaved()) { tkSave(); tkSync(); } });
  const all = UI.button({ class: 'btn', type: 'button', text: 'All' }), none = UI.button({ class: 'btn', type: 'button', text: 'None of the shown' });
  all.addEventListener('click', () => { TK.off = new Set(['']); tkSet('', true); box.querySelectorAll('[data-tk]').forEach(c => { c.checked = true; }); tkSync(); });
  none.addEventListener('click', () => { box.querySelectorAll('[data-tk^="show:"], [data-tk^="pi.show:"]').forEach(c => { if (c.checked) { c.checked = false; tkSet(c.dataset.tk, false); } }); tkSync(); });
  const about = el('p', { class: 'hint', text: 'Which values come from the drone. Fewer leave the link room for the rest: on a slow radio it matters. What you leave out is left out of the charts and readouts; the flight log on the Pi keeps everything.' }); robotWords(about);
  return [about,
    el('p', { class: 'hint steady', id: 'tkSays' }), el('p', { class: 'hint warn', id: 'tkWarn', hidden: '' }),
    el('div', { class: 'design-actions' }, all, none, keep), box];
}
// Its words, as the choice and the link go: how much is chosen, what comes, whether the drone's Pi takes a choice
function tkSync() {
  const says = document.getElementById('tkSays'); if (!says) return;
  const R = rtNow(), panel = R?.C?.panel, off = tkOff(), nOut = R?.tel ? R.tel[TK_T.NOUT] | 0 : (b => b ? runtimeChannels(b).length : 0)(boardOf('core'));
  const { all, kept } = tkCount(off, panel, nOut);
  const on = typeof DL !== 'undefined' && DL.ws && DL.up, takes = on && DL.info ? !!(DL.info.flags & 128) : null;
  let s = off.size ? `${kept} of ${all} values a moment.` : `All ${all} values a moment.`;
  if (!on) s += ' Connect to the drone to use it (the simulator has no link to save).';
  else if (takes === false) s += ' The drone\'s Pi software is older and sends everything: install the new one (Computers → Install).';
  else if (TK.rate != null) s += ` Coming now: ${(TK.rate / 1000).toFixed(1)} kB/s.`;
  setText(says, robotSays(s));
  const w = document.getElementById('tkWarn'), att = panel?.attitude, warn = [];
  if (att && [att.roll, att.pitch].some(n => off.has('show:' + n))) warn.push('the program\'s attitude (roll, pitch) is left out: the horizon and Attitude chart go blank');
  else if (!att && off.has('s:imu')) warn.push('the IMU is left out: LiftLab\'s attitude goes blank');
  if (panel && rtHoldsPlace(panel) && ['hold', 'forward', 'left'].some(k => { const n = panel.goals?.[k] ?? RT_GOALS[k]; return off.has('pi.show:' + n) || off.has('show:' + n); })) warn.push('the position hold\'s values are left out: the Position gauge goes blank');
  if (off.has('out')) warn.push('the outputs are left out: the Motor commands chart goes blank');
  if (w) { w.hidden = !warn.length; setText(w, warn.length ? 'Note: ' + warn.join('; ') + '.' : ''); }
  for (const cb of document.querySelectorAll('[data-tk]')) cb.checked = !off.has(cb.dataset.tk);   // (an undo, another design)
  const k = document.getElementById('tkSave'); if (k) { const saved = tkIsSaved(); k.dataset.state = saved ? 'saved' : 'changed'; k.querySelector('.rt-keep-lbl').textContent = saved ? 'Saved' : 'Save'; }
}

if (typeof module !== 'undefined') module.exports = { tkMasks, tkWhole, tkExpand, tkHello, tkCount, TK_SENSORS };
