// FC lab (fc-lab.html): the ESP32 flight controller live (its measurements, motor commands, attitude, the Pi's own
// sensors), the airframe as described and as learned with its centre of mass, a control panel for the drone, and its
// formulas edited, compiled and sent to it in flight. The page talks to runner/ground/wifi_bridge.py's /lab path on
// this computer, which relays the datagrams of dfb_pi's lab port on the drone's Pi (runner/pi/lab_tap.h: the
// protocol) and its commands to dfb_pi's command port; dfb_pi relays to the ESP32 over its UART. docs/fc-lab.md.
'use strict';
(() => {
const $ = id => document.getElementById(id);
const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'class') e.className = v; else if (k === 'text') e.textContent = v;
    else if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (v != null && v !== false) e.setAttribute(k, v === true ? '' : v);
  }
  for (const c of kids) if (c != null) e.append(c);
  return e;
};
const store = { get: (k, d) => { try { const v = localStorage.getItem('fclab.' + k); return v == null ? d : JSON.parse(v); } catch { return d; } },
                set: (k, v) => { try { localStorage.setItem('fclab.' + k, JSON.stringify(v)); } catch {} } };
const DEG = 180 / Math.PI;
const LINK = { CMD: 3, BENCH: 15, EVENT: 0x81, REPORT: 0x82, TELEM: 0x83, NAV: 0x84, LTEL: 0x85, TUNE_LTEL: 0x88, RANGE: 0x89, POWER: 0x8A, TEXT: 0,
               PI: 0xA0, MODEL: 0xA1, NAMES: 0xA2, LEARN: 0xA3 };
const STATE_NAMES = ['disarmed', 'armed', 'failsafe', 'crashed', 'motor test'];
const fmt = (v, d = 2) => v == null || !Number.isFinite(v) ? '–' : v.toFixed(d);
const cm = v => `${v >= 0 ? '+' : '−'}${Math.abs(v * 100).toFixed(1)}`;

// ── the samples: a ring per channel, on the Pi's clock [s] ──
const RING = 1 << 14;   // 80 s at 200 Hz
class Ring {
  constructor() { this.t = new Float64Array(RING); this.v = new Float32Array(RING); this.n = 0; this.i = 0; }
  push(t, v) { this.t[this.i] = t; this.v[this.i] = v; this.i = (this.i + 1) & (RING - 1); if (this.n < RING) this.n++; }
  lastT() { return this.n ? this.t[(this.i - 1) & (RING - 1)] : -Infinity; }
  // newest to oldest while t >= t0 (and one before, so a line reaches the edge)
  back(t0, fn) { for (let k = 1; k <= this.n; k++) { const j = (this.i - k) & (RING - 1); fn(this.t[j], this.v[j]); if (this.t[j] < t0) break; } }
  at(t) { let best = null; for (let k = 1; k <= this.n; k++) { const j = (this.i - k) & (RING - 1); if (this.t[j] <= t) { best = this.v[j]; break; } } return best; }
}
const ch = new Map();
const chan = k => { let r = ch.get(k); if (!r) ch.set(k, r = new Ring()); return r; };
const put = (k, t, v) => { if (Number.isFinite(v)) chan(k).push(t, v); };

// ── what we know of the drone ──
const D = { nm: 0, state: null, stateT: -1, act: null, trap: 0, loopUs: null, loopMax: null, flags: 0, vbatt: null, tune: false,
            ltelN: 0, ltelHz: 0, ltelT: -1, telT: -1, piT: -1, bridge: false, info: null, motors: [], v: [], guided: false, cmdT: -1, power: null,
            powerT: -1, alt: null, haveAlt: false, acc: null, gyro: null, att: null,
            esp: null,                       // what the ESP32 says it has ("esp32 show"): { imu, baro, mag, magDriver, scan, t }
            espRange: null, espRangeT: -1,   // a rangefinder on the ESP32 (tof=; RN_LINK_RANGE)
            pi: null, piSensT: -1, askedT: -1, // the Pi's own sensors and who flies it (lab_tap.h LAB_PI)
            model: null, modelKey: '', names: [], geo: null, learnMsg: '', hoverCog: null };
let piMs = null, piWrap = 0, offset = null;   // the Pi's clock: unwrapping its ms, and its offset from ours
const piTime = ms => { if (piMs != null && ms < piMs && piMs - ms > 0x80000000) piWrap += 0x100000000; piMs = ms; return (ms + piWrap) / 1000; };
const nowPerf = () => performance.now() / 1000;
function heard(t) { const s = t - nowPerf(); offset = offset == null || s > offset ? s : offset * 0.98 + s * 0.02; D.piT = nowPerf(); }
const espLive = () => nowPerf() - D.stateT < 1.5;
const armed = () => espLive() && (D.state === 1 || D.state === 2);

// ── recording ──
let rec = null;   // { rows: [], nm }
function recordRow(t, f, nm, a, alpha) {
  if (!rec) return;
  if (rec.rows.length >= 400000) return stopRecording();
  const c = lastCmd;
  rec.rows.push([t.toFixed(4), f[0].toFixed(4), f[1], a[0].toFixed(3), a[1].toFixed(3), a[2].toFixed(3), (f[10] * DEG).toFixed(2), (f[11] * DEG).toFixed(2), (f[12] * DEG).toFixed(2),
    f[7].toFixed(3), f[8].toFixed(3), f[9].toFixed(3), alpha ? alpha[0].toFixed(3) : '', alpha ? alpha[1].toFixed(3) : '', alpha ? alpha[2].toFixed(3) : '',
    f[13].toFixed(3), f[14].toFixed(3), ...Array.from({ length: rec.nm }, (_, i) => i < nm ? f[19 + i].toFixed(4) : ''),
    c ? c[4].toFixed(3) : '', c ? c[1].toFixed(3) : '', c ? c[2].toFixed(3) : '', c ? c[3].toFixed(3) : ''].join(','));
}

// ── the centre of mass from the hover: the motors' thrust fractions, averaged while it hovers still and level ──
const HOV = { v: null, s: 0, lastT: null };
function hoverStep(t, f, nm, a) {
  const dt = HOV.lastT == null ? 0 : Math.min(0.1, Math.max(0, t - HOV.lastT)); HOV.lastT = t;
  const v = f.subarray(19 + nm, 19 + 2 * nm), mean = v.reduce((x, y) => x + y, 0) / Math.max(1, nm);
  const still = f[1] === 1 && Math.abs(a[0]) < 6 && Math.abs(a[1]) < 6 && Math.hypot(f[10], f[11], f[12]) < 0.35 && mean > 0.08 && (f[16] < 0.5 || Math.abs(f[15]) < 0.3);
  if (!still || !dt) return;
  if (!HOV.v || HOV.v.length !== nm) { HOV.v = Array.from(v); HOV.s = 0; }
  const k = 1 - Math.exp(-dt / 2);   // (a 2 s average)
  for (let i = 0; i < nm; i++) HOV.v[i] += k * (v[i] - HOV.v[i]);
  HOV.s += dt;
  D.hoverCog = HOV.s > 1 ? fcLabHoverCog(D.geo, HOV.v) : null;
}

// ── a batch of records from the Pi ──
let lastCmd = null;
const td = new TextDecoder();
function onRecord(type, t, buf, off, len) {
  const f = len % 4 === 0 && len ? new Float32Array(buf, off, len / 4) : null;
  if ((type === LINK.LTEL || type === LINK.TUNE_LTEL) && f && f.length >= 19) {
    const nm = f[17] | 0, nj = f[18] | 0, end = 19 + 2 * nm + 2 * nj;
    if (nm < 0 || nm > 12 || f.length < end + 1) return;
    const R = qmat([f[3], f[4], f[5], f[6]]);
    const a = [Math.atan2(R[7], R[8]) * DEG, -Math.asin(Math.max(-1, Math.min(1, R[6]))) * DEG, Math.atan2(R[3], R[0]) * DEG];
    put('roll', t, a[0]); put('pitch', t, a[1]); put('yaw', t, a[2]);
    put('wx', t, f[10] * DEG); put('wy', t, f[11] * DEG); put('wz', t, f[12] * DEG);
    put('ax', t, f[7]); put('ay', t, f[8]); put('az', t, f[9]);
    put('vbatt', t, f[13]); if (f[16] > 0.5) put('alt', t, f[14]);
    D.haveAlt = f[16] > 0.5; D.alt = f[14]; D.acc = [f[7], f[8], f[9]]; D.gyro = [f[10], f[11], f[12]]; D.att = a;
    for (let i = 0; i < nm; i++) put('m' + (i + 1), t, f[19 + i]);
    let alpha = null;
    const ltelLen = end + 1 + (f[end] | 0) * (7 + nm);
    if (type === LINK.TUNE_LTEL && f.length >= ltelLen + 4) { alpha = [f[ltelLen + 1], f[ltelLen + 2], f[ltelLen + 3]]; put('alx', t, alpha[0]); put('aly', t, alpha[1]); put('alz', t, alpha[2]); }
    D.tune = !!alpha;
    if (nm !== D.nm) { D.nm = nm; buildCharts(); buildMotorButtons(); }
    D.motors = Array.from(f.subarray(19, 19 + nm)); D.v = Array.from(f.subarray(19 + nm, 19 + 2 * nm));
    D.state = f[1]; D.stateT = nowPerf(); D.vbatt = f[13]; D.ltelN++; D.ltelT = nowPerf();
    hoverStep(t, f, nm, a);
    recordRow(t, f, nm, a, alpha);
  } else if (type === LINK.TELEM && f && f.length >= 36) {
    D.loopUs = f[11]; D.loopMax = f[12]; D.flags = f[13]; D.act = f[14]; D.trap = f[15]; D.telT = nowPerf();
    if (nowPerf() - D.ltelT > 1) {   // (no fast frames: the slow telemetry draws what it can)
      D.state = f[1]; D.stateT = nowPerf(); D.vbatt = f[10]; D.att = [f[2], f[3], f[4]];
      put('roll', t, f[2]); put('pitch', t, f[3]); put('yaw', t, f[4]); put('wx', t, f[5]); put('wy', t, f[6]); put('wz', t, f[7]); put('vbatt', t, f[10]);
      for (let i = 0; i < D.nm; i++) put('m' + (i + 1), t, f[16 + i]);
      D.motors = Array.from(f.subarray(16, 16 + D.nm));
    }
  } else if (type === LINK.CMD && f && f.length >= 7) {
    lastCmd = Array.from(f); D.cmdT = nowPerf(); D.guided = f.length >= 12 && f[7] > 0.5;
    put('thr', t, f[4]);
    if (!D.guided) { put('sr', t, f[1]); put('sp', t, f[2]); put('sy', t, f[3]); }
    else { put('gx', t, f[8]); put('gy', t, f[9]); put('gz', t, f[10]); }
  } else if (type === LINK.POWER && f && f.length >= 12) {
    D.power = [0, 1, 2].map(c => ({ kind: f[4 * c], v: f[4 * c + 1], a: f[4 * c + 2], mah: f[4 * c + 3] }));
    D.power.forEach((p, c) => { if (p.kind > 0) { put(`p${c + 1}v`, t, p.v); put(`p${c + 1}a`, t, p.a); } }); D.powerT = nowPerf();
    if (chartsKey() !== builtKey) buildCharts();
  } else if (type === LINK.RANGE && f && f.length >= 1) {   // the ESP32's own rangefinder (tof=): > 0 m, −1 out of reach, 0 none
    D.espRange = f[0]; D.espRangeT = nowPerf(); if (f[0] > 0) put('tofe', t, f[0]);
    if (chartsKey() !== builtKey) buildCharts();
  } else if (type === LINK.PI && f && f.length >= 26) {     // the Pi's rangefinder, flow camera, navigation, pilot (lab_tap.h LAB_PI)
    const P = D.pi = { range: f[0] > 0.5, r: f[1], rAge: f[2], flow: f[3] > 0.5, fx: f[4], fy: f[5], fq: f[6], fAge: f[7], tex: f[8], resid: f[9],
                       mean: f[10], exp: f[11], gain: f[12], nav: f[13] > 0.5, p: [f[14], f[15], f[16]], v: [f[17], f[18], f[19]], posOk: f[20] > 0.5,
                       seen: f[21] | 0, baro: f[22], target: [f[23], f[24], f[25]] };
    if (f.length >= 32) Object.assign(P, { who: f[26] > 0.5 ? 'sticks' : 'navigation', pArm: f[27] > 0.5, pFly: f[28] > 0.5, landing: f[29] > 0.5, txtSticks: f[30] > 0.5, heading: f[31] });
    D.piSensT = nowPerf();
    if (P.range && P.r > 0 && P.rAge >= 0 && P.rAge < 0.3) put('tof', t, P.r);
    if (P.flow && P.fAge >= 0 && P.fAge < 0.2) { put('fx', t, P.fx); put('fy', t, P.fy); put('fq', t, P.fq); }
    if (P.nav) { put('px', t, P.p[0]); put('py', t, P.p[1]); put('pz', t, P.p[2]); put('vx', t, P.v[0]); put('vy', t, P.v[1]); put('vz', t, P.v[2]); }
    if (chartsKey() !== builtKey) buildCharts();
  } else if (type === LINK.MODEL && f && f.length >= 30) {   // the airframe and the learning's models (lab_tap.h LAB_MODEL)
    const n = f[2] | 0, M = { have: f[1] > 0.5, n, m: f[3], J: Array.from(f.subarray(4, 13)), axis: Array.from(f.subarray(13, 16)), imu: Array.from(f.subarray(16, 19)),
      useLearned: f[19] > 0.5, priorDesc: f[20] > 0.5, cal: f[21] > 0.5, haveFit: f[22] > 0.5, fit: Array.from(f.subarray(23, 27)), updates: f[27], rollbacks: f[28], frames: f[29], motors: [] };
    for (let i = 0; i < n && 30 + 18 * (i + 1) <= f.length; i++) {
      const b = 30 + 18 * i;
      M.motors.push({ nb: f[b], desc: Array.from(f.subarray(b + 1, b + 7)), fly: Array.from(f.subarray(b + 7, b + 13)), bend: f[b + 13], tau: f[b + 14], curve: f[b + 15], meas: f[b + 16] > 0.5, eff: f[b + 17] });
    }
    D.model = M;   // (the key: the geometry only, not the calibration's state or the frame counts)
    const key = Array.from(f.subarray(1, 20)).concat(...M.motors.map(m => m.desc.concat(m.fly, [m.tau, m.eff]))).map(x => x.toFixed(5)).join(',') + D.names.join('|');
    if (key !== D.modelKey) { D.modelKey = key; geometryChanged(); }
  } else if (type === LINK.NAMES) {
    const names = td.decode(new Uint8Array(buf, off, len)).split('\n');
    if (names.join('|') !== D.names.join('|')) { D.names = names; D.modelKey = ''; if (D.model) geometryChanged(); }
  } else if (type === LINK.LEARN) {
    D.learnMsg = td.decode(new Uint8Array(buf, off, len)); const L = $('learnLine'); if (L.textContent !== D.learnMsg) L.textContent = D.learnMsg;
  } else if (type === LINK.EVENT || type === LINK.REPORT || type === LINK.TEXT) {
    const s = td.decode(new Uint8Array(buf, off, len));
    if (type === LINK.REPORT) espSays(s);
    log(type === LINK.TEXT ? 'pi' : 'esp32', s, /rejected|fell back|failed|stalled|refused|isn't right|couldn't|dropped/i.test(s) ? 'bad' : /swapped in|all of it went|self-tested/.test(s) ? 'good' : '');
    uploadHears(type, s);
  }
}
// The IDE (fc-ide.html, in the overlay) listens on this page's link and sends through it: one connection to the bridge.
const linkSubs = new Set();
function onBinary(buf) {
  for (const f of linkSubs) { try { f(buf); } catch (e) { console.error(e); } }
  const b = new Uint8Array(buf), dv = new DataView(buf);
  if (!b.length) return;
  if (b[0] === 0x62 /* b */) {
    let at = 4, last = null;
    for (let r = 0; r < b[1] && at + 8 <= b.length; r++) {
      const type = b[at], len = b[at + 2] | b[at + 3] << 8, t = piTime(dv.getUint32(at + 4, true));
      if (at + 8 + len > b.length) break;
      onRecord(type, t, buf, at + 8, len); last = t;
      at += 8 + ((len + 3) & ~3);
    }
    if (last != null) heard(last);
  } else if (b[0] === 0x69 /* i */ && b.length >= 20) {
    D.info = { piece: dv.getUint32(4, true), cap: dv.getUint32(8, true), baud: dv.getUint32(12, true), uart: !!(dv.getUint32(16, true) & 1) };
    D.piT = nowPerf();
  } else if (b[0] === 0x6d /* m */ && b.length >= 12) {
    uploadMissing(dv.getUint32(4, true), dv.getUint32(8, true), b.subarray(12));
  }
}

// ── the connection ──
let ws = null, helloTimer = null;
function connect() {
  if (ws) { ws.close(); return; }
  const url = $('wsUrl').value.trim(); store.set('url', url);
  try { ws = new WebSocket(url); } catch (e) { log('page', `can't open ${url}: ${e.message}`, 'bad'); return; }
  ws.binaryType = 'arraybuffer';
  $('connBtn').textContent = 'Connecting…';
  ws.onopen = () => {
    D.bridge = true; $('connBtn').textContent = 'Disconnect'; $('connBtn').classList.remove('primary');
    log('page', `connected to the bridge at ${url}`);
    const hello = () => { if (ws && ws.readyState === 1) ws.send(new Uint8Array([0x68, 0, 0, 0])); };
    hello(); helloTimer = setInterval(hello, 1000);
    setTimeout(() => { sendCommand('esp32 show', { quiet: true }); D.askedT = nowPerf(); }, 1500);   // (which sensors the ESP32 has)
  };
  ws.onmessage = ev => {
    if (typeof ev.data === 'string') {
      let m; try { m = JSON.parse(ev.data); } catch { return; }
      if (m.lab) log('page', `the bridge relays to the lab port at ${m.lab}, commands to ${m.commands}`);
      if (m.reply != null) heardReply(String(m.reply));
      return;
    }
    onBinary(ev.data);
  };
  ws.onclose = () => {
    if (D.bridge) log('page', 'the bridge connection closed', 'bad'); else log('page', `couldn't reach the bridge at ${url} (is runner/ground/wifi_bridge.py running?)`, 'bad');
    clearInterval(helloTimer); ws = null; D.bridge = false;
    releaseAll('the link closed');
    $('connBtn').textContent = 'Connect'; $('connBtn').classList.add('primary');
  };
}
// A command to dfb_pi (its command port, through the bridge). quiet: not in the log; renew: one of a held control's
// repeats (its replies go to the panel's line only).
let lastSent = '', repeating = 0;
function sendCommand(s, o = {}) {
  if (!ws || ws.readyState !== 1) { if (!o.quiet) log('page', 'not connected', 'bad'); return false; }
  ws.send(JSON.stringify({ command: s })); lastSent = s;
  if (o.renew) repeating = nowPerf(); else if (!o.quiet) log('you', s);
  return true;
}
function heardReply(s) {
  const renewing = nowPerf() - repeating < 0.4 && /^(sticks|motor|motors|motor test)\b/.test(s);
  const L = $('saidLine'); L.textContent = s || '(no answer)'; L.classList.toggle('bad', /only while|not while|disarm first|isn't|refused|can't|couldn't|no |first/.test(s));
  if (!renewing && s) log('pi', s);
}

// ── the log ──
function log(from, text, cls = '') {
  const L = $('log'), stick = L.scrollTop + L.clientHeight >= L.scrollHeight - 8;
  const d = new Date(), ts = `${String(d.getHours()).padStart(2, '0')}:${String(d.getMinutes()).padStart(2, '0')}:${String(d.getSeconds()).padStart(2, '0')}`;
  L.append(el('div', { class: cls }, el('span', { class: 't', text: ts }), el('span', { class: 'from', text: from }), text));
  while (L.childElementCount > 400) L.firstChild.remove();
  if (stick) L.scrollTop = L.scrollHeight;
}

// ── the airframe: geometry, the centre of mass, the motors' table ──
const show = Object.assign({ learned: true, cog: true, imu: false }, store.get('show', {}));
let droneHits = [], selMotor = -1;
const motorColor = i => i < 8 ? `--s${i + 1}` : '--muted';
function geometryChanged() {
  const M = D.model;
  D.geo = M ? fcLabGeometry({ ...M, names: D.names }) : null;
  HOV.v = null; HOV.s = 0; D.hoverCog = null;
  buildMotorButtons(); motorTable(); geoFacts();
}
function geoFacts() {
  const G = D.geo, M = D.model, dl = $('geoFacts'); dl.textContent = '';
  if (!G) { dl.append(el('dt', { text: 'Airframe' }), el('dd', { text: M && !M.have ? 'the learning has none (dfb_pi --airframe and --pi)' : 'waiting for the Pi' })); return; }
  const add = (k, v, title) => dl.append(el('dt', { text: k, title: title || '' }), el('dd', { text: v, title: title || '' }));
  add('Mass', `${(G.m * 1000).toFixed(0)} g`);
  add('Inertia', `${(G.J[0] * 1e3).toFixed(2)} · ${(G.J[4] * 1e3).toFixed(2)} · ${(G.J[8] * 1e3).toFixed(2)} g·m²`, 'roll · pitch · yaw, about the centre of mass');
  add('Span', `${(G.reach * 200).toFixed(1)} cm`, 'twice the farthest motor from the centre');
  add('Flies on', `${M.useLearned ? 'the learned model' : 'the description'}${M.cal ? ' · calibrating' : ''}${M.updates ? ` · ${M.updates} in-flight updates` : ''}`);
  if (G.hoverFly) add('Hover needs', `${(G.hoverFly * 100).toFixed(0)}% of full thrust${G.differs && G.hoverDesc ? ` (described ${(G.hoverDesc * 100).toFixed(0)}%)` : ''}`, 'mass × g over the motors’ summed full thrust');
  if (HOV.v && HOV.s > 1) add('Hovered at', `${(HOV.v.reduce((a, b) => a + b, 0) / HOV.v.length * 100).toFixed(0)}% (${HOV.s.toFixed(0)} s still and level)`);
}
function cogLegend() {
  const G = D.geo, box = $('cogLegend'), items = [];
  if (G && show.cog) {
    items.push(['--ink-2', 'model’s centre', '']);
    if (G.cog) items.push(['--s7', 'learned', `x ${cm(G.cog[0])} y ${cm(G.cog[1])} cm`]);
    if (D.hoverCog) items.push(['--s4', 'from the hover', `x ${cm(D.hoverCog[0])} y ${cm(D.hoverCog[1])} cm`]);
    else items.push(['--s4', 'from the hover', 'needs a steady, level hover']);
  }
  if (G && show.learned && G.differs) items.push(['--muted', '- - learned motor positions', '']);
  const key = JSON.stringify(items); if (box.dataset.k === key) return; box.dataset.k = key; box.textContent = '';
  for (const [c, name, v] of items) box.append(el('span', {}, c.startsWith('--s') || c === '--ink-2' ? el('i', { style: `--c:var(${c})` }) : null, name, v ? el('b', { text: v }) : null));
}
function motorTable() {
  const G = D.geo, tb = $('motorTable'); tb.textContent = '';
  if (!G) return;
  const fmax = Math.max(...G.motors.map(m => Math.max(m.desc.F, m.fly ? m.fly.F : 0)));
  tb.append(el('tr', {}, ...['Motor', 'x, y [cm]', 'learned', 'full thrust [N]', 'spin', 'lag'].map(h => el('th', { text: h }))));
  for (const m of G.motors) {
    const f = m.fly || m.desc, moved = m.fly && Math.hypot(m.fly.r[0] - m.desc.r[0], m.fly.r[1] - m.desc.r[1]) > 0.002;
    const bar = el('div', { class: 'bar', title: `described ${m.desc.F.toFixed(2)} N, flown ${f.F.toFixed(2)} N` }, el('b', { style: `width:${m.desc.F / fmax * 100}%` }), el('s', { style: `width:${f.F / fmax * 100}%` }));
    tb.append(el('tr', {},
      el('td', {}, el('span', { class: 'sw', style: `background:var(${motorColor(m.i)})` }), m.name),
      el('td', { text: `${cm(m.desc.r[0])}, ${cm(m.desc.r[1])}` }),
      el('td', { text: moved ? `${cm(m.fly.r[0])}, ${cm(m.fly.r[1])}` : '=' }),
      el('td', { class: 'cmp' }, bar, el('span', { text: `${f.F.toFixed(2)}${Math.abs(f.F - m.desc.F) / m.desc.F > 0.01 ? ` (${m.desc.F.toFixed(2)})` : ''}` })),
      el('td', { text: m.desc.cw ? 'CW' : 'CCW', title: 'seen from above' }),
      el('td', { text: m.meas && m.tau > 0 ? `${(m.tau * 1000).toFixed(0)} ms` : '–', title: m.meas ? 'measured by the calibration' : 'not measured yet' })));
  }
  tb.append(el('tr', {}, el('td', { colspan: 6, class: 'lab-muted', style: 'font-family:inherit;white-space:normal;text-align:left', text: 'Positions from each motor’s torque per newton about the centre of mass; the bar: described (grey) and flown (colour) full thrust.' })));
}

// ── the charts: grouped, one group at a time ──
const css = name => getComputedStyle(document.body).getPropertyValue(name).trim();
const S = i => `--s${Math.min(i, 8)}`;
const GROUPS = [{ id: 'att', name: 'Attitude & IMU' }, { id: 'mot', name: 'Motors & power' }, { id: 'nav', name: 'Position & height' }, { id: 'all', name: 'All' }];
let group = store.get('group', 'att'); if (!GROUPS.some(g => g.id === group)) group = 'att';
let builtKey = '';
const powerKinds = () => D.power ? D.power.map(p => p.kind > 0 ? 1 : 0).join('') : '';
const chartsKey = () => { const P = D.pi; return [powerKinds(), P && P.range, P && P.flow, P && P.nav, D.espRange != null, D.nm, group].map(String).join(','); };
function chartDefs() {
  const xyz = (p, names) => names.map((n, i) => ({ k: p[i], label: n, color: S(i + 1) }));
  const motors = Array.from({ length: Math.max(D.nm, 1) }, (_, i) => ({ k: 'm' + (i + 1), label: (D.geo && D.geo.motors[i] && D.geo.motors[i].name) || 'M' + (i + 1), color: motorColor(i) }));
  const pw = (D.power || []).map((p, c) => p.kind > 0 ? { c: c + 1, name: ['', 'motor pack', 'second pack', 'other'][p.kind | 0] || 'ch' + (c + 1) } : null).filter(Boolean);
  const P = D.pi;
  const defs = [
    { g: 'att', id: 'att', title: 'Attitude', unit: '°', series: [...xyz(['roll', 'pitch'], ['roll', 'pitch']), { k: 'yaw', label: 'yaw', color: S(3), off: true }] },
    { g: 'att', id: 'rate', title: 'Body rates (gyro)', unit: '°/s', series: xyz(['wx', 'wy', 'wz'], ['roll', 'pitch', 'yaw']) },
    { g: 'att', id: 'alpha', title: 'Commanded angular acceleration', unit: 'rad/s²', series: xyz(['alx', 'aly', 'alz'], ['roll', 'pitch', 'yaw']),
      empty: 'Comes with the link at 460800 baud or faster (TUNE_LTEL)' },
    { g: 'att', id: 'stick', title: 'Pilot command', unit: '−1…1', fixed: [-1, 1], series: xyz(['sr', 'sp', 'sy'], ['roll', 'pitch', 'yaw']),
      empty: 'The sticks dfb_pi sends (angle mode); guided flight shows the navigation’s command instead' },
    { g: 'att', id: 'acc', title: 'Accelerometer (specific force, body)', unit: 'm/s²', series: xyz(['ax', 'ay', 'az'], ['x', 'y', 'z']) },
    { g: 'mot', id: 'mot', title: 'Motor commands', unit: '0–1', fixed: [0, 1], wide: true, series: [...motors, { k: 'thr', label: 'throttle stick', ref: true }] },
    { g: 'mot', id: 'batt', title: 'Battery', unit: 'V', series: [{ k: 'vbatt', label: 'flight controller', color: S(1) }, ...pw.map((p, i) => ({ k: `p${p.c}v`, label: p.name, color: S(i + 2) }))] },
  ];
  if (pw.length) defs.push({ g: 'mot', id: 'amps', title: 'Current (power monitor)', unit: 'A', series: pw.map((p, i) => ({ k: `p${p.c}a`, label: p.name, color: S(i + 2) })) });
  if (P && P.nav) defs.push({ g: 'nav', id: 'map', kind: 'map', title: 'Position from above', unit: 'm, from home', wide: false });
  defs.push({ g: 'nav', id: 'alt', title: 'Height', unit: 'm', series: [
    { k: 'alt', label: 'barometer', color: S(1) },
    ...(P && P.range ? [{ k: 'tof', label: 'rangefinder (Pi)', color: S(2) }] : []),
    ...(D.espRange != null ? [{ k: 'tofe', label: 'rangefinder (ESP32)', color: S(4) }] : []),
    ...(P && P.nav ? [{ k: 'pz', label: 'navigation’s estimate', color: S(3) }] : [])],
    empty: 'The barometer’s height (from its zero), the rangefinder’s distance to the ground, the navigation’s estimate' });
  defs.push({ g: 'nav', id: 'guided', title: 'Navigation’s acceleration command', unit: 'm/s²', series: xyz(['gx', 'gy', 'gz'], ['x', 'y', 'z']),
    empty: 'While the Pi’s navigation flies it (guided commands)' });
  if (P && P.nav) defs.push({ g: 'nav', id: 'vel', title: 'Velocity estimate', unit: 'm/s', series: xyz(['vx', 'vy', 'vz'], ['x', 'y', 'z']) });
  if (P && P.flow) {
    defs.push({ g: 'nav', id: 'flow', title: 'Optical flow (downward camera)', unit: 'rad/s', series: xyz(['fx', 'fy'], ['x', 'y']), empty: 'No flow reading in the last 0.2 s' });
    defs.push({ g: 'nav', id: 'flowq', title: 'Optical flow quality', unit: '0–1', fixed: [0, 1], series: [{ k: 'fq', label: 'quality', color: S(1) }] });
  }
  return defs;
}
let charts = [], hoverT = null, paused = false, win = store.get('win', 10);
function buildTabs() {
  const box = $('groupTabs'); box.textContent = '';
  const all = chartDefs();
  for (const g of GROUPS) {
    const n = g.id === 'all' ? all.length : all.filter(d => d.g === g.id).length;
    const b = el('button', { type: 'button', role: 'tab', 'aria-selected': String(g.id === group) }, g.name, el('span', { class: 'n', text: String(n) }));
    b.addEventListener('click', () => { group = g.id; store.set('group', group); buildCharts(); });
    box.append(b);
  }
}
function buildCharts() {
  builtKey = chartsKey();
  buildTabs();
  const hidden = store.get('hidden', {});
  const box = $('charts'); box.textContent = ''; charts = [];
  for (const d of chartDefs().filter(d => group === 'all' || d.g === group)) {
    const legend = el('div', { class: 'lab-legend' }), canvas = el('canvas'), wrap = el('div', { class: 'lab-canvas' + (d.kind === 'map' ? ' map' : ''), 'data-empty': d.empty || 'No data yet' }, canvas);
    const note = el('span', { class: 'note' }), tools = el('span', { class: 'lab-chart-tools' }, note);
    const card = el('section', { class: 'lab-chart' + (d.wide ? ' wide' : ''), 'aria-label': d.title }, el('div', { class: 'lab-chart-head' }, el('h3', { text: d.title }), el('span', { class: 'unit', text: d.unit }), tools), legend, wrap);
    const c = { ...d, card, canvas, note, keys: [], series: d.series || [], lock: null, range: null };
    if (d.kind !== 'map') scaleControls(c, tools);
    if (d.kind === 'map') legend.append(...[['--s1', 'track (30 s)'], ['--s2', 'drone'], ['--s4', 'ground flow under it'], ['--ink', '× target'], ['--muted', '△ home']].map(([col, t]) => el('span', { class: 'lab-key', style: 'cursor:default' }, el('span', { class: 'sw', style: `background:var(${col})` }), t)));
    for (const s of c.series) {
      const on = hidden[d.id + '.' + s.k] != null ? !hidden[d.id + '.' + s.k] : !s.off;
      const val = el('span', { class: 'val', text: '–' });
      const key = el('button', { class: 'lab-key', type: 'button', 'aria-pressed': String(on), title: 'Show or hide ' + s.label },
        el('span', { class: 'sw' + (s.ref ? ' dash' : ''), style: s.ref ? '' : `background:var(${s.color})` }), s.label, val);
      key.addEventListener('click', () => { s.on = !s.on; key.setAttribute('aria-pressed', String(s.on)); const h = store.get('hidden', {}); h[d.id + '.' + s.k] = !s.on; store.set('hidden', h); });
      s.on = on; s.val = val; legend.append(key); c.keys.push(key);
    }
    if (d.kind !== 'map') {
      canvas.addEventListener('mousemove', ev => { const r = canvas.getBoundingClientRect(); hoverT = tAtX(c, ev.clientX - r.left); });
      canvas.addEventListener('mouseleave', () => { hoverT = null; });
    }
    box.append(card); charts.push(c);
  }
}
// each chart's vertical scale: auto (fits what is shown) or fixed (a range you set; what is beyond it is cut off)
function scaleControls(c, tools) {
  const locks = store.get('scale', {}); c.lock = Array.isArray(locks[c.id]) ? locks[c.id] : null;
  const num = v => el('input', { type: 'number', step: 'any', class: 'lab-scale-in', value: v == null ? '' : String(v) });
  const loIn = num(c.lock && c.lock[0]), hiIn = num(c.lock && c.lock[1]);
  loIn.setAttribute('aria-label', c.title + ': bottom of the scale'); hiIn.setAttribute('aria-label', c.title + ': top of the scale');
  const range = el('span', { class: 'lab-scale-range' }, loIn, el('span', { class: 'to', text: '…' }), hiIn);
  const btn = el('button', { type: 'button', class: 'lab-scale', title: 'Auto: the scale fits what is shown. Off: a fixed range you set, and what is beyond it is cut off.' });
  const save = () => { const L = store.get('scale', {}); if (c.lock) L[c.id] = c.lock; else delete L[c.id]; store.set('scale', L); };
  const show = () => {
    btn.setAttribute('aria-pressed', String(!c.lock)); btn.textContent = c.lock ? 'Fixed' : 'Auto';
    range.hidden = !c.lock; if (c.lock) { loIn.value = fmtScale(c.lock[0]); hiIn.value = fmtScale(c.lock[1]); }
  };
  btn.addEventListener('click', () => {
    if (c.lock) c.lock = null;
    else {   // fixing it: from what it shows now, out to its grid lines
      const [lo, hi] = c.range || c.fixed || [-1, 1], { step } = niceTicks(lo, hi);
      c.lock = [Math.floor(lo / step + 1e-9) * step, Math.ceil(hi / step - 1e-9) * step].map(v => +v.toPrecision(6));
    }
    save(); show();
  });
  const edit = () => {
    const lo = parseFloat(loIn.value), hi = parseFloat(hiIn.value);
    if (Number.isFinite(lo) && Number.isFinite(hi) && hi > lo) { c.lock = [lo, hi]; save(); loIn.classList.remove('bad'); hiIn.classList.remove('bad'); }
    else { loIn.classList.add('bad'); hiIn.classList.add('bad'); }
  };
  for (const i of [loIn, hiIn]) { i.addEventListener('change', edit); i.addEventListener('keydown', e => { if (e.key === 'Enter') { edit(); i.blur(); } }); }
  tools.append(range, btn); show();
}
const fmtScale = v => String(+v.toPrecision(4));
const PAD = { l: 46, r: 8, t: 6, b: 18 };
let tNowDrawn = 0;
function tAtX(c, x) { const w = c.canvas.clientWidth - PAD.l - PAD.r; return tNowDrawn - win + Math.max(0, Math.min(1, (x - PAD.l) / w)) * win; }
function niceTicks(lo, hi, n = 4) {
  const span = hi - lo || 1, raw = span / n, mag = Math.pow(10, Math.floor(Math.log10(raw))), st = [1, 2, 2.5, 5, 10].map(m => m * mag).find(s => span / s <= n + 0.5) || raw;
  const out = []; for (let v = Math.ceil(lo / st) * st; v <= hi + st * 1e-6; v += st) out.push(Math.abs(v) < st * 1e-9 ? 0 : v);
  return { ticks: out, step: st };
}
function drawChart(c, t1) {
  const cv = c.canvas, dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (!W || !H) return;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const t0 = t1 - win, pw = W - PAD.l - PAD.r, ph = H - PAD.t - PAD.b;
  // the visible values: their range, and whether there are any
  let lo = Infinity, hi = -Infinity, any = false;
  for (const s of c.series) {
    const r = ch.get(s.k); if (!r || !r.n) continue;
    let seen = false; r.back(t0, (t, v) => { if (t >= t0 && t <= t1) { seen = true; if (s.on) { if (v < lo) lo = v; if (v > hi) hi = v; } } });
    if (seen) any = true;
  }
  c.card.classList.toggle('no-data', !any);
  if (c.lock) {   // a fixed scale: what is beyond it is cut off, and the head says which way
    const over = any && hi > c.lock[1], under = any && lo < c.lock[0];
    const say = over && under ? '▲▼ beyond the scale' : over ? '▲ above the scale' : under ? '▼ below the scale' : '';
    if (c.note.textContent !== say) c.note.textContent = say;
    [lo, hi] = c.lock;
  } else {
    if (c.note.textContent) c.note.textContent = '';
    if (c.fixed) { lo = Math.min(c.fixed[0], lo); hi = Math.max(c.fixed[1], hi); }
    if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
    if (hi - lo < 1e-3) { lo -= 0.5; hi += 0.5; }
    const padY = c.fixed && lo >= c.fixed[0] && hi <= c.fixed[1] ? 0 : (hi - lo) * 0.08; lo -= padY; hi += padY;
  }
  c.range = [lo, hi];
  const { ticks, step } = niceTicks(lo, hi);
  const X = t => PAD.l + (t - t0) / win * pw, Y = v => PAD.t + (1 - (v - lo) / (hi - lo)) * ph;
  // grid and axes: recessive
  g.font = `10px ${css('--f-mono') || 'monospace'}`; g.textBaseline = 'middle'; g.textAlign = 'right';
  const grid = css('--grid'), gridStrong = css('--grid-strong'), muted = css('--muted');
  for (const v of ticks) {
    const y = Math.round(Y(v)) + 0.5; g.strokeStyle = v === 0 ? gridStrong : grid; g.lineWidth = 1;
    g.beginPath(); g.moveTo(PAD.l, y); g.lineTo(W - PAD.r, y); g.stroke();
    g.fillStyle = muted; g.fillText(step < 0.1 ? v.toFixed(2) : step < 1 ? v.toFixed(1) : v.toFixed(0), PAD.l - 6, y);
  }
  g.textAlign = 'center'; g.textBaseline = 'alphabetic';
  const xs = win <= 5 ? 1 : win <= 10 ? 2 : 5;
  for (let s = 0; s <= win; s += xs) { const x = X(t1 - s); g.fillStyle = muted; g.fillText(s ? `−${s} s` : 'now', Math.min(Math.max(x, PAD.l + 12), W - PAD.r - 12), H - 4); }
  if (!any) return;
  // the traces
  g.save(); g.beginPath(); g.rect(PAD.l, PAD.t - 2, pw, ph + 4); g.clip();
  g.lineJoin = 'round'; g.lineCap = 'round';
  for (const s of c.series) {
    const r = ch.get(s.k); if (!s.on || !r || !r.n) continue;
    g.strokeStyle = s.ref ? css('--trace-ref') : css(s.color); g.lineWidth = s.ref ? 1.5 : 1.75; g.setLineDash(s.ref ? [5, 4] : []);
    g.beginPath(); let first = true, lastT = null;
    r.back(t0, (t, v) => {
      if (t > t1) return;
      if (lastT != null && lastT - t > 0.5) first = true;   // (a gap: no line across it)
      const x = X(t), y = Y(v); if (first) { g.moveTo(x, y); first = false; } else g.lineTo(x, y); lastT = t;
    });
    g.stroke();
  }
  g.setLineDash([]); g.restore();
  // the hover: a crosshair on every chart, each trace's value there (dots with a surface ring)
  if (hoverT != null && hoverT >= t0 && hoverT <= t1) {
    const x = Math.round(X(hoverT)) + 0.5; g.strokeStyle = css('--ink-2'); g.lineWidth = 1; g.globalAlpha = 0.6;
    g.beginPath(); g.moveTo(x, PAD.t); g.lineTo(x, PAD.t + ph); g.stroke(); g.globalAlpha = 1;
    for (const s of c.series) {
      const r = ch.get(s.k); if (!s.on || !r) continue; const v = r.at(hoverT); if (v == null || v < lo || v > hi) continue;
      g.beginPath(); g.arc(x, Y(v), 4, 0, 2 * Math.PI); g.fillStyle = s.ref ? css('--trace-ref') : css(s.color); g.fill(); g.lineWidth = 2; g.strokeStyle = css('--panel'); g.stroke();
    }
    g.fillStyle = css('--ink-2'); g.textAlign = x > W - 70 ? 'right' : 'left'; g.font = `11px ${css('--f-mono') || 'monospace'}`;
    g.fillText(`${(hoverT - t1).toFixed(2)} s`, x + (x > W - 70 ? -6 : 6), PAD.t + 10);
  }
}
function legendValues(c, t1) {
  const t = hoverT != null ? hoverT : t1;
  for (const s of c.series) {
    const r = ch.get(s.k); const v = r && r.n ? (hoverT != null ? r.at(t) : r.lastT() > t1 - 1 ? r.at(t1 + 1) : null) : null;
    const txt = v == null ? '–' : Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2);
    if (s.val.textContent !== txt) s.val.textContent = txt;
  }
}
// the map: the navigation's position over the last 30 s
function drawMapCard(c) {
  const P = D.pi, px = ch.get('px'), py = ch.get('py'), trail = [];
  if (px && py && px.n) {
    const tEnd = px.lastT(); let last = -Infinity;
    for (let k = Math.min(px.n, py.n); k >= 1; k--) {
      const j = (px.i - k) & (RING - 1); const t = px.t[j];
      if (t < tEnd - 30 || t - last < 0.1) continue; last = t; trail.push([t, px.v[j], py.v[j]]);
    }
  }
  const live = P && nowPerf() - D.piSensT < 2 && P.nav;
  c.card.classList.toggle('no-data', !trail.length && !live);
  fcDrawMap(c.canvas, { trail, p: live ? P.p : null, target: live && P.pFly ? [P.target[0], P.target[1]] : null, yaw: D.att ? D.att[2] : 0,
                        flow: live && P.flow && P.fAge >= 0 && P.fAge < 0.2 ? [P.fx, P.fy] : null, posOk: live && P.posOk });
}

// ── the sensors: each one, whether it is there and what it reads ──
// What the ESP32 has comes from its own words ("esp32 show": "IMU: …; barometer: …; compass: …", "sensor profiles: …
// mag=D,A", and "scan": the I2C addresses that answer); the readings from the frames.
function espSays(s) {
  const E = D.esp || (D.esp = {});
  let m = /IMU: ([^;]*); barometer: ([^;]*); compass: ([^;]*);/.exec(s);
  if (m) { E.imu = m[1]; E.baro = m[2]; E.mag = m[3]; E.t = nowPerf(); }
  m = /sensor profiles: imu=(-?\d+),\d+ baro=(-?\d+),\d+ mag=(-?\d+),(\d+)/.exec(s);
  if (m) E.magDriver = +m[3];
  m = /^I2C on SDA (\d+), SCL (\d+):(.*)$/.exec(s);
  if (m) E.scan = (m[3].match(/0x[0-9a-f]{2}/g) || []).map(a => parseInt(a, 16));
}
const SENSORS = [['imu', 'IMU'], ['baro', 'Barometer'], ['mag', 'Compass'], ['tof', 'Rangefinder'], ['flow', 'Flow camera'], ['nav', 'Position'], ['power', 'Power monitor'], ['gps', 'GPS']];
let sensNodes = null;
function buildSensors() {
  const box = $('sensors'); box.textContent = ''; sensNodes = {};
  for (const [k, name] of SENSORS) {
    const v = el('span', { class: 'v', text: '–' }), d = el('span', { class: 'd', text: '' }), li = el('li', { class: 'lab-sensor off' }, el('span', { class: 'k', text: name }), v, d);
    box.append(li); sensNodes[k] = { li, v, d };
  }
}
function sensorState() {
  const n = nowPerf(), E = D.esp, P = n - D.piSensT < 2 ? D.pi : null, esp = n - D.ltelT < 1.5, rows = {};
  const silent = (!E || !E.t) && D.askedT > 0 && n - D.askedT > 5;
  const said = (x, none) => E && E.t ? (x && x !== 'none' ? x : none) : silent ? 'the ESP32 didn’t say which (Ask)' : 'asking the ESP32…';
  const has = x => E && E.t && x && x !== 'none';
  if (esp && D.acc) rows.imu = ['good', `${Math.hypot(...D.acc).toFixed(2)} m/s²`, `${(Math.hypot(...D.gyro) * DEG).toFixed(1)} °/s · ${said(E && E.imu, 'no IMU')}`];
  else rows.imu = [has(E && E.imu) ? 'warn' : 'off', '–', said(E && E.imu, 'none found')];
  if (esp && D.haveAlt) rows.baro = ['good', `${D.alt.toFixed(2)} m`, `from its zero · ${said(E && E.baro, '')}`];
  else rows.baro = [has(E && E.baro) ? 'warn' : 'off', '–', has(E && E.baro) ? `${E.baro}: no height yet` : said(E && E.baro, 'none found')];
  if (has(E && E.mag)) rows.mag = ['warn', '–', `${E.mag}: its readings aren't in the telemetry`];
  else {
    const scan = E && E.scan, answers = scan && scan.filter(a => a === 0x0C || a === 0x0D || a === 0x1E);
    rows.mag = ['off', 'none', !E || !E.t ? said(null) :
      `${E.magDriver === -1 ? 'off (mag=-1)' : 'not found'}${scan ? answers.length ? `; 0x${answers[0].toString(16)} answers` : '; nothing at 0x0D/0x1E' : ''} · yaw from the gyro`];
  }
  const tofE = D.espRange != null && n - D.espRangeT < 2;
  if (P && P.range) {
    const fresh = P.rAge >= 0 && P.rAge < 0.3;
    rows.tof = !fresh ? ['bad', '–', 'on the Pi: no reading in 0.3 s'] : P.r > 0 ? ['good', `${P.r.toFixed(2)} m`, 'ToF on the Pi']
      : P.r < 0 ? ['warn', 'no return', 'ToF on the Pi: beyond its reach, or too close'] : ['bad', '–', 'ToF on the Pi: not answering'];
  } else if (tofE) rows.tof = D.espRange > 0 ? ['good', `${D.espRange.toFixed(2)} m`, 'ToF on the ESP32'] : D.espRange < 0 ? ['warn', 'no return', 'ToF on the ESP32'] : ['bad', '–', 'ToF on the ESP32: not answering'];
  else rows.tof = ['off', 'none', P ? 'none set (dfb_pi --range, or tof=)' : 'waiting for the Pi'];
  if (P && P.flow) {
    const fresh = P.fAge >= 0 && P.fAge < 0.2;
    rows.flow = [!fresh ? 'bad' : P.fq >= 0.5 ? 'good' : 'warn', fresh ? `q ${P.fq.toFixed(2)}` : '–',
      fresh ? `brightness ${P.mean.toFixed(0)}, exposure ${P.exp.toFixed(1)} ms, gain ${P.gain.toFixed(1)}` : `no reading for ${P.fAge.toFixed(1)} s`];
  } else rows.flow = ['off', 'none', P ? 'no readings from dfb_flow' : 'waiting for the Pi'];
  if (P && P.nav) {
    const refs = [P.seen & 1 && 'baro', P.seen & 2 && 'GPS', P.seen & 4 && 'flow/ToF'].filter(Boolean).join(', ') || 'none';
    rows.nav = [P.posOk ? 'good' : 'warn', P.posOk ? `${Math.hypot(P.p[0], P.p[1]).toFixed(2)} m` : 'height only', `${P.posOk ? 'from home' : 'no horizontal reference'} · heard: ${refs}`];
  } else rows.nav = ['off', '–', P ? 'the navigation isn’t stepping' : 'waiting for the Pi'];
  const pw = n - D.powerT < 3 && D.power ? D.power.filter(p => p.kind > 0) : [];
  rows.power = pw.length ? ['good', `${pw.reduce((a, p) => a + p.a * p.v, 0).toFixed(1)} W`, pw.map(p => `${['', 'motors', 'pack 2', 'other'][p.kind | 0]} ${p.v.toFixed(2)} V ${p.a.toFixed(2)} A`).join(' · ')]
    : ['off', 'none', D.power ? 'silent' : 'none set (pmon=)'];
  rows.gps = P && P.seen & 2 ? ['good', 'heard', 'the navigation has had fixes'] : ['off', 'none', P ? 'none heard (dfb_pi --gps)' : 'waiting for the Pi'];
  return rows;
}
function updateSensors() {
  if (!sensNodes) return;
  const rows = sensorState();
  for (const [k] of SENSORS) {
    const [st, v, d] = rows[k], N = sensNodes[k], cls = 'lab-sensor ' + st;
    if (N.li.className !== cls) N.li.className = cls;
    if (N.v.textContent !== v) N.v.textContent = v;
    if (N.d.textContent !== d) { N.d.textContent = d; N.li.title = d; }
  }
}

// ── the header, the strip and the who-flies line ──
function pill(text, cls, title) { return el('span', { class: 'lab-pill ' + (cls || ''), title: title || '' }, text); }
let stripNodes = null;
function buildStrip() {
  const box = $('strip'); box.textContent = '';
  const stat = k => { const v = el('div', { class: 'v', text: '–' }), s = el('div', { class: 's', text: '' }); box.append(el('div', { class: 'lab-stat' }, el('div', { class: 'k', text: k }), v, s)); return { v, s }; };
  stripNodes = { prog: stat('Program flying'), rate: stat('Fast telemetry'), loop: stat('Loop time'), learn: stat('Model') };
}
function setText(node, s) { if (node.textContent !== s) node.textContent = s; }
function updateStatus() {
  const n = nowPerf(), live = espLive(), piLive = n - D.piT < 3;
  const P = $('pills'); P.textContent = '';
  P.append(pill(D.bridge ? 'Bridge' : 'Bridge: not connected', D.bridge ? 'good' : 'bad', 'runner/ground/wifi_bridge.py on this computer'));
  if (D.bridge) { P.append(el('span', { class: 'sep', text: '→' }), pill(piLive ? `Pi${D.info ? ` · ${(D.info.baud / 1000).toFixed(0)}k baud` : ''}` : 'Pi: silent', piLive ? 'good' : 'bad', "dfb_pi's lab port (14562)")); }
  if (D.bridge && piLive) P.append(el('span', { class: 'sep', text: '→' }), pill(live ? 'ESP32' : 'ESP32: silent', live ? 'good' : 'bad', 'Frames from the flight controller, through the Pi'));
  // the flight state and the battery, always in sight
  const st = live && D.state != null ? STATE_NAMES[D.state | 0] || String(D.state) : null, fb = $('flightBadge');
  setText(fb.querySelector('.v'), st || '–');
  fb.classList.toggle('armed', D.state === 1 && live); fb.classList.toggle('alarm', live && (D.state === 2 || D.state === 3));
  const pm = D.power && n - D.powerT < 3 && D.power.find(p => p.kind === 1), bb = $('battBadge');
  setText(bb.querySelector('.v'), live && D.vbatt > 0.3 ? `${D.vbatt.toFixed(2)} V` : pm ? `${pm.v.toFixed(2)} V` : '–');
  bb.title = pm ? `motor pack ${pm.v.toFixed(2)} V, ${pm.a.toFixed(2)} A, ${pm.mah.toFixed(0)} mAh used` : '';
  $('killBtn').classList.toggle('hot', armed() || ST.arm === 1 || testHeld != null);
  $('killBtn').disabled = !D.bridge;
  if (stripNodes) {
    const N = stripNodes, set = (o, v, s) => { setText(o.v, v); setText(o.s, s); };
    const telLive = n - D.telT < 3;
    const slot = telLive && D.act ? `slot ${D.act}` : '', since = flyingHash && D.act ? (flyingHash === editHash() ? 'matches the editor' : 'editor changed since') : '';
    set(N.prog, !telLive || D.act == null ? '–' : D.act === 0 ? 'built-in' : 'uploaded', telLive && D.trap ? `${D.trap} trap${D.trap > 1 ? 's' : ''}` : [slot, since].filter(Boolean).join(' · '));
    set(N.rate, n - D.ltelT < 1.5 ? `${D.ltelHz.toFixed(0)} Hz` : '–', n - D.ltelT < 1.5 ? (D.tune ? 'with commanded acceleration' : 'LTEL (no commanded acceleration)') : telLive ? 'slow telemetry only' : '');
    set(N.loop, telLive && D.loopUs != null ? `${D.loopUs.toFixed(0)} µs` : '–', telLive && D.loopMax != null ? `longest ${D.loopMax.toFixed(0)} µs` : '');
    const M = D.model;
    set(N.learn, !M ? '–' : !M.have ? 'none' : M.useLearned ? 'learned' : 'description', !M || !M.have ? 'no airframe on the Pi' : M.cal ? 'calibrating' : M.haveFit ? `fit: force ${(M.fit[0] * 100).toFixed(0)}%, turn ${(M.fit[1] * 100).toFixed(0)}% err` : 'not calibrated yet');
  }
  // who flies it, as the Pi says
  const Pi = D.pi, W = $('whoLine'); W.textContent = '';
  if (Pi && Pi.who && n - D.piSensT < 2) {
    W.append(el('span', {}, 'Flown by ', el('b', { text: Pi.who === 'sticks' ? 'the sticks (angle mode)' : 'the navigation' })),
             el('span', { text: `pilot ${Pi.pArm ? 'armed' : 'disarmed'}${Pi.pFly ? ', flying' : ''}${Pi.landing ? ', landing' : ''}` }));
    if (Pi.txtSticks) W.append(el('span', { text: 'text sticks live' }));
  } else W.append(el('span', { class: 'lab-muted', text: D.bridge ? 'Waiting for the Pi…' : 'Not connected.' }));
  $('emptyNote').hidden = live || ch.size > 0;
  updateSensors(); cogLegend();
  if (D.geo && nowPerf() - lastFacts > 1) { lastFacts = nowPerf(); geoFacts(); }
  testButtonsState(); if (mode === 'sticks') sticksShow();
}
let lastFacts = 0;
setInterval(() => { D.ltelHz = D.ltelN; D.ltelN = 0; }, 1000);

// ── each frame: the charts of the group shown, the airframe, the attitude ──
let lastViews = 0;
function frame() {
  if (!paused) tNowDrawn = offset == null ? 0 : nowPerf() + offset - 0.03;
  for (const c of charts) {
    if (c.kind === 'map') { drawMapCard(c); continue; }
    drawChart(c, tNowDrawn); legendValues(c, tNowDrawn);
  }
  if (performance.now() - lastViews > 33) { lastViews = performance.now(); drawViews(); }
  requestAnimationFrame(frame);
}
function drawViews() {
  const live = espLive();
  droneHits = fcDrawDrone($('droneView'), { geo: D.geo, u: D.motors, live, colors: D.geo ? D.geo.motors.map((_, i) => motorColor(i)) : [], sel: selMotor,
    hover: D.hoverCog, show, why: D.model && !D.model.have ? 'No airframe: dfb_pi runs without --airframe and --pi' : D.bridge ? 'Waiting for the airframe from the Pi…' : 'Connect to see the airframe' });
  const P = D.pi && nowPerf() - D.piSensT < 2 ? D.pi : null;
  const heights = [{ label: 'barometer', v: live && D.haveAlt ? D.alt : null, color: '--s1' },
                   { label: 'rangefinder', v: P && P.range && P.r > 0 && P.rAge < 0.3 ? P.r : null, color: '--s2' },
                   { label: 'navigation', v: P && P.nav ? P.p[2] : null, color: '--s3' }];
  fcDrawAttitude($('attView'), { live: live && !!D.att, roll: D.att ? D.att[0] : 0, pitch: D.att ? D.att[1] : 0, yaw: D.att ? D.att[2] : null,
    heights, target: P && P.nav && P.pFly ? P.target[2] : null });
  const hl = $('heightLegend'), key = heights.map(h => h.v == null ? 0 : 1).join('');
  if (hl.dataset.k !== key) { hl.dataset.k = key; hl.textContent = ''; for (const h of heights) if (h.v != null) hl.append(el('span', {}, el('i', { style: `--c:var(${h.color})` }), h.label)); if (!hl.childElementCount) hl.append(el('span', { class: 'lab-muted', text: 'No height source yet' })); }
}

// ── the control panel ──
// Every command goes to dfb_pi's command port as a line of text (the same ones fly.py and the radio's text use); its
// answer comes back and shows under the panel.
let mode = store.get('mode', 'nav');
function showMode(m) {
  mode = m; store.set('mode', m);
  for (const b of $('modeTabs').querySelectorAll('button')) b.setAttribute('aria-selected', String(b.dataset.mode === m));
  for (const s of document.querySelectorAll('.lab-mode')) s.hidden = s.dataset.mode !== m;
}
// arming takes two clicks: the first asks, the second (within 3 s) does it
function twoStep(btn, label, ask, act) {
  let armedAt = 0, timer = null;
  btn.addEventListener('click', () => {
    if (performance.now() - armedAt < 3000) { armedAt = 0; clearTimeout(timer); btn.classList.remove('confirm'); btn.textContent = label; act(); return; }
    if (ask && ask() === false) return;
    armedAt = performance.now(); btn.classList.add('confirm'); btn.textContent = `Confirm: ${label.toLowerCase()}`;
    timer = setTimeout(() => { btn.classList.remove('confirm'); btn.textContent = label; }, 3000);
  });
}
// held controls: something starts on press and stops on release (or when the page loses the pointer, the tab or the link)
function holdable(btn, start, stop, list = holds) {
  let on = false;
  const end = () => { if (!on) return; on = false; btn.classList.remove('held'); stop(); };
  btn.addEventListener('pointerdown', e => { if (e.button !== 0 || btn.disabled) return; try { btn.setPointerCapture(e.pointerId); } catch {} on = true; btn.classList.add('held'); if (start() === false) end(); });
  btn.addEventListener('pointerup', end); btn.addEventListener('pointercancel', end); btn.addEventListener('lostpointercapture', end);
  btn.addEventListener('keydown', e => { if ((e.key === ' ' || e.key === 'Enter') && !on && !e.repeat) { e.preventDefault(); on = true; btn.classList.add('held'); if (start() === false) end(); } });
  btn.addEventListener('keyup', e => { if (e.key === ' ' || e.key === 'Enter') end(); });
  list.push(end);
}
const holds = [], motorHolds = [];
// the navigation's moves: a velocity while held, 0 0 0 on release
let moving = false;
function moveHeld(v) { const sp = +$('moveSpeed').value; moving = true; return sendCommand(`move ${(v[0] * sp).toFixed(2)} ${(v[1] * sp).toFixed(2)} ${(v[2] * sp).toFixed(2)}`); }
function moveStop() { if (!moving) return; moving = false; sendCommand('move 0 0 0'); }
// the sticks: sent 10 times a second while held; a stop lets the ESP32's failsafe take it
const ST = { held: false, arm: 0, thr: 0, r: 0, p: 0, y: 0, timer: null };
function sticksLine() { const k = +$('stickRange').value; return `sticks ${ST.arm} ${ST.thr.toFixed(3)} ${(ST.r * k).toFixed(3)} ${(ST.p * k).toFixed(3)} ${(ST.y * k).toFixed(3)}`; }
function sticksShow() {
  $('sticksBox').setAttribute('aria-disabled', String(!ST.held));
  $('takeSticks').textContent = ST.held ? 'Give the sticks back' : 'Take the sticks'; $('takeSticks').classList.toggle('primary', !ST.held);
  $('stickArm').disabled = !ST.held; $('stickArm').textContent = ST.arm ? 'Disarm' : 'Arm'; $('stickArm').classList.toggle('on', !!ST.arm);
  setText($('thrVal'), `${Math.round(ST.thr * 100)}%`);
  setText($('rpVal'), `roll ${ST.r.toFixed(2)} · pitch ${ST.p.toFixed(2)} · yaw ${ST.y.toFixed(2)}`);
  const Pi = D.pi && nowPerf() - D.piSensT < 2 ? D.pi : null, navHasIt = Pi && Pi.who === 'navigation';
  setText($('stickState'), !ST.held ? (navHasIt ? 'The navigation has it now (it knows its position), so dfb_pi refuses text sticks: use Navigation, or run dfb_pi with --no-navigation.' : 'Not holding the sticks.')
    : ST.arm ? 'Armed by the sticks: the throttle flies it.' : navHasIt ? 'The navigation has it: dfb_pi refuses these sticks (see its answer below).' : 'Holding the sticks, disarmed.');
}
function takeSticks() {
  if (ST.held) {
    if (armed() && !confirm('It is armed and flying on these sticks. Giving them back stops them, and the ESP32\'s failsafe lands it. Give them back?')) return;
    return releaseSticks('given back');
  }
  if (!sendCommand(sticksLine(), { renew: true })) return;
  Object.assign(ST, { held: true, arm: 0, thr: 0, r: 0, p: 0, y: 0 }); $('thr').value = 0; $('yaw').value = 0; knob(0, 0);
  ST.timer = setInterval(() => sendCommand(sticksLine(), { renew: true }), 100);
  log('page', 'holding the sticks: sent 10 times a second'); sticksShow();
}
function releaseSticks(why) {
  if (!ST.held) return;
  ST.arm = 0; ST.thr = 0; sendCommand(sticksLine(), { renew: true }); sendCommand('sticks off', { quiet: true });
  clearInterval(ST.timer); ST.held = false; $('thr').value = 0; log('page', `sticks released (${why})`); sticksShow();
}
function knob(x, y) { const k = $('rpKnob'); k.style.transform = `translate(${x * 71}px, ${-y * 71}px)`; }
// the motor test: a motor (or all) spins while its button is held
let testHeld = null, testTimer = null;
function testLine(i) {
  const t = (+$('testThr').value).toFixed(2);
  return i === 'all' ? `motors ${Array.from({ length: D.nm }, () => t).join(' ')}` : `motor ${i + 1} ${t}`;
}
function testStart(i) {
  if (armed()) { log('page', 'the motor test needs it disarmed', 'bad'); return false; }
  if (ST.held) releaseSticks('a motor test');
  testHeld = i; selMotor = i === 'all' ? -1 : i;
  if (!sendCommand(testLine(i), { renew: true })) { testHeld = null; return false; }
  log('you', testLine(i));
  testTimer = setInterval(() => sendCommand(testLine(testHeld), { renew: true }), 200);
}
function testStop() { if (testHeld == null) return; clearInterval(testTimer); sendCommand(testHeld === 'all' ? 'motors off' : 'motor off'); testHeld = null; }
function buildMotorButtons() {
  for (const end of motorHolds) end();
  const box = $('motorBtns'); box.textContent = ''; motorHolds.length = 0;
  const n = D.geo ? D.geo.motors.length : D.nm;
  for (let i = 0; i < n; i++) {
    const name = D.geo ? D.geo.motors[i].name : `M${i + 1}`;
    const b = el('button', { type: 'button', 'data-i': i, title: `Hold to spin ${name}` }, el('i', { style: `background:var(${motorColor(i)})` }), name, el('small', { text: `motor ${i + 1}` }));
    holdable(b, () => testStart(i), testStop, motorHolds); box.append(b);
  }
  if (n > 1) { const b = el('button', { type: 'button', title: 'Hold to spin all of them' }, 'All', el('small', { text: `${n} motors` })); holdable(b, () => testStart('all'), testStop, motorHolds); box.append(b); }
}
function testButtonsState() {
  const dis = armed();
  for (const b of $('motorBtns').querySelectorAll('button')) { b.disabled = dis && !b.classList.contains('held'); b.classList.toggle('sel', +b.dataset.i === selMotor); }
}
// everything held lets go, and the drone is disarmed: the header's button and Esc
function releaseAll(why) { for (const end of holds.concat(motorHolds)) end(); moveStop(); testStop(); releaseSticks(why); }
// Held sticks keep going for a second with the arm switch off and the throttle down, so the ESP32 hears it and
// disarms (the motors stop); only then are they let go. (Letting go at once would leave it to the failsafe, which
// lands it in the air rather than stopping the motors.)
function disarmAll(fromIde) {
  // the runtime too (the IDE's panic), if the IDE is loaded: Esc and Disarm stop whatever the ESP32 runs
  if (!fromIde) { try { const W = $('ideFrame').contentWindow; if (W && W.fcIde) W.fcIde.panic(true); } catch {} }
  for (const end of holds.concat(motorHolds)) end(); moveStop(); testStop();
  sendCommand('disarm');
  if (ST.held) {
    ST.arm = 0; ST.thr = 0; ST.r = ST.p = ST.y = 0; $('thr').value = 0; knob(0, 0); sticksShow();
    sendCommand(sticksLine(), { renew: true });
    clearTimeout(disarmAll.t); disarmAll.t = setTimeout(() => releaseSticks('disarmed'), 1000);
  }
  log('page', 'disarm: sent', 'bad');
}

// ── the editor ──
const CORE = RN_TASK_FORMULAS.core;
const DEFS = Object.fromEntries(LAW_DEFS.map(d => [d.key, d]));
let edits = store.get('edits', {}), att = store.get('att', null), cur = store.get('fn', 'attitudeControl');
if (!CORE.includes(cur)) cur = 'attitudeControl';
for (const k of Object.keys(edits)) if (!CORE.includes(k) || edits[k] === fcLabDefault(k)) delete edits[k];
const editHash = () => JSON.stringify([Object.entries(edits).sort(), fcLabTune(att).att]);
let flyingHash = store.get('flying', null);
function fillSelect() {
  const sel = $('fnSel'); sel.textContent = '';
  for (const k of CORE) sel.append(el('option', { value: k, text: `${edits[k] != null ? '● ' : ''}${(DEFS[k] && DEFS[k].title) || k} (${k})` }));
  sel.value = cur;
  const n = Object.keys(edits).length, b = $('editedBadge');
  b.hidden = !n; b.textContent = `${n} edited`;
}
function showFormula() {
  const d = DEFS[cur] || {};
  $('fnDoc').textContent = d.doc || '';
  const args = (d.args || []).map(a => `${a[0]}: ${a[1]}`).join(', ');
  $('fnSig').textContent = `${cur}(${args})${d.returns ? ' → ' + d.returns : ''}`;
  $('code').value = edits[cur] != null ? edits[cur] : fcLabDefault(cur);
  $('resetFn').disabled = edits[cur] == null;
  gutter();
}
function gutter(errLine) {
  const n = $('code').value.split('\n').length, G = $('gutter'); G.textContent = '';
  for (let i = 1; i <= n; i++) G.append(i === errLine ? el('span', { class: 'err', text: String(i) }) : String(i), '\n');
  G.scrollTop = $('code').scrollTop;
}
function onCodeInput() {
  const v = $('code').value;
  if (v === fcLabDefault(cur)) delete edits[cur]; else edits[cur] = v;
  store.set('edits', edits); $('resetFn').disabled = edits[cur] == null;
  fillSelect(); gutter(); markStale();
}
function buildGains() {
  const T = fcLabTune(att).att, Dft = TUNE_DEFAULTS.att, tb = $('gains'); tb.textContent = '';
  tb.append(el('tr', {}, el('th', {}), ...['roll', 'pitch', 'yaw'].map(a => el('th', { text: a }))));
  const rows = [['kR', 'kR · attitude'], ['kW', 'kW · rate damping'], ['kI', 'kI · integral']];
  for (const [g, name] of rows) {
    const tr = el('tr', {}, el('th', { text: name }));
    for (let i = 0; i < 3; i++) {
      const inp = el('input', { type: 'number', step: 'any', value: T[g][i], 'aria-label': `${g} ${['roll', 'pitch', 'yaw'][i]}` });
      inp.classList.toggle('changed', +T[g][i] !== Dft[g][i]);
      inp.addEventListener('input', () => {
        const v = parseFloat(inp.value); const A = fcLabTune(att).att; if (Number.isFinite(v) && v >= 0) A[g][i] = v;
        att = JSON.stringify(A) === JSON.stringify(fcLabTune(null).att) ? null : A; store.set('att', att);
        inp.classList.toggle('changed', +A[g][i] !== Dft[g][i]); markStale();
      });
      tr.append(el('td', {}, inp));
    }
    tb.append(tr);
  }
}
let lastBuild = null;
function markStale() { lastBuild = null; const b = $('buildInfo'); b.className = 'lab-build'; b.textContent = 'Changed: Check, or Send to drone (it checks first).'; }
function check(useEdits = edits, useAtt = att) {
  const t0 = performance.now(), r = fcLabBuild(useEdits, useAtt), ms = performance.now() - t0, b = $('buildInfo');
  if (r.errors) {
    const [k, msg] = Object.entries(r.errors)[0];
    b.className = 'lab-build bad'; b.textContent = `${k}: ${msg}`;
    const m = /\(line (\d+)\)/.exec(msg); if (k === cur && m) gutter(+m[1]);
    if (k !== cur && CORE.includes(k)) b.textContent += `\n(in ${k}: pick it above to fix it)`;
    return null;
  }
  b.className = 'lab-build ok';
  const n = Object.keys(useEdits).length;
  b.textContent = `Compiles: ${r.bytes.toLocaleString()} of ${FCLAB_IMG_MAX.toLocaleString()} bytes, ${r.formulas} formulas with their self-tests (${ms.toFixed(0)} ms).\n` +
    `${n ? `${n} edited formula${n > 1 ? 's' : ''}` : 'Default formulas'}${useAtt ? ', edited gains' : ''}; ${cur}: ${r.steps[cur]} steps a call at most.`;
  gutter(); lastBuild = r; return r;
}

// ── sending a program (lab_tap.h: pieces, 'g', the missing list, then the ESP32's words) ──
const STEPS = [['build', 'Compiled with self-tests'], ['pi', 'On the Pi (pieces over Wi-Fi)'], ['uart', 'Over the UART to the ESP32'],
               ['check', 'Checked and self-tested on the ESP32'], ['shadow', 'Running in the background'], ['swap', 'Flying']];
let U = null;
function stepsShow() {
  const ol = $('steps'); ol.textContent = '';
  if (!U) return;
  for (const [k, name] of STEPS) { const s = U.steps[k] || {}; ol.append(el('li', { class: s.st || '' }, name, el('span', { class: 'd', text: s.d || '' }))); }
}
function step(k, st, d) { if (!U) return; U.steps[k] = { st, d: d != null ? d : (U.steps[k] || {}).d }; U.lastProgress = nowPerf(); stepsShow(); }
function fail(k, why) { if (!U) return; step(k, 'fail', why); log('page', `program not flying: ${why}`, 'bad'); U.done = true; clearInterval(U.timer); $('sendBtn').disabled = $('sendDefaults').disabled = false; }
function send(defaults) {
  if (!ws || ws.readyState !== 1) { log('page', 'connect to the bridge first', 'bad'); return; }
  if (U && !U.done) { log('page', 'a program is still on its way', 'bad'); return; }
  if (D.info && !D.info.uart) { log('page', 'this drone links the ESP32 over MQTT: programs go by its UART only', 'bad'); return; }
  const live = nowPerf() - D.stateT < 1.5, flying = live && (D.state === 1 || D.state === 2);
  if (flying && !confirm('The drone is armed. The new program runs 1 s in the background, then blends in over 0.3 s and flies it.\n\nSend it now?')) return;
  if (!live && !confirm("The ESP32 isn't heard right now (no telemetry). Send anyway?")) return;
  const useEdits = defaults ? {} : edits, useAtt = defaults ? null : att;
  U = { steps: {}, id: (Math.random() * 0xffffffff) >>> 0, tries: 0, done: false, hash: defaults ? JSON.stringify([[], fcLabTune(null).att]) : editHash(), defaults };
  step('build', 'doing'); const r = check(useEdits, useAtt);
  if (!r) return fail('build', 'it does not compile (see above)');
  step('build', 'done', `${r.bytes.toLocaleString()} bytes`);
  U.img = r.img; U.piece = (D.info && D.info.piece) || 1024;
  $('sendBtn').disabled = $('sendDefaults').disabled = true;
  pieces(null); go();
  U.timer = setInterval(() => {
    if (U.done) return clearInterval(U.timer);
    const quiet = nowPerf() - U.lastProgress;
    if (!U.accepted && quiet > 1.5) { if (++U.tries > 6) return fail('pi', 'no answer from the Pi (is dfb_pi running, with its lab port?)'); go(); U.lastProgress = nowPerf(); }
    else if (U.accepted && quiet > (U.steps.uart && U.steps.uart.st === 'doing' ? 12 : 6)) fail(Object.keys(U.steps).pop(), 'no word from the ESP32 (ESP32 status asks it)');
  }, 300);
  log('page', `sending ${defaults ? 'the default formulas' : 'the edited program'}: ${r.bytes} bytes in ${Math.ceil(r.bytes / U.piece)} pieces`);
}
function header(kind, extra = 0) { const h = new Uint8Array(12 + extra), dv = new DataView(h.buffer); h[0] = kind; dv.setUint32(4, U.id, true); dv.setUint32(8, U.img.length, true); return { h, dv }; }
function pieces(bits) {
  const n = Math.ceil(U.img.length / U.piece); let sent = 0;
  for (let k = 0; k < n; k++) {
    if (bits && (bits[k >> 3] >> (k & 7)) & 1) continue;
    const off = k * U.piece, data = U.img.subarray(off, Math.min(U.img.length, off + U.piece)), { h, dv } = header(0x70, 4 + data.length);
    dv.setUint32(12, off, true); h.set(data, 16); ws.send(h); sent++;
  }
  step('pi', 'doing', bits ? `${sent} piece${sent > 1 ? 's' : ''} again` : `${n} pieces`);
}
function go() { ws.send(header(0x67).h); }
function uploadMissing(id, total, bits) {
  if (!U || U.done || id !== U.id || total !== U.img.length) return;
  if (++U.tries > 8) return fail('pi', 'pieces keep getting lost on the way to the Pi');
  pieces(bits); go();
}
function uploadHears(type, s) {
  if (!U || U.done) return;
  if (type === LINK.TEXT && s.startsWith('program:')) {
    if (/to the ESP32, about/.test(s)) { U.accepted = true; step('pi', 'done'); step('uart', 'doing', (/about ([\d.]+ s)/.exec(s) || [])[1] || ''); }
    else if (/all of it went in ([\d.]+ s)/.test(s)) { step('uart', 'done', /in ([\d.]+ s)/.exec(s)[1]); step('check', 'doing', ''); }
    else fail(U.accepted ? 'uart' : 'pi', s.replace(/^program: /, ''));
    return;
  }
  if (type !== LINK.EVENT) return;
  if (/^received a program/.test(s)) { if (!U.steps.uart || U.steps.uart.st !== 'done') step('uart', 'done'); step('check', 'doing'); }
  else if (/^checked and self-tested/.test(s)) { step('check', 'done', (/in (\d+ ms)/.exec(s) || [])[1] || ''); step('shadow', 'doing', '1 s beside the flying one'); }
  else if (/^program loaded/.test(s)) step('shadow', 'doing', '1 s beside the flying one');
  else if (/^program swapped in/.test(s)) {
    step('shadow', 'done', ''); step('swap', 'done', 'swapped in'); U.done = true; clearInterval(U.timer);
    flyingHash = U.hash; store.set('flying', flyingHash); $('sendBtn').disabled = $('sendDefaults').disabled = false;
  }
  else if (/^program rejected/.test(s)) {
    const why = s.replace(/^program rejected:? ?/, '').trim(), inShadow = !!U.steps.shadow;
    // (in the background run the ESP32 names the formula that went wrong: a number that isn't finite, a trap or its step limit)
    fail(inShadow ? 'shadow' : 'check', inShadow && /^[A-Za-z]\w*$/.test(why) ? `${why} went wrong in the background run (a number that isn't finite, a trap, or its step limit); the program before it flies on` : why || 'rejected');
  }
  else if (/^dropped a /.test(s) && U.steps.uart && U.steps.uart.st !== 'done') fail('uart', s);
}

// ── recording ──
function startRecording() {
  rec = { rows: [], nm: Math.max(D.nm, 4), t: new Date() };
  $('recBtn').setAttribute('aria-pressed', 'true'); $('recBtn').textContent = 'Stop and save';
}
function stopRecording() {
  const r = rec; rec = null; $('recBtn').setAttribute('aria-pressed', 'false'); $('recBtn').textContent = 'Record'; $('recInfo').textContent = '';
  if (!r || !r.rows.length) return;
  const head = ['pi_t', 'fc_t_mod256', 'state', 'roll_deg', 'pitch_deg', 'yaw_deg', 'wx_dps', 'wy_dps', 'wz_dps', 'ax', 'ay', 'az', 'alpha_x', 'alpha_y', 'alpha_z', 'vbatt', 'height',
    ...Array.from({ length: r.nm }, (_, i) => `m${i + 1}`), 'stick_throttle', 'stick_roll', 'stick_pitch', 'stick_yaw'];
  const blob = new Blob([head.join(',') + '\n' + r.rows.join('\n') + '\n'], { type: 'text/csv' });
  const a = el('a', { href: URL.createObjectURL(blob), download: `fc-lab-${r.t.toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv` });
  document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 5000);
  log('page', `saved ${r.rows.length} samples`);
}
setInterval(() => { if (rec) $('recInfo').textContent = `${rec.rows.length.toLocaleString()} samples`; }, 500);


// ── wiring the page ──
$('wsUrl').value = store.get('url', $('wsUrl').value);
$('connForm').addEventListener('submit', e => { e.preventDefault(); connect(); });
$('cmdForm').addEventListener('submit', e => { e.preventDefault(); const v = $('cmdIn').value.trim(); if (v) { sendCommand(v); $('cmdIn').value = ''; } });
$('logClear').addEventListener('click', () => { $('log').textContent = ''; });
$('statusBtn').addEventListener('click', () => { if (ws && ws.readyState === 1) { ws.send(new Uint8Array([0x73, 0, 0, 0])); log('you', 'ESP32 status'); } else log('page', 'not connected', 'bad'); });
$('sensAsk').addEventListener('click', () => { sendCommand('esp32 show'); D.askedT = nowPerf(); });
$('sensScan').addEventListener('click', () => { if (armed()) return log('page', 'the I²C scan holds the bus for a moment: disarm first', 'bad'); sendCommand('esp32 scan'); });
// the side's tabs: Control and Formulas
const sideTab = id => {
  for (const [t, p] of [['tabControl', 'panelControl'], ['tabProgram', 'panelProgram']]) { $(t).setAttribute('aria-selected', String(t === id)); $(p).hidden = t !== id; }
  store.set('side', id);
};
$('tabControl').addEventListener('click', () => sideTab('tabControl'));
$('tabProgram').addEventListener('click', () => sideTab('tabProgram'));
sideTab(store.get('side', 'tabControl'));
// the airframe's toggles, and picking a motor on it
for (const b of $('geoSeg').querySelectorAll('button')) {
  b.setAttribute('aria-pressed', String(!!show[b.dataset.k]));
  b.addEventListener('click', () => { show[b.dataset.k] = !show[b.dataset.k]; b.setAttribute('aria-pressed', String(show[b.dataset.k])); store.set('show', show); });
}
$('droneView').addEventListener('click', ev => {
  const r = ev.currentTarget.getBoundingClientRect(), x = ev.clientX - r.left, y = ev.clientY - r.top;
  const h = droneHits.find(h => Math.hypot(h.x - x, h.y - y) <= h.r + 4);
  selMotor = h ? h.i : -1;
  if (h) { showMode('test'); sideTab('tabControl'); }
});
// the control panel
for (const b of $('modeTabs').querySelectorAll('button')) b.addEventListener('click', () => showMode(b.dataset.mode));
showMode(mode);
twoStep($('navArm'), 'Arm', () => { if (!espLive()) { log('page', 'the ESP32 isn’t heard: not arming blind', 'bad'); return false; } }, () => sendCommand('arm'));
$('navDisarm').addEventListener('click', () => sendCommand('disarm'));
$('navTakeoff').addEventListener('click', () => { const h = +$('tkH').value; if (!(h > 0.1 && h <= 10)) return log('page', 'a take-off height from 0.1 to 10 m', 'bad'); sendCommand(`takeoff ${h}`); });
$('navHold').addEventListener('click', () => sendCommand('hold'));
$('navHome').addEventListener('click', () => sendCommand('home'));
$('navLand').addEventListener('click', () => sendCommand('land'));
for (const b of document.querySelectorAll('#dpad button, #updown button')) holdable(b, () => moveHeld(b.dataset.v.split(',').map(Number)), moveStop);
$('gotoForm').addEventListener('submit', e => { e.preventDefault(); const v = ['gx', 'gy', 'gz'].map(id => +$(id).value); if (v.every(Number.isFinite)) sendCommand(`goto ${v.join(' ')}`); });
$('headForm').addEventListener('submit', e => { e.preventDefault(); const v = +$('hd').value; if (Number.isFinite(v)) sendCommand(`heading ${v}`); });
for (const b of document.querySelectorAll('[data-turn]')) b.addEventListener('click', () => {
  const P = D.pi, base = P && P.heading != null && Number.isFinite(P.heading) ? P.heading * DEG : +$('hd').value || 0;
  const h = Math.round(((base + +b.dataset.turn) % 360 + 540) % 360 - 180); $('hd').value = h; sendCommand(`heading ${h}`);
});
for (const b of document.querySelectorAll('[data-cmd]')) b.addEventListener('click', () => {
  if (b.dataset.confirm && !confirm(b.dataset.confirm)) return;
  sendCommand(b.dataset.cmd);
});
// the sticks
$('takeSticks').addEventListener('click', takeSticks);
twoStep($('stickArm'), 'Arm', () => {
  if (ST.arm) { ST.arm = 0; sticksShow(); return false; }                      // (disarming: at once)
  if (ST.thr > 0.05) { log('page', 'throttle down first, then arm', 'bad'); return false; }
}, () => { ST.arm = 1; sticksShow(); });
$('thr').addEventListener('input', () => { ST.thr = +$('thr').value; sticksShow(); });
$('yaw').addEventListener('input', () => { ST.y = +$('yaw').value; sticksShow(); });
const yawBack = () => { $('yaw').value = 0; ST.y = 0; sticksShow(); };
$('yaw').addEventListener('pointerup', yawBack); $('yaw').addEventListener('pointercancel', yawBack); $('yaw').addEventListener('blur', yawBack);
{ // the roll/pitch pad: drag the knob; it springs back to the middle on release
  const pad = $('rpPad'); let dragging = false;
  const at = ev => { const r = pad.getBoundingClientRect(), R = r.width / 2 - 17; let x = (ev.clientX - r.left - r.width / 2) / R, y = -(ev.clientY - r.top - r.height / 2) / R; const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; } ST.r = x; ST.p = y; knob(x, y); sticksShow(); };
  const back = () => { dragging = false; ST.r = 0; ST.p = 0; knob(0, 0); sticksShow(); };
  pad.addEventListener('pointerdown', ev => { dragging = true; pad.setPointerCapture(ev.pointerId); at(ev); });
  pad.addEventListener('pointermove', ev => { if (dragging) at(ev); });
  pad.addEventListener('pointerup', back); pad.addEventListener('pointercancel', back);
}
$('testThr').addEventListener('input', () => { setText($('testThrVal'), `${Math.round(+$('testThr').value * 100)}%`); });
// stopping: the header's button and Esc disarm; a hidden tab or a lost window lets go of everything held
$('killBtn').addEventListener('click', () => disarmAll());
document.addEventListener('keydown', e => {
  if (e.key === 'Escape') { e.preventDefault(); disarmAll(); return; }
  if (e.code === 'Space' && !e.target.closest('input,textarea,select,button,[role="application"]')) { e.preventDefault(); togglePause(); }
});
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseAll('the tab was hidden'); });
window.addEventListener('blur', () => { for (const end of holds.concat(motorHolds)) end(); moveStop(); testStop(); });
// the scope's toolbar
for (const b of $('winSeg').querySelectorAll('button')) {
  b.setAttribute('aria-pressed', String(+b.dataset.w === win));
  b.addEventListener('click', () => { win = +b.dataset.w; store.set('win', win); for (const o of $('winSeg').querySelectorAll('button')) o.setAttribute('aria-pressed', String(o === b)); });
}
const togglePause = () => { paused = !paused; $('pauseBtn').setAttribute('aria-pressed', String(paused)); $('pauseBtn').textContent = paused ? 'Resume' : 'Pause'; };
$('pauseBtn').addEventListener('click', togglePause);
$('recBtn').addEventListener('click', () => rec ? stopRecording() : startRecording());
// the formulas
$('fnSel').addEventListener('change', () => { cur = $('fnSel').value; store.set('fn', cur); showFormula(); });
$('code').addEventListener('input', onCodeInput);
$('code').addEventListener('scroll', () => { $('gutter').scrollTop = $('code').scrollTop; });
$('code').addEventListener('keydown', e => {
  if (e.key === 'Tab' && !e.shiftKey && !e.altKey && !e.metaKey && !e.ctrlKey) { e.preventDefault(); document.execCommand('insertText', false, '  '); }
  if (e.key === 'Enter' && (e.metaKey || e.ctrlKey)) { e.preventDefault(); check(); }
});
$('resetFn').addEventListener('click', () => { delete edits[cur]; store.set('edits', edits); fillSelect(); showFormula(); markStale(); });
$('resetGains').addEventListener('click', () => { att = null; store.set('att', null); buildGains(); markStale(); });
$('checkBtn').addEventListener('click', () => check());
$('sendBtn').addEventListener('click', () => send(false));
$('sendDefaults').addEventListener('click', () => send(true));

buildStrip(); buildSensors(); buildCharts(); buildMotorButtons(); geoFacts(); sticksShow();
fillSelect(); showFormula(); buildGains(); updateStatus();
setInterval(updateStatus, 250);
requestAnimationFrame(frame);
if (new URLSearchParams(location.search).has('connect')) connect();
// ── the IDE: your own program for the runtime (mode=runtime), in an overlay over this page ──
function openIde() {
  const O = $('ideOverlay'), F = $('ideFrame');
  if (!F.getAttribute('src')) F.setAttribute('src', 'fc-ide.html?embedded');
  O.hidden = false; document.body.classList.add('lab-ide-open'); store.set('ide', true);
  try { F.contentWindow.focus(); } catch {}
}
function closeIde() { $('ideOverlay').hidden = true; document.body.classList.remove('lab-ide-open'); store.set('ide', false); }
$('ideOpen').addEventListener('click', openIde); $('ideOpen2').addEventListener('click', openIde);
if (store.get('ide', false)) openIde();
window.fcLab = { D, ch, check, send, HOV, disarmAll, openIde, closeIde,   // (the IDE in the overlay, tests and the console)
  link: { open: () => !!(ws && ws.readyState === 1), send: b => { if (ws && ws.readyState === 1) { ws.send(b); return true; } return false; },
          on: f => linkSubs.add(f), off: f => linkSubs.delete(f), connect: () => { if (!ws) connect(); }, info: () => D.info,
          command: s => sendCommand(s, { quiet: true }) } };   // (dfb_pi's command port: `esp32 LINE` is a setting for the ESP32)
})();
