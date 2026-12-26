'use strict';
// A flight log as the drone's Pi writes it (runner/pi/flight_log.h: its records), read; and the zip LiftLab makes of it,
// and reads back (docs/flight-log.md). Nothing here touches the page: flight-log-ui.js takes logs down and shows them,
// log-replay.js flies them again, tools/test_flight_log.js checks this with Node.
//
// The zip: each kind of data as a table (CSV, times in seconds from the log's start), the messages as text, the camera's
// pictures, all of that once more as one MCAP for robot tools (js/mcap.js writes it), the program that flew (the FC lab
// opens it), and flight.liftlog, the records as they came: opening the zip reads that and log.json, so nothing is lost or
// rounded on the way. The Pi keeps the records: they take a fraction of an MCAP's room in its memory.

const FLR = { TEL: 0x8B, LOG: 0x8C, EVENT: 0x81, REPORT: 0x82, TEXT: 0, PI_TEL: 0xA4, PI_LOG: 0xA5, PI_WHY: 0xA6, KNOBS: 0xB2, FLOW: 0xB3, RANGE: 0xB4, PIC: 0xB5, CTL: 0xB6, SET: 0xB7, MOUNT: 0xB8, PIC_CAM: 0xB9 };
const FL_T = { STEP: 0, TIME: 1, FLAGS: 2, WHY: 3, LOOP: 4, STEPS: 5, DROP: 6, SEQ: 7, PROG: 8, NOUT: 9, NSHOW: 10, S: 11, SN: 21 };   // (rt_core.h's telemetry)
const FL_CTL = { 1: 'Stop', 2: 'Run', 3: 'Restart', 4: 'Trace', 5: 'Trace trigger', 6: 'Stop the program' };
const FL_S = ['t', 'gyroX_rad_s', 'gyroY_rad_s', 'gyroZ_rad_s', 'accX_m_s2', 'accY_m_s2', 'accZ_m_s2', 'imuOk', 'haveMag', 'magX', 'magY', 'magZ', 'haveBaro', 'baro_m', 'baroNew', 'haveRange', 'range_m', 'vbatt_V', 'panic', 'linkAge_s', 'outputs'];
const FL_FLOW = ['age_s', 'dt_s', 'cameraX_rad_s', 'cameraY_rad_s', 'quality', 'forward_rad_s', 'left_rad_s', 'texture', 'residual', 'brightness', 'exposure_ms', 'gain', 'took_ms', 'lens_rad_per_px'];
const flYield = () => new Promise(r => { if (typeof MessageChannel === 'undefined') { setTimeout(r); return; } const c = new MessageChannel(); c.port1.onmessage = () => { c.port1.close(); r(); }; c.port2.postMessage(0); });
// Long work in slices: the page also sends a drone its knobs twenty times a second
function flSlicer(ms = 12) { let t = performance.now(); return async () => { if (performance.now() - t > ms) { await flYield(); t = performance.now(); } }; }

/* ── the records ── */
// → tracks, each oldest first, its times t in seconds from the log's first record:
//   fc, pi: rows of the runtime's telemetry (Float32Array, rt_core.h's layout); knobs: rows; flow, range: rows; pics:
//   { t, w, h, frame, exposure, gain, level, at } (its bytes: flPic); more: those of the drone's other cameras, each with its number, cam; power: text; words: { t, type, at, len } (flWords)
async function flParse(b, slice = flSlicer()) {
  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength), track = () => ({ t: [], v: [] });
  const L = { bytes: b, fc: track(), pi: track(), knobs: track(), flow: track(), range: track(), power: track(), pics: [], more: [], words: [], mount: null, seconds: 0, t0: 0, odd: 0 };
  const packed = { [FLR.TEL]: L.fc, [FLR.PI_TEL]: L.pi, [FLR.KNOBS]: L.knobs }, plain = { [FLR.FLOW]: L.flow, [FLR.RANGE]: L.range };
  let at = 0, n = 0, first = null;
  while (at + 8 <= b.length) {
    const type = b[at], flags = b[at + 1], len = dv.getUint16(at + 2, true), p = at + 8; if (p + len > b.length) { L.odd++; break; }
    const ti = dv.getUint32(at + 4, true) / 1e4; if (first == null && type !== FLR.PIC && type !== FLR.PIC_CAM) first = ti;
    const t = Math.max(0, ti - (first ?? ti)); if (t > L.seconds) L.seconds = t;
    if (packed[type]) {
      const T = packed[type]; let row = null;
      if (!(flags & 1)) row = new Float32Array(b.slice(p, p + (len & ~3)).buffer);
      else {
        const prev = T.v[T.v.length - 1], m = b[p];
        if (prev && prev.length === m) {
          row = prev.slice(); const u = new Uint32Array(row.buffer); let k = p + 1 + ((m + 3) >> 2);
          for (let i = 0; i < m; i++) { const c = b[p + 1 + (i >> 2)] >> (2 * (i & 3)) & 3; if (!c) continue; let x = 0; for (let j = 0; j <= c; j++) x |= b[k++] << (8 * j); u[i] ^= x; }
          if (k !== p + len) row = null;
        }
      }
      if (row) { T.t.push(t); T.v.push(row); } else L.odd++;
    } else if (plain[type]) { plain[type].t.push(t); plain[type].v.push(new Float32Array(b.slice(p, p + (len & ~3)).buffer)); }
    else if (type === FLR.PIC || type === FLR.PIC_CAM) {
      const cam = type === FLR.PIC_CAM && len > 24 ? dv.getUint32(p, true) : 0, o = cam ? p + 4 : p, w = dv.getUint16(o, true), h = dv.getUint16(o + 2, true);
      if (len === o - p + 20 + w * h) (cam ? L.more : L.pics).push({ t, w, h, frame: dv.getUint32(o + 4, true), exposure: dv.getFloat32(o + 8, true), gain: dv.getFloat32(o + 12, true), level: dv.getFloat32(o + 16, true), at: o + 20, ...(cam ? { cam } : {}) }); else L.odd++;
    } else if (type === FLR.MOUNT) L.mount = Array.from(new Float32Array(b.slice(p, p + 16).buffer));
    else if (type === FLR.REPORT && len > 6 && flText(b, p, 6) === 'power:') { L.power.t.push(t); L.power.v.push(flText(b, p, len)); }
    else L.words.push({ t, type, at: p, len });
    at = p + len; if (!(++n & 255)) await slice();
  }
  L.t0 = first || 0;
  return L;
}
const flText = (b, at, n) => new TextDecoder().decode(b.subarray(at, at + n));
const flPic = (L, p) => L.bytes.subarray(p.at, p.at + p.w * p.h);
// How its camera was mounted [picture's right and up → forward, right and up → left], from the rates logged both as the
// camera saw them and turned to the drone; null: they say too little
function flCamera(L) {
  let xx = 0, xy = 0, yy = 0; const a = [0, 0, 0, 0];
  for (const f of L.flow.v) { const [x, y, , F, l] = [f[2], f[3], 0, f[5], f[6]]; if (!Number.isFinite(x + y + F + l)) continue; xx += x * x; xy += x * y; yy += y * y; a[0] += F * x; a[1] += F * y; a[2] += l * x; a[3] += l * y; }
  const d = xx * yy - xy * xy; if (!(d > 1e-9)) return null;
  return [(a[0] * yy - a[1] * xy) / d, (a[1] * xx - a[0] * xy) / d, (a[2] * yy - a[3] * xy) / d, (a[3] * xx - a[2] * xy) / d];
}
// The index of the last of times t at or before x (−1: none)
function flAt(t, x) { let a = 0, b = t.length; while (a < b) { const m = (a + b) >> 1; if (t[m] <= x) a = m + 1; else b = m; } return a - 1; }
// { 1: {volts, amps, mah}, … } by the monitor's channel, with its pack's name
function flPower(text) {
  const out = [];
  for (const [, ch, name, v, a, m] of text.matchAll(/\bchannel ([1-3]) \(?([^)\d]+?)\)? (-?[\d.]+) V (-?[\d.]+) A (-?[\d.]+) mAh/g)) out.push({ ch: +ch, name, volts: +v, amps: +a, mah: +m });
  return out;
}
// The messages, as [time, who, text]. C: the program compiled (rtCompile: its log() lines are numbers without it)
function flWords(L, C) {
  const out = [], b = L.bytes, lines = (w, who, sites) => {
    const dv = new DataView(b.buffer, b.byteOffset + w.at, w.len);
    for (let q = 0; q + 8 <= w.len;) {
      const site = dv.getUint16(q + 4, true), n = dv.getUint16(q + 6, true); if (q + 8 + 4 * n > w.len) break;
      const f = new Float32Array(b.slice(w.at + q + 8, w.at + q + 8 + 4 * n).buffer), S = sites && sites[site]; q += 8 + 4 * n;
      if (!S) { out.push([w.t, who, `log ${site}: ${Array.from(f, x => +x.toPrecision(6)).join(' ')}`]); continue; }
      let at = 0; const vals = []; for (const p of S.parts) { if (p.label !== undefined || p.none) continue; const k = tsize(p.t); vals.push(f.subarray(at, at + k)); at += k; }
      out.push([w.t, who, rtDecode(S, k => vals[k]).map(p => p.label !== undefined ? p.label : rtFmt(p.value)).join(' ')]);
    }
  };
  for (const w of L.words) {
    if (w.type === FLR.LOG) lines(w, 'program', C && C.sites);
    else if (w.type === FLR.PI_LOG) lines(w, 'Pi program', C && C.pi && C.pi.sites);
    else if (w.type === FLR.CTL) { const c = new DataView(b.buffer, b.byteOffset + w.at, w.len).getUint32(0, true); out.push([w.t, 'LiftLab', FL_CTL[c] || `command ${c}`]); }
    else { const s = flText(b, w.at, w.len); out.push([w.t, w.type === FLR.SET ? 'setting' : w.type === FLR.TEXT ? 'Pi' : w.type === FLR.PI_WHY ? 'Pi program' : 'ESP32', s]); }
  }
  return out;
}
const flFlags = f => { const x = f | 0; return !(x & 4) ? 'no program' : x & 2 ? 'stopped' : x & 1 ? 'held' : 'running'; };
// Whether the program runs, from the telemetry: [[from, to], …] in seconds
function flRuns(L) {
  const out = []; let on = null; L.fc.v.forEach((f, i) => { const r = (f[FL_T.FLAGS] & 7) === 4; if (r && on == null) on = L.fc.t[i]; else if (!r && on != null) { out.push([on, L.fc.t[i]]); on = null; } });
  if (on != null) out.push([on, L.seconds]); return out;
}

/* ── the tables ── */
const flNum = x => Number.isFinite(x) ? String(+x.toPrecision(7)) : '';
const flCell = s => { s = String(s); return /[",\n]/.test(s) ? '"' + s.replace(/"/g, '""') + '"' : s; };
const flNames = (want, n, stem) => Array.from({ length: n }, (_, i) => want && want[i] != null ? want[i] : stem + (i + 1));
// A table as bytes, row by row in slices
async function flCsv(head, n, row, slice) {
  const enc = new TextEncoder(), parts = [enc.encode(head.map(flCell).join(',') + '\n')]; let s = '';
  for (let i = 0; i < n; i++) { const r = row(i); if (r) s += r.join(',') + '\n'; if (s.length > 1 << 16) { parts.push(enc.encode(s)); s = ''; await slice(); } }
  if (s) parts.push(enc.encode(s));
  return mcapJoin(parts);
}
// What a runtime's telemetry has names for: its outputs (or what the Pi sets) and what its program shows
const flTelNames = (T, show, outs, outNames) => ({ outs: flNames(outNames, Math.max(0, ...new Set(T.v.map(f => f[FL_T.NOUT] | 0))), outs), shows: flNames(show, Math.max(0, ...new Set(T.v.map(f => f[FL_T.NSHOW] | 0))), 'show') });
function flTelTable(T, N, sNames, slice) {
  const nOut = N.outs.length, head = ['time_s', 'step', 'state', 'program', 'loop_us', 'knobs_heard', ...sNames, ...N.outs, ...N.shows];
  return flCsv(head, T.v.length, i => {
    const f = T.v[i], o = f[FL_T.NOUT] | 0, s = f[FL_T.NSHOW] | 0, base = FL_T.S + FL_T.SN, pad = new Array(nOut - o).fill('');
    return [T.t[i].toFixed(4), flNum(f[FL_T.STEP]), flFlags(f[FL_T.FLAGS]), flNum(f[FL_T.PROG]), flNum(f[FL_T.LOOP]), flNum(f[FL_T.SEQ]), ...sNames.length ? Array.from(f.subarray(FL_T.S, base), flNum) : [],
      ...Array.from(f.subarray(base, base + o), flNum), ...pad, ...Array.from(f.subarray(base + o, base + o + s), flNum)];
  }, slice);
}

/* ── the same as an MCAP ── */
// (ROS 2's own messages for a line said and a picture: viewers have panels for them)
const FL_STAMP = rosType('builtin_interfaces/Time', [['int32', 'sec'], ['uint32', 'nanosec']]);
const FL_LINE = rosType('rcl_interfaces/Log', [...['DEBUG=10', 'INFO=20', 'WARN=30', 'ERROR=40', 'FATAL=50'].map(c => ['uint8', c]), [FL_STAMP, 'stamp'], ['uint8', 'level'], ['string', 'name'], ['string', 'msg'], ['string', 'file'], ['string', 'function'], ['uint32', 'line']]);
const FL_PICTURE = rosType('sensor_msgs/CompressedImage', [[rosType('std_msgs/Header', [[FL_STAMP, 'stamp'], ['string', 'frame_id']]), 'header'], ['string', 'format'], ['uint8[]', 'data']]);
const flFloats = (name, names) => rosType('liftlab_msgs/' + name, rosNames(names).map(n => ['float32', n]));
// N: the telemetry's names { fc, pi }; cams: [{ name, pics, pngs }]
async function flMcap(L, meta, P, N, cams, words, slice) {
  const M = mcapWriter(), began = BigInt(Math.round(meta.began || 0)) * 1000000n, ns = t => began + BigInt(Math.round(t * 1e9)), tracks = [];
  const stamp = t => { const x = ns(t); return [Number(x / 1000000000n), Number(x % 1000000000n)]; };
  // A topic: when its messages came, and each one's fields (null: nothing new). Those that came out of order are put in order.
  const track = (topic, type, t, say) => {
    if (!t.length) return; const at = t.map((_, i) => i); if (t.some((x, i) => i && x < t[i - 1])) at.sort((a, b) => t[a] - t[b] || a - b);
    tracks.push({ t: at.map(i => t[i]), say: k => say(at[k], at[k - 1], at[k + 1]), k: 0, on: M.topic(topic, type) });
  };
  const runtime = (topic, name, T, names, outs, sNames) => {
    const S = FL_T.S + FL_T.SN, groups = [['sensors', 'Sensors', sNames, () => FL_T.S, () => FL_T.SN], [outs, outs === 'set' ? 'Set' : 'Outputs', names.outs, () => S, f => f[FL_T.NOUT] | 0], ['show', name + 'Show', names.shows, f => S + (f[FL_T.NOUT] | 0), f => f[FL_T.NSHOW] | 0]].filter(g => g[2].length);
    track(topic, rosType('liftlab_msgs/' + name, [['string', 'state'], ...['step', 'program', 'loop_us', 'knobs_heard'].map(n => ['float32', n]), ...groups.map(([key, type, list]) => [flFloats(type, list), key])]), T.t, i => {
      const f = T.v[i]; return [flFlags(f[FL_T.FLAGS]), f[FL_T.STEP], f[FL_T.PROG], f[FL_T.LOOP], f[FL_T.SEQ], ...groups.map(([, , , from, n]) => f.subarray(from(f), from(f) + n(f)))];
    });
  };
  runtime('/flight_controller', 'FlightController', L.fc, N.fc, 'outputs', FL_S); runtime('/pi_program', 'PiProgram', L.pi, N.pi, 'set', []);
  {   // (each change of a knob, with the values just before it, and the last: a plot then steps, it doesn't slope)
    const V = L.knobs.v, same = (a, b) => a && b && a.length === b.length && a.every((x, k) => x === b[k]);
    track('/knobs', flFloats('Knobs', flNames(P && P.knobs.map(k => k.name), Math.max(0, ...new Set(V.map(r => r.length))), 'knob')), L.knobs.t, (i, before, after) => same(V[before], V[i]) && same(V[i], V[after]) ? null : V[i]);
  }
  track('/flow_camera', flFloats('FlowCamera', FL_FLOW), L.flow.t, i => L.flow.v[i]); track('/rangefinder', flFloats('Rangefinder', ['range_m', 'took_s']), L.range.t, i => L.range.v[i]);
  const power = L.power.v.map(flPower), packs = [...new Map(power.flat().map(p => [p.ch, p.name]))].sort((a, b) => a[0] - b[0]), pack = flFloats('Pack', ['volts', 'amps', 'mah']);
  if (packs.length) track('/power', rosType('liftlab_msgs/Power', rosNames(packs.map(p => p[1])).map(n => [pack, n])), L.power.t, i => packs.map(([ch]) => { const p = power[i].find(x => x.ch === ch); return p ? [p.volts, p.amps, p.mah] : []; }));
  track('/messages', FL_LINE, words.map(w => w[0]), i => [stamp(words[i][0]), 20, words[i][1], words[i][2], '', '', 0]);
  for (const { name, pics, pngs } of cams) {
    const t = pics.map(p => p.t); track('/' + name, FL_PICTURE, t, i => [[stamp(t[i]), name], 'png', pngs[i]]);
    track(`/${name}_exposure`, flFloats('Exposure', ['camera_frame', 'exposure_ms', 'gain', 'brightened']), t, i => [pics[i].frame, pics[i].exposure, pics[i].gain, pics[i].level]);
  }
  M.about('flight', { design: (meta.design && meta.design.name) || '', began: meta.began ? new Date(meta.began).toISOString() : '', seconds: +L.seconds.toFixed(3) });
  for (let n = 0; ; n++) {   // (all topics together, by time)
    let T = null; for (const x of tracks) if (x.k < x.t.length && (!T || x.t[x.k] < T.t[T.k])) T = x;
    if (!T) break; const values = T.say(T.k); if (values) M.message(T.on, ns(T.t[T.k]), values); T.k++; if (!(n & 31)) await slice();
  }
  return mcapJoin(await M.end(slice));
}
const FL_README = `A flight log from LiftLab (${(typeof LL_DEFAULTS !== 'undefined' ? LL_DEFAULTS : require('./defaults-data.js')).site.url}): what the drone's Raspberry Pi heard and sent while it flew.
LiftLab opens this zip again (Flight, Flight log, Open a log) and plays it in the simulator.

Times are in seconds from the log's start, as the Pi heard each thing.

flight-controller.csv  the ESP32: its state, its sensors as they reach its program (the IMU chip's own axes), each output as
                       sent (an ESC's pulse in microseconds, a brushed motor's duty 0 to 1), and what its program shows
pi-program.csv         the Pi's program: the knobs it sets, and what it shows
knobs.csv              every knob of the program, as it went to the ESP32 (a row when one changed)
flow-camera.csv        the downward camera's optical flow, each reading
rangefinder.csv        the Pi's rangefinder, each reading (-1: nothing in reach)
power.csv              the power monitor, for each pack
messages.txt           what the programs and the flight controller said, and the commands they got
flight.mcap            all of the above and the pictures in one file, for robot tools: Foxglove, Lichtblick, PlotJuggler
camera/                the downward camera's view, shrunk and grey; camera.csv has each picture's time and exposure
camera-1/ ...          the same of the drone's other cameras, each by its number on the Pi
program.json           the program that flew (the FC lab opens it)
log.json               about this log
flight.liftlog         the log as the Pi wrote it (what LiftLab reads back)
`;
// The zip's files. meta: { began (ms), id, first, design, program } (log.json); C: the program compiled, or null.
async function flFiles(L, meta, C, said = () => {}) {
  const slice = flSlicer(), P = C && C.panel, D = meta.design || {}, files = [], cams = [], add = (name, data, store) => files.push({ name, data: typeof data === 'string' ? new TextEncoder().encode(data) : data, store });
  add('README.txt', FL_README);
  const { program, ...about } = meta;
  add('log.json', JSON.stringify({ format: 'liftlab-flight-log', v: 1, ...about, began: meta.began ? new Date(meta.began).toISOString() : undefined, seconds: +L.seconds.toFixed(3),
    records: { flightController: L.fc.v.length, piProgram: L.pi.v.length, knobs: L.knobs.v.length, flowCamera: L.flow.v.length, rangefinder: L.range.v.length, power: L.power.v.length, pictures: L.pics.length, messages: L.words.length } }, null, 1) + '\n');
  if (program) add('program.json', JSON.stringify(program, null, 1) + '\n');
  said('the tables');
  const N = { fc: flTelNames(L.fc, P && P.show, 'output', (D.channels || []).map(c => c.name)), pi: flTelNames(L.pi, P && P.pi && P.pi.show, 'set', P ? P.knobs.filter(k => k.kind === 'pi').map(k => k.name) : null) };
  if (L.fc.v.length) add('flight-controller.csv', await flTelTable(L.fc, N.fc, FL_S, slice));
  if (L.pi.v.length) add('pi-program.csv', await flTelTable(L.pi, { ...N.pi, outs: N.pi.outs.map((n, i) => n === 'set' + (i + 1) ? n : 'set ' + n) }, [], slice));
  if (L.knobs.v.length) {
    const n = Math.max(...new Set(L.knobs.v.map(r => r.length))); let was = null;
    add('knobs.csv', await flCsv(['time_s', ...flNames(P && P.knobs.map(k => k.name), n, 'knob')], L.knobs.v.length, i => {
      const r = L.knobs.v[i]; if (was && was.length === r.length && was.every((x, k) => x === r[k])) return null; was = r; return [L.knobs.t[i].toFixed(4), ...Array.from(r, flNum)];
    }, slice));
  }
  const rows = (name, T, head) => T.v.length ? flCsv(['time_s', ...head], T.v.length, i => [T.t[i].toFixed(4), ...Array.from(T.v[i], flNum)], slice).then(d => add(name, d)) : 0;
  await rows('flow-camera.csv', L.flow, FL_FLOW); await rows('rangefinder.csv', L.range, ['range_m', 'took_s']);
  if (L.power.v.length) {
    const all = L.power.v.map(flPower), packs = [...new Map(all.flat().map(p => [p.ch, p.name]))].sort((a, b) => a[0] - b[0]);
    if (packs.length) add('power.csv', await flCsv(['time_s', ...packs.flatMap(([, n]) => [`${n} V`, `${n} A`, `${n} mAh`])], all.length, i => all[i].length ? [L.power.t[i].toFixed(4), ...packs.flatMap(([ch]) => { const p = all[i].find(x => x.ch === ch); return p ? [p.volts, p.amps, p.mah] : ['', '', '']; })] : null, slice));
  }
  const words = flWords(L, C); if (words.length) add('messages.txt', words.map(([t, who, s]) => `${t.toFixed(3).padStart(9)}  ${who.padEnd(10)}  ${s}`).join('\n') + '\n');
  for (const [folder, pics] of [['camera', L.pics], ...[...new Set(L.more.map(p => p.cam))].sort((a, b) => a - b).map(n => ['camera-' + n, L.more.filter(p => p.cam === n)])]) {
    if (!pics.length) continue; const names = pics.map((p, i) => `${folder}/${String(i + 1).padStart(5, '0')}_${p.t.toFixed(2)}s.png`), pngs = []; cams.push({ name: folder.replace('-', '_'), pics, pngs });
    for (let i = 0; i < names.length; i++) { add(names[i], pngs[i] = await flPng(flPic(L, pics[i]), pics[i].w, pics[i].h), true); if (!(i & 15)) { said(`picture ${i + 1} of ${names.length}`); await slice(); } }
    add(folder + '.csv', await flCsv(['time_s', 'file', 'camera_frame', 'exposure_ms', 'gain', 'brightened'], names.length, i => { const p = pics[i]; return [p.t.toFixed(4), names[i], p.frame, flNum(p.exposure), flNum(p.gain), flNum(p.level)]; }, slice));
  }
  said('the MCAP'); add('flight.mcap', await flMcap(L, meta, P, N, cams, words, slice));
  add('flight.liftlog', L.bytes);
  return files;
}

/* ── zip, PNG: the browser's own deflate ── */
const flCrc = (b, slice) => mcCrc([b], slice);
async function flStream(b, S) { return new Uint8Array(await new Response(new Blob([b]).stream().pipeThrough(S)).arrayBuffer()); }
const flDeflate = (b, how = 'deflate-raw') => flStream(b, new CompressionStream(how));
const flInflate = b => flStream(b, new DecompressionStream('deflate-raw'));
async function flPng(grey, w, h) {
  const raw = new Uint8Array((w + 1) * h); for (let y = 0; y < h; y++) raw.set(grey.subarray(y * w, y * w + w), y * (w + 1) + 1);
  const chunk = async (type, d) => { const b = new Uint8Array(12 + d.length), dv = new DataView(b.buffer); dv.setUint32(0, d.length); for (let i = 0; i < 4; i++) b[4 + i] = type.charCodeAt(i); b.set(d, 8); dv.setUint32(8 + d.length, await flCrc(b.subarray(4, 8 + d.length))); return b; };
  const head = new Uint8Array(13), dv = new DataView(head.buffer); dv.setUint32(0, w); dv.setUint32(4, h); head[8] = 8;   // (8 bits, grey)
  return mcapJoin([Uint8Array.of(137, 80, 78, 71, 13, 10, 26, 10), await chunk('IHDR', head), await chunk('IDAT', await flDeflate(raw, 'deflate')), await chunk('IEND', new Uint8Array(0))]);
}
// files: [{ name, data, store }] → the zip's parts (for a Blob)
async function flZip(files, when = new Date()) {
  const slice = flSlicer(), enc = new TextEncoder(), parts = [], dir = []; let at = 0;
  const date = (when.getFullYear() - 1980 << 9 | when.getMonth() + 1 << 5 | when.getDate()) & 0xFFFF, time = when.getHours() << 11 | when.getMinutes() << 5 | when.getSeconds() >> 1;
  for (const f of files) {
    const name = enc.encode(f.name), crc = await flCrc(f.data, slice), z = f.store ? null : await flDeflate(f.data), data = z && z.length < f.data.length ? z : f.data;
    const head = (central) => {
      const b = new Uint8Array((central ? 46 : 30) + name.length), dv = new DataView(b.buffer); let k = 0; const u16 = v => { dv.setUint16(k, v, true); k += 2; }, u32 = v => { dv.setUint32(k, v, true); k += 4; };
      u32(central ? 0x02014B50 : 0x04034B50); if (central) u16(20); u16(20); u16(0x800); u16(data === f.data ? 0 : 8); u16(time); u16(date); u32(crc); u32(data.length); u32(f.data.length); u16(name.length); u16(0);
      if (central) { u16(0); u16(0); u16(0); u32(0); u32(at); } b.set(name, k); return b;
    };
    dir.push(head(true)); const h = head(false); parts.push(h, data); at += h.length + data.length; await slice();
  }
  const d = mcapJoin(dir), e = new Uint8Array(22), dv = new DataView(e.buffer);
  dv.setUint32(0, 0x06054B50, true); dv.setUint16(8, files.length, true); dv.setUint16(10, files.length, true); dv.setUint32(12, d.length, true); dv.setUint32(16, at, true);
  parts.push(d, e); return parts;
}
// The files named, from a zip: { name: bytes }. (What a zip says of its sizes isn't trusted: each part must lie in it.)
async function flUnzip(b, want) {
  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength), bad = () => { throw new Error('not a zip this page can read'); };
  let e = b.length - 22; while (e >= 0 && e > b.length - 65558 && dv.getUint32(e, true) !== 0x06054B50) e--;
  if (e < 0 || dv.getUint32(e, true) !== 0x06054B50) bad();
  const out = {}; let at = dv.getUint32(e + 16, true);
  for (let i = 0, n = dv.getUint16(e + 10, true); i < n; i++) {
    if (at + 46 > b.length || dv.getUint32(at, true) !== 0x02014B50) bad();
    const how = dv.getUint16(at + 10, true), size = dv.getUint32(at + 20, true), nl = dv.getUint16(at + 28, true), name = flText(b, at + 46, nl).split('/').pop(), off = dv.getUint32(at + 42, true);
    if (want.includes(name) && !out[name]) {
      if (off + 30 > b.length) bad(); const from = off + 30 + dv.getUint16(off + 26, true) + dv.getUint16(off + 28, true); if (from + size > b.length || (how && how !== 8)) bad();
      const d = b.subarray(from, from + size); out[name] = how ? await flInflate(d) : d.slice();
    }
    at += 46 + nl + dv.getUint16(at + 30, true) + dv.getUint16(at + 32, true);
  }
  return out;
}
// A zip made by flFiles, or a bare flight.liftlog → { bytes, meta }
async function flOpenFile(b) {
  const zip = b[0] === 0x50 && b[1] === 0x4B, f = zip ? await flUnzip(b, ['flight.liftlog', 'log.json', 'program.json']) : { 'flight.liftlog': b };
  if (!f['flight.liftlog']) throw new Error('no flight.liftlog in it: not a flight log');
  const json = n => { try { return f[n] ? JSON.parse(new TextDecoder().decode(f[n])) : null; } catch (e) { return null; } };
  const meta = json('log.json') || {}, program = json('program.json');
  return { bytes: f['flight.liftlog'], meta: { ...meta, began: meta.began ? Date.parse(meta.began) || 0 : 0, program: program && program.files ? program : null } };
}

if (typeof module !== 'undefined') module.exports = { flParse, flPower, flWords, flRuns, flAt, flPic, flCamera, flFiles, flZip, flUnzip, flOpenFile, flPng, flCrc, flDeflate, flInflate, FLR, FL_T };
