'use strict';
// The flight log's card (Flight tab; docs/flight-log.md). The drone's Pi keeps the logs in its memory (runner/pi/
// flight_log.h): this says how it is, starts and stops one, sets how much it keeps, the camera, and takes logs down over
// the drone link into a zip (flight-log.js) and into this page, where log-replay.js plays them. Zips open here again.

const FLOG_CAP = 32, FLOG_PIECE = 1280, FLOG_BLOCK = 16, FLOG_BLOCKS = 4;   // (lab_tap.h 'i' flag; flight_log.h; pieces in a request, requests on their way)
const FLOG = { st: null, at: -9, cmd: null, get: null, set: false, note: null, pages: [], n: 0, say: '', bad: false };
const flogPrefs = () => ({ auto: true, mb: 10, w: 0, hz: 5, ...fvStore.get('log', {}) });
const flogCan = () => droneOn() && !!DL.info && !!(DL.info.flags & FLOG_CAP);
function flogSend(cmd, b2 = 0, b3 = 0, ...u32) { const b = new Uint8Array(4 + 4 * u32.length), dv = new DataView(b.buffer); b[0] = 0x6C; b[1] = cmd; b[2] = b2; b[3] = b3; u32.forEach((v, i) => dv.setUint32(4 + 4 * i, v >>> 0, true)); return dlRaw(b); }
// Something asked of the Pi, again until its status says so (Wi-Fi loses a datagram now and then)
function flogAsk(send, done) { FLOG.cmd = { send, done, n: 0, t: 0 }; flogTick(); }
const flogSettings = p => flogSend(1, p.auto ? 1 : 0, 0, p.mb * 1048576, p.w | p.hz << 16);
const flogSame = (st, p) => st.auto === p.auto && st.max === p.mb * 1048576 && st.w === p.w && st.hz === p.hz;
function flogSetPrefs(change) { const p = { ...flogPrefs(), ...change }; fvStore.set('log', p); if (flogCan()) flogAsk(() => flogSettings(p), st => flogSame(st, p)); flogRender(); }

/* ── from the Pi (drone-link.js dlFrom) ── */
function flogFrom(b, buf) {
  const dv = new DataView(buf);
  if (b[0] === 0x4C) { if (b.length >= 12) flogPiece(b, dv); return; }
  if (b.length < 48) return;
  const f = dv.getUint32(4, true), pic = dv.getUint32(16, true), now = Date.now();
  const st = FLOG.st = { on: !!(f & 1), auto: !!(f & 2), byHand: !!(f & 4), locked: !!(f & 8), scarce: !!(f & 16), camera: !!(f & 32), max: dv.getUint32(8, true), used: dv.getUint32(12, true), w: pic & 0xFFFF, hz: pic >>> 16,
    rate: dv.getFloat32(20, true), note: dv.getUint32(28, true), coming: dv.getUint32(32, true), got: [dv.getUint32(36, true), dv.getUint32(40, true)], logs: [] };
  for (let i = 0, at = 48; i < b[3] && at + 28 <= b.length; i++, at += 28) {
    const x = dv.getUint32(at + 20, true);
    st.logs.push({ id: dv.getUint32(at, true), first: dv.getUint32(at + 4, true), end: dv.getUint32(at + 8, true), began: now - 1000 * dv.getFloat32(at + 12, true), seconds: dv.getFloat32(at + 16, true), auto: !!(x & 1), live: !!(x & 2), note: dv.getUint32(at + 24, true) });
  }
  FLOG.at = dlNow();
  if (FLOG.cmd && FLOG.cmd.done(st)) FLOG.cmd = null;
  if (!FLOG.set) { FLOG.set = true; const p = flogPrefs(); if (!flogSame(st, p)) flogAsk(() => flogSettings(p), s => flogSame(s, p)); }   // (the Pi starts with its own each time)
  flogNoteGo(st); flogRender();
}
// Twice a second: its status, what was asked and not yet done
function flogTick() {
  if (!flogCan()) { if (!droneOn()) { FLOG.st = null; FLOG.set = false; FLOG.cmd = null; } return; }
  const c = FLOG.cmd, now = dlNow();
  if (c && now - c.t > 0.25 + dlTakes(400)) { if (c.n++ >= 12) { FLOG.cmd = null; flogSay('The Pi didn\'t answer: try again.', true); } else { c.t = now; c.send(); return; } }
  if (!FLOG.get && now - (FLOG.asked || 0) > Math.min(5, 0.4 + 10 * dlTakes(400))) { FLOG.asked = now; flogSend(0); }
}
// The note each log carries: the program that runs, and what the design says of its motors and its IMU (docs/flight-log.md)
async function flogNote() {
  const P = DL.prog, key = P.id + P.key.length; if (FLOG.note && FLOG.note.key === key) return FLOG.note;
  const coreB = computers().boards.find(b => b.tasks.includes('core')), imu = fvImu();
  const note = { v: 1, id: P.id, program: P.snap, design: { name: typeof designs !== 'undefined' ? designs.name || '' : '', imuMount: imu ? Array.from(knownMount(imu)) : null,
    channels: coreB ? runtimeChannels(coreB).map(ch => { const p = ch.c || ch.j; return { kind: ch.kind, min: ch.min, max: ch.max, ...(ch.face ? { zero: ch.face.zero } : {}), name: p.name || 'M' + p.id, id: p.id }; }) : [] } };
  const data = await flDeflate(new TextEncoder().encode(JSON.stringify(note)));
  return FLOG.note = { key, data, id: await flCrc(data) || 1 };
}
async function flogNoteGo(st) {
  if (dlFilesWhy() || !DL.prog || !DL.rt || DL.prog.id !== DL.rt.progId || !DL.prog.id || fvArmed() || FLOG.get || FLOG.noting) return;
  FLOG.noting = true;
  try {
    const N = await flogNote(); if (N.data.length > 65536 || st.note === N.id) return;
    const got = st.coming === N.id ? st.got : [0, 0];
    for (let k = 0; k * 1024 < N.data.length; k++) {
      if (got[k >> 5] >>> (k & 31) & 1) continue;
      const d = N.data.subarray(k * 1024, (k + 1) * 1024), b = new Uint8Array(16 + d.length), dv = new DataView(b.buffer);
      b[0] = 0x6C; b[1] = 6; dv.setUint32(4, N.id, true); dv.setUint32(8, N.data.length, true); dv.setUint32(12, k * 1024, true); b.set(d, 16); dlRaw(b);
    }
  } catch (e) { console.error(e); } finally { FLOG.noting = false; }
}

/* ── taking one down ── */
// Bytes a to end of log id (kind 0), or the whole of note id (kind 1: end null, a short piece ends it). Requests of
// FLOG_BLOCK pieces, a few on their way; a piece that doesn't come is asked for again.
function flogFetch(kind, id, a, end, said = () => {}) {
  return new Promise((ok, no) => {
    const G = { kind, id, a, end, buf: new Uint8Array(end == null ? 65536 + FLOG_PIECE : end - a), blocks: new Map(), next: a, got: 0, heard: dlNow() };
    const stop = (f, v) => { if (FLOG.get !== G) return; clearInterval(G.timer); FLOG.get = null; f(v); };
    const request = () => {
      if (!droneOn()) return stop(no, new Error(robotSays('the link to the drone went')));
      if (G.off) return stop(no, new Error('cancelled'));
      const now = dlNow(); if (now - G.heard > 6 + dlTakes(FLOG_PIECE * FLOG_BLOCK)) return stop(no, new Error('the Pi stopped answering'));
      const limit = G.end == null ? G.a + 65536 + 1 : G.end;
      while (G.blocks.size < FLOG_BLOCKS && G.next < limit && !(G.end == null && G.blocks.size)) { G.blocks.set(G.next, { need: new Set(Array.from({ length: Math.min(FLOG_BLOCK * (G.end == null ? 4 : 1), Math.ceil((limit - G.next) / FLOG_PIECE)) }, (_, k) => G.next + k * FLOG_PIECE)), t: -9 }); G.next += FLOG_BLOCK * (G.end == null ? 4 : 1) * FLOG_PIECE; }
      for (const B of G.blocks.values()) if (now - B.t > 0.4 + dlTakes(FLOG_PIECE * FLOG_BLOCK)) { const from = Math.min(...B.need), to = Math.max(...B.need); B.t = now; flogSend(5, (to - from) / FLOG_PIECE + 1, kind, id, from); }
    };
    G.piece = (why, off, d) => {
      G.heard = dlNow();
      if (why === 2) {   // (it rolled off meanwhile: from where it begins now)
        if (kind || off === 0xFFFFFFFF || off >= G.end) return stop(no, new Error('it is no longer in the Pi\'s memory'));
        if (off > G.a) { G.buf = G.buf.slice(off - G.a); G.a = G.next = off; G.blocks.clear(); G.got = 0; request(); }
        return;
      }
      for (const [k, B] of G.blocks) {
        if (!B.need.has(off) || off - G.a + d.length > G.buf.length) continue;
        B.need.delete(off); B.t = G.heard; G.buf.set(d, off - G.a); G.got += d.length;
        if (G.end == null && d.length < FLOG_PIECE) { G.end = off + d.length; for (const x of B.need) if (x > off) B.need.delete(x); }
        if (!B.need.size) G.blocks.delete(k);
      }
      if (G.end != null && G.got >= G.end - G.a) return stop(ok, G.buf.subarray(0, G.end - G.a));
      said(G.got, (G.end ?? 0) - G.a); request();
    };
    FLOG.get = G; G.timer = setInterval(request, 100); request();
  });
}
function flogPiece(b, dv) { const G = FLOG.get; if (G && dv.getUint32(4, true) === G.id && (b[1] === 2 || b[1] === G.kind)) G.piece(b[1], dv.getUint32(8, true), b.subarray(12)); }
// Why a log can't come down now, or ''. (The link carries the knobs: nothing else is asked of it in flight)
function flogWait() {
  if (!flogCan()) return robotSays('Connect to the drone first.');
  if (FLOG.get || FLOG.busy) return 'One is on its way.';
  { const why = dlFilesWhy(); if (why) return why; }
  if (fvArmed()) return robotFlies() ? 'Turn Arm off first: the link is the drone\'s in flight.' : 'Turn Arm off first: the link is the robot\'s while it is armed.';
  return DL.rt && !DL.rt.C.panel.knobs.some(k => k.kind === 'switch' && /arm/i.test(k.name)) && runtimeState()?.[0] === 'Running' ? robotFlies() ? 'Stop the program first: the link is the drone\'s in flight.' : 'Stop the program first: the link is the robot\'s while it runs.' : '';
}
async function flogDownload(l) {
  const why = flogWait(); if (why) { flogSay(why, true); return null; }
  FLOG.busy = { id: l.id, text: 'starting' }; FLOG.say = ''; const step = t => { FLOG.busy.text = t; flogRender(); };
  try {
    const t0 = dlNow(), bytes = await flogFetch(0, l.id, l.first, l.end, (n, of) => step(`${Math.floor(100 * n / of)}% · ${(n / 1048576 / Math.max(0.2, dlNow() - t0)).toFixed(1)} MB/s`));
    let note = null; if (l.note) try { note = JSON.parse(new TextDecoder().decode(await flInflate(await flogFetch(1, l.note, 0, null)))); } catch (e) { flogSay(`The program that flew didn't come with it (${e.message}): its values have numbers for names.`, true); }
    step('reading it');
    const E = await flogAdd(bytes, { id: l.id, began: Math.round(l.began), rolled: l.first > 0, by: l.auto ? 'run' : 'hand', program: note && note.program, programId: note && note.id, design: note && note.design }, true);
    flogSay('It is in this page: Replay it, or Save it to your disk.'); return E;
  } catch (e) { flogSay(`The log didn't come down: ${e.message}.`, true); return null; }
  finally { FLOG.busy = null; flogRender(); }
}

/* ── the logs in this page ── */
async function flogAdd(bytes, meta, down) {
  const L = await flParse(bytes);
  if (!L.fc.v.length) throw new Error(L.words.length || L.pi.v.length ? 'the flight controller\'s telemetry isn\'t in it' : 'nothing in it reads as a flight log');
  let C = null; if (meta.program) try { const c = rtCompile(meta.program); if (!c.errors.length) C = c; } catch (e) {}
  const E = { n: ++FLOG.n, L, meta, C, name: flogName(meta, L), down };
  FLOG.pages.unshift(E); FLOG.pages.length = Math.min(FLOG.pages.length, 8); flogRender(); return E;
}
const flogWhen = ms => { const d = new Date(ms), today = d.toDateString() === new Date().toDateString(), t = d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }); return today ? t : d.toLocaleDateString([], { day: 'numeric', month: 'short' }) + ' ' + t; };
const flogLen = s => s < 60 ? `${s.toFixed(0)} s` : `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')} min`;
const flogSize = n => n < 1048576 ? `${Math.max(1, Math.round(n / 1024))} KB` : `${(n / 1048576).toFixed(1)} MB`;
const flogName = (meta, L) => `${meta.began ? flogWhen(meta.began) : 'A log'} · ${flogLen(L.seconds)}`;
// Its zip's name: flight-2026-12-12-015900.zip
const flogFile = E => { const w = new Date(E.meta.began || Date.now()), p2 = x => String(x).padStart(2, '0'); return `flight-${w.getFullYear()}-${p2(w.getMonth() + 1)}-${p2(w.getDate())}-${p2(w.getHours())}${p2(w.getMinutes())}${p2(w.getSeconds())}.zip`; };
async function flogZip(E, step = () => {}) {
  step('making the zip');
  const files = await flFiles(E.L, E.meta, E.C, t => step('zip: ' + t)), parts = await flZip(files, new Date(E.meta.began || Date.now()));
  return new Blob(parts, { type: 'application/zip' });
}
// Save: a log in this page to the disk, as a zip. Where the browser can (showSaveFilePicker), its own Save dialog,
// asked at once (the click is what lets it ask), and the zip written to the file chosen; elsewhere the browser's download.
async function flogSave(E) {
  if (E.saving) return;
  let file = null;
  if (typeof showSaveFilePicker === 'function') {
    try { file = await showSaveFilePicker({ suggestedName: flogFile(E), types: [{ description: 'Flight log (zip)', accept: { 'application/zip': ['.zip'] } }] }); }
    catch (e) { if (e.name === 'AbortError') return; file = null; }   // (cancelled: nothing; refused: the download instead)
  }
  E.saving = 'making the zip'; flogRender();
  try {
    const blob = await flogZip(E, t => { E.saving = t; flogRender(); });
    if (file) { const w = await file.createWritable(); await w.write(blob); await w.close(); E.saved = file.name; flogSay(`Saved: ${file.name}.`); }
    else {
      const a = el('a', { href: URL.createObjectURL(blob), download: flogFile(E) });
      document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 10000);
      E.saved = flogFile(E); flogSay(`Saved: ${E.saved}, in your downloads.`);
    }
  } catch (e) { flogSay(`Couldn't save it: ${e.message}.`, true); }
  finally { E.saving = null; flogRender(); }
}
async function flogOpen(file) {
  flogSay('');
  try { const f = await flOpenFile(new Uint8Array(await file.arrayBuffer())), E = await flogAdd(f.bytes, f.meta); flogPlay(E); }
  catch (e) { flogSay(`Couldn't open ${file.name}: ${e.message}.`, true); }
}
// In the simulator: the drone's link closes first (its knobs and the replay's would be one panel)
async function flogPlay(E) {
  if (DL.ws) { if (droneOn() && (fvArmed() || (DL.rt?.tel && !((DL.rt.tel[DL_T.FLAGS] | 0) & 1)))) { flogSay(robotSays('Stop the drone\'s program first: the replay disconnects from the drone.'), true); return; } DL.ws.close(); }
  for (let k = 0; droneOn() && k < 40; k++) await new Promise(r => setTimeout(r, 50));   // (closing)
  const why = await logReplayOpen(E); flogSay(why || '', !!why);
}
function flogSay(text, bad = false) { FLOG.say = text; FLOG.bad = bad; flogRender(); }

/* ── the card ── */
const FLOG_MB = [5, 10, 20, 50, 100, 200], FLOG_W = [[0, 'Off'], [80, '80 × 60'], [160, '160 × 120']], FLOG_HZ = [1, 2, 5, 10];
function flogCard() {
  const sec = document.getElementById('flogSec'); if (!sec || sec.dataset.built) return sec; sec.dataset.built = '1';
  const opts = (id, label, list, on) => { const s = el('select', { id, 'aria-label': label }, ...list.map(([v, t]) => el('option', { value: v, text: t }))); s.addEventListener('change', () => on(+s.value)); return s; };
  const row = (label, ...c) => el('div', { class: 'flog-row' }, el('span', { class: 'flog-l', text: label }), ...c);
  const auto = UI.button({ class: 'rt-switch', type: 'button', id: 'flogAuto', 'aria-label': 'Log every run by itself' }, el('span', { class: 'rt-switch-track ui-switch', 'aria-hidden': 'true' }, el('i')), el('span', { class: 'rt-switch-lbl' }));
  auto.addEventListener('click', () => flogSetPrefs({ auto: !flogPrefs().auto }));
  const rec = UI.button({ class: 'btn rec-btn', type: 'button', id: 'flogRec' }, el('span', { class: 'rec-dot', 'aria-hidden': 'true' }), el('span', { id: 'flogRecLbl', text: 'Record now' }));
  rec.addEventListener('click', () => { const on = !!FLOG.st?.on; flogAsk(() => flogSend(on ? 3 : 2), st => st.on !== on); });
  const file = el('input', { type: 'file', id: 'flogFile', accept: '.zip,.liftlog,application/zip', hidden: '' }); file.addEventListener('change', () => { const f = file.files[0]; file.value = ''; if (f) flogOpen(f); });
  const open = UI.button({ class: 'btn', type: 'button', id: 'flogOpen', text: 'Open a log…', title: 'A zip this card made: plays it in the simulator' }); open.addEventListener('click', () => file.click());
  const clear = UI.button({ class: 'btn sm', type: 'button', id: 'flogClear', text: 'Clear', title: 'Empty the drone\'s memory of logs' }); clear.addEventListener('click', () => { if (confirm(robotSays('Delete every flight log in the drone\'s memory?'))) flogAsk(() => flogSend(4, 0, 0, 0), st => !st.logs.some(l => !l.live)); });
  sec.append(el('h2', {}, 'Flight log ', el('small', { id: 'flogState' })),
    el('p', { class: 'tune-note', id: 'flogNote', role: 'status' }),
    el('div', { id: 'flogDrone' }, el('div', { class: 'design-actions' }, rec),
      row('Log every run', auto),
      row('Max size', el('span', { class: 'flog-v', id: 'flogFits' }), opts('flogMb', 'How much the drone keeps', FLOG_MB.map(v => [v, v + ' MB']), v => flogSetPrefs({ mb: v }))),
      row('Camera', opts('flogW', 'The camera\'s pictures', FLOG_W, v => flogSetPrefs({ w: v })), opts('flogHz', 'Pictures a second', FLOG_HZ.map(v => [v, v + '/s']), v => flogSetPrefs({ hz: v }))),
      el('p', { class: 'tune-note', id: 'flogCam' }),
      el('div', { class: 'flog-head' }, el('h3', { text: 'On the drone' }), clear), el('ul', { class: 'flog-list', id: 'flogDroneList' })),
    el('div', { class: 'flog-head' }, el('h3', { text: 'On this page' }), open, file), el('ul', { class: 'flog-list', id: 'flogPageList' }),
    el('p', { class: 'tune-note', id: 'flogSay', role: 'status' }), el('div', { id: 'flogView', hidden: '' }));
  robotWords(sec); return sec;
}
// A list kept in place by key, so a button can be clicked while the numbers tick. rows: [{ key, title, sub, acts: [[label, title, fn, why not]] }]
function flogList(ul, rows, empty) {
  const have = new Map([...ul.children].map(n => [n.dataset.key, n])); for (const [k, n] of have) if (!rows.some(r => r.key === k)) n.remove();
  if (!rows.length) { if (!have.has('none')) ul.append(el('li', { class: 'flog-none', 'data-key': 'none', text: empty })); else ul.append(have.get('none')); return; }
  rows.forEach((r, i) => {
    let n = have.get(r.key);
    if (!n) { n = el('li', { class: 'flog-log', 'data-key': r.key }, el('span', { class: 'flog-what' }, el('b'), el('small')), ...r.acts.map(([label], k) => { const b = UI.button({ class: 'btn sm' + (label === '×' ? ' icon' : ''), type: 'button', text: label }); b.addEventListener('click', () => n._acts[k][2]()); return b; })); }
    n._acts = r.acts; setText(n.querySelector('b'), r.title); setText(n.querySelector('small'), r.sub);
    n.querySelectorAll('button').forEach((b, k) => { const [label, title, , why] = r.acts[k]; setText(b, label); b.disabled = !!why; b.title = why || title; if (label === '×') b.setAttribute('aria-label', title); });
    if (ul.children[i] !== n) ul.insertBefore(n, ul.children[i] || null);
  });
}
function flogRender() {
  const sec = flogCard(); if (!sec || paneAsleep('rpane-flight')) return;
  const $i = id => document.getElementById(id), st = flogCan() && FLOG.st && dlNow() - FLOG.at < 4 || (FLOG.get && FLOG.st) ? FLOG.st : null, p = flogPrefs(), live = st && st.logs.find(l => l.live), on = droneOn();
  setText($i('flogState'), live ? `writing · ${flogLen(live.seconds)}` : st ? robotSays('on the drone') : '');
  $i('flogState').classList.toggle('flog-live', !!live);
  setText($i('flogNote'), !on ? robotFlies() ? 'Connect to the drone to log flights.' : 'Connect to the robot to log what it does.'
    : DL.info && !(DL.info.flags & FLOG_CAP) ? 'Update the Pi to log: sh tools/deploy_pi.sh pi@' + dlHost() : !st ? 'Waiting for the Pi…'
    : st.scarce ? 'The Pi is short of memory: it keeps less than you set.' : st.logs.length ? robotSays('Kept in memory: download before switching the drone off.') : '');
  $i('flogDrone').hidden = !st;
  if (st) {
    const rec = $i('flogRec'); rec.classList.toggle('on', st.on); rec.setAttribute('aria-pressed', String(st.on)); setText($i('flogRecLbl'), st.on ? 'Stop recording' : 'Record now');
    rec.title = st.on ? 'End this log' : 'Start a log now, whether or not the program runs';
    swSwitchShow($i('flogAuto'), p.auto);
    for (const [id, v] of [['flogMb', p.mb], ['flogW', p.w], ['flogHz', p.hz]]) { const s = $i(id); if (document.activeElement !== s) s.value = String(v); }
    $i('flogHz').hidden = !p.w;
    const per = st.on && st.rate > 500 ? st.rate : 26000 + (p.w ? p.w * p.w * 0.75 * p.hz : 0); setText($i('flogFits'), `≈ ${flogLen(Math.round(p.mb * 1048576 / per / 10) * 10).replace(/:\d\d min/, ' min')}`);
    setText($i('flogCam'), !p.w ? '' : !st.camera ? 'The camera isn\'t answering.' : '');
    const wait = flogWait(), B = FLOG.busy;
    flogList($i('flogDroneList'), st.logs.slice().reverse().map(l => ({ key: 'l' + l.id, title: `${flogWhen(l.began)} · ${flogLen(l.seconds)}`,
      sub: B && B.id === l.id ? B.text : `${flogSize(l.end - l.first)}${l.live ? ' · writing' : ''}${l.first ? ' · start rolled off' : ''}`,
      acts: [[B && B.id === l.id && FLOG.get ? 'Cancel' : 'Download', 'Into this page, to replay it and save it', () => { if (FLOG.get && B && B.id === l.id) FLOG.get.off = true; else flogDownload(l); },
          B && B.id === l.id && FLOG.get ? '' : wait || (!l.live && FLOG.pages.some(E => E.meta.id === l.id && E.down) ? 'It is in this page already (below)' : '')],
        ['×', robotSays('Delete this log from the drone'), () => { if (confirm(`Delete the log of ${flogWhen(l.began)} from the ${robotWord()}'s memory?`)) flogAsk(() => flogSend(4, 0, 0, l.id), s => !s.logs.some(x => x.id === l.id)); }, l.live ? 'It is being written' : B ? 'One is on its way' : '']] })),
    'None yet');
    $i('flogClear').hidden = !st.logs.some(l => !l.live); $i('flogClear').disabled = !!B;
  }
  flogList($i('flogPageList'), FLOG.pages.map(E => ({ key: 'p' + E.n, title: E.name, sub: E.saving || `${E.meta.design?.name ? E.meta.design.name + ' · ' : ''}${flogSize(E.L.bytes.length)}${E.L.pics.length ? ` · ${E.L.pics.length} pictures` : ''}${E.saved ? ' · saved' : ''}`,
    acts: [['Replay', on ? robotSays('In the simulator: it disconnects from the drone first') : 'In the simulator', () => flogPlay(E), ''], ['Save', E.saved ? `Saved as ${E.saved}: save it again` : 'To your disk, as a zip: an MCAP for Foxglove and PlotJuggler, CSVs, the pictures, the program that flew', () => flogSave(E), E.saving ? 'It is being saved' : ''],
      ['×', 'Take it off this page', () => { if (logReplay.E === E) logReplayClose(); FLOG.pages = FLOG.pages.filter(x => x !== E); flogRender(); }, '']] })), 'None');
  const say = $i('flogSay'); setText(say, FLOG.say); say.classList.toggle('flog-bad', FLOG.bad);
}
setInterval(() => { try { flogTick(); flogRender(); } catch (e) { console.error(e); } }, 500); document.addEventListener('robotkind', flogRender);
