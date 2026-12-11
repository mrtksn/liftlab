'use strict';
// Apps (docs/apps.md): your own code in C or Python, on the boards that run apps.
//
// An app is part of the design (cfg.apps): a header like a program's (its name, when it runs, the topics it reads, the
// topic it writes) and its code. A board says what it runs (its settings: formulas, WebAssembly apps, native apps) and
// which apps are on it (board.apps). Its kind decides where it can go:
//   wasm    C, compiled here into WebAssembly (clang, in the browser) and run by the board's app host: an ESP32 or a Pi
//           that runs WebAssembly apps, and the simulator, the same module;
//   native  C compiled on the Pi itself, so it can use Linux's libraries; the same calls as a WebAssembly app;
//   python  Python on the Pi.
// Native and Python apps aren't simulated (their topics stay empty here).
//
// The code: liftlab.h (made from the header) gives struct inputs (the topics it reads, each by the last part of its
// name, its fields by its layout) and struct output (the fields of the topic it writes). You write
//   void setup(void)                                                  once at the start (optional)
//   int step(const struct inputs *in, struct output *out, float dt)  when it's due; 1 publishes out, 0 doesn't
// printf goes to the board's log; board_time() is the board's clock [s]. The board's app host calls step as
// runner/fc/prog_core.c calls a program: when a topic it reads changes, or every period, once every topic it reads has
// a value. A loop is limited (wasm-meter.js): one that never ends stops the run. A run that traps or runs too long
// publishes nothing and is counted, and the app starts again (setup, its memory fresh).

const APP_MAX = 32, APP_FUEL = 5e6;   // apps in a design; loop turns one step may take
const APP_KINDS = {
  wasm: { label: 'C · WebAssembly', runtime: 'wasm', lang: 'c', note: 'Compiled here; runs on an ESP32 or a Pi that runs WebAssembly apps, and in the simulator.' },
  native: { label: 'C · native (Pi)', runtime: 'native', lang: 'c', note: 'Compiled on the Pi, so it can use Linux\'s libraries. Not simulated.' },
  python: { label: 'Python (Pi)', runtime: 'native', lang: 'python', note: 'Runs on the Pi. Not simulated.' },
};
const apps = () => cfg.apps || (cfg.apps = []);
const appById = id => apps().find(a => a.id === id) || null;
const appBoard = a => a ? computers().boards.find(b => (b.apps || []).includes(a.id)) || null : null;
const appsOn = b => (b && b.apps || []).map(appById).filter(a => a && boardRuns(b).includes(APP_KINDS[a.kind].runtime));

// What's wrong with an app's header, or ''.
function appProblem(a, list = apps()) {
  if (!a || !APP_KINDS[a.kind]) return 'Choose what it\'s written in.';
  if (typeof a.name !== 'string' || !/^[A-Za-z_]\w{0,30}$/.test(a.name)) return 'Its name must be a word of letters, digits and _ (31 at most), starting with a letter.';
  if (list.some(q => q !== a && q.id !== a.id && q.name === a.name) || programs().some(p => p.name === a.name)) return `Another app or program is called “${a.name}”.`;
  if (!a.writes || !/^user\.[A-Za-z0-9_][A-Za-z0-9_.]{0,17}$/.test(a.writes.topic)) return 'It writes a topic under user. (up to 23 characters: letters, digits, _ and .).';
  if (!layoutFields(a.writes.layout)) return 'Its topic\'s fields: names separated by spaces, a count in brackets for a list (range rate ok, or v[3]); 32 numbers at most.';
  if (list.some(q => q !== a && q.id !== a.id && q.writes && q.writes.topic === a.writes.topic) || programs().some(p => p.writes.topic === a.writes.topic)) return `Another app or program writes ${a.writes.topic}.`;
  if (!Array.isArray(a.reads) || a.reads.length > PROG_READS) return 'It reads 8 topics at most.';
  const cat = busCatalog(a);
  for (const r of a.reads) { if (r === a.writes.topic) return 'It can\'t read the topic it writes.'; if (!cat.some(t => t.name === r)) return `Nothing on this drone publishes ${r}.`; }
  if (a.reads.reduce((s, r) => s + cat.find(t => t.name === r).n, 0) > 256) return 'Its inputs are too big (256 numbers at most).';
  if (!(a.every > 0) && !a.reads.includes(a.on)) return 'It runs when a topic it reads changes: choose which, or run it every so often.';
  if (a.every > 0 && !(a.every >= 0.001 && a.every <= 60)) return 'Every 1 ms to 60 s.';
  return '';
}
function fixApps(list) {
  if (!Array.isArray(list)) return [];
  return list.slice(0, APP_MAX).filter(a => a && typeof a === 'object').map((a, i) => ({
    id: typeof a.id === 'string' && a.id ? a.id.slice(0, 16) : 'a' + i, kind: APP_KINDS[a.kind] ? a.kind : 'wasm', name: String(a.name || 'app' + (i + 1)).slice(0, 31),
    every: Number.isFinite(+a.every) && +a.every > 0 ? +a.every : 0, on: typeof a.on === 'string' ? a.on : '', reads: Array.isArray(a.reads) ? a.reads.filter(r => typeof r === 'string').slice(0, PROG_READS) : [],
    writes: { topic: String(a.writes && a.writes.topic || 'user.out'), layout: String(a.writes && a.writes.layout || 'v') }, src: String(a.src || ''),
    ...(typeof a.bin === 'string' && typeof a.binOf === 'string' ? { bin: a.bin, binOf: a.binOf } : {}),
  }));
}

/* ───────── liftlab.h ───────── */
// liftlab.h for a C app, from its header: what its code gets and returns, and the glue its board's app host calls.
function appHeaderC(a, cat = busCatalog(a)) {
  const al = progAliases(a.reads), fields = layout => (layoutFields(layout) || []).map(([f, k, arr]) => `float ${f}${arr ? `[${k}]` : ''};`).join(' ');
  const L = [`/* liftlab.h: made by LiftLab from ${a.name}'s header. Don't edit it: change the header in the app manager. */`,
    '#ifndef LIFTLAB_H', '#define LIFTLAB_H', '#include <math.h>', '#include <stdio.h>', '#include <string.h>', '',
    `/* What it reads (in the order of its header), as its board last heard each: */`, 'struct inputs {'];
  a.reads.forEach((r, i) => { const t = cat.find(t => t.name === r); if (t) L.push(`  struct { ${fields(t.layout)} } ${al[i]};   /* ${r}: ${t.board.name}, ${t.from} */`); });
  L.push('};', `/* What it writes: ${a.writes.topic} */`, `struct output { ${fields(a.writes.layout)} };`, '',
    a.every > 0 ? `/* step runs every ${+(a.every * 1000).toFixed(3)} ms, once everything it reads has a value. */` : `/* step runs when ${a.on || 'a topic it reads'} changes, once everything it reads has a value. */`,
    'void setup(void);                                                 /* yours: once at the start (optional) */',
    'int step(const struct inputs *in, struct output *out, float dt);  /* yours: 1 publishes out, 0 doesn\'t */',
    '', '/* From the board: its clock [s] (printf goes to its log). */',
    '__attribute__((import_module("env"), import_name("ll_time"))) double board_time(void);',
    '', '/* The glue its app host calls. */',
    'static struct inputs ll_in_; static struct output ll_out_;',
    '__attribute__((weak)) void setup(void);',
    '__attribute__((export_name("ll_setup"))) void ll_setup(void) { if (setup) setup(); }',
    '__attribute__((export_name("ll_step"))) int ll_step(float dt) { return step(&ll_in_, &ll_out_, dt); }',
    '__attribute__((export_name("ll_in"))) void *ll_in(void) { return &ll_in_; }',
    '__attribute__((export_name("ll_out"))) void *ll_out(void) { return &ll_out_; }',
    '__attribute__((export_name("ll_in_n"))) int ll_in_n(void) { return (int)(sizeof ll_in_ / sizeof(float)); }',
    '__attribute__((export_name("ll_out_n"))) int ll_out_n(void) { return (int)(sizeof ll_out_ / sizeof(float)); }',
    '#endif', '');
  return L.join('\n');
}
// What a Python app's step gets and returns (its header, as the Pi's app host passes it).
function appShapePython(a, cat = busCatalog(a)) {
  const al = progAliases(a.reads), out = layoutFields(a.writes.layout);
  const inp = a.reads.map((r, i) => { const t = cat.find(t => t.name === r); return t ? (layoutFields(t.layout) || []).map(([f, k, arr]) => `inp.${al[i]}.${f}${arr ? `[0…${k - 1}]` : ''}`).join(', ') : ''; }).filter(Boolean).join('\n') || '(nothing: it reads no topics)';
  return `def step(inp, out, dt)\n\nreads:\n${inp}\n\nsets: ${out ? out.map(([f, k, arr]) => arr ? `out.${f}[0…${k - 1}]` : 'out.' + f).join(', ') : '…'}  → ${a.writes.topic}\nreturns True to publish`;
}

const appBinKey = (a, h) => String(rnCrc32(new TextEncoder().encode(a.src + '\u0000' + h)));
const unb64 = s => Uint8Array.from(atob(s), c => c.charCodeAt(0));
// Its compiled module, if it's current (compiled from this code and this header).
const appModules = new Map();
function appModule(a) {
  if (a.kind !== 'wasm' || !a.bin || a.binOf !== appBinKey(a, appHeaderC(a))) return null;
  let m = appModules.get(a.binOf);
  if (!m) { m = new WebAssembly.Module(unb64(a.bin)); if (appModules.size > 32) appModules.clear(); appModules.set(a.binOf, m); }
  return m;
}

/* ───────── in the simulator: the boards' app hosts ───────── */
// An app's instance: its module with what it asks the board for. Throws if setup fails.
function appInstance(a, m, log) {
  let x = null, seed = 0x2545f491;
  const mem = () => x.memory.buffer, line = { s: '' };
  const say = s => { line.s += s; let k; while ((k = line.s.indexOf('\n')) >= 0) { log(line.s.slice(0, k)); line.s = line.s.slice(k + 1); } if (line.s.length > 200) { log(line.s); line.s = ''; } };
  const wasi = {
    fd_write: (fd, iov, n, nw) => { const dv = new DataView(mem()); let t = 0; for (let i = 0; i < n; i++) { const p = dv.getUint32(iov + 8 * i, true), l = dv.getUint32(iov + 8 * i + 4, true); say(new TextDecoder().decode(new Uint8Array(mem(), p, l))); t += l; } dv.setUint32(nw, t, true); return 0; },
    fd_close: () => 8, fd_seek: () => 8, fd_fdstat_get: (fd, p) => { new Uint8Array(mem(), p, 24).fill(0); new Uint8Array(mem())[p] = 2; return 0; },
    clock_time_get: (id, prec, p) => { new DataView(mem()).setBigUint64(p, BigInt(Math.round(brt.t * 1e9)), true); return 0; },
    random_get: (p, n) => { const u = new Uint8Array(mem(), p, n); for (let i = 0; i < n; i++) { seed ^= seed << 13; seed ^= seed >>> 17; seed ^= seed << 5; u[i] = seed & 255; } return 0; },
    proc_exit: c => { throw new Error('it exited (' + c + ')'); },
    environ_get: () => 0, environ_sizes_get: (a, b) => { new DataView(mem()).setUint32(a, 0, true); new DataView(mem()).setUint32(b, 0, true); return 0; },
    args_get: () => 0, args_sizes_get: (a, b) => { new DataView(mem()).setUint32(a, 0, true); new DataView(mem()).setUint32(b, 0, true); return 0; },
  };
  x = new WebAssembly.Instance(m, { env: { ll_time: () => brt.t }, wasi_snapshot_preview1: wasi }).exports;
  x.ll_fuel.value = APP_FUEL; if (x._initialize) x._initialize();
  x.ll_fuel.value = APP_FUEL; x.ll_setup();
  return x;
}
// At each start, after the programs (boards.js busSetup): every board's apps, their topics on its bus.
function appRegister() {
  brt.appAt = new Map(); brt.appErr = new Map(); brt.appHost = new Map(); brt.appLog = brt.appLog || new Map();
  for (const a of apps()) { const why = appProblem(a); if (why) brt.appErr.set(a.id, why); }
  for (const b of computers().boards) {
    const w = brt.inst.get(b.id); if (!w) continue;
    const host = [];
    for (const a of appsOn(b)) {
      if (brt.appErr.has(a.id)) continue;
      if (a.kind !== 'wasm') { brt.appErr.set(a.id, 'not simulated: it runs on the Pi'); continue; }
      let m; try { m = appModule(a); } catch (e) { brt.appErr.set(a.id, 'its module doesn\'t load: ' + e.message); continue; }
      if (!m) { brt.appErr.set(a.id, 'not compiled: apply it in the app manager'); continue; }
      const log = s => appLogLine(a.id, s);
      let x; try { x = appInstance(a, m, log); } catch (e) { brt.appErr.set(a.id, 'its setup stopped: ' + appFault(e)); continue; }
      busTxt3(w, a.name, a.writes.topic, a.writes.layout);
      const i = w.prog_add_app(layoutSize(a.writes.layout), a.every > 0 ? a.every : 0, x.ll_in_n() + 1);
      if (i < 0) { brt.appErr.set(a.id, cstr(w, w.prog_why_ptr(), 96)); continue; }
      host[i] = { a, m, x, log, restarts: 0, why: '' };   // (i: its index among the board's programs, which prog_core passes back)
      brt.appAt.set(a.id, { b, w, i });
    }
    if (host.length) brt.appHost.set(b.id, host);
  }
}
const appFault = e => e instanceof WebAssembly.RuntimeError ? (/unreachable/.test(e.message) ? 'a trap (or a loop that ran too long)' : e.message) : e instanceof RangeError ? 'it ran out of stack' : (e && e.message) || String(e);
function appLogLine(id, s) { const L = brt.appLog.get(id) || []; L.push({ t: brt.t, s }); if (L.length > 40) L.splice(0, L.length - 40); brt.appLog.set(id, L); }
// prog_core calls an app (board_wasm.c app_call): its inputs into its memory, its step, its result back. 1 publish,
// 0 don't, −1 a trap, −2 it ran too long; after either it starts again.
function appCall(boardId, i, inP, nIn, outP, nOut) {
  const host = brt.appHost && brt.appHost.get(boardId), h = host && host[i], w = brt.inst.get(boardId);
  if (!h || !w) return -1;
  const x = h.x;
  try {
    const src = new Float32Array(w.memory.buffer, inP, nIn);
    new Float32Array(x.memory.buffer, x.ll_in(), nIn - 1).set(src.subarray(0, nIn - 1));
    x.ll_fuel.value = APP_FUEL;
    if (!x.ll_step(src[nIn - 1])) return 0;
    new Float32Array(w.memory.buffer, outP, nOut).set(new Float32Array(x.memory.buffer, x.ll_out(), nOut));
    return 1;
  } catch (e) {
    const long = x.ll_fuel.value === 0;
    h.why = long ? 'a loop ran too long' : appFault(e); h.log('stopped: ' + h.why + '; starting it again');
    h.restarts++;
    try { h.x = appInstance(h.a, h.m, h.log); } catch (e2) { h.why = 'its setup stopped: ' + appFault(e2); }
    return long ? -2 : -1;
  }
}
// How each app is doing: { ok, runs, fails, waits, err, restarts, why }.
function appStats() {
  const out = progStats(brt.appAt);
  for (const [id, s] of out) { const at = brt.appAt.get(id), h = (brt.appHost.get(at.b.id) || [])[at.i]; if (h) { s.restarts = h.restarts; s.why = h.why; } }
  return out;
}

/* ───────── the app manager ───────── */
const appCards = new Map();   // id → card (drafts kept while you look at other apps)
const APPS_UI = { current: null };
function appStatsLine(c) {
  if (!c.stats) return;
  if (c.isNew) { setText(c.stats, 'Not added yet.'); return; }
  const e = brt.appErr && brt.appErr.get(c.d.id), s = brt.appAt && appStats().get(c.d.id), b = appBoard(c.d);
  setText(c.stats, !b ? 'Not running: it\'s on no board.' : e ? 'Not running: ' + e : !s ? 'Not running (the flight computers aren\'t running).'
    : `${s.ok ? 'Running' : 'Not running'} on ${b.name}: ${s.runs} runs${s.waits ? `, ${s.waits} waited for its inputs` : ''}${s.fails ? `, ${s.fails} stopped (${s.why || 'error ' + s.err}) and started again` : ''}.`);
  const L = (brt.appLog && brt.appLog.get(c.d.id)) || [];
  c.log.hidden = !L.length; const text = L.map(l => `${l.t.toFixed(2)} s  ${l.s}`).join('\n'); if (c.log.textContent !== text) c.log.textContent = text;
}
// The app's files: a WebAssembly app's module (what its board loads) and its source with liftlab.h; another's source.
function appDownload(a) {
  const save1 = (name, data, type) => { const x = document.createElement('a'); x.href = URL.createObjectURL(new Blob([data], { type })); x.download = name; document.body.append(x); x.click(); setTimeout(() => { URL.revokeObjectURL(x.href); x.remove(); }, 1000); };
  const lang = APP_KINDS[a.kind].lang;
  if (lang === 'c') { save1(a.name + '.c', a.src, 'text/x-c'); save1('liftlab.h', appHeaderC(a), 'text/x-c'); }
  else save1(a.name + '.py', a.src, 'text/x-python');
  if (a.kind === 'wasm' && a.bin && a.binOf === appBinKey(a, appHeaderC(a))) save1(a.name + '.wasm', unb64(a.bin), 'application/wasm');
}
setInterval(() => {
  const d = document.getElementById('appDlg'); if (!d || !d.open || !APPS_UI.current) return;
  const c = appCards.get(APPS_UI.current); if (!c) return;
  if (typeof fleet !== 'undefined' && fleet.ready) { if (fleet.selected) withDrone(fleet.selected, () => appStatsLine(c)); } else appStatsLine(c);
}, 500);
