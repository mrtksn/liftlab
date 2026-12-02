'use strict';
// The runtime's programs (docs/fc-runtime.md): a project of functions, `tick` the entry, compiled for the ESP32's
// runtime (runner/fc/rt_core.c) and for the IDE's bench, which run the same image.
// Needs js/rn-*.js (and js/math.js for the step runner) loaded first.

const RT_OUT_MAX = 16;     // output channels (rt_core.h RT_OUT_MAX)
const RT_KNOB_MAX = 32;    // knobs a panel may have (RT_KNOB_MAX)
const RT_SHOW_MAX = 32;    // values tick may show (RT_SHOW_MAX)
const RT_IMG_MAX = 16 * 1024;    // the ESP32's runtime (fc/esp32/main/rt_esp.inc RT_IMG_CAP, RT_ARENA_CAP, RT_CODE_CAP)
const RT_ARENA_MAX = 1024;       // [floats] a program's memory, inputs and working space
const RT_CODE_MAX = 3072;
const RT_STATE_MAX = 16;         // memory fields the ESP32's loader keeps by name (rn.h RN_STATE_MAX): more go as one block        // [words] its steps
// What tick gets as `s`, in this order (rt_core.h rt_sensors: the C fills these floats).
const RT_S_FIELDS = (() => {
  const { num, arr, opt } = RT, V3 = arr(num, 3);
  return [['t', num], ['gyro', V3], ['acc', V3], ['imuOk', num], ['mag', opt(V3)], ['baro', opt(num)], ['baroNew', num],
          ['range', opt(num)], ['vbatt', num], ['panic', num], ['linkAge', num], ['outputs', num]];
})();
const RT_NAME = /^[A-Za-z_$][A-Za-z0-9_$]*$/;
const RT_RESERVED = new Set(['tick', 'log', 'trace', 'Math', 'Array', 'C', 'G', 'D2R', 'R2D', 'st', 's', 'knobs', 'dt',
  ...Object.keys(typeof RN_KERNELS !== 'undefined' ? RN_KERNELS : {}), ...Object.keys(typeof RN_HELPERS !== 'undefined' ? RN_HELPERS : {})]);

// A new project: tick, armDisarm, a panel with the arm switch and a throttle slider, and the constants they use. No
// control yet: armed, every motor gets the slider's throttle. The rest is yours to write.
const RT_STARTER = {
  files: {
    tick: `function tick(st, s, knobs, dt) {
  // Every loop (1000 times a second). s: the sensors (chip axes), knobs: the panel, st: memory between calls.
  // Return a pulse for each output [µs], the values to show, and panic: 1 to stop everything.
  const armed = armDisarm(st, knobs.arm, knobs.throttle);
  const u = armed ? knobs.throttle : 0;
  const us = C.escMin + u * (C.escMax - C.escMin);
  return { out: [us, us, us, us], show: { armed: armed, u: u }, panic: 0 };
}
`,
    armDisarm: `function armDisarm(st, sw, throttle) {
  // Arms when the switch goes on with the throttle at the bottom; the switch off disarms.
  // Disarmed, tick sends the ESCs their minimum pulse: that's how an ESC arms itself, too.
  if (st.armed == null) { st.armed = 0; st.was = 1; }   // (a switch already on at the start doesn't arm)
  if (sw < 0.5) st.armed = 0;
  else if (!st.armed && st.was < 0.5 && throttle < 0.05) st.armed = 1;
  st.was = sw;
  return st.armed;
}
`,
  },
  panel: `{
  "knobs": [
    { "name": "arm", "kind": "switch" },
    { "name": "throttle", "kind": "slider", "min": 0, "max": 1, "step": 0.01, "value": 0 }
  ],
  "show": ["armed", "u"]
}
`,
  constants: `{
  "escMin": 1000,
  "escMax": 2000
}
`,
};

// The panel, checked: { knobs: [{ name, kind: 'slider' | 'switch' | 'button', min, max, step, value }], show: [names] }.
function rtPanel(panel) {
  const p = typeof panel === 'string' ? JSON.parse(panel || '{}') : (panel || {});
  const knobs = [], show = [], seen = new Set();
  for (const k of p.knobs || []) {
    if (!k || !RT_NAME.test(k.name || '')) throw new Error(`panel: a knob's name must be a plain name (${JSON.stringify(k && k.name)})`);
    if (seen.has(k.name)) throw new Error(`panel: two knobs are called ${k.name}`);
    seen.add(k.name);
    const kind = k.kind || 'slider';
    if (!['slider', 'switch', 'button'].includes(kind)) throw new Error(`panel: knob ${k.name}: kind is slider, switch or button`);
    const min = kind === 'slider' ? +(k.min ?? 0) : 0, max = kind === 'slider' ? +(k.max ?? 1) : 1;
    if (!(max > min)) throw new Error(`panel: knob ${k.name}: max must be more than min`);
    const value = kind === 'button' ? 0 : Math.min(max, Math.max(min, +(k.value ?? min)));
    knobs.push({ name: k.name, kind, min, max, step: kind === 'slider' ? +(k.step || (max - min) / 100) : 1, value, label: k.label || k.name });
  }
  for (const n of p.show || []) {
    if (!RT_NAME.test(n || '')) throw new Error(`panel: show: ${JSON.stringify(n)} isn't a plain name`);
    if (show.includes(n)) throw new Error(`panel: show lists ${n} twice`);
    show.push(n);
  }
  if (knobs.length > RT_KNOB_MAX) throw new Error(`panel: ${knobs.length} knobs, the runtime takes ${RT_KNOB_MAX}`);
  if (show.length > RT_SHOW_MAX) throw new Error(`panel: ${show.length} values to show, the runtime takes ${RT_SHOW_MAX}`);
  return { knobs, show };
}
// tick's signature for a panel.
function rtSig(panel, withFlow = false) {
  const { num, list, rec, state } = RT;
  const sensors = Object.fromEntries(RT_S_FIELDS);
  if (withFlow) sensors.flow = RT.opt(rec({ stamp: num, rate: RT.arr(num, 2), gyro: RT.arr(num, 3), offset: RT.arr(num, 3), range: num, quality: num }));
  const knobs = rec(Object.fromEntries(panel.knobs.map(k => [k.name, num])));
  const show = rec(Object.fromEntries(panel.show.map(n => [n, num])));
  return { names: ['st', 's', 'knobs', 'dt'], args: [state(), rec(sensors), knobs, num],
           ret: rec({ out: list(num, RT_OUT_MAX), show, panic: num }) };
}
// The sizes the C runtime checks: floats of s, of the knobs, of the result (and where its parts are in it).
function rtLayout(panel, withFlow = false) {
  const sig = rtSig(panel, withFlow);
  return { s: tsize(sig.args[1]), knobs: tsize(sig.args[2]), ret: tsize(sig.ret), outAt: 0, showAt: 1 + RT_OUT_MAX, panicAt: 1 + RT_OUT_MAX + panel.show.length };
}
// A still drone on a bench, for the image's self-test.
function rtSampleS() {
  return { t: 1, gyro: [0.001, -0.002, 0.0005], acc: [0.05, -0.03, 9.79], imuOk: 1, mag: null, baro: 12.5, baroNew: 0, range: null,
           vbatt: 11.8, panic: 0, linkAge: 0.05, outputs: 4, flow: null };
}

// Compile a project: { files: { tick: src, name: src, … }, panel, constants }. opts.debug (default true): log(),
// trace() and the calls' marks are in it. Returns { P, panel, layout, errors: [{ file, line, reason }], sites }.
function rtCompile(project, opts = {}) {
  const errors = [];
  let panel;
  try { panel = rtPanel(project.panel); } catch (e) { return { errors: [{ file: 'panel', line: null, reason: e.message }] }; }
  let constants = project.constants;
  try { if (typeof constants === 'string') constants = JSON.parse(constants || '{}'); } catch (e) { return { errors: [{ file: 'constants', line: null, reason: 'not JSON: ' + e.message }] }; }
  const files = { ...project.files };
  if (!files.tick) return { errors: [{ file: 'tick', line: null, reason: 'there is no tick: the runtime calls tick(st, s, knobs, dt)' }] };
  for (const name of Object.keys(files)) {
    if (name === 'tick') continue;
    if (!RT_NAME.test(name)) errors.push({ file: name, line: null, reason: `${name} isn't a plain name` });
    else if (RT_RESERVED.has(name)) errors.push({ file: name, line: null, reason: `${name} is taken (the runtime or the library has it)` });
  }
  if (errors.length) return { errors };
  const helpers = { ...files }; delete helpers.tick;
  const debug = opts.debug !== false;
  // Keep old images uploadable to old firmware. Retry with the extended ABI when a function reads flow.
  const compile = withFlow => rnCompileAll({ tick: files.tick }, { tick: rtSig(panel, withFlow) }, { files: helpers, consts: { C: constants || {} }, debug });
  let P = compile(false);
  const withFlow = Object.values(P.errors).some(msg => msg.includes('No field "flow"'));
  if (withFlow) P = compile(true);
  for (const [key, msg] of Object.entries(P.errors)) {
    const w = P.where[key] || {};
    errors.push({ file: w.file || key, line: w.line ?? null, reason: w.reason || msg });
  }
  if (errors.length) return { errors, panel };
  try { rnVerify(P); } catch (e) { return { errors: [{ file: 'tick', line: null, reason: e.message }], panel }; }
  if (P.arenaSize > RT_ARENA_MAX) return { errors: [{ file: 'tick', line: null, reason: `the program needs ${P.arenaSize} numbers of memory; the ESP32's runtime has room for ${RT_ARENA_MAX} (fewer or shorter lists)` }], panel };
  if (P.code.length > RT_CODE_MAX) return { errors: [{ file: 'tick', line: null, reason: `the program is ${P.code.length} words of steps; the ESP32's runtime takes ${RT_CODE_MAX} (a function called in many places is copied into each)` }], panel };
  return { P, panel, layout: rtLayout(panel, withFlow), errors: [], sites: P.sites, debug };
}
// The image for the ESP32: the program and a self-test of tick on a still drone (if tick runs on it).
function rtImage(C, opts = {}) {
  const P = C.P, knobs = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
  let tests = [];
  try { tests = rnMakeTests(P, [{ key: 'tick', args: [{}, rtSampleS(), knobs, 0.001] }], opts.maxFloats || 600); } catch (e) { tests = []; }
  const img = rnImage(P, { keys: ['tick'], tests, packState: RT_STATE_MAX });
  return { img, bytes: img.length, tooBig: img.length > RT_IMG_MAX, steps: P.fns.tick.maxSteps, tests: tests.length };
}

// The values of one debug record (LOGV, TRACE) as the IDE shows them: [{ label } | { name, value }].
// at(k) → the floats of pair k (a Float32Array or array).
function rtDecode(site, floatsOf) {
  const out = []; let k = 0;
  for (const p of site.parts) {
    if (p.label !== undefined) { out.push({ label: p.label }); continue; }
    if (p.none) { out.push({ name: p.name, value: undefined }); continue; }
    const f = floatsOf(k++);
    out.push({ name: p.name, value: f ? rtValue(p.t, f, 0) : undefined, t: p.t });
  }
  return out;
}
// A value of type t from floats (the arena layout, rn-compile.js).
function rtValue(t, f, at) {
  switch (t.k) {
    case 'num': return f[at];
    case 'enum': return t.vals[f[at]] ?? f[at];
    case 'arr': { const n = tsize(t.el), o = []; for (let i = 0; i < t.n; i++) o.push(rtValue(t.el, f, at + i * n)); return o; }
    case 'list': { const n = t.el ? tsize(t.el) : 1, len = Math.max(0, Math.min(t.cap, f[at] | 0)), o = []; for (let i = 0; i < len; i++) o.push(t.el ? rtValue(t.el, f, at + 1 + i * n) : f[at + 1 + i]); return o; }
    case 'ring': { const n = tsize(t.el), len = f[at] | 0, head = f[at + 1] | 0, o = []; for (let i = 0; i < len; i++) o.push(rtValue(t.el, f, at + 2 + ((head + i) % t.cap) * n)); return o; }
    case 'opt': return f[at] ? rtValue(t.t, f, at + 1) : null;
    case 'rec': { const o = {}; let a = at; for (const [k, ft] of Object.entries(t.f)) { o[k] = rtValue(ft, f, a); a += tsize(ft); } return o; }
  }
  return undefined;
}
// A short text of a value: 0.123, [0.1, 0.2, 9.8], { out: [...], panic: 0 }.
function rtFmt(v, depth = 0) {
  if (v === undefined) return '–';
  if (v === null) return 'null';
  if (typeof v === 'number') return !Number.isFinite(v) ? String(v) : Number.isInteger(v) && Math.abs(v) < 1e6 ? String(v) : Math.abs(v) >= 1000 || Math.abs(v) < 1e-3 && v !== 0 ? v.toExponential(2) : (+v.toPrecision(4)).toString();
  if (typeof v === 'string') return `'${v}'`;
  if (Array.isArray(v)) return depth > 2 ? '[…]' : `[${v.map(x => rtFmt(x, depth + 1)).join(', ')}]`;
  if (typeof v === 'object') return depth > 2 ? '{…}' : `{ ${Object.entries(v).map(([k, x]) => `${k}: ${rtFmt(x, depth + 1)}`).join(', ')} }`;
  return String(v);
}

if (typeof module !== 'undefined') module.exports = { RT_STARTER, RT_STATE_MAX, RT_ARENA_MAX, RT_CODE_MAX, RT_OUT_MAX, RT_KNOB_MAX, RT_SHOW_MAX, RT_IMG_MAX, RT_S_FIELDS, rtPanel, rtSig, rtLayout, rtSampleS, rtCompile, rtImage, rtDecode, rtValue, rtFmt };
