// FC lab (fc-lab.html): the flight controller's program, built from the formulas with the lab's edits and gains.
// The same image tools/export_program.js makes for the ESP32's tasks (the flight core and the navigation: the
// ESP32's built-in program has both, and a program it takes must have every formula the built-in one has), with
// self-tests from each formula's own sample (js/laws.js LAW_DEFS sample), small enough for the link.
// Needs js/math.js, js/laws.js and js/rn-*.js loaded first (in the page, or through tools/lib.js in node).
'use strict';
const FCLAB_TASKS = ['core', 'nav'];
const FCLAB_IMG_MAX = 40 * 1024;          // the ESP32's largest program (runner/fc/esp32/main/flight.c IMG_CAP)

// The formula's default source, as the simulator has it.
function fcLabDefault(key) {
  const d = LAW_DEFS.find(d => d.key === key);
  return d ? d.fn.toString() : null;
}
// The gains the program is compiled with: TUNE_DEFAULTS with the lab's attitude gains over them.
function fcLabTune(att) {
  const T = JSON.parse(JSON.stringify(TUNE_DEFAULTS));
  for (const g of ['kR', 'kW', 'kI']) if (att && Array.isArray(att[g])) T.att[g] = att[g].map((v, i) => Number.isFinite(+v) ? +v : T.att[g][i]);
  return T;
}
// { img, bytes, formulas, steps: { key: maxSteps }, errors: { key: message } | null }
function fcLabBuild(edits = {}, att = null) {
  const keys = rnTaskFormulas(FCLAB_TASKS), srcs = {};
  for (const k of keys) srcs[k] = edits[k] != null ? edits[k] : fcLabDefault(k);
  const P = rnCompileAll(srcs, RN_SIGS, { consts: { TUNE: fcLabTune(att) } });
  if (Object.keys(P.errors).length) return { errors: P.errors };
  try { rnVerify(P); } catch (e) { return { errors: { program: e.message } }; }
  const samples = [];
  for (const k of keys) { const d = LAW_DEFS.find(d => d.key === k); if (d && d.sample) samples.push({ key: k, args: d.sample() }); }
  let tests;
  try { tests = rnMakeTests(P, samples, 600); } catch (e) { return { errors: { selftest: e.message } }; }
  const img = rnImage(P, { tests });
  const steps = {}; for (const k of keys) steps[k] = P.fns[k] ? P.fns[k].maxSteps : 0;
  return { img, bytes: img.length, formulas: keys.length, steps, errors: img.length > FCLAB_IMG_MAX ? { program: `${img.length} bytes: more than the ESP32 takes (${FCLAB_IMG_MAX})` } : null };
}

if (typeof module !== 'undefined') module.exports = { FCLAB_TASKS, FCLAB_IMG_MAX, fcLabDefault, fcLabTune, fcLabBuild };
