// The runtime's programs (js/rt-program.js): a project of functions compiles, runs on the step runner, and its
// log(), trace() and calls come out of the debug hook as the IDE decodes them.
//   node tools/test_rt_program.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
vm.runInThisContext(fs.readFileSync(path.join(__dirname, '..', 'js', 'rt-program.js'), 'utf8'), { filename: 'rt-program.js' });

// LiftLab's defaults as the pages get them (rtDefaults)
const DIR = path.join(__dirname, '..', 'defaults'), DEFAULTS = JSON.parse(fs.readFileSync(path.join(DIR, 'index.json'), 'utf8'));
for (const p of DEFAULTS.programs) p.project = JSON.parse(fs.readFileSync(path.join(DIR, 'programs', p.id + '.json'), 'utf8'));
let fails = 0;
const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };

const project = {
  panel: { knobs: [{ name: 'arm', kind: 'switch' }, { name: 'throttle', kind: 'slider', min: 0, max: 1, step: 0.01, value: 0 }], show: ['roll', 'u'] },
  constants: { minUs: 1000, maxUs: 2000, k: [2, 0.1] },
  files: {
    tick: `function tick(st, s, knobs, dt) {
  if (st.n == null) st.n = 0;
  st.n += 1;
  const r = Math.atan2(s.acc[1], s.acc[2]);
  const u = knobs.arm > 0.5 ? clamp(knobs.throttle + pd(st, r, s.gyro[0]), 0, 1) : 0;
  log('roll', r, 'u', u, s.gyro);
  if (u > 0.9) trace();
  const us = toUs(u);
  return { out: [us, us, us, us], show: { roll: r, u: u }, panic: 0 };
}`,
    pd: `function pd(st, e, w) {
  if (st.i == null) st.i = 0;
  st.i += e;
  return -C.k[0] * e - C.k[1] * w;
}`,
    toUs: `function toUs(u) { return C.minUs + u * (C.maxUs - C.minUs); }`,
  },
};

const C = rtCompile(project);
CHECK(C.errors.length === 0, 'the project compiles: ' + JSON.stringify(C.errors));
if (C.errors.length) process.exit(1);
const P = C.P;
CHECK(C.sites.filter(s => s.kind === 'enter').map(s => s.fn).sort().join(',') === 'pd,tick,toUs', 'calls marked: tick, pd, toUs');
CHECK(C.sites.some(s => s.kind === 'log' && s.parts.map(p => p.label || p.name).join(' ') === 'roll r u u s.gyro'), 'the log line: labels and what it prints');
CHECK(C.layout.s === 21 && C.layout.knobs === 2 && C.layout.ret === 1 + 16 + 2 + 1, `layout: s ${C.layout.s}, knobs ${C.layout.knobs}, result ${C.layout.ret}`);

// run it on the step runner with the hook
const A = rnArena(P), f = P.fns.tick, events = [];
P.dbg = (kind, site, Ar, tbl, n, steps) => {
  const vals = rtDecode(C.sites[site], k => { const a = Ar[tbl + 2 * k], m = Ar[tbl + 2 * k + 1]; return Ar.subarray(a, a + m); });
  events.push({ kind, site: C.sites[site], vals, steps });
};
const st = {};
const run = (s, knobs) => {
  events.length = 0;
  rnStateIn(A, f, st, !st.__ran); st.__ran = 1;
  rnWrite(A, f.args[1].addr, f.args[1].t, s); rnWrite(A, f.args[2].addr, f.args[2].t, knobs); rnWrite(A, f.args[3].addr, f.args[3].t, 0.001);
  const steps = rnRun(P, A, 'tick');
  rnStateOut(A, f, st);
  return { ret: rnRead(A, f.ret.addr, f.ret.t), steps };
};
const s = rtSampleS();
let r = run(s, { arm: 0, throttle: 0.5 });
CHECK(r.ret.out.length === 4 && r.ret.out.every(v => v === 1000), 'disarmed: 1000 µs on 4 outputs ' + JSON.stringify(r.ret.out));
r = run({ ...s, acc: [0, 0.5, 9.8] }, { arm: 1, throttle: 0.5 });
const roll = Math.atan2(0.5, 9.8), u = 0.5 + (-2 * roll - 0.1 * s.gyro[0]);
CHECK(Math.abs(r.ret.out[0] - (1000 + u * 1000)) < 0.05, `armed: ${r.ret.out[0].toFixed(2)} µs (expected ${(1000 + u * 1000).toFixed(2)})`);
CHECK(Math.abs(r.ret.show.roll - roll) < 1e-6 && Math.abs(r.ret.show.u - u) < 1e-5, 'show: roll and u');
const kinds = events.map(e => `${e.kind}:${e.site.kind}:${e.site.fn || ''}`).join(' ');
CHECK(kinds === 'trace:enter:tick trace:enter:pd trace:exit:pd log:log: trace:enter:toUs trace:exit:toUs trace:exit:tick', 'the call tree in order: ' + kinds);
const pdIn = events.find(e => e.site.fn === 'pd' && e.site.kind === 'enter'), pdOut = events.find(e => e.site.fn === 'pd' && e.site.kind === 'exit');
CHECK(pdIn.vals[1].name === 'e' && Math.abs(pdIn.vals[1].value - roll) < 1e-6 && pdIn.vals[2].name === 'w', 'pd entered with e = roll, w');
CHECK(Math.abs(pdOut.vals[0].value - (-2 * roll - 0.1 * s.gyro[0])) < 1e-6, 'pd returned its value');
CHECK(pdOut.steps > pdIn.steps, `steps counted inside pd: ${pdOut.steps - pdIn.steps}`);
const logE = events.find(e => e.kind === 'log');
CHECK(rtFmt(logE.vals.map(v => v.label ?? v.value)).startsWith("['roll', 0.05"), 'the log line decodes: ' + rtFmt(logE.vals.map(v => v.label ?? v.value)));
const tickOut = events[events.length - 1];
CHECK(tickOut.vals[0].value.out.length === 4 && tickOut.vals[0].value.panic === 0, 'tick returned its record');
CHECK(st.n === 2 && st.i !== undefined, 'memory kept between steps (st.n = 2), pd keeps st.i');
r = run(s, { arm: 1, throttle: 0.95 });
CHECK(events.some(e => e.kind === 'trig'), 'trace() fires its step');

// errors say which file and line
const angles = [['roll', 12], ['pitch', -7]];
const attitude = rtShownAttitude(angles);
CHECK(attitude?.roll === 12 && attitude.pitch === -7 && !('yaw' in attitude), 'default attitude fields use degrees and preserve missing yaw');
{
  const A = rtPanel({ show: ['roll', 'pitch', 'cal'], attitude: { roll: 'roll', pitch: 'pitch', yaw: null, when: { show: 'cal', is: 2 } } }).attitude, at = cal => rtShownAttitude([['roll', 5], ['pitch', 1], ['cal', cal]], A);
  CHECK(at(2).roll === 5 && !('yaw' in at(2)) && at(0) === undefined, 'attitude.when: only while the program knows its attitude');
  let bad = ''; try { rtPanel({ show: ['roll', 'pitch'], attitude: { roll: 'roll', pitch: 'pitch', when: { show: 'cal', is: 2 } } }); } catch (e) { bad = e.message; } CHECK(/when/.test(bad), 'attitude.when of a value not shown is refused');
}
const customAttitude = rtPanel({ show: ['bank', 'nose'], attitude: { roll: 'bank', pitch: 'nose', units: 'rad' } }).attitude;
CHECK(Math.abs(rtShownAttitude([['bank', Math.PI / 6], ['nose', 0]], customAttitude).roll - 30) < 1e-8, 'custom attitude fields convert radians to degrees');
CHECK(rtShownAttitude([['roll', 12]]) === undefined, 'a missing pitch leaves the horizon unavailable');
const bad = rtCompile({ ...project, files: { ...project.files, pd: 'function pd(st, e, w) {\n  return e + nope;\n}' } });
CHECK(bad.errors.length === 1 && bad.errors[0].file === 'pd' && bad.errors[0].line === 2, 'an error in pd: ' + JSON.stringify(bad.errors));
for (const name of ['missingHelper', 'toString']) {
  const missing = rtCompile({ ...project, files: { ...project.files, pd: `function pd(st, e, w) {\n  return ${name}(e);\n}` } });
  const error = missing.errors[0];
  CHECK(error?.file === 'pd' && error.line === 2 && error.reason === `Unknown function "${name}"`,
    'a missing function identifies the call site: ' + JSON.stringify(missing.errors));
}
const rec = rtCompile({ ...project, files: { ...project.files, toUs: 'function toUs(u) { return toUs(u); }' } });
CHECK(rec.errors.length && /itself/.test(rec.errors[0].reason), 'recursion is refused: ' + (rec.errors[0] || {}).reason);
const named = rtCompile({ ...project, files: { ...project.files, toUs: 'function other(u) { return u; }' } });
CHECK(named.errors.length && named.errors[0].file === 'toUs', 'a file whose function has another name: ' + (named.errors[0] || {}).reason);
// without debug: no debug steps
const quiet = rtCompile(project, { debug: false });
const ops = Array.from(quiet.P.code); let has = false; for (let pc = quiet.P.fns.tick.entry; pc < quiet.P.fns.tick.end;) { const op = ops[pc]; if (op >= 74) has = true; pc += 1 + RN_OPS[op][1].length; }
CHECK(!has && quiet.P.fns.tick.maxSteps < P.fns.tick.maxSteps, `without debug: no debug steps (${quiet.P.fns.tick.maxSteps} vs ${P.fns.tick.maxSteps} steps at most)`);
// the image, with its self-test, through the C runner if it's built
const im = rtImage(C);
CHECK(im.bytes > 0 && !im.tooBig && im.tests === 1, `image: ${im.bytes} bytes, ${im.tests} self-test, ${im.steps} steps at most`);
const outDir = process.argv[2] || process.env.TMPDIR || '/tmp';
fs.writeFileSync(path.join(outDir, 'rt_test.rnp'), im.img);
// for runner/fc/test_rt.c: a program that returns a number that isn't one when the throttle is past 0.9
const nan = rtCompile({ ...project, files: { ...project.files, toUs: 'function toUs(u) { return u > 0.9 ? Math.sqrt(-1) : C.minUs + u * (C.maxUs - C.minUs); }' } });
fs.writeFileSync(path.join(outDir, 'rt_nan.rnp'), rtImage(nan).img);
fs.writeFileSync(path.join(outDir, 'rt_sites.json'), JSON.stringify(C.sites.map(s => ({ kind: s.kind, fn: s.fn || null }))));
// a Pi program beside it (runner/fc/test_rt.c runs it in the C runtime): it sets two knobs, lean and aux
const piProject = {
  ...project,
  panel: { ...project.panel, knobs: [...project.panel.knobs, { name: 'lean', from: 'pi', min: -1, max: 1, value: 0.25 }, { name: 'aux', from: 'pi' }], pi: { show: ['n'], hz: 50 } },
  files: { ...project.files, pi: `function pi(st, s, knobs, dt) {
  if (st.n == null) st.n = 0;
  st.n += 1;
  let v = 0;
  const f = s.flow;
  if (f != null) v = f.rate[0] * 10 * f.fresh;
  log('pi', v, s.fc.show.u);
  return { out: [v + knobs.throttle, s.fc.show.u + s.fc.running], show: { n: st.n }, panic: knobs.throttle > 0.95 ? 1 : 0 };
}` } };
const PC = rtCompile(piProject);
CHECK(!PC.errors.length && PC.pi, 'a project with a Pi program compiles: ' + JSON.stringify(PC.errors));
CHECK(JSON.stringify(PC.pi.layout) === JSON.stringify({ hz: 50, nKnobs: 4, sets: [{ name: 'lean', index: 2, safe: 0.25, lo: -1, hi: 1 }, { name: 'aux', index: 3, safe: 0, lo: -1e6, hi: 1e6 }], cover: null }),
  'its layout: 50 a second, lean (knob 2, 0.25 until it runs, −1…1) and aux (knob 3): ' + JSON.stringify(PC.pi.layout));
CHECK(tsize(PC.pi.P.fns.pi.args[1].t) === RT_PI_S_BASE + 2, `pi's s: ${RT_PI_S_BASE} floats and the flight controller's 2 show values`);
CHECK(tsize(PC.P.fns.tick.args[2].t) === 4, 'tick gets all four knobs, the Pi\'s among them');
const pim = rtPiImage(PC);
CHECK(pim.tests === 1 && !pim.tooBig, `the Pi's image: ${pim.bytes} bytes, ${pim.tests} self-test`);
fs.writeFileSync(path.join(outDir, 'rt_pi.rnp'), pim.img);
// one that flies on without the page (pi.cover), for runner/pi/test_rt_lab.c: it flies (phase 5) until the page has been
// quiet 1.5 s, and passes on what it sees (lean: the Arm knob, a button here, so let go; aux: the link's age). Its
// layout as the page sends it goes beside it.
{
  const cover = { show: 'phase', is: [4, 5] }, panel = pi => ({ ...piProject.panel, knobs: [{ name: 'arm', kind: 'button' }, ...piProject.panel.knobs.slice(1)], pi: { show: ['n', 'phase'], hz: 50, ...pi }, cover: pi.cover && { show: 'u', is: [7] } });
  const KC = rtCompile({ ...piProject, panel: panel({ cover }), files: { ...piProject.files, pi: `function pi(st, s, knobs, dt) {
  return { out: [knobs.arm, s.linkAge], show: { n: 1, phase: s.linkAge < 1.5 ? 5 : 0 }, panic: 0 };
}` } });
  const L = KC.pi?.layout, b = L && rtPiLayoutBytes(L), dv = b && new DataView(b.buffer);
  CHECK(!KC.errors.length && b.length === 12 + 32 + 16 + 8 + 4 && dv.getUint32(68, true) === ((1 << 24) | 128) && dv.getFloat32(44, true) === 0 && dv.getUint32(48, true) === 1 && dv.getUint32(52, true) === 0x30 && dv.getUint32(56, true) === 1 && dv.getUint32(60, true) === 0,
    'pi.cover goes after the layout: no limit, while show value 1 is 4 or 5, the button let go; then the ESP32\'s own cover: ' + JSON.stringify(L && L.cover));
  CHECK(rtPanel(panel({ cover: { ...cover, seconds: 20 } })).pi.cover.seconds === 20, 'or a limit, in seconds');
  { const ks = { throttle: 0.1 }, KP = KC.panel; CHECK(rtAdoptKnobs(KP, ks, new Float32Array([1, 0.5, 0.25, 0])) && ks.throttle === 0.5 && !('arm' in ks) && !rtAdoptKnobs(KP, ks, [1, 2]), 'a flying drone\'s knobs taken over by name, the buttons not, another panel\'s refused'); }
  CHECK(rtPiLayoutBytes(PC.pi.layout).length === 12 + 32, 'without it, the layout is as it was');
  fs.writeFileSync(path.join(outDir, 'rt_pi_cover.rnp'), rtPiImage(KC).img); fs.writeFileSync(path.join(outDir, 'rt_pi_cover.lay'), b);
  for (const [c, why] of [[{ ...cover, show: 'nope' }, /show is one of pi.show/], [{ ...cover, is: [40] }, /whole numbers/], [{ ...cover, is: [] }, /whole numbers/], [{ ...cover, seconds: 500 }, /seconds/], [3, /pi.cover is/]]) {
    let said = ''; try { rtPanel(panel({ cover: c })); } catch (e) { said = e.message; }
    CHECK(why.test(said), 'a cover that is not one is refused: ' + said);
  }
  for (const [c, why] of [[{ show: 'nope', is: [1] }, /show is one of show/], [{ show: 'u', is: [24] }, /whole numbers/], [3, /cover is/]]) {
    let said = ''; try { rtPanel({ ...panel({ cover }), cover: c }); } catch (e) { said = e.message; }
    CHECK(why.test(said), 'nor is the ESP32\'s: ' + said);
  }
}
{
  const P = n => ({ knobs: Array.from({ length: n }, (_, i) => ({ name: 'k' + i })) });
  CHECK(/update the Pi.s software/.test(rtKnobCapWhy(P(50), { flags: 15 })) && !rtKnobCapWhy(P(49), { flags: 15 }) && !rtKnobCapWhy(P(64), { flags: 31 }) && !rtKnobCapWhy(P(64), null), 'more knobs than an older dfb_pi passes on: refused before it goes, with what to do');
}
// Constants that are the design's settings (panel.design): one value, whichever side it is changed on
{
  const ex = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json'), 'utf8')), D = { 'esc.stop': 550, 'esc.min': 1070, 'esc.max': 1940, 'battery.low': 3.3 }, C = p => JSON.parse(p.constants);
  const edit = (p, c) => ({ ...p, constants: JSON.stringify({ ...C(p), ...c }) }), bare = p => { const P = JSON.parse(p.panel); delete P.design; return { ...p, panel: JSON.stringify(P) }; };
  const a = rtFromDesign(ex, D); CHECK(C(a).escStop === 550 && C(a).escMax === 1940 && rtFromDesign(a, D) === a && C(ex).escMin === 1000, 'the design\'s motor pulses go into a default; the default ships none of a drone\'s own');
  CHECK(JSON.stringify(rtToDesign(edit(a, { escMin: 1100 }), a, D)) === '{"esc.min":1100}' && !Object.keys(rtToDesign(a, a, D)).length, 'a pulse edited in the program: the design takes it');
  const old = bare(edit(ex, { escStop: 560, escMin: 1080, escMax: 1930 }));
  CHECK(JSON.stringify(rtToDesign(edit(ex, { escStop: 560, escMin: 1080, escMax: 1930 }), old, D)) === '{"esc.stop":560,"esc.min":1080,"esc.max":1930}', 'a program from before the link: the pulses it flew with stay, and the design takes them');
  CHECK(!Object.keys(rtToDesign(ex, old, D)).length && !Object.keys(rtToDesign(ex, null, D)).length, 'a default put in without keeping values, or with no program before: the design says');
  const list = { files: {}, panel: '{"design":{"lo":"esc.min"}}', constants: '{"lo":[1000,1000]}' }; CHECK(C(rtFromDesign(list, D)).lo.join() === '1070,1070' && rtToDesign({ ...list, constants: '{"lo":[1000,1200]}' }, list, D)['esc.min'] === undefined, 'a list: each motor; motors that differ are the program\'s own');
  let bad = ''; try { rtPanel('{"design":{"x":"esc.nope"}}'); } catch (e) { bad = e.message; } CHECK(/isn't one of esc.stop/.test(bad), 'an unknown setting is refused');
  CHECK(rtPanel('{"knobs":[{"name":"stop","kind":"button","label":"Stop","pilot":"hold"}]}').knobs[0].label === 'Hold here', 'a hold labelled Stop reads Hold here: Stop is for the motors');
}
// Reset to defaults (the FC lab): a project from before, set back to the default as it is now, keeps what is the drone's own
{
  const ex = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json'), 'utf8')), mine = JSON.parse(JSON.stringify(ex));
  const C0 = JSON.parse(ex.constants), P0 = JSON.parse(ex.panel);
  delete C0.awayLand; C0.linkLand = 3; delete C0.stickLeash; Object.assign(C0, { padSpeed: 0.5, levelZ: [0.01, 0.02, 0.99], levelX: [1, 0, 0], idle: 0.2, armPeak: 1.3, mineOnly: 7 });
  delete P0.pi.cover; delete P0.attitude; P0.knobs = P0.knobs.filter(k => !/^stick[A-Z]/.test(k.name)); P0.knobs.find(k => k.name === 'kp').value = 1.1; P0.knobs.push({ name: 'lamp', kind: 'switch' });
  mine.constants = JSON.stringify(C0); mine.panel = JSON.stringify(P0); mine.files.climb = 'function climb(st, knobs, dt) { return 0; }'; mine.files.own = 'function own(knobs) { return C.mineOnly * knobs.lamp; }';
  const u = rtResetProject(mine, ex), C1 = JSON.parse(u.project.constants), p = JSON.parse(u.project.panel), kp = p.knobs.find(k => k.name === 'kp');
  CHECK(rtLikeness(mine, ex) > 0.9 && u.functions.join() === 'climb' && u.project.files.climb === ex.files.climb && !!u.project.files.own, 'Reset: the changed function is taken, one of your own stays');
  CHECK(C1.idle === 0.2 && C1.armPeak === 1.3 && C1.levelZ[0] === 0.01 && C1.mineOnly === 7 && C1.awayLand === 0 && C1.awayVolts === 3.3 && !('linkLand' in C1) && C1.stickLeash === 0.2 && !('padSpeed' in C1) && u.dropped.sort().join() === 'linkLand,padSpeed', 'the constants keep their values (calibration, arming); new ones come, unused ones go');
  CHECK(kp.value === 1.1 && p.pi.cover.show === 'phase' && !('seconds' in p.pi.cover) && p.attitude.roll === 'roll' && p.knobs.find(k => k.name === 'stickClimb').value === 2 && p.knobs.some(k => k.name === 'lamp') && !rtCompile(u.project).errors.length, 'the panel: its starting values and own knob stay, the cover comes; it compiles');
  // (Reset keeps a constant's value: one whose default changes in the default has to change its name too, or a drone
  // that is reset flies on the old one)
  const old = { rangeGate: 0.3, rangeTrust: 0.4, leanTau: 0.15, maxLean: 0.17, maxTilt: 0.35, posP: 1.5, velP: 2, velocityTau: 0.08, leanMost: 0.45, aMax: 4, aDown: 2.5, climbMax: 0.5, vI: 1.5, moveSpeed: 0.5, flowW: 2.5 };
  const v = JSON.parse(rtResetProject({ ...ex, constants: JSON.stringify({ ...JSON.parse(ex.constants), ...old }) }, ex).project.constants);
  CHECK(Object.keys(old).every(k => !(k in v)) && v.rangeJump === 0.2 && v.rangeSure === 0.8 && v.holdLeanTau === 0.05 && v.holdLean === 0.26 && v.leanLimit === 0.8 && v.pushUp === 6 && v.climbTop === 1 && v.vIGain === 2 && v.moveTop === 1, 'the flight programs from before 2026-12-10 and 2026-12-15, updated, fly on the new limits');
  const again = rtResetProject(u.project, ex); CHECK(!again.functions.length && !again.added.length && !again.dropped.length && !again.panel, 'reset once: nothing more to change');
  CHECK(rtLikeness({ files: { tick: '' }, panel: '{}' }, ex) < 0.6, 'a project of your own isn\'t taken for one of the defaults');
}
// It takes a flight program from before for the flight program, not for position-hold-pi, whose functions it nearly all
// has (2026-12-10: the drone then flew a program that never reads Arm, and said nothing); and it mends such a mix
{
  const all = DEFAULTS.programs, by = n => all.find(e => e.id === n).project, flight = by('flight-pi'), hold = by('position-hold-pi');
  for (const e of all) CHECK(rtMadeFrom(e.project, all).id === e.id && !rtCompile(e.project).errors.length && !!e.name && !!e.about && !rtDeadWhy(e.project.files, rtPanel(e.project.panel)), `${e.id}: Reset knows it, and it reads each of the pilot's controls`);
  const old = JSON.parse(JSON.stringify(flight)), P = JSON.parse(old.panel), C = { ...JSON.parse(old.constants), levelZ: [0.01, 0.02, 0.99], levelX: [1, 0, 0], idle: 0.2, armPeak: 1.3 };
  for (const n of ['flowCorrect', 'flowSpeed', 'flowSpeedNew', 'followShake', 'gyroFilter', 'gyroRecord', 'notch', 'levelSure', 'steady', 'steadyNew', 'steadyAxis', 'steadyBand', 'steadyLean']) delete old.files[n];   // (as it was that morning)
  P.knobs = P.knobs.filter(k => !/^(hold[PID]|gyroHz|dHz|notch|recordGyro|stickSpeed)/.test(k.name)); old.panel = JSON.stringify(P); old.constants = JSON.stringify(C);
  CHECK(rtLikeness(old, hold) > rtLikeness(old, flight) && rtMadeFrom(old, all).id === 'flight-pi', 'an older flight program is brought up to the flight program');
  const mix = rtResetProject(old, hold).project; CHECK(!rtCompile(mix).errors.length && /Arm and .*nothing/.test(rtDeadWhy(mix.files, rtPanel(mix.panel))), 'the mix: it compiles, and LiftLab says that its Arm does nothing: ' + rtDeadWhy(mix.files, rtPanel(mix.panel)));
  const u = rtResetProject(mix, flight, [hold, by('position-hold')]), K = JSON.parse(u.project.constants), errs = rtCompile(u.project).errors;
  CHECK(/^flight-pi/.test(rtMadeFrom(mix, all).id) && u.gone.join() === 'hover' && Object.keys(u.project.files).sort().join() === Object.keys(flight.files).sort().join() && Object.keys(flight.files).every(n => u.project.files[n] === flight.files[n]) && !errs.length, 'the mix, updated, is the flight program again ' + JSON.stringify(errs));
  CHECK(K.levelZ[0] === 0.01 && K.idle === 0.2 && K.armPeak === 1.3 && JSON.parse(u.project.panel).knobs.map(k => k.name).join() === JSON.parse(flight.panel).knobs.map(k => k.name).join(), 'with the drone\'s calibration and arming, and only its own knobs');
  // two presets of the same program, one changed: the nearer one. Nothing like any of them: none, Blank neither
  const mineToo = { ...flight, files: { ...flight.files, climb: 'function climb(st, knobs, dt) { return 0; }' } }, list = [...all, { id: 'mine', project: mineToo }];
  CHECK(rtMadeFrom(mineToo, list).id === 'mine' && rtMadeFrom(flight, [list[list.length - 1], ...all]).id === 'flight-pi', 'of two presets of one program, the one it is');
  CHECK(rtMadeFrom({ files: { tick: '', a: '', b: '', c: '', d: '', e: '', f: '' }, panel: '{}' }, all) === null, 'a program of your own looks like none of them');
  // without keeping: the default exactly, with none of the project's own
  const z = rtResetProject(mix, flight, [], { values: false, own: false }), plain = p => JSON.stringify([Object.entries(p.files).sort(), JSON.parse(p.panel), JSON.parse(p.constants)]);
  CHECK(rtResetProject(flight, flight, [], { values: false, own: false }).same && plain(z.project) === plain(flight) && z.values.includes('levelZ') && z.gone.join() === 'hover', 'reset keeping nothing: the default exactly, and it says which values go');
  const toStart = rtResetProject(flight, by('starter'), all.filter(p => p.id !== 'starter').map(p => p.project));
  CHECK(Object.keys(toStart.project.files).sort().join() === 'armDisarm,tick' && !rtCompile(toStart.project).errors.length, 'from the flight program to the starter: none of its functions are left over: ' + Object.keys(toStart.project.files));
  CHECK(fs.readdirSync(path.join(DIR, 'programs')).filter(f => f.endsWith('.json')).sort().join() === all.map(p => p.id + '.json').sort().join() && all.some(p => p.id === DEFAULTS.starter), 'the collection: each file is in the index, and each in the index is there');
  const st = by('starter'); CHECK(!rtCompile(RT_BLANK).errors.length && !rtCompile({ ...st, files: { ...st.files, ...DEFAULTS.functions.library, pi: DEFAULTS.functions.pi } }).errors.length, 'the empty project, the library\'s functions and pi\'s start compile');
  CHECK([...rtReached({ tick: 'function tick() { /* b() */ return a("c()") + st.d }', a: 'x', b: 'x', c: 'x', d: 'x' })].join() === 'tick,a', 'a name in a comment, in quotes or of a value is no call');
}
// a Pi program that sets 20 knobs (more than RT_OUT_MAX): its out list is RT_PI_OUT_MAX long (runner/fc/test_rt.c)
const wide = Array.from({ length: 20 }, (_, i) => ({ name: 'w' + i, from: 'pi', min: -100, max: 100 }));
const wideProject = { ...piProject, panel: { ...piProject.panel, knobs: [...project.panel.knobs, ...wide] },
  files: { ...piProject.files, pi: `function pi(st, s, knobs, dt) {
  const out = [];
  for (let i = 0; i < 20; i++) out.push(i + knobs.throttle);
  return { out: out, show: { n: 7 }, panic: 0 };
}` } };
const WC = rtCompile(wideProject);
CHECK(!WC.errors.length && WC.pi.layout.sets.length === 20 && rtPiOutList(WC.panel) === RT_PI_OUT_MAX,
  `a Pi program setting 20 knobs compiles, its out list ${rtPiOutList(WC.panel)} long: ` + JSON.stringify(WC.errors));
CHECK(rtPiOutList(PC.panel) === RT_OUT_MAX, 'one setting 16 or fewer keeps a list of 16, as a Pi of any age reads it');
{ const r = rtPiRunner(WC).run(new Array(RT_PI_S_BASE + 2).fill(0), [1, 0.5, ...new Array(20).fill(0)], 0.02);
  CHECK(!r.error && r.out.length === 20 && r.out[19] === 19.5 && r.show[0] === 7 && r.panic === false,
    `the simulator's runner reads its 20 values and its show: ${JSON.stringify(r.error || [r.out[0], r.out[19], r.show[0]])}`); }
fs.writeFileSync(path.join(outDir, 'rt_pi_wide.rnp'), rtPiImage(WC).img);
// What came to pi's s later (the camera's growth, a base's fixes and floor): only a program that reads one of them has
// them, behind the show values' whole room; the others stay as an older Pi takes them.
{ const M = rtCompile({ ...piProject, files: { ...piProject.files, pi: `function pi(st, s, knobs, dt) {
  let z = -1, x = s.fc.show.${piProject.panel.show[1]};
  if (s.zoom != null) z = s.zoom;
  if (s.fix != null) x += 10 * s.fix.x + s.fix.sure;
  if (s.tile != null) x += 100 * s.tile.z;
  return { out: [z, x], show: { n: 1 }, panic: 0 };\n}` } });
  CHECK(!M.errors.length && tsize(M.pi.P.fns.pi.args[1].t) === RT_PI_S_BASE + RT_SHOW_MAX + RT_PI_S_MORE, `a pi that reads s.zoom, s.fix or s.tile: ${M.errors.length ? JSON.stringify(M.errors) : tsize(M.pi.P.fns.pi.args[1].t) + ' floats'}`);
  if (!M.errors.length) fs.writeFileSync(path.join(outDir, 'rt_pi_more.rnp'), rtPiImage(M).img); }
{ const M = rtCompile({ ...piProject, files: { ...piProject.files, pi: `function pi(st, s, knobs, dt) {
  let a = -1, b = 0;
  if (s.near != null) { a = s.near.age + 10 * s.near.free[3] + 100 * s.near.solid[15]; b = s.near.nearest + 10 * s.near.body + 100 * s.near.way + 1000 * s.near.left; }
  return { out: [a, b], show: { n: 1 }, panic: 0 };\n}` } });
  CHECK(!M.errors.length && tsize(M.pi.P.fns.pi.args[1].t) === RT_PI_S_BASE + RT_SHOW_MAX + RT_PI_S_MORE + RT_PI_S_NEAR, `a pi that reads s.near: ${M.errors.length ? JSON.stringify(M.errors) : tsize(M.pi.P.fns.pi.args[1].t) + ' floats'}`);
  if (!M.errors.length) fs.writeFileSync(path.join(outDir, 'rt_pi_near.rnp'), rtPiImage(M).img); }
// A Pi program near its most code (RT_PI_CODE_MAX): its image is bigger than a dfb_pi from before took (64 KB) and fits
// the 256 KB it takes now (RT_PI_IMG_MAX, lab_tap.h LAB_IMG_MAX), self-test and all; runner/pi/test_rt_lab.c sends it
// through dfb_pi. Same panel as rt_pi.rnp (lean, aux), so the same layout loads it.
const bigPi = n => { const L = []; for (let i = 0; i < n; i++) L.push(`  ${'abcd'[i % 4]} = ${'abcd'[i % 4]} * ${(0.9 + (i % 7) * 0.01).toFixed(2)} + s.fc.show.u * ${(0.01 * (1 + i % 5)).toFixed(2)};`);
  return { ...piProject, files: { ...piProject.files, pi: `function pi(st, s, knobs, dt) {\n  let a = 0, b = 0, c = 0, d = 0;\n${L.join('\n')}\n  return { out: [knobs.throttle, (a + b + c + d) * 0], show: { n: 1 }, panic: 0 };\n}` } }; };
// (about 4 bytes a word here: at its most code it is just over what an older dfb_pi took; a program with more
// constants, as a flight program has, passes 64 KB sooner)
const BPC = rtCompile(bigPi(Math.floor((RT_PI_CODE_MAX - 80) / 15))), bpim = BPC.pi && rtPiImage(BPC);
CHECK(!BPC.errors.length && BPC.pi.P.code.length > RT_PI_CODE_MAX - 400 && BPC.pi.P.code.length <= RT_PI_CODE_MAX && bpim.bytes > 64 * 1024 && !bpim.tooBig,
  `a Pi program of ${BPC.pi ? BPC.pi.P.code.length : '?'} words (it takes ${RT_PI_CODE_MAX}) makes a ${bpim ? bpim.bytes : '?'}-byte image: over 64 KB, within ${RT_PI_IMG_MAX} (${bpim ? bpim.tests : '?'} self-test): ` + JSON.stringify(BPC.errors[0] || ''));
fs.writeFileSync(path.join(outDir, 'rt_pi_big.rnp'), bpim.img);
// a Pi whose dfb_pi takes less (its hello reply says how much): the pages won't send it
CHECK(/takes 65,536: update the Pi.s software/.test(rtPiCapWhy(bpim, 65536)) && rtPiCapWhy(bpim, RT_PI_IMG_MAX) === '' && rtPiCapWhy(bpim, 0) === ''
  && /words, and the Pi.s software takes 16,384: update/.test(rtPiCapWhy({ bytes: 70000, words: 16385 }, 128 * 1024)) && rtPiCapWhy({ bytes: 70000, words: 16384 }, 128 * 1024) === '',
  'an image bigger than an older dfb_pi takes is refused before it goes, with what to do: ' + rtPiCapWhy(bpim, 65536));
let tooMany = ''; try { rtPanel({ knobs: Array.from({ length: 33 }, (_, i) => ({ name: 'x' + i, from: 'pi' })) }); } catch (e) { tooMany = e.message; }
CHECK(/at most 32/.test(tooMany), 'a panel with 33 knobs from the Pi is refused: ' + tooMany);
const badPi = rtCompile({ ...piProject, files: { ...piProject.files, pi: 'function pi(st, s, knobs, dt) { return { out: [s.nope], show: { n: 0 }, panic: 0 }; }' } });
CHECK(badPi.errors.length && badPi.errors[0].file === "pi", "an error in pi says pi: " + JSON.stringify(badPi.errors[0]));
let thrown = ''; try { rtPanel({ knobs: [{ name: 'x', from: 'ground' }] }); } catch (e) { thrown = e.message; }
CHECK(/from is "ide"/.test(thrown), 'a knob from somewhere else: ' + thrown);
// How big a program can be (docs/fc-runtime.md): a ~6000-word tick fits an S3's runtime (the largest size) but not an
// older firmware's; the size each board says in its status line (flight.c rt_status) is read back; rt_big.rnp is for
// runner/fc/test_rt.c, which loads it into a runtime of each size.
const bigTick = n => {
  const lines = []; for (let i = 0; i < n; i++) lines.push(`  ${'abcd'[i % 4]} = ${'abcd'[i % 4]} * ${(0.9 + (i % 7) * 0.01).toFixed(2)} + s.gyro[${i % 3}] * ${(0.01 * (1 + i % 5)).toFixed(2)};`);
  return { panel: { knobs: [{ name: 'arm', kind: 'switch' }], show: ['a'] }, constants: {},
    files: { tick: `function tick(st, s, knobs, dt) {\n  let a = 0, b = 0, c = 0, d = 0;\n${lines.join('\n')}\n  const u = 1000 + a + b + c + d;\n  return { out: [u, u, u, u], show: { a: a }, panic: 0 };\n}` } };
};
const BIG = rtCompile(bigTick(400));
CHECK(!BIG.errors.length, 'a 400-line tick compiles: ' + JSON.stringify(BIG.errors[0] || ''));
const bim = rtImage(BIG), bw = BIG.P.code.length;
CHECK(bw >= 6000 && bw <= RT_CODE_MAX && !bim.tooBig, `it is ${bw} words of steps (an S3 takes ${RT_CODE_MAX}), a ${bim.bytes}-byte image (${RT_IMG_MAX}), ${bim.steps} steps at most a tick`);
CHECK(rtTooBig(BIG, bim, RT_SIZES[0]) === '', 'it fits the largest size (an ESP32-S3\'s)');
CHECK(/6\d{3} words of steps \(it takes 5120\)/.test(rtTooBig(BIG, bim, RT_SIZES[2])), 'too big for the middle size: ' + rtTooBig(BIG, bim, RT_SIZES[2]));
const old = rtTooBig(BIG, bim, null);
CHECK(/it takes 3072/.test(old) && /firmware is older/.test(old) && /a \d+-byte image \(it takes 16384\)/.test(old), 'a board that hasn\'t said its size is taken as an older firmware: ' + old);
CHECK(rtTooBig(C, im, null) === '', 'the small program fits an older firmware too');
fs.writeFileSync(path.join(outDir, 'rt_big.rnp'), bim.img);
// at each size's word limit, its image fits that size's (an image is ~4-5 bytes a word)
for (const z of RT_SIZES) {
  const n = Math.floor((z.code - 70) / 15), Z = rtCompile(bigTick(n)), zi = rtImage(Z);
  CHECK(!Z.errors.length && Z.P.code.length <= z.code && Z.P.code.length > z.code - 30 && zi.bytes <= z.img,
    `a program at ${z.code} words: ${Z.P.code.length} words, a ${zi.bytes}-byte image (it takes ${z.img})`);
}
const said = 'runtime size: 8192 words of steps, 2048 numbers of memory, 40960-byte images; 64 knobs; esp32s3, PSRAM 0 KB';
CHECK(JSON.stringify(rtSizeFrom(said)) === JSON.stringify({ ...RT_SIZES[0], drivers: 0, driverArena: 0, motors: 0, motorArena: 0 }), 'the size from the status line (a firmware without drivers in code): ' + JSON.stringify(rtSizeFrom(said)));
CHECK(rtSizeFrom(said + '; drivers 12288-byte images, 4096 numbers').drivers === 12288, 'one that runs them: their size');
{ // one that runs motors' drivers says their size too; what a program goes with (rtPacked), and what stops it
  const z = rtSizeFrom(said + '; drivers 12288-byte images, 4096 numbers; motors 16384-byte images, 4096 numbers'), before = { ...z, motors: 0 }; CHECK(z.motors === 16384 && z.motorArena === 4096 && z.drivers === 12288, 'motors\' drivers: their size');
  const none = { img: null, errors: [] }, D = { img: new Uint8Array(20), errors: [] }, img = im.img, off = rtCompile({ panel: { knobs: [{ name: 'arm', kind: 'switch' }], show: ['a'] }, constants: {}, files: { tick: 'function tick(st, s, knobs, dt) {\n  return { out: [OFF, OFF, OFF, OFF], show: { a: 0 }, panic: 0 };\n}' } });
  CHECK(rtPacked(C, img, none, none, z).up === img && rtPacked(C, img, none, none, z).why === '', 'a program alone');
  { const P = rtPacked(C, img, D, D, z); CHECK(P.why === '' && P.up.length === img.length + 2 * 28 && P.up[img.length + 20] === 20, 'with both kinds of drivers: each has its size and its mark after it'); }
  CHECK(/^driver of Hip: no$/.test(rtPacked(C, img, none, { img: null, errors: [{ file: 'driver of Hip', reason: 'no' }] }, z).why), 'drivers that don\'t compile');
  CHECK(/motors on a bus, and this ESP32's firmware is older/.test(rtPacked(C, img, none, D, before).why) && /motors on a bus/.test(rtPacked(C, img, none, D, null).why), 'a firmware from before them');
  CHECK(!off.errors.length && /lets a motor go \(OFF\)/.test(rtPacked(off, rtImage(off).img, none, none, before).why) && rtPacked(off, rtImage(off).img, none, none, z).why === '' && rtPacked(C, img, none, none, before).why === '', 'OFF: only on one that knows it: ' + (off.errors[0]?.reason || rtPacked(off, rtImage(off).img, none, none, before).why));
  CHECK(/too big/.test(rtPacked(BIG, bim.img, none, none, null).why) && rtPacked(BIG, bim.img, none, none, null, true).why === '', 'a size it hasn\'t said: the smallest, or its own answer decides');
}
const said0 = 'runtime size: 7168 words of steps, 2048 numbers of memory, 40960-byte images; esp32s3, PSRAM 0 KB';
CHECK(rtSizeFrom(said0).knobs === 32, 'a firmware that doesn\'t say its knobs: 32');
// Knobs: up to 64 (rt_core.h RT_KNOB_MAX); a firmware that doesn't say its count takes 32. rt_knobs60.rnp: tick shows
// its last knob (runner/fc/test_rt.c sends it 60).
const many = n => ({ panel: { knobs: Array.from({ length: n }, (_, i) => ({ name: 'k' + i, kind: 'slider', min: -100, max: 100 })), show: ['last'] },
  constants: {}, files: { tick: `function tick(st, s, knobs, dt) {\n  return { out: [1000, 1000, 1000, 1000], show: { last: knobs.k${n - 1} }, panic: 0 };\n}` } });
const K60 = rtCompile(many(60)), k60 = rtImage(K60);
CHECK(!K60.errors.length && rtTooBig(K60, k60, RT_SIZES[0]) === '', '60 knobs: they compile, and a board that says 64 takes them');
const k60old = rtTooBig(K60, k60, rtSizeFrom(said0)), k60none = rtTooBig(K60, k60, null);
CHECK(/60 knobs \(it takes 32\)/.test(k60old) && /new firmware for up to 64 knobs/.test(k60old) && /60 knobs \(it takes 32\)/.test(k60none),
  'one that says 32, or nothing: refused, and it says to flash the new firmware: ' + k60old);
let over = ''; try { rtCompile(many(65)); } catch (e) { over = e.message; }
const K65 = over ? null : rtCompile(many(65));
CHECK(over || (K65.errors[0] && /65 knobs/.test(K65.errors[0].reason)), '65 knobs: refused ' + (over || JSON.stringify(K65.errors[0])));
fs.writeFileSync(path.join(outDir, 'rt_knobs60.rnp'), k60.img);
CHECK(rtSizeFrom('runtime: PANIC; a program runs; why; step 1, tick 3 steps, loop 9 us') === null, 'any other line: none');
// an empty panel and the smallest tick
const tiny = rtCompile({ panel: {}, constants: {}, files: { tick: 'function tick(st, s, knobs, dt) { return { out: [], show: {}, panic: 0 }; }' } });
CHECK(tiny.errors.length === 0, 'the smallest tick compiles: ' + JSON.stringify(tiny.errors));
// OFF lets an output go, and only tick has it (runner/fc/test_rt.c: what each output gets when it goes, and on a stop)
{ const tick = 'function tick(st, s, knobs, dt) {\n  const v = knobs.off > 0 ? OFF : knobs.v;\n  return { out: [v, v, v, v, v], show: {}, panic: 0 };\n}\n', panel = JSON.stringify({ knobs: [{ name: 'off', kind: 'switch' }, { name: 'v', kind: 'slider', min: 0, max: 3000, value: 1500 }], show: [] });
  const O = rtCompile({ files: { tick }, panel, constants: '{}' }); CHECK(!O.errors.length, 'a program that lets go: ' + JSON.stringify(O.errors)); fs.writeFileSync(path.join(outDir, 'rt_off.rnp'), rtImage(O).img);
  const own = rtCompile({ files: { tick, OFF: 'function OFF(x) { return x; }' }, panel, constants: '{}' }); CHECK(/OFF is taken/.test(own.errors[0]?.reason || ''), 'OFF is the runtime\'s: ' + own.errors[0]?.reason); }
fs.writeFileSync(path.join(outDir, 'rt_tiny.rnp'), rtImage(tiny).img);   // (runner/fc/test_rt.c loads it: nothing for its self-test to put in for the knobs)

// Tags: where LiftLab shows each knob and constant, and what it is. Every program LiftLab ships has each one under one tag
for (const name of ['flight-pi', 'position-hold-pi', 'position-hold']) {
  const pr = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', name + '.json'), 'utf8')), P = rtPanel(pr.panel), K = JSON.parse(pr.constants), G = rtTagged(P, K), names = new Set(P.tags.map(t => t.name));
  const loose = [...P.knobs.filter(k => !names.has(k.tag)).map(k => k.name), ...Object.keys(K).filter(n => P.tags.filter(t => t.constants[n]).length !== 1)], gone = P.tags.flatMap(t => Object.keys(t.constants)).filter(n => !Object.hasOwn(K, n));
  CHECK(!loose.length && !gone.length, `${name}: every knob and constant has one tag, and no tag names one that isn't there: ${JSON.stringify([loose, gone])}`);
  CHECK(G.flatMap(g => g.knobs).length === P.knobs.length && G.flatMap(g => g.constants).length === Object.keys(K).length, `${name}: the groups hold each once`);
}
const flightPr = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json'), 'utf8'));
// A slider kept where it stands is only where the program starts it: the drone's image is the same, so nothing is sent
const kept = rtEditValues(flightPr, { knobs: { kp: 1.05, notchHz: 183 } }), imgOf = p => Buffer.from(rtImage(rtCompile(p)).img), setC = rtEditValues(flightPr, { constants: { landSlow: 0.25 } });
CHECK(JSON.parse(kept.panel).knobs.find(k => k.name === 'kp').value === 1.05 && imgOf(kept).equals(imgOf(flightPr)), 'a kept slider changes the panel, not the image');
CHECK(JSON.parse(setC.constants).landSlow === 0.25 && setC.panel === flightPr.panel && rtEditValues(flightPr, { constants: { landSlow: JSON.parse(flightPr.constants).landSlow, nothing: 1 } }) === null, 'a constant set; the same value, or one it doesn\'t have: no change');
// Reset: a constant that became a slider hands its value on; a project's own tags stay
const oldC = { ...JSON.parse(flightPr.constants), gyroHz: 110 }, oldP = JSON.parse(flightPr.panel); oldP.knobs = oldP.knobs.filter(k => k.name !== 'gyroHz'); delete oldP.tags;
const upd = rtResetProject({ ...flightPr, constants: JSON.stringify(oldC), panel: JSON.stringify(oldP) }, flightPr).project;
CHECK(JSON.parse(upd.panel).knobs.find(k => k.name === 'gyroHz').value === 110 && !Object.hasOwn(JSON.parse(upd.constants), 'gyroHz') && JSON.parse(upd.panel).tags.length > 10, 'Reset: the gyro filter\'s constant goes on as its slider, and the tags come');
for (const name of ['position-hold-pi', 'position-hold', 'flight-pi']) {   // (their self-tests run with the knobs)
  const pr = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', name + '.json'), 'utf8')), all = JSON.parse(pr.panel).knobs.filter(k => k.from !== 'pi' && (k.kind === 'slider' || k.keep));
  const to = rtEditValues(pr, { knobs: Object.fromEntries(all.map(k => [k.name, k.kind === 'slider' ? k.min : 1 - k.value])) });
  CHECK(imgOf(to).equals(imgOf(pr)), `${name}: wherever its ${all.length} sliders start, it is the same program for the drone`);
}
let badTag = ''; try { rtPanel({ knobs: [{ name: 'a', kind: 'slider', filter: 'nope' }] }); } catch (e) { badTag = e.message; } CHECK(/filter/.test(badTag), 'a filter role that isn\'t one: refused ' + badTag);
CHECK(rtTagged(rtPanel({ knobs: [{ name: 'a', kind: 'slider' }] }), { b: 1 }).map(g => [g.tab, g.knobs.length, g.constants.length]).flat().filter(x => x === 1).length === 2, 'without tags: the knob and the constant are still shown');
// A program without tags is grouped by LiftLab's for the same names: each knob and constant once, under the same tag; names of one's own stay loose
rtTagsKnow(DEFAULTS.programs.map(p => p.project.panel), DEFAULTS.oldTags);
{
  const P = JSON.parse(flightPr.panel), K = { ...JSON.parse(flightPr.constants), rangeGate: 0.3, stickSpeed: 0.5, mine: 1 }, shape = G => JSON.stringify(G.map(g => [g.name, g.tab, g.knobs.map(k => k.name)]));
  const with0 = rtTagged(rtPanel(flightPr.panel), JSON.parse(flightPr.constants)); delete P.tags; for (const k of P.knobs) delete k.tag; P.knobs.push({ name: 'own', kind: 'slider' });
  const G = rtTagged(rtPanel(P), K), of = n => G.find(g => g.constants.some(c => c.name === n))?.name;
  CHECK(shape(G.filter(g => !['Other controls', 'Not tagged'].includes(g.name))) === shape(with0), 'without tags: the flight program is grouped as with them');
  CHECK(of('rangeGate') === 'Height sensing' && of('stickSpeed') === 'Stick strength' && of('mine') === 'Not tagged' && G.find(g => g.name === 'Other controls').knobs[0].name === 'own', 'an older version\'s names too; one\'s own stay apart');
}
// A recording is log lines with a name, a rate, the first sample's number and the samples
const smp = rtSamples([{ label: 'samples gyro' }, { value: 999.99994 }, { value: 50 }, { value: [1, 2, 3] }]);
CHECK(smp.name === 'gyro' && smp.rate === 1000 && smp.first === 50 && smp.values.length === 3 && rtSamples([{ label: 'roll' }, { value: 1 }]) === null, 'a recording\'s line, and one that isn\'t');

// A slider that starts over every time (keep false: a manual throttle): Stop puts it back, a setting slider stays
{
  const P = rtPanel({ knobs: [{ name: 'throttle', kind: 'slider', min: 0, max: 1, step: 0.01, value: 0, keep: false }, { name: 'gain', kind: 'slider', min: 0, max: 2, value: 1 },
    { name: 'mode', kind: 'switch', value: 1, keep: true }, { name: 'arm', kind: 'switch' }] });
  const k = rtSafeKnobs(P, { throttle: 0.6, gain: 1.7, mode: 1, arm: 1 });
  CHECK(P.knobs[0].keep === false && k.throttle === 0 && k.gain === 1.7 && k.mode === 1 && k.arm === 0, 'Stop: keep false back to its value, a gain stays, a kept switch stays, Arm off');
  let said = ''; try { rtPanel({ knobs: [{ name: 'go', kind: 'button', keep: false }] }); } catch (e) { said = e.message; }
  CHECK(/keep is true or false/.test(said), 'keep on a button is refused');
}

// Which computer runs each function: what tick calls (and what that calls) the ESP32, what pi calls the Pi
{
  const on = rtRunsOn({ tick: 'function tick() { return a(1); }', pi: 'function pi() { b(); // c()\n return shared(); }',
    a: 'function a(x) { return shared(x) + aa(x); }', aa: 'function aa(x) { return x; }', b: 'function b() { return 0; }',
    shared: 'function shared(x) { return x; }', c: 'function c() { return 0; }', lone: 'function lone() { return lone2(); }', lone2: 'function lone2() { return 0; }' });
  const w = k => on[k].esp ? (on[k].pi ? 'both' : 'esp') : on[k].pi ? 'pi' : 'none';
  CHECK(['a', 'aa', 'b', 'shared', 'c', 'lone', 'lone2'].map(w).join() === 'esp,esp,pi,both,none,none,none', 'runs on: through calls, both, a comment\'s call is none, one only another uncalled calls is none');
  const fp = rtRunsOn(DEFAULTS.programs.find(p => p.id === 'flight-pi').project.files);
  CHECK(fp.stabilize.esp && !fp.stabilize.pi && fp.climb.pi && !fp.climb.esp && fp.attitude.esp, 'the flight program: stabilize on the ESP32, climb on the Pi');
}

console.log(fails ? `${fails} FAILED` : 'runtime programs: ok');
process.exit(fails ? 1 : 0);
