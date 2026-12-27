'use strict';
// The design's software (docs/fc-runtime.md): what its flight controller runs, the same in the simulator as on the
// drone. 'runtime': a program of your own (an FC lab project: tick, its functions, the panel, the constants), run by
// the runtime's own C (runner/fc/rt_core.c, built into board.wasm), on the sensors as the ESP32 gives them (the IMU in
// its chip's axes, the camera's flow as the Pi relays it), its pulses through the ESCs as the wiring sets them up.
// Every design has one (designProgram, for one that came without).
// A project with a Pi program (pi: docs/fc-runtime.md, Two computers) runs it too, at its panel's pi.hz, as the Pi
// would (runner/pi/pi_rt.h): the camera's flow, the flight controller's telemetry; its values go into the knobs.
// Needs js/rt-program.js (and the rn-* compiler) loaded first; the simulator's boards (boards.js) call rtStartBoard
// and runtimeStep.

const softwareOf = () => cfg.software || null;
const runtimeOn = () => !!(cfg.software && cfg.software.kind === 'runtime');
function fixSoftware(s) {
  if (!s || s.kind !== 'runtime' || !s.project || !s.project.files || typeof s.project.files.tick !== 'string') return null;
  const p = s.project, txt = v => typeof v === 'string' ? v : JSON.stringify(v || {}, null, 2);
  const files = {}; for (const [k, v] of Object.entries(p.files)) if (typeof v === 'string' && /^[A-Za-z_$][\w$]*$/.test(k)) files[k] = v;
  return { kind: 'runtime', project: { files, panel: txt(p.panel), constants: txt(p.constants) } };
}
// The design takes this project as its software (from the IDE, a file, a preset); null: none.
// later: connected to the real drone (the simulator waits behind it), so it starts again with the program at the
// disconnect (swResetLater, drone-link.js), not now.
let swResetLater = false;
// The design's settings a program's constants can be (rt-program.js RT_DESIGN): the ESCs' pulses, and the pack's volts
// to land at. {} with no flight controller.
function designValues() {
  const b = typeof computers === 'function' ? computers().boards.find(x => x.tasks.includes('core')) : null; if (!b) return {};
  const bus = hardwareBus(computers(), b), B = typeof battCfg === 'function' ? battCfg() : null;
  return { 'esc.stop': bus.escStop > 0 ? bus.escStop : bus.escMin, 'esc.min': bus.escMin, 'esc.max': bus.escMax, ...(B ? { 'battery.low': Math.round((B.low ?? packType(B).cell.low) * B.cells * 100) / 100 } : {}), ...designMixer(b), ...designUnits(b), ...designWheels(b), ...designLegs(b) };
}
// What each output sends for 0 and for one unit more, as people set it (motorFace; rt-program.js rtStarterMoves): a servo's
// middle pulse and a degree's.
function designUnits(b) {
  const chs = runtimeChannels(b), r5 = v => +v.toPrecision(6);
  return chs.length ? { 'out.zero': chs.map(ch => r5(ch.j ? ch.face.zero : ch.safe)), 'out.unit': chs.map(ch => ch.j ? r5(ch.face.per) : 0) } : {};
}
// The mixer, from where the design's motors sit, which way they push and turn, and what its servos tilt (rtMixer)
const MIX_TILT = 0.35;   // [rad] a servo's full deflection for steering, at most
function designMixer(b) {
  const chs = runtimeChannels(b); if (!chs.length) return {};
  const motors = actuators(), M = massProps('truth'), lift = motors.reduce((s, c) => s + c.tmax * Math.max(0, rotorNow(c, restAngle).d[2]), 0);
  if (!(lift > 0)) return {};
  const hover = Math.min(1, M.m * G / lift), at = (c, ang) => { const n = rotorNow(c, ang), w = wrenchCol(n.p, n.d, spinOf(c), kappaOf(c), M.c); return [w[2], w[3], w[4], w[5]]; };
  const mix = rtMixer(chs.map(ch => {
    if (!ch.j) return { f: at(ch.c, restAngle).map(x => x * ch.c.tmax), bend: curveHat(ch.c) };
    if (ch.turns !== 'range') return { f: [0, 0, 0, 0], servo: { mid: ch.face.zero, span: 0 } };   // (a wheel steers no propeller)
    const most = Math.min(MIX_TILT, ch.face.hi * D2R), side = s => motors.map(c => at(c, j => restAngle(j) + (j === ch.j ? s * most : 0)).map(x => x * c.tmax * hover));
    const up = side(1), dn = side(-1);
    return { f: [0, 1, 2, 3].map(k => up.reduce((s, w, i) => s + (w[k] - dn[i][k]) / 2, 0)), servo: { mid: ch.face.zero, span: ch.unit === 'µs' ? Math.round(most * R2D * ch.face.per) : +most.toFixed(4) } };
  }), M.m * G, [M.J[0], M.J[4]]);
  return mix || {};
}
// What the design takes from a program put into it (rtToDesign). A battery limit no pack of this one's cells has (a
// program made for another pack) isn't: the design's stays, and the program gets it. 0: none.
function designGiven(project) {
  const take = rtToDesign(project, softwareOf()?.project, designValues()), low = take['battery.low'] / battCfg().cells, cell = battType().cell;
  if (low && (low < cell.flat * 2 / 3 || low > cell.full + 0.1)) delete take['battery.low'];
  return take;
}
// The design takes these (designGiven)
function designTakes(vals) {
  if (!Object.keys(vals).length) return;
  if (Array.isArray(vals['mix.yaw'])) {   // (the way its motors turn, from a program that flew)
    const b0 = computers().boards.find(x => x.tasks.includes('core')), now = b0 && designMixer(b0)['mix.yaw'];
    if (now) runtimeChannels(b0).forEach((ch, i) => { if (ch.c && now[i] * vals['mix.yaw'][i] < 0) ch.c.spin = -ch.c.spin; });
  }
  if ('battery.low' in vals) { const B = battCfg(); B.low = Math.max(0, Math.round(vals['battery.low'] / B.cells * 1e4) / 1e4); if (typeof renderBattery === 'function') renderBattery(); }
  const esc = Object.entries({ 'esc.stop': 'escStop', 'esc.min': 'escMin', 'esc.max': 'escMax' }).filter(([k]) => k in vals); if (!esc.length) return;
  const C = JSON.parse(JSON.stringify(computers())), b = C.boards.find(x => x.tasks.includes('core')); if (!b) return;
  C.wiring ||= { parts: {}, boards: {} }; C.wiring.boards ||= {}; const W = C.wiring.boards[b.id] = { ...C.wiring.boards[b.id] };
  for (const [k, f] of esc) W[f] = Math.round(vals[k]);
  if (W.escStop != null && W.escStop === (W.escMin ?? hardwareBus(C, b).escMin)) W.escStop = 0;   // (stopped at the start pulse: no stop pulse of its own)
  cfg.computers = fixComputers(C);
  if (typeof renderComputers === 'function') setTimeout(() => renderComputers(true));
}
// The design's setting changed: its program has it too, and the FC lab's copy of it. On every save (ui.js), before it.
// Its parts changed: a design with no program yet, or with the starter LiftLab wrote it and nobody has touched, gets the
// one its motors need now; so does one that has LiftLab's program for flying, untouched, and drives, or the other way round.
let swFollowing = false;
function swFollowDesign() {
  const pr = softwareOf()?.project; if (swFollowing || (typeof undo !== 'undefined' && undo.restoring)) return;
  const own = p => rtStarterUntouched(p) || swOtherKind(p);
  if (!pr || own(pr)) {
    const now = designProgram()?.project; if (pr ? now && dlKey(now) === dlKey(pr) : !now) return;
    swFollowing = true;
    try { if (pr && now) swEditProgram(p => own(p) ? now : null, 'the design\'s motors', { stay: true }); else setSoftware(now || null, 'software', typeof droneOn === 'function' && droneOn()); } finally { swFollowing = false; }
    return;
  }
  const vals = designValues(); if (rtFromDesign(pr, vals) === pr) return;
  swFollowing = true;
  try { swEditProgram(p => { const n = rtFromDesign(p, vals); return n === p ? null : n; }, 'the design\'s settings', { stay: true }); } finally { swFollowing = false; }
}
function setSoftware(project, why, later) {
  if (project && !swFollowing) {   // (its linked constants and the design's settings: one value each)
    designTakes(designGiven(project));
    project = rtFromDesign(project, designValues());
  }
  cfg.software = project ? fixSoftware({ kind: 'runtime', project }) : null;
  if (typeof save === 'function') save();
  if (later) { swResetLater = true; return; }
  swResetLater = false;
  if (typeof resetSim === 'function') resetSim(); else if (typeof boardsStart === 'function') boardsStart();
}
// An edit of the program wherever it is: the design, the FC lab's edits of it (they keep their own copy, and the design
// they started from) and the drone's. edit: project → the project changed, or null for nothing to change. Returns
// { design: changed there, next: the design's program now, drone: '' no drone, 'same' it has it already, 'unknown' its
// program isn't known here, 'other' it runs another than the design, 'sent' on its way, or why it couldn't go }.
// keepOnly: an edit that changes nothing the drone computes (a slider's starting value) isn't sent; if it would have to
// be, the drone is left as it is ('send'). stay: only the design and the lab, whatever the drone runs.
function swEditProgram(edit, why, { lab = null, keepOnly = false, stay = false } = {}) {
  const old = softwareOf()?.project, changed = old ? edit(old) : null, next = changed ? { files: { ...changed.files }, panel: changed.panel, constants: changed.constants } : old;
  const on = typeof droneOn === 'function' && droneOn(), drone = on ? DL.prog : null, sameAsDesign = !!drone && !!old && drone.key === dlKey(old);
  const id = typeof liftlabLab !== 'undefined' ? liftlabLab.selectedId() : null;
  if (id) try {
    const K = `fcide.ll.${id}.`, pr = JSON.parse(localStorage.getItem(K + 'project') || 'null');
    if (pr) { const p = edit(pr) || pr; if (lab) lab(p); localStorage.setItem(K + 'project', JSON.stringify(p)); }
    if (changed && localStorage.getItem(K + 'base') === JSON.stringify(dlKey(old))) localStorage.setItem(K + 'base', JSON.stringify(dlKey(next)));
  } catch (e) {}
  if (changed) setSoftware(next, 'software', on || keepOnly);
  const out = { design: !!changed, next, drone: '' };
  if (!on || stay) return out;
  if (!drone) return { ...out, drone: 'unknown' };
  const snap = edit(drone.snap); if (!snap) return { ...out, drone: 'same' };
  if (keepOnly) {   // (the same image: the drone needn't hear of it, its program here is just called by its new name)
    const prog = dlProgFrom(snap); if (!prog || prog.id !== drone.id) return { ...out, drone: 'send' };
    DL.prog = prog; if (DL.rt) { DL.rt.C = prog.C; DL.rt.files = prog.snap.files; }
    try { localStorage.setItem('fcide.sent', JSON.stringify(prog.snap)); } catch (e) {}
    if (typeof LAB !== 'undefined') LAB.frame?.contentWindow?.fcIde?.droneIs?.();
    return { ...out, drone: 'same' };
  }
  if (!sameAsDesign) return { ...out, drone: 'other' };   // (a program sent becomes the design's: only when it is the design's already)
  return { ...out, drone: dlSendProgram({ ...snap, files: { ...snap.files } }, why) || 'sent' };
}
function swResetNow() { if (!swResetLater) return; swResetLater = false; if (typeof resetSim === 'function') resetSim(); else if (typeof boardsStart === 'function') boardsStart(); }

// The design's starter (rt-program.js rtStarterFor): the sticks to its motors through a mixer from where they sit,
// which way they push and spin (their rest pose), their outputs as wired. With no propeller (an arm, a walker), a
// slider for each joint (rtStarterMoves). null: no motor on the flight controller at all. The person writes the rest
// in the FC lab.
function designStarter() {
  const coreB = computers().boards.find(b => b.tasks.includes('core')); if (!coreB) return null;
  const chs = runtimeChannels(coreB), nameOf = j => j.name || 'Servo ' + j.id;
  if (!chs.some(ch => ch.c)) {
    const dev = new Map(designDevices().map(d => [d.c, d.name]));
    const p = rtStarterMoves(chs.map(({ j, face, turns }) => ({ name: nameOf(j), ...face, lo: +face.lo.toFixed(2), hi: +face.hi.toFixed(2), turns, dev: dev.get(j) || null })));
    return p ? fixSoftware({ kind: 'runtime', project: p }) : null;
  }
  const outs = chs.map(ch => {
    if (ch.j) return { kind: 'servo', name: nameOf(ch.j), center: ch.face.zero };
    const P = rotorNow(ch.c, restAngle);
    return { kind: ch.kind, name: ch.c.name || 'M' + ch.c.id, pos: P.p, dir: P.d, spin: spinOf(ch.c), stop: ch.safe,
      lo: ch.kind === 'esc' ? ch.min : 0, hi: ch.kind === 'esc' ? ch.max : ch.hi };
  });
  const p = rtStarterFor(outs);
  return p ? fixSoftware({ kind: 'runtime', project: p }) : null;
}

// The program a new design starts with, LiftLab's own (defaults/index.json): the one that flies ("design"), or for wheels
// that motors turn, and no propeller, the one that drives ("drive"). Its mixer, wheels, pulses and battery limit are the
// design's. With neither, its starter; null with no motor on the flight controller.
const shippedFor = b => runtimeChannels(b).some(ch => ch.c) ? LL_DEFAULTS.program : robotDrives() && drivenWheels(b).some(Boolean) ? LL_DEFAULTS.driving : null;
function designProgram() {
  const coreB = computers().boards.find(b => b.tasks.includes('core')); if (!coreB) return null;
  const P = shippedFor(coreB); return P ? fixSoftware({ kind: 'runtime', project: rtFromDesign(P, designValues()) }) : designStarter();
}
// The program a shipped layout starts with: the one it names ("program" in its file), or what its parts call for
function layoutProgram(key) {
  const P = LL_DEFAULTS.layoutPrograms[LL_DEFAULTS.layouts[key]?.program];
  return P ? fixSoftware({ kind: 'runtime', project: rtFromDesign(P, designValues()) }) : designProgram();
}
// Whether a design has LiftLab's program for the other kind of robot, as it came (but for what is the design's in it): one
// that flies, and it drives now, or the other way round
function swOtherKind(pr) {
  const panel = p => { const P = JSON.parse(rtText(p.panel) || '{}'); return JSON.stringify({ ...P, knobs: (P.knobs || []).map(k => k.test === 'motor' ? { ...k, max: 0 } : k) }); };
  const same = P => { const n = Object.keys(P.files), C = rtConsts(P), D = rtConsts(pr), L = rtDesignLinks(P);
    return n.length === Object.keys(pr.files).length && n.every(f => pr.files[f] === P.files[f]) && Object.keys({ ...C, ...D }).every(k => k in L || rtSame(C[k], D[k])) && panel(P) === panel(pr); };
  const has = [LL_DEFAULTS.program, LL_DEFAULTS.driving].find(same), b = has && computers().boards.find(b => b.tasks.includes('core')), want = b && shippedFor(b);
  return !!want && want !== has;
}
// The simulated drone's IMU sits as the design says, so a program that isn't calibrated yet is calibrated here. The
// drone's own copy isn't touched: it doesn't arm until someone has calibrated it.
function simCalibrated(project) {
  const C = rtConsts(project), imu = cfg.comps.find(c => c.type === 'sensor' && c.kind === 'imu');
  if (!imu || !C.levelZ || !C.levelX || Calibration.programMount(C)) return project;
  const text = Calibration.withConstants(rtText(project.constants), Calibration.levelValues(eulerR(...imu.mount))); return text ? { ...project, constants: text } : project;
}
// The simulator presses Run, Arm and, where the program has it, Take off, each once the program is ready for it (its phase:
// 0 disarmed, 2 armed and idling). Any of them pressed by hand, or Stop, ends it.
function simLaunch() {
  const R = brt.rt, fly = !!rtPilotKnob('fly'), ok = !!(R && rtPilotKnob('arm') && (!fly || (R.pi && R.C.panel.pi.show.includes('phase')))); if (ok) R.launch = { t: 0, at: 0, fly }; return ok;
}
function simLaunchStep(R, dt) {
  const L = R.launch; if (!L) return; L.t += dt; if (L.t < L.at) return;
  const phase = L.fly ? R.pi.show[R.C.panel.pi.show.indexOf('phase')] || 0 : 0, set = role => { const k = rtPilotKnob(role).k; R.knobs[k.name] = k.max; };
  if (L.t > 40) { R.launch = null; return; }
  if (L.did == null) { if (L.t < 0.3) return; runtimeCtl('run'); L.did = 'run'; L.at = L.t + 1; }
  else if (L.did === 'run') { set('arm'); L.did = 'arm'; L.at = L.t + 0.5; if (!L.fly) R.launch = null; }
  else if (L.did === 'arm' && phase === 2) { set('fly'); R.launch = null; }
}

/* ── the runtime on the flight controller's board ── */
// The flight controller's outputs in the runtime's order (flight.c, outputs.c hw_outputs_raw): the propeller motors wired
// to it, then its servos on a pulse, then its joints' other motors (bridges, buses); each with its limits, and its safe value,
// what it gets when its program stops: a number, NaN (let go) or Infinity (whatever it was sent last), as the firmware sets
// them up. A joint's: turns and unit (motorCommand), face (motorFace).
function runtimeChannels(coreB) {
  const C = computers(), bus = hardwareBus(C, coreB), period = 1e6 / (bus.escHz || 400), out = [];
  for (const c of actuators()) {
    if (wiredTo(c) !== coreB) continue;
    const brushed = propDriver(C, c) === 'brushed';
    if (brushed) { const mx = (C.wiring?.parts?.[c.id]?.maxDuty ?? 100) / 100; out.push({ c, kind: 'brushed', safe: 0, lo: 0, hi: mx }); }
    else out.push({ c, kind: 'esc', safe: bus.escStop > 0 ? bus.escStop : bus.escMin, lo: 500, hi: Math.min(2500, period - 20), min: bus.escMin, max: bus.escMax });
  }
  const drives = [];
  for (const j of joints()) {
    if (wiredTo(j) !== coreB) continue;
    const T = motorTypeOf(j), x = motorCommand(j, T), face = motorFace(j, T), pulse = T.signal === 'pulse', stop = motorStop(j, T);
    (pulse ? out : drives).push({ j, kind: pulse ? 'servo' : 'drive', unit: x.unit, turns: x.turns, face, stop, safe: stop === 'off' ? NaN : stop === 'hold' ? Infinity : x.zero, lo: pulse ? 500 : x.lo, hi: pulse ? 2500 : x.hi });
  }
  return [...out, ...drives].slice(0, RT_OUT_MAX);
}
// Its outputs for the program's reference (rt-program.js rtContext), in the runtime's order
const rtDesignOutputs = () => { const b = boardOf('core'); return !b ? [] : runtimeChannels(b).map(ch => ({ name: ch.c ? ch.c.name || 'M' + ch.c.id : ch.j.name || 'Joint ' + ch.j.id,
  ...(ch.kind === 'esc' ? { unit: 'µs', lo: Math.min(ch.safe, ch.min), hi: ch.max, zero: ch.safe } : { unit: ch.j ? ch.unit : 'duty', lo: ch.lo, hi: ch.hi, zero: ch.j ? ch.face.zero : 0 }), rest: ch.turns === 'range' ? 'its middle' : 'stopped' })); };
// Set the board up and load the design's program. 0 if it runs; else brt.err says why.
function rtStartBoard(w, coreB) {
  const sw = softwareOf(), C = rtCompile(simCalibrated(sw.project));
  if (C.errors.length) {
    for (const { file, line, reason } of C.errors) globalThis.liftlabConsole?.write('error', 'Simulator compiler', reason, { file, line });
    const e = C.errors[0]; brt.err = `Your program: ${e.file}${e.line ? ':' + e.line : ''} ${e.reason}`; brt.rt = null; return -1;
  }
  const im = rtImage(C);
  if (im.tooBig) { brt.err = `Your program: ${im.bytes} bytes, more than the ESP32 takes (${RT_IMG_MAX})`; globalThis.liftlabConsole?.write('error', 'Simulator', brt.err); brt.rt = null; return -1; }
  const chans = runtimeChannels(coreB), hb = (hardwareBus(computers(), coreB).rtHb ?? 0.5);
  frIn(w, chans.flatMap(ch => [ch.safe, ch.lo, ch.hi]));
  w.rt_setup(chans.length, chans.reduce((m, ch, i) => ch.j ? m | 1 << i : m, 0), hb, 1 / boardTaskHz(coreB, 'core'));
  new Uint8Array(w.memory.buffer, w.img_ptr(), im.img.length).set(im.img);
  const e = w.rt_load(im.img.length);
  if (e) { brt.err = 'Your program: ' + cstr(w, w.txt_ptr(), 200); globalThis.liftlabConsole?.write('error', 'Simulator', brt.err); brt.rt = null; return -1; }
  const knobs = Object.fromEntries(C.panel.knobs.map(k => [k.name, k.value]));
  brt.rt = { C, w, coreB, chans, files: sw.project.files, t: 0, elapsed: 0, knobs, pulses: new Set(), logs: [], whyN: -1, why: '', tel: null, imuTs: null, baroTs: null, heardT: -1e9, heard: null, cover: rtFcCoverArg(C.panel), coverT: 0 };
  if (C.pi) brt.rt.pi = { run: rtPiRunner(C), L: C.pi.layout, panic: true, stopped: 0, why: 'program started (Ready: Run uses its values)', out: C.pi.layout.sets.map(x => x.safe), show: [], next: 0, step: 0, flowT: null, press: new Set(), airT: -1e9 };
  if (typeof jobsStart === 'function') jobsStart(brt.rt);   // (the person's own jobs beside it: job-run.js)
  if (typeof syncPilotButtons === 'function') syncPilotButtons();   // (its own Hold and Home: ui.js)
  return 0;
}
const rtRead = (w, n) => Array.from(new Float32Array(w.memory.buffer, w.fr_ptr(), n));
// One loop of the runtime, at the flight controller's rate: the sensors in, its pulses out to the motors.
function runtimeStep(dt, coreB) {
  const R = brt.rt, acts = actuators();
  if (!R) { for (const c of acts) { const st = act.get(c.id); if (st) st.cmd = 0; } return; }
  R.elapsed += dt;
  if (R.elapsed + 1e-9 < 1 / boardTaskHz(coreB, 'core')) return;   // (between loops the outputs hold)
  const ldt = R.elapsed; R.elapsed = 0; R.t += ldt; simLaunchStep(R, ldt);
  const w = R.w, io = new Float32Array(w.memory.buffer, w.rtio_ptr(), 40 + RT_OUT_MAX + RT_DEV_MAX), drv = est.drv || {};
  // the IMU wired to the flight controller, in its chip's axes
  const imu = cfg.comps.find(c => c.type === 'sensor' && c.kind === 'imu' && wiredTo(c) === coreB), L = imu && sens.get(imu.id);
  const fresh = !!(L && L.latest && L.ts !== R.imuTs); if (L) R.imuTs = L.ts;
  const baro = drv.baro && drv.baroTs !== R.baroTs; if (baro) R.baroTs = drv.baroTs;
  // the camera's flow, as the Pi relays it: turned to the drone's forward and left, its range, and when it was taken
  const F = drv.flow; let flow = null;
  if (F && F.range > 0 && F.q > 0 && S.t - F.ts < 0.1) {
    const M = knownMount(F.c), rate = [M[0] * F.flow[0] + M[1] * F.flow[1], M[3] * F.flow[0] + M[4] * F.flow[1]];
    flow = [R.t - (S.t - F.ts), ...rate, ...(L && L.latest ? L.latest.gyro : [0, 0, 0]), ...(F.c.pos || [0, 0, 0]), F.range, F.q];
  }
  io.set([R.t, ...(L && L.latest ? L.latest.gyro : [0, 0, 0]), ...(L && L.latest ? L.latest.accel : [0, 0, 0]), fresh ? 1 : 0,
    drv.mag ? 1 : 0, ...(drv.mag || [0, 0, 0]), drv.baro ? 1 : 0, drv.baro ? drv.baro.alt : 0, baro ? 1 : 0, 0, 0,
    hread && hread.b && hread.b.V > 1 ? hread.b.V : 0, ldt, flow ? 1 : 0, ...(flow || new Array(11).fill(0))], 0);
  { const dv = typeof devFloats === 'function' ? devFloats(R.C.devs).slice(0, RT_DEV_MAX) : []; io[31] = dv.length; io.set(dv, 40 + RT_OUT_MAX); }   // s.dev (board_wasm.c RTIO_DEV)
  // the knobs, as the page sets them (a button is pressed for one loop)
  if (typeof pilotSticks === 'function' && !S.crashed) pilotSticks(R, ldt);   // (the pilot's keys and pads on its stick sliders)
  if (R.pulses.size && typeof pressSim === 'function') pressSim(R);
  // Without a link (linkLost, health.js) they don't come. A Pi has its last ones, and goes on with them as rtAlone says
  const lost = linkLost(), ours = R.pi && !onGround('nav'); if (lost) R.pulses.clear(); else R.heardT = R.t;
  let kv = lost && ours ? R.heard || R.C.panel.knobs.map(k => k.value) : R.C.panel.knobs.map(k => k.kind === 'button' ? (R.pulses.has(k.name) ? 1 : 0) : +(R.knobs[k.name] ?? k.value));
  const comes = !lost || (ours && rtAlone(R, kv)); if (ours) { R.heard = kv; kv = kv.slice(); }
  if (typeof jobsNow === 'function' && jobsNow(R)) jobsKnobs(R, kv);
  if (R.pi) {
    // The Pi's program runs at its own rate, not every loop: a press stays down until its next step, for both
    // programs (they take a button's rise; on the drone a press is 150 ms of the IDE's knob frames: drone-link.js)
    const P = R.pi; for (const n of R.pulses) P.press.add(n);
    if (P.press.size) R.C.panel.knobs.forEach((k, i) => { if (k.kind === 'button' && P.press.has(k.name)) kv[i] = 1; });
    const stepped = piStep(R, kv, flow, F); if (stepped) P.press.clear();
    const out = P.late ? piOverLink(P, R.t, stepped) : P.out;
    P.L.sets.forEach((x, i) => { kv[x.index] = out[i]; });
  }
  if (R.jobs) jobsStep(R, kv);
  R.pulses.clear();
  if (comes) {   // (else its runtime stops the motors after its heartbeat, unless its program copes without: its panel's cover, said again each second)
    frIn(w, kv); w.rt_knobs(kv.length, R.t);
    if (R.cover && R.t >= R.coverT && !(R.pi && R.pi.panic)) { R.coverT = R.t + 1; w.rt_ctl(7, R.cover); }
  }
  w.rt_tick();
  // what it sends: onto each motor's wire (what the motor makes of it is its type's: motor-models.js)
  R.chans.forEach((ch, i) => { const st = ch.c ? act.get(ch.c.id) : jst.get(ch.j.id); if (st) st.cmd = ch.c && S.crashed ? ch.safe : io[40 + i]; });
  R.escWhy = motorsWait(acts);   // (a motor that was sent a throttle and doesn't start: why; the drone's wouldn't, too)
  for (const c of acts) if (!R.chans.some(ch => ch.c === c)) { const st = act.get(c.id); if (st) st.cmd = 0; }   // (motors not wired to it: still)
  // what it says, and its telemetry and log lines for the page
  const wn = w.rt_why_n();
  const whyChanged = wn !== R.whyN;
  if (whyChanged) { R.whyN = wn; R.why = cstr(w, w.rt_why_ptr(), 96); }
  R.tel = rtRead(w, w.rt_tel());
  const lb = w.rt_logs();
  if (lb) { const raw = new Uint8Array(w.memory.buffer, w.rt_buf_ptr(), lb).slice(); runtimeLogs(R, raw); if (brt.tap) { brt.tap.push(raw); if (brt.tap.length > 200) brt.tap.splice(0, 100); } }   // (brt.tap: the FC lab's, while it's open)
  const flags = R.tel[2] | 0;
  brt.fcState = flags & 1 ? 0 : 1;
}
// The Pi without the page, kv the last controls it heard (pi_rt.h): it flies on while its program says it flies (the panel's pi.cover),
// with what was in the person's hand let go; else it panics after half a second. Returns whether its frames to the flight
// controller go on: then too, and for a while after its program stopped in flight, for that one to come down by itself.
const RT_PI_ALONE = { fresh: 0.15, letGo: 0.3, panic: 0.5, down: 120 };   // [s] (pi_rt.h PI_RT_*)
function rtAlone(R, kv) {
  const P = R.pi, c = P.L.cover, age = R.t - R.heardT, runs = !P.panic && !P.stopped, flies = runs && R.heardT >= 0 && !!c && c.is.includes(P.show[c.at]);
  const cover = flies && (!c.seconds || age <= c.seconds); if (flies) P.airT = R.t; else if (runs) P.airT = -1e9;
  if (cover && age > RT_PI_ALONE.letGo) for (const x of c.rest) kv[x.index] = x.value;
  if (!cover && age > RT_PI_ALONE.panic && !P.panic) { P.panic = true; P.why = 'panic: the knobs stopped coming'; P.out = P.L.sets.map(x => x.safe); }
  return R.heardT >= 0 && (age < RT_PI_ALONE.fresh || cover || R.t - P.airT < RT_PI_ALONE.down);
}
// The Pi's program, when it's due (rt_core.c fill_pi): the flow as the Pi relays it, the flight controller's last
// telemetry; what it sets, clamped, or the panel's values while it's panicked or stopped.
// One step of the Pi's program, when its turn has come: true when it came (its knobs' presses are taken)
function piStep(R, kv, flow, F) {
  const P = R.pi, L = P.L;
  if (R.t + 1e-9 < P.next) return false;
  const dt = 1 / L.hz; P.next = (P.next || R.t) + dt; P.step++;
  // (the design has this part on the ground, jobs.js: what it hears and what it says come over the link, as late as that is)
  P.late = !onGround('nav') ? 0 : linkLost() ? Infinity : groundLate(); let tel = R.tel;
  if (P.late) ({ tel, flow, F } = piHears(P, R, flow, F));
  if (P.stopped) return true;
  const fresh = flow && flow[0] !== P.flowT; if (flow) P.flowT = flow[0];
  const fl = flow ? [1, flow[1], flow[2], flow[9], flow[10], flow[6], flow[7], flow[8], R.t - flow[0], fresh ? 1 : 0] : new Array(10).fill(0);
  const fg = tel ? tel[2] | 0 : 0, nOut = tel ? tel[9] | 0 : 0, nShow = tel ? tel[10] | 0 : 0;
  const fc = tel ? [0, fg & 1 ? 1 : 0, (fg & 4) && !(fg & 3) ? 1 : 0, ...Array.from(tel.slice(12, 18))] : [1e3, 0, 0, 0, 0, 0, 0, 0, 0];
  const show = R.C.panel.show.map((_, i) => tel && i < nShow ? tel[11 + 21 + nOut + i] : 0);
  // (then how fast the picture grows, as dfb_flow has it from the same two frames, the floor this page remembers: space.js, and what is around it by the live map: near.js)
  const grew = flow && Number.isFinite(F?.zoom), zoom = grew ? F.zoom + 0.03 * randn() : 0, tile = (P.tiles ||= []).shift(), fix = P.fix, near = P.near ? P.near.step(P.show || [], R.t) : null; P.fix = null; P.seen = { t: R.t, flow, near };   // (seen: for the jobs beside it)
  const s = [R.t, onGround('nav') ? 0 : Math.min(1e3, R.t - R.heardT), P.panic ? 1 : 0, ...fl, flow ? 1 : 0, flow ? flow[9] : 0, ...fc, ...show, ...new Array(RT_SHOW_MAX - show.length).fill(0),
    grew ? 1 : 0, zoom, ...(fix ? [1, ...fix] : [0, 0, 0, 0, 0]), ...(tile ? [1, ...tile] : [0, 0, 0, 0]), ...(near ? [1, ...near] : new Array(RT_PI_S_NEAR).fill(0))];
  const res = P.run.run(s, kv, dt);
  for (const g of res.logs || []) {
    piLog(R, P.step, g.site, g.floats);
    if (brt.tap) {   // (for the FC lab: as dfb_pi sends it, PI_LOG: step, site, how many numbers, the numbers)
      const f = Float32Array.from(g.floats), b = new Uint8Array(8 + 4 * f.length), dv = new DataView(b.buffer);
      dv.setUint32(0, P.step, true); dv.setUint16(4, g.site, true); dv.setUint16(6, f.length, true); b.set(new Uint8Array(f.buffer), 8);
      (brt.piTap = brt.piTap || []).push(b); if (brt.piTap.length > 200) brt.piTap.splice(0, 100);
    }
  }
  if (res.error) {
    P.stopped = 1; P.panic = true; P.why = 'stopped: ' + res.error; P.out = L.sets.map(x => x.safe);
    globalThis.liftlabConsole?.runtime('Simulated Pi', P.why, { step: P.step });
    return true;
  }
  P.show = res.show;
  if (res.panic && !P.panic) { P.panic = true; P.why = 'panic: the program asked'; R.w.rt_ctl(1, 1); }   // (the flight controller panics too: pi_rt.h)
  P.out = L.sets.map((x, i) => !P.panic && i < res.out.length ? Math.min(x.hi, Math.max(x.lo, res.out[i])) : x.safe);
  return true;
}
// Its part flown from the ground: what the drone said a link's delay ago, and what of its own has reached the drone by now
function piHears(P, R, flow, F) {
  const q = P.heard ||= [], by = R.t - P.late; q.push({ t: R.t, tel: R.tel, flow, F: F && { zoom: F.zoom } });
  while (q.length > 1 && q[1].t <= by || q.length > 1000) q.shift();
  return q[0].t <= by ? q[0] : { tel: null, flow: null, F: null };
}
function piOverLink(P, t, stepped) {
  const q = P.due ||= []; P.got ||= P.L.sets.map(x => x.safe);
  if (stepped && P.late < 60) q.push({ t: t + P.late, out: P.out });   // (no link at all: it never comes)
  while (q.length && q[0].t <= t + 1e-9) P.got = q.shift().out;
  return P.got;
}
// Its telemetry as dfb_pi has it (rt_core.h rt_tel): what it shows; of its s only the time
function rtPiTel(R) {
  const P = R.pi, f = new Float32Array(11 + 21 + P.show.length); f.set([P.step, R.t, 4 | (P.panic ? 1 : 0) | (P.stopped ? 2 : 0)]); f[10] = P.show.length; f[11] = R.t; f.set(P.show, 32); return f;
}
function piLog(R, step, site, f) {
  const S0 = R.C.pi?.sites[site]; if (!S0) return;
  let at = 0; const vals = []; for (const p of S0.parts) { if (p.label !== undefined || p.none) continue; const n = tsize(p.t); vals.push(f.subarray(at, at + n)); at += n; }
  const parts = rtDecode(S0, k => vals[k]), rec = rtSamples(parts);
  if (rec) { if (typeof tuningSamples === 'function') tuningSamples(R, rec); return; }   // (not words: as in runtimeLogs)
  const text = parts.map(p => p.label !== undefined ? p.label : rtFmt(p.value)).join(' ');
  R.logs.push({ step, file: 'pi · ' + S0.file, text });
  rtLogMessage(R, S0, step, text, R.drone ? 'Pi program' : 'Simulated Pi program');
  if (R.logs.length > 200) R.logs.splice(0, 50);
}
// A program can ask for values to be kept in its constants (what it learnt that a restart would lose: the
// calibration, say): a log line with a label "… put these into the constants: NAME", then a value, then "NAME" and a
// value, and so on. They go into the drone's FC lab project (its constants), and on the real drone the program it
// runs goes back onto it at once with them (dlSendProgram): the ESP32 keeps it in flash, so they last through a
// restart, and in the design (what the drone takes is saved to it). In the simulator, Save changes to the design keeps them.
function rtKeepConstants(R, parts) {
  const at = parts.findIndex(p => p.label !== undefined && /put (these|this|it) into the constants:/i.test(p.label));
  if (at < 0) return;
  const keep = {};
  for (let i = at; i + 1 < parts.length; i++) {
    const p = parts[i], v = parts[i + 1]; if (p.label === undefined || v.label !== undefined) continue;
    const name = (p.label.match(/([A-Za-z_]\w*)\s*$/) || [])[1]; if (!name) continue;
    const val = v.value, num = x => Math.round(x * 1e5) / 1e5;
    keep[name] = ArrayBuffer.isView(val) || Array.isArray(val) ? (val.length === 1 ? num(val[0]) : Array.from(val, num)) : typeof val === 'number' ? num(val) : val;
  }
  const names = Object.keys(keep); if (!names.length) return;
  const id = typeof liftlabLab !== 'undefined' ? liftlabLab.selectedId() : null; if (!id) return;
  const key = `fcide.ll.${id}.project`, said = names.map(n => `${n} ${JSON.stringify(keep[n])}`).join(', ');
  try {
    let pr = JSON.parse(localStorage.getItem(key) || 'null');
    if (!pr || !pr.files || !pr.files.tick) {   // (no edits in the lab yet: start them from the program that runs)
      const from = R.drone && typeof DL !== 'undefined' && DL.prog ? DL.prog.snap : softwareOf()?.project; if (!from) return;
      pr = { files: { ...from.files }, panel: from.panel, constants: from.constants, ...(softwareOf()?.project?.bench != null ? { bench: softwareOf().project.bench } : {}) };
      const dp = softwareOf()?.project;
      localStorage.setItem(`fcide.ll.${id}.base`, JSON.stringify(dp ? JSON.stringify({ files: dp.files, panel: dp.panel, constants: dp.constants }) : ''));
    }
    const c = JSON.parse(pr.constants || '{}');
    if (!names.every(n => JSON.stringify(c[n]) === JSON.stringify(keep[n]))) {
      Object.assign(c, keep); pr.constants = JSON.stringify(c, null, 2) + '\n';
      localStorage.setItem(key, JSON.stringify(pr));   // (the lab, if open, takes it up: its storage event)
    }
  } catch (e) { return; }
  if (R.drone && keep.levelZ && keep.levelX && typeof calFromProgram === 'function') calFromProgram(keep);   // (the design's IMU sits that way: the gauge, the simulated drone)
  // On the drone: the program it runs, with these, goes back onto it at once (it keeps it in flash: through a restart)
  if (R.drone && typeof dlSendProgram === 'function' && DL.prog) {
    const snap = DL.prog.snap, c = JSON.parse(snap.constants || '{}');
    if (!names.every(n => JSON.stringify(c[n]) === JSON.stringify(keep[n]))) {
      Object.assign(c, keep);
      const why = dlSendProgram({ ...snap, files: { ...snap.files }, constants: JSON.stringify(c, null, 2) + '\n' }, `keeping ${names.join(' and ')} on the drone`);
      globalThis.liftlabConsole?.write(why ? 'warning' : 'info', 'Drone link', why ? `couldn't keep ${said} on the drone (${why}): Send changes in the FC lab keeps it` : `keeping ${said} on the drone: sending the program with them`);
    }
    return;
  }
  globalThis.liftlabConsole?.write('info', 'FC lab', `kept in the program's constants: ${said}. Save changes to the design (FC lab) to keep it after a restart.`);
}
function runtimeLogs(R, b) {
  const dv = new DataView(b.buffer);
  for (let q = 0; q + 8 <= b.length;) {
    const step = dv.getUint32(q, true), site = dv.getUint16(q + 4, true), nf = dv.getUint16(q + 6, true);
    const f = new Float32Array(b.buffer.slice(q + 8, q + 8 + nf * 4)), S0 = R.C.sites[site];
    if (S0) {
      let at = 0; const vals = []; for (const p of S0.parts) { if (p.label !== undefined || p.none) continue; const n = tsize(p.t); vals.push(f.subarray(at, at + n)); at += n; }
      const parts = rtDecode(S0, k => vals[k]), rec = rtSamples(parts);
      if (rec) { if (typeof tuningSamples === 'function') tuningSamples(R, rec); q += 8 + nf * 4; continue; }   // (a recording, not words: Tuning draws it)
      const text = parts.map(p => p.label !== undefined ? p.label : rtFmt(p.value)).join(' ');
      R.logs.push({ step, file: S0.file, text });
      rtLogMessage(R, S0, step, text, R.drone ? 'Drone program' : 'Simulator program');
      rtKeepConstants(R, parts);
      if (R.logs.length > 200) R.logs.splice(0, 50);
    }
    q += 8 + nf * 4;
  }
}
function rtLogMessage(R, site, step, text, source) {
  const src = R.files?.[site.file];
  const line = src && site.pos != null ? src.slice(0, site.pos).split('\n').length : null;
  globalThis.liftlabConsole?.write(/refused|can't|cannot/i.test(text) ? 'warning' : 'info', source, text, { step, file: site.file, line });   // (a refusal is news)
}
// The runtime the page shows: the real drone's while connected (drone-link.js), else the simulator's
const rtNow = () => typeof rtShown === 'function' ? rtShown() : typeof brt !== 'undefined' ? brt.rt : null;   // (null: before drone-context.js has loaded)
// The console's line for the program: one when its state changes (from the runtime's flags, with the runtime's own
// reason), after it has held for a moment (its reason comes a little after its flags). A change the page asked for
// (Run, Stop, Esc, the motor test: rtExpect) says nothing; neither do the moments the drone isn't heard.
const RT_NOTE = { last: '', cand: '', since: 0, expect: '', until: 0 };
const rtExpect = label => { RT_NOTE.expect = label; RT_NOTE.until = performance.now() + 2000; };
function rtNoteState() {
  if (typeof logReplayOn === 'function' && logReplayOn()) return;   // (a flight log's states are no news)
  const st = runtimeOn() ? runtimeState() : null;
  if (!st || !['No program', 'Ready', 'Running', 'Halted', 'Error'].includes(st[0])) return;
  const now = performance.now(), key = st[0] === 'Halted' || st[0] === 'Error' ? st.join('|') : st[0];
  if (key !== RT_NOTE.cand) { RT_NOTE.cand = key; RT_NOTE.since = now; return; }
  if (key === RT_NOTE.last || now - RT_NOTE.since < 400) return;
  const first = !RT_NOTE.last; RT_NOTE.last = key;
  if (first || (st[0] === RT_NOTE.expect && now < RT_NOTE.until)) return;
  const level = st[0] === 'Error' ? 'error' : st[0] === 'Halted' ? 'warning' : 'info';
  globalThis.liftlabConsole?.write(level, typeof droneOn === 'function' && droneOn() ? 'ESP32' : 'Simulator', st[0] === 'Halted' || st[0] === 'Error' ? `${st[0]}: ${st[1]}` : st[0]);
}
// The page's controls: Run (the outputs go out; restarts a program that failed), Stop, a knob.
function runtimeCtl(what) {
  if (what === 'run' || what === 'stop') rtExpect(what === 'run' ? 'Running' : 'Ready');
  if (typeof droneOn === 'function' && droneOn()) { if (what === 'run') dlRun(); else if (what === 'stop') dlStop(); return; }   // (the real drone: drone-link.js)
  if (typeof logReplayOn === 'function' && logReplayOn()) return;   // (a flight log plays: nothing to run)
  const R = brt.rt; if (!R) return;
  if (linkLost()) { healthEvent(`${what === 'run' ? 'Run' : 'Stop'}: didn't reach it, there is no link`, 'warn'); return; }   // (as with the real one)
  const stopped = R.tel && (R.tel[2] & 2);
  if (what === 'run') { if (stopped) R.w.rt_ctl(3, 0); R.w.rt_ctl(2, 0); }
  else if (what === 'stop') { R.w.rt_ctl(1, 0); R.launch = null; }
  const P = R.pi; if (!P) return;
  if (what === 'run') { if (P.stopped) { P.run.restart(); P.stopped = 0; } P.panic = false; P.why = 'cleared: its values go to the flight controller'; }
  else if (what === 'stop' && !P.panic) { P.panic = true; P.why = 'panic: from the IDE'; P.out = P.L.sets.map(x => x.safe); }
}
// The Pi's program as the IDE says it: [label, line], or null without one.
function runtimePiState() {
  const R = rtNow(), P = R && R.pi; if (!P) return null;
  if (P.stopped) return ['Error', rtSay(P.why)];
  if (!P.panic) return ['Running', 'it steers the ESP32\'s program'];
  if (/^panic: the program asked/.test(P.why)) return ['Halted', rtSay(P.why)];
  return ['Ready', 'the controls it sets stay where the panel has them until Run'];
}
// The program's control for one of the pilot's (its panel knob with that "pilot" role, rt-program.js RT_PILOT: the
// drone card's Arm and Take off switches, Hold and Home), in the runtime the page shows; null when it has none.
function rtPilotKnob(role) {
  if (!runtimeOn() && !(typeof droneOn === 'function' && droneOn())) return null;
  const R = rtNow(), k = R && R.C && R.C.panel.knobs.find(x => x.pilot === role);
  return k ? { R, k } : null;
}
// Press it (a button) or flip it (a switch: on, or off when on). Returns the switch's new state; true for a press.
function rtPilotDo(role) {
  const p = rtPilotKnob(role); if (!p) return null;
  if (p.k.kind === 'button') { p.R.pulses.add(p.k.name); return true; }
  p.R.launch = null;
  const on = !(+(p.R.knobs[p.k.name] ?? p.k.value) > 0.5); p.R.knobs[p.k.name] = on ? p.k.max : p.k.min; return on;
}
const rtPilotOn = role => { const p = rtPilotKnob(role); return !!p && +(p.R.knobs[p.k.name] ?? p.k.value) > 0.5; };
function runtimeKnob(name, v) { const R = rtNow(); if (!R) return; const k = R.C.panel.knobs.find(x => x.name === name); if (!k) return; if (k.kind === 'button') R.pulses.add(name); else R.knobs[name] = v; }
// Its state as the IDE says it: [label, line]
function runtimeState() {
  if (typeof droneOn === 'function' && droneOn()) { const d = dlState(); if (d) return d; }
  const R = rtNow(); if (!R) return runtimeOn() ? ['Error', brt.err || 'not started'] : null;
  const f = R.tel ? R.tel[2] | 0 : 5, prog = f & 4, stopped = f & 2, panic = f & 1;
  if (!prog) return ['No program', rtSay(R.why)];   // (before its first loop, paused: it has the program, and waits)
  if (stopped) return ['Error', rtSay(R.why)];
  if (!panic) return ['Running', R.escWhy || 'the program\'s outputs go to the motors'];
  if (/^panic: (the knobs|the program asked|tick is too slow)/.test(R.why)) return ['Halted', rtSay(R.why)];
  return ['Ready', 'the program runs; the motors stay stopped until Run'];
}

if (typeof module !== 'undefined') module.exports = { fixSoftware, runtimeChannels };
