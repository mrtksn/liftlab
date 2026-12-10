'use strict';
// Flight computers: the boards on the drone, which tasks each one runs, the sensors wired to it, and the links
// between them. Only these fly the drone. Each board is the real flight code (runner/fc: fc_core.c, nav_core.c,
// the step runner, the flight program compiled from the formulas) built to WebAssembly, one instance per board,
// the same code the ESP32 and the Pi run. The simulator only supplies what the hardware would: sensor readings,
// what a board sends another over their link (after the link's delay), and the pilot.
//
// Tasks:
//   core   the flight core (fc_core.c), 1 kHz: attitude, control, mixing, arming and the failsafes. It needs exact
//          timing, so it runs on a microcontroller (an ESP32). At most one; an unassigned core leaves outputs idle.
//   nav    the navigation (nav_core.c), 100 Hz: position from GPS, optical flow and the barometer, and holding or
//          moving it. It sends the flight core guided commands (an acceleration and a heading). On a Pi it talks to
//          the ESP32 over the serial link (runner/pi/dfb_pi.c); it can also run on the ESP32 itself.
//   learn  the learning (learn_core.c), on the flight core's 200 Hz telemetry: what each motor and servo really
//          does, in flight, in a hover calibration, or from a throw. It needs a Linux computer (a Pi).
//   super  the health supervisor (super_core.c), 10 Hz: failing, weakened or hot parts, and how to fly on what's
//          left. On a Pi, with the health sensors wired to it.
//   tlm    telemetry and the pilot's radio (tlm_core.c, rc_core.c): the board the ExpressLRS receiver is wired to.
//          Its channels fly the drone (to the flight core, or to the navigation's board); every task's telemetry
//          comes to it and goes down the radio as CRSF frames, within the link's budget. Usually the flight
//          controller (where receivers go: the sticks then don't depend on the Pi), it can be on the Pi instead.
//          Without it the simulator's pilot reaches the boards directly, as over a cable.
//   cargo  the latches (cargo_core.c), 50 Hz: drives each latch open or closed on the pilot's command (the radio's
//          LATCH command, or the simulator's buttons as over a cable), reads their load switches, and reports them.
//          Any board: a third ESP32 just for the latches, the flight controller, or the Pi (dfb_pi --latch).
// Without navigation the pilot flies the flight core directly, in angle mode (the sticks lean the drone).
// Each board loads a program with the formulas of its tasks.
//
// On the ground: the command module (runner/ground/ground_core.c), the pilot's side of the radio, when the drone has
// one. An ESP32 with buttons, a Pi or a Mac, wired to the ExpressLRS transmitter module; here another instance of the
// same WebAssembly with the ground program (its formulas: stickInput, groundAlerts). Your keys are its buttons; it
// sends the channels and commands up, and decodes what comes down for the Ground station.

// watts: a board's typical draw at 5 V, running (the Power settings take a board's own figure instead). The ESP32 and
// Pi Zero figures are from a bench measurement: an ESP32 DevKit (Wi-Fi off) and a Pi Zero 1.3 with a USB Wi-Fi adapter,
// running LiftLab, drew 0.48 A together from a 1S pack through a 5 V boost converter (about 1.55 W at 5 V; 0.2 A
// before the Pi booted, peaks to 0.54 A). The others are typical published figures.
const BOARD_KINDS = {
  esp32: { label: 'ESP32', mcu: true, mops: 60, cores: 2, ramKB: 300, watts: 0.4, note: 'microcontroller, 2 cores at 240 MHz' },
  s3: { label: 'ESP32-S3', mcu: true, mops: 80, cores: 2, ramKB: 300, watts: 0.45, note: 'microcontroller, 2 cores at 240 MHz, faster memory' },
  c3: { label: 'ESP32-C3', mcu: true, mops: 4, cores: 1, ramKB: 280, watts: 0.3, note: 'microcontroller, 1 core at 160 MHz, no float unit' },
  pizero: { label: 'Raspberry Pi Zero', mcu: false, mops: 150, cores: 1, ramKB: 512 * 1024, watts: 1.15, note: 'Linux computer, 1 core at 1 GHz' },
  pizero2: { label: 'Raspberry Pi Zero 2 W', mcu: false, mops: 600, cores: 4, ramKB: 512 * 1024, watts: 1.6, note: 'Linux computer, 4 cores at 1 GHz' },
  pi4: { label: 'Raspberry Pi 4', mcu: false, mops: 2000, cores: 4, ramKB: 4096 * 1024, watts: 3.5, note: 'Linux computer, 4 cores at 1.8 GHz' },
  mac: { label: 'Mac or PC', mcu: false, mops: 5000, cores: 8, ramKB: 8192 * 1024, note: 'a laptop or desktop (macOS or Linux) with a USB serial adapter', groundOnly: true },
};
// The command module: the pilot's side of the radio (not on the drone, so not in TASKS: it has one board of its own).
const GROUND = { label: 'Command module', hz: 250, formulas: RN_TASK_FORMULAS.ground,
  what: 'The pilot\'s side of the radio, wired to the ExpressLRS transmitter module (or its own ESP-NOW or Wi-Fi): buttons, sticks or your own code in, channels and commands up (through its stickInput formula), the telemetry decoded and checked (groundAlerts).' };
const TASKS = {
  core: { label: 'Flight core', hz: 1000, mcuOnly: true, formulas: RN_TASK_FORMULAS.core,
    what: 'Attitude, control and mixing at the board\'s flight-loop rate, arming and the failsafes. It needs exact timing, so it runs on a microcontroller.' },
  nav: { label: 'Navigation', hz: 100, formulas: RN_TASK_FORMULAS.nav,
    what: 'Where the drone is (GPS, optical flow, barometer) and holding or moving its position. It tells the flight core which way to accelerate and where to face. Without it you fly in angle mode: the keys lean the drone.' },
  learn: { label: 'Learning', hz: 200, piOnly: true, formulas: RN_TASK_FORMULAS.learn,
    what: 'Learns what each motor and servo really does: in flight, in a hover calibration, or from a throw (the throw start). It asks the flight core for test moves and tells it which model to fly on. Needs a Linux computer: the throw\'s fit alone keeps about 300 KB.' },
  super: { label: 'Health supervisor', hz: 10, piOnly: true, formulas: RN_TASK_FORMULAS.super,
    what: 'Watches for failing, weakened or overheating parts (from the flight core\'s data stream and the health sensors wired to its board), takes them out of the flight core\'s table or caps them, and decides how to fly on what\'s left: carefully, home, or straight down.' },
};
TASKS.tlm = { label: 'Telemetry & radio', hz: 200, formulas: [],
  what: 'The pilot\'s radio is on this board: an ExpressLRS receiver wired to it, or its own ESP-NOW or Wi-Fi (the Ground tab picks the link). Its channels fly the drone; the other tasks\' telemetry comes here and goes down the radio, as much as the link has room for. About 16 KB of an ESP32\'s memory.' };
TASKS.cargo = { label: 'Cargo', hz: 50, formulas: [],
  what: 'The latches are wired to this board: it opens and closes them on the pilot\'s command (the radio, or the buttons on the view) and reports what they hold. Any board will do: the flight controller, the Pi, or an ESP32 of its own.' };
// What a board runs (its settings; docs/apps.md): formulas (its duties and formula programs, on the step runner),
// WebAssembly apps (apps.js, on its app host), native apps (Pi only: C built on the Pi, Python). A microcontroller runs
// one of the first two (it decides its firmware); a Linux computer any of them together.
const RUNTIMES = {
  formulas: { label: 'Formulas', what: 'its duties (flight core, navigation, …) and formula programs' },
  wasm: { label: 'WebAssembly apps', what: 'C apps compiled here, on the board\'s WebAssembly runtime' },
  native: { label: 'Native apps', what: 'C built on the Pi, and Python', linuxOnly: true },
};
const boardRuns = b => b && Array.isArray(b.runs) && b.runs.length ? b.runs : ['formulas'];
const runsFormulas = b => boardRuns(b).includes('formulas');
// Tasks that are plain code, without formulas: a board that runs only these loads no flight program.
const NO_PROGRAM = new Set(['tlm', 'cargo']);
const needsProgram = b => b.tasks.some(t => !NO_PROGRAM.has(t)) || (typeof programsOn === 'function' && programsOn(b).length > 0);   // (and a board with programs: they are in its flight program)
const BOARD_MAX = 4, LINK_DELAY = 0.006;   // serial link (921600 baud): frame time plus scheduling, each way [s]

/* ───────── the configuration (part of the design) ───────── */
const defaultComputers = () => ({ boards: [
  { id: 1, kind: 'esp32', name: 'Flight controller', tasks: ['core', 'tlm'] },
  { id: 2, kind: 'pizero', name: 'Pi Zero', tasks: ['nav', 'learn', 'super'] },
], radio: 1, ground: { kind: 'esp32', name: 'Command module' } });
function computers() {
  if (!cfg.computers || !Array.isArray(cfg.computers.boards) || !cfg.computers.boards.length) cfg.computers = defaultComputers();
  return cfg.computers;
}
// The drone card's buttons (drone-card.js), the command module's: what each does (act), its label (and its label while
// on, for the switches), the text a "send" sends up the radio, and whether a second press is wanted (confirm).
const CARD_ACTS = ['arm', 'fly', 'hold', 'home', 'send', 'upload', 'compare', 'disconnect'];
const CARD_TEXT_MAX = 57;                                            // (rc_core.h RC_TEXT)
const CARD_BUTTONS_DEFAULT = [
  { label: 'Arm', on: 'Armed', act: 'arm' }, { label: 'Take off', on: 'Land', act: 'fly' }, { label: 'Hold', act: 'hold' }, { label: 'Home', act: 'home' },
  { label: 'Level here', act: 'send', cmd: 'level', confirm: true }, { label: 'Safety off', act: 'send', cmd: 'safety off', confirm: true },
  { label: 'Safety on', act: 'send', cmd: 'safety on' }, { label: 'Upload settings', act: 'upload', confirm: true }, { label: 'Compare', act: 'compare' }, { label: 'Disconnect', act: 'disconnect' },
];
function fixCardButtons(list) {
  if (!Array.isArray(list)) return null;
  const txt = (s, n) => String(s ?? '').replace(/[^\x20-\x7e]/g, '').trim().slice(0, n);
  return list.filter(b => b && CARD_ACTS.includes(b.act)).slice(0, 24).map(b => {
    // (Upload settings was Upload design; a button with no label of its own says what it does)
    let label = txt(b.label, 24);
    if (b.act === 'upload' && (!label || /^upload( design)?$/i.test(label))) label = 'Upload settings';
    const o = { label: label || b.act, act: b.act };
    if ((b.act === 'arm' || b.act === 'fly') && txt(b.on, 24)) o.on = txt(b.on, 24);
    if (b.act === 'send') o.cmd = txt(b.cmd, CARD_TEXT_MAX);
    if (b.confirm) o.confirm = true;
    return o;
  });
}
// Keep it valid: known kinds, one flight core on a microcontroller, the Pi's tasks on Linux computers, each task on one board.
function fixComputers(C) {
  C = C && Array.isArray(C.boards) ? JSON.parse(JSON.stringify(C)) : defaultComputers();
  C.boards = C.boards.filter(b => BOARD_KINDS[b.kind] && !BOARD_KINDS[b.kind].groundOnly).slice(0, BOARD_MAX);
  const g = C.ground && BOARD_KINDS[C.ground.kind] ? C.ground : { kind: 'esp32' };
  const btns = fixCardButtons(g.buttons);
  C.ground = { kind: g.kind, name: String(g.name || 'Command module').slice(0, 24), ...(g.wiring?{wiring:g.wiring}:{}), ...(btns ? { buttons: btns } : {}) };
  if (!C.boards.some(b => BOARD_KINDS[b.kind].mcu)) { C.boards = C.boards.slice(0, BOARD_MAX - 1); C.boards.unshift({ id: 0, kind: 'esp32', name: 'Flight controller', tasks: [] }); }   // (room made for it)
  const ids = new Set(); let id = Math.max(Number.isInteger(C.nextBoardId)?C.nextBoardId:1, ...C.boards.map(b => Number.isInteger(b.id)?b.id+1:1)); for (const b of C.boards) { if (!Number.isInteger(b.id) || b.id < 1 || ids.has(b.id)) { while (ids.has(id)) id++; b.id = id++; } ids.add(b.id); b.name = String(b.name || BOARD_KINDS[b.kind].label).slice(0, 24); b.tasks = (b.tasks || []).filter(t => TASKS[t]); }
  C.nextBoardId = Math.max(id,...C.boards.map(b=>b.id+1));
  const placed = new Set();
  for (const b of C.boards) {                                      // what it runs, and its apps (each on one board)
    const mcu = BOARD_KINDS[b.kind].mcu, r = Object.keys(RUNTIMES).filter(k => (b.runs || []).includes(k) && !(mcu && RUNTIMES[k].linuxOnly));
    b.runs = mcu ? [r.includes('formulas') || !r.length ? 'formulas' : 'wasm'] : r.length ? r : ['formulas'];
    if (!b.runs.includes('formulas')) b.tasks = [];
    b.apps = (Array.isArray(b.apps) ? b.apps : []).filter(id => typeof id === 'string' && !placed.has(id)).slice(0, 16); for (const id of b.apps) placed.add(id);
    if (b.runs.length === 1 && b.runs[0] === 'formulas') delete b.runs;   // (the default: designs stay as they were)
    if (!b.apps.length) delete b.apps;
  }
  for (const t of Object.keys(TASKS)) { let seen = false; for (const b of C.boards) if (b.tasks.includes(t)) { if (seen || (TASKS[t].mcuOnly && !BOARD_KINDS[b.kind].mcu) || (TASKS[t].piOnly && BOARD_KINDS[b.kind].mcu)) b.tasks = b.tasks.filter(x => x !== t); else seen = true; } }
  if (!C.unassignedCore && !C.boards.some(b => b.tasks.includes('core'))) { const fc = C.boards.find(b => BOARD_KINDS[b.kind].mcu && runsFormulas(b)); if (fc) fc.tasks.unshift('core'); }
  C.radio = 1;
  return C;
}
// Computers saved before the drone had a radio (no `radio` mark) get its receiver where a new drone has it: on the
// flight controller, with the flight core.
function computersWithRadio(C) {
  if (!C || !Array.isArray(C.boards) || C.radio) return C;
  C = JSON.parse(JSON.stringify(C));
  const cb = C.boards.find(b => (b.tasks || []).includes('core'));
  if (cb && !C.boards.some(b => (b.tasks || []).includes('tlm'))) cb.tasks.push('tlm');
  return C;
}
const boardOf = task => computers().boards.find(b => b.tasks.includes(task)) || null;
const hasTask = task => !!boardOf(task);
const boardName = b => b ? `${b.name}${b.name === BOARD_KINDS[b.kind].label ? '' : ' (' + BOARD_KINDS[b.kind].label + ')'}` : '';
// Which board a sensor is wired to. The IMU, compass and barometer (the GY-87 is all three) go to the flight core's
// board; the GPS and the flow camera to the board that navigates (with no navigation they'd be unused).
function wiredTo(c) {
  return hardwareOwner(computers(), c);
}
function setComputers(C, why) {
  cfg.computers = fixComputers(C); undoKey = 'computers:' + (why || '');
  brt.sig = null; doReset(); save();
  if (typeof renderComputers === 'function') renderComputers();
  syncFlightUi();
}

/* ───────── what each board costs ───────── */
// Operations per step, from the formulas' costs (budget.js) and the code around them; and memory.
function taskCost(task) {
  const n = actuators().length + joints().length, m = actuators().length, inputs = Math.max(1, learn.n || m);
  const C = k => { const f = FLIGHT_COST[k]; try { return f ? f({}, null, null, {}, {}, {}) : 0; } catch (e) { return 0; } };
  if (task === 'core') return C('attitudeEstimator') + 12 * joints().length + C('thrustAxisTarget') + C('attitudeError') + C('attitudeControl') + C('forceDemand')
    + 2 * (30 * n + 60 * n * n + 200) + m * (C('thrustLinearization') + 10) + 1500;   // allocation (two stages), throttles, the code around
  if (task === 'nav') return FLIGHT_COST.positionEstimator({}, null, null, 1, 1, { v: 1 }) + C('flowVelocity') + C('positionControl') + 400;
  if (task === 'learn') { const k = 2 * inputs; return 5 * k * k + 30 * k + 40 * inputs + 150 + 300; }   // the in-flight learning, every frame
  if (task === 'super') return 5 * m * 40 + 2 * (30 * n + 60 * n * n + 200) + 800;   // the health check, the margins (two solves), the decisions
  if (task === 'tlm') return 400;   // parsing the receiver's bytes, packing and scheduling the telemetry
  if (task === 'cargo') return 60 + 20 * latches().length;
  if (task === 'ground') return 4 * FLIGHT_COST.stickInput() + FLIGHT_COST.groundAlerts() / 25 + 300;   // the sticks every step, the alerts 10 times a second, the frames
  return 0;
}
function groundBudget() {
  const K = BOARD_KINDS[computers().ground.kind], ops = taskCost('ground') * GROUND.hz;
  let memKB = 0; try { const P = boardProgram(['ground']); memKB = (P.arenaSize * 4 + P.code.length * 4) / 1024; } catch (e) { }
  return { ops, load: ops / (K.mops * 1e6) * (K.mcu ? 1 : 1.5), memKB, ramKB: K.ramKB };
}
// A board's program: the formulas of its tasks, and its programs (programs.js: extra = { srcs, sigs }); sizes from the
// compiled image, cached by what's in it.
const boardProgCache = new Map();
function boardProgram(tasks, srcs = rnSources(), extra = null) {
  const keys = rnTaskFormulas(tasks), tune = rnTuneKey(), key = tasks.join(',') + '|' + keys.map(k => srcs[k]).join('\u0000') + '|' + tune + (extra ? '|' + JSON.stringify(extra) : '');
  let P = boardProgCache.get(key);
  if (!P) {
    P = rnCompileAll({ ...Object.fromEntries(keys.map(k => [k, srcs[k]])), ...(extra ? extra.srcs : {}) }, extra ? { ...RN_SIGS, ...extra.sigs } : RN_SIGS, { consts: { TUNE: JSON.parse(tune) } });
    const bad = Object.entries(P.errors); if (bad.length) throw new Error(`${bad[0][0]}: ${bad[0][1]}`);
    rnVerify(P);
    if (boardProgCache.size > 12) boardProgCache.clear();
    boardProgCache.set(key, P);
  }
  return P;
}
const boardTaskHz = (b, task) => task === 'core' && b.kind === 'c3' ? 250 : TASKS[task].hz;
function boardBudget(b) {
  const K = BOARD_KINDS[b.kind];
  const ops = b.tasks.reduce((s, t) => s + taskCost(t) * boardTaskHz(b, t), 0);
  const load = ops / (K.mops * 1e6) * (K.mcu ? 1 : 1.5);   // a Linux board loses some to the system
  let memKB = 0; if (needsProgram(b)) try { const P = boardProgram(b.tasks, undefined, b.id != null && typeof progSources === 'function' ? progSources(b) : null); memKB = (P.arenaSize * 4 + P.code.length * 4) / 1024; } catch (e) { }
  return { ops, load, memKB, ramKB: K.ramKB };
}

/* ───────── the runtime: one instance of the flight code per board ───────── */
let brt = {
  module: null, err: '', inst: new Map(), sig: null, ready: false,
  toCore: [], toNav: [], q: [], tel: null, navOut: null, navReady: false, home: null,
  coreElapsed: 0, t: 0, nextTel: 0, nextNav: 0.005, nextStick: 0, nextLtel: 0, nextHealth: 0, nextView: 0, nextRadio: 0, nextPub: 0, nextPack: 0, nextRc: 0, nextGnd: 0, nextGsRead: 0, nextCargo: 0, cargoN: 0,
  gnd: null, gndErr: '', gndOk: false,   // the command module's instance (while the drone has a radio); gndOk: its program runs (stickInput, groundAlerts)
  pilot: { arm: 0, fly: 0, thr: 0, phase: 'ground', t: 0 },
  fcState: 0, fcWhy: '', navWhy: '', out: null, pickup: 0, baroTs: null, superView: null, learnErr: '', srcs: new Map(),
};
const FC_STATES = ['disarmed', 'armed', 'failsafe', 'crashed', 'motor test'];
// learn_core.h commands
const LN_CMD = { calibrate: 1, stop: 2, useDesc: 3, useLearned: 4, keepOn: 5, keepOff: 6, throw: 7, holdOn: 8, holdOff: 9, thenCalOn: 10, thenCalOff: 11 };
let boardsModulePromise = null;
function boardsLoad() {   // compile the module once (instances are then made at once)
  if (brt.module || brt.loading) return brt.loading;
  if (typeof WebAssembly !== 'object' || typeof BOARD_WASM_B64 !== 'string') { brt.err = 'this browser has no WebAssembly: the flight computers can\'t run'; return null; }
  boardsModulePromise ||= WebAssembly.compile(Uint8Array.from(atob(BOARD_WASM_B64), c => c.charCodeAt(0)));
  const owner = brt, callback = fn => typeof window.runDroneCallback === 'function' ? window.runDroneCallback(owner,fn) : fn();
  brt.loading = boardsModulePromise.then(m => { owner.module = m; callback(() => { brt.sig = null; resetSim(); }); }, e => { owner.err = 'the flight computers didn\'t load: ' + e.message; });
  return brt.loading;
}
const cstr = (w, ptr, max = 64) => { const b = new Uint8Array(w.memory.buffer, ptr, max); let n = 0; while (n < max && b[n]) n++; return new TextDecoder().decode(b.slice(0, n)); };
const frIn = (w, data) => { new Float32Array(w.memory.buffer, w.fr_ptr(), data.length).set(data); return data.length; };
const frOut = (w, n) => Float32Array.from(new Float32Array(w.memory.buffer, w.fr_ptr(), n));
// A board's program as it loads it: its tasks' formulas, compiled here, with self-tests from this session's calls.
function boardImage(b, srcs) {
  if (!RN.P && !srcs) throw new Error('the flight formulas don\'t compile' + (RN.buildErr ? ': ' + RN.buildErr : ''));
  const extra = b.id != null && typeof progSources === 'function' ? progSources(b) : null;   // (its programs: not the command module's)
  const P = boardProgram(b.tasks, srcs, extra && Object.keys(extra.srcs).length ? extra : null);
  const samples = []; for (const k of Object.keys(RN.samples || {})) if (P.fns[k]) for (const s of RN.samples[k]) samples.push(s);
  for (const k of Object.keys(P.fns)) if (!(RN.samples || {})[k]) { const d = LAW_DEFS.find(d => d.key === k); if (d && d.sample) samples.push({ key: k, args: d.sample() }); }   // (not called here yet: its own sample)
  if (extra) for (const [k, sig] of Object.entries(extra.sigs)) samples.push({ key: k, args: [{}, zeroOf(sig.args[1]), 0.01] });   // (a program: its inputs at zero)
  return rnImage(P, { tests: rnMakeTests(P, samples, 600) });
}
// The navigation's config (nav_core.h): mass, where the barometer, GPS antenna and flow sensor sit, which it has. For the
// drone (drone.dnc, dfb_pi) the flow sensor's mount also puts its readings right: its scale and mirroring as measured
// (flow-cal.js matrix). The simulator's (sim) reads true, so there it's the mount alone.
function navConfigBlob(sim) {
  const nav = boardOf('nav');
  const baro = sensorsOf('baro')[0], fix = sensorsOf('fix').find(c => wiredTo(c) === nav), flow = sensorsOf('flow').find(c => wiredTo(c) === nav);
  const pos = c => c && c.known ? poseOf(c, restAngle).p : [0, 0, 0];
  const flowR = flow && flow.known ? m3m(poseOf(flow, restAngle).R, eulerR(flow.mount[0], flow.mount[1], flow.mount[2])) : [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const refs = (baro ? 1 : 0) | (fix ? 2 : 0) | (flow ? 4 : 0);
  const fw = flow && !sim ? computers().wiring?.parts?.[flow.id] : null, flowM = fw ? FlowCal.matrix(flowR, fw.flowScale || 1, !!fw.flowMirror) : flowR;
  return f32Blob(0x434E4644, [ctlModel().m, ...pos(baro), ...pos(fix), ...pos(flow), ...flowM, PILOT_LEVELS.sport.h, refs]);
}
// The Pi's config (learn_core.h learn_config): the IMU's position, the throw's hand height, each motor's heat
// model, the battery.
function piConfigBlob() {
  const imus = sensorsOf('imu'), r = imus.length ? mean3(imus.map(knownPos)) : [0, 0, 0], b = battCfg(), acts = actuators();
  const f = [...r, throwCfg.handH, ambient(), acts.length];
  for (const c of acts) { const mp = motorParams(c), th = motorThermal(c); f.push(isCollective(c) ? 1 : 0, c.tmaxC ?? 120, mp.R, mp.Om, th.C, th.Gf); }
  f.push(b.cells, b.rInt, b.tmaxC);
  return f32Blob(0x434C4644, f);
}
function f32Blob(magic, vals) {
  const f = new Float32Array(vals), body = new Uint8Array(8 + f.length * 4), dv = new DataView(body.buffer);
  dv.setUint32(0, magic, true); dv.setUint32(4, 1, true); body.set(new Uint8Array(f.buffer), 8);
  const out = new Uint8Array(body.length + 4); out.set(body); new DataView(out.buffer).setUint32(body.length, rnCrc32(body), true);
  return out;
}
// (Re)start every board: at each reset, as if powered on with the program, the airframe and the configs.
function boardsStart() {
  simDroneSeed();
  if (typeof atStop === 'function') atStop('Flight reset; measure again before applying a recommendation.');
  if (brt.autotune) { brt.autotune.phase = 'stopped'; brt.autotune.attVerified = null; }
  brt.gnd = null; brt.gndErr = ''; brt.gndOk = false;               // (the last run's command module is no one's until groundStart: nothing is queued into it)
  brt.ready = false; brt.toCore = []; brt.toNav = []; brt.q = []; brt.mqttRng = null; brt.mqttLast = {}; brt.tel = null; brt.navOut = null; brt.navReady = false; brt.home = null; brt.baroTs = null;
  brt.coreElapsed = 0; brt.t = 0; brt.nextTel = 0; brt.nextNav = 0.005; brt.nextStick = 0; brt.nextLtel = 0; brt.nextHealth = 0; brt.nextView = 0;
  brt.nextRadio = 0; brt.nextPub = 0; brt.nextPack = 0; brt.nextRc = 0; brt.nextGnd = 0; brt.nextGsRead = 0; brt.nextCargo = 0; brt.cargoN = 0; brt.textN = 0; gsSet.x = null; gsSet.pending = null; radioReset();
  brt.bench = null; brt.spin = null; brt.fcState = 0; brt.fcWhy = ''; brt.navWhy = ''; brt.out = null; brt.pickup = 0; brt.err = ''; brt.superView = null; brt.learnErr = ''; brt.superLogSeq = 0; brt.modelSig = '';
  Object.assign(brt.pilot, { arm: 0, fly: 0, thr: 0, phase: 'ground', t: 0, downT: 0, flat: false, manual: false });
  learn.view = null; learn.msg = '';
  if (!brt.module) { boardsLoad(); brt.err = brt.err || 'starting the flight computers…'; return; }
  const C = computers();
  for (const id of [...brt.inst.keys()]) if (!C.boards.some(b => b.id === id)) brt.inst.delete(id);
  let af = null, afErr = '';
  try { af = fcAirframeBlob({ imuBody: true, cableLoads: true }); } catch (x) { afErr = x.message; }
  for (const b of C.boards) {
    let w = brt.inst.get(b.id);
    if (!w) { const id = b.id; w = new WebAssembly.Instance(brt.module, { env: { ...RnWasm.env(), app_call: (i, inP, nIn, outP, nOut) => appCall(id, i, inP, nIn, outP, nOut) } }).exports; brt.inst.set(b.id, w); }
    w.tlm_setup(b.tasks.includes('tlm') ? 1 : 0); w.radio_link(...radioModel().wasm(radioCfg));
    if (b.tasks.includes('cargo')) {                                // the latches, as they were set up: closed or open
      const ls = latches().slice(0, 8); frIn(w, ls.map(l => l.travel ?? 0.15));
      w.cargo_setup(ls.length, ls.reduce((m, l, i) => m | (l.closed ? 1 << i : 0), 0)); brt.cargoN = w.cargo_nmsg();
    }
    if (runtimeOn()) {                                              // the design's own program (software.js): on the flight controller, nothing else
      if (b.tasks.includes('core')) { brt.rt = null; if (rtStartBoard(w, b)) return; }
      continue;
    }
    if (!needsProgram(b)) continue;                                 // (the radio and the latches need no flight program)
    let img; try { img = boardImage(b); } catch (e) {
      brt.err = `${b.name}: ${e.message}`;
      globalThis.liftlabConsole?.write('error', 'Simulated board', brt.err);
      return;
    }
    brt.srcs.set(b.id, boardSrcKey(b.tasks, rnSources()) + '\u0002' + progKey(b));
    if (img.length > w.img_cap()) { brt.err = `${b.name}: the flight program is too big for the board`; return; }
    new Uint8Array(w.memory.buffer, w.img_ptr(), img.length).set(img);
    const e = w.host_setup(img.length); if (e) { brt.err = `${b.name}: ${cstr(w, w.why_ptr())}`; return; }
    const needAf = b.tasks.some(t => t !== 'nav' && !NO_PROGRAM.has(t));
    if (needAf && !af) { brt.err = 'Flight core: ' + afErr; brt.fcWhy = brt.err; return; }
    if (needAf) new Uint8Array(w.memory.buffer, w.blob_ptr(), af.length).set(af);
    if (b.tasks.includes('core') && w.fc_setup(af.length)) { brt.err = 'Flight core: ' + cstr(w, w.why_ptr()); brt.fcWhy = brt.err; return; }
    if (b.tasks.includes('core') && w.fc_vref) w.fc_vref(designVref());   // (the tables are for the design's pack)
    if (b.tasks.includes('nav')) {
      const cb = navConfigBlob(true); new Uint8Array(w.memory.buffer, w.ncfg_ptr(), cb.length).set(cb);
      if (w.nav_setup(cb.length)) { brt.err = 'Navigation: ' + cstr(w, w.nav_why_ptr()); return; }
    }
    if (b.tasks.includes('learn') || b.tasks.includes('super')) {
      const pc = piConfigBlob(); new Uint8Array(w.memory.buffer, w.lcfg_ptr(), pc.length).set(pc);
      if (b.tasks.includes('learn') && w.learn_setup(af.length, pc.length)) brt.learnErr = 'Learning: ' + cstr(w, w.learn_msg_ptr(), 200);
      if (b.tasks.includes('learn')) { w.learn_cmd(throwCfg.thenCalibrate ? LN_CMD.thenCalOn : LN_CMD.thenCalOff); w.learn_cmd(learnPrefs.keep ? LN_CMD.keepOn : LN_CMD.keepOff); w.learn_cmd(learnPrefs.holdPulses ? LN_CMD.holdOn : LN_CMD.holdOff); }
      if (b.tasks.includes('super') && w.super_setup(af.length, pc.length)) brt.err = 'Supervisor: ' + cstr(w, w.super_why_ptr(), 96);
    }
  }
  groundStart();
  radioLinkSetup();                                                  // (a packet link: both ends' packet layers, with the binding phrase)
  if (typeof peerSetup === 'function') peerSetup();                  // (the drone's own link to the others in the fleet: peer-air.js)
  busSetup();
  brt.ready = true;
}

/* ───────── the data bus between boards (docs/topic-bus.md) ───────── */
// Each board's flight code publishes on its own bus (runner/fc/bus.h), and so do the sensors wired to it (sensor.…, as
// its drivers would). The boards are linked to the flight core's board (a star); over each link they copy what the
// other asks for, in RN_LINK_BUS_SUB and RN_LINK_BUS frames with the link's delay. A board reading a topic written on
// another board that isn't the flight core's gets it relayed by the flight core's board, which asks for it too.
// What is read where (busReads): the navigation's board follows the flight core's state, attitude, height and the
// commands it takes; the flight core's board follows the navigation's estimate and command.
const BUS_READS = [   // [the reader: a task's board, the topic, period (s; 0 on change)]
  ['nav', 'fc.state', 0], ['nav', 'fc.attitude', 0.02], ['nav', 'fc.height', 0.05], ['nav', 'cmd.pilot', 0],
  ['core', 'nav.estimate', 0.05], ['core', 'nav.command', 0.05],
];
// What each sensor publishes: its raw readings, in the sensor's own axes (the drivers' output).
const BUS_SENSOR = { imu: [6, 'gyro[3] accel[3]', L => [...L.gyro, ...L.accel]], mag: [3, 'field[3]', L => L], baro: [1, 'height', L => [L]],
  fix: [6, 'p[3] v[3]', L => [...L.p, ...L.v]], flow: [4, 'flow[2] range quality', L => [...L.flow, L.range, L.q]] };
const busSensorName = c => { const same = cfg.comps.filter(x => x.type === 'sensor' && x.kind === c.kind), k = same.indexOf(c); return 'sensor.' + c.kind + (k > 0 ? k + 1 : ''); };
const busTopics = w => { const n = w.bus_list(), v = new Float32Array(w.memory.buffer, w.bus_list_ptr(), n * (5 + 32)), out = []; let k = 0;
  for (let i = 0; i < n; i++) { const m = v[k + 1]; out.push({ name: cstr(w, w.bus_name_ptr(i), 24), layout: cstr(w, w.bus_layout_ptr(i), 64), mirror: v[k] > 0.5, n: m, got: v[k + 2], age: v[k + 3], bad: v[k + 4], vals: Array.from(v.subarray(k + 5, k + 5 + m)) }); k += 5 + m; }
  return out; };
const busTxt = (w, name, layout) => { const b = new TextEncoder().encode(name + '\0' + (layout || '') + '\0'); new Uint8Array(w.memory.buffer, w.txt_ptr(), b.length).set(b); };
function busWant(w, name, n, period, layout) { busTxt(w, name, layout); return w.bus_want(n, period); }
// Every board but the flight core's is linked to it (the boards' serial links).
const busLinked = () => { const core = boardOf('core'); return core ? computers().boards.filter(b => b !== core && brt.inst.get(b.id)) : []; };
// board reads name (written on whichever board publishes it): the subscriptions that bring it there, relayed if need be.
// Returns '' or why it can't.
function busRead(reader, name, period) {
  const core = boardOf('core'), w = reader && brt.inst.get(reader.id); if (!w || !core) return 'no such board';
  const writer = computers().boards.find(b => { const x = brt.inst.get(b.id); return x && busTopics(x).some(t => t.name === name && !t.mirror); });
  if (!writer) return 'no board publishes ' + name;
  if (writer === reader) return '';
  const t = busTopics(brt.inst.get(writer.id)).find(t => t.name === name && !t.mirror);
  if (writer !== core && reader !== core && busWant(brt.inst.get(core.id), name, t.n, period, t.layout) < 0) return 'the flight core\'s board can\'t relay it';
  return busWant(w, name, t.n, period, t.layout) < 0 ? reader.name + ' has no room for it' : '';
}
function busSetup() {
  brt.nextBusSub = 0; brt.busSensors = [];
  const C = computers();
  for (const b of C.boards) { const w = brt.inst.get(b.id); if (w && !needsProgram(b)) w.bus_reset(); }
  for (const c of cfg.comps.filter(c => c.type === 'sensor')) {      // each sensor's topic, on the board it's wired to
    const b = wiredTo(c), w = b && brt.inst.get(b.id), S = BUS_SENSOR[c.kind]; if (!w || !S) continue;
    busTxt(w, busSensorName(c), S[1]); const id = w.bus_declare(S[0]); if (id >= 0) brt.busSensors.push({ c, w, id, S });
  }
  progRegister();                                                   // (programs.js: their topics, before anyone routes to them)
  appRegister();                                                    // (apps.js: the apps', on the boards that run them)
  for (const [task, name, period] of BUS_READS) { const b = boardOf(task); if (b) busRead(b, name, period); }
  for (const [list, at, err] of [[programs(), brt.progAt, brt.progErr], [apps(), brt.appAt, brt.appErr]])
    for (const p of list) { const a = at.get(p.id); if (a) for (const r of p.reads) { const why = busRead(a.b, r, p.every > 0 ? p.every : 0); if (why) err.set(p.id, why); } }
  progConnect(programs(), brt.progAt, brt.progErr); progConnect(apps(), brt.appAt, brt.appErr);
  brt.progBoards = [...new Set([...brt.progAt.values(), ...brt.appAt.values()].map(a => a.w))];
}
// Each control step: the sensors' fresh readings onto their boards' buses; renew the subscriptions twice a second; and
// send what has fallen due, both ways on each link.
function busStep() {
  for (const s of brt.busSensors || []) { const rt = sens.get(s.c.id); if (rt && rt.fresh && rt.latest != null && onBoard(s.c)) { frIn(s.w, s.S[2](rt.latest)); s.w.bus_driver_put(s.id, s.S[0]); } }
  for (const w of brt.progBoards || []) w.prog_tick();               // the programs that are due (prog_core.c)
  const core = boardOf('core'), cw = core && brt.inst.get(core.id), links = busLinked(); if (!cw || !links.length) return;
  const renew = brt.t >= brt.nextBusSub - 1e-9; if (renew) brt.nextBusSub = brt.t + 0.5;
  for (const b of links) {
    const w = brt.inst.get(b.id);
    for (const [from, fw, to, tw] of [[core, cw, b, w], [b, w, core, cw]]) {
      if (renew) { const n = tw.bus_sub_out(); if (n) sendFrame(to, from, 'bussub', frOut(tw, n)); }
      const n = fw.bus_out(to.id); if (n) sendFrame(from, to, 'bus', frOut(fw, n));
    }
  }
}
// The command module: its own instance with the ground program, started with the boards (when the drone has a radio).
// A program that doesn't compile, fit or load leaves it with none (not the last run's): it sends the raw sticks
// unshaped and groundAlerts doesn't run, and the message says so.
function groundStart() {
  brt.gndErr = ''; brt.gndOk = false;
  if (!hasTask('tlm')) { brt.gnd = null; return; }
  if (!brt.gndInst) brt.gndInst = new WebAssembly.Instance(brt.module, { env: RnWasm.env() }).exports;
  const g = brt.gndInst, G = { name: computers().ground.name, tasks: ['ground'] };
  let img = null, why = '';
  try { img = boardImage(G); } catch (e) { why = `its program didn't compile (${e.message})`; }
  if (img && img.length > g.img_cap()) { why = `its program (${img.length} bytes) is bigger than its memory (${g.img_cap()})`; img = null; }
  if (img) {
    new Uint8Array(g.memory.buffer, g.img_ptr(), img.length).set(img);
    const e = g.host_setup(img.length); if (e) why = `its program didn't load (error ${e})`;
  } else g.host_setup(0);                                            // (an empty image: no program at all)
  brt.srcs.set('ground', boardSrcKey(['ground'], rnSources()));      // (an edit is compared with what it was started with)
  const e = g.gnd_setup(0, 0); brt.gndOk = !e;
  if (why) brt.gndErr = `${G.name}: ${why}: the raw sticks go up unshaped, and groundAlerts doesn't run`;
  else if (e) brt.gndErr = `${G.name}: ${cstr(g, g.gnd_why_ptr(), 96)}`;   // (it still sends the raw sticks)
  brt.gnd = g;
}
let learnPrefs = { keep: false, holdPulses: true };
// What a board's program is made of: its formulas, and the tuning when one of them reads it.
const boardSrcKey = (tasks, srcs) => { const ks = rnTaskFormulas(tasks); return ks.map(k => srcs[k]).join('\u0000') + (ks.some(k => rnReadsTune(srcs[k])) ? '\u0001' + rnTuneKey() : ''); };
// A formula edited in flight (or a new tuning): every board whose tasks use it stages its new program through its own loading steps.
function boardsStageProgram() {
  if (!brt.ready) return;
  const srcs = rnSources();
  for (const b of computers().boards) {
    const w = brt.inst.get(b.id); if (!w || !needsProgram(b)) continue;
    const key = boardSrcKey(b.tasks, srcs) + '\u0002' + progKey(b); if (brt.srcs.get(b.id) === key) continue;   // none of its formulas (or programs) changed
    let img; try { img = boardImage(b, srcs); } catch (e) { rnEvent(`${b.name}: the edit didn't compile for it: ${e.message}`, 'bad'); continue; }
    brt.srcs.set(b.id, key);
    if (img.length > w.img_cap()) { rnEvent(`${b.name}: the edited program is too big for the board`, 'bad'); continue; }
    new Uint8Array(w.memory.buffer, w.img_ptr(), img.length).set(img);
    const e = w.stage(img.length);
    rnEvent(`${b.name}: ${e ? 'rejected the new program (error ' + e + ')' : 'self-tests passed; flying the new program in the background first'}`, e ? 'bad' : '');
    brt.staging = true;
  }
  const g = brt.gnd, key = boardSrcKey(['ground'], srcs);
  if (g && brt.srcs.get('ground') !== key && !brt.gndOk) {          // no program running there to hand over from: it takes it as it starts
    brt.srcs.set('ground', key); rnEvent(`${computers().ground.name}: its program isn't running; it loads the edited one at the next reset`, 'warn');
  } else if (g && brt.srcs.get('ground') !== key) {                // the command module, the same way
    const nm = computers().ground.name;
    let img; try { img = boardImage({ tasks: ['ground'] }, srcs); } catch (e) { rnEvent(`${nm}: the edit didn't compile for it: ${e.message}`, 'bad'); return; }
    brt.srcs.set('ground', key);
    if (img.length > g.img_cap()) { rnEvent(`${nm}: the edited program is too big for it`, 'bad'); return; }
    new Uint8Array(g.memory.buffer, g.img_ptr(), img.length).set(img);
    const e = g.stage(img.length);
    rnEvent(`${nm}: ${e ? 'rejected the new program (error ' + e + ')' : 'self-tests passed; running the new program in the background first'}`, e ? 'bad' : '');
    brt.staging = true;
  }
}
// What the boards' loaders did since (shown in the Computers tab): swapped in, or fell back.
function boardsHostEvents() {
  for (const b of computers().boards) {
    const w = brt.inst.get(b.id); if (!w || !needsProgram(b)) continue;
    const e = w.host_event(); if (!e) continue;
    rnEvent(`${b.name}: ${HOST_EVENTS[e] || 'event ' + e}`, e === 3 ? 'good' : e === 1 ? '' : 'bad');
  }
  const e = brt.gnd ? brt.gnd.host_event() : 0;
  if (e) rnEvent(`${computers().ground.name}: ${(HOST_EVENTS[e] || 'event ' + e).replace('flies', 'runs').replace('flying', 'running')}`, e === 3 ? 'good' : e === 1 ? '' : 'bad');
}
const HOST_EVENTS = { 1: 'loaded the new program, flying it in the background', 2: 'rejected the new program', 3: 'flies the new program now', 4: 'the new program stopped: back to the one before', 5: 'even the built-in program stopped' };
// What the pilot asks the learning (the Learning panel, the throw): with a radio and the navigation it goes up the
// link as a command (the navigation passes it on, as dfb_pi does); otherwise straight to the learning's board.
function pilotLearnCmd(name) {
  if (brt.gnd && hasTask('nav') && hasTask('learn')) return radioCommand(2, [LN_CMD[name]]);
  return boardsLearnCmd(name);
}
// The learning task's commands, on its board.
function boardsLearnCmd(name) {
  const b = boardOf('learn'), w = b && brt.ready && brt.inst.get(b.id); if (!w) return -1;
  const r = w.learn_cmd(LN_CMD[name]); boardsReadViews(true); return r;
}

// The cargo task's step, 50 times a second on its board: the load switches in (each latch with one fitted reads
// whether something hangs from it), the latches out (cargo.js moves them), and what it says.
function cargoTick() {
  const b = boardOf('cargo'), w = b && brt.inst.get(b.id);
  if (!w || brt.t < brt.nextCargo - 1e-9) return;
  brt.nextCargo += 0.02;
  const ls = latches().slice(0, 8);
  const loaded = ls.reduce((m, l, i) => m | (latchLoaded(l) ? 1 << i : 0), 0), sw = ls.reduce((m, l, i) => m | (l.sense !== false ? 1 << i : 0), 0);
  cargoDrive(w.cargo_tick(0.02, brt.t, loaded, sw));
  const n = w.cargo_nmsg(); if (n !== brt.cargoN) { brt.cargoN = n; cargoLog(`${b.name}: ${cstr(w, w.cargo_msg_ptr())}`, 'board'); }
}
// Stop a pickup: with a radio, as a pilot would (the hold switch); without, on the navigation's board.
function pickupStop() {
  if (brt.gnd) { radioHold(); return; }
  const b = boardOf('nav'), w = b && brt.ready && brt.inst.get(b.id); if (w) w.pickup_stop();
}
// A latch command from the pilot (the buttons on the view, G): with a radio it goes up the link as a LATCH command
// (the command module queues it), otherwise straight to the cargo task's board, as over a cable. latch: 0… or −1 all;
// action: 0 open, 1 close, 2 toggle. Returns '' or why it can't.
function pilotCargoCmd(latch, action) {
  const b = boardOf('cargo');
  if (!b) return 'no board runs the Cargo task (Computers tab)';
  if (!cargo.power) return 'the drone has no power';
  if (brt.gnd) return radioCommand(3, [latch, action]) ? 'the command module has too many commands waiting' : '';
  const w = brt.ready && brt.inst.get(b.id); if (!w) return 'the boards aren\'t running';
  return w.cargo_cmd(latch, action) ? 'no such latch' : '';
}

/* ───────── frames between the tasks ───────── */
// Each goes over the serial link (LINK_DELAY) unless both tasks are on the same board.
function sendFrame(fromB, toB, kind, data) { if (toB) brt.q.push({ at: brt.t + linkDelay(fromB, toB), from: fromB, to: toB, kind, data }); }
// How late a frame from one board reaches another: at once on the same board; LINK_DELAY over the serial link; through
// an MQTT broker (the companion's link set to MQTT, hardware.js), each Wi-Fi hop's time with its jitter and, now and
// then, a burst of retries (10–40 ms), plus the broker's turn; frames stay in order each way, as TCP keeps them. The
// randomness is the world's radio seed's, so a flight replays the same.
function linkDelay(fromB, toB) {
  if (!fromB || !toB || fromB.id === toB.id) return 0;
  const C = computers(), other = BOARD_KINDS[fromB.kind]?.mcu ? toB : fromB;   // (the companion's end holds the link's settings)
  if (!linkMqtt(C, other)) return LINK_DELAY;
  const R = brt.mqttRng || (brt.mqttRng = mulberry32(seedHash(worldSeeds.radio, 'mqtt-link'))), hops = hardwareBus(C, other).mqttBroker === 'here' ? 1 : 2;
  let d = 0.0005;
  for (let h = 0; h < hops; h++) d += 0.0015 - 0.0015 * Math.log(1 - 0.999 * R()) + (R() < 0.02 ? 0.01 + 0.03 * R() : 0);
  const key = fromB.id + '>' + toB.id, last = (brt.mqttLast || (brt.mqttLast = {}))[key] || 0, at = Math.max(brt.t + d, last);
  brt.mqttLast[key] = at; return at - brt.t;
}
function deliverFrames() {
  const coreB = boardOf('core'), navB = boardOf('nav'), learnB = boardOf('learn'), superB = boardOf('super');
  for (let k = 0; k < brt.q.length;) {
    const m = brt.q[k]; if (m.at > brt.t + 1e-9) { k++; continue; }
    brt.q.splice(k, 1);
    const w = brt.inst.get(m.to.id); if (!w) continue;
    const n = frIn(w, m.data);
    if (m.kind === 'exc') w.fc_exc(n);
    else if (m.kind === 'tunealpha') { if (brt.autotune) brt.autotune.alpha = m.data; }
    else if (m.kind === 'navexc') w.nav_test_target(m.data[0], m.data[1]);
    else if (m.kind === 'tlm') w.tlm_unpack(n, brt.t);
    else if (m.kind === 'rc') w.rc_unpack(n, brt.t);
    else if (m.kind === 'cargo') w.cargo_cmd(m.data[0], m.data[1]);   // a pickup's request: close the latch
    else if (m.kind === 'fleet') w.fleet_in(n);                       // the peer table, for the fleet program (fleet.h)
    else if (m.kind === 'fleetout') w.fleet_apply(n, brt.t);         // what the fleet program publishes and sends
    else if (m.kind === 'bussub') w.bus_sub_in(m.from ? m.from.id : 0, n);   // the data bus (docs/topic-bus.md): what the other board wants
    else if (m.kind === 'bus') w.bus_in(n);                           // … and its topics
    else if (m.kind === 'model') {
      if (coreB && m.to.id === coreB.id && !w.fc_model(n)) brt.modelSig = JSON.stringify(Array.from(m.data));
      if (superB && m.to.id === superB.id) w.super_model(n);
    }
    else if (m.kind === 'set') {
      if (coreB && m.to.id === coreB.id) { flightRememberSettings(w, m.data); w.fc_set(n); setJointView(m.data); }
      if (navB && m.to.id === navB.id) w.nav_set(n);
      if (learnB && m.to.id === learnB.id) { frIn(w, m.data); w.learn_set(n); }
    } else if (m.kind === 'ltel') {
      if (learnB && m.to.id === learnB.id) {
        w.learn_ltel(n);
        const ne = w.learn_exc(); if (ne) sendFrame(learnB, coreB, 'exc', frOut(w, ne));
        const nm = w.learn_model(); if (nm) { const d = frOut(w, nm); sendFrame(learnB, coreB, 'model', d); if (superB) sendFrame(learnB, superB, 'model', d); }
        if (typeof atTelemetry === 'function') atTelemetry(m.data);
      }
      if (superB && m.to.id === superB.id) {
        frIn(w, m.data); w.super_ltel(n);
        const ns = w.super_set(); if (ns) { const d = frOut(w, ns); sendFrame(superB, coreB, 'set', d); if (navB) sendFrame(superB, navB, 'set', d); if (learnB) sendFrame(superB, learnB, 'set', d); }
      }
    }
  }
}
function setJointView(d) {   // where the supervisor told the flight core a stuck servo is (the simulator's view of what it believes)
  const nm = d[4], js = joints(); fc.jAng.clear();
  js.forEach((j, k) => { if (d[6 + 3 * nm + 2 * k] > 0.5) fc.jAng.set(j.id, d[7 + 3 * nm + 2 * k]); });
}
// The learning's and the supervisor's state for the screen, a few times a second.
function boardsReadViews(now) {
  if (!now && brt.t < brt.nextView) return; brt.nextView = brt.t + 0.2;
  const lb = boardOf('learn'), lw = lb && brt.inst.get(lb.id);
  if (lw && brt.ready) {
    const n = lw.learn_status(), o = new Float32Array(lw.memory.buffer, lw.fr_ptr(), n), nm = actuators().length, nj = joints().length, ni = o[17];
    const motors = [], js = [], B = [];
    let k = 24;
    for (let i = 0; i < nm; i++, k += 4) motors.push({ measured: o[k] > 0.5, tau: o[k + 1], curve: o[k + 2], fit: o[k + 3] });
    for (let j = 0; j < nj; j++, k += 4) js.push({ measured: o[k] > 0.5, rate: o[k + 1], lag: o[k + 2], fit: o[k + 3] });
    for (let r = 0; r < 6; r++) { const row = []; for (let j = 0; j < ni; j++) row.push(o[k++]); B.push(row); }
    learn.view = { useLearned: o[0] > 0.5, keep: o[1] > 0.5, cal: o[2] > 0.5, calProg: o[3], held: o[4] > 0.5, segKind: o[5], segWho: o[6], left: o[7], thr: o[8], thrProg: o[9], pulseMotor: o[10],
      haveFit: o[11] > 0.5, fit: { rot: o[12], force: o[13], descRot: o[14], descForce: o[15] }, refining: o[16] > 0.5, n: ni, holdPulses: o[18] > 0.5, thenCal: o[19] > 0.5, holdServos: o[20] > 0.5,
      accepted: o[k] > 0.5, adaptation: o[k + 1], confidence: o[k + 2], updates: o[k + 3], rollbacks: o[k + 4], motors, joints: js, B };
    learn.msg = brt.learnErr || cstr(lw, lw.learn_msg_ptr(), 480);
  } else learn.view = null;
  const sb = boardOf('super'), sw = sb && brt.inst.get(sb.id);
  if (sw && brt.ready) {
    const n = sw.super_status(), o = new Float32Array(sw.memory.buffer, sw.fr_ptr(), n), nm = actuators().length, nj = joints().length;
    const v = { mode: o[0], why: o[1], margin: o[3], rpOk: o[4] > 0.5, yawOk: o[5] > 0.5, soc: o[6], cells: o[7], lim: { speed: o[8], lean: o[9], accel: o[10] }, seq: o[11], motors: [], joints: [] };
    let k = 12;
    for (let i = 0; i < nm; i++, k += 9) v.motors.push({ state: o[k], on: o[k + 1] > 0.5, eff: o[k + 2], cap: o[k + 3], why: o[k + 4], val: o[k + 5], temp: o[k + 6] > -900 ? o[k + 6] : null, eta: o[k + 7], conf: o[k + 8] });
    for (let j = 0; j < nj; j++, k += 4) v.joints.push({ off: o[k] > 0.5, angle: o[k + 1], why: o[k + 2], val: o[k + 3] });
    v.motors.forEach((m, i) => { m.whyText = m.why ? cstr(sw, sw.super_motor_why(i), 120) : ''; });
    v.modeWhy = cstr(sw, sw.super_mode_why(), 96);
    v.log = []; for (let i = 0, ln = sw.super_log_n(); i < ln; i++) v.log.push({ t: sw.super_log_t(i), tone: ['info', 'good', 'warn', 'bad'][sw.super_log_tone(i)] || 'info', msg: cstr(sw, sw.super_log_text(i), 160) });
    brt.superView = v;
  } else brt.superView = null;
}

/* ───────── each control step (1 kHz) ───────── */
const io = w => new Float32Array(w.memory.buffer, w.io_ptr(), 15 + 12 + 8 + 19);
const IO_OUT = 15, IO_STATE = 15 + 12 + 8;
// The simulator's motor test (Tune → Motor thrust): motor i at throttle u, straight to its ESC, as dfb_pi's "motor N T"
// does on the drone; it lasts half a second of simulated time unless asked again. Only on the ground and disarmed.
// '' when it's on (or stopped: i < 0), else why not.
function simBenchSet(i, u) {
  if (!brt.ready || !brt.inst.size) return 'the flight computers aren\'t running';
  if (i < 0) { if (brt.bench) { brt.bench = null; brt.benchEnd = true; } return ''; }
  if (!brt.bench && !brt.benchHold && (brt.fcState === 1 || brt.fcState === 2 || brt.pilot.phase !== 'ground' && brt.pilot.phase !== 'arming' && brt.pilot.phase !== 'armed')) return 'it\'s flying: land it (or reset it, R) first';
  if (!brt.bench && !brt.benchHold && S.v && Math.hypot(...S.v) > 0.3) return 'it\'s moving: wait until it sits still on the ground';
  const u1 = clamp(u, 0, 1), same = brt.bench && brt.bench.i === i && Math.abs(brt.bench.u - u1) < 1e-6;
  brt.bench = { i, u: u1, until: brt.t + 0.5, since: same ? brt.bench.since : brt.t }; return '';
}
// The scale set up for a test (Tune → Motor thrust open with the motors-off reading taken): the pilot stays on the
// ground, disarmed, between the motors' tests too. Off: it flies as before.
function simBenchHold(on) { brt.benchHold = on === 'rope' ? 'rope' : !!on; if (!on) simBenchSet(-1, 0); }
// How long the motor test has run as it is now [simulated s] (−1: none), so a reading waits for the motor to settle.
const simBenchAge = () => brt.bench ? brt.t - brt.bench.since : -1;
const simBenchLive = () => brt.bench && brt.t <= brt.bench.until ? brt.bench : (brt.bench && (brt.bench = null, brt.benchEnd = true), null);
// The rope spin test in the simulator (Tune → Rope spin test; spin_core.c on the learning's board, as dfb_pi runs it):
// the drone held as on a rope (free to turn, nothing else: simBenchHold('rope')), every motor at base and the two
// spin directions stepped against each other. '' when started, else why not.
function simSpinStart(base, step, half) {
  if (!brt.ready || !brt.inst.size) return 'the flight computers aren\'t running';
  const b = boardOf('learn') || boardOf('super'), w = b && brt.inst.get(b.id);
  if (!w) return 'needs the flight core\'s telemetry, which goes to the learning or the supervisor (Computers tab)';
  if (brt.spin) return 'a rope test is running already';
  if (brt.fcState === 1 || brt.fcState === 2) return 'it\'s flying: land it (or reset it, R) first';
  const yaw = fcAirframe().motors.map(m => m.cols[0][5]);
  simBenchHold('rope'); frIn(w, yaw);
  if (w.spin_start(yaw.length, base, step, half, brt.t)) { simBenchHold(false); return cstr(w, w.spin_text(), 300).replace(/^spintest:\s*/, ''); }
  brt.spin = { w, board: b, kind: 'spin' };
  return '';
}
function simSpinStop() { if (brt.spin) { if (brt.spin.kind === 'lift') brt.spin.w.lift_stop(); else brt.spin.w.spin_stop(); } }
// The rope lift test (spin_core.c's lift_*): every motor rising together from base until it lifts off the rope, then
// short pulses above that. '' when started, else why not.
function simLiftStart(base, top, rate, step) {
  if (!brt.ready || !brt.inst.size) return 'the flight computers aren\'t running';
  const b = boardOf('learn') || boardOf('super'), w = b && brt.inst.get(b.id);
  if (!w) return 'needs the flight core\'s telemetry, which goes to the learning or the supervisor (Computers tab)';
  if (brt.spin) return 'a rope test is running already';
  if (brt.fcState === 1 || brt.fcState === 2) return 'it\'s flying: land it (or reset it, R) first';
  simBenchHold('rope');
  if (w.lift_start(actuators().length, base, top, rate, step, brt.t)) { simBenchHold(false); return cstr(w, w.lift_text(), 300).replace(/^lifttest:\s*/, ''); }
  brt.spin = { w, board: b, kind: 'lift' };
  return '';
}
function simLiftStatus() { const b = boardOf('learn') || boardOf('super'), w = b && brt.inst.get(b.id); return w ? { phase: w.lift_phase(), text: cstr(w, w.lift_text(), 300) } : null; }
// How it goes: { phase (spin_core.h), text, result: { delay, lag, gain, r2, ok, peak } once fitted }, or null.
function simSpinStatus() {
  const b = boardOf('learn') || boardOf('super'), w = b && brt.inst.get(b.id); if (!w) return null;
  const phase = w.spin_phase(), text = cstr(w, w.spin_text(), 300); let result = null;
  if (phase === 4 || phase === 5) { const r = frOut(w, w.spin_result()); if (r[1] > 0) result = { delay: r[0], lag: r[1], gain: r[2], r2: r[3], ok: !!r[4], peak: r[5] }; }
  return { phase, text, result };
}
function fcSend(cmd, delay) { brt.toCore.push({ at: brt.t + delay, cmd }); }
// World force [N], body torque about the believed rigid CoG [N m]. The known flag gives the
// simulator ideal knowledge of cable support; it is not a new physical tension sensor/transport.
const cableUnderLoad = () => !!pend.size && liveComps().some(c => c.type === 'hang' && (pend.get(c.id)?.Tn || 0) > .01);
function knownCableLoad() {
  const out = [0,0,0,0,0,0]; if (!pend.size) return out;
  const R = qmat(S.q), RT = m3T(R);
  for (const c of liveComps()) {
    if (c.type !== 'hang' || !c.known) continue;
    const st = pend.get(c.id); if (!st || st.Tn <= 0) continue;
    const pos = posNow(c), anchor = add(S.p,m3v(R,pos)), d = sub(st.p,anchor), L = nrm(d);
    if (L < c.length || L < 1e-9 || d[2] >= 0) continue;
    const weight = c.mass * G, supported = Math.min(weight, st.Tn * -d[2] / L);
    const f = [0,0,-supported], torque = crs(sub(pos,model.c),m3v(RT,f));
    out[2] -= supported; for (let k=0;k<3;k++) out[3+k] += torque[k];
  }
  return out;
}

function boardsControl(dt) {
  const coreB = boardOf('core'), navB = boardOf('nav'), learnB = boardOf('learn'), superB = boardOf('super');
  const acts = actuators();
  const idle = () => { for (const c of acts) { const st = act.get(c.id); if (st) setThrottle(c, st, 0, 0); } };
  if (!brt.ready || !coreB) { idle(); return; }
  brt.t += dt;
  for (const b of computers().boards) { const w = brt.inst.get(b.id); if (w) w.bus_time(brt.t); }   // (each board's clock: the bus stamps its topics with it)
  if (!cargo.power) {                                               // no battery connected on board: every board is dark (cargo.js)
    idle(); brt.fcState = 0; brt.fcWhy = 'no power: ' + powerWhy(); brt.navOut = null;
    const tlmB = boardOf('tlm'), tw = tlmB && brt.inst.get(tlmB.id);
    if (tw) radioTick(dt, tlmB, tw, coreB, navB, true);             // (the command module on the ground runs on, and hears nothing)
    return;
  }
  if (runtimeOn()) { runtimeStep(dt, coreB); return; }             // the design's own program, alone (software.js)
  const W = brt.inst.get(coreB.id), nav = navB && brt.inst.get(navB.id), same = navB && navB.id === coreB.id;
  // Simulator-only known static cable load: no carried weight while slack or supported by the ground.
  if (pend.size || brt.hadCableLoad) {
    const load = knownCableLoad(), external = cableUnderLoad() ? 1 : 0;
    if (learnB) brt.inst.get(learnB.id).learn_external_load(external);
    frIn(W, load); W.fc_payload(6);
    if (superB) { const sw = brt.inst.get(superB.id); frIn(sw, load); sw.super_payload(6); sw.super_external_load(external); }
    brt.hadCableLoad = !!pend.size;
  }
  throwHandTick(dt);
  if (brt.spin) {                                                     // the rope spin test: its throttles, as a motor test of every motor
    const sw = brt.spin.w, lift = brt.spin.kind === 'lift', n = lift ? sw.lift_tick(brt.t) : sw.spin_tick(brt.t), ph = lift ? sw.lift_phase() : sw.spin_phase();
    if (n) brt.bench = { vals: Array.from(frOut(sw, n)), until: brt.t + 0.5, since: brt.bench && brt.bench.vals ? brt.bench.since : brt.t };
    else if (lift ? ph < 1 || ph > 4 : ph < 1 || ph > 3) { brt.spin = null; simBenchHold(false); }   // (done: off the rope, it flies as before)
  }
  const bench = simBenchLive();
  if (bench || brt.benchHold) { const P = brt.pilot; P.arm = 0; P.fly = 0; P.thr = 0; P.phase = 'ground'; P.t = 0; }   // (a motor test, or the scale set up for one: the pilot waits, disarmed)
  else autoPilot(dt, !!navB);
  for (const b of computers().boards) { const w = brt.inst.get(b.id); if (w && needsProgram(b)) w.host_tick(dt); }   // the loaders' steps, on every board
  if (typeof peerStep === 'function') peerStep();                    // (the other drones: what its peer end sends, what reached it)
  deliverFrames();
  const tlmB = boardOf('tlm'), tw = tlmB && brt.inst.get(tlmB.id);
  if (tw) radioTick(dt, tlmB, tw, coreB, navB);
  cargoTick();
  busStep();

  // The flight core: commands that have arrived, then a step on the newest IMU sample.
  while (brt.toCore.length && brt.toCore[0].at <= brt.t + 1e-9) {
    const c = brt.toCore.shift().cmd;
    if (bench) continue;                                               // (a motor test has the flight core: the others wait)
    new Float32Array(W.memory.buffer, W.cmd_ptr(), 12).set([c.arm, c.roll || 0, c.pitch || 0, c.yaw || 0, c.throttle || 0, -1, 0, c.guided ? 1 : 0, ...(c.acc || [0, 0, 0]), c.heading || 0]);
    W.fc_command();
  }
  if (bench || brt.benchEnd) {                                         // the motor test as a command (dfb_pi's motor N T): disarmed, one motor
    const cmdv = new Float32Array(W.memory.buffer, W.cmd_ptr(), 12);
    const key = bench ? (bench.vals ? 'all' : bench.i) : null;
    if (bench && brt.benchSent != null && brt.benchSent !== key) { cmdv.set([0, 0, 0, 0, 0, -1, 0, 0, 0, 0, 0, 0]); W.fc_command(); }   // (another motor: the test off first, as on the drone)
    if (bench && bench.vals) { frIn(W, bench.vals); W.fc_bench(bench.vals.length); }   // (every motor at its own: RN_LINK_BENCH_TEST)
    else { cmdv.set([0, 0, 0, 0, 0, bench ? bench.i : -1, bench ? bench.u : 0, 0, 0, 0, 0, 0]); W.fc_command(); }
    brt.benchEnd = false; brt.benchSent = key;
  }
  const drv = est.drv || {};
  brt.coreElapsed += dt;
  const coreDt = brt.coreElapsed;
  if (!brt.out || coreDt + 1e-9 >= 1 / boardTaskHz(coreB, 'core')) {
    brt.coreElapsed = 0;
    const b = io(W);
    const baro = drv.baro && drv.baroTs !== brt.baroTs; if (baro) brt.baroTs = drv.baroTs;
    b.set([...(est.haveImu ? est.fGyro : [0, 0, 0]), ...(est.haveImu ? est.fAccel : [0, 0, 0]), est.haveImu ? 1 : 0, coreDt, fc.vComp && hread.b.V > 1 ? hread.b.V : 0,
      baro ? drv.baro.alt : 0, baro ? 1 : 0, ...(drv.mag || [0, 0, 0]), drv.mag ? 1 : 0], 0);
    flightApplyLimits(W, fc.vComp && hread.b.V > 1 ? hread.b.V : 0, acts);
    W.fc_tick();
    acts.forEach((c, i) => { const st = act.get(c.id); if (st) { const u = S.crashed || wiredTo(c) !== coreB ? 0 : b[IO_OUT + i]; setThrottle(c, st, u, u); } });
    joints().forEach((j, k) => { const st = jst.get(j.id); if (st && wiredTo(j) === coreB) st.thCmd = b[IO_OUT + 12 + k]; });
    const s = b.subarray(IO_STATE);
    est.q = [s[0], s[1], s[2], s[3]]; est.R = qmat(est.q); est.w = [s[4], s[5], s[6]];
    brt.out = { attOk: s[9] > 0.5, alt: s[14], haveAlt: s[15] > 0.5, vz: s[13], tau: [s[16], s[17], s[18]], sat: acts.some((c, i) => b[IO_OUT + i] >= Math.max(.001, flightDuty(c) - .005)) };
    const st = W.state(); if (st !== brt.fcState || (S.steps % 400 === 0)) { brt.fcState = st; brt.fcWhy = cstr(W, W.why_ptr()); }
  }
  if (brt.fcState === 3 && thr) thr = null;   // crashed: the throw is over
  if (brt.staging && S.steps % 100 === 0) boardsHostEvents();

  // Telemetry to the learning and the supervisor, 200 times a second; the health sensors to the supervisor's board.
  if ((learnB || superB) && brt.t >= brt.nextLtel - 1e-9) {
    brt.nextLtel += 0.005;
    const d = frOut(W, W.fc_ltel());
    if (learnB && typeof atBusy === 'function' && atBusy() && brt.autotune.loop === 'att') sendFrame(coreB, learnB, 'tunealpha', frOut(W, W.fc_tuning_sample()));
    if (learnB) sendFrame(coreB, learnB, 'ltel', d);
    if (superB && (!learnB || superB.id !== learnB.id)) sendFrame(coreB, superB, 'ltel', d);   // (on one board, one frame serves both)
    if (brt.spin) { frIn(brt.spin.w, d); if (brt.spin.kind === 'lift') brt.spin.w.lift_ltel(d.length, brt.t); else brt.spin.w.spin_ltel(d.length, brt.t); }   // (the rope tests, on the same board as the learning)
  }
  if (superB && brt.t >= brt.nextHealth) { brt.nextHealth = brt.t + 0.1; const sw = brt.inst.get(superB.id), h = healthReadings(); if (sw) { frIn(sw, h); sw.super_health(h.length); } }
  deliverFrames();
  boardsReadViews();

  // Telemetry to the navigation, 100 times a second (over the link, or within the board).
  if (navB && brt.t >= brt.nextTel) {
    brt.nextTel += 0.01;
    const tel = { q: est.q.slice(), w: est.w.slice(), acc: est.haveImu ? est.fAccel.slice() : [0, 0, 9.81], att: brt.out.attOk, alt: brt.out.alt, haveAlt: brt.out.haveAlt, ts: brt.t };
    brt.toNav.push({ at: brt.t + linkDelay(coreB, navB), tel });
  }
  while (brt.toNav.length && brt.toNav[0].at <= brt.t + 1e-9) brt.tel = brt.toNav.shift().tel;

  // The navigation, 100 times a second, on the newest telemetry and its own sensors.
  if (nav && brt.t >= brt.nextNav) {
    const ndt = 0.01; brt.nextNav += ndt;
    const T = brt.tel, a = new Float32Array(nav.memory.buffer, nav.nio_ptr(), 41 + 14);
    const home = brt.home || S.p, sp = [setpoint.x - home[0], setpoint.y - home[1], setpoint.z - home[2]];
    const fix = drv.fix, flow = drv.flow;
    const useFix = fix && wiredTo(fix.c) === navB, useFlow = flow && wiredTo(flow.c) === navB;
    const baroNav = T && T.haveAlt;
    a.set([...(T ? T.q : [1, 0, 0, 0]), ...(T ? T.w : [0, 0, 0]), ...(T ? T.acc : [0, 0, 9.81]), T && T.att ? 1 : 0,
      baroNav ? 1 : 0, baroNav ? T.alt : 0, T ? brt.t - T.ts : 0,
      useFix ? 1 : 0, ...(useFix ? fix.p : [0, 0, 0]), ...(useFix ? fix.v : [0, 0, 0]), useFix ? S.t - fix.ts : 0,
      useFlow ? 1 : 0, ...(useFlow ? flow.flow : [0, 0]), useFlow ? flow.range : 0, useFlow ? flow.q : 0, useFlow ? S.t - flow.ts : 0,
      ...sp, ...pilot.vref, setpoint.yaw * D2R, brt.pilot.fly ? 1 : 0, ndt], 0);
    if (tw && useFix && fix.ts !== brt.gpsTs) {                     // the GPS, as the navigation's board reads it: into its telemetry
      brt.gpsTs = fix.ts; const lat = 41 + fix.p[0] / 6371000 * R2D, lon = 29 - fix.p[1] / (6371000 * Math.cos(41 * D2R)) * R2D;
      nav.tlm_gps(lat, lon, 100 + fix.p[2], Math.hypot(fix.v[0], fix.v[1]), (Math.atan2(-fix.v[1], fix.v[0]) * R2D + 360) % 360, 12, brt.t);
    }
    if (tw) nav.who_core(brt.fcState === 1 || brt.fcState === 2 ? 1 : 0);   // (the flight core armed, as dfb_pi has it from the ESP32)
    const err = tw ? nav.nav_tick_radio(brt.t) : nav.nav_tick();
    const o = new Float32Array(nav.memory.buffer, nav.nio_ptr(), 41 + 14 + 12).subarray(41);
    brt.navOut = { acc: [o[0], o[1], o[2]], heading: o[3], fly: o[4] > 0.5, p: [o[5], o[6], o[7]], v: [o[8], o[9], o[10]], haveHome: o[11] > 0.5, ready: o[12] > 0.5, landed: o[13] > 0.5, err,
      guard: o[22] | 0, guardTarget: [o[23], o[24], o[25]] };   // (the map's guard: 1 slowed, 2 the target cut short, docs/map-navigation.md)
    if (!tw && (brt.navOut.guard & 2) && brt.home && pilot.vref.some(v => v !== 0)) { setpoint.x = brt.home[0] + o[23]; setpoint.y = brt.home[1] + o[24]; setpoint.z = brt.home[2] + o[25]; }   // (the simulator's pilot's target waits where the guard stopped it)
    if (tw) {
      brt.navOut.radio = { target: [o[14], o[15], o[16]], heading: o[17], arm: o[18] > 0.5, link: o[19] > 0.5, sticks: o[21] > 0.5 };   // (sticks: the radio's sticks fly it, as angle mode: rc_who)
      if (o[20] > 0.5) { const m = cstr(nav, nav.rc_msg_ptr()); if (m.startsWith('pickup')) cargoLog(`${navB.name}: ${m}`, 'board'); else rnEvent(`${navB.name}: ${m}`, 'warn'); }
      gsSyncTarget();
      const lr = nav.rc_learn_req(); if (lr) { const lname = Object.keys(LN_CMD).find(k => LN_CMD[k] === lr); if (lname) { boardsLearnCmd(lname); rnEvent(`${navB.name}: the radio asked the learning to ${lname === 'calibrate' ? 'calibrate' : lname}`, ''); } }   // (on the Pi, dfb_pi passes it on in-process)
    }
    if (brt.navOut.haveHome && !brt.home) brt.home = S.p.slice();   // where it took off: the nav's home, in the world
    {   // a pickup (pickup_core.c): its request to close the latch goes to the cargo task's board; its target is the one shown
      const pr = nav.pk_req(), cgB = boardOf('cargo');
      if (pr && cgB) sendFrame(navB, cgB, 'cargo', [(pr - 1) >> 2, (pr - 1) & 3]);
      if (!tw && nav.pk_said()) cargoLog(`${navB.name}: ${cstr(nav, nav.pk_msg_ptr())}`, 'board');
      brt.pickup = nav.pk_view(); const v = new Float32Array(nav.memory.buffer, nav.fr_ptr(), 4);
      if (brt.pickup && !tw && brt.home) { setpoint.x = brt.home[0] + v[0]; setpoint.y = brt.home[1] + v[1]; setpoint.z = brt.home[2] + v[2]; }
    }
    {   // the fleet program (fleet.h): what it publishes and sends, to the peer end's board; what it says, to the pilot
      const fo = nav.fleet_take(); if (fo) sendFrame(navB, coreB, 'fleetout', frOut(nav, fo));
      if (!tw && nav.fleet_said()) rnEvent(`${navB.name}: ${cstr(nav, nav.fleet_msg_ptr())}`, '');
    }
    brt.navReady = brt.navOut.ready;
    if (S.steps % 400 === 0 || err) brt.navWhy = cstr(nav, nav.nav_why_ptr());
    // the command it sends the flight core (as dfb_pi.c does): arm, fly, the acceleration and heading
    const armNav = brt.navOut.landed ? 0 : tw ? (brt.navOut.radio.arm ? 1 : 0) : brt.pilot.arm;   // the supervisor landed it: it disarms
    if (tw && brt.navOut.radio.sticks) {}                           // the sticks fly it (position lost, or the fly switch off): radio_stick below
    else if (!err && T) fcSend({ arm: armNav, throttle: brt.navOut.fly ? 1 : 0, guided: 1, acc: brt.navOut.acc, heading: brt.navOut.heading }, linkDelay(navB, coreB));
    else if (!T) fcSend({ arm: 0, throttle: 0, guided: 1, acc: [0, 0, 0], heading: 0 }, linkDelay(navB, coreB));   // announcing itself, disarmed
  }
  if (navB && typeof mapperStep === 'function') mapperStep();     // the simulated mapper's map and fixes (sim-mapper.js)
  // Without navigation: the pilot's sticks, 50 times a second (a radio, or fly.py over USB).
  if (!navB && !tw && brt.t >= brt.nextStick) { brt.nextStick += 0.02; fcSend(stickCommand(), 0.002); }

  // What the flight software believes, for the view and the panels.
  if (brt.navOut && brt.navOut.haveHome) { est.p = add(brt.home, brt.navOut.p); est.v = brt.navOut.v.slice(); est.havePos = true; }
  else { est.p = S.p.slice(); est.v = [0, 0, brt.out.vz]; est.havePos = false; }
}

/* ───────── text commands: the drone card's buttons, a typed line ───────── */
const txtIn = (w, s) => { const b = new TextEncoder().encode(String(s).slice(0, 400) + '\0'); new Uint8Array(w.memory.buffer, w.txt_ptr(), b.length).set(b); };
// A line that came up the radio to the receiver's board, as the drone's Pi (runner/pi/dfb_pi.c) takes it: level and
// safety (and esp32 LINE, the ESP32's settings lines) go to the flight core's board, whose answer (fc_text.c: what
// the ESP32's settings lines answer) goes back down the radio as a message. The Pi's other commands are the Pi's:
// here the design's files (piText). Each answer goes down as dfb_pi's do; a file's pieces say nothing.
function droneText(tlmB, tw, coreB, line) {
  let s = line.trim(); const esp = s.startsWith('esp32 '); if (esp) s = s.slice(6).trim();
  const cw = coreB && brt.inst.get(coreB.id);
  const say = (r, sev = 6) => { txtIn(tw, r.length > 168 ? r.slice(0, 165) + '...' : r); tw.tlm_say(sev); };
  const pi = tlmB && BOARD_KINDS[tlmB.kind] && !BOARD_KINDS[tlmB.kind].mcu;
  const own = pi && !esp ? piText(tw, s) : null;
  if (own) {
    if (own.log) linkLog('↑', 'cmd', `text: ${line}`, `${tlmB.name} answered: ${own.say.join(' · ')}`, '');
    for (const r of own.say) say(r);
    return;
  }
  if (esp && s === 'reboot') {                                         // (as flight.c's: there's no ESP32 here to start again)
    linkLog('↑', 'cmd', `text: ${line}`, `${tlmB.name} passed it on: the simulator's flight core runs on`, '');
    say('esp32: rebooting (the simulator\'s flight core runs on)'); return;
  }
  let reply;
  if (!cw) reply = 'no flight core on the drone';
  else { txtIn(cw, s); reply = cw.fc_text() ? cstr(cw, cw.txt_ptr(), 200) : `the simulator doesn't have "${s}": it has level, level none, level R,P[,Y], level yaw Y, safety on|off, safety, status`; }
  linkLog('↑', 'cmd', `text: ${line}`, `${tlmB.name} took it; ${coreB && coreB.id !== tlmB.id ? coreB.name + ' answered' : 'it answered'}: ${reply}`, '');
  say(reply);
}
// The CRC-32 the files are checked with (runner/rn.c rn_crc32, zlib's).
const CRC_T = (() => { const t = new Uint32Array(256); for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; } return t; })();
function crc32(b) { let c = 0xFFFFFFFF; for (let i = 0; i < b.length; i++) c = CRC_T[(c ^ b[i]) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; }
// The simulated Pi's folder: the files sent up (file_rx.h), kept until the page is closed, as the real Pi's are on its disk.
const simPiFiles = new Map();
// The navigation's map (docs/map-navigation.md): a map file, or a map command (mapfix, mapguard, map), to the board the
// navigation runs on, as dfb_pi gives them to its own. A fix's time is the board's clock (brt.t), as the mapper stamps it.
const MAP_FILE = 'map.dmp';
const simNavInst = () => { const b = boardOf('nav'); return b ? brt.inst.get(b.id) : null; };
function simMapLoad(bytes) {
  const nav = simNavInst(); if (!nav || !nav.nav_map_file) return 'map: no navigation on the drone to take it';
  if (bytes.length > 32768) return 'map: over the 32 KB a file may be';
  new Uint8Array(nav.memory.buffer, nav.file_ptr(), bytes.length).set(bytes);
  nav.nav_map_file(bytes.length); return cstr(nav, nav.txt_ptr(), 200);
}
function simMapText(s) {
  const nav = simNavInst(); if (!nav || !nav.nav_map_text) return null;
  txtIn(nav, s); return nav.nav_map_text(brt.t) ? cstr(nav, nav.txt_ptr(), 200) : null;
}
// The simulated ESP32's settings (KEY → VALUE, as `show` gives them): what it was last given, as the real one keeps
// its flash. Both start, once a page, as the design is then (installed with it); Upload settings changes them; later
// edits to the design don't, so Compare with the drone shows them until the next upload.
let simEspSettings = null;
function simDroneSeed() {
  if (simEspSettings || typeof dcDesignSettings !== 'function') return;   // (once, and only once the page has it all)
  try { simEspSettings = dcDesignSettings(); } catch (e) { simEspSettings = new Map(); }
  try { if (!simPiFiles.size && typeof cardUploadFiles === 'function') for (const f of cardUploadFiles()) simPiFiles.set(f.name, f.data); } catch (e) { /* (a design with wiring problems: no files yet) */ }
}
// What the simulated ESP32 answers to show: its settings on one line, its sensors' on the next (as flight.c says them).
function simEspShow() {
  const S = simEspSettings || new Map(), prof = ['imu', 'baro', 'mag'], main = [...S].filter(([k]) => !prof.includes(k));
  return [main.map(([k, v]) => `${k}=${v}`).join(' '), 'sensor profiles: ' + prof.map(k => `${k}=${S.get(k) ?? '-1,0'}`).join(' '),
    'IMU: the simulator\'s; flying the design\'s airframe (the simulator\'s flight core)'].join('\n') + '\n';
}
const simArmed = () => brt.fcState === 1 || brt.fcState === 2;        // (the flight core armed or in its failsafe: fc_core.h)
const WIRING_KEEP = ['link_uart', 'baud'];                           // (dfb_pi's KEEP_KEYS: its own link to the ESP32)
// The Pi's own commands for the design's files, as dfb_pi.c design_line answers them: { say: [answers], log } or null
// (not one of them). The ESP32's side of them as the simulator has it: its settings are the design's, its flight core
// already flies the design's airframe, so wiring and airframe are checked and said, not applied.
function piText(tw, s) {
  const m = /^file (\S+) (\d+) ([0-9a-fA-F]{1,8})$/.exec(s), have = m && simPiFiles.get(m[1]);
  // (as dfb_pi.c: a file that ends in its own CRC-32 always has the CRC 2144df1c, so it's always sent again)
  if (have && have.length === +m[2] && crc32(have) === parseInt(m[3], 16) && parseInt(m[3], 16) !== 0x2144DF1C) return { say: [`file ${m[1]}: the same is here already`], log: true };
  if ((/^file( |$)/.test(s) || s.startsWith('fd ')) && tw.file_line) {
    txtIn(tw, s); const r = tw.file_line(), said = cstr(tw, tw.txt_ptr(), 200);
    if (r === 2) {
      const n = tw.file_size(), name = cstr(tw, tw.file_name(), 40);
      simPiFiles.set(name, new Uint8Array(tw.memory.buffer, tw.file_ptr(), n).slice());
      if (name === MAP_FILE) return { say: [`file ${name}: saved, ${n} bytes`, simMapLoad(simPiFiles.get(name))], log: true };   // (dfb_pi: the navigation takes it)
      return { say: [`file ${name}: saved, ${n} bytes`], log: true };
    }
    return { say: said ? [said] : [], log: !s.startsWith('fd ') || !!said };
  }
  let a;
  if (s === 'readout') {                                              // (dfb_pi: show to the ESP32, its answer kept as esp32.txt)
    simDroneSeed(); const b = new TextEncoder().encode(simEspShow()); simPiFiles.set('esp32.txt', b);
    return { say: ['readout: asking the ESP32 for its settings', `readout: esp32.txt ${b.length} ${crc32(b).toString(16).padStart(8, '0')}`], log: true };
  }
  if ((a = /^fget(?: +(\S+))?(?: +(\d+))?(?: +(-?\d+))?$/.exec(s))) {     // (dfb_pi: a file of its folder down: file_rx.h)
    simDroneSeed();
    const name = a[1], f = name && simPiFiles.get(name), P = 33;
    if (!name || !/^[A-Za-z0-9_-][A-Za-z0-9._-]{0,30}$/.test(name)) return { say: ['fget NAME [OFFSET [COUNT]]: a file in this folder'], log: true };
    if (!f) return { say: [`fget ${name}: no such file here`], log: true };
    if (a[2] == null) return { say: [`fget ${name}: ${f.length} ${crc32(f).toString(16).padStart(8, '0')}`], log: true };
    let off = +a[2]; const n = Math.max(1, Math.min(3, a[3] == null ? 3 : +a[3])), out = [];
    if (off % P) return { say: [`fget ${name}: ${off} isn't a piece's offset (multiples of ${P})`], log: true };
    for (; out.length < n && off < f.length; off += P) out.push(`fg:${off}:${cardUpB64(f.subarray(off, off + P))}`);
    return { say: out.length ? [out.join(' ')] : [`fget ${name}: ${off} is past its end (${f.length} bytes)`], log: false };
  }
  if ((a = /^wiring(?: (.*))?$/.exec(s))) {
    const name = (a[1] || '').trim() || 'wiring.txt', f = simPiFiles.get(name);
    if (simArmed()) return { say: ['wiring: disarm first'], log: true };
    if (!f) return { say: [`wiring: no ${name} here (send it first)`], log: true };
    const kept = new Set(); let n = 0, bad = 0;
    for (const raw of new TextDecoder().decode(f).split('\n')) {
      const l = raw.trim(); if (!l || l[0] === '#') continue;
      const k = l.indexOf('='); if (k < 0 || l.length > 126) { bad++; continue; }
      if (WIRING_KEEP.includes(l.slice(0, k))) { kept.add(l.slice(0, k)); continue; }
      n++; simDroneSeed(); simEspSettings.set(l.slice(0, k), l.slice(k + 1));   // (the simulated ESP32 keeps it, as the real one saves it)
    }
    if (!n) return { say: [`wiring: no settings lines in ${name}`], log: true };
    return { say: [`wiring: ${n} settings lines to the ESP32, then save${kept.size ? ` (kept as they are: ${[...kept].join(', ')})` : ''}${bad ? ' (skipped lines that aren\'t KEY=VALUE)' : ''}; it uses them after esp32 reboot`,
      'esp32: saved; reboot to use them (the simulator\'s wiring is the design\'s)'], log: true };
  }
  if (/^airframe( |$)/.test(s)) return { say: ['airframe: not any more: the ESP32 runs the project\'s program, which has its airframe in it'], log: true };   // (dfb_pi.c, the same)
  if (s === 'restart') return { say: [simArmed() ? 'restart: disarm first' : 'restart: the simulator\'s Pi runs the design\'s files already'], log: true };
  if (/^map(fix|guard|anchor)?( |$)/.test(s)) { const r = simMapText(s); return r == null ? null : { say: r ? [r] : [], log: !s.startsWith('mapfix') }; }   // (dfb_pi: the navigation's map commands)
  return null;
}

/* ───────── the radio: the receiver on the telemetry task's board ───────── */
// Each control step: the link's packets (link.js, and its model); what the receiver got goes to its board's UART; what the
// board wrote goes down. The tasks put their telemetry in every 10 ms; boards without the radio send theirs over
// the link every 50 ms; the channels go to the navigation's board 50 times a second, or (no navigation) the
// receiver's board makes the flight core's stick command.
function radioTick(dt, tlmB, tw, coreB, navB, droneOff = false) {
  radio.t = brt.t;
  if (radio.setup && (radio.setup.kind !== radioCfg.kind || (radio.setup.kind2 || '') !== (radioTwo() ? radioCfg2.kind : ''))) boardsRadioCfg();   // (the link changed without saying so: a saved one loaded after the start)
  const g = brt.gnd, two = radioTwo();
  const pk = two || !!radioModel().packets;                           // a packet link (or two links): each end's packet layer (plink.h) in its instance, no modules
  if (g) {                                                           // the command module: its step, every 4 ms
    g.host_tick(dt);
    if (two) radioModuleIn(g, 'gnd');                                // (two links: a module link's frames into the merger)
    if (pk) radioStackOut(g, 'gnd', brt.t);                          // what its packet layer has for it
    else if (radio.toGround.length) {                                // what the transmitter module handed it
      const rb = new Uint8Array(g.memory.buffer, g.rbuf_ptr(), 2048); let n = 0;
      let k = 0; for (; k < radio.toGround.length; k++) { const f = radio.toGround[k]; if (n + f.length > 2048) break; rb.set(f, n); n += f.length; }
      radio.toGround = radio.toGround.slice(k); g.gnd_from_radio(n, brt.t);   // (what didn't fit goes next step)
    }
    if (brt.t >= brt.nextGnd - 1e-9) {
      brt.nextGnd += 0.004;
      const I = groundInputs(brt.t), n = g.gnd_tick(I.held, I.has, I.ax[0], I.ax[1], I.ax[2], I.ax[3], brt.t, 0.004);
      if (n) { const b = Uint8Array.from(new Uint8Array(g.memory.buffer, g.rbuf_ptr(), n)); if (pk) g.plink_stack_in(n, brt.t); radioFromGround(b); }
    }
    if (brt.t >= brt.nextGsRead - 1e-9) { brt.nextGsRead += 0.1; gsRead(); }
  }
  radioStep(dt, brt.t, { gnd: g, drone: droneOff ? null : tw });
  if (droneOff) { radio.toBoard = []; if (radio2.parts.toBoard) radio2.parts.toBoard = []; return; }   // (nothing powers the receiver)
  if (two) radioModuleIn(tw, 'drone');
  if (pk) radioStackOut(tw, 'drone', brt.t);
  else if (radio.toBoard.length) {
    const rb = new Uint8Array(tw.memory.buffer, tw.rbuf_ptr(), 2048); let n = 0;
    let k = 0; for (; k < radio.toBoard.length; k++) { const f = radio.toBoard[k]; if (n + f.length > 2048) break; rb.set(f, n); n += f.length; }
    radio.toBoard = radio.toBoard.slice(k); tw.radio_in(n, brt.t);   // (what didn't fit goes next step)
  }
  { const tn = tw.rc_text_n(); if (tn < brt.textN) brt.textN = tn;   // each text command that came, in turn (several at once: a packet link's repeats)
    while (brt.textN < tn) { brt.textN = Math.max(brt.textN + 1, tn - 15); droneText(tlmB, tw, coreB, cstr(tw, tw.rc_text(brt.textN), 64)); } }
  if (brt.t >= brt.nextPub - 1e-9) {
    brt.nextPub += 0.01;
    const pack = brt.t >= brt.nextPack - 1e-9; if (pack) brt.nextPack += 0.05;
    for (const b of computers().boards) {
      const w = brt.inst.get(b.id); if (!w || !b.tasks.length) continue;
      w.tlm_publish((b.tasks.includes('core') ? 1 : 0) | (b.tasks.includes('nav') ? 2 : 0) | (b.tasks.includes('learn') ? 4 : 0) | (b.tasks.includes('super') ? 8 : 0) | (b.tasks.includes('cargo') ? 16 : 0), brt.t);
      if (pack && b.id !== tlmB.id) { const n = w.tlm_pack(); if (n) sendFrame(b, tlmB, 'tlm', frOut(w, n)); }
    }
  }
  if (brt.t >= brt.nextRadio - 1e-9) {
    brt.nextRadio += 0.005;
    const n = tw.radio_out(brt.t); if (n) { const b = Uint8Array.from(new Uint8Array(tw.memory.buffer, tw.rbuf_ptr(), n)); if (pk) tw.plink_stack_in(n, brt.t); radioFromDrone(b); }
  }
  if (brt.t >= brt.nextRc - 1e-9) {
    brt.nextRc += 0.02;
    if (navB && navB.id !== tlmB.id) sendFrame(tlmB, navB, 'rc', frOut(tw, tw.rc_pack(brt.t)));
    const cgB = boardOf('cargo');                                    // the latches' board takes the LATCH commands from these too
    if (cgB && cgB.id !== tlmB.id && (!navB || cgB.id !== navB.id)) sendFrame(tlmB, cgB, 'rc', frOut(tw, tw.rc_pack(brt.t)));
    if ((!navB || (brt.navOut && brt.navOut.radio && brt.navOut.radio.sticks)) && coreB && !tw.radio_stick(brt.t)) {   // angle mode, or the navigation's board says the sticks fly it: the sticks, while the channels come
      const c = new Float32Array(tw.memory.buffer, tw.cmd_ptr(), 5);
      fcSend({ arm: c[0], roll: c[1], pitch: c[2], yaw: c[3], throttle: c[4] }, linkDelay(tlmB, coreB));
    }
  }
}
// The ground station's target and the drone's: an edit of the target (the fields, Hold and Home buttons of the
// simulator) goes up as a "go to"; otherwise the target shown is the one the drone flies to (moved by the sticks).
let gsSet = { x: null, pending: null };
function gsSyncTarget() {
  const r = brt.navOut.radio, home = brt.home || spawnAt || [0, 0, 0];
  const tgt = [home[0] + r.target[0], home[1] + r.target[1], home[2] + r.target[2]], yaw = r.heading * R2D;
  const edited = gsSet.x == null || Math.abs(setpoint.x - gsSet.x) > 1e-6 || Math.abs(setpoint.y - gsSet.y) > 1e-6 || Math.abs(setpoint.z - gsSet.z) > 1e-6 || Math.abs(setpoint.yaw - gsSet.yaw) > 1e-6;
  if (edited) {
    radioCommand(1, [setpoint.x - home[0], setpoint.y - home[1], setpoint.z - home[2], setpoint.yaw * D2R]);
    gsSet.pending = { p: [setpoint.x, setpoint.y, setpoint.z], t: brt.t };
  } else if (gsSet.pending && (nrm(sub(tgt, gsSet.pending.p)) < 0.05 || brt.t - gsSet.pending.t > 3)) gsSet.pending = null;
  if (!gsSet.pending) { setpoint.x = tgt[0]; setpoint.y = tgt[1]; setpoint.z = tgt[2]; setpoint.yaw = ((yaw + 180) % 360 + 360) % 360 - 180; }
  Object.assign(gsSet, { x: setpoint.x, y: setpoint.y, z: setpoint.z, yaw: setpoint.yaw });
}

/* ───────── the pilot, as the simulator plays it ───────── */
// At each reset the drone sits on the ground; the simulator then does what you'd do: arm, and take off to the
// target height. With navigation it asks the navigation to fly (it takes off once its position has settled); without,
// it opens the throttle until the barometer shows the drone climbing past most of the target height.
// A throw start (with a learning task): held in the hand, armed with the motors off, the learning told a throw is
// coming; once the navigation (if any) has its position, the hand throws it and the learning flies it from there.
function autoPilot(dt, navigated) {
  const P = brt.pilot; P.t += dt;
  const att = brt.out && brt.out.attOk, throwing = !!thr;
  if (P.manual) { manualPilot(P, navigated, dt); return; }                // (the drone card's switches have it: drone-card.js)
  if (P.phase === 'ground' && P.t > 0.3 && att) { P.arm = 1; P.phase = 'arming'; P.t = 0; }
  if (P.phase === 'arming' && (P.t > 0.2 || (brt.fcState === 1 && P.t > 0.02))) {   // (on as soon as it's armed)
    if (brt.fcState !== 1) { if (P.t > 2) { P.phase = 'ground'; P.arm = 0; P.t = 0; } return; }   // didn't arm (the reason is shown): switch off and try again
    if (throwing) { P.phase = 'hand'; P.t = 0; P.fly = navigated ? 1 : 0; P.thr = navigated ? 0 : 0.5; pilotLearnCmd('throw'); return; }
    P.phase = 'takeoff'; P.t = 0; P.fly = navigated ? 1 : 0; P.thr = navigated ? 0 : 0.85;
  }
  if (P.phase === 'hand') {
    if (thr && thr.phase === 'hand' && P.t > 0.8 && (!navigated || (brt.navOut && brt.navOut.ready))) releaseThrow();
    if (!thr) P.phase = 'flying';   // caught itself (or crashed)
    return;
  }
  if (P.phase === 'takeoff') {
    if (navigated) { if (brt.navOut && brt.navOut.fly && est.havePos && est.p[2] > (brt.home ? brt.home[2] : 0) + 0.5 * (setpoint.z - (brt.home ? brt.home[2] : 0))) P.phase = 'flying'; return; }
    const h = brt.out && brt.out.haveAlt ? S.p[2] : null;   // (the barometer's height, as the flight core sees it, rises with the true one)
    if (h != null ? brt.out.alt - (P.alt0 ?? (P.alt0 = brt.out.alt)) > 0.6 * setpoint.z : P.t > 0.9) { P.thr = 0.5; P.phase = 'flying'; }
  } else if (P.phase !== 'takeoff') P.alt0 = null;
  if (brt.fcState === 0 && P.phase === 'flying') { P.phase = 'landed'; P.arm = 0; P.fly = 0; }
  // the ESCs cut out on a flat pack and it came down: switch off, as you would
  P.downT = P.phase === 'flying' && hb.lvc && S.p[2] - (terrain.boxes.length ? surfaceBelow(S.p) : 0) < 0.4 && nrm(S.v) < 0.2 ? (P.downT || 0) + dt : 0;
  if (P.downT > 2) { P.phase = 'landed'; P.arm = 0; P.fly = 0; P.thr = 0; P.flat = true; }
}
// The switches as the drone card set them (arm, take off, land), the rest as the simulator's pilot: armed, it idles on
// the ground until Take off; Land (angle mode) sinks it until it sits still on something, then idles; with navigation
// the navigation lands it. It didn't arm (the flight core's reason shows): the switch goes off again.
function manualPilot(P, navigated, dt) {
  if (P.phase === 'armed' && P.t > 2 && brt.fcState !== 1) { P.arm = 0; P.phase = 'ground'; P.t = 0; return; }
  if (P.phase === 'takeoff') {
    if (navigated) { if (brt.navOut && brt.navOut.fly && est.havePos && est.p[2] > (brt.home ? brt.home[2] : 0) + 0.5 * (setpoint.z - (brt.home ? brt.home[2] : 0))) P.phase = 'flying'; }
    else if (brt.out && brt.out.haveAlt ? brt.out.alt - (P.alt0 ?? (P.alt0 = brt.out.alt)) > 0.6 * setpoint.z : P.t > 0.9) { P.thr = 0.5; P.phase = 'flying'; }
  } else P.alt0 = null;
  if (P.phase === 'landing') {
    const sits = S.p[2] - (terrain.boxes.length ? surfaceBelow(S.p) : 0) < 0.25 && nrm(S.v) < 0.2;
    P.stillT = sits ? (P.stillT || 0) + dt : 0;
    if ((navigated && brt.navOut && brt.navOut.landed) || P.stillT > 1 || P.t > 30) { P.phase = 'landed'; P.thr = 0; P.fly = 0; }
  }
  if (brt.fcState === 0 && P.arm && P.phase !== 'armed' && P.phase !== 'ground') { P.phase = 'landed'; P.arm = 0; P.fly = 0; P.thr = 0; }   // (it disarmed itself)
}
// The sticks from the pilot keys (angle mode): the arrows lean, A/D turn, W/S climb or sink around the middle.
function stickCommand() {
  const P = brt.pilot, k = c => isHeld(c) ? 1 : 0, s = { gentle: 0.4, normal: 0.7, sport: 1 }[pilot.level] || 0.7;
  const flying = P.phase === 'flying' || P.phase === 'hand';
  return { arm: P.arm, pitch: s * (k('fwd') - k('back')), roll: s * (k('right') - k('left')), yaw: k('yawL') - k('yawR'),
    throttle: P.thr > 0 ? clamp((flying ? 0.5 : P.thr) + 0.35 * (k('up') - k('down')), 0.06, 1) : 0 };
}
const flightPhaseText = () => !brt.ready ? (brt.err || 'starting') : { ground: 'on the ground', arming: 'arming', armed: 'armed on the ground', landing: 'landing', takeoff: brt.navOut && !brt.navOut.ready ? 'waiting for its position to settle' : 'taking off', flying: 'flying', landed: brt.pilot.flat ? 'down: the battery is flat' : 'landed',
  hand: !thr || thr.phase === 'free' ? 'thrown' : thr.phase === 'toss' ? 'being thrown' : brt.navOut && !brt.navOut.ready ? 'in the hand, waiting for its position' : 'in the hand, motors off' }[brt.pilot.phase] || '';
