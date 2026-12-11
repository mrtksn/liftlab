'use strict';
// Flight computers: the boards on the drone, what each one runs, and what is wired to them. The design's flight
// program (docs/fc-runtime.md) has two parts, and each part has a board:
//   core   the ESP32's part (tick, 1 kHz): needs exact timing, so it runs on a microcontroller. At most one; unassigned
//          leaves the motors idle.
//   nav    the Pi's part (pi, 100 Hz), the flow camera, and the drone's end of the link: on a Linux computer.
// In the simulator the ESP32's part runs as the ESP32's own C (runner/fc/rt_core.c, built into board.wasm), the Pi's
// part as the Pi's (software.js runtimeStep). The simulator only supplies what the hardware would: the sensors'
// readings, and the panel's knobs.
// On the ground: the computer this page connects through (GROUND, Ground tab).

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
const TASKS = {
  core: { label: 'Flight program', hz: 1000, mcuOnly: true, what: 'The program\'s fast part, at the board\'s loop rate: it reads the sensors and drives the motors and servos.' },
  nav: { label: 'Pi program, camera and link', hz: 100, linuxOnly: true, what: 'The program\'s slow part (position, take-off, landing), the flow camera, and the drone\'s end of the link.' },
};
const taskFits = (t, kind) => !(TASKS[t].mcuOnly && !BOARD_KINDS[kind].mcu) && !(TASKS[t].linuxOnly && BOARD_KINDS[kind].mcu);
const boardTaskHz = (b, task) => task === 'core' && b.kind === 'c3' ? 250 : TASKS[task].hz;
const BOARD_MAX = 4;

/* ───────── the configuration (part of the design) ───────── */
const defaultComputers = () => ({ boards: [
  { id: 1, kind: 'esp32', name: 'Flight controller', tasks: ['core'] },
  { id: 2, kind: 'pizero', name: 'Pi Zero', tasks: ['nav'] },
], ground: { kind: 'mac', name: 'Ground station' } });
function computers() {
  if (!cfg.computers || !Array.isArray(cfg.computers.boards) || !cfg.computers.boards.length) cfg.computers = defaultComputers();
  return cfg.computers;
}
// The drone card's buttons (drone-card.js), the ground station's: what each does (act), its label (and its label while
// on, for the switches), the text a "send" sends to the drone, and whether a second press is wanted (confirm).
const CARD_ACTS = ['arm', 'fly', 'hold', 'home', 'knob', 'send', 'upload', 'compare'];
const CARD_TEXT_MAX = 400;   // (dfb_pi's text commands)
const CARD_BUTTONS_DEFAULT = LL_DEFAULTS.settings.cardButtons;   // (defaults/settings.json)
function fixCardButtons(list) {
  if (!Array.isArray(list)) return null;
  const txt = (s, n) => String(s ?? '').replace(/[^\x20-\x7e]/g, '').trim().slice(0, n);
  // (saved before 2026-12-11: "level" is the program's own Set level now; the Pi refuses the old flight stack's others)
  const was = b => b && b.act === 'send' && /^level$/.test(String(b.cmd).trim()) ? { label: /^level( here)?$/i.test(String(b.label).trim()) ? 'Set level' : b.label, act: 'knob', knob: 'setLevel', confirm: true } : b;
  const gone = b => b.act === 'send' && /^(level|safety|health)\b/.test(String(b.cmd).trim());
  return list.map(was).filter(b => b && CARD_ACTS.includes(b.act) && !gone(b)).slice(0, 24).map(b => {
    // (Send wiring was Upload settings, and Upload design; a button with no label of its own says what it does)
    let label = txt(b.label, 24);
    if (b.act === 'upload' && (!label || /^upload( design| settings)?$/i.test(label))) label = 'Send wiring';
    const o = { label: label || b.act, act: b.act };
    if ((b.act === 'arm' || b.act === 'fly') && txt(b.on, 24)) o.on = txt(b.on, 24);
    if (b.act === 'send') o.cmd = txt(b.cmd, CARD_TEXT_MAX);
    if (b.act === 'knob') o.knob = /^[A-Za-z_$][\w$]*$/.test(b.knob || '') ? b.knob : 'setLevel';
    if (b.confirm) o.confirm = true;
    return o;
  });
}
// Keep it valid: known kinds, each part of the program on one board that can run it. Designs from when LiftLab had a
// flight control of its own name more duties than these (learning, the radio …): those are dropped.
function fixComputers(C) {
  C = C && Array.isArray(C.boards) ? JSON.parse(JSON.stringify(C)) : defaultComputers();
  C.boards = C.boards.filter(b => BOARD_KINDS[b.kind] && !BOARD_KINDS[b.kind].groundOnly).slice(0, BOARD_MAX);
  const g = C.ground && BOARD_KINDS[C.ground.kind] && !BOARD_KINDS[C.ground.kind].mcu ? C.ground : { ...C.ground, kind: 'mac' };
  const btns = fixCardButtons(g.buttons);
  C.ground = { kind: g.kind, name: !g.name || g.name === 'Command module' ? 'Ground station' : String(g.name).slice(0, 24), ...(btns ? { buttons: btns } : {}) };
  if (!C.boards.some(b => BOARD_KINDS[b.kind].mcu)) { C.boards = C.boards.slice(0, BOARD_MAX - 1); C.boards.unshift({ id: 0, kind: 'esp32', name: 'Flight controller', tasks: [] }); }   // (room made for it)
  const ids = new Set(); let id = Math.max(Number.isInteger(C.nextBoardId) ? C.nextBoardId : 1, ...C.boards.map(b => Number.isInteger(b.id) ? b.id + 1 : 1));
  for (const b of C.boards) {
    if (!Number.isInteger(b.id) || b.id < 1 || ids.has(b.id)) { while (ids.has(id)) id++; b.id = id++; } ids.add(b.id);
    b.name = String(b.name || BOARD_KINDS[b.kind].label).slice(0, 24);
    b.tasks = Object.keys(TASKS).filter(t => (b.tasks || []).includes(t) && taskFits(t, b.kind));
    delete b.runs; delete b.apps;
  }
  C.nextBoardId = Math.max(id, ...C.boards.map(b => b.id + 1));
  for (const t of Object.keys(TASKS)) {
    const on = C.boards.filter(b => b.tasks.includes(t)); for (const b of on.slice(1)) b.tasks = b.tasks.filter(x => x !== t);
    if (!on.length && !(t === 'core' && C.unassignedCore)) { const b = C.boards.find(b => taskFits(t, b.kind)); if (b) b.tasks = Object.keys(TASKS).filter(x => x === t || b.tasks.includes(x)); }
  }
  if (C.boards.some(b => b.tasks.includes('core'))) delete C.unassignedCore;
  delete C.radio; C.links = fixLinks(C.links);   // (the links to the ground: link.js)
  return C;
}
const boardOf = task => computers().boards.find(b => b.tasks.includes(task)) || null;
// Which board a part is wired to: motors, servos, the IMU, compass and barometer to the flight controller; the GPS and
// the flow camera to the Pi.
function wiredTo(c) { return hardwareOwner(computers(), c); }
function setComputers(C, why) {
  cfg.computers = fixComputers(C); undoKey = 'computers:' + (why || '');
  doReset(); save(); syncFlightUi();
}

/* ───────── the simulated flight controller ───────── */
// rt: the program running on it (software.js rtStartBoard); ready: it runs; err: why it doesn't; fcState: 1 while it flies
// (0: it panicked or waits for Run)
let brt = { module: null, err: '', w: null, ready: false, t: 0, rt: null, fcState: 0 };
const BOARD_ENV = { pow: Math.pow, atan2: Math.atan2, sin: Math.sin, cos: Math.cos, tan: Math.tan, asin: Math.asin, acos: Math.acos, atan: Math.atan, exp: Math.exp, log: Math.log };
let boardsModulePromise = null;
function boardsLoad() {   // compile the module once (instances are then made at once)
  if (brt.module || brt.loading) return brt.loading;
  if (typeof WebAssembly !== 'object') { brt.err = 'this browser has no WebAssembly: the simulated flight controller can\'t run'; return null; }
  boardsModulePromise ||= WebAssembly.compile(Uint8Array.from(atob(BOARD_WASM_B64), c => c.charCodeAt(0)));
  const owner = brt, callback = fn => window.runDroneCallback(owner, fn);
  brt.loading = boardsModulePromise.then(m => { owner.module = m; callback(resetSim); }, e => { owner.err = 'the simulated flight controller didn\'t load: ' + e.message; });
  return brt.loading;
}
const cstr = (w, ptr, max = 64) => { const b = new Uint8Array(w.memory.buffer, ptr, max); let n = 0; while (n < max && b[n]) n++; return new TextDecoder().decode(b.slice(0, n)); };
const frIn = (w, data) => { new Float32Array(w.memory.buffer, w.fr_ptr(), data.length).set(data); return data.length; };
// Start it: at each reset, as if powered on with the design's program
function boardsStart() {
  Object.assign(brt, { ready: false, t: 0, rt: null, err: '', fcState: 0 });
  if (!brt.module) { boardsLoad(); brt.err = brt.err || 'starting the flight computers…'; return; }
  const b = boardOf('core'); if (!b) { brt.err = 'no board runs the flight program (Computers tab)'; return; }
  if (!runtimeOn()) { brt.err = actuators().length ? 'this design has no flight program (Flight program tab)' : 'no motors to fly with'; return; }
  brt.w ||= new WebAssembly.Instance(brt.module, { env: BOARD_ENV }).exports;
  brt.ready = !rtStartBoard(brt.w, b);
}
// Each control step (1 kHz)
function boardsControl(dt) {
  const b = boardOf('core'), live = brt.ready && b && cargo.power;
  if (brt.ready) brt.t += dt;
  if (!live) { brt.fcState = 0; for (const c of actuators()) { const st = act.get(c.id); if (st) setThrottle(c, st, 0, 0); } return; }   // (no board, or nothing powers it)
  runtimeStep(dt, b);
}
