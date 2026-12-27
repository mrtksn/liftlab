'use strict';
// Flight computers: the boards on the drone, what each one runs, and what is wired to them. The design's flight
// program (docs/fc-runtime.md) has two parts, and each part is a job with a place of its own:
//   core   the ESP32's part (tick, 1 kHz): needs exact timing, so it runs on a microcontroller. At most one; unassigned
//          leaves the motors idle.
//   nav    the Pi's part (pi, 100 Hz), the flow camera, and the drone's end of the link: on a Linux computer. A drone without
//          one has it on the ground, over the link (the simulator only: software.js).
// The other jobs that have a place (the map, the floor map), what each needs and what goes along with which are in
// defaults/jobs.json; js/jobs.js says where each may go, and Computers → Architecture shows and moves them.
// In the simulator the ESP32's part runs as the ESP32's own C (runner/fc/rt_core.c, built into board.wasm), the Pi's
// part as the Pi's (software.js runtimeStep). The simulator only supplies what the hardware would: the sensors'
// readings, and the panel's knobs.
// On the ground: the computer this page connects through (GROUND, Ground tab).

// The kinds of board: their types (types.js, defaults/types/boards/), where each says what it is: a microcontroller or a
// Linux computer, its loop rate, its typical draw at 5 V (watts; the Power settings take a board's own figure instead),
// its pins and what it looks like.
const BOARD_KINDS = typesTable('boardKinds');
// The jobs that have a place of their own: board.tasks and ground.tasks name them
// (a job's own words for a robot that stays on the ground: its "driving")
for (const j of LL_DEFAULTS.jobs.jobs) for (const [k, ground] of Object.entries(j.driving || {})) { const fly = j[k]; Object.defineProperty(j, k, { enumerable: true, get: () => typeof robotFlies !== 'function' || robotFlies() ? fly : ground }); }
const TASKS = Object.fromEntries(LL_DEFAULTS.jobs.jobs.filter(j => j.needs && j.needs !== 'page').map(j => [j.id, { get label() { return j.label; }, get short() { return j.short; }, get what() { return j.about; }, hz: j.hz, needs: j.needs, react: j.react, first: j.first, mcuOnly: j.needs === 'mcu', linuxOnly: j.needs !== 'mcu', ground: !!j.runs.ground }]));
// The person's own jobs have a place too, by the name the flight program's panel has them by (rt-jobs.js JOB_PRE, jobs.js jobsOwn):
// 'my:slowNear'. One whose program isn't the design's any more keeps its place here and does nothing.
const TASK_OWN = /^my:[A-Za-z_$][\w$]{0,23}$/;
const taskOf = t => Object.hasOwn(TASKS, t) ? TASKS[t] : typeof jobOf === 'function' ? jobOf(t) || null : null;
const taskShort = t => taskOf(t)?.short || '';
// Whether a kind of board can do it. depth: the depth of a picture has to come before the job is late (a board type's depthTime)
const taskFits = (t, kind) => { const T = taskOf(t), K = BOARD_KINDS[kind]; return !!T && T.needs === 'mcu' ? !!K.mcu : !K.mcu && (T.needs !== 'depth' || K.depthTime > 0 && K.depthTime <= T.react); };
const boardTaskHz = (b, task) => task === 'core' ? boardLoopHz(b.kind) : taskOf(task).hz;   // (the board's own loop rate: its type's)
const BOARD_MAX = 4;

/* ───────── the configuration (part of the design) ───────── */
const defaultComputers = () => ({ boards: [
  { id: 1, kind: 'esp32', name: 'Flight controller', tasks: ['core'] },
  { id: 2, kind: 'pizero', name: 'Pi Zero', tasks: ['nav'] },
], ground: { kind: 'mac', name: 'Ground station' } });
function computers() {
  if (!cfg.computers || !Array.isArray(cfg.computers.boards) || !cfg.computers.boards.length) cfg.computers = fixComputers();   // (as an opened design's: saved and opened again it is the same)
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
  if (C.types && typeof typesAddDesign === 'function') typesAddDesign(C.types);   // (the types it brought: types.js)
  C.boards = C.boards.filter(b => BOARD_KINDS[b.kind] && !BOARD_KINDS[b.kind].groundOnly).slice(0, BOARD_MAX);
  const g = C.ground && BOARD_KINDS[C.ground.kind] && !BOARD_KINDS[C.ground.kind].mcu ? C.ground : { ...C.ground, kind: 'mac' };
  const btns = fixCardButtons(g.buttons), asked = Array.isArray(g.tasks) ? g.tasks : [];
  C.ground = { kind: g.kind, name: !g.name || g.name === 'Command module' ? 'Ground station' : String(g.name).slice(0, 24), ...(btns ? { buttons: btns } : {}) };
  if (!C.boards.some(b => BOARD_KINDS[b.kind].mcu)) { C.boards = C.boards.slice(0, BOARD_MAX - 1); C.boards.unshift({ id: 0, kind: 'esp32', name: 'Flight controller', tasks: [] }); }   // (room made for it)
  const own = new Set(), ids = new Set(); let id = Math.max(Number.isInteger(C.nextBoardId) ? C.nextBoardId : 1, ...C.boards.map(b => Number.isInteger(b.id) ? b.id + 1 : 1));
  for (const b of C.boards) {
    if (!Number.isInteger(b.id) || b.id < 1 || ids.has(b.id)) { while (ids.has(id)) id++; b.id = id++; } ids.add(b.id);
    b.name = String(b.name || BOARD_KINDS[b.kind].label).slice(0, 24);
    const had = Array.isArray(b.tasks) ? b.tasks : [];
    b.tasks = Object.keys(TASKS).filter(t => had.includes(t) && taskFits(t, b.kind));
    b.own = BOARD_KINDS[b.kind].mcu ? [] : had.filter(t => TASK_OWN.test(t) && !own.has(t) && own.add(t));
    delete b.runs; delete b.apps;
  }
  C.nextBoardId = Math.max(id, ...C.boards.map(b => b.id + 1));
  // each job in one place: where it is, else where it goes at first (first: 'ground'), else a board that can, else the ground
  const down = [];
  for (const [t, T] of Object.entries(TASKS)) {
    const on = C.boards.filter(b => b.tasks.includes(t)); for (const b of on.slice(1)) b.tasks = b.tasks.filter(x => x !== t);
    if (on.length || t === 'core' && C.unassignedCore) continue;
    const b = T.ground && (asked.includes(t) || T.first === 'ground') ? null : C.boards.find(b => taskFits(t, b.kind));
    if (b) b.tasks = Object.keys(TASKS).filter(x => x === t || b.tasks.includes(x)); else if (T.ground) down.push(t);
  }
  C.ground.tasks = [...down, ...asked.filter(t => TASK_OWN.test(t) && !own.has(t) && own.add(t))];
  for (const b of C.boards) { b.tasks.push(...b.own); delete b.own; }
  // the stand-ins of the person's own jobs: a second computer that does the job too, and takes over when the first isn't heard
  const st = {}; for (const [t, at] of Object.entries(C.standIn && typeof C.standIn === 'object' ? C.standIn : {})) if (TASK_OWN.test(t) && (at === 'ground' || C.boards.some(b => b.id === at && !BOARD_KINDS[b.kind].mcu))) st[t] = at;
  if (Object.keys(st).length) C.standIn = st; else delete C.standIn;
  if (C.boards.some(b => b.tasks.includes('core'))) delete C.unassignedCore;
  delete C.radio; C.links = fixLinks(C.links);   // (the links to the ground: link.js)
  return C;
}
const boardOf = task => computers().boards.find(b => b.tasks.includes(task)) || null;
const onGround = (task, C = computers()) => !C.boards.some(b => b.tasks.includes(task)) && !!TASKS[task]?.ground;
// Which board a part is wired to: motors, servos, the IMU, compass and barometer to the flight controller; the GPS and
// the flow camera to the Pi.
function wiredTo(c) { return hardwareOwner(computers(), c); }
// flies: false when nothing that flies the simulated drone changed (its flight goes on)
function setComputers(C, why, flies = true) {
  cfg.computers = fixComputers(C); undoKey = 'computers:' + (why || '');
  if (flies) doReset(); save(); syncFlightUi();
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
  const b = boardOf('core'); if (!b) { brt.err = robotSays('no board runs the flight program (Computers tab)'); return; }
  if (!runtimeOn()) { brt.err = actuators().length || joints().length ? robotSays('this design has no program (Flight program tab)') : 'no motors yet'; return; }
  brt.w ||= new WebAssembly.Instance(brt.module, { env: BOARD_ENV }).exports;
  brt.ready = !rtStartBoard(brt.w, b);
}
// Each control step (1 kHz)
function boardsControl(dt) {
  const b = boardOf('core'), live = brt.ready && b && cargo.power;
  if (brt.ready) brt.t += dt;
  if (!live) {   // (no board, or nothing powers it: nothing drives its motors)
    brt.fcState = 0;
    for (const c of actuators()) { const st = act.get(c.id); if (st) st.cmd = 0; }
    if (brt.ready) for (const j of joints()) { const st = jst.get(j.id); if (st) { st.cmd = NaN; st.fb = null; } }
    return;
  }
  runtimeStep(dt, b);
  motorEncStep(dt); motorBusStep();   // (what its motors say, and its motor buses' next turns)
}
