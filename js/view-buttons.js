'use strict';
// The buttons on the 3D view, and the keys. Nothing about them is fixed: what LiftLab starts with is a preset
// (defaults/view-buttons.json), and Settings on the view (view-settings.js) changes, adds and removes them.
// docs/view-buttons.md
//
// A button: { id, act, at, x, y, w, h, name, on, shape, color, confirm, hint, icon, cmd, to }
//   act     what it does: one of LiftLab's own (VB_FN), one with a part of its own ("level:sport", "view:top"), a control
//           of the flight program by its name ("knob:setLevel"), or by its part in flying, whatever the program calls it
//           ("arm", "up": the configuration's "flight")
//   at      where it hangs: "bar" (the row at the top right, in the list's order), or an edge or corner of the view: t, m
//           or b, then l, c or r. x and y are from there [px] (from the middle: of the button's own middle), so a
//           button keeps its place as the view changes size
//   name    its title, when it isn't the function's own; on: its title while it is on
//   shape   pill (none), rounded, square, circle.   color: a colour of the design ("good"), or "#rrggbb"
//   confirm "always", or "drone": press twice, always or when it goes to the real drone
//   hint    whether its key shows on it (when it isn't said: on the pads only).   icon: false: without its icon
//   cmd     the text of a command.   to: what a slider is set to
// Neighbours of one set (the configuration's "sets") are drawn as one, on one piece of glass, unless one has a shape or a colour
// of its own or they are being arranged.
// Full and Phone (ui-mode.js) each have their own buttons. The keys belong to the functions, not to the buttons: a
// button that's gone leaves its key working.

const VB_DEF = LL_DEFAULTS.viewButtons, VB_LS = 'liftlab.view-buttons', VB_GAP = 6, VB_PAD = 3 /* round a set */, VB_LEAST = { w: 18, h: 16 };
const VB_SHAPES = { pill: 'Pill', rounded: 'Rounded', square: 'Square', circle: 'Circle' };
const vb = { own: { full: null, phone: null }, keys: {}, saved: [], sticks: null, down: new Map(), ask: null, edit: false, sel: null, drag: null, sig: '', nodes: new Map(), lift: { t: 0, b: 0 } };
const vbScreen = () => phoneMode() ? 'phone' : 'full';

/* ───────── what a button can do ───────── */
const VB_ICON = {
  pause: '<svg viewBox="0 0 16 16" aria-hidden="true"><rect x="3.5" y="2.5" width="3" height="11" rx="1"/><rect x="9.5" y="2.5" width="3" height="11" rx="1"/></svg>',
  play: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M4.5 2.6v10.8a.6.6 0 0 0 .9.5l8.3-5.4a.6.6 0 0 0 0-1L5.4 2.1a.6.6 0 0 0-.9.5z"/></svg>',
  reset: '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M3.2 6.3A5 5 0 1 1 3 9.6" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"/><path d="M2.2 2.6v4.2h4.2" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round"/></svg>',
  mute: '<svg viewBox="0 0 16 16" aria-hidden="true" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"><path d="M2.5 6h2.2L8 3.2v9.6L4.7 10H2.5z"/><path d="m10.5 6 3.5 4m0-4-3.5 4" fill="none"/></svg>',
  sound: '<svg viewBox="0 0 16 16" aria-hidden="true" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"><path d="M2.5 6h2.2L8 3.2v9.6L4.7 10H2.5z"/><path d="M10.6 5.6a3.4 3.4 0 0 1 0 4.8M12.4 3.8a6 6 0 0 1 0 8.4" fill="none"/></svg>',
  float: '<svg viewBox="0 0 16 16" aria-hidden="true" stroke="currentColor" stroke-width="1.5" stroke-linejoin="round"><rect x="1.5" y="2.5" width="13" height="11" rx="1.5" fill="none"/><rect x="8" y="8.5" width="5" height="3.5" rx=".6"/></svg>',
  rec: '<span class="rec-dot"></span>',
};
const VB_GROUPS = { drone: 'Drone', level: 'How far the keys go', sim: 'Simulation', view: '3D view', layer: 'What the view shows', other: 'Other' };
// Each: name (its title), word (its name in a list, where the title alone doesn't say), what (what it does), group.
//   down(src), up(src, fire)   held; or press(item), once.   on(): it is on (a switch); named: the title says it, `on` its title then
//   knobs: the program's controls it works; stick: held, one of the sticks; choice: one of several, on while it is the one
//   gone(): why it isn't there now ('' when it is).   any: without a drone selected too; always: while a design is edited too
//   extra(): what it adds to is on (faint when not)
//   icon(on), bare: the icon alone; text(): a title that changes; tip(): what it does, now
// LiftLab's own. What the flight program does isn't here: vbFlightFn, vbKnobFn
const VB_FN = {};
Object.assign(VB_FN, {
  run: { name: 'Run', what: 'Runs its program: the outputs go to the motors', group: 'drone', press: () => vbCtl('run') },
  stop: { name: 'Stop motors', what: 'Every motor stops now, in flight too', group: 'drone', press: () => hdrStop() },
  speeds: { name: '⚙', word: 'Set how far the keys go', what: 'Sets how far Gentle, Normal and Sport go, for this design', group: 'level', gone: () => vbNoSticks(), press: () => pilotSpeedsOpen() },
  goto: { name: 'Go to', what: 'Click a spot in the 3D view: it flies there, round what is in the way. From the ground it takes off first', group: 'drone', gone: () => goGone(), on: () => go.on, press: () => goSet(!go.on) },
  navigate: { name: 'Navigation', what: 'Maps the room from the camera as it flies, and keeps the drone off what is in the way. Room Survey on this computer makes the map', group: 'drone', gone: () => live.on || robotFlies() || vbPanel()?.slow !== false ? '' : vbNone('slow part, on a Pi, to find its way by'), on: () => live.on, press: () => liveSet(!live.on) },
  latch: { name: 'Latch', what: 'The chosen latch: drop what it holds, or grab what\'s in reach', group: 'drone', gone: () => latches().length ? '' : 'the design has no latch', press: () => cargoKey() },
  pause: { name: 'Run or pause', icon: () => VB_ICON[running ? 'pause' : 'play'], bare: true, what: 'Runs and pauses the simulation', group: 'sim', any: true, always: true, press: () => simToggle(),
    tip: () => (running ? 'Pause' : 'Run') , more: () => droneOn() ? 'The simulation is paused while connected: the 3D view, the battery tile, the Flight charts and Ground use the drone’s readings.' : '' },
  reset: { name: 'Reset', icon: () => VB_ICON.reset, bare: true, what: 'Starts the selected drone\'s flight again. Held: every drone\'s', group: 'sim', any: true, always: true, down: () => resetDown(), up: (src, fire) => resetUp(fire, false),
    word: 'Reset', label: () => fleet.selected ? robotSays('Reset selected drone') : 'Reset all drones', tip: () => fleet.selected ? robotSays('Reset the selected drone. Hold to reset all drones') : 'Reset all drones' },
  poke: { name: 'Poke', what: 'Hold to charge, release to poke. Longer hold, harder poke', group: 'sim', down: src => pokeStart(src), up: (src, fire) => pokeEnd(src, fire), text: () => poke.src ? `Poke ${Math.round(pokeCharge() * 100)}%` : null, tip: () => poke.last },
  record: { name: 'Record', icon: () => VB_ICON.rec, named: 'Stop', what: 'Starts every flight again and records your inputs, to replay them later over the same map', group: 'sim', on: () => rec.on, press: () => rec.on ? recordStop() : recordStart(),
    text: () => rec.on ? 'Stop ' + fmtT(fleet.steps * PDT) : null, tip: () => rec.on ? 'Stop recording and keep it' : '' },
  replay: { name: 'Replay', icon: () => VB_ICON.play, what: 'Plays a recording over the same map', group: 'sim', press: () => { if (replay.rec) replayStart(); }, off: () => rec.on || !replay.rec, tip: () => replay.rec ? `Replay ${replay.rec.name} over the same map (its seeds and environment too)` : 'Nothing recorded yet' },
  edit: { name: 'Edit', what: 'Select parts and move or rotate them in the view', group: 'view', always: true, on: () => editMode, press: () => setEditMode(!editMode) },
  follow: { name: 'Follow', what: 'Keep the camera on the drone as it flies. Off: it looks at the target', tip: () => robotFlies() ? '' : 'Keep the camera on the robot as it moves. Off: it looks at where it started', group: 'view', always: true, on: () => view.follow, press: () => { view.follow = !view.follow; if (!view.follow) view.chase = false; } },
  chase: { name: 'Chase', what: 'Follow it from behind', group: 'view', always: true, extra: () => view.follow, on: () => view.chase, press: () => { view.chase = !view.chase; if (view.chase) view.follow = true; } },   // (more of Follow: not without it)
  sound: { name: 'Sound', icon: on => VB_ICON[on ? 'sound' : 'mute'], bare: true, what: 'The sound of the drones and the map', group: 'view', any: true, always: true, on: () => snd.on, press: () => setSound(!snd.on), tip: () => snd.on ? 'Sound is on: click to mute' : robotSays('Sound is off: turn it on to hear the drones and the map') },
  float: { name: 'Float the 3D view', icon: () => VB_ICON.float, bare: true, what: 'Float the 3D view: a small window over the panels, which take the whole width', group: 'view', any: true, always: true, on: () => UI_PANELS.floating, press: () => UI_PANELS.float(),
    label: () => UI_PANELS.floating ? 'Dock the 3D view' : 'Float the 3D view' },
  center: { name: 'Center view', what: 'The drone back in the middle of the view', group: 'view', any: true, always: true, press: () => centerCamera() },
  proj: { name: 'Ortho', what: 'Without foreshortening (orthographic), or with (perspective)', group: 'view', any: true, always: true, on: () => camera.isOrthographicCamera, press: () => setProjection(camera.isOrthographicCamera ? 'persp' : 'ortho') },
  nextview: { name: 'Next view', what: 'Steps through Top, Front, Side and Iso', group: 'view', any: true, always: true, press: () => viewNext() },
  torque: { name: 'Torque', what: 'The torque arrows', group: 'layer', any: true, always: true, on: () => view.rtorque || view.ntorque, press: () => toggleTorque() },
  cmd: { name: 'Command', what: 'Sends a line of text to the drone\'s Pi', group: 'drone', confirm: 'drone', gone: () => cardDrone() ? '' : 'shown while the drone is connected', press: x => vbCommand(x.cmd) },
  label: { name: '', word: 'Label', what: 'Text, no button. Without a name of its own it says what the sticks around it do', group: 'other', still: true },
});
const VB_VIEWS = { top: ['Top', 'From above'], front: ['Front', 'From the front'], right: ['Side', 'From the right side'], iso: ['Iso', 'Isometric, from front-right and above'] };
const vbMade = new Map();   // the ones with a part of their own, made once
function vbFn(act) {
  if (Object.hasOwn(VB_FN, act)) return VB_FN[act];
  const P = vbPanel(); if (vb.panel !== P) { vb.panel = P; vbMade.clear(); }   // (another program: its controls)
  if (Object.hasOwn(VB_DEF.flight, act)) { if (!vbMade.has(act)) vbMade.set(act, vbFlightFn(act, VB_DEF.flight[act])); return vbMade.get(act); }
  const i = act.indexOf(':'), kind = act.slice(0, i), of = act.slice(i + 1); if (i < 1 || !of) return null;
  if (vbMade.has(act)) return vbMade.get(act);
  let F = null;
  if (kind === 'level' && PILOT_LEVELS[of]) F = { name: PILOT_LEVELS[of].label, choice: true, group: 'level', gone: () => vbNoSticks(), what: 'How far the keys move the sticks', on: () => pilot.level === of, press: () => userAction('level', of), tip: () => `The keys move the sticks to ${Math.round(pilotSpeed(of).stick * 100)}%` };
  else if (kind === 'speed' && +of > 0 && +of <= 8) F = { name: of + 'x', word: 'Speed ' + of + 'x', choice: true, group: 'sim', any: true, always: true, what: `The simulation at ${of === '1' ? 'real time' : of + ' of real time'}`, on: () => speed === +of, press: () => setSpeed(+of) };
  else if (kind === 'view' && VB_VIEWS[of]) F = { name: VB_VIEWS[of][0], word: VB_VIEWS[of][0] + ' view', group: 'view', any: true, always: true, what: VB_VIEWS[of][1], press: () => snapView(of) };
  else if (kind === 'layer' && LAYERS.some(L => L.key === of)) { const L = LAYERS.find(L => L.key === of); F = { name: L.label, group: 'layer', any: true, always: true, what: L.tip, on: () => view[of], press: () => setLayers({ [of]: !view[of] }) }; }
  else if (kind === 'knob') F = vbKnobFn(of);
  if (F) vbMade.set(act, F);
  return F;
}
/* ───────── the flight program's ───────── */
// Which controls there are is the program's to say: its panel (the FC lab's Panel) has them, their names, their groups,
// which of them are the sticks and which is its Arm. Before it runs, as the design has it.
function vbPanel() {
  const R = rtNow(); if (R?.C?.panel) return R.C.panel;
  const pr = softwareOf()?.project, src = pr?.panel ?? null, C = pr?.constants;
  if (vb.src !== src || vb.srcC !== C) { vb.src = src; vb.srcC = C; vb.parsed = null; if (src) try { vb.parsed = rtPanelOf(pr); } catch (e) {} }
  return vb.parsed;
}
const vbKnobs = () => (vbPanel()?.knobs || []).filter(k => k.kind !== 'pi' && !k.off);
const vbCap = s => s.charAt(0).toUpperCase() + s.slice(1);
const vbNone = what => vbPanel() ? `the program has no ${what}` : robotSays('the drone has no flight program');
const vbNoSticks = () => vbKnobs().some(k => k.stick) ? '' : vbNone('sticks');
const vbNow = k => +(rtNow()?.knobs?.[k.name] ?? k.value);
// Its sticks, and the controls it marks as its Arm, Take off...: the configuration's "flight" (docs/view-buttons.md) says
// what LiftLab adds to them, by their part and not by their name, so a button fits every program
// (its key works another stick with this program, stickAct: the button of that one shows it)
function vbFlightFn(act, D) {
  const P = vbPanel(), to = D.stick && P ? stickAct(act, P) : null, also = !!to && to !== act, moves = D.stick && P ? Object.keys(VB_DEF.flight).filter(a => stickAct(a, P) === act) : [act]; if (also) D = VB_DEF.flight[to];
  const knobs = vbKnobs().filter(k => D.stick ? D.stick.includes(k.stick) : k.pilot === D.pilot), k = knobs[0], name = !D.stick && k ? rtLabel(k) : D.name || vbCap(act);
  if (D.stick) return { name: D.title || name, word: name, axis: D.axis, what: `${D.about || name} while held`, group: 'program', stick: true, knobs, also, gone: () => also ? `${name} has a button of its own` : k ? '' : vbNone('such stick'), on: () => moves.some(isHeld), down: src => press(act, src), up: src => release(act, src) };
  return { name, named: D.on, what: D.about || `The program's ${name}`, group: k ? 'program' : 'drone', confirm: D.confirm, knobs, gone: () => k || (D.else === 'flyTo' && !droneOn() && flyToFits(brt.rt)) ? '' : vbNone(name),
    ...(k?.kind === 'switch' || D.on ? { on: () => rtPilotOn(D.pilot) } : {}), press: () => Object.hasOwn(USER_ACTIONS, act) ? userAction(act) : vbProg(act) };
}
// Any other, by its name: a button is pressed, a switch turned, a slider set to `to`
function vbKnobFn(name) {
  const k = vbKnobs().find(k => k.name === name); if (!k) return { name, group: 'program', what: `The program's ${name}`, knobs: [], gone: () => vbNone(name), press() {} };
  const F = { name: rtLabel(k), word: vbCap(k.label), group: 'program', knobs: [k], what: `The program's ${k.label}` };
  if (k.kind === 'slider') return { ...F, choice: true, what: `Sets the program's ${k.label}`, on: x => Math.abs(vbNow(k) - vbTo(x, k)) < 1e-9, press: x => vbKnobSet(k, vbTo(x, k), `set to ${rtFmt(vbTo(x, k))}`) };
  if (k.kind === 'switch') return { ...F, on: () => vbNow(k) > 0.5, press: () => { const on = vbNow(k) > 0.5; vbKnobSet(k, on ? 0 : 1, `switched ${on ? 'off' : 'on'}`); } };
  return { ...F, press: () => vbKnobSet(k, 1, 'pressed') };
}
// Everything a button can do, in groups: the program's controls in the program's own groups, then LiftLab's
function vbActions() {
  const P = vbPanel(), seen = new Set(), rank = { control: 0, tuning: 1, lab: 2 }, out = [];
  const add = (g, acts) => { const list = acts.filter(a => !seen.has(a) && vbFn(a) && seen.add(a)); if (list.length) out.push([g, list]); };
  const of = k => { const own = Object.keys(VB_DEF.flight).filter(a => { const D = VB_DEF.flight[a]; return D.stick ? D.stick.includes(k.stick) : k.pilot && D.pilot === k.pilot; }); return own.length ? own : ['knob:' + k.name]; };
  if (P) for (const G of rtTagged(P, {}).sort((a, b) => (rank[a.tab] ?? 0) - (rank[b.tab] ?? 0))) add(G.name ? `Program · ${G.name}` : 'Program', G.knobs.filter(k => k.kind !== 'pi' && !k.test).flatMap(of));
  const mine = [...Object.keys(VB_FN), ...Object.keys(VB_DEF.flight).filter(a => !vbFn(a).gone?.()), ...Object.keys(PILOT_LEVELS).map(k => 'level:' + k), ...['0.25', '0.5', '1'].map(v => 'speed:' + v), ...Object.keys(VB_VIEWS).map(k => 'view:' + k), ...LAYERS.map(L => 'layer:' + L.key)];
  for (const g in VB_GROUPS) add(robotSays(VB_GROUPS[g]), mine.filter(a => vbFn(a)?.group === g));
  return out;
}
// Where a control is read: the program's functions that tick and pi get to, each with its first line. [{ file, line }]
function vbPlaces(files, name) {
  const re = new RegExp(`\\bknobs\\.${name}(?![\\w$])`), out = [];
  for (const file of rtReached(files)) { const line = rtBare(files[file].replace(/\/\*[\s\S]*?\*\//g, c => c.replace(/[^\n]/g, ' '))).split('\n').findIndex(l => re.test(l)); if (line >= 0) out.push({ file, line: line + 1 }); }
  return out;
}
const vbTo = (x, k) => clamp(Number.isFinite(x?.to) ? x.to : k.value, k.min, k.max);
// To the real drone, or the simulator's: there it is an input, which a recording keeps
function vbKnobSet(k, v, did) {
  swKnobLog(`${k.label}: ${did}`); if (droneOn()) runtimeKnob(k.name, v); else userAction('knobs', { [k.name]: v });
}
function vbCtl(what) { swKnobLog(what === 'run' ? 'Run' : 'Stop motors'); if (droneOn()) runtimeCtl(what); else { userAction(what); if (what === 'run') vbSimOn(); } }
const vbSimOn = () => { if (!running && !logReplayOn()) simToggle(); };   // (a paused simulation would do nothing about it)
// The program's Arm, Take off... as the configuration says: "runs", it runs the program first; "after", what must be on
// before it. To the real drone as the drone's card does it.
function vbProg(act) {
  const D = VB_DEF.flight[act], p = rtPilotKnob(D.pilot), name = vbFn(act).name; if (!p) return;
  const on = rtPilotOn(D.pilot), st = runtimeState(), first = D.after && VB_DEF.flight[D.after];
  if (droneOn()) { swKnobLog(`${name}: ${on ? 'off' : 'on'}`); const why = cardProgPress(D.pilot); if (why) pressNote(name, why, 'warn'); return; }
  if (!on && first && rtPilotKnob(first.pilot) && !rtPilotOn(first.pilot)) { pressNote(name, `${vbFn(D.after).name} first`, 'warn'); return; }
  if (!on && D.runs && st) {
    if (st[0] === 'Error' || st[0] === 'No program') { pressNote(name, `the program can't run: ${st[1]}`, 'bad'); return; }
    if (st[0] !== 'Running') userAction('run');
  }
  p.R.launch = null; vbKnobSet(p.k, p.k.kind === 'button' ? 1 : on ? p.k.min : p.k.max, p.k.kind === 'button' ? 'pressed' : `switched ${on ? 'off' : 'on'}`);
  if (!on) vbSimOn();
}
// A command to the drone's Pi, and what it answers, in the banner over the view
function vbCommand(line) {
  const n0 = cardMsgN(), why = cardSend(line); if (why) { pressNote('Command', why, 'warn'); return; }
  pressNote(line, 'sent', '', false); let left = 25;
  const look = setInterval(() => { const got = cardMsgs(n0).at(-1); if (got) pressNote(line, got, '', false); if (got || !--left) { clearInterval(look); if (!got) pressNote(line, 'no answer from the drone', 'warn'); } }, 200);
}

/* ───────── the keys ───────── */
const VB_NO_KEY = /^(Escape|Tab|Enter|NumpadEnter|CapsLock|(Meta|Control|Alt|Shift)(Left|Right)|Numpad[013578]|F\d+)$/;   // (the page's own, and the views' numpad)
const keyCode = act => Object.hasOwn(vb.keys, act) ? vb.keys[act] : vb.sticks[act] || VB_DEF.keys[act] || null;
const keyActs = () => [...new Set([...Object.keys(vb.sticks), ...Object.keys(VB_DEF.keys), ...Object.keys(vb.keys)])];
const keyAct = code => keyActs().find(a => keyCode(a) === code) || null;
const keyIs = (e, act) => e.code === keyCode(act);
function keyName(code) {
  const own = { ArrowUp: '↑', ArrowDown: '↓', ArrowLeft: '←', ArrowRight: '→', Minus: '-', Equal: '=', BracketLeft: '[', BracketRight: ']', Semicolon: ';', Quote: '\'', Backquote: '`', Backslash: '\\', Comma: ',', Period: '.', Slash: '/' };
  return !code ? '' : own[code] || code.replace(/^(Key|Digit)/, '').replace(/^Numpad/, 'Num ').replace(/^(Page)(Up|Down)$/, '$1 $2');
}
const keyOf = act => keyName(keyCode(act));
// A key for a function (null: none). Another one that had it is left without: its name is returned.
function keySet(act, code) {
  const had = code && keyAct(code); if (had && had !== act) vb.keys[had] = null;
  if (code === (vb.sticks[act] || VB_DEF.keys[act] || null)) delete vb.keys[act]; else vb.keys[act] = code;
  vbKeysChanged(); return had && had !== act ? vbWord(had) : '';
}
const vbSticksAre = () => Object.keys(VB_DEF.keyPresets).find(k => Object.entries(VB_DEF.keyPresets[k].keys).every(([a, c]) => keyCode(a) === c)) || 'custom';
let keyLayout = 'handset';
// A set of stick keys (Handset, Game, Intuitive). The pads go with it: a button keeps its place and its key, and takes
// what that key does now.
function setKeyLayout(k, store = true) {
  const P = VB_DEF.keyPresets[k]; if (!P) return;
  releaseAll(); vb.down.clear();
  const before = Object.fromEntries(Object.keys(P.keys).map(a => [a, keyCode(a)]));
  for (const s in vb.own) if (vb.own[s]) vb.own[s].items = vbFollowKeys(vb.own[s].items, before, P.keys);
  const mine = Object.values(P.keys);
  for (const a in vb.keys) if (P.keys[a] || mine.includes(vb.keys[a])) delete vb.keys[a];
  vb.sticks = { ...P.keys };
  for (const a of Object.keys(VB_DEF.keys)) if (!Object.hasOwn(vb.keys, a) && mine.includes(VB_DEF.keys[a])) vb.keys[a] = null;
  vbKeysChanged(store);
}
function vbFollowKeys(items, from, to) {
  return items.map(x => { const code = from[x.act], act = code && Object.keys(to).find(a => to[a] === code); return act && act !== x.act ? { ...x, act } : x; });
}
function vbKeysChanged(store = true) {
  keyLayout = vbSticksAre(); if (store) vbSave();
  document.querySelectorAll('[data-keys]').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.keys === keyLayout)));
  const f = document.getElementById('fwdKey'); if (f) f.textContent = keyOf('fwd') || '–';
  vbRender(true); document.dispatchEvent(new Event('viewkeys'));
}

/* ───────── the configuration, kept in this browser ───────── */
const vbNum = (v, d, lo = -4000, hi = 4000) => Number.isFinite(+v) && v !== null && v !== '' ? clamp(Math.round(+v * 10) / 10, lo, hi) : d;
function vbItem(x, ids) {
  if (!x || typeof x !== 'object' || typeof x.act !== 'string' || (!vbFn(x.act))) return null;
  let id = typeof x.id === 'string' && /^[A-Za-z][\w-]{0,40}$/.test(x.id) ? x.id : 'vb1'; while (ids.has(id) || (id !== x.id && document.getElementById(id))) id = 'vb' + (1 + (+(/\d+$/.exec(id) || [0])[0]));
  ids.add(id);
  const o = { id, act: x.act, at: /^[tmb][lcr]$/.test(x.at) ? x.at : 'bar' }, str = (k, n) => { if (typeof x[k] === 'string') o[k] = x[k].slice(0, n); };
  o.x = vbNum(x.x, 0); o.y = vbNum(x.y, 0); o.w = vbNum(x.w, VB_DEF.size.w, VB_LEAST.w, 600); o.h = vbNum(x.h, VB_DEF.size.h, VB_LEAST.h, 400);
  str('name', 40); str('on', 40); str('cmd', 400);
  if (VB_SHAPES[x.shape] && x.shape !== 'pill') o.shape = x.shape;
  if (typeof x.color === 'string' && (/^#[0-9a-f]{6}$/i.test(x.color) || VB_DEF.colors.some(c => c.value === x.color))) o.color = x.color;
  if (x.confirm === 'always' || x.confirm === 'drone' || x.confirm === 'never') o.confirm = x.confirm;
  if (typeof x.hint === 'boolean') o.hint = x.hint; if (x.icon === false) o.icon = false;
  if (Number.isFinite(x.to)) o.to = x.to;
  return o;
}
const vbList = list => { const ids = new Set(); return (Array.isArray(list) ? list : []).slice(0, 80).map(x => vbItem(x, ids)).filter(Boolean); };
function vbLoad() {
  let s = null; try { s = JSON.parse(localStorage.getItem(VB_LS)); } catch (e) {}
  let k = null; try { k = localStorage.getItem('dfb-keys'); } catch (e) {}   // (the key layout chosen before the keys were kept here)
  vb.sticks = { ...(VB_DEF.keyPresets[s?.sticks] || VB_DEF.keyPresets[k] || VB_DEF.keyPresets.handset).keys };
  if (s?.v !== 1) return;
  for (const n of ['full', 'phone']) if (s[n]?.items) vb.own[n] = { w: vbNum(s[n].w, 0, 0, 9999), items: vbList(s[n].items) };
  for (const [a, c] of Object.entries(s.keys || {})) if (vbFn(a) && (c === null || (typeof c === 'string' && /^\w{2,20}$/.test(c)))) vb.keys[a] = c;
  if (Array.isArray(s.saved)) vb.saved = s.saved.filter(p => p && typeof p.name === 'string' && p.items).slice(0, 40).map(p => ({ name: p.name.slice(0, 40), w: vbNum(p.w, 0, 0, 9999), items: vbList(p.items) }));
}
function vbSave() {
  const sticks = Object.keys(VB_DEF.keyPresets).find(k => Object.entries(VB_DEF.keyPresets[k].keys).every(([a, c]) => vb.sticks[a] === c));
  try { localStorage.setItem(VB_LS, JSON.stringify({ v: 1, full: vb.own.full, phone: vb.own.phone, sticks, keys: vb.keys, saved: vb.saved })); } catch (e) {}
}
// A preset's buttons for this screen, its pads as the keys are now
const vbPreset = (k, screen = vbScreen()) => vbFollowKeys(vbList(VB_DEF.presets[k]?.[screen]), VB_DEF.keyPresets.handset.keys, Object.fromEntries(Object.keys(vb.sticks).map(a => [a, keyCode(a)])));
let vbStart = { sig: '', items: [] };
function vbItems() {
  const own = vb.own[vbScreen()]; if (own) return own.items;
  const more = (vbPanel()?.knobs || []).filter(k => k.view), sig = [vbScreen(), ...Object.keys(vb.sticks).map(a => a + keyCode(a)), ...more.map(k => k.name)].join();   // (the default ones: made once, again when the keys or the program's own change)
  if (vbStart.sig !== sig) { const items = vbPreset(VB_DEF.start); vbStart = { sig, items: vbList([...items, ...vbOwnRow(more, items)]) }; }
  return vbStart.items;
}
// The program's own (a knob's "view"): a row above the others in the middle
function vbOwnRow(knobs, items) {
  const wide = vbScreen() === 'phone' ? 100 : 64, w = Math.max(wide, ...knobs.map(k => Math.min(120, 24 + 7.5 * k.label.length))), y = Math.max(0, ...items.filter(x => x.at === 'bc').map(x => x.y + x.h)) + VB_GAP + 2 * VB_PAD;
  return knobs.map((k, i) => ({ id: 'knob-' + k.name.slice(0, 34), act: 'knob:' + k.name, at: 'bc', x: (i - (knobs.length - 1) / 2) * (w + VB_GAP), y, w, h: vbScreen() === 'phone' ? 36 : 28 }));
}
const vbHas = act => vbItems().some(x => x.act === act);
const vbById = id => vbItems().find(x => x.id === id) || null;

/* ───────── drawn ───────── */
const vbLayer = () => document.getElementById('viewBtns'), vbBar = () => document.getElementById('viewBar');
const vbWord = act => { const F = vbFn(act); return F ? F.word || F.name : act; };
const vbCond = x => x.confirm || vbFn(x.act)?.confirm || 'never';
const vbConfirms = x => vbCond(x) === 'always' || (vbCond(x) === 'drone' && droneOn());
// What a label without a name says: what the sticks beside it do, up and down first ("Alt, Turn")
function vbAround(x) {
  const P = vb.rects; if (!P?.has(x.id)) return ''; const at = P.get(x.id), cx = at.x + at.w / 2, cy = at.y + at.h / 2, out = [[], []];
  for (const o of vbItems()) {
    const axis = vbFn(o.act)?.axis, r = axis && P.get(o.id); if (!r) continue; const dx = Math.abs(r.x + r.w / 2 - cx), dy = Math.abs(r.y + r.h / 2 - cy);
    if (Math.max(dx - r.w / 2 - at.w / 2, dy - r.h / 2 - at.h / 2) < 14 && Math.min(dx, dy) < 14) out[dx < dy ? 0 : 1].push(axis);
  }
  return [...new Set([...out[0], ...out[1]])].join('\n');
}
function vbNode(x) {
  const F = vbFn(x.act), base = x.act.split(':');
  if (F.still) { const n = el('span', { class: 'vb vb-label', id: x.id, 'data-act': x.act }, el('span', { class: 'vb-t' })); vbLook(n, x); return n; }
  const n = UI.button({ class: 'btn vb', id: x.id, 'data-act': base[0] }, el('span', { class: 'vb-ic', hidden: '' }), el('span', { class: 'vb-t' }), el('kbd', { hidden: '' }));
  if (F.stick) n.dataset.ctrl = x.act;
  if (base[0] === 'level') n.dataset.level = base[1];
  n.addEventListener('mousedown', e => e.preventDefault());   // (a click leaves the keyboard with the view)
  n.addEventListener('contextmenu', e => { if (F.down || vb.edit) e.preventDefault(); });
  if (!F.down) { n.addEventListener('click', () => { if (!vb.edit) vbPress(x, n); }); return n; }
  // held: with the mouse or a finger, or Enter or Space on it
  let held = false; const isAct = e => e.key === 'Enter' || e.key === ' ', off = () => vb.edit || n.disabled;
  n.addEventListener('pointerdown', e => { if (off() || e.button !== 0) return; if (F.stick || x.act === 'poke') e.preventDefault(); if (x.act !== 'reset') try { n.setPointerCapture(e.pointerId); } catch (y) {} held = true; vbFn(x.act).down('ptr:' + e.pointerId); vbSync(); });
  const up = fire => e => { if (vb.edit) return; vbFn(x.act).up('ptr:' + e.pointerId, fire); setTimeout(() => { held = false; }, 0); vbSync(); };
  n.addEventListener('pointerup', up(true)); n.addEventListener('pointercancel', up(false)); n.addEventListener('lostpointercapture', up(true));
  if (x.act === 'reset') n.addEventListener('pointerleave', up(false));
  n.addEventListener('click', () => { const was = held; held = false; if (was || off()) return; vbFn(x.act).down('click'); setTimeout(() => { vbFn(x.act).up('click', true); vbSync(); }, F.stick ? 150 : 0); });   // (no pointer: a script, a screen reader)
  if (x.act === 'reset') return n;
  n.addEventListener('keydown', e => { if (!isAct(e) || off()) return; e.preventDefault(); e.stopPropagation(); if (!e.repeat) vbFn(x.act).down('kbd'); vbSync(); });
  n.addEventListener('keyup', e => { if (!isAct(e) || off()) return; e.preventDefault(); e.stopPropagation(); vbFn(x.act).up('kbd', true); vbSync(); });
  n.addEventListener('blur', () => { if (!vb.edit) vbFn(x.act).up('kbd', true); });
  return n;
}
// Its shape and colour. The text on a colour is the design's black or white, whichever reads better
function vbLook(n, x) {
  n.dataset.shape = x.shape || 'pill';
  if (!x.color) { delete n.dataset.color; n.style.removeProperty('--vb-c'); n.style.removeProperty('--vb-ink'); return; }
  n.dataset.color = ''; n.style.setProperty('--vb-c', x.color[0] === '#' ? x.color : `var(--${x.color})`);
  const probe = document.createElement('canvas').getContext('2d'); probe.fillStyle = x.color[0] === '#' ? x.color : getComputedStyle(document.documentElement).getPropertyValue('--' + x.color).trim() || 'gray';
  probe.fillRect(0, 0, 1, 1); const [r, g, b] = [...probe.getImageData(0, 0, 1, 1).data].map(v => { v /= 255; return v <= 0.04045 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4; });
  const L = 0.2126 * r + 0.7152 * g + 0.0722 * b; n.style.setProperty('--vb-ink', `var(--palette-bg-${1.05 / (L + 0.05) >= (L + 0.05) / 0.053 ? 'light' : 'dark'})`);
}
matchMedia('(prefers-color-scheme: dark)').addEventListener?.('change', () => vbRender(true));
// The set a button is drawn with, '' on its own
const vbSetOf = x => vb.edit || x.shape || x.color ? '' : Object.keys(VB_DEF.sets).find(k => VB_DEF.sets[k].includes(x.act.split(':')[0])) || '';
function vbRender(force = false) {
  const layer = vbLayer(), bar = vbBar(); if (!layer || !bar) return;
  const items = vbItems(), sig = vbScreen() + !!vb.edit + JSON.stringify(items); if (!force && sig === vb.sig) return;
  vb.sig = sig; vb.screen = vbScreen(); if (vb.nodes.size && !vb.drag) { releaseAll(); if (poke.src) pokeEnd(poke.src, false); }
  for (const n of vb.nodes.values()) n.remove(); vb.nodes.clear(); bar.textContent = '';
  let set = null;
  for (const x of items) {
    const n = vbNode(x), k = vbSetOf(x); vb.nodes.set(x.id, n); vbLook(n, x); if (x.at !== 'bar') { layer.append(n); continue; }
    if (!k) { set = null; bar.append(n); continue; }
    if (set?.dataset.set !== k) bar.append(set = el('span', { class: 'vb-set', 'data-set': k }));
    set.append(n);
  }
  vbSync(); vbPlace(); document.dispatchEvent(new Event('viewbuttons'));
}
// Another program came, with other buttons of its own: not the ones that are drawn
const vbOthers = items => items.length !== vb.nodes.size || items.some(x => !vb.nodes.has(x.id));
// Why a button isn't on the view now, '' when it is
function vbGone(x) {
  const F = vbFn(x.act); if (!fleet.ready) return '';
  if (worldTabOn() && !F.any) return 'not in the Map editor';
  if (!fleet.selected && !F.any) return 'with a drone selected';
  if (editMode && !F.always) return 'not while the design is edited';
  if (vb.replaying && x.at !== 'bar' && x.at[1] === 'c' && x.at[0] === 'b' && !F.stick) return 'not under the replay\'s bar';
  return F.gone?.() || '';
}
// Each moment: which are there, what they say, which are on
function vbSync() {
  if (!vb.nodes.size || typeof fleet === 'undefined' || typeof S === 'undefined' || (fleet.selected && !droneUiActive())) return;
  if (vb.screen !== vbScreen()) { vbRender(); return; }   // (the layout has just changed)
  let moved = false; const now = performance.now(), items = vbItems();
  if (vbOthers(items)) { vbRender(); return; }
  for (const x of items) {
    const n = vb.nodes.get(x.id), F = vbFn(x.act); if (!n || !F) continue;
    const gone = vbGone(x), hide = !!gone && !vb.edit; if (n.hidden !== hide) { n.hidden = hide; moved = true; }
    n.classList.toggle('is-gone', !!gone);
    if (F.still) { const t = x.name ?? vbAround(x); setText(n.firstChild, t || (vb.edit ? 'Label' : '')); continue; }
    if (gone && !vb.edit) continue;
    const live = !gone, on = live && !!F.on?.(x), icon = x.icon !== false && live ? F.icon?.(on) : x.icon !== false && F.icon ? F.icon(false) : '', asking = vb.ask?.id === x.id && now < vb.ask.until;
    const name = x.name ?? (icon && F.bare ? '' : F.name), key = x.hint ?? (!!F.stick && x.at !== 'bar') ? keyOf(x.act) : '';
    const word = x.name || (F.stick ? F.word : F.name), label = live && F.label ? F.label() : word;
    if (F.on) n.setAttribute('aria-pressed', String(on));
    n.classList.toggle('tog', !!F.on && !F.named && !x.on && !F.choice && !F.stick && !icon); n.classList.toggle('is-on', on); n.classList.toggle('is-faint', live && !!F.extra && !F.extra()); n.classList.toggle('is-asking', !!asking);
    n.classList.toggle('icon-only', !!icon && !name);
    const ic = n.children[0], tx = n.children[1], kb = n.children[2];
    if ((ic.dataset.is || '') !== (icon || '')) { ic.innerHTML = icon || ''; ic.dataset.is = icon || ''; } ic.hidden = !icon;
    setText(tx, asking ? `${name || word}? Again` : live && x.name === undefined && F.text?.() || (on && x.on || (on && F.named && x.name === undefined ? F.named : name))); tx.hidden = !tx.textContent;
    setText(kb, key); kb.hidden = !key || !!asking;
    n.disabled = live && !vb.edit && !!F.off?.();
    const tip = `${live && F.tip?.() || robotSays(F.what)}${keyOf(x.act) ? ` (${keyOf(x.act)})` : ''}`, more = live && F.more?.();
    const title = vb.edit ? (gone ? `${word}: ${gone}` : word) : tip + (more ? '\n' + more : ''); if (n.title !== title) n.title = title;
    if (F.stick || label !== tx.textContent) n.setAttribute('aria-label', F.stick && keyOf(x.act) ? `${label} (${keyOf(x.act)})` : label); else n.removeAttribute('aria-label');
    const k = !F.stick && F.knobs?.[0], ack = live && k && pressState(k.name); if (ack) n.dataset.ack = ack.s; else delete n.dataset.ack;
  }
  if (vb.shown !== vb.panel) { vb.shown = vb.panel; document.dispatchEvent(new Event('viewprogram')); }   // (Settings lists the program's controls)
  if (moved) vbPlace();
}

/* ───────── where they are ───────── */
// A button's place in a view W by H, from the edge it hangs on; back: vbHang
function vbRect(x, W, H) {
  const [v, h] = x.at, w = x.w, hh = x.h;
  return { x: Math.round(h === 'l' ? x.x : h === 'r' ? W - x.x - w : W / 2 + x.x - w / 2), y: Math.round(v === 't' ? x.y : v === 'b' ? H - x.y - hh : H / 2 + x.y - hh / 2), w, h: hh };
}
// The edge a place hangs on: the third of the view its middle is in
function vbHang(r, W, H) {
  const cx = r.x + r.w / 2, cy = r.y + r.h / 2, h = cx < W / 3 ? 'l' : cx > 2 * W / 3 ? 'r' : 'c', v = cy < H / 3 ? 't' : cy > 2 * H / 3 ? 'b' : 'm', q = n => Math.round(n * 10) / 10;
  return { at: v + h, x: q(h === 'l' ? r.x : h === 'r' ? W - r.x - r.w : cx - W / 2), y: q(v === 't' ? r.y : v === 'b' ? H - r.y - r.h : cy - H / 2), w: q(r.w), h: q(r.h) };
}
const vbHits = (a, b, g = 0) => a.x < b.x + b.w + g && b.x < a.x + a.w + g && a.y < b.y + b.h + g && b.y < a.y + a.h + g;
// Where the view is narrower than it was arranged for, the middle ones would run into those at the sides: they go over
// them (at the top: under). Two that already overlapped where they were arranged stay as they are.
function vbLift(items, W, H) {
  const at = x => vbRect(x, W, H), made = vb.own[vbScreen()]?.w || (vbScreen() === 'phone' ? 358 : 1400), out = { t: 0, b: 0 };
  for (const v of ['t', 'b']) {
    const mid = items.filter(x => x.at === v + 'c'), side = items.filter(x => x.at === v + 'l' || x.at === v + 'r'); let s = 0;
    for (let k = 0; k < 12; k++) {
      let more = s;
      for (const m of mid) for (const o of side) {
        const a = at(m), b = at(o); if (vbSetOf(m)) { a.x -= VB_PAD; a.w += 2 * VB_PAD; } if (vbHits(vbRect(m, made, H), vbRect(o, made, H), 1)) continue;
        a.y += v === 'b' ? -s : s; if (vbHits(a, b, VB_GAP / 2)) more = Math.max(more, s + (v === 'b' ? a.y + a.h - b.y : b.y + b.h - a.y) + VB_GAP);
      }
      if (more === s) break; s = more;
    }
    out[v] = s;
  }
  return out;
}
// Neighbours in one row of the middle, some of them not there now (a robot that doesn't fly has no Take off): the others
// close up round the row's middle. How far each moves [px]
function vbClosed() {
  const out = new Map(), row = vbItems().filter(x => x.at[1] === 'c' && vbSetOf(x)).sort((a, b) => a.at < b.at ? -1 : a.at > b.at ? 1 : a.y - b.y || a.x - b.x), runs = [];
  for (const x of row) { const l = runs.at(-1), z = l?.at(-1); if (z && z.at === x.at && z.y === x.y && z.h === x.h && vbSetOf(z) === vbSetOf(x) && x.x - x.w / 2 - z.x - z.w / 2 <= VB_GAP) l.push(x); else runs.push([x]); }
  for (const l of runs) {
    const there = l.filter(x => !vb.nodes.get(x.id)?.hidden); if (!there.length || there.length === l.length) continue;
    const a = l[0], z = l.at(-1); let at = (a.x - a.w / 2 + z.x + z.w / 2 - there.reduce((n, x) => n + x.w + 2, -2)) / 2;
    for (const x of there) { out.set(x.id, Math.round(at + x.w / 2 - x.x)); at += x.w + 2; }
  }
  return out;
}
// The glass behind the neighbours of a set: in one row, one after the other
function vbSets(layer, items, rects) {
  const runs = [], row = items.filter(vbSetOf).map(x => ({ x, k: vbSetOf(x), r: rects.get(x.id) })).sort((a, b) => a.r.y - b.r.y || a.r.x - b.r.x);
  for (const o of row) { const l = runs.at(-1), z = l?.at(-1); if (z && z.k === o.k && z.r.y === o.r.y && z.r.h === o.r.h && o.r.x - z.r.x - z.r.w <= VB_GAP) l.push(o); else runs.push([o]); }
  const have = [...layer.querySelectorAll('.vb-set')], out = [], joined = new Set();
  for (const l of runs) if (l.length > 1) {
    const a = l[0].r, z = l.at(-1).r, r = { x: a.x - VB_PAD, y: a.y - VB_PAD, w: z.x + z.w - a.x + 2 * VB_PAD, h: a.h + 2 * VB_PAD }, n = have.shift() || el('span', { class: 'vb-set' }); if (!n.isConnected) layer.prepend(n);
    n.dataset.set = l[0].k; for (const [k, v] of [['left', r.x], ['top', r.y], ['width', r.w], ['height', r.h]]) n.style[k] = v + 'px'; out.push(r); for (const o of l) joined.add(o.x.id);
  }
  for (const n of have) n.remove();
  for (const x of items) vb.nodes.get(x.id).classList.toggle('in-set', joined.has(x.id));
  return out;
}
function vbPlace() {
  const layer = vbLayer(), mid = $('.pilot-mid'); if (!layer || !vb.nodes.size) return;
  if (vb.screen !== vbScreen() || vbOthers(vbItems())) { vbRender(); return; }
  const W = layer.clientWidth, H = layer.clientHeight; if (!W || !H) return;
  const items = vbItems().filter(x => x.at !== 'bar' && !vb.nodes.get(x.id)?.hidden);
  if (!vb.drag) vb.lift = vbLift(items, W, H);
  const rects = vb.rects = new Map(), closed = vbClosed();
  for (const x of items) {
    const r = vbRect(x, W, H), n = vb.nodes.get(x.id); if (x.at[1] === 'c' && vb.lift[x.at[0]]) r.y += x.at[0] === 'b' ? -vb.lift.b : vb.lift.t; r.x += closed.get(x.id) || 0;
    r.x = clamp(r.x, 0, Math.max(0, W - r.w)); r.y = clamp(r.y, 0, Math.max(0, H - r.h)); rects.set(x.id, r);
    n.style.left = r.x + 'px'; n.style.top = r.y + 'px'; n.style.width = r.w + 'px'; n.style.height = r.h + 'px'; n.classList.toggle('tall', r.h >= 38);
  }
  const sets = vbSets(layer, items, rects);
  for (const x of items) if (x.act === 'label' && x.name === undefined) setText(vb.nodes.get(x.id).firstChild, vbAround(x) || (vb.edit ? 'Label' : ''));
  // What the view says at the bottom (a latch, the replay's bar, the banners) takes the lowest place free of buttons
  const all = [...rects.values(), ...sets], low = all.filter(r => r.y + r.h > H - 100), left = Math.max(0, ...low.filter(b => b.x + b.w < W / 2).map(b => b.x + b.w)), right = Math.min(W, ...low.filter(b => b.x > W / 2).map(b => b.x));
  const free = (l, r, b, h) => { for (let k = 0; k < 40; k++) { const hit = all.filter(q => q.x < r && q.x + q.w > l && q.y < H - b + 2 && q.y + q.h > H - b - h - 2); if (!hit.length) return b; b = H - Math.min(...hit.map(q => q.y)) + VB_GAP; } return b; };
  const has = mid.offsetHeight, room = 2 * Math.min(W / 2 - left, right - W / 2) - 16, wide = vb.replaying && room >= 300 ? room : W - 20;
  mid.style.maxWidth = wide + 'px';
  const half = vb.replaying ? Math.min(wide, 520) / 2 : 130, base = free(W / 2 - half, W / 2 + half, 12, has || 30), view = layer.closest('.view');
  view.style.setProperty('--vb-mid', Math.min(base, H - 60) + 'px');
  view.style.setProperty('--vb-over', Math.min(free(W / 2 - 130, W / 2 + 130, has ? base + has + VB_GAP : 12, 32), H - 40) + 'px');
  document.dispatchEvent(new Event('viewplaced'));
}

/* ───────── pressed ───────── */
function vbPress(x, n) {
  const F = vbFn(x.act); if (!F?.press || F.off?.() || vbGone(x)) return;
  const now = performance.now();
  // (off again: not asked, unless what comes after it is still on. Landing isn't; disarming in flight stops the motors there)
  const off = !F.choice && F.on?.(x) && !Object.keys(VB_DEF.flight).some(a => VB_DEF.flight[a].after === x.act && vbFn(a).on?.());
  if (vbConfirms(x) && !off && !(vb.ask?.id === (x.id || x.act) && now < vb.ask.until)) { vb.ask = { id: x.id || x.act, until: now + 3000 }; if (!n) pressNote(`${x.name || vbWord(x.act)}?`, 'press again', 'warn', false); vbSync(); return; }
  vb.ask = null; F.press(x); vbSync();
}
// By its key, or by other code: the button's own settings, when there is one
function vbDo(act) { vbPress(vbItems().find(x => x.act === act) || { act }); }
// A press shown on the button (Hold, Home), whoever made it
function flashCtl(act) { for (const x of vbItems()) if (x.act === act) { const n = vb.nodes.get(x.id); if (!n) continue; n.classList.remove('flash'); void n.offsetWidth; n.classList.add('flash'); } }
const vbNodes = act => vbItems().filter(x => x.act === act).map(x => vb.nodes.get(x.id)).filter(Boolean);

function viewButtonsStart() {
  vbLoad(); keyLayout = vbSticksAre(); vbRender(true); vbKeysChanged(false);
  new ResizeObserver(vbPlace).observe(vbLayer()); new ResizeObserver(vbPlace).observe($('.pilot-mid'));
  document.addEventListener('docklayout', vbSync);
}
