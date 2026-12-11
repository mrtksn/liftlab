'use strict';
// Manual flight. Keys and the on-screen pads don't drive the motors directly: they move the target
// the controller is holding, at a commanded velocity that is also fed forward to the position law.
// With a radio (a board runs the telemetry & radio task) they are the handset's sticks and switches instead
// (link.js): the drone moves its own target from them (runner/fc/rc_core.c).
//
//   W / S       climb / descend          ↑ / ↓   forward / back   (relative to the heading)
//   A / D       turn left / right        ← / →   left / right
//   Space       hold here                H       fly home
//   K           pause / run              R       reset
//   1 / 2 / 3   gentle / normal / sport  C       chase camera
//   G           the chosen latch: drop what it holds, or close on what's in reach (cargo-ui.js)

const PILOT_ACCEL = 3;                  // how fast the commanded velocity ramps [m/s²]
const PILOT_TICK = 20;                  // the target moves every 20 physics steps (10 ms), whatever the frame rate
const PILOT_BOX = { xy: 25, zMin: 0.15, zMax: 15 };   // (as the drone's own box, rc_core.c: low enough to reach a parcel)
// Handset: as a Mode 2 radio, the left hand climbs and turns (W A S D, the left stick), the right moves
// (the arrows, the right stick); the command module's keys and most drone simulators do this. Game: W A S D move, as
// in games, and the arrows climb and turn. Intuitive swaps Game's vertical keys: W/S climb/descend,
// A/D move sideways, the up/down arrows move forward/back and the left/right arrows turn.
const KEY_LAYOUTS = {
  handset: { KeyW: 'up', KeyS: 'down', KeyA: 'yawL', KeyD: 'yawR', ArrowUp: 'fwd', ArrowDown: 'back', ArrowLeft: 'left', ArrowRight: 'right' },
  game: { KeyW: 'fwd', KeyS: 'back', KeyA: 'left', KeyD: 'right', ArrowUp: 'up', ArrowDown: 'down', ArrowLeft: 'yawL', ArrowRight: 'yawR' },
  intuitive: { KeyW: 'up', KeyS: 'down', KeyA: 'left', KeyD: 'right', ArrowUp: 'fwd', ArrowDown: 'back', ArrowLeft: 'yawL', ArrowRight: 'yawR' },
};
const KEY_NAMES = { KeyW: 'W', KeyS: 'S', KeyA: 'A', KeyD: 'D', ArrowUp: '↑', ArrowDown: '↓', ArrowLeft: '←', ArrowRight: '→' };
const CTRL_NAMES = { up: 'Climb', down: 'Descend', yawL: 'Turn left', yawR: 'Turn right', fwd: 'Forward', back: 'Back', left: 'Left', right: 'Right' };
let keyLayout = 'handset'; try { const saved = localStorage.getItem('dfb-keys'); if (Object.hasOwn(KEY_LAYOUTS, saved)) keyLayout = saved; } catch (e) {}
const KEYMAP = { ...KEY_LAYOUTS[keyLayout] };
const keyOf = c => KEY_NAMES[Object.keys(KEYMAP).find(k => KEYMAP[k] === c)];
function setKeyLayout(k, store = true) {
  if (!Object.hasOwn(KEY_LAYOUTS, k)) return;
  releaseAll(); keyLayout = k;
  for (const x of Object.keys(KEYMAP)) delete KEYMAP[x]; Object.assign(KEYMAP, KEY_LAYOUTS[k]);
  if (store) try { localStorage.setItem('dfb-keys', k); } catch (e) {}
  // Keep each button's action and bound handlers together when swapping the vertical pad controls.
  const intuitive = k === 'intuitive', altPad = document.querySelector('.pilot > .pad:first-child'), movePad = document.querySelector('.pilot > .pad:last-child');
  if (altPad && movePad) {
    for (const c of ['up', 'down']) (intuitive ? movePad : altPad).append(document.querySelector(`[data-ctrl="${c}"]`));
    for (const c of ['fwd', 'back']) (intuitive ? altPad : movePad).append(document.querySelector(`[data-ctrl="${c}"]`));
    altPad.setAttribute('aria-label', intuitive ? 'Forward/back and heading' : 'Altitude and heading');
    movePad.setAttribute('aria-label', intuitive ? 'Altitude and lateral movement' : 'Move');
    altPad.querySelector('.pad-cap').innerHTML = intuitive ? 'MOVE<br>TURN' : 'ALT<br>TURN';
    movePad.querySelector('.pad-cap').innerHTML = intuitive ? 'ALT<br>MOVE' : 'MOVE';
  }
  // Game and Intuitive put W A S D on the left, with the arrows on the right.
  document.querySelectorAll('[data-ctrl]').forEach(b => { const c = b.dataset.ctrl, kb = b.querySelector('kbd'); if (kb) kb.textContent = keyOf(c); b.setAttribute('aria-label', `${CTRL_NAMES[c]} (${keyOf(c)})`); });
  const pl = document.querySelector('.pilot'); if (pl) pl.classList.toggle('game', k !== 'handset');
  document.querySelectorAll('[data-keys]').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.keys === k)));
  const kb = (...cs) => cs.map(c => `<kbd>${keyOf(c)}</kbd>`).join(' ');
  const set = (id, h) => { const e = document.getElementById(id); if (e) e.innerHTML = h; };
  set('keysMove', kb('fwd', 'back', 'left', 'right')); set('keysAlt', kb('up', 'down')); set('keysTurn', kb('yawL', 'yawR'));
  const f = document.getElementById('fwdKey'); if (f) f.textContent = keyOf('fwd');
}
document.querySelectorAll('[data-keys]').forEach(b => b.addEventListener('click', () => setKeyLayout(b.dataset.keys)));
let pilot = { held: new Map(), level: 'normal', vref: [0, 0, 0] };   // held: control -> set of sources

const isHeld = c => pilot.held.has(c);
function markPad(c) { if (typeof droneUiActive === 'function' && !droneUiActive()) return; const b = document.querySelector(`[data-ctrl="${c}"]`); if (b) b.setAttribute('aria-pressed', String(isHeld(c))); }
// Every change to what's held is an input (replay.js records it, and a person pressing takes over from a replay).
const inputHook = src => { if (typeof replayInput === 'function') replayInput(src); };
function press(c, src) { if (!pilot.held.has(c)) pilot.held.set(c, new Set()); pilot.held.get(c).add(src); markPad(c); inputHook(src); }
function release(c, src) { const s = pilot.held.get(c); if (!s || !s.delete(src)) return; if (!s.size) pilot.held.delete(c); markPad(c); inputHook(src); }
function releaseAll() {   // (a replay's own keys stay: the replay lets go of them itself)
  let changed = false;
  for (const [c, s] of [...pilot.held]) { for (const src of [...s]) if (src !== 'replay') s.delete(src); if (!s.size) { pilot.held.delete(c); changed = true; } markPad(c); }
  if (changed) inputHook('release');
}

function pilotStep(dt) {
  if (typeof stepRoomFlight === 'function' && fleet.active) {
    if (runtimeOn()) runtimeMapperStep();
    stepRoomFlight(dt);
  }
  if (S.crashed || dt <= 0) { pilot.vref = [0, 0, 0]; ctl.vRef = [0, 0, 0]; return; }
  if (radioActive()) { pilot.vref = [0, 0, 0]; ctl.vRef = [0, 0, 0]; return; }   // the keys are the handset's sticks: the drone moves its own target
  const sv = brt.superView;   // the supervisor bringing it home or down: the navigation flies that by itself
  if ((sv && sv.mode >= 2) || (brt.navOut && brt.navOut.landed)) { pilot.vref = [0, 0, 0]; ctl.vRef = [0, 0, 0]; return; }
  const L0 = pilotSpeed(pilot.level), L = sv && sv.lim.speed > 0 ? { ...L0, h: Math.min(L0.h, sv.lim.speed) } : L0;   // the supervisor's speed limit
  const f = (isHeld('fwd') ? 1 : 0) - (isHeld('back') ? 1 : 0);
  const l = (isHeld('left') ? 1 : 0) - (isHeld('right') ? 1 : 0);
  const u = (isHeld('up') ? 1 : 0) - (isHeld('down') ? 1 : 0);
  const y = (isHeld('yawL') ? 1 : 0) - (isHeld('yawR') ? 1 : 0);
  if (brt.pickup && (f || l || u || y)) pickupStop();   // the keys take it back from a pickup (with a radio, the drone sees the sticks)
  const psi = setpoint.yaw * D2R;
  let hx = f * Math.cos(psi) - l * Math.sin(psi), hy = f * Math.sin(psi) + l * Math.cos(psi);
  const hn = Math.hypot(hx, hy); if (hn > 1) { hx /= hn; hy /= hn; }
  const want = [hx * L.h, hy * L.h, u * L.v];
  const dv = PILOT_ACCEL * dt;
  for (let i = 0; i < 3; i++) pilot.vref[i] += clamp(want[i] - pilot.vref[i], -dv, dv);

  const nx = setpoint.x + pilot.vref[0] * dt, ny = setpoint.y + pilot.vref[1] * dt, nz = setpoint.z + pilot.vref[2] * dt;
  setpoint.x = clamp(nx, -PILOT_BOX.xy, PILOT_BOX.xy); if (setpoint.x !== nx) pilot.vref[0] = 0;
  setpoint.y = clamp(ny, -PILOT_BOX.xy, PILOT_BOX.xy); if (setpoint.y !== ny) pilot.vref[1] = 0;
  setpoint.z = clamp(nz, PILOT_BOX.zMin, PILOT_BOX.zMax); if (setpoint.z !== nz) pilot.vref[2] = 0;
  if (y) { let a = setpoint.yaw + y * L.yaw * dt; a = ((a + 180) % 360 + 360) % 360 - 180; setpoint.yaw = a; }
  ctl.vRef = pilot.vref.slice();
}
// A program's sticks (its panel sliders with a "stick": rt-program.js RT_STICKS): the keys and pads move them as a
// handset's would. The throttle stays where it's left (Climb and Descend move it); roll, pitch, yaw and climb (a
// climb rate, Climb and Descend too) spring back
// to the middle, and go as far as the flying level lets them (Gentle, Normal, Sport). A slider moved on the panel
// keeps its value until a key moves it again.
const STICK_THROTTLE_RATE = LL_DEFAULTS.settings.throttleKeyRate;   // [of the range a second]
function pilotSticks(R, dt) {
  if (!R.sticks) R.sticks = R.C.panel.knobs.filter(k => k.stick).map(k => ({ k, was: null }));
  if (!R.sticks.length) return;
  const h = c => isHeld(c) ? 1 : 0, reach = pilotSpeed(pilot.level).stick;
  const climb = h('up') - h('down'), want = { roll: h('right') - h('left'), pitch: h('fwd') - h('back'), yaw: h('yawR') - h('yawL'), climb };
  for (const x of R.sticks) {
    const k = x.k, span = k.max - k.min;
    if (k.stick === 'throttle') { if (climb) R.knobs[k.name] = clamp((R.knobs[k.name] ?? k.value) + climb * STICK_THROTTLE_RATE * span * dt, k.min, k.max); continue; }
    const v = (k.min + k.max) / 2 + want[k.stick] * reach * span / 2;
    if (v !== x.was) { R.knobs[k.name] = v; x.was = v; }
  }
}
function pilotHold() {
  if (typeof endRoomFlight === "function") endRoomFlight("Pilot selected Hold.",false);   // hold where the flight software believes it is
  if (typeof rtPilotDo === 'function' && rtPilotDo('hold')) { flashCtl('hold'); return; }   // the program's own Hold (its pilot "hold" button)
  if (!est.havePos) return;   // no position estimate (no navigation): nothing to hold
  if (radioActive()) { radioHold(); flashCtl('hold'); return; }   // the hold switch on the handset
  const hub = est.p;
  setpoint.x = clamp(hub[0], -PILOT_BOX.xy, PILOT_BOX.xy); setpoint.y = clamp(hub[1], -PILOT_BOX.xy, PILOT_BOX.xy);
  setpoint.z = clamp(hub[2], PILOT_BOX.zMin, PILOT_BOX.zMax);
  pilot.vref = [0, 0, 0]; ctl.vRef = [0, 0, 0];
  flashCtl('hold');
}
function pilotHome() { const own = typeof rtPilotKnob === 'function' && (runtimeOn() || (typeof droneOn === 'function' && droneOn())); if (own && !rtPilotKnob('home')) { if (typeof cardNote === 'function') { cardNote('this program has no Home: fly it back, or land here', 'warn'); cardRender(true); } return; } if (typeof endRoomFlight === "function") endRoomFlight("Pilot selected Home.",false); if (typeof rtPilotDo === 'function' && rtPilotDo('home')) { flashCtl('home'); return; } if (!hasTask("nav")) return; if (radioActive()) { radioHome(); flashCtl('home'); return; } const h = brt.home || spawnAt; setpoint.x = h[0]; setpoint.y = h[1]; setpoint.z = h[2] + 1.5; pilot.vref = [0, 0, 0]; ctl.vRef = [0, 0, 0]; flashCtl('home'); }
function setPilotLevel(k) {
  pilot.level = k;
  if (typeof droneUiActive === 'function' && !droneUiActive()) return;
  document.querySelectorAll('[data-level]').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.level === k)));
  pilotSpeedTitles();
}
// A program flies on its own speeds: of these it takes how far the keys move its sticks
const pilotSticksOnly = () => typeof runtimeOn === 'function' && (runtimeOn() || (typeof droneOn === 'function' && droneOn()));
function pilotSpeedTitles() {
  document.querySelectorAll('[data-level]').forEach((b, i) => { const L = pilotSpeed(b.dataset.level); b.title = `${pilotSticksOnly() ? `The keys move the sticks to ${Math.round(L.stick * 100)}%` : `At most ${L.h} m/s`} (${i + 1})`; });
}
function pilotSpeedsOpen() { pilotSpeedsDraw(); const d = $('#speedsDlg'); if (!d.open) d.showModal(); }
function pilotSpeedsDraw() {
  const own = pilotSticksOnly(), fields = Object.entries(PILOT_FIELDS).filter(([f]) => own ? f === 'stick' : f !== 'stick'), box = $('#speedsBody'); box.textContent = '';
  setText($('#speedsWhat'), own ? 'How far a key moves the program\'s sticks. What a full stick asks for is in the program: Tuning, Stick strength.' : 'The fastest it flies at each one. Saved in this design.');
  box.append(el('table', { class: 'speeds-tab' }, el('thead', {}, el('tr', {}, el('th', {}), ...fields.map(([, [n, u]]) => el('th', { scope: 'col', text: `${n} [${u}]` })))),
    el('tbody', {}, ...Object.entries(PILOT_LEVELS).map(([k, L]) => el('tr', {}, el('th', { scope: 'row', text: L.label }), ...fields.map(([f, [n, u, lo, hi]]) => {
      const pct = u === '%' ? 100 : 1, i = UI.input({ type: 'number', min: lo * pct, max: hi * pct, step: 'any', value: +(pilotSpeed(k)[f] * pct).toFixed(3), 'aria-label': `${L.label}: ${n} [${u}]`, 'data-speed': k + '.' + f });
      i.addEventListener('change', () => {
        const v = +i.value / pct, ok = i.value.trim() !== '' && v >= lo && v <= hi; if (!ok) { i.value = +(pilotSpeed(k)[f] * pct).toFixed(3); return; }
        cfg.speeds = pilotSpeedsFix({ ...cfg.speeds, [k]: { ...cfg.speeds?.[k], [f]: v } }) || undefined; undoKey = 'speed.' + k + f; pilotSpeedTitles(); save();
      });
      return el('td', {}, i);
    }))))));
}
function flashCtl(id) { const b = document.querySelector(`[data-act="${id}"]`); if (!b) return; b.classList.remove('flash'); void b.offsetWidth; b.classList.add('flash'); }

// Keys. Ignored while typing in a text field or the formula editor, and when ⌘/Ctrl/Alt is held.
const typingIn = t => t && (t.isContentEditable || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' ||
  (t.tagName === 'INPUT' && !['range', 'checkbox', 'radio', 'button'].includes(t.type)));
// Does the focused control use this key itself? Then the flight keys leave it alone: the arrows move a slider or
// the tabs, Space and Enter press a button or tick a box. Letters still fly from a button, so a click on one
// doesn't take the keyboard away.
function ownsKey(t, e) {
  if (typeof partImport !== 'undefined' && partImport.active) return true;
  if (!t || t === document.body || t === document.documentElement || !t.tagName) return false;
  if (typingIn(t)) return true;
  const k = e.key, nav = /^(Arrow|Page)/.test(k) || k === 'Home' || k === 'End', act = k === ' ' || k === 'Enter' || k === 'Spacebar';
  const role = t.getAttribute('role');
  if (t.tagName === 'INPUT') return t.type === 'range' ? nav : t.type === 'radio' ? nav || act : act;
  if (role === 'tab' || role === 'menuitem' || role === 'option' || role === 'slider' || role === 'radio') return nav || act;
  if (t.tagName === 'BUTTON' || t.tagName === 'SUMMARY' || role === 'button' || (t.tagName === 'A' && t.hasAttribute('href'))) return act;
  if (t.hasAttribute('tabindex') && t.tabIndex >= 0 && t.tagName !== 'CANVAS') return act || nav;
  return false;
}
const RESET_HOLD_MS=650;
let resetHold=null;
function cancelResetHold() { if(resetHold)clearTimeout(resetHold.timer);resetHold=null; }
window.addEventListener('keydown',e=>{
  if(e.code!=='KeyR' || e.defaultPrevented || e.metaKey || e.ctrlKey || e.altKey || ownsKey(e.target,e) || document.querySelector('dialog[open]'))return;
  if(typeof fleet==='undefined' || !fleet.ready)return;
  e.preventDefault();if(e.repeat || resetHold)return;
  const hold=resetHold={owner:fleet.selected,fired:false,timer:null};
  hold.timer=setTimeout(()=>{if(resetHold!==hold)return;hold.fired=true;userWorldReset();},RESET_HOLD_MS);
});
window.addEventListener('keyup',e=>{
  if(e.code!=='KeyR' || !resetHold)return;
  e.preventDefault();const hold=resetHold;cancelResetHold();
  if(!hold.fired && hold.owner && hold.owner===fleet.selected)$('#resetBtn').click();
});
window.addEventListener('blur',cancelResetHold);
document.addEventListener('focusin',e=>{if(typingIn(e.target))cancelResetHold();});
document.addEventListener('visibilitychange',()=>{if(document.hidden)cancelResetHold();});
let spaceHold = false;   // Space went to Hold, not to a control: its keyup mustn't click anything
window.addEventListener('keydown', e => {
  if (e.defaultPrevented || e.metaKey || e.ctrlKey || e.altKey || ownsKey(e.target, e) || document.querySelector('dialog[open]')) return;
  if (typeof fleet !== 'undefined' && fleet.ready && !fleet.selected && !['KeyK','KeyQ'].includes(e.code)) return;
  const c = KEYMAP[e.code];
  if (c) { e.preventDefault(); if (!e.repeat) press(c, 'key:' + e.code); return; }
  if (e.repeat) { if (e.code === 'Space') e.preventDefault(); return; }
  if (e.code === 'Space') { e.preventDefault(); spaceHold = true; userAction('hold'); }
  else if (e.code === 'KeyH') userAction('home');
  else if (e.code === 'KeyG' && typeof cargoKey === 'function') cargoKey();   // the chosen latch: drop, or grab
  else if (e.code === 'KeyC') document.getElementById('tChase').click();
  else if (e.code === 'KeyQ' && typeof toggleTorque === 'function') toggleTorque();
  else if (e.code === 'KeyT' && typeof setLaunch === 'function' && hasTask('learn')) userAction('launch', 'throw');   // the throw start needs the learning task
  else if (e.code === 'KeyK') document.getElementById('runBtn').click();
  else if (e.code === 'Digit1') userAction('level', 'gentle');
  else if (e.code === 'Digit2') userAction('level', 'normal');
  else if (e.code === 'Digit3') userAction('level', 'sport');
});
window.addEventListener('keyup', e => {
  const c = KEYMAP[e.code]; if (c) release(c, 'key:' + e.code);
  if (e.code === 'Space' && spaceHold) { spaceHold = false; e.preventDefault(); }
});
window.addEventListener('blur', releaseAll);
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseAll(); });

// On-screen pads: press and hold with mouse or touch.
function bindPads() {
  setKeyLayout(keyLayout, false);
  document.querySelectorAll('[data-ctrl]').forEach(b => {
    const c = b.dataset.ctrl;
    b.addEventListener('pointerdown', e => { e.preventDefault(); try { b.setPointerCapture(e.pointerId); } catch (x) {} press(c, 'ptr:' + e.pointerId); });
    const up = e => release(c, 'ptr:' + e.pointerId);
    b.addEventListener('pointerup', up); b.addEventListener('pointercancel', up); b.addEventListener('lostpointercapture', up);
    b.addEventListener('contextmenu', e => e.preventDefault());
    // from the keyboard: Enter or Space holds it down like a press
    const isAct = e => e.key === 'Enter' || e.key === ' ';
    b.addEventListener('keydown', e => { if (!isAct(e)) return; e.preventDefault(); if (!e.repeat) press(c, 'kbd'); });
    b.addEventListener('keyup', e => { if (!isAct(e)) return; e.preventDefault(); release(c, 'kbd'); });
    b.addEventListener('blur', () => release(c, 'kbd'));
  });
  // A mouse click on the flight buttons leaves the keyboard where it was (Space still holds, not presses them again).
  document.querySelectorAll('.pilot-mid button').forEach(b => b.addEventListener('mousedown', e => e.preventDefault()));
  document.querySelector('[data-act="hold"]').addEventListener('click', () => userAction('hold'));
  document.querySelector('[data-act="home"]').addEventListener('click', () => userAction('home'));
  document.querySelectorAll('[data-level]').forEach(b => b.addEventListener('click', () => userAction('level', b.dataset.level)));
  $('#speedsBtn').addEventListener('click', pilotSpeedsOpen); $('#speedsClose').addEventListener('click', () => $('#speedsDlg').close());
  $('#speedsReset').addEventListener('click', () => { delete cfg.speeds; save(); pilotSpeedsDraw(); pilotSpeedTitles(); });
  setPilotLevel(pilot.level);
}
