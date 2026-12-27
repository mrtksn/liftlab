'use strict';
// Manual flight. The keys and the buttons on the view (view-buttons.js: which there are, where, what each does) move the
// sticks of the design's flight program (its panel's sliders with a "stick"), as a handset's would: pilotSticks.

const PILOT_TICK = 20;                  // an autopilot (fly-to.js) steps every 20 physics steps (10 ms), whatever the frame rate
let pilot = { held: new Map(), level: 'normal' };   // held: control -> set of sources

const isHeld = c => pilot.held.has(c);
function markPad(c) { if (typeof droneUiActive === 'function' && !droneUiActive()) return; document.querySelectorAll(`[data-ctrl="${c}"]`).forEach(b => b.setAttribute('aria-pressed', String(isHeld(c)))); }
// Every change to what's held is an input (replay.js records it, and a person pressing takes over from a replay).
const inputHook = src => { if (typeof replayInput === 'function') replayInput(src); };
function press(c, src) { if (!pilot.held.has(c)) pilot.held.set(c, new Set()); pilot.held.get(c).add(src); markPad(c); inputHook(src); }
function release(c, src) { const s = pilot.held.get(c); if (!s || !s.delete(src)) return; if (!s.size) pilot.held.delete(c); markPad(c); inputHook(src); }
function releaseAll() {   // (a replay's own keys stay: the replay lets go of them itself)
  let changed = false;
  for (const [c, s] of [...pilot.held]) { for (const src of [...s]) if (src !== 'replay') s.delete(src); if (!s.size) { pilot.held.delete(c); changed = true; } markPad(c); }
  if (changed) inputHook('release');
}

function pilotStep(dt) { if (fleet.active) stepFlyTo(dt); }
// A program's sticks (its panel sliders with a "stick": rt-program.js RT_STICKS): the keys and pads move them as a
// handset's would. The throttle stays where it's left (Climb and Descend move it); roll, pitch, yaw and climb (a
// climb rate, Climb and Descend too) spring back
// to the middle, and go as far as the flying level lets them (Gentle, Normal, Sport). A slider moved on the panel
// keeps its value until a key moves it again.
const STICK_THROTTLE_RATE = LL_DEFAULTS.settings.throttleKeyRate;   // [of the range a second]
// What a stick key moves with this program: its own stick, or, where the program has none such, the one its "or" says (a robot
// that only goes ahead and turns: the keys that climb drive it too). null: nothing
function stickAct(act, panel) {
  const F = LL_DEFAULTS.viewButtons.flight, has = a => !!F[a]?.stick && panel.knobs.some(k => !k.off && F[a].stick.includes(k.stick));
  return has(act) ? act : has(F[act]?.or) ? F[act].or : null;
}
function pilotSticks(R, dt) {
  // (acts: what moves it while held, and which way: the configuration's "flight", defaults/view-buttons.json)
  if (!R.sticks) { const F = LL_DEFAULTS.viewButtons.flight, P = R.C.panel; R.sticks = P.knobs.filter(k => k.stick && !k.off).map(k => ({ k, was: null, acts: Object.keys(F).map(a => [a, F[stickAct(a, P)]]).filter(([, D]) => D?.stick.includes(k.stick)) })); }
  if (!R.sticks.length) return;
  if (R.auto) { for (const x of R.sticks) if (R.auto[x.k.stick] != null) { const k = x.k; R.knobs[k.name] = x.was = (k.min + k.max) / 2 + R.auto[k.stick] * (k.max - k.min) / 2; } return; }   // (fly-to.js has them)
  const reach = pilotSpeed(pilot.level).stick;
  for (const x of R.sticks) {
    const k = x.k, span = k.max - k.min, want = clamp(x.acts.reduce((n, [c, D]) => n + (isHeld(c) ? D.way : 0), 0), -1, 1);
    if (k.stick === 'throttle') { if (want) R.knobs[k.name] = clamp((R.knobs[k.name] ?? k.value) + want * STICK_THROTTLE_RATE * span * dt, k.min, k.max); continue; }
    const v = (k.min + k.max) / 2 + want * reach * span / 2;
    if (v !== x.was) { R.knobs[k.name] = v; x.was = v; }
  }
}
function pilotHold() {   // the program's own Hold (its pilot "hold" button)
  endFlyTo('Holding here.');
  if (rtPilotDo('hold')) flashCtl('hold');
}
function pilotHome() {   // the program's own Home (its pilot "home" button); without one, the simulated drone is flown there
  const own = rtPilotKnob('home'), why = own ? (rtPilotDo('home'), '') : flyHome();
  if (why) { cardNote(why, 'warn'); cardRender(true); } else flashCtl('home');
}
function setPilotLevel(k) {
  pilot.level = k; vbSync();
}
function pilotSpeedsOpen() { pilotSpeedsDraw(); const d = $('#speedsDlg'); if (!d.open) d.showModal(); }
function pilotSpeedsDraw() {
  const fields = Object.entries(PILOT_FIELDS), box = $('#speedsBody'); box.textContent = '';
  setText($('#speedsWhat'), 'How far a key moves the program\'s sticks. What a full stick asks for is in the program: Tuning, Stick strength.');
  box.append(el('table', { class: 'speeds-tab ui-table' }, el('thead', {}, el('tr', {}, el('th', {}), ...fields.map(([, [n, u]]) => el('th', { scope: 'col', text: `${n} [${u}]` })))),
    el('tbody', {}, ...Object.entries(PILOT_LEVELS).map(([k, L]) => el('tr', {}, el('th', { scope: 'row', text: L.label }), ...fields.map(([f, [n, u, lo, hi]]) => {
      const pct = u === '%' ? 100 : 1, i = UI.input({ type: 'number', min: lo * pct, max: hi * pct, step: 'any', value: +(pilotSpeed(k)[f] * pct).toFixed(3), 'aria-label': `${L.label}: ${n} [${u}]`, 'data-speed': k + '.' + f });
      i.addEventListener('change', () => {
        const v = +i.value / pct, ok = i.value.trim() !== '' && v >= lo && v <= hi; if (!ok) { i.value = +(pilotSpeed(k)[f] * pct).toFixed(3); return; }
        cfg.speeds = pilotSpeedsFix({ ...cfg.speeds, [k]: { ...cfg.speeds?.[k], [f]: v } }) || undefined; undoKey = 'speed.' + k + f; save(); vbSync();
      });
      return el('td', {}, i);
    }))))));
}
// Keys. Ignored while typing in a text field or the code editor, and when ⌘/Ctrl/Alt is held.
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
// Reset, its key and its button (view-buttons.js): a tap resets the selected drone, held it resets all of them. With none
// selected a click on the button resets all; the key has to be held.
const RESET_HOLD_MS=650;
let resetHold=null;
function cancelResetHold() { if(resetHold)clearTimeout(resetHold.timer);resetHold=null; }
function resetDown() {
  if(resetHold || !fleet.ready)return;
  const hold=resetHold={owner:fleet.selected,fired:false,timer:null};
  hold.timer=setTimeout(()=>{if(resetHold!==hold)return;hold.fired=true;userWorldReset();},RESET_HOLD_MS);
}
function resetUp(fire,key) {
  const hold=resetHold;if(!hold)return;cancelResetHold();
  if(hold.fired || !fire || hold.owner!==fleet.selected)return;
  if(hold.owner)userAction('reset');else if(!key)userWorldReset();
}
window.addEventListener('blur',cancelResetHold);
document.addEventListener('focusin',e=>{if(typingIn(e.target))cancelResetHold();});
document.addEventListener('visibilitychange',()=>{if(document.hidden)cancelResetHold();});
// The keys of the buttons' functions. Edit mode's is the editor's own (editor.js: Escape and the bench go with it).
window.addEventListener('keydown', e => {
  if (e.defaultPrevented || e.metaKey || e.ctrlKey || e.altKey || ownsKey(e.target, e) || document.querySelector('dialog[open]')) return;
  const act = keyAct(e.code), F = act && act !== 'edit' && vbFn(act); if (!F || !fleet.ready || (!fleet.selected && !F.any)) return;
  e.preventDefault(); if (e.repeat || vb.down.has(e.code)) return;
  vb.down.set(e.code, act);
  if (F.down) F.down('key:' + e.code); else vbDo(act);
  vbSync();
});
window.addEventListener('keyup', e => {
  const act = vb.down.get(e.code); if (!act) return;
  vb.down.delete(e.code); e.preventDefault();   // (its keyup mustn't click anything)
  if (act === 'reset') resetUp(true, true); else vbFn(act)?.up?.('key:' + e.code, true);
  vbSync();
});
function keysLetGo() { for (const [code, act] of vb.down) if (act !== 'reset') vbFn(act)?.up?.('key:' + code, false); vb.down.clear(); releaseAll(); }
window.addEventListener('blur', keysLetGo);
document.addEventListener('visibilitychange', () => { if (document.hidden) keysLetGo(); });

// How far each speed goes: a window, from the ⚙ beside them
$('#speedsClose').addEventListener('click', () => $('#speedsDlg').close());
$('#speedsReset').addEventListener('click', () => { delete cfg.speeds; save(); pilotSpeedsDraw(); vbSync(); });
