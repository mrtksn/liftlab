'use strict';
// The ESP32's light sleep, as one small row: the Pi's setting (Auto-sleep, after how long) and whether it sleeps now.
// The same in the FC lab and in LiftLab's Control tab; the Pi keeps the setting (runner/pi/esp_sleep.h), neither page.
// send(bytes): to the Pi. Needs rt-program.js (rtSleepMsg); el and setText are the page's own.
function sleepRow(send, { el, setText }) {
  let S = null;
  const auto = el('input', { type: 'checkbox' }), after = el('input', { type: 'number', min: 5, max: 3600, step: 5, 'aria-label': 'Seconds without a program before it sleeps' });
  const state = el('span', { class: 'sleep-state', role: 'status' }), btn = el('button', { class: 'btn', type: 'button' }), why = el('p', { class: 'sleep-why' });
  const node = el('div', { class: 'sleep-row' },
    el('div', {}, el('label', {}, auto, ' Auto-sleep'), el('label', { title: 'How long without a program before it sleeps' }, 'after ', after, ' s')), el('div', {}, state, btn), why);
  auto.addEventListener('change', () => { send(rtSleepMsg(1, auto.checked ? 1 : 0)); auto.blur(); });
  after.addEventListener('change', () => { const v = Math.round(+after.value); if (v >= 5 && v <= 3600) send(rtSleepMsg(2, v)); after.blur(); });
  btn.addEventListener('click', () => send(rtSleepMsg(S && S.sleeping ? 4 : 3)));
  // sleep: the Pi's last word on it (rtSleepFrom), null while it isn't heard; info: what the Pi is ('i'); runs: a program flies
  const show = (sleep, info, runs) => {
    S = sleep; const off = !S || S.old;
    auto.disabled = after.disabled = off; btn.disabled = off || S.state === 'not heard' || (!S.sleeping && runs);
    if (S) { if (document.activeElement !== auto) auto.checked = S.auto; if (document.activeElement !== after) after.value = S.after; }
    setText(state, S ? S.state[0].toUpperCase() + S.state.slice(1) : '–'); state.dataset.state = S ? S.state : '';
    setText(btn, S && S.sleeping ? 'Wake' : 'Sleep now');
    const w = info && !(info.flags & 64) ? 'Update the Pi to use it.' : S && S.old ? 'Install the new ESP32 firmware to use it.' : S && S.why ? `Stayed awake: ${S.why}.` : '';
    setText(why, w); why.hidden = !w;
  };
  show(null, null, false);
  return { node, show };
}
