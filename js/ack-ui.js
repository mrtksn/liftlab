'use strict';
// How a control that must be answered shows it, whatever kind it is (LiftLab's Control and Tuning tabs, the FC lab):
// waiting (a ring that turns), acknowledged (a tick, for a moment), or not (a cross, and why under it).
// state: { s: 'wait' | 'ok' | 'no', why } or null (drone-press.js pressState).
function ackMark(row, name, state) {
  const s = state?.s || '', why = s === 'no' ? state.why : '';
  if (!s && !row.dataset.ack) return;
  if (row.dataset.ack === s && (row._ackWhy || '') === why) return;
  if (s) row.dataset.ack = s; else delete row.dataset.ack;
  row._ackWhy = why;
  let mark = name.querySelector('.ack'), line = row.querySelector(':scope > .ack-why');
  if (!mark) { mark = document.createElement('span'); mark.className = 'ack'; mark.setAttribute('role', 'img'); name.append(mark); }
  mark.setAttribute('aria-label', s === 'wait' ? 'waiting for the answer' : s === 'ok' ? 'acknowledged' : s ? 'not done' : ''); mark.hidden = !s;
  const press = row.querySelector('.rt-press-lbl'); if (press) press.textContent = { wait: 'Waiting…', ok: 'Done', no: 'Not done' }[s] || 'Press';
  if (why && !line) { line = document.createElement('span'); line.className = 'ack-why'; line.setAttribute('role', 'alert'); row.append(line); }
  if (line) { line.textContent = why; line.hidden = !why; }
}
