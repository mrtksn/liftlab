'use strict';
// Upload: the design onto the connected drone, from the Computers tab's tools (beside Library, Parts, Wiring). It's
// enabled only while the drone lacks some of the design, and asks which of those to send, each saying what it restarts:
//   wiring.txt   the ESP32's settings (pins, drivers, calibration): the ESP32 restarts with them
//   drone.dnc    where the flow camera and the other sensors sit: dfb_pi reads it at its start, so the Pi's software
//                restarts (its flight logs go)
//   links.txt    the radio links beside Wi-Fi (dfb_link)
//   program      the design's flight program, when the drone runs another (the FC lab sends it too)
// What the drone has: the Pi's files' sizes and CRC-32s (fget, as Compare reads them: drone-compare.js; drone.dnc by the
// CRC-32 it ends with), asked on connecting, after each upload and every UP_EVERY seconds. A Pi too old to answer is
// told apart by what this browser last sent there (drone-card.js cardSentAll). The ESP32's own settings aren't read
// here (Compare reads them): its wiring.txt on the Pi is what it was last given.

const UP = { host: '', have: {}, asked: -1e9, asking: false, busy: false, stop: false, said: '', msg: '', tone: '', why: '', pick: null, list: [], t: -1e9 };
const UP_EVERY = 60;   // [s] between asking the Pi what it has
const UP_ITEMS = {
  'wiring.txt': { label: 'Flight controller settings', does: 'the ESP32 restarts' },
  'drone.dnc': { label: 'Sensor places (flow camera)', does: 'the Pi\'s software restarts: its flight logs go' },
  'links.txt': { label: 'Radio links', does: 'for the Pi\'s link service' },
  program: { label: 'Flight program', does: 'the ESP32 keeps it' },
};
// A file as the Pi's fget tells it apart: its size, and its CRC-32 (drone.dnc: the one it ends with, as its own over
// the whole is always the same)
const upPrint = f => ({ size: f.data.length, crc: f.name.endsWith('.dnc') ? dcTail(f.data) : rnCrc32(f.data) });
const upRunning = () => droneOn() && typeof cardDroneRunning === 'function' && cardDroneRunning();

/* ── what the drone has ── */
async function upAsk() {
  if (UP.asking || UP.busy || DC.on || cardUp.on || !droneOn() || !cardPi()) return;
  UP.asking = true; const host = dlHost();
  try {
    const have = {};
    for (const name of DC_FILES) {
      const h = await dcHead(name);
      if (h && name.endsWith('.dnc')) h.crc = h.size >= 4 ? dcTail(await dcRange(name, h.size, h.size - 4, h.size)) : null;
      have[name] = h;
    }
    if (dlHost() === host) Object.assign(UP, { have, host, why: '' });
  } catch (e) { Object.assign(UP, { have: {}, host, why: e.message }); }
  finally { UP.asking = false; UP.asked = performance.now(); upRender(); }
}
// After an upload (here, Calibration's, or the IMU card's): what went up is what the Pi has now
function upSent(files, saved) {
  if (UP.host !== dlHost()) { UP.have = {}; UP.host = dlHost(); }
  for (const f of files) if (saved[f.name] === 'saved' || saved[f.name] === 'same') UP.have[f.name] = upPrint(f);
  upRender();
}

/* ── what differs ── */
// [{ key, label, does, state: 'same' | 'differ' | 'missing' | 'unknown' | 'sending', file? }], or why there's none
function upList() {
  const out = [], D = droneOn();
  if (!D) return { why: '', items: [] };
  if (cardPi()) {
    let files;
    try { files = cardUploadFiles(); } catch (e) { return { why: 'The design\'s files can\'t be made: ' + e.message, items: [] }; }
    const sent = ' ' + (cardSentAll()[dlHost()] || '') + ' ', known = UP.host === dlHost() && UP.why === '' && Object.keys(UP.have).length;
    for (const f of files) {
      const h = known ? UP.have[f.name] : undefined, me = upPrint(f);
      const state = h === null ? 'missing' : h ? (h.size === me.size && h.crc === me.crc ? 'same' : 'differ')
        : sent.includes(` ${cardPrint([f])} `) ? 'same' : 'unknown';
      out.push({ key: f.name, ...UP_ITEMS[f.name], state, file: f });
    }
  }
  if (D && softwareOf()) {
    const [same] = dlProgLine();
    if ((DL.U && !DL.U.done) || (DL.UP && !DL.UP.done)) out.push({ key: 'program', ...UP_ITEMS.program, state: 'sending' });
    else if (same != null) out.push({ key: 'program', ...UP_ITEMS.program, state: same ? 'same' : 'differ' });
  }
  return { why: '', items: out };
}
const upToSend = L => L.items.filter(i => i.state !== 'same' && i.state !== 'sending');
// Why the button is off, or ''
function upWhyNot(L) {
  if (!droneOn()) return 'Connect to the drone first';
  if (UP.busy) return 'Uploading…';
  if (upRunning()) return 'The drone\'s program is running: Stop motors first';
  if (L.why) return L.why;
  if (!upToSend(L).length) return UP.asking && !Object.keys(UP.have).length ? 'Asking the drone what it has…' : 'The drone has all of the design';
  return '';
}

/* ── the button ── */
function upButton() {
  return UI.button({ class: 'btn primary up-btn', id: 'upBtn', type: 'button', 'data-focus-key': 'up-btn', onclick: upOpen },
    el('span', { class: 'up-arrow', 'aria-hidden': 'true', text: '↑' }), el('span', { text: 'Upload' }), el('span', { class: 'up-count', id: 'upCount', hidden: true }));
}
function upRender() {
  const now = performance.now(); UP.t = now;
  const b = $('#upBtn'), L = upList(), why = upWhyNot(L), n = upToSend(L).length;
  UP.list = L;
  if (b) {
    b.disabled = !!why && !UP.busy; b.classList.toggle('is-busy', UP.busy);
    b.title = robotSays(UP.busy ? UP.said || 'Uploading…' : why || `Put ${upToSend(L).map(i => i.label.toLowerCase()).join(', ')} on the drone`);
    const c = $('#upCount'); c.hidden = !n || !!why; setText(c, String(n));
  }
  if ($('#uploadDlg')?.open) upDialog();
}

/* ── the dialog: which to send ── */
function upOpen() {
  const d = $('#uploadDlg'); if (!d) return;
  UP.pick = null; UP.msg = ''; UP.tone = '';
  if (!d.open) d.showModal();
  upRender();
}
function upDialog() {
  const body = $('#uploadBody'); if (!body) return;
  const L = UP.list, send = upToSend(L), same = L.items.filter(i => i.state === 'same');
  if (!UP.pick) UP.pick = Object.fromEntries(send.map(i => [i.key, true]));
  const focusKey = document.activeElement?.dataset?.focusKey;
  body.textContent = '';
  const STATE = { differ: 'differs', missing: 'not on the drone', unknown: 'can\'t tell', sending: 'on its way' };
  if (send.length) {
    const list = el('div', { class: 'up-list' });
    for (const i of send) {
      const box = el('input', { type: 'checkbox', 'data-focus-key': 'up-' + i.key, disabled: UP.busy || undefined });
      box.checked = !!UP.pick[i.key];
      box.addEventListener('change', () => { UP.pick[i.key] = box.checked; upDialog(); });
      list.append(el('label', { class: 'up-row' }, box, el('span', { class: 'up-name', text: i.label }), el('small', { class: 'up-state', text: STATE[i.state] }), el('small', { class: 'hint up-does', text: i.does })));
    }
    body.append(list);
  } else body.append(el('p', { class: 'ui-status ok', text: upWhyNot(L) || 'The drone has all of the design.' }));
  if (same.length) body.append(el('p', { class: 'hint', text: 'Already on the drone: ' + same.map(i => i.label.toLowerCase()).join(', ') + '.' }));
  const picked = send.filter(i => UP.pick[i.key]), why = upWhyNot(L);
  body.append(el('div', { class: 'design-tools' },
    UI.button({ class: 'btn primary', type: 'button', 'data-focus-key': 'up-go', disabled: !UP.busy && (!!why || !picked.length) || undefined,
      text: UP.busy ? 'Stop' : `Upload${picked.length > 1 ? ` ${picked.length}` : ''}`, onclick: () => { if (UP.busy) { UP.stop = true; cardUp.stop = true; } else upRun(picked); } }),
    UI.button({ class: 'btn', type: 'button', 'data-focus-key': 'up-compare', disabled: UP.busy || !droneOn() || undefined, text: 'Compare…', title: 'Read the ESP32\'s settings and the Pi\'s files, beside the design', onclick: () => { $('#uploadDlg').close(); dcOpen(); } })));
  if (UP.busy || UP.msg) body.append(el('p', { class: 'ui-status' + (UP.busy ? '' : UP.tone ? ' ' + UP.tone : ''), role: 'status', text: UP.busy ? (cardUp.on && cardUp.said ? cardUp.said.replace(/^Send wiring: /, '') : UP.said) + '…' : UP.msg }));
  robotWords(body);
  if (focusKey) body.querySelector(`[data-focus-key="${focusKey}"]`)?.focus({ preventScroll: true });
}

/* ── sending ── */
async function upRun(picked) {
  if (UP.busy || !picked.length) return;
  const wait = ms => new Promise(r => setTimeout(r, ms)), say = s => { UP.said = s; upRender(); };
  Object.assign(UP, { busy: true, stop: false, msg: '', tone: '' }); upRender();
  const done = [];
  try {
    if (picked.some(i => i.key === 'program')) {
      say('The flight program');
      const sw = softwareOf(); if (!sw) throw new Error('the design has no program');
      const why = dlSendProgram({ files: { ...sw.project.files }, panel: sw.project.panel, constants: sw.project.constants }, 'Upload');
      if (why) throw new Error('the program: ' + why);
      const U = DL.U;
      while (droneOn() && ((U && !U.done) || (DL.UP && !DL.UP.done))) { if (UP.stop) throw new Error('stopped'); await wait(200); }
      if (!U || !U.took) throw new Error('the program didn\'t reach the drone' + (DL.say ? `: ${DL.say}` : ''));
      done.push('the program'); await wait(500);
    }
    const files = picked.filter(i => i.file).map(i => i.file);
    if (files.length) {
      if (!droneOn()) throw new Error('the link to the drone is gone');
      if (upRunning()) throw new Error('the drone\'s program is running: Stop motors first');
      say('Sending');
      Object.assign(cardUp, { on: true, stop: UP.stop, said: '' });
      let r; try { r = await cardUpload(files); } finally { cardUp.on = false; }
      if (r.tone === 'bad' || /stopped/.test(r.text)) throw new Error(r.text.replace(/^Send wiring (failed: )?/, ''));
      done.push(...files.map(f => UP_ITEMS[f.name].label.toLowerCase()));
      if (files.some(f => f.name === 'drone.dnc' && r.saved?.[f.name] === 'saved')) {
        say('Restarting the Pi\'s software');
        const s = await fcalAsk('restart', /^restart:/);
        if (!(s && /starts (it )?again/.test(s))) throw new Error(`sent, but the Pi's software didn't restart${s ? ` (${s.replace(/^restart:\s*/, '')})` : ''}: it uses the sensor places after a restart`);
        done.push('the Pi restarted');
      }
    }
    Object.assign(UP, { msg: `On the drone: ${done.join(', ')}.${robotFlies() ? ' First flight after this: low, and ready to stop.' : ''}`, tone: 'ok' });
  } catch (e) {
    Object.assign(UP, { msg: e.message === 'stopped' ? 'Stopped.' : `${done.length ? `Sent ${done.join(', ')}; then ` : ''}${e.message}`, tone: e.message === 'stopped' ? '' : 'bad' });
  } finally {
    UP.busy = false; UP.pick = null; UP.asked = -1e9; upRender();
  }
}

/* ── keeping it current ── */
{ let on = false;
  setInterval(() => {
    const b = $('#upBtn'), D = droneOn();
    if (D !== on) { on = D; UP.have = {}; UP.why = ''; UP.asked = -1e9; }
    if (D && !UP.busy && !upRunning() && performance.now() - UP.asked > UP_EVERY * 1000) upAsk();
    if ((b && b.offsetParent) || $('#uploadDlg')?.open) upRender();
  }, 1000); }
{ const c = $('#uploadClose'); if (c) c.addEventListener('click', () => $('#uploadDlg').close()); }
