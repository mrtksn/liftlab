'use strict';
// Install: putting a board's part of the design on a real board (Computers tab → a board → Install).
// An ESP32 is flashed from the page over USB (Web Serial and esptool-js, js/vendor/esptool.js, loaded when first
// needed) with the firmware in firmware/ (tools/build_firmware.sh), then sent its wiring over the same cable (settings
// frames, rn_link.h); the program comes from the FC lab. A Raspberry Pi gets a step-by-step guide with the commands to
// paste into its terminal (over SSH): the design's files travel inside them.

const FW_DIR = 'firmware/';
const LK = { PROGRAM: 1, STATUS: 2, SETTING: 5, EVENT: 0x81, REPORT: 0x82 };
const INST = { target: null, guide: null, conn: null, connWhy: '', connTarget: null, busy: false, preparing: false, fw: null, files: null, log: [], board: null };
const instPref = (k, d) => { try { return localStorage.getItem('dfb.install.' + k) ?? d; } catch (e) { return d; } };
const instSave = (k, v) => { try { localStorage.setItem('dfb.install.' + k, v); } catch (e) {} };

/* ───────── MD5 (esptool-js checks what it wrote against the board's own MD5 of the flash) ───────── */
function md5hex(bytes) {
  const K = new Uint32Array(64), S = [7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21];
  for (let i = 0; i < 64; i++) K[i] = Math.floor(Math.abs(Math.sin(i + 1)) * 2 ** 32);
  const n = bytes.length, len = ((n + 8) >> 6) + 1 << 6, m = new Uint8Array(len); m.set(bytes); m[n] = 0x80;
  const dv = new DataView(m.buffer); dv.setUint32(len - 8, n * 8 >>> 0, true); dv.setUint32(len - 4, Math.floor(n / 0x20000000), true);
  let a0 = 0x67452301, b0 = 0xefcdab89, c0 = 0x98badcfe, d0 = 0x10325476;
  for (let o = 0; o < len; o += 64) {
    let a = a0, b = b0, c = c0, d = d0;
    for (let i = 0; i < 64; i++) {
      let f, g;
      if (i < 16) { f = (b & c) | (~b & d); g = i; } else if (i < 32) { f = (d & b) | (~d & c); g = (5 * i + 1) % 16; }
      else if (i < 48) { f = b ^ c ^ d; g = (3 * i + 5) % 16; } else { f = c ^ (b | ~d); g = (7 * i) % 16; }
      const t = d; d = c; c = b;
      const x = (a + f + K[i] + dv.getUint32(o + g * 4, true)) | 0, s = S[(i >> 4) * 4 + (i & 3)];
      b = (b + ((x << s) | (x >>> (32 - s)))) | 0; a = t;
    }
    a0 = (a0 + a) | 0; b0 = (b0 + b) | 0; c0 = (c0 + c) | 0; d0 = (d0 + d) | 0;
  }
  return [a0, b0, c0, d0].map(v => [0, 8, 16, 24].map(s => ((v >>> s) & 255).toString(16).padStart(2, '0')).join('')).join('');
}

/* ───────── the link's frames: DF, type, length (u32), payload, CRC-32 of type+length+payload ───────── */
function dfFrame(type, payload = new Uint8Array(0)) {
  const p = payload instanceof Uint8Array ? payload : new TextEncoder().encode(String(payload));
  const out = new Uint8Array(11 + p.length), dv = new DataView(out.buffer);
  out[0] = 0x44; out[1] = 0x46; out[2] = type; dv.setUint32(3, p.length, true); out.set(p, 7);
  dv.setUint32(7 + p.length, rnCrc32(out.subarray(2, 7 + p.length)), true);
  return out;
}
// Bytes from the board → frames and lines of text (the boot log, printf), as fly.py reads them.
function dfParser(onFrame, onText) {
  let buf = new Uint8Array(0), text = '';
  const line = s => { for (const l of s.split('\n')) if (l.trim()) onText(l.replace(/\r$/, '')); };
  return bytes => {
    const nb = new Uint8Array(buf.length + bytes.length); nb.set(buf); nb.set(bytes, buf.length); buf = nb;
    for (;;) {
      let i = -1; for (let k = 0; k + 1 < buf.length; k++) if (buf[k] === 0x44 && buf[k + 1] === 0x46) { i = k; break; }
      if (i !== 0) {
        const cut = i < 0 ? buf.length - (buf.length && buf[buf.length - 1] === 0x44 ? 1 : 0) : i;
        text += new TextDecoder().decode(buf.subarray(0, cut)); buf = buf.slice(cut);
        const nl = text.lastIndexOf('\n'); if (nl >= 0) { line(text.slice(0, nl)); text = text.slice(nl + 1); }
        if (text.length > 400) { line(text); text = ''; }
        if (i < 0) return;
        continue;
      }
      if (buf.length < 7) return;
      const dv = new DataView(buf.buffer, buf.byteOffset), type = buf[2], n = dv.getUint32(3, true);
      if (n > 4096) { text += 'DF'; buf = buf.slice(2); continue; }
      if (buf.length < 11 + n) return;
      if (rnCrc32(buf.subarray(2, 7 + n)) !== dv.getUint32(7 + n, true)) { text += 'DF'; buf = buf.slice(2); continue; }
      const payload = buf.slice(7, 7 + n); buf = buf.slice(11 + n); onFrame(type, payload);
    }
  };
}

/* ───────── a board on a USB serial port ───────── */
class BoardConn {
  constructor(port, opts) { this.port = port; this.o = opts; this.waits = []; this.closing = false; }
  async open(baud) {
    this.baud = baud;
    await this.port.open({ baudRate: baud, bufferSize: 1 << 16 });
    // DTR and RTS both off: on most ESP32 boards that's "run" (one without the other holds it in reset or the bootloader)
    try { await this.port.setSignals({ dataTerminalReady: false, requestToSend: false }); } catch (e) {}
    const feed = dfParser((t, p) => this.frame(t, p), s => { this.o.text(s); this.match(s); });
    this.reading = (async () => {
      let yieldAt = Date.now();
      while (this.port.readable && !this.closing) {
        this.reader = this.port.readable.getReader();
        try { for (;;) {
          const { value, done } = await this.reader.read(); if (done || this.closing) break;
          if (value) feed(value);
          // A port with buffered errors can otherwise keep the microtask queue busy indefinitely.
          if (Date.now() - yieldAt >= 8) { await new Promise(r => setTimeout(r, 0)); yieldAt = Date.now(); }
        } }
        catch (e) { if (!this.closing) this.o.text('(the port stopped: ' + e.message + ')'); }
        finally { try { this.reader.releaseLock(); } catch (e) {} }
        if (!this.closing) await new Promise(r => setTimeout(r, 50));
      }
    })();
  }
  frame(type, p) {
    if (type === LK.EVENT || type === LK.REPORT) { const s = new TextDecoder().decode(p).replace(/\s+$/, ''); this.o.text(s, type === LK.EVENT ? 'ev' : 'rep'); this.match(s, type); }
  }
  match(s, type) { for (const w of this.waits.slice()) if (w.test(s, type)) { this.waits.splice(this.waits.indexOf(w), 1); w.done(s); } }
  waitFor(test, ms) {
    return new Promise(res => { const w = { test, done: s => { clearTimeout(w.t); res(s); } }; w.t = setTimeout(() => { this.waits.splice(this.waits.indexOf(w), 1); res(null); }, ms); this.waits.push(w); });
  }
  async write(bytes) {   // one at a time: the port gives its writer to one, and the version is asked while a setting goes
    const before = this.sending; let done; this.sending = new Promise(r => { done = r; });
    try { await before; const w = this.port.writable.getWriter(); try { await w.write(bytes); } finally { w.releaseLock(); } } finally { done(); }
  }
  async close() {
    this.closing = true;
    try { if (this.reader) await this.reader.cancel(); } catch (e) {}
    try { await this.reading; } catch (e) {}
    try { await this.port.close(); } catch (e) {}
  }
}

const shq = s => /^[A-Za-z0-9_.,:@%+=\/-]+$/.test(s) ? s : `'${String(s).replace(/'/g, `'\\''`)}'`;   // a word for the shell
/* ───────── which board, what it needs ───────── */
// The target: a board of the design, or 'radio': an ESP32 on USB as a link's radio (ESP-NOW, Bluetooth LE, nRF24L01)
const instKind = t => t === 'radio' ? (ESP_PROFILES[instPref('radioKind', 's3')] ? instPref('radioKind', 's3') : 's3') : t.kind;
const instProfile = t => ESP_PROFILES[instKind(t)];
const instName = t => t === 'radio' ? 'ESP32 radio' : t.name;
const designBase = () => ((typeof designs !== 'undefined' && designs.name) || 'drone').replace(/[^\w.-]+/g, '-');
function instDownload(f) {
  const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([f.data], { type: 'application/octet-stream' }));
  a.download = designBase() + f.name.slice(f.name.lastIndexOf('.')); document.body.append(a); a.click();
  setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
}
const instMsg = (n, text, cls) => { if (!n) return; n.textContent = text; n.className = 'ui-status inst-msg' + (cls ? ' ' + cls : ''); };
const b64 = bytes => { let s = ''; for (let i = 0; i < bytes.length; i += 0x8000) s += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000)); return btoa(s); };
async function sha256hex(bytes) { const h = await crypto.subtle.digest('SHA-256', bytes); return [...new Uint8Array(h)].map(x => x.toString(16).padStart(2, '0')).join(''); }

/* ───────── the dialog: a guide, one step on screen (UI.steps) ───────── */
// Each step says one thing to do and has the one button or command that does it. What only some people need (it can't
// connect, options, doing it by hand) is folded under it, named by what it's for.
// A command to copy, under where it's typed: 'pi', 'here' (this computer), or 'repo' (this computer, in LiftLab's folder).
const CMD_WHERE = { pi: 'On the Pi', here: 'On this computer', repo: 'On this computer, in LiftLab\'s folder' };
function cmdBox(text, label, where = 'here') {
  const code = el('code', { text });
  const copy = UI.button( { class: 'btn xs', type: 'button', text: 'Copy', 'aria-label': 'Copy ' + (label || 'the command') });
  copy.addEventListener('click', async () => {
    let ok = false; try { await navigator.clipboard.writeText(code.textContent); ok = true; } catch (e) {
      const r = document.createRange(); r.selectNodeContents(code); const s = getSelection(); s.removeAllRanges(); s.addRange(r); try { ok = document.execCommand('copy'); } catch (x) {}
    }
    copy.textContent = ok ? 'Copied' : 'Select and copy'; setTimeout(() => { copy.textContent = 'Copy'; }, 1500);
  });
  const box = el('div', { class: 'cmd' }, el('div', { class: 'cmd-bar' }, el('span', { text: CMD_WHERE[where] }), copy), el('pre', {}, code)); box.code = code; return box;
}
const instLead = html => el('p', { class: 'inst-lead', html });
const instHint = html => el('p', { class: 'hint', html });
const instNote = (text, tone) => el('p', { class: 'ui-notice' + (tone ? ' ' + tone : ''), text });
const instList = (...items) => el('ul', { class: 'inst-list' }, ...items.map(x => typeof x === 'string' ? el('li', { html: x }) : el('li', {}, x)));
const instFold = (title, attrs, ...kids) => UI.details({ class: 'fold', title, ...attrs }, ...kids);
const instFolds = (...folds) => el('div', { class: 'inst-folds' }, ...folds);

// While something runs on the board (a write, the wiring, a port being opened) the guide stays on its step.
const instLock = () => { if (INST.guide) INST.guide.hold(INST.busy || INST.preparing); };
async function installPreparation(run){
  INST.preparing=true;instLock();
  try{return await run();}finally{INST.preparing=false;instLock();}
}
// Where a Pi's guide was left (its steps are done over a while, with a restart in between): kept for this design's board
const instPlaceKey = t => `at.${designBase()}.${t.id}`;
function instPlace(t) { try { return JSON.parse(instPref(instPlaceKey(t), '{}')) || {}; } catch (e) { return {}; } }
function openInstall(target) {
  if (INST.conn && INST.connTarget !== target) { INST.conn.close(); INST.conn = null; INST.board = null; }
  const again = INST.guide && INST.target === target && $('#installDlg').open ? { at: INST.guide.current } : null;
  INST.target = target; INST.guide = null; INST.connWhy = '';
  const dlg = $('#installDlg'), kind = instKind(target), K = BOARD_KINDS[kind], body = $('#installBody');
  setText($('#installTitle'), `Install: ${instName(target)}`);
  setText($('#installSub'), target === 'radio' ? 'One at each end of the link' : `${K.label} · ${target.tasks.map(taskShort).filter(Boolean).join(', ') || 'nothing to do yet'}`);
  const wrong = !K.mcu && boardWiringPlan(target).errors;
  if (wrong && wrong.length) body.replaceChildren(el('div', { class: 'inst-wrong' }, instLead('This board\'s connections need fixing first, on its card in <b>Computers</b>.'), ...wrong.map(text => instNote(text, 'bad'))));
  else {
    const place = again || (K.mcu ? {} : instPlace(target));
    INST.guide = UI.steps({ label: 'Steps', items: K.mcu ? espGuide(target) : piGuide(target, K), current: place.at, done: place.done, onFinish: closeInstall,
      onChange: (at, done) => {
        if (!K.mcu) instSave(instPlaceKey(target), JSON.stringify({ at, done }));
        else if (at === 'check' && INST.port && !INST.conn && !INST.busy && !INST.preparing) espConnect();   // (the port is known: no question to ask)
      } });
    body.replaceChildren(INST.guide.node);
  }
  if (!dlg.open) dlg.showModal();
  $('#installTitle').focus();                       // (not its first input)
  if (K.mcu) instConnUi();                          // (now that it's in the page: the connected board's build)
}
function closeInstall() {
  if (INST.busy||INST.preparing) { INST.guide?.say('Wait until the board is done.'); return; }
  if (INST.conn) { INST.conn.close(); INST.conn = null; INST.board = null; }
  $('#installDlg').close();
}

/* ───────── ESP32 ───────── */
const INST_NO_USB = 'This browser can\'t reach USB ports. Open LiftLab in Chrome or Edge on a computer.';
function espGuide(t) {
  INST.files = null; INST.customFirmware = false;
  if (!(INST.conn && INST.connTarget === t)) INST.log = [];
  return [espPlugStep(t), espFirmwareStep(t), ...(t === 'radio' ? [] : [espWiringStep(t)]), espCheckStep(t)];
}
function espPlugStep(t) {
  const step = (...body) => ({ key: 'plug', label: 'Plug in', title: 'Plug it in', body });
  const noUsb = 'serial' in navigator ? null : instNote(INST_NO_USB, 'warn'), cable = '<b>Connect the board to this computer</b> with a USB cable that carries data. Some only charge.';
  if (t === 'radio') {
    const chip = UI.select({ id: 'instRadioKind' }, ...Object.entries(ESP_PROFILES).map(([k, P]) => el('option', { value: k, text: P.label }))); chip.value = instKind(t);
    chip.addEventListener('change', () => { instSave('radioKind', chip.value); openInstall('radio'); });
    return step(...[noUsb].filter(Boolean), UI.field({ label: 'Board', hint: 'Bluetooth LE needs an S3 or C3.', class: 'inst-field' }, chip), instLead(cable), instHint('There is nothing to set up on it: the link program gives it its channel and phrase.'));
  }
  const plan = boardWiringPlan(t), props = plan.motors.length, turns = jointRows(computers(), cfg.comps, t).length, bridges = joints().some(j => wiredTo(j) === t && motorTypeOf(j).signal === 'bridge'), mosfet = bridges || plan.motorConfigs.some(m => m.driver === 'brushed');
  return step(...[noUsb, t.tasks.includes('core') ? null : instNote('This board doesn\'t run the flight program. Give it that job first: Computers → Architecture.', 'warn')].filter(Boolean),
    el('ol', { class: 'inst-list inst-do' }, ...[...(props || !turns ? ['<b>Take the propellers off.</b> A wrong pin in the wiring can spin a motor.'] : []),
      ...(turns ? ['<b>Give the joints room to turn</b>, wheels off the ground. A wrong pin in the wiring can move them.'] : []),
      (props || batteryParts(cfg.comps).length ? '<b>Unplug the battery</b>, or take the ESCs\' 5 V wire off the board.' : '<b>No other 5 V into the board</b> while it\'s on USB.') + ' Two supplies at once can push current into your computer.',
      ...(mosfet ? ['<b>Keep the motors\' power off</b> until the wiring is sent. Wiring the board saved earlier can turn motors on a MOSFET or an H-bridge on.'] : []), cable].map(html => el('li', { html }))));
}
function espFirmwareStep(t) {
  const radio = t === 'radio', fwName = radio ? 'radio' : 'flight', profile = instProfile(t);
  const prog = el('progress', { max: 1, value: 0, hidden: '', 'aria-label': 'Writing the firmware' }), msg = UI.status( { class: 'inst-msg', id: 'installBusy' });
  const go = UI.button( { class: 'btn primary', id: 'instFlash', text: 'Install over USB' });
  go.addEventListener('click', () => espFlash(fwName, profile, prog, msg));
  if (!('serial' in navigator)) { go.disabled = true; instMsg(msg, INST_NO_USB, 'bad'); }
  const pick = UI.input( { type: 'file', multiple: '', accept: '.bin', hidden: '', id: 'instFiles' }), picked = UI.status({ class: 'inst-msg' });
  const pickBtn = UI.button( { class: 'btn sm', text: 'Use firmware files from this computer…', title: `The three .bin files from firmware/${profile.chip}-${fwName}/` });
  pickBtn.addEventListener('click', () => pick.click());
  pick.addEventListener('change', () => { INST.files = [...pick.files]; instMsg(picked, INST.files.length ? `It will write ${INST.files.map(f => f.name).join(', ')}.` : ''); });
  return { key: 'firmware', label: 'Firmware', title: 'Install the firmware', action: true, body: [
    instLead('Press the button and pick the board\'s port: ' + (profile.usbOwn ? '<i>USB JTAG/serial debug unit</i>' : '<i>CP2102</i>, <i>CH340</i>, <i>USB Serial</i> or <i>USB JTAG/serial debug unit</i>') + '. It takes about half a minute.'),
    el('div', { class: 'inst-row' }, go), prog, msg,
    instFolds(
      instFold('It can\'t connect', { id: 'instTrouble' }, instList(
        'Hold the board\'s <b>BOOT</b> button while you press Install over USB. Let go once it starts writing.',
        'Try another USB cable, or the board\'s other USB port if it has two.',
        'Close whatever else uses the port, such as Arduino or a serial monitor.',
        UI.button({ class: 'ui-link', text: 'See what the board said', onclick: () => instShowMessages() }))),
      instFold('Options', {}, el('label', { class: 'check' }, UI.input( { type: 'checkbox', id: 'instErase' }), 'Erase the whole board first. It forgets its saved wiring.'),
        el('div', { class: 'inst-row' }, pickBtn, pick), picked),
      espByHand(profile, radio, fwName))] };
}
function espByHand(profile, radio, fwName) {
  const dir = FW_DIR + profile.chip + '-' + fwName + '/', app = radio ? 'dfb_radio.bin' : 'dfb_flight.bin', src = radio ? 'runner/link/esp32' : 'runner/fc/esp32';
  const files = el('table', { class: 'inst-files ui-table' }, el('tbody', {},
    ...[['bootloader.bin', '0x' + profile.boot.toString(16), 'Starts the firmware'],
      ['partition-table.bin', '0x8000', 'How the flash is divided. The wiring is kept at 0x9000'],
      [app, '0x10000', radio ? 'The radio' : 'The flight controller\'s software']]
      .map(([f, at, what]) => el('tr', {}, el('td', {}, el('a', { href: dir + f, download: f, text: f })), el('td', { class: 'mono', text: at }), el('td', { text: what })))));
  return instFold('By hand, with esptool', {},
    instHint('Needs Espressif\'s esptool: <code>pip install esptool</code>. <code>PORT</code> is the board\'s port: <code>/dev/cu.usbserial-…</code> on a Mac, <code>/dev/ttyUSB0</code> on Linux, <code>COM3</code> or similar on Windows.'),
    cmdBox(`cd ${dir}\nesptool.py --chip ${profile.chip} -p PORT -b 460800 write_flash @flash_args`, 'the flash command', 'repo'),
    instHint('It keeps what the board saved. To forget that too, first run <code>esptool.py -p PORT erase_flash</code>. The files, and where each is written:'), files,
    instHint('To build them yourself, with ESP-IDF 5.x:'),
    cmdBox(`cd ${src}\nidf.py set-target ${profile.chip}\nidf.py -p PORT build flash monitor`, 'the build command', 'repo'));
}
function espWiringStep(t) {
  const wiring = boardWiringPlan(t), { bus } = wiring, msg = UI.status( { class: 'inst-msg' });
  const pin = n => Number.isInteger(n) && n >= 0 ? el('td', { text: 'GPIO ' + n }) : el('td', { class: 'bad', text: 'no pin: it won\'t arm' });
  const row = (name, at, how) => el('tr', {}, el('th', { scope: 'row', text: name }), typeof at === 'string' ? el('td', { text: at }) : pin(at), el('td', { text: how }));
  const map = el('table', { class: 'inst-map ui-table' }, el('tbody', {},
    ...actuators().map((c, i) => row(c.name, wiring.motors[i], wiring.motorConfigs[i]?.driver === 'brushed' ? `MOSFET, ${wiring.joints ? wiring.joints.pwmHz : bus.brushedHz} Hz, at most ${wiring.motorConfigs[i].maxDuty}%` : 'PWM ESC')),
    ...jointRows(computers(), cfg.comps, t).map(r => row(r.device, r.pins.length === 1 || r.pins.some(q => q.pin < 0) ? r.pins.find(q => q.pin < 0)?.pin ?? r.pins[0].pin : r.pins.length ? 'GPIO ' + r.pins.map(q => q.pin).join(', ') : '', r.how)),
    row('Sensors', `GPIO ${bus.sda} and ${bus.scl}`, 'I²C: SDA and SCL'),
    ...(bus.fcLinkTx >= 0 && bus.fcLinkRx >= 0 ? [row('Pi', `GPIO ${bus.fcLinkTx} and ${bus.fcLinkRx}`, 'Serial: TX and RX')] : []),
    ...(bus.batteryPin >= 0 ? [row('Battery voltage', bus.batteryPin, `Divider ${bus.batteryDivider}`)] : [])));
  const send = UI.button( { class: 'btn primary', id: 'instSendWire', text: 'Send wiring' });
  send.addEventListener('click', async () => {
    if (!await espConnect()) { instMsg(msg, INST.connWhy || 'Not connected: plug the board in and pick its port.', 'bad'); return; }
    await installPreparation(() => espSendWiring(wiring.motors.join(','), wiring.servos.join(','), msg));   // (all its lines are one job)
  });
  let ack = null;
  if (Object.values(wiring.sensors).some(s => s.driver === 'custom')) {
    const box = UI.input({ type: 'checkbox', id: 'instCustomBuilt' }); box.checked = INST.customFirmware;
    box.addEventListener('change', () => { INST.customFirmware = box.checked; });
    ack = el('label', { class: 'check' }, box, 'This board runs firmware rebuilt with this design\'s custom C driver');
  }
  send.disabled = !('serial' in navigator) || !!wiring.errors.length;
  if (!('serial' in navigator)) instMsg(msg, INST_NO_USB, 'bad');
  return { key: 'wiring', label: 'Wiring', title: 'Send its wiring', action: true, body: [
    instLead('This tells the board which pin each part is on. It saves it and restarts. Send it again whenever the wiring changes.'),
    ...wiring.errors.map(text => instNote(text, 'bad')), ...wiring.warnings.map(text => instNote(text, 'warn')),
    map, instHint('A pin is wrong? Close this and change it on the part\'s card in Computers.'),
    ...(ack ? [ack] : []), el('div', { class: 'inst-row' }, send), msg,
    instFolds(instFold('By hand, through the Pi', {},
      instHint('The Pi passes each line on to the ESP32. <code>liftlab logs flight</code> shows its answers.'),
      cmdBox(`${hardwareSettings(wiring).map(line => 'liftlab send flight esp32 ' + shq(line)).join('\n')}\nliftlab send flight esp32 save\nliftlab send flight esp32 reboot`, 'the liftlab commands', 'pi'),
      instHint('Or put the settings in <code>~/liftlab/design/wiring.txt</code>, one a line, and run <code>liftlab send flight wiring</code>.')))] };
}
function espCheckStep(t) {
  const radio = t === 'radio', serialOk = 'serial' in navigator;
  const con = el('pre', { class: 'inst-console ui-output', id: 'instConsole', 'aria-live': 'polite', 'aria-label': 'What the board says' });
  const line = UI.input( { type: 'text', id: 'instLine', placeholder: 'show', 'aria-label': 'Send a line to the board', spellcheck: 'false', autocomplete: 'off' });
  const send = UI.button( { class: 'btn', text: 'Send' });
  const baud = UI.select( { id: 'instBaud', 'aria-label': 'Speed' }, ...(radio ? [115200] : [921600, 460800, 230400, 115200]).map(b => el('option', { value: b, text: b + ' baud' })));
  const conn = UI.button( { class: 'btn primary', id: 'instConn', text: 'Connect' });
  conn.addEventListener('click', async () => { if (INST.conn) { await INST.conn.close(); INST.conn = null; INST.board = null; instConnUi(); } else await espConnect(); });
  const sendLine = async () => {
    const s = line.value.trim(); if (!s) return;
    if (!await espConnect()) return;
    instLog('› ' + s, 'me');
    if (s === 'status') await INST.conn.write(dfFrame(LK.STATUS));
    else await INST.conn.write(dfFrame(LK.SETTING, s.replace(/^set\s+/, '')));
    line.value = '';
  };
  send.addEventListener('click', sendLine); line.addEventListener('keydown', e => { if (e.key === 'Enter') { e.preventDefault(); sendLine(); } });
  if (!serialOk) [conn, send, line].forEach(x => { x.disabled = true; });
  for (const [s, k] of INST.log) con.append(el('span', { class: k || '', text: s + '\n' }));   // (the guide opened again on the same cable: its messages so far)
  const words = radio ? [['show', 'its settings'], ['version', 'its firmware']]
    : [['show', 'its settings'], ['status', 'what it\'s doing'], ['scan', 'which I²C addresses answer'], ['version', 'its firmware'], ['motors=' + instProfile(t).motors.slice(0, 4).join(','), 'a setting; then save, and reboot']];
  return { key: 'check', label: 'Check', title: 'Check it', action: true, body: [
    instLead('Connect, and the board says which firmware it runs.'),
    ...(serialOk ? [] : [instNote(INST_NO_USB, 'warn')]),
    el('div', { class: 'inst-row' }, conn), UI.status({ class: 'inst-msg', id: 'instFw' }),
    instHint(radio ? 'Then plug it into the computer or the Pi at its end of the link.' : 'Then unplug it from this computer and wire it to the Pi. The flight program comes from the FC lab, through the Pi. Until you press Run there, the motors stay stopped.'),
    instFolds(instFold('Messages and settings', { id: 'instMessages', onToggle: open => { if (open) con.scrollTop = con.scrollHeight; } }, con,
      el('div', { class: 'inst-row inst-line' }, line, send, baud),
      el('dl', { class: 'inst-words' }, ...words.flatMap(([w, what]) => [el('dt', {}, el('code', { text: w })), el('dd', { text: what })]))))] };
}
function instShowMessages() { INST.guide?.go('check'); const f = $('#instMessages'); if (f) f.open = true; }

const instLogRender = { pending: [], console: null, timer: null };
function instLogFlush() {
  instLogRender.timer = null;
  const con = $('#instConsole'), pending = instLogRender.pending;
  instLogRender.pending = [];
  // Reopening the dialog renders INST.log itself; do not duplicate its old pending lines.
  if (!con || con !== instLogRender.console || !pending.length) return;
  const near = con.scrollHeight - con.scrollTop - con.clientHeight < 30;
  const batch = document.createDocumentFragment();
  for (const [s, cls] of pending) batch.append(el('span', { class: cls || '', text: s + '\n' }));
  con.append(batch);
  while (con.childNodes.length > 400) con.firstChild.remove();
  if (near) con.scrollTop = con.scrollHeight;
}
function instLog(s, cls) {
  const con = $('#instConsole'); if (!con) return;
  s = String(s); if (s.length > 2048) s = s.slice(0, 2048) + ' … [line truncated]';
  INST.log.push([s, cls]); if (INST.log.length > 400) INST.log.splice(0, INST.log.length - 400);
  if (instLogRender.console !== con) { instLogRender.console = con; instLogRender.pending = []; }
  instLogRender.pending.push([s, cls]);
  if (instLogRender.pending.length > 400) instLogRender.pending.splice(0, instLogRender.pending.length - 400);
  if (instLogRender.timer === null) instLogRender.timer = setTimeout(instLogFlush, 100);
}
function instConnUi() {
  instLock();
  const c = $('#instConn'); if (!c) return;
  c.textContent = INST.conn ? 'Disconnect' : 'Connect'; c.classList.toggle('primary', !INST.conn); const b = $('#instBaud'); if (b) b.disabled = !!INST.conn;
  instFwRender();
}
/* ───────── which build the board runs ───────── */
// The boards say "firmware COMMIT CHIP ROLE" (asked with "version"). Firmware from
// before that answers "expected key=value": an old build.
let instManifest = null;
async function fwManifest() {
  if (instManifest) return instManifest;
  try { const r = await fetch(FW_DIR + 'manifest.json', { cache: 'no-cache' }); if (r.ok) instManifest = await r.json(); } catch (e) {}
  return instManifest;
}
function instFwLine(s) {
  const m = /^firmware (\S+) (esp32\w*) (flight|radio)$/.exec(s); if (!m) return;
  INST.board = { commit: m[1], chip: m[2], role: m[3] }; instFwRender();
}
async function instAskVersion(c) {
  if (!c) return;
  let heard = false;
  for (let k = 0; k < 2 && INST.conn === c && !INST.board; k++) {
    if (k) await new Promise(r => setTimeout(r, 2500));                 // (just restarted: its link starts after the boot log)
    if (INST.conn !== c || INST.board) return;
    const w = c.waitFor(s => /^firmware |^expected key=value|^unknown \(/.test(s), 1500);
    try { await c.write(dfFrame(LK.SETTING, 'version')); } catch (e) { return; }
    const r = await w; if (r) heard = true;
    if (r && !/^firmware /.test(r)) { INST.board = { old: true }; instFwRender(); return; }
  }
  if (!heard && INST.conn === c && !INST.board) { INST.board = { silent: true }; instFwRender(); }
}
async function instFwRender() {
  const p = $('#instFw'); if (!p) return;
  const on = INST.conn && INST.connTarget === INST.target, b = on ? INST.board : null;
  if (!b) { instMsg(p, on ? 'Connected. Asking which firmware it runs…' : INST.connWhy, on ? '' : 'bad'); return; }
  const man = await fwManifest(); if ($('#instFw') !== p || INST.board !== b) return;
  const t = INST.target, profile = instProfile(t), role = t === 'radio' ? 'radio' : 'flight', page = man && man.commit;
  const base = x => String(x).split(/[+-]/)[0], roles = { radio: 'an ESP32 radio', flight: 'a flight controller' };
  // [what to say, tone]: 'good' ticks the step
  const [text, tone] = b.silent ? ['Connected, but it doesn\'t say which firmware it runs. Install the firmware (step 2), or try another speed under Messages and settings.', 'bad']
    : b.old ? [`It answers, with firmware older than this page's${page ? ` (${page}, built ${man.built})` : ''}. Install the firmware again (step 2).`, 'bad']
    : b.chip !== profile.chip ? [`This board is an ${b.chip}, but the design says ${profile.label}. Plug in the right board, or change its kind in Computers.`, 'bad']
    : b.role !== role ? [`This board has the software of ${roles[b.role]}. Install the firmware (step 2) to make it ${roles[role]}.`, 'bad']
    : !page ? [`It answers, with firmware ${b.commit}. This page's own version didn't load, so they can't be compared.`, '']
    : b.commit === page ? [`It answers, with this page's firmware (${page}, built ${man.built}).`, 'good']
    : base(b.commit) === base(page) ? [`It answers, with firmware ${b.commit}. This page's is ${page}, and one of the two was built with local changes. Install it again (step 2) to be sure.`, 'warn']
    : [`It answers, with firmware ${b.commit}. This page's is ${page} (built ${man.built}). Install it (step 2) to run the one this page was made for.`, 'warn'];
  instMsg(p, text, tone);
  INST.guide?.tick('check', tone === 'good'); if (tone === 'good') INST.guide?.tick('firmware');
}
// Opens the board's port for the link (asking which one, the first time). Returns false if it couldn't.
async function espConnect(){
  if(INST.conn)return true;if(INST.busy||INST.preparing)return false;
  return installPreparation(()=>espConnectPrepared());
}
async function espConnectPrepared() {
  if (INST.conn) return true;
  if (!('serial' in navigator)) return false;
  let port = INST.port;
  INST.connWhy = ''; instFwRender();
  try { if (!port) port = INST.port = await navigator.serial.requestPort(); } catch (e) { return false; }
  const baud = +($('#instBaud') ? $('#instBaud').value : 921600);
  const c = new BoardConn(port, { text: (s, k) => { instLog(s, k); instFwLine(s); } });
  try { await c.open(baud); } catch (e) { INST.connWhy = 'Couldn\'t open the port: ' + e.message + (/already open|in use/i.test(e.message) ? ' (another program has it: close it there)' : ''); instLog(INST.connWhy, 'bad'); instFwRender(); INST.port = null; return false; }
  INST.conn = c; INST.connTarget = INST.target; INST.board = null; instConnUi(); instLog(`connected at ${baud} baud`, 'me');
  instAskVersion(c);
  return true;
}
async function espSend(bytes, until, ms, msg, what) {
  if (INST.busy) return null;
  if (!await espConnect()) { instMsg(msg, 'Not connected: plug the board in and pick its port.', 'bad'); return null; }
  INST.busy = true; instLock(); instMsg(msg, what + '…');
  try { const w = INST.conn.waitFor(until, ms); await INST.conn.write(bytes); return await w; }
  catch (e) { instMsg(msg, 'Couldn\'t send it: ' + e.message, 'bad'); return null; }
  finally { INST.busy = false; instLock(); }
}
// ESP-IDF's log lines ("I (274) heap_init: …", coloured or not): the board starting, never an answer
const INST_BOOT_LINE = /^(?:\x1b?\[[\d;]*m)?[IWEDV] \(\d+\) /;
// Its answer to version (asked as the port opens: instAskVersion), which can come while a setting waits for its own
const INST_VERSION_LINE = /^firmware \S+ \S+ (?:flight|radio)$/;
async function espSendWiring(motors, servos, msg) {
  const plan=boardWiringPlan(INST.target);
  if(plan.errors.length) { instMsg(msg,plan.errors.join('; '),'bad');return; }
  const custom=Object.values(plan.sensors).some(s=>s.driver==='custom');
  if(custom && !INST.customFirmware) { instMsg(msg,'Custom C drivers require rebuilt firmware. Flash your custom .bin files first, then send these settings.','bad');return; }
  const lines=hardwareSettings(plan);
  // The board's answer, or why it can't: a report. What it says by itself is news, as an event or a line of text: it starts again as the
  // port opens ("the runtime started: 0 outputs …", "I (91) boot: 3 prog unknown …").
  const answer = (s, type) => type === LK.REPORT && !INST_BOOT_LINE.test(s) && !INST_VERSION_LINE.test(s) && /^set |can't|expected|not a list|at most|unknown|GPIO|reserved|invalid|I2C|compass|sensor|servo_|esc_|firmware|no memory|tof=|^drives?\b|^enc|^can:|\bbus\b|outputs/.test(s);
  for (const [i, l] of lines.entries()) {
    let r = await espSend(dfFrame(LK.SETTING, l), answer, 2000, msg, 'Sending ' + l);
    if (r === null && i === 0 && !/Couldn|Not conn/.test(msg.textContent)) r = await espSend(dfFrame(LK.SETTING, l), answer, 3000, msg, 'Sending ' + l + ' (again: it may still have been starting)');   // (just flashed or connected: it restarts)
    if (r === null) { if (!/Couldn|Not conn/.test(msg.textContent)) instMsg(msg, 'No answer from the board.', 'bad'); return; }
    const no = wiringRefusal(lines, r);
    if (no) { instMsg(msg, no.needs ? no.needs + '. Flash it before sending the wiring settings.' : 'The board refused ' + l + ': ' + r, 'bad'); return; }
  }
  const sv = await espSend(dfFrame(LK.SETTING, 'save'), s => /saved|couldn't save/.test(s), 2000, msg, 'Saving');
  if (!sv || !/saved/.test(sv)) { instMsg(msg, 'It didn\'t save: ' + (sv || 'no answer'), 'bad'); return; }
  const reboot = await espSend(dfFrame(LK.SETTING, 'reboot'), s => /rebooting/.test(s), 2000, msg, 'Restarting it');
  if (reboot !== 'rebooting') { instMsg(msg, 'Wiring saved, but restart was not confirmed: ' + (reboot || 'no answer'), 'bad'); return; }
  instMsg(msg, 'Saved. The board restarted on the new wiring.', 'good'); INST.guide?.tick('wiring');
  INST.board = null; instFwRender(); const c = INST.conn; setTimeout(() => instAskVersion(c), 1500);
}
/* ───────── flashing ───────── */
function loadEsptool() {
  if (window.esptool) return Promise.resolve(window.esptool);
  return new Promise((res, rej) => {
    const s = document.createElement('script'); s.src = 'js/vendor/esptool.js';
    s.onload = () => window.esptool ? res(window.esptool) : rej(new Error('the flasher didn\'t load'));
    s.onerror = () => rej(new Error('the flasher (js/vendor/esptool.js) didn\'t load')); document.head.append(s);
  });
}
// The firmware's parts: from the page's firmware/ folder, or the files picked on this computer.
async function firmwareParts(name, profile) {
  if (INST.files && INST.files.length) {
    const want = [[profile.boot, /bootloader/i], [0x8000, /partition/i], [0x10000, name === 'radio' ? /dfb_radio/i : /dfb_flight/i]];
    const parts = [];
    for (const [addr, re] of want) {
      const f = INST.files.find(x => re.test(x.name)); if (!f) throw new Error(`pick bootloader.bin, partition-table.bin and ${name === 'radio' ? 'dfb_radio.bin' : 'dfb_flight.bin'} together`);
      const data = new Uint8Array(await f.arrayBuffer());
      if (addr !== 0x8000) checkFirmwareImage(data, profile, f.name);
      parts.push({ address: addr, data, name: f.name });
    }
    return { parts, about: 'files from this computer' };
  }
  let man;
  try { const r = await fetch(FW_DIR + 'manifest.json', { cache: 'no-cache' }); if (!r.ok) throw new Error(r.status); man = await r.json(); }
  catch (e) { throw new Error(location.protocol === 'file:' ? 'the page is opened as a file, so it can\'t read its firmware folder: open it from a web address (python3 -m http.server in its folder, then http://localhost:8000), or use firmware files from this computer (Options)' : 'couldn\'t load firmware/manifest.json'); }
  const fw = man.targets && man.targets[profile.chip] && man.targets[profile.chip].firmware[name], parts = [];
  if (!fw) throw new Error('No firmware bundle for ' + profile.label + ': rebuild tools/build_firmware.sh');
  for (const [addr, f] of fw.parts) {
    const r = await fetch(FW_DIR + fw.dir + '/' + f, { cache: 'no-cache' }); if (!r.ok) throw new Error('couldn\'t load ' + f);
    const data = new Uint8Array(await r.arrayBuffer()), want = fw.files[f];
    if (want && (data.length !== want.size || await sha256hex(data) !== want.sha256)) throw new Error(f + ' arrived damaged (its checksum doesn\'t match): reload the page and try again');
    if (addr !== 0x8000) checkFirmwareImage(data, profile, f);
    parts.push({ address: addr, data, name: f });
  }
  return { parts, about: `built ${man.built} from ${man.commit}` };
}
async function espFlash(...args){
  if(INST.busy||INST.preparing)return;
  return installPreparation(()=>espFlashPrepared(...args));
}
async function espFlashPrepared(name, profile, prog, msg) {
  if (INST.busy) return;
  const erase = $('#instErase') && $('#instErase').checked;
  let fw; try { instMsg(msg, 'Loading the firmware…'); fw = await firmwareParts(name, profile); } catch (e) { instMsg(msg, 'Can\'t install: ' + e.message + '.', 'bad'); return; }
  let E; try { E = await loadEsptool(); } catch (e) { instMsg(msg, 'Can\'t install: ' + e.message + '.', 'bad'); return; }
  if (INST.conn) { await INST.conn.close(); INST.conn = null; instConnUi(); }
  let port = INST.port;
  try { if (!port) port = await navigator.serial.requestPort(); } catch (e) { instMsg(msg, 'No port picked.', ''); return; }
  INST.port = port; INST.busy = true; instLock(); prog.hidden = false; prog.value = 0; $('#instFlash').disabled = true;
  const say = s => { instMsg(msg, s); instLog(s, 'me'); };
  const term = { clean() {}, writeLine: s => instLog(s), write: s => instLog(s) };
  let transport = null;
  try {
    transport = new E.Transport(port, false);
    const loader = new E.ESPLoader({ transport, baudrate: 460800, terminal: term });
    say('Connecting to the board (it restarts into its bootloader)…');
    await loader.main();
    const chip = loader.chip.CHIP_NAME;
    if (chip !== profile.chipName) throw new Error(`this is an ${chip}; you selected ${profile.chipName}, so nothing was written`);   // (the chip's name as esptool says it: its type's firmware.chipName)
    say(`${chip} found. ${erase ? 'Erasing it, then writing' : 'Writing'} the firmware (${fw.about})…`);
    const total = fw.parts.reduce((a, p) => a + p.data.length, 0), done = fw.parts.map(() => 0);
    await loader.writeFlash({
      fileArray: fw.parts.map(p => ({ data: p.data, address: p.address })), flashMode: 'keep', flashFreq: 'keep', flashSize: 'keep',
      eraseAll: !!erase, compress: true, calculateMD5Hash: img => md5hex(img instanceof Uint8Array ? img : Uint8Array.from(img, c => c.charCodeAt(0))),
      reportProgress: (i, written, size) => { done[i] = written / size * fw.parts[i].data.length; prog.value = done.reduce((a, b) => a + b, 0) / total; },
    });
    prog.value = 1;
    INST.customFirmware = !!(INST.files && INST.files.length);
    await loader.after('hard_reset');
    say('Installed and checked. The board restarted on it.' + (name === 'flight' ? ' Its motor and servo pins stay off until it has its wiring.' : ''));
    INST.board = null; instFwRender(); INST.guide?.tick('firmware');
    msg.className = 'ui-status inst-msg good';
  } catch (e) {
    const m = String(e && e.message || e);
    instMsg(msg, 'It didn\'t install: ' + m.replace(/\.$/, '') + '.', 'bad'); const help = $('#instTrouble'); if (help) help.open = true;
    instLog('error: ' + m, 'bad');
  } finally {
    try { if (transport) await transport.disconnect(); } catch (e) {}
    INST.busy = false; instLock(); $('#instFlash').disabled = false;
  }
}

/* ───────── Raspberry Pi ───────── */
// The design's files as one block to paste into the Pi's terminal: each file in base64, checked with its SHA-256.
async function pastePack(files, after, dir = '~/dfb') {
  const lines = [`mkdir -p ${dir} && cd ${dir}`];
  for (const f of files) {
    lines.push(`base64 -d > ${f.name} <<'EOF'`, ...b64(f.data).match(/.{1,76}/g), 'EOF');
  }
  lines.push(`sha256sum -c <<'EOF'`, ...await Promise.all(files.map(async f => `${await sha256hex(f.data)}  ${f.name}`)), 'EOF');
  if (after) lines.push(after);
  return lines.join('\n');
}
function piGuide(t, K) {
  const C = computers(), tasks = t.tasks, site = LL_DEFAULTS.site;
  const core = boardOf('core'), fl = core && fcLinkPins(C, core), linkPins = fl ? [fl.tx, fl.rx] : [1, 3], fcName = core ? core.name : 'Flight controller';
  // the downward camera's flow (dfb_flow) and a rangefinder on this Pi's I²C (dfb_pi --range): the navigation's flow reference
  const flowCam = tasks.includes('nav') && sensorsOf('flow').find(c => wiredTo(c) === t && hardwarePart(C, c, cfg.comps).driver === 'picam');
  const tofPi = tasks.includes('nav') && sensorsOf('tof').find(c => wiredTo(c) === t), tofAddr = tofPi ? hardwarePart(C, tofPi, cfg.comps).address || 0x52 : 0;
  const flowArgs = flowCam ? (w => `--send 127.0.0.1:${site.drone.commandPort} --fps ${w.fps ?? 30} --rad-px ${w.radPx ?? 0.004}${w.mirror ? ' --mirror' : ''} --frames 14682`)(hardwarePart(C, flowCam, cfg.comps)) : '';
  const link = hardwareBus(C, t).linkPort || '/dev/serial0', gpioLink = link === '/dev/serial0';   // (the saved connection: which wires, and which of the Pi's ports need opening)
  const args = [...(gpioLink ? [] : ['--link ' + link]), ...(flowCam ? ['--nav drone.dnc'] : []), ...(tofPi ? ['--range tof250:/dev/i2c-1:0x' + tofAddr.toString(16)] : [])].join(' ');
  // Commands that name the Pi: written again as its address is typed
  const host = () => instPref('host', site.drone.login) || site.drone.login, named = [];
  const forHost = (make, label, where) => { const box = cmdBox(make(host()), label, where); named.push(() => { box.code.textContent = make(host()); }); return box; };

  const wires = { key: 'wires', label: 'Wires', title: 'Wire it to the flight controller', body: gpioLink ? [
    instLead('Three wires, with the power off. Both sides are 3.3 V, so they connect directly.'),
    el('table', { class: 'inst-wires ui-table' }, el('thead', {}, el('tr', {}, el('th', { scope: 'col', text: t.name }), el('th', {}), el('th', { scope: 'col', text: fcName }))), el('tbody', {},
      ...[['Pin 8 · GPIO 14 (TX)', '→', `GPIO ${linkPins[1]} (RX)`], ['Pin 10 · GPIO 15 (RX)', '←', `GPIO ${linkPins[0]} (TX)`], ['Pin 6 · GND', '–', 'GND']].map(r => el('tr', {}, ...r.map(text => el('td', { text })))))),
    ...(fl && (fl.own || ESP_PROFILES[core.kind].usbOwn) ? [] : [instNote('The ESP32 shares these pins with its USB port. Unplug its USB cable while the Pi is wired here.', 'warn')]),
    instHint('For other pins, or a USB cable instead, change the link on the board\'s card in Computers.')]
    : [instLead(`Connect the flight controller to the Pi with a USB serial cable. The Pi expects it at <code>${link}</code>.`), instHint('To use the Pi\'s own pins instead, change the link on the board\'s card in Computers.')] };

  const address = UI.input({ type: 'text', id: 'instHost', value: host(), spellcheck: 'false', autocomplete: 'off', autocapitalize: 'off' });
  address.addEventListener('input', () => { instSave('host', address.value.trim()); named.forEach(f => f()); });
  const login = { key: 'login', label: 'Log in', title: 'Log in to the Pi', body: [
    UI.field({ label: 'The Pi\'s user and address', class: 'inst-field' }, address),
    forHost(h => 'ssh ' + h, 'the login command', 'here'),
    instHint('Leave that terminal open. Commands marked <b>On the Pi</b> are typed there.'),
    instFolds(instFold('It doesn\'t answer', {}, instList(
      'The Pi needs Raspberry Pi OS (Lite is fine) with Wi-Fi and SSH on. Raspberry Pi Imager sets both when it writes the card.',
      'This computer has to be on the same network.',
      'A Pi Zero takes 20 to 30 seconds to start.',
      'Try its IP address instead of its name, such as <code>pi@192.168.1.20</code>.')))] };

  const prepare = { key: 'prepare', label: 'Prepare', title: 'Prepare the Pi', body: [
    instLead(gpioLink ? 'Once only. This gives its serial port to the flight controller, then restarts it.' : 'Once only. This lets your user reach the USB serial port, then restarts the Pi.'),
    cmdBox([...(gpioLink ? ['sudo raspi-config nonint do_serial_cons 1', 'sudo raspi-config nonint do_serial_hw 0', 'CFG=/boot/firmware/config.txt; [ -f $CFG ] || CFG=/boot/config.txt',
      'grep -q "^dtoverlay=disable-bt" $CFG || echo "dtoverlay=disable-bt" | sudo tee -a $CFG', 'sudo systemctl disable hciuart 2>/dev/null; true'] : []),
      'sudo usermod -aG dialout,gpio $USER', 'sudo reboot'].join('\n'), 'the setup commands', 'pi'),
    instHint('Wait half a minute, then log in again.'),
    ...(gpioLink ? [instFolds(instFold('What this changes', {}, instList(
      'The login console leaves the serial port, and the port itself is turned on.',
      'Bluetooth is turned off, because it uses the same port. A Zero without W has none, so nothing changes there.',
      'Your user may use the serial port and the pins.')))] : [])] };

  // Built on this computer (one command, zig) or on the Pi
  const ways = { here: el('div', { class: 'inst-way' },
    instLead('One command builds it here, copies it to the Pi and sets it up. Run it again to update the Pi.'),
    forHost(h => `sh tools/deploy_pi.sh ${h}`, 'the deploy command', 'repo'),
    instFolds(instFold('First time on this computer', {},
      instHint('It needs LiftLab\'s folder and the <a href="https://ziglang.org" target="_blank" rel="noopener">zig</a> compiler. On a Mac:'),
      cmdBox(`brew install zig\ngit clone --depth 1 ${site.repository} liftlab\ncd liftlab`, 'the commands to get LiftLab\'s folder', 'here')))),
  pi: el('div', { class: 'inst-way' },
    instLead('Copy the source over, then build it there. That takes a few minutes on a Pi Zero.'),
    forHost(h => `ssh ${h} "mkdir -p ~/liftlab/src"\nscp -r runner ${h}:~/liftlab/src/`, 'the copy command', 'repo'),
    cmdBox('sudo apt update && sudo apt install -y build-essential python3\nsh ~/liftlab/src/runner/pi/suite/install.sh\nliftlab build', 'the build commands', 'pi'),
    instHint('It ends with <code>bin/dfb_pi updated</code>.'),
    instFolds(instFold('Get the source from the repository instead', {},
      instHint('In place of the first command, if the Pi can reach it. A private one needs your GitHub login on the Pi.'),
      cmdBox(`git clone --depth 1 ${site.repository} ~/liftlab/src`, 'the clone command', 'pi')))) };
  const seg = el('div', { class: 'seg seg-sm', role: 'group', 'aria-label': 'Where it is built' });
  const choose = w => { for (const k in ways) ways[k].hidden = k !== w; for (const b of seg.children) b.setAttribute('aria-pressed', String(b.value === w)); };
  for (const [value, text] of [['here', 'Build on this computer'], ['pi', 'Build on the Pi']]) seg.append(UI.button({ value, text, onclick: () => { instSave('piBuild', value); choose(value); } }));
  choose(instPref('piBuild', 'here') === 'pi' ? 'pi' : 'here');
  const software = { key: 'software', label: 'Software', title: 'Put LiftLab\'s software on it', body: [el('div', { class: 'inst-row' }, seg), ways.here, ways.pi] };

  // drone.dnc: the flow camera's mount; the program itself comes from the FC lab, so a design without that camera has no file to copy
  const camera = flowCam && (() => {
    const box = cmdBox('', 'the camera file block', 'pi'), msg = UI.status({ class: 'inst-msg' }), file = `${designBase()}.dnc`;
    const save = UI.button({ class: 'btn sm', text: `Download ${file}`, onclick: () => instDownload(cardDnc()) });
    (async () => { try { box.code.textContent = await pastePack([cardDnc()], 'liftlab restart flight 2>/dev/null; true', '~/liftlab/design'); } catch (e) { box.hidden = true; save.disabled = true; instMsg(msg, 'This design can\'t be exported: ' + e.message, 'bad'); } })();
    return { key: 'camera', label: 'Camera', title: 'Tell it where the camera is', body: [
      instLead('Paste this block: it holds the flow camera\'s place and direction. Do it again whenever the camera moves.'), box, msg,
      instHint('It should answer <code>drone.dnc: OK</code>.'),
      instFolds(instFold('Copy it as a file instead', {}, el('div', { class: 'inst-row' }, save), forHost(h => `scp ~/Downloads/${shq(file)} ${h}:~/liftlab/design/drone.dnc`, 'the file copy command', 'here')))] };
  })();

  const start = { key: 'start', label: 'Start', title: 'Start it', body: [
    instLead('This runs it now, at every power-up, and again if it ever stops.'),
    cmdBox(`liftlab add flight --workdir design --boot yes --priority 40 --probe "dfb_pi ${site.drone.commandPort}" --command ${shq(('bin/dfb_pi ' + args).trim())}`
      + (flowCam ? `\nliftlab add flow --boot yes --priority 30 --command ${shq('bin/dfb_flow ' + flowArgs)}` : ''), 'the start command', 'pi'),
    ...(flowCam ? [instHint('<b>flight</b> talks to the ESP32 and to LiftLab. <b>flow</b> reads the camera.')] : [])] };

  const words = [['liftlab status', 'everything at a glance'], ['liftlab check', 'only what\'s wrong'], ['liftlab restart flight', 'start the program again'], ['liftlab logs flight -f', 'what it says, as it says it'], ['liftlab send flight esp32 show', 'the ESP32\'s settings']];
  const check = { key: 'check', label: 'Check', title: 'Check it', body: [
    instLead('With the flight controller on and the propellers off, open the Pi\'s control panel. <b>flight</b> should be running, with the ESP32 answering.'),
    forHost(h => `ssh -t ${h} liftlab`, 'the panel command', 'here'),
    instHint('Then press Connect to drone here, and send the flight program from the FC lab.'),
    instFolds(
      instFold('It isn\'t running, or the ESP32 doesn\'t answer', {}, instHint('Run it by hand to see what it finds. Type <code>status</code> or <code>esp32 show</code> into it. Ctrl+C stops it.'),
        cmdBox(`liftlab stop flight 2>/dev/null; cd ~/liftlab/design && ../bin/dfb_pi ${args}`.trim(), 'the command to run it by hand', 'pi'), instHint('Afterwards, <code>liftlab start flight</code> runs it as before.')),
      instFold('Useful commands', {}, el('dl', { class: 'inst-words' }, ...words.flatMap(([w, what]) => [el('dt', {}, el('code', { text: w })), el('dd', { text: what })]))),
      instFold('Switching it off', {}, instHint('Cutting the power can damage the card if the Pi is writing. Shut it down first: <code>sudo poweroff</code>. For full protection make the card read-only with <code>sudo raspi-config</code> → Performance → Overlay file system, and turn that off to change anything.')),
      instFold('Where things are', {}, el('dl', { class: 'inst-words' }, ...[['~/liftlab/liftlab.conf', 'its programs, and what each runs'], ['~/liftlab/design/', 'this design\'s files'], ['~/liftlab/bin/', 'the built programs'], ['~/liftlab/src/', 'the source']].flatMap(([w, what]) => [el('dt', {}, el('code', { text: w })), el('dd', { text: what })])),
        instHint('After editing <code>liftlab.conf</code>, run <code>liftlab apply</code>.')))] };
  return [wires, login, prepare, software, ...(camera ? [camera] : []), start, check];
}
$('#installClose').addEventListener('click', closeInstall);
$('#installDlg').addEventListener('cancel', e => { e.preventDefault(); closeInstall(); });
if ('serial' in navigator) navigator.serial.addEventListener('disconnect', e => {
  if (INST.port && e.target === INST.port) { if (INST.conn) { INST.conn.close(); INST.conn = null; } INST.board = null; INST.port = null; instConnUi(); instLog('the board was unplugged', 'bad'); }
});
