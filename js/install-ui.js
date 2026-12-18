'use strict';
// Install: putting a board's part of the design on a real board (Computers tab → a board → Install).
// An ESP32 is flashed from the page over USB (Web Serial and esptool-js, js/vendor/esptool.js, loaded when first
// needed) with the firmware in firmware/ (tools/build_firmware.sh), then sent its wiring over the same cable (settings
// frames, rn_link.h); the program comes from the FC lab. A Raspberry Pi gets a step-by-step guide with the commands to
// paste into its terminal (over SSH): the design's files travel inside them.

const FW_DIR = 'firmware/';
const LK = { PROGRAM: 1, STATUS: 2, SETTING: 5, EVENT: 0x81, REPORT: 0x82 };
const INST = { target: null, conn: null, connTarget: null, busy: false, preparing: false, fw: null, files: null, log: [], board: null };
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
    if (type === LK.EVENT || type === LK.REPORT) { const s = new TextDecoder().decode(p).replace(/\s+$/, ''); this.o.text(s, type === LK.EVENT ? 'ev' : 'rep'); this.match(s); }
  }
  match(s) { for (const w of this.waits.slice()) if (w.test(s)) { this.waits.splice(this.waits.indexOf(w), 1); w.done(s); } }
  waitFor(test, ms) {
    return new Promise(res => { const w = { test, done: s => { clearTimeout(w.t); res(s); } }; w.t = setTimeout(() => { this.waits.splice(this.waits.indexOf(w), 1); res(null); }, ms); this.waits.push(w); });
  }
  async write(bytes) { const w = this.port.writable.getWriter(); try { await w.write(bytes); } finally { w.releaseLock(); } }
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
const instMsg = (n, text, cls) => { if (!n) return; n.textContent = text; n.className = 'ui-status hint inst-msg' + (cls ? ' ' + cls : ''); };
const b64 = bytes => { let s = ''; for (let i = 0; i < bytes.length; i += 0x8000) s += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000)); return btoa(s); };
async function sha256hex(bytes) { const h = await crypto.subtle.digest('SHA-256', bytes); return [...new Uint8Array(h)].map(x => x.toString(16).padStart(2, '0')).join(''); }

/* ───────── the dialog ───────── */
function cmdBox(text, label) {
  const code = el('code', { text });
  const copy = UI.button( { class: 'btn', type: 'button', text: 'Copy', 'aria-label': 'Copy ' + (label || 'the command') });
  copy.addEventListener('click', async () => {
    let ok = false; try { await navigator.clipboard.writeText(code.textContent); ok = true; } catch (e) {
      const r = document.createRange(); r.selectNodeContents(code); const s = getSelection(); s.removeAllRanges(); s.addRange(r); try { ok = document.execCommand('copy'); } catch (x) {}
    }
    copy.textContent = ok ? 'Copied' : 'Select and copy'; setTimeout(() => { copy.textContent = 'Copy'; }, 1500);
  });
  const box = el('div', { class: 'cmd' }, el('pre', {}, code), copy); box.code = code; return box;
}
const instStep = (n, title, ...kids) => UI.section( { class: 'inst-step' }, el('h3', {}, el('span', { class: 'inst-n', text: String(n) }), title), ...kids);
const instPara = (html, cls) => el('p', { class: cls || '', html });

function installHistoryLocked(){return !!(INST.busy||INST.preparing||INST.conn);}
async function installPreparation(run){
  INST.preparing=true;renderUndo();
  try{return await run();}finally{INST.preparing=false;renderUndo();}
}
function installHistory(action){
  if(installHistoryLocked())return;
  const id=INST.target==='radio'?'radio':INST.target?.id;
  (action==='undo'?undoStep:redoStep)();
  const target=id==='radio'?'radio':computers().boards.find(b=>b.id===id);
  if(target)openInstall(target);else closeInstall();
}
function openInstall(target) {
  if (INST.conn && INST.connTarget !== target) { INST.conn.close(); INST.conn = null; INST.board = null; }
  INST.target = target; renderUndo();
  const dlg = $('#installDlg'), kind = instKind(target), K = BOARD_KINDS[kind];
  setText($('#installTitle'), `Install: ${instName(target)}`);
  setText($('#installSub'), target === 'radio' ? 'One at each end of the link, on USB' : `${K.label} · runs ${target.tasks.map(t => TASKS[t].label).join(', ') || 'nothing yet'}`);
  const body = $('#installBody'); body.textContent = '';
  body.append(...(K.mcu ? espGuide(target) : piGuide(target, K)));
  if (!dlg.open) dlg.showModal();
  dlg.scrollTop = 0; $('#installTitle').focus();   // start at the top, not at its first input
  instFwRender();                                   // (now that its line is in the page: the build the connected board runs)
}
function closeInstall() {
  if (INST.busy||INST.preparing) { instMsg($('#installBusy')||$('#installSub'), 'Wait until the current board operation finishes.', 'bad'); return; }
  if (INST.conn) { INST.conn.close(); INST.conn = null; INST.board = null; }
  $('#installDlg').close();
}

/* ───────── ESP32 ───────── */
function espGuide(t) {
  const radio = t === 'radio', fwName = radio ? 'radio' : 'flight', profile = instProfile(t);
  INST.files = null; INST.customFirmware = false;
  const out = [];
  if (radio) {
    const chip = UI.select({ id: 'instRadioKind' }, ...Object.entries(ESP_PROFILES).map(([k, P]) => el('option', { value: k, text: P.label }))); chip.value = instKind(t);
    chip.addEventListener('change', () => { instSave('radioKind', chip.value); openInstall('radio'); });
    out.push(UI.field({ label: 'Board', hint: 'Bluetooth LE needs an S3 or C3.' }, chip),
      instPara('It carries the link and nothing else. The link program sets its channel and phrase each time it starts, so there is nothing to set up on it.'));
  } else {
    if (!t.tasks.includes('core')) out.push(el('p', { class: 'inst-note ui-notice', text: 'This board doesn\'t run the flight program: give it that duty first.' }));
    out.push(el('p', { class: 'inst-note ui-notice', text: `${profile.label}: ${profile.outputs} motor and servo outputs in all. Its console is UART0 (a USB-to-UART adapter); the chip's own USB can flash it, but doesn't carry the console. Check the module's schematic before wiring.` }),
      instPara('What goes on it: the software that reads the sensors, runs the flight program and drives the outputs, and then its wiring. The program itself comes from the FC lab, through the Pi.'));
  }
  out.push(el('div', { class: 'inst-safety' }, el('b', { text: 'Before you plug it in' }), el('ul', {},
    el('li', { text: 'Props off. A freshly flashed board drives no motor or servo pin until the wiring is sent, but a wrong pin in the wiring can still spin a motor.' }),
    el('li', { text: 'Battery unplugged (or the ESCs\' 5 V wire off the board) while the USB cable is in: two supplies can push current back into your computer.' }),
    el('li', { text: 'A USB cable that carries data (some only charge). Chrome or Edge on a computer.' }))));
  const serialOk = 'serial' in navigator;
  // 1: firmware
  const prog = el('progress', { max: 1, value: 0, hidden: '' }), msg = UI.status( { class: 'hint inst-msg', id: 'installBusy', role: 'status' });
  const erase = el('label', { class: 'check' }, UI.input( { type: 'checkbox', id: 'instErase' }), 'Erase the whole board first (forgets the wiring it saved)');
  const go = UI.button( { class: 'btn primary', type: 'button', id: 'instFlash', text: 'Install now over USB' });
  const pick = UI.input( { type: 'file', multiple: '', accept: '.bin', hidden: '', id: 'instFiles' });
  const pickBtn = UI.button( { class: 'btn', type: 'button', text: 'Use firmware files from this computer…', title: `The three .bin files from firmware/${profile.chip}-${fwName}/` });
  pickBtn.addEventListener('click', () => pick.click());
  pick.addEventListener('change', () => { INST.files = [...pick.files]; instMsg(msg, INST.files.length ? `Using ${INST.files.map(f => f.name).join(', ')}.` : ''); });
  go.addEventListener('click', () => espFlash(fwName, profile, prog, msg));
  if (!serialOk) { go.disabled = true; instMsg(msg, 'This browser can\'t reach USB ports: use Chrome or Edge on a computer (not a phone or tablet, not Safari or Firefox), or install by hand (below).', 'bad'); }
  out.push(instStep(1, 'Install the firmware', instPara(`Plug the board in, press <b>Install now over USB</b> and pick its port (<i>CP2102</i>, <i>CH340</i> or <i>USB Serial</i>). It takes about half a minute. If it can't connect, hold the board's <b>BOOT</b> button while you press Install now over USB, and let go once it starts writing.`),
    el('div', { class: 'inst-row' }, go, pickBtn, pick), erase, prog, msg));
  if (!radio) out.push(espDesign(t));
  // the board's messages
  const con = el('pre', { class: 'inst-console ui-output', id: 'instConsole', 'aria-live': 'polite' });
  const fwLine = UI.status({ class: 'hint inst-fw', id: 'instFw', role: 'status' });
  const line = UI.input( { type: 'text', id: 'instLine', placeholder: radio ? 'show, version' : 'A setting: show, scan, version, set baud=921600, save, reboot…', 'aria-label': 'Send a line to the board', spellcheck: 'false', autocomplete: 'off' });
  const send = UI.button( { class: 'btn', type: 'button', text: 'Send' });
  const baud = UI.select( { id: 'instBaud', 'aria-label': 'Speed' }, ...(radio ? [115200] : [921600, 460800, 230400, 115200]).map(b => el('option', { value: b, text: b + ' baud' })));
  const conn = UI.button( { class: 'btn', type: 'button', id: 'instConn', text: 'Connect' });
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
  if (!serialOk) [conn, send, line, view].forEach(x => { if (x) x.disabled = true; });
  out.push(instStep(radio ? 2 : 3, 'Its messages', instPara(radio ? 'What it says over USB, while no link program uses it.' : `What it says over USB: its events, and twice a second what it's doing. Settings are typed without <code>set</code> or with it: <code>motors=${profile.motors.slice(0,4).join(',')}</code>, then <code>save</code> and <code>reboot</code>; <code>status</code> and <code>show</code> say where it is, <code>scan</code> which I²C addresses answer (which compass chip a module really has), <code>version</code> which firmware build it runs.`),
    el('div', { class: 'inst-row' }, conn, baud), fwLine, con, el('div', { class: 'inst-row inst-line' }, line, send)));
  out.push(espManual(t, radio, fwName));
  if (INST.conn && INST.connTarget === t) { for (const [s, k] of INST.log) con.append(el('span', { class: k || '', text: s + '\n' })); requestAnimationFrame(() => { con.scrollTop = con.scrollHeight; }); }   // (back from the 3D view: the same cable, its messages so far)
  else INST.log = [];
  instConnUi();
  return out;
}
function espDesign(t) {
  const profile = instProfile(t), wiring = boardWiringPlan(t);
  const acts = actuators(), js = joints(), msg = UI.status( { class: 'hint inst-msg', role: 'status' });
  const mp = UI.input( { type: 'text', id: 'instMotors', value: wiring.motors.join(','), readonly: 'readonly', spellcheck: 'false', 'aria-label': 'Motor pins' });
  const sp = UI.input( { type: 'text', id: 'instServos', value: wiring.servos.join(','), readonly: 'readonly', spellcheck: 'false', 'aria-label': 'Servo pins' });
  const map = el('ol', { class: 'inst-map' });
  const redraw = () => {
    map.textContent = ''; const m = mp.value.split(/[,\s]+/).filter(Boolean), s = sp.value.split(/[,\s]+/).filter(Boolean);
    acts.forEach((c, i) => map.append(el('li', {}, el('b', { text: c.name }), ` → GPIO ${m[i] ?? '?'} · ${wiring.motorConfigs[i]?.driver==='brushed'?'MOSFET, '+wiring.bus.brushedHz+' Hz, max '+wiring.motorConfigs[i].maxDuty+'%':'PWM ESC'}`, m[i] == null ? el('span', { class: 'bad', text: ' (no pin: it won\'t arm)' }) : null)));
    js.forEach((j, i) => map.append(el('li', {}, el('b', { text: j.name }), ` (servo) → GPIO ${s[i] ?? '?'}`, s[i] == null ? el('span', { class: 'bad', text: ' (no pin: it won\'t arm)' }) : null)));
  };
  mp.addEventListener('input', redraw); sp.addEventListener('input', redraw); redraw();
  const sendWire = UI.button( { class: 'btn primary', type: 'button', id: 'instSendWire', text: 'Send hardware settings (it restarts)' });
  sendWire.addEventListener('click', () => espSendWiring(mp.value, sp.value, msg));
  const kids = [
    ...(wiring.motorConfigs.some(m=>m.driver==='brushed')?[el('p',{class:'inst-note ui-notice',text:'For MOSFET motors, keep motor power disconnected until these saved driver settings have been sent and the board has restarted. A fresh board drives no motor pin, but a board that still has older saved wiring keeps sending ESC pulses on its pins, which are not a stopped MOSFET signal.'})]:[]),
    instPara('Once the firmware is on, send the wiring and let it restart. Use the UART0 USB-to-serial connection. The board keeps it: send it again when the wiring changes. Its outputs stay at their safe values until the FC lab sends a program and you press Run.'),
    instPara(`Battery ADC: ${wiring.bus.batteryPin<0?'not connected':'GPIO '+wiring.bus.batteryPin+' · divider '+wiring.bus.batteryDivider}.`),
    instPara(`<b>Wiring:</b> which GPIO each ESC signal and servo is on, in the airframe's order. I²C is GPIO ${wiring.bus.sda}, ${wiring.bus.scl}. Change these assignments in the board and device cards in <b>Computers</b>. The defaults avoid the pins that upset booting; the ones it can drive are ${profile.pins.join(', ')}.`),
    el('div', { class: 'inst-pins' }, el('label', {}, el('span', { text: 'Motors' }), mp), js.length ? el('label', {}, el('span', { text: 'Servos' }), sp) : null), map,
    el('div', { class: 'inst-row' }, sendWire),
  ];
  if(Object.values(wiring.sensors).some(s=>s.driver==='custom')) { const ack=UI.input({type:'checkbox',id:'instCustomBuilt'});ack.addEventListener('change',()=>{INST.customFirmware=ack.checked;});kids.push(el('label',{class:'check'},ack,'This board already runs firmware rebuilt with this design’s custom C driver')); }
  for(const text of [...wiring.errors,...wiring.warnings]) kids.push(el('p',{class:'inst-note ui-notice',text}));
  kids.push(msg);
  return instStep(2, 'Send its wiring', ...kids);
}
function espManual(t, radio, fwName) {
  const profile = instProfile(t);
  const dir = FW_DIR + profile.chip + '-' + fwName + '/', app = radio ? 'dfb_radio.bin' : 'dfb_flight.bin', src = radio ? 'runner/link/esp32' : 'runner/fc/esp32';
  const files = el('table', { class: 'inst-files ui-table' }, el('tbody', {},
    ...[['bootloader.bin', '0x' + profile.boot.toString(16), 'Espressif\'s second-stage bootloader: starts the firmware.'],
      ['partition-table.bin', '0x8000', 'How the flash is divided: settings storage (nvs, at 0x9000, where the wiring is kept), and the app.'],
      [app, '0x10000', radio ? 'The radio itself.' : 'The flight controller itself: what runs the program (rt_core.c), the sensors, ESCs, servos and the link.']]
      .map(([f, at, what]) => el('tr', {}, el('td', {}, el('a', { href: dir + f, download: f, text: f })), el('td', { class: 'mono', text: at }), el('td', { text: what })))));
  const kids = [instPara(`The firmware is three files, each written at its own place in the board's flash (<code>firmware/${profile.chip}-${fwName}/</code>):`), files];
  const port = 'PORT';
  kids.push(instPara(`With Espressif's esptool (<code>pip install esptool</code>), in that folder. <code>${port}</code> is the board's port: <code>/dev/ttyUSB0</code> on Linux, <code>/dev/cu.usbserial-…</code> or <code>/dev/cu.SLAB_USBtoUART</code> on a Mac, <code>COM3</code> or similar on Windows:`),
    cmdBox(`esptool.py --chip ${profile.chip} -p ${port} -b 460800 write_flash @flash_args`, 'the flash command'),
    instPara('That keeps what the board saved. For a clean start, first <code>esptool.py -p PORT erase_flash</code>. To build it yourself instead (ESP-IDF 5.x):', 'hint'),
    cmdBox(`cd ${src}\nidf.py set-target ${profile.chip}\nidf.py -p ${port} build flash monitor`, 'the build command'));
  if (!radio) {
    kids.push(instPara('The wiring by hand, from the drone\'s Pi (its <code>flight</code> program passes each line on to the ESP32 and logs its answer: <code>liftlab logs flight</code>):'),
      cmdBox(`${hardwareSettings(boardWiringPlan(t)).map(line => 'liftlab send flight esp32 ' + line).join('\n')}\nliftlab send flight esp32 save\nliftlab send flight esp32 reboot`, 'the liftlab commands'),
      instPara('Or put them in <code>~/liftlab/design/wiring.txt</code> (one per line) and <code>liftlab send flight wiring</code>: it sends them all, then save. Then the program: the FC lab, connected to the drone.', 'hint'));
  } else kids.push(instPara('Its settings can also be typed in any serial terminal at 115200 baud (<code>screen PORT 115200</code>, the Arduino serial monitor).', 'hint'));
  return UI.details({ class: 'inst-manual', title: 'What the files are, and doing it by hand' }, ...kids);
}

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
  renderUndo();
  const c = $('#instConn'); if (!c) return;
  c.textContent = INST.conn ? 'Disconnect' : 'Connect'; const b = $('#instBaud'); if (b) b.disabled = !!INST.conn;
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
  for (let k = 0; k < 2 && INST.conn === c && !INST.board; k++) {
    if (k) await new Promise(r => setTimeout(r, 2500));                 // (just restarted: its link starts after the boot log)
    if (INST.conn !== c || INST.board) return;
    const w = c.waitFor(s => /^firmware |^expected key=value|^unknown \(/.test(s), 1500);
    try { await c.write(dfFrame(LK.SETTING, 'version')); } catch (e) { return; }
    const r = await w;
    if (r && !/^firmware /.test(r)) { INST.board = { old: true }; instFwRender(); return; }
  }
}
async function instFwRender() {
  const p = $('#instFw'); if (!p) return;
  const b = INST.conn && INST.connTarget === INST.target ? INST.board : null;
  if (!b) { instMsg(p, ''); return; }
  const man = await fwManifest(); if ($('#instFw') !== p) return;
  const t = INST.target, profile = instProfile(t), role = t === 'radio' ? 'radio' : 'flight', page = man && man.commit;
  if (b.old) { instMsg(p, `This board runs firmware from before version reporting: older than this page's${page ? ` (${page}, built ${man.built})` : ''}. Install now (step 1) to update it.`, 'bad'); return; }
  const base = x => String(x).split(/[+-]/)[0];
  const what = `Firmware on the board: ${b.commit} (${b.chip}, ${b.role}).`;
  if (b.chip !== profile.chip) instMsg(p, `${what} This design says ${profile.label} (${profile.chip}): pick the board's real chip in Computers, or plug in the right board.`, 'bad');
  else if (b.role !== role) instMsg(p, `${what} This board is set up as the ${b.role === 'radio' ? 'ESP32 radio' : 'flight controller'}: Install now (step 1) puts the right firmware on it.`, 'bad');
  else if (!page) instMsg(p, `${what} This page's firmware/manifest.json didn't load, so it can't be compared.`, '');
  else if (b.commit === page) instMsg(p, `${what} The same build as this page's (built ${man.built}).`, 'good');
  else if (base(b.commit) === base(page)) instMsg(p, `${what} This page's is ${page}: the same commit, but one of them was built with local changes. Install now to be sure.`, 'bad');
  else instMsg(p, `${what} This page's is ${page} (built ${man.built}): a different build. Install now (step 1) to run the one this page was made for.`, 'bad');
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
  try { if (!port) port = INST.port = await navigator.serial.requestPort(); } catch (e) { return false; }
  const baud = +($('#instBaud') ? $('#instBaud').value : 921600);
  const c = new BoardConn(port, { text: (s, k) => { instLog(s, k); instFwLine(s); } });
  try { await c.open(baud); } catch (e) { instLog('Couldn\'t open the port: ' + e.message + (/already open|in use/i.test(e.message) ? ' (another program has it: close it there)' : ''), 'bad'); INST.port = null; return false; }
  INST.conn = c; INST.connTarget = INST.target; INST.board = null; instConnUi(); instLog(`connected at ${baud} baud`, 'me');
  instAskVersion(c);
  return true;
}
async function espSend(bytes, until, ms, msg, what) {
  if (INST.busy) return null;
  if (!await espConnect()) { instMsg(msg, 'Not connected: plug the board in and pick its port.', 'bad'); return null; }
  INST.busy = true; renderUndo(); instMsg(msg, what + '…');
  try { const w = INST.conn.waitFor(until, ms); await INST.conn.write(bytes); return await w; }
  catch (e) { instMsg(msg, 'Couldn\'t send it: ' + e.message, 'bad'); return null; }
  finally { INST.busy = false; renderUndo(); }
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
  // (the board's answer, or why it can't; not its boot log, which a port opening restarts it into: "I (91) boot: 3 prog unknown …")
  const answer = s => !INST_BOOT_LINE.test(s) && !INST_VERSION_LINE.test(s) && /^set |can't|expected|not a list|at most|unknown|GPIO|reserved|invalid|I2C|compass|sensor|servo_|esc_|firmware|no memory|tof=/.test(s);
  for (const [i, l] of lines.entries()) {
    let r = await espSend(dfFrame(LK.SETTING, l), answer, 2000, msg, 'Sending ' + l);
    if (r === null && i === 0 && !/Couldn|Not conn/.test(msg.textContent)) r = await espSend(dfFrame(LK.SETTING, l), answer, 3000, msg, 'Sending ' + l + ' (again: it may still have been starting)');   // (just flashed or connected: it restarts)
    if (r === null) { if (!/Couldn|Not conn/.test(msg.textContent)) instMsg(msg, 'No answer from the board.', 'bad'); return; }
    if (l === 'tof=-1' && r === 'unknown setting tof') {
      if (!plan.sensors.tof) continue;
      instMsg(msg, 'TOF250 needs updated flight firmware. Flash it before sending the wiring settings.', 'bad'); return;
    }
    if (!/^set /.test(r)) { instMsg(msg, 'The board refused ' + l + ': ' + r, 'bad'); return; }
  }
  const sv = await espSend(dfFrame(LK.SETTING, 'save'), s => /saved|couldn't save/.test(s), 2000, msg, 'Saving');
  if (!sv || !/saved/.test(sv)) { instMsg(msg, 'It didn\'t save: ' + (sv || 'no answer'), 'bad'); return; }
  const reboot = await espSend(dfFrame(LK.SETTING, 'reboot'), s => /rebooting/.test(s), 2000, msg, 'Restarting it');
  if (reboot !== 'rebooting') { instMsg(msg, 'Wiring saved, but restart was not confirmed: ' + (reboot || 'no answer'), 'bad'); return; }
  instMsg(msg, 'Saved: it restarted on the new wiring. Check it with show (below).', 'good');
  INST.board = null; const c = INST.conn; setTimeout(() => instAskVersion(c), 1500);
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
  catch (e) { throw new Error(location.protocol === 'file:' ? 'the page is opened as a file, so it can\'t read its firmware folder: open it from a web address (python3 -m http.server in its folder, then http://localhost:8000), or use “firmware files from this computer”' : 'couldn\'t load firmware/manifest.json'); }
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
  INST.port = port; INST.busy = true; renderUndo(); prog.hidden = false; prog.value = 0; $('#instFlash').disabled = true;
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
    say('Installed and checked: the board restarted on the new firmware.' + (name === 'flight' ? ' Now send it its wiring (step 2). Its motor and servo pins stay off until then.' : ' Now connect and set up its wiring (step 2).'));
    INST.board = null; instFwRender();
    msg.className = 'ui-status hint inst-msg good';
  } catch (e) {
    const m = String(e && e.message || e);
    instMsg(msg, 'It didn\'t install: ' + m + (/timed? ?out|Failed to connect|sync/i.test(m) ? '. Hold the BOOT button while you press Install now over USB, try another cable, or close anything else using the port (Arduino, a serial monitor).' : '.'), 'bad');
    instLog('error: ' + m, 'bad');
  } finally {
    try { if (transport) await transport.disconnect(); } catch (e) {}
    INST.busy = false; renderUndo(); $('#instFlash').disabled = false;
  }
}

/* ───────── Raspberry Pi ───────── */
function piInputs(fields, onChange) {
  const box = el('div', { class: 'inst-pins' });
  for (const [k, label, def, hint, owned] of fields) {
    const inp = UI.input( { type: 'text', value: owned?def:instPref(k, def), readonly:owned?'readonly':null, spellcheck: 'false', autocomplete: 'off', 'aria-label': label, title: hint || '' });
    inp.addEventListener('input', () => { instSave(k, inp.value.trim()); onChange(); });
    box.append(el('label', {}, el('span', { text: label }), inp));
  }
  return box;
}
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
  const plan=boardWiringPlan(t);
  if(plan.errors.length)return [instStep(1,'Fix hardware connections',instPara('Change the connections in the Computers board and device details before installing.'),...plan.errors.map(text=>el('p',{class:'bad',text})))];
  const tasks = t.tasks;
  const core = boardOf('core'), fl = core && fcLinkPins(computers(), core), linkPins = fl ? [fl.tx, fl.rx] : [1,3], bt = !!(boardLinux(t.kind) || {}).bluetooth;   // (its type says whether it has Bluetooth, which takes the UART)
  // the downward camera's flow (dfb_flow) and a rangefinder on this Pi's I²C (dfb_pi --range): the navigation's flow reference
  const flowCam = tasks.includes('nav') && sensorsOf('flow').find(c => wiredTo(c) === t && hardwarePart(computers(), c, cfg.comps).driver === 'picam');
  const tofPi = tasks.includes('nav') && sensorsOf('tof').find(c => wiredTo(c) === t), tofAddr = tofPi ? hardwarePart(computers(), tofPi, cfg.comps).address || 0x52 : 0;
  const flowArgs = flowCam ? (w => `--send 127.0.0.1:${LL_DEFAULTS.site.drone.commandPort} --fps ${w.fps ?? 30} --rad-px ${w.radPx ?? 0.004}${w.mirror ? ' --mirror' : ''} --frames 14682`)(hardwarePart(computers(), flowCam, cfg.comps)) : '';
  const fields = [['host', 'Pi (user@address)', LL_DEFAULTS.site.drone.login, 'What you type after ssh']];
  fields.push(['link', 'Link to the ESP32', hardwareBus(computers(), t).linkPort || '/dev/serial0', 'Change the serial connection in the Computers board and device details',true]);
  const need = flowCam ? [cardDnc] : [];   // (drone.dnc: the flow camera's mount; the program itself comes from the FC lab)
  const cmds = {};
  const out = [];
  out.push(instPara(`The Pi runs <code>dfb_pi</code>, LiftLab's software for the Pi: the FC lab loads and steers the ESP32's program through it (UDP port ${LL_DEFAULTS.site.drone.labPort}), the project's own <code>pi()</code> program${flowCam ? ', and the downward camera\'s flow' : ''}${tofPi ? ' and the rangefinder' : ''}. Nothing about flying is in it: that is the project's program. Everything for the drone lives in one folder on it, <code>~/liftlab</code> (the program, this design's files, the source), with a control panel: <code>liftlab</code>. You need Raspberry Pi OS (Lite is fine) with its network and SSH working: everything below is typed into <code>ssh ${'<span class="inst-host"></span>'}</code>, except where it says your computer.`));
  const inputs = piInputs(fields, () => refresh());
  out.push(el('div', { class: 'inst-safety' }, el('b', { text: 'Your Pi' }), inputs));
  const v = k => {const f=fields.find(f=>f[0]===k)||[];return f[4]?f[2]:instPref(k,f[2]||'');};
  // The saved connection determines the wiring and which Pi interfaces need enabling.
  const gpioLink=v('link')==='/dev/serial0',gpioSerial=gpioLink;
  out.push(instStep(1, 'Wire it to the flight controller',
    gpioLink ? instPara(core ? `To <b>${core.name}</b> (${BOARD_KINDS[core.kind].label}), on its UART0 pins. Both sides are 3.3 V: no level shifter.` : 'To the flight controller’s UART0 pins.') : instPara(`Connect the flight controller to the Pi with a USB serial cable. The saved link is <code>${v('link')}</code>; this connection uses no Pi GPIO.`),
    ...(gpioLink ? [el('table', { class: 'inst-files ui-table' }, el('tbody', {},
      el('tr', {}, el('td', { text: 'Pi pin 8 (GPIO 14, TX)' }), el('td', { text: '→' }), el('td', { text: `Flight controller GPIO ${linkPins[1]} (RX${fl && fl.own ? '1' : '0'})` })),
      el('tr', {}, el('td', { text: 'Pi pin 10 (GPIO 15, RX)' }), el('td', { text: '←' }), el('td', { text: `Flight controller GPIO ${linkPins[0]} (TX${fl && fl.own ? '1' : '0'})` })),
      el('tr', {}, el('td', { text: 'Pi pin 6 (GND)' }), el('td', { text: '—' }), el('td', { text: 'ESP32 GND' })))),
      instPara('These are also connected to the ESP32’s USB serial adapter: unplug that USB cable while the Pi is wired here. A USB serial connection instead can be selected in the Computers board and device details.', 'hint')] : [])));
  cmds.serial = cmdBox('', 'the interface setup commands');
  out.push(instStep(2, 'Prepare its interfaces', instPara(gpioSerial ? 'Free the Pi GPIO UART from the login console and Bluetooth, grant GPIO/serial access, then restart.' : 'Grant GPIO/USB serial access, then restart. The saved USB connections do not need the Pi GPIO UART.'), cmds.serial));
  cmds.copy = cmdBox('', 'the copy command'); cmds.clone = cmdBox('', 'the clone command');
  cmds.deploy = cmdBox('', 'the deploy command');
  out.push(instStep(3, 'Copy the source code to it', instPara('<b>On your computer</b>, in this repository\'s folder (where <code>index.html</code> is). With <a href="https://ziglang.org" target="_blank" rel="noopener">zig</a> there (<code>brew install zig</code>), this builds the Pi\'s software on your computer in seconds, copies it with the source, and does step 4 too:'), cmds.deploy,
    instPara('Or copy only the source, and build on the Pi (step 4):', 'hint'), cmds.copy,
    instPara('Or, if the Pi can reach the repository itself (a private one needs your GitHub login on the Pi):', 'hint'), cmds.clone));
  cmds.build = cmdBox('', 'the build commands');
  out.push(instStep(4, 'Set up its folder and build it', instPara('The compiler first (it may already be there). Then <code>install.sh</code> sets up <code>~/liftlab</code> and the panel (an earlier <code>~/dfb</code> setup moves in), and <code>liftlab build</code> builds it: a few minutes on a Pi Zero. It ends with <code>bin/dfb_pi updated</code>.'), cmds.build));
  cmds.files = cmdBox('', 'the design files block');
  const dmsg = UI.status( { class: 'hint inst-msg', role: 'status' });
  const dl = el('div', { class: 'inst-row' }, ...need.map(w => UI.button( { class: 'btn', type: 'button', text: `${designBase()}.dnc`, title: 'Download it', onclick: () => instDownload(w()) })));
  out.push(instStep(5, 'Put this design on it', instPara(need.length ? 'One block with the file inside it: paste it into the Pi\'s terminal. It writes it to <code>~/liftlab/design</code> and checks it arrived whole (<code>OK</code>). <code>drone.dnc</code>: where the flow camera sits and which way it looks.' : 'Nothing to copy for this design: the program comes from the FC lab, through the Pi, each time you send it.'), ...(need.length ? [cmds.files] : []),
    ...(need.length ? [instPara('Do this again whenever the camera moves. Or download it and copy it across with <code>scp</code>, renamed to <code>drone.dnc</code>:', 'hint'), dl, dmsg] : [])));
  cmds.run = cmdBox('', 'the run command');
  out.push(instStep(6, 'Try it', instPara('With the flight controller on (props off). It says what it found and takes commands as you type: <code>status</code> (the ESP32\'s state, the Pi\'s program), <code>power</code>, <code>height</code>, <code>esp32 show</code>. Ctrl+C stops it. (If it already runs as a service, step 7, it\'s stopped first: one program on the port at a time.)'), cmds.run));
  cmds.svc = cmdBox('', 'the service command');
  out.push(instStep(7, 'Start it at power-up', instPara('One command: it becomes the <b>flight</b> program of the Pi\'s LiftLab folder, started when the Pi boots and again if it ever stops, with a health monitor beside it. Its commands then come over UDP (port ' + LL_DEFAULTS.site.drone.commandPort + ') instead of the keyboard.'), cmds.svc,
    instPara('The control panel, from your computer: <code>ssh -t <span class="inst-host"></span> liftlab</code>. It shows each program (running, restarts, memory, what it says about the ESP32 and the Pi\'s program), the Pi itself (power: under-voltage, temperature, Wi-Fi, memory, disk) and the logs; its keys start, stop and restart them, and set which start at boot. The same as commands: <code>liftlab status</code>, <code>liftlab restart flight</code>, <code>liftlab logs flight -f</code>, <code>liftlab check</code>. After a new design (step 5) or new code (steps 3 and 4): <code>liftlab restart flight</code>.', 'hint')));
  out.push(UI.details({ class: 'inst-manual', title: 'Good to know' },
    instPara('<b>Power.</b> Cutting the drone\'s battery cuts the Pi without warning, which can damage what it was writing on the SD card. LiftLab writes only when told to (a file from LiftLab, <code>readout</code>); shut down cleanly after landing. A read-only overlay (<code>sudo raspi-config</code> → Performance → Overlay file system) protects the card; turn it off to change the design.'),
    instPara('<b>Boot time.</b> A Pi Zero takes 20–30 s to start. Until the FC lab connects through it and you press Run, the outputs stay at their safe values.'),
    instPara('<b>Where things are.</b> <code>~/liftlab</code>: <code>liftlab</code> (the panel), <code>liftlab.conf</code> (its programs: what each runs, at boot or not, how to ask it how it is), <code>bin/dfb_pi</code>, <code>design/</code> (this design\'s files), <code>src/runner</code> (the source). Each program is a systemd service, <code>liftlab-NAME</code>, written from <code>liftlab.conf</code> by <code>liftlab apply</code>. <code>liftlab send flight esp32 show</code> asks the ESP32 for its settings.')));
  const refresh = async () => {
    const host = v('host') || LL_DEFAULTS.site.drone.login;
    out[0].querySelectorAll('.inst-host').forEach(n => { n.textContent = host; });
    cmds.serial.code.textContent = [
      ...(gpioSerial ? [
        'sudo raspi-config nonint do_serial_cons 1    # no login console on it',
        'sudo raspi-config nonint do_serial_hw 0      # the port itself on',
        'CFG=/boot/firmware/config.txt; [ -f $CFG ] || CFG=/boot/config.txt',
        'grep -q "^dtoverlay=disable-bt" $CFG || echo "dtoverlay=disable-bt" | sudo tee -a $CFG    # Bluetooth off the port' + (bt ? '' : ' (nothing to do on a Zero without W)'),
        'sudo systemctl disable hciuart 2>/dev/null; true'] : []),
      'sudo usermod -aG dialout,gpio $USER',
      'sudo reboot'].join('\n');
    cmds.deploy.code.textContent = `sh tools/deploy_pi.sh ${host}`;
    cmds.copy.code.textContent = `ssh ${host} "mkdir -p ~/liftlab/src"\nscp -r runner ${host}:~/liftlab/src/`;
    cmds.clone.code.textContent = `git clone --depth 1 ${LL_DEFAULTS.site.repository} ~/liftlab/src`;
    cmds.build.code.textContent = 'sudo apt update && sudo apt install -y build-essential python3\nsh ~/liftlab/src/runner/pi/suite/install.sh\nliftlab build';
    let files = []; try { files = need.map(w => w()); } catch (e) { cmds.files.code.textContent = '# This design can\'t be exported: ' + e.message; }
    if (files.length) cmds.files.code.textContent = await pastePack(files, 'liftlab restart flight 2>/dev/null; true', '~/liftlab/design');
    const args = [...(v('link') && v('link') !== '/dev/serial0' ? ['--link ' + v('link')] : []), ...(flowCam ? ['--nav drone.dnc'] : []), ...(tofPi ? ['--range tof250:/dev/i2c-1:0x' + tofAddr.toString(16)] : [])].join(' ');
    cmds.run.code.textContent = `liftlab stop flight 2>/dev/null; cd ~/liftlab/design && ../bin/dfb_pi ${args}`;
    cmds.svc.code.textContent = `liftlab add flight --workdir design --boot yes --priority 40 --probe "dfb_pi ${LL_DEFAULTS.site.drone.commandPort}" --command ${shq('bin/dfb_pi ' + args)}`
      + (flowCam ? `\nliftlab add flow --boot yes --priority 30 --command ${shq('bin/dfb_flow ' + flowArgs)}    # the camera's flow` : '');
  };
  refresh();
  return out;
}
$('#installClose').addEventListener('click', closeInstall);
$('#installDlg').addEventListener('cancel', e => { e.preventDefault(); closeInstall(); });
if ('serial' in navigator) navigator.serial.addEventListener('disconnect', e => {
  if (INST.port && e.target === INST.port) { if (INST.conn) { INST.conn.close(); INST.conn = null; } INST.board = null; INST.port = null; instConnUi(); instLog('the board was unplugged', 'bad'); }
});
