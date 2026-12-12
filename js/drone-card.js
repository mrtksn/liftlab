'use strict';
// The drone card: a small card over the 3D view, the same in the simulator and connected to the real drone
// (drone-link.js): what the drone says (its link, battery, height, attitude, state), its buttons, a line to type a
// command, and what the drone answered. The buttons are the design's, the design's ground computer's (computers().ground.buttons;
// the defaults, CARD_BUTTONS_DEFAULT in boards.js, until you edit them), in a group for each kind (CARD_KINDS below),
// each saying who takes it. Each does one of:
//   arm, fly     the program's own Arm and Take off (a toggle: its label, and its label while on)
//   hold, home   momentary: the program's own hold and home
//   knob         presses a button of the program's panel by its name (Set level): shown while the program has it
//   send         a line of text: the Pi's dfb_pi takes it (docs/pi-suite.md), or passes it on to the ESP32 (esp32 …);
//                the answer comes back and the card shows it under the line
//   upload       Send wiring: the design's wiring, its links and the camera's place to the Pi, and on to the ESP32
//                (cardUpload below). Pressed again while it runs, it stops
//   compare      Compare with the drone: its settings and the Pi's files beside the design's (drone-compare.js)
// The last three are the real drone's: shown while it's connected. confirm: the first press asks, a second within 3 s
// does it.
// The card moves (drag its title) and folds; where it is and whether it's folded are this browser's. Folded or not is
// kept for each layout (ui.js phoneMode): Phone starts with the card folded to its title, so the view stays clear; Full
// starts with it open.

const card = { sent: null, ask: null, msg: '', msgTone: '', msgT: 0, pos: null, fold: false, edit: false, next: 0, hover: null };
const cardButtons = () => computers().ground.buttons || CARD_BUTTONS_DEFAULT;
const cardPref = (k, d) => { try { const v = localStorage.getItem('dfb.card.' + k); return v == null ? d : JSON.parse(v); } catch (e) { return d; } };
const cardSavePref = (k, v) => { try { localStorage.setItem('dfb.card.' + k, JSON.stringify(v)); } catch (e) {} };
const cardFoldKey = () => 'fold' + (typeof phoneMode === 'function' && phoneMode() ? '-phone' : '');
const cardFoldLoad = () => !!cardPref(cardFoldKey(), cardFoldKey() !== 'fold');
// Connected to the real drone through the drone link (drone-link.js: Connect to drone in the top bar, the bridge's /lab):
// the card's commands and Send wiring go to the drone's Pi over it, as lines to dfb_pi's command port.
const cardDrone = () => typeof droneOn === 'function' && droneOn();
// What the drone has said: a count (the n0 a wait starts from), and the texts since one, oldest first (at most k, the newest)
const cardMsgN = () => DL.saidN;
function cardMsgs(n0, k = Infinity) { const n = Math.min(k, DL.saidN - n0, DL.said.length); return n > 0 ? DL.said.slice(-n) : []; }

/* ───────── what the buttons do ───────── */
// The program flying (the simulator's, or the real drone's) has its own Arm, Take off, Hold and Home (its panel knobs
// with that "pilot" role: rt-program.js RT_PILOT): the card's buttons are those.
const cardProg = act => rtPilotKnob(act);
// A button of the program's panel, by its name: { R, k }, or null
const cardKnob = b => { const R = cardDrone() || runtimeOn() ? rtNow() : null, k = R?.C.panel.knobs.find(x => x.name === b.knob && x.kind === 'button'); return k ? { R, k } : null; };
const cardSwitchOn = act => !!cardProg(act) && rtPilotOn(act);
function cardShown(b) {
  if (['arm', 'fly', 'hold', 'home'].includes(b.act)) return !!cardProg(b.act);   // (a button the program doesn't have would do nothing)
  if (b.act === 'knob') return !!cardKnob(b);
  return cardDrone() && (b.act === 'send' || !!cardPi());
}
/* ───────── what each button is: its kind, and who takes it ───────── */
// Four kinds, and the card and its editor say which each button is (a group each) and which of the design's boards
// takes it (the names on the Computers tab):
//   switch     stays as you set it. Arm, take off.
//   momentary  acts once. Hold, home, a button of the program's.
//   command    a line of text, once (sent again until it arrives), answered under the command line.
//   page       done by this page: Send wiring and Compare (a series of commands, below).
const CARD_KINDS = {
  switch: { name: 'Switches', one: 'switch', how: 'stay as you set them', hint: 'It stays as you set it. What happens when the link drops is the program\'s.' },
  pulse: { name: 'Buttons', one: 'button', how: 'act once', hint: 'The drone acts on it once.' },
  text: { name: 'Commands', one: 'command', how: 'one-off text', hint: 'A line of text, sent once; the answer shows under the command line.' },
  page: { name: 'Actions', one: 'page action', how: 'run by this page', hint: 'This page runs a series of commands.' },
};
const CARD_KIND_ORDER = ['switch', 'pulse', 'text', 'page'];
const CARD_ACT_KIND = { arm: 'switch', fly: 'switch', hold: 'pulse', home: 'pulse', knob: 'pulse', send: 'text', upload: 'page', compare: 'page' };
// The commands the drone's Pi takes (dfb_pi: docs/pi-suite.md), for the command line's suggestions and the editor's menu.
const CARD_CMDS = [
  { cmd: 'status', label: 'Status', what: 'what the Pi and the ESP32 are doing' },
  { cmd: 'power', label: 'Power', what: 'the voltages and currents' },
  { cmd: 'height', label: 'Height', what: 'what the rangefinder reads' },
  { cmd: 'flow', label: 'Flow', what: 'what the flow camera reads' },
  { cmd: 'esp32 show', label: 'ESP32 settings', what: 'the settings on the ESP32' },
  { cmd: 'esp32 reboot', label: 'Restart ESP32', what: 'it starts again (motors stopped only)', confirm: true },
  { cmd: 'restart', label: 'Restart Pi software', what: 'the Pi\'s flight software starts again; the flight log is lost', confirm: true },
];
const cardKind = b => CARD_ACT_KIND[b.act] || 'text';
const cardCoreName = () => { const b = boardOf('core'); return b ? b.name : 'the flight controller'; };
// Who takes a line of text: the Pi, and the lines it passes on to the ESP32 (dfb_pi: esp32 …; wiring sends its file
// there). { to, via, what }
function cardTextRoute(line) {
  const r = cardPi(), w = String(line || '').trim(), word = w.split(/\s+/)[0] || '';
  if (!r) return { to: '', what: 'this design has no Pi' };
  const known = CARD_CMDS.find(c => c.cmd === w);
  if (word === 'esp32') return { to: cardCoreName(), via: r.name, what: known ? known.what : 'a settings line, passed on' };
  if (word === 'wiring') return { to: cardCoreName(), via: r.name, what: 'the Pi\'s wiring.txt, sent on' };
  return { to: r.name, what: known ? known.what : '' };
}
// A button's route: { kind, to (who takes it), via, what (in a few words) }
function cardRoute(b) {
  const kind = cardKind(b), pi = cardPi(), prog = cardProg(b.act), whose = cardDrone() ? 'the drone\'s program' : 'your program';
  if (prog) return { kind, to: whose, what: `its ${prog.k.label || prog.k.name} ${prog.k.kind}` };
  if (b.act === 'knob') { const p = cardKnob(b); return { kind, to: p ? whose : '', what: `presses its ${p ? p.k.label : b.knob} button` }; }
  if (b.act === 'send') { const r = cardTextRoute(b.cmd); return { kind, ...r, what: `sends "${b.cmd || ''}"${r.what ? ': ' + r.what : ''}` }; }
  if (b.act === 'upload') return { kind, to: pi ? `${pi.name}, then ${cardCoreName()}` : '', what: 'the pins, the ESC pulses, how the IMU sits, where the flow camera is and the links. Not the program: the FC lab sends that' };
  if (b.act === 'compare') return { kind, to: pi ? `${pi.name}, and ${cardCoreName()}` : '', what: 'reads the drone\'s settings and files, and shows what differs from the design' };
  return { kind, to: '', what: '' };
}
const cardRouteTo = r => r.to ? `→ ${r.to}${r.via ? ` (through ${r.via})` : ''}` : '';
// Why a button isn't on the card now ('' when it is).
function cardHiddenWhy(b) {
  if (cardShown(b)) return '';
  return ['arm', 'fly', 'hold', 'home', 'knob'].includes(b.act) ? 'not shown: the program has no such control' : 'shown while the drone is connected';
}
function cardExplain(b) {
  const r = cardRoute(b), k = CARD_KINDS[r.kind];
  return `${b.label}: ${k.one}, ${k.how} ${cardRouteTo(r)}. ${r.what.charAt(0).toUpperCase() + r.what.slice(1)}.${b.confirm ? ' Press twice.' : ''}`;
}
const CARD_SAYS_MS = 700;   // (time for the program's answer to come back down the link)
// The program's own: its switch flipped, its button pressed (it says what it did, or why not, in its log). Take off
// waits for Arm, as the simulator's.
function cardProgPress(act) {
  if (act === 'fly' && !cardSwitchOn('fly') && cardProg('arm') && !rtPilotOn('arm')) return 'arm first';
  const P = cardProg(act), st = runtimeState();
  // Arming means the motors: a program loaded but not running (Ready, or held after a panic) runs now. One that
  // stopped (it trapped) can't: say why.
  if (act === 'arm' && !rtPilotOn('arm') && st) {
    if (st[0] === 'Error' || st[0] === 'No program') return `the program can't run: ${st[1]}`;
    if (st[0] !== 'Running') runtimeCtl('run');
  }
  const logs = P.R.logs || [], last = logs[logs.length - 1]; rtPilotDo(act);
  // what the program says to it (an arming refused: calibrate first, not level …) comes onto the card
  setTimeout(() => {
    const L = P.R.logs || [], since = L.slice(L.indexOf(last) + 1);   // (the lines since the press; last: none before it, -1: all)
    const said = since.map(l => l.text).find(t => /refused|can't|cannot|first/i.test(t));
    if (!said) return;
    if (act === 'arm' && rtPilotOn('arm')) rtPilotDo('arm');   // (refused: the switch back off, as it is)
    cardNote(said, 'bad'); cardRender(true);
  }, CARD_SAYS_MS);
  return '';
}
// A line for the drone's Pi. '' when it went.
const cardTextOut = line => line.length > 400 || /[^\x20-\x7e]/.test(line) ? 'a command is up to 400 plain characters' : dlCommand(line) ? '' : 'not connected to the drone';
function cardSend(line) {
  line = String(line || '').trim(); if (!line) return 'type a command first';
  const why = cardTextOut(line); if (why) return why;
  card.sent = { text: line, t: dlNow(), n: cardMsgN(), to: cardRouteTo(cardTextRoute(line)) };
  return '';
}
function flashEl(e) { if (!e) return; e.classList.remove('flash'); void e.offsetWidth; e.classList.add('flash'); }
function cardPress(i, el) {
  const b = cardButtons()[i]; if (!b) return;
  const now = performance.now();
  if (b.confirm && !(b.act === 'upload' && cardUp.on) && !(card.ask && card.ask.i === i && now < card.ask.until)) { card.ask = { i, until: now + 3000 }; cardRender(true); return; }
  card.ask = null;
  let why = '';
  if (cardProg(b.act)) why = cardProgPress(b.act);
  else if (b.act === 'knob') { const p = cardKnob(b); if (!p) why = 'the program has no such button'; else { p.R.pulses.add(p.k.name); } }
  else if (b.act === 'send') why = cardSend(b.cmd);
  else if (b.act === 'upload') { if (cardUp.on) { cardUp.stop = true; why = ''; } else why = cardUploadStart(); }
  else if (b.act === 'compare') dcOpen();
  cardNote(why || '', why ? 'bad' : '');
  if (why && el) flashEl(el);
  cardRender(true);
}
/* ───────── Send wiring: the design's wiring onto the drone, through its Pi ───────── */
// The design's files go to the Pi as text commands (runner/fc/file_rx.h: file NAME SIZE CRC, fd OFF BASE64, file end;
// the Pi lists the pieces that didn't come, and they go again) into its folder (dfb_pi's design/): wiring.txt (the
// flight controller's settings lines, as Install gives them), drone.dnc (where the flow camera sits, for dfb_pi) and
// links.txt (the links beside Wi-Fi: runner/link). A file the Pi has already, the same, isn't sent. Then `wiring` puts
// the settings on the ESP32 and saves them (the lines that carry the Pi's own link to it stay as they are: a wrong one
// there would cut the drone off until USB), and `esp32 reboot` starts it with them. The program is sent by the FC lab,
// not here. The Pi's own files are used from dfb_pi's next start (`restart`). Motors stopped only.
const cardUp = { on: false, stop: false, said: '' };
// The drone link's ESP32 runs its program (its outputs live: dfb_pi refuses wiring and restart then)
const cardDroneRunning = () => { const f = DL.rt && DL.rt.tel, fl = f ? f[DL_T.FLAGS] | 0 : 0; return !!f && !!(fl & 4) && !(fl & 1); };
// The drone's Pi in the design: it has the link to the ground
const cardPi = () => { const b = boardOf('nav'); return b && !BOARD_KINDS[b.kind].mcu ? b : null; };
// drone.dnc, for dfb_pi: where the flow sensor sits, how its readings turn into the drone's axes, which references there
// are. (Its other fields are the old navigation's: kept, so a Pi from before reads it.)
function cardDnc() {
  const nav = boardOf('nav'), on = kind => sensorsOf(kind).find(c => wiredTo(c) === nav), baro = sensorsOf('baro')[0], fix = on('fix'), flow = on('flow');
  const pos = c => c && c.known ? poseOf(c, restAngle).p : [0, 0, 0], w = flow && computers().wiring?.parts?.[flow.id], R = flow ? knownMount(flow) : [1, 0, 0, 0, 1, 0, 0, 0, 1];
  const v = [model?.m || 1, ...pos(baro), ...pos(fix), ...pos(flow), ...(w ? FlowCal.matrix(R, w.flowScale || 1, !!w.flowMirror) : R), 5, (baro ? 1 : 0) | (fix ? 2 : 0) | (flow ? 4 : 0)];
  const b = new Uint8Array(12 + 4 * v.length), d = new DataView(b.buffer);
  d.setUint32(0, 0x434E4644, true); d.setUint32(4, 1, true); v.forEach((x, i) => d.setFloat32(8 + 4 * i, x, true)); d.setUint32(b.length - 4, rnCrc32(b.subarray(0, b.length - 4)), true);
  return { name: 'drone.dnc', data: b };
}
function cardUploadFiles() {
  const core = boardOf('core'), files = [];
  if (core && BOARD_KINDS[core.kind].mcu && typeof boardWiringPlan === 'function') {
    const plan = boardWiringPlan(core);
    if (plan.errors.length) throw new Error('the wiring has problems (Computers tab): ' + plan.errors.join('; '));
    files.push({ name: 'wiring.txt', data: new TextEncoder().encode(hardwareSettings(plan).join('\n') + '\n') });
  }
  files.push(cardDnc());
  if (linksTunnel()) files.push({ name: 'links.txt', data: new TextEncoder().encode(linksText('port')) });
  return files;
}
function cardUploadStart() {
  if (!cardDrone()) return 'not connected to the drone';
  if (!cardPi()) return 'this design has no Pi to send it through (Computers → Install, by USB)';
  if (cardDroneRunning()) return 'the drone\'s program is running: press Stop motors first';
  let files; try { files = cardUploadFiles(); } catch (e) { return 'can\'t make the files: ' + e.message; }
  Object.assign(cardUp, { on: true, stop: false, said: 'Send wiring: starting' });
  cardUpload(files).then(r => { cardUp.on = false; cardNote(r.text, r.tone); cardRender(true); });
  return '';
}
// What of the design isn't on the connected drone: its wiring (against what this browser last sent to that address, or
// Compare found there), and its program (the drone says which it runs). [] when all of it is.
const CARD_SENT = 'liftlab.wiringSent';
// (drone.dnc ends with its own CRC-32, so its CRC over the whole is always the same: told apart by that last one)
const cardPrint = files => files.map(f => `${f.name} ${f.name.endsWith('.dnc') && f.data.length >= 4 ? new DataView(f.data.buffer, f.data.byteOffset + f.data.length - 4, 4).getUint32(0, true) : rnCrc32(f.data)}`).join(' ');
const cardSentAll = () => { try { return JSON.parse(localStorage.getItem(CARD_SENT) || '{}'); } catch (e) { return {}; } };
function cardMarkSent(files) { const all = cardSentAll(); all[dlHost()] = cardPrint(files); try { localStorage.setItem(CARD_SENT, JSON.stringify(all)); } catch (e) {} }
const cardLeft = { t: -1e9, wiring: '' };
function cardUnsent() {
  if (!cardDrone()) return [];
  const now = performance.now(), out = [];
  if (now - cardLeft.t > 1500 && !cardUp.on) {
    cardLeft.t = now; const was = cardSentAll()[dlHost()];
    try { cardLeft.wiring = !cardPi() ? '' : !was ? 'wiring (never sent from this browser: Compare shows what the drone has)' : was === cardPrint(cardUploadFiles()) ? '' : 'wiring'; } catch (e) { cardLeft.wiring = ''; }
  }
  if (cardLeft.wiring) out.push(cardLeft.wiring);
  if (softwareOf() && DL.rt?.tel && dlProgLine()[0] === false) out.push('program (the FC lab sends it)');
  return out;
}
const cardUpTick = () => new Promise(r => setTimeout(r, 40));
async function cardUpSleep(s) { const t0 = dlNow(); while (dlNow() - t0 < s) { if (cardUp.stop) throw new Error('stopped'); await cardUpTick(); } }
function cardUpSay(s) { cardUp.said = s; cardRender(true); }
async function cardUpSend(line) {
  const t0 = dlNow();
  for (;;) {
    if (cardUp.stop) throw new Error('stopped');
    if (!cardDrone()) throw new Error('the link to the drone is gone');
    const why = cardTextOut(line);
    if (why) throw new Error(why);
    await new Promise(r => setTimeout(r, 15)); return;   // (dfb_pi takes a datagram a loop: a little apart)
  }
}
// The first message (oldest first) since n0 that matches re: its text, or '' after s seconds.
async function cardUpWait(n0, re, s) {
  const t0 = dlNow();
  for (;;) {
    const got = cardMsgs(n0).find(m => re.test(m));
    if (got) return got;
    if (dlNow() - t0 > s + dlTakes(4000)) return '';
    if (cardUp.stop) throw new Error('stopped');
    await cardUpTick();
  }
}
const cardUpB64 = b => { let s = ''; for (const x of b) s += String.fromCharCode(x); return btoa(s); };
const cardUpEsc = s => s.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
async function cardUpFile(f) {
  const PIECE = 36, all = [], crc = rnCrc32(f.data).toString(16), name = cardUpEsc(f.name);
  for (let o = 0; o < f.data.length; o += PIECE) all.push(o);
  let n0 = cardMsgN(); await cardUpSend(`file ${f.name} ${f.data.length} ${crc}`);
  const first = await cardUpWait(n0, new RegExp(`^file ${name}: |^file: `), 8);
  if (!first) throw new Error(`no answer from the Pi about ${f.name}: is its software too old? Update it: tools/deploy_pi.sh`);
  if (/the same is here/.test(first)) return 'same';
  if (!/send them/.test(first)) throw new Error(first);
  let todo = all;
  for (let round = 1; round <= 8; round++) {
    for (let i = 0; i < todo.length; i++) {
      cardUpSay(`Send wiring: ${f.name}, ${round > 1 ? 'again, ' : ''}${i + 1} of ${todo.length} pieces`);
      await cardUpSend(`fd ${todo[i]} ${cardUpB64(f.data.subarray(todo[i], todo[i] + PIECE))}`);
    }
    n0 = cardMsgN(); await cardUpSend('file end');
    const r = await cardUpWait(n0, new RegExp(`^file ${name}: (saved|missing|damaged|couldn't|done)|^file end: `), 10);
    if (/: saved/.test(r)) return 'saved';
    if (/: missing/.test(r)) { todo = (r.split(':').pop().match(/\d+/g) || []).map(Number).filter(o => all.includes(o)); if (!todo.length) todo = all; continue; }
    if (/: damaged/.test(r)) { todo = all; continue; }
    throw new Error(r || `no answer when ${f.name} was all sent`);
  }
  throw new Error(`${f.name}: pieces kept going missing; is the link weak?`);
}
async function cardUpload(files) {
  const saved = {};
  try {
    for (const f of files) saved[f.name] = await cardUpFile(f);
    const wiring = files.find(f => f.name === 'wiring.txt');
    if (wiring) {
      cardUpSay('Send wiring: the wiring to the ESP32');
      const n0 = cardMsgN(); await cardUpSend('wiring wiring.txt');
      const w = await cardUpWait(n0, /^wiring: /, 8);
      if (!/settings lines/.test(w)) throw new Error(w || 'no answer to wiring from the Pi');
      const e = await cardUpWait(n0, /^esp32: (saved|couldn't save)/, 10);
      if (!/: saved/.test(e)) throw new Error(e || 'the ESP32 didn\'t say it saved the wiring: is it connected to the Pi?');
      const tofSettings = new TextDecoder().decode(wiring.data).split('\n').filter(line => line.startsWith('tof='));
      const needsTof = tofSettings.some(line => line !== 'tof=-1');
      const optionalTofReset = !needsTof && tofSettings.includes('tof=-1');
      const unknownTof = 'esp32: unknown setting tof';
      // Older firmware has no ToF setting to clear. Keep checking the rest of its replies for failures.
      const bad = cardMsgs(n0).find(text =>
        /^esp32: /.test(text) && !/^esp32: (saved|set )/.test(text) && !(optionalTofReset && text === unknownTof));
      if (bad === unknownTof && needsTof) throw new Error('TOF250 needs updated flight firmware. The ESP32 saved the other wiring settings. Update it via Computers → Install, over USB, then retry.');
      if (bad) throw new Error(`the ESP32 refused a wiring line (it saved the rest; nothing restarted): ${bad.replace(/^esp32: /, '')}`);
      if (cardDroneRunning()) throw new Error('it was armed: the ESP32 wasn\'t restarted (its new wiring is saved for its next start)');
      cardUpSay('Send wiring: restarting the ESP32 with it');
      await cardUpSend('esp32 reboot'); await cardUpSleep(6);
    }
    const pi = files.filter(f => f.name === 'drone.dnc' && saved[f.name] === 'saved').map(f => f.name);
    const same = files.filter(f => saved[f.name] === 'same').length;
    cardMarkSent(files); cardLeft.t = -1e9; if (typeof upSent === 'function') upSent(files, saved);
    return { saved, text: `Sent${wiring ? ': the ESP32 has the wiring' : ''}${same ? ` (${same} of the files were on the Pi already)` : ''}${pi.length ? `. The Pi's ${pi.join(' and ')}: used from the next start of the Pi's software (send restart)` : ''}`, tone: 'good' };
  } catch (e) {
    return { text: `Send wiring ${e.message === 'stopped' ? 'stopped' : 'failed: ' + e.message}`, tone: e.message === 'stopped' ? '' : 'bad' };
  }
}
function cardNote(s, tone) { card.msg = s; card.msgTone = tone || ''; card.msgT = performance.now(); }

/* ───────── each moment: the card ───────── */
function cardRender(force) {
  const bar = $('#liveBar'); if (!bar) return;
  const now = performance.now(); if (!force && now < card.next) return; card.next = now + 200;
  const D = cardDrone(), v = TELEMETRY.sample, state = runtimeState();
  bar.classList.toggle('is-folded', card.fold); bar.classList.toggle('is-live', D);   // (the real one: green)
  setText($('#cardKind'), D ? 'Drone' : 'Sim');
  setText($('#liveName'), D ? `the drone${DL.to ? ` (${DL.to.replace(/:\d+$/, '')})` : ''}` : 'the simulated drone');
  const st = $('#liveState');
  if (D) { const r = cardDroneRunning(); setText(st, r ? 'program running' : 'connected'); st.dataset.tone = r ? 'warn' : 'good'; }
  else { setText(st, S.crashed ? 'crashed' : state ? state[0].toLowerCase() : brt.err || 'starting'); st.dataset.tone = S.crashed ? 'bad' : ''; }
  if (card.fold) { if (card.pos) cardPlace(); return; }
  const bits = [];
  const arm = cardProg('arm'), h = v && (v.baro ?? v.height);
  if (D) bits.push(state ? state[0] : 'no word from it yet');
  if (arm) bits.push(`Arm ${rtPilotOn('arm') ? 'on' : 'off'}`);
  if (v?.battery) bits.push(`${v.battery.volts.toFixed(1)} V`);
  if (Number.isFinite(h)) bits.push(`height ${h.toFixed(1)} m`);
  if (v?.attitude) bits.push(`R ${v.attitude.roll.toFixed(0)}° P ${v.attitude.pitch.toFixed(0)}°`);
  setText($('#liveRead'), bits.join(' · ') || 'no telemetry yet');
  const al = $('#liveAlert'), why = state && state[0] === 'Error' ? state[1] : '';
  al.hidden = !why; if (why) { setText(al, why.charAt(0).toUpperCase() + why.slice(1)); al.dataset.tone = 'bad'; }
  const left = cardUnsent(), un = $('#liveUnsent'); un.hidden = !left.length; if (left.length) setText(un, 'Not on the drone yet: ' + left.join(', ') + '.');
  cardRenderButtons();
  cardRenderCmdTo();
  cardRenderSaid();
  if (card.edit && $('#cardEditor').dataset.sig !== JSON.stringify(cardButtons())) cardRenderEditor();   // (an undo, another tab's edit)
  if (cardUp.on) cardNote(cardUp.said, '');                           // (its progress stays while it runs)
  let note = card.msg && now - card.msgT < 6000 ? card.msg.charAt(0).toUpperCase() + card.msg.slice(1) + '.' : '';
  const hb = card.hover != null && !note && cardButtons()[card.hover];
  if (hb) note = cardExplain(hb);                                     // (the button under the pointer, or in focus: what it is)
  if (!note && D) note = 'The simulator is paused while the drone is connected. The switches here are the drone\'s.';
  const n = $('#liveNote'); setText(n, note); n.dataset.tone = card.msg && now - card.msgT < 6000 ? card.msgTone : '';
  if (card.pos) cardPlace();                                           // (its height changes with what it shows)
}
// The buttons, a group for each kind (CARD_KINDS: the switches, then the momentary ones, the commands, the page's own),
// each group saying how it goes and to which board; a button in focus or under the pointer says what it does, below.
function cardGroups(list) {
  const g = new Map();
  list.forEach((b, i) => { const k = cardKind(b); if (!g.has(k)) g.set(k, []); g.get(k).push(i); });
  return CARD_KIND_ORDER.filter(k => g.has(k)).map(k => ({ kind: k, items: g.get(k) }));
}
function cardGroupTo(list, items) {
  const to = [...new Set(items.filter(i => cardShown(list[i])).map(i => cardRoute(list[i])).filter(r => r.to).map(r => r.via ? `${r.to} (through ${r.via})` : r.to))];
  return to.length ? '→ ' + to.join(', ') : '';
}
function cardRenderButtons() {
  const box = $('#cardBtns'), list = cardButtons(), now = performance.now();
  if (card.ask && now > card.ask.until) card.ask = null;
  const groups = cardGroups(list);
  const sig = JSON.stringify([list, groups.map(g => cardGroupTo(list, g.items)), list.map(b => cardShown(b))]);
  if (box.dataset.sig !== sig) {
    box.dataset.sig = sig; box.textContent = '';
    for (const g of groups) {
      const K = CARD_KINDS[g.kind], row = el('div', { class: 'card-btns' }), to = cardGroupTo(list, g.items);
      for (const i of g.items) {
        const b = list[i];
        const x = el('button', { class: 'btn' + (b.act === 'arm' || b.act === 'fly' ? ' tog' : '') + (b.act === 'arm' ? ' live-arm' : '') + (b.act === 'send' ? ' is-cmd' : ''), type: 'button', 'data-i': i, title: cardExplain(b) });
        x.addEventListener('mousedown', e => e.preventDefault());       // (a click leaves the keyboard where it was: Space mustn't press it again)
        x.addEventListener('click', () => cardPress(i, x));
        for (const ev of ['pointerenter', 'focus']) x.addEventListener(ev, () => { card.hover = i; cardRender(true); });
        for (const ev of ['pointerleave', 'blur']) x.addEventListener(ev, () => { if (card.hover === i) { card.hover = null; cardRender(true); } });
        row.append(x);
      }
      const sec = el('div', { class: 'card-grp', 'data-kind': g.kind, role: 'group', 'aria-label': `${K.name}: ${K.how} ${to}` },
        el('div', { class: 'card-grp-h', title: K.hint }, el('b', { text: K.name }), el('span', { text: K.how }), to ? el('span', { class: 'card-to', text: to }) : null), row);
      sec.hidden = !g.items.some(i => cardShown(list[i]));
      box.append(sec);
    }
  }
  box.querySelectorAll('button').forEach(x => {
    const i = +x.dataset.i, b = list[i]; if (!b) return;
    x.hidden = !cardShown(b);
    const on = (b.act === 'arm' || b.act === 'fly') && cardSwitchOn(b.act);
    if (b.act === 'arm' || b.act === 'fly') x.setAttribute('aria-pressed', String(on));
    const asking = card.ask && card.ask.i === i;
    x.classList.toggle('is-asking', !!asking);
    setText(x, asking ? `${b.label}? Again` : b.act === 'upload' && cardUp.on ? 'Stop sending' : on && b.on ? b.on : b.label);
  });
}
// The command line: who takes what's typed, and the Pi's commands as suggestions.
function cardRenderCmdTo() {
  const inp = $('#cardCmdIn'), t = $('#cardCmdTo'), v = inp.value, r = cardTextRoute(v), r0 = cardTextRoute('');
  $('#cardCmd').hidden = !cardDrone();
  const ph = `A command for ${r0.to || 'the drone'}: status…`;
  if (inp.placeholder !== ph) inp.placeholder = ph;
  setText(t, r.to && v.trim() ? `→ ${r.to}` : '');                   // (what's typed: who takes it, as it's typed) t.title = r.to ? `Typed text is a one-off command for ${r.to}${r.via ? `, passed on by ${r.via}` : ''}${r.what ? `: ${r.what}` : ''}. Its answer shows below.` : r.what;
  const dl = $('#cardCmdList'), have = dl.childElementCount;
  if (!have) for (const c of CARD_CMDS) dl.append(el('option', { value: c.cmd, label: c.what }));
}
// What the drone said since the last command: the messages that came after it (the newest last).
function cardRenderSaid() {
  const box = $('#cardSaid'), s = card.sent;
  if (s && !cardDrone()) card.sent = null;
  const items = [];
  if (card.sent) {
    const got = cardMsgs(s.n, 4).map(text => ({ text, sev: /^esp32: (couldn't|unknown)|: not |couldn't|refus/.test(text) ? 3 : 6 }));
    items.push({ text: `› ${s.text}${s.to ? `   ${s.to}` : ''}`, cls: 'card-sent' });
    for (const m of got) items.push({ text: m.text, cls: m.sev <= 3 ? 'is-bad' : m.sev === 4 ? 'is-warn' : '' });
    if (!got.length) items.push({ text: dlNow() - s.t > 5 ? 'no answer yet: is the link up, and the drone\'s software new enough to take text commands?' : 'sent; waiting for the answer…', cls: 'card-wait' });
  }
  const sig = JSON.stringify(items); if (box.dataset.sig === sig) return; box.dataset.sig = sig;
  box.textContent = ''; box.hidden = !items.length;
  for (const it of items) box.append(el('li', { class: it.cls, text: it.text }));
}

/* ───────── moving and folding ───────── */
function cardPlace() {
  const bar = $('#liveBar'), view = bar && bar.parentElement; if (!bar || !view) return;
  const p = card.pos;
  if (!p) { bar.style.left = bar.style.top = bar.style.right = bar.style.bottom = ''; return; }
  const W = view.clientWidth, H = view.clientHeight, w = bar.offsetWidth, h = bar.offsetHeight;
  const x = clamp(p.x, 0, Math.max(0, W - w)), y = clamp(p.y, 0, Math.max(0, H - h));   // (all of it inside the view, as far as it fits)
  bar.style.left = x + 'px'; bar.style.top = y + 'px'; bar.style.right = 'auto'; bar.style.bottom = 'auto';
}
function cardFoldSet(f, keep = true) {   // (keep: a choice, this layout's; not when the layout sets it)
  card.fold = !!f; if (keep) cardSavePref(cardFoldKey(), card.fold);
  const b = $('#cardFold'); b.setAttribute('aria-expanded', String(!card.fold)); b.title = card.fold ? 'Unfold the card' : 'Fold the card'; b.setAttribute('aria-label', b.title);
  $('#cardBody').hidden = card.fold; cardRender(true); cardPlace();
}
function cardLayout() { const f = cardFoldLoad(); if (f !== card.fold) cardFoldSet(f, false); }   // ui.js: the layout changed
function cardDrag(e) {
  if (e.button !== 0 || e.target.closest('button')) return;
  const bar = $('#liveBar'), view = bar.parentElement, r0 = bar.getBoundingClientRect(), v0 = view.getBoundingClientRect();
  const dx = e.clientX - r0.left, dy = e.clientY - r0.top, head = e.currentTarget;
  head.setPointerCapture(e.pointerId); bar.classList.add('is-dragging');
  const move = ev => { card.pos = { x: ev.clientX - v0.left - dx, y: ev.clientY - v0.top - dy }; cardPlace(); };
  const up = () => { head.removeEventListener('pointermove', move); head.removeEventListener('pointerup', up); head.removeEventListener('pointercancel', up); bar.classList.remove('is-dragging'); if (card.pos) cardSavePref('pos', card.pos); };
  head.addEventListener('pointermove', move); head.addEventListener('pointerup', up); head.addEventListener('pointercancel', up);
  e.preventDefault();
}

/* ───────── editing the buttons ───────── */
// In the same groups as the card, each row saying what it does and who takes it; a button moves within its group (a
// change of what it does moves it to that one's group). Add a button from a menu: the switches, the Pi's commands, your
// own command, the page's actions (the ones your buttons haven't, marked).
const CARD_ACT_LABEL = { arm: 'Arm switch', fly: 'Take-off switch', hold: 'Hold', home: 'Fly home', knob: 'A button of the program', send: 'Command (text)', upload: 'Send wiring', compare: 'Compare with the drone' };
const CARD_ACT_NEW = { arm: { label: 'Arm', on: 'Armed', act: 'arm' }, fly: { label: 'Take off', on: 'Land', act: 'fly' }, hold: { label: 'Hold here', act: 'hold' }, home: { label: 'Home', act: 'home' },
  knob: { label: 'Set level', act: 'knob', knob: 'setLevel', confirm: true }, upload: { label: 'Send wiring', act: 'upload', confirm: true }, compare: { label: 'Compare', act: 'compare' } };
function cardSetButtons(list) {
  const C = computers(); C.ground.buttons = fixCardButtons(list);
  undoKey = 'cardButtons'; save(); $('#cardEditor').dataset.sig = JSON.stringify(cardButtons()); cardRender(true);
}
function cardRenderEditor() {
  const box = $('#cardEditor'); box.hidden = !card.edit; if (!card.edit) return;
  box.textContent = ''; box.dataset.sig = JSON.stringify(cardButtons());
  const list = cardButtons().map(b => ({ ...b }));
  const commit = () => cardSetButtons(list), redo = () => { commit(); cardRenderEditor(); };
  box.append(el('p', { class: 'hint', text: 'The design\'s buttons. Each is one of four kinds, and goes to one of the design\'s boards (Computers tab):' }));
  const legend = el('dl', { class: 'card-kinds' });
  for (const k of CARD_KIND_ORDER) legend.append(el('dt', { 'data-kind': k, text: CARD_KINDS[k].name }), el('dd', { text: CARD_KINDS[k].hint }));
  box.append(legend);
  const missing = Object.keys(CARD_ACT_NEW).filter(a => !list.some(b => b.act === a) && CARD_BUTTONS_DEFAULT.some(b => b.act === a));
  if (missing.length) box.append(el('p', { class: 'hint card-missing', text: `Not among your buttons: ${missing.map(a => CARD_ACT_NEW[a].label).join(', ')} (add from the menu below).` }));
  for (const g of cardGroups(list)) {
    const K = CARD_KINDS[g.kind];
    box.append(el('div', { class: 'card-grp-h', 'data-kind': g.kind }, el('b', { text: K.name }), el('span', { text: K.how })));
    g.items.forEach((i, j) => {
      const b = list[i], n = `Button "${b.label}"`;
      const item = el('div', { class: 'card-item', 'data-kind': g.kind }), row = el('div', { class: 'card-row' });
      const lab = el('input', { type: 'text', value: b.label, maxlength: 24, 'aria-label': `${n}: its label` });
      lab.addEventListener('change', () => { b.label = lab.value; commit(); });
      const act = el('select', { 'aria-label': `${n}: what it does` });
      for (const k of CARD_KIND_ORDER) {
        const og = el('optgroup', { label: CARD_KINDS[k].name });
        for (const a of CARD_ACTS) if (CARD_ACT_KIND[a] === k) og.append(el('option', { value: a, text: CARD_ACT_LABEL[a] }));
        act.append(og);
      }
      act.value = b.act; act.addEventListener('change', () => { b.act = act.value; if (b.act === 'send' && !b.cmd) b.cmd = 'status'; if (b.act === 'knob' && !b.knob) b.knob = 'setLevel'; redo(); });
      row.append(lab, act);
      const route = el('div', { class: 'card-route' });
      const showRoute = () => {
        const r = cardRoute(b), why = cardHiddenWhy(b);
        route.textContent = '';
        route.append(el('span', { class: 'card-chip', 'data-kind': r.kind, text: CARD_KINDS[r.kind].one }), el('span', { class: 'card-to', text: cardRouteTo(r) || '→ (no board for it in this design)' }), el('span', { text: r.what }));
        if (why) route.append(el('span', { class: 'card-off', text: why }));
      };
      if (b.act === 'send') {
        const c = el('input', { type: 'text', class: 'mono', value: b.cmd || '', maxlength: CARD_TEXT_MAX, spellcheck: 'false', placeholder: 'status', list: 'cardCmdList', 'aria-label': `${n}: the text it sends` });
        c.addEventListener('input', () => { b.cmd = c.value; showRoute(); });
        c.addEventListener('change', () => { b.cmd = c.value; commit(); });
        row.append(c);
      } else if (b.act === 'knob') {
        const R = typeof rtNow === 'function' ? rtNow() : null, have = (R?.C.panel.knobs || []).filter(k => k.kind === 'button'), o = el('select', { 'aria-label': `${n}: which button of the program` });
        for (const k of have) o.append(el('option', { value: k.name, text: k.label }));
        if (!have.some(k => k.name === b.knob)) o.append(el('option', { value: b.knob, text: `${b.knob} (not in this program)` }));
        o.value = b.knob; o.addEventListener('change', () => { b.knob = o.value; commit(); showRoute(); }); row.append(o);
      } else if (b.act === 'arm' || b.act === 'fly') {
        const o = el('input', { type: 'text', value: b.on || '', maxlength: 24, placeholder: 'label while on', 'aria-label': `${n}: its label while on` });
        o.addEventListener('change', () => { b.on = o.value; commit(); }); row.append(o);
      } else row.append(el('span'));
      const cf = el('label', { class: 'card-confirm', title: 'Press twice: the first press asks, a second within 3 s does it' }); const cb = el('input', { type: 'checkbox' }); cb.checked = !!b.confirm;
      cb.addEventListener('change', () => { b.confirm = cb.checked; commit(); }); cf.append(cb, ' confirm');
      const mv = (d, t) => {
        const k = g.items[j + d], x = el('button', { type: 'button', class: 'card-ic', title: t, 'aria-label': `${n}: ${t}`, text: d < 0 ? '↑' : '↓' });
        x.disabled = k == null;
        x.addEventListener('click', () => { [list[i], list[k]] = [list[k], list[i]]; redo(); }); return x;
      };
      const del = el('button', { type: 'button', class: 'card-ic', title: 'Remove it', 'aria-label': `${n}: remove it`, text: '✕' });
      del.addEventListener('click', () => { list.splice(i, 1); redo(); });
      row.append(cf, mv(-1, 'Move up'), mv(1, 'Move down'), del);
      showRoute();
      item.append(row, route); box.append(item);
    });
  }
  const add = el('select', { class: 'card-add', 'aria-label': 'Add a button' });
  add.append(el('option', { value: '', text: 'Add a button…' }));
  const has = a => list.some(b => b.act === a), opt = (v, t) => el('option', { value: v, text: t });
  const og = (k, ...o) => { const x = el('optgroup', { label: `${CARD_KINDS[k].name}: ${CARD_KINDS[k].how}` }); x.append(...o); return x; };
  const actOpt = a => opt('act:' + a, CARD_ACT_NEW[a].label + (has(a) ? '' : ' (not on the card)'));
  add.append(og('switch', actOpt('arm'), actOpt('fly')), og('pulse', actOpt('hold'), actOpt('home'), actOpt('knob')),
    og('text', ...CARD_CMDS.map(c => opt('cmd:' + c.cmd, `${c.label} (${c.cmd})`)), opt('cmd:', 'Your own command…')),
    og('page', actOpt('upload'), actOpt('compare')));
  add.addEventListener('change', () => {
    const v = add.value; if (!v) return;
    if (v.startsWith('act:')) list.push({ ...CARD_ACT_NEW[v.slice(4)] });
    else { const c = CARD_CMDS.find(x => x.cmd === v.slice(4)); list.push(c ? { label: c.label, act: 'send', cmd: c.cmd, ...(c.confirm ? { confirm: true } : {}) } : { label: 'Command', act: 'send', cmd: '' }); }
    redo();
    const nb = list[list.length - 1], last = [...box.querySelectorAll(`.card-item[data-kind="${cardKind(nb)}"]`)].pop();   // (the new one: last in its group)
    const inp = last && (nb.act === 'send' && !nb.cmd ? last.querySelector('input.mono') : last.querySelector('input'));
    if (inp) { inp.focus(); inp.select(); }
  });
  const def = el('button', { type: 'button', class: 'btn', text: 'Reset buttons', title: 'The buttons back to LiftLab\'s defaults' });
  def.addEventListener('click', () => { const C = computers(); delete C.ground.buttons; undoKey = 'cardButtons'; save(); cardRenderEditor(); cardRender(true); });
  const done = el('button', { type: 'button', class: 'btn', text: 'Done' }); done.addEventListener('click', () => cardEditSet(false));
  box.append(el('div', { class: 'card-edit-acts' }, add, def, done));
}
function cardEditSet(on) {
  card.edit = !!on; const b = $('#cardEdit'); b.setAttribute('aria-pressed', String(card.edit)); $('#liveBar').classList.toggle('is-editing', card.edit);
  if (card.edit && card.fold) cardFoldSet(false);
  cardRenderEditor(); cardPlace();
}

(function cardBind() {
  const bar = $('#liveBar'); if (!bar) return;
  card.pos = cardPref('pos', null); card.fold = cardFoldLoad();
  if (card.pos && !(isFinite(card.pos.x) && isFinite(card.pos.y))) card.pos = null;
  $('#cardHead').addEventListener('pointerdown', cardDrag);
  $('#cardHead').addEventListener('dblclick', e => { if (!e.target.closest('button')) { card.pos = null; cardSavePref('pos', null); cardPlace(); } });   // (back where it started)
  $('#cardFold').addEventListener('click', () => cardFoldSet(!card.fold));
  $('#cardEdit').addEventListener('click', () => cardEditSet(!card.edit));
  $('#cardCmd').addEventListener('submit', e => { e.preventDefault(); const i = $('#cardCmdIn'), why = cardSend(i.value); cardNote(why, why ? 'bad' : ''); if (!why) i.value = ''; cardRender(true); });
  $('#cardCmdIn').addEventListener('keydown', e => { if (e.key === 'Escape') e.target.blur(); e.stopPropagation(); });
  $('#cardCmdIn').addEventListener('input', cardRenderCmdTo);
  for (const x of bar.querySelectorAll('.card-head button')) x.addEventListener('mousedown', e => e.preventDefault());
  window.addEventListener('resize', cardPlace);
  if (typeof ResizeObserver === 'function') new ResizeObserver(() => cardPlace()).observe(bar);   // (it grew: unfolded, the editor, an answer)
  cardFoldSet(card.fold, false);
  setInterval(() => cardRender(), 200);
})();
