'use strict';
// The real drone, from LiftLab: one link (docs/fc-runtime.md, The drone from LiftLab). Ground → Connect to drone opens
// it: a WebSocket to runner/ground/wifi_bridge.py's /lab on this computer, which relays dfb_pi's lab port on the drone's
// Pi (runner/pi/lab_tap.h), which talks to the ESP32's runtime. Everything that shows or drives the program then
// shows and drives the drone's: the Control tab's program card (state, Run, Stop, the knobs, what tick shows, its log lines), the Tuning tab,
// the motor test, the Sensors & motors charts, Ground → Airframe, the keys on the stick sliders, Esc to stop; and the
// FC lab's Drone target, which goes through this link too (liftlabLab.drone). The simulation pauses meanwhile.
//
// The knobs go from here alone, twenty times a second (the runtime's heartbeat: it panics when they stop for rt_hb).
// A worker keeps their time (bg-timer.js), so they go on when this tab is hidden or another app is in front; only
// closing the page, or the link, stops them. Then the drone's motors stop, unless its program says it copes alone
// while it flies (the panel's pi.cover: the Pi keeps it flying, it hovers on; a page that connects then takes over its knobs as they are, dlTakeOver). The FC lab's knobs come in here and go with them.
// Which program the drone runs isn't in its telemetry (only a counter): this page remembers what it, or the FC lab,
// last sent (the FC lab's 'sent', one for both); the FC lab's Send changes to the drone puts the design's on it.

const DL_SITE = LL_DEFAULTS.site, DL_URL = `ws://${DL_SITE.bridge.host}:${DL_SITE.bridge.port}/lab`, DL_PRESS_FRAMES = 3;
const DL_T = { STEP: 0, TIME: 1, FLAGS: 2, WHY: 3, PROG: 8, NOUT: 9, NSHOW: 10, S: 11 }, DL_KNOB_SEQ = 7, DL_SN = 21, DL_KEPT = 64;   // (rt_core.h's telemetry)
const DL = { ws: null, up: false, url: '', to: '', rt: null, prog: null, ide: null, info: null, piT: -1, telT: -1, flightT: -1,
  seq: 0, timers: [], U: null, UP: null, wasRunning: false, whyEvT: 0, say: '', sayBad: false, said: [], saidN: 0 };
// The link in use (link.js): the bridge says which when the link program runs, else it's Wi-Fi
const dlLink = () => linkOf(DL.links?.use || 'wifi') || groundLinks()[0];
// How the link in use is, from the link program: its round trip [ms] and what it carries [bytes/s]; a link of Wi-Fi's own has neither
const dlPace = () => DL.links?.links.find(x => x.kind === DL.links.use) || {};
// [s] how long bytes take on it, both ways, at most: what the waits for an answer allow on top of their own
const dlTakes = bytes => { const p = dlPace(); return p.bps ? Math.min(900, 4 * (p.ms || 0) / 1000 + 2.5 * bytes / p.bps) : 0; };
// [s] Heard within this: there. On a slow link a frame of telemetry takes a while
const dlFresh = (s = 1.5) => s + dlTakes(800);
// A button's press is 1 for this many frames: long enough for a slow link to bring it
const dlPressFrames = () => Math.min(40, Math.max(DL_PRESS_FRAMES, Math.ceil(4 * (dlPace().ms || 0) / 50)));
const DL_TELEMETRY = { live: true, get label() { return 'Drone · ' + LINK_KINDS[dlLink().kind].label; } };
// [what it's doing, good | warn | bad], for the Ground tab's list
function dlLinkState(kind) {
  const l = groundLinks().find(x => x.kind === kind); if (!l?.on) return ['', '']; kind = linkCarrier(l);   // (as the link program calls it)
  if (!droneOn()) return ['', ''];
  if (!DL.links) return kind !== 'wifi' ? ['connect again to use it', 'warn'] : dlNow() - Math.max(DL.telT, DL.piT) < 2 ? ['in use', 'good'] : ['no answer', 'bad'];
  const s = DL.links.links.find(x => x.kind === kind); if (!s) return ['not started', 'warn'];
  if (s.why) return [s.why, 'bad'];
  if (!s.up) return ['no answer', 'bad'];
  return [`${DL.links.use === kind ? 'in use' : 'ready'} · ${s.lq}%${s.ms ? ` · ${s.ms} ms` : ''}`, 'good'];
}
function dlLinksChanged() { if (DL.ws && DL.up) { dlRaw(JSON.stringify({ links: linksTunnel() ? linksText('ground') : '' })); dlHello(); } }
const droneOn = () => !!(DL.ws && DL.up);
// The runtime shown in LiftLab's panels: the drone's while connected, a flight log's while one plays (log-replay.js),
// else the simulator's (software.js)
const rtShown = () => droneOn() ? DL.rt : typeof logReplayOn === 'function' && logReplayOn() ? logReplay.rt : (typeof brt !== 'undefined' ? brt.rt : null);
const dlNow = () => performance.now() / 1000;
const dlUrl = () => String(instPref('labBridge', DL_URL)).trim() || DL_URL;
const dlHost = () => String(instPref('drone', DL_SITE.drone.host)).trim();
const dlKey = p => p ? JSON.stringify({ files: p.files, panel: p.panel, constants: p.constants }) : '';
const DL_NOPANEL = { panel: { tags: [], knobs: [], show: [], pi: null }, sites: [], pi: null };

/* ── the program on the drone, as far as this page knows ── */
function dlProgFrom(snap) {
  if (!snap || !snap.files) return null;
  try {
    const C = rtCompile(snap); if (C.errors.length) return null;
    const im = rtImage(C); return { snap, C, key: dlKey(snap), id: im.tooBig ? 0 : rtImageId(im.img) };
  } catch (e) { return null; }
}
// The design's program as it is now (compiled once for each version of it), or null
let dlDesignMemo = { key: null, prog: null };
function dlDesign() {
  const sw = softwareOf(), key = sw ? dlKey(sw.project) : '';
  if (key !== dlDesignMemo.key) dlDesignMemo = { key, prog: sw ? dlProgFrom({ files: { ...sw.project.files }, panel: sw.project.panel, constants: sw.project.constants }) : null };
  return dlDesignMemo.prog;
}
// The drone came up running the design's program (the one it keeps, after a restart): drive it from here
function dlAdopt(id) {
  if (!id || (DL.prog && DL.prog.id === id)) return;
  const D = dlDesign(); if (D && D.id === id) dlSent(D.snap);
}
// The drone flies already, and no page had its knobs (this one was closed, or connects again): its switches and sliders
// as the drone has them, here and in the FC lab. Until then the Pi keeps its own, whatever this page sends (pi_rt.h).
function dlTakeOver(R, values) {
  if (R.tookOver || !R.tel) return;
  R.tookOver = true;
  if (DL.prog && DL.prog.id === (R.tel[DL_T.PROG] | 0) && rtAdoptKnobs(DL.prog.C.panel, R.knobs, values)) {
    R.sticks = null; pressFresh();
    if (typeof armTaken === 'function') armTaken();
    if (typeof LAB !== 'undefined') LAB.frame?.contentWindow?.fcIde?.droneIs?.();
    if (typeof syncPilotButtons === 'function') syncPilotButtons();
    globalThis.liftlabConsole?.write('info', 'Drone link', 'the drone was flying without a page: its switches and sliders are shown here as it has them, and nothing changed');
  } else globalThis.liftlabConsole?.write('warning', 'Drone link', 'the drone is flying a program this page does not have: its switches here are not the drone\'s. They stay as they are on the drone until you move one; Stop stops the motors');
}
// The Pi's control screen (liftlab) took the controls (lab_tap.h LAB_CONTROLS 1) or gave them back (0). While it has
// them this page watches and sends no knobs (Stop still goes). Taken, the switches here go off and the throttle down
// (dlSafeKnobs), so coming back can't send an Arm from before; flying then, the drone's are taken over again (dlTakeOver).
function dlScreen(R, v) {
  if (!!v === !!R.screen) return;
  R.screen = !!v;
  if (R.screen) { R.knobs = dlSafeKnobs(R.C, R.knobs); R.sticks = null; R.tookOver = false; }
  if (typeof syncPilotButtons === 'function') syncPilotButtons();
  globalThis.liftlabConsole?.write(R.screen ? 'warning' : 'info', 'Drone link', R.screen ? 'The Pi\'s control screen has the controls: this page watches (Stop still works)' : 'The controls are this page\'s again');
  dlRender();
}
function dlLoadSent() { let s = null; try { s = JSON.parse(localStorage.getItem('fcide.sent') || 'null'); } catch (e) {} return dlProgFrom(s); }
// Its knobs made safe (rtSafeKnobs): fresh for a new program, else what the person set stays
function dlSafeKnobs(C, cur) { pressFresh(); return rtSafeKnobs(C.panel, cur); }
function dlUse(prog) {
  DL.prog = prog; const R = DL.rt; if (!R) return;
  const same = prog && R.C && R.C.panel && JSON.stringify(R.C.panel.knobs) === JSON.stringify(prog.C.panel.knobs);   // (the same knobs: what the person set stays)
  R.C = prog ? prog.C : DL_NOPANEL; R.files = prog?.snap.files; R.knobs = dlSafeKnobs(R.C, same ? R.knobs : undefined); R.pulses.clear(); R.sticks = null; R.logs = [];
  if (typeof syncPilotButtons === 'function') syncPilotButtons();   // (its own Hold and Home: ui.js)
}
// The drone now runs snap (sent from here or from the FC lab): remembered for next time, and for the FC lab
function dlSent(snap) {
  try { localStorage.setItem('fcide.sent', JSON.stringify(snap)); } catch (e) {}
  dlUse(dlProgFrom(snap));
}
// Which program: [the design's? (true/false/null: none known), a line]
function dlProgLine() {
  const R = DL.rt, f = R && R.tel, flags = f ? f[DL_T.FLAGS] | 0 : 0, id = f ? f[DL_T.PROG] | 0 : 0;
  if (!f) return [null, 'waiting to hear from the ESP32'];
  if (!(flags & 4)) return [false, 'The ESP32 has no program: send it the design\'s.'];
  if (id < 1000) return dlProgLineCounted(f);
  const D = dlDesign(), kept = flags & DL_KEPT ? '' : ' Not kept for its next start yet.';
  if (D && D.id === id) return [true, 'It runs the design\'s program.' + kept];
  if (DL.prog && DL.prog.id === id) return [false, 'It runs the program last sent from the FC lab, not the design\'s as it is now.' + kept];
  return [false, 'It runs another program than the design\'s: send it the design\'s to drive it from here.'];
}
// (Firmware from before program ids counted its programs: then only what this computer sent can say.)
function dlProgLineCounted(f) {
  const sw = softwareOf();
  if (!DL.prog) return [false, 'It runs a program this computer didn\'t send (or doesn\'t remember): send it the design\'s to drive it from here.'];
  if ((f[DL_T.NSHOW] | 0) !== DL.prog.C.panel.show.length) return [false, 'It runs another program than the one last sent from here (it shows other values): send it the design\'s.'];
  const same = !!sw && DL.prog.key === dlKey(sw.project);
  return [same, same ? 'It runs the design\'s program.' : 'It runs the program last sent from the FC lab, not the design\'s as it is now.'];
}

/* ── connecting ── */
function dlConnect(url) {
  if (DL.ws) return;
  if (typeof logReplayClose === 'function') logReplayClose();   // (a flight log playing: the drone's own now)
  DL.url = url; DL.say = 'connecting to the bridge…'; DL.sayBad = false;
  let ws; try { ws = new WebSocket(url); } catch (e) { DL.say = `can't open ${url}: ${e.message}`; DL.sayBad = true; dlRender(); return; }
  ws.binaryType = 'arraybuffer'; DL.ws = ws; DL.up = false;
  ws.onopen = () => {
    DL.up = true; DL.info = DL.sleep = null; DL.piT = DL.telT = DL.flightT = -1; DL.say = 'connected to the bridge'; DL.sayBad = false;
    DL.links = null; telemetrySelect(DL_TELEMETRY); TK.off = null;   // (the design's choice of values: telemetry-keep.js)
    if (typeof syncPilotButtons === 'function') syncPilotButtons();
    DL.rt = { drone: true, C: DL_NOPANEL, knobs: {}, pulses: new Set(), logs: [], why: '', whyN: null, tel: null, pi: null, escWhy: '' };
    dlUse(dlLoadSent());
    if (linksTunnel()) dlLinksChanged();
    jobsLinkOpen(); dlHello(); DL.timers = [bgTimer.every(dlHello, 1000), bgTimer.every(dlKnobs, 50)]; DL.renderT = setInterval(dlRender, 250);   // (bg-timer.js: on pace in a hidden tab)
    if (typeof running !== 'undefined') { DL.wasRunning = running; running = false; if (typeof renderRun === 'function') renderRun(); }   // (the simulation waits)
    document.body.classList.add('drone-on');   // (why the simulation waits: the play button's tooltip, renderRun)
    dlRender();
  };
  ws.onmessage = ev => {
    if (typeof ev.data === 'string') {
      try {
        const m = JSON.parse(ev.data);
        if (m.lab) DL.to = m.lab;
        if (typeof m.jobs === 'string') JL.said = m.jobs && `This computer can't run jobs: ${m.jobs}.`;
        if (m.links !== undefined) { const was = DL.links?.use; DL.links = m.links; if (m.links?.use !== was) dlHello(); }
        if (typeof m.reply === 'string') { dlPowerReport(m.reply); if (!m.reply.startsWith('power:') && !spaceHears(m.reply)) dlSaid(m.reply); }   // (power: this page's own, each second)
      } catch (e) {}
      return;
    }
    if (new Uint8Array(ev.data, 0, 1)[0] === 0x6A) { if (ev.data.byteLength >= 8) jobsLinkHear(new Uint8Array(ev.data), new DataView(ev.data)); return; }   // (the person's own jobs: job-link.js)
    const data = tkExpand(ev.data);   // (records with values left out, made whole: telemetry-keep.js)
    dlFrom(data);
    if (DL.ide) try { DL.ide(data); } catch (e) { console.error(e); }
  };
  ws.onclose = () => {
    const was = DL.up; DL.timers.forEach(bgTimer.clear); DL.timers = []; clearInterval(DL.renderT); DL.ws = null; DL.up = false;
    jobsLinkClose(); if (typeof followEnd === 'function') followEnd();   // (the simulated drone back where it was: drone-follow.js)
    if (typeof syncPilotButtons === 'function') syncPilotButtons();
    if (DL.U && !DL.U.done) { DL.U.done = true; clearInterval(DL.U.timer); }
    DL.say = was ? `disconnected. Its controls stopped with it: ${rtQuiet(DL.rt?.C.panel)}` : `couldn't reach the bridge at ${url}: is runner/ground/wifi_bridge.py running, and no other FC lab page connected?`;
    DL.sayBad = !was;
    document.body.classList.remove('drone-on'); if (typeof renderRun === 'function') renderRun();
    if (was && DL.wasRunning && typeof running !== 'undefined') { running = true; if (typeof renderRun === 'function') renderRun(); }
    if (was) { telemetrySelect(TELEMETRY_SIM); fvSample(); }
    if (typeof swResetNow === 'function') swResetNow();             // (a program saved to the design while connected: the simulator takes it now)
    dlRender();
  };
  dlRender();
}
function dlDisconnect() {
  if (!DL.ws) return;
  const f = DL.rt && DL.rt.tel, live = f && !((f[DL_T.FLAGS] | 0) & 1);
  if (live && !confirm(`The ${robotWord()}'s program is running (its outputs go to the motors).\nDisconnecting stops its controls: ` + rtQuiet(DL.rt.C.panel) + '.\n\nDisconnect?')) return;
  DL.ws.close();
}
const dlRaw = b => { if (!droneOn()) return false; DL.ws.send(b); return true; };
// A line to dfb_pi's command port (through the bridge); its answer comes back as a reply, into DL.said
const dlCommand = line => dlRaw(JSON.stringify({ command: line }));
// What the drone said, for the drone card (its commands and Upload settings read it as they read the radio's messages):
// dfb_pi's replies, the Pi's own lines, and the ESP32's reports as "esp32: …". Oldest first; saidN counts them all.
function dlSaid(text) { DL.said.push(text); DL.saidN++; if (DL.said.length > 200) DL.said.splice(0, 100); }
// A calibration measures now, with no program running: the ESP32 stays awake for it (one that is only open on the page doesn't need it)
const dlWantsSensors = () => !!DL.watch || (typeof fcal !== 'undefined' && fcal.on);
const dlAsleep = () => !!(DL.sleep && DL.sleep.sleeping && dlNow() - DL.piT < 3);
// Awake, with its readings coming: at once, or once it has woken (false: it didn't, within 5 s)
async function dlAwake() {
  if (!dlAsleep()) return true;
  const t = dlNow(); dlCommand('wake');
  while (dlNow() - t < 5) { await new Promise(r => setTimeout(r, 50)); if (!dlAsleep() && DL.telT > t) return true; }
  return false;
}
function dlHello() {
  const { hz, logs } = dlLink();
  dlRaw(tkHello(hz, (logs ? 0 : 1) | (dlWantsSensors() ? 2 : 0), DL.info, DL.rt?.C.panel));   // (with the values chosen: telemetry-keep.js)
  spaceWatch();
  { const on = rtPageCover(DL.prog?.C, DL.rt?.tel?.[DL_T.PROG]); if (on) dlCtl(7, on); }   // (its program copes without the link: rt_core.h RT_CTL_COVER)
  // The existing Pi command reports all monitored packs. Leave program upload and control on their own path.
  if (DL.rt?.tel && (!DL.U || DL.U.done) && (!DL.UP || DL.UP.done) && !(hz && hz <= 5 && dlNow() - (DL.powerT || 0) < 5)) DL.powerT = dlNow(), dlRaw(JSON.stringify({ command: 'power' }));
}
function dlFrame(type, payload) { const b = new Uint8Array(4 + payload.length); b[0] = 0x66; b[1] = type; b.set(payload, 4); return dlRaw(b); }
function dlCtl(cmd, arg) { const b = new ArrayBuffer(arg != null ? 8 : 4), dv = new DataView(b); dv.setUint32(0, cmd, true); if (arg != null) dv.setUint32(4, arg >>> 0, true); return dlFrame(17, new Uint8Array(b)); }
// Twenty times a second: the pilot's keys on the stick sliders, then every knob in the panel's order (RT_IN)
function dlKnobs() {
  const R = DL.rt; if (!R || !R.tel || R.screen) return;   // (not before it's known which program the drone runs: see dlTakeOver; nor while the Pi's screen has them)
  if (DL.prog && typeof pilotSticks === 'function') pilotSticks(R, 0.05);
  // A press is 1 in three frames in a row at least (150 ms; more on a slow link) and until the drone has it: Wi-Fi loses
  // datagrams. Programs take a button's rise (0 to 1), so they see one press (drone-press.js).
  const down = pressFrame(R), v = R.C.panel.knobs.map(k => k.kind === 'button' ? down(k.name) : +(R.knobs[k.name] ?? k.value));
  const b = new ArrayBuffer(4 + 4 * v.length), dv = new DataView(b); dv.setUint32(0, ++DL.seq >>> 0, true); v.forEach((x, i) => dv.setFloat32(4 + 4 * i, x, true));
  dlFrame(16, new Uint8Array(b)); pressSent(R, v, DL.seq);
}
// Stop: every motor at its stop pulse (the runtime's panic); the switches off, the throttle down
function dlStop() { if (!droneOn()) return; rtExpect('Ready'); dlCtl(1); pressWant('stop'); if (DL.rt) DL.rt.knobs = dlSafeKnobs(DL.rt.C, DL.rt.knobs); dlRender(); }
function dlRun() { rtExpect('Running'); const f = DL.rt && DL.rt.tel; if (f && ((f[DL_T.FLAGS] | 0) & 2)) dlCtl(3); dlCtl(2); pressWant('run'); }

/* ── what it says (lab_tap.h's batches) ── */
function dlFrom(buf) {
  const b = new Uint8Array(buf), dv = new DataView(buf);
  if (b[0] === 0x69 && b.length >= 20) {
    const was = DL.info?.flags; DL.info = { piece: dv.getUint32(4, true), cap: dv.getUint32(8, true), flags: dv.getUint32(16, true) };   // (cap: the largest program this Pi's dfb_pi takes)
    if (!(was & 128) && DL.info.flags & 128) dlHello();   // (it takes the values chosen: say them now)
    DL.piT = dlNow(); return;
  }
  if (b[0] === 0x5A) { DL.sleep = rtSleepFrom(b) || DL.sleep; DL.piT = dlNow(); return; }
  if (b[0] === 0x6d && b.length >= 12) { dlMissing(dv.getUint32(4, true), dv.getUint32(8, true), b.subarray(12)); return; }
  if (b[0] === 0x56) { spacePiece(b, dv); return; }   // (the camera, live: space.js)
  if (b[0] === 0x6C || b[0] === 0x4C) { if (typeof flogFrom === 'function') flogFrom(b, buf); DL.piT = dlNow(); return; }   // (the flight logs: flight-log-ui.js)
  if (b[0] !== 0x62) return;
  DL.piT = dlNow();
  let at = 4;
  for (let r = 0; r < b[1] && at + 8 <= b.length; r++) {
    const type = b[at], len = b[at + 2] | b[at + 3] << 8; if (at + 8 + len > b.length) break;
    dlRecord(type, buf, at + 8, len, dv.getUint32(at + 4, true)); at += 8 + ((len + 3) & ~3);
  }
}
function dlRecord(type, buf, off, len, relayMs) {
  const R = DL.rt; if (!R) return;
  const text = () => new TextDecoder().decode(new Uint8Array(buf, off, len));
  if (type === 0x8B && len >= 4 * (DL_T.S + DL_SN) && len % 4 === 0) {
    const f = new Float32Array(buf.slice(off, off + len));
    const nOut = f[DL_T.NOUT], nShow = f[DL_T.NSHOW];
    if (!Number.isInteger(nOut) || nOut < 0 || !Number.isInteger(nShow) || nShow < 0 ||
        DL_T.S + DL_SN + nOut + nShow > f.length ||
        !Number.isFinite(f[DL_T.TIME]) || !Number.isFinite(f[DL_T.STEP])) return;
    if (R.tel) {
      // Wi-Fi now and then delivers a batch after the next one: its records are older than what's shown, and
      // are dropped (not a new stream). The Pi stamps each record (its clock, ms, 32-bit wrap); a jump back of
      // more than 5 s is the Pi started again, whose records go on.
      const relayDelta = (relayMs - R.relayMs) | 0, piAgain = relayDelta < -5000;
      if (relayDelta < 0 && !piAgain) return;
      if (f[DL_T.TIME] === R.tel[DL_T.TIME] && f[DL_T.STEP] === R.tel[DL_T.STEP]) return;   // (the same record again: Wi-Fi delivered its packet twice)
      if (f[DL_T.TIME] < R.tel[DL_T.TIME]) {
        // A backward ESP32 clock counts as a restart only on a newer relay record with a lower step.
        if (!piAgain && (relayDelta === 0 || f[DL_T.STEP] >= R.tel[DL_T.STEP])) return;
        telemetrySelect(DL_TELEMETRY);
        R.whyN = null;
        R.power = null;
      }
    }
    R.relayMs = relayMs;
    R.tel = f; DL.telT = dlNow();
    if (DL.watch) DL.watch(f);   // (the sensor calibration, following a pose: sensor-cal-ui.js)
    // (a send's word that it swapped can be lost on Wi-Fi: the telemetry naming the new program says the same)
    { const U = DL.U, id = f[DL_T.PROG] | 0; if (U && !U.done && id === U.prog && (U.prog0 !== U.prog || (U.wentT && dlNow() - U.wentT > 2))) dlUploadRuns(U); }
    if ((f[DL_T.PROG] | 0) !== R.progId) { R.progId = f[DL_T.PROG] | 0; if (R.progId >= 1000) dlAdopt(R.progId); }
    const wn = f[DL_T.WHY]; if (wn !== R.whyN) { const first = R.whyN == null; if (first) DL.size = null; R.whyN = wn; if (first || dlNow() - DL.whyEvT > 0.5) { DL.askT = dlNow(); dlRaw(new Uint8Array([0x73, 0, 0, 0])); } }
    dlSample(f);
  } else if (type === 0x8C) { if (DL.prog) runtimeLogs(R, new Uint8Array(buf.slice(off, off + len))); }
  else if (type === 0x81 || type === 0x82) {
    const s = text(); dlUploadHears(type, s);
    if (type === 0x82 && !/^(power|runtime):/.test(s)) dlSaid('esp32: ' + s);   // (settings answers: saved, set …, unknown setting …)
    if (type === 0x82 && s.startsWith('power:')) {
      dlPowerReport(s);
      if (!(R.powerReportUntil > dlNow())) return;
      R.powerReportUntil = 0;
    }
    { const z = rtSizeFrom(s); if (z) DL.size = z; }   // how big a program it takes (checked as one is sent)
    const m = /^runtime: (?:PANIC|running); [^;]+; (.+?); step \d+/.exec(s);
    // (the console: its events are its reasons, which the state line carries (rtNoteState); a report this page
    // asked for itself (its status, a second after the reason changed) is for the page; any other report is news)
    if (type === 0x82 && !(dlNow() - (DL.askT || -9) < 1)) globalThis.liftlabConsole?.runtime('ESP32', s, { step: R.tel?.[0] });
    if (m) R.why = m[1]; else if (type === 0x81) { R.why = s; DL.whyEvT = dlNow(); }
    if (type === 0x82 && !m) { R.logs.push({ step: R.tel ? R.tel[0] : 0, file: 'esp32', text: s }); if (R.logs.length > 200) R.logs.splice(0, 50); }
  } else if (type === 0) {
    const s = text(); dlUploadHears(0, s); dlSaid(s);
    if (/^pi program:/.test(s) && DL.UP) DL.UP.done = true;
    const sending = (DL.U && !DL.U.done) || (DL.UP && !DL.UP.done);   // (an upload's steps: its own line, Drone link, says them)
    if (!sending) globalThis.liftlabConsole?.write(/^pi program: (?!none|\d+ bytes loaded)/.test(s) ? 'error' : 'info', 'Pi', s);
  } else if (type === 0xA5) {
    const dv = new DataView(buf, off, len);
    for (let q = 0; q + 8 <= len;) {
      const step = dv.getUint32(q, true), site = dv.getUint16(q + 4, true), count = dv.getUint16(q + 6, true);
      const end = q + 8 + count * 4;
      if (end > len) break;
      piLog(R, step, site, new Float32Array(buf.slice(off + q + 8, off + end)));
      q = end;
    }
  } else if (type === 0xA7) dlTakeOver(R, new Float32Array(buf.slice(off, off + (len & ~3))));
  else if (type === 0xAA && len >= 4) dlScreen(R, new DataView(buf, off, 4).getUint32(0, true));
  else if (type === 0xA6) { R.piWhy = text(); globalThis.liftlabConsole?.runtime('Pi program', R.piWhy); }
  else if (type === 0xA4 && len >= 4 * (DL_T.S + DL_SN) && len % 4 === 0) { R.piTel = new Float32Array(buf.slice(off, off + len)); R.piTelT = dlNow(); }   // (the Pi program's telemetry: its state, what it shows)
  else if (type === 0x8A && len === 48) {
    const data = new DataView(buf, off, len), packs = {};
    for (let i = 0; i < len; i += 16) {
      const role = ['','battery','battery2'][data.getFloat32(i, true)], volts = data.getFloat32(i + 4, true);
      if (role && Number.isFinite(volts) && volts > 0) packs[role] = {
        volts, amps: data.getFloat32(i + 8, true), mah: data.getFloat32(i + 12, true),
      };
    }
    R.power = { packs, received: dlNow() };
  }
  else if (type === 0xA0 && len >= 13 * 4) {   // the Pi's own sensors (lab_tap.h LAB_PI): its rangefinder and the flow camera
    const v = new Float32Array(buf.slice(off, off + 13 * 4));
    R.piSense = { at: dlNow(), range: v[1] > 0 && v[2] >= 0 && v[2] < 0.3 ? v[1] : undefined,
      flow: v[3] && v[7] >= 0 && v[7] < 0.5 ? { x: v[4], y: v[5], quality: v[6] } : undefined };
  }
  else if (type === 0x83) DL.flightT = dlNow();
}

// The Pi returns "channel 1 second pack …". The ESP32 report puts the pack name in parentheses.
function dlPowerReport(text) {
  if (!DL.rt || !text.startsWith('power:')) return;
  const packs = {};
  for (const [, name, rawVolts, rawAmps, rawMah] of text.matchAll(/\bchannel [1-3] \(?(motors' pack|second pack)\)? ([\d.]+) V (-?[\d.]+) A (-?[\d.]+) mAh/g)) {
    const volts = Number(rawVolts), amps = Number(rawAmps), mah = Number(rawMah);
    if (Number.isFinite(volts) && volts > 0) packs[name === 'second pack' ? 'battery2' : 'battery'] = { volts, amps, mah };
  }
  if (Object.keys(packs).length) DL.rt.power = { packs, received: dlNow() };
}

/* ── the charts and the airframe from its telemetry (flight-views.js) ── */
// Each motor's command 0–1 from its output as sent (µs through its ESC's range; a brushed motor's duty), a wheel's -1 to 1,
// in robotMotors() order
function dlMotorU(f) {
  const coreB = computers().boards.find(b => b.tasks.includes('core')); if (!coreB) return [];
  const nOut = f[DL_T.NOUT] | 0, base = DL_T.S + DL_SN, by = new Map();
  runtimeChannels(coreB).forEach((ch, i) => {
    if (i >= nOut) return; const v = f[base + i]; if (!Number.isFinite(v)) return;   // (left out: telemetry-keep.js)
    if (ch.c) by.set(ch.c.id, ch.kind === 'esc' ? clamp((v - ch.min) / (ch.max - ch.min), 0, 1) : clamp(v, 0, 1)); else by.set(ch.j.id, jointPart(ch.j, v));
  });
  return robotMotors().map(c => by.get(c.id));
}
// The drone's attitude as LiftLab reckons it from its IMU, for the gauges: the design's mounting turns the chip's axes
// to the drone's (X forward, Y left, Z up), the gyro carries the up direction and the heading, the accelerometer pulls
// up back while it reads about 1 g. (A program's own, when its panel names it: panel.attitude.) The telemetry is a few
// samples out of the 1000 a second the drone flies on, with gaps: one shaken by the motors must not turn the picture, so
// flying, the accelerometer pulls gently, one sample counts for DL_SPARSE.acc s and one of the gyro for DL_SPARSE.gyro s at most.
// The gyro's offset would turn the heading of a drone that stands still (the ESP32 measures
// it once, at power-up: wrong if the drone was being turned slowly then, and it drifts with temperature): with the motors stopped, what it reads while still is the offset, and the heading stays.
const DL_STILL = { gyro: 0.03, acc: 0.4, most: 0.35, after: 1, afterOdd: 3, odd: 0.05 };   // [rad/s] [m/s²] about their mean, [rad/s] the largest offset, [s]; an offset this far [rad/s] from the one known takes afterOdd
const DL_SPARSE = { acc: 0.04, gyro: 0.08, tau: 3 };   // [s]
function dlTilt(R, f, s, stopped) {
  const imu = typeof fvImu === 'function' ? fvImu() : null, M = R.mount || (imu && typeof knownMount === 'function') ? R.mount || knownMount(imu) : [1, 0, 0, 0, 1, 0, 0, 0, 1];
  if (!s.subarray(1, 7).every(Number.isFinite)) return undefined;   // (the IMU left out of the telemetry: telemetry-keep.js)
  const w0 = m3v(M, Array.from(s.subarray(1, 4))), a = m3v(M, Array.from(s.subarray(4, 7))), n = Math.hypot(a[0], a[1], a[2]), t = f[DL_T.TIME];
  let A = R.tilt;
  if (!A || t < A.t) { if (!(n > 1)) return undefined; A = R.tilt = { t, up: a.map(x => x / n), yaw: 0, bias: [0, 0, 0], known: false, still: null }; }
  else if (t - A.t > 0.5) { A.t = t; A.still = null; if (n > 1 && stopped) A.up = a.map(x => x / n); }   // (a gap: on the ground which way is up, afresh; the heading goes on from where it was)
  else if (t > A.t) {
    const dt = t - A.t; A.t = t;
    const q = A.still, off = (x, y) => Math.hypot(x[0] - y[0], x[1] - y[1], x[2] - y[2]);
    if (!stopped || Math.hypot(...w0) > DL_STILL.most || !(n > 1)) A.still = null;
    else if (!q || off(w0, q.w) > DL_STILL.gyro || off(a, q.a) > DL_STILL.acc) A.still = { t, w: w0, a, n: 1, yaw: A.yaw };
    else {
      q.n++; const k = Math.max(1 / q.n, Math.min(1, dt)); q.w = add(q.w, scl(sub(w0, q.w), k)); q.a = add(q.a, scl(sub(a, q.a), k));
      if (t - q.t > (A.known && off(q.w, A.bias) > DL_STILL.odd ? DL_STILL.afterOdd : DL_STILL.after)) { A.bias = q.w; A.known = true; A.yaw = q.yaw; }   // (back to where it was as it came to rest)
    }
    const w = sub(w0, A.bias);
    let up = sub(A.up, scl(crs(w, A.up), stopped ? dt : Math.min(dt, DL_SPARSE.gyro)));   // (a direction fixed in the world, seen from the turning drone)
    const k = Math.abs(n - 9.81) < 2 ? (stopped ? Math.min(1, dt / 0.5) : Math.min(dt, DL_SPARSE.acc) / DL_SPARSE.tau) : 0;
    if (k) up = add(scl(up, 1 - k), scl(a, k / n));
    const m = Math.hypot(up[0], up[1], up[2]); A.up = up.map(x => x / m);
    A.yaw += dot(w, A.up) * dt;
  }
  const u = A.up, R2D_ = 180 / Math.PI;
  return { roll: Math.atan2(u[1], u[2]) * R2D_, pitch: Math.asin(clamp(-u[0], -1, 1)) * R2D_, yaw: Math.atan2(Math.sin(A.yaw), Math.cos(A.yaw)) * R2D_ };
}
// The program's own attitude when its panel names it (it flies on it, at 1 kHz), else LiftLab's; the heading LiftLab's
// when the program names none
function dlAttitude(R, f, s, show, stopped) {
  const mine = dlTilt(R, f, s, stopped), map = R.C.panel.attitude;
  const its = map && (f[DL_T.FLAGS] & 4) && show.length === R.C.panel.show.length ? rtShownAttitude(show, map) : undefined;
  return its ? { ...(mine ? { yaw: mine.yaw } : {}), ...its } : map && !map.when ? undefined : mine;
}
// What the Pi's program shows and sets, from its telemetry (0xA4's record): null when it isn't that panel's, or it stopped
function dlPiParts(f, panel) {
  if (!f || !panel.pi) return null;
  const x = f[DL_T.FLAGS] | 0, nOut = f[DL_T.NOUT] | 0, nShow = f[DL_T.NSHOW] | 0, at = DL_T.S + DL_SN;
  if (!(x & 4) || x & 2 || nShow !== panel.pi.show.length || at + nOut + nShow > f.length) return null;
  return { out: Array.from(f.subarray(at, at + nOut)), show: Array.from(f.subarray(at + nOut, at + nOut + nShow)) };
}
function dlSample(f) {
  const s = f.subarray(DL_T.S, DL_T.S + DL_SN), R2 = 180 / Math.PI;
  const R = DL.rt, thr = R.C.panel.knobs.find(k => k.stick === 'throttle');
  const nOut = f[DL_T.NOUT] | 0, nShow = f[DL_T.NSHOW] | 0, base = DL_T.S + DL_SN + nOut;
  const show = R.C.panel.show.slice(0, nShow).map((name, i) => [name, f[base + i]]);
  const power = R.power && dlNow() - R.power.received < 3 ? R.power.packs : {};
  const motors = dlMotorU(f);
  const pi = R.piSense && dlNow() - R.piSense.at < 0.5 ? R.piSense : {};   // (the Pi's rangefinder, else the ESP32's own)
  telemetryPublish(DL_TELEMETRY, {
    time: f[DL_T.TIME], ms: R.relayMs,   // (ms: the Pi's clock, as its pictures are stamped)
    attitude: dlAttitude(R, f, s, show, motors.every(u => !u)),   // (a wheel's is -1 to 1)

    gyro: Array.from(s.subarray(1, 4), x => x * R2), accel: Array.from(s.subarray(4, 7)),
    mag: s[8] ? Array.from(s.subarray(9, 12)) : undefined,
    motors,
    throttle: thr ? (R.knobs[thr.name] - thr.min) / (thr.max - thr.min) : undefined,
    battery: power.battery || (s[17] > 0 ? { volts: s[17] } : undefined),
    battery2: power.battery2,
    baro: s[12] ? s[13] : undefined, range: pi.range ?? (s[15] ? s[16] : undefined), flow: pi.flow,
    state: runtimeState()?.[0], show,
    goals: (f[DL_T.FLAGS] & 4) && nShow === R.C.panel.show.length ? rtGoals(R.C.panel, show, dlNow() - R.piTelT < dlFresh() ? dlPiParts(R.piTel, R.C.panel) : null) : undefined,
  });
}

/* ── the runtime's state, for software.js runtimeState ── */
// The Pi program's state, when it isn't running: [label, why]; null when it runs, or isn't heard
function dlPiState() {
  const R = DL.rt, f = R && R.piTel; if (!f || !R.C?.pi || !(dlNow() - R.piTelT < dlFresh(3))) return null;
  const x = f[DL_T.FLAGS] | 0, why = rtSay(R.piWhy || '') || '';
  if (!(x & 4)) return ['Pi program missing', 'the Pi has no program: send the design\'s'];
  if (x & 2) return ['Pi program stopped', why];
  return x & 1 ? ['Pi program halted', why] : null;
}
// What the Pi program shows by that name, or undefined
function dlPiShow(name) {
  const R = DL.rt, f = R && R.piTel, i = R?.C?.panel?.pi?.show?.indexOf(name) ?? -1; if (!f || i < 0) return undefined;
  const at = DL_T.S + DL_SN + (f[DL_T.NOUT] | 0) + i; return i < (f[DL_T.NSHOW] | 0) && at < f.length ? f[at] : undefined;
}
function dlState() {
  const R = DL.rt; if (!R) return ['–', 'not connected'];
  if (DL.flightT > 0 && dlNow() - DL.flightT < 2) return ['Old software', 'the ESP32\'s software is an old one: install the new one (Computers → Install, over USB)'];
  if (dlAsleep()) return ['Sleeping', 'the ESP32 sleeps while no program runs: Run wakes it'];
  if (!R.tel || dlNow() - DL.telT > dlFresh()) return ['–', DL.piT > 0 && dlNow() - DL.piT < dlFresh(3) ? 'the Pi answers, the ESP32 doesn\'t: is it powered, wired to the Pi, and installed (Computers → Install)?' : 'waiting for the Pi: is it on, and is its address right in the bridge\'s command?'];
  return null;   // (then as the simulator's: from its flags and its words)
}

/* ── sending the design's program (lab_tap.h: pieces, 'g', the missing list, then the ESP32's words) ── */
function dlHeader(kind, extra = 0) { const U = DL.U, h = new Uint8Array(12 + extra), dv = new DataView(h.buffer); h[0] = kind; dv.setUint32(4, U.id, true); dv.setUint32(8, U.img.length, true); return { h, dv }; }
function dlPieces(bits) {
  const U = DL.U, n = Math.ceil(U.img.length / U.piece);
  for (let k = 0; k < n; k++) { if (bits && (bits[k >> 3] >> (k & 7)) & 1) continue; const off = k * U.piece, data = U.img.subarray(off, Math.min(U.img.length, off + U.piece)), { h, dv } = dlHeader(0x70, 4 + data.length); dv.setUint32(12, off, true); h.set(data, 16); dlRaw(h); }
}
const dlGo = () => dlRaw(dlHeader(0x67).h);
function dlMissing(id, total, bits) { const P = DL.UP; if (P && !P.done && id === P.id) { P.pieces(bits); P.go(); return; } const U = DL.U; if (!U || U.done || id !== U.id || total !== U.img.length) return; if (++U.tries > 8) { U.done = true; DL.say = 'pieces keep getting lost on the way to the Pi'; DL.sayBad = true; return; } dlPieces(bits); dlGo(); }
// Why the link in use doesn't take programs and flight logs, or ''
const dlFilesWhy = () => dlLink().files ? '' : `${LINK_KINDS[dlLink().kind].label} is set not to carry programs and flight logs (Ground → Links)`;
// A program onto the drone from this page (the FC lab sends its own): snap, the project to send; why, what the
// console says it was for; apart: not into the design (level-set.js). '' when it started, else why not. The ESP32 keeps it in flash (and the Pi its part).
function dlSendProgram(snap, why, apart) {
  if (!droneOn()) return 'not connected to the drone';
  if (DL.U && !DL.U.done) return 'a program is still on its way';
  { const why = dlFilesWhy(); if (why) return why; }
  const prog = dlProgFrom(snap); if (!prog || !prog.id) return 'it doesn\'t compile, or is too big';
  { const why = rtKnobCapWhy(prog.C.panel, DL.info); if (why) return why; }
  let pi = null; if (prog.C.pi) { const pm = rtPiImage(prog.C); if (pm.tooBig) return 'its Pi program is too big'; const why = rtPiCapWhy(pm, DL.info && DL.info.cap); if (why) return why; pi = pm.img; }
  const none = () => ({ img: null, errors: [] }), sens = typeof rtDriversImage === 'function' ? rtDriversImage : none, mots = typeof rtMotorsImage === 'function' ? rtMotorsImage : none;
  const { up, why: no } = rtPacked(prog.C, rtImage(prog.C).img, sens(), mots(), DL.size, true); if (no) return no;   // (its sensors' and motors' drivers in code go with it)
  const f = DL.rt && DL.rt.tel;
  DL.U = { id: (Math.random() * 0xffffffff) >>> 0, img: up, piece: (DL.info && DL.info.piece) || 1024, tries: 0, done: false, t: dlNow(),
           snap, C: prog.C, pi, prog: prog.id, prog0: f ? f[DL_T.PROG] | 0 : 0, why, apart };
  dlPieces(null); dlGo();
  const U = DL.U; U.takes = dlTakes(U.img.length);
  U.timer = setInterval(() => {
    if (U.done) return clearInterval(U.timer);
    if (dlNow() - U.t > 15 + U.takes) { U.done = true; clearInterval(U.timer); globalThis.liftlabConsole?.write('error', 'Drone link', `${why}: no word from the ESP32 about the program`); }
    else if (!U.accepted && dlNow() - U.t > U.takes + 1.5 * (U.tries + 1)) { U.tries++; dlGo(); }
  }, 300);
  return '';
}
// What the drone took from here is the design's program too (as the FC lab's Send saves): the simulator takes it at
// the disconnect. The lab's edits started from the design: from this one now (fc-ide.js design() would ask otherwise).
function dlKeepInDesign(snap) {
  const sw = softwareOf(); if (sw && dlKey(sw.project) === dlKey(snap)) return;
  if (typeof liftlabLab === 'undefined' || !liftlabLab.save({ files: { ...snap.files }, panel: snap.panel, constants: snap.constants })) return;
  const id = liftlabLab.selectedId();
  try { if (localStorage.getItem(`fcide.ll.${id}.base`) !== null) localStorage.setItem(`fcide.ll.${id}.base`, JSON.stringify(dlKey(snap))); } catch (e) {}
  globalThis.liftlabConsole?.write('info', 'Drone link', 'saved to the design too: the simulator flies it after you disconnect');
}
function dlTook(U) { if (U.took) return; U.took = true; dlSent(U.snap); if (!U.apart) dlKeepInDesign(U.snap); }
// It runs the program sent: LiftLab drives it, and the Pi's part follows
function dlUploadRuns(U) {
  dlTook(U);
  U.done = true; clearInterval(U.timer); DL.say = 'the drone has the program: Run when ready'; DL.sayBad = false;
  if (U.why) globalThis.liftlabConsole?.write('info', 'Drone link', `${U.why}: the drone has it${U.apart ? '' : ', kept through a restart'}`);
  setTimeout(() => dlSendPi(U), 100);
}
function dlUploadHears(type, s) {
  const U = DL.U; if (!U || U.done) return;
  if (type === 0 && /^program:/.test(s)) { if (/to the ESP32/.test(s)) U.accepted = true; else if (/all of it went/.test(s)) U.wentT = dlNow(); else { U.done = true; DL.say = s; DL.sayBad = true; } return; }
  if (type !== 0x81) return;
  if (/^checked and self-tested/.test(s)) dlTook(U);
  if (/^(program started|swapped)/.test(s)) dlUploadRuns(U);
  else if (/^rejected/.test(s) || /was rejected/.test(s)) { U.done = true; clearInterval(U.timer); DL.say = 'the ESP32 rejected it: ' + s; DL.sayBad = true; }
  dlRender();
}
// Then the Pi's program: its image and layout ('g' 1, pi_rt.h), or 'g' 1 with nothing: none
function dlSendPi(U) {
  if (!U.pi) { const h = new Uint8Array(12); h[0] = 0x67; h[1] = 1; dlRaw(h); return; }
  { const why = DL.info && rtCoverWhy(U.C.panel, DL.info.flags); if (why) globalThis.liftlabConsole?.write('warning', 'Drone link', why); }
  const P = DL.UP = { id: (Math.random() * 0xffffffff) >>> 0, img: U.pi, lay: rtPiLayoutBytes(U.C.pi.layout), tries: 0, done: false }, piece = (DL.info && DL.info.piece) || 1024;
  P.pieces = bits => { for (let off = 0; off < P.img.length; off += piece) { const n = off / piece; if (bits && (bits[n >> 3] >> (n & 7)) & 1) continue; const data = P.img.subarray(off, Math.min(P.img.length, off + piece)), h = new Uint8Array(16 + data.length), hv = new DataView(h.buffer); h[0] = 0x70; hv.setUint32(4, P.id, true); hv.setUint32(8, P.img.length, true); hv.setUint32(12, off, true); h.set(data, 16); dlRaw(h); } };
  const go = P.go = () => { const h = new Uint8Array(12 + P.lay.length), hv = new DataView(h.buffer); h[0] = 0x67; h[1] = 1; hv.setUint32(4, P.id, true); hv.setUint32(8, P.img.length, true); h.set(P.lay, 12); dlRaw(h); };
  P.pieces(null); go(); const again = dlNow() + dlTakes(P.img.length); P.timer = setInterval(() => { if (!P.done && dlNow() < again) return; if (P.done || ++P.tries > 6) { clearInterval(P.timer); return; } go(); }, 1500);
}

/* ── the FC lab's Drone target (fc-ide.js, inside LiftLab): through this link ── */
// Its knobs (RT_IN) become this page's, which go out from here; the rest goes to the drone as it is.
function dlFromIde(b) {
  if (!droneOn()) return false;
  if (typeof b === 'string') {
    try { if (/^esp32\s+power\s*$/.test(JSON.parse(b).command)) DL.rt.powerReportUntil = dlNow() + 2; } catch {}
    DL.ws.send(b); return true;
  }
  if (b[0] === 0x66 && b[1] === 16) {
    if (typeof labOpen === 'function' && !labOpen()) return true;   // (the lab closed: LiftLab's panel has the knobs)
    const R = DL.rt, n = (b.length - 8) >> 2, ks = R.C.panel.knobs;
    if (n === ks.length) {
      const dv = new DataView(b.buffer, b.byteOffset, b.length), D = R.ideDown ||= {};   // (a press is a few of its frames: one here)
      ks.forEach((k, i) => { if (k.kind === 'pi') return; const v = dv.getFloat32(8 + 4 * i, true); if (k.kind === 'button') { if (v > 0.5 && !D[k.name]) R.pulses.add(k.name); D[k.name] = v > 0.5; } else R.knobs[k.name] = v; });
    }
    return true;
  }
  if (b[0] === 0x66 && b[1] === 17 && b.length >= 8 && DL.rt) {   // (Stop and Run: until the drone has them)
    const cmd = new DataView(b.buffer, b.byteOffset + 4, 4).getUint32(0, true); if (cmd === 1) { dlStop(); return true; }
    if (cmd === 2) pressWant('run');
  }
  return dlRaw(b);
}

/* ── Connect to drone (the top bar's button), and what the link is doing (the Ground tab) ── */
// If the link is lost: what the program the drone flies (or the design's) says it does then (its panel's pi.cover, or cover without a Pi's part)
function dlQuietSays() {
  const pr = DL.prog?.snap || softwareOf()?.project; let P = null, low = false; try { P = pr && rtPanelOf(pr); low = JSON.parse(pr.constants || '{}').awayVolts > 0; } catch (e) {}
  const c = P?.pi?.cover; if (P?.slow === false && P.cover) return `If the link drops: ${rtQuiet(P)}.`;
  return c ? `If the link drops in flight, the drone flies on by itself${c.seconds ? ` for up to ${c.seconds} s` : ` until you reconnect${low ? ' or its battery is low' : ''}`}. On the ground, the motors stop after half a second.`
    : `If the link drops, the motors stop after half a second${robotFlies() ? ', in flight too' : ''}.`;
}
let dlDlg = null;
function dlOpen() {
  if (DL.ws) { dlDisconnect(); return; }
  if (!dlDlg) {
    const host = el('input', { type: 'text', spellcheck: 'false', autocomplete: 'off', value: dlHost(), 'aria-label': 'The drone\'s address' });
    const url = el('input', { type: 'text', spellcheck: 'false', autocomplete: 'off', value: dlUrl(), 'aria-label': 'The bridge\'s address' });
    const quiet = dlOpen.quiet = el('li');
    const cmd = el('code'), msg = el('p', { class: 'hint', role: 'status' });
    const showCmd = () => { const m = /:(\d+)\//.exec(url.value), port = m ? +m[1] : DL_SITE.bridge.port; cmd.textContent = `python3 runner/ground/wifi_bridge.py --drone ${host.value.trim() || 'THE-PI-ADDRESS'}${port !== DL_SITE.bridge.port ? ' --port ' + port : ''}`; };
    host.addEventListener('input', () => { instSave('drone', host.value.trim()); showCmd(); });
    url.addEventListener('input', () => { instSave('labBridge', url.value.trim()); showCmd(); });
    const go = UI.button({ class: 'btn primary', type: 'button', text: 'Connect' }), cancel = UI.button({ class: 'btn', type: 'button', text: 'Cancel' });
    go.addEventListener('click', () => {
      const u = url.value.trim(); if (!/^wss?:\/\/[^/\s]+/.test(u)) { msg.textContent = 'The bridge address is a ws:// address, like ' + DL_URL + '.'; return; }
      dlDlg.close(); dlConnect(u);
    });
    cancel.addEventListener('click', () => dlDlg.close());
    dlDlg = el('dialog', { class: 'ask ui-dialog live-dlg', id: 'droneDlg', 'aria-labelledby': 'droneDlgT' },
      el('h2', { id: 'droneDlgT', text: 'Connect to the drone' }),
      el('p', { text: 'One link for everything: its program and controls, the motor test, the charts and the FC lab. The simulation pauses while you\'re connected.' }),
      el('div', { class: 'live-wifi' },
        el('label', {}, 'The drone\'s Pi ', host), el('label', {}, 'The bridge ', url),
        el('p', { class: 'hint', text: 'A browser can\'t send UDP: the link goes through a small relay on this computer. In this repository\'s folder, in a terminal (Python 3, nothing to install):' }),
        el('pre', { class: 'live-cmd' }, cmd)),
      el('ul', { class: 'live-list' },
        el('li', { text: 'The Pi and the ESP32 need LiftLab\'s software on them (Computers → Install).' }),
        el('li', { text: 'Props off the first time. Esc stops the motors, from anywhere on the page.', 'data-robot-text': 'Wheels off the ground the first time. Esc stops the motors, from anywhere on the page.' }),
        quiet),
      msg, el('div', { class: 'ask-btns' }, cancel, go));
    document.body.append(dlDlg); robotWords(dlDlg); showCmd();
  }
  setText(dlOpen.quiet, dlQuietSays()); dlDlg.showModal();
}
// The angles as a quaternion (w, x, y, z): roll, pitch, yaw [rad]
function eulerQuat(a) {
  const h = v => [Math.cos(v / 2), Math.sin(v / 2)], [cr, sr] = h(a.roll), [cp, sp] = h(a.pitch), [cy, sy] = h(a.yaw);
  return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
}
function dlRenderBtn() {
  const b = $('#liveBtn'); if (!b) return;
  if(typeof labSourceChanged==='function')labSourceChanged();
  const on = !!DL.ws; b.classList.toggle('on', droneOn()); b.setAttribute('aria-pressed', String(on));
  setText(b.querySelector('.live-lbl'), droneOn() ? 'Disconnect' : on ? 'Connecting…' : robotSays('Connect to drone'));
  b.title = on ? robotSays('Disconnect from the drone. ') + dlQuietSays() : robotSays('Connect to the real drone, through the bridge on this computer');
}
let dlLastMessage = '';
function dlRender() {
  if (DL.say !== dlLastMessage) {
    dlLastMessage = DL.say;
    globalThis.liftlabConsole?.write(DL.sayBad ? 'error' : 'info', 'Drone link', DL.say);
  }
  dlRenderBtn();
  const sec = $('#liveConnectSec'); if (!sec) return;
  sec.hidden=!DL.ws&&!DL.sayBad;
  let box = $('#dlStatus');
  if (!box) {
    const stop = UI.button({ class: 'btn lab-kill', type: 'button', id: 'dlStop', text: 'Stop (Esc)' }); stop.addEventListener('click', dlStop);
    const run = UI.button({ class: 'btn', type: 'button', id: 'dlRun', text: 'Run' }); run.addEventListener('click', dlRun);
    box = el('div', { id: 'dlStatus', class: 'dl-status' }, el('dl', { class: 'dl-chain', id: 'dlChain' }), el('p', { class: 'hint steady', id: 'dlProg' }),
      el('div', { class: 'design-actions', id: 'dlBtns' }, run, stop), el('p', { class: 'hint steady one', id: 'dlSay', role: 'status' }));
    sec.append(box);
  }
  const on = droneOn(), now = dlNow(), R = DL.rt;
  $('#dlBtns').hidden = !on; $('#dlProg').hidden = !on;
  const st = on ? runtimeState() : null, pr = on ? dlProgLine() : [null, ''];
  const rows = on ? [['Bridge', DL.url], ['Pi', DL.piT > 0 && now - DL.piT < dlFresh(3) ? `heard${DL.to ? ' (' + DL.to + ')' : ''}` : 'not heard'], ['ESP32', dlAsleep() ? 'Sleeping' : R && R.tel && now - DL.telT < dlFresh() ? (st ? st[0] : '–') : 'not heard']] : [];
  if (typeof syncKv === 'function') syncKv($('#dlChain'), rows);
  setText($('#dlProg'), on ? (st && st[1] ? st[1] + '. ' : '') + pr[1] : '');
  $('#dlRun').disabled = !on || !st || !['Ready', 'Halted', 'Error', 'Sleeping'].includes(st[0]);
  const say = $('#dlSay'); setText(say, DL.say); say.dataset.tone = DL.sayBad ? 'bad' : '';
}
window.addEventListener('keydown', e => { if (e.key === 'Escape' && droneOn()) dlStop(); }, true);
const dlStart = () => { $('#liveBtn')?.addEventListener('click', dlOpen); document.addEventListener('robotkind', dlRenderBtn); dlRender(); };
if (document.readyState !== 'loading') setTimeout(dlStart); else document.addEventListener('DOMContentLoaded', dlStart);
