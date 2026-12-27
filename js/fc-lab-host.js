'use strict';
// The FC lab in LiftLab (docs/fc-runtime.md): fc-ide.html as a view of its own under LiftLab's top bar (the View tabs:
// Simulator, FC lab, Map editor), its project the design's program. The simulator carries on behind it.
// To the lab, LiftLab's simulator is one more remote, beside the drone: it hears the simulator's runtime as it would
// the ESP32's (lab_tap.h's records: RT_TEL, RT_LOG, its words as EVENTs), and its knobs, Stop and Run go to the
// simulator's runtime (software.js). Saving in the lab makes the project the design's software (setSoftware).

const LAB = { box: null, frame: null, cb: null, timer: 0, R: null, whyN: -1, step: -1, ask: false };
const labOpen = () => !!(LAB.box && !LAB.box.hidden);

// lab_tap.h's batch: 'b', the count, then each record: its type, its length, 8 bytes in all, the payload padded to 4
function labPack(recs) {
  let n = 4; for (const [, p] of recs) n += 8 + ((p.length + 3) & ~3);
  const b = new Uint8Array(n); b[0] = 0x62; b[1] = recs.length; let at = 4;
  for (const [type, p] of recs) { b[at] = type; b[at + 2] = p.length & 255; b[at + 3] = p.length >> 8; b.set(p, at + 8); at += 8 + ((p.length + 3) & ~3); }
  return b.buffer;
}
// Twenty times a second while it's open: what the simulator's runtime said since
function labPump() {
  if(!LAB.id||droneOn())return;
  const R = brt.rt; if (!LAB.cb || !R || !R.tel) return;
  if (R !== LAB.R) { LAB.R = R; LAB.whyN = -1; LAB.step = -1; LAB.piWhy = null; }   // (a reset: a new runtime)
  const recs = [], words = s => new TextEncoder().encode(s.slice(0, 200));
  if (R.tel[0] !== LAB.step) { LAB.step = R.tel[0]; recs.push([0x8B, new Uint8Array(new Float32Array(R.tel).buffer)]); }
  if (brt.tap && brt.tap.length) { for (const b of brt.tap.splice(0)) for (let at = 0; at < b.length; at += 60000) recs.push([0x8C, b.subarray(at, Math.min(b.length, at + 60000))]); }
  if (R.whyN !== LAB.whyN || LAB.ask) { LAB.whyN = R.whyN; LAB.ask = false; if (R.why) recs.push([0x81, words(R.why)]); }
  const P = R.pi;   // the Pi's program, as dfb_pi reports it: PI_TEL (the runtime's layout), PI_WHY, PI_LOG
  if (P) {
    const out = P.out || [], show = P.show || [], f = new Float32Array(11 + 21 + out.length + show.length);
    f[0] = P.step; f[1] = R.t; f[2] = (P.panic ? 1 : 0) | (P.stopped ? 2 : 0) | 4; f[9] = out.length; f[10] = show.length;
    f.set(out, 32); f.set(show, 32 + out.length);
    recs.push([0xA4, new Uint8Array(f.buffer)]);
    if (P.why !== LAB.piWhy) { LAB.piWhy = P.why; recs.push([0xA6, words(P.why)]); }
    if (brt.piTap && brt.piTap.length) { const all = brt.piTap.splice(0), n = all.reduce((a, b) => a + b.length, 0), b = new Uint8Array(n); let at = 0; for (const x of all) { b.set(x, at); at += x.length; } recs.push([0xA5, b]); }
  }
  for (let k = 0; k < recs.length; k += 200) LAB.cb(labPack(recs.slice(k, k + 200)));
}
// What the lab sends the simulator: the knobs (RT_IN), Stop / Run / Restart (RT_CTL), a status question ('s')
function labSend(b) {
  if (!labOpen()||!LAB.id||droneOn()) return false;
  const R = brt.rt;
  if (b[0] === 0x73) { LAB.ask = true; return true; }
  if (b[0] !== 0x66 || !R) return true;
  const dv = new DataView(b.buffer, b.byteOffset + 4, b.length - 4);
  if (b[1] === 16) {   // the knobs, in the panel's order, after a sequence number
    const D = R.ideDown ||= {};   // (a press is a few of its frames: one here, not one each)
    R.C.panel.knobs.forEach((k, i) => {
      if (8 + 4 * i > dv.byteLength || k.kind === 'pi') return;
      const v = dv.getFloat32(4 + 4 * i, true);
      if (k.kind === 'button') { if (v > 0.5 && !D[k.name]) R.pulses.add(k.name); D[k.name] = v > 0.5; } else R.knobs[k.name] = v;
    });
  } else if (b[1] === 17) {
    const cmd = dv.getUint32(0, true), arg = dv.byteLength >= 8 ? dv.getUint32(4, true) : 0;
    if (cmd === 1) runtimeCtl('stop');
    else if (cmd === 2) runtimeCtl('run');
    else if (cmd === 3 && !linkLost()) { if (arg === 2) { if (R.pi && R.pi.stopped) { R.pi.run.restart(); R.pi.stopped = 0; } } else R.w.rt_ctl(3, 0); }
  }
  return true;
}
// A bridge can be reachable without a flight controller reporting through it.
function labSourceChanged(){
  const world=$('#viewWorld');   // (connected, the view and the selection are the real drone's)
  if(world&&world.disabled!==!!DL.ws){world.disabled=!!DL.ws;world.dataset.title||=world.title;world.title=DL.ws?'Disconnect the real drone to edit the map':world.dataset.title;}
  const badge=$('#droneSource');
  if(!badge)return;
  const connected=droneOn(),last=Math.max(DL.telT,DL.flightT),fresh=connected&&last>0&&dlNow()-last<dlFresh();
  const text=!LAB.id?'No drone':fresh?'Hardware · live':connected&&dlAsleep()?'Hardware · asleep':connected?'Hardware · awaiting telemetry':DL.ws?'Connecting…':'Simulated';
  if(badge.textContent!==text)badge.textContent=badge.title=text;   // (its title: a narrow bar cuts it short)
  badge.hidden=!LAB.id;   // (the list beside it says that none is selected)
  badge.dataset.source=fresh?'live':DL.ws?'waiting':'sim';
  $('#droneSelect').disabled=!!DL.ws;
  if(LAB.hardware!==connected){
    LAB.hardware=connected;
    LAB.frame?.contentWindow?.fcIde?.syncTarget();
  }
}
function labSelectionChanged(id){
  const changed=id!==LAB.id;
  LAB.id=id;labSourceChanged();
  if(!changed||!LAB.box)return;
  if(typeof agentShowIn==='function')agentShowIn(null);
  LAB.cb=null;DL.ide=null;LAB.R=null;LAB.frame=null;
  LAB.box.replaceChildren();
  if(labOpen())mountLab();
}
function mountLab(at){
  if(!LAB.id){
    LAB.box.replaceChildren(el('p',{class:'lab-empty',text:'Select a drone in the header to open its FC lab.'}));
    return;
  }
  // (the page's build in the address: fc-ide.html itself isn't fingerprinted, and a browser may keep the previous
  // one for a while after a deploy, an FC lab older than the page around it)
  const build=(document.querySelector('[data-liftlab-build]')?.textContent.match(/[0-9a-f]{10}/)||[''])[0];
  const frame=LAB.frame=el('iframe',{title:'FC lab',src:'fc-ide.html?liftlab'+(build?'&build='+build:'')});
  frame.addEventListener('load',()=>{
    if(frame!==LAB.frame)return;
    const ide=frame.contentWindow.fcIde;
    ide?.syncTarget();
    labGoTo(ide,at);
  },{once:true});
  LAB.box.replaceChildren(frame);
}
// at: a function's line ({ file, line }), or a control on the program's panel ({ knob })
function labGoTo(ide,at){if(at?.knob)ide?.showKnob(at.knob);else if(at?.file)ide?.goTo(at.file,at.line||0);}
function openFcLab(at) {
  if (!worldTabSet(false)) return;
  if (!LAB.box) {
    LAB.box=el('div',{class:'fclab-overlay',id:'fcLabOverlay',role:'region','aria-label':'FC lab'});
    document.body.append(LAB.box);
    if(typeof ResizeObserver==='function')new ResizeObserver(labPlace).observe($('#topBar'));
    window.addEventListener('resize',labPlace);
  }
  LAB.box.hidden=false;
  if(!LAB.frame)mountLab(at);
  else {
    const ide=LAB.frame.contentWindow.fcIde;
    ide?.design(liftlabLab.project());ide?.droneIs();ide?.syncTarget();
    labGoTo(ide,at);
    ide?.aiAgain();
  }
  brt.tap=[];brt.piTap=[];LAB.R=null;
  document.body.classList.add('fclab-open');labPlace();viewTabs();
  clearInterval(LAB.timer);LAB.timer=setInterval(labPump,50);
  LAB.frame?.focus();
}
function closeFcLab() {
  if (!LAB.box) return;
  LAB.box.hidden = true; document.body.classList.remove('fclab-open');
  if (typeof agentShowIn === 'function') agentShowIn(null);   // (the chat back in LiftLab's AI tab)
  clearInterval(LAB.timer); brt.tap = null; brt.piTap = null;
  viewTabs();
}
// Under the top bar, however tall it is now (it wraps on narrow windows)
function labPlace() { const bar = document.getElementById('topBar'); if (LAB.box && bar) LAB.box.style.setProperty('--fclab-top', Math.round(bar.getBoundingClientRect().bottom) + 'px'); }
// The View tabs: which is shown; this browser opens on the one it was left on
function viewTabs() {
  const on = labOpen() ? 'lab' : worldTabOn() ? 'world' : 'sim';
  for (const [id, view] of [['viewSim', 'sim'], ['viewLab', 'lab'], ['viewWorld', 'world']]) document.getElementById(id)?.setAttribute('aria-pressed', String(view === on));
  try { localStorage.setItem('dfb.view', on); } catch (e) {}
}
document.getElementById('viewSim')?.addEventListener('click', () => { if (labOpen()) closeFcLab(); worldTabSet(false); });
document.getElementById('viewLab')?.addEventListener('click', () => { if (!labOpen()) openFcLab(); });
document.getElementById('viewWorld')?.addEventListener('click', () => worldTabSet(true));
try {
  const left = localStorage.getItem('dfb.view');
  if (left === 'lab' || left === 'world') window.addEventListener('load', () => { if (left === 'world') worldTabSet(true); else if (!labOpen()) openFcLab(); }, { once: true });
} catch (e) {}
window.liftlabLab = {
  selectedId:()=>LAB.id,
  project() { const sw = softwareOf(); return sw ? sw.project : null; },
  devices() { return typeof rtDesignDevices === 'function' ? rtDesignDevices() : []; },   // (the design's own devices: tick's s.dev)
  outputs() { return typeof rtDesignOutputs === 'function' ? rtDesignOutputs() : []; },   // (its outputs, in tick's order)
  drivers() { return typeof rtDriversImage === 'function' ? rtDriversImage() : { img: null, bytes: 0, errors: [] }; },   // (the drone's drivers in code: they go with the program)
  motors() { return typeof rtMotorsImage === 'function' ? rtMotorsImage() : { img: null, bytes: 0, errors: [] }; },   // (and its motors' on a bus)
  // (connected: what was sent to the drone becomes the design's, and the simulator, waiting behind the drone, takes it at the disconnect)
  save(p) { if(!LAB.id)return false;setSoftware(p, 'software', droneOn()); return !!softwareOf(); },
  starter() { const sw = LAB.id ? designStarter() : null; return sw ? sw.project : null; },   // (what this design's motors need: one of Load's choices)
  ack: name => typeof pressState === 'function' ? pressState(name) : null,   // (what came of a control's press: drone-press.js)
  linked(p) { return LAB.id ? rtFromDesign(p, designValues()) : p; },   // (a default or a file, with this design's motor pulses and battery limit)
  takes(p) { return LAB.id ? designGiven(p) : {}; },   // (what saving it changes in the design's settings)
  // the Save beside a knob of the lab's panel: where it stands becomes where the design's program starts it, and the drone's
  // copy's (program-tuning.js knobSaveAt, as the Tuning and Control tabs save); null when the design has no such knob
  saveKnob(name, value) { const k = LAB.id ? knobSavable(name) : null; return k ? knobSaveAt(k, value) : null; },
  why() { const st = runtimeState(); return st ? st.join(': ') : 'the design has no program yet: write one here and Save'; },
  close: closeFcLab,
  calibrate() { closeFcLab(); calOpenSection(); },   // (one Calibration: Tuning's)
  console: () => document.querySelector('#topBar [data-console-open]')?.click(),   // (LiftLab's console, over both)
  // the AI agent's chat (agent-ui.js), drawn in the lab's floating chat while the lab is open; ask: a message from its
  // folded composer, to the chat on screen (else a new one); false when there's no model connected
  ai: {
    show: host => { if (typeof agentShowIn === 'function') agentShowIn(host); }, hide: () => { if (typeof agentShowIn === 'function') agentShowIn(null); },
    state: () => typeof agent === 'undefined' ? null : { connected: !!agent.cfg.connected, busy: !!agent.busy, what: agent.busy && agent.queue.length ? `Thinking… (${agent.queue.length} waiting)` : '' },
    ask(text) {
      if (typeof agentAsk !== 'function' || !agent.cfg.connected || aiUi.editConn) return false;
      let th = aiUi.view === 'chat' ? threadOf(agent.cur) : null; if (!th) th = threadNew();
      agent.cur = th.id; aiUi.view = 'chat'; agentRender(); agentAsk(text, { thread: th }); return true;
    },
  },
  simKnobs: () => (brt.rt ? { ...brt.rt.knobs } : {}),   // (where the simulator's controls stand: the lab takes them as it opens)
  link: { open: ()=>labOpen()&&!!LAB.id&&!droneOn(), send: labSend, on(fn) { LAB.cb = fn; } },
  // the real drone, through LiftLab's one link (drone-link.js): what the lab sends goes through it, what it hears comes here
  drone: { open: () => droneOn(), takes: n => dlTakes(n), fresh: s => dlFresh(s), send: b => dlFromIde(b), on(fn) { DL.ide = fn; }, knobs: () => (DL.rt ? { ...DL.rt.knobs } : {}), sent: snap => dlSent(snap) },
};
