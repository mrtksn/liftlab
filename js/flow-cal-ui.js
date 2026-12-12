'use strict';
// The optical flow's calibration, guided (Tuning → Calibration, step 3), for whatever sensor measures it: the drone
// is tilted by hand over a patterned floor, and the Pi fits the sensor's readings against the gyro (flow-cal.js). Start
// gives the Pi the IMU's mount (flowcal start R0 … R8), then `flowcal data` is asked a few times a second: the bars
// fill, and the step says what's still missing. Apply keeps it in the design: the sensor's turn (its Mount yaw, against
// the drone's front), and with its wiring how many times the real rate it reads (flowScale) and whether mirrored
// (flowMirror). drone.dnc takes all three to dfb_pi, which puts every reading right with them (boards.js
// navConfigBlob), so nothing in the sensor's own program has to change. Only over the drone link: the simulator's
// sensor is where the design says it is, and reads true.
//
// The angle is against the front the flight program flies by. A program with its own calibration (levelZ, levelX) may
// not agree with the IMU's mount in the design (which the gauge uses): then that's settled first, in one press.

const fcal = { id: null, on: false, run: 0, polls: [], res: null, msg: '', tone: '', applied: false };
const FCAL_TIME = LL_DEFAULTS.settings.calibration.flow.giveUp;        // given up after [s]
const FCAL_AXES = LL_DEFAULTS.settings.calibration.flow.apart;         // the design's mount and the program's calibration further apart than this disagree [°]
const fcalNote = (msg, tone = '') => { fcal.msg = msg; fcal.tone = tone; renderFlowCal(); };
const fcalPart = () => sensorsOf('flow').find(c => c.id === fcal.id) || null;

// A line to the Pi, and the first answer that matches, or null after ms
async function fcalAsk(line, re, ms = 3000) {
  const n0 = DL.saidN; if (!dlCommand(line)) return null;
  const t0 = performance.now();
  while (performance.now() - t0 < ms) {
    await new Promise(r => setTimeout(r, 50));
    const k = Math.min(DL.said.length, DL.saidN - n0), m = DL.said.slice(DL.said.length - k).find(s => re.test(s));
    if (m) return m;
  }
  return null;
}
const fcalProgramMount = () => Calibration.programMount((droneOn() && DL.prog ? DL.prog.snap : softwareOf()?.project)?.constants);
// The mounts disagree: by how much [°], or 0
function fcalApart() {
  const imu = scalImu(), P = imu && fcalProgramMount(); if (!P) return 0;
  const a = Calibration.between(knownMount(imu), P); return a > FCAL_AXES ? a : 0;
}
// Why it can't start now, or ''
function fcalWhyNot() {
  if (!droneOn()) return 'Connect to the drone first (top right): it needs the real flow sensor and gyro.';
  if (cardDroneRunning()) return 'The drone\'s program is running: press Stop motors first, props off.';
  const imu = scalImu(); if (!imu) return 'This design has no IMU.';
  if (fcalApart()) return '';                         // (said with its button)
  if (dlAsleep()) return '';                          // (Start wakes it, and looks again)
  const f = DL.rt && DL.rt.tel; if (!f || f.length < DL_T.S + 7) return 'Waiting for the drone\'s gyro.';
  const t = Calibration.tilt(knownMount(imu), Array.from(f.subarray(DL_T.S + 4, DL_T.S + 7)));
  if (t == null) return 'The IMU isn\'t reading.';
  if (t > 120) return 'By the IMU\'s mount in the design, the drone is upside down. If it isn\'t, do step 1 first.';
  if (t > 25) return `Hold it level to start: by the IMU's mount in the design it leans ${t.toFixed(0)}° now. If it is level, do step 1 first.`;
  return '';
}
function fcalUseProgramMount() {
  const c = scalImu(), P = fcalProgramMount(); if (!c || !P) return;
  calSetMount(P, null, true);
  fcalNote('The IMU\'s mount in the design is the flight program\'s calibration now: the gauge and the simulated drone follow it too.', 'ok');
}

async function fcalStart() {
  if (fcal.on || CAL.busy) return;
  if (droneOn() && !await dlAwake()) { fcalNote('The ESP32 doesn\'t wake: is it powered?', 'bad'); return; }
  if (fcal.on) return;   // (pressed twice while it woke)
  const why = fcalWhyNot(); if (why || fcalApart()) { fcalNote(why, 'bad'); return; }
  const run = ++fcal.run; Object.assign(fcal, { on: true, polls: [], res: null, applied: false }); fcalNote('Starting…');
  const live = () => fcal.on && fcal.run === run;
  const end = (msg, tone) => { if (fcal.run !== run) return; fcal.on = false; if (droneOn()) dlCommand('flowcal stop'); fcalNote(msg, tone); };
  const said = await fcalAsk(FlowCal.startLine(knownMount(scalImu())), /^flowcal/); if (!live()) return;
  if (!said) return end('No answer from the drone\'s Pi: is the link up?', 'bad');
  if (!/collecting/.test(said)) return end('The Pi\'s program is too old for this: update it (sh tools/deploy_pi.sh USER@HOST from this project), then try again.', 'bad');
  const t0 = performance.now(); let missed = 0, j = null;
  while (live()) {
    if (!droneOn()) return end('The link to the drone went.', 'bad');
    if (cardDroneRunning()) return end('Stopped: the drone\'s program was started.', 'bad');
    const d = FlowCal.parse(await fcalAsk('flowcal data', /^flowcal data:/, 1500)); if (!live()) return;
    if (!d) { if (++missed >= 4) return end('The drone\'s Pi stopped answering.', 'bad'); continue; }
    missed = 0;
    if (!d.on || !d.mounted) return end('The Pi started again in between: start over.', 'bad');
    fcal.polls.push(d); if (fcal.polls.length > 20) fcal.polls.shift();
    j = FlowCal.judge(fcal.polls);
    if (j.done) { fcal.res = FlowCal.result(d, computers().wiring?.parts?.[fcal.id]?.flowScale || 1); return end(j.say, 'ok'); }
    const t = (performance.now() - t0) / 1000;
    if (d.age < 0 && t > 4) return end('The Pi hears nothing from the flow sensor. ' + ((sensorDrivers(fcalPart())[partWiring(fcalPart()).driver] || {}).check || 'Is it wired and powered?'), 'bad');
    if (t > FCAL_TIME) return end(`Not measured in ${FCAL_TIME} s. ${j.say}`, 'bad');
    fcalNote(j.say, j.tone);
    await new Promise(r => setTimeout(r, 250));
  }
}
function fcalStop() { if (!fcal.on) return; fcal.on = false; fcal.run++; if (droneOn()) dlCommand('flowcal stop'); fcalNote('Stopped.'); }
function fcalApply() {
  const c = fcalPart(), r = fcal.res; if (!c || !r) return;
  // the part's mount, so that its pose on the drone times the mount is the measured turn, looking straight down
  c.mount = eulerFromR(m3m(m3T(poseOf(c, restAngle).R), eulerR(0, 0, r.turn))).map(x => +x.toFixed(2) || 0); c.known = true;
  edited(c, 'mount');
  editWiring(w => { w.parts[c.id] = { ...w.parts[c.id], flowScale: r.scale, flowMirror: r.mirror, turnAt: Date.now() }; }, c.id);
  fcal.applied = true; fcalNote('Saved in the design: the simulated drone\'s flow sensor sits so too. Upload puts it on the drone.', 'ok');
}
function renderFlowCal() {
  const box = $('#flowCal'); if (!box) return;
  const c = calFlow(); fcal.id = c ? c.id : null;
  if (!c) { box.textContent = ''; box.append(el('p', { class: 'hint', text: 'This design has no optical flow sensor with a real device (Sensors → Optical flow, Device / driver).' })); return; }
  const focus = document.activeElement && box.contains(document.activeElement) ? document.activeElement.dataset.focusKey : null;
  const r = fcal.res, apart = fcal.on ? 0 : fcalApart(), why = fcal.on || CAL.busy ? '' : fcalWhyNot();
  box.textContent = '';
  box.append(el('p', { class: 'hint', text: `Measures how the optical flow sensor (${c.name}) is turned against the drone\'s front, and whether it reads mirrored or to another scale, from the gyro. Props off. Hold the drone level over a patterned floor in good light, half a metre up or more, then tilt it by hand: nose up and down, then side to side, the sensor staying over one spot. Not on a rope: a swing also carries the sensor along, which it can\'t tell from a turn.` }));
  if (apart) box.append(el('p', { class: 'ui-status warn', text: `The flight program's own calibration (Set level, Set nose up) and the IMU's mount in the design are ${apart.toFixed(0)}° apart. The program flies by its own, so the flow has to be measured against that one.` }),
    el('div', { class: 'design-tools' }, UI.button({ class: 'btn sm primary', type: 'button', 'data-focus-key': 'fcal-mount', text: 'Use the program\'s calibration', title: 'Sets the IMU\'s mount in the design to it (undo takes it back)', onclick: fcalUseProgramMount })),
    el('p', { class: 'hint', text: 'If the IMU moved since, press Set level and Set nose up again first (lift the side that is the front).' }));
  else if (why) box.append(el('p', { class: 'hint warn', text: why }));
  if (fcal.on && fcal.polls.length) {
    const p = FlowCal.progress(fcal.polls[fcal.polls.length - 1]);
    const bar = (label, v) => el('label', { class: 'fcal-bar' }, el('span', { text: label }), el('progress', { max: 1, value: v, 'aria-label': label }), el('small', { text: v >= 1 ? '✓' : `${Math.floor(v * 100)}%` }));
    box.append(el('div', { class: 'fcal-bars' }, bar('Nose up and down', p.nose), bar('Side to side', p.side), bar('Readings', p.readings)));
  }
  if (fcal.msg) box.append(el('p', { class: 'ui-status' + (fcal.tone ? ' ' + (fcal.tone === 'ok' ? 'good' : fcal.tone) : ''), role: 'status', text: fcal.msg }));
  if (r) {
    const res = el('div', { class: 'scal-result' },
      el('p', { text: `The sensor is turned ${r.turn}° against the drone's front (Mount yaw; Airframe has ${c.mount.map(x => (+x).toFixed(0) + '°').join(', ')})${r.mirror ? ', and reads mirrored' : ''}.` }),
      el('p', { class: 'hint', text: `Fit ${(r.r2 * 100).toFixed(0)}%, best with the gyro taken ${Math.abs(r.lag).toFixed(0)} ms ${r.lag >= 0 ? 'later' : 'earlier'}. It reads ${r.measured.toFixed(2)}× the real rate${r.scaleChanged ? ': its readings are put right by that.' : `: as near ${r.scale === 1 ? '1' : r.scale.toFixed(2)} as tilting by hand can tell, so that is used.`}` }));
    box.append(res);
  }
  const tools = el('div', { class: 'design-tools' }, fcal.on
    ? UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'fcal-go', text: 'Stop', onclick: fcalStop })
    : UI.button({ class: 'btn sm' + (r || apart ? '' : ' primary'), type: 'button', 'data-focus-key': 'fcal-go', disabled: !!why || !!apart || !!CAL.busy || undefined, text: r ? 'Measure again' : 'Start', onclick: fcalStart }));
  if (r && !fcal.on) tools.append(UI.button({ class: 'btn sm' + (fcal.applied ? '' : ' primary'), type: 'button', 'data-focus-key': 'fcal-apply', disabled: fcal.applied || !!CAL.busy || undefined, text: 'Apply', title: 'Keep it in the design', onclick: fcalApply }));
  box.append(tools);
  if (focus) { const f = box.querySelector(`[data-focus-key="${focus}"]`); if (f && !f.disabled) f.focus(); }
}
// While it's open, what stands in the way follows the drone (connected, held level, its program stopped).
{ let seen = ''; setInterval(() => { const f = $('#flowCalFold'); if (!f || !f.open || fcal.on || CAL.busy) return; const w = `${fcalWhyNot()}|${Math.round(fcalApart())}|${droneOn()}`; if (w !== seen) { if (seen && fcal.tone === 'bad') fcal.msg = ''; seen = w; renderFlowCal(); } }, 500);   // (what went wrong before doesn't stand beside what's wrong now)
  document.addEventListener('toggle', e => { if (e.target && e.target.id === 'flowCalFold' && e.target.open) renderFlowCal(); }, true); }
