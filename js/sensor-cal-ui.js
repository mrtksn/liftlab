'use strict';
// The IMU's Sensor calibration (Computers → Calibration, step 1): the IMU's mount and its accelerometer's offsets and gains, from
// still poses (the maths: sensor-cal.js). Each Measure asks the flight controller for "imucal": on the real drone over
// the drone link as "esp32 imucal" (dfb_pi passes it on; the ESP32's runtime answers as a report, "esp32: imucal …"),
// in the simulator as the drone card's typed commands go (cardTextOut). It averages a second of its IMU as the chip
// reads it and answers. That wants it lying still, so on the real drone it's for the level pose; the others, held by
// hand, are averaged here from its telemetry (scalLive). Apply keeps the result in the design: the mount on the IMU part, the offsets and gains with its
// wiring (acc_bias=, acc_scale=, gyro_bias=), and in the flight program's own level (calibration-ui.js calSetMount).
// On the real drone, Upload settings puts it there.

const scal = { poses: {}, busy: '', msg: '', tone: '', applied: false };
const scalImu = () => sensorsOf('imu').find(c => c.known) || sensorsOf('imu')[0] || null;
const scalWhere = () => typeof droneOn === 'function' && droneOn() ? 'live'
  : typeof liveOn === 'function' && liveOn() ? (live.state === 'up' ? 'live' : 'down') : 'sim';
const scalResult = () => scal.poses.flat && scal.poses.nose ? SensorCal.solve(scal.poses) : null;
const scalNote = (msg, tone = '') => { scal.msg = msg; scal.tone = tone; renderSensorCal(); };

// Ask the drone for one pose: send imucal, wait for its answer (wall time: a paused simulator answers nothing).
// The pose, { error } (the drone's refusal), { why } (not sent), or null (no answer).
async function scalAsk() {
  if (typeof droneOn === 'function' && droneOn()) return scalAskDrone();
  const why = cardTextOut('imucal'); if (why) return { why };
  const n0 = gs.nmsg || 0, t0 = performance.now();
  while (performance.now() - t0 < 8000) {
    await new Promise(r => setTimeout(r, 80));
    const k = Math.min(gs.log.length, (gs.nmsg || 0) - n0);
    for (const m of gs.log.slice(0, Math.max(0, k)).reverse()) { const a = SensorCal.parseAnswer(m.text); if (a) return a; }
  }
  return null;
}
// The real drone through the drone link: the Pi takes ESP32 lines as "esp32 LINE" (a bare imucal is the old flight
// stack's, which it refuses), and the ESP32's answer comes back among what the drone said as "esp32: imucal …". The
// answer takes a second; Wi-Fi now and then loses the question or the answer, so it's asked again after 2.5.
async function scalAskDrone() {
  for (let k = 0; k < 3; k++) {
    const got = await scalSay('esp32 imucal', m => SensorCal.parseAnswer(m), 2500);
    if (got) return got;
  }
  return null;
}
// A line to the drone, and the first of its ESP32's answers that read() takes: that, { why } (not sent) or null
async function scalSay(line, read, ms) {
  const n0 = DL.saidN, t0 = performance.now();
  if (!dlCommand(line)) return { why: 'not connected to the drone' };
  while (performance.now() - t0 < ms) {
    await new Promise(r => setTimeout(r, 80));
    const k = Math.min(DL.said.length, DL.saidN - n0);
    for (const m of DL.said.slice(DL.said.length - k)) { const a = read(m.replace(/^esp32:\s*/, '')); if (a) return a; }
  }
  return null;
}
// Poses held by hand, from the drone's telemetry (sensor-cal.js hold): nothing to ask, so nothing to lose or wait for.
// K: the calibration the drone has now (its answer to "show"), to get back to what the chip reads. Checked on the level
// pose, which the drone measures itself (imucal) lying still, its gyro's offset too: not the same, and every pose is
// asked of the drone, as before.
const scalLive = { K: null, buf: [], on: false };
function scalWatch(on) {
  scalLive.on = on; scalLive.buf = []; if (typeof DL === 'undefined') return;
  DL.watch = !on ? null : f => {
    const t = f[DL_T.TIME], s = DL_T.S, B = scalLive.buf, q = { t, at: performance.now(), gyro: Array.from(f.subarray(s + 1, s + 4)), acc: Array.from(f.subarray(s + 4, s + 7)) };
    if (B.length && t < B[B.length - 1].t) B.length = 0;      // (the ESP32 started again)
    if ((!B.length || t > B[B.length - 1].t) && Math.hypot(...q.acc) > 1) B.push(q);
    while (B.length && t - B[0].t > 4) B.shift();
  };
}
async function scalLiveStart() {
  scalWatch(true); scalLive.K = null;
  for (let k = 0; k < 3 && !scalLive.K; k++) {
    let all = ''; const K = await scalSay('esp32 show', m => { all += m + '\n'; return SensorCal.parseShow(all); }, 1500);
    if (K && K.why) return; scalLive.K = K;
  }
}
// The level pose as the drone measured it against the telemetry of the same moment: they must say the same
function scalLiveCheck(a) {
  if (!scalLive.K) return;
  const h = SensorCal.hold(scalLive.buf);
  if (!h.acc || SensorCal.raw(h.acc, scalLive.K).some((x, i) => Math.abs(x - a.acc[i]) > 0.1)) scalLive.K = null;
}
// The pose now, of what came after since (performance.now()): { acc, ready, steady, span }, or null: nothing comes
function scalLivePose(since) {
  const B = scalLive.buf; if (performance.now() - Math.max(since, B.length ? B[B.length - 1].at : 0) > 3000) return null;
  const h = SensorCal.hold(B.filter(q => q.at >= since)); if (h.acc) h.acc = SensorCal.raw(h.acc, scalLive.K);
  return h;
}
const scalByHand = id => id !== 'flat' && !!scalLive.K && scalWhere() === 'live';
async function scalMeasure(id) {
  if (scal.busy) return;
  scal.busy = id; scal.applied = false; scalNote('Measuring: keep it there…');
  const drone = typeof droneOn === 'function' && droneOn(); let a = null;
  if (drone) {
    if (id === 'flat' || !scalLive.K) await scalLiveStart(); else scalWatch(true);
    if (scalByHand(id)) {
      const t0 = performance.now(); let h;
      do { await new Promise(r => setTimeout(r, 120)); h = scalLivePose(t0); } while (h && !h.ready && performance.now() - t0 < 10000);
      a = h && (h.ready ? { acc: h.acc, gyro: null } : { error: 'it moves too much: hold it as still as you can, a little sway is fine' });
    } else { a = await scalAsk(); if (id === 'flat' && a && a.acc) scalLiveCheck(a); }
    scalWatch(false);
  } else a = await scalAsk();
  scal.busy = '';
  if (!a) { scalNote(scalWhere() === 'sim' ? 'No answer: is the simulation running (not paused)?' : 'No answer from the drone: is the link up (Ground → Connect to drone), and the drone powered?', 'bad'); return; }
  if (a.why) { scalNote(a.why, 'bad'); return; }
  if (a.error) { scalNote(`${SensorCal.POSES.find(p => p.id === id).label}: ${a.error}`, 'bad'); return; }
  scal.poses[id] = a;
  const next = SensorCal.POSES.find(p => !scal.poses[p.id]);
  scalNote(next ? `Measured. Next: ${next.label}.` : 'All poses measured.', '');
}
function scalApply() {
  const r = scalResult(), c = scalImu();
  if (!r || r.error || !c) return;
  const k = { accBias: r.bias.map(x => +x.toFixed(5)), accScale: r.scale.map(x => +x.toFixed(5)), gyroBias: r.gyro.map(x => +x.toFixed(6)), fitted: r.fitted, at: Date.now() };
  const said = calSetMount(r.mount, k);           // (the design, its flight program, the drone's: calibration-ui.js)
  scal.applied = true;
  scalNote(`Saved in the design${said ? ', ' + said : ''}: which way the IMU sits, its offsets and gains. The simulated drone has it now${scalWhere() === 'live' ? '; Upload settings puts it on the drone (its ESP32 restarts)' : '; connected, Upload settings puts it on the drone'}.`, 'ok');
}
// Upload settings (the drone card's: cardUploadStart), with how it goes here too: the card's progress line while it
// runs, then how it ended. One at a time: the buttons wait while it runs.
const scalUploading = () => CAL.busy || (typeof cardUp !== 'undefined' && cardUp.on);
async function scalUpload() {
  if (scalUploading()) return;
  const r = await calUpload(t => { scalNote(t); scalGSync(); });
  scalNote((r.ok ? '✓ ' : '') + r.text, r.ok ? 'ok' : 'bad'); scalGSync();
}
// The guide's card shows the section's message while it's done (after Apply, during and after the upload).
function scalGSync() { if (typeof scalG !== 'undefined' && scalG.done) { scalG.msg = scal.msg; scalG.tone = scal.tone; scalGRender(); } }

function renderSensorCal() {
  const box = $('#sensorCal'); if (!box) return;
  const c = scalImu(), where = scalWhere(), r = scalResult();
  const n = SensorCal.POSES.filter(p => scal.poses[p.id]).length;
  if (n && !scal.applied) setText($('#sensorCalSum'), `${n} of ${SensorCal.POSES.length} poses`);
  const focus = document.activeElement && box.contains(document.activeElement) ? document.activeElement.dataset.focusKey : null;
  box.textContent = '';
  box.append(el('p', { class: 'hint', text: 'Measures which way the IMU board really sits (its mount, the heading too) and its accelerometer\'s offset and gain on every axis, from a few poses. Props off. The level ones on a table; hold the others by hand, a little sway is fine.' }));
  if (!c) { box.append(el('p', { class: 'hint warn', text: 'This design has no IMU (add one in Airframe).' })); return; }
  box.append(el('p', { class: 'hint' + (where === 'down' ? ' warn' : ''), text: where === 'live' ? 'Connected to the real drone: the poses are its IMU\'s.' : where === 'down' ? 'Not connected to the drone yet (Ground tab).' : 'In the simulator the drone sits level on the ground, so only the level poses can be measured here. Connect to the real drone (Ground → Connect to drone) to calibrate it.' }));
  const guiding = typeof scalG !== 'undefined' && scalG.on;
  box.append(el('div', { class: 'design-tools' }, guiding
    ? UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'scal-guide', text: 'Stop the guide', onclick: scalGStop })
    : UI.button({ class: 'btn sm primary', type: 'button', 'data-focus-key': 'scal-guide', disabled: !!scal.busy || where === 'down' || undefined, text: 'Guided calibration',
      title: 'The 3D view shows each pose; the drone is asked as you go, and each pose is taken once it\'s right and still', onclick: scalGuideStart })),
    el('p', { class: 'hint', text: guiding ? 'Guiding: follow the drone in the 3D view.' : 'Or measure the poses one by one:' }));
  const list = el('ol', { class: 'scal-poses' });
  for (const p of SensorCal.POSES) {
    const got = scal.poses[p.id], busy = scal.busy === p.id;
    const g = got ? Math.hypot(...got.acc) / G : 0;
    const btn = UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'scal-' + p.id, disabled: !!scal.busy || where === 'down' || undefined,
      text: busy ? 'Measuring…' : guiding && SensorCal.POSES[scalG.i] === p ? 'Guiding…' : got ? 'Again' : 'Measure', onclick: () => scalMeasure(p.id) });
    list.append(el('li', { class: 'scal-pose' + (got ? ' is-done' : '') },
      el('div', { class: 'scal-pose-h' }, el('b', { text: p.label }), el('small', { text: p.need ? 'needed' : p.id === 'again' ? 'checks the others' : 'for the offsets and gains' }), btn),
      el('p', { class: 'hint', text: p.how }),
      got ? el('p', { class: 'hint scal-got', text: `✓ reads ${g.toFixed(3)} g` }) : null));
  }
  box.append(list);
  if (scal.msg) box.append(el('p', { class: 'ui-status' + (scal.tone ? ' ' + scal.tone : ''), role: 'status', text: scal.msg }));
  if (r) {
    const res = el('div', { class: 'scal-result' });
    if (r.error) res.append(el('p', { class: 'ui-status warn', text: r.error }));
    else {
      const mount = eulerFromR(m3m(m3T(poseOf(c, restAngle).R), r.mount)), f = (a, m, d) => a.map(x => (x * m).toFixed(d)).join(', ');
      res.append(
        el('p', { text: `Mount: roll ${mount[0].toFixed(1)}°, pitch ${mount[1].toFixed(1)}°, yaw ${mount[2].toFixed(1)}° (Airframe has ${c.mount.map(x => (+x).toFixed(1) + '°').join(', ')}).` }),
        el('p', { text: `Accelerometer: offsets ${f(r.bias, 1000 / G, 0)} mg, gains ${f(r.scale, 1, 4)}${r.fitted ? '' : ' (one gain for all three)'}. Gyro offset ${f(r.gyro, R2D, 2)} °/s.` }),
        el('p', { class: 'hint', text: `After it, the poses read 1 g within ${(Math.abs(r.worst.err) * 100).toFixed(2)}% (${r.worst.label} the furthest).${r.note ? ' ' + r.note : ''}` }));
      if (!r.ok) res.append(el('p', { class: 'ui-status warn', text: `${r.worst.label} reads ${(r.worst.err * 100).toFixed(1)}% off 1 g: it moved, or the poses disagree. Measure it again.` }));
    }
    box.append(res);
  }
  const tools = el('div', { class: 'design-tools' },
    UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'scal-apply', disabled: !r || !!r.error || !r.ok || scal.applied || undefined, text: 'Apply', title: 'Keep the mount, offsets and gains in the design', onclick: scalApply }),
    UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'scal-clear', disabled: !n || !!scal.busy || undefined, text: 'Start over', onclick: () => { scal.poses = {}; scal.applied = false; scalNote(''); if (typeof scalG !== 'undefined' && scalG.done) { scalG.done = false; scalGRender(); } } }));
  if (scal.applied && where === 'live' && typeof cardRadioPi === 'function' && cardRadioPi()) tools.append(UI.button({ class: 'btn sm', type: 'button', 'data-focus-key': 'scal-upload', disabled: scalUploading() || undefined, text: scalUploading() ? 'Uploading…' : 'Upload settings', onclick: scalUpload }));
  box.append(tools);
  if (focus) { const f = box.querySelector(`[data-focus-key="${focus}"]`); if (f && !f.disabled) f.focus(); }
}
// While it's open: the connection's note and buttons follow the link (connected, lost, the simulator).
{ let seen = ''; setInterval(() => { const f = $('#sensorCalFold'); if (!f || !f.open) return; const w = scalWhere() + (scal.busy ? 1 : 0); if (w !== seen) { seen = w; renderSensorCal(); } }, 1000);
  document.addEventListener('toggle', e => { if (e.target && e.target.id === 'sensorCalFold' && e.target.open) renderSensorCal(); }, true); }
