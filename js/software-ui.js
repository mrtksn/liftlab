'use strict';
// The design's software in LiftLab's panels (software.js; docs/fc-runtime.md): in Computers, what the flight controller
// runs and the way into the FC lab; in the Flight readouts, the program's state, Run and Stop, its knobs and the values
// it shows, as the FC lab has them.

// Computers: what the flight controller runs, under the tools (whose FC lab button opens fc-lab-host.js's overlay)
function softwareSection() {
  const box = UI.section({ class: 'sec', id: 'softwareSec' }, el('h2', {}, document.createTextNode('Flight software '), el('small', { id: 'softwareState' })));
  const sw = softwareOf(), names = sw ? Object.keys(sw.project.files) : [];
  box.append(el('p', { class: 'hint', text: sw
    ? `The flight controller runs the design's program: ${names.length} function${names.length === 1 ? '' : 's'} (${names.join(', ')}). The simulator runs it through the same runtime as the drone's ESP32: the sensors as the ESP32 gives them, its pulses through the ESCs. Edit it, try it on the bench, save it to the design or send it to the drone in the FC lab.`
    : 'This design has no program of its own yet: LiftLab\'s flight core flies it in the simulator. Write one in the FC lab and save it to the design: the simulator then flies exactly what the drone runs.' }));
  const row = el('div', { class: 'design-actions' }, UI.button({ class: 'btn' + (sw ? '' : ' primary'), type: 'button', text: sw ? 'Edit it in the FC lab' : 'Write one in the FC lab', title: 'The design\'s program: edit it, run it on the bench, in the simulator or on the drone (full screen)', onclick: () => openFcLab() }));
  if (sw) {
    const back = UI.button({ class: 'btn', type: 'button', text: 'Remove the program', title: 'The design without a program of its own: LiftLab\'s flight core flies it again' });
    back.addEventListener('click', () => { if (confirm('Remove the design\'s program? LiftLab\'s flight core flies it again (Undo brings the program back).')) { setSoftware(null, 'software'); buildComputers(); } });
    row.append(back);
  }
  box.append(row);
  return box;
}

// The Flight readouts: the program's panel
let swPanelKey = '';
function softwarePanel() {
  const host = document.getElementById('rpane-flight'); if (!host) return;
  let sec = document.getElementById('rtPanelSec');
  if (!runtimeOn()) { if (sec) sec.remove(); swPanelKey = ''; return; }
  if (!sec) { sec = UI.section({ class: 'sec', id: 'rtPanelSec' }); const st = document.getElementById('statusSec'); if (st?.parentElement === host) st.after(sec); else host.prepend(sec); swPanelKey = ''; }
  const R = rtNow(), key = R ? R.C.panel.knobs.map(k => k.name + k.kind).join() + '|' + R.C.panel.show.join() + (R.drone ? '|drone' : '') : 'none';
  if (key !== swPanelKey) {
    swPanelKey = key; sec.textContent = '';
    const run = UI.button({ class: 'btn', type: 'button', id: 'rtRun', text: 'Run' }), stop = UI.button({ class: 'btn lab-kill', type: 'button', id: 'rtStop', text: 'Stop' });
    run.addEventListener('click', () => runtimeCtl('run')); stop.addEventListener('click', () => runtimeCtl('stop'));
    sec.append(el('h2', {}, document.createTextNode(R && R.drone ? 'Your program · on the drone ' : 'Your program '), el('small', { id: 'rtState' })), el('p', { class: 'hint steady', id: 'rtWhy' }));
    if (R && R.drone) { const send = UI.button({ class: 'btn', type: 'button', id: 'rtSendDrone', text: 'Send the design\'s program' }); send.addEventListener('click', dlSendDesign); sec.append(el('p', { class: 'hint steady', id: 'rtDroneProg' }), el('div', { class: 'design-actions' }, send)); }
    if (R && R.pi) sec.append(el('p', { class: 'hint steady', id: 'rtPiWhy' }));
    sec.append(el('div', { class: 'design-actions' }, run, stop));
    if (R) {
      const knobs = el('div', { class: 'rt-knobs' });
      for (const k of R.C.panel.knobs) {
        const val = el('span', { class: 'rt-v' });
        let ctl;
        if (k.kind === 'pi') { ctl = el('span', { class: 'hint', text: 'the Pi sets it' }); val.dataset.pik = k.name; knobs.append(el('label', { class: 'rt-knob' }, el('span', { text: k.label }), ctl, val)); continue; }
        if (k.kind === 'slider') {
          ctl = el('input', { type: 'range', min: k.min, max: k.max, step: k.step, value: R.knobs[k.name] ?? k.value, 'aria-label': k.label });
          const show = () => { val.textContent = (+ctl.value).toFixed(2); };
          ctl.addEventListener('input', () => { runtimeKnob(k.name, +ctl.value); show(); }); show();
        } else if (k.kind === 'switch') {
          ctl = UI.button({ class: 'btn sm', type: 'button', text: R.knobs[k.name] ? 'On' : 'Off' });
          ctl.addEventListener('click', () => { const on = R.knobs[k.name] ? 0 : 1; runtimeKnob(k.name, on); ctl.textContent = on ? 'On' : 'Off'; ctl.setAttribute('aria-pressed', String(!!on)); });
        } else { ctl = UI.button({ class: 'btn sm', type: 'button', text: 'Press' }); ctl.addEventListener('click', () => runtimeKnob(k.name, 1)); }
        ctl.dataset.knob = k.name; ctl.dataset.kind = k.kind;
        knobs.append(el('label', { class: 'rt-knob' }, el('span', { text: k.label }), ctl, val));
      }
      sec.append(knobs, el('dl', { class: 'rt-show', id: 'rtShow' }), el('pre', { class: 'rt-log', id: 'rtLog' }));
    }
  }
  const st = runtimeState() || ['–', ''];
  const S0 = document.getElementById('rtState'); if (S0) setText(S0, st[0]);
  const W = document.getElementById('rtWhy'); if (W) setText(W, st[1] || '');
  const ps = runtimePiState(), PW = document.getElementById('rtPiWhy');
  if (PW && ps) { const t = `The Pi's program: ${ps[0]} · ${ps[1]}`; if (PW.textContent !== t) PW.textContent = t; }
  if (R && R.pi) for (const v of sec.querySelectorAll('[data-pik]')) { const i = R.pi.L.sets.findIndex(x => x.name === v.dataset.pik), t = i >= 0 ? rtFmt(+(+R.pi.out[i]).toFixed(4)) : '–'; if (v.textContent !== t) v.textContent = t; }
  const dp = document.getElementById('rtDroneProg');
  if (dp && R && R.drone) { const pr = dlProgLine(); setText(dp, pr[1]); const b = document.getElementById('rtSendDrone'); b.classList.toggle('primary', pr[0] === false); b.disabled = !!(DL.U && !DL.U.done); }
  const runB = document.getElementById('rtRun'); if (runB) runB.disabled = !R || !(['Ready', 'Halted', 'Error'].includes(st[0]) || (ps && ['Ready', 'Halted', 'Error'].includes(ps[0])));
  // the knobs as they are (something else may set them: a preset, a test, the page's pilot)
  if (R) for (const ctl of sec.querySelectorAll('[data-knob]')) {
    const v = R.knobs[ctl.dataset.knob];
    if (ctl.dataset.kind === 'switch') { const t = v ? 'On' : 'Off'; if (ctl.textContent !== t) { ctl.textContent = t; ctl.setAttribute('aria-pressed', String(!!v)); } }
    else if (ctl.dataset.kind === 'slider' && document.activeElement !== ctl && v !== undefined && +ctl.value !== +v) { ctl.value = v; ctl.nextElementSibling.textContent = (+v).toFixed(2); }
  }
  if (R && R.tel) {
    const f = R.tel, nOut = f[9] | 0, nShow = f[10] | 0, base = 11 + 21 + nOut, D = document.getElementById('rtShow');
    if (D) {
      const pn = R.pi ? R.C.panel.pi.show : [], names = R.C.panel.show.concat(pn.map(n => 'pi.' + n));
      if (D.childElementCount !== names.length * 2) { D.textContent = ''; for (const n of names) D.append(el('dt', { text: n }), el('dd')); }
      const nf = R.C.panel.show.length;
      names.forEach((n, i) => { const dd = D.children[2 * i + 1]; const t = i < nf ? (i < nShow ? rtFmt(f[base + i]) : '–') : (R.pi.show[i - nf] != null ? rtFmt(R.pi.show[i - nf]) : '–'); if (dd.textContent !== t) dd.textContent = t; });
    }
    const L = document.getElementById('rtLog');
    if (L) { const t = R.logs.slice(-6).map(l => `#${l.step} ${l.file}: ${l.text}`).join('\n'); if (L.textContent !== t) L.textContent = t; }
  }
}
setInterval(() => { try { softwarePanel(); } catch (e) { console.error(e); } }, 200);
