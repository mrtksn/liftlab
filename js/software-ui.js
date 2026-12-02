'use strict';
// The design's software in LiftLab's panels (software.js; docs/fc-runtime.md): in Computers, what the flight controller
// runs (the FC IDE's project, or LiftLab's flight core); in the Flight readouts, the program's state, Run and Stop, its
// knobs and the values it shows, as the FC IDE has them. (A first, small form: the FC lab overlay takes these over.)

const IDE_KEY = 'fcide.project';   // (the FC IDE keeps its project there: the same origin, the same storage)
function ideProject() { try { const p = JSON.parse(localStorage.getItem(IDE_KEY)); return p && p.files && typeof p.files.tick === 'string' ? p : null; } catch { return null; } }

// Computers: a section at the top
function softwareSection() {
  const box = UI.section({ class: 'sec', id: 'softwareSec' }, el('h2', { text: 'Flight software' }));
  const sw = softwareOf(), n = sw ? Object.keys(sw.project.files).length : 0;
  box.append(el('p', { class: 'hint', text: sw
    ? `The flight controller runs your program: ${n} function${n === 1 ? '' : 's'} (tick${n > 1 ? ', ' + Object.keys(sw.project.files).filter(k => k !== 'tick').join(', ') : ''}). The simulator runs it through the same runtime as the drone (mode=runtime): the sensors as the ESP32 gives them, its pulses through the ESCs.`
    : 'The flight controller runs LiftLab\'s flight core and the formulas below. Your own program (the FC IDE\'s project) can take its place: the simulator then flies exactly what the drone runs.' }));
  const ide = ideProject();
  const take = UI.button({ class: 'btn' + (sw ? '' : ' primary'), type: 'button', text: sw ? 'Take the IDE\'s project again' : 'Fly the IDE\'s project',
    title: ide ? 'Its project as the FC IDE has it now' : 'Open the FC IDE and write or import a project first' });
  take.disabled = !ide;
  take.addEventListener('click', () => {
    const p = ideProject(); if (!p) return;
    setSoftware({ files: p.files, panel: p.panel, constants: p.constants }, 'software');
    buildComputers();
  });
  const open = UI.button({ class: 'btn', type: 'button', text: 'Open the FC IDE' });
  open.addEventListener('click', () => window.open('fc-ide.html', '_blank'));
  const row = el('div', { class: 'design-actions' }, take, open);
  if (sw) {
    const back = UI.button({ class: 'btn', type: 'button', text: 'Back to the flight core' });
    back.addEventListener('click', () => { if (confirm('Fly LiftLab\'s flight core again instead of your program?')) { setSoftware(null, 'software'); buildComputers(); } });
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
  if (!sec) { sec = UI.section({ class: 'sec', id: 'rtPanelSec' }); host.prepend(sec); swPanelKey = ''; }
  const R = brt.rt, key = R ? R.C.panel.knobs.map(k => k.name + k.kind).join() + '|' + R.C.panel.show.join() : 'none';
  if (key !== swPanelKey) {
    swPanelKey = key; sec.textContent = '';
    const run = UI.button({ class: 'btn', type: 'button', id: 'rtRun', text: 'Run' }), stop = UI.button({ class: 'btn lab-kill', type: 'button', id: 'rtStop', text: 'Stop' });
    run.addEventListener('click', () => runtimeCtl('run')); stop.addEventListener('click', () => runtimeCtl('stop'));
    sec.append(el('h2', {}, document.createTextNode('Your program '), el('small', { id: 'rtState' })), el('p', { class: 'hint', id: 'rtWhy' }));
    if (R && R.pi) sec.append(el('p', { class: 'hint', id: 'rtPiWhy' }));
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
  const S0 = document.getElementById('rtState'); if (S0) S0.textContent = st[0];
  const W = document.getElementById('rtWhy'); if (W) W.textContent = st[1] || '';
  const ps = runtimePiState(), PW = document.getElementById('rtPiWhy');
  if (PW && ps) { const t = `The Pi's program: ${ps[0]} · ${ps[1]}`; if (PW.textContent !== t) PW.textContent = t; }
  if (R && R.pi) for (const v of sec.querySelectorAll('[data-pik]')) { const i = R.pi.L.sets.findIndex(x => x.name === v.dataset.pik), t = i >= 0 ? rtFmt(+(+R.pi.out[i]).toFixed(4)) : '–'; if (v.textContent !== t) v.textContent = t; }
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
