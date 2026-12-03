'use strict';
// The design's software in LiftLab's panels (software.js; docs/fc-runtime.md): in its own tab, the program at a glance
// and the way into the FC lab; in the Flight readouts, the program's state, Run and Stop, its knobs and the values
// it shows, as the FC lab has them.

// The FC lab tab: the design's program at a glance (its functions, what it takes of the ESP32, its panel) and the
// way into the full lab (fc-lab-host.js's overlay)
const SW_TAB = { of: undefined, drone: '' };
// A function file's head: its parameters, its first comment, its length, where it ends up called from
function swFnInfo(name, src, files) {
  const sig = (src.match(new RegExp(`function\\s+${name}\\s*\\(([^)]*)\\)`)) || [])[1];
  const lines = src.split('\n'), first = lines.findIndex(l => /^\s*\/\//.test(l));
  const about = first < 0 ? '' : lines.slice(first).filter((l, i, a) => a.slice(0, i + 1).every(x => /^\s*\/\//.test(x))).map(l => l.replace(/^\s*\/\/\s?/, '')).join(' ').trim();
  const callers = Object.keys(files).filter(k => k !== name && new RegExp(`\\b${name}\\s*\\(`).test(files[k].replace(/\/\/.*$/gm, '')));
  return { sig: sig == null ? null : sig.split(',').map(x => x.trim()).filter(Boolean), about, lines: lines.length, callers };
}
function swMeter(label, used, max, unit, why) {
  const f = used / max, tone = f > 1 ? 'bad' : f > 0.85 ? 'warn' : 'good';
  return el('div', { class: 'sw-meter', 'data-tone': tone, title: why },
    el('span', { class: 'sw-meter-name', text: label }),
    el('span', { class: 'sw-meter-val', text: `${used.toLocaleString()} / ${max.toLocaleString()} ${unit}` }),
    el('span', { class: 'sw-meter-bar', 'aria-hidden': 'true' }, el('i', { style: `width:${Math.min(100, f * 100).toFixed(1)}%` })));
}
function renderSoftwareTab(force) {
  const pane = document.getElementById('paneSw'); if (!pane || (pane.hidden && !force)) return;
  const sw = softwareOf();
  if (!force && sw === SW_TAB.of) return;
  SW_TAB.of = sw; SW_TAB.drone = ''; pane.textContent = '';
  const open = UI.button({ class: 'btn primary', type: 'button', id: 'swOpenLab', text: sw ? 'Open the FC lab' : 'Write one in the FC lab', title: 'Edit the program, run it on the bench, in the simulator or on the drone (full screen)', onclick: () => openFcLab() });
  const row = el('div', { class: 'design-actions' }, open);
  if (sw) {
    const back = UI.button({ class: 'btn', type: 'button', text: 'Remove the program', title: 'The design without a program of its own: LiftLab\'s flight core flies it again' });
    back.addEventListener('click', () => { if (confirm('Remove the design\'s program? LiftLab\'s flight core flies it again (Undo brings the program back).')) setSoftware(null, 'software'); });
    row.append(back);
  }
  const head = UI.section({ class: 'sec', id: 'swProgSec' }, el('h2', {}, document.createTextNode('Program '), el('small', { id: 'swProgState' })));
  head.append(el('p', { class: 'hint', text: sw
    ? 'What the flight controller runs, the same in the simulator as on the drone\'s ESP32.'
    : 'This design has no program of its own: LiftLab\'s flight core flies it in the simulator.' }), row, el('p', { class: 'hint steady', id: 'swDrone', hidden: true }));
  pane.append(head);
  if (!sw) return;
  const files = sw.project.files, C = rtCompile(sw.project);
  // What it takes of the ESP32 (and of the Pi)
  const use = UI.section({ class: 'sec', id: 'swUseSec' }, el('h2', {}, document.createTextNode('Usage')));
  if (C.errors.length) {
    setText(head.querySelector('#swProgState'), 'doesn\'t compile');
    const ul = el('ul', { class: 'sw-errors' });
    for (const e of C.errors) ul.append(el('li', {}, UI.button({ class: 'sw-errat', type: 'button', text: `${e.file}${e.line ? ':' + e.line : ''}`, onclick: () => openFcLab({ file: e.file, line: e.line }) }), document.createTextNode(' ' + e.reason)));
    use.append(ul);
  } else {
    const im = rtImage(C), P = C.P;
    setText(head.querySelector('#swProgState'), `${Object.keys(files).length} function${Object.keys(files).length === 1 ? '' : 's'} · ${(im.bytes / 1024).toFixed(1)} KB`);
    use.append(el('div', { class: 'sw-meters' },
      swMeter('Image', im.bytes, RT_IMG_MAX, 'bytes', 'What goes to the ESP32: the steps, the constants and the self-test'),
      swMeter('Steps', P.code.length, RT_CODE_MAX, 'words', 'The program\'s code (a function called in many places is copied into each)'),
      swMeter('Memory', P.arenaSize, RT_ARENA_MAX, 'numbers', 'Its memory: st, the inputs, the lists and working space')),
      el('dl', { class: 'program-metrics' },
        el('dt', { text: 'Longest tick' }), el('dd', { text: `${P.fns.tick.maxSteps} steps`, title: 'The most steps one call of tick can take' }),
        el('dt', { text: 'Self-tests' }), el('dd', { text: String(im.tests) }),
        el('dt', { text: 'Debug marks' }), el('dd', { text: String((C.sites || []).length), title: 'log() and trace() calls: the drone sends what they say' })));
    if (C.pi) {
      const pm = rtPiImage(C), Q = C.pi.P;
      use.append(el('h3', { text: 'The Pi\'s program' }), el('div', { class: 'sw-meters' },
        swMeter('Image', pm.bytes, RT_PI_IMG_MAX, 'bytes'), swMeter('Steps', Q.code.length, RT_PI_CODE_MAX, 'words'), swMeter('Memory', Q.arenaSize, RT_PI_ARENA_MAX, 'numbers')));
    }
  }
  pane.append(use);
  // The functions
  const fns = UI.section({ class: 'sec', id: 'swFnSec' }, el('h2', {}, document.createTextNode('Functions '), el('small', { text: String(Object.keys(files).length) })));
  const list = el('ul', { class: 'sw-fns' });
  const order = ['tick', 'pi'].filter(k => files[k] != null).concat(Object.keys(files).filter(k => k !== 'tick' && k !== 'pi').sort());
  for (const name of order) {
    const f = swFnInfo(name, files[name], files);
    const role = name === 'tick' ? 'the ESP32 runs it every loop' : name === 'pi' ? 'the Pi runs it' : f.callers.length ? 'called by ' + f.callers.join(', ') : 'not called';
    list.append(el('li', {},
      UI.button({ class: 'sw-fn', type: 'button', title: `Open ${name} in the FC lab`, onclick: () => openFcLab({ file: name }) },
        el('code', { class: 'sw-fn-sig', text: `${name}(${f.sig ? f.sig.join(', ') : '…'})` }),
        el('span', { class: 'sw-fn-meta', 'data-unused': String(role === 'not called'), text: `${f.lines} lines · ${role}` }),
        ...(f.about ? [el('span', { class: 'sw-fn-about', text: f.about })] : []))));
  }
  fns.append(list); pane.append(fns);
  // The panel: the knobs it takes, the values it shows
  if (C.panel) {
    const pan = UI.section({ class: 'sec', id: 'swPanelSec' }, el('h2', {}, document.createTextNode('Panel')));
    const range = k => k.kind === 'slider' || k.kind === 'pi' ? `${rtFmt(k.min)} … ${rtFmt(k.max)}, ${rtFmt(k.value)}` : k.kind;
    const kt = el('table', { class: 'sw-knobs' }, el('thead', {}, el('tr', {}, el('th', { text: 'Knob' }), el('th', { text: 'Range, start' }), el('th', { text: 'Held by' }))));
    const tb = el('tbody'); kt.append(tb);
    for (const k of C.panel.knobs) tb.append(el('tr', {}, el('td', {}, el('code', { text: k.name }), ...(k.label !== k.name ? [document.createTextNode(' ' + k.label)] : [])), el('td', { text: range(k) }),
      el('td', { text: k.kind === 'pi' ? 'the Pi' : k.stick ? 'stick: ' + k.stick : k.test ? 'motor test' : 'the panel' })));
    if (C.panel.knobs.length) pan.append(kt); else pan.append(el('p', { class: 'hint', text: 'No knobs.' }));
    const shown = C.panel.show.concat((C.panel.pi?.show || []).map(n => 'pi.' + n));
    pan.append(el('h3', { text: 'Shown' }), shown.length ? el('p', { class: 'sw-shown' }, ...shown.map(n => el('code', { text: n }))) : el('p', { class: 'hint', text: 'Nothing.' }));
    pane.append(pan);
  }
}
// What the drone runs, when one is linked (cheap: the tab's one line)
function swDroneLine() {
  const p = document.getElementById('swDrone'); if (!p || document.getElementById('paneSw').hidden) return;
  const t = typeof droneOn === 'function' && droneOn() && softwareOf() ? 'The drone: ' + dlProgLine()[1] : '';
  if (t !== SW_TAB.drone) { SW_TAB.drone = t; p.textContent = t; p.hidden = !t; }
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
setInterval(() => { try { softwarePanel(); renderSoftwareTab(); swDroneLine(); } catch (e) { console.error(e); } }, 200);
