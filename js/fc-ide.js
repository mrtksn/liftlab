// FC lab (fc-ide.html): write the flight program as a project of functions, run it on the bench (a simulated drone in
// this page, js/fc-bench.js) or send it to the ESP32's runtime (through runner/ground/wifi_bridge.py's /lab and
// dfb_pi's lab port: runner/pi/lab_tap.h), and see what it does: its log() lines, the calls of any loop with their
// inputs and results, the values it shows, the outputs it sends, the sensors it gets. docs/fc-runtime.md.
'use strict';
(() => {
const $ = id => document.getElementById(id);
const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'class') e.className = v; else if (k === 'text') e.textContent = v;
    else if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (v != null && v !== false) e.setAttribute(k, v === true ? '' : v);
  }
  for (const c of kids) if (c != null) e.append(c);
  return e;
};
// Inside LiftLab (its FC lab overlay): the design's program is the project, and LiftLab's simulator a place it runs.
const LL = (() => { try { const p = window.parent; return p !== window && p.liftlabLab ? p.liftlabLab : null; } catch { return null; } })();
// Keep the draft and editor position with the drone, even across a page reload.
const owner=LL?.selectedId?.();
const draftScope=owner?'fcide.ll.'+owner+'.':'fcide.ll.';
const SK = k => (LL && ['project', 'file', 'bp', 'target', 'base', 'name'].includes(k) ? draftScope : 'fcide.') + k;   // (the drone's last program, 'sent', is one for both)
const store = { get: (k, d) => { try { const v = localStorage.getItem(SK(k)); return v == null ? d : JSON.parse(v); } catch { return d; } },
                set: (k, v) => { try { localStorage.setItem(SK(k), JSON.stringify(v)); } catch {} } };
const setText = (e, s) => { if (e.textContent !== s) e.textContent = s; };
const nowS = () => performance.now() / 1000;
const LINK = { TEXT: 0, SETTING: 5, EVENT: 0x81, REPORT: 0x82, TELEM: 0x83, RT_IN: 16, RT_CTL: 17, RT_TEL: 0x8B, RT_LOG: 0x8C, RT_TRACE: 0x8D,
               PI_TEL: 0xA4, PI_LOG: 0xA5, PI_WHY: 0xA6, PI_KNOBS: 0xA7 };   // (runner/pi/pi_rt.h: the Pi's own program)
const PI_ONLY = 2;   // a command's argument: for the Pi's program alone (pi_rt.h PI_RT_ONLY)
// LiftLab's defaults (defaults/, rt-program.js rtDefaults), once they're here: what a new project, a new pi and a new
// library start with. Nothing of them is in this code.
let DEF = null;
const piStart = () => DEF?.functions?.pi ?? 'function pi(st, s, knobs, dt) {\n  return { out: [], show: {}, panic: 0 };\n}\n';
const CTL = { PANIC: 1, CLEAR: 2, RESTART: 3, TRACE: 4, TRIG: 5, COVER: 7 };
const T = { STEP: 0, TIME: 1, FLAGS: 2, WHY: 3, LOOP_US: 4, STEPS: 5, LOG_DROP: 6, KNOB_SEQ: 7, PROG: 8, NOUT: 9, NSHOW: 10, S: 11 };   // rt_core.h RT_T_
const S_N = 21;
const SPECIAL = { '#panel': 'panel', '#constants': 'constants', '#bench': 'bench' };
// The library: functions of the person's own, kept on this computer (not in a project), opened in the editor as 'lib:name'
const isLib = key => typeof key === 'string' && key.startsWith('lib:');
const LIBR = {
  all() { const v = store.get('lib', null); return v && typeof v === 'object' ? v : { ...DEF?.functions?.library }; },
  get(name) { return this.all()[name]; },
  set(name, src) { const a = this.all(); a[name] = src; store.set('lib', a); },
  drop(name) { const a = this.all(); delete a[name]; store.set('lib', a); },
};

/* ── the project ── */
let P0 = store.get('project', null);
if (!P0 || !P0.files || !P0.files.tick) P0 = newProject();
function newProject() { const p = DEF?.programs.find(d => d.id === DEF.starter)?.project || RT_BLANK; return { bench: JSON.stringify(BENCH_DEFAULT, null, 2) + '\n', ...p, files: { ...p.files } }; }
// In LiftLab: the design's program, unless the edits here started from the program it has now (then they carry on)
const designKey = pr => pr ? JSON.stringify({ files: pr.files, panel: pr.panel, constants: pr.constants }) : '';
if (LL) {
  const dp = LL.project();
  // Adopt the old shared draft once, only on the matching design.
  try {
    if(owner&&!localStorage.getItem('fcide.ll.migrated')&&!localStorage.getItem(SK('project'))&&
       localStorage.getItem('fcide.ll.base')===JSON.stringify(designKey(dp))){
      for(const key of ['base','project','file','bp']){
        const value=localStorage.getItem('fcide.ll.'+key);
        if(value!==null)localStorage.setItem(SK(key),value);
      }
      localStorage.setItem('fcide.ll.migrated',owner);
      P0=store.get('project',P0);
    }
  }catch{}
  if (store.get('base', null) !== designKey(dp)) { P0 = dp ? { ...newProject(), files: { ...dp.files }, panel: dp.panel, constants: dp.constants } : newProject(); store.set('base', designKey(dp)); store.set('project', P0); }
}
let cur = store.get('file', 'tick'); if (srcOf(cur) == null) cur = 'tick';
let bp = store.get('bp', {});
function srcOf(key) { return isLib(key) ? LIBR.get(key.slice(4)) : SPECIAL[key] ? P0[SPECIAL[key]] : P0.files[key]; }
function setSrc(key, v) { if (isLib(key)) LIBR.set(key.slice(4), v); else if (SPECIAL[key]) P0[SPECIAL[key]] = v; else P0.files[key] = v; }
// Saved on every change, at once; another copy of the IDE (the lab's overlay, a tab of its own) takes it up.
function saved() { store.set('project', P0); }
window.addEventListener('storage', e => {
  if (e.key === SK('project') && e.newValue) {
    try { const p = JSON.parse(e.newValue); if (!p || !p.files || !p.files.tick) return; P0 = p; } catch { return; }
    const ta = $('code'), at = ta.selectionStart, top = ta.scrollTop;
    if (srcOf(cur) == null) cur = 'tick';
    ta.value = srcOf(cur); ta.selectionStart = ta.selectionEnd = Math.min(at, ta.value.length); ta.scrollTop = top;
    if (formOn()) FORM.refresh();
    compile();
  } else if (e.key === SK('sent')) loadSent();
});
const fileOf = name => name === 'panel' ? '#panel' : name === 'constants' ? '#constants' : name === 'bench' ? '#bench' : name;

/* ── compiling ── */
let build = null, problems = [], compileT = 0, deadWhy = '';
/* ── changes: against what the drone was last sent, or what the bench last loaded ── */
const projPart = (pr, withBench) => ({ files: pr.files, panel: pr.panel, constants: pr.constants, ...(withBench ? { bench: pr.bench } : {}) });
const baseOf = () => target !== 'bench' ? (sentSnap || null) : (benchSnap || null);
let sentSnap = null, benchSnap = null;
function srcIn(pr, key) { return !pr ? null : SPECIAL[key] ? pr[SPECIAL[key]] : pr.files[key]; }
function changedFiles() {
  const b = baseOf(), out = new Set(); if (!b) return out;
  for (const k of [...Object.keys(P0.files), ...Object.keys(b.files)]) if (P0.files[k] !== b.files[k]) out.add(k);
  for (const k of Object.keys(SPECIAL)) if (SPECIAL[k] !== 'bench' || target === 'bench') { if (srcIn(P0, k) !== srcIn(b, k)) out.add(k); }
  return out;
}
// [s] Heard within this: there (longer on a slow link: drone-link.js dlFresh)
const fresh = (s = 1.5) => LL?.drone?.fresh?.(s) ?? s;
function dirty() {
  const b = baseOf();
  if (!b) return true;
  if (target !== 'bench' && D.view && nowS() - D.telT < fresh() && !(D.view.flags & 4)) return true;   // (nothing on the drone)
  return changedFiles().size > 0;
}
// The lines of the file open now that differ from the base (a line diff: the longest common run of lines kept).
function changedLines() {
  const b = baseOf(); if (!b) return new Set();
  const was = srcIn(b, cur); const now = $('code').value.split('\n');
  if (was == null) return new Set(now.map((_, i) => i + 1));
  const old = was.split('\n'); if (old.length * now.length > 250000) return new Set();
  const n = old.length, m = now.length, L = Array.from({ length: n + 1 }, () => new Uint16Array(m + 1));
  for (let i = n - 1; i >= 0; i--) for (let j = m - 1; j >= 0; j--) L[i][j] = old[i] === now[j] ? L[i + 1][j + 1] + 1 : Math.max(L[i + 1][j], L[i][j + 1]);
  const out = new Set(); let i = 0, j = 0;
  while (j < m) { if (i < n && old[i] === now[j]) { i++; j++; } else if (i < n && L[i + 1][j] >= L[i][j + 1]) i++; else { out.add(j + 1); j++; } }
  return out;
}
function discard() {
  const b = baseOf(); if (!b || !dirty()) return;
  if (!confirm(`Discard the changes since ${target === 'sim' ? 'the design\'s program was last saved' : target === 'drone' ? 'the last send to the drone' : 'the bench last loaded the program'}?\n\nThe files go back to that version. This can't be undone.`)) return;
  P0 = { ...P0, files: { ...b.files }, panel: b.panel, constants: b.constants, ...(b.bench != null ? { bench: b.bench } : {}) };
  if (srcOf(cur) == null) cur = 'tick';
  saved(); open(cur); compile(); sys('changes discarded');
}
function compile() {
  const previous = new Set(problems.map(p => JSON.stringify(p)));
  problems = [];
  const C = rtCompile({ files: P0.files, panel: P0.panel, constants: P0.constants });
  for (const e of C.errors || []) problems.push({ file: fileOf(e.file), line: e.line, reason: e.reason });
  let cfg = null; try { cfg = benchConfig(P0.bench); } catch (e) { problems.push({ file: '#bench', line: null, reason: e.message.replace(/^bench: /, '') }); }
  build = C.errors && C.errors.length ? null : { C, files: { ...P0.files }, panelSrc: P0.panel, constantsSrc: P0.constants, cfg };
  if (build) { try { const im = rtImage(C); build.img = im.img; build.bytes = im.bytes; if (im.tooBig) problems.push({ file: 'tick', line: null, reason: `${im.bytes} bytes: more than an ESP32 takes (${RT_IMG_MAX})` }); } catch (e) { problems.push({ file: 'tick', line: null, reason: 'image: ' + e.message }); } }
  if (build && C.pi) { try { const im = rtPiImage(C); build.piImg = im.img; build.piBytes = im.bytes; if (im.tooBig) problems.push({ file: 'pi', line: null, reason: `${im.bytes} bytes: more than the Pi takes (${RT_PI_IMG_MAX})` }); } catch (e) { problems.push({ file: 'pi', line: null, reason: 'image: ' + e.message }); } }
  if (build) for (const X of C.jobs) if (X.error) problems.push({ file: fileOf(X.error.file), line: X.error.line, reason: X.error.reason });   // (a job that doesn't compile: the program goes without it)
  for (const { file, line, reason } of problems) {
    if (!previous.has(JSON.stringify({ file, line, reason }))) liftlabConsole.write('error', 'FC lab compiler', reason, { file, line });
  }
  { const why = build ? rtDeadWhy(P0.files, build.C.panel) : deadWhy; if (why && why !== deadWhy) sys(why, true); deadWhy = why; }
  showProblems(); fileList(); ctxShow(); gutter(); if (formOn()) FORM.problems();
  const B = $('buildInfo');
  if (build) { B.className = 'ide-build'; B.textContent = `${Object.keys(P0.files).length} functions · ${build.bytes.toLocaleString()} bytes · ${build.C.P.fns.tick.maxSteps.toLocaleString()} steps at most a loop` + (build.piImg ? ` · the Pi: ${build.piBytes.toLocaleString()} bytes, ${build.C.panel.pi.hz} a second` : ''); }
  else { B.className = 'ide-build bad'; B.textContent = `${problems.length} problem${problems.length === 1 ? '' : 's'}`; }
  usageShow();
  if (!benchRun && !(B0 && B0.run)) knobsFor(build ? build.C.panel : null);
  return build;
}
// What it takes of the ESP32 and of the Pi: meters against what they have room for
function usageMeter(label, used, max, unit, why) {
  const f = used / max, tone = f > 1 ? 'bad' : f > 0.95 ? 'warn' : 'good';
  return el('div', { class: 'sw-meter', 'data-tone': tone, title: why }, el('span', { class: 'sw-meter-name', text: label }), el('span', { class: 'sw-meter-val', text: `${used.toLocaleString()} / ${max.toLocaleString()} ${unit}` }),
    el('span', { class: 'sw-meter-bar ui-meter', 'aria-hidden': 'true' }, el('i', { style: `width:${Math.min(100, f * 100).toFixed(1)}%` })));
}
function usageShow() {
  const box = $('usage'); box.textContent = '';
  if (!build) { box.append(el('p', { class: 'lab-muted lab-small', text: 'It doesn\'t compile yet: see Problems.' })); return; }
  const C = build.C, P = C.P;
  box.append(...(C.pi ? [el('h3', { text: 'The ESP32\'s part' })] : []), el('div', { class: 'sw-meters' },
    usageMeter('Image', build.bytes || 0, RT_IMG_MAX, 'bytes', 'What goes to the ESP32: the steps, the constants and the self-test'),
    usageMeter('Steps', P.code.length, RT_CODE_MAX, 'words', 'The program\'s code (a function called in many places is copied into each)'),
    usageMeter('Memory', P.arenaSize, RT_ARENA_MAX, 'numbers', 'Its memory: st, the inputs, the lists and working space')));
  if (C.pi && build.piBytes) box.append(el('h3', { text: 'The Pi\'s part' }), el('div', { class: 'sw-meters' },
    usageMeter('Image', build.piBytes, RT_PI_IMG_MAX, 'bytes', 'What goes to the Pi'), usageMeter('Steps', C.pi.P.code.length, RT_PI_CODE_MAX, 'words', 'Its code'), usageMeter('Memory', C.pi.P.arenaSize, RT_PI_ARENA_MAX, 'numbers', 'Its memory')));
  box.append(el('dl', {}, ...[['Longest loop', `${P.fns.tick.maxSteps.toLocaleString()} steps`], ['Knobs', `${C.panel.knobs.length} / ${RT_KNOB_MAX}`], ['Values shown', `${C.panel.show.length} / ${RT_SHOW_MAX}`], ['Log and trace lines', String((C.sites || []).length)]]
    .flatMap(([a, b]) => [el('dt', { text: a }), el('dd', { text: b })])));
}
function compileSoon() { clearTimeout(compileT); compileT = setTimeout(compile, 350); }
// The line of a debug site in the build's sources.
function lineOf(b, file, pos) {
  const src = b && b.files[file]; if (src == null || pos == null) return null;
  let n = 1; for (let i = 0; i < pos && i < src.length; i++) if (src.charCodeAt(i) === 10) n++;
  return n;
}

/* ── the file list ── */
function fileList() {
  const L = $('fileList'); L.textContent = '';
  const bad = new Set(problems.map(p => p.file)), chg = changedFiles();
  const row = (key, ico, label, del) => {
    const li = el('li', { role: 'option', 'aria-selected': String(key === cur), tabindex: '0', title: label },
      el('span', { class: 'ico', text: ico }), el('span', { class: 'nm', text: label }), bad.has(key) ? el('span', { class: 'err', title: 'a problem here' }) : chg.has(key) ? el('span', { class: 'chg', title: target === 'drone' ? 'changed since the last send' : 'changed since the bench loaded it' }) : null);
    if (del) {
      li.append(el('button', { class: 'act', type: 'button', title: 'Rename', 'aria-label': 'Rename ' + label, text: '✎', onclick: e => { e.stopPropagation(); renameFn(key); } }),
                el('button', { class: 'act', type: 'button', title: 'Delete', 'aria-label': 'Delete ' + label, text: '×', onclick: e => { e.stopPropagation(); deleteFn(key); } }));
    }
    li.addEventListener('click', () => open(key)); li.addEventListener('keydown', e => { if (e.key === 'Enter') open(key); });
    L.append(li);
  };
  // By the computer that runs them (rtRunsOn): what tick calls, what pi calls, both, neither
  const jobs = labJobs(), on = rtRunsOn(P0.files, jobs), fns = Object.keys(P0.files).filter(k => k !== 'tick' && k !== 'pi').sort();
  const sec = (w, text, title) => L.append(el('li', { class: 'sep where', 'data-on': w, text, title }));
  const each = (esp, pi) => { for (const k of fns) if (on[k].esp === esp && on[k].pi === pi) row(k, 'ƒ', k, true); };
  sec('esp', 'ESP32', 'tick, and what it calls: the flight controller runs them every loop'); row('tick', '★', 'tick', false); each(true, false);
  sec('pi', 'Pi', 'pi, and what it calls: the Pi runs them');
  if (P0.files.pi != null) row('pi', '◆', 'pi', true);
  else { const li = el('li', { class: 'add', role: 'option', tabindex: '0', title: 'A program for the Pi, beside tick: it sets knobs of the flight controller\'s program (docs/fc-runtime.md, Two computers)' }, el('span', { class: 'ico', text: '+' }), el('span', { class: 'nm', text: 'the Pi\'s program' }));
    const add = () => { P0.files.pi = piStart(); saved(); open('pi'); compileSoon(); };
    li.addEventListener('click', add); li.addEventListener('keydown', e => { if (e.key === 'Enter') add(); }); L.append(li); }
  each(false, true);
  if (fns.some(k => on[k].esp && on[k].pi)) { sec('both', 'ESP32 + Pi', 'called from both: each has its own copy, with its own memory'); each(true, true); }
  for (const j of jobs) {   // (the design's own jobs: Computers → Architecture places them)
    const mine = fns.filter(k => on[k].job === j.name && !on[k].esp && !on[k].pi); if (!mine.length) continue;
    sec('job', `Job: ${j.label || j.name}`, 'a job of your own, beside the program: Computers → Architecture says where it runs'); for (const k of [...mine.filter(k => k === j.fn), ...mine.filter(k => k !== j.fn)]) row(k, k === j.fn ? '▸' : 'ƒ', k, true);
  }
  const idle = fns.filter(k => !on[k].esp && !on[k].pi && !on[k].job); if (idle.length) { sec('none', 'Not called', 'nothing calls these yet: no program and no job has them'); for (const k of idle) row(k, 'ƒ', k, true); }
  whereShow(on);
  L.append(el('li', { class: 'sep', text: 'Settings' }));
  row('#panel', '⚙', 'panel', false); row('#constants', '#', 'constants', false); if(!LL)row('#bench', '⌂', 'bench drone', false);
}
// The editor's header: where the open file runs
const labJobs = () => rtPanelJobs(P0.panel);
const WHERE = { job: 'a job of your own', esp: 'ESP32', pi: 'Pi', both: 'ESP32 + Pi', none: 'not called' };
function whereShow(on) {
  const w = cur === 'tick' ? 'esp' : cur === 'pi' ? 'pi' : on[cur] ? (on[cur].esp ? (on[cur].pi ? 'both' : 'esp') : on[cur].pi ? 'pi' : on[cur].job ? 'job' : 'none') : null;
  const tag = $('fileWhere'); tag.hidden = !w;
  if (w) { tag.dataset.on = w; tag.textContent = WHERE[w]; }
}
const HINTS = { tick: 'tick(st, s, knobs, dt) → { out, show, panic }: the runtime calls it every loop', pi: 'pi(st, s, knobs, dt) → { out, show, panic }: on the Pi, at the panel\'s pi.hz; out sets the knobs marked "from": "pi"', '#panel': 'JSON: the knobs (slider, switch, button) and the values tick shows',
  '#constants': 'JSON: numbers the functions read as C.name', '#bench': 'JSON: the simulated drone the bench flies (its mass, motors, ESCs, sensors, rope)' };
function open(key) {
  if (srcOf(key) == null) return;
  cur = key; store.set('file', cur);
  $('code').value = srcOf(key);
  setText($('fileName'), SPECIAL[key] ? SPECIAL[key] : isLib(key) ? 'library · ' + key.slice(4) : key);
  setText($('fileHint'), formOn() ? FORM_HINTS[key] : HINTS[key] || labJobs().filter(j => j.fn === key).map(j => `the job “${j.label || j.name}”: it runs by itself, on the computer the Architecture gives it to`)[0] || (isLib(key) ? 'kept on this computer, in no project: + in the Library puts it in this one' : 'a function: call it from tick or from another function'));
  fileList(); libList(); ctxShow(); gutter(); highlight(); $('code').scrollTop = 0;
  viewShow();
}
// The panel and the constants: a form (the default) or their JSON, as chosen for each, remembered
const FORM_HINTS = { '#panel': 'the knobs, their groups and the values tick shows', '#constants': 'numbers the functions read as C.name, by group' };
const formable = key => key === '#panel' || key === '#constants';
const viewOf = key => store.get('views', {})[key] === 'code' ? 'code' : 'form';
const formOn = () => formable(cur) && viewOf(cur) === 'form';
const FORM = fcFormMake({
  host: $('formHost'), read: p => P0[p], files: () => P0.files, hasPi: () => P0.files.pi != null, problems: () => problems,
  write(parts) {
    if (parts.panel != null) P0.panel = parts.panel;
    if (parts.constants != null) P0.constants = parts.constants;
    if (parts.files) P0.files = { ...parts.files };
    if (SPECIAL[cur]) $('code').value = srcOf(cur);
    saved(); compileSoon(); changesShow();
  },
  toCode: () => setView('code'),
});
function setView(v) {
  if (!formable(cur)) return;
  const all = store.get('views', {}); all[cur] = v; store.set('views', all);
  open(cur); if (v === 'code') $('code').focus();
}
function viewShow() {
  const on = formOn(), seg = $('viewSeg');
  seg.hidden = !formable(cur);
  for (const b of seg.querySelectorAll('button')) b.setAttribute('aria-pressed', String(b.dataset.v === (on ? 'form' : 'code')));
  $('formHost').closest('.ide-editor').classList.toggle('form', on); $('formHost').hidden = !on;
  if (on) FORM.show(SPECIAL[cur]); else FORM.hide();
}
function goTo(key, line) {
  if (key !== cur) open(key);
  if (line && formOn()) setView('code');
  if (!line) return;
  const ta = $('code'), lines = ta.value.split('\n'); let at = 0; for (let i = 0; i < line - 1 && i < lines.length; i++) at += lines[i].length + 1;
  ta.focus(); ta.setSelectionRange(at, at + (lines[line - 1] || '').length);
  ta.scrollTop = Math.max(0, (line - 4) * 20); gutter(); highlight();
}
// A control on the panel: its row in the form, or its line in the JSON
function showKnob(name) {
  open('#panel'); if (formOn()) { FORM.knob(name); return; }
  const line = P0.panel.split('\n').findIndex(l => new RegExp(`"name"\\s*:\\s*"${name}"`).test(l)); goTo('#panel', line + 1);
}
function newFn() {
  const name = (prompt('The new function\'s name (letters, digits and _, not starting with a digit):', '') || '').trim();
  if (!name) return;
  const why = nameProblem(name); if (why) return alert(why);
  P0.files[name] = name === 'pi' ? piStart() : `function ${name}(x) {\n  // \n  return x;\n}\n`;
  saved(); open(name); compileSoon();
}
function nameProblem(name, inLib) {
  if (!/^[A-Za-z_$][A-Za-z0-9_$]*$/.test(name)) return `${name}: letters, digits and _ only, not starting with a digit`;
  if (inLib ? LIBR.get(name) != null : P0.files[name] != null) return `there is a ${name} already${inLib ? ' in the library' : ''}`;
  if (inLib && name === 'pi') return 'pi is the Pi\'s program, not a library function';
  if (['tick', 'log', 'trace', 'C', 'G', 'D2R', 'R2D', 'Math', 'Array', 'st', 's', 'knobs', 'dt'].includes(name) || RN_KERNELS[name] || RN_HELPERS[name]) return `${name} is taken by the runtime or the library`;
  return null;
}
function renameFn(key) {
  const name = (prompt(`Rename ${key} to:`, key) || '').trim();
  if (!name || name === key) return;
  const why = nameProblem(name); if (why) return alert(why);
  const re = new RegExp(`\\b${key}(\\s*\\()`, 'g');
  for (const k of Object.keys(P0.files)) P0.files[k] = P0.files[k].replace(re, `${name}$1`);
  P0.files[name] = P0.files[key]; delete P0.files[key];
  if (labJobs().some(j => j.fn === key)) { const p = JSON.parse(P0.panel); for (const j of p.jobs) if (j.fn === key) j.fn = name; P0.panel = JSON.stringify(p, null, 2) + '\n'; }   // (a job starts at it)
  if (cur === key) cur = name;
  saved(); open(cur); compileSoon();
}
function deleteFn(key) {
  const users = Object.keys(P0.files).filter(k => k !== key && new RegExp(`\\b${key}\\s*\\(`).test(P0.files[k]));
  const job = labJobs().find(j => j.fn === key);
  if (!confirm(`Delete ${key}?${job ? `\n\nThe job “${job.label || job.name}” runs it: it stops until it gets another.` : ''}${users.length ? `\n\n${users.join(', ')} call${users.length === 1 ? 's' : ''} it: ${users.length === 1 ? 'it' : 'they'} won't compile until changed.` : ''}`)) return;
  delete P0.files[key]; if (cur === key) cur = 'tick';
  saved(); open(cur); compileSoon();
}

/* ── the editor ── */
function gutter() {
  const ta = $('code'), n = ta.value.split('\n').length, G = $('gutter'), here = bpFile();
  const errLines = new Set(problems.filter(p => p.file === cur && p.line).map(p => p.line));
  const at = pausedAt && pausedAt.file === cur ? pausedAt.line : -1, chg = changedLines();
  if (G.childElementCount !== n) { G.textContent = ''; for (let i = 1; i <= n; i++) G.append(el('div', { 'data-l': i, text: String(i) })); }
  for (const d of G.children) { const l = +d.dataset.l; d.className = (bp[here + ':' + l] ? 'bp ' : '') + (errLines.has(l) ? 'err ' : '') + (chg.has(l) ? 'chg ' : '') + (l === at ? 'at' : ''); }
  G.scrollTop = ta.scrollTop;
}
const bpFile = () => SPECIAL[cur] ? null : cur;
function highlight() {
  const H = $('hlLine'), ta = $('code');
  const err = problems.find(p => p.file === cur && p.line), at = pausedAt && pausedAt.file === cur ? pausedAt.line : null;
  const E = $('errBar'), first = problems[0];
  E.hidden = !first; if (first) { E.textContent = `${first.file.replace('#', '')}${first.line ? ':' + first.line : ''} — ${first.reason}`; E.onclick = () => goTo(first.file, first.line); }
  const line = at || (err && err.line);
  if (!line) { H.hidden = true; return; }
  H.hidden = false; H.className = 'ide-hl' + (at ? '' : ' err'); H.style.top = `${8 + (line - 1) * 20 - ta.scrollTop}px`;
}
function onCode() { setSrc(cur, $('code').value); saved(); gutter(); compileSoon(); }
let chgKey = '';
function changesShow() {   // the Send / Discard buttons and the file list's dots, when what's changed changes
  const d = dirty(), key = [target, d, [...changedFiles()].join()].join('|');
  $('goBtn').disabled = !d; $('discardBtn').disabled = !d || !baseOf();
  $('discardBtn').hidden = !baseOf();
  if (key !== chgKey) { chgKey = key; fileList(); gutter(); }
}

/* ── the console ── */
function sys(text, bad) { liftlabConsole.write(bad ? 'error' : 'info', 'FC lab', text); }
function valText(parts) {
  let s = '', prevLabel = false;
  for (const p of parts) {
    if (p.label !== undefined) { s += (s ? ' ' : '') + p.label; prevLabel = true; continue; }
    const v = p.value === undefined ? '–' : rtFmt(p.value);
    s += (s ? ' ' : '') + (prevLabel ? v : `${p.name} = ${v}`); prevLabel = false;
  }
  return s;
}
function logRecord(b, src, step, t, site, floats, pi) {
  if (LL && src !== 'bench') return;   // already logged by LiftLab
  const S = b && (pi ? b.C.pi && b.C.pi.sites[site] : b.C.sites[site]); if (!S) return;
  const vals = splitFloats(S, floats), parts = rtDecode(S, k => vals[k]), line = lineOf(b, S.file, S.pos);
  const rec = rtSamples(parts);   // (a recording, not words: one line for the first of it)
  if (rec) { if (rec.first === 0) liftlabConsole.write('info', 'Bench program', `a recording of ${rec.name}, ${rec.rate} samples a second (LiftLab's Tuning tab draws it)`, { step, file: S.file, line }); return; }
  liftlabConsole.write('info', src === 'bench' ? 'Bench program' : pi ? 'Pi program' : 'Drone program',
    valText(parts), { step, file: S.file, line });
}

/* ── traces: a loop's calls, as a tree ── */
let traces = [], trIdx = -1, trLive = true;
function splitFloats(S, f) { const out = []; let at = 0; for (const p of S.parts) { if (p.label !== undefined || p.none) continue; const n = tsize(p.t); out.push(f.subarray(at, at + n)); at += n; } return out; }
let trT = 0;
function traceShowSoon() { if (!trT) trT = setTimeout(() => { trT = 0; traceShow(); }, 150); }
function traceAdd(t) { traces.push(t); if (traces.length > 600) traces.shift(); if (trLive) trIdx = traces.length - 1; traceShowSoon(); }
function traceShow() {
  const R = $('trPick'); R.max = String(Math.max(0, traces.length - 1)); R.value = String(Math.max(0, trIdx));
  const T0 = traces[trIdx], box = $('trace'); box.textContent = '';
  if (!T0) { setText($('trAt'), '–'); box.append(el('div', { class: 'lab-muted', text: target === 'drone' ? 'Ask the drone for a trace (Trace 10 loops), or arm On trace().' : 'Run the bench: every loop is traced.' })); return; }
  setText($('trAt'), `loop #${T0.step} · ${T0.t != null ? T0.t.toFixed(3) + ' s' : ''} · ${T0.src}${T0.marked ? ' · trace()' : ''}`);
  const b = T0.build; if (!b) return;
  const root = { kids: [] }, stack = [root];
  for (const r of T0.recs) {
    const S = b.C.sites[r.site]; if (!S) continue;
    if (r.kind === 1 && S.kind === 'enter') { const n = { fn: S.fn, S, args: r.vals, steps0: r.steps, kids: [], at: { file: S.file, line: lineOf(b, S.file, S.pos) } }; stack[stack.length - 1].kids.push(n); stack.push(n); }
    else if (r.kind === 1 && S.kind === 'exit') { const n = stack.length > 1 ? stack.pop() : null; if (n) { n.ret = r.vals; n.retS = S; n.steps1 = r.steps; } }
    else if (r.kind === 0) stack[stack.length - 1].kids.push({ log: true, S, vals: r.vals, at: { file: S.file, line: lineOf(b, S.file, S.pos) } });
    else if (r.kind === 2) stack[stack.length - 1].kids.push({ mark: true, at: { file: S.file, line: lineOf(b, S.file, S.pos) } });
  }
  const decode = (S, vals) => rtDecode(S, k => vals[k]);
  const render = (n, d, into) => {
    if (n.log) { into.append(el('div', { class: 'logl', style: `--d:${d}`, text: `${valText(decode(n.S, n.vals))}   ${n.at.file}:${n.at.line}`, onclick: () => goTo(n.at.file, n.at.line) })); return; }
    if (n.mark) { into.append(el('div', { class: 'mark', style: `--d:${d}`, text: `trace()   ${n.at.file}:${n.at.line}` })); return; }
    const args = decode(n.S, n.args), ret = n.ret ? decode(n.retS, n.ret)[0] : null;
    const D = el('details', { class: 'call', style: `--d:${d}` }); if (d < 1) D.open = true;
    const sum = el('summary', {}, el('span', { class: 'fn', text: n.fn }), `(${args.filter(a => a.label === undefined).map(a => a.name).join(', ')})`,
      ret ? el('span', { class: 'ret', text: ` → ${rtFmt(ret.value)}` }) : null, n.steps1 != null ? el('span', { class: 'cost', text: `  ${n.steps1 - n.steps0} steps` }) : null);
    sum.addEventListener('dblclick', () => goTo(n.at.file, n.at.line));
    D.append(sum);
    const A = el('div', { class: 'args' });
    for (const a of args) if (a.label === undefined) A.append(el('div', {}, el('b', { text: a.name }), ' = ', a.value === undefined ? '(its memory)' : rtFmt(a.value)));
    if (ret) A.append(el('div', {}, el('b', { text: 'return' }), ' = ', rtFmt(ret.value)));
    D.append(A);
    for (const k of n.kids) render(k, 0, D);
    into.append(D);
  };
  for (const n of root.kids) render(n, 0, box);
}

/* ── the scope: show values and outputs over time ── */
const scope = { series: new Map(), off: store.get('scopeOff', {}), win: 10 };
function scopePut(name, t, v) {
  if (Number.isNaN(v)) return;   // (left out of the telemetry: telemetry-keep.js)
  let s = scope.series.get(name);
  if (!s) { s = { t: [], v: [] }; scope.series.set(name, s); if (scope.off[name] === undefined && /^(out |gyro |acc |vbatt)/.test(name)) scope.off[name] = true; scopeLegend(); }   // (µs beside 0–1 values: the outputs start hidden)
  s.t.push(t); s.v.push(v); if (s.t.length > 4000) { s.t.splice(0, 1000); s.v.splice(0, 1000); }
}
function scopeReset() { scope.series.clear(); scopeLegend(); }
function scopeLegend() {
  const L = $('scopeLegend'); L.textContent = ''; let i = 0;
  for (const name of scope.series.keys()) {
    const col = `--s${(i++ % 8) + 1}`, on = !scope.off[name];
    const k = el('button', { class: 'lab-key', type: 'button', 'aria-pressed': String(on) }, el('span', { class: 'sw', style: `background:var(${col})` }), name);
    k.addEventListener('click', () => { scope.off[name] = on; store.set('scopeOff', scope.off); scopeLegend(); });
    L.append(k);
  }
}
function scopeDraw() {
  const cv = $('scope'); if (!cv.offsetParent) return;
  const dpr = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight; if (!W || !H) return;
  if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const css = n => getComputedStyle(document.body).getPropertyValue(n).trim();
  let t1 = -Infinity; for (const s of scope.series.values()) if (s.t.length) t1 = Math.max(t1, s.t[s.t.length - 1]);
  if (!Number.isFinite(t1)) return;
  const t0 = t1 - scope.win; let lo = Infinity, hi = -Infinity;
  for (const [name, s] of scope.series) { if (scope.off[name]) continue; for (let i = 0; i < s.t.length; i++) if (s.t[i] >= t0) { lo = Math.min(lo, s.v[i]); hi = Math.max(hi, s.v[i]); } }
  if (!Number.isFinite(lo)) return; if (hi - lo < 1e-6) { lo -= 1; hi += 1; } const pad = (hi - lo) * 0.08; lo -= pad; hi += pad;
  const L = 52, Rr = 8, Tt = 6, Bb = 18, X = t => L + (t - t0) / scope.win * (W - L - Rr), Y = v => Tt + (1 - (v - lo) / (hi - lo)) * (H - Tt - Bb);
  g.font = `10px ${css('--f-mono') || 'monospace'}`; g.fillStyle = css('--muted'); g.strokeStyle = css('--grid'); g.lineWidth = 1; g.textAlign = 'right'; g.textBaseline = 'middle';
  for (let k = 0; k <= 4; k++) { const v = lo + (hi - lo) * k / 4, y = Math.round(Y(v)) + 0.5; g.beginPath(); g.moveTo(L, y); g.lineTo(W - Rr, y); g.stroke(); g.fillText(rtFmt(+v.toPrecision(3)), L - 6, y); }
  g.textAlign = 'center'; for (let s = 0; s <= scope.win; s += 2) g.fillText(s ? `−${s} s` : 'now', X(t1 - s), H - 6);
  let i = 0; g.lineWidth = 1.6; g.lineJoin = 'round';
  for (const [name, s] of scope.series) {
    const col = css(`--s${(i++ % 8) + 1}`); if (scope.off[name]) continue;
    g.strokeStyle = col; g.beginPath(); let first = true;
    for (let k = 0; k < s.t.length; k++) { if (s.t[k] < t0) continue; const x = X(s.t[k]), y = Y(s.v[k]); if (first) { g.moveTo(x, y); first = false; } else g.lineTo(x, y); }
    g.stroke();
  }
}

/* ── the panel: knobs from the panel file ── */
let knobPanel = null; const knobVal = { bench: {}, drone: {}, sim: {} }, pulses = { bench: new Set(), drone: new Set(), sim: new Set() };   // (never kept across reloads: the knobs start as the panel sets them)
function knobsFor(panel) {
  const box = $('knobs'); knobPanel = panel; box.textContent = '';
  setText($('panelFrom'), target === 'sim' ? (sentBuild ? 'as the design has it' : 'the design has no program') : target === 'drone' ? (sentBuild ? 'as sent' : 'not sent yet') : (B0 && B0.run ? 'as on the bench' : ''));
  if (!panel) { box.append(el('p', { class: 'lab-muted lab-small', text: 'Compile the project to see its panel.' })); return; }
  if (!panel.tags.length && !RT_KNOWN.n) rtTagsLoad().then(() => { if (RT_KNOWN.n && knobPanel === panel) knobsFor(panel); });   // (a program without tags: LiftLab's)
  const V = knobVal[target];
  for (const G of rtTagged(panel, {})) { if (panel.tags.length || RT_KNOWN.n) box.append(el('h3', { class: 'ide-tag ui-label', text: G.name })); for (const k of G.knobs) {
    if (V[k.name] == null) V[k.name] = k.value;
    const val = el('span', { class: 'val' });
    const show = () => setText(val, k.kind === 'slider' ? (+V[k.name]).toFixed(k.step < 0.01 ? 3 : 2) : V[k.name] ? 'on' : 'off');
    let ctl;
    if (k.kind === 'pi') {   // set by the Pi's program: a readout
      ctl = el('span', { class: 'ide-pik', text: 'the Pi sets it' }); val.dataset.pik = k.name;
      box.append(el('div', { class: 'ide-knob' }, el('span', { class: 'nm', text: k.label, title: k.name }), ctl, val)); continue;
    }
    if (k.kind === 'slider') {
      ctl = el('input', { type: 'range', min: k.min, max: k.max, step: k.step, value: V[k.name], 'aria-label': k.label });
      ctl.addEventListener('input', () => { V[k.name] = +ctl.value; show(); knobMarks(); });
    } else if (k.kind === 'switch') {
      // a switch: stays as set; a lit track and On, or Off
      const lbl = el('span', { class: 'rt-switch-lbl', text: V[k.name] ? 'On' : 'Off' });
      ctl = el('button', { class: 'rt-switch', type: 'button', 'aria-pressed': String(!!V[k.name]), title: `${k.label}: a switch, on until you switch it off` }, el('span', { class: 'rt-switch-track ui-switch', 'aria-hidden': 'true' }, el('i')), lbl);
      ctl.addEventListener('click', () => { V[k.name] = V[k.name] ? 0 : 1; ctl.setAttribute('aria-pressed', String(!!V[k.name])); lbl.textContent = V[k.name] ? 'On' : 'Off'; knobLog(`${k.label}: switched ${V[k.name] ? 'on' : 'off'}`); knobMarks(); });
      setText(val, 'switch'); val.classList.add('rt-kind');
    } else {
      // a button: one command a press; it goes down, then says it went
      const lbl = el('span', { class: 'rt-press-lbl', text: 'Press' });
      ctl = el('button', { class: 'rt-press', type: 'button', title: `${k.label}: a button, one command a press` }, lbl);
      ctl.addEventListener('click', () => {
        pulses[target].add(k.name); knobLog(`${k.label}: pressed`);
        clearTimeout(ctl._t); clearTimeout(ctl._t2); ctl.classList.add('is-down'); ctl._t = setTimeout(() => ctl.classList.remove('is-down'), 160); if (k.ack && LL && target !== 'bench') return;   // (it says what came of it: ack-ui.js)
        ctl.classList.add('is-sent'); lbl.textContent = target === 'drone' ? 'Sent to the drone' : 'Sent';
        ctl._t2 = setTimeout(() => { ctl.classList.remove('is-sent'); lbl.textContent = 'Press'; }, 1100);
      });
      setText(val, 'once'); val.classList.add('rt-kind');
    }
    if (k.kind === 'slider') show();
    box.append(el('div', { class: 'ide-knob', 'data-knob-row': k.name }, el('span', { class: 'nm', text: k.label, title: k.name }), ctl, val, keepMark(k)));
  } }
  knobMarks();
}
// Beside each slider and each switch that keeps (as the Tuning and Control tabs have it): Saved while it stands where the
// program starts it, Save once it has moved. Save makes where it stands the start: in the project here and in what it's
// compared with (the drone's copy, the bench's, inside LiftLab the design's, through liftlabLab.saveKnob): nothing is sent.
function keepMark(k) {
  if (!rtKnobKeepable(k)) return el('span', { class: 'ide-keep ui-keep', 'data-state': 'none', 'aria-hidden': 'true' });
  const b = el('button', { class: 'ide-keep ui-keep', type: 'button', 'data-keep': k.name, 'data-state': '' }, el('span', { class: 'ide-keep-lbl' }));
  b.addEventListener('click', () => { if (b.dataset.state === 'changed') knobSave(k); });
  b._k = k; return b;
}
// What came of each control (LiftLab watches it: drone-press.js, ack-ui.js)
function knobAcks() {
  if (!LL?.ack) return;
  for (const row of $('knobs').querySelectorAll('[data-knob-row]')) ackMark(row, row.querySelector('.nm'), target === 'bench' ? null : LL.ack(row.dataset.knobRow));
}
function knobMarks() {
  const V = knobVal[target];
  for (const b of $('knobs').querySelectorAll('[data-keep]')) {
    const k = b._k, v = V[k.name], state = v == null ? 'none' : rtKnobDiffers(k, k.value, v) ? 'changed' : 'saved';
    if (b.dataset.state === state) continue;
    b.dataset.state = state; b.disabled = state !== 'changed'; b.closest('.ide-knob').classList.toggle('is-changed', state === 'changed');
    b.querySelector('.ide-keep-lbl').textContent = state === 'changed' ? 'Save' : 'Saved';
    b.title = state === 'changed' ? `Changed from ${rtFmt(k.value)}: Save makes where it is now the value it starts with` : 'Where the program starts it';
    b.setAttribute('aria-label', `${k.label}: ${state === 'changed' ? 'changed, save it' : 'saved'}`);
  }
}
function knobSave(k) {
  const V = knobVal[target], v = rtKnobRound(k, V[k.name]); if (!Number.isFinite(v)) return;
  const knobs = { [k.name]: v }, ed = p => p ? rtEditValues(p, { knobs }) || p : p;
  let said = `${k.label}: ${rtFmt(v)} saved: the program starts with it.`;
  if (LL && target !== 'bench') {
    const r = LL.saveKnob(k.name, v);   // (LiftLab says so in its console, which is this one)
    if (!r) { sys(`${k.label}: the design's program has no ${k.name} to save it in. Save the program to the design first.`, true); return; }
    // what the lab compares with: the design's program and the drone's copy, as LiftLab has them now (the knobs stay put)
    const dp = LL.project(), C = dp && rtCompile(dp);
    if (dp) { REM.sim.snap = { files: { ...dp.files }, panel: dp.panel, constants: dp.constants }; if (C && !C.errors.length) REM.sim.build = { C, files: dp.files, panel: C.panel }; }
    loadSent(); said = '';
  } else if (target === 'bench') benchSnap = ed(benchSnap);
  else { REM.drone.snap = ed(REM.drone.snap); if (REM.drone.snap) store.set('sent', REM.drone.snap); said = `${k.label}: ${rtFmt(v)} saved: the program starts with it, and the drone's copy of it (nothing is sent).`; }
  V[k.name] = v; k.value = v;   // (the panel shown starts it there now)
  if (target !== 'bench') { const R = REM[remote()]; sentSnap = R.snap; sentBuild = R.build; }
  P0 = ed(P0); saved(); if (SPECIAL[cur]) { $('code').value = srcOf(cur); if (formOn()) FORM.refresh(); }
  compileSoon(); knobMarks(); chgKey = '';
  if (said) sys(said);
}
// A press is 1 in three knob frames in a row (150 ms): one lost datagram doesn't lose it, and programs take a
// button's rise, so it's one press to them.
const pressN = { bench: {}, drone: {}, sim: {} };
function knobArray(panel, which) {
  const V = knobVal[which], N = pressN[which];
  for (const n of pulses[which]) N[n] = 3; pulses[which].clear();
  const a = panel ? panel.knobs.map(k => k.kind === 'button' ? (N[k.name] > 0 ? 1 : 0) : +(V[k.name] ?? k.value)) : [];
  for (const n in N) if (--N[n] <= 0) delete N[n];
  return a;
}
// Each press, in the console: what, and where it went
const knobWhere = () => ({ sim: 'the simulator', bench: 'the bench', drone: 'the drone' })[target] || target;
const knobLog = what => globalThis.liftlabConsole?.write('info', 'FC lab knobs', `${what} (to ${knobWhere()})`);
// a switch an output stage depends on goes off when panicking from the page (so clearing doesn't send the motors straight to the slider)
function knobsSafe(which) {
  const panel = which !== 'bench' ? (REM[which].build && REM[which].build.panel) : (B0 && B0.run && B0.run.C.panel);
  if (!panel) return; const V = knobVal[which];
  Object.assign(V, rtSafeKnobs(panel, V));   // (the settings stay as they are)
  if (which === target) knobsFor(knobPanel);
}

/* ── views shared by the bench and the drone ── */
function showOutputs(sent, safe, panic) {
  const box = $('outputs');
  if (box.childElementCount !== sent.length) { box.textContent = ''; sent.forEach((_, i) => box.append(el('div', { class: 'ide-out' }, el('span', { text: `#${i + 1}` }), el('span', { class: 'bar' }, el('i')), el('span', { class: 'v' })))); }
  sent.forEach((v, i) => {
    const row = box.children[i], frac = Math.max(0, Math.min(1, (v - 1000) / 1000));
    row.classList.toggle('safe', !!panic || (safe && v === safe[i]));
    row.querySelector('i').style.width = `${(frac * 100).toFixed(1)}%`;
    setText(row.querySelector('.v'), `${v.toFixed(0)} µs`);
  });
}
function kv(box, pairs) {
  if (box.childElementCount !== pairs.length * 2 || box.dataset.keys !== pairs.map(p => p[0]).join()) {
    box.textContent = ''; box.dataset.keys = pairs.map(p => p[0]).join();
    for (const [k] of pairs) box.append(el('dt', { text: k }), el('dd'));
  }
  pairs.forEach(([, v], i) => setText(box.children[2 * i + 1], v));
}
function showVals(names, vals) { kv($('showVals'), names.length ? names.map((n, i) => [n, Number.isNaN(vals[i]) ? '– (not streamed)' : rtFmt(vals[i])]) : [['(none)', 'list names in the panel\'s show']]); }
function showSensors(s) {
  const f3 = (a, k) => Number.isNaN(a[k]) ? '– (not streamed)' : `${rtFmt(+a[k].toFixed(3))}, ${rtFmt(+a[k + 1].toFixed(3))}, ${rtFmt(+a[k + 2].toFixed(3))}`;
  kv($('sensView'), [['t', `${s[0].toFixed(3)} s`], ['gyro', f3(s, 1)], ['acc', f3(s, 4)], ['mag', s[8] ? f3(s, 9) : 'null'], ['baro', s[12] ? `${s[13].toFixed(2)} m` : 'null'],
    ['range', s[15] ? `${s[16].toFixed(2)} m` : 'null'], ['vbatt', Number.isNaN(s[17]) ? '–' : `${s[17].toFixed(2)} V`], ['panic', String(s[18])], ['linkAge', `${s[19].toFixed(2)} s`], ['outputs', String(s[20])]]);
}
// The drone's state from the runtime's flags and its last words: [label, class, line, line is a warning]
function stateOf(prog, stopped, panic, why) {
  if (!prog) return ['No program', '', 'nothing on the drone yet: Send changes to the drone', false];
  if (stopped) return ['Error', 'error', rtSay(why) || 'the program failed: Run restarts it', true];
  if (!panic) return ['Running', 'run', 'running: the program\'s outputs go to the motors', false];
  if (/^panic: (the knobs|the program asked|tick is too slow)/.test(why || '')) return ['Halted', 'halted', rtSay(why) + ' — Run starts it again', true];
  return ['Ready', 'ready', 'Ready: the program runs, the motors stay stopped until you press Run', false];
}
function stateBadge(text, cls, why, whyBad) {
  const B = $('stateBadge'); setText(B.querySelector('.v'), text); B.className = 'ide-grp ide-state ' + (cls || '');
  const W = $('whyLine'); if (why != null && W.dataset.why !== why) { W.dataset.why = why; W.textContent = why; W.className = 'ide-why' + (whyBad ? ' warn' : ''); }
}

/* ── the bench ── */
let B0 = null, benchRun = false, lastFrame = 0, pausedAt = null, benchWhy = '';
function benchMake() {
  if (!compile()) { sys('the project doesn\'t compile: see Problems', true); dock('problems'); return false; }
  if (!build.cfg) { sys('the bench file has a problem: see Problems', true); return false; }
  B0 = new FcBench(build.cfg); B0.load(build.C, build.files); B0.build = build; B0.setBreaks(bp);
  benchSnap = JSON.parse(JSON.stringify(projPart(P0, true)));
  traces = []; trIdx = -1; scopeReset(); knobsFor(build.C.panel); pausedAt = null;
  sys(`bench: the program loaded on the simulated drone (${build.cfg.motors.length} motors, ${build.cfg.mass} kg): Ready, motors stopped until Run`);
  return true;
}
function benchPlay(on) {
  if (on && !B0 && !benchMake()) return;
  benchRun = on; $('playBtn').setAttribute('aria-pressed', String(on)); $('playBtn').textContent = on ? 'Pause' : 'Play';
  if (on) { pausedAt = null; if (B0.run) B0.run.P.brk = B0.breaks && B0.breaks.size ? B0.breaks : undefined; pausedShow(); lastFrame = performance.now(); clearTimeout(frameT); frameT = setTimeout(benchFrame, 10); }
}
function benchLoop(knobs) {
  const why = B0.why, piWhy = B0.pi?.why;
  const r = B0.tick(knobs);
  if (B0.why !== why && /^stopped:/.test(B0.why)) {
    liftlabConsole.write('error', 'Bench program', B0.why, { step: B0.step, file: B0.stopAt?.file, line: B0.stopAt?.line });
  }
  if (B0.pi?.why !== piWhy && /^stopped:/.test(B0.pi?.why)) {
    liftlabConsole.write('error', 'Bench Pi program', B0.pi.why, { step: B0.step });
  }
  if (r === 'paused') return r;
  if (r.step % 10 === 0) {   // the scope at 100 Hz
    const t = r.t; B0.run && B0.run.C.panel.show.forEach((n, i) => scopePut(n, t, r.show[i]));
    r.out.forEach((v, i) => scopePut(`out ${i + 1}`, t, v));
  }
  const tr = { src: 'bench', step: r.step, t: r.t, recs: r.recs, build: B0.build, marked: r.recs.some(x => x.kind === 2) };
  traceAdd(tr);
  for (const L of B0.logs.splice(0)) logRecord(B0.build, 'bench', L.step, L.t, L.site, concatF(L.vals), L.pi);
  if (tr.marked && trArmed) { trArmed = false; $('traceArm').setAttribute('aria-pressed', 'false'); trLive = false; trIdx = traces.length - 1; dock('trace'); return 'marked'; }
  return r;
}
const concatF = vs => { let n = 0; for (const v of vs) n += v.length; const o = new Float32Array(n); let at = 0; for (const v of vs) { o.set(v, at); at += v.length; } return o; };
// in real time: every 10 ms, the loops since the last time (at most 0.1 s of them: a page held up doesn't race)
let frameT = 0;
function benchFrame() {
  if (!benchRun || !B0) return;
  const ts = performance.now(), dt = Math.min(0.1, (ts - lastFrame) / 1000); lastFrame = ts;
  const n = Math.max(1, Math.round(dt * B0.cfg.rate)), panel = B0.run ? B0.run.C.panel : null;
  for (let i = 0; i < n; i++) {
    const r = benchLoop(knobArray(panel, 'bench'));
    if (r === 'paused' || r === 'marked') { benchPlay(false); onPaused(r === 'marked'); return; }
  }
  frameT = setTimeout(benchFrame, 10);
}
function onPaused(marked) {
  pausedAt = B0 && B0.where();
  if (pausedAt) { goTo(pausedAt.file, pausedAt.line); sys(`paused at ${pausedAt.file}:${pausedAt.line} (loop #${B0.step})`); }
  else if (marked) sys(`paused after the loop where trace() was called (#${B0.step}): its calls are in Trace`);
  pausedShow(); gutter(); highlight();
}
function pausedShow() {
  const C = $('pausedCard'), on = target === 'bench' && B0 && !benchRun && (pausedAt || B0.step > 0);
  C.hidden = !on; if (!on) return;
  setText($('pausedAt'), pausedAt ? `${pausedAt.file}:${pausedAt.line} · loop #${B0.step}` : `between loops · #${B0.step}`);
  const mem = B0.run ? B0.run.memory() : {};
  const pairs = Object.entries(mem).map(([k, v]) => [`st.${k}`, rtFmt(v)]);
  if (B0.cur && B0.run) { const p = B0.run.C.panel; p.knobs.forEach((k, i) => pairs.push([`knobs.${k.name}`, rtFmt(B0.run.A[B0.run.f.args[2].addr + i])])); }
  kv($('memView'), pairs.length ? pairs : [['st', '(empty)']]);
}
function stepLine() {
  if (target !== 'bench') return;
  if (!B0 && !benchMake()) return;
  benchPlay(false);
  const R = B0.run; if (!R) return;
  R.P.brk = B0.stepLines();
  const r = benchLoop(knobArray(R.C.panel, 'bench'));
  R.P.brk = B0.breaks && B0.breaks.size ? B0.breaks : undefined;
  if (r === 'paused' || r === 'marked') onPaused(r === 'marked'); else { pausedAt = null; pausedShow(); gutter(); highlight(); }
}
function stepLoop() {
  if (target !== 'bench') return;
  if (!B0 && !benchMake()) return;
  benchPlay(false);
  const R = B0.run, mid = R && R.paused; if (R && mid) R.P.brk = undefined;   // (from a breakpoint: the rest of this loop)
  const r = benchLoop(knobArray(R ? R.C.panel : null, 'bench'));
  if (R) R.P.brk = B0.breaks && B0.breaks.size ? B0.breaks : undefined;
  if (r === 'paused') onPaused(false); else { pausedAt = null; pausedShow(); gutter(); highlight(); }
}
function benchView() {
  const cv = $('benchView'); if (!B0 || !cv.offsetParent) return;
  const dpr = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const css = n => getComputedStyle(document.body).getPropertyValue(n).trim(), d = B0.drone, a = d.attitude(), cfg = B0.cfg;
  const span = Math.max(...cfg.motors.map(m => Math.hypot(m.x, m.y))) * 1.2, scale = (H - 30) / Math.max(0.8, (cfg.rope && cfg.rope.on ? cfg.rope.length : 0.6) + 0.3);
  const views = [{ title: 'from behind', h: d.p[1], ang: -a.roll, cx: W * 0.27 }, { title: 'from the side', h: d.p[0], ang: a.pitch, cx: W * 0.73 }];
  g.font = `10px ${css('--f-mono') || 'monospace'}`;
  for (const v of views) {
    const gy = H - 16, x0 = v.cx;
    g.strokeStyle = css('--line-strong'); g.lineWidth = 1; g.beginPath(); g.moveTo(x0 - W * 0.22, gy); g.lineTo(x0 + W * 0.22, gy); g.stroke();
    const x = x0 - v.h * scale, y = gy - d.p[2] * scale;
    if (cfg.rope && cfg.rope.on) { g.setLineDash(d.ropeTaut ? [] : [3, 3]); g.strokeStyle = css('--muted'); g.beginPath(); g.moveTo(x0, gy); g.lineTo(x, y); g.stroke(); g.setLineDash([]); }
    g.save(); g.translate(x, y); g.rotate(v.ang);
    const L = span * scale; g.strokeStyle = css('--ink'); g.lineWidth = 3; g.beginPath(); g.moveTo(-L, 0); g.lineTo(L, 0); g.stroke();
    g.fillStyle = css('--thrust'); for (const s of [-1, 1]) { g.fillRect(s * L - 5, -4, 10, 4); }
    g.restore();
    g.fillStyle = css('--muted'); g.textAlign = 'center'; g.fillText(v.title, x0, H - 3);
  }
  setText($('benchFacts'), `${(d.p[2] * 100).toFixed(0)} cm up · roll ${(a.roll * 180 / Math.PI).toFixed(1)}° · pitch ${(a.pitch * 180 / Math.PI).toFixed(1)}°`);
}

/* ── the drone: the bridge, the Pi, the ESP32's runtime ── */
let ws = null, helloT = 0, knobT = 0, knobSeq = 0;
// Two remotes, each with its link, what it heard and the program it was last given: the drone (the bridge's /lab:
// the Pi, the ESP32's runtime) and, inside LiftLab, its simulator (the same runtime, on the design's program).
let target = LL ? (LL.drone?.open()?'drone':'sim') : store.get('target', 'bench'), trArmed = false;   // (where the program runs: the bench, the drone, LiftLab's simulator)
if (target === 'sim' && !LL) target = 'bench';
// (inside LiftLab the drone is LiftLab's one link, drone-link.js: header → Connect to drone; its knobs go from there)
const LINKS = { drone: LL && LL.drone ? LL.drone : { open: () => !!(ws && ws.readyState === 1), send: b => ws && ws.readyState === 1 ? (ws.send(b), true) : false }, sim: LL ? LL.link : null };
const remote = () => target === 'sim' ? 'sim' : 'drone';
const linkOpen = (w = remote()) => !!(LINKS[w] && LINKS[w].open());
const wsSend = (b, w = remote()) => LINKS[w] ? LINKS[w].send(b) : false;
const newD = () => ({ bridge: false, piT: -1, telT: -1, flightT: -1, tel: null, info: null, whyN: -1, lastStep: 0, lastT: 0 });
const REM = { drone: { D: newD(), snap: null, build: null }, sim: { D: newD(), snap: null, build: null } };
let D = REM.drone.D, sentBuild = null;
function loadSent() {
  const sb = store.get('sent', null);
  if (sb && sb.files && sb.panel) { const snap = { files: sb.files, panel: sb.panel, constants: sb.constants }, C = rtCompile(snap); REM.drone.snap = snap; if (!C.errors.length) REM.drone.build = { C, files: sb.files, panel: C.panel }; }
  if (remote() === 'drone') { sentSnap = REM.drone.snap; sentBuild = REM.drone.build; }
}
loadSent();
// The design's program, as LiftLab has it now (on opening, after an undo, another design): the simulator's "sent"
function designIs(dp) {
  const snap = dp ? { files: { ...dp.files }, panel: dp.panel, constants: dp.constants } : null, C = snap && rtCompile(snap);
  REM.sim.snap = snap; REM.sim.build = C && !C.errors.length ? { C, files: snap.files, panel: C.panel } : null;
  if (target === 'sim') { sentSnap = REM.sim.snap; sentBuild = REM.sim.build; knobVal.sim = simKnobs(); knobsFor(sentBuild ? sentBuild.panel : build && build.C.panel); }
}
// The simulator's controls where they stand: starting from the panel's own would switch Arm off under a flying drone
function simKnobs() {
  const at = LL?.simKnobs?.() || {}, P = REM.sim.build?.panel, V = {};
  for (const k of P ? P.knobs : []) if (k.kind !== 'button' && k.kind !== 'pi' && Number.isFinite(at[k.name])) V[k.name] = at[k.name];
  return V;
}
function connect() {
  if (ws) { ws.close(); return; }
  const url = $('wsUrl').value.trim(); store.set('url', url);
  try { ws = new WebSocket(url); } catch (e) { sys(`can't open ${url}: ${e.message}`, true); return; }
  ws.binaryType = 'arraybuffer'; $('connBtn').textContent = 'Connecting…';
  knobVal.drone = {}; if (sentBuild) knobsSafe('drone');   // (the drone's knobs start off and down)
  ws.onopen = () => {
    REM.drone.D.bridge = true; REM.drone.D.tookOver = false; $('connBtn').textContent = 'Disconnect'; $('connBtn').classList.remove('primary');
    sys(`connected to the bridge at ${url}`);
    const hello = () => { if (!ws || ws.readyState !== 1) return; ws.send(new Uint8Array([0x68, 0, 0, 0])); const on = rtPageCover(REM.drone.build?.C, REM.drone.D.tel?.[T.PROG]); if (on) ctl(CTL.COVER, on, 'drone'); };
    hello(); helloT = bgTimer.every(hello, 1000);   // (bg-timer.js: on pace in a hidden tab)
    knobT = bgTimer.every(sendKnobs, 50);
  };
  ws.onmessage = ev => { if (typeof ev.data !== 'string') onFrom('drone', ev.data); };
  ws.onclose = () => {
    sys(REM.drone.D.bridge ? `the bridge connection closed: ${rtQuiet(REM.drone.build?.panel)}` : `couldn't reach the bridge at ${url} (is runner/ground/wifi_bridge.py running, and the FC lab page closed?)`, true);
    bgTimer.clear(helloT); bgTimer.clear(knobT); ws = null; REM.drone.D.bridge = false;
    $('connBtn').textContent = 'Connect'; $('connBtn').classList.add('primary');
  };
}
function frame(type, payload, w = remote()) {
  if (!linkOpen(w)) return false;
  const b = new Uint8Array(4 + payload.length); b[0] = 0x66; b[1] = type; b.set(payload, 4); return wsSend(b, w);
}
// every 50 ms to each remote that's there, whatever is on screen: the knobs are also the runtime's heartbeat (rt_hb)
function sendKnobs() {
  for (const w of ['drone', 'sim']) {
    if ((LL&&w!==target)||!linkOpen(w)) continue;
    const pb = REM[w].build, v = knobArray(pb ? pb.panel : null, w);
    const b = new ArrayBuffer(4 + 4 * v.length), dv = new DataView(b); dv.setUint32(0, ++knobSeq >>> 0, true); v.forEach((x, i) => dv.setFloat32(4 + 4 * i, x, true));
    frame(LINK.RT_IN, new Uint8Array(b), w);
  }
}
function askStatus() { const b = new Uint8Array([0x73, 0, 0, 0]); return wsSend(b, REC); }   // (lab_tap.h 's': RN_LINK_STATUS; its REPORT comes back)
function ctl(cmd, arg, w) { const b = new ArrayBuffer(arg != null ? 8 : 4), dv = new DataView(b); dv.setUint32(0, cmd, true); if (arg != null) dv.setUint32(4, arg >>> 0, true); return frame(LINK.RT_CTL, new Uint8Array(b), w); }
// A settings line for the ESP32: through dfb_pi's command port (`esp32 LINE`), which every dfb_pi has; its answer comes
// back as the ESP32's REPORT, in the lab's records.
function setting(s) {
  if (LL && LL.drone) return LL.drone.send(JSON.stringify({ command: 'esp32 ' + s }));
  if (!ws || ws.readyState !== 1) return false;
  ws.send(JSON.stringify({ command: 'esp32 ' + s })); return true;
}
const trParts = new Map();
// What a remote says, read as that remote's (its telemetry, its program's sites), whichever is on screen.
let REC = 'drone';
function onFrom(w, buf) {
  const d0 = D, b0 = sentBuild, s0 = sentSnap;
  D = REM[w].D; sentBuild = REM[w].build; sentSnap = REM[w].snap; REC = w;
  try { onBinary(buf); } finally { if (target !== w) { D = d0; sentBuild = b0; sentSnap = s0; } }
}
function onBinary(buf) {
  const b = new Uint8Array(buf), dv = new DataView(buf);
  if (b[0] === 0x69 && b.length >= 20) { D.info = { piece: dv.getUint32(4, true), cap: dv.getUint32(8, true), baud: dv.getUint32(12, true), uart: !!(dv.getUint32(16, true) & 1), flags: dv.getUint32(16, true) }; D.piT = nowS(); return; }
  if (b[0] === 0x5A) { D.sleep = rtSleepFrom(b) || D.sleep; D.piT = nowS(); return; }
  if (b[0] === 0x6d && b.length >= 12) { uploadMissing(dv.getUint32(4, true), dv.getUint32(8, true), b.subarray(12)); return; }
  if (b[0] !== 0x62) return;
  D.piT = nowS();
  let at = 4;
  for (let r = 0; r < b[1] && at + 8 <= b.length; r++) {
    const type = b[at], len = b[at + 2] | b[at + 3] << 8;
    if (at + 8 + len > b.length) break;
    onRecord(type, buf, at + 8, len);
    at += 8 + ((len + 3) & ~3);
  }
}
function onRecord(type, buf, off, len) {
  const text = () => new TextDecoder().decode(new Uint8Array(buf, off, len));
  if (type === LINK.TEXT) {
    const s = text(); if (/^pi program:/.test(s) && UP) UP.done = true; uploadHears(type, s);
    if (!LL) liftlabConsole.write(/^pi program: (?!none|\d+ bytes loaded)/.test(s) ? 'error' : 'info', 'Pi', s);
  }
  else if (type === LINK.EVENT || type === LINK.REPORT) { const s = text(); uploadHears(type, s); if (type === LINK.EVENT) { D.why = s; D.whyEvT = nowS(); }
    // how big a program it takes (its status: "runtime size: …"), checked as a program is sent
    { const z = rtSizeFrom(s); if (z) D.size = z; }
    // the runtime's status line ("runtime: PANIC; a program runs; WHY; step …"): its reason now, missed or not
    { const m = /^runtime: (?:PANIC|running); [^;]+; (.+?); step \d+/.exec(s); if (m) { D.why = m[1]; return; } }
    if (!LL) liftlabConsole.runtime('ESP32', s); }
  else if (type === LINK.TELEM) D.flightT = nowS();
  else if (type === LINK.PI_TEL && len >= 4 * T.S) { D.piTel = new Float32Array(buf.slice(off, off + (len & ~3))); D.piTelT = nowS(); }
  else if (type === LINK.PI_KNOBS && !LL) {   // it flies, and no page had its knobs: taken over as they are (in LiftLab: dlTakeOver)
    if (D.tookOver) return; D.tookOver = true;
    if (sentBuild && rtAdoptKnobs(sentBuild.panel, knobVal.drone, new Float32Array(buf.slice(off, off + (len & ~3))))) { if (target === 'drone') knobsFor(knobPanel); sys('the drone was flying without a page: its switches and sliders are shown here as it has them'); }
    else sys('the drone is flying a program this page doesn\'t have: its switches stay as they are on the drone until you move one here', true);
  }
  else if (type === LINK.PI_WHY) { const s = text(); D.piWhy = s; if (!LL) liftlabConsole.runtime('Pi program', s); }
  else if (type === LINK.PI_LOG) {
    const dv = new DataView(buf, off, len), b = sentBuild;
    for (let q = 0; q + 8 <= len;) {
      const step = dv.getUint32(q, true), site = dv.getUint16(q + 4, true), nf = dv.getUint16(q + 6, true);
      logRecord(b, REC, step, null, site, new Float32Array(buf.slice(off + q + 8, off + q + 8 + nf * 4)), true);
      q += 8 + nf * 4;
    }
  }
  else if (type === LINK.RT_TEL && len >= 4 * T.S) onTel(new Float32Array(buf.slice(off, off + (len & ~3))));
  else if (type === LINK.RT_LOG) {
    const dv = new DataView(buf, off, len), b = sentBuild;
    for (let q = 0; q + 8 <= len;) {
      const step = dv.getUint32(q, true), site = dv.getUint16(q + 4, true), nf = dv.getUint16(q + 6, true);
      const f = new Float32Array(buf.slice(off + q + 8, off + q + 8 + nf * 4));
      const S = b && b.C.sites[site];
      if (S) logRecord(b, REC, step, D.lastT + (step - D.lastStep) / 1000, site, f);
      q += 8 + nf * 4;
    }
  } else if (type === LINK.RT_TRACE && len >= 8) {
    const dv = new DataView(buf, off, len), id = dv.getUint32(0, true), k = dv.getUint16(4, true), np = dv.getUint16(6, true);
    let T0 = trParts.get(id); if (!T0) { T0 = { got: 0, parts: [] }; trParts.set(id, T0); }
    T0.parts[k] = new Uint8Array(buf.slice(off + 8, off + len)); T0.got++;
    if (T0.got === np) { trParts.delete(id); droneTrace(T0.parts); }
  }
}
function droneTrace(parts) {
  let n = 0; for (const p of parts) n += p.length;
  const all = new Uint8Array(n); let at = 0; for (const p of parts) { all.set(p, at); at += p.length; }
  const dv = new DataView(all.buffer), b = sentBuild; if (!b) return;
  for (let q = 0; q + 8 <= all.length;) {
    const step = dv.getUint32(q, true), bytes = dv.getUint32(q + 4, true), recs = [];
    for (let r = q + 8; r + 12 <= q + 8 + bytes;) {
      const site = dv.getUint16(r, true), kind = all[r + 2], steps = dv.getUint32(r + 4, true), nf = dv.getUint16(r + 8, true);
      const S = b.C.sites[site], f = new Float32Array(all.buffer.slice(r + 12, r + 12 + nf * 4));
      recs.push({ kind, site, steps, vals: S ? splitFloats(S, f) : [] });
      r += 12 + nf * 4;
    }
    traceAdd({ src: REC, step, t: D.lastT + (step - D.lastStep) / 1000, recs, build: b, marked: recs.some(x => x.kind === 2) });
    q += 8 + bytes;
  }
  dock('trace');
}
function onTel(f) {
  D.telT = nowS(); D.tel = f; D.lastStep = f[T.STEP]; D.lastT = f[T.TIME];
  uploadSeen(f);
  // its reason changed (a stop while the page was away, say): ask for the status line, which says it
  const wn = f[T.WHY]; if (wn !== D.whyN) { const first = D.whyN == null; if (first) D.size = null; D.whyN = wn; if (first || nowS() - (D.whyEvT || 0) > 0.5) askStatus(); }
  const nOut = f[T.NOUT] | 0, nShow = f[T.NSHOW] | 0, s = Array.from(f.subarray(T.S, T.S + S_N));
  const out = Array.from(f.subarray(T.S + S_N, T.S + S_N + nOut)), show = Array.from(f.subarray(T.S + S_N + nOut, T.S + S_N + nOut + nShow));
  const t = f[T.TIME], names = sentBuild ? sentBuild.panel.show : show.map((_, i) => `show ${i + 1}`);
  D.scopeN = (D.scopeN || 0) + 1;
  if (D.scopeN % 2 === 0 && REC === target) {
    names.forEach((n, i) => i < show.length && scopePut(n, t, show[i])); out.forEach((v, i) => scopePut(`out ${i + 1}`, t, v));
    ['x', 'y', 'z'].forEach((a, i) => { scopePut('gyro ' + a, t, s[1 + i]); scopePut('acc ' + a, t, s[4 + i]); });
    if (s[17] > 0) scopePut('vbatt', t, s[17]);
  }
  D.view = { s, out, show, names, flags: f[T.FLAGS] | 0 };
}

/* ── sending a program (lab_tap.h: pieces, 'g', the missing list, then the ESP32's words) ── */
let U = null;
function send() {
  if (!build && !compile()) { sys('the project doesn\'t compile: see Problems', true); dock('problems'); return; }
  if (target === 'sim') return saveToDesign();
  if (!linkOpen()) { sys('connect to the bridge first', true); return; }
  if (U && !U.done) { sys('a program is still on its way', true); return; }
  if (nowS() - D.telT > fresh(2) && !asleep()) { if (D.flightT > 0 && nowS() - D.flightT < 2) { const m = 'the ESP32\'s software is an old one: install the new one first (Computers → Install, over USB)'; sys(m, true); stateBadge('Old software', 'panic', m, true); return; } if (!confirm('The ESP32\'s runtime isn\'t heard (no telemetry). Send anyway?')) return; }
  const inCode = what => { try { return LL?.[what] ? LL[what]() : { img: null, errors: [] }; } catch (e) { return { img: null, errors: [{ file: what, reason: e.message }] }; } };   // (the design's, as it is now)
  const dv = inCode('drivers'), mt = inCode('motors'), { up, why: no } = rtPacked(build.C, build.img, dv, mt, D.size);   // (the program, and the sensors' and motors' drivers in code)
  if (no) { if (!D.size) askStatus(); sys(no, true); return; }
  { const why = build.piImg ? rtPiCapWhy({ bytes: build.piBytes, words: build.C.pi.P.code.length }, D.info && D.info.cap) : ''; if (why) { sys(why, true); return; } }   // (before the ESP32's half goes)
  { const why = rtKnobCapWhy(build.C.panel, D.info); if (why) { sys(why, true); return; } }
  const live = D.tel && !((D.tel[T.FLAGS] | 0) & 1);
  if (live && !confirm('The drone\'s program is running: its motors may be turning.\nThe new one runs beside it for a second, then takes over.\n\nSend it now?')) return;
  const b = build;
  U = { id: (Math.random() * 0xffffffff) >>> 0, img: up, piece: (D.info && D.info.piece) || 1024, tries: 0, done: false, t: nowS(), b,
        prog: rtImageId(b.img), prog0: D.tel ? D.tel[T.PROG] | 0 : 0 };   // (the program's id, as the ESP32's telemetry gives it; the one it ran)
  pieces(null); go();
  sys(`sending ${up.length} bytes in ${Math.ceil(up.length / U.piece)} pieces` + (dv.img || mt.img ? ` (drivers in code: ${[dv.img && 'sensors ' + dv.img.length, mt.img && 'motors ' + mt.img.length].filter(Boolean).join(', ')})` : ''));
  U.timer = setInterval(() => { if (U.done) return clearInterval(U.timer); const takes = LL?.drone?.takes?.(b.img.length) || 0; if (nowS() - U.t > 15 + takes) { U.done = true; clearInterval(U.timer); sys('no word from the ESP32 about the program', true); } else if (!U.accepted && nowS() - U.t > takes + 1.5 * (U.tries + 1)) { U.tries++; go(); } }, 300);
}
// The simulator: the project goes into the design (LiftLab keeps it, with its undo), and the simulated drone flies it
// from the ground, as a drone that was just given it: the runtime holds the outputs until Run.
function saveToDesign() {
  const b = build, snap = projPart(P0);
  if (!LL.save(snap)) { sys('LiftLab didn\'t take the program', true); return; }
  const now = LL.project(); if (now && now.constants !== P0.constants && designKey(now) !== designKey(snap)) { P0.constants = now.constants; saved(); if (cur === '#constants') open(cur); compile(); }   // (the design's settings in it)
  store.set('base', designKey(now || snap)); designIs(now || snap);
  sys(`saved to the design: ${Object.keys(snap.files).length} functions, ${b.bytes.toLocaleString()} bytes; the simulated drone starts again on the ground with it (Run when ready)`);
}
function header(kind, extra = 0) { const h = new Uint8Array(12 + extra), dv = new DataView(h.buffer); h[0] = kind; dv.setUint32(4, U.id, true); dv.setUint32(8, U.img.length, true); return { h, dv }; }
function pieces(bits) {
  const n = Math.ceil(U.img.length / U.piece);
  for (let k = 0; k < n; k++) { if (bits && (bits[k >> 3] >> (k & 7)) & 1) continue; const off = k * U.piece, data = U.img.subarray(off, Math.min(U.img.length, off + U.piece)), { h, dv } = header(0x70, 4 + data.length); dv.setUint32(12, off, true); h.set(data, 16); wsSend(h); }
}
function go() { wsSend(header(0x67).h); }
function uploadMissing(id, total, bits) { if (UP && !UP.done && id === UP.id) { UP.pieces(bits); UP.go(); return; } if (!U || U.done || id !== U.id || total !== U.img.length) return; if (++U.tries > 8) { U.done = true; sys('pieces keep getting lost on the way to the Pi', true); return; } pieces(bits); go(); }
function uploadHears(type, s) {
  if (!U || U.done) return;
  if (type === LINK.TEXT && /^program:/.test(s)) { if (/to the ESP32/.test(s)) U.accepted = true; else if (/all of it went/.test(s)) U.wentT = nowS(); else U.done = true; return; }
  if (type !== LINK.EVENT) return;
  if (/^checked and self-tested/.test(s)) uploadTook();
  if (/^(program started|swapped)/.test(s)) uploadRuns();
  else if (/^rejected/.test(s) || /was rejected/.test(s)) { U.done = true; clearInterval(U.timer); }
}
// The ESP32 has it: its logs and traces are read with this build from now on, and LiftLab's panels drive it
function uploadTook() {
  if (U.took) return; U.took = true;
  REM.drone.build = { C: U.b.C, files: U.b.files, panel: U.b.C.panel };
  REM.drone.snap = { files: U.b.files, panel: U.b.panelSrc, constants: U.b.constantsSrc }; store.set('sent', REM.drone.snap);
  if (LL && LL.drone) LL.drone.sent(REM.drone.snap);
  if (remote() === 'drone') { sentBuild = REM.drone.build; sentSnap = REM.drone.snap; }
  // What the drone runs is the design's too (Send saves): the simulator, the Usage panel and the next opening of the lab
  // have it, not the version saved before
  if (LL) {
    const snap = REM.drone.snap;
    if (designKey(snap) !== designKey(LL.project())) {
      if (LL.save(snap)) { store.set('base', designKey(snap)); designIs(snap); sys('saved to the design too: the simulator flies it after you disconnect'); }
      else sys('the drone has it, but LiftLab didn\'t save it to the design (no drone selected?)', true);
    }
  }
  knobVal.drone = {}; knobsSafe('drone'); if (target === 'drone') knobsFor(REM.drone.build.panel);
}
// It runs it: then the Pi's program (or none)
function uploadRuns() {
  uploadTook(); U.done = true; clearInterval(U.timer);
  const upload = U; setTimeout(() => { if (U === upload) sendPi(upload.b); }, 100);
}
// Its telemetry names the program it runs. Its word that it took the new one is an event, one datagram over Wi-Fi,
// and can be lost: the telemetry saying the new program's id says the same (a program the same as the one it ran:
// once it has all of it and had time to check it).
function uploadSeen(f) {
  if (!U || U.done || (f[T.PROG] | 0) !== U.prog) return;
  if (U.prog0 === U.prog && !(U.wentT && nowS() - U.wentT > 2)) return;
  sys('the ESP32 runs the new program (its telemetry says so; its own word got lost on the way)');
  uploadRuns();
}
// The Pi's program after the ESP32's: its image and layout ('g' 1, pi_rt.h), or 'g' 1 with nothing: none.
let UP = null;
function sendPi(b) {
  if (!b.piImg) { const h = new Uint8Array(12); h[0] = 0x67; h[1] = 1; wsSend(h); return; }
  { const why = D.info && rtCoverWhy(b.C.panel, D.info.flags); if (why) sys(why, true); }
  UP = { id: (Math.random() * 0xffffffff) >>> 0, img: b.piImg, piece: (D.info && D.info.piece) || 1024, lay: rtPiLayoutBytes(b.C.pi.layout), tries: 0, done: false, t: nowS() };
  const n = Math.ceil(UP.img.length / UP.piece);
  UP.pieces = bits => { for (let k = 0; k < n; k++) { if (bits && (bits[k >> 3] >> (k & 7)) & 1) continue; const off = k * UP.piece, data = UP.img.subarray(off, Math.min(UP.img.length, off + UP.piece)), h = new Uint8Array(16 + data.length), hv = new DataView(h.buffer); h[0] = 0x70; hv.setUint32(4, UP.id, true); hv.setUint32(8, UP.img.length, true); hv.setUint32(12, off, true); h.set(data, 16); wsSend(h); } };
  const go = UP.go = () => { const h = new Uint8Array(12 + UP.lay.length), hv = new DataView(h.buffer); h[0] = 0x67; h[1] = 1; hv.setUint32(4, UP.id, true); hv.setUint32(8, UP.img.length, true); h.set(UP.lay, 12); wsSend(h); };
  UP.pieces(null); go(); sys(`sending the Pi's program: ${UP.img.length} bytes`);
  const again = nowS() + (LL?.drone?.takes?.(UP.img.length) || 0); UP.timer = setInterval(() => { if (!UP.done && nowS() < again) return; if (UP.done || ++UP.tries > 6) { clearInterval(UP.timer); if (!UP.done) sys('no word from the Pi about its program: send again. If it stays so, ' + RT_PI_UPDATE, true); return; } go(); }, 1500);
}

/* ── where it runs ── */
function syncTarget(){
  if(!LL)return;
  const next=LL.drone?.open()?'drone':'sim';
  if(next===target)return;
  // Never carry pending transfers or stale telemetry across a connection change.
  for(const upload of [U,UP])if(upload){upload.done=true;clearInterval(upload.timer);}
  U=UP=null;
  REM.drone.D=newD();
  if(next==='drone')droneIs();
  setTarget(next);
}
function setTarget(t) {
  if(LL)t=LL.drone?.open()?'drone':'sim';
  target = t; if(!LL)store.set('target',t);
  for (const b of $('targetSeg').children) b.setAttribute('aria-pressed', String(b.dataset.t === t));
  if (t !== 'bench') { const R = REM[remote()]; D = R.D; sentSnap = R.snap; sentBuild = R.build; }
  $('connForm').hidden = t !== 'drone' || !!(LL && LL.drone); $('pills').hidden = t !== 'drone'; $('espCard').hidden = $('sleepCard').hidden = t !== 'drone';
  $('benchCtl').hidden = t !== 'bench'; $('benchCard').hidden = t !== 'bench';
  $('goBtn').textContent = t === 'bench' ? 'Load changes on the bench' : t === 'sim' ? 'Save changes to the design' : 'Send changes to the drone';
  $('goBtn').title = t === 'sim' ? 'Compile the whole project and make it the design\'s program: the simulator flies it (⌘⇧↵)' : 'Compile the whole project and send it (⌘⇧↵)';
  $('discardBtn').title = t === 'bench' ? 'Go back to what the bench last loaded' : t === 'sim' ? 'Go back to the design\'s program' : 'Go back to what the drone was last sent';
  $('stateBadge').querySelector('.k').textContent = t === 'bench' ? 'Bench drone' : t === 'sim' ? 'Simulator' : 'Drone'; chgKey = '';
  $('traceAsk').hidden = t !== 'drone';
  if (t !== 'bench' && benchRun) benchPlay(false);
  knobsFor(t !== 'bench' ? (sentBuild ? sentBuild.panel : build && build.C.panel) : (B0 && B0.run ? B0.run.C.panel : build && build.C.panel));
  $('outputs').textContent = ''; pausedShow();
}
function panicAll(fromHost) {
  let any = false;
  if (B0) { B0.ctl('panic'); knobsSafe('bench'); any = true; }
  for (const w of ['drone', 'sim']) if (linkOpen(w)) { ctl(CTL.PANIC, null, w); knobsSafe(w); any = true; }
  sys(any ? 'motors stopped: the switches off, the sliders down' : 'stop: nothing is running', false);
}
function clearPanic() {
  if (target === 'bench') { if (!B0) return; if (B0.run && B0.run.stopped) B0.ctl('restart'); B0.ctl('clear'); sys('bench: ' + rtSay(B0.why)); }
  else {
    const st = D.view && (D.view.flags & 2); if (st) ctl(CTL.RESTART);
    if (D.piTel && nowS() - D.piTelT < 1.5 && (D.piTel[T.FLAGS] & 2)) ctl(CTL.RESTART, PI_ONLY);   // (the Pi's program failed: it restarts alone)
    if (!ctl(CTL.CLEAR)) sys('not connected', true);
  }
}

/* ── the refresh: the views, ten times a second ── */
function refresh() {
  if (target === 'bench') {
    if (B0) {
      const [lab, cls, line, warn] = stateOf(!!B0.run, B0.run && B0.run.stopped, B0.panic, B0.why);
      stateBadge(benchRun ? lab : `${lab} · paused`, cls, 'bench: ' + line, warn);
      runBtn(!!B0.run && (B0.panic || B0.run.stopped), B0.run && B0.run.stopped);
      showOutputs(B0.sent, B0.safe(), B0.panic);
      const pp = B0.piRun ? B0.run.C.panel.pi.show : [];
      showVals((B0.run ? B0.run.C.panel.show : []).concat(pp.map(n => 'pi.' + n)), B0.show.concat(pp.map((_, i) => B0.pi.show[i])));
      piShow(B0.piRun ? stateOf(true, B0.pi.stopped, B0.pi.panic, B0.pi.why) : null, B0.piRun ? Object.fromEntries(B0.piRun.C.pi.layout.sets.map((x, i) => [x.name, B0.pi.out[i]])) : null);
      showSensors(B0.traces.length ? B0.traces[B0.traces.length - 1].s : B0.drone.sensors(B0.panic, B0.cfg.motors.length));
      benchView();
    } else { stateBadge('–', '', 'bench: Load on the bench puts the program on a simulated drone (the bench file); then Play, and Run', false); runBtn(false); }
  } else {
    if (LL && LL.drone) REM.drone.D.bridge = LL.drone.open();
    const live = nowS() - D.telT < fresh() && !asleep(), v = D.view;
    if (live && v) {
      const panic = v.flags & 1, stopped = v.flags & 2, prog = v.flags & 4;
      const [lab, cls, line, warn] = stateOf(prog, stopped, panic, D.why);
      stateBadge(lab, cls, (target === 'sim' ? 'simulator: ' : 'drone: ') + line, warn);
      runBtn(!!prog && (panic || stopped), stopped);
      showOutputs(v.out, null, panic); showSensors(v.s);
      const b = sentBuild, pt = D.piTel && nowS() - D.piTelT < 1.5 && b && b.C.pi ? D.piTel : null;
      const pn = pt ? b.C.panel.pi.show : [], pno = pt ? pt[T.NOUT] | 0 : 0, pvals = pt ? Array.from(pt.subarray(T.S + S_N + pno, T.S + S_N + pno + (pt[T.NSHOW] | 0))) : [];
      showVals(v.names.concat(pn.map(n => 'pi.' + n)), v.show.concat(pn.map((_, i) => pvals[i])));
      piShow(pt ? stateOf(pt[T.FLAGS] & 4, pt[T.FLAGS] & 2, pt[T.FLAGS] & 1, D.piWhy) : b && b.C.pi ? ['–', '', 'not heard. If it stays so, ' + RT_PI_UPDATE, true] : null,
             pt ? Object.fromEntries(b.C.pi.layout.sets.map((x, i) => [x.name, pt[T.S + S_N + i]])) : null);
    } else if (asleep()) {
      stateBadge('Sleeping', '', 'drone: the ESP32 sleeps while no program runs: Run or Send wakes it', false); piShow(null, null);
      runBtn(!v || !!(v.flags & 4), !!v && !!(v.flags & 2));
    } else runBtn(false), piShow(null, null), stateBadge('–', '', D.flightT > 0 && nowS() - D.flightT < 2 ? 'the ESP32\'s software is an old one: install the new one first (Computers → Install, over USB)' : target === 'sim' ? (LL.why() || 'the simulator isn\'t running the program yet') : D.bridge ? 'waiting to hear from the ESP32' : LL && LL.drone ? 'not connected: LiftLab\'s Ground tab → Connect to drone' : 'not connected: Connect, with wifi_bridge.py running', false);
    pills(); sleepShow();
  }
  changesShow();
  scopeDraw();
}
// The Pi's program: its state on a line of its own, and the knobs it sets, in the panel.
function piShow(st, vals) {
  const L = $('piLine');
  if (!st) { L.hidden = true; } else {
    L.hidden = false;
    const line = st[0] === 'Ready' ? 'it runs; the knobs it sets stay at their panel values until Run' : st[0] === 'Running' ? 'its values go to the flight controller\'s knobs' : (st[2] || '');
    const t = `the Pi's program: ${st[0]} · ${line}`;
    if (L.textContent !== t) L.textContent = t; L.className = 'ide-why ide-piwhy' + (st[3] ? ' warn' : '');
  }
  for (const v of document.querySelectorAll('[data-pik]')) setText(v, vals && vals[v.dataset.pik] != null ? rtFmt(+(+vals[v.dataset.pik]).toFixed(4)) : '–');
}
// Run: enabled when there is a program whose outputs are held (ready or halted), or that failed (it restarts it)
function runBtn(on, restart) {
  const b = $('clearBtn'); b.disabled = !on;
  const t = restart ? 'Restart & run' : 'Run'; if (b.textContent !== t) b.textContent = t;
}
// The ESP32's light sleep, as the Pi keeps it (runner/pi/esp_sleep.h)
const asleep = () => target === 'drone' && !!(D.sleep && D.sleep.sleeping && nowS() - D.piT < 3);
const sleepUi = sleepRow(wsSend, { el, setText }); $('sleepCard').append(sleepUi.node);
function sleepShow() {
  if (target !== 'drone') return;
  const heard = linkOpen() && nowS() - D.piT < 3;
  sleepUi.show(heard ? D.sleep : null, heard ? D.info : null, !!D.view && !(D.view.flags & 3) && !!(D.view.flags & 4));
}
let pillsKey = '';
function pills() {
  const P = $('pills');
  const pi = nowS() - D.piT < fresh(3), rt = nowS() - D.telT < fresh(), fl = nowS() - D.flightT < 2;
  const nap = asleep(), key = [D.bridge, pi, rt, fl, nap].join();   // (rebuilt only when it changes: a button rebuilt under the mouse never gets its click)
  if (key === pillsKey) return; pillsKey = key; P.textContent = '';
  const pill = (t, cls, title) => el('span', { class: 'lab-pill ui-chip ' + cls, title: title || '', text: t });
  P.append(pill('Bridge', D.bridge ? 'good' : 'bad'), el('span', { class: 'sep', text: '→' }), pill('Pi', pi ? 'good' : D.bridge ? 'bad' : ''), el('span', { class: 'sep', text: '→' }),
    pill(nap ? 'ESP32 asleep' : rt ? 'ESP32 runtime' : fl ? 'ESP32: old firmware' : 'ESP32', nap ? '' : rt ? 'good' : fl ? 'warn' : pi ? 'bad' : '', rt ? '' : fl ? 'It runs the flight firmware from before the runtime: flash the new firmware (LiftLab\'s installer, over USB)' : ''));
}

/* ── the dock ── */
function dock(p) {
  for (const b of $('dockTabs').querySelectorAll('[role="tab"]')) b.setAttribute('aria-selected', String(b.dataset.p === p));
  for (const d of document.querySelectorAll('.ide-pane')) d.hidden = d.dataset.p !== p;
  for (const t of document.querySelectorAll('.ide-dock-tools')) t.hidden = t.dataset.for !== p;
  if (p === 'trace') traceShow();
}
function showProblems() {
  const L = $('problems'); L.textContent = '';
  if (!problems.length) L.append(el('li', { class: deadWhy ? '' : 'ok', text: deadWhy ? `It compiles, but ${deadWhy}.` : 'No problems: it compiles.' }));
  for (const p of problems) L.append(el('li', { onclick: () => goTo(p.file, p.line) }, el('b', { text: `${p.file.replace('#', '')}${p.line ? ':' + p.line : ''}` }), '  ', p.reason));
  setText($('nProblems'), problems.length ? String(problems.length) : '');
  highlight();
}

/* ── the library ── */

/* ── the library: functions of your own, for any project ── */
function libList() {
  const L = $('libList'); if (!L) return; L.textContent = '';
  const all = LIBR.all(), names = Object.keys(all).sort();
  if (!names.length) L.append(el('li', { class: 'sep', text: 'Nothing yet' }));
  for (const n of names) {
    const key = 'lib:' + n, inProj = P0.files[n] != null, same = inProj && P0.files[n] === all[n];
    const li = el('li', { role: 'option', 'aria-selected': String(cur === key), tabindex: '0', title: rtFnAbout(all[n]) || n },
      el('span', { class: 'ico', text: 'ƒ' }), el('span', { class: 'nm', text: n }),
      inProj ? el('span', { class: 'ide-lib-in', text: same ? 'in project' : 'differs', title: same ? 'The project has this function as it is here' : 'The project has its own ' + n + ': + replaces it with this one' }) : null,
      el('button', { class: 'act', type: 'button', title: inProj ? (same ? 'In the project already' : 'Put this one in the project, in place of its ' + n) : 'Put it in the project', 'aria-label': 'Add ' + n + ' to the project', text: '+', onclick: e => { e.stopPropagation(); libUse(n); } }),
      el('button', { class: 'act', type: 'button', title: 'Rename', 'aria-label': 'Rename ' + n, text: '✎', onclick: e => { e.stopPropagation(); libRename(n); } }),
      el('button', { class: 'act', type: 'button', title: 'Remove from the library', 'aria-label': 'Remove ' + n + ' from the library', text: '×', onclick: e => { e.stopPropagation(); libDrop(n); } }));
    li.addEventListener('click', () => open(key)); li.addEventListener('keydown', e => { if (e.key === 'Enter') open(key); });
    L.append(li);
  }
  const keep = $('libKeep'), fn = !SPECIAL[cur] && !isLib(cur) && cur !== 'tick' && cur !== 'pi';
  keep.disabled = !fn; keep.title = fn ? `Keep ${cur} in the library, for any project` : 'Open one of the project\'s functions to keep it in the library';
}
// Into the project: the function, and the library's functions it calls that the project hasn't got
function libUse(name) {
  const all = LIBR.all(), add = [], seen = new Set();
  const walk = n => { if (seen.has(n)) return; seen.add(n); add.push(n); for (const m of rtCallsIn(all[n], Object.keys(all))) if (m !== n && P0.files[m] == null) walk(m); };
  walk(name);
  if (P0.files[name] != null && P0.files[name] !== all[name] && !confirm(`The project has its own ${name}. Put the library's in its place?`)) return;
  for (const n of add) P0.files[n] = all[n];
  saved(); fileList(); libList(); compileSoon();
  sys(`in the project: ${add.join(', ')}`);
}
function libKeep() {
  const n = cur; if (SPECIAL[n] || isLib(n) || n === 'tick' || n === 'pi') return;
  if (LIBR.get(n) != null && LIBR.get(n) !== P0.files[n] && !confirm(`The library has a ${n} already. Keep this one in its place?`)) return;
  LIBR.set(n, P0.files[n]); libList(); sys(`${n} kept in the library`);
}
function libNew() {
  const name = (prompt('The library function\'s name (letters, digits and _, not starting with a digit):', '') || '').trim();
  if (!name) return; const why = nameProblem(name, true); if (why) return alert(why);
  LIBR.set(name, `function ${name}(x) {\n  // What it does, in a line: the Library and the reference show it.\n  return x;\n}\n`); open('lib:' + name);
}
function libRename(n) {
  const name = (prompt(`Rename the library's ${n} to:`, n) || '').trim();
  if (!name || name === n) return; const why = nameProblem(name, true); if (why) return alert(why);
  const all = LIBR.all(), re = new RegExp(`\\b${n}(\\s*\\()`, 'g');
  for (const k of Object.keys(all)) all[k] = all[k].replace(re, `${name}$1`);
  all[name] = all[n]; delete all[n]; store.set('lib', all);
  if (cur === 'lib:' + n) cur = 'lib:' + name;
  open(cur);
}
function libDrop(n) {
  if (!confirm(`Remove ${n} from the library? Projects that have it keep their copy.`)) return;
  LIBR.drop(n); if (cur === 'lib:' + n) cur = 'tick'; open(cur);
}

/* ── what the open function can use (rt-program.js rtContext): beside the code ── */
let ctxKey = '';
function ctxShow() {
  const box = $('ctxList'); if (!box) return;
  const q = $('ctxFind').value.trim().toLowerCase();
  const key = JSON.stringify([cur, q, P0.panel, P0.constants, Object.keys(P0.files), isLib(cur) || SPECIAL[cur] ? '' : rtFnSig(cur, srcOf(cur))]);
  if (key === ctxKey) return; ctxKey = key; box.textContent = '';
  setText($('ctxWhere'), SPECIAL[cur] ? '' : `in ${isLib(cur) ? cur.slice(4) : cur}`);
  if (SPECIAL[cur]) { box.append(el('p', { class: 'ide-build', text: cur === '#panel' ? 'knobs: [{ name, kind: "slider" | "switch" | "button", label, min, max, step, value, stick, test, keep, from, tag, filter }], tags: [{ name, tab: "control" | "tuning" | "lab", about, constants: { name: "what it is" } }], show: [names], pi: { show, hz }, attitude: { roll, pitch, units }' : cur === '#constants' ? 'JSON: each name is C.name in the functions. Their groups and what they are: the panel\'s tags' : 'JSON: the bench drone\'s mass, motors, ESCs, sensors and rope' })); return; }
  const name = isLib(cur) ? cur.slice(4) : cur, files = isLib(cur) ? { ...P0.files, [name]: srcOf(cur) } : P0.files;
  const groups = rtContext({ files, panel: build ? build.C.panel : P0.panel, constants: P0.constants }, name, { library: isLib(cur) });
  const match = r => !q || (r[0] + ' ' + r[1]).toLowerCase().includes(q);
  for (const [title, rows] of groups) {
    const shown = rows.filter(match); if (!shown.length) continue;
    const dl = el('dl');
    for (const [code, about, ins] of shown) dl.append(el('dt', {}, code ? el('button', { type: 'button', class: 'ide-ctx-ins', title: 'Put it in the code at the cursor', text: code, onclick: () => ctxInsert(ins || code) }) : null), el('dd', { text: about }));
    box.append(el('h3', { text: title }), dl);
  }
  if (!box.childElementCount) box.append(el('p', { class: 'ide-build', text: 'Nothing matches.' }));
}
// At the cursor: a name as it's written (a call opens its parentheses, its arguments selected)
function ctxInsert(code) {
  const ta = $('code'); ta.focus();
  const m = code.match(/^([\w.$]+)\((.*)\)$/), text = m ? `${m[1]}(${m[2] === '…' ? '' : m[2]})` : code.replace(/: \[ … \]$/, ': []');
  const at = ta.selectionStart; document.execCommand('insertText', false, text);
  if (m && m[2] && m[2] !== '…') { const a = at + m[1].length + 1; ta.setSelectionRange(a, a + m[2].length); }
}

/* ── wiring the page ── */
$('wsUrl').value = store.get('url', `ws://${LL_DEFAULTS.site.bridge.host}:${LL_DEFAULTS.site.bridge.port}/lab`);
$('connForm').addEventListener('submit', e => { e.preventDefault(); connect(); });
for (const b of $('targetSeg').children) b.addEventListener('click', () => setTarget(b.dataset.t));
$('newFn').addEventListener('click', newFn);
if (LL && LL.remove) {
}
// A program from elsewhere, with the motor pulses and the battery limit of the design it goes into
const linked = p => LL?.linked ? LL.linked(p) : p;
const LOAD_NAMES = { 'esc.stop': 'stop pulse', 'esc.min': 'start pulse', 'esc.max': 'full-throttle pulse', 'battery.low': 'low battery limit' };
const fnCount = p => { const n = Object.keys(p.files).length; return `${n} function${n === 1 ? '' : 's'}`; };

/* ── Load: another program in place of this one ── */
// The list: the person's own presets (program-shelf.js), a file they opened, LiftLab's (defaults/, with the starter it
// works out from this design's motors in place of the plain one). One is picked, it says what changes, and Load does it.
// list: [{ id, name, about, project, kind: 'own' | 'file' | 'default', fresh: nothing of yours stays at first }];
// touched: the person set the ticks, so they stay as they are for whatever is picked
const LOAD = { list: [], pick: null, r: null, of: null, touched: false };
const LOAD_KINDS = [['own', 'Yours'], ['file', 'From a file'], ['default', 'LiftLab\'s']];
async function loadOwn() {
  const when = t => new Date(t).toLocaleString([], { day: 'numeric', month: 'short', hour: '2-digit', minute: '2-digit' });
  return (await PROGRAM_SHELF.list()).map(p => ({ id: p.id, name: p.name, about: `Saved ${when(p.saved)} · ${fnCount(p.project)}`, project: linked(p.project), kind: 'own' }));
}
async function loadDefaults() {
  const d = await rtDefaults(true), own = LL?.starter?.(), list = d.programs.map(p => ({ ...p, project: linked(p.project), kind: 'default' })), at = list.findIndex(p => p.id === d.starter);
  if (own) list.splice(at < 0 ? list.length : at, at < 0 ? 0 : 1, { id: 'design-starter', name: 'This drone\'s starter', about: 'The controls go straight to its motors: the rest is yours to write.', project: own, kind: 'default' });
  DEF = d; return list;
}
function loadSay(text) { $('loadSay').textContent = text; $('loadSay').hidden = !text; }
async function loadAsk() {
  const [own, ours] = await Promise.allSettled([loadOwn(), loadDefaults()]), no = [];
  if (own.status === 'rejected') no.push(`Your presets can't be read in this browser (${own.reason.message}).`);
  if (ours.status === 'rejected') no.push(`LiftLab's programs didn't load (${ours.reason.message}).`);
  if ($('loadDlg').open) return;
  LOAD.list = [...(own.value || []), ...(ours.value || [])]; LOAD.pick = rtMadeFrom(P0, LOAD.list); LOAD.touched = false;
  loadSay(no.join(' ')); loadList(); $('loadDlg').showModal();
  $('loadList').querySelector('input:checked')?.scrollIntoView({ block: 'nearest' });
}
function loadList() {
  const like = rtMadeFrom(P0, LOAD.list), is = like && rtSame(Object.entries(like.project.files).sort(), Object.entries(P0.files).sort());
  const row = p => {
    const i = el('input', { type: 'radio', name: 'loadPick', value: p.id }); i.checked = p === LOAD.pick; i.addEventListener('change', () => { LOAD.pick = p; loadShow(); });
    const opt = el('label', { class: 'ide-prog-opt ui-option' }, i, el('span', {}, el('b', { text: p.name }), p === like ? el('em', { text: is ? 'what you have' : 'closest to yours' }) : null, el('small', { text: p.about })));
    if (p.kind !== 'own') return opt;
    // (pressed twice: the first asks)
    const del = el('button', { class: 'btn xs ide-prog-del', type: 'button', text: 'Delete', 'aria-label': `Delete ${p.name}` });
    const calm = () => { delete del.dataset.sure; del.textContent = 'Delete'; del.setAttribute('aria-label', `Delete ${p.name}`); };
    del.addEventListener('blur', calm);
    del.addEventListener('click', async () => {
      if (!del.dataset.sure) { del.dataset.sure = '1'; del.textContent = 'Delete it?'; del.setAttribute('aria-label', `Delete ${p.name} for good?`); return; }
      try { await PROGRAM_SHELF.drop(p.id); } catch (e) { loadSay(`Not deleted: ${e.message}`); return; }
      LOAD.list = LOAD.list.filter(x => x !== p); if (LOAD.pick === p) LOAD.pick = rtMadeFrom(P0, LOAD.list); loadList(); $('loadCancel').focus(); sys(`deleted the preset ${p.name}`);
    });
    return el('div', { class: 'ide-prog-row' }, opt, del);
  };
  const groups = LOAD_KINDS.map(([kind, title]) => [title, LOAD.list.filter(p => p.kind === kind)]).filter(([, l]) => l.length);
  $('loadList').replaceChildren(...groups.flatMap(([title, l]) => [...(groups.length > 1 ? [el('h3', { text: title })] : []), ...l.map(row)]));
  loadShow();
}
// What loading the one picked does to the program here
function loadShow() {
  const pick = LOAD.pick;
  // (a preset or a file of the person's brings its own values; LiftLab's take the drone's)
  if (!LOAD.touched) $('loadValues').checked = $('loadOwn').checked = !!pick && pick.kind === 'default' && !pick.fresh;
  const keep = { values: $('loadValues').checked, own: $('loadOwn').checked }; let r = null, err = '';
  if (pick) try { r = rtResetProject(P0, pick.project, LOAD.list.filter(p => p !== pick && p.kind === 'default').map(p => p.project), keep); } catch (e) { err = `The panel or the constants don't read (${e.message}). Untick "Keep my values", or mend them first.`; }
  if (pick && !r && !keep.values) try { r = rtResetProject({ ...P0, panel: '{}', constants: '{}' }, pick.project, [], keep); err = ''; } catch (e) { err = `This program doesn't read: ${e.message}`; }
  LOAD.r = r; LOAD.of = P0;
  const li = (k, names, bad) => names ? el('li', { class: bad ? 'bad' : null }, el('b', { text: k + ' ' }), names) : null, some = a => a.join(', ');
  $('loadWhat').replaceChildren(...(!pick ? [el('li', { text: 'Pick a program.' })] : err ? [el('li', { class: 'bad', text: err })] : r.same ? [el('li', { text: 'Nothing: you have it already.' })] : [
    li('Functions, new or changed:', some(r.functions), true), li('Removed:', some(r.gone), true), li('Kept, yours:', some(r.own)),
    li('Panel:', r.panel ? 'the new one\'s' : ''), li('New constants:', some(r.added)), li('Constants removed:', some(r.dropped), true), li('Values changed:', some(r.values), true),
    li('Bench drone:', r.bench && !LL ? 'the new one\'s' : ''),
    li('Settings of the design:', LL?.takes ? Object.entries(LL.takes(r.project)).map(([k, v]) => `${LOAD_NAMES[k]} becomes ${+v.toFixed(2)}${k === 'battery.low' ? ' V' : ' µs'}`).join(', ') : '', true)]).filter(Boolean));
  $('loadCal').hidden = keep.values || !r || !(r.values.length || r.dropped.length);
  $('loadCal').textContent = pick?.kind === 'default' ? 'Your calibration and arming values go: calibrate the drone before it flies.' : 'The calibration and arming values become this program\'s. From another drone? Calibrate before it flies.';
  $('loadOwnRow').hidden = !pick || !Object.keys(P0.files).some(n => !(n in pick.project.files));
  $('loadGo').disabled = !r || r.same;
}
function loadDo() {
  const { pick, r } = LOAD; if (!r || r.same) return;
  if (LOAD.of !== P0) { loadList(); return; }   // (the project changed under the dialog, in another tab: shown again first)
  P0 = r.project; store.set('name', pick.kind === 'default' ? '' : pick.name); saved(); open(P0.files[cur] != null || SPECIAL[cur] ? cur : 'tick'); compile(); $('loadDlg').close();
  sys(`loaded ${pick.name}. ${LL ? 'Save it to the design, or send it to the drone, to fly it' : 'Send it to fly it'}: the drone still has what it had.`);
}
async function loadFromFile(f) {
  let p; try { p = JSON.parse(await f.text()); if (!p || !p.files || typeof p.files.tick !== 'string') throw new Error('it isn\'t a flight program (no tick in it)'); } catch (e) { loadSay(`${f.name}: ${e.message}`); return; }
  loadSay(''); p = { ...p, panel: rtText(p.panel), constants: rtText(p.constants) };
  const it = { id: 'file', name: f.name.replace(/\.json$/i, ''), about: fnCount(p), project: linked(p), kind: 'file' };
  LOAD.list = [...LOAD.list.filter(x => x.kind !== 'file'), it]; LOAD.pick = it; loadList(); $('loadList').querySelector('input:checked').scrollIntoView({ block: 'nearest' });
}
$('loadBtn').addEventListener('click', loadAsk); $('loadGo').addEventListener('click', loadDo); $('loadCancel').addEventListener('click', () => $('loadDlg').close());
for (const id of ['loadValues', 'loadOwn']) $(id).addEventListener('change', () => { LOAD.touched = true; loadShow(); });
$('importIn').addEventListener('change', async e => { const f = e.target.files[0]; if (f) await loadFromFile(f); e.target.value = ''; });

/* ── Save: this program as a preset, or a file ── */
let saveNames = [];   // (the presets there are, by name)
async function saveAsk() {
  try { saveNames = (await PROGRAM_SHELF.list()).map(p => p.name); } catch (e) { saveNames = []; }
  if ($('saveDlg').open) return;
  $('saveName').value = store.get('name', '') || ''; saveShow(); $('saveDlg').showModal(); $('saveName').focus(); $('saveName').select();
}
const saveNamed = () => $('saveName').value.trim().replace(/\s+/g, ' ');
function saveShow() {
  const n = saveNamed().toLowerCase(), ours = (DEF?.programs || []).some(p => p.name.toLowerCase() === n), there = saveNames.some(x => x.toLowerCase() === n);
  $('saveGo').disabled = !n || ours; $('saveGo').textContent = there ? 'Replace preset' : 'Save preset';
  setText($('saveSay'), ours ? 'One of LiftLab\'s is called that. Pick another name.' : there ? 'You have a preset of this name: this one takes its place.' : 'A preset is kept in this browser, for all your drones. A file goes anywhere.');
}
async function savePreset() {
  const name = saveNamed(); if ($('saveGo').disabled) return;
  try { await PROGRAM_SHELF.put(name, P0); } catch (e) { setText($('saveSay'), `Not saved: ${e.message}. Export it as a file.`); return; }
  store.set('name', name); $('saveDlg').close(); sys(`saved the preset ${name}`);
  if ($('loadDlg').open) try { const was = LOAD.pick?.id; LOAD.list = [...await loadOwn(), ...LOAD.list.filter(p => p.kind !== 'own')]; LOAD.pick = LOAD.list.find(p => p.id === was) || null; loadList(); } catch (e) { loadSay(e.message); }
}
function saveFile() {
  const file = (saveNamed().replace(/[^\p{L}\p{N}]+/gu, '-').replace(/^-|-$/g, '').toLowerCase() || 'flight-program') + '.json', url = URL.createObjectURL(new Blob([JSON.stringify(P0, null, 2)], { type: 'application/json' }));
  el('a', { href: url, download: file }).click(); setTimeout(() => URL.revokeObjectURL(url), 10000); $('saveDlg').close(); sys(`exported ${file}`);
}
$('saveBtn').addEventListener('click', saveAsk); $('loadSave').addEventListener('click', saveAsk); $('saveName').addEventListener('input', saveShow);
$('saveForm').addEventListener('submit', e => { e.preventDefault(); savePreset(); }); $('saveFile').addEventListener('click', saveFile); $('saveCancel').addEventListener('click', () => $('saveDlg').close());
const ta = $('code');
ta.addEventListener('input', onCode);
ta.addEventListener('scroll', () => { $('gutter').scrollTop = ta.scrollTop; highlight(); });
ta.addEventListener('keydown', e => {
  if (e.key === 'Tab' && !e.metaKey && !e.ctrlKey && !e.altKey) { e.preventDefault(); document.execCommand('insertText', false, '  '); }
  else if (e.key === 'Enter' && !e.metaKey && !e.ctrlKey && !e.shiftKey && !e.altKey) {   // keep the indent
    const v = ta.value, at = ta.selectionStart, ls = v.lastIndexOf('\n', at - 1) + 1, ind = /^[ \t]*/.exec(v.slice(ls))[0], open2 = /[{[(]\s*$/.test(v.slice(ls, at));
    e.preventDefault(); document.execCommand('insertText', false, '\n' + ind + (open2 ? '  ' : ''));
  }
  else if (e.key === 'Enter' && (e.metaKey || e.ctrlKey) && e.shiftKey) { e.preventDefault(); $('goBtn').click(); }
  else if (e.key === 'Enter' && (e.metaKey || e.ctrlKey)) { e.preventDefault(); compile(); dock(problems.length ? 'problems' : 'console'); sys(problems.length ? `${problems.length} problem(s)` : 'it compiles'); }
});
$('gutter').addEventListener('click', e => {
  const d = e.target.closest('[data-l]'); const f = bpFile(); if (!d || !f) return;
  const k = f + ':' + d.dataset.l; if (bp[k]) delete bp[k]; else bp[k] = true; store.set('bp', bp);
  if (B0) B0.setBreaks(bp); gutter();
});
$('goBtn').addEventListener('click', () => {
  knobLog(target === 'bench' ? 'Load on the bench' : 'Send changes');
  if (target === 'bench') { if (benchMake()) { benchPlay(true); dock('console'); } }
  else { compile(); send(); }
});
$('discardBtn').addEventListener('click', discard);
$('playBtn').addEventListener('click', () => { if (!benchRun && B0 && B0.run && B0.run.paused) { B0.run.P.brk = B0.breaks && B0.breaks.size ? B0.breaks : undefined; } benchPlay(!benchRun); });
$('contBtn').addEventListener('click', () => benchPlay(true));
$('stepLine').addEventListener('click', stepLine);
$('stepTick').addEventListener('click', stepLoop);
$('resetBtn').addEventListener('click', () => { if (!B0) return; benchPlay(false); B0.reset(); B0.why = 'reset: on the ground, a fresh memory, motors stopped'; traces = []; trIdx = -1; scopeReset(); pausedAt = null; pausedShow(); gutter(); highlight(); knobsSafe('bench'); });
$('panicBtn').addEventListener('click', () => { knobLog('Stop motors'); panicAll(); });
$('clearBtn').addEventListener('click', () => { knobLog('Run'); clearPanic(); });
document.addEventListener('keydown', e => {
  if (e.key === 'Escape') { e.preventDefault(); ($('saveDlg').open ? $('saveDlg') : $('loadDlg')).close(); panicAll(); }   // (Esc stops the motors whatever is open)
  else if (e.key === 'F8') { e.preventDefault(); if (target === 'bench') $('playBtn').click(); }
  else if (e.key === 'F10') { e.preventDefault(); stepLine(); }
});
for (const b of $('dockTabs').querySelectorAll('[role="tab"]')) b.addEventListener('click', () => dock(b.dataset.p));
$('trPick').addEventListener('input', () => { trIdx = +$('trPick').value; trLive = trIdx >= traces.length - 1; traceShow(); });
$('trPrev').addEventListener('click', () => { trIdx = Math.max(0, trIdx - 1); trLive = false; traceShow(); });
$('trNext').addEventListener('click', () => { trIdx = Math.min(traces.length - 1, trIdx + 1); trLive = trIdx >= traces.length - 1; traceShow(); });
$('traceAsk').addEventListener('click', () => { if (ctl(CTL.TRACE, 10)) sys('asked the drone for a trace of its next 10 loops'); else sys('not connected', true); });
$('traceArm').addEventListener('click', () => {
  trArmed = !trArmed; $('traceArm').setAttribute('aria-pressed', String(trArmed));
  if (linkOpen()) ctl(CTL.TRIG, trArmed ? 1 : 0);
  sys(trArmed ? 'the next loop that calls trace() is kept' + (target === 'bench' ? ' (and the bench pauses there)' : '') : 'trace() no longer watched');
});
$('libNew').addEventListener('click', libNew);
$('libKeep').addEventListener('click', libKeep);
$('ctxFind').addEventListener('input', () => ctxShow());
// The reference beside the code: open or folded to a rail, remembered; ⌘I / Ctrl+I opens it at its Find (or folds it)
function ctxOpen(on, focus) {
  $('ctxCard').classList.toggle('open', on); $('ctxRail').setAttribute('aria-expanded', String(on)); store.set('ctxOpen', on);
  if (on) { ctxKey = ''; ctxShow(); if (focus) $('ctxFind').focus(); } else if (focus) $('code').focus();
}
$('ctxRail').addEventListener('click', () => ctxOpen(true, true));
$('ctxFold').addEventListener('click', () => ctxOpen(false, true));
for (const b of $('viewSeg').querySelectorAll('button')) b.addEventListener('click', () => setView(b.dataset.v));
document.addEventListener('keydown', e => { if ((e.metaKey || e.ctrlKey) && !e.shiftKey && !e.altKey && e.key.toLowerCase() === 'i' && formOn()) { e.preventDefault(); e.stopImmediatePropagation(); FORM.find(); } }, true);
document.addEventListener('keydown', e => { if ((e.metaKey || e.ctrlKey) && !e.shiftKey && !e.altKey && e.key.toLowerCase() === 'i') { e.preventDefault(); const on = $('ctxCard').classList.contains('open'); ctxOpen(!on || document.activeElement !== $('ctxFind'), true); } });
ctxOpen(store.get('ctxOpen', true), false);

if (LL) {   // in LiftLab: the simulator as a remote, the design's program, the way back
  document.body.classList.add('in-liftlab');
  $('targetSeg').hidden=true;$('grpRuns').hidden=true;
  $('panicBtn').hidden = true;   // (LiftLab's header has Stop motors, on every screen: it stops what this runs too; Esc here still does)
  LL.link.on(b => onFrom('sim', b));
  if (LL.drone) { LL.drone.on(b => onFrom('drone', b)); droneIs(); }
  designIs(LL.project());
  knobT = bgTimer.every(sendKnobs, 50);
  $('closeIde').hidden = false; $('closeIde').addEventListener('click', () => LL.close());
  document.querySelector('.lab-home').addEventListener('click', e => { e.preventDefault(); LL.close(); });
}
if (LL?.calibrate) { $('toCal').hidden = false; $('toCal').addEventListener('click', () => LL.calibrate()); }
for (const b of $('espBtns').querySelectorAll('[data-esp]')) b.addEventListener('click', () => {
  const line = b.dataset.esp;
  if (line === 'reboot' && !confirm('Restart the ESP32? Its program stops until you press Run.')) return;
  if (setting(line)) sys(`to the ESP32: ${line}`); else sys('connect to the bridge first', true);
});
$('espForm').addEventListener('submit', e => { e.preventDefault(); const v = $('espLine').value.trim(); if (!v) return; if (setting(v)) { sys(`to the ESP32: ${v}`); $('espLine').value = ''; } else sys('connect to the bridge first', true); });
setTarget(target); open(cur); compile(); dock('console'); setTarget(target);
sys(LL ? 'FC lab follows the drone selected in LiftLab. The header shows whether it is simulated or connected to hardware.'
  : 'the FC lab: write tick and your functions, Load on the bench to try them on a simulated drone, then Send changes to the drone.');
setInterval(refresh, 100); setInterval(knobAcks, 100);
// The defaults, as they come: the library's, and the starter where there is no program yet
rtDefaults().then(d => {
  DEF = d; libList(); if (designKey(P0) !== designKey(RT_BLANK)) return;
  P0 = newProject(); saved(); open(srcOf(cur) != null ? cur : 'tick'); compile();
}).catch(e => sys(`LiftLab's defaults didn't load (${e.message}): reload the page to have the starter and the library`, true));
// LiftLab, on opening the lab again: the design's program now. Edits made here from the program it had carry on;
// if it changed meanwhile (another design, an undo), the lab takes it (asking first if there are edits not saved).
function design(dp) {
  const k = designKey(dp); designIs(dp);
  if (store.get('base', null) === k) return;
  const edited = designKey(P0) !== store.get('base', null);
  if (edited && !confirm('The design\'s program changed in LiftLab (another design, or an undo). Take it, and drop the edits here that weren\'t saved?')) return;
  P0 = dp ? { ...newProject(), files: { ...dp.files }, panel: dp.panel, constants: dp.constants, bench: P0.bench } : { ...newProject(), bench: P0.bench };
  store.set('base', k); saved(); if (srcOf(cur) == null) cur = 'tick'; open(cur); compile();
}
// LiftLab, on opening the lab: the program the drone was last sent (from LiftLab or here), and its knobs as LiftLab has them
function droneIs() {
  if (!LL || !LL.drone) return;
  loadSent(); knobVal.drone = LL.drone.knobs();
  if (target === 'drone') knobsFor(sentBuild ? sentBuild.panel : build && build.C.panel);
}
// A switch set by LiftLab (a refused one back off: drone-press.js): here too, or the next knob frame would put it back
function knobIs(name, v) {
  if (!LL) return;
  knobVal[target][name] = v;
  const b = $('knobs').querySelector(`[data-knob-row="${name}"] .rt-switch`);
  if (b) { b.setAttribute('aria-pressed', String(!!v)); b.querySelector('.rt-switch-lbl').textContent = v ? 'On' : 'Off'; }
}
// LiftLab's AI agent (agent-program.js), when the lab is open: the project here (with what isn't saved), changes to it as
// a person's edits are (they show, Discard takes them back), saving it to the design
function agentEdit(files, del) {
  for (const [k, v] of Object.entries(files || {})) setSrc(fileOf(k), v);
  for (const k of del || []) { delete P0.files[k]; if (cur === k) cur = 'tick'; }
  saved(); open(srcOf(cur) != null ? cur : 'tick'); compile(); return problems.slice();
}
function aiAgain() { if (LL && LL.ai) LL.ai.show($('aiHost')); }

/* LiftLab's AI agent over the code, as in Botwire: folded it's a composer (and what the agent is doing), open it's the
   whole chat; its head (or the grip) moves it, a double-click puts it back, a click elsewhere in the lab folds it.
   Esc stays Stop. */
const chat = { open: false, at: [0, 0] };
function chatPlace() {
  const F = $('aiFloat'); if (F.hidden) return;
  F.style.transform = ''; const r = F.getBoundingClientRect(), m = 8;
  const x = Math.min(innerWidth - m - r.right, Math.max(m - r.left, chat.at[0])), y = Math.min(innerHeight - m - r.bottom, Math.max(m - r.top, chat.at[1]));
  chat.at = [x, y]; F.style.transform = x || y ? `translate(${x}px, ${y}px)` : '';
}
function chatOpen(on, focus) {
  chat.open = on; store.set('aiOpen', on);
  $('aiFloat').classList.toggle('open', on); chatPlace(); chatTick();
  if (on) { const f = $('aiHost').querySelector('#aiFeed'); if (f) f.scrollTop = f.scrollHeight; }
  if (focus) setTimeout(() => { const i = on ? $('aiHost').querySelector('#aiInput') : $('aiLine'); if (i) i.focus(); });
}
function chatTick() {
  const s = LL.ai.state ? LL.ai.state() : null, st = $('aiStatus');
  st.hidden = chat.open || !s || !s.busy; if (!st.hidden) setText(st, s.what || 'Thinking…');
  $('aiLine').placeholder = s && !s.connected ? 'Connect an AI model to ask about this program (⌘J)' : 'Ask the AI about this program… (⌘J)';
}
function chatDrag(handle) {
  handle.addEventListener('pointerdown', e => {
    if (e.button !== 0 || e.target.closest('button')) return;
    const x0 = e.clientX - chat.at[0], y0 = e.clientY - chat.at[1]; handle.setPointerCapture(e.pointerId); e.preventDefault();
    const move = ev => { chat.at = [ev.clientX - x0, ev.clientY - y0]; chatPlace(); };
    const up = () => { handle.removeEventListener('pointermove', move); store.set('aiAt', chat.at); };
    handle.addEventListener('pointermove', move); handle.addEventListener('pointerup', up, { once: true }); handle.addEventListener('pointercancel', up, { once: true });
  });
  handle.addEventListener('dblclick', e => { if (e.target.closest('button')) return; chat.at = [0, 0]; store.set('aiAt', chat.at); chatPlace(); });
}
function chatStart() {
  const F = $('aiFloat'); F.hidden = false; chat.at = store.get('aiAt', [0, 0]);
  LL.ai.show($('aiHost')); chatOpen(store.get('aiOpen', false));
  chatDrag($('aiHead')); chatDrag($('aiGrip'));
  $('aiFold').addEventListener('click', () => chatOpen(false, true));
  $('aiOpen').addEventListener('click', () => chatOpen(true, true));
  $('aiStatus').addEventListener('click', () => chatOpen(true));
  $('aiBar').addEventListener('submit', e => {
    e.preventDefault(); const t = $('aiLine').value.trim();
    if (t && LL.ai.ask && LL.ai.ask(t)) { $('aiLine').value = ''; chatOpen(true); } else chatOpen(true, true);   // (not connected: the chat shows how)
  });
  document.addEventListener('pointerdown', e => { if (chat.open && !F.contains(e.target)) chatOpen(false); }, true);
  document.addEventListener('keydown', e => { if ((e.metaKey || e.ctrlKey) && !e.shiftKey && !e.altKey && e.key.toLowerCase() === 'j') { e.preventDefault(); chatOpen(!chat.open, true); } });
  addEventListener('resize', chatPlace); setInterval(chatTick, 400);
}
if (LL && LL.ai) chatStart();
window.fcIde = { syncTarget, droneIs, knobIs, panic: panicAll, P0: () => P0, B: () => B0, compile, D: () => D, traces: () => traces, con: liftlabConsole.rows, goTo, showKnob, design, setTarget,
  agentEdit, aiAgain, saveDesign: () => { const b = compile(); if (!b) return false; saveToDesign(); return true; },
  status: () => ({ file: cur, sending: !!U && !U.done, unsaved: designKey(projPart(P0)) !== designKey(LL ? LL.project() : null), target, problems: problems.slice() }) };
})();
