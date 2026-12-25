'use strict';
// Jobs of one's own, to make and change (rt-jobs.js has what a job is; docs/jobs.md): the design's, in its flight program, and the
// library's, for any design. The editor asks one thing at a time: what it is called, what does the work, what it takes, what it
// gives, what can be set, and how quick it must be. Architecture places them; their parameters are in Tuning.

/* ───────── changing the design's ───────── */
// change(jobs, files): the panel's list and the functions, to change in place; false: nothing to change. '' or why not.
// In the design, the FC lab's edits of it and the drone's copy (software.js); the program itself stays the same, so a flight goes on.
function jobsEdit(change, why) {
  let error = ''; const edit = p => {
    let panel; try { panel = JSON.parse(rtText(p.panel) || '{}'); } catch (e) { error = 'The program\'s panel doesn\'t read: see the FC lab.'; return null; }
    const jobs = (panel.jobs || []).map(j => JSON.parse(JSON.stringify(j))), files = { ...p.files }, was = JSON.parse(JSON.stringify(jobs)); if (change(jobs, files) === false) return null;
    if (jobs.length) panel.jobs = jobs; else delete panel.jobs;
    try { rtPanel(panel); } catch (e) { error = e.message.replace(/^panel: /, ''); return null; }
    for (const j of jobs) for (const x of j.params || []) { const o = was.find(k => k.name === j.name)?.params?.find(k => k.name === x.name); if (o && (o.value !== x.value || o.min !== x.min || o.max !== x.max)) jobParam(j, x.name, x.value); }   // (what it starts from was changed: from there now)
    return { ...p, files, panel: JSON.stringify(panel, null, 2) + '\n' };
  };
  if (!jobProgram()) return 'This design has no flight program yet: load one in the FC lab.';
  undoKey = 'jobs:' + why; swEditProgram(edit, why, { keepOnly: true }); if (error) return error; undoKey = null; jobsChanged(); TUNE_UI.at = null; tuningTab(); renderComputers(true); return '';
}
// The functions a job starts at and calls, with their code
function jobCode(o, files) {
  const out = {}, at = o.fn && files[o.fn] != null ? [o.fn] : []; while (at.length) { const n = at.pop(); if (n in out) continue; out[n] = files[n]; at.push(...rtCallsIn(files[n], Object.keys(files).filter(k => k !== 'tick' && k !== 'pi'))); } return out;
}
const jobRaw = o => { const { groups, ...j } = JSON.parse(JSON.stringify({ ...o, groups: undefined })); for (const g of j.gives) { delete g.knob; delete g.lo; delete g.hi; } if (!j.program) delete j.program; if (!j.fn) delete j.fn; if (j.on) delete j.on; return j; };   // (as the panel has it)
// A plain name out of words, not taken yet
function jobName(text, taken) {
  const w = String(text).normalize('NFKD').replace(/[^\w\s-]/g, '').split(/[\s_-]+/).filter(Boolean), base = (w.map((x, i) => i ? x[0].toUpperCase() + x.slice(1) : x[0].toLowerCase() + x.slice(1)).join('').replace(/^[^A-Za-z]+/, '') || 'job').slice(0, 20);
  let n = base, k = 2; while (taken(n)) n = base + k++; return n;
}
const jobNameTaken = (files, jobs) => n => n in files || RT_RESERVED.has(n) || JOB_GROUPS.has(n) || ['tick', 'pi', 't', 'age'].includes(n) || jobs.some(j => j.name === n);
// One of the library's into the design, with its functions (another of that name there: the new one gets a name of its own). { id } or { error }
function jobAdd(L) {
  let id = ''; const error = jobsEdit((jobs, files) => {
    const { code = {}, ...j } = JSON.parse(JSON.stringify(L)), as = {}, taken = jobNameTaken(files, jobs);
    for (const n of Object.keys(code)) as[n] = files[n] === code[n] && !jobs.some(x => x.fn === n) ? n : n in files || RT_RESERVED.has(n) ? jobName(n, x => taken(x) || x in code) : n;
    for (const [n, src] of Object.entries(code)) { let s = src; for (const [a, b] of Object.entries(as)) if (a !== b) s = s.replace(new RegExp(`\\b${a}(\\s*\\()`, 'g'), `${b}$1`); files[as[n]] = s; }
    if (j.fn) j.fn = as[j.fn] || j.fn; j.name = jobs.some(x => x.name === j.name) ? jobName(j.name, n => jobs.some(x => x.name === n) || JOB_GROUPS.has(n)) : j.name; jobs.push(j); id = JOB_PRE + j.name;
  }, 'a job added'); return error ? { error } : { id };
}
function jobDelete(id) {
  const o = jobOf(id)?.own; if (!o) return ''; const C = JSON.parse(JSON.stringify(computers())); for (const x of [...C.boards, C.ground]) x.tasks = (x.tasks || []).filter(t => t !== id); if (C.standIn) delete C.standIn[id]; cfg.computers = fixComputers(C);
  return jobsEdit((jobs, files) => {
    jobs.splice(jobs.findIndex(j => j.name === o.name), 1);   // (its functions go too, but for those something else calls)
    const mine = Object.keys(jobCode(o, files)), kept = rtReached(files, jobs.map(j => j.fn).filter(Boolean)); for (const n of mine) if (!kept.has(n)) delete files[n];
  }, 'a job removed');
}
const jobSwitch = (id, on) => jobsEdit(jobs => { const j = jobs.find(j => JOB_PRE + j.name === id); if (on) delete j.on; else j.on = false; }, on ? 'a job switched on' : 'a job switched off');

/* ───────── the library: LiftLab's (defaults/jobs.json) and this browser's own ───────── */
const JOBS_LS = 'liftlab.jobs';
function jobsKept() { let l = []; try { l = JSON.parse(localStorage.getItem(JOBS_LS)) || []; } catch (e) {} return Array.isArray(l) ? l.filter(j => j && RT_NAME.test(j.name || '') && j.label) : []; }
function jobsKeep(list) { try { localStorage.setItem(JOBS_LS, JSON.stringify(list)); return ''; } catch (e) { return 'This browser didn\'t keep it: ' + e.message; } }
const jobLibrary = () => [...jobsKept().map(j => ({ ...j, mine: true })), ...LL_DEFAULTS.jobs.library];
function jobLibrarySave(j) { const { mine, ...x } = j, l = jobsKept().filter(k => k.name !== x.name); return jobsKeep([...l, x]); }
const jobLibraryRemove = name => jobsKeep(jobsKept().filter(j => j.name !== name));
// The design's job into the library, as it is
const jobToLibrary = id => { const o = jobOf(id)?.own; return o ? jobLibrarySave({ ...jobRaw(o), code: jobCode(o, jobProgram().files) }) : ''; };

/* ───────── the editor ───────── */
// of: { id } one of the design's; { kept } one of the library's (a LiftLab one: as a copy of one's own); nothing: a new one, for the design.
// done(id): after it was saved
const JOBED = { d: null, code: null, id: null, kept: null, work: 'fn', done: null };
function jobEdit(of = {}, done = null) {
  const o = of.id ? jobRaw(jobOf(of.id).own) : of.kept ? (({ code, mine, ...j }) => JSON.parse(JSON.stringify(j)))(of.kept) : { label: '', about: '', icon: 'gear', hz: 10, takes: [], gives: [], params: [] };
  Object.assign(JOBED, { d: { takes: [], gives: [], params: [], ...o }, code: of.kept?.code || null, id: of.id || null, kept: of.kept || null, work: o.fn || !o.name ? 'fn' : o.program ? 'program' : 'none', done });
  let dlg = $('#jobDlg'); if (!dlg) { dlg = el('dialog', { id: 'jobDlg', class: 'ask ui-dialog job-dlg', 'aria-labelledby': 'jobDlgTitle' }); document.body.append(dlg); }
  const guide = UI.steps({ label: 'Steps', items: jobSteps(), finish: of.id || of.kept ? 'Save' : 'Make it', onFinish: jobEditSave });
  dlg.replaceChildren(el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'jobDlgTitle', text: of.id ? 'Edit the job' : of.kept ? 'Edit the library\'s job' : 'A new job' }), el('div', { class: 'dialog-actions' }, ...(of.id || of.kept ? [UI.button({ class: 'btn primary', text: 'Save', onclick: jobEditSave })] : []), UI.button({ class: 'btn', text: 'Cancel', onclick: () => dlg.close() }))), guide.node);
  JOBED.guide = guide; if (!dlg.open) dlg.showModal(); $('#jobLabel')?.focus();
}
const jobText = (id, label, get, set, attrs = {}) => { const i = UI.input({ type: 'text', id, value: get() ?? '', autocomplete: 'off', ...attrs }); i.addEventListener('input', () => set(i.value)); return label ? UI.field({ label }, i) : i; };
const jobNum = (id, label, get, set, attrs = {}) => { const i = UI.input({ type: 'number', id, step: 'any', value: get() ?? '', ...attrs }); i.addEventListener('input', () => { const v = parseFloat(i.value); if (Number.isFinite(v)) set(v); }); return label ? UI.field({ label }, i) : i; };
function jobSteps() {
  const d = JOBED.d, P = jobsHere().P, box = (cls, draw) => { const n = el('div', { class: cls }), again = () => keepFocus(() => { n.replaceChildren(...draw(again).filter(Boolean)); }); n.again = again; again(); return n; };
  const icons = el('div', { class: 'job-icons', role: 'group', 'aria-label': 'Picture' }, ...Object.entries(JOB_ICONS).map(([k, icon]) => UI.button({ class: 'job-icon', 'aria-label': k, 'aria-pressed': String((d.icon || 'gear') === k), onclick: e => { d.icon = k; for (const b of icons.children) b.setAttribute('aria-pressed', String(b === e.currentTarget)); } }, archIcon({ icon }))));
  // what does the work
  const work = box('job-work', again => {
    const pick = (k, title, text) => UI.button({ class: 'choice ui-option', 'data-focus-key': 'job-work-' + k, 'aria-pressed': String(JOBED.work === k), onclick: () => { JOBED.work = k; again(); } }, el('b', { text: title }), el('span', { text }));
    const files = jobProgram()?.files || {}, on = rtRunsOn(files, jobsHere().P?.jobs || []), free = Object.keys(files).filter(n => n !== 'tick' && n !== 'pi' && (n === d.fn || !on[n].esp && !on[n].pi && !on[n].job)).sort(), known = Object.entries(LL_DEFAULTS.jobs.programs || {}).filter(([, p]) => !p.own);   // (own: LiftLab's, which do its own jobs)
    return [el('div', { class: 'choice-list' }, pick('fn', 'A function', 'You write it in the FC lab. It goes along to whichever computer you give the job.'), pick('program', 'A program', 'Installed on the computer. The job starts and stops it there.'), pick('none', 'Nothing yet', 'Only the plan: what it takes and gives, and where it would run.')),
      JOBED.work === 'fn' && !JOBED.kept && UI.field({ label: 'Its function' }, UI.choice({ label: 'Its function', id: 'jobFn', options: [['', 'A new one, to write'], ...free.map(n => [n, n])], value: free.includes(d.fn) ? d.fn : '', onChange: v => { d.fn = v || undefined; } })),
      JOBED.work === 'program' && UI.field({ label: 'Its name on that computer' }, (() => { const i = UI.input({ type: 'text', id: 'jobProgram', list: 'jobPrograms', maxlength: 40, value: d.program || '', placeholder: known[0]?.[0] || 'my-program' }); i.addEventListener('input', () => { d.program = i.value.trim(); }); return i; })(), el('datalist', { id: 'jobPrograms' }, ...known.map(([k, x]) => el('option', { value: k, text: x.label })))),
      JOBED.work === 'program' && el('p', { class: 'hint', text: 'The computer knows its programs from a list of its own (programs.conf). A page can start those, and nothing else.' })];
  });
  // what it takes: every value there is, by where it comes from
  let q = ''; const values = jobValues(P, d.name);
  const takes = box('job-values', again => { const by = new Map(); for (const v of values) (by.get(v.group) || by.set(v.group, []).get(v.group)).push(v);
    return [...by].map(([g, list]) => { const show = list.filter(v => !q || `${v.id} ${v.about} ${jobGroupLabel(g, P)}`.toLowerCase().includes(q)), n = list.filter(v => d.takes.includes(v.id)).length; if (!show.length) return null;
      return UI.details({ class: 'fold', title: [el('span', { text: jobGroupLabel(g, P) }), el('small', { text: n ? `${n} taken` : '' })], open: !!q || n > 0 }, ...show.map(v => { const i = UI.input({ type: 'checkbox', 'data-take': v.id }); i.checked = d.takes.includes(v.id);
        i.addEventListener('change', e => { d.takes = d.takes.filter(t => t !== v.id); if (i.checked) d.takes.push(v.id); const c = values.filter(x => x.group === g && d.takes.includes(x.id)).length; setText(e.target.closest('details').querySelector('summary small'), c ? `${c} taken` : ''); });
        return el('label', { class: 'check job-value' }, i, el('span', {}, el('code', { text: v.field }), ' ' + (v.about || '')), el('small', { text: [v.n > 1 ? v.n + ' numbers' : '', v.unit].filter(Boolean).join(' · ') })); })); }); });
  const find = UI.input({ type: 'search', id: 'jobFind', placeholder: 'Find a value', 'aria-label': 'Find a value', autocomplete: 'off' }); find.addEventListener('input', () => { q = find.value.trim().toLowerCase(); takes.again(); });
  // what it gives, and which control that sets
  const free = (P?.knobs || []).filter(jobMaySet), names = l => n => l.some(x => x.name === n) || n === 'age';
  const row = (list, x, i, again, ...cells) => el('div', { class: 'job-row' }, ...cells, UI.button({ class: 'btn sm', 'aria-label': `Remove ${x.label || x.name}`, text: '×', onclick: () => { list.splice(i, 1); again(); } }));
  const gives = box('job-rows', again => [...d.gives.map((g, i) => row(d.gives, g, i, again, jobText(`jobGive${i}`, 'What it is', () => g.label, v => { g.label = v; if (g.fresh) g.name = jobName(v || 'value', names(d.gives.filter(x => x !== g))); }), jobText(`jobGiveU${i}`, 'Unit', () => g.unit, v => { g.unit = v; }, { maxlength: 8 }),
      UI.field({ label: 'Sets the control' }, UI.choice({ label: 'Sets the control', options: [['', 'none: only a value'], ...free.map(k => [k.name, k.label])], value: free.some(k => k.name === g.to) ? g.to : '', onChange: v => { if (v) g.to = v; else delete g.to; } })))),
    UI.button({ class: 'btn sm', id: 'jobGiveAdd', text: '+ Value', onclick: () => { d.gives.push({ name: jobName('value', names(d.gives)), label: '', fresh: true }); again(); $(`#jobGive${d.gives.length - 1}`)?.focus(); } })]);
  // what can be set
  const params = box('job-rows', again => [...d.params.map((p, i) => row(d.params, p, i, again, jobText(`jobParam${i}`, 'What it is', () => p.label, v => { p.label = v; if (p.fresh) p.name = jobName(v || 'setting', names(d.params.filter(x => x !== p))); }), jobNum(`jobParamA${i}`, 'From', () => p.min, v => { p.min = v; }), jobNum(`jobParamB${i}`, 'To', () => p.max, v => { p.max = v; }), jobNum(`jobParamV${i}`, 'Starts at', () => p.value, v => { p.value = v; }), jobText(`jobParamU${i}`, 'Unit', () => p.unit, v => { p.unit = v; }, { maxlength: 8 }))),
    UI.button({ class: 'btn sm', id: 'jobParamAdd', text: '+ Setting', onclick: () => { d.params.push({ name: jobName('setting', names(d.params)), label: '', min: 0, max: 1, value: 0.5, fresh: true }); again(); $(`#jobParam${d.params.length - 1}`)?.focus(); } })]);
  return [
    { key: 'name', label: 'Name', title: 'What is it called?', body: [jobText('jobLabel', 'Name', () => d.label, v => { d.label = v; }, { maxlength: 48, placeholder: 'Slow down near things' }), jobText('jobAbout', 'What it is for', () => d.about, v => { d.about = v; }, { maxlength: 300 }), icons] },
    { key: 'work', label: 'Work', title: 'What does the work?', body: [work] },
    { key: 'takes', label: 'Takes', title: 'What does it need to know?', body: [find, takes] },
    { key: 'gives', label: 'Gives', title: 'What does it give?', body: [el('p', { class: 'hint', text: 'A value can set one of the flight program\'s controls: that is how a job steers. The flight program keeps the last word, and your hand on a stick goes before.' }), gives] },
    { key: 'params', label: 'Settings', title: 'What can be set?', body: [el('p', { class: 'hint', text: 'Each one is a slider in Tuning.' }), params] },
    { key: 'pace', label: 'Pace', title: 'How quick must it be?', body: [jobNum('jobHz', 'Runs, times a second', () => d.hz, v => { d.hz = v; }, { min: 0.1, max: JOB_HZ_MAX }), jobNum('jobReact', 'Must react within, seconds', () => d.react, v => { d.react = v; }, { min: 0.02, max: 60, placeholder: 'by its pace' }), jobNum('jobLeast', 'Still useful at, times a second', () => d.least, v => { d.least = v; }, { min: 0.1, placeholder: 'by its pace' }),
      el('p', { class: 'hint', text: 'It may only run where it reacts in time. A slow link sends its values less often, but never less than this.' }), el('label', { class: 'check' }, (() => { const i = UI.input({ type: 'checkbox', id: 'jobStrong' }); i.checked = d.needs === 'depth'; i.addEventListener('change', () => { d.needs = i.checked ? 'depth' : 'linux'; }); return i; })(), 'Needs a strong computer')] },
  ];
}
function jobEditSave() {
  const { id, kept, work } = JOBED, d = JOBED.d, say = (key, text) => { JOBED.guide.go(key, false); JOBED.guide.say(text); }; d.label = String(d.label || '').trim(); if (!d.label) return say('name', 'Give it a name.');
  for (const x of [...d.gives, ...d.params]) { delete x.fresh; if (!String(x.label || '').trim()) x.label = x.name; } if (d.react == null) delete d.react; if (d.least == null) delete d.least;
  if (work !== 'fn') delete d.fn; if (work !== 'program') delete d.program; if (work === 'program' && !/^[a-z0-9][a-z0-9-]*$/.test(d.program || '')) return say('work', 'Its name on that computer: small letters, numbers and dashes.');
  if (work === 'fn' && !d.gives.length) return say('gives', 'A function has to give something back: add a value.');
  if (kept) {   // the library's: LiftLab's own stays as it is, this is a copy beside it
    const all = jobLibrary(); if (!kept.mine) d.name = jobName(d.name, n => all.some(j => j.name === n)); const error = jobLibrarySave({ ...d, code: JOBED.code || {} }); if (error) return say('name', error); $('#jobDlg').close(); JOBED.done?.(d.name); return;
  }
  let at = id; const error = jobsEdit((jobs, files) => {
    const i = id ? jobs.findIndex(j => JOB_PRE + j.name === id) : -1; if (i < 0) { d.name = jobName(d.label, jobNameTaken(files, jobs)); at = JOB_PRE + d.name; }
    if (work === 'fn' && !d.fn) { d.fn = d.name in files ? jobName(d.name, jobNameTaken(files, jobs)) : d.name; let P = null; try { P = rtPanel({ ...JSON.parse(rtText(jobProgram().panel)), jobs: [...jobs.filter((_, k) => k !== i), d] }); } catch (e) {} if (P) files[d.fn] = jobStarter(P.jobs.find(j => j.name === d.name), P); }
    if (i < 0) jobs.push(d); else jobs[i] = d;
  }, id ? 'a job changed' : 'a new job'); if (error) return say('name', error); $('#jobDlg').close(); JOBED.done?.(at);
}

/* ───────── in the library's window (type-library-ui.js), and in Tuning (program-tuning.js) ───────── */
// row(key, label, about, source, open, …buttons): that window's own row
function jobLibraryRows(row, adding, again) {
  const add = j => UI.button({ class: 'btn sm primary', 'data-tlib-add': 'job:' + j.name, 'aria-label': 'Add ' + j.label, text: 'Add', onclick: () => { const r = jobAdd((({ mine, ...x }) => x)(j)); if (r.error) { again(r.error); return; } $('#typeLibDlg').close(); archOpen({ kind: 'job', id: r.id }); } });
  const here = adding ? [] : jobsOwn().map(j => row('job:' + j.id, j.label, j.about, 'design', () => jobEdit({ id: j.id }, () => again()), UI.button({ class: 'btn sm', title: 'Keep it in your library, for other designs', text: 'Save to library', onclick: () => again(jobToLibrary(j.id) || `${j.label} is in your library.`) })));
  return [...here, ...jobLibrary().map(j => row('joblib:' + j.name, j.label, j.about, j.mine ? 'library' : 'builtin', adding ? null : () => jobEdit({ kept: j }, () => again()), ...(adding ? [add(j)] : j.mine ? [UI.button({ class: 'btn sm danger', 'aria-label': `Remove ${j.label} from the library`, text: 'Remove', title: 'A design that has it keeps its own', onclick: () => again(jobLibraryRemove(j.name)) })] : [])))];
}
// Tuning's part for each job with settings: they work at once; Save makes where they stand where the job begins
function jobTuning() {
  return jobsOwn().filter(j => j.own.params.length && j.own.on).map(j => swGroup('tuning', j.label, true, ...(j.about ? [el('p', { class: 'hint', text: j.about })] : []), el('div', { class: 'rt-knobs' }, ...j.own.params.map(p => jobParamRow(j.own, p)))));
}
function jobParamRow(o, p) {
  const digits = swDigits({ ...p, name: p.name }), val = el('span', { class: 'rt-v' }), now = () => jobParamNow(o, p.name), saved = () => jobsOwn().find(j => j.own.name === o.name)?.own.params.find(x => x.name === p.name)?.value ?? p.value;
  const lbl = el('span', { class: 'rt-keep-lbl', text: 'Saved' }), keep = UI.button({ class: 'rt-keep ui-keep', 'data-state': 'saved', onclick: () => { const v = now(); jobsEdit(jobs => { jobs.find(j => j.name === o.name).params.find(x => x.name === p.name).value = v; }, 'a job\'s setting'); } }, lbl);
  const mark = () => { const changed = Math.abs(now() - saved()) > 1e-9; keep.dataset.state = changed ? 'changed' : 'saved'; keep.disabled = !changed; setText(lbl, changed ? 'Save' : 'Saved'); row.classList.toggle('is-changed', changed); };
  let ctl; if (p.kind === 'switch') { ctl = UI.button({ class: 'rt-switch', 'aria-label': p.label, 'aria-pressed': String(!!now()) }, el('span', { class: 'rt-switch-track ui-switch', 'aria-hidden': 'true' }, el('i')), el('span', { class: 'rt-switch-lbl', text: now() ? 'On' : 'Off' })); ctl.addEventListener('click', () => { const on = now() ? 0 : 1; jobParam(o, p.name, on); swSwitchShow(ctl, on); mark(); }); }
  else { ctl = el('input', { type: 'range', min: p.min, max: p.max, step: p.step, value: now(), 'aria-label': p.label }); const show = () => setText(val, `${(+ctl.value).toFixed(digits)}${p.unit ? ' ' + p.unit : ''}`); ctl.addEventListener('input', () => { jobParam(o, p.name, +ctl.value); show(); mark(); }); show(); }
  const row = el('div', { class: 'rt-knob', 'data-kind': p.kind, 'data-find': `${p.name} ${p.label} ${o.label}`.toLowerCase(), 'data-job-param': `${o.name}.${p.name}` }, el('span', { class: 'rt-name', text: p.label }), p.kind === 'switch' ? ctl : val, keep, ...(p.kind === 'switch' ? [] : [ctl])); mark(); return row;
}
