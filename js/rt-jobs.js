'use strict';
// Jobs of one's own (docs/jobs.md): work beside the flight program, on the Pi or on the ground. The program's panel lists
// them ("jobs"), so they go with the project everywhere. Each says what it takes, what it gives, how often it runs, its
// parameters, and what does the work: a function of the project (fn), or a program installed on the computer (program).
//
//   function slowNear(st, s, knobs, dt) { … return { speed: 1.2 }; }
//
//   st     its memory between calls, as tick's
//   s      what it takes, in groups: s.near.nearest. A group is null while nothing of it is heard; s.near.age says how old it is [s]
//   knobs  its own parameters
//   it returns the values it gives. One of them may set a control of the flight program ("to"): that is how a job steers.
//
// The same compiler and the same step runner as the flight program's: js/rn-*.js here, runner/rn.c in runner/jobs/dfb_jobs.c.
// Needs rt-program.js and the rn-* compiler. The page and the FC lab both load it.

const JOB_MAX = 12;           // jobs a design may have (runner/jobs/jobs_core.h JOBS_MAX)
const JOB_TAKES = 32, JOB_GIVES = 16, JOB_PARAMS = 16;   // of each, for one job (jobs_core.h)
const JOB_HZ_MAX = 100, JOB_ARENA_MAX = 8192, JOB_CODE_MAX = 32768;   // (jobs_core.h)
const JOB_PRE = 'my:';        // before its name wherever jobs are named by id, so that none is taken for one of LiftLab's own (jobs.js)

// What a job can take: groups of values, each of one place (from: the job of LiftLab's that has them: defaults/jobs.json). What a
// group holds is a row of numbers in this order at both ends (jobs_core.h: BLOCKS), so the order is part of the protocol.
const JOB_BLOCKS = {
  sensors: { id: 0, from: 'core', hz: 200, label: 'The flight controller\'s sensors', fields: { gyro: [3, 'rad/s', 'turn rates, in the chip\'s axes'], acc: [3, 'm/s²', 'acceleration, in the chip\'s axes'], mag: [3, 'µT', 'the compass'], baro: [1, 'm', 'height by the air pressure'], range: [1, 'm', 'the rangefinder'], volts: [1, 'V', 'the motors\' battery'] } },
  fc: { id: 1, from: 'core', hz: 200, label: 'What the flight controller\'s program shows', of: 'show' },
  pi: { id: 2, from: 'nav', hz: 100, label: 'What the Pi\'s program shows', of: 'pi' },
  flow: { id: 3, from: 'floor', hz: 30, label: 'The camera that looks down', fields: { forward: [1, 'rad/s', 'how fast the floor goes by'], left: [1, 'rad/s', 'the same, sideways'], range: [1, 'm', 'the distance it measured with'], quality: [1, '', '0 to 1: how sure it is'] } },
  near: { id: 4, from: 'avoid', hz: 10, label: 'What is around it, by the live map', fields: { mapAge: [1, 's', 'since the map last came'], free: [16, 'm', 'how far it can go, 16 directions, the first ahead, on to the left'], solid: [16, 'm', 'the same, for solid things only'], nearest: [1, 'm', 'to the nearest solid thing at its height (4: none)'], nearF: [1, '', 'that way: forward part'], nearL: [1, '', 'and left part'], body: [1, 'm', 'how near nothing may be'], way: [1, '', '0 no goal, 1 on its way, 2 there, 3 as near as it gets'], goF: [1, '', 'the way to go now: forward part'], goL: [1, '', 'and left part'], left: [1, 'm', 'still to go'], look: [1, '', '1: its camera looks ahead'] } },
  set: { id: 5, from: 'nav', hz: 20, label: 'The controls, as they are set', of: 'knobs' },
};
const JOB_FIRST_BLOCK = 8;    // the jobs' own values: block 8 the first job's, 9 its stand-in's, 10 the second's …
const JOB_GROUPS = new Set(Object.keys(JOB_BLOCKS));

// The controls of the flight program that a job may set: the person's sliders, switches and sticks. Never what arms it, takes it
// off, tests a motor or is the Pi's; nor a knob whose program says "jobs": false.
const jobMaySet = k => !k.from && k.kind !== 'pi' && k.kind !== 'button' && !k.pilot && !k.test && k.jobs !== false && !/^(arm|fly|manual|sequential)$/.test(k.name);

// The jobs a panel lists, checked and completed; throws what is wrong. knobs, show, piShow: the panel's (rtPanel)
function rtJobList(list, knobs = [], show = [], piShow = []) {
  if (list == null) return []; const bad = (n, m) => { throw new Error(`panel: job ${n}: ${m}`); };
  if (!Array.isArray(list)) throw new Error('panel: jobs is a list');
  if (list.length > JOB_MAX) throw new Error(`panel: ${list.length} jobs, there is room for ${JOB_MAX}`);
  const text = (v, n) => String(v ?? '').replace(/\s+/g, ' ').trim().slice(0, n), seen = new Set(), out = [];
  for (const j of list) {
    const name = j && j.name; if (!RT_NAME.test(name || '') || name.length > 24) throw new Error(`panel: a job's name must be a plain name of at most 24 letters (${JSON.stringify(name)})`);
    if (seen.has(name)) bad(name, 'there are two of that name'); if (JOB_GROUPS.has(name) || ['t', 'age'].includes(name)) bad(name, 'that name is taken'); seen.add(name);
    const hz = +(j.hz ?? 10); if (!(hz > 0 && hz <= JOB_HZ_MAX)) bad(name, `hz is how often it runs a second, up to ${JOB_HZ_MAX}`);
    const react = +(j.react ?? Math.max(0.5, 3 / hz)); if (!(react >= 0.02 && react <= 60)) bad(name, 'react is how soon it must react, in seconds: 0.02 to 60');
    const least = Math.min(hz, +(j.least ?? Math.max(0.2, Math.min(hz, 2 / react)))); if (!(least > 0)) bad(name, 'least is the slowest rate it is still useful at');
    const takes = [...new Set(j.takes || [])].map(String); if (takes.length > JOB_TAKES) bad(name, `it takes ${takes.length} values, there is room for ${JOB_TAKES}`);
    for (const t of takes) if (!/^[A-Za-z_$][\w$]*\.[A-Za-z_$][\w$]*$/.test(t)) bad(name, `takes: ${JSON.stringify(t)} isn't "group.value"`);
    const names = new Set(), gives = (j.gives || []).map(g => {
      if (!RT_NAME.test(g?.name || '')) bad(name, 'a value it gives needs a plain name'); if (names.has(g.name) || g.name === 'age') bad(name, `it gives ${g.name} twice, or that name is taken`); names.add(g.name);
      const o = { name: g.name, label: text(g.label, 40) || g.name, ...(text(g.unit, 8) ? { unit: text(g.unit, 8) } : {}) };
      if (g.to != null && g.to !== '') {
        const k = knobs.find(k => k.name === g.to);   // (a control the program hasn't got, or keeps to itself: the job runs, and sets nothing. jobWarn says so)
        o.to = String(g.to); if (k && jobMaySet(k)) Object.assign(o, { knob: knobs.indexOf(k), lo: k.min, hi: k.max });
      }
      return o;
    });
    if (gives.length > JOB_GIVES) bad(name, `it gives ${gives.length} values, there is room for ${JOB_GIVES}`);
    const pn = new Set(), params = (j.params || []).map(p => {
      if (!RT_NAME.test(p?.name || '')) bad(name, 'a parameter needs a plain name'); if (pn.has(p.name)) bad(name, `two parameters are called ${p.name}`); pn.add(p.name);
      const kind = p.kind === 'switch' ? 'switch' : 'slider', min = kind === 'switch' ? 0 : +(p.min ?? 0), max = kind === 'switch' ? 1 : +(p.max ?? 1); if (!(max > min)) bad(name, `${p.name}: max must be more than min`);
      return { name: p.name, kind, label: text(p.label, 40) || p.name, min, max, step: kind === 'switch' ? 1 : +(p.step || (max - min) / 100), value: Math.min(max, Math.max(min, +(p.value ?? min))), ...(text(p.unit, 8) ? { unit: text(p.unit, 8) } : {}) };
    });
    if (params.length > JOB_PARAMS) bad(name, `it has ${params.length} parameters, there is room for ${JOB_PARAMS}`);
    const fn = j.fn && RT_NAME.test(j.fn) ? j.fn : null, program = !fn && j.program ? text(j.program, 40) : null;
    out.push({ name, label: text(j.label, 48) || name, about: text(j.about, 300), icon: text(j.icon, 20) || 'gear', fn, program, on: j.on !== false, hz, react, least, needs: j.needs === 'depth' ? 'depth' : 'linux', first: j.first === 'ground' ? 'ground' : 'board', takes, gives, params });
  }
  return out;
}

// The values there are to take in a program with this panel: [{ id: 'near.nearest', group, field, n, unit, about, from, at }], at: its
// place in the group's row of numbers. others: the jobs, whose own values another may take.
function jobValues(panel, but = null) {
  const out = [];
  for (const [group, B] of Object.entries(JOB_BLOCKS)) {
    let at = 0; const add = (field, n, unit, about) => { out.push({ id: `${group}.${field}`, group, field, n, unit, about, from: B.from, at }); at += n; };
    if (B.fields) for (const [f, [n, unit, about]] of Object.entries(B.fields)) add(f, n, unit, about);
    else if (B.of === 'show') for (const n of panel?.show || []) add(n, 1, '', '');
    else if (B.of === 'pi') for (const n of panel?.pi?.show || []) add(n, 1, '', '');
    else for (const k of panel?.knobs || []) add(k.name, 1, '', k.label !== k.name ? k.label : '');
  }
  for (const j of panel?.jobs || []) if (j.name !== but) j.gives.forEach((g, i) => out.push({ id: `${j.name}.${g.name}`, group: j.name, field: g.name, n: 1, unit: g.unit || '', about: g.label !== g.name ? g.label : '', from: JOB_PRE + j.name, at: i }));
  return out;
}
const jobGroupLabel = (g, panel) => JOB_BLOCKS[g]?.label || (panel?.jobs || []).find(j => j.name === g)?.label || g;

// What s is for this job: { sig, groups: [{ name, flag, age, fields: [{ field, n, dst, at }] }], floats, missing: [takes nobody has] }.
// flag, age, dst: places in the job's row of inputs. t is the first.
function jobInputs(j, panel) {
  const { num, rec, arr, opt, state } = RT, all = jobValues(panel, j.name), by = new Map(), missing = [];
  for (const id of j.takes) { const v = all.find(v => v.id === id); if (!v) { missing.push(id); continue; } if (!by.has(v.group)) by.set(v.group, []); by.get(v.group).push(v); }
  let at = 1; const groups = [], f = { t: num };
  for (const [name, list] of by) {
    const g = { name, flag: at, age: at + 1, fields: [] }; at += 2; const r = { age: num };
    for (const v of list) { g.fields.push({ field: v.field, n: v.n, dst: at, at: v.at }); r[v.field] = v.n > 1 ? arr(num, v.n) : num; at += v.n; }
    f[name] = opt(rec(r)); groups.push(g);
  }
  const sig = { names: ['st', 's', 'knobs', 'dt'], args: [state(), rec(f), rec(Object.fromEntries(j.params.map(p => [p.name, num]))), num], ret: rec(Object.fromEntries(j.gives.map(g => [g.name, num]))) };
  return { sig, groups, floats: at, missing };
}
// What a job returns to leave a control as the person has it: `return { speed: LEAVE };` (jobs_core.h JOB_LEAVE; anything as big counts)
const JOB_LEAVE = 1e30, jobLeaves = v => v >= JOB_LEAVE / 10;
// How long a group may be silent before the job sees null [s]: three of its turns, as slow as it may come, and never a blink
const jobFresh = j => +Math.max(0.3, 3 / j.least).toFixed(3);

// The project's jobs, compiled: [{ job, error: '' or { file, line, reason }, P, sites, inputs, words, steps, bytes, image() }]. One that
// doesn't compile keeps nobody else from running.
function rtJobsCompile(project, panel, constants, debug = true) {
  return (panel?.jobs || []).map(job => {
    const fail = (reason, file = job.fn || 'panel', line = null) => ({ job, error: { file, line, reason }, P: null });
    if (!job.fn) return { job, error: null, P: null };   // (a program does it, or nothing yet)
    const src = project.files?.[job.fn]; if (src == null) return fail(`the job “${job.label}” has no function ${job.fn} yet`, 'panel');
    if (!job.gives.length) return fail(`the job “${job.label}” gives nothing: a function has to return a value`, 'panel');
    const inputs = jobInputs(job, panel); if (inputs.missing.length) return fail(`the job “${job.label}” takes ${inputs.missing.join(', ')}, which this program doesn't have`, 'panel');
    const helpers = { ...project.files }; delete helpers[job.fn]; delete helpers.tick; delete helpers.pi;
    let P; try { P = rnCompileAll({ [job.fn]: src }, { [job.fn]: inputs.sig }, { files: helpers, consts: { C: constants || {}, LEAVE: JOB_LEAVE }, debug }); } catch (e) { return fail(e.message); }
    const bad = Object.entries(P.errors)[0]; if (bad) { const w = P.where[bad[0]] || {}; return fail(w.reason || bad[1], w.file || bad[0], w.line ?? null); }
    try { rnVerify(P); } catch (e) { return fail(e.message); }
    if (P.arenaSize > JOB_ARENA_MAX) return fail(`it needs ${P.arenaSize} numbers of memory; there is room for ${JOB_ARENA_MAX}`);
    if (P.code.length > JOB_CODE_MAX) return fail(`it is ${P.code.length} words of steps; there is room for ${JOB_CODE_MAX}`);
    let img = null; const image = () => img ||= rnImage(P, { keys: [job.fn], tests: [], packState: RT_STATE_MAX });
    return { job, error: null, P, sites: P.sites, inputs, words: P.code.length, steps: P.fns[job.fn].maxSteps, image };
  });
}
// It on the step runner, as the runner has it: run(inputs, params, dt) → { gives, logs } or { error }
function rtJobRunner(X) {
  const P = X.P, f = P.fns[X.job.fn], n = X.job.gives.length; let A = rnArena(P), logs = [];
  P.dbg = (kind, site, A2, tbl, m) => { if (kind !== 'log') return; const v = []; for (let k = 0; k < m / 2; k++) { const a = A2[tbl + 2 * k], c = A2[tbl + 2 * k + 1]; for (let i = 0; i < c; i++) v.push(A2[a + i]); } logs.push({ site, floats: Float32Array.from(v) }); };
  return { restart() { A = rnArena(P); }, run(s, params, dt) {
    A.set(s, f.args[1].addr); params.forEach((v, i) => { A[f.args[2].addr + i] = v; }); A[f.args[3].addr] = dt; logs = [];
    try { rnRun(P, A, X.job.fn); } catch (e) { return { error: e.message, logs }; }
    const gives = Array.from(A.subarray(f.ret.addr, f.ret.addr + n)); return gives.every(Number.isFinite) ? { gives, logs } : { error: 'it gave a value that isn\'t a number', logs };
  } };
}

// Where a job's code starts: a function that says what it gets and returns, for the FC lab
function jobStarter(j, panel) {
  const I = jobInputs(j, panel), name = j.fn || j.name, all = jobValues(panel, j.name), L = [`function ${name}(st, s, knobs, dt) {`, `  // ${j.about || j.label}`];
  for (const g of I.groups) L.push(`  // s.${g.name} (null while nothing of it is heard): ${g.fields.map(f => { const v = all.find(v => v.id === `${g.name}.${f.field}`); return f.field + (f.n > 1 ? `[${f.n}]` : '') + (v.unit ? ` [${v.unit}]` : ''); }).join(', ')}`);
  if (j.params.length) L.push(`  // its parameters: ${j.params.map(p => 'knobs.' + p.name).join(', ')}`);
  if (j.gives.some(g => g.to)) L.push('  // LEAVE: the control stays where the person has it');
  L.push(`  return { ${j.gives.map(g => `${g.name}: ${g.to ? 'LEAVE' : '0'}`).join(', ')} };`, '}', ''); return L.join('\n');
}

if (typeof module !== 'undefined') module.exports = { JOB_BLOCKS, rtJobList, jobValues, jobInputs, rtJobsCompile, rtJobRunner, jobStarter, jobMaySet, jobFresh, JOB_LEAVE };
