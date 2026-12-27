'use strict';
// The person's own jobs in the simulator (rt-jobs.js, job-plan.js; docs/jobs.md): beside the simulated flight program, each at its own
// rate, on the same step runner as the drone's (js/rn-vm.js there, runner/rn.c here). What a job takes from another computer comes as
// late and as seldom as the plan has it, and so do the controls it sets. A stand-in runs along; its values count while the first one's
// aren't heard. software.js runtimeStep calls jobsStep and jobsKnobs. job-link.js has the same for the connected drone.
//
//   R.jobs = { runs: [one for each place a job runs at], ways: Map(what comes from one computer to another), row(), sets: { knob: job id } }

const JOBS_BACK = 1;   // [s] the first one is heard again this long before it is listened to again (jobs_core.h JOBS_BACK)

function jobsStart(R) {
  R.jobs = null; const H = R.jobsOf = jobsHere(); if (!H.list.length || !H.P) return;
  const C = computers(), plan = jobPlan(C), J = R.jobs = { H, runs: [], ways: new Map(), sets: {}, use: [], t0: R.t };
  for (const f of plan.flows) J.ways.set(`${f.block}>${spotId(f.from)}>${spotId(f.to)}`, { f, late: lateBetween(f.from, f.to, C), air: f.from === 'ground' || f.to === 'ground', next: 0, q: [], got: null });
  const params = R.jobParams ||= {};
  H.list.forEach((j, slot) => {
    const o = j.own; if (!o.on || !(o.fn || o.program)) return; const X = o.fn ? jobBuilt(o) : null; params[o.name] ||= Object.fromEntries(o.params.map(p => [p.name, p.value]));
    [jobAt(j.id, C), jobStandIn(j.id, C)].forEach((s, st) => { if (s) J.runs.push({ j, o, slot, st, at: spotId(s), X, run: X && !X.error ? rtJobRunner(X) : null, next: 0, t: null, gives: null, error: '', n: 0, us: 0 }); });
  });
  J.controls = spotId(jobControls(C)); J.gate = jobSourceIds(C);
}
const jobSourceIds = C => Object.fromEntries(Object.values(JOB_BLOCKS).map(B => [B.id, spotId(jobSource(B.from, C))]));
// The design's jobs changed, or their places: those of the simulator begin again as they are now, the flight goes on
function jobsSimAgain() { if (brt.rt && !brt.rt.drone && runtimeOn()) jobsStart(brt.rt); }
const jobsNow = R => { if (R.jobsOf !== jobsHere()) jobsStart(R); return R.jobs; };   // (edited in the FC lab, undone…: the ones there are now)

// The newest of a group, as its own computer has it: { t: when it was so, v: its numbers } or null
function jobRow(R, block, kv) {
  const J = R.jobs, tel = R.tel, P = R.pi; if (block >= JOB_FIRST_BLOCK) { const r = J.runs.find(r => jobBlock(r.slot, r.st) === block); return r?.gives ? { t: r.t, v: r.gives } : null; }
  if (block === JOB_BLOCKS.set.id) return { t: R.t, v: kv };
  if (block === JOB_BLOCKS.pi.id) return P && !P.stopped && P.show?.length ? { t: P.next - 1 / P.L.hz, v: P.show } : null;
  if (block === JOB_BLOCKS.flow.id) return P?.seen?.flow ? { t: P.seen.flow[0], v: [P.seen.flow[1], P.seen.flow[2], P.seen.flow[9], P.seen.flow[10]] } : null;
  if (block === JOB_BLOCKS.near.id) return P?.seen?.near ? { t: P.seen.t, v: P.seen.near } : null;
  if (!tel) return null; const S = 11, nOut = tel[9] | 0, nShow = tel[10] | 0;   // (rt_core.h RT_TEL: the head, then s)
  if (block === JOB_BLOCKS.sensors.id) return { t: tel[1], v: [...tel.slice(S + 1, S + 7), ...tel.slice(S + 9, S + 12), tel[S + 13], tel[S + 15] ? tel[S + 16] : -1, tel[S + 17]] };
  return { t: tel[1], v: Array.from(tel.slice(S + 21 + nOut, S + 21 + nOut + nShow)) };
}
// A group as a computer hears it: its own newest, or what has come over
function jobHeard(R, block, at, kv) {
  const J = R.jobs, w = J.ways.get(`${block}>${block < JOB_FIRST_BLOCK ? J.gate[block] : J.runs.find(r => jobBlock(r.slot, r.st) === block)?.at}>${at}`); return w ? w.got : jobRow(R, block, kv);
}
// A job's values where they are used: the first one's while they are fresh, else the stand-in's (jobs_core.c pick)
function jobPick(R, slot, at, fresh, kv) {
  const J = R.jobs, is = b => { const g = jobHeard(R, b, at, kv); return g && R.t - g.t <= fresh ? g : null; }, a = is(jobBlock(slot)), b = is(jobBlock(slot, 1)), k = `${slot}>${at}`, u = J.use[k] ||= { st: 0, back: null };
  if (u.st && a) { u.back ??= R.t; if (R.t - u.back >= JOBS_BACK) { u.st = 0; u.back = null; } } else u.back = null;
  if (!u.st && !a && b) u.st = 1; if (u.st && !b && a) u.st = 0;
  return u.st ? b : a;
}
// After the flight program's step: what is due goes over, and every job whose turn has come runs. kv: the controls as they are now
function jobsStep(R, kv) {
  const J = R.jobs; if (!J) return; const lost = linkLost();
  for (const w of J.ways.values()) {
    while (w.q.length && w.q[0].at <= R.t + 1e-9) w.got = w.q.shift().g;
    if (R.t + 1e-9 < w.next || w.late > 60 || w.air && lost) continue; w.next = Math.max(w.next + 1 / w.f.rate, R.t);
    const g = jobRow(R, w.f.block, kv); if (g && (!w.last || g.t !== w.last)) { w.last = g.t; w.q.push({ at: R.t + w.late, g: { t: g.t, v: Array.from(g.v) } }); }
  }
  for (const r of J.runs) {
    if (!r.run || r.error || R.t + 1e-9 < r.next) continue; const o = r.o, dt = 1 / o.hz; r.next = Math.max(r.next + dt, R.t);
    const I = r.X.inputs, s = new Float32Array(I.floats), p = R.jobParams[o.name]; s[0] = R.t - J.t0;
    for (const g of I.groups) {
      const B = JOB_BLOCKS[g.name], fresh = Math.max(jobFresh(o), jobCounts(o, jobRate(R, B ? B.id : jobBlock(J.H.list.findIndex(x => x.own.name === g.name)), r.at)));
      const h = B ? jobHeard(R, B.id, r.at, kv) : jobPick(R, J.H.list.findIndex(x => x.own.name === g.name), r.at, fresh, kv); if (!h || R.t - h.t > fresh) continue;
      s[g.flag] = 1; s[g.age] = Math.max(0, R.t - h.t); for (const f of g.fields) for (let i = 0; i < f.n; i++) s[f.dst + i] = Number.isFinite(h.v[f.at + i]) ? h.v[f.at + i] : 0;
    }
    const t0 = performance.now(), out = r.run.run(s, o.params.map(x => p[x.name] ?? x.value), dt); r.us = 0.9 * r.us + 0.1 * (performance.now() - t0) * 1000; r.n++;
    for (const l of out.logs || []) jobLog(R, r, l);
    if (out.error) { r.error = out.error; globalThis.liftlabConsole?.write('error', 'Jobs', `${o.label} stopped: ${out.error}`); continue; }
    r.t = R.t; r.gives = out.gives;
  }
}
const jobRate = (R, block, at) => { for (const w of R.jobs.ways.values()) if (w.f.block === block && spotId(w.f.to) === at) return w.f.rate; return JOB_HZ_MAX; };
// The controls a job sets, in place of the person's, while it says them: not a stick that a hand moves
function jobsKnobs(R, kv) {
  const J = R.jobs; if (!J) return; J.sets = {};
  for (const r of J.runs) if (!r.st) for (const g of jobSets(r.o)) {
    const k = R.C.panel.knobs[g.knob]; if (!k || k.name !== g.to || J.sets[g.to]) continue; if (k.stick && Math.abs(kv[g.knob] - k.value) > 1e-6) continue;
    const h = jobPick(R, r.slot, J.controls, jobCounts(r.o, jobRate(R, jobBlock(r.slot), J.controls)), kv); if (!h || !Number.isFinite(h.v[g.at]) || jobLeaves(h.v[g.at])) continue;
    kv[g.knob] = Math.min(g.hi, Math.max(g.lo, h.v[g.at])); J.sets[g.to] = r.j.id;
  }
}
// A log line of a job's function: at most 20 a second of each, as the drone's
function jobLog(R, r, l) {
  const S0 = r.X.sites[l.site]; if (!S0) return; const T = r.tok ||= {}; if (T[l.site] && R.t - T[l.site] < 0.05) return; T[l.site] = R.t;
  jobLogSay(r.o, S0, l.floats, r.n, 'the simulator');
}
function jobLogSay(o, S0, f, step, where) {
  let at = 0; const vals = []; for (const p of S0.parts) { if (p.label !== undefined || p.none) continue; const n = tsize(p.t); vals.push(f.subarray(at, at + n)); at += n; }
  globalThis.liftlabConsole?.write('info', `Job: ${o.label}`, rtDecode(S0, k => vals[k]).map(p => p.label !== undefined ? p.label : rtFmt(p.value)).join(' '), { file: S0.file, line: S0.line, step, where });
}

/* ───────── what one of them does now ───────── */
// { from: 'sim' | 'drone', gives: [numbers] or null, error, says, hz, us (a run), stand: the stand-in's values are used } or null: it doesn't run
function jobLive(id) {
  const D = typeof jobLinkLive === 'function' ? jobLinkLive(id) : undefined; if (D !== undefined) return D;
  const R = brt.rt, J = R && !R.drone ? R.jobs : null; if (!J) return null;
  const j = jobOf(id), first = J.runs.find(r => r.j.id === id && !r.st), st = J.runs.find(r => r.j.id === id && r.st); if (!first) return null;
  if (j.own.program) return { from: 'sim', gives: null, error: '', says: 'The simulator doesn\'t start programs: it runs on the real drone and its ground computer only.' };
  const stand = Object.entries(J.use).some(([k, u]) => u.st && k.startsWith(first.slot + '>')), r = stand && st ? st : first; return { from: 'sim', gives: r.gives, error: first.error, says: '', hz: j.hz, us: r.us, stand };
}
// The job that sets this control now, or null
const jobSetting = name => { const D = typeof jobLinkSets === 'function' ? jobLinkSets(name) : undefined, id = D !== undefined ? D : brt.rt && !brt.rt.drone ? brt.rt.jobs?.sets[name] : null; return id ? jobOf(id) || null : null; };
// A parameter moved: at once, where the job runs
function jobParam(o, name, v) {
  const R = brt.rt; if (R) ((R.jobParams ||= {})[o.name] ||= Object.fromEntries(o.params.map(p => [p.name, p.value])))[name] = v; if (typeof jobLinkParam === 'function') jobLinkParam(o, name, v);
}
const jobParamNow = (o, name) => (typeof jobLinkParams === 'function' ? jobLinkParams(o.name) : undefined)?.[name] ?? brt.rt?.jobParams?.[o.name]?.[name] ?? o.params.find(p => p.name === name)?.value;

if (typeof module !== 'undefined') module.exports = { jobsStart, jobsStep, jobsKnobs, jobLive, jobParam };
