'use strict';
// What goes between the person's own jobs (rt-jobs.js) and the rest of the drone, and how often: fitted to the links there are.
// Each group of values has one place it comes from. A job on another computer asks for the numbers it needs of it, as often as it
// runs; over a link without room for all of it they come less often, down to the slowest rate the job is still useful at. Only the
// newest of each counts (runner/link/dlink.h), the controls and the telemetry go before them, and the pictures get what is left.
// What a link can't give is time: a job that has to react sooner than the values can go there and back may not run there.
//
// The simulator (job-run.js) and the drone (job-link.js, runner/jobs/) both go by this plan.

const jobBlock = (slot, standIn = 0) => JOB_FIRST_BLOCK + 2 * slot + (standIn ? 1 : 0);
const jobSlot = id => jobsOwn().findIndex(j => j.id === id);
const jobGroups = o => o.groups ||= jobInputs(o, jobsHere().P).groups;
const jobSets = o => o.gives.map((g, at) => ({ ...g, at })).filter(g => g.knob != null);   // (the controls it sets)
// Where a group of LiftLab's is to be had: the flight controller's are in the telemetry of the computer that talks to it
function jobSource(from, C) { const at = jobAt(from, C); return at && at !== 'ground' && BOARD_KINDS[at.kind].mcu ? gateOf(C) : at; }
// Where the controls go in: the computer that has the flight program's slow part, else the one that talks to the flight controller
const jobControls = C => jobAt('nav', C) || gateOf(C);
// From one computer to another, one way [s]: a small message
function lateBetween(a, b, C) {
  if (!a || !b || spotId(a) === spotId(b)) return 0;
  if (a === 'ground' || b === 'ground') { const l = jobLink(C); return l ? linkLate(l, 60) : Infinity; }
  return 0.002;   // (a wire)
}
// From what it sees to what it does, at worst [s], if it ran there
function jobLoop(j, s, C) {
  const from = jobGroups(j.own).map(g => JOB_BLOCKS[g.name] ? jobSource(JOB_BLOCKS[g.name].from, C) : jobAt(JOB_PRE + g.name, C));
  return Math.max(0, ...from.map(a => lateBetween(a, s, C))) + 1 / j.hz + (jobSets(j.own).length ? lateBetween(s, jobControls(C), C) : 0);
}
function jobTooLate(j, s, C) {
  const t = jobLoop(j, s, C); if (t <= j.react + 1e-9) return '';
  return !Number.isFinite(t) ? 'No link to the ground is on' : `Too late there: it would act ${jobTime(t)} after what it sees, and must within ${jobTime(j.react)}`;
}

/* ───────── what crosses the links for them ───────── */
const JOB_MSG = 24;       // a message's own bytes on the way (dlink's packet, the datagram's head); each group in it 4 more
// [{ block, name, from, to, at: the numbers' places in the group, want, least (a second), rate, for: [job ids], links, fits }]
let jobPlanMemo = { key: null, plan: null };
function jobPlan(C = computers()) {
  const H = jobsHere(); if (!H.list.length) return { flows: [], links: {}, home: [] };
  const key = JSON.stringify([C.boards, C.ground, C.links, C.standIn]); if (jobPlanMemo.key === key && jobPlanMemo.H === H) return jobPlanMemo.plan;
  const flows = [], links = {}, home = [];   // (home: what LiftLab's own programs there tell a job beside them, no link between)
  const add = (block, name, from, to, at, n, want, least, id) => {
    if (!from || !to) return; const near = spotId(from) === spotId(to); if (near && block >= JOB_FIRST_BLOCK) return; const list = near ? home : flows;
    let f = list.find(f => f.block === block && spotId(f.from) === spotId(from) && spotId(f.to) === spotId(to)); if (!f) list.push(f = { block, name, from, to, at: new Set(), want: 0, least: 0, for: [] });
    for (let i = 0; i < n; i++) f.at.add(at + i); f.want = Math.max(f.want, want); f.least = Math.max(f.least, Math.min(want, least)); if (!f.for.includes(id)) f.for.push(id);
  };
  H.list.forEach((j, slot) => {
    if (!j.own.on || !(j.own.fn || j.own.program)) return;
    [jobAt(j.id, C), jobStandIn(j.id, C)].forEach((s, st) => {
      if (!s) return;
      for (const g of jobGroups(j.own)) {
        const B = JOB_BLOCKS[g.name], k = B ? -1 : H.list.findIndex(x => x.own.name === g.name);
        const from = B ? [[B.id, jobSource(B.from, C)]] : [[jobBlock(k), jobAt(JOB_PRE + g.name, C)], [jobBlock(k, 1), jobStandIn(JOB_PRE + g.name, C)]];
        for (const [block, a] of from) for (const f of g.fields) add(block, g.name, a, s, f.at, f.n, Math.min(B ? B.hz : H.list[k].hz, j.hz), j.own.least, j.id);
      }
      for (const g of jobSets(j.own)) add(jobBlock(slot, st), j.own.name, s, jobControls(C), g.at, 1, j.hz, j.own.least, j.id);
    });
  });
  const cost = f => JOB_MSG + 4 + 4 * f.at.length, base = flows.length ? jobTrafficBase(C) : {};
  for (const f of [...flows, ...home]) f.at = [...f.at].sort((a, b) => a - b);
  for (const f of flows) f.links = wayBetween(f.from, f.to, C); for (const f of home) f.rate = f.want;
  for (const w of new Set(flows.flatMap(f => f.links))) {
    const on = flows.filter(f => f.links.includes(w)), sum = k => on.reduce((n, f) => n + cost(f) * f[k], 0);
    const rest = (base[w] || []).filter(f => f.size !== 'pictures').reduce((n, f) => n + f.rate, 0), room = linkLoad(w, C, {}).room * JOB_ROOM - rest, want = sum('want'), least = sum('least');
    links[w] = { room, want, least, part: want <= room ? 1 : want > least ? Math.max(0, (room - least) / (want - least)) : 0, fits: least <= room };
  }
  for (const f of flows) { const part = Math.min(1, ...f.links.map(w => links[w].part)); f.rate = f.least + (f.want - f.least) * part; f.fits = f.links.every(w => links[w].fits); f.bytes = cost(f) * f.rate; }
  jobPlanMemo = { key, H, plan: { flows, links, home } }; return jobPlanMemo.plan;
}
// How long a value of this job counts after it was measured [s]: some of its turns, as often as it comes, and never a blink
const jobCounts = (o, rate = o.hz) => +Math.max(0.3, 3 / Math.max(0.05, Math.min(o.hz, rate))).toFixed(3);

/* ───────── how one of them does ───────── */
function jobOwnState(j, at, C) {
  const o = j.own, bad = says => ({ tone: 'bad', says }), warn = says => ({ tone: 'warn', says });
  if (!o.on) return warn('Switched off.');
  if (!o.fn && !o.program) return warn('Nothing does it yet: give it a function or a program.');
  const X = o.fn && jobBuilt(o); if (X?.error) return bad(`${X.error.file}${X.error.line ? ':' + X.error.line : ''}: ${X.error.reason}.`);
  if (typeof droneOn === 'function' && droneOn() && typeof jobLinkLive !== 'function') return warn('Simulator only so far: the connected drone doesn\'t run it.');
  const live = typeof jobLive === 'function' ? jobLive(j.id) : null; if (live?.error) return bad(`It stopped: ${live.error}.`);
  const slow = jobPlan(C).flows.filter(f => f.for.includes(j.id)); if (slow.some(f => !f.fits)) return bad('The link has no room for what it needs, even at its slowest.');
  const lost = o.gives.filter(g => g.to && g.knob == null); if (lost.length) return warn(`It would set ${lost.map(g => g.to).join(', ')}, which this flight program doesn't have, or keeps to itself.`);
  const twice = o.gives.filter(g => g.knob != null && jobsOwn().some(k => k !== j && k.own.on && jobSlot(k.id) < jobSlot(j.id) && k.own.gives.some(h => h.knob === g.knob))); if (twice.length) return warn(`Another job sets “${twice.map(g => jobsHere().P.knobs[g.knob].label).join('”, “')}” too, and goes first.`);
  if (live?.says) return warn(live.says);
  if (at !== 'ground' && at !== gateOf(C)) return warn(`Simulator only: on a real drone your own jobs run on ${gateOf(C).name}, or on the ground.`);
  return { tone: '', says: '' };
}

if (typeof module !== 'undefined') module.exports = { jobPlan, jobLoop, jobTooLate, jobOwnState };
