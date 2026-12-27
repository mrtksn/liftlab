'use strict';
// The architecture: which job runs on which computer, what then crosses the links between them, and what the drone does when the
// ground isn't heard. The jobs, what each needs, what goes between them and the ready-made setups are data: defaults/jobs.json.
// Where each is, is the design's: computers().boards[].tasks and ground.tasks (boards.js keeps them valid). Only what is here says
// where a job may go; architecture-ui.js draws it and moves them.
//
//   board        a computer on the drone (its entry in computers().boards)
//   GROUND       the ground computer: 'ground' wherever a computer is named by its id
const JOBS = LL_DEFAULTS.jobs.jobs, JOB_FLOWS = LL_DEFAULTS.jobs.flows, JOB_ICONS = LL_DEFAULTS.jobs.icons;
// The person's own (rt-jobs.js): the design's flight program lists them, so they come and go with it. Beside LiftLab's, by the id
// 'my:NAME'; own: the job as the panel has it. Read again only when the program changes.
let jobsRead = { panel: null, constants: null, files: null, P: null, list: [], built: null };
const jobProgram = () => typeof softwareOf === 'function' ? softwareOf()?.project || null : null;
function jobsHere() {
  const pr = jobProgram(), src = pr ? pr.panel : null; if (jobsRead.panel === src && jobsRead.files === pr?.files && jobsRead.constants === pr?.constants) return jobsRead;
  let P = null; try { P = pr ? rtPanelOf(pr) : null; } catch (e) {}
  return jobsRead = { panel: src, constants: pr?.constants, files: pr?.files, P, list: (P?.jobs || []).map(jobWrap), built: null };
}
const jobsOwn = () => jobsHere().list;
// The panel of the program that runs, or else the design's (null: it has none, or it doesn't read)
const jobsPanel = () => (typeof rtNow === 'function' ? rtNow()?.C?.panel : null) || jobsHere().P;
const jobWrap = o => {
  const run = { program: o.fn ? `Your function ${o.fn}` : o.program ? jobProgramName(o.program) : 'Nothing yet' };
  return { id: JOB_PRE + o.name, own: o, label: o.label, short: o.label, about: o.about, icon: JOB_ICONS[o.icon] || JOB_ICONS.gear, react: o.react, hz: o.hz, needs: o.needs, first: o.first, ground: true, runs: { board: run, ground: run } };
};
const jobProgramName = id => LL_DEFAULTS.jobs.programs?.[id]?.label || id;
// It compiled (rt-jobs.js rtJobsCompile): { P, error … }, or null when it has no function
function jobBuilt(o) {
  const H = jobsHere(); if (!H.built) { let C = {}; try { C = JSON.parse(rtText(H.constants) || '{}'); } catch (e) {} H.built = H.P ? rtJobsCompile({ files: H.files }, H.P, C) : []; }
  return H.built.find(X => X.job.name === o.name) || null;
}
const jobsAll = () => [...JOBS, ...jobsOwn()];
const jobOf = id => JOBS.find(j => j.id === id) || (typeof id === 'string' && id.startsWith('my:') ? jobsOwn().find(j => j.id === id) : undefined);
const jobHead = j => j.with ? jobOf(j.with) : j;              // the one it goes along with, or itself
const jobMoves = j => !j.with && (j.id in TASKS || !!j.own);  // has a place of its own, to choose
// Where it is: a board, 'ground', or null (nobody does it)
function jobAt(id, C = computers()) {
  const j = jobHead(jobOf(id)); if (!jobMoves(j)) return 'ground';
  if (j.own) return C.boards.find(b => b.tasks.includes(j.id)) || (C.ground.tasks?.includes(j.id) ? 'ground' : jobFirst(j, C));
  return C.boards.find(b => b.tasks.includes(j.id)) || (onGround(j.id, C) ? 'ground' : null);
}
// Where one of the person's own begins: where it asks to, if that can do it
const jobFirst = (j, C) => (j.first !== 'ground' && C.boards.find(b => taskFits(j.id, b.kind))) || 'ground';
// The computer that does it too, and takes over when the first isn't heard: a board, 'ground' or null
function jobStandIn(id, C = computers()) { const at = C.standIn?.[id], s = at == null ? null : spotOf(at, C); return s && spotId(s) !== spotId(jobAt(id, C)) && !jobWhyNot(id, s, C) ? s : null; }
const spotId = s => s && s !== 'ground' ? s.id : s;
const spotOf = (id, C = computers()) => id === 'ground' ? 'ground' : C.boards.find(b => b.id === +id) || null;
const spotKind = (s, C = computers()) => s === 'ground' ? C.ground.kind : s.kind;
const spotName = (s, C = computers()) => s === 'ground' ? C.ground.name : s.name;
const jobsAt = (s, C = computers()) => jobsAll().filter(j => spotId(jobAt(j.id, C)) === spotId(s));
const jobsSay = (s, C = computers()) => jobsAt(s, C).filter(j => !j.with && !jobIdle(j)).map(j => j.short).join(', ');
const jobTime = s => s < 1 ? +(s * 1000).toPrecision(2) + ' ms' : +s.toPrecision(2) + ' s';
// Why it can't go there ('': it can)
function jobWhyNot(id, s, C = computers()) {
  const j = jobOf(id), K = BOARD_KINDS[spotKind(s, C)];
  if (s === 'ground' && !j.runs.ground) return `Too far from the motors: it must react within ${jobTime(j.react)}`;
  if (j.needs === 'mcu') return K.mcu ? '' : `Needs a microcontroller: Linux can't promise ${jobTime(j.react)}`;
  if (K.mcu) return 'Needs a Linux computer';
  if (j.needs === 'depth' && !taskFits(id, spotKind(s, C))) return K.depthTime > 0 ? `Too slow: ${jobTime(K.depthTime)} for a picture's depth` : 'Too slow to find the depth of a picture';
  return j.own ? jobTooLate(j, s, C) : '';
}

/* ───────── the links between the computers ───────── */
// The board the ground talks to: the one that holds the drone's place, else a Linux board, else the flight controller
const gateOf = (C = computers()) => { const at = jobAt('nav', C); return (at && at !== 'ground' ? at : null) || C.boards.find(b => !BOARD_KINDS[b.kind].mcu) || boardWith('core', C) || C.boards[0]; };
const boardWith = (id, C) => C.boards.find(b => b.tasks.includes(id)) || null;
// The middle of the drone, that its other boards are wired to
const hubOf = (C = computers()) => boardWith('core', C) || C.boards.find(b => BOARD_KINDS[b.kind].mcu) || C.boards[0];
// The link the drone would fly by: the first one on that goes both ways
const jobLink = (C = computers()) => linksOn(C).find(linkBothWays) || null;
// From a computer to the hub, link by link: 'radio' and the boards' wires (named by the board's id)
function wayIn(s, C) {
  const hub = hubOf(C), out = []; if (s === 'ground') { out.push('radio'); s = gateOf(C); }
  if (s && s.id !== hub.id) out.push('wire:' + s.id);
  return out;
}
// What crosses each link: { 'radio' | 'wire:ID': [{ what, from, to: [], rate (bytes a second), up (towards the ground) }] }
function jobTraffic(C = computers()) {
  const on = jobTrafficBase(C), named = f => JOB_BLOCKS[f.name]?.label || jobsOwn().find(j => j.own.name === f.name)?.label || f.name;
  const pic = jobPictures(C); for (const f of on.radio || []) if (f.size === 'pictures') { f.rate = pic.bytes; f.pic = pic; }
  if (jobsOwn().length) for (const f of jobPlan(C).flows) for (const w of f.links) (on[w] ||= []).push({ what: named(f), own: f, from: f.block < JOB_FIRST_BLOCK ? JOB_BLOCKS[f.name].from : JOB_PRE + f.name, to: f.for.map(t => t === JOB_PRE + f.name ? 'nav' : t),   // (its own: the controls it sets)
      rate: f.bytes, up: w === 'radio' ? f.to === 'ground' : wayIn(f.from, C).includes(w) });
  return on;
}
// The links from one computer to another
const wayBetween = (a, b, C) => { const A = wayIn(a, C), B = wayIn(b, C); return [...A.filter(x => !B.includes(x)), ...B.filter(x => !A.includes(x))]; };
// (what LiftLab's own jobs tell each other)
function jobTrafficBase(C) {
  const on = {}, panel = jobsPanel(), link = jobLink(C);
  const cams = jobCameras(), motors = cfg.comps.filter(c => c.type === 'motor').length;
  const kept = panel && typeof tkCount === 'function' ? (n => n.kept / n.all)(tkCount(tkOff(), panel, motors)) : 1;
  const size = { readings: 8 + 4 * (32 + (panel?.show.length ?? 24) + motors), aims: 8 + 4 * (32 + (panel?.pi?.show.length ?? 24)), knobs: 8 + 4 * (panel?.knobs.length ?? 32) };
  for (const x of JOB_FLOWS) {
    if (jobIdle(jobOf(x.from))) continue; const f = jobIdle(jobOf(x.to)) ? { ...x, to: 'core' } : x;   // (no slow part: what it would hear goes to the fast one)
    const a = jobAt(f.from, C), b = jobAt(f.to, C); if (!a || !b || spotId(a) === spotId(b)) continue;
    const A = wayIn(a, C), way = wayBetween(a, b, C);
    if (f.size === 'pictures' && !cams.pi) continue;
    for (const w of way) {
      const hz = f.size === 'pictures' ? LIVE.hz * cams.pi : w === 'radio' && f.kept && link?.hz ? Math.min(f.hz, link.hz) : f.hz;
      const bytes = f.size === 'pictures' ? JOB_PICTURE * (LIVE.width / 160) ** 2 : f.size ? size[f.size] * (f.kept && w === 'radio' ? kept : 1) : f.bytes;
      if (w === 'radio' && f.size === 'pictures' && link && link.pictures === false) continue;
      const up = w === 'radio' ? b === 'ground' : A.includes(w), same = (on[w] ||= []).find(x => x.from === f.from && x.up === up && x.size === f.size && f.size);
      if (same) { same.rate = Math.max(same.rate, bytes * hz); if (!same.to.includes(f.to)) same.to.push(f.to); }   // (the same readings cross once, and are passed on)
      else on[w].push({ what: f.what, size: f.size, from: f.from, to: [f.to], rate: bytes * hz, up });
    }
  }
  return on;
}
const JOB_ROOM = 0.85;      // of a link's room: the rest for what is sent again
const JOB_PICTURE = 3800;   // a camera's picture for the map, 160 wide [bytes] (docs/map-navigation.md)
// The pictures for the map as the radio has room for them beside all the rest: fewer first, then smaller, down to the least the map can
// be made from (defaults/settings.json liveMap.least). { w, hz, n: of so many cameras, bytes: a second, fits }
function jobPictures(C = computers()) {
  const n = jobCameras().pi, l = typeof droneOn === 'function' && droneOn() ? dlLink() : jobLink(C), of = (w, hz) => JOB_PICTURE * (w / 160) ** 2 * hz * n, out = (w, hz, fits) => ({ w, hz, n, bytes: of(w, hz), fits }), { width, hz, least } = LIVE;
  if (!n || !l || l.pictures === false) return out(width, hz, true); const other = (jobTrafficBase(C).radio || []).filter(f => f.size !== 'pictures').reduce((n, f) => n + f.rate, 0) + (jobsOwn().length ? jobPlan(C).flows.filter(f => f.links.includes('radio')).reduce((n, f) => n + f.bytes, 0) : 0);
  const left = Math.max(0, linkRoom(l) * JOB_ROOM - other); if (of(width, hz) <= left) return out(width, hz, true);
  const few = Math.max(least.hz, Math.floor(left / of(width, 1))); if (of(width, few) <= left) return out(width, few, true);
  const small = Math.max(least.width, 16 * Math.floor(Math.sqrt(left / of(1, few)) / 16)); return out(small, few, of(small, few) <= left);
}
// The cameras the map is made from: those whose pictures come by the drone's own link, and those that stream by one of their own
function jobCameras() {
  const flow = cfg.comps.some(c => c.type === 'sensor' && c.kind === 'flow'), parts = cfg.comps.filter(c => c.camera && !cameraIsFlow(c)), from = k => parts.filter(c => cameraFrom(c) === k).length;
  return { pi: (flow ? 1 : 0) + from('pi'), own: from('http') };
}
// The busiest way of a link, and what it has room for [bytes a second]
function linkLoad(w, C = computers(), T = jobTraffic(C)) {
  const sum = up => (T[w] || []).filter(f => f.up === up).reduce((n, f) => n + f.rate, 0), up = sum(true), down = sum(false);
  if (w === 'radio') { const l = jobLink(C); return { rate: up + down, room: l ? linkRoom(l) : 0 }; }   // (a radio's both ways share the air)
  return { rate: Math.max(up, down), room: 92160 };   // (921600 baud: hardware.js boardLinks)
}
// How late the ground's part of a talk with the flight controller is, one way [s]: a frame of its readings over the link
const groundLate = (C = computers()) => { const l = jobLink(C); return l ? linkLate(l, 300) : Infinity; };

/* ───────── how each job does where it is ───────── */
// { tone: '' | 'warn' | 'bad', says }: '' and nothing to say when all is well
function jobState(id, C = computers()) {
  const j = jobOf(id), at = jobAt(id, C); if (j.with || !jobMoves(j) || jobIdle(j)) return { tone: '', says: '' };
  if (!at) return { tone: 'bad', says: 'Nobody does it: the motors stay off.' };
  const no = jobWhyNot(id, at, C); if (no) return { tone: 'bad', says: no + '.' };
  if (j.own) return jobOwnState(j, at, C);
  if (id === 'nav' && at === 'ground') {
    const l = jobLink(C), late = groundLate(C); if (!l) return { tone: 'bad', says: 'No link to the ground is on: nothing holds its place.' };
    if (late > j.react) return { tone: 'bad', says: `${LINK_KINDS[l.kind].label} takes about ${jobTime(late)} one way: too late to hold its place (${jobTime(j.react)}). Use a quicker link.` };
  }
  const run = j.runs[at === 'ground' ? 'ground' : 'board'], p = typeof jobLinkProgram === 'function' ? jobLinkProgram(id) : null;   // (its program there, while a drone is connected)
  if (p?.state === 'missing') return { tone: 'warn', says: `${run.program} isn't installed on ${at === 'ground' ? 'this computer' : at.name}.` };
  if (p?.state === 'stopped') return { tone: 'bad', says: `${run.program}: ${p.says}.` };
  return p?.state === 'runs' ? { tone: '', says: '' } : run.simulated ? { tone: 'warn', says: run.simulated } : { tone: '', says: '' };
}
// Whether the design's flight program has this part at all (a starter has no slow one)
const jobInProgram = j => { if (j.own) return !!(j.own.fn || j.own.program) && j.own.on; const p = jobsPanel(); return !j.part || !p || p.slow !== false; };
const jobIdle = j => !j.own && !jobInProgram(j);   // (one of LiftLab's that nothing runs)

/* ───────── the ground not heard ───────── */
// What the drone does then: 'hovers' | 'lands' | 'covers' (what its program says of itself, one without a slow part) | 'stops' |
// 'none', by where its parts are and what its program covers
function quietDrone(C = computers()) {
  const p = jobsPanel(); if (!jobAt('core', C)) return 'none'; if (p?.slow === false) return p.cover ? 'covers' : 'stops';
  if (jobAt('nav', C) === 'ground') return !p || p.cover ? 'lands' : 'stops';
  return !p || p.pi?.cover ? 'hovers' : 'stops';
}
// (a job of the person's own: on the ground it is gone, unless one on the drone stands in)
const quietOwn = (id, at, C) => { const st = jobStandIn(id, C); return at === 'ground' ? st && st !== 'ground' ? { on: true, says: `${st.name} takes over` } : { on: false, says: 'gone' } : { on: true, says: 'goes on' }; };
const quietSays = (C = computers()) => { const q = quietDrone(C); return q === 'covers' ? sentence(rtQuiet(jobsPanel())) + '.' : LL_DEFAULTS.jobs.quiet[q]; };
// What becomes of one job then: { on: it goes on, says }
function quietJob(id, C = computers()) {
  const at = jobAt(id, C), drone = quietDrone(C); if (jobOf(id).own) return quietOwn(id, at, C);
  if (at === 'ground' || !at) return { on: false, says: 'gone' };
  if (drone === 'stops' && id !== 'log') return { on: false, says: 'stops' };
  if (id === 'core' || drone === 'covers') return { on: true, says: drone === 'lands' ? 'lands it' : 'goes on' };
  if (id === 'nav') return { on: true, says: 'hovers' };
  if (id === 'avoid') return { on: true, says: jobAt('map', C) === 'ground' ? 'by the last map' : 'goes on' };
  return { on: true, says: 'goes on' };
}

/* ───────── moving them ───────── */
// Give a job to a computer (a board's id or 'ground'; null: to nobody, the flight program only). '' or why not
function jobPlace(id, to) {
  const C = JSON.parse(JSON.stringify(computers())), s = to == null ? null : spotOf(to, C), no = to == null ? '' : s ? jobWhyNot(id, s, C) : 'No such computer'; if (no) return no;
  if (spotId(jobAt(id, C)) === spotId(s)) return '';
  const own = !!jobOf(id).own, was = own ? jobAt(id, C) : null; jobMove(C, id, s);
  if (own && C.standIn && spotId(spotOf(C.standIn[id], C)) === spotId(s)) C.standIn[id] = spotId(was);   // (it was the stand-in: they change places)
  setComputers(C, `job:${id}:${to}`, !!jobOf(id).flies); if (own) jobsChanged(); return '';
}
// The computer that stands in for it (null: none). '' or why not
function jobStandInSet(id, to) {
  const C = JSON.parse(JSON.stringify(computers())), s = to == null ? null : spotOf(to, C), no = to == null ? '' : s ? jobWhyNot(id, s, C) : 'No such computer'; if (no) return no;
  C.standIn = { ...C.standIn }; if (s) C.standIn[id] = spotId(s); else delete C.standIn[id]; setComputers(C, `standin:${id}`, false); jobsChanged(); return '';
}
// The person's own jobs, or where they run, changed: the simulator and the connected drone take them as they are now (job-run.js, job-link.js)
function jobsChanged() { if (typeof jobsSimAgain === 'function') jobsSimAgain(); if (typeof jobsLinkAgain === 'function') jobsLinkAgain(); }
function jobMove(C, id, s) {
  for (const x of [...C.boards, C.ground]) x.tasks = (x.tasks || []).filter(t => t !== id);
  if (s) (s === 'ground' ? C.ground : s).tasks.push(id);
  if (id === 'core') C.unassignedCore = !s;
}

/* ───────── setups: arrangements with a name ───────── */
// { id, label, about, boards: [{ kind, jobs: [id…] }], ground: [id…] }: the computers with a job, and what each does; a job it
// doesn't name stays where it is. kind: what is added when the drone has no computer that can do those jobs. LiftLab's own are in
// defaults/jobs.json; what the person makes, changes and removes is this browser's, and LiftLab's can always be brought back.
const SETUPS_LS = 'liftlab.setups';
let setupsMine = null;   // { mine: [setups], edited: { id: a setup in place of LiftLab's }, gone: [ids of LiftLab's] }
function setupFix(s) {
  const txt = (v, n) => String(v ?? '').trim().slice(0, n), seen = new Set(), list = a => (Array.isArray(a) ? a : []).filter(t => (Object.hasOwn(TASKS, t) || TASK_OWN.test(t)) && !seen.has(t) && seen.add(t));
  if (!s || typeof s !== 'object' || !txt(s.id, 40) || !txt(s.label, 32)) return null;
  const boards = (Array.isArray(s.boards) ? s.boards : []).slice(0, BOARD_MAX).map(b => ({ kind: txt(b?.kind, 32), jobs: list(b?.jobs) })).filter(b => b.kind && b.jobs.length);
  return { id: txt(s.id, 40), label: txt(s.label, 32), about: txt(s.about, 160), boards, ground: list(s.ground).filter(t => TASK_OWN.test(t) || TASKS[t].ground) };
}
function setupsOwn() {
  if (setupsMine) return setupsMine; let s = null; try { s = JSON.parse(localStorage.getItem(SETUPS_LS)); } catch (e) {}
  const mine = (Array.isArray(s?.mine) ? s.mine : []).map(setupFix).filter(Boolean), edited = {}, ours = LL_DEFAULTS.jobs.setups.map(S => S.id);
  for (const id of ours) { const e = setupFix(s?.edited?.[id]); if (e) edited[id] = { ...e, id }; }
  return setupsMine = { mine, edited, gone: ours.filter(id => Array.isArray(s?.gone) && s.gone.includes(id)) };
}
const setups = () => { const o = setupsOwn(); return [...LL_DEFAULTS.jobs.setups.filter(S => !o.gone.includes(S.id)).map(S => o.edited[S.id] || S), ...o.mine]; };
const setupShipped = id => LL_DEFAULTS.jobs.setups.some(S => S.id === id);
const setupsChanged = () => { const o = setupsOwn(); return o.gone.length + Object.keys(o.edited).length > 0; };
// Keep them. '' or why this browser didn't
function setupsKeep() { try { localStorage.setItem(SETUPS_LS, JSON.stringify(setupsMine)); return ''; } catch (e) { return 'This browser didn\'t keep it: ' + e.message; } }
// Save one: with the id of one there is, in its place; without, a new one. { id } or { error }
function setupSave(s) {
  const o = setupsOwn(), S = setupFix({ ...s, id: s.id || `mine-${Math.max(0, ...o.mine.map(m => +m.id.split('-')[1] || 0)) + 1}` }); if (!S) return { error: 'Give it a name.' };
  if (setups().some(x => x.id !== S.id && x.label.toLowerCase() === S.label.toLowerCase())) return { error: 'There is one with that name already.' };
  if (setupShipped(S.id)) o.edited[S.id] = S; else { const i = o.mine.findIndex(m => m.id === S.id); if (i < 0) o.mine.push(S); else o.mine[i] = S; }
  const error = setupsKeep(); return error ? { error } : { id: S.id };
}
function setupRemove(id) { const o = setupsOwn(); if (setupShipped(id)) { delete o.edited[id]; if (!o.gone.includes(id)) o.gone.push(id); } else o.mine = o.mine.filter(m => m.id !== id); return setupsKeep(); }
function setupsRestore() { const o = setupsOwn(); o.edited = {}; o.gone = []; return setupsKeep(); }   // (LiftLab's as they came; the person's own stay)
// A setup without the person's own jobs that this design hasn't got
const setupHere = S => { const has = a => a.filter(t => !!jobOf(t)); return { ...S, boards: S.boards.map(e => ({ ...e, jobs: has(e.jobs) })).filter(e => e.jobs.length), ground: has(S.ground) }; };
// The design's arrangement now, as a setup has it
const setupFrom = (C = computers()) => ({ boards: C.boards.filter(b => b.tasks.length).map(b => ({ kind: b.kind, jobs: b.tasks.slice() })), ground: (C.ground.tasks || []).slice() });
const setupSame = (S0, C) => {
  const S = setupHere(S0);
  const at = S.boards.map(e => { const b = jobAt(e.jobs[0], C); return b && b !== 'ground' && e.jobs.every(t => jobAt(t, C) === b) ? b : null; });
  return at.every(Boolean) && new Set(at).size === at.length && S.ground.every(t => jobAt(t, C) === 'ground') && (at.length > 0 || S.ground.length > 0);
};
// The setup the design is in, or null. Of several the one asked for, else the nearest: the same computers, the most jobs named
function setupNow(C = computers(), id = null) {
  const near = s => { const S = setupHere(s); return S.boards.filter(e => jobAt(e.jobs[0], C).kind === e.kind).length * 10 + S.boards.reduce((n, e) => n + e.jobs.length, S.ground.length); };
  const fit = setups().filter(S => setupSame(S, C)); return fit.find(S => S.id === id) || fit.sort((a, b) => near(b) - near(a))[0] || null;
}
// Put the design into a setup: a computer that can do the jobs takes them (the person's own first, one that has them already before
// another); one the drone hasn't got is added. { error } or { added: [names], idle: [names of boards left without a job] }. One that a
// setup added and nobody has used since goes again with it, so that they can be tried one after the other; the person's own always stay.
const setupAdded = new Set();   // (drone and board's id, this visit)
function setupUse(S0) {
  const S = setupHere(S0);
  const C = JSON.parse(JSON.stringify(computers())), added = [], used = new Set(), auto = b => setupAdded.has(mine(b)), mine = b => `${typeof fleet !== 'undefined' ? fleet.selected?.id : ''}:${b.id}:${b.kind}`, had = new Set(C.boards.filter(b => b.tasks.length).map(b => b.id));
  const put = [];
  for (const e of S.boards) {
    const can = b => e.jobs.every(t => !jobWhyNot(t, b, C)), rank = b => (auto(b) ? 0 : 100) + e.jobs.filter(t => jobAt(t, C) === b).length * 10 + (b.kind === e.kind ? 1 : 0);
    let b = C.boards.filter(b => !used.has(b) && can(b)).sort((x, y) => rank(y) - rank(x))[0];
    if (!b) {
      const K = BOARD_KINDS[e.kind]; if (!K) return { error: `${S.label} needs a kind of computer that isn't in the library: ${e.kind}.` };
      if (!can({ kind: e.kind })) return { error: `${K.label} can't do all that ${S.label} gives it.` };
      if (C.boards.length >= BOARD_MAX) return { error: `The drone has ${BOARD_MAX} boards already: remove one first.` };
      const id = Math.max(C.nextBoardId || 1, ...C.boards.map(b => b.id + 1));
      b = { id, kind: e.kind, name: K.label.replace(/\s*\(.*\)$/, '').slice(0, 24), tasks: [] }; C.nextBoardId = id + 1; C.boards.push(b); added.push(b.name); setupAdded.add(mine(b));
    }
    used.add(b); put.push([e.jobs, b]);
  }
  for (const t of S.ground) { const no = jobWhyNot(t, 'ground', C); if (no) return { error: `${C.ground.name}: ${no}.` }; }
  for (const [jobs, b] of [...put, [S.ground, 'ground']]) for (const t of jobs) jobMove(C, t, b);
  C.boards = C.boards.filter(b => b.tasks.length || !auto(b) || boardBodyOf(b) || C.wiring?.boards?.[b.id] || Object.values(C.wiring?.parts || {}).some(p => p.board === b.id));
  setComputers(C, 'setup:' + S.id); if (jobsOwn().length) jobsChanged();
  return { added, idle: computers().boards.filter(b => had.has(b.id) && !b.tasks.length).map(b => b.name) };
}

if (typeof module !== 'undefined') module.exports = { JOBS, setups, jobAt, jobsAt, jobWhyNot, jobTraffic, linkLoad, jobState, quietDrone, quietJob, jobPlace, setupNow, setupUse, setupSave, setupRemove, setupsRestore, setupFrom };
