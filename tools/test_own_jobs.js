'use strict';
// The person's own jobs (js/rt-jobs.js, js/job-plan.js, js/job-run.js, js/job-ui.js; docs/jobs.md): added from the library with their
// code, compiled apart from the flight program, run beside the simulated one, fitted to the link, covered by a stand-in, and removed.
const assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm');
const store = new Map(), says = [];
const ctx = vm.createContext({ console, Map, Set, performance, TextEncoder, TextDecoder, brt: {}, liftlabConsole: { write: (...a) => says.push(a) }, localStorage: { getItem: k => store.get(k) ?? null, setItem: (k, v) => store.set(k, v) }, cfg: { comps: [] }, TUNE_UI: {}, doReset() {}, save() {}, syncFlightUi() {}, tuningTab() {}, renderComputers() {}, boardBodyOf: () => null, cameraIsFlow: () => false, cameraFrom: () => 'none', randn: () => 0 });
for (const f of ['math', 'defaults-data', 'types', 'board-hardware', 'motor-models', 'power-models', 'motor-drivers', 'motor-wiring', 'hardware', 'link', 'boards', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'rt-jobs', 'jobs', 'job-plan', 'job-run', 'job-ui']) vm.runInContext(fs.readFileSync('js/' + f + '.js', 'utf8'), ctx, { filename: f });
vm.runInContext(`const LIVE = LL_DEFAULTS.settings.liveMap; let undoKey = null; const softwareOf = () => cfg.software, runtimeOn = () => true, swEditProgram = edit => { const n = edit(cfg.software.project); if (n) cfg.software = { project: n }; };
  this.T = { LL_DEFAULTS, rtPanel, rtCompile, rtRunsOn, rtResetProject, jobAdd, jobDelete, jobsEdit, jobLibrary, jobToLibrary, jobSwitch, jobStarter, jobsHere, jobsOwn, jobPlan, jobPlace, jobState, jobAt, jobWhyNot, jobStandIn, jobStandInSet, jobTraffic, jobsNow, jobsStep, jobsKnobs, jobLive, jobSetting, jobParam, computers, setComputers, fixComputers, spotName, setR(r) { brt.rt = r; } };`, ctx);
const T = ctx.T, copy = o => JSON.parse(JSON.stringify(o)), prog = JSON.parse(fs.readFileSync('defaults/programs/flight-pi.json')), text = x => typeof x === 'string' ? x : JSON.stringify(x), fresh = () => ({ files: { ...prog.files }, panel: text(prog.panel), constants: text(prog.constants) });
ctx.cfg.software = { project: fresh() }; const before = T.rtCompile(ctx.cfg.software.project), project = () => ctx.cfg.software.project;

// from the library: the job in the panel, its function among the design's; the flight program is the same one
const ids = T.LL_DEFAULTS.jobs.library.map(L => { const r = T.jobAdd(L); assert.equal(r.error, undefined, L.label); return r.id; }), all = T.rtCompile(project());
assert.deepEqual(copy(all.errors), []); for (const X of all.jobs) assert.equal(X.error, null, X.job.name);
assert.deepEqual([[...all.P.code], [...all.pi.P.code]], [[...before.P.code], [...before.pi.P.code]], 'the flight program is as it was');
assert.equal(T.rtRunsOn(project().files, T.jobsHere().P.jobs).slowNear.job, 'slowNear'); assert.equal(T.jobAdd(T.LL_DEFAULTS.jobs.library[0]).id, 'my:slowNear2', 'a second one gets a name of its own'); assert.ok(project().files.slowNear2.startsWith('function slowNear2(')); assert.equal(T.jobDelete('my:slowNear2'), ''); assert.ok(!('slowNear2' in project().files) && 'slowNear' in project().files);

// where it may be: on a Linux computer or the ground; its place is the design's, and stays through saving
const at = id => T.spotName(T.jobAt(id)); assert.equal(T.jobAt('my:slowNear').kind, 'pizero'); assert.match(T.jobPlace('my:slowNear', 1), /Linux/); assert.equal(T.jobPlace('my:slowNear', 'ground'), ''); assert.equal(T.jobAt('my:slowNear'), 'ground'); assert.equal(T.fixComputers(copy(T.computers())).ground.tasks.includes('my:slowNear'), true);
assert.deepEqual(copy(T.jobPlan().flows.map(f => [f.name, f.to === 'ground', f.rate, f.fits])), [['near', true, 10, true], ['slowNear', false, 10, true]]); assert.ok(T.jobTraffic().radio.some(f => f.own && f.to.includes('nav')));

// a narrow link: less often, never under what it is still useful at; and one that is too late is refused
const link = on => { const C = copy(T.computers()); for (const l of C.links) { l.on = l.kind === on; if (l.kind === 'nrf24') l.kbps = 250; } T.setComputers(C, 'link'); };
link('elrs'); assert.match(T.jobWhyNot('my:slowNear', 'ground'), /Too late/); assert.equal(T.jobState('my:slowNear').tone, 'bad'); link('wifi'); assert.equal(T.jobState('my:slowNear').tone, '');

// it runs beside the simulated program: without a map the speed is the person's; near something it slows; with a hand's value kept elsewhere
const kn = all.panel.knobs, k = kn.findIndex(x => x.name === 'stickSpeed'), R = { C: all, t: 0, tel: null, pi: { L: { hz: 100 }, next: 0, show: all.panel.pi.show.map(() => 0), seen: null } }; T.setR(R);
const run = (secs, near) => { let kv; for (let i = 0; i < secs * 1000; i++) { R.t += 0.001; if (i % 10 === 0) { R.pi.next = R.t + 0.01; R.pi.seen = { t: R.t, flow: null, near: near == null ? null : [0, ...Array(32).fill(1), near, 1, 0, 0.3, 0, 0, 0, 0, 0] }; } kv = kn.map(x => x.value); T.jobsNow(R); T.jobsKnobs(R, kv); T.jobsStep(R, kv); } return kv[k]; };
assert.equal(run(1, null), kn[k].value); assert.equal(T.jobSetting('stickSpeed'), null, 'it leaves it'); assert.equal(run(5, 4), 4); assert.ok(run(1, 0.5) < 1.4); assert.equal(T.jobSetting('stickSpeed').id, 'my:slowNear');
T.jobParam(T.jobsOwn()[0].own, 'slowest', 1.7); assert.ok(run(1, 0.1) > 1.7, 'its setting, at once');

// the stand-in: on the Pi too, and used while the ground isn't heard
assert.equal(T.jobStandInSet('my:slowNear', 2), ''); run(3, 4); assert.equal(T.jobLive('my:slowNear').stand, false); for (const w of R.jobs.ways.values()) w.late = 1e3; run(3, 1); assert.equal(T.jobLive('my:slowNear').stand, true); assert.equal(T.jobSetting('stickSpeed').id, 'my:slowNear');
for (const w of R.jobs.ways.values()) { w.late = 0.005; w.q = []; } run(3, 4); assert.equal(T.jobLive('my:slowNear').stand, false, 'heard again: the first one');
assert.equal(T.jobPlace('my:slowNear', 2), ''); assert.equal(T.jobStandIn('my:slowNear'), 'ground', 'they change places');

// edited: new code runs at once; a mistake in it stops only that job; switched off, nothing is set
const code = s => ctx.cfg.software = { project: { ...project(), files: { ...project().files, slowNear: s } } };
code('function slowNear(st, s, knobs, dt) { return { speed: 0.9 }; }\n'); assert.ok(Math.abs(run(1, 4) - 0.9) < 1e-6); code('function slowNear(st, s, knobs, dt) { return { speed: nothing }; }\n'); assert.equal(run(1, 4), kn[k].value); assert.equal(T.jobState('my:slowNear').tone, 'bad'); assert.deepEqual(copy(T.rtCompile(project()).errors), [], 'the flight program goes without it');
code('function slowNear(st, s, knobs, dt) { return { speed: 1 / (s.near.nearest * 0) }; }\n'); run(1, 4); assert.match(T.jobLive('my:slowNear').error, /null|number/, 'what went wrong, said'); code(T.LL_DEFAULTS.jobs.library[0].code.slowNear); assert.equal(T.jobSwitch('my:slowNear', false), ''); run(1, 0.5); assert.equal(T.jobSetting('stickSpeed'), null); assert.equal(T.jobSwitch('my:slowNear', true), '');

// a new one's code gives every value and sets nothing yet
assert.equal(T.jobsEdit((jobs, files) => { const j = { name: 'mine', label: 'Mine', hz: 5, fn: 'mine', takes: ['sensors.volts', 'near.free'], gives: [{ name: 'speed', label: 'Speed', to: 'stickSpeed' }], params: [{ name: 'low', label: 'Low', min: 0, max: 1, value: 0.5 }] }; jobs.push(j); const P = T.rtPanel({ ...JSON.parse(project().panel), jobs }); files.mine = T.jobStarter(P.jobs.at(-1), P); }, 'a new job'), '');
assert.equal(T.rtCompile(project()).jobs.at(-1).error, null); assert.match(project().files.mine, /LEAVE/); T.jobsEdit(jobs => { jobs.at(-1).takes.push('near.nothing'); }, 'x'); assert.match(T.jobState('my:mine').says, /near\.nothing/, 'a value this program hasn\'t got'); T.jobsEdit(jobs => { jobs.at(-1).takes.pop(); }, 'x'); assert.equal(T.jobState('my:mine').tone, 'warn', 'the other one has that control');

// the library is the person's; a new version of the flight program keeps their jobs; removed, a job takes its function along
assert.equal(T.jobToLibrary('my:mine'), ''); assert.ok(T.jobLibrary()[0].mine && T.jobLibrary()[0].code.mine);
const newer = T.rtResetProject(project(), fresh()).project; assert.deepEqual(copy(JSON.parse(newer.panel).jobs.map(j => j.name)), copy(T.jobsOwn().map(j => j.own.name))); assert.ok(newer.files.mine);
for (const id of [...ids, 'my:mine']) assert.equal(T.jobDelete(id), ''); assert.deepEqual(copy(Object.keys(project().files).sort()), Object.keys(prog.files).sort()); assert.equal(JSON.parse(project().panel).jobs, undefined);
console.log('own jobs: added, placed, run, fitted, covered, edited and removed: ok');
