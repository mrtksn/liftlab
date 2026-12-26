'use strict';
// Which computer does which job (js/jobs.js, defaults/jobs.json): each saved design keeps its places, a job goes only where it
// can be done, the setups place all of them and are the person's to add, change and remove, and the drone's own computers never vanish.
const assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm');
const store = new Map(), localStorage = { getItem: k => store.get(k) ?? null, setItem: (k, v) => store.set(k, v) };
const ctx = vm.createContext({ console, Map, Set, localStorage, cfg: { comps: [{ id: 1, type: 'sensor', kind: 'flow', name: 'Flow', pos: [0, 0, 0] }] }, doReset() { ctx.resets++; }, save() {}, syncFlightUi() {}, resets: 0,
  boardBodyOf: () => null, cameraIsFlow: () => false, cameraFrom: () => 'none' });
for (const f of ['math', 'defaults-data', 'types', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'board-hardware', 'motor-models', 'power-models', 'motor-drivers', 'motor-wiring', 'hardware', 'link', 'boards', 'jobs']) vm.runInContext(fs.readFileSync('js/' + f + '.js', 'utf8'), ctx, { filename: f });
vm.runInContext('const LIVE = LL_DEFAULTS.settings.liveMap; let undoKey = null; this.J = { JOBS, TASKS, JOB_FLOWS, setups, setupSave, setupRemove, setupsRestore, setupsChanged, setupFrom, BOARD_KINDS, jobOf, jobAt, jobWhyNot, jobTraffic, linkLoad, jobState, quietDrone, jobPlace, setupNow, setupUse, fixComputers, computers, setComputers, hardwareOwner, groundLate };', ctx);
const J = ctx.J, use = C => { ctx.cfg.computers = J.fixComputers(C); return J.computers(); }, where = id => { const at = J.jobAt(id); return at && at !== 'ground' ? at.kind : at; }, copy = o => JSON.parse(JSON.stringify(o));
const esp = { id: 1, kind: 'esp32', name: 'FC', tasks: ['core'] }, pi = { id: 2, kind: 'pizero', name: 'Pi', tasks: ['nav'] };

// the data: every name it uses is one
for (const j of J.JOBS) { assert.ok(j.label && j.short && j.about && j.icon, j.id); if (j.with) assert.ok(J.jobOf(j.with)); else assert.ok(j.runs && Object.keys(j.runs).length, j.id); }
for (const f of J.JOB_FLOWS) assert.ok(J.jobOf(f.from) && J.jobOf(f.to));
for (const S of J.setups()) for (const b of S.boards) { assert.ok(J.BOARD_KINDS[b.kind], b.kind); for (const t of b.jobs) assert.equal(J.jobWhyNot(t, { id: 0, kind: b.kind }, J.fixComputers(null)), '', `${S.id}: ${t} on ${b.kind}`); }

// a design from before: core and nav stay where they are, the rest is on the ground
let C = use({ boards: [copy(esp), copy(pi)], ground: { kind: 'mac', name: 'Mac' } });
assert.deepEqual([where('core'), where('nav'), where('map'), where('place'), where('show'), where('avoid')], ['esp32', 'pizero', 'ground', 'ground', 'ground', 'pizero']); assert.equal(J.setupNow().id, 'pi');
assert.deepEqual(copy(J.fixComputers(C)), copy(C), 'kept as it is, saved and opened again');
// no Linux board: the ground holds its place, and the flow camera has no board; with an idle one, the camera stays on it
use({ boards: [copy(esp)], ground: { kind: 'mac' } }); assert.equal(where('nav'), 'ground'); assert.equal(J.setupNow().id, 'alone'); assert.equal(J.quietDrone(), 'lands');
use({ boards: [copy(esp), { ...copy(pi), tasks: [] }], ground: { kind: 'mac', tasks: ['nav'] } }); assert.equal(where('nav'), 'ground', 'on the ground by choice'); assert.equal(J.hardwareOwner(J.computers(), ctx.cfg.comps[0]).id, 2);

// where they may go
use({ boards: [copy(esp), copy(pi)] });
for (const [id, to, no] of [['core', 'ground', /Too far/], ['core', 2, /microcontroller/], ['nav', 1, /Linux/], ['map', 2, /Too slow/], ['map', 1, /Linux/], ['core', 9, /No such/]]) { const was = copy(J.computers()); assert.match(J.jobPlace(id, to), no); assert.deepEqual(copy(J.computers()), was); }
ctx.resets = 0; assert.equal(J.jobPlace('place', 2), ''); assert.equal(where('place'), 'pizero'); assert.equal(ctx.resets, 0, 'the simulated flight goes on'); assert.equal(J.jobPlace('nav', 'ground'), ''); assert.equal(where('nav'), 'ground'); assert.equal(ctx.resets, 1);
assert.equal(J.jobPlace('core', null), ''); assert.equal(where('core'), null); assert.equal(J.jobState('core').tone, 'bad'); assert.equal(J.quietDrone(), 'none'); assert.equal(J.jobPlace('core', 1), ''); assert.equal(where('core'), 'esp32');

// the setups, one after the other: what one adds goes with it, the person's own board stays
use({ boards: [copy(esp), copy(pi)] }); const S = Object.fromEntries(J.setups().map(s => [s.id, s])), kinds = () => J.computers().boards.map(b => b.kind).join();
let r = J.setupUse(S.strong); assert.equal(r.added.length, 1); assert.deepEqual(copy(r.idle), ['Pi']); assert.deepEqual([where('nav'), where('map')], ['strong', 'strong']); assert.equal(J.setupNow().id, 'strong');
J.setupUse(S.alone); assert.equal(kinds(), 'esp32,pizero'); assert.deepEqual([where('nav'), where('map')], ['ground', 'ground']); assert.equal(J.setupNow().id, 'alone');
J.setupUse(S.pi); assert.equal(kinds(), 'esp32,pizero'); assert.deepEqual([where('nav'), where('map')], ['pizero', 'ground']);

J.setupUse(S.strong); J.setupUse(S.pi); assert.deepEqual([kinds(), where('nav')], ['esp32,pizero', 'pizero'], 'straight back: the person\'s own Pi, not the one added');

// the person's own setups: saved, used, changed, removed; LiftLab's too, and brought back
for (const S of J.setups()) assert.deepEqual([...S.boards.flatMap(b => b.jobs), ...S.ground].sort(), Object.keys(J.TASKS).sort(), `${S.id} says where each job goes`);
J.jobPlace('place', 2); assert.equal(J.setupNow(), null, 'no longer that setup: it can be saved'); const named = J.setupSave({ ...J.setupFrom(), label: 'My rig', about: 'indoors' }); assert.ok(named.id); assert.equal(J.setups().length, 4); assert.equal(J.setupNow().id, named.id);
assert.match(J.setupSave({ ...J.setupFrom(), label: 'my rig' }).error, /that name/); assert.match(J.setupSave({ ...J.setupFrom(), label: '  ' }).error, /name/);
J.setupUse(S.alone); J.jobPlace('place', 'ground'); J.setupUse(J.setups()[3]); assert.deepEqual([where('nav'), where('place'), where('map')], ['pizero', 'pizero', 'ground']);
J.setupSave({ ...S.pi, label: 'Pi' }); J.setupRemove('strong'); assert.deepEqual(J.setups().map(s => s.label).join(), 'Flight controller alone,Pi,My rig'); assert.ok(J.setupsChanged());
vm.runInContext('setupsMine = null;', ctx); assert.deepEqual(J.setups().map(s => s.label).join(), 'Flight controller alone,Pi,My rig', 'after a reload');
J.setupsRestore(); assert.equal(J.setups().length, 4); assert.ok(!J.setupsChanged()); J.setupRemove(named.id); assert.equal(J.setups().length, 3);
store.set('liftlab.setups', '{"mine":[{"id":"x","label":"Odd","boards":[{"kind":"gone","jobs":["nav","nope","nav"]}]},7,{"label":""}],"gone":"all"}'); vm.runInContext('setupsMine = null;', ctx); assert.equal(J.setups().length, 4); use({ boards: [copy(esp)] }); assert.match(J.setupUse(J.setups()[3]).error, /library/);
store.clear(); vm.runInContext('setupsMine = null;', ctx); use({ boards: [copy(esp), copy(pi)] });

// what crosses the links: the pictures and the map only while they are made on the ground
const sum = w => (J.jobTraffic()[w] || []).map(f => f.what); assert.ok(sum('radio').includes('Pictures') && sum('radio').includes('The map around it')); assert.ok(!sum('wire:2').includes('Pictures'));
const load = J.linkLoad('wire:2'); assert.ok(load.rate > 20e3 && load.rate < load.room, `the serial wire: ${load.rate}`);
J.setupUse(S.strong); assert.ok(!sum('radio').includes('Pictures'));
// the ground can hold its place only over a quick link (the flight program arms with up to 45 ms each way)
J.setupUse(S.alone); assert.equal(J.jobState('nav').tone, 'warn'); const L = J.computers().links; for (const l of L) l.on = l.kind === 'elrs'; assert.ok(J.groundLate() > 0.1); assert.equal(J.jobState('nav').tone, 'bad'); for (const l of L) l.on = false; assert.match(J.jobState('nav').says, /No link/);
console.log('jobs: old designs, where each may go, the setups, the links between them');
