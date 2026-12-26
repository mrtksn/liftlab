'use strict';
// The person's own jobs as the drone and the ground computer run them (runner/jobs/jobs_core.c; docs/jobs.md): what the page packs
// (js/job-link.js) runs there as it does here, over a link with a delay; a stand-in takes over when the link is cut; a damaged one is refused.
const assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm'), os = require('node:os'), path = require('node:path'), { execFileSync } = require('node:child_process');
const ctx = vm.createContext({ console, Map, Set, performance, TextEncoder, TextDecoder, setTimeout, brt: {}, localStorage: { getItem: () => null, setItem() {} }, cfg: { comps: [] }, TUNE_UI: {}, doReset() {}, save() {}, syncFlightUi() {}, tuningTab() {}, renderComputers() {}, boardBodyOf: () => null, cameraIsFlow: () => false, cameraFrom: () => null, hardwareOwner: () => null, FleetFeatures: { capture: () => ({}) }, fleet: { selected: { id: 1 } } });
for (const f of ['math', 'defaults-data', 'types', 'board-hardware', 'motor-models', 'power-models', 'motor-drivers', 'motor-wiring', 'hardware', 'link', 'boards', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'rt-jobs', 'jobs', 'job-plan', 'job-run', 'job-ui', 'job-link']) vm.runInContext(fs.readFileSync('js/' + f + '.js', 'utf8'), ctx, { filename: f });
vm.runInContext(`const LIVE = LL_DEFAULTS.settings.liveMap; let undoKey = null; const softwareOf = () => cfg.software, runtimeOn = () => true, droneOn = () => false, dlNow = () => 0, swEditProgram = edit => { const n = edit(cfg.software.project); if (n) cfg.software = { project: n }; };
  this.T = { LL_DEFAULTS, jobAdd, jobsEdit, jobsOwn, jobPlace, jobAt, jobBuilt, jobStandInSet, jobsHere, rtJobRunner, jobBlob, jlStatus, JL, computers };`, ctx);
const T = ctx.T, prog = JSON.parse(fs.readFileSync('defaults/programs/flight-pi.json')), text = x => typeof x === 'string' ? x : JSON.stringify(x); ctx.cfg.software = { project: { files: { ...prog.files }, panel: text(prog.panel), constants: text(prog.constants) } };
for (const L of T.LL_DEFAULTS.jobs.library) T.jobAdd(L); assert.equal(T.jobPlace('my:slowNear', 'ground'), ''); assert.equal(T.jobStandInSet('my:slowNear', 2), '');
// one that takes another's values, and says something
T.jobsEdit((jobs, files) => { jobs.push({ name: 'watch', label: 'Watch', hz: 20, fn: 'watch', takes: ['slowNear.speed', 'near.free', 'sensors.gyro'], gives: [{ name: 'sum', label: 'Sum' }], params: [{ name: 'more', label: 'More', min: 0, max: 5, value: 1 }] });
  files.watch = 'function watch(st, s, knobs, dt) {\n  if (st.n == null) st.n = 0;\n  st.n += 1;\n  log("turn", st.n);\n  return { sum: (s.slowNear ? s.slowNear.speed : -1) + (s.near ? s.near.free[3] : 0) + (s.sensors ? s.sensors.gyro[1] : 0) + knobs.more };\n}\n'; }, 'x');

const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'jobs-')), at = f => path.join(dir, f);
try {
  execFileSync('cc', ['-std=gnu11', '-O1', '-Wall', '-Wextra', '-fsanitize=address,undefined', '-o', at('t'), 'runner/jobs/test_jobs.c', 'runner/jobs/jobs_core.c', 'runner/rn.c', '-lm'], { stdio: 'inherit' });
  const ids = [111, 222], blob = (end, name, params) => { const b = T.jobBlob(end, T.computers(), ids, params); fs.writeFileSync(at(name), b.bytes); return b; }, air = blob(1, 'air'), ground = blob(2, 'ground');
  assert.deepEqual([air.runs.map(r => r.o.name + r.st), ground.runs.map(r => r.o.name + r.st)].map(x => [...x].join()), ['slowNear1,batteryLeft0,shaking0,watch0', 'slowNear0']);
  const go = (lines, a = 'air', g = 'ground') => { let out; try { out = execFileSync(at('t'), [a === '-' ? '-' : at(a), g === '-' ? '-' : at(g)], { input: lines.join('\n') + '\n' }).toString(); } catch (e) { out = e.stdout.toString(); if (!out.includes('refused')) throw e; } return out.trim().split('\n').map(l => JSON.parse(l)); };
  const near = (d, free = 0.5) => `row 4 0 ${Array(16).fill(free).join(' ')} ${Array(16).fill(1).join(' ')} ${d} 1 0 0.3 0 0 0 0 0`, sensors = 'row 0 0.25 0.5 0.75 0 0 9.8 1 2 3 1 -1 11.4', kn = T.jobsHere().P.knobs.findIndex(k => k.name === 'stickSpeed');

  // the same numbers as here: each function gets what the drone's runner put together, and gives the same
  const [a] = go([sensors, near(0.5), 'run 4', 'show']);
  for (const [N, B] of [[a.air, air], [a.ground, ground]]) for (const r of N.runs) { const run = B.runs.find(x => x.slot === r.slot), J = T.rtJobRunner(T.jobBuilt(run.o)); assert.equal(r.why, ''); assert.ok(r.n >= 3 * run.o.hz, run.o.name + ' runs at its rate'); if (run.o.name === 'watch' || run.o.name === 'slowNear' && r.st) continue;
    let out; for (let i = 0; i < r.n; i++) out = J.run(Float32Array.from(r.in), run.o.params.map(p => p.value), 1 / run.o.hz); r.gives.forEach((v, i) => assert.ok(Math.abs(v - out.gives[i]) < 1e-4 * (1 + Math.abs(v)), `${run.o.name}: ${v} there, ${out.gives[i]} here`)); }
  assert.deepEqual(a.sets.map(s => [s.knob, s.by]), [[kn, 0]], 'the ground\'s sets the control'); assert.ok(Math.abs(a.sets[0].v - 1.3) < 1e-3);
  assert.ok(Math.abs(a.air.runs.at(-1).gives[0] - (1.3 + 0.5 + 0.5 + 1)) < 1e-3, 'another job\'s value, a list, a sensor, its setting'); assert.ok(a.logs > 0); assert.ok(Math.abs(a.ground.late - 0.004) < 0.0025, 'it knows how late they come');

  // nothing near: its speed; no map: the person's. The link cut: the stand-in, within a few turns; back: the first one, after a second
  const s = go([sensors, 'run 2', 'show', near(4), 'run 5', 'show', near(1), 'run 3', 'show', 'cut 1', 'run 1.2', 'show', 'cut 0', 'run 0.5', 'show', 'run 1.5', 'show', 'row 4', 'run 1.5', 'show']);
  assert.deepEqual(s.map(x => x.sets.map(k => [k.by, +k.v.toFixed(2)]).join()), ['', '0,4', '0,2.2', '1,2.2', '1,2.2', '0,2.2', '']);
  // a setting moves at once, within its limits; the page's reading of how it does
  const [p] = go([sensors, near(0.01), 'param 0 2 1.5 4', 'run 3', 'show']); assert.ok(p.sets[0].v > 1.5 && p.sets[0].v < 1.53); { const b = Buffer.from(p.status[0], 'hex'); T.jlStatus(1, b, new DataView(b.buffer, b.byteOffset, b.length)); const N = T.JL.node[1]; assert.equal(N.id, air.id); assert.deepEqual([...N.runs.map(r => r.state)], ['runs', 'runs', 'runs', 'runs']); assert.deepEqual(JSON.parse(JSON.stringify(N.sets)), [{ knob: kn, slot: 0, st: 0, counts: true }]); }
  // sent in pieces, one lost; moved to the drone: the ground's is gone, its code is there
  T.jobStandInSet('my:slowNear', null); T.jobPlace('my:slowNear', 2); const moved = blob(1, 'moved'); assert.equal(T.jobBlob(2, T.computers(), ids)?.runs.length ?? 0, 0);
  const [m] = go([sensors, near(1), 'run 1', `load 1 ${at('moved')}`, 'run 2', 'show']); assert.match(m.said, /^1 4 jobs/); assert.equal(m.lost, 1); assert.equal(m.air.id, moved.id); assert.deepEqual(m.sets.map(k => [k.by, +k.v.toFixed(2)]).join(), '0,2.2');
  // damaged, or another computer's: refused, and what ran runs on
  const bad = Buffer.from(moved.bytes); bad[400] ^= 1; fs.writeFileSync(at('bad'), bad); const [d] = go([near(1), `load 1 ${at('bad')}`, 'run 1', 'show']); assert.match(d.said, /^0 it came damaged/); assert.equal(d.air.id, air.id); assert.match(go([], 'ground', '-')[0].refused, /other computer/);
  // a mistake stops that job alone
  T.jobsEdit((jobs, files) => { files.shaking = 'function shaking(st, s, knobs, dt) { return { shake: 1 / (s.sensors.gyro[0] * 0), bad: 0 }; }\n'; }, 'x'); blob(1, 'air'); const [e] = go([sensors, near(1), 'run 1', 'show'], 'air', '-'); assert.deepEqual(e.air.runs.map(r => r.state), [1, 1, 2, 1]); assert.match(e.air.runs[2].why, /number/); assert.equal(e.sets.length, 1);
} finally { fs.rmSync(dir, { recursive: true, force: true }); }
console.log('jobs on the drone and the ground: the same as here, over a link, covered, moved and refused: ok');
