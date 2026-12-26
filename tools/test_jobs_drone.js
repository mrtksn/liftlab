'use strict';
// The person's own jobs, whole (docs/jobs.md): the page's side (js/job-link.js), the bridge and its jobs program, the drone's program and its
// jobs program, each as it is, and a stand-in for the ESP32 (tools/jobs_rig.py). The code goes where the design has the job, and to the
// other computer when it is moved; the controls a job sets reach the ESP32, those in a hand don't; nothing is taken while it flies; a
// computer that is gone lets go, or its stand-in takes over; a program of one's own, and one of LiftLab's, start and stop with their job.
const assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm'), os = require('node:os'), path = require('node:path'), dgram = require('node:dgram'), { spawn, execFileSync } = require('node:child_process');
for (const f of ['runner/pi/dfb_pi', 'runner/jobs/dfb_jobs']) if (!fs.existsSync(f)) execFileSync('sh', [path.join(path.dirname(f), 'build.sh')], { stdio: ['ignore', 'ignore', 'inherit'] });
const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'jobs-')), at = f => path.join(tmp, f), kids = [], wait = ms => new Promise(r => setTimeout(r, ms)), jobsDir = path.resolve('runner/jobs');
const until = async (f, what, s = 8) => { for (const t = Date.now(); Date.now() - t < 1000 * s;) { let v; try { v = f(); } catch { v = null; } if (v) return v; await wait(20); } assert.fail(what + ' ' + JSON.stringify(look())); };
let R = { k: null }, look = () => ({});

// the flight program: two computers, a stick, a slider and one more
const project = {
  files: { tick: 'function tick(st, s, knobs, dt) {\n  return { out: [0, 0, 0, 0], show: { mode: knobs.go }, panic: 0 };\n}\n', pi: 'function pi(st, s, knobs, dt) {\n  return { out: [knobs.speed * 2], show: { phase: s.fc.show.mode }, panic: 0 };\n}\n' },
  panel: { knobs: [{ name: 'go', kind: 'switch', value: 0 }, { name: 'roll', stick: 'roll', min: -1, max: 1, value: 0 }, { name: 'speed', min: 0, max: 5, value: 2 }, { name: 'light', min: 0, max: 1, value: 0.5 }, { name: 'aux', from: 'pi', min: 0, max: 20, value: 0 }], show: ['mode'], pi: { show: ['phase'], hz: 50, cover: { show: 'phase', is: [1] } }, cover: { show: 'mode', is: [1] } }, constants: {} };
const ctx = vm.createContext({ console, Map, Set, performance, TextEncoder, TextDecoder, setTimeout, setInterval, clearInterval, brt: {}, localStorage: { getItem: () => null, setItem() {} }, cfg: { comps: [] }, TUNE_UI: {}, tuningTab() {}, renderComputers() {}, boardBodyOf: () => null, cameraIsFlow: () => false, cameraFrom: () => null, hardwareOwner: () => null, FleetFeatures: { capture: () => ({}) }, fleet: { selected: { id: 1 } }, doReset() {}, save() {}, syncFlightUi() {}, pushUndo() {}, HERE: { on: true, now: () => performance.now() / 1000, up: true, flags: 0 } });
for (const f of ['math', 'defaults-data', 'types', 'board-hardware', 'motor-models', 'power-models', 'motor-drivers', 'motor-wiring', 'hardware', 'link', 'boards', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'rt-jobs', 'jobs', 'job-plan', 'job-run', 'job-ui', 'job-link']) vm.runInContext(fs.readFileSync(`js/${f}.js`, 'utf8'), ctx, { filename: f + '.js' });
vm.runInContext(`const LIVE = LL_DEFAULTS.settings.liveMap; let undoKey = null; const swEditProgram = edit => { const n = edit(cfg.software.project); if (n) cfg.software = { project: n }; }; const DL = { info: null, rt: { tel: true } }, softwareOf = () => cfg.software, runtimeOn = () => true, droneOn = () => HERE.on, dlNow = () => HERE.now(), dlPace = () => ({}), dlTakes = () => 0.05, fvArmed = () => false, dlRaw = b => HERE.send(b), bgTimer = { every: (f, ms) => setInterval(f, ms), clear: clearInterval };
  let memo = {}; const dlDesign = () => { const k = JSON.stringify(cfg.software.project); if (memo.k !== k) { const C = rtCompile(cfg.software.project); if (C.errors.length) throw new Error(JSON.stringify(C.errors)); memo = { k, C, id: rtImageId(rtImage(C).img) }; } return memo; }, dlProgLine = () => [true, ''];
  let nowMemo = {}; const rtNow = () => { const p = cfg.software.project; if (nowMemo.p !== p) nowMemo = { p, C: rtCompile(p) }; return nowMemo; };
  this.T = { DL, JL, JOBS, jobsEdit, jobsOwn, jobPlace, jobStandInSet, jobLinkLive, jobLinkSets, jobLinkParam, jobLinkProgram, jobsLinkOpen, jobsLinkClose, jobsLinkHear, dlDesign, rtPiImage, rtPiLayoutBytes, computers, jlWanted };`, ctx);
const T = ctx.T, freePort = () => new Promise(r => { const s = dgram.createSocket('udp4'); s.bind(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => r(p)); }); });
const crc = b => { let c = ~0; for (const x of b) { c ^= x; for (let k = 0; k < 8; k++) c = c >>> 1 ^ (0xEDB88320 & -(c & 1)); } return ~c >>> 0; };
const run = (what, cmd, args, o = {}) => { const p = spawn(cmd, args, { stdio: ['pipe', 'pipe', 'pipe'], env: { ...process.env, HOME: tmp }, ...o }); p.what = what; p.said = ''; for (const s of [p.stderr, ...(o.lines ? [] : [p.stdout])]) s.on('data', d => { p.said += d; }); kids.push(p); return p; };

(async () => {
  // the design: a Pi beside the ESP32, three jobs
  ctx.cfg.software = { project: { files: project.files, panel: JSON.stringify(project.panel), constants: '{}' } };
  T.jobsEdit((jobs, files) => {
    jobs.push({ name: 'slower', label: 'Slower', hz: 20, react: 0.3, fn: 'slower', takes: ['sensors.volts', 'set.light'], gives: [{ name: 'speed', to: 'speed' }, { name: 'saw' }], params: [{ name: 'times', label: 'Times', min: 0, max: 1, value: 0.1 }] },
      { name: 'swing', label: 'Swing', hz: 20, react: 0.3, fn: 'swing', takes: ['slower.speed'], gives: [{ name: 'roll', to: 'roll' }], params: [] },
      { name: 'mine', label: 'Mine', hz: 10, react: 0.5, program: 'mine', takes: ['sensors.volts'], gives: [{ name: 'half' }], params: [] });
    files.slower = 'function slower(st, s, knobs, dt) {\n  return { speed: s.sensors.volts * knobs.times, saw: s.set ? s.set.light : -1 };\n}\n'; files.swing = 'function swing(st, s, knobs, dt) {\n  return { roll: s.slower ? s.slower.speed / 10 : 1e30 };\n}\n';
  }, 'x');
  const C = T.computers(); assert.equal(C.boards.length, 2, 'a Pi beside the ESP32');
  fs.writeFileSync(at('mine.py'), `import sys; sys.path.insert(0, ${JSON.stringify(jobsDir)})\nfrom liftlab_job import run\nrun(lambda st, s, knobs, dt: {'half': s['sensors']['volts'] / 2 if s['sensors'] else None})\n`);
  fs.writeFileSync(at('programs.conf'), '[mine]\ncommand = python3 mine.py\n\n[room-survey]\ncommand = sleep 1000\n');
  const [lab, command, hub] = [await freePort(), await freePort(), await freePort()], S = Array(21).fill(0); S[17] = 12;
  const ids = T.dlDesign(), tel = mode => [0, 0, 4, 0, 90, 0, 0, 0, ids.id, 4, 1, ...S, 0, 0, 0, 0, mode];
  { const im = Buffer.from(T.rtPiImage(ids.C).img), lay = Buffer.from(T.rtPiLayoutBytes(ids.C.pi.layout)), h = Buffer.alloc(12); h.writeUInt32LE(0x50504644, 0); h.writeUInt32LE(im.length, 4); h.writeUInt32LE(lay.length, 8); const b = Buffer.concat([h, im, lay]), c = Buffer.alloc(4); c.writeUInt32LE(crc(b)); fs.writeFileSync(at('pi-program.bin'), Buffer.concat([b, c])); }

  const rig = run('rig', 'python3', ['tools/jobs_rig.py', String(lab), String(command), at('programs.conf')], { lines: true }); let rest = ''; const tell = m => rig.stdin.writable && rig.stdin.write(JSON.stringify(m) + '\n');
  rig.stdout.on('data', d => { rest += d; const L = rest.split('\n'); rest = L.pop(); for (const l of L) { const m = JSON.parse(l); if (m.k) R.k = m.k; else if (m.page) { const b = Uint8Array.from(Buffer.from(m.page, 'base64')), dv = new DataView(b.buffer); if (b[0] === 0x69) T.DL.info = { flags: dv.getUint32(16, true) }; else T.jobsLinkHear(b, dv); } else if (m.text) R.text = m.text; else Object.assign(R, m); } });
  await until(() => R.pty, 'the rig starts'); tell({ tel: tel(0) });
  const drone = run('dfb_pi', path.resolve('runner/pi/dfb_pi'), ['--link', R.pty, '--baud', '115200', '--port', String(command), '--lab-port', String(lab), '--jobs-port', String(hub), '--keep-pi', at('pi-program.bin'), '--log-mb', '0', '--link-watch', '0'], { cwd: tmp });
  const air = () => run('dfb_jobs', path.resolve('runner/jobs/dfb_jobs'), ['air', '--hub', String(hub), '--keep', at('jobs.bin'), '--programs', at('programs.conf')], { cwd: tmp }); let onDrone = air();
  // the page: its hello, its controls, and the jobs' side of it
  ctx.HERE.send = b => { tell({ page: Buffer.from(b).toString('base64') }); return true; }; const hand = [0, 0, 2, 0.5, 0]; let seq = 0;
  const fly = () => { const b = Buffer.alloc(8 + 20); b[0] = 0x66; b[1] = 16; b.writeUInt32LE(++seq, 4); hand.forEach((v, i) => b.writeFloatLE(v, 8 + 4 * i)); ctx.HERE.send(b); }, hello = () => ctx.HERE.send(Buffer.from([0x68, 1, 0, 0]));
  tell({ line: 1 }); hello(); T.jobsLinkOpen(); const timers = [setInterval(fly, 50), setInterval(hello, 1000)];
  const clear = Buffer.alloc(12); clear[0] = 0x66; clear[1] = 17; clear.writeUInt32LE(2, 4); const go = setInterval(() => ctx.HERE.send(clear), 300);   // (Run: pressed until its controls are there)
  look = () => ({ k: R.k, info: T.DL.info, text: R.text, node: T.JL.node, send: Object.values(T.JL.send).map(s => ({ ...s, bytes: s.bytes?.length })), said: kids.map(p => [p.what, p.said.slice(-500)]) });
  const near = (a, b, e = 0.02) => Math.abs(a - b) < e, live = n => T.jobLinkLive('my:' + n);

  // everything on the drone at first: its code goes there, and what it sets reaches the ESP32 (with what the Pi's program makes of it)
  for (const j of T.jobsOwn()) assert.equal(T.jobPlace(j.id, C.boards.at(-1).id), '');
  await until(() => near(R.k[2], 1.2) && near(R.k[4], 2.4), 'the job on the drone sets the speed, and the Pi\'s program sees it'); clearInterval(go); await until(() => near(R.k[1], 0.12), 'another job takes its value, and moves the stick'); assert.ok(near(R.k[3], 0.5), 'the other controls stay');
  await until(() => near(live('mine').gives?.[0], 6), 'a program of one\'s own gives its value'); assert.equal(T.jobLinkSets('speed'), 'my:slower'); assert.ok(near(live('slower').gives[1], 0.5)); assert.equal(live('slower').error, '');
  await until(() => T.jobLinkProgram('map')?.state === 'runs', 'LiftLab\'s own program for a job on the ground is started');
  // the stick in the hand wins; let go, the job has it again. A setting moves at once
  hand[1] = 0.6; await until(() => near(R.k[1], 0.6), 'the hand on the stick wins'); hand[1] = 0; await until(() => near(R.k[1], 0.12), 'let go: the job again');
  T.jobLinkParam(T.jobsOwn()[0].own, 'times', 0.3); await until(() => near(R.k[2], 3.6), 'a setting moved'); T.jobLinkParam(T.jobsOwn()[0].own, 'times', 1); await until(() => near(R.k[2], 5), 'inside the control\'s limits'); T.jobLinkParam(T.jobsOwn()[0].own, 'times', 0.1);

  // moved to the ground: its code goes there and off the drone, and the control goes on over the link
  assert.equal(T.jobPlace('my:slower', 'ground'), ''); await until(() => T.JL.node[2]?.runs.some(r => r.slot === 0 && r.state === 'runs') && !T.JL.node[1].runs.some(r => r.slot === 0), 'moved to the ground'); await until(() => near(R.k[2], 1.2) && live('slower').gives, 'and still sets the speed');
  assert.equal(T.jobStandInSet('my:slower', C.boards.at(-1).id), ''); await until(() => T.JL.node[1].runs.some(r => r.slot === 0 && r.st === 1), 'its stand-in on the drone');

  // while it flies nothing is taken, and all goes on; on the ground again it goes there by itself
  tell({ tel: tel(1) }); await wait(300); T.jobsEdit((jobs, files) => { files.swing = files.swing.replace('/ 10', '/ 5'); }, 'x'); await until(() => T.JL.send[1]?.why === 'not while it flies', 'refused while it flies'); await wait(300); assert.ok(near(R.k[1], 0.12) && near(R.k[2], 1.2), 'and what runs runs on');
  assert.match(live('swing').says, /not while it flies/);
  // the link gone in flight: the stand-in takes over; the hand's sticks go on as ever
  await until(() => T.JL.node[1].sets.some(s => s.slot === 0 && !s.st && s.counts), 'the ground\'s own sets it, not its stand-in');
  T.jobsLinkClose(); clearInterval(timers[0]); clearInterval(timers[1]); tell({ line: 0 }); await wait(1500); assert.ok(near(R.k[2], 1.2), 'the stand-in sets it, the page and the ground gone: ' + R.k);
  tell({ line: 1 }); hello(); T.jobsLinkOpen(); timers.push(setInterval(fly, 50), setInterval(hello, 1000)); await until(() => T.JL.node[1]?.sets.some(s => s.slot === 0 && s.counts), 'back');
  tell({ tel: tel(0) }); await until(() => near(R.k[1], 0.24), 'landed: the new code goes there', 15);

  // the drone's jobs program killed: the controls are the person's at once. Started again: it has its jobs still
  onDrone.kill('SIGKILL'); await until(() => near(R.k[2], 2) && near(R.k[1], 0), 'its program killed: the person\'s', 2); onDrone = air(); await until(() => near(R.k[1], 0.24) && near(R.k[2], 1.2), 'back, by itself');
  // LiftLab's program goes with its job: nobody needs it, it stops
  for (const id of ['map', 'place']) { const j = T.JOBS.find(j => j.id === id); delete j.runs.ground.start; } vm.runInContext('jobsLinkAgain()', ctx); await until(() => !fs.existsSync(at('.liftlab/room-survey.pid')), 'no job needs it: stopped');
  // no job left: nothing runs
  T.jobsEdit(jobs => { jobs.length = 0; }, 'x'); await until(() => near(R.k[2], 2) && near(R.k[1], 0) && !T.JL.node[1].runs.length, 'removed: gone from the drone'); await wait(200); assert.equal(fs.existsSync(at('jobs.bin')), false);
  T.jobsLinkClose(); timers.forEach(clearInterval); tell({ line: 0 }); await wait(300);
  console.log('own jobs, page to ESP32: sent, moved, in a hand, in flight, cut off, killed, removed, with programs of one\'s own: ok');
})().then(() => 0, e => { console.error(e.message || e); return 1; }).then(async code => { kids.forEach(p => { try { p.stdin.end(); } catch {} }); await wait(400); kids.forEach(p => p.kill()); try { process.kill(+fs.readFileSync(at('.liftlab/room-survey.pid'), 'utf8')); } catch {} fs.rmSync(tmp, { recursive: true, force: true }); process.exit(code); });
