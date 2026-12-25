'use strict';
// The person's own jobs on the connected drone and its ground computer (docs/jobs.md). What each of the two is to run is one blob, made
// here from the design: the jobs that are there, compiled, with what they take, what they set, and which values to ask whom for how often
// (job-plan.js). It goes by itself whenever a computer has another one than the design says, so dragging a job to another computer sends
// its code there and takes it away here. Only to a drone that runs this design's flight program, and only with its motors stopped.
//
// The other end: runner/jobs/dfb_jobs.c, one on each computer (jobs_core.c jobs_load reads the blob; jobs_wire.h has the messages).
// job-run.js asks here first while a drone is connected: jobLinkLive, jobLinkSets, jobLinkParam, jobLinkParams.

const JL_AIR = 1, JL_GROUND = 2, JL_PAGE = 3, JL_DRONE = 4, JL_NAME = 24, JL_PIECE = 1024;
const JL_STATE = ['waits', 'runs', 'stopped', 'missing'];   // (jobs_core.h JOB_)
const JL = { node: {}, send: {}, params: {}, want: null, helloT: 0, paramT: 0, said: '', wantKey: null };
const jlEnd = (s, C) => s === 'ground' ? JL_GROUND : s && s === gateOf(C) && !BOARD_KINDS[s.kind].mcu ? JL_AIR : 0;   // (0: a computer that only the simulator has jobs on)

/* ───────── what a computer is to run ───────── */
function jlHash(b, h = 0x811c9dc5) { for (let i = 0; i < b.length; i++) h = Math.imul(h ^ b[i], 16777619) >>> 0; return h >>> 0; }
class JlBytes {
  constructor() { this.b = new Uint8Array(4096); this.n = 0; }
  room(k) { if (this.n + k > this.b.length) { const b = new Uint8Array(Math.max(2 * this.b.length, this.n + k)); b.set(this.b); this.b = b; } const at = this.n; this.n += k; return new DataView(this.b.buffer, at, k); }
  u8(...v) { const d = this.room(v.length); v.forEach((x, i) => d.setUint8(i, x)); }
  u16(...v) { const d = this.room(2 * v.length); v.forEach((x, i) => d.setUint16(2 * i, x, true)); }
  u32(...v) { const d = this.room(4 * v.length); v.forEach((x, i) => d.setUint32(4 * i, x >>> 0, true)); }
  f32(...v) { const d = this.room(4 * v.length); v.forEach((x, i) => d.setFloat32(4 * i, x, true)); }
  bytes(v) { this.room(v.length); this.b.set(v, this.n - v.length); }
  name(s) { const v = new TextEncoder().encode(s || '').subarray(0, JL_NAME); this.bytes(v); this.room(JL_NAME - v.length); }
  part(v) { this.u32(v.length); this.bytes(v); this.room(-this.n & 3); }   // (a part with its size, filled up to 4)
  done() { return this.b.subarray(0, this.n); }
}
// LiftLab's own programs that belong on this computer now (defaults/jobs.json: a job's runs[].start)
// (one that a real drone can't do yet where the design has it: the ground's does it meanwhile, defaults/jobs.json "simulated")
const jlStartOf = (j, C) => { const at = jobAt(j.id, C), r = jobHead(j).runs || {}, end = r[at === 'ground' ? 'ground' : 'board']?.simulated ? JL_GROUND : jlEnd(at, C); return { end, name: at && r[end === JL_GROUND ? 'ground' : 'board']?.start }; };
const jlStarts = (end, C) => [...new Set(JOBS.map(j => jlStartOf(j, C)).filter(s => s.end === end && s.name).map(s => s.name))];
// The jobs that are to run there: [{ j, o, slot, st, X }]; one whose code doesn't compile, or that nothing does yet, isn't among them
function jlRuns(end, C) {
  return jobsOwn().flatMap((j, slot) => {
    const o = j.own, X = o.on && o.fn ? jobBuilt(o) : null; if (!o.on || !(o.program || X?.P)) return [];
    return [jobAt(j.id, C), jobStandIn(j.id, C)].flatMap((s, st) => s && jlEnd(s, C) === end ? [{ j, o, slot, st, X }] : []);
  });
}
// { bytes, id, runs } for this computer, or null: nothing of it belongs there. ids: the flight program's [the ESP32's, the Pi's]
function jobBlob(end, C, ids, paramsOf = o => o.params.map(p => p.value)) {
  const runs = jlRuns(end, C), starts = jlStarts(end, C), H = jobsHere(), plan = jobPlan(C), slotOf = n => H.list.findIndex(x => x.own.name === n);
  const real = f => jlEnd(f.from, C) && jlEnd(f.to, C), rate = (block, to) => [...plan.flows, ...plan.home].find(f => f.block === block && spotId(f.to) === spotId(to))?.rate ?? JOB_HZ_MAX, here = end === JL_GROUND ? 'ground' : gateOf(C);
  const everyRun = [...jlRuns(JL_AIR, C), ...jlRuns(JL_GROUND, C)], sets = [];
  if (end === JL_AIR) H.list.forEach((j, slot) => { if (!everyRun.some(r => r.slot === slot)) return; for (const g of jobSets(j.own)) { const k = H.P.knobs[g.knob]; sets.push([g.knob, slot, g.at, k.stick ? 1 : 0, g.lo, g.hi, k.value, jobCounts(j.own, rate(jobBlock(slot), here))]); } });
  if (!runs.length && !starts.length && !sets.length) return null;
  const wants = plan.flows.filter(f => real(f) && spotId(f.to) === spotId(here)).concat(plan.home.filter(f => spotId(f.to) === spotId(here) && jlEnd(f.to, C))).map(f => {
    const at = [0, 0]; for (const i of f.at) at[i >> 5] = (at[i >> 5] | 1 << (i & 31)) >>> 0; return [f.block < JOB_FIRST_BLOCK ? JL_DRONE : jlEnd(f.from, C), f.block, Math.min(60000, Math.max(5, Math.round(1000 / f.rate))), at];
  }).filter(w => w[0] !== end);
  const B = new JlBytes(), text = new TextEncoder(), at = [];
  B.u32(0x31424A4C, 0, ids[0], ids[1]); B.u8(end, runs.length, sets.length, wants.length, starts.length, 0, 0, 0);
  for (const r of runs) {
    const o = r.o, I = r.X?.inputs || jobInputs(o, H.P), I0 = I.groups;
    B.u8(r.slot, r.st, r.X ? 0 : 1, o.params.length, o.gives.length, I0.length); B.u16(I.floats); B.f32(o.hz); B.name(o.name); B.name(o.program);
    at.push([B.n, o]); for (const p of o.params) B.f32(0); for (const p of o.params) B.f32(p.min, p.max);
    for (const g of I0) {
      const K = JOB_BLOCKS[g.name], src = K ? K.id : slotOf(g.name); B.u8(K ? 0 : 1, src, g.fields.length, 0); B.u16(g.flag, g.age); B.f32(Math.max(jobFresh(o), jobCounts(o, rate(K ? K.id : jobBlock(src), here))));
      for (const f of g.fields) { B.u16(f.dst); B.u8(f.at, f.n); }
    }
    B.part(r.X ? r.X.image() : new Uint8Array(0));
    B.part(r.X ? new Uint8Array(0) : text.encode([...I0.flatMap(g => [g.name, ...g.fields.map(f => f.field)]), ...o.params.map(p => p.name), ...o.gives.map(g => g.name)].map(n => n + '\0').join('')));
  }
  for (const s of sets) { B.u8(...s.slice(0, 4)); B.f32(...s.slice(4)); }
  for (const w of wants) { B.u8(w[0], w[1]); B.u16(w[2]); B.u32(...w[3]); }
  for (const s of starts) B.name(s);
  B.u32(0); const bytes = B.done().slice(), dv = new DataView(bytes.buffer), id = jlHash(bytes) || 1;   // (its id: all of it but the parameters' values, which move while it runs)
  dv.setUint32(4, id, true); bytes[21] = id & 255;
  let h = 0x811c9dc5; for (const [n, o] of at) { const v = Float32Array.from(paramsOf(o)); bytes.set(new Uint8Array(v.buffer), n); h = jlHash(new Uint8Array(v.buffer), h); }
  dv.setUint32(bytes.length - 4, rnCrc32(bytes.subarray(0, bytes.length - 4)), true); return { bytes, id, params: h, runs, starts };
}
// The flight program these jobs go with: the ids of its two images, as the drone tells them
let jlIdsMemo = { prog: null, ids: null };
function jlIds() { const p = dlDesign(); if (!p) return null; if (jlIdsMemo.prog !== p) jlIdsMemo = { prog: p, ids: [p.id, p.C.pi ? rtImageId(rtPiImage(p.C).img) : 0] }; return jlIdsMemo.ids; }
// What each computer is to run, by the design as it is now
function jlWanted() {
  const C = computers(), H = jobsHere(), key = JSON.stringify([C.boards, C.ground, C.links, C.standIn, jlIds()]);
  if (JL.wantKey !== key || JL.wantH !== H) { JL.wantKey = key; JL.wantH = H; const ids = jlIds(); JL.want = ids ? { [JL_AIR]: jobBlob(JL_AIR, C, ids, jlParams), [JL_GROUND]: jobBlob(JL_GROUND, C, ids, jlParams) } : null; }
  return JL.want;
}

/* ───────── the parameters ───────── */
// As they are now, which may not be as the design has them: a slider in Tuning moves them at once
const jobLinkParams = name => { if (!droneOn()) return undefined; const o = jobsOwn().find(j => j.own.name === name)?.own; return o && (JL.params[name] ||= { ...Object.fromEntries(o.params.map(p => [p.name, p.value])), ...brt.rt?.jobParams?.[name] }); };
const jlParams = o => { const v = jobLinkParams(o.name) || {}; return o.params.map(p => Math.min(p.max, Math.max(p.min, Number.isFinite(+v[p.name]) ? +v[p.name] : p.value))); };
function jobLinkParam(o, name, v) { if (!droneOn()) return; const p = jobLinkParams(o.name); if (p) { p[name] = v; JL.moved = o.name; jlParamsGo(); } }
function jlParamsGo() {   // (those of the job that moved, at most ten times a second)
  const o = jobsOwn().find(j => j.own.name === JL.moved)?.own; if (!o || !droneOn()) return; const t = dlNow(); if (t - JL.paramT < 0.1) { JL.paramT2 ||= setTimeout(() => { JL.paramT2 = null; jlParamsGo(); }, 110); return; }
  JL.paramT = t; const slot = jobSlot(JOB_PRE + o.name); for (const end of [JL_AIR, JL_GROUND]) if (jlRuns(end, computers()).some(r => r.slot === slot)) jlParamsTo(end, o, slot);
}
function jlParamsTo(end, o, slot) { if (!o.params.length) return; const b = new Uint8Array(8 + 4 * o.params.length), dv = new DataView(b.buffer); b.set([0x6A, end, 0x4E, JL_PAGE, slot, o.params.length]); jlParams(o).forEach((v, i) => dv.setFloat32(8 + 4 * i, v, true)); dlRaw(b); }
const jlParamsHash = runs => { let h = 0x811c9dc5; for (const r of runs) h = jlHash(new Uint8Array(Float32Array.from(jlParams(r.o)).buffer), h); return h; };

/* ───────── sending ───────── */
const jlMsg = (end, kind, n = 8) => { const b = new Uint8Array(n); b.set([0x6A, end, kind.charCodeAt(0), JL_PAGE]); return b; };
const jlSlow = () => { const p = dlPace(); return p.bps && p.bps < 3000; };
// Why nothing can go there now ('': it can). LiftLab's own programs on the ground need nothing of the drone
function jlWhyNot(end) {
  if (end === JL_GROUND && JL.said) return JL.said; if (end === JL_GROUND && !jlWanted()?.[end]?.runs.length) return '';
  if (!DL.rt?.tel || DL.info == null) return 'Waiting to hear from the drone.';
  if (!(DL.info.flags & 512)) return 'The drone\'s software is older and runs no jobs of your own: Install… brings it up to date.';
  if (end === JL_AIR && !(DL.info.flags & 1024)) return 'The drone\'s jobs program isn\'t running: Install… has it (the service “jobs”).';
  if (dlProgLine()[0] !== true) return 'It starts once the drone runs this design\'s flight program.';
  return '';
}
const jlFlies = () => typeof fvArmed === 'function' && fvArmed();
function jlSync() {
  if (!droneOn()) return; const t = dlNow(), W = jlWanted(); if (!W) return;
  // how they do, please: told while it is asked for, and the ground's program is started by the first word to it
  const every = jlSlow() ? 2000 : 400;
  if (t - JL.helloT >= 2) { JL.helloT = t; for (const end of [JL_AIR, JL_GROUND]) if ((end === JL_GROUND || DL.info?.flags & 512) && (W[end] || JL.node[end])) { const b = jlMsg(end, 'H'); new DataView(b.buffer).setUint32(4, every, true); dlRaw(b); } }
  for (const end of [JL_AIR, JL_GROUND]) {
    const N = JL.node[end], w = W[end], S = JL.send[end]; if (!N || t - N.t > 6 || jlWhyNot(end)) { if (S && !S.done) S.done = true; continue; }
    if (S && !S.done) { jlSendMore(S, t); continue; }
    if (N.id === (w ? w.id : 0)) { if (w && N.params !== jlParamsHash(w.runs) && t - (N.toldT || 0) > 1) { N.toldT = t; for (const r of w.runs) jlParamsTo(end, r.o, r.slot); } continue; }
    if (jlFlies() || S && S.id === (w ? w.id : 0) && t < (S.again || 0)) continue;
    if (!w) { dlRaw(jlMsg(end, 'F')); JL.send[end] = { end, id: 0, done: true, again: t + 2 }; continue; }
    const now = jobBlob(end, computers(), jlIds(), jlParams); JL.send[end] = { end, id: now.id, num: (Math.random() * 0xffffffff) >>> 0, bytes: now.bytes, at: 0, askT: 0, t, done: false, why: '' }; jlSendMore(JL.send[end], t);
  }
}
function jlPiece(S, k) { const off = k * JL_PIECE, d = S.bytes.subarray(off, off + JL_PIECE), b = new Uint8Array(16 + d.length), dv = new DataView(b.buffer); b.set([0x6A, S.end, 0x50, JL_PAGE]); dv.setUint32(4, S.num, true); dv.setUint32(8, S.bytes.length, true); dv.setUint32(12, off, true); b.set(d, 16); dlRaw(b); }
function jlSendMore(S, t) {
  const n = Math.ceil(S.bytes.length / JL_PIECE); for (let k = 0; k < 64 && S.at < n; k++) jlPiece(S, S.at++);
  if (S.at < n || t - S.askT < Math.max(1, dlTakes(JL_PIECE))) return;
  if (t - S.t > 30 + 3 * dlTakes(S.bytes.length)) { S.done = true; S.why = 'It didn\'t arrive.'; S.again = t + 10; return; }
  S.askT = t; const b = jlMsg(S.end, 'G', 12), dv = new DataView(b.buffer); dv.setUint32(4, S.num, true); dv.setUint32(8, S.bytes.length, true); dlRaw(b);
}

/* ───────── hearing ───────── */
function jobsLinkHear(b, dv) {
  const from = b[3], S = JL.send[from], kind = String.fromCharCode(b[2]);
  if (kind === 'M' && S && !S.done && dv.getUint32(4, true) === S.num) { const n = Math.ceil(S.bytes.length / JL_PIECE); for (let k = 0; k < n; k++) if (!(b[12 + (k >> 3)] >> (k & 7) & 1)) jlPiece(S, k); S.askT = dlNow() - Math.max(1, dlTakes(JL_PIECE)) + 0.3; }
  else if (kind === 'A' && S && dv.getUint32(4, true) === S.num) {
    const ok = b[8], why = new TextDecoder().decode(b.subarray(12)); S.done = true; S.why = ok === 1 ? '' : why; S.again = dlNow() + (ok === 2 ? 1 : 20);
    if (ok === 1) { JL.helloT = 0; globalThis.liftlabConsole?.write('info', 'Jobs', `${from === JL_AIR ? 'the drone' : 'this computer'}: ${why}`); } else if (ok === 0) globalThis.liftlabConsole?.write('error', 'Jobs', `${from === JL_AIR ? 'the drone' : 'this computer'} didn't take them: ${why}`);
  }
  else if (kind === 'S' && b.length >= 20) jlStatus(from, b, dv);
  else if (kind === 'L') jlLogs(from, b, dv);
}
function jlStatus(from, b, dv) {
  const N = { ...JL.node[from], t: dlNow(), id: dv.getUint32(4, true), params: dv.getUint32(8, true), setWhy: b[15], late: dv.getUint16(16, true) / 1000, runs: [], sets: [], starts: [] }; let at = 20;
  const text = (at, n) => new TextDecoder().decode(b.subarray(at, at + n));
  for (let i = 0; i < b[12]; i++) {
    const r = { slot: b[at], st: b[at + 1] >> 7, state: JL_STATE[b[at + 1] & 127], us: dv.getUint32(at + 4, true), ago: dv.getUint32(at + 8, true) / 1000, gives: null }, n = b[at + 2], m = b[at + 3];
    if (n) r.gives = Array.from({ length: n }, (_, k) => dv.getFloat32(at + 12 + 4 * k, true)); r.why = text(at + 12 + 4 * n, m); at += 12 + 4 * n + ((m + 3) & ~3); N.runs.push(r);
  }
  for (let i = 0; i < b[13]; i++, at += 4) N.sets.push({ knob: b[at], slot: b[at + 1] >> 1, st: b[at + 1] & 1, counts: !!b[at + 2] });
  for (let i = 0; i < b[14]; i++) { N.starts.push({ state: JL_STATE[b[at]], why: text(at + 4, b[at + 1]) }); at += 4 + ((b[at + 1] + 3) & ~3); }
  for (const r of N.runs) { const was = JL.node[from]?.runs?.find(x => x.slot === r.slot && x.st === r.st); if (r.state === 'stopped' && r.why && was?.why !== r.why && N.id === JL.want?.[from]?.id) globalThis.liftlabConsole?.write('error', 'Jobs', `${jobsOwn()[r.slot]?.label || 'A job'} stopped on ${from === JL_AIR ? 'the drone' : 'this computer'}: ${r.why}`); }
  JL.node[from] = N;
}
function jlLogs(from, b, dv) {
  for (let at = 4; at + 12 <= b.length;) {
    const n = dv.getUint16(at + 8, true), j = jobsOwn()[b[at + 4]], X = j?.own.fn && jobBuilt(j.own), S0 = X?.sites?.[dv.getUint16(at + 6, true)];
    if (S0 && JL.node[from]?.id === JL.want?.[from]?.id) jobLogSay(j.own, S0, Float32Array.from({ length: n }, (_, k) => dv.getFloat32(at + 12 + 4 * k, true)), dv.getUint32(at, true), from === JL_AIR ? 'the drone' : 'this computer'); at += 12 + 4 * n;
  }
}

/* ───────── how one of them does, for the page ───────── */
function jobLinkLive(id) {
  if (!droneOn()) return undefined; const j = jobOf(id), C = computers(), slot = jobSlot(id), at = jobAt(id, C), end = jlEnd(at, C); if (!j?.own || !end) return null;
  const out = { from: 'drone', gives: null, error: '', says: '', hz: j.hz, us: 0, stand: false }, say = says => ({ ...out, says }), no = jlWhyNot(end); if (no) return say(no);
  const N = JL.node[end], S = JL.send[end], w = jlWanted()?.[end]; if (!N || dlNow() - N.t > 6) return say(end === JL_AIR ? 'Nothing heard of it from the drone.' : dlNow() - JL.openT > 10 ? 'This computer\'s bridge doesn\'t run jobs: stop it, and start it again.' : 'Starting on this computer…');
  if (w && N.id !== w.id) return say(S?.why ? `Not taken: ${S.why}` : jlFlies() ? 'It goes there once the motors are stopped.' : 'Sending it there…');
  const r = N.runs.find(r => r.slot === slot && !r.st), other = JL.node[end === JL_AIR ? JL_GROUND : JL_AIR], b = other?.runs?.find(r => r.slot === slot && r.st), use = [JL_AIR, JL_GROUND].flatMap(e => JL.node[e]?.sets || []).find(s => s.slot === slot); if (!r) return null;
  const stand = !!use?.st, q = stand && b ? b : r; return { ...out, gives: q.gives, us: q.us, stand, missing: r.state === 'missing', error: r.state === 'stopped' ? r.why || 'it stopped' : '', says: r.state === 'missing' ? 'Its program isn\'t installed there.' : r.state === 'waits' ? r.why || '' : '' };
}
// Which job sets this control on the drone now: its id, or null
function jobLinkSets(name) {
  if (!droneOn()) return undefined; const N = JL.node[JL_AIR]; if (!N || dlNow() - N.t > 6 || N.id !== jlWanted()?.[JL_AIR]?.id) return null;
  const k = jobsHere().P?.knobs.findIndex(k => k.name === name), s = N.sets.find(s => s.knob === k && s.counts); return s ? jobsOwn()[s.slot]?.id || null : null;
}
// One of LiftLab's own programs on its computer: { state, says } or null: nothing is known (no drone connected, or it needs none)
function jobLinkProgram(id) {
  if (!droneOn()) return null; const C = computers(), { end, name } = jlStartOf(jobOf(id), C); if (!name || end !== jlEnd(jobAt(id, C), C)) return null;
  const N = JL.node[end], w = jlWanted()?.[end], s = w && N && dlNow() - N.t < 6 && N.id === w.id ? N.starts[w.starts.indexOf(name)] : null; return s ? { state: s.state, says: s.why } : null;
}
function jobsLinkAgain() { JL.wantKey = null; }
// (drone-link.js: a drone connected, or left)
function jobsLinkOpen() { Object.assign(JL, { node: {}, send: {}, params: {}, helloT: 0, said: '', openT: dlNow() }); JL.timer = bgTimer.every(jlSync, 200); }
function jobsLinkClose() { if (JL.timer) bgTimer.clear(JL.timer); JL.timer = null; JL.node = {}; JL.send = {}; }

if (typeof module !== 'undefined') module.exports = { jobBlob, jlParamsHash, jobsLinkHear, JL };
