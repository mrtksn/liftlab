// The telemetry values chosen in Control → Telemetry (js/telemetry-keep.js): the masks the hello carries, a record
// with values left out made whole again (as runner/pi/lab_tap.h makes it: test_lab_keep.c checks that side), a batch
// with such records in it, and the panel's filtered readings (rt-program.js rtPanel).
//   node tools/test_telemetry_keep.js
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), vm = require('vm');
const js = f => fs.readFileSync(path.join(__dirname, '..', 'js', f), 'utf8');
const TKm = vm.runInNewContext(js('telemetry-keep.js') + '\n({ tkMasks, tkWhole, tkExpand, tkHello, tkCount });',
  { Math, Float32Array, Uint32Array, Uint8Array, Set, Number, performance, module: undefined, computers: () => ({ ground: {} }) });
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) fails++; };

const S = 11, SN = 21;
const panel = { show: ['mode', 'roll', 'pitch', 'gx'], pi: { show: ['phase', 'goal'] }, piKnobs: [{}, {}] };
// A record of nOut outputs and nShow shown values, value i = i * 10 (the header's counts aside)
const record = (nOut, nShow) => { const f = new Float32Array(S + SN + nOut + nShow).map((_, i) => i * 10); f[9] = nOut; f[10] = nShow; return f; };
// What lab_tap.h sends for it: the header, the masks in 16-bit halves, the values kept
function kept(f, m) {
  const nOut = f[9], nShow = f[10], len = [SN, nOut, nShow], out = [...f.subarray(0, S)], h = new Uint32Array(6);
  for (let g = 0; g < 3; g++) { const full = len[g] >= 32 ? 0xFFFFFFFF : 2 ** len[g] - 1, mg = (m[g] & full) >>> 0; h[2 * g] = mg & 0xFFFF; h[2 * g + 1] = mg >>> 16; }
  const b = new Float32Array(S + 6 + SN + nOut + nShow); b.set(out); new Uint32Array(b.buffer, S * 4, 6).set(h);
  let k = S + 6, at = S; for (let g = 0; g < 3; g++) for (let i = 0; i < len[g]; i++, at++) if (h[2 * g] | h[2 * g + 1] << 16 ? ((h[2 * g] | h[2 * g + 1] << 16) >>> i & 1) : 0) b[k++] = f[at];
  return b.slice(0, k);
}
const batch = recs => {   // [type, Float32Array] → a 'b' datagram
  const size = 4 + recs.reduce((s, [, f]) => s + 8 + ((f.byteLength + 3) & ~3), 0), b = new Uint8Array(size); b[0] = 0x62; b[1] = recs.length;
  let at = 4; for (const [type, f] of recs) { b[at] = type; b[at + 2] = f.byteLength & 255; b[at + 3] = f.byteLength >> 8; new DataView(b.buffer).setUint32(at + 4, 1234, true); b.set(new Uint8Array(f.buffer, f.byteOffset, f.byteLength), at + 8); at += 8 + ((f.byteLength + 3) & ~3); }
  return b.buffer;
};

{
  const all = TKm.tkMasks(new Set(), panel);
  CHECK([...all].every(x => x === 0xFFFFFFFF), 'nothing left out: every mask full');
  const m = TKm.tkMasks(new Set(['s:imu', 'show:roll', 'pi.out', 'pi.show:goal']), panel);
  CHECK(m[0] === (0xFFFFFFFF & ~0xFE) >>> 0 && m[1] === 0xFFFFFFFF && m[2] === (0xFFFFFFFF & ~2) >>> 0 && m[3] === 0xFFFFFFFF && m[4] === 0 && m[5] === (0xFFFFFFFF & ~2) >>> 0,
    'the IMU, roll, the Pi\'s outputs and its goal left out: their bits clear, the rest set');
  const h1 = TKm.tkHello(10, 1, { flags: 2 }, panel), h2 = TKm.tkHello(10, 1, { flags: 128 }, panel);
  CHECK(h1.length === 4 && h1[1] === 1, 'a Pi that doesn\'t take a choice: the hello as ever');
  CHECK(h2.length === 28 && h2[1] === 2 && h2[2] === 10 && new Uint32Array(h2.buffer, 4, 6)[0] === 0xFFFFFFFF, 'one that does: \'h\' 2 with the six masks');
  const c = TKm.tkCount(new Set(['show:roll', 'show:pitch']), panel, 4);
  CHECK(c.all === SN + 4 + 4 + SN + 2 + 2 && c.kept === c.all - 2, `the count: ${c.kept} of ${c.all} values`);
}
{
  const f = record(4, 4), m = TKm.tkMasks(new Set(['s:imu', 'show:roll']), panel), k = kept(f, m), w = TKm.tkWhole(k);
  const right = w && w.length === f.length && [...f].every((v, i) => (i >= S + 1 && i <= S + 7) || i === S + SN + 4 + 1 ? Number.isNaN(w[i]) : w[i] === v);
  CHECK(right, `a record without the IMU and roll (${k.length} of ${f.length} floats) made whole: those NaN, the rest as they were`);
  CHECK(TKm.tkWhole(k.slice(0, k.length - 1)) === null, 'one cut short: not taken');
  const f32 = record(0, 32), w32 = TKm.tkWhole(kept(f32, [0xFFFFFFFF, 0, 0xFFFFFFFE]));
  CHECK(w32 && Number.isNaN(w32[S + SN]) && w32[S + SN + 31] === f32[S + SN + 31], '32 values shown, the first left out');
}
{
  const f = record(4, 4), pf = record(2, 2), m = TKm.tkMasks(new Set(['out']), panel), pm = TKm.tkMasks(new Set(['pi.s']), panel);
  const text = new Float32Array(new Uint8Array([104, 105, 0, 0]).buffer);
  const out = TKm.tkExpand(batch([[0x8B, f], [0xA8, kept(f, m)], [0, text], [0xA9, kept(pf, pm.subarray(3))]]));
  const b = new Uint8Array(out), dv = new DataView(out), recs = []; let at = 4;
  for (let r = 0; r < b[1]; r++) { const len = b[at + 2] | b[at + 3] << 8; recs.push({ type: b[at], stamp: dv.getUint32(at + 4, true), f: new Float32Array(out.slice(at + 8, at + 8 + (len & ~3))), len }); at += 8 + ((len + 3) & ~3); }
  CHECK(b[1] === 4 && recs.map(r => r.type).join() === [0x8B, 0x8B, 0, 0xA4].join(), 'a batch: its records, the trimmed ones as the whole kinds, in their order');
  CHECK(recs[1].f.length === f.length && Number.isNaN(recs[1].f[S + SN]) && recs[1].f[S + SN + 4] === f[S + SN + 4] && recs[1].stamp === 1234, 'the outputs left out, NaN; the shown values and the Pi\'s stamp kept');
  CHECK(recs[2].len === 4 && recs[0].f.every((v, i) => v === f[i]), 'the others as they came');
  CHECK(recs[3].f.length === pf.length && recs[3].f[S] === pf[S] && Number.isNaN(recs[3].f[S + 1]) && recs[3].f[S + SN + 2] === pf[S + SN + 2], 'the Pi program\'s, its sensors left out but its clock');
  const plain = batch([[0x8B, f]]); CHECK(TKm.tkExpand(plain) === plain, 'a batch with nothing trimmed: the same buffer');
}
{
  vm.runInThisContext(js('rt-program.js'), { filename: 'rt-program.js' }); const R = { rtPanel };
  const base = { show: ['gx', 'gy', 'gz', 'h', 'cal'], knobs: [] };
  const p = R.rtPanel({ ...base, filtered: { gyro: { x: 'gx', y: 'gy', z: 'gz', units: 'rad' }, height: 'h', when: { show: 'cal', is: 2 } } });
  CHECK(p.filtered && p.filtered.gyro.x === 'gx' && p.filtered.height === 'h', 'the panel\'s filtered readings: kept');
  const bad = q => { try { R.rtPanel({ ...base, filtered: q }); return false; } catch (e) { return /filtered/.test(e.message); } };
  CHECK(bad({ gyro: { x: 'gx', y: 'gy', z: 'nope' } }) && bad({ height: 'nope' }) && bad({ speed: 'h' }) && bad({ gyro: { x: 'gx', y: 'gy', z: 'gz', units: 'grad' } }), 'names not shown, or what it doesn\'t know: said');
}
// What the Pi's lab tap itself sent (runner/pi/test_lab_keep.c, given the file): the gyro and accelerometer (s 1 to 6) and
// the second shown value left out of a record of 4 outputs and 5 shown values, value i = i * 10
const dumped = process.argv[2];
if (dumped && fs.existsSync(dumped)) {
  const buf = fs.readFileSync(dumped), ab = buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.length), out = new Uint8Array(TKm.tkExpand(ab));
  const len = out[6] | out[7] << 8, f = new Float32Array(out.buffer.slice(12, 12 + len)), want = record(4, 5);
  const nan = i => (i >= S + 1 && i <= S + 6) || i === S + SN + 4 + 1;
  CHECK(out[4] === 0x8B && f.length === want.length && [...want].every((v, i) => nan(i) ? Number.isNaN(f[i]) : f[i] === v), 'the Pi\'s own trimmed record, made whole here: the same record, what was left out NaN');
} else if (dumped) CHECK(false, 'no record from the Pi\'s lab tap at ' + dumped);
const prog = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'defaults', 'programs', 'flight-pi.json'), 'utf8'));
const pp = JSON.parse(prog.panel).filtered;
CHECK(pp && pp.gyro && pp.gyro.x === 'gx' && pp.height === 'height', 'the flight program names its filtered gyro and height');
console.log(fails ? `${fails} FAILED` : 'telemetry keep: ok');
process.exit(fails ? 1 : 0);
