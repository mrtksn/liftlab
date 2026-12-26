'use strict';
// The step runner in JavaScript: the reference the C runner (runner/rn.c) is checked against, and the fallback
// where WebAssembly isn't available. It works on the same arena layout, so the two are interchangeable.
// Also here: writing JavaScript values into the arena and reading them back, by type.

class RnTrap extends Error { constructor(msg, pc) { super(msg); this.pc = pc; } }

// Load a program: check it can't touch anything outside its arena or write its constants, then set up the arena.
function rnVerify(P) {
  const code = P.code, n = P.arenaSize, ce = P.constEnd;
  const fail = (m, pc) => { throw new RnTrap('Rejected: ' + m + ' at ' + pc, pc); };
  const starts = new Set();
  for (const f of Object.values(P.fns)) { let pc = f.entry; while (pc < f.end) { starts.add(pc); const op = code[pc]; if (!(op >= 0 && op < RN_OPS.length)) fail('unknown step ' + op, pc); pc += 1 + RN_OPS[op][1].length; } if (pc !== f.end) fail('a step runs past the end', pc); }
  for (const f of Object.values(P.fns)) {
    let pc = f.entry;
    while (pc < f.end) {
      const op = code[pc], [name, spec, blk] = RN_OPS[op], a = i => code[pc + 1 + i];
      spec.split('').forEach((k, i) => {
        const v = a(i);
        if (k === 'd' || k === 'r') { if (!(v >= ce && v < n)) fail(`${name} writes outside the arena`, pc); }
        else if (k === 'a' || k === 'R') { if (!(v >= 0 && v < n)) fail(`${name} reads outside the arena`, pc); }
        else if (k === 'o' || k === 'g') { if (!(v === -1 || (v >= 0 && v < n))) fail(`${name} reads outside the arena`, pc); }
        else if (k === 't') { if (!(starts.has(v) || v === f.end) || v < f.entry || v > f.end) fail(`${name} jumps outside its function`, pc); }
      });
      for (const [oi, rw, sz] of blk || []) {
        const base = a(oi); if (base === -1 && spec[oi] === 'o') continue;
        let size;
        if (typeof sz === 'number') size = sz;
        else if (sz[0] === '$') size = a(+sz.slice(1));
        else if (sz[0] === 'N') size = 1 + a(+sz.slice(1));
        else { const [s, c] = sz.slice(1).split(',').map(Number); size = (sz[0] === 'R' ? 2 : 1) + a(c) * a(s); }
        if (!(size >= 0 && base >= 0 && base + size <= n)) fail(`${name} touches a block outside the arena`, pc);
        if (rw === 'w' && base < ce) fail(`${name} writes the constants`, pc);
      }
      if (RN_VIEWS[name]) {                                 // views without a register: inside the arena for cap elements
        const cap = a(spec.length - 1);
        for (const [ri, oi, si, w] of RN_VIEWS[name]) {
          if (a(ri) !== -1) continue;
          const off = a(oi), st = a(si), last = off + st * Math.max(0, cap - 1);
          if (st < 0 || off < 0 || last >= n) fail(`${name} touches a block outside the arena`, pc);
          if (w && off < ce) fail(`${name} writes the constants`, pc);
        }
      }
      pc += 1 + spec.length;
    }
  }
  return true;
}
function rnArena(P) { const A = new Float32Array(P.arenaSize); A.set(P.constData, 0); return A; }

// A device bus transfer's limits (rn-ops.js I2CR, I2CW; runner/rn.c the same)
const RN_BUS_MAX = 32;
const rnByte = v => Number.isInteger(v) && v >= 0 && v <= 255;
const RN_SER_MAX = 64;           // bytes a serial transfer moves (SERW, SERR)
const RN_WAIT_MAX = 100;         // the longest a driver waits for an answer [ms] (SERR, CANR)
const rnWait = ms => ms >= 0 && ms <= RN_WAIT_MAX;
// A list of n bytes at address a, or null if they aren't bytes (or there are too many)
const rnBytes = (A, a, n, cap) => { if (!(Number.isInteger(n) && n >= 0 && n <= cap)) return null; const b = Array.from(A.subarray(a, a + n)); return b.every(rnByte) ? b : null; };
const rnCanId = (top, id) => Number.isInteger(top) && Number.isInteger(id) && (top === -1 ? id >= 0 && id <= 0x7FF : top >= 0 && top <= 0x1FFF && id >= 0 && id <= 0xFFFF);
// CRC-16: bit by bit, high bit first (reflected: low bit first, poly still written the usual way round)
function rnCrc16(b, poly, start, reflected) {
  let c = start & 0xFFFF, p = poly & 0xFFFF;
  if (reflected) { let r = 0; for (let i = 0; i < 16; i++) if (p >> i & 1) r |= 0x8000 >> i; p = r; }
  for (const x of b) {
    if (reflected) { c ^= x; for (let k = 0; k < 8; k++) c = c & 1 ? c >> 1 ^ p : c >> 1; }
    else { c ^= x << 8; for (let k = 0; k < 8; k++) c = (c & 0x8000 ? c << 1 ^ p : c << 1) & 0xFFFF; }
  }
  return c;
}
const rnU16 = v => Number.isInteger(v) && v >= 0 && v <= 0xFFFF;
const rnBusArgs = (addr, reg) => Number.isInteger(addr) && addr >= 0 && addr <= 127 && Number.isInteger(reg) && reg >= -1 && reg <= 255;
const rnTruthy = x => x !== 0 && x === x;
const rnRound = x => Math.floor(x + 0.5);
// Run one formula. Returns the number of steps taken; throws RnTrap on a run-time error.
// from: { pc, steps } to go on from a breakpoint. P.brk (a Set of step offsets): stop before those (P.paused says
// where, and it returns −1); the step it goes on from isn't stopped at again.
function rnRun(P, A, key, stats, from) {
  const f = P.fns[key]; const code = P.code, ce = P.constEnd, n = A.length;
  let pc = from ? from.pc : f.entry, steps = from ? from.steps : 0; const end = f.end, max = f.maxSteps, brk = P.brk; let skip = from ? from.pc : -1;
  const trap = m => { throw new RnTrap(`${key}: ${m} (step ${pc - f.entry})`, pc); };
  const addr = v => { if (!(v >= 0 && v < n && Number.isInteger(v))) trap('address outside the arena'); return v; };
  const waddr = v => { if (!(v >= ce && v < n && Number.isInteger(v))) trap('write outside the arena'); return v; };
  while (pc < end) {
    if (brk && pc !== skip && brk.has(pc)) { P.paused = { key, pc, steps }; return -1; }
    skip = -1;
    if (++steps > max) trap('took more steps than its limit');
    if (stats) stats[pc] = (stats[pc] || 0) + 1;
    const op = code[pc];
    const o1 = code[pc + 1], o2 = code[pc + 2], o3 = code[pc + 3], o4 = code[pc + 4];
    switch (op) {
      case 0: pc += 1; break;                                              // NOP
      case 1: A[o1] = A[o2]; pc += 3; break;                               // MOV
      case 2: A[o1] = A[o2] + A[o3]; pc += 4; break;
      case 3: A[o1] = A[o2] - A[o3]; pc += 4; break;
      case 4: A[o1] = A[o2] * A[o3]; pc += 4; break;
      case 5: A[o1] = A[o2] / A[o3]; pc += 4; break;
      case 6: A[o1] = A[o2] % A[o3]; pc += 4; break;
      case 7: A[o1] = Math.pow(A[o2], A[o3]); pc += 4; break;
      case 8: A[o1] = Math.min(A[o2], A[o3]); pc += 4; break;
      case 9: A[o1] = Math.max(A[o2], A[o3]); pc += 4; break;
      case 10: A[o1] = Math.atan2(A[o2], A[o3]); pc += 4; break;
      case 11: A[o1] = A[o2] < A[o3] ? 1 : 0; pc += 4; break;
      case 12: A[o1] = A[o2] <= A[o3] ? 1 : 0; pc += 4; break;
      case 13: A[o1] = A[o2] === A[o3] ? 1 : 0; pc += 4; break;
      case 14: A[o1] = A[o2] !== A[o3] ? 1 : 0; pc += 4; break;
      case 15: A[o1] = -A[o2]; pc += 3; break;
      case 16: A[o1] = Math.abs(A[o2]); pc += 3; break;
      case 17: A[o1] = Math.sqrt(A[o2]); pc += 3; break;
      case 18: A[o1] = Math.sin(A[o2]); pc += 3; break;
      case 19: A[o1] = Math.cos(A[o2]); pc += 3; break;
      case 20: A[o1] = Math.tan(A[o2]); pc += 3; break;
      case 21: A[o1] = Math.asin(A[o2]); pc += 3; break;
      case 22: A[o1] = Math.acos(A[o2]); pc += 3; break;
      case 23: A[o1] = Math.atan(A[o2]); pc += 3; break;
      case 24: A[o1] = Math.exp(A[o2]); pc += 3; break;
      case 25: A[o1] = Math.log(A[o2]); pc += 3; break;
      case 26: A[o1] = Math.floor(A[o2]); pc += 3; break;
      case 27: A[o1] = Math.ceil(A[o2]); pc += 3; break;
      case 28: A[o1] = rnRound(A[o2]); pc += 3; break;
      case 29: A[o1] = Math.sign(A[o2]); pc += 3; break;
      case 30: A[o1] = rnTruthy(A[o2]) ? 0 : 1; pc += 3; break;          // NOT
      case 31: A[o1] = rnTruthy(A[o2]) ? 1 : 0; pc += 3; break;          // TRUTH
      case 32: A[o1] = rnTruthy(A[o2]) ? A[o3] : A[o4]; pc += 5; break;  // SEL
      case 33: { const x = A[o2], lo = A[o3], hi = A[o4]; A[o1] = x < lo ? lo : x > hi ? hi : x; pc += 5; break; }   // CLAMP (as math.js)
      case 34: A[o1] = A[o2] * A[o3] + A[o4]; pc += 5; break;            // FMA
      case 35: pc = o1; break;                                            // JMP
      case 36: pc = rnTruthy(A[o1]) ? pc + 3 : o2; break;                // JZ
      case 37: pc = rnTruthy(A[o1]) ? o2 : pc + 3; break;                // JNZ
      case 38: trap('stopped by the function (code ' + o1 + ')'); break;
      case 39: A.copyWithin(o1, o2, o2 + o3); pc += 4; break;            // CPY
      case 40: A.fill(A[o2], o1, o1 + o3); pc += 4; break;               // FILL
      case 41: { const len = A[o2]; if (!(len >= 0 && len <= o3 && Number.isInteger(len))) trap(`list length ${len} is more than its ${o3} places`); A[o1] = len; pc += 5; break; }  // LLEN list n cap stride
      case 42: { const len = A[o1]; A.fill(A[o2], o1 + 1, o1 + 1 + len * o3); pc += 5; break; }          // LFILL list v stride cap
      case 43: { const len = A[o2]; if (!(len >= 0 && len <= o4)) trap(`a list of ${len} doesn't fit in ${o4} places`); A.copyWithin(o1 + 1, o2 + 1, o2 + 1 + len * o3); A[o1] = len; pc += 5; break; }   // CPYL dst src stride dcap
      case 44: { const len = A[o1]; if (len >= o4) trap(`list full (${o4} places)`); A.copyWithin(o1 + 1 + len * o3, o2, o2 + o3); A[o1] = len + 1; pc += 5; break; }   // PUSH list src stride cap
      case 45: { const len = A[o1], head = A[o1 + 1]; if (len >= o4) trap(`list full (${o4} places)`); const at = (head + len) % o4; A.copyWithin(o1 + 2 + at * o3, o2, o2 + o3); A[o1] = len + 1; pc += 5; break; }   // RPUSH
      case 46: { const len = A[o1]; if (len > 0) { A[o1] = len - 1; A[o1 + 1] = (A[o1 + 1] + 1) % o3; } pc += 4; break; }   // RSHIFT ring stride cap
      case 47: A[o1] = 0; A[o1 + 1] = 0; pc += 4; break;                  // RCLR
      case 48: { const i = A[o3], b = A[o4]; if (!(i >= 0 && i < b && Number.isInteger(i))) trap(`index ${i} outside 0…${b - 1}`); A[waddr(o1)] = o2 + i * code[pc + 5]; pc += 6; break; }   // IDX r base idx bound stride
      case 49: { const i = A[o4], b = A[code[pc + 5]]; if (!(i >= 0 && i < b && Number.isInteger(i))) trap(`index ${i} outside 0…${b - 1}`); A[o1] = A[o2] + o3 + i * code[pc + 6]; pc += 7; break; }   // IDXI r rb off idx bound stride
      case 50: { const i = A[o3], len = A[o2]; if (!(i >= 0 && i < len && Number.isInteger(i))) trap(`index ${i} outside 0…${len - 1}`); const cap = code[pc + 5]; A[o1] = o2 + 2 + ((A[o2 + 1] + i) % cap) * o4; pc += 6; break; }   // RIDX r ring idx stride cap
      case 51: A[o1] = A[addr(A[o2] + o3)]; pc += 4; break;               // LDI d r off
      case 52: A[waddr(A[o1] + o2)] = A[o3]; pc += 4; break;              // STI r off s
      case 53: { const s = addr(A[o2] + o3); addr(s + o4 - 1); A.copyWithin(o1, s, s + o4); pc += 5; break; }   // CPI dst r off n
      case 54: { const d = waddr(A[o1] + o2); waddr(d + o4 - 1); A.copyWithin(d, o3, o3 + o4); pc += 5; break; }   // CPO r off src n
      case 55: A[o1] = o2; pc += 3; break;                                 // AR
      case 56: { const M = o2, v = o3, x = A[v], y = A[v + 1], z = A[v + 2]; A[o1] = A[M] * x + A[M + 1] * y + A[M + 2] * z; A[o1 + 1] = A[M + 3] * x + A[M + 4] * y + A[M + 5] * z; A[o1 + 2] = A[M + 6] * x + A[M + 7] * y + A[M + 8] * z; pc += 4; break; }
      case 57: { const a = A.slice(o2, o2 + 9), b = A.slice(o3, o3 + 9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) A[o1 + 3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]; pc += 4; break; }
      case 58: { const m = A.slice(o2, o2 + 9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) A[o1 + 3 * i + j] = m[3 * j + i]; pc += 3; break; }
      case 59: { const a0 = A[o2], a1 = A[o2 + 1], a2 = A[o2 + 2], b0 = A[o3], b1 = A[o3 + 1], b2 = A[o3 + 2]; A[o1] = a1 * b2 - a2 * b1; A[o1 + 1] = a2 * b0 - a0 * b2; A[o1 + 2] = a0 * b1 - a1 * b0; pc += 4; break; }
      case 60: { const a = A.slice(o2, o2 + 4), b = A.slice(o3, o3 + 4); A[o1] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3]; A[o1 + 1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2]; A[o1 + 2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1]; A[o1 + 3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]; pc += 4; break; }
      case 61: { const R = qmat(Array.from(A.slice(o2, o2 + 4))); A.set(R, o1); pc += 3; break; }
      case 62: { const q = A.slice(o2, o2 + 4), m = Math.hypot(q[0], q[1], q[2], q[3]); for (let i = 0; i < 4; i++) A[o1 + i] = q[i] / m; pc += 3; break; }
      case 63: { A.set(matToQuat(Array.from(A.slice(o2, o2 + 9))), o1); pc += 3; break; }
      case 64: { const x = A[o2], y = A[o2 + 1], z = A[o2 + 2], m = Math.hypot(x, y, z); if (m > 1e-12) { A[o1] = x / m; A[o1 + 1] = y / m; A[o1 + 2] = z / m; } else { A[o1] = 0; A[o1 + 1] = 0; A[o1 + 2] = 1; } pc += 3; break; }
      case 65: A[o1] = Math.hypot(A[o2], A[o2 + 1], A[o2 + 2]); pc += 3; break;
      case 66: A[o1] = A[o2] * A[o3] + A[o2 + 1] * A[o3 + 1] + A[o2 + 2] * A[o3 + 2]; pc += 4; break;
      case 67: { const a0 = A[o2] + A[o3], a1 = A[o2 + 1] + A[o3 + 1], a2 = A[o2 + 2] + A[o3 + 2]; A[o1] = a0; A[o1 + 1] = a1; A[o1 + 2] = a2; pc += 4; break; }
      case 68: { const a0 = A[o2] - A[o3], a1 = A[o2 + 1] - A[o3 + 1], a2 = A[o2 + 2] - A[o3 + 2]; A[o1] = a0; A[o1 + 1] = a1; A[o1 + 2] = a2; pc += 4; break; }
      case 69: { const s = A[o3]; A[o1] = A[o2] * s; A[o1 + 1] = A[o2 + 1] * s; A[o1 + 2] = A[o2 + 2] * s; pc += 4; break; }
      case 70: {                                                           // BLS
        const [d, cl, lo, hi, w, W, pq, pr, rel, K, cap] = code.subarray(pc + 1, pc + 12);
        const nc = A[cl], cols = [], L = [], H = [];
        for (let j = 0; j < nc; j++) { cols.push(Array.from(A.subarray(cl + 1 + j * K, cl + 1 + (j + 1) * K))); L.push(A[lo + 1 + j]); H.push(A[hi + 1 + j]); }
        const pull = pq >= 0 ? { q: Array.from(A.subarray(pq + 1, pq + 1 + A[pq])), r: pr >= 0 ? Array.from(A.subarray(pr + 1, pr + 1 + A[pr])) : [], rel: A[rel] } : undefined;
        const x = rnBls(cols, L, H, Array.from(A.subarray(w, w + K)), Array.from(A.subarray(W, W + K)), pull);
        A[d] = x.length; A.set(x, d + 1); pc += 12; break;
      }
      case 71: case 72: case 73: {                                       // VV, VS, VDOT: fused list steps
        const view = (i, w, cnt) => {
          const r = code[pc + 1 + i], off = code[pc + 2 + i], st = code[pc + 3 + i], b = (r >= 0 ? A[r] : 0) + off;
          if (r >= 0 && cnt > 0 && !(b >= (w ? ce : 0) && b + st * (cnt - 1) < n && Number.isInteger(b))) trap('list step outside the arena');
          return [b, st];
        };
        const f2 = (kind, u, v) => kind === 0 ? u + v : kind === 1 ? u - v : kind === 2 ? u * v : kind === 3 ? u / v : kind === 4 ? v - u : v / u;
        if (op === 71) {
          const kind = o1, cnt = A[code[pc + 11]], cap = code[pc + 12]; if (!(cnt >= 0 && cnt <= cap)) trap(`${cnt} elements, room for ${cap}`);
          const [d, ds] = view(1, 1, cnt), [x, xs] = view(4, 0, cnt), [y, ys] = view(7, 0, cnt);
          for (let k = 0; k < cnt; k++) A[d + k * ds] = f2(kind, A[x + k * xs], A[y + k * ys]);
          pc += 13; break;
        }
        if (op === 72) {
          const kind = o1, cnt = A[code[pc + 9]], cap = code[pc + 10]; if (!(cnt >= 0 && cnt <= cap)) trap(`${cnt} elements, room for ${cap}`);
          const [d, ds] = view(1, 1, cnt), [x, xs] = view(4, 0, cnt), v = A[code[pc + 8]];
          for (let k = 0; k < cnt; k++) A[d + k * ds] = f2(kind, A[x + k * xs], v);
          pc += 11; break;
        }
        const cnt = A[code[pc + 8]], cap = code[pc + 9]; if (!(cnt >= 0 && cnt <= cap)) trap(`${cnt} elements, room for ${cap}`);
        const [x, xs] = view(1, 0, cnt), [y, ys] = view(4, 0, cnt);
        let acc = 0; for (let k = 0; k < cnt; k++) acc = Math.fround(acc + Math.fround(A[x + k * xs] * A[y + k * ys]));
        A[o1] = acc; pc += 10; break;
      }
      case 74: case 75: if (P.dbg) P.dbg(op === 74 ? 'log' : 'trace', o1, A, o2, o3, steps); pc += 4; break;   // LOGV, TRACE
      case 76: if (P.dbg) P.dbg('trig', o1, A, 0, 0, steps); pc += 2; break;                                 // TRIG
      case 77: {                                                                                             // I2CR
        const nb = code[pc + 4], ad = A[o2], rg = A[o3];
        const b = P.bus && rnBusArgs(ad, rg) && nb >= 1 && nb <= RN_BUS_MAX ? P.bus('r', ad, rg, nb) : null, ok = !!(b && b.length === nb && b.every(rnByte));
        A[o1] = ok ? nb : 0; for (let k = 0; k < nb; k++) A[o1 + 1 + k] = ok ? b[k] : 0; pc += 5; break;
      }
      case 78: {                                                                                             // I2CW
        const nb = o4, bytes = Array.from(A.subarray(o3, o3 + nb));
        A[o1] = P.bus && rnBusArgs(A[o2], -1) && nb >= 1 && nb <= RN_BUS_MAX && bytes.every(rnByte) && P.bus('w', A[o2], -1, bytes) ? 1 : 0; pc += 5; break;
      }
      case 79: A[o1] = P.rand ? P.rand() : 0; pc += 2; break;                                                // RAND
      case 80: { const b = rnBytes(A, o2, A[o3], Math.min(o4, RN_SER_MAX)); A[o1] = b && b.length && P.serial && P.serial('w', b, 0) ? 1 : 0; pc += 5; break; }   // SERW
      case 81: {                                                                                             // SERR
        const b = (P.serial && o3 >= 1 && o3 <= RN_SER_MAX && rnWait(A[o2]) && P.serial('r', o3, A[o2])) || [], nb = b.every(rnByte) ? Math.min(b.length, o3) : 0;
        A[o1] = nb; for (let k = 0; k < o3; k++) A[o1 + 1 + k] = k < nb ? b[k] : 0; pc += 4; break;
      }
      case 82: {                                                                                             // CANW
        const top = A[o2], id = A[o3], b = rnBytes(A, o4, A[code[pc + 5]], Math.min(code[pc + 6], 8));
        A[o1] = b && rnCanId(top, id) && P.can && P.can('w', { id, top, data: b }) ? 1 : 0; pc += 7; break;
      }
      case 83: {                                                                                             // CANR
        const m = P.can && rnWait(A[o2]) ? P.can('r', A[o2]) : null, ok = !!(m && rnCanId(m.top, m.id) && m.data.length <= 8 && m.data.every(rnByte));
        A[o1] = ok ? 1 : 0; A[o1 + 1] = ok ? m.id : 0; A[o1 + 2] = ok ? m.top : 0; A[o1 + 3] = ok ? m.data.length : 0;
        for (let k = 0; k < 8; k++) A[o1 + 4 + k] = ok && k < m.data.length ? m.data[k] : 0; pc += 3; break;
      }
      case 84: {                                                                                             // CRC16
        const b = rnBytes(A, o2, A[o3], o4), poly = A[code[pc + 5]], start = A[code[pc + 6]];
        A[o1] = b && rnU16(poly) && rnU16(start) ? rnCrc16(b, poly, start, rnTruthy(A[code[pc + 7]])) : 0; pc += 8; break;
      }
      default: trap('unknown step ' + op);
    }
  }
  if (stats) { stats.steps = (stats.steps || 0) + steps; stats.calls = (stats.calls || 0) + 1; stats.max = Math.max(stats.max || 0, steps); }
  return steps;
}
const rnBls = (...a) => (typeof bls === 'function' ? bls : globalThis.bls)(...a);

/* ───────── values in and out of the arena ───────── */
// A record's fields in order, [name, type, where in it, size], worked out once
const rnFields = t => { if (!t.fe) { let o = 0; Object.defineProperty(t, 'fe', { value: Object.entries(t.f).map(([k, ft]) => { const n = tsize(ft), f = [k, ft, o, n]; o += n; return f; }) }); } return t.fe; };
function rnWrite(A, at, t, v, path) {
  switch (t.k) {
    case 'num': A[at] = v === true ? 1 : v === false ? 0 : v; return;
    case 'enum': { const i = t.vals.indexOf(v); if (i < 0) throw new Error(`${path}: '${v}' isn't one of ${t.vals.join(', ')}`); A[at] = i; return; }
    case 'arr': { const es = tsize(t.el); if (!v || v.length < t.n) throw new Error(`${path}: expected ${t.n} elements`); if (t.el.k === 'num') { for (let i = 0; i < t.n; i++) A[at + i] = v[i]; return; } for (let i = 0; i < t.n; i++) rnWrite(A, at + i * es, t.el, v[i], path + '[' + i + ']'); return; }
    case 'list': { if (!v || v.length > t.cap) throw new Error(`${path}: ${v ? v.length : 'no'} elements, room for ${t.cap}`); A[at] = v.length; const es = tsize(t.el); if (t.el.k === 'num') { for (let i = 0; i < v.length; i++) A[at + 1 + i] = v[i]; return; } for (let i = 0; i < v.length; i++) rnWrite(A, at + 1 + i * es, t.el, v[i], path + '[' + i + ']'); return; }
    case 'ring': { if (v.length > t.cap) throw new Error(`${path}: too long`); A[at] = v.length; A[at + 1] = 0; const es = tsize(t.el); for (let i = 0; i < v.length; i++) rnWrite(A, at + 2 + i * es, t.el, v[i], path); return; }
    case 'rec': for (const [k, ft, o] of rnFields(t)) {
      const fv = v[k]; if (typeof fv === 'number' && ft.k === 'num') { A[at + o] = fv; continue; }
      if (ft.k !== 'opt' && fv == null) throw new Error(`${path}.${k} is missing`); rnWrite(A, at + o, ft, fv, path + '.' + k);
    } return;
    case 'opt': if (v == null) { A[at] = 0; return; } A[at] = 1; rnWrite(A, at + 1, t.t, v, path); return;
  }
  throw new Error('internal: write ' + t.k);
}
function rnRead(A, at, t, into) {
  switch (t.k) {
    case 'num': return A[at];
    case 'enum': return t.vals[A[at]];
    case 'arr': { const es = tsize(t.el), o = Array.isArray(into) && into.length === t.n ? into : new Array(t.n); for (let i = 0; i < t.n; i++) o[i] = t.el.k === 'num' ? A[at + i] : rnRead(A, at + i * es, t.el, o[i]); return o; }
    case 'list': { const n = A[at], es = tsize(t.el), o = Array.isArray(into) && into.length === n ? into : new Array(n); for (let i = 0; i < n; i++) o[i] = t.el.k === 'num' ? A[at + 1 + i] : rnRead(A, at + 1 + i * es, t.el, o[i]); return o; }
    case 'ring': { const n = A[at], h = A[at + 1], es = tsize(t.el), o = []; for (let i = 0; i < n; i++) o.push(rnRead(A, at + 2 + ((h + i) % t.cap) * es, t.el)); return o; }
    case 'rec': { const o = into && typeof into === 'object' && !Array.isArray(into) ? into : {}; for (const [k, ft, off] of rnFields(t)) o[k] = rnRead(A, at + off, ft, o[k]); return o; }
    case 'opt': return A[at] ? rnRead(A, at + 1, t.t, into) : null;
  }
  throw new Error('internal: read ' + t.k);
}
// A formula's memory: the JavaScript object the simulator keeps (so its code can still read and adjust it)
// and the arena, kept in step. Ring lists live only in the arena; `fresh` says the object is new (reset).
function rnStateIn(A, f, st, fresh) {
  for (const s of f.state) {
    if (s.ring) { if (fresh) A[s.flag] = 0; continue; }
    const v = st[s.name];
    if (v == null || !s.t) { A[s.flag] = 0; continue; }
    A[s.flag] = 1; rnWrite(A, s.addr, s.t, v, 'st.' + s.name);
  }
}
function rnStateOut(A, f, st) {
  for (const s of f.state) {
    if (s.ring || !s.t) continue;
    if (A[s.flag]) st[s.name] = rnRead(A, s.addr, s.t, st[s.name]); else delete st[s.name];
  }
}

/* ───────── the program image: what the companion computer sends to the drone ───────── */
// Little-endian 32-bit words: magic, version, arena size, constants' size, code length, formulas, self-tests;
// the constants (floats); the code; per formula its name (32 bytes), entry, end, step limit, its inputs
// (address, size), its result (address, size) and its memory fields (flag, address, size, name in 16 bytes);
// then the self-tests; a CRC-32 of everything before it.
// A self-test is (formula, input regions, output regions), a region being (address, length, floats…) and each
// list ending with (0, 0): the drone loads the inputs, runs the formula and must get the outputs.
const rnFieldSize = t => t ? tsize(t) : 0;
function rnStateBlock(f) {
  let lo = Infinity, hi = -Infinity, layout = '';
  for (const st of f.state) {
    lo = Math.min(lo, st.flag); hi = Math.max(hi, st.flag + 1);
    if (st.t) { lo = Math.min(lo, st.addr); hi = Math.max(hi, st.addr + rnFieldSize(st.t)); }
    layout += `${st.name}:${st.flag - 0}:${st.t ? st.addr : -1}:${rnFieldSize(st.t)};`;
  }
  let h = 0x811c9dc5; for (let i = 0; i < layout.length; i++) { h ^= layout.charCodeAt(i); h = Math.imul(h, 0x01000193) >>> 0; }
  const first = f.state.reduce((a, b) => (a.flag < b.flag ? a : b));
  return { flag: first.flag, addr: lo, size: hi - lo, name: 'st#' + h.toString(16).padStart(8, '0') };
}
function rnImage(P, opts = {}) {
  const keys = opts.keys || Object.keys(P.fns), tests = opts.tests || [];
  const w = [RN_MAGIC, RN_VERSION, P.arenaSize, P.constEnd, P.code.length, keys.length, tests.length];
  const words = [], floatAt = new Set(), bytes = [];      // bytes: [word index, Uint8Array of 32 or 16 bytes]
  const push = v => words.push(v | 0), pushF = v => { floatAt.add(words.length); words.push(v); };
  const name = (str, n) => { const b = new Uint8Array(n); b.set(new TextEncoder().encode(str).slice(0, n - 1)); bytes.push([words.length, b]); for (let i = 0; i < n / 4; i++) words.push(0); };
  w.forEach(push);
  for (let i = 0; i < P.constEnd; i++) pushF(P.constData[i]);
  for (let i = 0; i < P.code.length; i++) push(P.code[i]);
  for (const k of keys) {
    const f = P.fns[k];
    name(k, 32); push(f.entry); push(f.end); push(f.maxSteps);
    push(f.args.length); for (const a of f.args) { push(a.state ? -1 : a.addr); push(a.state ? 0 : tsize(a.t)); }
    push(f.ret.addr); push(tsize(f.ret.t));
    // opts.packState: a formula with more memory fields than that (the runner's RN_STATE_MAX) gets one field instead,
    // the whole block (flags and values, side by side: rnLink), named after its layout, so a program with the same
    // layout takes it over whole and one with another starts afresh.
    const pack = opts.packState && f.state.length > opts.packState ? rnStateBlock(f) : null;
    if (pack) { push(1); push(pack.flag); push(pack.addr); push(pack.size); name(pack.name, 16); }
    else { push(f.state.length); for (const st of f.state) { push(st.flag); push(st.t ? st.addr : -1); push(rnFieldSize(st.t)); name(st.name, 16); } }
  }
  for (const t of tests) {
    push(keys.indexOf(t.key));
    for (const part of [t.ins, t.outs]) { for (const [a, vals] of part) if (vals.length) { push(a); push(vals.length); for (const v of vals) pushF(v); } push(0); push(0); }   // (a length of 0 ends the list: an empty input, a panel with no controls, is left out)
  }
  const buf = new ArrayBuffer((words.length + 1) * 4), dv = new DataView(buf);
  words.forEach((v, i) => floatAt.has(i) ? dv.setFloat32(i * 4, v, true) : dv.setInt32(i * 4, v, true));
  for (const [i, b] of bytes) new Uint8Array(buf, i * 4, b.length).set(b);
  dv.setUint32(words.length * 4, rnCrc32(new Uint8Array(buf, 0, words.length * 4)), true);
  return new Uint8Array(buf);
}
// Self-tests for a program: each sample { key, args } (the formula's arguments as the simulator passes them,
// memory objects included, and for ring fields the ring's contents under the field's name) is run on this
// program with the JavaScript runner, which gives the expected outputs.
// maxFloats: leave out tests bigger than this (a program sent over a serial link to a small board).
function rnMakeTests(P, samples, maxFloats = Infinity) {
  const A = rnArena(P), tests = [];
  const snap = (a, n) => Array.from(A.subarray(a, a + n));
  for (const s of samples) {
    const f = P.fns[s.key]; if (!f) continue;
    A.fill(0, P.constEnd);
    try {
      f.args.forEach((a, i) => {
        if (a.state) { rnStateIn(A, f, s.args[i] || {}, true); for (const st of f.state) if (st.ring && s.args[i] && s.args[i][st.name]) { A[st.flag] = 1; rnWrite(A, st.addr, st.t, s.args[i][st.name], st.name); } }
        else rnWrite(A, a.addr, a.t, s.args[i], a.name);
      });
    } catch (e) { continue; }                             // the sample doesn't fit this program's inputs
    const ins = [];
    for (const a of f.args) if (!a.state) ins.push([a.addr, snap(a.addr, tsize(a.t))]);
    for (const st of f.state) { ins.push([st.flag, snap(st.flag, 1)]); if (st.t) ins.push([st.addr, snap(st.addr, tsize(st.t))]); }
    try { rnRun(P, A, s.key); } catch (e) { continue; }
    const outs = [[f.ret.addr, snap(f.ret.addr, tsize(f.ret.t))]];
    for (const st of f.state) { outs.push([st.flag, snap(st.flag, 1)]); if (st.t) outs.push([st.addr, snap(st.addr, tsize(st.t))]); }
    if (ins.concat(outs).reduce((n, r) => n + 2 + r[1].length, 0) > maxFloats) continue;
    tests.push({ key: s.key, ins, outs });
  }
  return tests;
}
let RN_CRC_T = null;
function rnCrc32(b) {
  if (!RN_CRC_T) { RN_CRC_T = new Uint32Array(256); for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; RN_CRC_T[n] = c >>> 0; } }
  let c = 0xFFFFFFFF; for (let i = 0; i < b.length; i++) c = RN_CRC_T[(c ^ b[i]) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0;
}

if (typeof module !== 'undefined') module.exports = { rnStateBlock, rnImage, rnMakeTests, rnFieldSize, rnCrc32, rnRun, rnVerify, rnArena, rnWrite, rnRead, rnFields, rnStateIn, rnStateOut, RnTrap };
