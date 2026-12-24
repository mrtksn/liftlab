'use strict';
// What is around the drone, for its own decisions: runner/nav/near_core.c, the same C the Pi runs, for the simulated Pi
// (software.js piStep), the bench (fc-bench.js) and the 3D view (live-map.js). It takes the base's lines as the Pi does
// (`map`, `body`, `goal`, `off`: near_core.h) and gives the program's s.near.
let nearModule = null;
class NearMap {
  constructor() {
    nearModule ||= new WebAssembly.Module(Uint8Array.from(atob(NEAR_WASM_B64), c => c.charCodeAt(0)));
    this.w = new WebAssembly.Instance(nearModule, {}).exports; this.w.init(); this.show = null; this.have = false;
  }
  // A line, with or without its `space `: true when it was one of these and right
  line(s, t) {
    s = s.replace(/^space /, ''); const w = this.w; if (s.length > w.txt_cap() - 1) return false;
    const b = new Uint8Array(w.memory.buffer, w.txt_ptr(), s.length + 1); for (let i = 0; i < s.length; i++) b[i] = s.charCodeAt(i); b[s.length] = 0;
    const ok = w.line(t) === 1; if (ok && s.startsWith('body ')) this.show = s.split(' ').slice(3, 7).map(Number); if (ok && s.startsWith('map ')) this.have = true; if (ok && s === 'off') this.have = false;
    return ok;
  }
  // The program's s.near at t, from what it showed last (its `body` line says which values are its place and heading); null: nothing
  step(show, t) {
    const w = this.show; if (!w || !this.have || w.some(i => !Number.isFinite(show[i]))) return null;
    return this.at(show[w[0]], show[w[1]], show[w[2]], -show[w[3]] * Math.PI / 180, t);
  }
  at(x, y, z, yaw, t) { return this.w.step(x, y, z, Math.cos(yaw), Math.sin(yaw), t) ? new Float32Array(this.w.memory.buffer, this.w.out_ptr(), 42).slice() : null; }
  // The slice at its height, as it flies by it: { ox, oy, cell, flat (48 × 48: 0 unseen, 1 free, 2 solid, 3 likely free), to: the way's next point }
  slice() { const w = this.w; return { ox: w.at(0), oy: w.at(1), cell: w.at(2), flat: new Uint8Array(w.memory.buffer, w.flat_ptr(), 48 * 48).slice(), to: [w.at(3), w.at(4)] }; }
}
const NEAR = { free: 1, solid: 17, nearest: 33, nf: 34, nl: 35, body: 36, way: 37, f: 38, l: 39, left: 40, look: 41, n: 48, dirs: 16 };   // (where each is in what step() gives; age is 0)
if (typeof module !== 'undefined') module.exports = { NearMap, NEAR };
