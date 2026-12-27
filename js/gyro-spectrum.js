'use strict';
// What shakes the gyro, and what the program's filters leave of it (the Tuning tab's Filters: program-tuning.js). The
// program records the raw gyro (log lines "samples gyro": rt-program.js rtSamples); this puts the lines together, works
// out how strong each frequency is, finds the motors' shaking in it, and says what the filters (the panel's knobs with a
// "filter": RT_FILTERS) do to each frequency and how late they make the answer. No page in here: tools/test_gyro_spectrum.js.
const GyroSpectrum = (() => {
  // A recording, as its lines come in: { rate, parts: Map(first sample's number → [x, y, z, …]), n (samples), last }
  // Returns rec with the line in it, or a new one when the line starts another recording.
  function add(rec, line, now = 0) {
    if (!rec || line.first <= rec.last || now - rec.t > 1.5 || line.rate !== rec.rate) rec = { rate: line.rate, parts: new Map(), n: 0, last: -1, t: now };
    rec.parts.set(line.first, line.values); rec.n += line.values.length / 3; rec.last = line.first; rec.t = now;
    return rec;
  }
  // Its stretches without a gap (a lost line breaks it): [[x…], [y…], [z…]] each
  function runs(rec) {
    const out = []; let cur = null, next = -1;
    for (const first of [...rec.parts.keys()].sort((a, b) => a - b)) {
      const v = rec.parts.get(first);
      if (first !== next) out.push(cur = [[], [], []]);
      for (let i = 0; i + 2 < v.length; i += 3) for (let k = 0; k < 3; k++) cur[k].push(v[i + k]);
      next = first + v.length / 3;
    }
    return out;
  }
  // In place, n a power of two
  function fft(re, im) {
    const n = re.length;
    for (let i = 1, j = 0; i < n; i++) {
      let b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b;
      if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; }
    }
    for (let len = 2; len <= n; len <<= 1) {
      const a = -2 * Math.PI / len;
      for (let i = 0; i < n; i += len) for (let k = 0; k < len / 2; k++) {
        const c = Math.cos(a * k), s = Math.sin(a * k), p = i + k, q = p + len / 2, tr = re[q] * c - im[q] * s, ti = re[q] * s + im[q] * c;
        re[q] = re[p] - tr; im[q] = im[p] - ti; re[p] += tr; im[p] += ti;
      }
    }
  }
  // How strong each frequency is: { hz: [], size: [] }, the three axes together, the size of the swing in °/s (a steady
  // shake of 5 °/s reads 5). Pieces of 512 samples (256 when lost lines leave none that long), half over each other,
  // averaged. null: too little of it came.
  function spectrum(rec) {
    const rs = runs(rec);
    for (const n of [512, 256]) {
      const win = Float64Array.from({ length: n }, (_, i) => 0.5 - 0.5 * Math.cos(2 * Math.PI * i / n)), sum = win.reduce((a, b) => a + b, 0), pow = new Float64Array(n / 2);
      let m = 0;
      for (const r of rs) for (let at = 0; at + n <= r[0].length; at += n / 2) {
        for (const x of r) {
          let mean = 0; for (let i = 0; i < n; i++) mean += x[at + i] / n;
          const re = new Float64Array(n), im = new Float64Array(n); for (let i = 0; i < n; i++) re[i] = (x[at + i] - mean) * win[i];
          fft(re, im);
          for (let i = 0; i < n / 2; i++) pow[i] += (2 / sum) ** 2 * (re[i] ** 2 + im[i] ** 2);
        }
        m++;
      }
      if (m) return { hz: Array.from(pow, (_, i) => i * rec.rate / n), size: Array.from(pow, p => Math.sqrt(p / m) * 180 / Math.PI), pieces: m };
    }
    return null;
  }
  // Where a frequency shows in samples taken `rate` times a second: one over half of that folds down
  const fold = (hz, rate) => { const f = hz % rate; return f > rate / 2 ? rate - f : f; };
  // Marks [{ name, hz }] over a spectrum, those of one name that stand close together as one: [{ name, from, to, folded, all }],
  // from the lowest
  function brackets(marks, rate, close = 25) {
    const out = []; for (const m of marks.map(m => ({ ...m, at: fold(m.hz, rate), folded: m.hz > rate / 2 })).sort((a, b) => a.at - b.at)) {
      const b = out.findLast(b => b.name === m.name && b.folded === m.folded && m.at - b.to <= close);
      if (b) { b.to = m.at; b.all.push(m); } else out.push({ name: m.name, from: m.at, to: m.at, folded: m.folded, all: [m] });
    }
    return out;
  }
  // The strongest shaking from 50 Hz up, when it stands out (over 4 times what is usual there) and is enough to matter (2 °/s):
  // { hz, size, wide: a notch's width that covers it }, or null
  function peak(S) {
    const at = S.hz.map((f, i) => i).filter(i => S.hz[i] >= 50); if (at.length < 8) return null;
    const usual = at.map(i => S.size[i]).sort((a, b) => a - b)[at.length >> 1], top = at.reduce((a, b) => S.size[b] > S.size[a] ? b : a);
    if (!(S.size[top] > Math.max(2, 4 * usual))) return null;
    // (as wide as it stays over a third of its height: the motors don't all spin alike)
    let a = top, b = top; while (a > at[0] && S.size[a - 1] > S.size[top] / 3) a--; while (b < S.size.length - 1 && S.size[b + 1] > S.size[top] / 3) b++;
    let w = 0, f = 0; for (let i = a; i <= b; i++) { const p = S.size[i] ** 2; w += p; f += p * S.hz[i]; }
    return { hz: Math.round(f / w), size: S.size[top], wide: Math.round(Math.max(30, 2 * (S.hz[b] - S.hz[a]) + 15)) };
  }
  // What the filters do to one frequency, as a complex number [re, im]: { notch, width, lowpass, lowpass2 } as set, and
  // dterm when D is asked for. The same arithmetic as the program's (flight-pi.json gyroFilter).
  function response(F, hz, rate, forD) {
    const w = 2 * Math.PI * hz / rate, z = [Math.cos(w), -Math.sin(w)], z2 = [Math.cos(2 * w), -Math.sin(2 * w)];
    const mul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]], div = (a, b) => { const d = b[0] ** 2 + b[1] ** 2; return [(a[0] * b[0] + a[1] * b[1]) / d, (a[1] * b[0] - a[0] * b[1]) / d]; };
    const low = f => { const k = Math.min(1, 2 * Math.PI * Math.max(20, f) / rate); return div([k, 0], [1 - (1 - k) * z[0], -(1 - k) * z[1]]); };
    let H = [1, 0];
    if (F.notch >= 50) {
      const v = 2 * Math.PI * Math.min(F.notch, 0.45 * rate) / rate, al = Math.sin(v) * Math.max(F.width ?? 50, 5) / (2 * F.notch), c = -2 * Math.cos(v);
      H = mul(H, div([1 + c * z[0] + z2[0], c * z[1] + z2[1]], [1 + al + c * z[0] + (1 - al) * z2[0], c * z[1] + (1 - al) * z2[1]]));
    }
    if (F.lowpass != null) H = mul(H, low(F.lowpass));
    if (F.lowpass2 != null) H = mul(mul(H, low(F.lowpass2)), low(F.lowpass2));
    if (forD && F.dterm != null) H = mul(H, low(F.dterm));
    return H;
  }
  const left = (F, hz, rate, forD) => Math.hypot(...response(F, hz, rate, forD));
  // How much later the answer is for it [ms], for a swing of the drone itself (5 Hz)
  const delay = (F, rate, forD) => { const H = response(F, 5, rate, forD); return -Math.atan2(H[1], H[0]) / (2 * Math.PI * 5) * 1000; };
  return { add, runs, spectrum, fold, brackets, peak, response, left, delay };
})();
if (typeof module !== 'undefined') module.exports = GyroSpectrum;
