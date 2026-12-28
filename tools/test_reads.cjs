'use strict';
// Loaded into each Node test by tools/test.py: the files it reads go into the file TEST_READS names, one a line, so the
// runner knows when the test has to run again.
const out = process.env.TEST_READS;
if (out) {
  const fs = require('fs'), path = require('path'), Module = require('module'), seen = new Set(), append = fs.appendFileSync;
  const note = f => { if (typeof f === 'string' || f instanceof URL) seen.add(path.resolve(f instanceof URL ? f.pathname : f)); };
  for (const k of ['readFileSync', 'openSync', 'readFile', 'existsSync', 'createReadStream']) { const was = fs[k]; fs[k] = function (f, ...a) { note(f); return was.call(this, f, ...a); }; }
  const p = fs.promises.readFile; fs.promises.readFile = function (f, ...a) { note(f); return p.call(this, f, ...a); };
  const dir = fs.readdirSync; fs.readdirSync = function (d, ...a) { const r = dir.call(this, d, ...a); for (const e of r) if (typeof e === 'string') note(path.join(String(d), e)); return r; };
  const load = Module._resolveFilename; Module._resolveFilename = function (...a) { const r = load.apply(this, a); if (path.isAbsolute(r)) seen.add(r); return r; };
  global.TEST_READS_LESS = as => { const all = [...seen]; seen.clear(); for (const f of all) { const g = as(f); if (g) seen.add(g); } };   // (headless.js: what doesn't count)
  if (process.argv[1]) seen.add(path.resolve(process.argv[1]));
  process.on('exit', () => { try { append(out, [...seen].join('\n') + '\n'); } catch (e) { /* (its folder is gone: nothing to remember) */ } });
}
