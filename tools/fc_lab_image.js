#!/usr/bin/env node
// The FC lab's program (js/fc-lab-build.js), built as fc-lab.html builds it: its scripts run in one context, as in
// the page. For runner/test.sh (runner/pi/test_lab.c sends it through dfb_pi to a fake ESP32) and for sending by hand.
//   node tools/fc_lab_image.js --out lab.rnp [--edit attitudeControl=my.js …] [--att '{"kR":[90,90,40]}']
'use strict';
const vm = require('vm'), fs = require('fs'), path = require('path');
const args = process.argv.slice(2), opt = n => { const i = args.indexOf(n); return i >= 0 ? args[i + 1] : null; };
const JS = path.join(__dirname, '..', 'js');
const ctx = vm.createContext({ console, Math, Float32Array, Float64Array, Int32Array, Uint32Array, Uint8Array, ArrayBuffer, DataView, TextEncoder,
                               Array, Object, Number, JSON, Map, Set, Error, structuredClone, performance: { now: () => 0 } });
for (const f of ['math.js', 'laws.js', 'rn-parse.js', 'rn-ops.js', 'rn-compile.js', 'rn-sigs.js', 'rn-vm.js', 'fc-lab-build.js'])
  vm.runInContext(fs.readFileSync(path.join(JS, f), 'utf8') + '\n;', ctx, { filename: f });
const edits = {};
args.forEach((a, i) => { if (a === '--edit') { const [k, f] = args[i + 1].split('='); edits[k] = fs.readFileSync(f, 'utf8'); } });
ctx.edits = edits; ctx.att = opt('--att') ? JSON.parse(opt('--att')) : null;
const r = vm.runInContext('fcLabBuild(edits, att)', ctx);
if (r.errors) { for (const [k, e] of Object.entries(r.errors)) console.error(`${k}: ${e}`); process.exit(1); }
const out = opt('--out') || 'lab.rnp';
fs.writeFileSync(out, Buffer.from(r.img));
console.log(`${out}: ${r.bytes} bytes, ${r.formulas} formulas${Object.keys(edits).length ? ', edited: ' + Object.keys(edits).join(', ') : ''}${ctx.att ? ', attitude gains ' + JSON.stringify(ctx.att) : ''}`);
