#!/usr/bin/env node
'use strict';
// Compare with the drone reads files down the link: "fget NAME" (size, CRC-32), then "fget NAME OFF N", answered with up to
// three pieces in one reply, apart by spaces, as dfb_pi's file_tx_pieces makes them (runner/fc/file_rx.h). Here a Pi
// that answers so, losing some answers, and the file has to come down whole.
const assert = require('assert'), fs = require('fs'), vm = require('vm');
const said = [];
const ctx = vm.createContext({ console, setTimeout: f => setImmediate(f), Math, Date, TextDecoder, Uint8Array, DataView, atob: s => Buffer.from(s, 'base64').toString('binary'),
  $: () => null, DL: {}, dlTakes: () => 0, cardMsgN: () => said.length, cardMsgs: n0 => said.slice(n0), dcRender: () => {} });
for (const f of ['js/rn-vm.js', 'js/drone-compare.js']) vm.runInContext(fs.readFileSync(f, 'utf8'), ctx, { filename: f });
const file = Buffer.from(Array.from({ length: 1460 }, (_, i) => (i * 37 + 11) & 255));
let t = 0, asks = 0;
ctx.dlNow = () => (t += 0.01);
ctx.cardTextOut = line => {
  const m = /^fget (\S+)(?: (\d+) (\d+))?$/.exec(line); assert(m, line);
  if (m[2] == null) { said.push(`fget ${m[1]}: ${file.length} ${(vm.runInContext('rnCrc32', ctx)(file) >>> 0).toString(16).padStart(8, '0')}`); return ''; }
  if (++asks % 4 === 0) return '';   // (an answer lost)
  const out = []; for (let k = 0, o = +m[2]; k < +m[3] && o < file.length; k++, o += 33) out.push(`fg:${o}:${file.subarray(o, o + 33).toString('base64')}`);
  said.push(out.join(' ')); return '';
};
(async () => {
  const head = await vm.runInContext('dcHead', ctx)('esp32.txt');
  assert.strictEqual(head.size, file.length);
  const got = await vm.runInContext('dcFile', ctx)('esp32.txt', head, null);
  assert.deepStrictEqual(Buffer.from(got), file);
  console.log(`Compare: a ${file.length}-byte file down in pieces of three an answer, some lost: whole (${asks} asks)`);
})().catch(e => { console.error(e); process.exit(1); });
