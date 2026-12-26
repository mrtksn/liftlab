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
// The settings: what a robot's board says in two lines, now and after a reboot, beside the design's lines
{
  const c2 = vm.createContext({ console, atob, window: { addEventListener() {} }, LAWS: {}, RN_TASK_FORMULAS: {}, Map, Set, $: () => null });
  for (const f of ['math', 'defaults-data', 'types', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'board-hardware', 'motor-models', 'power-models', 'motor-drivers', 'motor-wiring', 'hardware', 'driver-presets', 'boards', 'link', 'part-geometry', 'designs', 'software', 'board-pinouts', 'drone-compare']) vm.runInContext(fs.readFileSync('js/' + f + '.js', 'utf8'), c2, { filename: f });
  const run = s => vm.runInContext(s, c2), plain = x => JSON.parse(JSON.stringify(x));
  run(`var D = { boards: [{ id: 1, kind: 'esp32', name: 'FC', tasks: ['core'] }], wiring: { parts: {}, boards: {} } }, cfg = { computers: D, comps: [{ id: 1, type: 'joint', name: 'Pan', pos: [0, 0, 0] }] };
    var joints = () => cfg.comps.filter(c => c.type === 'joint'); editWiring = f => f(D.wiring);`);
  const rows = text => run(`dcSettingRows(dcDesignSettings(), dcParseShow(${JSON.stringify(text)}).now)`).filter(r => /^(drive|enc_|servo|can$)/.test(r.key)).map(r => [r.key, r.state]);
  assert.deepStrictEqual(plain(rows('servos=16 motors= servo_center=1500 servo_us_per_rad=636.62')), [['servos', 'same'], ['servo_center', 'same'], ['servo_us_per_rad', 'same']], 'a board without them, a design that needs none: nothing to say');
  assert.deepStrictEqual(plain(rows('drives= enc_counts= servo_stop=0 servo_bus=-1 can=-1')).filter(r => r[1] !== 'same').map(r => r[0]), ['servos', 'servo_center', 'servo_us_per_rad'], 'a board that has them, all clear');
  // a robot: two gear motors, one with an encoder, and one on a bus; its board has other pins, and a new speed after a reboot
  run(`cfg.comps.push({ id: 2, type: 'joint', mtype: 'gearmotor', name: 'L', pos: [0, 0, 0], counts: 1440 }, { id: 3, type: 'joint', mtype: 'gearmotor', name: 'R', pos: [0, 0, 0] }, { id: 4, type: 'joint', mtype: 'sts3215', busId: 1, name: 'Hip', pos: [0, 0, 0] }); D.wiring.parts[3] = { driver: 'tb6612' };`);
  const line = 'drives=1,3,4 drive_a=25,26,-1 drive_b=27,14,-1 drive_c=-1,4,-1 drive_lo=-1,-1,-3.1416 drive_hi=1,1,3.1416 drive_stop=0,0,1 drive_brake=3,3,3 enc_a=34 enc_b=35 enc_counts=1440 servo_stop=0 servo_bus=32,33,-1,500000 can=-1';
  const show = 'servos=16 motors=\n' + line + '\nafter a reboot: servos=16 motors=\nafter a reboot: ' + line.replace('500000', '1000000');
  const P = run(`dcParseShow(${JSON.stringify(show)})`); assert.strictEqual(P.next.get('servo_bus'), '32,33,-1,1000000'); assert.strictEqual(P.next.get('servos'), '16'); assert.strictEqual(P.now.get('servo_bus'), '32,33,-1,500000');
  assert.deepStrictEqual(plain(rows(show)).filter(r => r[1] === 'differ').map(r => r[0]).sort(), ['drive_a', 'drive_b', 'drive_c', 'servo_bus']);
  run(`DC.res = { show: dcParseShow(${JSON.stringify(show)}), settings: [] }`);
  assert.strictEqual(run(`dcTake(dcSettingRows(dcDesignSettings(), DC.res.show.now).filter(r => r.take))`), '');
  assert.deepStrictEqual(plain(rows(show)).filter(r => r[1] === 'differ'), [], 'taken: the design has them now'); assert.deepStrictEqual(plain(run('D.wiring.parts')), { 2: { pin: 25, pinB: 27 }, 3: { driver: 'tb6612', pin: 26, pinB: 14, pinC: 4 } });
  assert.match(run(`dcTake([{ key: 'drive_a', label: 'Pins', drone: '1,2' }])`), /the drone has 2 motors on bridges and buses, the design 3/);
  console.log('Compare: a robot\'s motors, encoders and buses, now and after a reboot; taken into the design; an older board has nothing to say of them.');
}
(async () => {
  const head = await vm.runInContext('dcHead', ctx)('esp32.txt');
  assert.strictEqual(head.size, file.length);
  const got = await vm.runInContext('dcFile', ctx)('esp32.txt', head, null);
  assert.deepStrictEqual(Buffer.from(got), file);
  console.log(`Compare: a ${file.length}-byte file down in pieces of three an answer, some lost: whole (${asks} asks)`);
})().catch(e => { console.error(e); process.exit(1); });
