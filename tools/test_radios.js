// A radio's room and delay are its definition's, in code (defaults/types/radios/, run by js/link.js). Here: LiftLab's own give the
// figures that were written into the page before, and those the link program reckons with by itself (runner/link/dfb_link.c path_of);
// one of your own goes the same way, one of a carrier on at a time, its room told to the link program in a line older ones pass over.
//   node tools/test_radios.js
'use strict';
const fs = require('fs'), os = require('os'), path = require('path'), vm = require('vm'), assert = require('assert/strict'), { execFileSync } = require('child_process');
const said = [], store = new Map(), ctx = vm.createContext({ console, Map, Set, WeakMap, S: { t: 0 }, window: {}, liftlabConsole: { write: (tone, who, m) => said.push(who + ' ' + m) }, localStorage: { getItem: k => store.get(k) ?? null, setItem: (k, v) => store.set(k, v) },
  cfg: { comps: [] }, save() {}, instPref: (k, d) => d, C: { links: null, ground: { kind: 'mac' }, boards: [] }, computers: () => ctx.C });
for (const f of ['math', 'defaults-data', 'types', 'rn-ops', 'rn-parse', 'rn-compile', 'rn-vm', 'rt-program', 'motor-models', 'link']) vm.runInContext(fs.readFileSync(path.join(__dirname, '..', 'js', f + '.js'), 'utf8'), ctx, { filename: f });
vm.runInContext('let undoKey = null; this.L = { TYPES, TYPES_SHIPPED, LINK_KINDS, LINK_CARRIERS, LINKS_DEFAULT, linkRoom, linkLate, linkOwnRoom, linkBothWays, fixLinks, groundLinks, linksOn, linksAll, linkOf, linkSet, linkMove, linkUse, linksText, linksTunnel, typeErrors, typeLibrarySave, typeLibraryRemove, typesUsedBy };', ctx);
const L = ctx.L, copy = o => JSON.parse(JSON.stringify(o)), eq = (a, b, why) => assert.deepEqual(copy(a), b, why), same = (a, b, why) => assert.ok(Math.abs(a - b) <= 2e-6 * Math.max(1, Math.abs(b)), `${why}: ${a}, not ${b}`), radios = () => vm.runInContext('TYPES.radios', ctx);

// every setting of every radio: the page's law before, the link program's own
const LAW = {   // [bytes a second], [s]
  wifi: () => [400e3, 0.004], mqtt: () => [100e3, 0.015], espnow: l => [l.lr ? 12e3 : 40e3, 0.004], ble: () => [12e3, 0.015], nrf24: l => [l.kbps === 250 ? 3e3 : l.kbps === 1000 ? 8e3 : 12e3, 0.003],
  elrs: l => [Math.max(15, 3.5 * Math.min(l.rate / l.ratio, l.rate / 2)), 1 / l.rate], serial: l => [0.085 * l.baud / (l.half === 1 ? 2 : 1), 0.002],
};
const all = L.fixLinks().flatMap(l => L.LINK_KINDS[l.kind].settings.reduce((list, s) => list.flatMap(x => s.options.map(([v]) => ({ ...x, [s.key]: v }))), [{ ...copy(l), on: true }]));
assert.ok(all.length > 100, 'every setting: ' + all.length);
for (const l of all) {
  const [room, late] = LAW[l.kind](l), what = JSON.stringify(l); same(L.linkRoom(l), room, 'room ' + what); same(L.linkOwnRoom(l), room, 'own room ' + what);
  for (const n of [0, 60, 300, 4000]) same(L.linkLate(l, n), late + n / room, `${n} bytes, ` + what); assert.equal(L.linkBothWays(l), !(l.kind === 'serial' && l.half > 1), what);
}
const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'radios-')), exe = path.join(dir, 'cfg'), at = path.join(__dirname, '..', 'runner', 'link');
execFileSync(process.env.CC || 'cc', ['-std=gnu11', '-O1', '-Wall', '-Wextra', '-Wno-format-nonliteral', '-Wno-unused-function', '-I..', '-o', exe, 'test_link_cfg.c', 'dlink.c', 'pframe.c', 'nrf24.c', 'mqtt_min.c', '../pi/serial_baud.c', '-lm', '-lpthread'], { cwd: at, stdio: ['ignore', 'inherit', 'inherit'] });
const reckons = text => execFileSync(exe, { input: text }).toString().trim().split('\n').map(x => { const [k, up, down] = x.split(' '); return x[0] === '!' ? x : { k, up: +up, down: +down }; });
const text = list => { ctx.C.links = list; return L.linksText('ground'); };
// (its power and channel change nothing here: each once)
for (const l of all.filter(l => (l.power ?? 100) === 100 && (l.channel ?? 1) === 1)) { const t = text([l]), [r] = reckons(t); assert.equal(r.k, l.kind, t + JSON.stringify(r)); same(r.up, L.linkRoom(l), t); same(r.down, L.linkRoom(l), t); assert.ok(!t.includes('#room'), 'nothing more to say: ' + t); }

// the list: LiftLab's, in the design's order, each setting one that exists
assert.equal(JSON.stringify(L.fixLinks()), JSON.stringify(L.LINKS_DEFAULT), 'as LiftLab ships them, key for key');
const odd = L.fixLinks([{ kind: 'serial', on: true, baud: 57600, half: 7, port: '../x' }, { kind: 'gone', on: true }, { kind: 'wifi', on: false, room: 2e5, late: 9 }]);
eq(odd.map(l => l.kind).slice(0, 2), ['serial', 'wifi']); assert.equal(odd.length, 7); assert.equal(odd[0].baud, 57600); assert.equal(odd[0].half, 0); assert.equal(odd[0].port, '/dev/ttyUSB1'); assert.equal(odd[1].room, 2e5, 'a figure you measured'); assert.equal(odd[1].late, undefined, 'one that can\'t be: its type\'s');
same(L.linkRoom(odd[1]), 2e5, 'your Wi-Fi'); same(L.linkLate(odd[1], 200), 0.005, 'your Wi-Fi');
{ const t = text([{ ...odd[1], on: true }, odd[0]]); assert.match(t, /\n#room=wifi,200000\n$/); eq(reckons(t).map(r => [r.k, r.up, r.down]), [['wifi', 2e5, 2e5], ['serial', 4896, 4896]], t); }

// one of your own: a slow laser on the serial line, with a frame round every 32 bytes
const laser = { ...copy(radios().serial), id: 'laser', label: 'Laser', params: { baud: 38400, half: 0, late: 0.01, gap: 0.004 }, fields: [...copy(radios().serial.fields), { id: 'gap', label: 'Gap', path: ['gap'], min: 0, max: 0.05, step: 0.001, u: 'ms', k: 1000, dp: 0 }],
  model: 'function model(p, params) {\n  const frames = Math.ceil(p.bytes / 32), byte = 10 / params.baud;\n  return { room: 32 / (34 * byte + params.gap), late: params.late + frames * (34 * byte + params.gap) };\n}' };
eq(L.typeErrors('radio', laser), []);
for (const [change, why] of [[{ carrier: 'pigeon' }, /^carrier/], [{ params: { half: 0 } }, /params\.baud/], [{ ends: ['one'] }, /^ends/], [{ params: { ...laser.params, port: 1 } }, /a port of its own/], [{ model: 'function model(p, params) { return { room: 1 }; }' }, /^model/], [{ model: 'function model(p, params) { return { room: 1, late: params.nope }; }' }, /^model: line 1/]])
  assert.match(L.typeErrors('radio', { ...laser, ...change }).join('\n'), why, JSON.stringify(change));
ctx.C.links = null; const before = JSON.stringify(L.groundLinks()); assert.equal(L.typeLibrarySave('radios', laser).ok ?? true, true); assert.ok(radios().laser, 'in the library');
assert.equal(JSON.stringify(L.groundLinks()), before, 'the design is as it was'); eq(L.linksAll().map(l => l.kind).at(-1), 'laser', 'there to be chosen'); assert.equal(L.linksAll().at(-1).on, false);
assert.equal(L.typesUsedBy(ctx.C, [], null)?.radios?.laser, undefined, 'a design that has not used it leaves it');
L.linkSet('serial', { on: true }); L.linkSet('laser', { on: true }); eq(L.linksOn(ctx.C).map(l => l.kind), ['wifi', 'laser'], 'one of a carrier at a time'); assert.equal(L.linkOf('serial').kind, 'laser'); assert.ok(L.linksTunnel());
assert.ok(copy(L.typesUsedBy(ctx.C, [], null)).radios.laser, 'the design carries it');
const mine = L.linkOf('serial'), room = 32 / (340 / 38400 + 0.004); same(L.linkRoom(mine), room, 'its room'); same(L.linkLate(mine, 60), 0.01 + 2 * (340 / 38400 + 0.004), 'its delay');
{ const t = L.linksText('port'); assert.equal(t, `bind=liftlab\nlink=wifi\nlink=serial,/dev/ttyUSB1,baud=38400,half=0\n#room=serial,${Math.round(room)}\n`); eq(reckons(t).map(r => [r.k, r.up]), [['wifi', 4e5], ['serial', Math.round(room)]]); }
L.linkSet('laser', { gap: 0.02 }); same(L.linkRoom(L.linkOf('serial')), 32 / (340 / 38400 + 0.02), 'a setting of its own'); L.linkMove('laser', -1);
L.linkSet('serial', { on: true }); eq(L.linksOn(ctx.C).map(l => l.kind), ['wifi', 'serial'], 'and back'); assert.equal(L.linkOf('serial').kind, 'serial');
L.linkUse('serial', 'laser'); { const on = L.linksOn(ctx.C); eq(on.map(l => l.kind), ['wifi', 'laser'], 'its type edited into one of yours: the link has it'); assert.equal(on[1].baud, 115200, 'set as it was'); }
L.typeLibraryRemove('radios', 'laser'); ctx.C.links = L.fixLinks(ctx.C.links); eq(L.linksOn(ctx.C).map(l => l.kind), ['wifi'], 'gone with its type'); assert.equal(ctx.C.links.length, 7);

// code that fails as it runs carries nothing, and says so once
const bad = { ...laser, id: 'bad', label: 'Bad', model: 'function model(p, params) {\n  return { room: 1000, late: p.bytes / (params.half - params.half) };\n}' }; L.typeLibrarySave('radios', bad);
for (let i = 0; i < 5; i++) { assert.equal(L.linkRoom({ kind: 'bad' }), 0); assert.equal(L.linkLate({ kind: 'bad' }, 60), Infinity); } assert.equal(said.length, 1, said.join()); assert.match(said[0], /^Radio Bad: it gave late/);
// the link program's own reading: a room for a link it hasn't got, or none at all, is passed over
eq(reckons('bind=x\n#room=ble,5\n#room=serial,0\n#room=serial\n#room=\nlink=serial,/dev/ttyUSB0\n').map(r => [r.k, r.up]), [['serial', 9792]]); assert.match(reckons('bind=x\nlink=serial,/dev/ttyUSB0,room=5\n')[0], /no such setting/);
fs.rmSync(dir, { recursive: true });
console.log(`radios: ${all.length} settings as before and as the link program has them, one of your own, one of a carrier at a time, code that fails`);
