'use strict';
// Board, sensor and motor types (js/types.js, docs/types.md): every shipped definition is valid and gives the tables the rest of
// LiftLab reads; a layer of one's own is checked, can't take a built-in's id, and is kept in the browser's storage; a
// design carries the types it uses and brings them back; calibrations are checked, offered by parts, and read readings
// as named numbers (js/cal-protocol.js).
const assert = require('node:assert/strict'), fs = require('node:fs'), vm = require('node:vm');
const store = new Map();
const localStorage = { getItem: k => store.has(k) ? store.get(k) : null, setItem: (k, v) => store.set(k, String(v)) };
const load = () => {
  const ctx = vm.createContext({ console, localStorage, Map, Set, ArrayBuffer, Float32Array });
  for (const f of ['defaults-data', 'types', 'cal-protocol']) vm.runInContext(fs.readFileSync('js/' + f + '.js', 'utf8'), ctx, { filename: f + '.js' });
  vm.runInContext('this.T={TYPES_SHIPPED,TYPE_LAYERS,typesTable,typesSetLayer,typeErrors,calErrors,sensorType,motorType,motorTypeId,motorTypeOf,boardType,boardGpio,boardLinux,boardLoopHz,typesUsedBy,typesAddDesign,typeSource,typeLibrarySave,typeLibraryRemove,calReading,calCards,calRegister,CAL_PROCS,get TYPES(){return TYPES}}', ctx);
  return { T: ctx.T, ctx };
};
let { T, ctx } = load();
const copy = o => JSON.parse(JSON.stringify(o));

// the shipped definitions: one file each, listed in the index, all valid
const index = JSON.parse(fs.readFileSync('defaults/types/index.json', 'utf8'));
for (const [k, what] of [['boards', 'board'], ['sensors', 'sensor'], ['motors', 'motor']]) {
  assert.deepEqual(fs.readdirSync('defaults/types/' + k).filter(f => f.endsWith('.json')).map(f => f.slice(0, -5)).sort(), [...index[k]].sort(), k + ': files and index differ');
  for (const id of index[k]) {
    const t = JSON.parse(fs.readFileSync(`defaults/types/${k}/${id}.json`, 'utf8'));
    assert.equal(t.id, id); assert.deepEqual(copy(T.typeErrors(what, t)), [], k + '/' + id);
    assert.deepEqual(copy(T.TYPES_SHIPPED[k][id]), t, k + '/' + id + ': js/defaults-data.js is stale (run tools/stamp_ui_assets.py)');
  }
}
// the tables, from the definitions
const BK = T.typesTable('boardKinds'), EP = T.typesTable('espProfiles'), DP = T.typesTable('deviceProfiles');
assert.deepEqual(copy(Object.keys(BK)), index.boards);
assert.deepEqual(Object.keys(EP).sort(), ['c3', 'esp32', 's3', 's3mini']);
assert.deepEqual([...EP.esp32.i2c], [21, 22]); assert.deepEqual([...EP.esp32.inOnly], [34, 35, 36, 37, 38, 39]); assert.equal(EP.esp32.chipName, 'ESP32');
assert.equal(T.boardLoopHz('c3'), 250); assert.equal(T.boardLoopHz('esp32'), 1000);
assert.deepEqual([...T.boardGpio('pi4')], Array.from({ length: 26 }, (_, i) => i + 2));
assert.deepEqual(copy(T.boardLinux('pizero').uart), { port: '/dev/serial0', tx: 14, rx: 15 });
assert.equal(T.boardLinux('esp32'), null); assert.equal(BK.mac.groundOnly, true);
assert.equal(DP.tof.tof250.addresses[0], 0x52, 'an address range keeps its default first');
assert.equal(DP.imu.custom.addresses.length, 112);
// what parts offer to calibrate
assert.deepEqual(copy(T.sensorType('imu').calibrations), ['imu']); assert.deepEqual(copy(T.sensorType('mag').calibrations), ['compass']);

// a layer of one's own: checked, never a built-in's id, the tables follow it
const mine = { ...copy(T.sensorType('baro')), id: 'bmp388', label: 'BMP388', mass: 0.0005, params: { ...copy(T.sensorType('baro').params), rate: 75, latency: 10, noise: 0.05, drift: 0.005 } };
let r = T.typesSetLayer('library', { sensors: { bmp388: mine, baro: { ...mine, id: 'baro' }, bad: { ...mine, id: 'Bad id', kind: 'humidity' } } });
assert.equal(r.ok, false); assert.equal(r.errors.length, 2);
assert.ok(r.errors.some(e => /built-in/.test(e)) && r.errors.some(e => /id:/.test(e) && /kind:/.test(e)), r.errors.join(' | '));
assert.equal(T.typesTable('sensorKinds').bmp388, 'BMP388'); assert.equal(T.typesTable('sensorMass').bmp388, 0.0005);
assert.equal(T.typesTable('sensorKinds').baro, 'Barometer', 'a built-in stays itself');
assert.equal(T.typesTable('boardKinds'), BK, 'the tables are the same objects, refilled');
T.typesSetLayer('library', {}); assert.equal(T.typesTable('sensorKinds').bmp388, undefined);

// the library: kept in the browser's storage, there again at the next start
assert.equal(T.typeLibrarySave('sensors', mine).ok, true); assert.equal(T.typeSource('sensors', 'bmp388'), 'library');
({ T } = load()); assert.equal(T.sensorType('bmp388').params.rate, 75, 'the library is read at start');
// a design carries the types it uses that aren't built in, and brings them back where they aren't installed
const C = { boards: [{ id: 1, kind: 'esp32' }], ground: { kind: 'mac' } };
const comps = [{ type: 'sensor', kind: 'baro', stype: 'bmp388' }, { type: 'sensor', kind: 'imu' }];
const carried = copy(T.typesUsedBy(C, comps));
assert.deepEqual(Object.keys(carried.sensors), ['bmp388']); assert.deepEqual(carried.boards, {});
assert.equal(T.typesUsedBy(C, [comps[1]]), null);
T.typeLibraryRemove('sensors', 'bmp388', false); assert.equal(T.sensorType('bmp388'), null);
({ T } = load()); assert.equal(T.sensorType('bmp388'), null, 'removed from storage too');
T.typesAddDesign(carried); assert.equal(T.typeSource('sensors', 'bmp388'), 'design'); assert.equal(T.sensorType('bmp388').mass, 0.0005);
// a type the design needs stays with it when it leaves the library
T.typesSetLayer('design', {}); T.typeLibrarySave('sensors', mine); T.typeLibraryRemove('sensors', 'bmp388', true);
assert.equal(T.typeSource('sensors', 'bmp388'), 'design');
// the library's own copy wins over a design's of the same id
T.typesSetLayer('design', {}); T.typeLibrarySave('sensors', mine); T.typesAddDesign({ sensors: { bmp388: { ...mine, mass: 0.009 } } });
assert.equal(T.sensorType('bmp388').mass, 0.0005);
// a board of one's own
const myBoard = { ...copy(T.boardType('s3')), id: 'my-s3', label: 'My S3', loopHz: 2000 };
assert.equal(T.typeLibrarySave('boards', myBoard).ok, true); assert.equal(T.typesTable('espProfiles')['my-s3'].rate, 2000);
assert.ok(T.typeErrors('board', { ...myBoard, firmware: { ...myBoard.firmware, usb: 'yes' } }).some(e => /firmware\.usb/.test(e)));
assert.ok(T.typeErrors('board', { ...myBoard, firmware: { ...myBoard.firmware, chip: 'rp2040' } }).some(e => /firmware\.chip/.test(e)));

// a motor of one's own: a joint that names it has it, and the design carries it; where it isn't installed the joint runs
// as LiftLab's own. One that names none has the one its sort or its wiring says
const myServo = { ...copy(T.motorType('servo')), id: 'mg996r', label: 'MG996R', mass: 0.055 }, arm = { id: 9, type: 'joint', mtype: 'mg996r' };
assert.equal(T.motorTypeOf(arm).id, 'servo'); assert.equal(T.typeLibrarySave('motors', myServo).ok, true); assert.equal(T.motorTypeOf(arm).id, 'mg996r');
assert.deepEqual(Object.keys(copy(T.typesUsedBy(C, [arm])).motors), ['mg996r']); assert.equal(T.typesUsedBy(C, [{ id: 9, type: 'joint' }]), null);
assert.ok(T.typeErrors('motor', { ...myServo, mass: 0 }).some(e => /mass/.test(e)));
assert.deepEqual([{ type: 'joint' }, { type: 'motor' }].map(T.motorTypeId), ['servo', 'brushless']);
{ const wired = load(); vm.runInContext("var computers=()=>({wiring:{parts:{7:{driver:'brushed'}}}})", wired.ctx); assert.equal(wired.T.motorTypeId({ id: 7, type: 'motor' }), 'brushed'); }

// calibrations: checked
const cal = (controls, extra = {}) => copy(T.calErrors([{ id: 'zero', label: 'Zero', controls, ...extra }]));
assert.deepEqual(cal([{ type: 'steps', items: ['a'] }, { type: 'measure', seconds: 2, into: 'offset', stat: 'std' }, { type: 'value', into: 'offset' }, { type: 'custom', html: '<b>x</b>', js: '' }, { type: 'clear' }]), []);
assert.ok(cal([{ type: 'blink' }])[0].includes('control types'));
assert.ok(cal([{ type: 'measure', into: 'offset' }])[0].includes('seconds'));
assert.ok(cal([{ type: 'measure', seconds: 1 }])[0].includes('into'));
assert.ok(cal([{ type: 'custom', js: 'x'.repeat(70000) }])[0].includes('64 KB'));
assert.ok(cal([]).some(e => e.includes('controls')));
assert.deepEqual(copy(T.calErrors(['imu', 'compass'])), []);
assert.ok(T.typeErrors('sensor', { ...mine, calibrations: [{ id: 'z' }] }).some(e => /calibrations/.test(e)));

// readings as named numbers
vm.runInContext('var sens=new Map([[1,{latest:1.5}],[2,{latest:[1,2,3]}],[3,{latest:{p:[0,1,2],v:[3,4,5],q:7}}],[4,{latest:null}]]);', ctx);
({ ctx } = { ctx });
const reading = id => copy(vm.runInContext(`calReading({id:${id}})`, ctx));
assert.deepEqual(reading(1), { value: 1.5 }); assert.deepEqual(reading(2), { x: 1, y: 2, z: 3 });
assert.deepEqual(reading(3), { 'p.x': 0, 'p.y': 1, 'p.z': 2, 'v.x': 3, 'v.y': 4, 'v.z': 5, q: 7 }); assert.equal(vm.runInContext('calReading({id:4})', ctx), null);
// the cards a design calls for: a built-in procedure once, however many parts offer it, in its order; each part's own
vm.runInContext(`calRegister('compass',{order:40,title:'C'});calRegister('imu',{order:10,title:'I'});
  typesSetLayer('library',{sensors:{tb:{...JSON.parse(JSON.stringify(sensorType('baro'))),id:'tb',label:'TB',calibrations:[{id:'zero',label:'Zero',controls:[{type:'clear'}]}]}}});
  var cfg={comps:[{id:1,type:'sensor',kind:'mag'},{id:2,type:'sensor',kind:'imu'},{id:3,type:'sensor',kind:'mag'},{id:4,type:'sensor',kind:'baro',stype:'tb'},{id:5,type:'motor'}]};`, ctx);
assert.deepEqual(copy(vm.runInContext('calCards().map(x=>x.key)', ctx)), ['imu', 'compass', '4:zero'], 'motors offer theirs only once it is registered');
console.log('Shipped types, tables, layers, library storage, design types, calibration checks, readings and cards passed');
