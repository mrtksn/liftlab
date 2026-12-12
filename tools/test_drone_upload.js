// Upload (js/drone-upload.js): what the drone lacks of the design, from what the Pi says it has (fget: sizes and
// CRC-32s; drone.dnc by the CRC-32 it ends with), or, from a Pi too old to say, from what this browser last sent; the
// program by what the drone runs; and when the button is off.
//   node tools/test_drone_upload.js
'use strict';
const fs = require('fs'), path = require('path'), vm = require('vm');
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? '  ok  ' : '  FAIL'} ${what}`); if (!ok) fails++; };

const crcT = new Uint32Array(256).map((_, i) => { let c = i; for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ c >>> 1 : c >>> 1; return c >>> 0; });
const rnCrc32 = b => { let c = ~0; for (const x of b) c = crcT[(c ^ x) & 255] ^ c >>> 8; return ~c >>> 0; };
const enc = s => new TextEncoder().encode(s);
const dncOf = (x) => { const b = new Uint8Array(24); new DataView(b.buffer).setFloat32(8, x, true); new DataView(b.buffer).setUint32(20, rnCrc32(b.subarray(0, 20)), true); return b; };

// the page around it, as small as it needs
const W = { on: true, pi: true, running: false, prog: [true, ''], sent: {}, files: null, sw: {} };
const ctx = {
  console, performance, setInterval: () => 0, setTimeout, TextEncoder, rnCrc32, Uint8Array, DataView, Object, JSON,
  $: () => null, el: () => ({}), setText() {}, UI: { button: () => ({}) },
  droneOn: () => W.on, cardPi: () => W.pi ? {} : null, cardDroneRunning: () => W.running, dlHost: () => '192.168.2.127',
  cardUploadFiles: () => W.files, cardSentAll: () => W.sent, softwareOf: () => W.sw, dlProgLine: () => W.prog,
  DL: {}, DC: { on: false }, cardUp: { on: false }, DC_FILES: ['wiring.txt', 'drone.dnc', 'links.txt'],
  dcTail: b => b.length >= 4 ? new DataView(b.buffer, b.byteOffset + b.length - 4, 4).getUint32(0, true) : null,
};
vm.createContext(ctx);
vm.runInContext(/^const cardPrint = .*$/m.exec(fs.readFileSync(path.join(__dirname, '..', 'js', 'drone-card.js'), 'utf8'))[0].replace('const ', 'var '), ctx);   // (drone-card.js's own)
vm.runInContext(fs.readFileSync(path.join(__dirname, '..', 'js', 'drone-upload.js'), 'utf8') + '\nthis.T = { UP, upList, upToSend, upWhyNot, upPrint, upSent };', ctx);
const { UP, upList, upToSend, upWhyNot, upPrint, upSent } = ctx.T;

const wiring = { name: 'wiring.txt', data: enc('motors=21,47,11,12\nmag=2\n') }, links = { name: 'links.txt', data: enc('wifi\n') };
const dnc = { name: 'drone.dnc', data: dncOf(1) }, dnc2 = { name: 'drone.dnc', data: dncOf(-1) };
W.files = [wiring, dnc, links];
const states = () => Object.fromEntries(upList().items.map(i => [i.key, i.state]));
const piHas = have => Object.assign(UP, { host: '192.168.2.127', why: '', have });

// the Pi says what it has
piHas({ 'wiring.txt': upPrint(wiring), 'drone.dnc': upPrint(dnc), 'links.txt': upPrint(links) });
CHECK(JSON.stringify(states()) === JSON.stringify({ 'wiring.txt': 'same', 'drone.dnc': 'same', 'links.txt': 'same', program: 'same' }), 'all on the drone: nothing to send');
CHECK(upWhyNot(upList()) === 'The drone has all of the design', 'the button is off, saying so');
CHECK(upPrint(dnc).crc !== rnCrc32(dnc.data) && upPrint(dnc).crc === upPrint(dnc).crc, 'drone.dnc told apart by the CRC-32 it ends with (its own over the whole is always the same)');
W.files = [wiring, dnc2, links];
CHECK(states()['drone.dnc'] === 'differ' && upToSend(upList()).map(i => i.key).join() === 'drone.dnc', 'the camera turned in the design: only drone.dnc to send');
CHECK(upWhyNot(upList()) === '', 'the button is on');
piHas({ 'wiring.txt': upPrint(wiring), 'drone.dnc': upPrint(dnc), 'links.txt': null });
CHECK(states()['links.txt'] === 'missing', 'a file the Pi hasn\'t: to send');
W.prog = [false, 'another program'];
CHECK(states().program === 'differ', 'the drone runs another program: to send');
W.prog = [null, 'waiting']; CHECK(!('program' in states()), 'no word from the ESP32 yet: the program isn\'t listed');
W.prog = [true, ''];

// after an upload, the Pi has what went up
upSent([dnc2, links], { 'drone.dnc': 'saved', 'links.txt': 'same' });
CHECK(states()['drone.dnc'] === 'same' && states()['links.txt'] === 'same', 'after an upload: what went up is on the drone');

// a Pi too old to answer: what this browser last sent there
Object.assign(UP, { have: {}, why: 'no answer from the Pi about wiring.txt' });
W.sent = { '192.168.2.127': ctx.cardPrint([wiring, dnc]) };   // (the design's drone.dnc is dnc2 now)
const s = states();
CHECK(s['wiring.txt'] === 'same' && s['drone.dnc'] === 'unknown' && s['links.txt'] === 'unknown', 'an old Pi: sent from here before is the same, the rest can\'t be told (and is offered)');

// when the button is off
W.running = true; CHECK(/Stop motors/.test(upWhyNot(upList())), 'the drone\'s program running: off');
W.running = false; W.on = false; CHECK(upWhyNot(upList()) === 'Connect to the drone first' && !upList().items.length, 'not connected: off');
W.on = true; W.pi = false; piHas({});
CHECK(Object.keys(states()).join() === 'program', 'a design with no Pi: only the program');
W.pi = true; W.files = null; ctx.cardUploadFiles = () => { throw new Error('pin 5 twice'); };
CHECK(/pin 5 twice/.test(upWhyNot(upList())), 'the design\'s files can\'t be made: off, saying why');

console.log(fails ? `${fails} FAILED` : 'all passed');
process.exit(fails ? 1 : 0);
