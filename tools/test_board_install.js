'use strict';
// Regression checks for chip selection, image headers, checksum verification and board wiring uploads.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const { webcrypto } = require('node:crypto');
const { ESP_PROFILES, checkFirmwareImage, checkBoardWiring } = require('../js/board-hardware');
for (const p of Object.values(ESP_PROFILES)) {
  const b = new Uint8Array(24); b[0] = 0xe9; new DataView(b.buffer).setUint16(12, p.imageId, true);
  checkFirmwareImage(b, p, 'test.bin');
  for (const other of Object.values(ESP_PROFILES)) if (other.imageId !== p.imageId) assert.throws(() => checkFirmwareImage(b, other, 'test.bin'), /different chip/);
  assert.throws(() => checkFirmwareImage(new Uint8Array(2), p, 'bad.bin'), /not an ESP/);
  checkBoardWiring(p, p.motors.slice(0, 4).join(','), '', 4, 0);
  assert.throws(() => checkBoardWiring(p, '4,4,5,6', '', 4, 0), /more than once/);
  assert.throws(() => checkBoardWiring(p, '4,5', '', 4, 0), /one pin/);
}
assert.throws(() => checkBoardWiring(ESP_PROFILES.s3, '4,5,6,7,8,9,10,11', '12', 8, 1), /8 total/);
assert.throws(() => checkBoardWiring(ESP_PROFILES.c3, '4,5,6,7', '3,10,0', 4, 3), /6 total/);
assert.throws(() => checkBoardWiring(ESP_PROFILES.c3, '4,5,6,18', '', 4, 0), /reserved/);
assert.throws(() => checkBoardWiring(ESP_PROFILES.s3, '4,5,6,17', '', 4, 0), /I2C/);
let corrupt = false;
const MAN = JSON.parse(fs.readFileSync('firmware/manifest.json','utf8'));   // (a fresh 'radio' build comes from CI)
const ctx = vm.createContext({ console, crypto: webcrypto, navigator: {}, Uint8Array, DataView, TextEncoder, TextDecoder, setTimeout, clearTimeout,
  $: selector => selector === '#liveBar' ? null : { addEventListener() {} },
  fetch: async url => { const b = fs.readFileSync(url); if (corrupt && url.endsWith('dfb_flight.bin')) b[100] ^= 1;
    return { ok: true, json: async () => JSON.parse(b), arrayBuffer: async () => b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength) }; },
});
vm.runInContext(fs.readFileSync('js/defaults-data.js','utf8'),ctx);
vm.runInContext(fs.readFileSync('js/types.js','utf8'),ctx);
vm.runInContext(fs.readFileSync('js/board-hardware.js','utf8'),ctx);
for(const file of ['motor-models','power-models','motor-drivers','motor-wiring','hardware'])vm.runInContext(fs.readFileSync('js/'+file+'.js','utf8'),ctx);
vm.runInContext(fs.readFileSync('js/install-ui.js','utf8')+'\nthis.audit = { firmwareParts, ESP_PROFILES, INST, espSendWiring, hardwareSettings, boardWiringPlan, instFwLine, instAskVersion, BoardConn };',ctx);
(async () => {
  for (const p of Object.values(ctx.audit.ESP_PROFILES)) for (const role of ['flight','radio'].filter(r => r === 'flight' || MAN.targets[p.chip].firmware[r])) {
    const fw = await ctx.audit.firmwareParts(role,p);
    assert.equal(fw.parts.find(x => x.name === 'bootloader.bin').address,p.boot);
    assert.equal(fw.parts.length,3);
  }
  corrupt = true;
  await assert.rejects(ctx.audit.firmwareParts('flight',ctx.audit.ESP_PROFILES.s3),/checksum/);
  corrupt = false;
  const files = ['bootloader.bin','partition-table.bin','dfb_flight.bin'].map(name => ({ name, arrayBuffer: async () => {
    const b=fs.readFileSync('firmware/esp32-flight/'+name); return b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength); } }));
  ctx.audit.INST.files=files;
  await assert.rejects(ctx.audit.firmwareParts('flight',ctx.audit.ESP_PROFILES.s3),/different chip/);
  const target={id:1,kind:'s3',tasks:['core']};
  ctx.audit.INST.target=target;ctx.cfg={comps:Array.from({length:4},(_,i)=>({id:i+1,type:'motor',name:'M'+(i+1)}))};ctx.computers=()=>({boards:[target]});
  ctx.actuators=()=>Array(4); ctx.joints=()=>[]; ctx.rnCrc32=()=>0;
  const setReplies=ctx.audit.hardwareSettings(ctx.audit.boardWiringPlan(target)).map(l=>'set '+l);
  ctx.answers=[...setReplies,'saved; reboot to use them','disarm first'];
  vm.runInContext('espSend = async () => answers.shift();',ctx);
  const msg={textContent:'',className:''};
  await ctx.audit.espSendWiring('4,5,6,7','',msg);
  assert.match(msg.textContent,/restart was not confirmed/);
  assert.match(msg.className,/bad/);
  ctx.answers=[...setReplies,'saved; reboot to use them','rebooting'];
  await ctx.audit.espSendWiring('4,5,6,7','',msg);
  assert.match(msg.className,/good/);
  // What the board says by itself as it starts (the port opening restarts it) is no answer to a setting: only a report (0x82) is
  { let until; ctx.asks=(b,u)=>{ until=until||u; return null; }; vm.runInContext('espSend = async (b, u) => asks(b, u);',ctx); await ctx.audit.espSendWiring('4,5,6,7','',{textContent:'',className:''});
    const news='the runtime started: 0 outputs, loop 1000 Hz, 148816 bytes free';
    assert.deepEqual([until(news,0x81),until(news),until('set drives= (save, then reboot, to use it)',0x82),until('drive_a: GPIO 6 is reserved',0x82)],[false,false,true,true]); }
  // Which build a board runs: "firmware COMMIT CHIP ROLE" (version), and old firmware's answer to "version".
  ctx.audit.INST.board=null; ctx.audit.instFwLine('firmware 05c2aa4+changes esp32s3 flight');
  assert.deepEqual({...ctx.audit.INST.board},{commit:'05c2aa4+changes',chip:'esp32s3',role:'flight'});
  ctx.audit.INST.board=null; ctx.audit.instFwLine('firmware: something else'); assert.equal(ctx.audit.INST.board,null);
  for (const [ground,reply,want] of [[false,'expected key=value',{old:true}],[true,'unknown (show, version, set)',{old:true}],[false,'firmware abc1234 esp32 flight',null]]) {
    const sent=[];const c={write:async b=>sent.push(b),waitFor:async test=>test(reply)?reply:null};
    ctx.audit.INST.board=null;ctx.audit.INST.conn=c;ctx.audit.INST.connTarget=ground?'radio':target;
    await ctx.audit.instAskVersion(c);
    if (want) assert.deepEqual({...ctx.audit.INST.board},want); else assert.equal(ctx.audit.INST.board,null);   // (the text callback parses a real answer)
    assert.equal(new TextDecoder().decode(sent[0]).includes('version'),true);
  }
  ctx.audit.INST.conn=null;

  // Written while another is still going (the version is asked as Send wiring starts): each waits its turn; one that fails doesn't hold up the rest
  {
    const out=[]; let locked=false; const writable={getWriter(){ if(locked)throw new TypeError('locked'); locked=true; return {write:async b=>{ await new Promise(r=>setTimeout(r,5)); if(b==='bad')throw new Error('gone'); out.push(b); },releaseLock(){locked=false;}}; }};
    const c=new ctx.audit.BoardConn({writable},{}), said=await Promise.all(['version','bad','drives=','save'].map(b=>c.write(b).then(()=>'ok',e=>e.message)));
    assert.deepEqual(said,['ok','gone','ok','ok']); assert.deepEqual(out,['version','drives=','save']);
  }

  // Drive the radio upload with the Pi's wiring acknowledgement and the ESP32's reported results.
  const sent = [];
  let wiringReplies;
  const report = (...lines) => {
    for (const text of lines) { ctx.DL.said.push(text); ctx.DL.saidN++; }
  };
  let time = 0;
  Object.assign(ctx, { brt: { get t() { return time++; }, fcState: 0, ready: true }, simArmed: () => false });
  Object.assign(ctx,{DL:{rt:null,said:[],saidN:0},dlNow:()=>time++,dlTakes:()=>0,cardUpTick:()=>0,dlHost:()=>'pi'});ctx.instPref=(k,d)=>d;
  vm.runInContext(fs.readFileSync('js/drone-card.js', 'utf8'), ctx);
  ctx.cardUpFile = async () => 'saved';
  ctx.cardUpSay = ctx.cardUpSleep = () => {};
  ctx.cardUpSend = async line => {
    sent.push(line);
    if (line === 'wiring wiring.txt') report('wiring: 2 settings lines to the ESP32, then save', ...wiringReplies);
  };
  const unknownTof = 'esp32: unknown setting tof', saved = 'esp32: saved; reboot to use them';
  for (const [settings, replies, failure] of [
    ['tof=-1\ni2c=17,18\n', [unknownTof, saved]],
    ['tof=-1\ni2c=17,18\ntof=82\n', [saved]],
    ['tof=-1\ni2c=17,18\ntof=82\n', [unknownTof, saved], /TOF250 needs updated flight firmware/],
    ['tof=-1\ni2c=17,18\n', [unknownTof, 'esp32: invalid I2C pins', saved], /invalid I2C pins/],
    ['tof=-1\ni2c=17,18\n', [unknownTof, "esp32: couldn't save the settings"], /couldn't save/],
  ]) {
    sent.length = 0;
    wiringReplies = replies;
    const result = await ctx.cardUpload([
      { name: 'wiring.txt', data: new TextEncoder().encode(settings) },
      { name: 'drone.dnc', data: new Uint8Array() },
    ]);
    assert.equal(result.tone, failure ? 'bad' : 'good', result.text);
    if (failure) assert.match(result.text, failure);
    assert.deepEqual(sent, failure ? ['wiring wiring.txt'] : ['wiring wiring.txt', 'esp32 reboot']);   // (no airframe: the program is the FC IDE's)
  }
  console.log('All board installation checks passed (firmware files, USB wiring, firmware version answers, radio upload compatibility).');
})().catch(e => { console.error(e); process.exitCode=1; });
