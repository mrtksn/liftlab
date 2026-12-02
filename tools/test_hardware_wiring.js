'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const ctx=vm.createContext({console,atob,window:{addEventListener(){}},LAWS:{},RN_TASK_FORMULAS:{},Map,Set});
for(const file of ['board-hardware','hardware','driver-presets','boards','part-geometry','designs','software']) vm.runInContext(fs.readFileSync('js/'+file+'.js','utf8'),ctx);
vm.runInContext('this.api={hardwareOverview,hardwareOwner,hardwarePart,hardwarePlan,hardwareSettings,fixComputers,readDesignFile,partAssetsDecode,DRIVER_PRESETS};',ctx);
const A=ctx.api;
const C={boards:[{id:1,kind:'s3',name:'FC',tasks:['core','tlm']},{id:2,kind:'pizero',name:'Pi',tasks:['nav']}]};
const parts=[...Array.from({length:4},(_,i)=>({id:i+1,type:'motor',name:'M'+i,pos:[0,0,0]})),...['imu','baro','mag','fix'].map((kind,i)=>({id:i+5,type:'sensor',kind,name:kind,pos:[0,0,0]}))];
assert.equal(A.hardwareOwner(C,parts[7]).id,2);
let p=A.hardwarePlan(C,parts,C.boards[0]);assert.equal(p.errors.length,0);
C.wiring={parts:{5:{board:1,driver:'mpu',address:0x68},6:{board:1,driver:'bmp180',address:0x77},7:{board:1,driver:'hmc',address:0x1e}},boards:{1:{sda:15,scl:16,driverCode:A.DRIVER_PRESETS['10dof'].code}}};
p=A.hardwarePlan(C,parts,C.boards[0]);assert.equal(p.errors.length,0);assert.equal(p.warnings.length,0);
const settings=A.hardwareSettings(p);assert.ok(settings.indexOf('esc_hz=50')<settings.indexOf('esc_us=1000,2000'));assert.ok(settings.indexOf('esc_us=1000,2000')<settings.indexOf('esc_hz=400'));assert.ok(settings.includes('i2c=15,16'));assert.ok(settings.includes('baro=2,119'));assert.ok(settings.includes('mag=1,30'));
{
  const tof = {id: 99, type: 'sensor', kind: 'tof', name: 'ToF'};
  const withTof = [...parts, tof], W = JSON.parse(JSON.stringify(C));
  const profile = A.hardwarePart(W, tof, withTof);
  assert.equal(profile.driver, 'tof250'); assert.equal(profile.address, 0x52); assert.equal(profile.board, 1);
  const plan = A.hardwarePlan(W, withTof, W.boards[0]);
  assert.equal(plan.errors.length, 0, plan.errors.join());
  assert.ok(A.hardwareSettings(plan).includes('tof=82'));
  assert.ok(A.hardwareSettings(p).includes('tof=-1'));
  W.wiring.parts[99] = { address: 0x68 };
  assert.ok(A.hardwarePlan(W, withTof, W.boards[0]).errors.some(e => /same I²C address/.test(e)));
  W.wiring.parts[99].board = 2;
  const pi = A.hardwarePlan(W, withTof, W.boards[1]);
  assert.deepEqual([...pi.errors], []);
  assert.equal(pi.sensors.tof.address, 0x68);
  assert.deepEqual([pi.bus.sda, pi.bus.scl], [2, 3]);
  const fc = A.hardwarePlan(W, withTof, W.boards[0]);
  assert.deepEqual([...fc.errors], []);
  assert.deepEqual([...A.hardwareSettings(fc).filter(line => line.startsWith('tof='))], ['tof=-1']);
  W.ground = { kind: 'mac', name: 'Ground' };
  const row = A.hardwareOverview(W, withTof).groups.find(g => g.id === 2).rows.find(r => r.device === 'ToF');
  assert.equal(row.connection, 'GPIO 2 → SDA; GPIO 3 → SCL');
  assert.equal(row.note, 'TOF250 · address 0x68');
  W.wiring.parts[99].address = 0;
  assert.ok(A.hardwarePlan(W, withTof, W.boards[1]).errors.some(e => /address is not supported/.test(e)));
  const aux = { id: 3, kind: 's3', name: 'Auxiliary', tasks: [] };
  W.boards.push(aux);
  W.wiring.parts[99] = { board: aux.id, address: 0x52 };
  assert.ok(A.hardwarePlan(W, withTof, aux).errors.some(e => /Raspberry Pi or the flight-core ESP32/.test(e)));
}
assert.ok(settings.includes('level=boot'));   // (the default: as it sits at power-up is level)
{const W=JSON.parse(JSON.stringify(C));
  for(const [v,line] of [['off','level=off'],['2.5,-4','level=2.5,-4'],['boot','level=boot']]){W.wiring.parts[5].level=v;const q=A.hardwarePlan(W,parts,W.boards[0]);assert.equal(q.errors.length,0,q.errors.join());assert.ok(A.hardwareSettings(q).includes(line),line);}
  for(const v of ['175,0','0,95','1','up']){W.wiring.parts[5].level=v;assert.ok(A.hardwarePlan(W,parts,W.boards[0]).errors.some(e=>/level trim/.test(e)),v);}
  W.wiring.parts[5].level='-81,39';{const q=A.hardwarePlan(W,parts,W.boards[0]);assert.equal(q.errors.length,0,q.errors.join());assert.ok(A.hardwareSettings(q).includes('level=-81,39'));assert.ok(!A.hardwareSettings(q).some(l=>l.startsWith('level_yaw')),'no yaw: no level_yaw= line (older firmware)');}
  W.wiring.parts[5].levelYaw=90;{const q=A.hardwarePlan(W,parts,W.boards[0]);assert.ok(A.hardwareSettings(q).includes('level_yaw=90'));}
  W.wiring.parts[5].levelYaw=0;assert.ok(A.hardwareSettings(A.hardwarePlan(W,parts,W.boards[0])).includes('level_yaw=0'),'set back to 0 (a calibration does): said, or the board keeps its old one');
  W.wiring.parts[5].levelYaw=200;assert.ok(A.hardwarePlan(W,parts,W.boards[0]).errors.some(e=>/level yaw/.test(e)));delete W.wiring.parts[5].levelYaw;W.wiring.parts[5].level='boot';}
// the IMU's supply on a GPIO (imu_power=, wiring version 19): no line until set (older firmware), then the pin and its level
{const W=JSON.parse(JSON.stringify(C));const plan=()=>A.hardwarePlan(W,parts,W.boards[0]);
  assert.ok(!A.hardwareSettings(plan()).some(l=>l.startsWith('imu_power')),'not set: no imu_power= line');
  W.wiring.parts[5].powerPin=13;{const q=plan();assert.equal(q.errors.length,0,q.errors.join());assert.ok(A.hardwareSettings(q).includes('imu_power=13'));}
  W.wiring.parts[5].powerLevel=0;assert.ok(A.hardwareSettings(plan()).includes('imu_power=13,0'),'a P-MOSFET: on while low');
  W.wiring.parts[5].powerLevel=2;assert.ok(plan().errors.some(e=>/power switch/.test(e)));W.wiring.parts[5].powerLevel=1;
  W.wiring.parts[5].powerPin=15;assert.ok(plan().errors.some(e=>/GPIO 15/.test(e)),'the I²C SDA pin: used twice');
  W.wiring.parts[5].powerPin=99;assert.ok(plan().errors.some(e=>/power switch/.test(e)),'no such GPIO');
  W.wiring.parts[5].powerPin=-1;assert.ok(A.hardwareSettings(plan()).includes('imu_power=-1'),'cleared: says so, for a board that had one');}
// the IMU's calibration (acc_bias=, acc_scale=, gyro_bias=, wiring version 20): no lines until measured (older firmware), then all three
{const W=JSON.parse(JSON.stringify(C));const plan=()=>A.hardwarePlan(W,parts,W.boards[0]);
  assert.ok(!A.hardwareSettings(plan()).some(l=>/^(acc_|gyro_bias)/.test(l)),'not calibrated: no calibration lines');
  W.wiring.parts[5].cal={accBias:[0.12,-0.2,-1.08],accScale:[1.02,0.97,1.004],gyroBias:[-0.0576,-0.0101,0.0173],fitted:true,at:0};
  {const q=plan(),L=A.hardwareSettings(q);assert.equal(q.errors.length,0,q.errors.join());assert.ok(L.includes('acc_bias=0.12,-0.2,-1.08')&&L.includes('acc_scale=1.02,0.97,1.004')&&L.includes('gyro_bias=-0.0576,-0.0101,0.0173'),L.join(' '));}
  W.wiring.parts[5].cal.accScale=[1,1,2];{const q=plan();assert.ok(q.errors.some(e=>/calibration/.test(e)));assert.ok(!A.hardwareSettings(q).some(l=>l.startsWith('acc_')),'out of range: not written');}}
{const W=JSON.parse(JSON.stringify(C));vm.runInContext('this.esc={ESC_PRESETS,escPresetOf,escDutyPct}',ctx);const E=ctx.esc;
  assert.equal(E.escPresetOf(A.hardwarePlan(W,parts,W.boards[0]).bus),'custom');   // (a design's old defaults: no preset)
  const {label,note,...toy}=E.ESC_PRESETS.toyStop;void label;void note;W.wiring.boards[1]={...W.wiring.boards[1],...toy};
  let q=A.hardwarePlan(W,parts,W.boards[0]);assert.equal(q.errors.length,0,q.errors.join());assert.equal(E.escPresetOf(q.bus),'toyStop');
  assert.ok(A.hardwareSettings(q).includes('esc_us=1070,1940,550'));assert.equal(q.warnings.length,0,q.warnings.join());
  assert.ok(Math.abs(E.escDutyPct(550,490)-26.95)<1e-9);
  for(const bad of [{escStop:1000},{escStop:200},{escStop:550.5},{escCellsMin:3,escCellsMax:2},{escCellsMax:15},{escMax:2000}]){W.wiring.boards[1]={...W.wiring.boards[1],...toy,...bad};assert.ok(A.hardwarePlan(W,parts,W.boards[0]).errors.some(e=>/ESC/.test(e)),JSON.stringify(bad));}
  W.wiring.boards[1]={...W.wiring.boards[1],...toy,escStop:0};assert.ok(A.hardwareSettings(A.hardwarePlan(W,parts,W.boards[0])).includes('esc_us=1070,1940'));}
C.wiring.parts[1]={board:1,pin:15};assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('I2C')));
C.wiring.parts[1]={board:1,pin:5};assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('more than once')));
C.wiring.parts[1]={board:null};assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('distributed')));
delete C.wiring.parts[1];
C.wiring.parts[7].scale='NaN,1,1';assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('scale')));delete C.wiring.parts[7].scale;
C.wiring.parts[5].driver='custom';C.wiring.parts[5].address=0x77;assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('same I²C address')));C.wiring.parts[5].address=0x68;
const roundtrip=JSON.parse(JSON.stringify(C));assert.equal(A.hardwarePlan(roundtrip,parts,roundtrip.boards[0]).errors.length,0);
const design=A.readDesignFile(JSON.stringify({frame:0.45,comps:parts,computers:C})).design;
assert.equal(design.computers.wiring.boards[1].driverCode,C.wiring.boards[1].driverCode);
assert.throws(()=>A.readDesignFile(JSON.stringify({frame:.45,comps:[{...parts[0],cog:[0,null,0]}]})),/Invalid center of mass/);
const assets={comps:[{model:{fileId:'test-model'}}],modelFiles:[{id:'test-model',files:[{name:'part.glb',data:Buffer.from([1,2,3]).toString('base64')}]}]};
assert.deepEqual(Array.from(new Uint8Array(A.partAssetsDecode(assets)[0].files[0].data)),[1,2,3]);
assets.modelFiles[0].files[0].name='part.txt';assert.throws(()=>A.partAssetsDecode(assets),/Missing part model/);
// Deleting a board keeps other IDs stable: explicit wiring never points at a different board.
const changed=JSON.parse(JSON.stringify(C));changed.boards.push({id:3,kind:'pizero2',tasks:[]});changed.boards=changed.boards.filter(b=>b.id!==2);
const fixed=A.fixComputers(changed);assert.equal(fixed.boards[1].id,3);assert.equal(A.hardwareOwner(fixed,{id:99,type:'sensor',kind:'imu'}).id,1);
fixed.wiring.parts[99]={board:2};assert.equal(A.hardwareOwner(fixed,{id:99,type:'sensor',kind:'imu'}),null);
const next=fixed.nextBoardId;fixed.boards.push({id:next,kind:'pizero2',tasks:[]});assert.ok(next>3);assert.equal(A.hardwareOwner(A.fixComputers(fixed),{id:99,type:'sensor',kind:'imu'}),null);
const wide={...p,servoConfigs:Array.from({length:8},()=>({center:1500,scale:636.6197723675814})),sensors:{mag:{driver:'hmc',address:30,matrix:[.123456789123456,.99187657831231,0,-.99187657831231,.123456789123456,0,0,0,1]}}};assert.ok(A.hardwareSettings(wide).every(line=>Buffer.byteLength(line)<=127),'settings must fit RN_LINK_SETTING frames');
const src=fs.readFileSync('runner/fc/esp32/main/custom_sensors.h','utf8');assert.equal(src,A.DRIVER_PRESETS['10dof'].code);
console.log('Hardware wiring checks passed: bus/GPIO conflicts, profiles/addresses, disconnection, calibration, C source persistence, stable board IDs.');
vm.runInContext('this.more={hardwarePinClaims,piLatchSettings,groundHardware,groundHardwareSettings,groundHardwareErrors};',ctx);
const M=ctx.more;
C.ground={kind:'s3',name:'Command module'};
C.wiring.boards[1].batteryPin=1;C.wiring.boards[1].batteryDivider=11;C.wiring.boards[1].crsfRx=2;C.wiring.boards[1].crsfTx=21;
p=A.hardwarePlan(C,parts,C.boards[0]);assert.equal(p.errors.length,0);
assert.ok(A.hardwareSettings(p).includes('battery=1,11'));assert.ok(A.hardwareSettings(p).includes('crsf=2,21'));
C.wiring.boards[1].crsfRx=1;assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('Battery ADC')&&e.includes('Receiver RX')));C.wiring.boards[1].crsfRx=2;
C.wiring.boards[1].batteryPin=17;assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('ADC1')));C.wiring.boards[1].batteryPin=1;
const latch={id:20,type:'latch',name:'Hook'};C.boards[1].tasks.push('cargo');
assert.equal(A.hardwareOwner(C,latch).id,2);assert.equal(M.piLatchSettings(C,[...parts,latch],C.boards[1]),'pwm0');
C.wiring.parts[20]={board:2,driver:'gpio',pin:14};assert.ok(A.hardwarePlan(C,[...parts,latch],C.boards[1]).errors.some(e=>e.includes('serial TX')));
C.wiring.parts[20].pin=27;assert.equal(M.piLatchSettings(C,[...parts,latch],C.boards[1]),'gpio27');
C.wiring.parts[20].board=null;assert.equal(M.piLatchSettings(C,[...parts,latch],C.boards[1]),'dry');
assert.equal(M.groundHardwareErrors(C).length,0);C.ground.wiring={arm:[14]};assert.ok(M.groundHardwareSettings(C).includes('set arm=14'));
assert.equal(A.fixComputers(C).ground.wiring.arm[0],14);
C.ground.wiring.arm=[6];assert.ok(M.groundHardwareErrors(C).some(e=>e.includes('overlap')));
C.ground.wiring.arm=[14];C.ground.wiring.roll=[38];assert.ok(M.groundHardwareErrors(C).some(e=>e.includes('unavailable')));
C.wiring.parts[8]={port:'/dev/serial0'};assert.ok(A.hardwarePlan(C,parts,C.boards[1]).errors.some(e=>e.includes('already used')));
console.log('Auxiliary device checks passed: ADC/UART pin conflicts, Pi latch GPIO/PWM commands, command-module persistence, serial reservation.');
// GPIO UART can be reassigned only when the flight link moves to a different serial port.
C.wiring.boards[2]={linkPort:'/dev/ttyUSB2'};
assert.equal(A.hardwarePlan(C,parts,C.boards[1]).errors.length,0);
C.wiring.parts[20]={board:2,driver:'gpio',pin:14};
assert.ok(A.hardwarePlan(C,[...parts,latch],C.boards[1]).errors.some(e=>e.includes('UART TX')));
C.wiring.parts[8].port='/dev/ttyUSB0';
assert.equal(A.hardwarePlan(C,[...parts,latch],C.boards[1]).errors.length,0);
C.boards[1].tasks.push('tlm');C.wiring.boards[2].receiverPort='/dev/ttyUSB0';
assert.ok(A.hardwarePlan(C,parts,C.boards[1]).errors.some(e=>e.includes('already used')));
// Disconnected latches hold position instead of responding to the cargo task.
ctx.cfg={comps:[latch],computers:C};
vm.runInContext(fs.readFileSync('js/cargo.js','utf8'),ctx);
vm.runInContext('cargo.lat.set(20,{pos:1,drive:null});cargoDrive(0);this.latchDrive=cargo.lat.get(20).drive;',ctx);
assert.equal(ctx.latchDrive,0);
C.wiring.parts[20].board=null;
vm.runInContext('cargoDrive(1);this.latchDrive=cargo.lat.get(20).drive;',ctx);assert.equal(ctx.latchDrive,null);
C.wiring.parts[20].board=1;
vm.runInContext('cargoDrive(1);this.latchDrive=cargo.lat.get(20).drive;',ctx);assert.equal(ctx.latchDrive,null);
console.log('Serial reassignment and disconnected cargo latch checks passed.');

vm.runInContext('this.motorThrottle=hardwareMotorThrottle;',ctx);
C.wiring.parts[1]={driver:'brushed',maxDuty:60};C.wiring.parts[2]={driver:'pwm'};
p=A.hardwarePlan(C,parts,C.boards[0]);assert.equal(p.motorConfigs[0].driver,'brushed');assert.equal(p.motorConfigs[1].driver,'pwm');
assert.ok(A.hardwareSettings(p).includes('motor_driver=1,0,0,0'));assert.ok(A.hardwareSettings(p).includes('motor_max=60,100,100,100'));assert.ok(A.hardwareSettings(p).includes('brushed_hz=20000'));
assert.equal(ctx.motorThrottle(C,parts[0],1),.6);assert.equal(ctx.motorThrottle(C,parts[0],.25),.25);assert.equal(ctx.motorThrottle(C,parts[0],NaN),0);assert.equal(ctx.motorThrottle(C,parts[1],1),1);
const brushedDesign=A.readDesignFile(JSON.stringify({frame:.45,comps:parts,computers:C})).design;assert.equal(brushedDesign.computers.wiring.parts[1].driver,'brushed');assert.equal(brushedDesign.computers.wiring.parts[1].maxDuty,60);
C.wiring.parts[1].maxDuty=0;assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('duty limit')));C.wiring.parts[1].maxDuty=60;
C.wiring.parts[1].driver='hbridge';assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('unsupported motor driver')));C.wiring.parts[1].driver='brushed';
C.wiring.boards[1].brushedHz=50000;assert.ok(A.hardwarePlan(C,parts,C.boards[0]).errors.some(e=>e.includes('Brushed PWM frequency')));C.wiring.boards[1].brushedHz=20000;
console.log('Motor profile checks passed: mixed-driver export, duty clipping, design persistence and invalid settings.');

// The overview must reflect actual saved wiring, including both ends of a board link.
const overviewConfig={boards:[{id:1,kind:'s3',name:'FC',tasks:['core','tlm']},{id:2,kind:'pizero',name:'Pi',tasks:['nav','cargo']}],ground:{kind:'c3',name:'Pilot'},wiring:{parts:{1:{driver:'brushed',pin:8,maxDuty:60},5:{driver:'bmp180',address:0x77},6:{board:null}},boards:{1:{sda:17,scl:18,brushedHz:12000,batteryPin:1,crsfRx:15,crsfTx:16},2:{linkPort:'/dev/serial0'}}}};
const overviewParts=[{id:1,type:'motor',name:'M1'},{id:5,type:'sensor',kind:'baro',name:'Baro'},{id:6,type:'motor',name:'Off motor'},{id:7,type:'latch',name:'Latch'}];
let overview=A.hardwareOverview(overviewConfig,overviewParts);
const row=(group,name)=>overview.groups.find(g=>g.id===group).rows.find(r=>r.device===name);
assert.match(row(1,'M1').connection,/GPIO 8.*MOSFET gate/);assert.match(row(1,'M1').note,/12000.*60%/);
assert.match(row(1,'Baro').connection,/GPIO 17.*SDA.*GPIO 18.*SCL/);assert.match(row(1,'Baro').note,/0x77/);
assert.match(row(1,'Battery voltage').connection,/GPIO 1/);assert.match(row(1,'ExpressLRS receiver').connection,/GPIO 15.*receiver TX.*GPIO 16.*receiver RX/);
assert.match(row(2,'Link to FC').connection,/GPIO 14.*GPIO 44.*GPIO 15.*GPIO 43/);assert.match(row(1,'Link to Pi').connection,/GPIO 44.*GPIO 14.*GPIO 43.*GPIO 15/);
assert.match(row(2,'Latch').connection,/GPIO 18.*servo/);assert.equal(overview.unassigned[0].device,'Off motor');
assert.match(row('ground','Throttle stick').note,/Disconnected/);
overviewConfig.wiring.boards[2].linkPort='/dev/ttyUSB2';overview=A.hardwareOverview(overviewConfig,overviewParts);
assert.match(row(2,'Link to FC').connection,/ttyUSB2/);assert.doesNotMatch(row(2,'Link to FC').connection,/GPIO 14/);
assert.match(row(1,'Link to Pi').connection,/GPIO 44.*USB adapter/);
// The radio link's settings lines (radio_link.h rlink_parse) on the radio's board and the command module, per link.
vm.runInContext('this.radio={radioSettingLines,groundHardwareSettings};',ctx);
const RL=ctx.radio.radioSettingLines;
assert.deepEqual([...RL({kind:'elrs',rate:500,ratio:8})],['radio=elrs,500,8']);
assert.deepEqual([...RL({kind:'espnow',channel:6,lr:1,bind:'my phrase'})],['radio=espnow,6,lr','bind=my phrase']);
assert.deepEqual([...RL({kind:'espnow',channel:11,lr:0,bind:'x'})],['radio=espnow,11','bind=x']);
assert.deepEqual([...RL({kind:'wifi',sta:0,channel:6,bind:'x'})],['radio=wifi,ap,6','bind=x']);
assert.deepEqual([...RL({kind:'wifi',sta:1,channel:6,bind:'x'})],['radio=wifi,sta','bind=x']);
assert.equal(RL(null).length,0);
const plan1=A.hardwarePlan(overviewConfig,overviewParts,overviewConfig.boards[0]);assert.equal(plan1.radioBoard,true);
assert.ok(A.hardwareSettings(plan1,{kind:'espnow',channel:3,lr:0,bind:'b'}).includes('radio=espnow,3'));assert.ok(A.hardwareSettings(plan1,{kind:'espnow',channel:3,lr:0,bind:'b'}).includes('bind=b'));
assert.ok(!A.hardwareSettings(A.hardwarePlan(overviewConfig,overviewParts,overviewConfig.boards[1]),{kind:'wifi',sta:1,bind:'b'}).some(l=>/^radio=|^bind=/.test(l)));
assert.ok(ctx.radio.groundHardwareSettings(overviewConfig,{kind:'wifi',sta:0,channel:6,bind:'b'}).includes('set radio=wifi,ap,6\nset bind=b'));
ctx.radioCfg={kind:'espnow',channel:6,lr:0,bind:'b'};overview=A.hardwareOverview(overviewConfig,overviewParts);
assert.match(row(1,'ESP-NOW radio').connection,/no wiring/);assert.equal(row(1,'ExpressLRS receiver'),undefined);
ctx.radioCfg={kind:'wifi',sta:0,channel:6,bind:'b'};overview=A.hardwareOverview(overviewConfig,overviewParts);
assert.match(row(1,'Wi-Fi radio').note,/access point/);
delete ctx.radioCfg;
console.log('Wiring overview checks passed: saved pins, shared bus, mixed motor profiles, radio, ground inputs, disconnected devices and both UART/USB link ends.');
{const H=A.hardwareSettings(plan1,{kind:'espnow',channel:3,lr:0,bind:'b',peers:1,peerCh:9,fleet:'our fleet'});
 assert.ok(H.indexOf('peers=off')<H.indexOf('radio=espnow,3')&&H.indexOf('radio=espnow,3')<H.indexOf('peers=3'),'peers: cleared before the link, then on its channel');assert.ok(H.includes('fleet=our fleet'));
 const E=A.hardwareSettings(plan1,{kind:'elrs',rate:250,ratio:4,peers:1,peerCh:9,fleet:'f'});assert.ok(E.includes('peers=9')&&E.includes('fleet=f'),'peers beside ExpressLRS: the Ground tab\'s channel');
 assert.ok(!A.hardwareSettings(plan1,{kind:'wifi',channel:1,bind:'b',peers:1}).some(l=>/^peers=\d/.test(l)),'not beside Wi-Fi');
 assert.ok(!A.hardwareSettings(plan1,{kind:'elrs',peers:0}).some(l=>/^peers=\d|^fleet=/.test(l)),'peers off');}
console.log('Radio settings checks passed: radio=, bind=, peers= and fleet= lines per link, on the radio\'s board and the command module; the radio card per link.');
// The companion link over MQTT: the Pi's settings and network, the flight controller's Wi-Fi network, the lines it gets.
{vm.runInContext('this.mq={boardLinks,hardwarePinClaims,linkMqtt,mqttLinkUrl}',ctx);const Q=ctx.mq;
 const M={boards:[{id:1,kind:'esp32',name:'FC',tasks:['core','tlm']},{id:2,kind:'pizero',name:'Pi',tasks:['nav','learn','super']}],wiring:{parts:{},boards:{}}};
 const parts=[{id:1,type:'motor',name:'M1',pos:[0,0,0]},{id:5,type:'sensor',kind:'imu',name:'imu',pos:[0,0,0]}];
 const errs=b=>A.hardwarePlan(M,parts,M.boards[b]).errors;
 assert.ok(Q.hardwarePinClaims(M,parts,M.boards[1]).some(c=>c.key==='linkTx'),'serial: the Pi UART is claimed');
 M.wiring.boards[2]={linkTransport:'mqtt'};
 assert.ok(!Q.hardwarePinClaims(M,parts,M.boards[1]).some(c=>c.key==='linkTx'),'MQTT: the Pi UART is free');
 assert.ok(errs(1).some(e=>e.includes('no network'))&&errs(1).some(e=>e.includes('broker\'s address')),'an original Pi Zero, no broker: refused');
 assert.ok(errs(0).some(e=>e.includes('Wi-Fi network FC joins')),'the flight controller needs its network');
 Object.assign(M.wiring.boards[2],{net:true,mqttHost:'192.168.1.100',mqttPrefix:'liftlab/a13'});M.wiring.boards[1]={wifiSsid:'KL-CAM'};
 assert.equal(errs(1).length,0,errs(1).join());assert.equal(errs(0).length,0,errs(0).join());
 const plan=A.hardwarePlan(M,parts,M.boards[0]),S=A.hardwareSettings(plan,{kind:'elrs',rate:250,ratio:4});
 assert.ok(S.includes('link_topic=liftlab/a13')&&S.includes('link=mqtt,192.168.1.100,1883')&&S.indexOf('radio=elrs,250,4')<S.indexOf('link=mqtt,192.168.1.100,1883'),'link lines, after the radio');
 assert.ok(plan.warnings.some(w=>w.includes('wifi=SSID,PASSWORD')),'says to set the password in the console');
 assert.equal(Q.mqttLinkUrl(M,M.boards[1]),'mqtt://192.168.1.100/liftlab/a13');M.wiring.boards[2].mqttPort=1884;assert.equal(Q.mqttLinkUrl(M,M.boards[1]),'mqtt://192.168.1.100:1884/liftlab/a13');
 const L=Q.boardLinks(M,parts)[0];assert.ok(L.transport==='mqtt'&&L.supported&&!L.wires.length&&L.ends[0].text.includes('KL-CAM'),'the link: no wires, its ends');
 for(const bad of [{mqttHost:'bad host'},{mqttPort:0},{mqttPrefix:'/x'},{mqttPrefix:'a/#'},{mqttBroker:'moon'}]){const keep={...M.wiring.boards[2]};Object.assign(M.wiring.boards[2],bad);assert.ok(errs(1).some(e=>e.startsWith('MQTT link')),JSON.stringify(bad));M.wiring.boards[2]=keep;}
 M.wiring.boards[1].wifiSsid='a,b';assert.ok(errs(0).some(e=>e.includes('Wi-Fi network')));M.wiring.boards[1].wifiSsid='KL-CAM';
 M.boards[1].kind='pizero2';delete M.wiring.boards[2].net;assert.ok(!errs(1).some(e=>e.includes('no network')),'a Zero 2 W has Wi-Fi');
 M.wiring.boards[2].linkTransport='serial';assert.ok(!A.hardwareSettings(A.hardwarePlan(M,parts,M.boards[0]),{kind:'elrs'}).some(l=>l.startsWith('link')),'serial: no link lines (older firmware)');}
{const W=JSON.parse(JSON.stringify(C));W.wiring.boards[1]={...W.wiring.boards[1]};const esp={...W,boards:[{...W.boards[0],kind:'esp32'},W.boards[1]]};vm.runInContext('this.fl={fcLinkPins,boardLinks}',ctx);const F=ctx.fl;
 esp.wiring.boards[1]={sda:21,scl:22};let pl=A.hardwarePlan(esp,parts,esp.boards[0]);assert.deepEqual({...F.fcLinkPins(esp,esp.boards[0])},{tx:1,rx:3,own:false,uart:'UART0 (shared with USB)'});assert.ok(!A.hardwareSettings(pl).some(l=>l.startsWith('link_uart')),'USB UART0: no link_uart line (older firmware)');
 esp.wiring.boards[1]={sda:21,scl:22,fcLinkTx:32,fcLinkRx:34};pl=A.hardwarePlan(esp,parts,esp.boards[0]);assert.equal(pl.errors.length,0,pl.errors.join());
 const S=A.hardwareSettings(pl);assert.ok(S.indexOf('link_uart=-1')<S.indexOf('motors=25,26,27,14')&&S.includes('link_uart=32,34'),'cleared first, set after');
 assert.ok(F.boardLinks(esp,parts)[0].wires[0].includes('GPIO 32 (TX)'),'the link\'s wires use the pins');assert.ok(A.hardwareOverview(esp,parts).groups.some(g=>g.rows.some(r=>/GPIO 34 \(RX\)/.test(r.connection))),'and the overview');
 {const was=ctx.radioCfg,e=()=>A.hardwarePlan({...esp,boards:[{...esp.boards[0],tasks:[...new Set([...esp.boards[0].tasks,'tlm'])]},...esp.boards.slice(1).map(b=>({...b,tasks:b.tasks.filter(t=>t!=='tlm')}))]},parts,{...esp.boards[0],tasks:[...new Set([...esp.boards[0].tasks,'tlm'])]}).errors;
  ctx.radioCfg={kind:'wifi',sta:0,channel:6,bind:'b'};assert.ok(e().some(x=>x.includes('don\'t both fit')),'Wi-Fi radio beside link_uart on a classic ESP32');
  ctx.radioCfg={kind:'elrs',rate:250,ratio:4};assert.ok(!e().some(x=>x.includes('don\'t both fit')),'ExpressLRS fits');ctx.radioCfg=was;}
 esp.wiring.boards[1].fcLinkTx=34;assert.ok(A.hardwarePlan(esp,parts,esp.boards[0]).errors.some(e=>e.startsWith('Companion link')),'an input-only pin can\'t send');
 esp.wiring.boards[1].fcLinkTx=25;assert.ok(A.hardwarePlan(esp,parts,esp.boards[0]).errors.some(e=>e.includes('overlap')),'a motor pin is taken');
 esp.wiring.boards[1]={sda:21,scl:22,fcLinkReset:true};assert.ok(A.hardwareSettings(A.hardwarePlan(esp,parts,esp.boards[0])).includes('link_uart=-1'),'back to USB: cleared once');
 const c3={...esp,boards:[{...esp.boards[0],kind:'c3'},esp.boards[1]]};c3.wiring={...esp.wiring,boards:{1:{sda:0,scl:1,fcLinkTx:4,fcLinkRx:5}}};assert.ok(A.hardwarePlan(c3,parts,c3.boards[0]).errors.some(e=>e.includes('no spare UART')));}
console.log('Companion link pin checks passed: UART0 by default, pins of its own, link_uart lines, wires and overview, conflicts, the C3.');
console.log('MQTT link wiring checks passed: the Pi UART freed, network and broker checks, the flight controller\'s Wi-Fi network, link= lines after the radio, URLs, the link card.');
