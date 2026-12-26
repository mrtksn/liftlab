'use strict';
// Board models and pinouts: the built-ins, a design's edits and its own models, what each pin is wired to, the
// warnings for pins a board doesn't bring out, and that it all travels with the design file.
const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const ctx=vm.createContext({console,atob,window:{addEventListener(){}},LAWS:{},RN_TASK_FORMULAS:{},Map,Set});
for(const file of ['math','defaults-data','types','rn-ops','rn-parse','rn-compile','rn-vm','rt-program','board-hardware','motor-models','power-models','motor-drivers','motor-wiring','hardware','driver-presets','boards','link','part-geometry','designs','software','board-pinouts']) vm.runInContext(fs.readFileSync('js/'+file+'.js','utf8'),ctx);
vm.runInContext('this.api={typeHeaders,TYPES,typeErrors,typesSetLayer,parsePinLine,boardModel,boardModelId,boardModelErrors,boardPinUses,boardPinoutSvg,boardGpioName,backPadLines,parseBackPads,hardwareBus,fcLinkPins,hardwarePlan,boardLinks,readDesignFile,ESP_PROFILES,boardGpio,boardLinux}',ctx);const A=ctx.api;
const j=x=>JSON.stringify(x);
// every built-in parses, lists no GPIO twice, and brings out only GPIOs its chip has
for(const kind of Object.keys(A.TYPES.boards))for(const [id,m] of Object.entries(A.typeHeaders(kind))){
  assert.equal(A.boardModelErrors(m).join(),"",id);
  for(const k of [kind]){const g=[...m.cols.flat(),...(m.back||[]).flat()].map(A.parsePinLine).filter(p=>p.gpio!==null).map(p=>p.gpio),P=A.ESP_PROFILES[k];
    if(P)for(const n of [...P.pins,...P.adc])assert.ok(g.includes(n)||k!=='esp32'||[37,38].includes(n),id+': GPIO '+n+' usable but not on the header');
    if(A.boardLinux(k))for(const n of A.boardGpio(k))assert.ok(g.includes(n),id+': GPIO '+n);}
}
assert.equal(j(A.parsePinLine('RX2=16')),j({label:'RX2',gpio:16,fn:'gpio'}));assert.equal(A.parsePinLine('VIN').fn,'5v');assert.equal(A.parsePinLine('GND').fn,'gnd');assert.equal(A.parsePinLine('3V3').fn,'3v3');assert.ok(Number.isNaN(A.parsePinLine('X=a').gpio));
const C={boards:[{id:1,kind:'esp32',name:'FC',tasks:['core']},{id:2,kind:'pizero',name:'Pi',tasks:['nav']}],wiring:{boards:{1:{sda:21,scl:22}},parts:{5:{board:1,driver:'mpu',address:0x68}}}};
const parts=[...Array.from({length:4},(_,i)=>({id:i+1,type:'motor',name:'M'+(i+1),pos:[0,0,0]})),{id:5,type:'sensor',kind:'imu',name:'IMU',pos:[0,0,0]}];
assert.equal(A.boardModelId(C,C.boards[0]),'esp32-devkit30');assert.equal(A.boardModelId(C,C.boards[1]),'pi-header40');
assert.equal(A.boardGpioName(C,C.boards[1],15),'pin 10 (GPIO 15)');assert.equal(A.boardGpioName(C,C.boards[0],16),'RX2 (GPIO 16)');
let U=A.boardPinUses(C,parts,C.boards[0]);
assert.ok(U.get(21)[0].text.startsWith('SDA → IMU')&&U.get(25)[0].text==='ESC signal → M1'&&U.get(1)[0].text==='TX → Pi pin 10 (GPIO 15)','pins in use, the link with the Pi\'s header pin');
assert.ok(U.get('3v3')[0].text.includes('IMU')&&U.get('gnd')[0].text.includes('Pi'),'supplies');
U=A.boardPinUses(C,parts,C.boards[1]);assert.equal(U.get(14)[0].text,'TX → FC RX0 (GPIO 3)');assert.equal(U.get(14)[0].kind,'tx');
assert.ok(A.boardLinks(C,parts)[0].wires[0].includes('pin 10 (GPIO 15)'),'the link\'s wires name the header pin');
const svg=A.boardPinoutSvg(C,parts,C.boards[0]);assert.ok(svg.startsWith('<svg')&&(svg.match(/pd-tag/g)||[]).length===4+2+2+2,'a tag per pin in use, one per supply');
// Moving Pi SDA across the header must leave every other connection on its pad.
const pi=C.boards[1],tof={id:6,name:'ToF',type:'sensor',kind:'tof'};
function piRows(sda){
  const design={...C,wiring:{boards:{...C.wiring.boards,2:{sda,scl:3}},parts:{...C.wiring.parts,6:{board:2}}}};
  const svg=A.boardPinoutSvg(design,[...parts,tof],pi);
  return [...svg.matchAll(/<line class="pd-lead pd-(\w+)" x1="([^"]+)" y1="([^"]+)"/g)].map(m=>m.slice(1));
}
const before=piRows(2),after=piRows(22);
assert.ok(before.some(([k])=>k==='v33')&&before.some(([k])=>k==='gnd'));
assert.notDeepEqual(before.find(([k])=>k==='sda'),after.find(([k])=>k==='sda'));
assert.deepEqual(before.filter(([k])=>k!=='sda'),after.filter(([k])=>k!=='sda'));
// The S3 has four equivalent grounds. Move only the IMU return to bottom left.
const s3={...C.boards[0],kind:'s3'},split={...C,boards:[s3,C.boards[1]],wiring:{...C.wiring,grounds:{'board:1>part:5':'pad:0:21'}}};
assert.equal(A.boardModel(split,s3).cols.flat().filter(p=>p.fn==='gnd').length,4);
const returns=A.boardPinoutSvg(split,parts,s3);
assert.match(returns,/pd-lead pd-gnd" x1="340" y1="493"[^]*?GND → IMU/);
assert.match(returns,/pd-lead pd-gnd" x1="438" y1="52"[^]*?Pi/);
// The S3 Super Mini: everything it suggests is on its edge holes; its back pads are on the drawing, each on a line of
// its own, and count as on the board. The editor's text gives the same pads back.
{const mini={...C.boards[0],kind:'s3mini'},D={...C,boards:[mini,C.boards[1]],wiring:{boards:{},parts:{}}},M=A.boardModel(D,mini),P=A.ESP_PROFILES.s3mini;
 const edge=M.cols.flat().map(p=>p.gpio),pads=M.back.flat();
 for(const n of [...P.i2c,...P.motors,...P.servos,...P.link,1,2])assert.ok(edge.includes(n),'GPIO '+n+' is suggested but not on an edge hole');
 for(const n of P.pins)assert.ok(A.ESP_PROFILES.s3.pins.includes(n),'GPIO '+n+': the S3 firmware refuses it');
 assert.equal(pads.filter(p=>p.gpio!==null).length,20);assert.equal(new Set(pads.map(p=>p.side+':'+p.line)).size,pads.length,'a line per pad on its side');
 assert.ok(Math.min(...pads.map(p=>p.line))>=M.front&&Math.max(...pads.map(p=>p.line))<M.lines);
 let plan=A.hardwarePlan(D,parts,mini);assert.equal(plan.errors.length,0,plan.errors.join());assert.ok(!plan.warnings.some(w=>w.includes('header')),plan.warnings.join());
 D.wiring.parts[1]={pin:17};plan=A.hardwarePlan(D,parts,mini);assert.ok(!plan.errors.length&&!plan.warnings.some(w=>w.includes('header')),'a back pad is on the board');
 assert.ok(A.boardPinoutSvg(D,parts,mini).includes('ESC signal → M1'));assert.equal(A.fcLinkPins(D,mini).uart,'UART0');
 const B=A.typeHeaders('s3mini')['esp32s3-supermini'];assert.equal(j(A.parseBackPads(A.backPadLines(B.back))),j(B.back));
 assert.ok(A.boardModelErrors({...B,back:[['X=4']]}).some(e=>e.includes('twice')));}
// a design's own model: the board uses it, pins it lacks are flagged
C.wiring.models={'custom-x':{label:'Tiny board',kinds:['esp32'],layout:'sides',top:'USB',cols:[['3V3','GND','D21=21','D22=22'],['25=25','26=26','27=27','1=1','3=3']]}};C.wiring.boards[1].model='custom-x';
assert.equal(A.boardModel(C,C.boards[0]).label,'Tiny board');
let plan=A.hardwarePlan(C,parts,C.boards[0]);assert.ok(plan.warnings.some(w=>w.includes('GPIO 14 isn\'t on FC\'s header')),plan.warnings.join());
// an edited built-in overrides it; a model for another chip isn't used
C.wiring.models['esp32-devkit30']={...A.typeHeaders('esp32')['esp32-devkit30'],label:'Edited',kinds:['esp32']};C.wiring.boards[1].model='esp32-devkit30';
assert.ok(A.boardModel(C,C.boards[0]).edited&&A.boardModel(C,C.boards[0]).label==='Edited');
C.wiring.boards[1].model='pi-header40';assert.equal(A.boardModelId(C,C.boards[0]),'esp32-devkit30','a Pi header on an ESP32 falls back');
assert.ok(A.boardModelErrors({label:'x',cols:[['A=4','B=4'],[]]}).some(e=>e.includes('twice')));assert.ok(A.boardModelErrors({label:'x',cols:[['A=x'],[]]}).length);
// a board of the user's own brings its headers in its definition, or takes a built-in one's; every built-in board but the ground computer has some
{const mine=JSON.parse(JSON.stringify(A.TYPES.boards.s3));Object.assign(mine,{id:'my-s3',label:'My S3',headers:{edge:{label:'Six pins',layout:'sides',top:'USB',cols:[['3V3','GND','A=4'],['B=5','C=17','D=18']]}}});
 assert.equal(A.typeErrors('board',mine).join(),'');A.typesSetLayer('library',{boards:{'my-s3':mine,'my-pi':{...JSON.parse(JSON.stringify(A.TYPES.boards.pi4)),id:'my-pi',label:'My Pi'}}});
 const D={boards:[{id:1,kind:'my-s3',name:'FC',tasks:['core']},{id:2,kind:'my-pi',name:'Pi',tasks:['nav']}],wiring:{boards:{},parts:{}}};
 assert.equal(A.boardModel(D,D.boards[0]).label,'Six pins');assert.equal(A.boardGpioName(D,D.boards[0],5),'B (GPIO 5)');assert.equal(A.boardModelId(D,D.boards[1]),'pi-header40');
 assert.match(A.typeErrors('board',{...mine,headers:{edge:{label:'x',cols:[['A=4','B=4'],[]]}}}).join(),/headers.edge: GPIO 4 is listed twice/);assert.match(A.typeErrors('board',{...mine,headers:'nope'}).join(),/headers: /);
 assert.match(A.typeErrors('board',{...mine,firmware:{...mine.firmware,encoders:9}}).join(),/firmware.encoders/);
 A.typesSetLayer('library',null);for(const [k,t] of Object.entries(A.TYPES.boards))assert.equal(Object.keys(A.typeHeaders(k)).length>0,!t.groundOnly,k);}
// it travels with the design
const d=A.readDesignFile(JSON.stringify({frame:.45,comps:parts,computers:C})).design;assert.equal(d.computers.wiring.models['custom-x'].label,'Tiny board');
console.log('Board pinout checks passed: built-in models against the chips, pin lines, the default model per board, pin uses and supplies, header pin names in the link, the drawing, a design\'s own and edited models, pins off the header, the design file.');
