'use strict';
// Exercise registered agent tools against the actual design/planning/persistence functions.
const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
let saves=0,resets=0,renders=0,stored;
const ctx=vm.createContext({console,atob,window:{addEventListener(){}},clamp:(v,a,b)=>Math.min(b,Math.max(a,v)),D2R:Math.PI/180,R2D:180/Math.PI,LAWS:{},RN_TASK_FORMULAS:{},PRESETS:{},Map,Set,
  agent:{cfg:{askFormulas:false}},undoKey:'',HW_UI:{drafts:new Map()},
  doReset(){resets++;},save(){saves++;stored=JSON.stringify(ctx.cfg);},renderComputers(){renders++;},syncFlightUi(){},
  structural(){ctx.save();},SENSOR_KINDS:{imu:'IMU',baro:'Baro',mag:'Compass'},
  sensorsOf:kind=>ctx.cfg.comps.filter(c=>c.type==='sensor'&&c.kind===kind),
  mkSensor:(kind,name,x,y,z)=>({id:Math.max(...ctx.cfg.comps.map(c=>c.id),0)+1,type:'sensor',kind,name,pos:[x,y,z]})});
for(const file of ['math','defaults-data','types','rn-ops','rn-parse','rn-compile','rn-vm','rt-program','board-hardware','motor-models','power-models','motor-drivers','motor-wiring','hardware','driver-presets','boards','jobs','link','part-geometry','designs','software','sim-extras','agent-tools','agent-hardware'])vm.runInContext(fs.readFileSync('js/'+file+'.js','utf8'),ctx);
vm.runInContext('this.api={AGENT_TOOLS,hardwareOwner,hardwarePart,fixComputers,DRIVER_PRESETS,readDesignFile};',ctx);
const A=ctx.api,T=A.AGENT_TOOLS,clone=x=>JSON.parse(JSON.stringify(x));
const base=()=>({boards:[{id:7,kind:'s3',name:'FC',tasks:['core']},{id:12,kind:'pizero',name:'Pi',tasks:['nav']}],ground:{kind:'s3',name:'Pilot'},radio:1,
  wiring:{parts:{1:{board:7,pin:4},5:{board:7,driver:'mpu',address:104},8:{board:12,port:'/dev/ttyUSB0'}},boards:{7:{sda:15,scl:16},12:{linkPort:'/dev/serial0'}}}});
const parts=()=>[...Array.from({length:4},(_,i)=>({id:i+1,type:'motor',name:'M'+(i+1),pos:[0,0,0]})),...['imu','baro','mag','fix'].map((kind,i)=>({id:i+5,type:'sensor',kind,name:kind,pos:[0,0,0]}))];
function reset(){ctx.cfg={frame:{mass:.45},comps:parts(),computers:base()};ctx.HW_UI.drafts.clear();ctx.agent.cfg.askFormulas=false;}
function run(name,args={}){return T[name].run(args,{});}
function unchanged(fn,pattern){const before=JSON.stringify(ctx.cfg),n=saves;assert.throws(fn,pattern);assert.equal(JSON.stringify(ctx.cfg),before,'failed edit must be atomic');assert.equal(saves,n);}
async function main(){
  reset();
  assert.deepEqual(clone(run('get_computers').boards.map(b=>b.id)),[7,12]);
  assert.equal(run('get_computers').ground_board_kinds.mac,'Mac or PC');
  assert.equal(run('get_computers').boards[0].flight_loop_hz,1000);
  const wiring=clone(ctx.cfg.computers.wiring);
  run('set_computers',{boards:[{id:12,name:'Navigator',kind:'pi4',tasks:['nav']},{id:7,name:'Controller',kind:'s3',tasks:['core']}]});
  assert.deepEqual(clone(ctx.cfg.computers.boards.map(b=>b.id)),[12,7]);assert.deepEqual(clone(ctx.cfg.computers.wiring),wiring);
  assert.equal(A.hardwareOwner(ctx.cfg.computers,ctx.cfg.comps[0]).id,7);assert.equal(A.hardwareOwner(ctx.cfg.computers,ctx.cfg.comps[7]).id,12);
  assert.equal(run('get_install_settings',{board:7}).ready,true);
  // Older callers that supply exact names keep IDs, including a chip change.
  run('set_computers',{boards:[{name:'Controller',kind:'esp32',tasks:['core']},{name:'Navigator',kind:'pizero2',tasks:['nav']}]});
  assert.deepEqual(clone(ctx.cfg.computers.boards.map(b=>b.id)),[7,12]);
  unchanged(()=>run('set_computers',{boards:[{id:99,kind:'s3',tasks:['core']}]}),/Unknown board id/);
  unchanged(()=>run('set_computers',{boards:[{id:7,kind:'s3',tasks:['core']},{id:12,kind:'s3',tasks:['core']}]}),/duplicate task/);
  unchanged(()=>run('set_computers',{boards:[{id:7,kind:'s3',tasks:['core','nav']}]}),/cannot run/);
  unchanged(()=>run('set_computers',{boards:[{id:7,kind:'s3',tasks:[]}]}),/Assign core/);
  run('set_computers',{boards:[{id:7,name:'C3',kind:'c3',tasks:['core']}]});
  assert.equal(run('get_computers').boards[0].flight_loop_hz,250);
  // No nextBoardId: deleting/replacing a board must never revive its saved connections.
  reset();
  let result=run('set_computers',{boards:[{id:7,name:'FC',kind:'s3',tasks:['core']},{name:'New Pi',kind:'pi4',tasks:['nav']}]});
  assert.deepEqual(clone(result.removed_board_ids),[12]);assert.ok(result.boards[1].id>12);
  assert.equal(A.hardwareOwner(ctx.cfg.computers,ctx.cfg.comps[7]),null);
  assert.ok(run('get_wiring_overview').unassigned.some(c=>c.device==='fix'));
  console.log('Agent board regression: IDs survive rename/reorder/chip edits; deleted IDs are never reused.');

  reset();
  assert.equal(run('get_hardware',{board:7}).parts[0].assignment,'explicit');
  assert.equal(run('get_hardware',{board:7}).parts[1].assignment,'automatic');
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{pin:5}}]}),/Wiring not changed/);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{pin:5}},{id:2,fields:{pin:16}}]}),/Wiring not changed/);
  result=run('set_hardware',{parts:[{id:1,fields:{pin:5,driver:'brushed',maxDuty:65}},{id:'M2',fields:{pin:4}}],boards:[{id:7,fields:{brushedHz:12000,batteryPin:1,batteryDivider:10}}]});
  assert.equal(result.ready_to_install,true);assert.equal(ctx.cfg.computers.wiring.parts[1].pin,5);assert.equal(ctx.cfg.computers.wiring.parts[2].pin,4);
  const install=run('get_install_settings',{board:'FC'});
  for(const line of ['set motors=5,4,6,7','set motor_driver=1,0,0,0','set motor_max=65,100,100,100','set brushed_hz=12000','set battery=1,10','save','reboot'])assert.ok(install.settings.includes(line),line);assert.ok(!install.settings.some(l=>/^set (crsf|radio|level|vref)=/.test(l)),'nothing about flying');
  assert.match(run('get_wiring_overview',{board:7}).groups[0].rows.find(r=>r.device==='M1').connection,/GPIO 5.*MOSFET/);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{driver:'hbridge'}}],draft:true}),/unsupported driver/);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{maxDuty:0}}]}),/duty limit/);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{pin:'8'}}]}),/expected integer/);
  unchanged(()=>run('set_hardware',{boards:[{id:7,fields:{typo:1}}]}),/unknown field/);
  unchanged(()=>run('set_hardware',{boards:[{id:7,fields:{batteryPin:-2}}]}),/invalid GPIO/);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{board:'missing'}}],draft:true}),/Unknown or ambiguous board/);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{board:'ground'}}]}),/Unknown or ambiguous board/);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{board:12,pin:18}}]}),/distributed outputs/);
  result=run('set_hardware',{parts:[{id:1,fields:{board:'off'}}],draft:true});assert.equal(result.ready_to_install,false);
  assert.equal(run('get_install_settings',{board:7}).ready,false);assert.equal(run('get_install_settings',{board:7}).settings,undefined);
  // A pre-existing error does not prevent unrelated repairs; install still remains blocked.
  result=run('set_hardware',{boards:[{id:7,fields:{brushedHz:15000}}]});assert.equal(result.ready_to_install,false);
  unchanged(()=>run('set_hardware',{parts:[{id:1,fields:{board:'auto',driver:'pwm'}}]}),/overlap/);
  run('set_hardware',{parts:[{id:1,fields:{board:'auto',driver:'pwm'}},{id:2,fields:{pin:5}}]});
  assert.equal(ctx.cfg.computers.wiring.parts[1].board,undefined);assert.equal(ctx.cfg.computers.wiring.parts[1].pin,undefined);
  assert.equal(A.hardwarePart(ctx.cfg.computers,ctx.cfg.comps[0],ctx.cfg.comps).pin,4);
  console.log('Agent wiring checks: atomic edits/conflicts, mixed MOSFET settings and disconnected draft reporting.');

  reset();
  run('set_hardware',{parts:[{id:8,fields:{port:'/dev/serial0'}}],boards:[{id:12,fields:{linkPort:'/dev/ttyUSB2'}}]});
  const pi=run('get_install_settings',{board:12});assert.equal(pi.linkPort,'/dev/ttyUSB2');assert.equal(pi.gps[0].port,'/dev/serial0');
  unchanged(()=>run('set_hardware',{boards:[{id:12,fields:{linkPort:'/dev/serial0'}}]}),/already used/);
  console.log('Agent auxiliary checks: Pi serial settings and duplicate-port rejection.');

  reset();ctx.cfg.comps=ctx.cfg.comps.filter(c=>c.type!=='sensor');
  run('apply_hardware_preset',{board:7,preset:'10dof'});
  const sensors=ctx.cfg.comps.filter(c=>c.type==='sensor');assert.equal(sensors.length,3);
  assert.deepEqual(sensors.map(c=>ctx.cfg.computers.wiring.parts[c.id].driver),['mpu','bmp180','hmc']);
  assert.deepEqual(sensors.map(c=>ctx.cfg.computers.wiring.parts[c.id].address),[104,119,30]);
  const before=JSON.stringify(ctx.cfg);assert.throws(()=>run('apply_hardware_preset',{board:12,preset:'10dof'}),/flight-core ESP/);assert.equal(JSON.stringify(ctx.cfg),before);
  reset();
  await run('set_driver_code',{board:7,preset:'10dof'});assert.equal(ctx.cfg.computers.wiring.boards[7].driverCode,A.DRIVER_PRESETS['10dof'].code);
  let code='',offset=0,chunk;
  do {chunk=run('get_driver_code',{board:7,offset,length:2000});assert.ok(JSON.stringify(chunk).length<6000);code+=chunk.code;offset=chunk.next_offset;}while(offset!==null);
  assert.equal(code,A.DRIVER_PRESETS['10dof'].code);
  unchanged(()=>run('get_driver_code',{board:7,offset:-1}),/Invalid source/);
  ctx.HW_UI.drafts.set(7,'unsaved work');const source=ctx.cfg.computers.wiring.boards[7].driverCode;
  await assert.rejects(run('set_driver_code',{board:7,code:'// replacement'}),/unsaved C editor draft/);assert.equal(ctx.cfg.computers.wiring.boards[7].driverCode,source);
  ctx.HW_UI.drafts.clear();ctx.agent.cfg.askFormulas=true;ctx.agentRenderFeed=()=>{};
  const item={},pending=T.set_driver_code.run({board:7,code:'// approved'},item);assert.ok(item.confirm);item.confirm.resolve(false);
  assert.equal((await pending).error,'the person declined this change');assert.equal(ctx.cfg.computers.wiring.boards[7].driverCode,source);
  const approved={},saving=T.set_driver_code.run({board:7,code:'// approved'},approved);approved.confirm.resolve(true);assert.equal((await saving).compiled,false);
  assert.equal(JSON.parse(stored).computers.wiring.boards[7].driverCode,'// approved');
  const race={},racing=T.set_driver_code.run({board:7,code:'// racing'},race);ctx.HW_UI.drafts.set(7,'new draft');race.confirm.resolve(true);await assert.rejects(racing,/unsaved C editor draft/);
  ctx.HW_UI.drafts.clear();ctx.agent.cfg.askFormulas=false;
  await assert.rejects(run('set_driver_code',{board:7,code:'x'.repeat(65537)}),/64 KB/);
  await assert.rejects(run('set_driver_code',{board:7,code:'x',preset:'10dof'}),/exactly one/);
  await assert.rejects(run('set_driver_code',{board:12,preset:'10dof'}),/flight-core ESP/);
  await run('set_driver_code',{board:7,code:'// control characters\n'+'\u0001'.repeat(3000)});
  assert.ok(JSON.stringify(run('get_driver_code',{board:7,length:2000})).length<6000);
  run('set_hardware',{parts:[{id:5,fields:{driver:'custom',address:104}},{id:6,fields:{driver:'bmp180'}},{id:7,fields:{driver:'hmc',bias:'1,2,3',scale:'1,1,1'}}]});
  assert.ok(run('get_install_settings',{board:7}).settings.includes('set imu=3,104'));assert.ok(run('get_hardware',{board:7}).warnings.some(w=>w.includes('rebuild firmware')));
  const design=A.readDesignFile(JSON.stringify({frame:.45,comps:ctx.cfg.comps,computers:ctx.cfg.computers})).design;
  assert.equal(design.computers.wiring.boards[7].driverCode,ctx.cfg.computers.wiring.boards[7].driverCode);
  assert.equal(design.computers.wiring.parts[5].driver,'custom');
  console.log('Agent driver checks: 10DOF additions, source chunking/persistence, confirmation and draft protection.');

  const html=fs.readFileSync('index.html','utf8');assert.ok(html.indexOf('js/agent-tools.js')<html.indexOf('js/agent-hardware.js'));assert.ok(html.indexOf('js/agent-hardware.js')<html.indexOf('js/agent-ui.js'));
  const prompt=fs.readFileSync('js/agent.js','utf8');for(const name of ['get_hardware','set_hardware','get_install_settings','set_driver_code','get_wiring_overview'])assert.ok(prompt.includes(name));
  assert.ok(saves>0&&resets>0&&renders>0);assert.match(vm.runInContext('undoKey',ctx),/wiring|computers/);
  // The ESC configuration, through the agent's hardware tools.
  reset();
  assert.deepEqual(clone(run('get_hardware').esc_presets.toyStop),'Toy-drone arm ESC · 490 Hz with a stop pulse');
  run('set_hardware',{boards:[{id:7,fields:{esc_preset:'toyStop'}}]});
  let fc=run('get_hardware',{board:7});assert.equal(fc.esc.preset,'toyStop');assert.equal(fc.settings.escStop,550);assert.equal(fc.esc.stop_duty_pct,26.9);
  run('set_hardware',{boards:[{id:7,fields:{esc_preset:'standard',escHz:300}}]});fc=run('get_hardware',{board:7});assert.equal(fc.esc.preset,'custom');assert.equal(fc.settings.escStop,0);assert.equal(fc.settings.escHz,300);
  unchanged(()=>run('set_hardware',{boards:[{id:7,fields:{esc_preset:'nope'}}]}),/esc_preset/);
  unchanged(()=>run('set_hardware',{boards:[{id:7,fields:{escStop:1200}}]}),/stop pulse/);
  // joints: a bridge's chip and its inputs, an encoder, the buses
  reset();ctx.cfg.comps.push({id:20,type:'joint',name:'Wheel',mtype:'gearmotor',counts:1320,pos:[0,0,0]},{id:21,type:'joint',name:'Hip',mtype:'damiao',pos:[0,0,0]},{id:22,type:'joint',name:'Flap',mtype:'servo',pos:[0,0,0]});
  assert.ok(clone(run('get_hardware').driver_chips.gearmotor).includes('tb6612'));
  run('set_hardware',{parts:[{id:20,fields:{driver:'tb6612',pin:9,pinB:10,pinC:11,encA:13,encB:14}}],boards:[{id:7,fields:{canTx:17,canRx:18,canBaud:500000}}]});
  fc=run('get_hardware',{board:7});const wheel=fc.parts.find(p=>p.id===20);assert.deepEqual([wheel.driver,wheel.pin,wheel.pinB,wheel.pinC,wheel.encA,wheel.encB],['tb6612',9,10,11,13,14]);
  assert.deepEqual(clone(fc.claims.filter(c=>c.key.startsWith('can')).map(c=>[c.name,c.pin])),[['CAN bus RX',18],['CAN bus TX',17]]);
  assert.match(run('get_wiring_overview',{board:7}).groups[0].rows.find(r=>r.device==='Wheel').connection,/GPIO 9 → PWM; GPIO 10 → IN1; GPIO 11 → IN2/);
  for(const line of ['set drives=3,5','set enc_counts=1320','set can=17,18,500'])assert.ok(run('get_install_settings',{board:7}).settings.includes(line),line);
  unchanged(()=>run('set_hardware',{parts:[{id:20,fields:{driver:'nope'}}]}),/unsupported driver nope; one of drv8833/);
  unchanged(()=>run('set_hardware',{parts:[{id:21,fields:{pin:5}}]}),/unknown field pin/);unchanged(()=>run('set_hardware',{parts:[{id:22,fields:{driver:'drv8833'}}]}),/unknown field driver/);
  unchanged(()=>run('set_hardware',{parts:[{id:20,fields:{pinB:4}}]}),/overlap|used twice|Wiring not changed/);
  run('set_hardware',{parts:[{id:20,fields:{board:'auto'}}]});assert.deepEqual(Object.keys(ctx.cfg.computers.wiring.parts[20]),['driver']);   // (its pins picked for it again)
  run('set_hardware',{parts:[{id:22,fields:{board:7}}],draft:true});assert.equal(ctx.cfg.computers.wiring.parts[22].pin,-1);

  const agentPrompt=fs.readFileSync('js/agent.js','utf8');assert.ok(agentPrompt.includes('stop pulse')&&agentPrompt.includes('camera'));
  console.log('Agent hardware support checks passed. No physical-board APIs are called by these tools.');
}
main().catch(e=>{console.error(e);process.exitCode=1;});
