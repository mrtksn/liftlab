#!/usr/bin/env node
'use strict';
// Shared-world flight, runtime/UI isolation, selection, collisions and persistence.
const assert=require('assert');
const {serve,launch}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));let browser;
try{
 browser=await launch({args:['--enable-gpu']});
 const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
 page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});
 await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
 await page.goto(process.env.LIVE_URL || 'http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
 await page.waitForFunction(()=>fleet.ready && brt.ready);
 const ids=await page.evaluate(()=>{
  running=false;const a=fleet.selected,b=fleetCreate('quadx');running=false;
  withDrone(a,()=>{S.p=[-1,0,2];S.q=[1,0,0,0];});withDrone(b,()=>{S.p=[1,0,2];S.q=[1,0,0,0];});
  a.name='First craft';b.name='Second craft';fleetRenderSelector();fleetSave();return[a.id,b.id];
 });
 await page.selectOption('#droneSelect','');await page.waitForTimeout(250);
 assert(await page.evaluate(()=>!fleet.selected&&$('#airframe').hidden&&$('#telemetry').hidden&&$('#worldSide').hidden&&$('#worldObject').hidden&&!$('#rtab-world')),'World selection/sidebar state wrong');
 assert(await page.evaluate(()=>$('.view').clientWidth>innerWidth*.9&&!$('#resetBtn').disabled&&$('#resetBtn').getAttribute('aria-label')==='Reset all drones'&&$('#tEdit').hidden),'World canvas/controls wrong');
 assert(await page.evaluate(()=>{const old=envr.sensorEffects;try{for(const auto of [true,false]){const field=flightPhysicsFields({id:'regression-battery',type:'mass',battery:true,batteryAutoMass:auto});envr.sensorEffects=!auto;syncSp();if(field.querySelector('input[type=checkbox]').checked!==auto)return false;}return true;}finally{envr.sensorEffects=old;syncSp();}}),'World sensor setting changed battery mass-scaling checkbox');
 const before=await page.evaluate(()=>({targets:fleet.drones.map(d=>({...d.state.setpoint})),undo:undo.i}));
 for(const key of ['ArrowUp','Space','h','g','e','p','t','r','3'])await page.keyboard.press(key);
 await page.keyboard.press('Meta+z');await page.keyboard.press('Control+z');
 assert.deepStrictEqual(await page.evaluate(()=>({targets:fleet.drones.map(d=>({...d.state.setpoint})),undo:undo.i})),before,'World keyboard controlled retained drone');
 assert(await page.evaluate(()=>!editMode&&!poke.src&&fleet.drones.every(d=>!d.state.pilot.held.size)),'World controls left held state');
 // The world's settings are in the Map editor. Restore them without replacing craft designs or their targets.
 await page.locator('#viewWorld').click();assert(await page.evaluate(()=>!$('#worldSide').hidden&&!$('#worldObject').hidden&&$('#airframe').hidden),'The Map editor has no panels without a drone');
 await page.locator('#tabWorldMap').click();assert.deepStrictEqual(await page.locator('#mapList .comp-name').allTextContents(),['Open field','Parkour city','Full-scale city','Courtyard'],'The maps are not listed');
 const defaultsBefore=await page.evaluate(()=>({designs:fleet.drones.map(d=>withDrone(d,designSnap)),targets:fleet.drones.map(d=>({...d.state.setpoint})),selected:fleet.selected,running}));
 await page.evaluate(()=>{applyTerrain('parkour',42);Object.assign(envr,{wind:8,windDir:90,turb:1,spread:3,texture:0,light:0,ambient:-10,pressure:90000,sensorEffects:true,rotorSamples:1});syncSp();for(const d of fleet.drones)withDrone(d,()=>{S.t=9;});});
 await page.locator('#mapReset').click();
 assert.deepStrictEqual(await page.evaluate(()=>({...envr})),await page.evaluate(()=>({...DEFAULT_ENVIRONMENT})),'Reset map missed an environment setting');
 assert(await page.evaluate(()=>terrain.kind==='parkour'&&terrain.seed===1&&$('#terrainSel').value==='parkour'&&fleet.drones.every(d=>d.state.S.t===0)),'Default terrain/respawn wrong');
 assert(await page.evaluate(()=>+$('#sp-wind-n').value===0&&+$('#sp-ambient-n').value===25&&+$('#air-pressure-n').value===101325&&!$('#flight-sensor-effects').checked&&$('#flight-rotor-samples').value==='5'),'Default fields stale');
 assert.deepStrictEqual(await page.evaluate(()=>({designs:fleet.drones.map(d=>withDrone(d,designSnap)),targets:fleet.drones.map(d=>({...d.state.setpoint})),selected:fleet.selected,running})),defaultsBefore,'Reset map replaced drone settings or selection');
 await page.evaluate(()=>{for(const d of fleet.drones)withDrone(d,()=>{S.t=7;});envr.wind=3;syncSp();});
 await page.locator('#mapReset').click();assert(await page.evaluate(()=>fleet.drones.every(d=>d.state.S.t===7)),'Environment defaults reset unchanged-terrain flights');
 assert(await page.evaluate(()=>{const saved=JSON.parse(localStorage.getItem('liftlab-world-v1'));return saved.terrain.kind==='parkour'&&saved.terrain.seed===1&&JSON.stringify(saved.environment)===JSON.stringify(DEFAULT_ENVIRONMENT)&&saved.selected===null;}),'Reset map not persisted');
 console.log('Reset map: all environment controls, initial terrain, preserved designs/targets/selection and environment-only flights');
 // A map that comes as a file (defaults/maps): opened from the list, it stays as it comes; what is changed on it is kept as another
 const made=()=>page.evaluate(()=>({open:maps.current,n:worldObjects.list.length,there:worldObjects.list.every(o=>o.base&&o.triangles?.length),changed:mapChanged(),state:$('#mapState').textContent,save:!$('#mapSave').disabled,own:maps.list.length,mine:objectLibrary.list.length}));
 const opened=()=>page.waitForFunction(()=>maps.current==='made-courtyard'&&!maps.busy&&worldObjects.list.length&&worldObjects.list.every(o=>!o.loading));
 const library=(await made()).mine;await page.locator('[data-map="made-courtyard"]').click();await opened();
 const asItComes={open:'made-courtyard',n:20,there:true,changed:false,state:'built in',save:false,own:0,mine:library};assert.deepStrictEqual(await made(),asItComes,'The courtyard did not open as it comes');
 await page.evaluate(()=>{const o=worldObjects.list.find(o=>o.name==='Fountain');o.pos[0]+=.5;placeGroup(o);worldObjectsChanged();mapStateSync();});assert.strictEqual((await made()).state,'not saved','A changed built-in map says it is as it comes');
 await page.evaluate(()=>mapSave('My yard',true));assert(await page.evaluate(()=>maps.list.length===1&&maps.list[0].name==='My yard'&&maps.list[0].files.length===16&&maps.current===maps.list[0].id),'The changed courtyard was not kept as another map');
 await page.evaluate(async()=>{const id=maps.current;await mapSelect('made-courtyard');await mapDbDo('readwrite',s=>s.delete(id));maps.list=[];mapUiSync();});await opened();assert.deepStrictEqual(await made(),asItComes,'The courtyard came back changed');
 await page.evaluate(()=>mapSelect('parkour'));console.log('A map from a file: opened, changed, kept as another, and as it comes again');
 await page.locator('#tabWorldEnvironment').click();assert(await page.locator('#paneWorldMap').isHidden(),'World tabs wrong');
 await page.locator('#sp-wind-n').fill('2');await page.locator('#sp-wind-n').dispatchEvent('input');
 assert(await page.evaluate(()=>envr.wind===2&&JSON.parse(localStorage.getItem('liftlab-world-v1')).environment.wind===2),'World setting did not save');
 assert.deepStrictEqual(await page.evaluate(()=>fleet.drones.map(d=>({...d.state.setpoint}))),before.targets,'World settings changed drone targets');
 assert(await page.evaluate(i=>undo.i===i,before.undo),'World settings added retained-drone undo');
 await page.locator('#viewSim').click();assert(await page.evaluate(()=>!fleet.selected&&$('#worldSide').hidden&&$('#worldEditBar').hidden&&$('#newMap').offsetParent===null&&$('#terrainSel').offsetParent!==null),'Leaving the Map editor selected a drone or left its tools');
 await page.evaluate(()=>{envr.wind=0;save();cam.target.set(0,0,2);cam.dist=4;cam.az=.7;cam.el=1.3;fleetScene();renderer.render(scene,camera);});await page.waitForTimeout(100);
 const dronePoint=async id=>page.evaluate(id=>{
  fleetScene();renderer.render(scene,camera);const r=vpEl.getBoundingClientRect(),d=fleet.drones.find(d=>d.id===id),candidates=[];
  d.graphics.drone.traverse(o=>{if(solidVisible(o)){const p=new THREE.Box3().setFromObject(o).getCenter(new THREE.Vector3()).project(camera);candidates.push({x:r.left+(p.x+1)*r.width/2,y:r.top+(1-p.y)*r.height/2});}});
  return candidates.find(p=>p.x>r.left&&p.x<r.right&&p.y>r.top&&p.y<r.bottom&&fleetHit({clientX:p.x,clientY:p.y})===d);
 },id);
 // Tap R is selected-only; a hold resets the fleet once. The Reset button does the same.
 await page.evaluate(()=>{running=false;fleetSelect(fleet.drones[0].id);fleet.time=12;for(const d of fleet.drones)withDrone(d,()=>{S.t=9;S.crashed='test';S.batt.soc=.1;});});
 await page.locator('#viewWorld').focus();await page.keyboard.press('r');
 assert.deepStrictEqual(await page.evaluate(()=>fleet.drones.map(d=>d.state.S.t)),[0,9],'Tap R reset wrong drone');
 assert(await page.evaluate(()=>fleet.time===12),'Tap R reset world clock');
 await page.evaluate(()=>{for(const d of fleet.drones)withDrone(d,()=>{S.t=7;});});
 const resetDesigns=await page.evaluate(()=>({selected:fleet.selected.id,configs:fleet.drones.map(d=>withDrone(d,designSnap)),targets:fleet.drones.map(d=>({...d.state.setpoint})),environment:{...envr},running,editMode}));
 await page.keyboard.down('r');await page.waitForTimeout(250);assert(await page.evaluate(()=>fleet.drones.every(d=>d.state.S.t===7)),'Hold reset prematurely');
 await page.waitForTimeout(500);assert(await page.evaluate(()=>fleet.time===0&&fleet.drones.every(d=>d.state.S.t===0&&!d.state.S.crashed&&d.state.S.batt.soc>.9)),'Hold R did not reset entire fleet');
 assert.deepStrictEqual(await page.evaluate(()=>({selected:fleet.selected.id,configs:fleet.drones.map(d=>withDrone(d,designSnap)),targets:fleet.drones.map(d=>({...d.state.setpoint})),environment:{...envr},running,editMode})),resetDesigns,'Fleet reset changed design/selection/environment/pause');
 await page.evaluate(()=>{for(const d of fleet.drones)withDrone(d,()=>{S.t=3;});});await page.waitForTimeout(700);await page.keyboard.up('r');
 assert(await page.evaluate(()=>fleet.drones.every(d=>d.state.S.t===3)),'Hold R repeated or reset selected on release');
 await page.keyboard.down('r');await page.evaluate(()=>window.dispatchEvent(new Event('blur')));await page.waitForTimeout(700);await page.keyboard.up('r');assert(await page.evaluate(()=>fleet.drones.every(d=>d.state.S.t===3)),'Blur did not cancel R');
 await page.keyboard.down('r');await page.evaluate(()=>fleetSelect(fleet.drones[1].id));await page.waitForTimeout(700);await page.keyboard.up('r');assert(await page.evaluate(()=>fleet.drones.every(d=>d.state.S.t===3)),'Selection did not cancel R');
 await page.evaluate(()=>{openSet.add('frame');renderComps();});await page.keyboard.down('r');await page.locator('#frameMass-n').focus();await page.waitForTimeout(700);await page.keyboard.up('r');assert(await page.evaluate(()=>fleet.drones.every(d=>d.state.S.t===3)),'Typing focus did not cancel R');
 await page.locator('#frameMass-n').focus();await page.keyboard.down('r');await page.waitForTimeout(700);await page.keyboard.up('r');assert(await page.evaluate(()=>fleet.drones.every(d=>d.state.S.t===3)),'Typing triggered fleet reset');
 await page.evaluate(()=>{agent.busy=true;if(fleetResetAll())throw Error('Fleet reset bypassed AI lock');agent.busy=false;fleet.pendingEdits=1;if(fleetResetAll())throw Error('Fleet reset bypassed design lock');fleet.pendingEdits=0;DL.ws={};if(fleetResetAll())throw Error('Fleet reset reached real-drone connection');DL.ws=null;});
 const times=()=>page.evaluate(()=>fleet.drones.map(d=>d.state.S.t)),flown=()=>page.evaluate(()=>{for(const d of fleet.drones)withDrone(d,()=>{S.t=5;});});
 await page.evaluate(()=>fleetSelect(fleet.drones[0].id));await flown();await page.locator('#resetBtn').click();assert.deepStrictEqual(await times(),[0,5],'Reset button reset the wrong drone');
 await flown();await page.locator('#resetBtn').hover();await page.mouse.down();await page.waitForTimeout(750);assert.deepStrictEqual(await times(),[0,0],'Holding the Reset button missed a drone');
 await flown();await page.mouse.up();await page.waitForTimeout(100);assert.deepStrictEqual(await times(),[5,5],'Letting go of a held Reset button reset again');
 await page.locator('#resetBtn').click();assert.deepStrictEqual(await times(),[0,5],'The click after a hold was lost');
 await flown();await page.selectOption('#droneSelect','');await page.locator('#resetBtn').click();assert(await page.evaluate(()=>!fleet.selected&&fleet.drones.every(d=>d.state.S.t===0)),'Reset with no drone selected missed one');
 await page.evaluate(()=>{for(const d of fleet.drones)withDrone(d,()=>{S.t=4;});});await page.keyboard.down('r');await page.waitForTimeout(750);await page.keyboard.up('r');assert(await page.evaluate(()=>!fleet.selected&&fleet.drones.every(d=>d.state.S.t===0)),'Hold R in world view failed');
 await page.waitForFunction(()=>fleet.drones.every(d=>d.state.brt.ready));await page.evaluate(async()=>{for(let n=0;n<10;n++){fleetStep(400);await new Promise(r=>setTimeout(r,0));}if(fleet.drones.some(d=>d.state.S.crashed||!d.state.brt.rt?.tel||Math.abs(d.state.S.t-fleet.time)>1e-6))throw Error('Fleet did not resume synchronized flight after reset');});
 await page.evaluate(()=>{withDrone(fleet.drones[0],()=>{S.p=[-1,0,2];});withDrone(fleet.drones[1],()=>{S.p=[1,0,2];});cam.target.set(0,0,2);cam.dist=4;cam.az=.7;cam.el=1.3;fleetScene();renderer.render(scene,camera);});
 console.log('Tap/hold/repeat/cancel/typing R, simultaneous fleet reset, shared clock and the Reset button');
 let point=await dronePoint(ids[0]);assert(point,'No visible clickable craft');await page.mouse.move(point.x,point.y);
 await page.waitForFunction(()=>!$('#droneHover').hidden&&$('#droneHover').textContent.includes('First craft'));
 assert(await page.evaluate(()=>fleetHoverOutline.visible&&vpEl.classList.contains('selectable')),'Hover outline/cursor missing');
 await page.mouse.click(point.x,point.y);await page.waitForTimeout(200);
 assert(await page.evaluate(id=>fleet.selected?.id===id&&!$('#airframe').hidden&&$('#worldSide').hidden,ids[0]),'Hover craft click failed');
 assert(await page.locator('#targetFields').count()===1&&!await page.locator('#spWind').isVisible(),'Target/world ownership wrong');
 // Empty bottom-middle avoids HUD, controls and the settings overlay.
 const empty=async()=>page.evaluate(()=>{const r=vpEl.getBoundingClientRect();for(const y of [.55,.65,.45])for(const x of [.15,.85,.25,.75]){const p={x:r.left+x*r.width,y:r.top+y*r.height};if(!fleetHit({clientX:p.x,clientY:p.y})&&document.elementFromPoint(p.x,p.y)===renderer.domElement)return p;}throw Error('No empty viewport point');});
 let blank=await empty();await page.mouse.move(blank.x,blank.y);await page.waitForTimeout(100);assert(await page.locator('#droneHover').isHidden(),'Hover did not clear');
 // A drag that comes back to its original empty position must not deselect.
 await page.mouse.down();await page.mouse.move(blank.x+35,blank.y+10);await page.mouse.move(blank.x,blank.y);await page.mouse.up();
 assert(await page.evaluate(id=>fleet.selected?.id===id,ids[0]),'Return-to-origin orbit deselected');
 await page.mouse.click(blank.x,blank.y);await page.waitForTimeout(200);assert(await page.evaluate(()=>fleet.selected===null),'Empty click did not deselect');
 const target=await page.evaluate(()=>cam.target.toArray());await page.evaluate(()=>{fleet.drones[0].state.S.p[0]+=2;fleetScene();});
 assert.deepStrictEqual(await page.evaluate(()=>cam.target.toArray()),target,'World camera followed retained drone');
 await page.selectOption('#droneSelect',ids[1]);await page.waitForTimeout(200);
 // Pinch and cancellation retain selection.
 await page.evaluate(()=>{
  const r=vpEl.getBoundingClientRect(),send=(type,id,x,y)=>vpEl.dispatchEvent(new PointerEvent(type,{pointerId:id,pointerType:'touch',clientX:r.left+x,clientY:r.top+y,bubbles:true}));
  // Synthetic pointer capture is unavailable; let normal handlers ignore it while testing capture bookkeeping.
  const capture=vpEl.setPointerCapture;vpEl.setPointerCapture=()=>{};
  try{send('pointerdown',41,300,300);send('pointerdown',42,320,300);send('pointerup',42,320,300);send('pointerup',41,300,300);send('pointerdown',43,300,300);send('pointercancel',43,300,300);}finally{vpEl.setPointerCapture=capture;}
 });assert(await page.evaluate(id=>fleet.selected?.id===id,ids[1]),'Pinch/cancel deselected');
 // Leaving Edit saves/rebuilds the same drone and releases controls.
 await page.locator('#tEdit').click();await page.waitForTimeout(100);
 const handle=await page.evaluate(()=>{
  selectComp(actuators()[0].id);fleetScene();renderer.render(scene,camera);const r=vpEl.getBoundingClientRect();
  for(const o of handleMeshes){let visible=true;for(let p=o;p;p=p.parent)if(!p.visible)visible=false;if(!visible)continue;
    const p=new THREE.Box3().setFromObject(o).getCenter(new THREE.Vector3()).project(camera),e={clientX:r.left+(p.x+1)*r.width/2,clientY:r.top+(1-p.y)*r.height/2};
    if(pickHandle(e)&&document.elementFromPoint(e.clientX,e.clientY)===renderer.domElement)return {x:e.clientX,y:e.clientY};
  }return null;
 });assert(handle,'No clickable editor handle');await page.mouse.click(handle.x,handle.y);assert(await page.evaluate(id=>fleet.selected?.id===id&&editMode&&!edit.drag,ids[1]),'Editor handle click deselected');
 blank=await empty();await page.mouse.click(blank.x,blank.y);await page.waitForTimeout(200);assert(await page.evaluate(()=>!fleet.selected&&!editMode),'Empty Edit click did not enter world');
 await page.selectOption('#droneSelect',ids[1]);await page.locator('#tEdit').click();await page.locator('#viewWorld').click();await page.waitForTimeout(200);
 assert(await page.evaluate(()=>!fleet.selected&&!editMode&&!edit.drag),'Edit-to-world transition failed');
 await page.locator('#viewSim').click();assert(await page.evaluate(id=>fleet.selected?.id===id&&!editMode&&!wedit.on,ids[1]),'The drone was not selected again');
 await page.evaluate(()=>{fleetSelect(fleet.drones[0].id);setEditMode(true);const selected=fleet.selected,paused=running;fleetResetAll();if(fleet.selected!==selected||!editMode||running!==paused)throw Error('Fleet reset changed Edit state');setEditMode(false);running=false;fleetSelect(null);});
 const shared=await page.evaluate(async()=>{fleetSelect(fleet.drones[0].id);const code=await designCode('Shared craft');fleetSelect(null);return code;});const unchanged=await page.evaluate(()=>fleet.drones.map(d=>JSON.stringify(d.state.cfg)));
 await page.locator('#droneGalleryBtn').click();await page.locator('#droneImport').click();await page.locator('#droneImportText').fill(shared);await page.locator('#droneImportGo').click();await page.locator('.drone-card3d.new [data-drone-add]').click();await page.waitForFunction(()=>fleet.drones.length===3&&fleet.selected?.name==='Shared craft');assert.deepStrictEqual(await page.evaluate(()=>fleet.drones.slice(0,2).map(d=>JSON.stringify(d.state.cfg))),unchanged,'Shared design replaced a retained drone');await page.evaluate(()=>{fleetRemove();fleetSelect(null);});
 console.log('World/dropdown/empty clicks, hover/cursor, orbit/pinch/cancel, camera, hidden controls and environment ownership');
 // Web Audio uses actual node graphs; each drone has duplicate part IDs but independent voices/events.
 await page.locator('#tSound').click();
 console.log(await page.evaluate(()=>{
  const check=(v,m)=>{if(!v)throw Error(m);};running=false;for(const [i,d] of fleet.drones.entries())withDrone(d,()=>{S.p=[i*2,0,2];S.crashed=null;for(const c of actuators())hs.set(c.id,{...hs.get(c.id),prop:false});});running=true;sndResetScope();sndTick();
  const probe=motorVoice();check(probe.hg.gain.value===0&&probe.g.gain.value===0,'Motor startup has a selection chirp');probe.stop();
  const counts=()=>fleet.drones.map(d=>[...snd.motors.keys()].filter(k=>k.startsWith(d.id+':')).length);
  check(counts().every(n=>n===4)&&snd.motors.size===8,'World audio missed a craft or collided on part IDs');
  check(snd.events.size===2&&snd.events.get(fleet.drones[0].id)!==snd.events.get(fleet.drones[1].id),'Audio events shared');
  const tones=sndTone;let selectedTones=0;sndTone=()=>selectedTones++;for(const d of fleet.drones)withDrone(d,()=>{S.batt.soc=.1;});
  const initialVoices=new Map(snd.motors);
  const previous=fleet.active;check(fleetSelect(fleet.drones[0].id),'Audio selection failed');sndTick();check(snd.motors.size===4&&counts()[1]===0,'Selected audio includes others');check([...snd.motors].every(([k,v])=>initialVoices.get(k)===v),'Selection restarted matching voices');
  fleetSelect(fleet.drones[1].id);sndTick();check(snd.motors.size===4&&counts()[0]===0,'Audio did not switch craft');
  fleetSelect(null);sndTick();check(snd.motors.size===8&&fleet.active===fleet.drones[1],'Audio altered active context');
  check(selectedTones===0,'Selection emitted an alert tone');sndTone=tones;for(const d of fleet.drones)withDrone(d,()=>{S.batt.soc=1;});
  const voices=[...snd.motors.values()];check(new Set(voices).size===8,'Voice objects shared');
  const burst=sndBurst,tone=sndTone;let crashes=0,strikes=0;sndBurst=o=>{if(o.dur===.5)crashes++;if(o.dur===.035)strikes++;};sndTone=()=>{};
  try{for(const d of fleet.drones)withDrone(d,()=>{S.crashed='test 2 m/s';hs.set(actuators()[0].id,{...hs.get(actuators()[0].id),prop:true});});sndTick();sndTick();check(crashes===2&&strikes===14,'Per-craft one-shot event detection wrong');}finally{sndBurst=burst;sndTone=tone;}
  running=false;sndTick();
  return 'Actual Web Audio graphs: all/selected scope, independent voices and crash/strike events; pause and mute';
 }));
 await page.waitForTimeout(300);assert(await page.evaluate(()=>snd.master.gain.value<.01),'Paused output is audible');await page.locator('#tSound').click();await page.waitForTimeout(300);assert(await page.evaluate(()=>!snd.on&&snd.ctx.state==='suspended'),'Mute did not suspend audio');
 await page.evaluate(()=>{fleetSelect(fleet.drones[0].id);doReset();fleetSelect(fleet.drones[1].id);doReset();running=false;fleetSelect(null);fleetStep(20);fleetScene();envr.pressure=90000;envr.sensorEffects=true;envr.rotorSamples=1;syncSp();fleetSave();});
 const expected=await page.evaluate(()=>({ids:fleet.drones.map(d=>d.id),selected:fleet.selected,wind:envr.wind}));
 await page.locator('#viewWorld').click();
 await page.reload({waitUntil:'networkidle'});await page.waitForFunction(()=>fleet.ready&&fleet.drones.every(d=>d.state.brt.ready));
 await page.evaluate(()=>running=false);
 assert.deepStrictEqual(await page.evaluate(()=>({ids:fleet.drones.map(d=>d.id),selected:fleet.selected,wind:envr.wind})),expected,'Null selection did not persist');
 assert(await page.evaluate(()=>$('#flight-sensor-effects').checked&&$('#flight-rotor-samples').value==='1'&&+$('#air-pressure-n').value===90000),'Restored world options do not match environment');
 await page.waitForFunction(()=>worldTabOn());assert(await page.locator('#worldSide').isVisible(),'The Map editor did not open again after a reload');
 for(const theme of ['light','dark']){
  await page.setViewportSize({width:390,height:844});await page.evaluate(theme=>{document.documentElement.dataset.theme=theme;fleetTheme();},theme);await page.waitForTimeout(200);
  assert(await page.evaluate(async()=>{
   scrollTo(0,600);await new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(r)));
   const r=n=>$(n).getBoundingClientRect(),view=r('.view'),bar=r('#worldEditBar'),ok=document.documentElement.scrollWidth<=innerWidth+1&&Math.abs(view.top)<2&&view.bottom<innerHeight*.6&&bar.left>=view.left&&bar.right<=view.right&&r('#worldObject').top<r('#worldSide').top;
   scrollTo(0,0);return ok;
  }),'On a phone the view does not stay over the tabs, or something overflows');
  if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-'+theme+'.png'});
 }
 await page.setViewportSize({width:1600,height:1000});await page.waitForTimeout(200);
 if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-desktop.png'});
 await page.locator('#viewSim').click();await page.locator('#droneGalleryBtn').click();await page.locator('[data-drone-add="p:blank"]').click();
 assert(await page.evaluate(()=>fleet.selected&&fleet.drones.length===3&&editMode&&!$('#airframe').hidden&&$('#worldSide').hidden),'Add from world failed');
 const fixtures=await browser.newPage();await fixtures.goto('http://127.0.0.1:'+server.address().port+'/tools/test_ui_components.html');await fixtures.waitForFunction(()=>document.getElementById('testResults').textContent.includes('PASSED'));assert(await fixtures.evaluate(()=>!document.getElementById('testResults').textContent.includes('FAIL')),'UI component fixtures failed');await fixtures.close();
 assert.deepStrictEqual(errors,[]);console.log('World reload, physics/WASM, the Map editor open again, add with no drone selected and phone themes; no page errors');
}finally{if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
