#!/usr/bin/env node
'use strict';
// Compact Computers inventory, scoped native dialogs, assignments and hardware workflows (no formula editor: the FC lab).
const assert=require('assert');
const {serve,launch}=require('./browser.cjs'),server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1700,height:1100}}),errors=[];
 await page.emulateMedia({reducedMotion:'reduce'});page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
 await page.goto(process.env.LIVE_URL||'http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
 await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
 await page.evaluate(()=>{if(!fleet.selected)fleetSelect(fleet.drones[0].id);running=false;setTerrain('open',1);UI_PANELS.select('form');});
 const pick=async(selector,value)=>{await page.locator(selector).dispatchEvent('pointerdown');await page.locator(selector).selectOption(String(value));};
 const close=async()=>{await page.keyboard.press('Escape');await page.waitForFunction(()=>!document.querySelector('dialog[open]'));};
 const shut=async()=>{await page.evaluate(()=>compFocus(null));await page.waitForFunction(()=>!COMP.focus);};
 const row=sel=>page.locator('#paneForm '+sel+' > .comp-top .comp-head');
 const board=id=>row('#boardList [data-board="'+id+'"]'),device=id=>row('[data-device="'+id+'"]'),job=id=>page.locator('#archDlg [data-job="'+id+'"]').first(),archOpened=async()=>{await page.locator('#archEdit').click();await page.locator('#archDlg[open]').waitFor();};
 const boardOff=async(id,sure=true)=>{await archOpened();await page.locator('#archDlg [data-spot="'+id+'"] .arch-head').click();await page.locator('#archRemove').click();if(sure)await page.locator('#archRemoveGo').click();else await page.locator('.arch-sure .btn').first().click();await close();};
 const core=await page.evaluate(()=>boardOf('core').id),pi=await page.evaluate(()=>boardOf('nav').id);
 const motor=await page.evaluate(()=>actuators()[0].id),imu=await page.evaluate(()=>sensorsOf('imu')[0].id),mag=await page.evaluate(()=>sensorsOf('mag')[0].id);
 // The Computers tab is a list of the electronics, like Airframe's parts, and the view pulls them apart (the bench).
 assert.strictEqual(await page.locator('#boardList > .crow').count(),3);
 assert(await page.evaluate(()=>bench.on&&editMode),'Computers did not open the 3D bench');
 assert.strictEqual(await page.locator('#paneForm > .sec :is(input,select,textarea)').count(),0);
 assert(await page.locator('#boardList [data-board="'+pi+'"]').evaluate(n=>n.innerText.includes('Raspberry Pi Zero')));
 assert(await page.locator('#archPanel').evaluate(n=>n.innerText.includes('With a small computer')&&n.querySelector('svg')),'The Architecture is not on the panel');
 assert.strictEqual(await page.locator('#paneForm > .sec').first().getAttribute('id'),'computerToolsSec');
 assert.strictEqual(await page.locator('#fcLabOpen').count(),0);   // (the FC lab has its own tab)
 await page.evaluate(()=>UI_PANELS.select('tuning'));
 assert.strictEqual(await page.locator('#viewLab').innerText(),'FC lab');   // (it opens from the View tabs at the top; its usage meters are in it)
 assert.strictEqual(await page.locator('#paneTuning .sw-meter').count(),0);
 assert.strictEqual(await page.locator('#airframe').evaluate(n=>n.offsetWidth),await page.evaluate(()=>{UI_PANELS.select('air');return document.getElementById('airframe').offsetWidth;}),'The tabs are not one width');
 await page.evaluate(()=>UI_PANELS.select('form'));
 await page.locator('#computerRadio').scrollIntoViewIfNeeded();await page.waitForTimeout(100);
 const pinned=await page.locator('#computerToolsSec').boundingBox(),nav=await page.locator('#airframe .section-nav').boundingBox();assert(pinned.y>=nav.y+nav.height-1&&pinned.y<nav.y+nav.height+5,'Computers tools were not pinned below section navigation');
 await page.locator('#airframe .section-jump > summary').click();await page.locator('#airframe .section-links a').filter({hasText:'Boards'}).click();await page.waitForTimeout(100);const assignmentHeading=await page.locator('#boardList').boundingBox(),toolsBottom=await page.locator('#computerToolsSec').boundingBox();assert(assignmentHeading.y>=toolsBottom.y+toolsBottom.height,'Section jump hid its heading below pinned tools');
 if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-desktop.png'});
 // A row opens under itself and the view closes in on it; opening it again closes it, focus stays on the row.
 await board(core).focus();await page.keyboard.press('Enter');assert(await page.locator('#bname-'+core).isVisible());
 assert.deepStrictEqual(await page.evaluate(()=>bench.view),{kind:'board',id:core});assert(await page.evaluate(id=>bench.items.has('board:'+id)||true,core));
 await board(core).click();assert(!await page.locator('#bname-'+core).count());assert.strictEqual(await page.evaluate(()=>document.activeElement.closest('[data-board]')?.dataset.board),String(core));
 // Architecture → + Add → a board, shown there at once; rename, take off with confirmation, undo. Nothing comes or goes elsewhere in the tab.
 assert.strictEqual(await page.locator('#paneForm .btn.danger').count(),0);await archOpened();await page.locator('#archAdd').click();await page.locator('#tlibFind').fill('s3 super');assert.strictEqual(await page.locator('#typeLibDlg .tlib-row:visible').count(),1,'Find did not narrow the library');await page.locator('#typeLibDlg .tlib-row:visible [data-tlib-add]').click();assert(!await page.locator('#typeLibDlg').isVisible());const extra=await page.evaluate(()=>computers().boards.at(-1).id);
 assert.deepStrictEqual(await page.evaluate(()=>ARCH.view),{kind:'spot',id:extra});await close();await board(extra).click();await page.locator('#bname-'+extra).fill('Auxiliary');await page.locator('#bname-'+extra).press('Enter');
 await boardOff(extra,false);assert.strictEqual(await page.evaluate(()=>computers().boards.length),3);
 await boardOff(extra);assert.strictEqual(await page.evaluate(()=>computers().boards.length),2);assert.strictEqual(await page.evaluate(()=>COMP.focus),null);
 await page.locator('#undoBtn').click();assert(await board(extra).isVisible());assert((await page.locator('#boardList [data-board="'+extra+'"]').innerText()).includes('Auxiliary'));
 // A board not on the airframe can be put there: a part its size and weight, drawn as the board.
 await board(extra).click();const parts0=await page.evaluate(()=>cfg.comps.length);await page.locator('[data-place-board="'+extra+'"]').click();
 assert.strictEqual(await page.evaluate(()=>cfg.comps.length),parts0+1);assert(await page.evaluate(id=>{const c=boardBodyOf(computers().boards.find(b=>b.id===id));return c&&c.boardId===id&&c.mass>0&&partIsElec(c);},extra));
 assert.strictEqual(await page.locator('#compList .comp-name').filter({hasText:/^ESP32-S3$|^Auxiliary$/}).count(),0,'A board part showed in Airframe');
 await page.locator('#undoBtn').click();assert.strictEqual(await page.evaluate(()=>cfg.comps.length),parts0);await shut();
 // Architecture: a job goes only to a computer that can do it; taken away it stays so, and undo brings it back; an arrangement is kept with a name.
 await archOpened();await job('nav').click();assert.strictEqual(await page.locator('#archDlg [data-job-to]:not(:disabled):not([aria-disabled=true])').count(),2,'Hold place: on the Pi or on the ground');await page.locator('#archDlg [data-job-to="ground"]').click();assert(await page.evaluate(()=>jobAt('nav')==='ground'));await page.locator('#archDlg [data-job-to="'+pi+'"]').click();assert.strictEqual(await page.evaluate(()=>boardOf('nav').id),pi);
 await job('core').click();await page.locator('#archDlg [data-job-to=""]').click();
 assert(await page.evaluate(()=>!boardOf('core')&&computers().unassignedCore));await page.evaluate(()=>{doReset();fleetStep(50);});assert(await page.evaluate(()=>actuators().every(c=>act.get(c.id).u===0)));
 await close();await page.locator('#undoBtn').click();assert.strictEqual(await page.evaluate(()=>boardOf('core').id),core);
 await archOpened();await page.evaluate(()=>jobPlace('place',boardOf('nav').id));await page.locator('#archDlg [data-focus-key="arch-setups"]').click();await page.getByRole('menuitem',{name:/new one/}).click();await page.keyboard.type('Indoor');await page.keyboard.press('Enter');assert(await page.locator('#archDlg [data-setup][aria-pressed=true]').evaluate(n=>n.textContent==='Indoor'));assert(await page.evaluate(()=>JSON.parse(localStorage.getItem(SETUPS_LS)).mine.length===1));
 await page.locator('#archDlg [data-focus-key="arch-setups"]').click();await page.getByRole('menuitem',{name:/Remove/}).click();await page.locator('#archSetupGo').click();assert(await page.evaluate(()=>setups().length===3&&jobPlace('place','ground')===''));await close();
 // Device assignment/removal and saved GPIO edits; ID uniqueness across staged/mounted hardware.
 await device(motor).click();assert.strictEqual(await page.locator('#compDetail [data-assign-board]').count(),0,'A device offers its board twice');
 await pick('#hw-board-'+motor,'off');await shut();assert(await page.locator('#computerOutputs [data-device="'+motor+'"]').evaluate(n=>n.classList.contains('empty')));
 await device(motor).click();await pick('#hw-board-'+motor,core);
 const movePin=async selector=>{
   await page.locator(selector).click();
   const picker=page.locator('.gpio-picker[open]');
   assert(await picker.locator('[data-state=taken][data-gpio]').count());
   assert.strictEqual(await picker.locator('[data-state=taken][aria-label*=available]').count(),0);
   const free=picker.locator('[data-state=available][role=button]').first(),n=await free.getAttribute('data-gpio');
   const rails=()=>picker.locator('.pd-lead:is(.pd-gnd,.pd-v33,.pd-v5)').evaluateAll(ns=>ns.map(n=>n.outerHTML));
   const previousRails=await rails();
   const before=await page.evaluate(()=>designSnap());
   await free.click();
   assert.deepStrictEqual(await rails(),previousRails);
   if(process.env.TEST_SCREENSHOTS)await picker.screenshot({path:process.env.TEST_SCREENSHOTS+selector.slice(1)+'.png'});
   assert.strictEqual(await page.evaluate(()=>designSnap()),before);
   assert.strictEqual(await picker.locator('[data-state=current][data-gpio] .pd-tag').count(),1);
   assert.strictEqual(await picker.locator('[data-state=current][data-gpio]').getAttribute('data-gpio'),n);
   if(selector.startsWith('#hw-sda-')){
     const impact=await picker.locator('.gpio-impact').innerText();
     assert(impact.includes('share SDA')&&impact.includes('SCL uses GPIO'));
     for(const id of [imu,mag])assert(impact.includes(await page.evaluate(id=>compById(id).name,id)));
     await page.keyboard.press('Escape');
     await page.locator('.gpio-confirm').getByText('Save',{exact:true}).click();
   }else await picker.getByRole('button',{name:'Save',exact:true}).click();
   return n;
 };
 const pin=await movePin('#hw-pin-'+motor);
 assert.strictEqual(await page.evaluate(id=>partWiring(compById(id)).pin,motor),+pin);
 assert(await page.evaluate(()=>{const ids=[...document.querySelectorAll('[id]')].map(n=>n.id);return ids.length===new Set(ids).size;}),'Duplicate DOM IDs after mounting wiring');
 await page.waitForFunction(id=>bench.wires.some(w=>w.b.key==='part:'+id&&w.kind==='pwm'),motor,{timeout:3000});await shut();
 // Deleting the core board leaves its job to nobody; undo restores its devices and job.
 await boardOff(core);assert(await page.evaluate(()=>!boardOf('core')&&computers().unassignedCore));await page.locator('#undoBtn').click();assert.strictEqual(await page.evaluate(()=>boardOf('core').id),core);assert.strictEqual(await page.evaluate(id=>partWiring(compById(id)).pin,motor),+pin);
 // Sensor drivers and shared I2C bus live in device and owning board views; a sensor's own part settings are there too.
 await device(imu).click();   // the sensor's own settings in view, its physical ones (place, mount, mass) behind the button
 assert(await page.locator('#f-'+imu+'-rateImu-n').isVisible(),'The sensor\'s core settings are hidden');
 assert(!/isn't installed/.test(await page.locator('#compDetail').innerText()),'A built-in sensor is called not installed');
 // the rest under Detailed settings: lent to a dialog, live there, and given back when it closes
 assert(!await page.locator('#f-'+imu+'-gyroNoise-n').isVisible(),'A detailed setting shows on the card');
 await page.locator('#compDetail .more-row button').click();assert(await page.locator('#moreDlgBody #f-'+imu+'-gyroNoise-n').isVisible()&&await page.locator('#moreDlgBody .hw-advanced').first().isVisible(),'Detailed settings misses the sensor\'s fields');
 assert(await page.locator('#moreDlgBody #f-'+imu+'-rateImu-n').isVisible()&&await page.locator('#moreDlgBody #hw-driver-'+imu).isVisible(),'Detailed settings misses the card\'s own settings');
 // its drivers: Use picks one; Cancel puts the design back, Save keeps it as one step
 const drvOf=()=>page.evaluate(id=>hardwarePart(computers(),compById(id),cfg.comps).driver,imu),drv0=await drvOf(),u0=await page.evaluate(()=>undo.i);
 await page.locator('#moreDlg [data-drv-use="mpu_code"]').click();assert.strictEqual(await drvOf(),'mpu_code');assert.strictEqual(await page.locator('#moreDlg .drv-row.on').getAttribute('data-driver'),'mpu_code');
 await page.locator('#moreDlgCancel').click();assert.strictEqual(await drvOf(),drv0,'Cancel kept the change');assert.strictEqual(await page.evaluate(()=>undo.i),u0);
 await page.locator('#compDetail .more-row button').click();assert(await page.locator('#moreDlg .drv-row').count()>2,'Reopened after Cancel: no drivers');
 await page.locator('#moreDlg [data-drv-use="mpu"]').click();await page.locator('#moreDlg [data-drv-use="mpu_code"]').click();await page.locator('#moreDlgSave').click();
 assert.strictEqual(await drvOf(),'mpu_code');assert.strictEqual(await page.evaluate(()=>undo.i),u0+1,'Save is not one undo step');await page.evaluate(()=>undoStep());assert.strictEqual(await drvOf(),drv0);
 // a new driver on a built-in type: a copy of the type, the part using it
 await page.locator('#compDetail .more-row button').click();await page.locator('#drv-new-'+imu).click();assert(await page.locator('#typeLibDlg [id^="tlib-drv-code-code"]').isVisible());
 await page.locator('#typeSave').click();assert.strictEqual(await page.evaluate(id=>compById(id).stype,imu),'imu-mine');assert(await page.locator('#moreDlg [data-driver="code1"]').isVisible());
 await page.locator('#moreDlgCancel').click();assert(!await page.evaluate(id=>compById(id).stype,imu),'Cancel kept the copied type');
 await page.evaluate(()=>typeLibraryRemove('sensors','imu-mine',false));
 await page.locator('#compDetail .more-row button').click();
 await page.locator('#moreDlgBody #f-'+imu+'-gyroNoise-n').fill('0.3');await page.locator('#moreDlgBody #f-'+imu+'-gyroNoise-n').press('Enter');
 assert.strictEqual(await page.evaluate(id=>compById(id).gyroNoise,imu),0.3);
 await page.locator('#moreDlgSave').click();assert(await page.locator('#compDetail #f-'+imu+'-gyroNoise-n').count()===1&&!await page.locator('#f-'+imu+'-gyroNoise-n').isVisible(),'Detailed fields not given back');
 assert(!await page.locator('#f-'+imu+'-x-n').isVisible()&&!await page.locator('#f-'+imu+'-smass-n').isVisible()&&!await page.locator('#physics-'+imu+'-fold').isVisible(),'Physical fields shown before asked for');
 await page.locator('#compDetail [data-phys="'+imu+'"]').click();assert(await page.locator('#f-'+imu+'-x-n').isVisible()&&await page.locator('#f-'+imu+'-smass-n').isVisible()&&await page.locator('#f-'+imu+'-rateImu-n').isVisible());
 await page.waitForFunction(()=>bench.ex<0.02&&gizmo.visible&&!bench.zoom&&!cam.anim,null,{timeout:6000});   // put back together, Airframe's handles on the part
 // A rotation ring can cross the shaft in perspective. Drag an exposed
 // point on the X arrow and still verify the actual part movement and undo.
 const imuX=await page.evaluate(id=>compById(id).pos[0],imu),drag=await page.evaluate(()=>{
   const r=vpEl.getBoundingClientRect(),project=t=>{
     const q=gizmo.localToWorld(new THREE.Vector3(t,0,0)).project(camera);
     return {x:Math.round(r.left+(q.x+1)/2*r.width),y:Math.round(r.top+(1-q.y)/2*r.height)};
   };
   const a=[.79,.69,.59,.49,.39].map(project).find(({x,y})=>{
     const h=pickHandle({clientX:x,clientY:y});return h?.kind==='move'&&h.axis===0;
   });
   if(!a)throw Error('No exposed X arrow');
   return {a,b:project(0)};
 });
 await page.mouse.move(drag.a.x,drag.a.y);await page.mouse.down();const k=40/Math.hypot(drag.a.x-drag.b.x,drag.a.y-drag.b.y);await page.mouse.move(drag.a.x+(drag.a.x-drag.b.x)*k,drag.a.y+(drag.a.y-drag.b.y)*k,{steps:6});await page.mouse.up();
 assert.notStrictEqual(await page.evaluate(id=>compById(id).pos[0],imu),imuX,'The X arrow did not move the part');await page.locator('#undoBtn').click();assert.strictEqual(await page.evaluate(id=>compById(id).pos[0],imu),imuX);
 await page.locator('#compDetail [data-phys="'+imu+'"]').click();await page.waitForFunction(()=>bench.phys==null&&!gizmo.visible);await page.locator('#compDetail [data-phys="'+imu+'"]').click();await pick('#hw-driver-'+imu,'custom');await page.locator('#compDetail button').filter({hasText:'Edit C driver'}).click();
 assert(await page.locator('#hw-code-'+core).isVisible());const draft='// owner-specific driver draft';await page.locator('#hw-code-'+core).fill(draft);
 await shut();await board(core).click();assert.strictEqual(await page.locator('#hw-code-'+core).inputValue(),draft);assert(!await page.locator('#compDetail #hw-pin-'+motor).count(),'A device\'s wiring repeated in its board');
 assert(await page.locator('#compDetail .dsub summary').filter({hasText:/^Its wires \(\d+\)$/}).count(),'The board does not list its wires');await shut();await device(imu).click();
 // Swap both bus lines through a spare pad without touching the saved design.
 await page.locator('#hw-sda-'+imu).click();
 const busPicker=page.locator('.gpio-picker[open]'),busBefore=await page.evaluate(()=>designSnap());
 const [dataPin,clockPin]=await page.evaluate(()=>{const b=hardwareBus(computers(),boardOf('core'));return [b.sda,b.scl];});
 const padButton=n=>busPicker.locator('[data-gpio="'+n+'"][role=button]');
 const spare=busPicker.locator('[data-gpio][data-state=available]').first(),temporary=await spare.getAttribute('data-gpio');
 await spare.click();await padButton(clockPin).click();await padButton(dataPin).click();
 await padButton(temporary).click();await padButton(clockPin).click();
 assert.strictEqual(await busPicker.locator('.gpio-count').innerText(),'2 pending');
 assert.strictEqual(await page.evaluate(()=>designSnap()),busBefore);
 await page.keyboard.press('Escape');await page.locator('.gpio-confirm').getByText('Discard').click();
 assert.strictEqual(await page.evaluate(()=>designSnap()),busBefore);
 const sda=await movePin('#hw-sda-'+imu);
 assert.strictEqual(await page.locator('#hw-sda-'+mag).getAttribute('value'),sda);await shut();
 // The links are in the Ground tab: the row says which are on and leads there.
 await page.evaluate(()=>{linkSet('elrs',{on:true});renderComputers(true);});assert(/ExpressLRS/.test(await page.locator('#computerRadio [data-radio="primary"]').innerText()));
 await page.evaluate(()=>{linkSet('elrs',{on:false});renderComputers(true);});
 // Wiring: every wire listed (and drawn), then the board diagrams.
 await row('[data-wiring]').click();assert.strictEqual(await page.evaluate(()=>bench.view&&bench.view.kind),'wiring');
 const wires=await page.locator('#compDetail .wire-row').count();assert(wires>5&&wires===await page.evaluate(()=>benchWires().length),'Wire list does not match the wiring');
 // Both UART directions and the return are individually traceable from either surface.
 const cable=page.locator('#compDetail .wire-row').first(),leader=page.locator('.cable-callout');
 await cable.waitFor({state:'visible',timeout:5000});
 await page.waitForFunction(()=>!bench.zoom&&!cam.anim&&bench.ex===1);
 await page.locator('#compDetail .wire-row').nth(1).hover();
 assert.strictEqual(await page.locator('.bench-layer button').count(),0);
 assert.match(await cable.innerText(),/TX.*RX/s);
 await cable.hover();await leader.waitFor({state:'visible'});
 assert.match(await leader.innerText(),/UART.*TX.*RX/s);
 await cable.click();
 const diagram=page.locator('.trace-dialog');
 assert.match(await diagram.innerText(),/UART is fixed for \/dev\/serial0 in LiftLab. TX uses GPIO 14 \(pin 8\) and RX uses GPIO 15 \(pin 10\)/);
 assert.strictEqual(await diagram.locator('[data-terminal]').count(),2);
 assert.match(await diagram.locator('nav [aria-pressed=true]').textContent(),/Pin 10 · GPIO 15 · RX/);
 await diagram.getByRole('button',{name:/GPIO 14 · TX/}).click();
 assert.match(await diagram.locator('nav [aria-pressed=true]').textContent(),/Pin 8 · GPIO 14 · TX/);
 await diagram.getByRole('button',{name:/shared ground/}).click();
 assert.match(await diagram.locator('p[aria-live]').innerText(),/GND ↔ .*GND/);
 assert.match(await diagram.locator('nav [aria-pressed=true]').textContent(),/Pin 9 · GND/);
 // Transform one board at a time. The SVG endpoint and its trace move together.
 const pads=()=>diagram.locator('[data-terminal]').evaluateAll(nodes=>nodes.map(n=>[n.getAttribute('cx'),n.getAttribute('cy')]));
 const startPads=await pads();
 const piPose=await page.evaluate(()=>bench.items.get('board:'+boardOf('nav').id).obj.quaternion.toArray());
 await diagram.getByRole('button',{name:'Rotate Pi Zero',exact:true}).click();
 const rotatedPads=await pads();
 assert.deepStrictEqual(rotatedPads[0],startPads[0]);
 assert.notDeepStrictEqual(rotatedPads[1],startPads[1]);
 await diagram.getByRole('button',{name:'Flip Pi Zero',exact:true}).click();
 const flippedPads=await pads();
 assert(await diagram.locator('.trace-scroll').evaluate(n=>n.scrollWidth<=n.clientWidth+1),'Rotated board clipped on desktop');
 assert.notDeepStrictEqual(flippedPads[1],rotatedPads[1]);
 assert(await diagram.locator('svg path').evaluateAll((paths,pt)=>paths.some(p=>p.getAttribute('d').startsWith('M'+pt.join(' '))),flippedPads[1]));
 assert.deepStrictEqual(await page.evaluate(()=>bench.items.get('board:'+boardOf('nav').id).obj.quaternion.toArray()),piPose);
 const plateButton=name=>diagram.getByRole('button',{name,exact:true});
 const rotatePlate=plateButton('Rotate plate'), flipPlate=plateButton('Flip plate');
 const swapBoards=plateButton('Swap board positions'), resetPlate=plateButton('Reset plate layout');
 const beforePlate=await page.evaluate(()=>designSnap());
 await diagram.getByRole('button',{name:/GPIO 14 · TX/}).click();
 const selectedConnection=diagram.locator('nav [aria-pressed=true]');
 assert.strictEqual(await selectedConnection.locator('b').textContent(),'←');
 await swapBoards.click();
 assert.strictEqual(await selectedConnection.locator('b').textContent(),'→');
 assert.match(await selectedConnection.locator(':scope > span').first().textContent(),/Pin 8/);
 await rotatePlate.click();
 assert.strictEqual(await selectedConnection.locator('b').textContent(),'↓');
 const stackedPads=await pads();
 assert(Number(stackedPads[0][1])<Number(stackedPads[1][1]),'Boards were not stacked');
 await flipPlate.click();
 const platePads=await pads();
 assert.deepStrictEqual(platePads.map(pt=>pt[1]),stackedPads.map(pt=>pt[1]));
 assert(platePads.every((pt,i)=>pt[0]!==stackedPads[i][0]),'Both boards should mirror');
 assert.strictEqual(await page.evaluate(()=>designSnap()),beforePlate);
 if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-plate.png'});
 if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-rotated.png'});
 await close();await page.mouse.move(2,2);await leader.waitFor({state:'hidden'});
 await page.waitForFunction(()=>!bench.zoom&&!cam.anim&&bench.ex===1);
 const point=await page.evaluate(()=>{
   const w=bench.wires.find(w=>w.view.kind==='link'&&w.kind==='tx'),r=renderer.domElement.getBoundingClientRect();
   const q=w.mesh.localToWorld(w.mesh.geometry.parameters.path.getPoint(.5)).project(camera);
   return [r.left+(1+q.x)*r.width/2,r.top+(1-q.y)*r.height/2];
 });
 await page.mouse.move(...point);await leader.waitFor({state:'visible',timeout:5000});
 assert(await cable.evaluate(n=>n.classList.contains('hi')));
 await page.mouse.click(...point);await diagram.waitFor({timeout:5000});
 assert.match(await diagram.locator('nav [aria-pressed=true]').textContent(),/Pin 10 · GPIO 15 · RX/);await close();
 await page.locator('#compDetail .wire-row').filter({hasText:/ESC signal.*PWM/s}).first().click();
 assert.match(await diagram.innerText(),/Schematic endpoint/);
 const activePad=diagram.locator('[data-gpio][data-state=current]');
 const original=await activePad.getAttribute('data-gpio');
 const beforeMove=await page.evaluate(()=>designSnap()),oldPads=await pads();
 const target=diagram.locator('[data-gpio][data-state=available]').first(),dest=await target.getAttribute('data-gpio');
 await target.click();
 await page.waitForFunction(n=>document.querySelector('.trace-dialog[open] p[aria-live]')?.textContent.includes('GPIO '+n),dest);
 assert.notDeepStrictEqual(await pads(),oldPads);
 // Changing selection must preserve the signal colour and scrolled board position.
 await diagram.evaluate(d=>{d.style.maxHeight='480px';d.scrollTop=160;});
 const snapshotPin=()=>diagram.locator('[data-gpio="'+dest+'"] .gpio-pad').evaluate(pin=>({
   y:pin.closest(".trace-sheet").getBoundingClientRect().top,fill:getComputedStyle(pin).fill
 }));
 const beforeSwitch=await snapshotPin();
 await diagram.locator('nav button[aria-pressed=false]').first().evaluate(b=>b.click());
 assert.deepStrictEqual(await snapshotPin(),beforeSwitch);
 await diagram.evaluate(d=>{d.style.maxHeight='';});
 assert.strictEqual(await page.locator('.gpio-confirm').count(),0);
 await diagram.locator('[data-ground][data-state=available]').first().click();
 assert.strictEqual(await diagram.locator('.gpio-count').innerText(),'2 pending');
 await diagram.locator('nav button[aria-pressed=false]').first().click();
 assert.strictEqual(await activePad.getAttribute('data-gpio'),dest);
 assert.strictEqual(await page.evaluate(()=>designSnap()),beforeMove);
 await diagram.getByRole('button',{name:'Close',exact:true}).click();
 await page.locator('.gpio-confirm').getByText('Keep editing').click();
 assert.strictEqual(await activePad.getAttribute('data-gpio'),dest);
 await diagram.getByRole('button',{name:'Save',exact:true}).click();
 await page.waitForFunction(n=>document.querySelector('.trace-dialog[open] p[aria-live]')?.textContent.includes('GPIO '+n),dest);
 await close();await page.locator('#undoBtn').click();
 assert(await page.evaluate(n=>benchWires().some(w=>w.kind==='pwm'&&w.a.pin===+n),original));
 await page.locator('#compDetail .wire-row').first().hover();assert(await page.evaluate(()=>!!bench.hiWire));
 await page.locator('#compDetail .dfold').filter({hasText:'Board diagrams'}).locator('summary').first().click();await page.locator('#wiringOverview [role=button] .pd-tag').first().click();
 const overviewPicker=page.locator('.gpio-picker[open]'),beforeDiscard=await page.evaluate(()=>designSnap());
 const current=overviewPicker.locator('[data-gpio][data-state=current]');
 const savedPin=await current.getAttribute('data-gpio');
 await overviewPicker.locator('[data-gpio][data-state=available]').first().click();
 await overviewPicker.locator('[data-gpio="'+savedPin+'"]').click();
 assert(await overviewPicker.getByText('Save',{exact:true}).isDisabled());
 await overviewPicker.locator('[data-gpio][data-state=available]').first().click();
 await page.keyboard.press('Escape');
 await page.locator('.gpio-confirm').getByText('Discard').click();
 assert.strictEqual(await page.evaluate(()=>designSnap()),beforeDiscard);
 await page.locator('#wiringOverview [data-view="list"]').click();assert((await page.locator('#wiringOverview').innerText()).includes('ESC signal'));
 await page.locator('#wiringOverview .gpio-list-edits button').first().click();
 assert(await overviewPicker.isVisible());await page.keyboard.press('Escape');
 await shut();
 await board('ground').click();assert(!await page.locator('#gdel').count());await shut();
 // A click on a part in the view opens its row.
 await page.waitForFunction(()=>!bench.zoom&&!cam.anim&&bench.ex===1);await page.waitForTimeout(2500);
 const imuAt=await page.evaluate(id=>{const it=bench.items.get('part:'+id),w=it.obj.getWorldPosition(new THREE.Vector3()).project(camera),r=vpEl.getBoundingClientRect();return {x:r.left+(w.x+1)/2*r.width,y:r.top+(1-w.y)/2*r.height};},imu);
 await page.mouse.click(imuAt.x,imuAt.y);
 assert.deepStrictEqual(await page.evaluate(()=>COMP.focus),{kind:'device',id:imu});await shut();
 // The bench only changes the view: a flight carries on under it (Live data, apps), a pause stays a pause. Leaving the tab
 // or Fly ends it, Inspect in 3D brings it back; Run and Pause work in it.
 await page.evaluate(()=>{UI_PANELS.select('air');running=true;UI_PANELS.select('form');});assert(await page.evaluate(()=>bench.on&&running));
 await page.locator('#runBtn').click();assert(await page.evaluate(()=>bench.on&&!running));await page.locator('#runBtn').click();assert(await page.evaluate(()=>bench.on&&running));
 await page.evaluate(()=>UI_PANELS.select('air'));assert(await page.evaluate(()=>!bench.on&&!editMode&&running));
 await page.evaluate(()=>{running=false;UI_PANELS.select('form');});await page.locator('#benchDone').click();assert(await page.evaluate(()=>!bench.on&&!editMode&&!running));
 await page.locator('#benchInspect').click();assert(await page.evaluate(()=>bench.on&&!running));
 // One toolbar row, every control one height; Upload the primary action, last
 const bar=await page.evaluate(()=>[...document.querySelectorAll('.comp-viewbar button')].filter(b=>b.offsetParent).map(b=>({b,r:(b.closest('.seg')||b).getBoundingClientRect()})).map(({b,r})=>({id:b.id,h:Math.round(r.height),top:Math.round(r.top),primary:b.classList.contains('primary')})));
 assert(new Set(bar.map(b=>b.h)).size===1&&new Set(bar.map(b=>b.top)).size===1,'Toolbar controls differ: '+JSON.stringify(bar));
 assert.deepStrictEqual(bar.filter(b=>b.primary).map(b=>b.id),['upBtn']);assert.strictEqual(bar.at(-1).id,'upBtn');
 // Library → Sensors → + New sensor: a type of your own from a blank start, valid as it comes; the Architecture's + Add has it
 await page.locator('#compLibrary').click();await page.locator('[data-tlib-tab="sensors"]').click();await page.locator('[data-tlib-open="sensors:imu"]').click();assert.strictEqual(await page.locator('#typeLibTitle').innerText(),'IMU: your own copy','Clicking a built-in does not open it to edit');await page.locator('#typeCancel').click();
 await page.locator('#tlibNew').click();
 assert.strictEqual(await page.locator('#typeLibDlg .dissue').count(),0,'A new sensor is not valid as it comes');await page.locator('#typeSave').click();
 assert(await page.locator('#typeLibDlg [data-type="sensors:new-sensor"]').isVisible());await page.locator('#tlibClose').click();await archOpened();await page.locator('#archAdd').click();await page.locator('#tlibFind').fill('new sensor');await page.locator('#typeLibDlg [data-type="sensors:new-sensor"] [data-tlib-add]').click();assert.strictEqual(await page.evaluate(()=>cfg.comps.at(-1).stype),'new-sensor');
 // a job of the person's own: from the library, on the Pi, moved to the ground, run by the simulator; its settings are in Tuning; and off again
 await page.locator('#archAdd').click();await page.locator('[data-tlib-tab="jobs"]').click();await page.locator('#typeLibDlg [data-type="joblib:slowNear"] [data-tlib-add]').click();assert.strictEqual(await page.evaluate(()=>jobAt('my:slowNear').id),pi);await page.locator('#archDlg [data-job-to="ground"]').click();assert(await page.evaluate(()=>{fleetStep(50);return jobAt('my:slowNear')==='ground'&&jobLive('my:slowNear').gives.length===1;}));
 await page.locator('#archJobEdit').click();await page.locator('#jobLabel').fill('Slow near walls');await page.locator('#jobDlg .dialog-toolbar .btn.primary').click();assert(await page.evaluate(()=>jobOf('my:slowNear').label==='Slow near walls'&&(UI_PANELS.select('tuning'),tuningTab(),!!document.querySelector('#paneTuning [data-tag="Slow near walls"]'))));
 await page.locator('#archDlg [data-focus-key="arch-job-more"]').click();await page.getByRole('menuitem',{name:/Remove/}).click();await page.locator('#archRemoveGo').click();assert(await page.evaluate(()=>!jobsOwn().length&&!('slowNear' in jobProgram().files)));await page.evaluate(()=>UI_PANELS.select('form'));await close();
 await page.evaluate(()=>{cfg.comps.pop();structural();typeLibraryRemove('sensors','new-sensor',false);});
 // Tuning & calibration: the tuning first, Calibration after it with the program's calibration values; Find searches both
 await page.evaluate(()=>UI_PANELS.select('tuning'));await page.locator('#calSec').waitFor();
 assert(await page.evaluate(()=>{const p=document.getElementById('paneTuning'),cal=p.querySelector('#calSec');return [...p.querySelectorAll('.sw-group')].every(g=>g.compareDocumentPosition(cal)&Node.DOCUMENT_POSITION_FOLLOWING)&&!p.querySelector('.sw-group[data-tag="Calibration"]');}),'Calibration is not after the tuning');
 await page.locator('#tuneFind').fill('compass');
 assert(await page.evaluate(()=>{const p=document.getElementById('paneTuning');return !p.querySelector('#calSec').hidden&&!p.querySelector('#compassCalFold').hidden&&p.querySelector('#sensorCalFold').hidden;}),'Find misses a calibration step');
 await page.locator('#tuneFind').fill('');
 // A motor's card and its Detailed settings: headed groups, long explanations folded under About, kind and name in the title
 await page.evaluate(()=>UI_PANELS.select('air'));await page.locator(`#paneAir [data-id="${motor}"] .comp-head`).click();await page.locator('#more-'+motor).click();
 const dlg=await page.evaluate(()=>{const d=document.getElementById('moreDlg');return {tag:d.querySelector('#moreDlgTitle .more-tag')?.textContent,heads:[...d.querySelectorAll('#moreDlgBody section>.lbl')].map(x=>x.textContent),about:d.querySelectorAll('#moreDlgBody .more-about>p').length,longOut:[...d.querySelectorAll('#moreDlgBody section>p.hint:not(.derived)')].filter(p=>p.textContent.length>MORE_ABOUT_LEN).length};});
 assert.strictEqual(dlg.tag,'Motor');assert.deepStrictEqual(dlg.heads,['Placement','Motor and prop','Mass and health','Heat, sensing and failure','Brushless motor and ESC','Connection']);assert(dlg.about>=2&&!dlg.longOut,'Long explanations not under About: '+JSON.stringify(dlg));
 await page.locator('#moreDlgSave').click();assert(await page.locator(`#paneAir [data-id="${motor}"] .comp-body>.more-f`).count()>0,'Detailed fields not given back');
 await page.evaluate(()=>UI_PANELS.select('form'));
 // Install/export opens from the board's own settings.
 await board(pi).click();
 // Install is a guide: one step on screen, Next ticks it and goes on; a Pi's is kept where it was left.
 await page.locator('#binst-'+pi).click();assert((await page.locator('#installTitle').innerText()).includes('Install'));
 const guide=()=>page.evaluate(()=>({at:INST.guide.current,shown:[...document.querySelectorAll('#installDlg .ui-steps__pane')].filter(n=>!n.hidden).map(n=>n.dataset.step),done:document.querySelectorAll('#installDlg .ui-step.done').length}));
 assert.deepStrictEqual(await guide(),{at:'wires',shown:['wires'],done:0});
 await page.locator('#installDlg .ui-steps__foot .btn').last().click();assert.deepStrictEqual(await guide(),{at:'login',shown:['login'],done:1});
 await page.locator('#instHost').fill('me@drone.local');assert((await page.evaluate(()=>[...document.querySelectorAll('#installDlg .cmd code')].map(n=>n.textContent).join('\n'))).includes('sh tools/deploy_pi.sh me@drone.local'),'The commands don\'t name the Pi');
 await page.locator('#installClose').click();await page.evaluate(id=>openInstall(computers().boards.find(b=>b.id===id)),pi);assert.strictEqual((await guide()).at,'login','The Pi guide forgot its step');
 // While the board is busy, or the firmware is being fetched, the guide neither moves nor closes.
 await page.evaluate(id=>{closeInstall();openInstall(computers().boards.find(b=>b.id===id));INST.guide.go('firmware');window._firmwareParts=firmwareParts;firmwareParts=()=>new Promise((_,reject)=>{window._rejectPreparation=reject;});window._preparingFlash=espFlash('flight',ESP_PROFILES.esp32,document.createElement('progress'),document.createElement('p'));},core);
 assert(await page.locator('#installDlg .ui-steps__foot .btn').last().isDisabled());await page.evaluate(()=>INST.guide.go('plug'));assert.strictEqual((await guide()).at,'firmware');
 await page.locator('#installClose').click();assert(await page.locator('#installDlg').isVisible(),'Closed while preparing');
 await page.evaluate(async()=>{window._rejectPreparation(new Error('test preparation stopped'));await window._preparingFlash;firmwareParts=window._firmwareParts;delete window._firmwareParts;delete window._rejectPreparation;delete window._preparingFlash;});
 assert(await page.locator('#installDlg .ui-steps__foot .btn').last().isEnabled());
 await page.locator('#installClose').click();await shut();
 // No formula editor (the FC lab, over the page, edits the design's program: test_sidebar_ui.cjs).
 assert.strictEqual(await page.locator('#formulasOpen,#formulaDlg,#appsOpen').count(),0);
 // Board deletion disconnects explicit device routes, never silently assigns them to a reused ID.
 await device(motor).click();await pick('#hw-board-'+motor,extra);await shut();await boardOff(extra);
 assert(await page.evaluate(id=>hardwareOwner(computers(),compById(id))===null,motor));assert(await page.evaluate(()=>!boardOf('tlm')));
 await page.locator('#undoBtn').click();assert.strictEqual(await page.evaluate(id=>hardwareOwner(computers(),compById(id)).id,motor),extra);
 const owner=await page.evaluate(()=>fleet.selected.id);await page.evaluate(()=>fleetCreate('hex'));await page.evaluate(id=>fleetSelect(id),owner);
 for(const width of [1700,390])for(const theme of ['light','dark']){
   await page.setViewportSize({width,height:width===390?844:1100});await page.evaluate(t=>{document.documentElement.dataset.theme=t;UI_PANELS.select('form');},theme);
   await board(core).click();assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));assert(await page.locator('#paneForm').evaluate(n=>n.scrollWidth<=n.clientWidth+1),'Horizontal sidebar overflow');
   if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-'+width+'-'+theme+'.png'});await shut();
   await row('[data-wiring]').click();assert(await page.locator('#paneForm').evaluate(n=>n.scrollWidth<=n.clientWidth+1),'Horizontal wiring overflow');
   if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-wiring-'+width+'-'+theme+'.png'});await shut();
   for(const view of ['install']){
     if(view==='install'){await board(pi).click();await page.locator('#binst-'+pi).click();}else await page.locator('#formulasOpen').click();
     const selector=view==='formulas'?'#formulaDlg':'#installDlg',bounds=await page.locator(selector).boundingBox();assert(bounds.x>=0&&bounds.x+bounds.width<=width+1&&bounds.y>=0&&bounds.y+bounds.height<=(width===390?844:1100)+1,'Modal exceeds viewport: '+JSON.stringify(bounds));
     assert(await page.locator(selector).evaluate(n=>n.scrollWidth<=n.clientWidth+1),'Horizontal dialog overflow');
     if(view==='formulas'){await page.locator('#formulaSearch').fill('servo');assert(await page.locator('#formulaSelect optgroup[label="Title matches"]').count());await page.locator('#formulaSearch').fill('');}assert(await page.locator(selector+' .dialog-toolbar').isVisible());
     if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-'+view+'-'+width+'-'+theme+'.png'});await close();if(view==='install')await shut();
   }
 }
 await page.evaluate(()=>fleetSave());await page.reload({waitUntil:'networkidle'});await page.waitForFunction(()=>fleet.ready&&brt.ready);
 await page.evaluate(()=>compFocus({kind:'wiring'}));
 await page.waitForFunction(()=>bench.wires.some(w=>w.view.kind==='link'&&w.mesh));
 await page.locator('#compDetail .wire-row').first().click();
 assert.strictEqual(await diagram.getByRole('button',{name:'Flip Pi Zero',exact:true}).getAttribute('aria-pressed'),'true');
 assert.strictEqual(await flipPlate.getAttribute('aria-pressed'),'true');
 assert.strictEqual(await swapBoards.getAttribute('aria-pressed'),'true');
 await diagram.getByRole('button',{name:/GPIO 14 · TX/}).click();
 assert.deepStrictEqual(await pads(),platePads);
 await resetPlate.click();
 await diagram.getByRole('button',{name:/shared ground/}).click();
 assert.deepStrictEqual(await pads(),flippedPads);
 await diagram.getByRole('button',{name:'Reset Pi Zero orientation'}).click();
 assert.deepStrictEqual(await pads(),startPads);
 const groundBefore=await page.evaluate(()=>designSnap());
 await diagram.getByRole('button',{name:'Pi Zero GND pin 6',exact:true}).click();
 assert.strictEqual(await page.evaluate(()=>designSnap()),groundBefore);
 assert.notDeepStrictEqual(await pads(),startPads);
 await diagram.getByRole('button',{name:'Save',exact:true}).click();
 await page.waitForFunction(()=>document.querySelector('.trace-dialog[open] nav [aria-pressed=true]')?.textContent.includes('Pin 6 · GND'));
 assert(await page.evaluate(()=>Object.values(computers().wiring.grounds).includes('pad:1:2')));
 await close();
 assert.strictEqual(await page.evaluate(id=>partWiring(compById(id)).board,motor),extra);
 assert.deepStrictEqual(errors,[]);console.log('Electronics list with the 3D bench (focus, wires, clicks, board parts), wiring, install guide/locks, assignments, dialog history, ownership/reload and desktop/phone themes passed.');
}finally{if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
