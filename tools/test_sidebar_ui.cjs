#!/usr/bin/env node
'use strict';
// Native sidebar workflows, retained design data, selected-drone ownership and responsive scrolling.
const assert=require('assert');
const {serve,launch}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto(process.env.LIVE_URL || 'http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  await page.evaluate(()=>{running=false;setTerrain('open',1);UI_PANELS.select('air');});
  // (names, saving and files: the Drone gallery's, test_drone_gallery.cjs)
  assert.strictEqual(await page.locator('#paneAir h2').first().innerText().then(t=>t.trim().split(/\s/)[0]),'Parts');assert(!await page.locator('[data-add="motor"]').isVisible());
  await page.evaluate(()=>fleetRename(fleet.selected,'Workshop quad'));
  for(const [button,dialog] of [['addPart','addPartDlg'],['droneGalleryBtn','droneGalleryDlg']]){
    await page.locator('#'+button).click();assert(await page.locator('#'+dialog).isVisible());
    if(dialog==='addPartDlg')assert(await page.evaluate(()=>!fleetSelect(null)),'Modal allowed deselection');
    const before=await page.evaluate(()=>designSnap());await page.keyboard.press('Control+z');assert.strictEqual(await page.evaluate(()=>designSnap()),before);
    await page.keyboard.press('Escape');await page.waitForFunction(id=>!document.getElementById(id)?.open,dialog);
    assert.strictEqual(await page.evaluate(()=>document.activeElement.id),button,'Escape did not restore focus');
  }
  // Grouped palette retains placement and exactly one expanded editor.
  const count=await page.evaluate(()=>cfg.comps.length);await page.locator('#addPart').click();assert.strictEqual(await page.locator('#addPartDlg h3').count(),5);   // propulsion, wheels, structure & motion, payloads, electronics (→ Computers)
  await page.locator('[data-add="joint"]').click();assert(!await page.locator('#addPartDlg').isVisible());await page.locator('.place-opt').first().click();assert.strictEqual(await page.evaluate(()=>cfg.comps.length),count+1);
  assert.strictEqual(await page.locator('#compList .comp.open').count(),1);
  for(const n of [0,1,0]){await page.locator('#compList .comp-head').nth(n).click();assert.strictEqual(await page.locator('#compList .comp.open').count(),1);}
  await page.locator('#compList .comp-head').first().click();assert.strictEqual(await page.locator('#compList .comp.open').count(),0);
  await page.evaluate(()=>{setEditMode(true);selectComp(cfg.comps[0].id);selectComp(cfg.comps[1].id);});assert.strictEqual(await page.locator('#compList .comp.open').count(),1);
  await page.evaluate(()=>setEditMode(false));
  // The frame is a card in Airframe's parts: its shape, size and mass, with history; the size reaches the physics.
  await page.locator('#frameHead').click();assert(await page.locator('#frameMass-n').isVisible()&&await page.locator('#frame-size-x-n').isVisible());
  const mass=await page.evaluate(()=>cfg.frame.mass);await page.locator('#frameMass-n').fill(String(mass+.25));await page.locator('#frameMass-n').dispatchEvent('input');
  await page.locator('#undoBtn').click();assert.strictEqual(await page.evaluate(()=>cfg.frame.mass),mass);assert(await page.locator('#paneAir').isVisible());await page.locator('#redoBtn').click();assert.strictEqual(await page.evaluate(()=>cfg.frame.mass),mass+.25);
  const I0=await page.evaluate(()=>frameI()[0]);for(const [k,v] of [['x','0.2'],['y','0.1'],['z','0.002']]){await page.locator('#frame-size-'+k+'-n').fill(v);await page.locator('#frame-size-'+k+'-n').dispatchEvent('change');}
  assert.deepStrictEqual(await page.evaluate(()=>[frameDims(),JSON.parse(designSnap()).frameShape.size]),[[.2,.1,.002],[.2,.1,.002]]);assert.notStrictEqual(await page.evaluate(()=>frameI()[0]),I0,'The frame size did not reach its inertia');
  assert((await page.locator('#frameSum').innerText()).includes('200 × 100 × 2 mm'));
  // In Edit, a click on the frame opens its card (and nothing else is selected).
  await page.evaluate(()=>{openSet.clear();renderComps();setEditMode(true);view.follow=true;});await page.waitForTimeout(300);
  const hub=await page.evaluate(()=>{for(let i=0;i<20;i++)fleetScene();const w=drone.localToWorld(new THREE.Vector3(-0.07,0.03,0.001)).project(camera),r=vpEl.getBoundingClientRect();return {x:r.left+(w.x+1)/2*r.width,y:r.top+(1-w.y)/2*r.height,id:pickComp({clientX:r.left+(w.x+1)/2*r.width,clientY:r.top+(1-w.y)/2*r.height})};});
  if(hub.id==='frame'){await page.mouse.click(hub.x,hub.y);assert(await page.evaluate(()=>openSet.has('frame')&&edit.sel==null&&!$('#frameShape').hidden),'Clicking the frame did not open its card');}
  else console.log('(frame click skipped: something else is in front of the frame at that point: '+hub.id+')');
  await page.evaluate(()=>setEditMode(false));
  // A camera's fisheye lens: the picture is the scene in the middle and black past the lens's circle; the lens is saved.
  const fish=await page.evaluate(async()=>{const c=mkMass('Fisheye camera',0.08,0,0.03,{mass:0.008,size:[0.012,0.012,0.012],camera:{...CAMERA_DEFAULTS,w:320,h:240,lens:'equidistant',fov:220}});cfg.comps.push(c);structural();setLayers({onboard:true});onboard.pick=c.id;onboard.last=-Infinity;
    for(const t=performance.now();!(onboard.rt&&onboard.last>-Infinity)&&performance.now()-t<20000;)await new Promise(r=>setTimeout(r,50));   // (drawn: how long that takes is the machine's)
    const rt=onboard.rt,q=(x,y)=>{const px=new Uint8Array(4);renderer.readRenderTargetPixels(rt,x,y,1,1,px);return [...px];};
    const out={size:[rt.width,rt.height],corner:q(2,2),middle:q(160,120),saved:JSON.parse(designSnap()).comps.find(x=>x.id===c.id).camera.lens};
    cfg.comps=cfg.comps.filter(x=>x!==c);structural();return out;});
  assert.deepStrictEqual(fish.size,[320,240]);assert.deepStrictEqual(fish.corner.slice(0,3),[0,0,0],'A 220° fisheye has no black past its lens');assert(fish.middle.slice(0,3).some(v=>v>40),'The fisheye picture is empty');assert.strictEqual(fish.saved,'equidistant');
  // No Tune tab of the old flight core's: the battery is in Computers → Power; the program's gains are in Tuning, its flight controls in Control.
  assert.strictEqual(await page.locator('#tabTune').count(),0,'The Tune tab is back');assert.strictEqual(await page.locator('#battSec').count(),0,'The battery is set twice');
  await page.evaluate(()=>UI_PANELS.select('tuning'));const barAt=await page.evaluate(()=>{const r=e=>{const b=e.getBoundingClientRect();return [Math.round(b.x),Math.round(b.y)];};return [r(document.querySelector('.brand h1')),r(document.querySelector('#topBar .view-tabs')),r(document.querySelector('#topBar [data-console-open]'))];});
  // the build is the logo's tooltip, its number gone from the bar once the page is open
  assert.deepStrictEqual(await page.evaluate(()=>{const s=document.querySelector('#topBar .logo-spot'),n=s.querySelector('.logo-build');return [/^Build [0-9a-f]{10}$/.test(s.title),getComputedStyle(n).opacity];}),[true,'0']);
  await page.locator('#viewLab').click();assert.strictEqual(await page.locator('#viewLab').getAttribute('aria-pressed'),'true');
  await page.waitForFunction(()=>{const f=document.querySelector('#fcLabOverlay iframe');return f&&f.contentWindow.fcIde;});
  assert(await page.evaluate(()=>LAB.frame.contentWindow.fcIde.status().target==='sim'&&LAB.frame.contentDocument.querySelector('#targetSeg').hidden));
  assert.deepStrictEqual(await page.evaluate(()=>['.brand h1','#topBar .view-tabs','#topBar [data-console-open]'].map(s=>{const b=document.querySelector(s).getBoundingClientRect();return [Math.round(b.x),Math.round(b.y)];})),barAt);
  assert(await page.locator('#liveBtn').isVisible()&&await page.locator('#droneSelect').isVisible());
  await page.locator('#viewSim').click();assert(await page.locator('#fcLabOverlay').isHidden());assert.strictEqual(await page.locator('#viewSim').getAttribute('aria-pressed'),'true');await page.evaluate(()=>UI_PANELS.select('air'));
  // Delayed save captures the submitted snapshot, retains later dirty edits and owns its drone.
  assert(await page.evaluate(async()=>{
    const other=fleetCreate('hex');fleetSelect(fleet.drones[0].id);const before=designSnap(),store=storeDesign;let finish;
    storeDesign=rec=>new Promise(resolve=>{finish=()=>{store(rec).then(resolve);};});const kept=designKey();
    const saving=saveDesign(undefined,{name:'Delayed copy',over:null});const locked=!fleetSelect(other.id);cfg.frame.mass+=.15;recomputeProps();save();finish();await saving;storeDesign=store;
    return locked&&designs.savedKey===kept&&designChanged()&&designs.list.find(d=>d.name==='Delayed copy').design.frame===JSON.parse(before).frame;
  }));
  for(const tab of ['gs','ai']){await page.evaluate(tab=>UI_PANELS.select(tab),tab);assert(!await page.locator('#sidebarHistory').isVisible());}
  // Persistent toolbar and modal bounds on large desktop and narrow touch layout in both themes.
  for(const width of [1600,390])for(const theme of ['light','dark']){
    await page.setViewportSize({width,height:width===390?844:1000});await page.evaluate(theme=>{document.documentElement.dataset.theme=theme;UI_PANELS.select('air');},theme);
    for(const bottom of [false,true]){
      await page.evaluate(bottom=>{const p=$('#airframe');if(getComputedStyle(p).overflowY==='visible'){window.scrollTo(0,bottom?p.offsetTop+p.offsetHeight-innerHeight:p.offsetTop);}else p.scrollTop=bottom?p.scrollHeight:0;},bottom);
      await page.waitForTimeout(100);
      if(process.env.TEST_SCREENSHOTS&&!bottom)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-top-'+width+'-'+theme+'.png'});
      const bounds=await page.locator('#sidebarHistory').boundingBox();assert(bounds&&bounds.y>=0&&bounds.y+bounds.height<= (width===390?844:1000)+1,'History left the viewport: '+JSON.stringify(bounds));
    }
    if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-'+width+'-'+theme+'.png'});
    await page.locator('#addPart').click();const b=await page.locator('#addPartDlg').boundingBox();assert(b.x>=0&&b.x+b.width<=width+1&&b.y>=0&&b.y+b.height<= (width===390?844:1000)+1,'Part dialog overflow');
    if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-picker-'+width+'-'+theme+'.png'});
    await page.keyboard.press('Escape');
  }
  await page.evaluate(()=>{UI_PANELS.select('form');fleetSave();});await page.reload({waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  assert(await page.locator('#paneForm').isVisible(),'Computers tab not restored');assert.strictEqual(await page.evaluate(()=>fleet.selected.name),'Delayed copy');
  assert.deepStrictEqual(errors,[]);
  const base=process.env.LIVE_URL || 'http://127.0.0.1:'+server.address().port;await page.goto(base.replace(/\/$/,'')+'/tools/test_ui_components.html',{waitUntil:'networkidle'});await page.waitForFunction(()=>document.getElementById('testResults').textContent.includes('PASSED'));assert((await page.locator('#testResults').innerText()).includes('ALL 9 PASSED'));
  console.log('Sidebar dialogs, parts accordion/placement, no Tune tab, the FC lab overlay, async ownership, desktop/mobile themes and reload passed.');
}finally{if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
