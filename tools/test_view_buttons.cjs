#!/usr/bin/env node
'use strict';
// The buttons on the 3D view (js/view-buttons.js, js/view-settings.js, defaults/view-buttons.json): they fly the drone,
// and are moved, sized, shaped, named, coloured, added, removed, undone and kept; each screen its own.
const assert=require('assert');
const {serve,launch,flying}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});const errors=[];
 const open=async(width,height)=>{const page=await(await browser.newContext({viewport:{width,height}})).newPage();page.on('pageerror',e=>errors.push(e.stack));await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());await page.addInitScript(flying);
  page.load=async()=>{await page.goto('http://127.0.0.1:'+server.address().port);await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready);await page.evaluate(async()=>{fleetSelect(fleet.drones[0].id);await testReady();running=false;});};await page.load();return page;};
 const text=(page,id)=>page.evaluate(id=>$('#'+id).querySelector('.vb-t').textContent,id);

 const flight=async()=>{ // Arm, Take off and Land, from the view; to the real drone they are pressed twice
  const page=await open(1440,900);
  await page.click('#flyBtn');assert(/Arm first/.test(await page.evaluate(()=>ARM.note.w[1])),'Take off before Arm says why');
  await page.click('#armBtn');assert(await page.waitForFunction(()=>running&&rtPilotOn('arm')&&runtimeState()[0]==='Running',null,{timeout:5000}).catch(()=>0),'Arm runs the simulation and the program');   // (from its next picture on)
  assert(await page.evaluate(()=>testFly(10,()=>pressPhase(brt.rt)===2)),'armed');assert.strictEqual(await text(page,'armBtn'),'Armed');
  await page.click('#flyBtn');assert(await page.evaluate(()=>testFly(15,()=>S.p[2]>.5||S.crashed))&&!await page.evaluate(()=>S.crashed),'takes off');assert.strictEqual(await text(page,'flyBtn'),'Land');
  await page.click('#flyBtn');assert(await page.evaluate(()=>testFly(15,()=>S.p[2]<.12))&&!await page.evaluate(()=>S.crashed),'lands');
  const live=await page.evaluate(()=>{const sent=[],real=cardProgPress,was=[DL.ws,DL.up,DL.rt];Object.assign(DL,{ws:{send(){},close(){}},up:true,rt:{...brt.rt,knobs:{...brt.rt.knobs,arm:0,fly:0}}});cardProgPress=a=>{sent.push(a);DL.rt.knobs[a]=1-DL.rt.knobs[a];return '';};
   const out=[droneOn()];for(const id of ['armBtn','armBtn','flyBtn','flyBtn','armBtn','flyBtn','armBtn']){vbPress(vbById(id),vb.nodes.get(id));out.push(sent.length);}
   cardProgPress=real;[DL.ws,DL.up,DL.rt]=was;vb.ask=null;return out;});
  assert.deepStrictEqual(live,[true,0,1,1,2,2,3,4],'twice to arm and to take off, twice to disarm in flight; once to land and to disarm on the ground');
  await page.close();};

 const editing=async()=>{
  const page=await open(1440,900),box=id=>page.evaluate(id=>{const r=$('#'+id).getBoundingClientRect();return {x:r.x,y:r.y,w:r.width,h:r.height};},id),item=id=>page.evaluate(id=>vbById(id),id);
  const drag=async(q,dx,dy)=>{const x=q.x+q.w/2,y=q.y+q.h/2;await page.mouse.move(x,y);await page.mouse.down();await page.keyboard.down('Alt');await page.mouse.move(x+dx/2,y+dy/2);await page.mouse.move(x+dx,y+dy);await page.mouse.up();await page.keyboard.up('Alt');};
  const start=await page.evaluate(()=>vbItems().length);
  await page.click('#tSettings');await page.click('#setTabButtons');await page.click('#vbEdit');
  const a=await box('armBtn');await drag(a,-90,-200);const b=await box('armBtn');assert(Math.abs(b.x-a.x+90)<2&&Math.abs(b.y-a.y+200)<2,'dragged where it was put');assert(!await page.evaluate(()=>rtPilotOn('arm')),'and not pressed');
  await drag(await page.evaluate(()=>{const r=[...document.querySelectorAll('.vb-grip')][3].getBoundingClientRect();return {x:r.x,y:r.y,w:r.width,h:r.height};}),40,30);
  const c=await box('armBtn');assert(Math.abs(c.w-b.w-40)<2&&Math.abs(c.h-b.h-30)<2&&Math.abs(c.x-b.x)<2,'sized by a corner');
  await page.fill('#vbName','Motors');await page.click('[data-shape-is=circle]');await page.click('[data-color-is=good]');
  assert.strictEqual(await text(page,'armBtn'),'Motors');assert(await page.evaluate(()=>{const n=$('#armBtn');return getComputedStyle(n).borderRadius==='50%'&&n.offsetWidth===n.offsetHeight&&n.hasAttribute('data-color');}),'shape and colour');
  const home=await box('homeBtn'),row=await box('tEdit');await drag(home,row.x-home.x-20,row.y-home.y);assert.strictEqual((await item('homeBtn')).at,'bar','dropped into the row');
  await drag(await box('tChase'),-60,200);assert.notStrictEqual((await item('tChase')).at,'bar','and out of it');
  await page.evaluate(()=>{vbSelect('pokeBtn');document.activeElement.blur();});await page.keyboard.press('Delete');assert.strictEqual(await item('pokeBtn'),null);await page.keyboard.press('Control+z');assert(await item('pokeBtn'),'undone');
  await page.evaluate(()=>{vbSelect(null);vbRemove('pokeBtn');});await page.evaluate(()=>vbSelect(null));await page.selectOption('#vbAdd','knob:setLevel');const id=await page.evaluate(()=>vb.sel);assert.strictEqual(await text(page,id),'Set level','a control of the program');
  await page.click('#vbEdit');await page.keyboard.press('Escape');const kept=()=>page.evaluate(()=>JSON.stringify(vbItems())),was=await kept();await page.load();assert.strictEqual(await kept(),was,'kept');
  await page.evaluate(()=>document.activeElement.blur());await page.keyboard.down('p');assert(await page.evaluate(()=>!!poke.src),'a removed button\'s key still works');await page.keyboard.up('p');
  await page.evaluate(()=>setKeyLayout('game'));assert.deepStrictEqual(await page.evaluate(()=>['padLUp','padRUp'].map(i=>vbById(i).act)),['fwd','up'],'own buttons follow the keys too');
  await page.click('#tSettings');await page.click('#setTabKeys');await page.click('[data-key-for=arm]');await page.keyboard.press('b');assert.deepStrictEqual(await page.evaluate(()=>[keyOf('arm'),keyAct('KeyB')]),['B','arm']);
  await page.click('#setTabButtons');await page.click('.set-preset >> text=Standard');assert.strictEqual(await page.evaluate(()=>vb.own.full===null&&vbItems().length),start,'back to the preset');
  await page.evaluate(()=>setUiMode('phone'));assert.notStrictEqual(await page.evaluate(()=>vbItems().length),start,'the phone layout has its own');await page.close();};

 // What flies the drone is the program's: its controls, by its names and in its groups; each leads to its place in the FC lab
 const program=async()=>{const page=await open(1440,900),use=(file,label)=>page.evaluate(async([file,label])=>{const p=await(await fetch('/defaults/programs/'+file+'.json')).json(),P=JSON.parse(p.panel||'{}');if(label)P.knobs.find(k=>k.pilot==='arm').label=label;setSoftware({files:p.files,panel:JSON.stringify(P),constants:p.constants},'t');while(brt.rt?.C?.panel?.knobs?.length!==(P.knobs||[]).length)await new Promise(r=>setTimeout(r,30));vbSync();},[file,label]);
  const shown=id=>page.evaluate(id=>!$('#'+id).hidden,id),groups=()=>page.evaluate(()=>Object.fromEntries(vbActions().map(([g,a])=>[g,a])));
  let g=await groups();assert(g['Program · Flight'].includes('arm')&&g['Program · Flight'].includes('knob:manual')&&g['Program · Sticks'].includes('up')&&g['Program · Moves'].includes('knob:turn'),'in the program\'s groups');assert(!g.Drone.includes('arm'));
  await page.click('#tSettings');await page.click('#setTabButtons');await page.click('#vbEdit');await page.evaluate(()=>vbSelect('armBtn'));
  await page.click('.set-places [data-lab=arm]');await page.waitForFunction(()=>LAB.frame?.contentDocument?.querySelector('.fm-row.at')?.dataset.knob==='arm');
  await page.click('#viewSim');await page.click('.set-places [data-lab=flightPi]');assert(await page.evaluate(()=>{const c=LAB.frame.contentDocument.getElementById('code');return LAB.frame.contentWindow.fcIde.status().file==='flightPi'&&/knobs\.arm/.test(c.value.slice(c.selectionStart,c.selectionEnd));}),'the line that reads it');
  await page.click('#viewSim');assert(await page.evaluate(()=>vb.edit&&vb.sel==='armBtn'),'and back as it was');await page.evaluate(()=>{vbEditSet(false);vsOpen(false);});
  await use('flight-pi','Motors on');assert.strictEqual(await text(page,'armBtn'),'Motors on','its own name');
  await use('position-hold-pi');g=await groups();assert(g['Program · Flight'].includes('knob:startHover')&&!Object.values(g).flat().includes('arm'),'another program, other controls');
  for(const id of ['armBtn','flyBtn','padLUp','sportBtn'])assert(!await shown(id),id+' has nothing to work');assert(await shown('runBtn')&&await shown('recBtn'));await page.close();};

 // Every preset, at every size: all inside the view, none over another
 const sizes=async()=>{const page=await open(1920,1080);for(const [w,h] of [[1920,1080],[1366,768],[1000,800],[700,900],[390,844],[360,640]]){await page.setViewportSize({width:w,height:h});await page.waitForTimeout(150);
  const bad=await page.evaluate(()=>Object.keys(VB_DEF.presets).flatMap(k=>{vbUse(k===VB_DEF.start?null:vbPreset(k));vbPlace();const W=vbLayer().clientWidth,H=vbLayer().clientHeight,R=[...vb.rects],out=[];if(!W)return [];R.forEach(([a,r],i)=>{if(r.x<0||r.y<0||r.x+r.w>W||r.y+r.h>H)out.push(k+' '+a+' outside');for(const [b,q] of R.slice(i+1))if(r.x<q.x+q.w-1.5&&q.x<r.x+r.w-1.5&&r.y<q.y+q.h-1.5&&q.y<r.y+r.h-1.5)out.push(k+' '+a+' over '+b);});return out;}));
  assert.deepStrictEqual(bad,[],w+'x'+h);}await page.close();};

 await Promise.all([flight(),editing(),sizes()]);await program();assert.deepStrictEqual(errors,[]);
 console.log('ok   Arm, Take off and Land from the view (twice for the real drone); buttons moved, sized, shaped, named, added, removed, undone, kept; keys; the program\'s controls and their place in the FC lab; every preset fits six sizes');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
