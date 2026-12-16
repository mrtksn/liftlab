#!/usr/bin/env node
'use strict';
// Load and Save in the FC lab: Load lists the person's presets, a file they open and the collection (defaults/index.json,
// asked again each time), picks the one the project is closest to, says what changes; Cancel changes nothing, Load takes
// it and keeps the drone's own values unless told not to. Save keeps the program as a preset, in this browser, or as a
// file. And what the collection starts: a lab with no program, its library.
const fs=require('fs'),path=require('path'),assert=require('assert');
const {root,serve,launch}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await launch({args:['--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[],asked=[];
  page.on('pageerror',e=>errors.push(e.stack));page.on('dialog',d=>{asked.push(d.message());d.accept();});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  await page.evaluate(async()=>{const p=await (await fetch('/defaults/programs/flight-pi.json')).json(),C=JSON.parse(p.constants),P=JSON.parse(p.panel);
    delete C.awayLand;delete C.stickLeash;C.padSpeed=.5;C.idle=.2;C.armPeak=1.3;C.levelZ=[.01,.02,.99];C.levelX=[1,0,0];delete P.pi.cover;
    setSoftware({files:{...p.files,climb:'function climb(st, knobs, dt) {\n  return st.hover + C.padSpeed * 0;\n}\n'},panel:JSON.stringify(P),constants:JSON.stringify(C)},'test');});
  await page.click('#viewLab');await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);
  const lab=page.frames().find(f=>/fc-ide/.test(f.url()));
  const ask=async()=>{await lab.click('#loadBtn');await lab.waitForFunction(()=>document.getElementById('loadDlg').open);},
    dlg=()=>lab.evaluate(()=>({pick:document.querySelector('[name=loadPick]:checked')?.value,ids:[...document.querySelectorAll('[name=loadPick]')].map(x=>x.value),what:document.getElementById('loadWhat').innerText,go:!document.getElementById('loadGo').disabled,cal:!document.getElementById('loadCal').hidden})),
    proj=()=>lab.evaluate(()=>JSON.stringify(fcIde.P0())),ids=JSON.parse(fs.readFileSync(path.join(root,'defaults/index.json'),'utf8')).programs.map(p=>p.id);
  // what it says, and Cancel
  const was=await proj();await ask();let d=await dlg();
  assert.deepStrictEqual(d.ids,ids.map(i=>i==='starter'?'design-starter':i),'the collection, with the starter for this drone');
  assert(d.pick==='flight-pi'&&d.go&&!d.cal&&/changed: climb/.test(d.what)&&/removed: .*padSpeed/.test(d.what)&&/New constants: .*stickLeash/.test(d.what),'it lists what changes: '+JSON.stringify(d));
  if(process.env.SHOT)await page.screenshot({path:process.env.SHOT});
  await lab.click('#loadCancel');assert.strictEqual(await proj(),was,'Cancel: nothing changed');
  await ask();await page.keyboard.press('Escape');await lab.waitForFunction(()=>!document.getElementById('loadDlg').open);assert.strictEqual(await proj(),was,'Esc: nothing changed');
  // Reset, the values kept
  await ask();await lab.click('#loadGo');await lab.waitForFunction(()=>JSON.parse(fcIde.P0().constants).awayLand===0);
  const r=await lab.evaluate(()=>({C:JSON.parse(fcIde.P0().constants),P:JSON.parse(fcIde.P0().panel),climb:fcIde.P0().files.climb,errors:rtCompile(fcIde.P0()).errors}));
  assert.deepStrictEqual([r.C.idle,r.C.armPeak,r.C.levelZ[0],r.C.stickLeash,'padSpeed' in r.C],[.2,1.3,.01,.2,false]);
  assert(/heldAfter/.test(r.climb)&&r.P.pi.cover&&r.P.cover&&!r.errors.length,'the new functions and panel, and it compiles: '+JSON.stringify(r.errors));
  await ask();d=await dlg();assert(!d.go&&/already/.test(d.what),'reset once: nothing more to change: '+d.what);
  // the values too: it says so, and that the calibration goes
  await lab.click('#loadValues');d=await dlg();assert(d.go&&d.cal&&/Values changed: .*levelZ/.test(d.what),'it says which values go: '+d.what);
  if(process.env.SHOT)await page.screenshot({path:process.env.SHOT.replace('.png','-values.png')});
  await lab.click('#loadGo');const def=JSON.parse(fs.readFileSync(path.join(root,'defaults/programs/flight-pi.json'),'utf8'));
  const V=await page.evaluate(()=>designValues()),low=V['battery.low'];assert.strictEqual(low,13.2);
  assert.deepStrictEqual(await lab.evaluate(()=>{const p=fcIde.P0();return [p.files,JSON.parse(p.panel),JSON.parse(p.constants)];}),[def.files,JSON.parse(def.panel),{...JSON.parse(def.constants),awayVolts:low,mixYaw:V['mix.yaw']}],'the default, with this design\'s battery limit and mixer');
  // another default: this drone's starter, none of the flight program left
  await ask();await lab.check('[value=design-starter]');await lab.click('#loadGo');
  assert.deepStrictEqual(await lab.evaluate(()=>[Object.keys(fcIde.P0().files).sort(),rtCompile(fcIde.P0()).errors.length]),[['armDisarm','tick'],0]);
  await ask();assert.strictEqual((await dlg()).pick,'design-starter');await lab.click('#loadCancel');
  await lab.evaluate(()=>fcIde.saveDesign());await lab.evaluate(()=>document.getElementById('closeIde').click());
  // a flight program mixed with position-hold-pi (2026-12-10): the Control tab says that Arm does nothing, and Reset mends it
  await page.evaluate(async()=>{const get=async n=>await (await fetch('/defaults/programs/'+n+'.json')).json(),p=await get('flight-pi'),C=JSON.parse(p.constants);C.levelZ=[.01,.02,.99];C.levelX=[1,0,0];C.idle=.2;
    setSoftware(rtResetProject({files:p.files,panel:p.panel,constants:JSON.stringify(C)},await get('position-hold-pi')).project,'test');UI_PANELS.select('control');if(!running)running=true;});
  await page.waitForFunction(()=>{const w=document.getElementById('rtDead');return w&&!w.hidden&&/Arm.*nothing/.test(w.textContent);});
  await page.click('#viewLab');await lab.waitForFunction(()=>!!fcIde.P0().files.hover);await ask();d=await dlg();assert(d.pick==='flight-pi'&&/Removed: hover/.test(d.what),d.what);
  await lab.click('#loadGo');await lab.waitForFunction(()=>!fcIde.P0().files.hover);
  const m=await lab.evaluate(()=>({C:JSON.parse(fcIde.P0().constants),tick:fcIde.P0().files.tick,errors:rtCompile(fcIde.P0()).errors}));
  assert(/flight\(/.test(m.tick)&&m.C.idle===.2&&m.C.levelZ[0]===.01&&!m.errors.length);assert.strictEqual(asked.length,0,asked.join('|'));
  // the lab by itself, the first time: the collection's starter and library; New; and the defaults not coming
  const alone=await browser.newPage({viewport:{width:1400,height:900}});alone.on('pageerror',e=>errors.push(e.stack));alone.on('dialog',x=>x.accept());await alone.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await alone.goto('http://127.0.0.1:'+server.address().port+'/fc-ide.html');await alone.evaluate(()=>localStorage.clear());await alone.reload();
  await alone.waitForFunction(()=>/throttle/.test(fcIde.P0().files.tick)&&!!fcIde.P0().files.armDisarm&&document.querySelectorAll('#libList li').length===3);
  const ui=()=>alone.evaluate(()=>({open:document.getElementById('loadDlg').open,save:document.getElementById('saveDlg').open,pick:document.querySelector('[name=loadPick]:checked')?.closest('label').innerText||'',list:document.getElementById('loadList').innerText,what:document.getElementById('loadWhat').innerText,say:document.getElementById('loadSay').innerText,
    vals:document.getElementById('loadValues').checked,go:!document.getElementById('loadGo').disabled})),load=async()=>{await alone.click('#loadBtn');await alone.waitForFunction(()=>document.getElementById('loadDlg').open);},shot=async n=>{if(process.env.SHOT)await alone.screenshot({path:process.env.SHOT.replace('.png','-'+n+'.png')});};
  // Blank: nothing of one's own kept, asked first
  await alone.evaluate(()=>{fcIde.P0().files.mine='function mine(x) {\n  return x;\n}\n';});await load();await alone.check('[value=blank]');let u=await ui();
  assert(/Removed:.*mine/.test(u.what)&&!u.vals&&await alone.evaluate(()=>!!fcIde.P0().files.mine),'Blank: it asks first: '+u.what);await alone.click('#loadGo');
  assert.deepStrictEqual(await alone.evaluate(()=>[Object.keys(fcIde.P0().files),fcIde.P0().constants.trim(),rtCompile(fcIde.P0()).errors.length]),[['tick'],'{}',0]);
  // Save: a name first, not one of LiftLab's; kept through a reload, whole; the same name again takes its place
  await load();await alone.check('[value=flight-pi-hand]');await alone.click('#loadGo');
  await alone.evaluate(()=>{const p=fcIde.P0(),C=JSON.parse(p.constants);C.levelZ=[.01,.02,.99];C.idle=.2;p.constants=JSON.stringify(C);localStorage.setItem('fcide.project',JSON.stringify(p));});
  await alone.click('#saveBtn');await alone.waitForFunction(()=>document.getElementById('saveDlg').open);assert(await alone.isDisabled('#saveGo'),'no name yet');await alone.fill('#saveName','Flight program');assert(await alone.isDisabled('#saveGo'),'a name of LiftLab\'s');
  await alone.fill('#saveName','  As flown  ');await shot('save');await alone.keyboard.press('Enter');await alone.waitForFunction(()=>!document.getElementById('saveDlg').open);
  await alone.reload();await alone.waitForFunction(()=>window.fcIde&&document.querySelectorAll('#libList li').length===3);
  await alone.click('#saveBtn');await alone.waitForFunction(()=>document.getElementById('saveDlg').open);assert.deepStrictEqual([await alone.inputValue('#saveName'),await alone.innerText('#saveGo')],['As flown','Replace preset'],'it knows its name');
  // (Export, under its name)
  const [down]=await Promise.all([alone.waitForEvent('download'),alone.click('#saveFile')]);assert.strictEqual(down.suggestedFilename(),'as-flown.json');
  const file=JSON.parse(fs.readFileSync(await down.path(),'utf8'));assert(file.files.tick&&JSON.parse(file.constants).idle===.2,'the file: the program, whole');
  // Load: one's own first, brings its own values
  await load();u=await ui();assert(/As flown/.test(u.pick)&&/what you have/.test(u.pick)&&!u.go&&u.list.indexOf('As flown')<u.list.indexOf('self-tuning'),'one\'s own preset, the one it has: '+u.pick);
  await alone.check('[value=flight-pi]');u=await ui();assert(u.vals&&/steadyAxis/.test(u.what)&&u.go,'the self-tuning one: the new functions, the values kept');await shot('load');await alone.click('#loadGo');
  assert.deepStrictEqual(await alone.evaluate(()=>[JSON.parse(fcIde.P0().constants).idle,!!fcIde.P0().files.steady,rtCompile(fcIde.P0()).errors.length]),[.2,true,0]);
  await alone.evaluate(()=>{const p=fcIde.P0(),C=JSON.parse(p.constants);C.idle=.3;p.constants=JSON.stringify(C);});
  await load();await alone.locator('label',{hasText:'As flownSaved'}).click();u=await ui();assert(!u.vals&&/Values changed: .*idle/.test(u.what)&&/Removed: .*steady/.test(u.what),u.what);
  // (mine first: saved from the dialog, then back in it)
  await alone.click('#loadSave');await alone.waitForFunction(()=>document.getElementById('saveDlg').open);await alone.fill('#saveName','Tuned');await alone.click('#saveGo');await alone.waitForFunction(()=>/Tuned/.test(document.getElementById('loadList').innerText));u=await ui();assert(u.open&&!u.save&&/As flown/.test(u.pick),'saved, and the same one picked');
  await alone.click('#loadGo');const back=await alone.evaluate(()=>fcIde.P0());assert.deepStrictEqual([back.files,JSON.parse(back.constants),JSON.parse(back.panel)],[file.files,JSON.parse(file.constants),JSON.parse(file.panel)],'what was saved, exactly');
  // Delete: pressed twice
  await load();const del=alone.getByRole('button',{name:'Delete Tuned'});await del.click();assert(/Tuned/.test((await ui()).list),'asked first');await alone.getByRole('button',{name:/Delete Tuned for good/}).click();await alone.waitForFunction(()=>!/Tuned/.test(document.getElementById('loadList').innerText));
  // a file: in the list, picked; one that isn't a program says so
  const own=JSON.stringify({files:{tick:'function tick(st, s, knobs, dt) {\n  return { out: [], show: {}, panic: 0 };\n}\n'},panel:'{}',constants:'{}'}),give=(name,text)=>alone.setInputFiles('#importIn',{name,mimeType:'application/json',buffer:Buffer.from(text)});
  await give('bad.json','{"a":1}');await alone.waitForFunction(()=>/bad.json: it isn't/.test(document.getElementById('loadSay').innerText));
  await give('mine.json',own);await alone.waitForFunction(()=>/mine/.test(document.querySelector('[name=loadPick]:checked')?.closest('label').innerText||''));assert.strictEqual((await ui()).say,'');await alone.click('#loadGo');await alone.waitForFunction(()=>Object.keys(fcIde.P0().files).join()==='tick');
  // LiftLab's changed while the page was open: Load has the new ones. (On 2026-12-16 an open page offered the programs of when it was opened)
  await alone.route('**/defaults/programs/starter.json',r=>r.fulfill({contentType:'application/json',body:JSON.stringify({files:{tick:'function tick(st, s, knobs, dt) {\n  return { out: [], show: {}, panic: 0 };\n}\n',later:'function later(x) {\n  return x;\n}\n'},panel:'{}',constants:'{}'})}));
  await load();await alone.check('[value=starter]');assert(/later/.test((await ui()).what),'the programs as they are now');await alone.keyboard.press('Escape');assert(!(await ui()).open);
  // LiftLab's not coming: it says so, and one's own are there
  await alone.route('**/defaults/**',r=>r.abort());await load();u=await ui();assert(/didn't load/.test(u.say)&&/As flown/.test(u.list),'one\'s own without LiftLab\'s: '+u.say);await alone.click('#loadCancel');
  await alone.evaluate(()=>localStorage.clear());await alone.reload();await alone.waitForFunction(()=>document.body.innerText.includes('defaults didn\'t load'));
  assert.deepStrictEqual(errors,[]);
  console.log('ok   Load and Save: it lists, asks, keeps the drone\'s own values or not; presets kept, replaced, deleted, files; a mix of two programs mended; the collection starts a new lab');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
