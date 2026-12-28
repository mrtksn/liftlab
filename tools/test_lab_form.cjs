#!/usr/bin/env node
'use strict';
// The panel and the constants as forms in the FC lab (js/fc-ide-form.js): the form is what they open in, Code shows the
// JSON; a form edit writes that one file back as LiftLab writes JSON, keeps what the form doesn't show, renames reach
// the functions, the compiler's problems mark the row, and Undo takes each back.
const assert=require('assert');
const {serve,launch}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await launch({args:['--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>errors.push(e.stack));page.on('dialog',d=>d.accept());await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto('http://127.0.0.1:'+server.address().port+'/fc-ide.html');await page.evaluate(()=>localStorage.clear());
  // the flight program, with a key of its own the form doesn't know
  await page.evaluate(async()=>{const p=await (await fetch('/defaults/programs/flight-pi.json')).json(),P=JSON.parse(p.panel);P.mine={keep:'me'};
    localStorage.setItem('fcide.project',JSON.stringify({files:p.files,panel:JSON.stringify(P,null,2)+'\n',constants:p.constants,bench:'{}'}));localStorage.setItem('fcide.file','"#panel"');});
  await page.reload();await page.waitForFunction(()=>window.fcIde&&document.querySelectorAll('.fm-knob[data-knob]').length>0);
  const P=()=>page.evaluate(()=>{const p=fcIde.P0();return {panel:p.panel,constants:p.constants,files:JSON.stringify(p.files)};});
  const was=await P();
  assert.strictEqual(await page.evaluate(()=>document.querySelector('#viewSeg [data-v=form]').getAttribute('aria-pressed')),'true','the panel opens as a form');
  // the ESP32's own cover: shown, off and on
  const own=()=>page.locator('[data-f=cover]');assert(await own().isChecked(),'the ESP32 flies on without the Pi');await own().click();assert.strictEqual(JSON.parse((await P()).panel).cover,undefined);
  await page.evaluate(p=>{const q=JSON.parse(localStorage.getItem('fcide.project'));q.panel=p;localStorage.setItem('fcide.project',JSON.stringify(q));},was.panel);await page.reload();await page.waitForFunction(()=>window.fcIde&&document.querySelectorAll('.fm-knob[data-knob]').length>0);
  // a knob renamed: the functions follow, the rest of the panel as it was
  const uses=(was.files.match(/knobs\.fwdSpeed\b/g)||[]).length;assert(uses>0);
  await page.fill('[data-knob=fwdSpeed] .fm-name','fwdRate');await page.keyboard.press('Enter');
  let now=await P();
  assert.strictEqual((now.files.match(/knobs\.fwdRate\b/g)||[]).length,uses,'knobs.fwdSpeed renamed in the functions');
  assert.strictEqual(now.panel,was.panel.replace('"name": "fwdSpeed"','"name": "fwdRate"'),'only the name changed, as LiftLab writes JSON: '+now.panel.slice(0,80));
  assert.deepStrictEqual(JSON.parse(now.panel).mine,{keep:'me'},'a key of its own kept');assert.strictEqual(now.constants,was.constants,'the constants not touched');
  // a slider made a switch: what a switch hasn't goes
  await page.selectOption('[data-knob=fwdRate] select >> nth=0','switch');
  const k=JSON.parse((await P()).panel).knobs.find(x=>x.name==='fwdRate');assert(!('min' in k)&&!('step' in k)&&k.kind==='switch'&&k.value===1,JSON.stringify(k));
  // min over max: the compiler says so, on the row
  await page.fill('[data-knob=turnDeg] .fm-n >> nth=0','999');
  await page.waitForFunction(()=>document.querySelector('[data-knob=turnDeg]').classList.contains('bad')&&/max must be more than min/.test(document.querySelector('[data-problems]').textContent));
  // Undo (⌘Z) back to the start
  for(let i=0;i<3;i++)await page.click('[data-undo]');
  assert.deepStrictEqual(await P(),was,'three undos: as it was');assert(await page.isDisabled('[data-undo]'));
  await page.waitForFunction(()=>document.querySelector('[data-problems]').hidden);
  // Code shows the JSON, and is remembered for the panel only
  await page.click('#viewSeg [data-v=code]');assert.strictEqual(await page.inputValue('#code'),was.panel);
  await page.click('#fileList li:has-text("constants")');await page.waitForSelector('.fm-const');
  // a constant: its value, a list's item, renamed (the functions, its group and the design's link follow), deleted
  await page.fill('[data-const=turnRate] .fm-n','75');
  assert.strictEqual((await P()).constants.trimEnd(),was.constants.replace(/"turnRate": [\d.]+/,'"turnRate": 75').trimEnd());
  await page.fill('[data-const=levelZ] .fm-n >> nth=1','-0.5');assert.strictEqual(JSON.parse((await P()).constants).levelZ[1],-0.5);
  await page.fill('[data-const=levelZ] .fm-n >> nth=1','x');assert.strictEqual(JSON.parse((await P()).constants).levelZ[1],-0.5,'not a number: not written');
  assert(await page.evaluate(()=>document.querySelector('[data-const=levelZ] .fm-n:nth-child(2)').classList.contains('bad')));
  await page.fill('[data-const=escMin] .fm-name','escStart');await page.keyboard.press('Enter');
  now=await P();const C=JSON.parse(now.constants),PP=JSON.parse(now.panel);
  assert(C.escStart!=null&&!('escMin' in C)&&Object.keys(C).indexOf('escStart')===Object.keys(JSON.parse(was.constants)).indexOf('escMin'),'renamed in its place');
  assert(PP.design.escStart==='esc.min'&&!PP.design.escMin&&PP.tags.some(t=>t.constants&&'escStart' in t.constants),'its link to the design and its group follow');
  assert(!/C\.escMin\b/.test(now.files)&&/C\.escStart\b/.test(now.files),'C.escMin renamed in the functions');
  await page.waitForTimeout(500);assert.deepStrictEqual(await page.evaluate(()=>fcIde.status().problems),[],'it compiles');
  await page.click('[data-const=escStart] [aria-label^=Delete]');assert(!('escStart' in JSON.parse((await P()).constants)),'deleted (after the question)');
  // the panel's history is its own: undo here takes back the constants' edits alone
  for(let i=0;i<4;i++)await page.click('[data-undo]');
  assert.deepStrictEqual(await P(),was,'the constants as they were');
  // Save beside a knob of the lab's panel (the bench here): where it stands becomes where the program starts it
  const mark=n=>page.getAttribute(`#knobs [data-keep=${n}]`,'data-state'),slide=(n,v)=>page.$eval(`#knobs .ide-knob:has([data-keep=${n}]) input[type=range]`,(e,v)=>{e.value=String(v);e.dispatchEvent(new Event('input',{bubbles:true}));},v);
  assert.strictEqual(await mark('turnDeg'),'saved');assert(!await page.$('#knobs [data-keep=arm]'),'Arm starts off every time: nothing to save');
  await slide('turnDeg',120);assert.strictEqual(await mark('turnDeg'),'changed');
  await page.click('#knobs [data-keep=turnDeg]');
  assert.strictEqual(JSON.parse((await P()).panel).knobs.find(k=>k.name==='turnDeg').value,120,'saved in the project');assert.strictEqual(await mark('turnDeg'),'saved');
  // JSON the form can't read: it says so, and Code mends it
  await page.click('#viewSeg [data-v=code]');await page.fill('#code','{ oops');await page.click('#viewSeg [data-v=form]');
  assert(/isn't JSON the form can read/.test(await page.textContent('.fm-note')));await page.click('.fm-note button');assert(await page.isHidden('#formHost'));
  // Inside LiftLab: Stop motors in the header, on every screen, lit while the motors may turn; the lab's Save saves in the design
  const ll=await (await browser.newContext({viewport:{width:1600,height:1000}})).newPage();ll.on('pageerror',e=>errors.push(e.stack));ll.on('dialog',d=>d.accept());await ll.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await ll.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await ll.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  const fly=()=>ll.evaluate(async()=>{running=false;for(let i=0;i<20;i++){fleetStep(100);await new Promise(r=>setTimeout(r,0));}});
  assert(await ll.evaluate(()=>document.getElementById('hdrStop').previousElementSibling.matches('[data-console-open]')),'beside Console');
  await ll.evaluate(()=>runtimeCtl('run'));await fly();await ll.waitForFunction(()=>runtimeState()[0]==='Running'&&document.getElementById('hdrStop').classList.contains('hot'));
  await ll.click('#hdrStop');await fly();await ll.waitForFunction(()=>runtimeState()[0]==='Ready'&&!document.getElementById('hdrStop').classList.contains('hot'));
  await ll.click('#viewLab');await ll.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);
  const lab=ll.frames().find(f=>/fc-ide/.test(f.url()));await lab.waitForSelector('#knobs [data-keep=turnDeg]',{state:'attached'});
  assert(await lab.isHidden('#panicBtn'),'the lab\'s own Stop is the header\'s');
  await lab.$eval('#knobs .ide-knob:has([data-keep=turnDeg]) input[type=range]',e=>{e.value='150';e.dispatchEvent(new Event('input',{bubbles:true}));});
  await lab.click('#knobs [data-keep=turnDeg]');
  assert.strictEqual(await ll.evaluate(()=>JSON.parse(softwareOf().project.panel).knobs.find(k=>k.name==='turnDeg').value),150,'saved in the design');
  assert.deepStrictEqual(await lab.evaluate(()=>[document.querySelector('#knobs [data-keep=turnDeg]').dataset.state,fcIde.status().unsaved,JSON.parse(fcIde.P0().panel).knobs.find(k=>k.name==='turnDeg').value]),['saved',false,150],'the lab has it too, nothing unsaved');
  assert.deepStrictEqual(errors,[]);
  console.log('ok: the panel and the constants as forms; Save beside the lab\'s knobs; Stop motors in the header');
}catch(e){console.error(e);process.exitCode=1;}finally{await browser?.close();server.close();}})();
