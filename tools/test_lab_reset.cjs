#!/usr/bin/env node
'use strict';
// Reset to defaults in the FC lab: the dialog lists the collection (defaults/index.json), picks the one the project is
// closest to, says what changes; Cancel changes nothing, Reset takes the default and keeps the drone's own values unless
// told not to. And what the collection starts: a lab with no program, its library, New.
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..');
const server=http.createServer((req,res)=>{const file=path.resolve(root,'.'+new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html'));
  if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':file.endsWith('.wasm')?'application/wasm':'application/octet-stream');res.end(data);});});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[],asked=[];
  page.on('pageerror',e=>errors.push(e.stack));page.on('dialog',d=>{asked.push(d.message());d.accept();});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  await page.evaluate(async()=>{const p=await (await fetch('/defaults/programs/flight-pi.json')).json(),C=JSON.parse(p.constants),P=JSON.parse(p.panel);
    delete C.awayLand;delete C.stickLeash;C.padSpeed=.5;C.idle=.2;C.armPeak=1.3;C.levelZ=[.01,.02,.99];C.levelX=[1,0,0];delete P.pi.cover;
    setSoftware({files:{...p.files,climb:'function climb(st, knobs, dt) {\n  return st.hover + C.padSpeed * 0;\n}\n'},panel:JSON.stringify(P),constants:JSON.stringify(C)},'test');});
  await page.click('#viewLab');await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);
  const lab=page.frames().find(f=>/fc-ide/.test(f.url()));
  const ask=async()=>{await lab.click('#resetProj');await lab.waitForFunction(()=>document.getElementById('resetDlg').open);},
    dlg=()=>lab.evaluate(()=>({pick:document.querySelector('[name=resetPick]:checked')?.value,ids:[...document.querySelectorAll('[name=resetPick]')].map(x=>x.value),what:document.getElementById('resetWhat').innerText,go:!document.getElementById('resetGo').disabled,cal:!document.getElementById('resetCal').hidden})),
    proj=()=>lab.evaluate(()=>JSON.stringify(fcIde.P0())),ids=JSON.parse(fs.readFileSync(path.join(root,'defaults/index.json'),'utf8')).programs.map(p=>p.id);
  // what it says, and Cancel
  const was=await proj();await ask();let d=await dlg();
  assert.deepStrictEqual(d.ids,ids.map(i=>i==='starter'?'design-starter':i),'the collection, with the starter for this drone');
  assert(d.pick==='flight-pi'&&d.go&&!d.cal&&/Replaced: climb/.test(d.what)&&/removed: .*padSpeed/.test(d.what)&&/New constants: .*stickLeash/.test(d.what),'it lists what changes: '+JSON.stringify(d));
  if(process.env.SHOT)await page.screenshot({path:process.env.SHOT});
  await lab.click('#resetCancel');assert.strictEqual(await proj(),was,'Cancel: nothing changed');
  await ask();await page.keyboard.press('Escape');await lab.waitForFunction(()=>!document.getElementById('resetDlg').open);assert.strictEqual(await proj(),was,'Esc: nothing changed');
  // Reset, the values kept
  await ask();await lab.click('#resetGo');await lab.waitForFunction(()=>JSON.parse(fcIde.P0().constants).awayLand===0);
  const r=await lab.evaluate(()=>({C:JSON.parse(fcIde.P0().constants),P:JSON.parse(fcIde.P0().panel),climb:fcIde.P0().files.climb,errors:rtCompile(fcIde.P0()).errors}));
  assert.deepStrictEqual([r.C.idle,r.C.armPeak,r.C.levelZ[0],r.C.stickLeash,'padSpeed' in r.C],[.2,1.3,.01,.2,false]);
  assert(/heldAfter/.test(r.climb)&&r.P.pi.cover&&!r.errors.length,'the new functions and panel, and it compiles: '+JSON.stringify(r.errors));
  await ask();d=await dlg();assert(!d.go&&/already/.test(d.what),'reset once: nothing more to change: '+d.what);
  // the values too: it says so, and that the calibration goes
  await lab.click('#resetValues');d=await dlg();assert(d.go&&d.cal&&/Values reset: .*levelZ/.test(d.what),'it says which values go: '+d.what);
  if(process.env.SHOT)await page.screenshot({path:process.env.SHOT.replace('.png','-values.png')});
  await lab.click('#resetGo');const def=JSON.parse(fs.readFileSync(path.join(root,'defaults/programs/flight-pi.json'),'utf8'));
  const low=await page.evaluate(()=>designValues()['battery.low']);assert.strictEqual(low,13.2);
  assert.deepStrictEqual(await lab.evaluate(()=>{const p=fcIde.P0();return [p.files,JSON.parse(p.panel),JSON.parse(p.constants)];}),[def.files,JSON.parse(def.panel),{...JSON.parse(def.constants),awayVolts:low}],'the default, with this design\'s battery limit');
  // another default: this drone's starter, none of the flight program left
  await ask();await lab.check('[value=design-starter]');await lab.click('#resetGo');
  assert.deepStrictEqual(await lab.evaluate(()=>[Object.keys(fcIde.P0().files).sort(),rtCompile(fcIde.P0()).errors.length]),[['armDisarm','tick'],0]);
  await ask();assert.strictEqual((await dlg()).pick,'design-starter');await lab.click('#resetCancel');
  await lab.evaluate(()=>fcIde.saveDesign());await lab.evaluate(()=>document.getElementById('closeIde').click());
  // a flight program mixed with position-hold-pi (2026-12-10): the Control tab says that Arm does nothing, and Reset mends it
  await page.evaluate(async()=>{const get=async n=>await (await fetch('/defaults/programs/'+n+'.json')).json(),p=await get('flight-pi'),C=JSON.parse(p.constants);C.levelZ=[.01,.02,.99];C.levelX=[1,0,0];C.idle=.2;
    setSoftware(rtResetProject({files:p.files,panel:p.panel,constants:JSON.stringify(C)},await get('position-hold-pi')).project,'test');UI_PANELS.readouts.select('control');if(!running)running=true;});
  await page.waitForFunction(()=>{const w=document.getElementById('rtDead');return w&&!w.hidden&&/Arm.*nothing/.test(w.textContent);});
  await page.click('#viewLab');await lab.waitForFunction(()=>!!fcIde.P0().files.hover);await ask();d=await dlg();assert(d.pick==='flight-pi'&&/Removed: hover/.test(d.what),d.what);
  await lab.click('#resetGo');await lab.waitForFunction(()=>!fcIde.P0().files.hover);
  const m=await lab.evaluate(()=>({C:JSON.parse(fcIde.P0().constants),tick:fcIde.P0().files.tick,errors:rtCompile(fcIde.P0()).errors}));
  assert(/flight\(/.test(m.tick)&&m.C.idle===.2&&m.C.levelZ[0]===.01&&!m.errors.length);assert.strictEqual(asked.length,0,asked.join('|'));
  // the lab by itself, the first time: the collection's starter and library; New; and the defaults not coming
  const alone=await browser.newPage({viewport:{width:1400,height:900}});alone.on('pageerror',e=>errors.push(e.stack));alone.on('dialog',x=>x.accept());await alone.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await alone.goto('http://127.0.0.1:'+server.address().port+'/fc-ide.html');await alone.evaluate(()=>localStorage.clear());await alone.reload();
  await alone.waitForFunction(()=>/throttle/.test(fcIde.P0().files.tick)&&!!fcIde.P0().files.armDisarm&&document.querySelectorAll('#libList li').length===3);
  await alone.evaluate(()=>{const p=JSON.parse(JSON.stringify(fcIde.P0()));fcIde.P0().files.mine='function mine(x) {\n  return x;\n}\n';});await alone.click('#newProj');await alone.waitForFunction(()=>document.getElementById('resetDlg').open&&document.getElementById('resetTitle').textContent==='Start over'&&/Removed: mine/.test(document.getElementById('resetWhat').innerText));assert(await alone.evaluate(()=>!!fcIde.P0().files.mine),'it asks first');await alone.click('#resetGo');await alone.waitForFunction(()=>!fcIde.P0().files.mine);
  // a file: the same dialog
  const own=JSON.stringify({files:{tick:'function tick(st, s, knobs, dt) {\n  return { out: [], show: {}, panic: 0 };\n}\n'},panel:'{}',constants:'{}'});
  await alone.setInputFiles('#importIn',{name:'mine.json',mimeType:'application/json',buffer:Buffer.from(own)});await alone.waitForFunction(()=>document.getElementById('resetDlg').open&&/mine.json/.test(document.getElementById('resetList').innerText));await alone.click('#resetGo');await alone.waitForFunction(()=>Object.keys(fcIde.P0().files).join()==='tick');
  await alone.route('**/defaults/**',r=>r.abort());await alone.evaluate(()=>localStorage.clear());await alone.reload();await alone.waitForFunction(()=>document.body.innerText.includes('defaults didn\'t load'));
  await alone.click('#resetProj');await alone.waitForTimeout(300);assert(!(await alone.evaluate(()=>document.getElementById('resetDlg').open)),'no defaults: no dialog, and it says why');
  assert.deepStrictEqual(errors,[]);
  console.log('ok   Reset to defaults: it lists, asks, keeps the drone\'s own values or not; a mix of two programs mended; the collection starts a new lab');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
