#!/usr/bin/env node
'use strict';
// Send in the FC lab saves to the design: once the drone has taken the program, the design's program is the one sent
// (not the one saved before), and the simulator, waiting behind the connection, takes it at the disconnect.
// Only the transport is stubbed: the drone's replies are played into the drone link as the bridge sends them.
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..');
const server=http.createServer((req,res)=>{
  const file=path.resolve(root,'.'+new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html'));
  if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':file.endsWith('.json')?'application/json':'application/octet-stream');res.end(data);});
});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  page.on('dialog',d=>{errors.push('a dialog: '+d.message());d.dismiss();});
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  // The design's program: position hold
  await page.evaluate(async()=>{const p=await fetch('/defaults/programs/position-hold.json').then(r=>r.json());setSoftware({files:p.files,panel:p.panel,constants:p.constants},'test');});
  await page.click('#viewLab');await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);
  const lab=fn=>page.evaluate(fn);
  // Connected to the drone (a stub WebSocket), and it says it's there: its runtime panicked (nothing to confirm)
  await lab(()=>{
    const original=window.WebSocket;window.WebSocket=class {send(){} close(){this.onclose();}};
    try{dlConnect('ws://test.invalid');DL.ws.onopen();}finally{window.WebSocket=original;}
    // A batch from the drone (lab_tap.h): 0x62, the record count, then each record: type, len (2 bytes), 8-byte head, data
    window.__drone=recs=>{
      const n=recs.reduce((s,r)=>s+8+((r.data.length+3)&~3),4),b=new Uint8Array(n);b[0]=0x62;b[1]=recs.length;let at=4;
      for(const r of recs){b[at]=r.type;b[at+2]=r.data.length&255;b[at+3]=r.data.length>>8;b.set(r.data,at+8);at+=8+((r.data.length+3)&~3);}
      DL.ws.onmessage({data:b.buffer});   // (as the bridge delivers it: LiftLab reads it, and passes it to the lab)
    };
    const tel=new Float32Array(11+21);tel[2]=1;   // (FLAGS: panicked)
    __drone([{type:0x8B,data:new Uint8Array(tel.buffer)}]);
  });
  assert.strictEqual(await lab(()=>LAB.frame.contentWindow.fcIde.status().target),'drone');
  // A drone whose program this page doesn't have: both tabs still draw
  await page.click('#viewSim');await lab(()=>{UI_PANELS.editor.select('tuning');UI_PANELS.readouts.select('control');});await page.waitForTimeout(500);
  assert(await page.locator('#rtRun').isVisible()&&await page.locator('#tuneHeadSec').isVisible());assert.deepStrictEqual(errors,[]);await page.click('#viewLab');
  // An edit in the lab, then Send
  await lab(()=>LAB.frame.contentWindow.fcIde.agentEdit({sendProbe:'function sendProbe(){return 1;}'},[]));
  assert(await lab(()=>!softwareOf().project.files.sendProbe),'not in the design before Send');
  const rt0=await lab(()=>{window.__rt0=brt.rt;return true;});
  await page.frameLocator('iframe[src*="fc-ide"]').locator('#goBtn').click();
  // Before the drone takes it, the design is as it was
  assert(await lab(()=>!softwareOf().project.files.sendProbe),'not saved before the drone has it');
  // The drone checked it: it has it
  await lab(()=>__drone([{type:0x81,data:new TextEncoder().encode('checked and self-tested: 1 tests')}]));
  assert(await lab(()=>!!softwareOf().project.files.sendProbe),'Send saved it to the design');
  assert(await lab(()=>swResetLater&&brt.rt===__rt0),'the simulator waits behind the connection');
  assert(await lab(()=>!LAB.frame.contentWindow.fcIde.status().unsaved),'the lab sees nothing unsaved');
  const said=await lab(()=>LAB.frame.contentWindow.fcIde.con().map(r=>r.text).join('\n'));
  assert.match(said,/saved to the design too/);
  // LiftLab's own send (a program's kept constants go back onto the drone: dlSendProgram) saves too, and the lab's
  // edits then start from it (no question about the design changing when the lab opens again)
  const why=await lab(()=>{const s=softwareOf().project,c=JSON.parse(s.constants);c.keptProbe=1.5;return dlSendProgram({files:s.files,panel:s.panel,constants:JSON.stringify(c,null,2)+'\n'},'keeping keptProbe');});
  assert.strictEqual(why,'');
  assert(await lab(()=>JSON.parse(softwareOf().project.constants).keptProbe===undefined),'not saved before the drone has it');
  await lab(()=>__drone([{type:0x81,data:new TextEncoder().encode('checked and self-tested: 1 tests')}]));
  assert(await lab(()=>JSON.parse(softwareOf().project.constants).keptProbe===1.5),'LiftLab\'s send saved it to the design');
  assert(await lab(()=>{const id=liftlabLab.selectedId(),p=softwareOf().project;return localStorage.getItem(`fcide.ll.${id}.base`)===JSON.stringify(JSON.stringify({files:p.files,panel:p.panel,constants:p.constants}));}),'the lab\'s starting point moved with it');
  // The Tuning tab on the drone: Keep is for the design only (the drone's image is the same: nothing goes up, it stays the
  // design's program); a constant goes up with the program, not while Arm is on
  await page.click('#viewSim');await lab(()=>{UI_PANELS.editor.select('tuning');UI_PANELS.readouts.select('control');});
  const slider=page.locator('#paneTuning .rt-knob input[type=range]').first();await slider.waitFor();
  const kn=await slider.getAttribute('data-knob'),U0=await lab(()=>{window.__U=DL.U;return true;});
  await slider.evaluate(n=>{n.value=+n.min+(n.max-n.min)*.75;n.dispatchEvent(new Event('input',{bubbles:true}));});const v=+await slider.inputValue();
  await page.locator('#tuneKeep').click();await page.waitForTimeout(400);
  assert.deepStrictEqual(await lab(()=>[DL.U===__U,DL.prog.key===dlKey(softwareOf().project)]),[true,true],'Keep sent something, or the drone no longer counts as running the design\'s');
  assert(Math.abs(await page.evaluate(n=>JSON.parse(softwareOf().project.panel).knobs.find(k=>k.name===n).value,kn)-v)<1e-9);assert.strictEqual(+await slider.inputValue(),v);
  await page.locator('#tuneFind').fill('keptprobe');await page.locator('#tuneC-keptProbe').fill('2.5');await page.locator('#tuneSave').waitFor();
  assert.strictEqual(await page.locator('#tuneSave').textContent(),'Save and send');
  await lab(()=>{rtNow().knobs.arm=1;});await page.waitForTimeout(400);assert(await page.locator('#tuneSave').isDisabled(),'Constants can be sent while armed');
  await lab(()=>{rtNow().knobs.arm=0;});await page.waitForTimeout(400);await page.locator('#tuneSave').click();
  assert(await lab(()=>DL.U!==__U&&!DL.U.done),'Save and send sent nothing');await page.waitForFunction(()=>/way to the drone/.test(document.getElementById('tuneBar')?.textContent||''));
  await lab(()=>__drone([{type:0x81,data:new TextEncoder().encode('checked and self-tested: 1 tests')}]));
  assert.deepStrictEqual(await lab(()=>[JSON.parse(DL.prog.snap.constants).keptProbe,JSON.parse(softwareOf().project.constants).keptProbe,DL.prog.key===dlKey(softwareOf().project)]),[2.5,2.5,true]);
  // Disconnected: the simulator starts again with it
  await lab(()=>DL.ws.close());
  assert(await lab(()=>!swResetLater&&brt.rt!==__rt0),'the simulator took it at the disconnect');
  assert.strictEqual(await lab(()=>LAB.frame.contentWindow.fcIde.status().target),'sim');
  assert.deepStrictEqual(errors,[]);
  console.log('Send saves the sent program to the design; the simulator takes it at the disconnect: passed');
}finally{await browser?.close();server.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
