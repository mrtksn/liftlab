#!/usr/bin/env node
'use strict';
// Embedded FC Lab follows the selected drone and its connection.
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..');
const server=http.createServer((req,res)=>{
  const file=path.resolve(root,'.'+new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html'));
  if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':'application/octet-stream');res.end(data);});
});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto(process.env.LIVE_URL || 'http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  const ready=()=>page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);
  await page.click('#tabGs');
  assert(await page.locator('#liveConnectSec').isHidden());
  assert(!await page.locator('#airframe .section-links').getByText('Hardware connection').count());
  const first=await page.evaluate(()=>fleet.selected.id);
  const second=await page.evaluate(()=>fleetCreate('hex').id);
  await page.selectOption('#droneSelect',first);
  await page.click('#viewLab');await ready();
  assert(await page.locator('#liveBtn').isVisible());
  await page.evaluate(()=>LAB.frame.contentWindow.fcIde.agentEdit({draftProbe:'function draftProbe(){return 1;}'},[]));
  await page.selectOption('#droneSelect',second);await ready();
  assert(await page.evaluate(()=>!LAB.frame.contentWindow.fcIde.P0().files.draftProbe));
  await page.selectOption('#droneSelect','');
  assert(await page.locator('.lab-empty').isVisible());
  await page.selectOption('#droneSelect',first);await ready();
  assert(await page.evaluate(()=>!!LAB.frame.contentWindow.fcIde.P0().files.draftProbe));
  assert(await page.evaluate(()=>$('#liveConnectSec').hidden));
  // Stub only the transport. No physical connection or upload.
  await page.evaluate(()=>{
    const original=window.WebSocket;
    window.WebSocket=class {send(){} close(){this.onclose();}};
    try{dlConnect('ws://test.invalid');DL.ws.onopen();}finally{window.WebSocket=original;}
  });
  assert.strictEqual(await page.evaluate(()=>LAB.frame.contentWindow.fcIde.status().target),'drone');
  assert(await page.locator('#droneSelect').isDisabled());
  assert.match(await page.textContent('#droneSource'),/awaiting/);
  assert(await page.evaluate(()=>!$('#liveConnectSec').hidden));
  await page.evaluate(()=>{DL.telT=dlNow();dlRenderBtn();});
  assert.match(await page.textContent('#droneSource'),/Hardware · live/);
  await page.evaluate(()=>{DL.ws.close();});
  assert.strictEqual(await page.evaluate(()=>LAB.frame.contentWindow.fcIde.status().target),'sim');
  assert(await page.locator('#droneSelect').isEnabled());
  assert(await page.evaluate(()=>$('#liveConnectSec').hidden));
  await page.click('#liveBtn');await page.waitForSelector('dialog[open]');await page.keyboard.press('Escape');
  if(process.env.LAB_SHOT)await page.screenshot({path:process.env.LAB_SHOT});
  await page.setViewportSize({width:390,height:844});
  await page.evaluate(()=>document.documentElement.classList.add('phone'));
  for(const s of ['#viewSim','#viewLab','#droneSelect','#liveBtn','#topBar [data-console-open]']){
    const b=await page.locator(s).boundingBox();assert(b&&b.x>=0&&b.x+b.width<=391,s);
  }
  await page.click('#viewSim');
  assert.deepStrictEqual(errors,[]);
  console.log('Shared header, per-drone drafts, simulated link transitions and phone controls passed');
}finally{await browser?.close();server.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
