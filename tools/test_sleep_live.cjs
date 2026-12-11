#!/usr/bin/env node
'use strict';
// The ESP32's light sleep end to end: LiftLab and its FC lab in a browser, the bridge, a real dfb_pi with a fake ESP32
// that sleeps (runner/pi/test_rt_lab.c --serve).   node tools/test_sleep_live.cjs TRL [a folder for screenshots]
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert'),{spawn}=require('child_process');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..'),[,,trl,shots]=process.argv;
const server=http.createServer((req,res)=>{
  const file=path.resolve(root,'.'+new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html'));
  if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':file.endsWith('.wasm')?'application/wasm':'application/octet-stream');res.end(data);});
});
const kids=[],start=(c,a)=>{kids.push(spawn(c,a,{cwd:root,stdio:'ignore',detached:true}));},wait=ms=>new Promise(r=>setTimeout(r,ms)),ok=s=>console.log('  ok   '+s);
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  start(trl,['--serve','runner/pi/dfb_pi']);await wait(800);
  start('python3',['runner/ground/wifi_bridge.py','--drone','127.0.0.1','--lab-port','14594','--command-port','14595','--port','14581']);await wait(800);
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());page.on('dialog',d=>d.accept());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  const go=(fn,a)=>page.evaluate(fn,a);
  await go(async()=>{const p=await fetch('/defaults/programs/flight-pi.json').then(r=>r.json());setSoftware({files:p.files,panel:p.panel,constants:p.constants},'test');});
  await go(()=>dlConnect('ws://127.0.0.1:14581/lab'));await page.waitForFunction(()=>DL.rt&&DL.rt.tel&&DL.sleep&&DL.info,null,{timeout:8000});
  assert(await go(()=>DL.sleep.auto&&DL.sleep.after===30&&DL.sleep.state==='awake'&&!!(DL.info.flags&64)));ok('connected: awake, Auto-sleep on, after 30 s');
  const send=()=>go(()=>{const p=softwareOf().project;return dlSendProgram({files:p.files,panel:p.panel,constants:p.constants},'test');});
  assert.strictEqual(await send(),'');const runs=()=>page.waitForFunction(()=>DL.U&&DL.U.done&&DL.prog&&DL.rt.progId===DL.prog.id,null,{timeout:15000});await runs();await page.waitForTimeout(800);
  await go(()=>document.getElementById('viewLab').click());const lab=page.frameLocator('iframe[src*="fc-ide"]');await lab.locator('#sleepCard .sleep-state').waitFor({timeout:15000});
  const state=async s=>{await page.waitForFunction(x=>DL.sleep.state===x,s,{timeout:9000});for(let k=0;k<30&&(await lab.locator('#sleepCard .sleep-state').textContent()).toLowerCase()!==s;k++)await page.waitForTimeout(100);assert.strictEqual((await lab.locator('#sleepCard .sleep-state').textContent()).toLowerCase(),s);};
  await state('awake');await lab.locator('#sleepCard').scrollIntoViewIfNeeded();
  const shot=async n=>{if(shots){await page.screenshot({path:path.join(shots,n+'.png')});await lab.locator('#sleepCard').screenshot({path:path.join(shots,n+'-card.png')});}};await shot('sleep-1-awake');
  // With the Computers tab open under the lab, its calibration steps folded and then open: neither keeps it awake
  await go(()=>{UI_PANELS.editor.select('form');calOpen('flowCalFold');});await page.waitForTimeout(1200);assert(await go(()=>!!document.getElementById('flowCal').offsetParent),'the calibration is there to be seen');
  await lab.locator('#sleepCard .btn').click();await state('asleep');await page.waitForTimeout(1600);
  assert.strictEqual(await lab.locator('#stateBadge .v').textContent(),'Sleeping');assert.strictEqual(await go(()=>runtimeState()[0]),'Sleeping');assert.strictEqual(await lab.locator('#sleepCard .btn').textContent(),'Wake');ok('Sleep now: both pages say it sleeps');
  await shot('sleep-2-asleep');assert(await lab.locator('#clearBtn').isEnabled());
  await page.waitForTimeout(1500);await state('asleep');ok('it sleeps on while the page is connected');
  assert.strictEqual(await go(()=>dlAwake()),true);await state('awake');await lab.locator('#sleepCard .btn').click();await state('asleep');ok('a calibration\'s Start wakes it first; only open, it lets it sleep');
  await lab.locator('#clearBtn').click();await page.waitForFunction(()=>runtimeState()[0]==='Running',null,{timeout:4000});await state('awake');ok('Run wakes it, and the program runs');
  await lab.locator('#sleepCard .btn:disabled').waitFor({timeout:4000});   // no sleep while it runs (the lab draws at its own pace)
await go(()=>dlStop());await page.waitForFunction(()=>runtimeState()[0]==='Ready',null,{timeout:4000});
  await lab.locator('#sleepCard input[type=number]').fill('5');await lab.locator('#sleepCard input[type=number]').press('Enter');await page.waitForFunction(()=>DL.sleep.after===5);await state('asleep');ok('by itself, 5 s after the last program');
  assert.strictEqual(await send(),'');await runs();ok('a program sent while it sleeps gets there');
  await lab.locator('#sleepCard input[type=checkbox]').uncheck();await page.waitForFunction(()=>!DL.sleep.auto);await page.waitForTimeout(6500);await state('awake');ok('Auto-sleep off: it stays awake');
  await go(()=>dlCommand('sleep now'));await state('asleep');await go(()=>{DL.watch=()=>{};});await state('awake');await go(()=>{DL.watch=null;});await go(()=>dlCommand('sleep now'));await state('asleep');await go(()=>{fcal.on=true;});await state('awake');await go(()=>{fcal.on=false;});ok('a calibration that reads its sensors wakes it');
  // The drone card speaks of the drone, not of the paused simulator (whose pilot is armed)
  const read=async()=>go(()=>{cardRender(true);return [document.getElementById('liveRead').textContent,document.getElementById('liveNote').textContent,document.getElementById('hudTime').textContent,brt.fcState];});
  {const [r,n]=await read();assert(!/armed/.test(r)&&/^(Ready|Halted|Sleeping)/.test(r),'the card: '+r);assert(/paused while the drone is connected/.test(n),'its note: '+n);ok('the drone card: '+r);}
  // The same row in LiftLab's Control tab; nothing of it in Computers
  await go(()=>LAB.frame.contentWindow.document.getElementById('closeIde').click());await go(()=>UI_PANELS.readouts.select('control'));const row=page.locator('#rtPanelSec .sleep-row');await row.waitFor();
  assert.strictEqual(await page.locator('.sleep-row').count(),1);assert(!(await row.locator('input[type=checkbox]').isChecked()),'the setting, as the FC lab left it');await page.waitForTimeout(400);
  await row.getByRole('button',{name:'Sleep now'}).click();await page.waitForFunction(()=>DL.sleep.state==='asleep',null,{timeout:4000});await page.waitForTimeout(400);assert.strictEqual(await row.locator('.sleep-state').textContent(),'Asleep');
  if(shots){await page.screenshot({path:path.join(shots,'sleep-3-control.png')});await page.locator('#rtPanelSec').screenshot({path:path.join(shots,'sleep-3-control-card.png')});}
  await row.getByRole('button',{name:'Wake'}).click();await page.waitForFunction(()=>DL.sleep.state==='awake',null,{timeout:4000});ok('the Control tab has the same row');
  assert.deepStrictEqual(errors,[]);console.log('the ESP32\'s light sleep, from the FC lab: passed');
}finally{for(const k of kids)try{process.kill(-k.pid);}catch(e){}await browser?.close();server.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
