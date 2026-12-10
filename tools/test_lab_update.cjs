#!/usr/bin/env node
'use strict';
// Update in the FC lab: a design flying an older copy of LiftLab's flight program, with the drone's own calibration and
// arming constants, gets the newest functions and panel and keeps those constants; a design made from scratch is left alone.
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
  await page.evaluate(async()=>{const p=await (await fetch('/examples/fc-ide/flight-pi.json')).json(),C=JSON.parse(p.constants),P=JSON.parse(p.panel);
    delete C.linkLand;delete C.padSpeed;delete C.padLean;C.stickSpeed=.5;C.idle=.2;C.armPeak=1.3;C.levelZ=[.01,.02,.99];C.levelX=[1,0,0];delete P.pi.cover;
    setSoftware({files:{...p.files,climb:'function climb(st, knobs, dt) {\n  return st.hover + C.stickSpeed * 0;\n}\n'},panel:JSON.stringify(P),constants:JSON.stringify(C)},'test');});
  await page.click('#viewLab');await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);
  const lab=page.frames().find(f=>/fc-ide/.test(f.url()));
  await lab.click('#updProj');await lab.waitForFunction(()=>JSON.parse(fcIde.P0().constants).linkLand===3);
  const r=await lab.evaluate(()=>({C:JSON.parse(fcIde.P0().constants),P:JSON.parse(fcIde.P0().panel),climb:fcIde.P0().files.climb,errors:rtCompile(fcIde.P0()).errors}));
  assert(asked.length===1&&/climb/.test(asked[0])&&/padSpeed/.test(asked[0])&&/stickSpeed/.test(asked[0]),'it lists what changes: '+asked.join('|'));
  assert.deepStrictEqual([r.C.idle,r.C.armPeak,r.C.levelZ[0],r.C.padSpeed,'stickSpeed' in r.C],[.2,1.3,.01,1,false]);
  assert(/heldAfter/.test(r.climb)&&r.P.pi.cover&&!r.errors.length,'the new functions and panel, and it compiles: '+JSON.stringify(r.errors));
  await lab.click('#updProj');await page.waitForTimeout(600);assert.strictEqual(asked.length,1,'updated once: nothing to ask again');
  if(process.env.SHOT)await page.screenshot({path:process.env.SHOT});
  assert.deepStrictEqual(errors,[]);
  console.log('ok   Update: the newest flight program, the drone\'s own constants kept');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
