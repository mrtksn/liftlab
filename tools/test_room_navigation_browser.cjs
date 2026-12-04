#!/usr/bin/env node
// Requires Playwright and Chrome. PLAYWRIGHT_PATH / CHROME_PATH may override local defaults.
'use strict';
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..');
const server=http.createServer((req,res)=>{
  const url=new URL(req.url,'http://localhost'),file=path.resolve(root,'.'+decodeURIComponent(url.pathname==='/'?'/index.html':url.pathname));
  if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');
    res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':'application/octet-stream');res.end(data);});
});
(async()=>{await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));let browser;
try{
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1440,height:1000}}),errors=[];page.on('pageerror',e=>{errors.push(e.message);console.error(e.message)});
  await page.route(/fonts\.google|goatcounter|gc\.zgo/,route=>route.abort());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof brt!=='undefined' && brt.ready && typeof flightPerf!=='undefined');

  console.log(await page.evaluate(()=>{
    document.getElementById('routeWorld').click();
    return [routeSource.textContent,routeStatus.textContent,routePanel.hidden];
  }));
  const map=await page.evaluate(()=>{
    const cells=new Uint8Array(21*21*12).fill(1);
    for(let z=0;z<12;z++)for(let y=0;y<13;y++)cells[10+21*(y+21*z)]=2;
    return [...mapFileEncode(.25,[-2,-2,0],[21,21,12],cells)];
  });
  await page.setInputFiles('#routeFile',{name:'wall.dmp',mimeType:'application/octet-stream',buffer:Buffer.from(map)});
  await page.waitForFunction(()=>routeSource.textContent.includes('wall.dmp'));
  await page.click("#tabNavigation");
  await page.selectOption('#floorHost','pi');
  assert(await page.locator('#floorConnect').isHidden());
  assert(await page.evaluate(()=>fleetSnapshot().drones[0].navigationHost==='pi'));
  await page.selectOption('#floorHost','mac');
  assert(await page.locator('#floorConnect').isVisible());
  await page.click("#navSim"); await page.locator("#routeCanvas").scrollIntoViewIfNeeded();
  const box=await page.locator('#routeCanvas').boundingBox();
  for(const x of [.22,.78])await page.locator('#routeCanvas').click({position:{x:x*box.width,y:.55*box.height},timeout:5000});
  console.log(await page.locator('#routeStatus').textContent(),errors);
  assert(await page.locator('#routeSave').isEnabled());
  const dl=page.waitForEvent('download');
  await page.evaluate(()=>routeSave.click());
  const data=JSON.parse(fs.readFileSync(await (await dl).path()));
  console.log(data);assert(data.waypoints_m.some(p=>p[1]>1.25));
  assert.deepEqual(await page.evaluate(()=>{
    running=false;
    const first=fleet.selected;
    mapper.cfg.margin=.23;
    const second=fleetCreate('quadx');
    const separate=routePanel.hidden && mapper.cfg.margin!==.23;
    mapper.cfg.margin=.33;
    fleetSelect(first.id);
    const restored=!routePanel.hidden && !routeSave.disabled && mapper.cfg.margin===.23;
    fleetRemove(second.id);
    return [separate,restored,!worldPanel.contains(routeCanvas),routeFly.disabled];
  }),[true,true,true,true]);
  for (const preset of ["indoor","quadx"]) console.log(await page.evaluate(async preset=>{
    running=false; setTerrain('open',1); Object.assign(setpoint,{x:0,y:0,z:1.5}); loadPreset(preset); setSoftware(null);
    while(!brt.ready) await new Promise(r=>setTimeout(r,20));
    const advance=t=>{for(let i=0;i<t/PDT;i++){if(i%20===0)pilotStep(20*PDT);physStep();}};
    terrainSetObjectBoxes([]);
    advance(12);
    // Force a real detour on the indoor flight. A full-height wall rules out climbing.
    if (preset==='indoor') terrainSetObjectBoxes([{lo:[1,-1,0],hi:[1.2,.4,4],what:'Test wall'}]);
    tabNavigation.click();routeWorld.click();routeHere.click();routeCanvas.scrollIntoView();

    const rect=routeCanvas.getBoundingClientRect();
    const pick=(x,y)=>routeCanvas.dispatchEvent(new MouseEvent('click',{clientX:rect.left+x*rect.width,clientY:rect.top+y*rect.height}));
    if (preset==='indoor') pick(.70,.50); else pick(.60,.43);
    if (!rect.width || !rect.height) throw Error("Route canvas hidden");
    const before=[S.p.slice(),routeStatus.textContent,routeFlight.textContent];
    routeFly.click();
    if (!fleet.selected.routeRun || (preset==="indoor" && fleet.selected.routeRun.route.distance<3.5)) throw Error("Expected a planned flight "+before);
    for(let i=0;i<100 && fleet.selected.routeRun;i++) advance(.5);
    if (!fleet.selected.routeMessage?.startsWith("Route complete")) throw Error(JSON.stringify({preset,before,after:S.p,reason:fleet.selected.routeMessage,index:fleet.selected.routeRun?.index}));
    return {before,after:S.p,reason:fleet.selected.routeMessage,index:fleet.selected.routeRun?.index,crash:S.crashed};
  },preset));
  assert.deepEqual(errors,[]);
}finally{await browser?.close();server.close();}})().catch(e=>{console.error(e);process.exitCode=1});
