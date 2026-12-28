#!/usr/bin/env node
// Requires Playwright and Chrome. PLAYWRIGHT_PATH / CHROME_PATH may override local defaults.
'use strict';
const fs=require('fs'),assert=require('assert');
const {serve,launch,flying}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));let browser;
try{
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1440,height:1000}}),errors=[];page.on('pageerror',e=>{errors.push(e.message);console.error(e.message)});
  await page.addInitScript(flying);await page.route(/fonts\.google|goatcounter|gc\.zgo/,route=>route.abort());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof brt!=='undefined' && brt.ready && typeof flightPerf!=='undefined');

  console.log(await page.evaluate(()=>{
    document.getElementById('routeUse').click();
    return [routeSource.textContent,routeStatus.textContent,routePanel.hidden];
  }));
  const map=await page.evaluate(()=>{   // (as survey/nav_map.py writes them, every cell on its own: kind, length)
    const n=[21,21,12],b=new Uint8Array(40+2*n[0]*n[1]*n[2]+4),d=new DataView(b.buffer);b.set([68,70,77,80]);d.setUint32(4,1,true);
    [.25,-2,-2,0].forEach((x,i)=>d.setFloat32(8+4*i,x,true));n.forEach((x,i)=>d.setUint32(24+4*i,x,true));
    let at=40-4;for(let z=0;z<n[2];z++)for(let y=0;y<n[1];y++)for(let x=0;x<n[0];x++){b[at++]=x===10&&y<13?2:1;b[at++]=1;}
    d.setUint32(at,rnCrc32(b.subarray(0,at)),true);return [...b.subarray(0,at+4)];
  });
  await page.setInputFiles('#routeFile',{name:'wall.dmp',mimeType:'application/octet-stream',buffer:Buffer.from(map)});
  await page.waitForFunction(()=>routeSource.textContent.includes('wall.dmp'));
  await page.click("#tabNavigation");
  await page.evaluate(()=>jobPlace('place',computers().boards.find(b=>taskFits('place',b.kind)).id));
  assert(await page.locator('#floorConnect').isHidden());
  assert(await page.evaluate(()=>fleetSnapshot().drones[0].design.computers.boards.some(b=>b.tasks.includes('place'))));
  await page.evaluate(()=>jobPlace('place','ground'));
  assert(await page.locator('#floorConnect').isVisible());
  assert.deepStrictEqual(await page.evaluate(()=>{const t=document.getElementById('navTabs'),r=n=>n.getBoundingClientRect();return [t.getAttribute('role'),r(t).right-r(navSim).right<=4,r(groundMapSec).top<r(t).top];}),['tablist',true,true]);   // (tabs, as wide as the card; Ground map, theirs both, above)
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
    const second=fleetCreate('quadx');
    const separate=routePanel.hidden;
    fleetSelect(first.id);
    const restored=!routePanel.hidden && !routeSave.disabled;
    fleetRemove(second.id);
    return [separate,restored,!worldSide.contains(routeCanvas),routeFly.disabled];
  }),[true,true,true,true]);
  console.log(await page.evaluate(async()=>{
    running=false;setTerrain('open',1);terrainSetObjectBoxes([]);await testLift('quadx');
    const is=n=>flyShow(brt.rt,n),here=()=>{tabNavigation.click();routeUse.click();routeHere.click();return routeStatus.textContent;};
    await testFly(25,()=>is('holdState')===2);const climbing=[is('phase'),S.p[2],here()];
    if(climbing[0]!==4||!/still climbing/i.test(climbing[2]))throw Error('a route may start in the climb: '+climbing);
    if(!await testFly(25,()=>!flyToUnavailable()))throw Error('no hover: '+flyToUnavailable());
    // a wall too tall to climb over: the route goes round it
    terrainSetObjectBoxes([{lo:[1,-1,0],hi:[1.2,.4,4],what:'Test wall'}]);
    here();routeCanvas.scrollIntoView();
    const r=routeCanvas.getBoundingClientRect();routeCanvas.dispatchEvent(new MouseEvent('click',{clientX:r.left+.7*r.width,clientY:r.top+.5*r.height}));
    const before=[S.p.slice(),routeStatus.textContent,routeFlight.textContent];routeFly.click();const run=fleet.selected.routeRun,long=+/· ([\d.]+) m ·/.exec(before[1])?.[1];
    if(!run||!(long>2.2))throw Error('expected a way round: '+before);
    await testFly(60,()=>!fleet.selected.routeRun||S.crashed);
    if(S.crashed||!/reached/i.test(fleet.selected.routeMessage))throw Error(JSON.stringify({before,after:S.p,crash:S.crashed,say:fleet.selected.routeMessage}));
    const say=fleet.selected.routeMessage,after=S.p.map(x=>+x.toFixed(2));
    terrainSetObjectBoxes([{lo:[S.p[0]+.4,S.p[1]-1,0],hi:[S.p[0]+.6,S.p[1]+1,4],what:'Close wall'}]);const close=here();
    if(!/too close/i.test(close))throw Error('a start beside a wall: '+close);
    return {climbing,before,after,say,close};
  }));
  // Go to, as a person does it: the button, a spot on the floor behind a wall, a click. It takes off and goes round.
  await page.evaluate(()=>{doReset();running=false;terrainSetObjectBoxes([{lo:[1,-1,0],hi:[1.2,.4,4],what:'Test wall'}]);cam.dist=7;cam.el=1.2;cam.pan.set(1.2,0,0);updateCamera();});
  // (aim once the view is still: it glides a part of the way each frame, however long a frame takes)
  await page.waitForFunction(()=>{const t=cam.target.toArray(),was=window.viewWas;window.viewWas=t;return was&&Math.hypot(...t.map((x,i)=>x-was[i]))<1e-4;});await page.click('#gotoBtn');
  const spot=await page.evaluate(()=>{camera.updateMatrixWorld();const r=vpEl.getBoundingClientRect(),v=new THREE.Vector3(2.4,0,0).project(camera);return [r.left+(v.x+1)/2*r.width,r.top+(1-v.y)/2*r.height];});
  await page.mouse.move(spot[0]-6,spot[1]);await page.mouse.move(...spot);await page.waitForFunction(()=>go.way?.points.length>2&&!document.getElementById('droneHover').hidden,null,{timeout:8000});
  assert(/^Take off and go here · \d\.\d m$/.test(await page.locator('#droneHover').textContent()));assert(await page.evaluate(()=>go.lines.look.visible&&vpEl.classList.contains('going')&&getComputedStyle(document.getElementById('droneHover')).position==='absolute'));
  await page.mouse.click(...spot);
  const went=await page.evaluate(async()=>{const d=fleet.selected,first=[!!d.goNext,!!d.routeRun];let least=9,drawn=false;running=false;
    await testFly(70,()=>{if(d.routeRun){drawn=true;least=Math.min(least,Math.hypot(Math.max(1-S.p[0],0,S.p[0]-1.2),Math.max(-1-S.p[1],0,S.p[1]-.4)));}return S.crashed||!d.goNext&&!d.routeRun;});
    return {first,drawn,least,say:d.routeMessage,at:S.p.slice(),goal:d.goal,crash:S.crashed,need:routeRadius()};});
  assert(went.first[0]&&!went.crash&&/^Spot reached/.test(went.say)&&went.goal[0]>1.95&&Math.hypot(went.at[0]-went.goal[0],went.at[1]-went.goal[1])<.35&&went.least>went.need-.1,JSON.stringify(went));
  // Another spot at once; Home finds its way back round; Escape puts it away, and a click selects again
  assert.deepEqual(await page.evaluate(async()=>{const d=fleet.selected,a=userAction('goto',[2.2,-1,.9]),n=d.routeRun.points.length;await testFly(1);const b=flyHome(),round=d.routeRun.points.length>1;await testFly(60,()=>!d.routeRun||S.crashed);return [a,n>0,b,round,/^Back where/.test(d.routeMessage),S.crashed];}),['',true,'',true,true,null]);
  await page.keyboard.press('Escape');assert(await page.evaluate(()=>!go.on&&!vpEl.classList.contains('going')));
  assert.deepEqual(errors,[]);
}finally{await browser?.close();server.close();}})().catch(e=>{console.error(e);process.exitCode=1});
