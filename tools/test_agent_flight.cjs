#!/usr/bin/env node
'use strict';
// The AI's tools on the simulated drone: it takes off, goes to a point, home and down with its program; its sticks and
// program tools; what they refuse.
const assert=require('assert');
const {serve,launch,flying}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
 try {
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage(),errors=[];page.on('pageerror',e=>errors.push(e.stack));await page.addInitScript(flying);
  await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  const result=await page.evaluate(async()=>{
   const check=(x,m)=>{if(!x)throw Error(m);};running=false;setTerrain('open',1);envr.turb=0;
   const tool=(name,args={})=>AGENT_TOOLS[name].run(args,{}),refused=(name,args)=>{try{tool(name,args);return '';}catch(e){return e.message;}};
   loadPreset('quadx');running=false;await testReady();
   check(/hold|fly|position/i.test(refused('fly',{action:'goto',x:1})),'goto before takeoff: '+refused('fly',{action:'goto',x:1}));
   tool('fly',{action:'takeoff'});check(await testFly(25,()=>!flyToUnavailable()),'no hover after takeoff: '+flyToUnavailable());
   const go=tool('fly',{action:'goto',x:1.5,y:.5,z:1.3,heading:40});check(go.flying_to,'goto started nothing');
   check(await testFly(30,()=>!fleet.active.routeRun),'never arrived');check(Math.hypot(S.p[0]-1.5,S.p[1]-.5)<.3&&Math.abs(S.p[2]-1.3)<.25,'arrived elsewhere: '+S.p);
   tool('fly',{action:'goto',x:4,y:4});tool('fly',{action:'hold'});await testFly(.5);check(!fleet.active.routeRun,'hold left the flight going');
   tool('fly',{action:'home'});check(await testFly(40,()=>!fleet.active.routeRun),'home never ended');check(Math.hypot(S.p[0],S.p[1])<.35,'home is elsewhere: '+S.p);
   const st=tool('get_state');check(st&&JSON.stringify(st).length>200,'no state');
   tool('fly',{action:'land'});check(await testFly(25,()=>S.p[2]<.08),'did not land: '+S.p[2]);check(!S.crashed,'crashed '+S.crashed);
   // the program: read, changed in the design, undone
   const P=tool('get_program');check(P.where==='design'&&JSON.stringify(P).includes('flightPi'),'program missing');
   check(tool('get_program',{file:'tick'}).code.startsWith('//')||tool('get_program',{file:'tick'}).code.includes('function tick'),'tick missing');check(/no file/.test(refused('get_program',{file:'nothere'})),'a file that is not there');
   check(tool('get_links').links.length===Object.keys(LINK_KINDS).length,'links missing');
   check(agentSystem().length>1000,'prompt missing');
   // another drone has its own flight
   const owner=fleet.selected,other=fleetCreate('quadx');await testReady();check(!other.routeRun&&other.state.brt.rt!==owner.state.brt.rt,'flights shared');fleetSelect(owner.id);
   return 'AI tools: takeoff, goto, hold, home, land, program and links, refusals, drones apart';
  });
  console.log(result);assert.deepStrictEqual(errors,[]);
 } finally {if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
