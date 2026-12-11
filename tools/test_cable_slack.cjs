#!/usr/bin/env node
'use strict';
// A bag on a cable: no load while it's slack, its weight once it's taut, the rope never pulls it through the ground.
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
   loadPreset('cargo');running=false;await testReady();
   const c=cfg.comps.find(c=>c.type==='hang');cfg.comps.filter(x=>x.type==='hang'&&x!==c).forEach(x=>cargo.off.add(x.id));
   check(Math.abs(model.m-truth.m)<.05*truth.m,'the bag counts as part of the rigid body');
   const gap=()=>nrm(sub(pend.get(c.id).p,add(S.p,m3v(qmat(S.q),posNow(c)))));
   let st=pend.get(c.id);const before=st.p.slice();c.length=2.5;reseatPend(c);
   check(nrm(sub(st.p,before))<1e-9&&st.p[2]>=payloadR(c)-1e-9,'a longer cable moved the bag or put it underground');
   c.length=1;c.mass=.1;recomputeProps();const rigid=JSON.stringify(model);await testLift(null,.4);st=pend.get(c.id);
   check(st.Tn===0&&Math.abs(st.p[2]-payloadR(c))<.005,'slack, yet it pulls: '+st.Tn);
   check(JSON.stringify(model)===rigid,'the cable changed the rigid inertia');
   check(await testFly(25,()=>!flyToUnavailable()),'no hover: '+flyToUnavailable());
   const why=flyTo(0,0,1.6,null);check(!why,why);let low=Infinity;
   check(await testFly(25,()=>{if(st.Tn>0)low=Math.min(low,gap());return st.p[2]>payloadR(c)+.15;}),'the bag stayed on the ground: z '+S.p[2]);check(low>=c.length-.02,'it pulled before it was taut: '+low);
   await testFly(4);check(!S.crashed&&Math.abs(st.Tn-c.mass*G)<.5*c.mass*G,'the bag does not hang by its weight: '+st.Tn);
   // geometry, not height: sideways, the rope can be taut near the ground
   c.length=4;const at=st.p.slice();reseatPend(c);check(nrm(sub(st.p,at))<1e-9&&st.Tn===0,'a longer rope moved its bag');
   doReset();running=false;check([...pend.values()].every(x=>!x.Tn),'reset kept the pull');
   return 'Slack and taut cable, pickup at full length, hanging weight, rigid inertia, edits and reset';
  });
  console.log(result);assert.deepStrictEqual(errors,[]);
 } finally {if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
