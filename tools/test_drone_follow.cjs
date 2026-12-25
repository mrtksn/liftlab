#!/usr/bin/env node
'use strict';
// The 3D view and the Ground tab's gauges on the real drone: the simulated drone flies, its telemetry is kept as the
// drone would send it, and comes back through a stub WebSocket as the real one's. The view's drone goes the same way, the
// gauges show its place and its targets, Run and Disconnect give the simulation back where it was.
// TEST_SCREENSHOTS=prefix keeps pictures.
const assert=require('assert');
const {serve,launch,flying}=require('./browser.cjs'),server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await launch({args:['--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1700,height:1150},deviceScaleFactor:2}),errors=[];
 page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());await page.addInitScript(flying);
 await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>fleet.ready&&brt.ready);
 const shot=async(name,sel)=>{if(process.env.TEST_SCREENSHOTS)await (sel?page.locator(sel):page).screenshot({path:`${process.env.TEST_SCREENSHOTS}-${name}.png`});};
 // a flight of the simulator's, kept as records: take off, hold, forward, hold, shoved
 const sim=await page.evaluate(async()=>{
  setTerrain('open',1);await testLift('quadx',0.6);running=false;const K=window.KEPT=[],R=brt.rt;
  const keep=()=>{const p=R.pi,L=R.C.pi.layout,f=new Float32Array(32+p.out.length+p.show.length);f[0]=p.step;f[1]=R.t;f[2]=4;f[9]=p.out.length;f[10]=p.show.length;f.set(p.out,32);f.set(p.show,32+p.out.length);K.push({tel:Float32Array.from(R.tel),pi:f,p:S.p.slice()});};
  const fly=async s=>{const end=fleet.time+s;while(fleet.time<end){fleetStep(40);keep();if(!(K.length%20))await new Promise(r=>setTimeout(r,0));}};
  await fly(8);await fly(0.1);
  return {hold:R.pi.show[R.C.panel.pi.show.indexOf('holdState')],n:K.length};});
 assert.strictEqual(sim.hold,2,'the simulated drone holds its place');
 await page.evaluate(()=>{UI_PANELS.select('gs');fvSample();renderGs(true);});
 assert(await page.locator('#gsSurroundings').isVisible());assert.strictEqual(await page.locator('#gsSurroundings .w-badge').textContent(),'Holding');
 await page.evaluate(async()=>{   // shoved, and a little later
  S.v=[S.v[0]+0.5,S.v[1]+0.7,S.v[2]];const R=brt.rt,end=fleet.time+0.5;while(fleet.time<end){fleetStep(40);const p=R.pi,f=new Float32Array(32+p.out.length+p.show.length);f[1]=R.t;f[2]=4;f[9]=p.out.length;f[10]=p.show.length;f.set(p.out,32);f.set(p.show,32+p.out.length);KEPT.push({tel:Float32Array.from(R.tel),pi:f,p:S.p.slice()});fvSample();}
  renderGs(true);});
 const gauges=()=>page.evaluate(()=>{const l=w=>GS_UI.w[w].el.querySelector('canvas').getAttribute('aria-label');return {spot:l('spot'),horizon:l('horizon'),tape:l('tape'),facts:[...document.querySelectorAll('#gsSurroundings dd')].map(x=>x.textContent)};});
 const simSays=await gauges();console.log(JSON.stringify(simSays));
 assert(/the target, moving/.test(simSays.spot)&&/Target: roll/.test(simSays.horizon)&&/target .* m (above|below)/.test(simSays.tape)&&!simSays.facts.includes('—'),JSON.stringify(simSays));
 await page.locator('#gsSurroundings').scrollIntoViewIfNeeded();await shot('sim');await page.evaluate(()=>{document.documentElement.dataset.theme='dark';renderGs(true);GS_UI.w.spot.draw();});await shot('dark','#gsSurroundings');await page.evaluate(()=>{document.documentElement.dataset.theme='light';renderGs(true);});await shot('cards','#gsTelemetrySec .gs-instruments');
 // the same flight as the real drone's
 const real=await page.evaluate(async()=>{
  const WS=window.WebSocket,wait=ms=>new Promise(r=>setTimeout(r,ms)),was=S.p.slice(),wasQ=S.q.slice(),out={};
  window.WebSocket=class{send(){}close(){this.onclose();}};
  try{localStorage.removeItem('fcide.sent');dlConnect('ws://test.invalid');DL.ws.onopen();}finally{window.WebSocket=WS;}
  const D=dlDesign();let ms=1000;
  const batch=(recs)=>{const parts=recs.map(([type,f])=>{const u=new Uint8Array(f.buffer.slice(0)),b=new Uint8Array(8+u.length);b[0]=type;b[2]=u.length&255;b[3]=u.length>>8;new DataView(b.buffer).setUint32(4,ms,true);b.set(u,8);return b;}),n=parts.reduce((s,p)=>s+p.length,4),all=new Uint8Array(n);all[0]=0x62;all[1]=recs.length;let at=4;for(const p of parts){all.set(p,at);at+=p.length;}DL.ws.onmessage({data:all.buffer});};
  out.before=follow.on;const n0=KEPT.length-160;
  for(const k of KEPT.slice(n0)){ms+=20;const t=k.tel;t[2]=4;t[8]=D.id;batch([[0xA4,k.pi],[0x8B,t]]);await wait(12);}
  await wait(250);out.on=follow.on;out.moved=sub(S.p,spawnAt);out.flown=sub(KEPT.at(-1).p,spawnAt);out.t=S.t;out.target=followTarget();out.marker=[spMarker.visible,...spMarker.position.toArray()];out.trail=trail.length;out.hud=$('#hudTime').textContent;out.tag=$('.hud-src').textContent;
  renderGs(true);window.WAS={p:was,q:wasQ};return out;});
 const realSays=await gauges();console.log(JSON.stringify({...real,...realSays}));
 assert(!real.before&&real.on&&/following the real drone/.test(real.hud)&&real.tag==='Real drone','it follows once the telemetry comes');
 // The page came while it flew: it is shown where it is since its lift-off, not at the start point.
 // (a shove its accelerometer didn't feel: the drone's own estimate is behind for a moment, and the view is the drone's)
 assert(Math.hypot(...real.flown)>0.5&&[0,1,2].every(k=>Math.abs(real.moved[k]-real.flown[k])<0.12),'the view\'s drone is where the real one is: '+JSON.stringify([real.moved,real.flown]));
 assert(real.marker[0]&&real.target.every((x,k)=>Math.abs(x-real.marker[1+k])<0.02),'the target marker is the spot it holds');
 assert(/the target, moving/.test(realSays.spot)&&/Target: roll/.test(realSays.horizon),JSON.stringify(realSays));
 await shot('real');
 // with Navigation on it is shown where the map has it: here half a metre ahead of its own reckoning, turned by 0.3
 const mapped=await page.evaluate(()=>{const yaw=()=>{const Q=qmat(S.q);return Math.atan2(Q[3],Q[0]);},F=follow.at,h=spawnAt||[0,0,0],own=[h[0]+F.x,h[1]+F.y,h[2]+F.h],was={on:live.on,held:live.held,shift:live.shift};
  followFrame(5);const a={p:S.p.slice(),yaw:yaw()};Object.assign(live,{on:true,held:{yaw:0,away:[0,0,0]},shift:{at:own,to:[own[0]+0.5,own[1],own[2]],yaw:0.3}});followFrame(5);
  const out={moved:sub(S.p,a.p),turned:yaw()-a.yaw};Object.assign(live,was);live.was.length=0;followFrame(5);out.back=Math.hypot(...sub(S.p,a.p));return out;});
 console.log(JSON.stringify(mapped));assert(Math.abs(mapped.moved[0]-0.5)<0.01&&Math.abs(mapped.moved[1])<0.01&&Math.abs(mapped.turned-0.3)<0.01&&mapped.back<0.01,'the map puts the drone shown right: '+JSON.stringify(mapped));
 // the hold lost: the gauge says so and draws no drone on its spot; the target marker goes
 const lost=await page.evaluate(async()=>{const k=KEPT.at(-1),names=DL.rt.C.panel.pi.show,P=DL.rt.piTel,t=DL.rt.tel,at=32+P[9];P[at+names.indexOf('holdState')]=3;P[at+names.indexOf('forwardM')]=P[at+names.indexOf('leftM')]=0;DL.rt.piTelT=dlNow();const f=Float32Array.from(t);f[1]+=0.02;f[0]+=5;dlSample(f);renderGs(true);await new Promise(r=>setTimeout(r,60));return {badge:$('#gsSurroundings .w-badge').textContent,marker:spMarker.visible,spot:GS_UI.w.spot.el.querySelector('canvas').getAttribute('aria-label'),off:$('#gsSurroundings dd:nth-of-type(4)').textContent};});
 lost.spot=lost.spot.split(';')[0];
 assert.deepStrictEqual(lost,{badge:'Lost',marker:false,spot:'No place held',off:'—'});
 // a table and a step flown over: the floor's shape, the limits along it, and the target held above the table
 const room=await page.evaluate(()=>{const P=spaceNew(),goals=(x,y,z,f)=>({hold:2,range:z-f,height:z-f,climb:0,place:{forward:-0.1,left:0.1},speed:{forward:0.3,left:0},turn:0,quality:0.9,sure:0.95,map:{x,y,above:z,floor:f,near:f,seen:1,yaw:0}});
  const f=(x,y)=>x>0.6&&x<1.3&&Math.abs(y)<0.5?0.5:x<-0.8?-0.3:0;let t=0,g=null;
  for(let y=-0.9;y<=0.9;y+=0.1)for(let x=-1.6;x<=1.9;x+=0.03){const z=f(x,y);g=goals(x,y,1.25,z);spaceStep(P,{time:t+=0.05,attitude:{roll:0,pitch:0,yaw:0},goals:g});}
  g=goals(0.2,0,1.2,0);spaceStep(P,{time:t+=0.05,attitude:{roll:0,pitch:0,yaw:0},goals:g});
  const W=GS_UI.w,now=performance.now()/1000;W.hold.set('Holding',now,'good');W.spot.set(g,[],now,P);W.side.set(P,g,{min:0.7,max:1.5},now);W.facts.set({floor:'1.20 m',start:'1.20 m',baro:'1.31 m',off:'14 cm',speed:'0.30 m/s',quality:'90 %'},now);
  return {top:W.spot.el.querySelector('canvas').getAttribute('aria-label'),side:W.side.el.querySelector('canvas').getAttribute('aria-label')};});
 console.log(JSON.stringify(room));assert(/floor seen from -0.30 to 0.50 m/.test(room.top)&&room.side==='1.20 m above the floor, 1.20 m above the start, target 1.20 m, limits 0.70 to 1.50 m',JSON.stringify(room));
 await shot('room','#gsSurroundings');await page.evaluate(()=>{document.documentElement.dataset.theme='dark';GS_UI.w.spot.draw();GS_UI.w.side.draw();});await shot('room-dark','#gsSurroundings');await page.evaluate(()=>{document.documentElement.dataset.theme='light';});
 // the camera sits otherwise than the design says: the gauge says that, in red, on one line
 const turned=await page.evaluate(()=>{const b=document.querySelector('#gsSurroundings .w-badge'),row=b.parentElement,h=b.offsetHeight;GS_UI.w.hold.set(RT_HOLD[4],performance.now()/1000,'bad');return {text:b.textContent,fits:b.offsetHeight===h&&row.scrollWidth<=row.clientWidth};});
 assert(turned.text==='Camera turned'&&turned.fits,JSON.stringify(turned));await shot('turned','#gsSurroundings');
 for(const [w,theme] of [[1700,'dark'],[390,'light']]){await page.setViewportSize({width:w,height:1150});await page.evaluate(t=>{document.documentElement.dataset.theme=t;renderGs(true);},theme);await page.waitForTimeout(150);await shot('lost-'+w,'#gsSurroundings');}
 await page.setViewportSize({width:1700,height:1150});await page.evaluate(()=>{document.documentElement.dataset.theme='light';});
 // Run flies the simulation from where it was, and Disconnect gives it back
 const back=await page.evaluate(async()=>{const wait=ms=>new Promise(r=>setTimeout(r,ms)),near=()=>Math.hypot(...sub(S.p,WAS.p)),out={};
  running=true;renderRun();await wait(60);running=false;renderRun();out.run=near();await wait(300);out.again=follow.on;
  DL.ws.close();running=false;out.end=near();out.off=follow.on;
  return out;});
 console.log(JSON.stringify(back));assert(back.again&&!back.off&&back.end<0.3&&back.run<0.3,JSON.stringify(back));
 assert.deepStrictEqual(errors,[]);console.log('the view and the gauges follow the real drone, and give the simulation back');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
