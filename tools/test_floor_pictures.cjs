#!/usr/bin/env node
'use strict';
// The floor stitched from the camera's pictures, in the page (js/space.js): the simulated drone's own camera, its picture in
// Surroundings, and a fix it takes; then the real drone's pictures through a stub WebSocket: asked for, put together from
// their pieces (every other one a JPEG), matched at the moment they were taken, and `space fix` sent back; the link's tick turns it off.
// TEST_SCREENSHOTS=prefix keeps pictures.
const assert=require('assert');
const {serve,launch,flying}=require('./browser.cjs'),server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await launch({args:['--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1700,height:1150},deviceScaleFactor:2}),errors=[];
 page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());await page.addInitScript(flying);
 await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>fleet.ready&&brt.ready);
 const shot=async(name,sel)=>{if(process.env.TEST_SCREENSHOTS)await page.locator(sel).screenshot({path:`${process.env.TEST_SCREENSHOTS}-${name}.png`});};
 const sim=await page.evaluate(async()=>{
  setTerrain('open',1);await testLift('quadx',0.6);running=false;UI_PANELS.select('gs');const R=brt.rt,W=window.WHAT={},look=spaceLook,PICS=window.PICS=[],KEPT=window.KEPT=[],pic=spacePicture;let last=null,cost=0,n=0;
  window.spacePicture=(p,ms)=>{const t=performance.now();PICS.push({p,ms});pic(p,ms);cost+=performance.now()-t;n++;};
  const fly=async s=>{const end=fleet.time+s;while(fleet.time<end){fleetStep(40);fvSample();const p=R.pi,f=new Float32Array(32+p.out.length+p.show.length);f[0]=p.step;f[1]=R.t;f[2]=4;f[9]=p.out.length;f[10]=p.show.length;f.set(p.out,32);f.set(p.show,32+p.out.length);KEPT.push({tel:Float32Array.from(R.tel),pi:f});
   const r=SPACE_NOW.says;if(r&&r!==last){last=r;W[r.what]=(W[r.what]||0)+1;}if(!(KEPT.length%10))await new Promise(r=>setTimeout(r,0));}};
  let fixes=0;const say=spaceSay;window.spaceSay=l=>{if(l.startsWith('space fix'))fixes++;say(l);};
  await fly(14);const at=S.p.slice();renderGs(true);const facts=[...document.querySelectorAll('#gsSurroundings dd')].map(x=>x.textContent);
  window.spaceSay=say;window.spacePicture=pic;
  return {W,fixes,facts,tiles:SPACE_NOW.F.T.size,each:cost/n,pics:PICS.length};});
 console.log(JSON.stringify(sim));
 assert(sim.W.match>15&&sim.fixes>3,'the simulated camera\'s pictures match, and the drone hears of it');
 assert(/±\d+ cm/.test(sim.facts.at(-1)),'the gauge says how well');
 await page.locator('#gsSurroundings').scrollIntoViewIfNeeded();await shot('sim','#gsSurroundings');
 // What it sees is the map, not the view: a wall that is see-through because it stands in your way is there all the same, and
 // the ground without its grid has something to see
 const seen=await page.evaluate(()=>{
  setTerrain('parkour',1);buildCity();const w=80,h=60,rad=2/w,at=(ps,right,up,back)=>[...spaceSimShot(w,h,rad,{ps,Rs:[right[0],up[0],back[0],right[1],up[1],back[1],right[2],up[2],back[2]]})];
  const off=(a,b)=>a.reduce((s,v,i)=>s+Math.abs(v-b[i]),0)/a.length,ahead=()=>at([0,0,0.8],[1,0,0],[0,0,1],[0,-1,0]),solid=ahead();
  for(const B of bldg){B.faded=true;B.m.material=mats.bldgFade;}const faded=ahead(),kept=bldg.every(B=>B.m.material===mats.bldgFade&&B.e.visible)&&grid.visible;
  for(const B of bldg){B.faded=false;B.m.material=mats.bldg;}city.visible=false;const none=ahead();city.visible=true;
  const down=at([0,0,0.8],[1,0,0],[0,1,0],[0,0,1]),mean=down.reduce((a,b)=>a+b)/down.length;
  setTerrain('open',1);return {same:off(solid,faded),none:off(solid,none),kept,floor:Math.sqrt(down.reduce((s,v)=>s+(v-mean)**2,0)/down.length)};});
 console.log(JSON.stringify(seen));
 assert(seen.same<4&&seen.none>4*seen.same,'a see-through wall is in the picture');assert(seen.kept,'and the view is as it was');assert(seen.floor>8,'the ground has a grain');
 // the same flight as the real drone's, its pictures in pieces, one of them lost
 const real=await page.evaluate(async()=>{
  const WS=window.WebSocket,wait=ms=>new Promise(r=>setTimeout(r,ms)),sent=[],cmds=[];
  window.WebSocket=class{constructor(){this.readyState=1;}send(d){if(typeof d==='string')cmds.push(d);else sent.push(new Uint8Array(d.buffer?d.buffer.slice(d.byteOffset,d.byteOffset+d.byteLength):d));}close(){this.onclose();}};window.WebSocket.OPEN=1;
  try{localStorage.removeItem('fcide.sent');dlConnect('ws://test.invalid');DL.ws.onopen();}finally{window.WebSocket=WS;}
  const JPEGS=id=>window.ALL===undefined?id%2:window.ALL,D=dlDesign(),say=spaceSay,told=[];window.spaceSay=l=>{told.push(l);};
  DL.info={...(DL.info||{}),flags:256};spaceWatch();const asked=sent.filter(b=>b[0]===0x76).map(b=>[...b]);
  const l=dlLink(),had=l.pictures;l.pictures=false;spaceWatch();const off=sent.filter(b=>b[0]===0x76).length;l.pictures=had;
  const rec=(ms,recs)=>{const parts=recs.map(([type,f])=>{const u=new Uint8Array(f.buffer.slice(0)),b=new Uint8Array(8+u.length);b[0]=type;b[2]=u.length&255;b[3]=u.length>>8;new DataView(b.buffer).setUint32(4,ms,true);b.set(u,8);return b;}),n=parts.reduce((s,p)=>s+p.length,4),all=new Uint8Array(n);all[0]=0x62;all[1]=recs.length;let o=4;for(const p of parts){all.set(p,o);o+=p.length;}dlFrom(all.buffer);};
  const cv=document.createElement('canvas'),small=async p=>{cv.width=p.w;cv.height=p.h;const g=cv.getContext('2d'),I=g.createImageData(p.w,p.h);for(let i=0;i<p.grey.length;i++){I.data.fill(p.grey[i],4*i,4*i+3);I.data[4*i+3]=255;}g.putImageData(I,0,0);return new Uint8Array(await(await new Promise(r=>cv.toBlob(r,'image/jpeg',asked[0][5]/100))).arrayBuffer());};
  let jpegs=0,bytes=0;const piece=async(q,id)=>{const p=q.p,g=JPEGS(id)?await small(p):p.grey;if(g!==p.grey){jpegs++;bytes+=g.length;}const n=g.length,d=new Uint8Array(52+n),v=new DataView(d.buffer);v.setUint16(0,p.w,true);v.setUint16(2,p.h,true);[8,2,p.level,p.rad[0],p.rad[1],...p.M,...p.pos].forEach((x,i)=>v.setFloat32(4+4*i,x,true));d.set(g,52);
   const N=Math.ceil(d.length/1360);for(let k=0;k<N;k++){if(id===5&&k===2)continue;const b=d.subarray(k*1360,(k+1)*1360),m=new Uint8Array(12+b.length),w=new DataView(m.buffer);m[0]=0x56;m[1]=k;m[2]=N;w.setUint32(4,q.ms,true);w.setUint32(8,id,true);m.set(b,12);dlFrom(m.buffer);}};
  const W={};let last=null,id=0,i=0;const t0=KEPT[0].tel[1];
  for(const k of KEPT){const t=k.tel,ms=Math.round(t[1]*1000);t[2]=4;t[8]=D.id;rec(ms,[[0xA4,k.pi],[0x8B,t]]);
   while(i<PICS.length&&PICS[i].ms+120<ms){await piece(PICS[i++],id++);await SPACE_NOW.unpack;}
   const r=SPACE_NOW.says;if(r&&r!==last){last=r;W[r.what]=(W[r.what]||0)+1;}if(!(id%4))await wait(0);}
  renderGs(true);const out={asked,off,W,told:told.filter(x=>x.startsWith('space fix')),sent:id,jpegs,each:Math.round(bytes/jpegs),tiles:SPACE_NOW.F.T.size};window.spaceSay=say;return out;});
 console.log(JSON.stringify(real));
 assert.deepStrictEqual(real.asked,[[0x76,3,80,0,0,80]],'asked of a Pi that can, compressed');assert(real.jpegs>10&&real.each<2400,'JPEGs among them');assert.strictEqual(real.off,1,'not with the link\'s tick off');
 assert(real.W.match>12&&real.told.length>2&&real.told.every(l=>/^space fix -?[\d.]+ -?[\d.]+ 0 0\.\d+$/.test(l)),'matched from the pieces, and told');
 await shot('real','#gsSurroundings');
 assert.deepStrictEqual(errors,[]);console.log('floor pictures: ok');
}finally{if(browser)await browser.close();server.close();}})().catch(e=>{console.error(e);process.exit(1);});
