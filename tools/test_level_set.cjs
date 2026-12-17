#!/usr/bin/env node
'use strict';
// Tuning → Calibration → "Set as leveled", on the page with a drone that is only its messages: it takes programs, keeps
// them and restarts as the real one does (its flash: at once while panicked, else at the next halt). The way it stands is
// its level at once, in both programs, and not in the design; Cancel puts the one before back; a restart before Save too;
// Save puts it in the design and the drone comes up with it.   node tools/test_level_set.cjs [FOLDER for pictures]
const assert=require('assert');
const {serve,launch}=require('./browser.cjs');
const server=serve(),pics=process.argv[2];
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const ctx=await browser.newContext({viewport:{width:1600,height:1000}});let page;const errors=[],go=(f,a)=>page.evaluate(f,a),ok=s=>console.log('ok   '+s);
  const open=async()=>{page=await ctx.newPage();page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());page.on('dialog',d=>d.accept());
    await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);};
  // The drone: acc, the way it stands; esp and pi, the programs that run; flash, the ones it starts with
  const connect=async d=>{await go(d=>{
    const D=window.D=Object.assign({acc:[0,0,9.81],shake:0,panic:true,esp:0,pi:null,flash:0,pflash:null,t:50,step:1000,ms:1000,piSays:true,took:[]},d),txt=s=>new TextEncoder().encode(s);
    const W=window.WebSocket;window.WebSocket=class{send(m){if(typeof m==='string')return;const b=new Uint8Array(m.buffer||m,m.byteOffset||0,m.byteLength);
      if(b[0]===0x66&&b[1]===17){const c=new DataView(b.buffer,b.byteOffset+4).getUint32(0,true);if(c===1)D.panic=true;if(c===2)D.panic=false;if(c===3&&!(D.lose-->0))D.mem=D.progs[D.esp];}} close(){this.onclose?.();}};
    try{dlConnect('ws://test.invalid');DL.ws.onopen();}finally{window.WebSocket=W;}
    const say=recs=>{const n=recs.reduce((s,r)=>s+8+((r.data.length+3)&~3),4),b=new Uint8Array(n);b[0]=0x62;b[1]=recs.length;let at=4;for(const r of recs){b[at]=r.type;b[at+2]=r.data.length&255;b[at+3]=r.data.length>>8;new DataView(b.buffer).setUint32(at+4,D.ms,true);b.set(r.data,at+8);at+=8+((r.data.length+3)&~3);}DL.ws?.onmessage({data:b.buffer});};
    let U0=null,P0=null;const lev=s=>{const c=JSON.parse(s.constants);return[c.levelX,c.levelZ];};
    D.boot=()=>{D.esp=D.flash;D.mem=D.progs[D.esp];D.pi=D.pflash;D.panic=true;D.t=3;D.step=10;};
    D.level=()=>D.mem;D.progs=D.progs||{};D.mem=D.mem||D.progs[D.esp];
    setInterval(()=>{if(!DL.ws)return;D.ms+=40;D.t+=.04;D.step+=40;
      if(DL.U&&DL.U!==U0&&!DL.U.done&&D.ms%5===0){U0=DL.U;if(!D.refuse){D.esp=U0.prog;D.progs[D.esp]=lev(U0.snap);D.took.push(U0.why);say([{type:0x81,data:txt('checked and self-tested: 1 tests')},{type:0x81,data:txt('swapped: the new program runs')}]);}else say([{type:0x81,data:txt('rejected: '+D.refuse)}]);}
      if(DL.UP&&DL.UP!==P0&&!DL.UP.done){P0=DL.UP;D.pi=D.pflash=U0&&D.progs[U0.prog];if(D.piSays)say([{type:0,data:txt('pi program: 1234 bytes loaded')}]);}
      if(D.panic)D.flash=D.esp;
      const show=DL.rt.C.panel.show.length,out=4,f=new Float32Array(11+21+out+show);f[0]=D.step;f[1]=D.t;f[2]=4+(D.panic?1:0)+(D.flash===D.esp?64:0);f[8]=D.esp;f[9]=out;f[10]=show;f.set([0,0,0],12);D.acc.forEach((x,i)=>f[15+i]=x+D.shake*Math.sin(D.ms/40*2+i));f.fill(D.spin||1000,32,36);
      const [x,z]=D.mem,y=crs(z,x),n=Math.hypot(...D.acc),up=[x,y,z].map(a=>dot(a,D.acc)/n),put=(k,v)=>{const i=DL.rt.C.panel.show.indexOf(k);if(i>=0)f[36+i]=v;};   // (what it shows: by the level in its memory, which a program sent takes over)
      put('cal',2);put('roll',Math.atan2(up[1],up[2])*180/Math.PI);put('pitch',Math.asin(-up[0])*180/Math.PI);
      say([{type:0x8B,data:new Uint8Array(f.buffer)}]);},40);
    UI_PANELS.select('tuning');},d);
    await page.waitForSelector('#calLevel button');};
  const state=()=>go(()=>({btn:[...document.querySelectorAll('#calLevel button')].map(b=>b.textContent+(b.disabled?' (off)':'')),say:document.querySelector('#calLevel p').textContent,esp:D.level(),pi:D.pi,design:(c=>[c.levelX,c.levelZ])(JSON.parse(softwareOf().project.constants)),mount:scalImu().mount,took:D.took,gauge:DL.rt.tel&&dlAttitude(DL.rt,DL.rt.tel,DL.rt.tel.subarray(11,32),DL.rt.C.panel.show.map((n,i)=>[n,DL.rt.tel[36+i]]),true)}));
  const press=async t=>page.click(`#calLevel button:has-text("${t}")`),till=async(t,ms=15000)=>page.waitForFunction(t=>new RegExp(t).test(document.querySelector('#calLevel').textContent)&&!LEVEL.busy,t,{timeout:ms}).catch(async e=>{throw Error(`not "${t}": `+JSON.stringify(await state()));});
  const tilt=(z,deg)=>Math.abs(Math.acos(z[2])*180/Math.PI-deg),shot=async n=>{if(pics)await(await page.$('#calSec')).screenshot({path:`${pics}/${n}.png`});};

  await open();
  await go(async()=>{const p=await (await fetch('/defaults/programs/flight-pi.json')).json(),c=JSON.parse(p.constants);c.levelX=[1,0,0];c.levelZ=[0,0,1];setSoftware({files:p.files,panel:p.panel,constants:JSON.stringify(c,null,2)+'\n'},'test');
    UI_PANELS.select('tuning');});
  await page.waitForSelector('#calLevel button');assert.deepStrictEqual((await state().catch(()=>go(()=>({btn:[...document.querySelectorAll('#calLevel button')].map(b=>b.textContent+(b.disabled?' (off)':''))})))).btn,['Set as leveled (off)']);await shot('level-1-off');ok('not connected: the button is off');
  // it stands 5° nose down by the level it has: the accelerometer's up leans back
  const down=d=>[-Math.sin(d*Math.PI/180)*9.81,0,Math.cos(d*Math.PI/180)*9.81];
  const id0=await go(()=>{const D=dlDesign();dlSent(D.snap);return D.id;});
  await connect({acc:down(5),esp:id0,progs:{[id0]:[[1,0,0],[0,0,1]]},pi:[[1,0,0],[0,0,1]]});await page.waitForFunction(()=>!document.querySelector('#calLevel button').disabled);
  const before=await state();await press('Set as leveled');await till('Not saved');await shot('level-2-set');
  let s=await state();assert.deepStrictEqual(s.btn,['Set as leveled','Cancel','Save']);assert(/5\.0° from before/.test(s.say),s.say);
  assert(tilt(s.esp[1],5)<.05&&s.esp[1][0]<0,'the ESP32 has the new up: '+JSON.stringify(s.esp));assert.deepStrictEqual(s.pi,s.esp,'the Pi too');assert(Math.abs(s.esp[0][0]*s.esp[1][0]+s.esp[0][2]*s.esp[1][2])<1e-4&&Math.abs(s.esp[0][1])<1e-6,'its front where it was');
  assert.deepStrictEqual([s.design,s.mount],[before.design,before.mount],'nothing in the design yet');assert(Math.hypot(s.gauge.roll,s.gauge.pitch)<.1,'the gauge is level: '+JSON.stringify(s.gauge));ok('Set as leveled: at once, the gauge level, in both programs, not in the design');
  await press('Cancel');await till('Back to the level');s=await state();assert.deepStrictEqual([s.esp,s.pi,s.design,s.btn],[[[1,0,0],[0,0,1]],[[1,0,0],[0,0,1]],before.design,['Set as leveled']]);ok('Cancel: the one before');
  // the command that starts its memory afresh is lost twice: sent again; never heard: it says so
  await go(()=>{D.lose=2;});await press('Set as leveled');await till('Not saved');assert(tilt((await state()).esp[1],5)<.05);await press('Cancel');await till('Back to the level');
  await go(()=>{D.lose=99;});await press('Set as leveled');await till('shows a lean 5° off');await go(()=>{D.lose=0;});await press('Cancel');await till('Back to the level');ok('it says leveled only once the drone itself shows it');
  // set twice, then Cancel: the first of all
  await press('Set as leveled');await till('Not saved');await go(a=>{D.acc=a;},down(8));await press('Set as leveled');await till('8\\.0° from before');await press('Cancel');await till('Back to the level');assert.deepStrictEqual((await state()).esp,[[1,0,0],[0,0,1]]);ok('set twice: Cancel goes back to the level before both');
  // the drone restarts before Save (it had the new one in its flash)
  await press('Set as leveled');await till('Not saved');assert(await go(()=>D.flash===D.esp));await go(()=>D.boot());await till('restarted before Save');s=await state();assert.deepStrictEqual([s.esp,s.pi,s.btn],[[[1,0,0],[0,0,1]],[[1,0,0],[0,0,1]],['Set as leveled']]);ok('a restart before Save: the one before goes back');
  // running, it isn't in the flash: the ESP32 starts with the old one, the Pi with the new
  await go(()=>{D.panic=false;});await press('Set as leveled');await till('Not saved');await page.waitForTimeout(700);assert(await go(()=>D.flash!==D.esp));await go(()=>D.boot());await till('restarted before Save');s=await state();assert.deepStrictEqual([s.esp,s.pi],[[[1,0,0],[0,0,1]],[[1,0,0],[0,0,1]]]);ok('restarted while running: both programs go back');
  // the page reloads with it not saved, then Save: in the design, and through a restart; saving stops a running program
  await go(()=>{D.panic=false;});await press('Set as leveled');await till('Not saved');const keep=await go(()=>{save();return{esp:D.esp,mem:D.mem,flash:D.flash,progs:D.progs,pi:D.pi,pflash:D.pflash,t:D.t,panic:false};});
  await page.waitForTimeout(800);await page.close();await open();await connect({acc:down(8),...keep});await till('8\\.0° from before. Not saved');ok('a reload keeps it open');
  const flow=await go(()=>{const f=sensorsOf('flow')[0];if(!f)return null;editWiring(w=>{w.parts[f.id]={...w.parts[f.id],turnAt:123};},f.id);return f.id;});
  await press('Save');await till('Saved, 8\\.0°');s=await state();await shot('level-3-saved');assert.deepStrictEqual(s.design,s.esp,'the design has it');assert.deepStrictEqual(s.btn,['Set as leveled']);assert(Math.abs(Math.abs(s.mount[1])-8)<.05,'the IMU in the design sits so: '+s.mount);
  if(flow!=null)assert.strictEqual(await go(id=>computers().wiring.parts[id].turnAt,flow),123,'the flow sensor\'s angle stays: the front is the same');
  assert(await go(()=>dlProgLine()[0]===true),'the drone runs the design\'s program');
  await go(()=>D.boot());await page.waitForTimeout(1800);s=await state();assert(tilt(s.esp[1],8)<.05&&tilt(s.pi[1],8)<.05,'after a restart: '+JSON.stringify(s.esp));assert(!/restarted/.test(s.say));ok('Save: in the design, and the drone starts with it');
  // refused, each with its reason, and nothing changed
  const n=await go(()=>D.took.length),no=async(prep,why)=>{await go(prep);await press('Set as leveled');await till(why);assert.strictEqual(await go(()=>D.took.length),n,why);};
  await no(()=>{D.shake=2;},'it moves');await no(()=>{D.shake=0;D.acc=[9.81,0,0];},'from the level it had');await no(()=>{D.acc=[0,0,4];},'standing still: calibrate');
  await go(()=>{D.acc=[0,0,9.81];D.refuse='no room';});await press('Set as leveled');await till('no room');assert.deepStrictEqual((await state()).btn,['Set as leveled'],'rejected: nothing to save');
  await go(()=>{D.refuse='';D.spin=1400;});await page.waitForFunction(()=>document.querySelector('#calLevel button').disabled&&/Disarm/.test(document.querySelector('#calLevel button').title));ok('moving, lying on its side, a broken accelerometer, rejected, the motors on: refused');
  assert.deepStrictEqual(errors,[]);
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
