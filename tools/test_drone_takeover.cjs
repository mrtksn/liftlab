#!/usr/bin/env node
'use strict';
// A tab opened again while the drone hovers: the new page starts with its Arm switch off. It sends no knobs before it
// knows which program the drone runs, then takes over the switches and sliders as the drone has them (pi_rt.h
// LAB_PI_KNOBS), in LiftLab's panel and in the FC lab alike; a drone with another program is left alone. The bridge and
// the drone are a stub WebSocket.
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..');
const server=http.createServer((req,res)=>{const file=path.resolve(root,'.'+new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html'));
  if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':file.endsWith('.wasm')?'application/wasm':'application/octet-stream');res.end(data);});});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--enable-unsafe-swiftshader']});
  for(const lab of [false,true])for(const known of [true,false]){
    const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
    page.on('pageerror',e=>errors.push(e.stack));await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
    await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
    await page.evaluate(async()=>{localStorage.removeItem('fcide.sent');const p=await (await fetch('/defaults/programs/flight-pi.json')).json();setSoftware({files:p.files,panel:p.panel,constants:p.constants},'test');});
    if(lab){await page.click('#viewLab');await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);}
    const r=await page.evaluate(async known=>{
      const sent=[],WS=window.WebSocket,wait=ms=>new Promise(r=>setTimeout(r,ms));
      window.WebSocket=class{send(b){const u=b instanceof Uint8Array?b:typeof b==='string'?[]:new Uint8Array(b);if(u[0]===0x66&&u[1]===16){const d=new DataView(u.buffer,u.byteOffset,u.length);sent.push(Array.from({length:(u.length-8)>>2},(_,i)=>d.getFloat32(8+4*i,true)));}}close(){this.onclose();}};
      try{dlConnect('ws://test.invalid');DL.ws.onopen();}finally{window.WebSocket=WS;}
      const batch=(type,data)=>{const b=new Uint8Array(12+((data.length+3)&~3));b[0]=0x62;b[1]=1;b[4]=type;b[6]=data.length&255;b[7]=data.length>>8;b.set(data,12);DL.ws.onmessage({data:b.buffer});};
      const D=dlDesign(),names=D.C.panel.knobs.map(k=>k.name),at=n=>names.indexOf(n),flown=D.C.panel.knobs.map(k=>k.kind==='button'?0:k.value);
      Object.assign(flown,{[at('arm')]:1,[at('fly')]:1,[at('kp')]:1.2,[at('liftHeight')]:1.1});
      const early=await wait(400).then(()=>sent.length);
      const tel=()=>{const f=new Float32Array(32+4+D.C.panel.show.length);f[0]=(tel.n=(tel.n||100)+5);f[1]=f[0]/1000;f[2]=4;f[8]=known?D.id:12345;f[9]=4;f[10]=D.C.panel.show.length;f[17]=9.8;batch(0x8B,new Uint8Array(f.buffer));};
      tel();await wait(150);const before=sent.at(-1);
      const n0=sent.length;for(let i=0;i<3;i++){batch(0xA7,new Uint8Array(new Float32Array(flown).buffer));tel();await wait(120);}
      const after=sent.slice(n0+1),ide=LAB.frame?.contentWindow?.document,sw=ide&&[...ide.querySelectorAll('#knobs .ide-knob')].find(x=>/^Arm$/.test(x.querySelector('.nm').textContent));
      const out={early,n:names.length,before,after,arm:at('arm'),fly:at('fly'),kp:at('kp'),lh:at('liftHeight'),shown:sw?.querySelector('button').getAttribute('aria-pressed'),flown:flown.map(Math.fround)};
      DL.rt.knobs.arm=0;if(LAB.frame)sw?.querySelector('button').click();await wait(200);out.off=sent.at(-1)[at('arm')];
      // a slider moved in flight in the FC lab, Climb held: in the next frames, and the gauge shows the program's own attitude
      if(known&&LAB.frame){
        const row=[...ide.querySelectorAll('#knobs .ide-knob')].find(x=>x.querySelector('.nm').title==='stickClimb'),inp=row.querySelector('input');
        out.was=sent.at(-1)[at('stickClimb')];inp.value='1.4';inp.dispatchEvent(new Event('input',{bubbles:true}));inp.dispatchEvent(new Event('change',{bubbles:true}));await wait(200);out.climb=sent.at(-1)[at('stickClimb')];
      }
      const S=D.C.panel.show,say=(cal,roll)=>{const f=new Float32Array(32+4+S.length);f[0]=(tel.n+=5);f[1]=f[0]/1000;f[2]=4;f[8]=known?D.id:12345;f[9]=4;f[10]=S.length;f[16]=5;f[17]=8;f[36+S.indexOf('cal')]=cal;f[36+S.indexOf('roll')]=roll;batch(0x8B,new Uint8Array(f.buffer));return TELEMETRY.sample.attitude;};
      out.level=say(2,3);out.before=out.before;out.uncal=say(0,3);
      return out;
    },known);
    const what=`${lab?'the FC lab open':'LiftLab'}, ${known?'the design\'s program':'another program'}`;
    assert.strictEqual(r.early,0,what+': no knobs before it knows the program');
    if(known){
      assert.strictEqual(r.before[r.arm],0,what+': a new page starts with Arm off (which the Pi does not take)');
      assert(r.after.length>3&&r.after.every(v=>v[r.arm]===1&&v[r.fly]===1&&v[r.kp]===Math.fround(1.2)&&v[r.lh]===Math.fround(1.1)),what+': then every frame has the drone\'s own switches and sliders');
      assert.deepStrictEqual(r.after.at(-1),r.flown,what+': all of them, so the Pi lets go of them');
      if(lab)assert.strictEqual(r.shown,'true',what+': the FC lab shows Arm on');
      if(lab)assert.deepStrictEqual([r.was,r.climb],[1,Math.fround(1.4)],what+': stick climb moved in flight reaches the drone');
      assert(r.level.roll===3&&Number.isFinite(r.level.yaw)&&r.uncal.roll!==3,what+': the gauge shows the attitude the drone flies on, once calibrated: '+JSON.stringify([r.level,r.uncal]));
      assert.strictEqual(r.off,0,what+': Arm off there is the person\'s');
    }else assert(r.after.every(v=>!(v[r.arm]>0)),what+': its own switches left as they were');
    assert.deepStrictEqual(errors,[]);await page.close();
    console.log('ok   '+what+(known?': Arm, Take off and the sliders taken over as they fly':': nothing taken over'));
  }
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
