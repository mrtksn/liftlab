#!/usr/bin/env node
'use strict';
// The charts beside a flying drone: every trace of the flight program, over five minutes, and the page still answers
// clicks at once and sends the drone its knobs on time (the drone stops its motors when they stop coming). The drone
// is a stub WebSocket that streams its runtime's telemetry at the full rate, 200 a second.
//   node tools/test_chart_cost.cjs            CHARTS=file: another flight-views.js in its place, to compare
const fs=require('fs'),path=require('path'),http=require('http');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..'),other=process.env.CHARTS;
const server=http.createServer((req,res)=>{
  const at=new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html');
  const file=other&&at==='/js/flight-views.js'?path.resolve(other):path.resolve(root,'.'+at);
  if(file!==path.resolve(other||'')&&!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':file.endsWith('.wasm')?'application/wasm':'application/octet-stream');res.end(data);});
});
let fails=0;const CHECK=(ok,what)=>{console.log(`${ok?'ok  ':'FAIL'} ${what}`);if(!ok)fails++;};
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--enable-unsafe-swiftshader',...(process.env.GL?['--use-angle='+process.env.GL]:[])]});
  const page=await browser.newPage({viewport:{width:1800,height:1100},deviceScaleFactor:2});
  page.on('pageerror',e=>{fails++;console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  await page.evaluate(async()=>{
    const p=await (await fetch('/defaults/programs/flight-pi.json')).json();
    localStorage.setItem('fcide.sent',JSON.stringify({files:p.files,panel:p.panel,constants:p.constants}));
    const prog=dlLoadSent(),nS=prog.C.panel.show.length,HZ=200,W=window.WebSocket;
    window.KN=[];
    window.WebSocket=class{
      constructor(){setTimeout(()=>{this.onopen();this.go();},20);}
      send(b){if(typeof b!=='string'){const u=new Uint8Array(b.buffer||b);if(u[0]===0x66&&u[1]===16)KN.push(performance.now());}}
      close(){clearInterval(this.iv);this.onclose();}
      go(){const t0=performance.now();let n=0;this.iv=setInterval(()=>{const want=Math.floor((performance.now()-t0)/1000*HZ);
        while(n<want){const k=Math.min(8,want-n),len=4*(11+21+4+nS),b=new ArrayBuffer(4+k*(8+len)),dv=new DataView(b);dv.setUint8(0,0x62);dv.setUint8(1,k);
          for(let i=0;i<k;i++){const at=4+i*(8+len),t=400+(n+i)/HZ,f=new Float32Array(b,at+8,len/4);dv.setUint8(at,0x8B);dv.setUint16(at+2,len,true);dv.setUint32(at+4,t*1000,true);
            f[0]=Math.floor(t*1000);f[1]=t;f[2]=4;f[8]=prog.id;f[9]=4;f[10]=nS;for(let j=11;j<32;j++)f[j]=Math.sin(t*3+j)+Math.random()*.3;f[17]=9.8;for(let j=0;j<4;j++)f[32+j]=1300+50*Math.random();for(let j=0;j<nS;j++)f[36+j]=Math.sin(t*2+j)+Math.random()*.2;}
          n+=k;this.onmessage({data:b});}},20);}
    };
    dlConnect('ws://test');window.WebSocket=W;
    UI_PANELS.readouts.select('flight');
    await new Promise(r=>setTimeout(r,1200));
  });
  const measure=(group,win,hover)=>page.evaluate(async([group,win,hover])=>{
    fvSelectGroup(group);FV.win=win;document.getElementById('fvChartsSec').scrollIntoView({block:'start'});
    const end=FV.lastT;for(const r of FV.rings.values()){r.n=0;r.i=0;for(let i=0;i<15000;i++)r.push(end-(15000-i)*.02,Math.sin(i*.05)+Math.random()*.2);}
    await new Promise(r=>setTimeout(r,400));
    let draws=0,js=0,frames=0,go=true;const f=fvDrawChart,o=window.fvDrawChart;window.fvDrawChart=(...a)=>{const q=performance.now();f(...a);js+=performance.now()-q;draws++;};
    const raf=()=>{frames++;if(go)requestAnimationFrame(raf);};requestAnimationFrame(raf);
    const h=hover?setInterval(()=>{FV.hovering=true;FV.hoverT=FV.tNow-Math.random()*win;},16):0,k0=KN.length,t0=performance.now(),lat=[];
    // how long a click would wait: a task posted now, until it runs
    while(performance.now()-t0<3000){const a=performance.now();await new Promise(r=>{const c=new MessageChannel();c.port1.onmessage=r;c.port2.postMessage(0);});lat.push(performance.now()-a);await new Promise(r=>setTimeout(r,7));}
    go=false;clearInterval(h);FV.hovering=false;FV.hoverT=null;window.fvDrawChart=o;
    const T=(performance.now()-t0)/1000,K=KN.slice(k0);let gap=0;for(let i=1;i<K.length;i++)gap=Math.max(gap,K[i]-K[i-1]);lat.sort((a,b)=>a-b);
    return {group,win,hover:!!hover,fps:frames/T,draws:draws/T,share:js/T/10,knobs:K.length/T,gap,wait95:lat[Math.floor(lat.length*.95)],wait:lat.at(-1)};
  },[group,win,hover]);
  for(const [g,w,h] of [['att',5],['prog',30],['prog',300],['all',300],['all',300,1]]){
    const m=await measure(g,w,h),what=`${g}, ${w} s${h?', hovering':''}`;
    const text=`${m.fps.toFixed(0)} frames a second, ${m.draws.toFixed(0)} chart draws taking ${m.share.toFixed(0)}% of the page's time; a click waits ${m.wait95.toFixed(0)} ms (95%), ${m.wait.toFixed(0)} at most; ${m.knobs.toFixed(1)} knob frames a second, ${m.gap.toFixed(0)} ms apart at most`;
    CHECK(m.share<30&&m.knobs>18&&m.gap<150&&m.draws>0,`${what}: ${text}`);
  }
  // and with the FC lab open over it (the same page's thread runs both)
  await page.evaluate(()=>openFcLab());await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);await page.waitForTimeout(1500);
  const lab=await measure('all',300);
  CHECK(lab.wait95<60&&lab.knobs>18&&lab.gap<200,`the FC lab open: ${lab.fps.toFixed(0)} frames a second; a click waits ${lab.wait95.toFixed(0)} ms (95%), ${lab.wait.toFixed(0)} at most; ${lab.knobs.toFixed(1)} knob frames a second, ${lab.gap.toFixed(0)} ms apart at most`);
  await page.evaluate(()=>closeFcLab());
  if(process.env.SHOT){await page.evaluate(()=>{fvSelectGroup('all');FV.win=30;});await page.waitForTimeout(800);await page.screenshot({path:process.env.SHOT});}
}finally{await browser?.close();server.close();}
if(fails){console.error(`${fails} failed`);process.exit(1);}
console.log('the charts leave the page its time');
})().catch(e=>{console.error(e);process.exit(1);});
