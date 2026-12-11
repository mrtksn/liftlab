#!/usr/bin/env node
'use strict';
// The drone's link, whole, from the page: LiftLab in a browser, the bridge, the link program at both ends (runner/link),
// and a real dfb_pi with a fake ESP32 (runner/pi/test_rt_lab.c --serve). Over MQTT and over ExpressLRS (tools/test_link.py's
// stand-ins): the page connects, flies a program it sends, and changes links while connected.
//   sh runner/pi/build.sh; sh runner/link/build.sh; cc … runner/pi/test_rt_lab.c -o TRL (as the workflow does)
//   node tools/test_link_live.cjs TRL [a folder for screenshots]
const fs=require('fs'),os=require('os'),path=require('path'),assert=require('assert'),{spawn}=require('child_process');
const {root,serve,launch}=require('./browser.cjs'),[,,trl,shots]=process.argv,dir=fs.mkdtempSync(path.join(os.tmpdir(),'link-live-')),file=path.join(dir,'links.txt');
const server=serve(),kids=[],start=(c,a,io='ignore')=>{const k=spawn(c,a,{cwd:root,stdio:io,detached:true});kids.push(k);return k;},wait=ms=>new Promise(r=>setTimeout(r,ms)),ok=s=>console.log('  ok   '+s);
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  const radios=start('python3',['tools/test_link.py','--radios'],['pipe','pipe','inherit']),R=JSON.parse(await new Promise(r=>radios.stdout.once('data',d=>r(String(d)))));
  start(trl,['--serve','runner/pi/dfb_pi']);await wait(800);
  // (port 14599 at the Pi: the Wi-Fi carrier; the ports of a bridge in use here are left alone)
  start('runner/link/dfb_link',['air',file,'--lab','127.0.0.1:14594','--commands','127.0.0.1:14595','--port','14599']);
  start('python3',['runner/ground/wifi_bridge.py','--drone','127.0.0.1','--lab-port','14594','--command-port','14595','--link-port','14599','--port','14581']);await wait(800);
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());page.on('dialog',d=>d.accept());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  const go=(fn,a)=>page.evaluate(fn,a),shot=async n=>{if(shots)await page.screenshot({path:path.join(shots,n+'.png')});};
  await go(async R=>{const p=await fetch('/defaults/programs/flight-pi.json').then(r=>r.json());setSoftware({files:p.files,panel:p.panel,constants:p.constants},'test');
    linkSet('mqtt',{on:true,broker:R.broker});linkSet('elrs',{on:false,ground:R.ground,port:R.port,rate:250,ratio:2});UI_PANELS.editor.select('gs');},R);
  // Send wiring would put this on the Pi
  const wired=async()=>fs.writeFileSync(file,await go(()=>linksText('port')));await wired();
  const again=async()=>{await go(()=>{dlDisconnect();});await page.waitForTimeout(600);await go(()=>dlConnect('ws://127.0.0.1:14581/lab'));}
  const uses=(kind,t=15000)=>page.waitForFunction(k=>droneOn()&&DL.links?.use===k&&DL.rt?.tel&&dlNow()-DL.telT<3,kind,{timeout:t}).catch(async e=>{throw Error(`not on ${kind}: `+JSON.stringify(await go(()=>[DL.links,DL.err,dlNow()-DL.telT]))+'\n'+e.message);});
  const program=async what=>{const t=Date.now(),s=await go(w=>{const p=softwareOf().project,C=JSON.parse(p.constants);C.idle=w;return dlSendProgram({files:p.files,panel:p.panel,constants:JSON.stringify(C)},'test');},what);
    assert.strictEqual(s,'');await page.waitForFunction(()=>DL.U&&DL.U.done&&DL.prog&&DL.rt.progId===DL.prog.id,null,{timeout:120000}).catch(async()=>{throw Error('the program did not get there: '+JSON.stringify(await go(()=>[...[DL.U,DL.UP].map(U=>U&&{tries:U.tries,done:U.done,err:U.err,bytes:U.img?.length,id:U.id}),DL.rt.progId,DL.prog?.id,DL.links])));});return ((Date.now()-t)/1000).toFixed(1);};
  const state=()=>go(()=>runtimeState()[0]),till=(s,t=8000)=>page.waitForFunction(s=>runtimeState()[0]===s,s,{timeout:t}).catch(async()=>{throw Error(`not ${s}: `+JSON.stringify(await go(()=>[runtimeState(),DL.links,dlNow()-DL.telT,DL.rt?.why])));});
  const rate=async()=>{const n=await go(()=>{window.__n=0;const f=DL.ws.onmessage;window.__f=f;DL.ws.onmessage=e=>{if(typeof e.data!=='string'&&new Uint8Array(e.data)[0]===0x62)window.__n++;return f.call(DL.ws,e);};});await page.waitForTimeout(4000);return go(()=>{DL.ws.onmessage=__f;return __n/4;});};
  const runs=async()=>{await go(()=>dlRun());await till('Running');await go(()=>dlStop());await till('Ready');};

  await go(()=>dlConnect('ws://127.0.0.1:14581/lab'));await uses('wifi');ok('Wi-Fi and MQTT on: connected over Wi-Fi, the first');await shot('link-1-wifi');
  await page.waitForFunction(()=>DL.links.links.find(l=>l.kind==='mqtt').up,null,{timeout:9000}).catch(async()=>{throw Error('MQTT does not stand by: '+JSON.stringify(await go(()=>DL.links)));});ok('MQTT stands by');
  ok(`a program over Wi-Fi: ${await program(.11)} s`);
  // The drone's Wi-Fi gone, and connected again without it
  await go(()=>{const L=groundLinks();linkSet('wifi',{on:false});});await wired();await uses('mqtt');ok('the drone off Wi-Fi: MQTT carries on');await again();await uses('mqtt');ok('connected again with MQTT alone');await shot('link-2-mqtt');
  ok(`a program over MQTT: ${await program(.12)} s`);await runs();ok('Run and Stop over MQTT');
  const fast=await rate();assert(fast>10,'telemetry over MQTT: '+fast);
  // ExpressLRS: slow
  await go(()=>{linkSet('elrs',{on:true});linkSet('mqtt',{on:false});});await wired();await again();await uses('elrs');ok('ExpressLRS alone: connected');
  const slow=await rate(),bps=await go(()=>dlPace().bps);assert(slow>.3&&slow<fast&&bps>0,`telemetry over ExpressLRS: ${slow} a second, ${bps} bytes/s`);ok(`telemetry: ${fast.toFixed(0)} a second over MQTT, ${slow.toFixed(1)} over ExpressLRS (${bps} bytes/s)`);await shot('link-3-elrs');
  assert.match(await go(()=>dlSendProgram({files:softwareOf().project.files,panel:softwareOf().project.panel,constants:softwareOf().project.constants},'test')),/./,'files are off on ExpressLRS: it says so');ok('a program is not sent over it: it says so');
  await runs();ok('Run and Stop over ExpressLRS');
  await go(()=>linkSet('elrs',{files:true,rate:500}));await wired();await again();await uses('elrs');ok(`with files allowed, a program over ExpressLRS: ${await program(.13)} s`);
  // The radio gone, and back
  radios.stdin.write('cut\n');await page.waitForFunction(()=>dlNow()-DL.telT>2.5&&DL.links&&!DL.links.links[0].up,null,{timeout:12000});ok('the radio gone: LiftLab says so ('+await go(()=>{renderGs(true);return document.querySelector('#gsLinks [data-state="elrs"]').textContent;})+')');
  radios.stdin.write('on\n');await uses('elrs',20000);await runs();ok('and back: it flies on');
  assert.deepStrictEqual(errors,[]);console.log('the link from the page to the drone, over each carrier: passed');
}finally{await browser?.close();server.close();for(const k of kids)try{process.kill(-k.pid);}catch(_){}fs.rmSync(dir,{recursive:true,force:true});}
})().catch(e=>{console.error(e);process.exitCode=1;setTimeout(()=>process.exit(1),300);});
