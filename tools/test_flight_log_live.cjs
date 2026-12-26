#!/usr/bin/env node
'use strict';
// Flight logs end to end: LiftLab in a browser, the bridge, a real dfb_pi with a fake ESP32 (runner/pi/test_rt_lab.c
// --serve) and a fake flow camera. A run is logged by itself, comes down as a zip, opens again and plays in the simulator.
//   sh runner/pi/build.sh; cc … runner/pi/test_rt_lab.c -o TRL (as the workflow does)
//   node tools/test_flight_log_live.cjs TRL [a folder for screenshots]
const fs=require('fs'),os=require('os'),path=require('path'),dgram=require('dgram'),assert=require('assert'),{spawn,execFileSync}=require('child_process');
const {root,serve,launch}=require('./browser.cjs'),[,,trl,shots]=process.argv,dir=fs.mkdtempSync(path.join(os.tmpdir(),'flog-live-'));
const server=serve();
const kids=[],start=(c,a)=>{const k=spawn(c,a,{cwd:root,stdio:'ignore',detached:true});kids.push(k);return k;},wait=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
const cam=dgram.createSocket('udp4'),wants={pic:{until:0},live:{until:0}};let frame=0;
try{
  start(trl,['--serve','runner/pi/dfb_pi']);await wait(800);
  start('python3',['runner/ground/wifi_bridge.py','--drone','127.0.0.1','--lab-port','14594','--command-port','14595','--port','14581']);await wait(800);
  // the flow camera (dfb_flow): a reading 30 times a second, and pictures for 3 s after each "pic W HZ" (the flight log's) and "live W HZ QUALITY" (the page's; here as they are)
  cam.on('message',m=>{const x=/^(pic|live) (\d+) (\d+)/.exec(m.toString());if(x)Object.assign(wants[x[1]],{w:+x[2],hz:+x[3],until:Date.now()+3000});});
  const mono=()=>Number(process.hrtime.bigint())/1e9;
  const camT=setInterval(()=>{
    frame++;cam.send(`flow ${mono().toFixed(6)} 0.033 0.02 -0.01 0.9 0 0 8 2 90 0.1 0.1 3 ${frame} 0.0025 0 0 640`,14595,'127.0.0.1');
    for(const [k,P] of Object.entries(wants)){if(Date.now()>=P.until||Date.now()-(P.last||0)<=1000/P.hz-10)continue;P.last=Date.now();const w=P.w,h=w*3/4,b=Buffer.alloc(32+w*h);b.write(k==='live'?'liv1':'pic1');b.writeDoubleLE(mono(),4);b.writeUInt16LE(w,12);b.writeUInt16LE(h,14);b.writeUInt32LE(frame,16);b.writeFloatLE(8,20);b.writeFloatLE(2,24);b.writeFloatLE(1.5,28);for(let i=0;i<w*h;i++)b[32+i]=(i%w)*3&255;cam.send(b,14595,'127.0.0.1');}
  },33);kids.camT=camT;
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000},acceptDownloads:true}),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});page.on('console',m=>{if(m.type()==='error'&&!/ERR_FAILED|Failed to load/.test(m.text())){errors.push(m.text());console.error(m.text());}});
  await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());page.on('dialog',d=>d.accept());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  const go=(fn,a)=>page.evaluate(fn,a),shot=async n=>{if(shots){await page.screenshot({path:path.join(shots,n+'.png')});await page.locator('#flogSec').screenshot({path:path.join(shots,n+'-card.png')}).catch(()=>{});}},ok=s=>console.log('  ok   '+s);
  await go(async()=>{const p=await fetch('/defaults/programs/flight-pi.json').then(r=>r.json());setSoftware({files:p.files,panel:p.panel,constants:p.constants},'test');UI_PANELS.select('flight');});
  await page.waitForTimeout(600);assert.match(await page.locator('#flogNote').textContent(),/Connect to the drone/);await shot('1-off');
  await go(()=>dlConnect('ws://127.0.0.1:14581/lab'));await page.waitForFunction(()=>DL.rt&&DL.rt.tel&&FLOG.st,null,{timeout:8000});ok('connected: the Pi says what it keeps');
  {const p=await go(async()=>{const was=spacePicture;return new Promise((ok,no)=>{const t=setTimeout(()=>no(new Error('no live picture: '+JSON.stringify({flags:DL.info?.flags,link:dlLink()}))),8000);window.spacePicture=(p,ms)=>{clearTimeout(t);window.spacePicture=was;ok({w:p.w,h:p.h,rad:p.rad,M:p.M,ms:ms-DL.rt.relayMs,row:[...p.grey.slice(80,84)]});};});});
   assert(p.w===80&&p.h===60&&Math.abs(p.rad[1]-0.02)<1e-5&&p.M.length===4&&Math.abs(p.ms)<1500&&p.row.join()==='0,3,6,9',JSON.stringify(p));ok('the camera\'s pictures come live, on the telemetry\'s clock');}
  assert.strictEqual(await page.locator('#flogMb').inputValue(),'10');
  await page.locator('#flogMb').selectOption('20');await page.locator('#flogW').selectOption('80');await page.locator('#flogHz').selectOption('5');
  await page.waitForFunction(()=>FLOG.st.max===20*1048576&&FLOG.st.w===80&&FLOG.st.hz===5&&FLOG.st.camera);ok('the size and the camera as set here');
  assert.strictEqual(await go(()=>dlSendProgram({files:softwareOf().project.files,panel:softwareOf().project.panel,constants:softwareOf().project.constants},'test')),'');
  await page.waitForFunction(()=>DL.U&&DL.U.done&&DL.prog&&DL.rt.progId===DL.prog.id,null,{timeout:15000});await page.waitForTimeout(1500);
  await go(()=>{for(const id of FLOG.st.logs.map(l=>l.id))flogAsk(()=>flogSend(4,0,0,0),s=>!s.logs.some(l=>!l.live));});
  await go(()=>dlRun());await page.waitForFunction(()=>FLOG.st.on&&FLOG.st.logs.some(l=>l.live),null,{timeout:8000});ok('Run starts a log by itself');
  await page.waitForTimeout(1500);await go(()=>{rtNow().knobs.throttle=0.4;rtNow().knobs.climb=0.1;});await page.waitForTimeout(3000);await shot('2-writing');
  assert(await go(()=>{rtNow().knobs.arm=1;flogRender();return document.querySelector('#flogDroneList .flog-log button').disabled;}),'no download while armed');await go(()=>{rtNow().knobs.arm=0;});
  await go(()=>dlStop());await page.waitForFunction(()=>!FLOG.st.on&&FLOG.st.logs.length&&!FLOG.st.logs.some(l=>l.live),null,{timeout:9000});ok('and it ends by itself after Stop');
  await page.waitForFunction(()=>FLOG.note&&FLOG.st.note===FLOG.note.id,null,{timeout:8000});await page.waitForTimeout(700);
  assert(await go(()=>FLOG.st.logs.at(-1).note===FLOG.st.note),'the log names its program');
  // Down, as a zip; the knobs go on meanwhile
  await go(()=>{delete window.showSaveFilePicker;delete Window.prototype.showSaveFilePicker;});   // (no dialog of the browser's: a plain download)
  await go(()=>{const F=window.dlFrame;window.KNOBS=[];window.dlFrame=(k,b)=>{if(k===16)KNOBS.push(performance.now());return F(k,b);};});
  const dl=page.waitForEvent('download',{timeout:30000});await page.locator('#flogDroneList .flog-log').first().getByRole('button',{name:'Download'}).click();await page.waitForFunction(()=>FLOG.pages.length&&!FLOG.busy,null,{timeout:30000});await page.locator('#flogPageList .flog-log').first().getByRole('button',{name:'Save'}).click();
  const file=path.join(dir,'log.zip');const D=await dl.catch(async e=>{throw new Error(e.message+' '+await go(()=>JSON.stringify([FLOG.say,FLOG.busy,flogWait()])));});await D.saveAs(file);assert.match(D.suggestedFilename(),/^flight-\d{4}-\d\d-\d\d-\d{6}\.zip$/);
  const [pause,L]=await go(()=>[Math.max(...KNOBS.slice(1).map((t,i)=>t-KNOBS[i])),(E=>({rows:E.L.fc.v.length,odd:E.L.odd,pi:E.L.pi.v.length,flow:E.L.flow.v.length,pics:E.L.pics.length,seconds:E.L.seconds,named:!!E.C,bytes:E.L.bytes.length}))(FLOG.pages[0])]);
  assert(L.rows>200&&L.odd===0&&L.pi>200&&L.flow>80&&L.pics>=15&&L.named,JSON.stringify(L));ok(`downloaded: ${JSON.stringify(L)}, ${(fs.statSync(file).size/1024).toFixed(0)} KB; the controls' longest pause meanwhile: ${pause.toFixed(0)} ms`);assert(pause<400,'the controls go on during a download');
  const mf=path.join(dir,'flight.mcap');fs.writeFileSync(mf,execFileSync('python3',['-I','-c','import zipfile,sys;sys.stdout.buffer.write(zipfile.ZipFile(sys.argv[1]).read("flight.mcap"))',file],{maxBuffer:1<<28}));
  const T=JSON.parse(execFileSync('python3',['-I',path.join(root,'tools/check_mcap.py'),mf],{maxBuffer:1<<28})).topics;assert(T['/flight_controller'].messages===L.rows&&T['/pi_program'].messages===L.pi&&T['/camera'].messages===L.pics&&T['/flow_camera'].messages===L.flow,JSON.stringify(Object.entries(T).map(([t,x])=>[t,x.messages])));ok(`its MCAP, as the browser wrote it: ${Object.keys(T).length} topics, ${(fs.statSync(mf).size/1024).toFixed(0)} KB`);
  await shot('3-downloaded');
  // Replay: it disconnects, and the bar, the charts and the Control tab show the log
  await page.locator('#flogPageList').getByRole('button',{name:'Replay'}).click();await page.waitForFunction(()=>logReplayOn(),null,{timeout:10000});assert(!(await go(()=>!!DL.ws)));
  assert(await page.locator('#rpBar').isVisible());await page.waitForFunction(()=>logReplay.t>1&&TELEMETRY.source.log&&FV.rings.get('gx')?.n>20,null,{timeout:6000});await shot('4-replay');
  const t1=await go(()=>{const t=document.querySelector('#rpTime');t.value=String(Math.round(logReplay.E.L.seconds*45));t.dispatchEvent(new Event('input',{bubbles:true}));t.dispatchEvent(new Event('change',{bubbles:true}));return logReplay.t;});
  await page.locator('#rpPlay').click();await page.waitForTimeout(500);const t2=await go(()=>logReplay.t);await page.waitForTimeout(400);assert.strictEqual(await go(()=>logReplay.t),t2);assert(t2>=t1);
  assert(await go(()=>Math.abs(rtNow().knobs.throttle-0.4)<1e-6),'the throttle as it was then (before Stop put it down)');assert(await go(()=>document.getElementById('flogPic').getContext('2d').getImageData(20,20,1,1).data[0]===60),'the camera\'s picture');
  await go(()=>UI_PANELS.select('control'));await page.waitForTimeout(500);assert.match(await page.locator('#rtPanelSec h2').textContent(),/In the flight log/);assert(await page.locator('#rtRun').isDisabled());if(shots)await page.screenshot({path:path.join(shots,'5-control.png')});
  ok('it plays: the bar, the knobs, the camera, the charts');
  // Its inputs, flown by the simulated drone
  await go(()=>UI_PANELS.select('flight'));await page.locator('#rpFly').click();await page.waitForFunction(()=>!logReplayOn()&&replay.play&&brt.rt&&S.t>2.5,null,{timeout:60000});
  assert(await go(()=>runtimeState()[0]==='Running'&&Math.abs(brt.rt.knobs.throttle-0.4)<1e-6||S.t<2.5),'the simulated program gets them: '+JSON.stringify(await go(()=>[runtimeState(),brt.rt.knobs.throttle,S.t])));ok('the simulated drone flies its inputs');
  await page.locator('#rpClose').click();assert(!(await page.locator('#rpBar').isVisible()));
  // The zip opened again, in a page that never saw the drone; closed, the simulator is as it was
  await page.reload({waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);await go(()=>UI_PANELS.select('flight'));
  await page.waitForTimeout(600);const before=await go(()=>S.p.slice());await page.setInputFiles('#flogFile',file);await page.waitForFunction(()=>logReplayOn(),null,{timeout:15000});
  assert(await go(b=>FLOG.pages[0].L.bytes.length===b&&!!FLOG.pages[0].C,L.bytes));await page.waitForTimeout(800);await page.locator('#rpClose').click();await page.waitForTimeout(100);
  assert(await go(b=>Math.hypot(...S.p.map((x,i)=>x-b[i]))<0.5&&TELEMETRY.source===TELEMETRY_SIM&&rtNow()===brt.rt,before));assert(!(await page.locator('#rpBar').isVisible()));ok('the zip opens again and plays; closed, the simulator goes on');
  fs.writeFileSync(path.join(dir,'x.zip'),'nothing');await page.setInputFiles('#flogFile',path.join(dir,'x.zip'));await page.waitForTimeout(600);assert.match(await page.locator('#flogSay').textContent(),/Couldn't open x\.zip/);
  assert.deepStrictEqual(errors,[]);console.log('flight logs, from the drone to the simulator: passed');
}finally{clearInterval(kids.camT);cam.close();for(const k of kids)try{process.kill(-k.pid);}catch(e){}await browser?.close();server.close();fs.rmSync(dir,{recursive:true,force:true});}})().catch(e=>{console.error(e);process.exitCode=1;});
