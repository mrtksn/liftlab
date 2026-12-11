#!/usr/bin/env node
'use strict';
// The motor pulses and the battery limit are one value in the design and in its program: changed in either, both have it,
// in one undo step. And the drone card: only buttons that do something, with the flight program.   node tools/test_design_link.cjs
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..');
const server=http.createServer((req,res)=>{const file=path.resolve(root,'.'+new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html'));
  if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
  fs.readFile(file,(err,data)=>{if(err){res.writeHead(404).end();return;}res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':file.endsWith('.wasm')?'application/wasm':'application/octet-stream');res.end(data);});});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];page.on('pageerror',e=>errors.push(e.stack));await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());page.on('dialog',d=>d.accept());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  const go=(f,a)=>page.evaluate(f,a),both=()=>go(()=>{const C=JSON.parse(softwareOf().project.constants),v=designValues();return {min:[C.escMin,v['esc.min']],max:[C.escMax,v['esc.max']],stop:[C.escStop,v['esc.stop']],low:[C.awayVolts,v['battery.low']]};});
  // the starter for this drone: its lists follow too
  await go(()=>{setSoftware(designStarter().project,'t');});
  await go(()=>editWiring(w=>{const b=boardOf('core').id;w.boards[b]={...w.boards[b],escMin:1050,escMax:1950};},'t'));
  assert.deepStrictEqual(await go(()=>{const C=JSON.parse(softwareOf().project.constants);return [C.outLo,C.outStop,C.outHi].map(x=>[...new Set(x)]);}),[[1050],[1050],[1950]],'the starter follows the ESC settings');
  // a program from before the link, put in: then the flight program in its place, its values kept: they are the design's now
  await go(async()=>{const p=await (await fetch('/defaults/programs/flight-pi.json')).json(),C=JSON.parse(p.constants),P=JSON.parse(p.panel);window.DEFP=p;delete P.design;Object.assign(C,{escStop:550,escMin:1070,escMax:1940,awayVolts:13,levelZ:[0,0,1],levelX:[1,0,0]});setSoftware({files:p.files,panel:JSON.stringify(P),constants:JSON.stringify(C)},'t');});
  assert.deepStrictEqual((await both()).min,[1070,1050],'without the link each keeps its own');
  await go(()=>{setSoftware(rtResetProject(softwareOf().project,DEFP).project,'t');});
  assert.deepStrictEqual(await both(),{min:[1070,1070],max:[1940,1940],stop:[550,550],low:[13,13]},'the values it flew with are the design\'s');
  // in the design, then in the program; Undo takes both back
  await go(()=>{UI_PANELS.editor.select('form');editWiring(w=>{const b=boardOf('core').id;w.boards[b]={...w.boards[b],escMax:1900};},'t2');});assert.deepStrictEqual((await both()).max,[1900,1900]);
  await go(()=>undoStep());assert.deepStrictEqual((await both()).max,[1940,1940],'one undo step for both');
  await go(()=>{battCfg().low=3.5;battEdited();});assert.deepStrictEqual((await both()).low,[14,14]);
  await go(()=>{swEditProgram(p=>rtEditValues(p,{constants:{escMin:1100}}),'t');});assert.deepStrictEqual((await both()).min,[1100,1100]);
  assert.deepStrictEqual(await go(()=>brt.rt.chans.filter(c=>c.kind==='esc').map(c=>[c.min,c.max,c.safe])[0]),[1100,1940,550],'the simulated ESCs have them');
  // the FC lab's copy too
  await page.click('#viewLab');await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde);const lab=page.frames().find(f=>/fc-ide/.test(f.url()));
  await go(()=>editWiring(w=>{const b=boardOf('core').id;w.boards[b]={...w.boards[b],escMin:1080};},'t3'));
  await go(()=>{closeFcLab();openFcLab();});await lab.waitForFunction(()=>JSON.parse(fcIde.P0().constants).escMin===1080&&!fcIde.status().unsaved);
  await go(()=>closeFcLab());
  // the card
  await page.waitForFunction(()=>brt.rt?.tel);
  const shown=await go(()=>{if(card.fold)cardFoldSet(false);cardRender(true);return [...document.querySelectorAll('#cardBtns button')].filter(b=>!b.hidden).map(b=>b.textContent);});
  assert(shown.includes('Arm')&&shown.includes('Take off')&&shown.includes('Hold here')&&shown.includes('Set level')&&!shown.some(x=>/Safety|Level here|Home|Disconnect/.test(x)),shown.join());
  assert.deepStrictEqual(await go(()=>fixCardButtons([{label:'Level here',act:'send',cmd:'level'},{label:'Safety off',act:'send',cmd:'safety off'},{label:'Upload settings',act:'upload'},{label:'Bye',act:'disconnect'},{label:'Show',act:'send',cmd:'esp32 show'}])),
    [{label:'Set level',act:'knob',knob:'setLevel',confirm:true},{label:'Send wiring',act:'upload'},{label:'Show',act:'send',cmd:'esp32 show'}],'a saved card: the dead buttons go, the others stay');
  assert(await go(()=>document.querySelector('[data-act="home"]').hidden&&!document.querySelector('[data-act="hold"]').hidden));
  assert(/no Home/.test(await go(()=>{pilotHome();return card.msg;})),'H says why');
  const n=await go(()=>{const i=cardButtons().findIndex(b=>b.act==='knob');cardPress(i);cardPress(i);return [...brt.rt.pulses].join()+'|'+brt.rt.logs.length;});assert(/setLevel/.test(n),'Set level presses the program\'s: '+n);
  // the speeds are the design's: set in their window, kept with it, undone with it
  await go(()=>{window.PKEEP=softwareOf().project;setSoftware(null,'t');if(bench.on)benchLeave();setEditMode(false);});await page.click('#speedsBtn');await page.fill('[data-speed="sport.h"]','8');await page.press('[data-speed="sport.h"]','Tab');
  assert.deepStrictEqual(await go(()=>[pilotSpeed('sport').h,pilotSpeed('gentle').h,designOf().speeds,document.querySelector('[data-level=sport]').title]),[8,1,{sport:{h:8}},'At most 8 m/s (3)']);
  await page.fill('[data-speed="sport.h"]','900');await page.press('[data-speed="sport.h"]','Tab');assert.strictEqual(await go(()=>pilotSpeed('sport').h),8,'out of range: not taken');
  if(process.env.SHOT)await page.screenshot({path:process.env.SHOT.replace('.png','-speeds.png')});
  await page.click('#speedsReset');assert.strictEqual(await go(()=>designOf().speeds),undefined);await page.click('#speedsClose');
  await go(()=>undoStep());assert.strictEqual(await go(()=>pilotSpeed('sport').h),8,'undo brings it back');await go(()=>{delete cfg.speeds;setSoftware(PKEEP,'t');});await page.click('#speedsBtn');
  assert.deepStrictEqual(await go(()=>[...document.querySelectorAll('#speedsBody input')].map(x=>[x.dataset.speed,x.value])),[['gentle.stick','35'],['normal.stick','65'],['sport.stick','100']],'with a program: its sticks only');await page.click('#speedsClose');
  // the connect window says what this program does when the link drops
  await page.click('#liveBtn');assert(/flies on by itself until you reconnect or its battery is low/.test(await page.textContent('#droneDlg')));await page.keyboard.press('Escape');
  await go(()=>{setSoftware(designStarter().project,'t');});await page.click('#liveBtn');assert(/motors stop after half a second, in flight too/.test(await page.textContent('#droneDlg')));
  if(process.env.SHOT)await page.screenshot({path:process.env.SHOT});
  assert.deepStrictEqual(errors,[]);console.log('ok   one value for the motor pulses and the battery limit; the drone card\'s buttons all do something; the connect window says what the program does');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
