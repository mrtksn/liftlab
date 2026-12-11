#!/usr/bin/env node
'use strict';
// The Tuning tab and the Control tab's program controls (js/program-tuning.js, js/software-ui.js), flown in the simulator:
// every knob is in the one its tag says, sliders work at once and Keep makes them where the program starts, a constant is
// saved into the design and the lab's edits, Find opens what it finds, a recording with the motors shaking finds the
// frequency and one press puts the notch there. TEST_SCREENSHOTS=prefix writes pictures.
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..'),server=http.createServer((req,res)=>{
 const file=path.resolve(root,'.'+decodeURIComponent(new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html')));
 if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
 fs.readFile(file,(e,b)=>{if(e){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',{'.js':'application/javascript','.css':'text/css','.html':'text/html','.wasm':'application/wasm'}[path.extname(file)]||'application/octet-stream');res.end(b);});
});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1700,height:1200}}),errors=[];
 page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});page.on('console',m=>{if(m.type()==='error'&&!/ERR_|404|Failed to load/.test(m.text())){errors.push(m.text());console.error(m.text());}});
 await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
 await page.goto(process.env.LIVE_URL||'http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
 await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
 const shot=async n=>{if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:`${process.env.TEST_SCREENSHOTS}-${n}.png`});};
 await page.evaluate(async()=>{if(!fleet.selected)fleetSelect(fleet.drones[0].id);setTerrain('open',1);const p=await fetch('/defaults/programs/flight-pi.json').then(r=>r.json()),C=JSON.parse(p.constants);C.levelZ=[0,0,1];C.levelX=[1,0,0];
  setSoftware({files:p.files,panel:p.panel,constants:JSON.stringify(C,null,2)+'\n'},'test');UI_PANELS.editor.select('tuning');UI_PANELS.readouts.select('control');if(!running){running=true;renderRun();}});
 await page.waitForFunction(()=>rtNow()?.tel&&document.querySelector('#paneTuning .rt-knob')&&document.querySelector('#progControls .rt-knob'));
 // every knob once, where its tag says; every constant once
 const where=await page.evaluate(()=>{const P=rtNow().C.panel,tab=Object.fromEntries(P.tags.map(t=>[t.name,t.tab])),of=s=>[...document.querySelectorAll(s+' [data-knob]')].map(n=>n.dataset.knob).sort().join();
  const want=t=>P.knobs.filter(k=>tab[k.tag]===t).map(k=>k.name).sort().join();
  return {tuning:of('#paneTuning')===want('tuning'),control:of('#progControls')===want('control'),lab:want('lab').split(',').length,consts:document.querySelectorAll('#paneTuning .tune-const').length,all:Object.keys(JSON.parse(softwareOf().project.constants)).length};});
 assert(where.tuning&&where.control&&where.lab===16,JSON.stringify(where));assert.strictEqual(where.consts,where.all);
 assert.strictEqual(await page.locator('#tabSw').count(),0);assert.strictEqual(await page.locator('#tabTuning').textContent(),'Tuning');
 assert.strictEqual(await page.locator('#paneTuning .sw-meter').count(),0,'Memory is the FC lab\'s');
 assert(await page.locator('#targetSec').isHidden()&&await page.locator('#allocSec').isHidden());
 await shot('start');if(process.env.TEST_SCREENSHOTS)console.log(await page.evaluate(()=>[...document.querySelectorAll('#appConsole [data-console-list] > *')].map(n=>n.className+' '+n.textContent.slice(0,200)).filter(t=>/error|warn/i.test(t)).slice(0,5)));
 const knob=n=>page.evaluate(n=>rtNow().knobs[n],n),slide=(n,v)=>page.locator(`[data-knob="${n}"]`).evaluate((c,v)=>{c.value=v;c.dispatchEvent(new Event('input',{bubbles:true}));},v);
 const flip=n=>page.locator(`#progControls [data-knob="${n}"]`).click(),phase=()=>page.evaluate(()=>{const R=rtNow();return R.pi.show[R.C.panel.pi.show.indexOf('phase')];});
 // fly it from the Control tab
 await page.locator('#rtRun').click();await flip('arm');await page.waitForFunction(()=>{const R=rtNow();return R.pi.show[0]===2;},null,{timeout:60000});
 await flip('fly');await page.waitForFunction(()=>rtNow().pi.show[0]===5,null,{timeout:60000});
 // a slider in flight: at once; Keep: the program starts there, and the flight goes on
 await slide('kp',1.05);assert(Math.abs(await knob('kp')-1.05)<1e-6);await page.locator('#tuneKeep').waitFor();assert.match(await page.locator('#tuneBar').innerText(),/1 setting changed/);
 const step=await page.evaluate(()=>rtNow().tel[0]);await page.locator('#tuneKeep').click();
 await page.waitForFunction(()=>/Kept/.test(document.getElementById('tuneBar')?.innerText||''));
 assert.strictEqual(await page.evaluate(()=>JSON.parse(softwareOf().project.panel).knobs.find(k=>k.name==='kp').value),1.05);
 await page.waitForTimeout(500);assert(await page.evaluate(s=>rtNow().tel[0]>s,step)&&await phase()===5,'Keep stopped the flight');assert.strictEqual(await page.locator('#tuneKeep').count(),0);
 await slide('holdP',6);await page.locator('#tuneBack').click();await page.waitForTimeout(300);assert.strictEqual(await knob('holdP'),4);assert.strictEqual(await page.locator('[data-knob="holdP"]').inputValue(),'4');
 // the motors shake the gyro: recorded, found, the notch put there
 const shaken=await page.evaluate(async()=>{   // (the simulated IMU has no such shaking: the lines as a shaking drone would send them)
  const R=rtNow();for(let first=0;first<2000;first+=50){const v=[];for(let i=0;i<50;i++){const t=(first+i)/1000;for(let k=0;k<3;k++)v.push((k+1)*0.12*Math.sin(2*Math.PI*183*t+k)+0.08*Math.sin(2*Math.PI*3*t)+0.01*Math.sin(2*Math.PI*(87+31*k)*t));}tuningSamples(R,{name:'gyro',rate:1000,first,values:v});}
  return true;});
 await page.locator('#tuneNotch').waitFor();assert.match(await page.locator('#tuneNotch').innerText(),/183 Hz/);await page.locator('#tuneVib').scrollIntoViewIfNeeded();await page.waitForTimeout(250);await shot('found');
 // (the notch that follows: on in flight from the recording, says where it is, the fixed one's slider rests; off again)
 await page.locator('#tuneFollow').click();await page.waitForFunction(()=>/The notch follows the motors: it is at \d+ Hz now/.test(document.getElementById('tuneVibSay').textContent)&&!document.getElementById('tuneFollow')&&!document.getElementById('tuneNotch'));
 assert.strictEqual(await knob('notchFollow'),1);assert(await page.locator('.rt-knob.is-idle [data-knob="notchHz"]').count()===1&&await phase()===5);await page.waitForTimeout(250);await shot('follow');
 assert.strictEqual(await page.evaluate(()=>rtNow().logs.filter(l=>/samples/.test(l.text)).length),0);
 await page.locator('[data-knob="notchFollow"]').click();await page.locator('#tuneNotch').waitFor();
 await page.locator('#tuneNotch').click();await page.waitForFunction(()=>/take it out/.test(document.getElementById('tuneVibSay').textContent));
 assert.strictEqual(await knob('notchHz'),183);assert.strictEqual(await page.locator('#tuneNotch').count(),0);
 const box=await page.locator('#tuneVib').boundingBox();await page.mouse.move(box.x+30+(box.width-38)*183/500,box.y+60);assert.match(await page.locator('#tuneVibAt').innerText(),/18\d Hz: \d+\.\d °\/s, \d+\.\d after the filters/);await page.waitForTimeout(250);await shot('notch');
 // the program's own recording, in the simulator: nothing shakes there
 await page.locator('[data-knob="recordGyro"]').click();await page.waitForFunction(()=>TUNE_UI.rec.n===2000&&/Nothing shakes it enough/.test(document.getElementById('tuneVibSay').textContent),null,{timeout:60000});
 assert.strictEqual(await page.evaluate(()=>rtNow().logs.filter(l=>/samples/.test(l.text)).length),0,'A recording was printed as log lines');
 await page.mouse.move(850,600);
 // Find, then a constant: typed, saved, in the design and the lab's edits; the simulator starts again with it
 await page.evaluate(()=>{const id=liftlabLab.selectedId(),p=softwareOf().project;localStorage.setItem(`fcide.ll.${id}.project`,JSON.stringify({files:p.files,panel:p.panel,constants:p.constants}));});
 await page.locator('#tuneFind').fill('descent near');await page.waitForTimeout(250);
 assert.deepStrictEqual(await page.locator('#paneTuning .sw-group:visible').evaluateAll(n=>n.map(x=>x.dataset.tag)),['Landing']);assert(await page.locator('#tuneC-landSlow').isVisible());await shot('find');
 await page.locator('#tuneC-landSlow').fill('0.25');await page.locator('#tuneSave').waitFor();await page.locator('#tuneSave').click();
 await page.waitForFunction(()=>JSON.parse(softwareOf().project.constants).landSlow===0.25);
 assert.strictEqual(await page.evaluate(()=>JSON.parse(JSON.parse(localStorage.getItem(`fcide.ll.${liftlabLab.selectedId()}.project`)).constants).landSlow),0.25);
 await page.waitForFunction(()=>rtNow()?.tel&&/Saved/.test(document.getElementById('tuneBar')?.textContent||'')&&document.querySelector('.tune-const:not(.is-changed) #tuneC-landSlow')?.value==='0.25');await page.waitForTimeout(500);
 assert.strictEqual(await knob('notchHz'),183,'Saving a constant put the sliders back');
 await page.locator('#tuneC-landSlow').fill('x'.slice(1));await page.waitForTimeout(250);assert.strictEqual(await page.locator('#tuneSave').count(),0);assert.strictEqual(await page.locator('#tuneC-landSlow').getAttribute('aria-invalid'),'true');
 await page.locator('#tuneFind').fill('');await page.waitForTimeout(250);assert(await page.locator('#tuneC-landSlow').isHidden(),'Find left its groups open');
 // the section menu opens a closed group
 await page.locator('#airframe .section-jump > summary').click();await page.locator('#airframe .section-links a').filter({hasText:'Safety'}).click();await page.waitForTimeout(500);assert(await page.locator('#tuneC-crashTilt').isVisible());await shot('safety');
 // the FC lab: the meters, and its panel by tag
 await page.locator('#viewLab').click();const lab=page.frameLocator('#fcLabOverlay iframe');await lab.locator('#usage .sw-meter').first().waitFor();assert.strictEqual(await lab.locator('#usage .sw-meter').count(),6);
 await page.waitForFunction(()=>LAB.frame.contentDocument.querySelectorAll('#knobs .ide-tag').length>8);assert(await lab.locator('#usageCard').evaluate(n=>{const b=n.getBoundingClientRect();return b.top>=0&&b.bottom<innerHeight;}),'Usage is not in sight');await shot('lab');await page.locator('#viewSim').click();
 // a program without tags (the flight program as it was before them, or one of one's own): grouped by LiftLab's tags for the same names
 const tabs=()=>page.evaluate(()=>['#paneTuning','#progControls'].map(s=>Object.fromEntries([...document.querySelectorAll(s+' .sw-group')].map(g=>[g.dataset.tag,[...g.querySelectorAll('[data-knob]')].map(n=>n.dataset.knob).join()]))));
 const tagged=await tabs();
 await page.evaluate(()=>{const p=softwareOf().project,q=JSON.parse(p.panel);delete q.tags;for(const k of q.knobs){delete k.tag;delete k.filter;}setSoftware({...p,panel:JSON.stringify(q)},'test');});
 await page.waitForFunction(()=>rtNow()?.C.panel.tags.length===0&&document.getElementById('tuneOlder')?.offsetHeight>0&&document.querySelector('#paneTuning [data-tag="Level"]')&&document.querySelector('#progControls [data-tag="Flight"]'));
 assert.deepStrictEqual(await tabs(),tagged);
 // no program at all
 await page.evaluate(()=>setSoftware(null,'test'));await page.waitForTimeout(500);await page.waitForFunction(()=>/no flight program/.test(document.getElementById('paneTuning').innerText)&&!document.querySelector('#progControls [data-knob]'));
 assert(await page.locator('#targetSec').isVisible());
 for(const theme of ['dark']){await page.evaluate(async t=>{document.documentElement.dataset.theme=t;const p=await fetch('/defaults/programs/flight-pi.json').then(r=>r.json());setSoftware({files:p.files,panel:p.panel,constants:p.constants},'test');},theme);await page.waitForFunction(()=>document.querySelector('#paneTuning .rt-knob'));await page.locator('#tuneVib').scrollIntoViewIfNeeded();await page.waitForTimeout(400);await shot(theme);}
 await page.setViewportSize({width:390,height:844});await page.waitForTimeout(400);assert(await page.evaluate(()=>document.documentElement.scrollWidth<=390),'It is wider than a phone');await page.locator('#paneTuning [data-tag="Filters"]').scrollIntoViewIfNeeded();await shot('phone');
 assert.deepStrictEqual(errors,[]);console.log('tuning tab: ok');
}finally{await browser?.close();server.close();}})().catch(e=>{console.error(e);process.exit(1);});
