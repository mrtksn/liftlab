#!/usr/bin/env node
'use strict';
// The Ground tab: the real drone's card, telemetry instruments, and the links: which are on, in which order, what they
// carry and their settings, per drone, saved with it, and what each end is told.
const assert=require('assert');
const {serve,launch}=require('./browser.cjs'),server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1700,height:1100}}),errors=[];
 await page.emulateMedia({reducedMotion:'reduce'});page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
 if(process.env.THREE_PATH)await page.route(/three\.min\.js/,r=>r.fulfill({path:process.env.THREE_PATH,contentType:'application/javascript'}));
 await page.goto(process.env.LIVE_URL||'http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
 await page.evaluate(()=>{running=false;setTerrain('open',1);UI_PANELS.select('gs');renderGs(true);});
 const pick=async(selector,value)=>{await page.locator(selector).dispatchEvent('pointerdown');await page.locator(selector).selectOption(String(value));};
 assert.deepStrictEqual(await page.locator('#paneGs > .sec > h2').evaluateAll(nodes=>nodes.map(n=>{const c=n.cloneNode(true);c.querySelectorAll('.srcs,.src-tag').forEach(e=>e.remove());return c.textContent;})),['Hardware connection','Telemetry','Links']);
 assert.strictEqual(await page.locator('#gsTelemetrySec canvas').count(),6);   // (the airframe, the attitude, the height tape, the place from above and from the side, the camera)
 assert(!(await page.locator('#gsTelemetrySec h3').allTextContents()).some(name=>name==='Battery'||name.startsWith('Motors')));
 assert.strictEqual(await page.locator('#gsTelemetrySec .gs-instruments > .gs-instrument:first-child #fvAirframe').count(),1,'the airframe is the first instrument');
 const attitude = await page.evaluate(() => {
  const gauge = GS_UI.w.horizon, cv = gauge.el.querySelector('canvas');
  const ctx = cv.getContext('2d'), scale = cv.width / cv.clientWidth;
  const colour = (x, y) => ctx.getImageData(cv.width / 2 + x * scale, cv.height / 2 + y * scale, 1, 1).data.join(',');
  const set = (roll, pitch, yaw = 0) => {
   gauge.set({ roll: roll * D2R, pitch: pitch * D2R, yaw: yaw * D2R }, 1);
   gauge.age(1);
  };
  const label = () => cv.getAttribute('aria-label').replace(/\. Target: .*/, '');   // (the target beside it: test_drone_follow.cjs)
  set(0, 0);
  const sky = colour(50, -25), ground = colour(50, 25), level = label();   // (inside the round ball: 50 px out)
  set(-13, -3, -3);
  const left = label(), leftHorizon = colour(-50, 0) === ground && colour(50, 0) === sky;
  set(13, 3, 3);
  const right = label(), rightHorizon = colour(-50, 0) === sky && colour(50, 0) === ground;
  set(0, -10);
  const noseUp = colour(50, 0) === sky;
  set(0, 10);
  const noseDown = colour(50, 0) === ground;
  gauge.age(7);
  const stale = label();
  gauge.set(null, null); renderGs(true);
  return { level, left, right, distinctColours: sky !== ground, leftHorizon, rightHorizon, noseUp, noseDown, stale };
 });
 assert.deepStrictEqual(attitude, {
  level: 'Wings level. Nose level. Heading 000°',
  left: 'Bank left 13°. Nose up 3°. Heading 003°',
  right: 'Bank right 13°. Nose down 3°. Heading 357°',
  distinctColours: true, leftHorizon: true, rightHorizon: true, noseUp: true, noseDown: true, stale: 'No attitude',
 });
 console.log('Attitude bank labels, horizon direction, pitch and staleness passed');
 // The links: one row a kind, Wi-Fi first and alone
 const kinds=await page.evaluate(()=>Object.keys(LINK_KINDS)),rows=()=>page.locator('#gsLinks [data-link]').evaluateAll(ns=>ns.map(n=>n.dataset.link));
 assert.deepStrictEqual((await rows()).sort(),kinds.slice().sort());assert.strictEqual((await rows())[0],'wifi');
 assert.strictEqual(await page.locator('#gsLinkPhrase').count(),0,'a phrase with only Wi-Fi on');
 const text=end=>page.evaluate(e=>linksText(e),end),owner=await page.evaluate(()=>{const a=fleet.selected;fleetCreate('quadx');fleetSelect(a.id);UI_PANELS.select('gs');renderGs(true);return a.id;});
 // Every link turns on, is told to both ends with what it needs, and off again
 for(const k of kinds.filter(k=>k!=='wifi')){
  await page.locator('#gsLink-'+k).check();assert(await page.locator('#gsLinkPhrase').isVisible());
  const both=[await text('port'),await text('ground')];for(const t of both)assert(new RegExp('link='+k+',\\S').test(t)&&/^bind=/.test(t),t);
  await page.locator('#gsLink-'+k).uncheck();assert(!(await text('port')).includes('link='+k));
 }
 await page.locator('#gsLink-elrs').check();await page.locator('#gsLink-mqtt').check();
 await pick('#gsLink-elrs-hz','2');assert.strictEqual(await page.evaluate(()=>groundLinks().find(l=>l.kind==='elrs').hz),2);
 await page.locator('#gsLink-elrs-files').check();assert(await page.evaluate(()=>groundLinks().find(l=>l.kind==='elrs').files));
 await page.locator('#gsLink-mqtt-broker').fill('not a broker');await page.locator('#gsLink-mqtt-broker').press('Enter');
 assert.strictEqual(await page.locator('#gsLink-mqtt-broker').getAttribute('aria-invalid'),'true');assert(!(await text('port')).includes('not a broker'));
 await page.locator('#gsLink-mqtt-broker').fill('10.0.0.5:1883/attic');await page.locator('#gsLink-mqtt-broker').press('Enter');assert((await text('port')).includes('link=mqtt,10.0.0.5:1883/attic'));
 // First in the list is first in the text: what is used first
 while((await rows())[0]!=='elrs'){const n=(await rows()).indexOf('elrs');await page.locator('#gsLink-elrs-up').click();assert.strictEqual((await rows()).indexOf('elrs'),n-1);}
 assert(/^bind=.*\nlink=elrs/.test(await text('ground')),await text('ground'));assert(await page.locator('#gsLink-elrs-up').isDisabled());
 await page.locator('#gsLinkPhrase').fill('ground cards');await page.locator('#gsLinkPhrase').press('Enter');assert((await text('port')).startsWith('bind=ground cards\n'));
 // The other drone has its own, and both are kept
 const mine=await page.evaluate(()=>JSON.stringify(groundLinks()));
 await page.evaluate(()=>{fleetSelect(fleet.drones.find(d=>d!==fleet.selected).id);UI_PANELS.select('gs');renderGs(true);});assert.strictEqual((await rows())[0],'wifi');assert(!await page.locator('#gsLink-elrs').isChecked());
 await page.evaluate(id=>{fleetSelect(id);fleetSave();},owner);await page.reload({waitUntil:'networkidle'});await page.waitForFunction(()=>fleet.ready&&brt.ready);
 assert.strictEqual(await page.evaluate(()=>{running=false;UI_PANELS.select('gs');renderGs(true);return JSON.stringify(groundLinks());}),mine,'the links after a reload');
 // What the link says about itself, from the bridge: in use, standing by, slow
 const says=await page.evaluate(()=>{
  const WS=window.WebSocket;window.WebSocket=class{constructor(){window.SENT=[];}send(b){SENT.push(b);}close(){this.onclose?.();}};
  try{dlConnect('ws://test.invalid');DL.ws.onopen();}finally{window.WebSocket=WS;}
  const told=SENT.filter(x=>typeof x==='string').map(x=>JSON.parse(x)).find(x=>x.links);
  DL.ws.onmessage({data:JSON.stringify({links:{use:'elrs',links:[{kind:'elrs',up:1,lq:97,ms:60,bps:450},{kind:'wifi',up:0,lq:0,ms:0,bps:0,why:'no answer'},{kind:'mqtt',up:1,lq:100,ms:20,bps:0}]}})});renderGs(true);
  const out={told:told?.links,wait:dlTakes(9000),fast:(DL.links.use='mqtt',dlTakes(9000)),say:Object.fromEntries([...document.querySelectorAll('#gsLinks [data-state]')].map(n=>[n.dataset.state,n.textContent]))};DL.ws.close();return out;});
 assert(/link=elrs/.test(says.told)&&says.wait>20&&says.fast===0,JSON.stringify(says));assert(says.say.elrs&&says.say.mqtt&&says.say.elrs!==says.say.mqtt,JSON.stringify(says.say));
 console.log('Links: every kind on and off, order, settings, broker, phrase, per drone, reload, states: '+JSON.stringify(says.say));
 for(const width of [1700,390])for(const theme of ['light','dark']){
  await page.setViewportSize({width,height:1100});await page.evaluate(t=>{document.documentElement.dataset.theme=t;},theme);await page.evaluate(()=>renderGs(true));
  await page.waitForTimeout(300);assert.deepStrictEqual(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1?[]:[...document.querySelectorAll('body *')].filter(e=>e.getBoundingClientRect().right>innerWidth+1).slice(0,6).map(e=>e.tagName+'#'+e.id+'.'+e.className+' '+Math.round(e.getBoundingClientRect().right))).then(a=>a.join(' | ')),'',"overflow at "+width);
  await page.locator('#gsTelemetrySec').scrollIntoViewIfNeeded();
  if(process.env.TEST_SCREENSHOTS)await page.screenshot({path:process.env.TEST_SCREENSHOTS+'-'+width+'-'+theme+'.png',fullPage:true});
 }
 assert.deepStrictEqual(errors,[]);console.log('Desktop/phone light/dark layouts, no page errors passed');
}finally{if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
