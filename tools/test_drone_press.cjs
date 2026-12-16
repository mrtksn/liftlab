#!/usr/bin/env node
'use strict';
// Controls that must be answered, on the page: Take off pressed while the simulated drone still arms gets a cross and why
// on its row and its card button, and goes back off; pressed once armed, a ring and then a tick; a button too; the same
// in the FC lab, whose own switch goes back off with it.   node tools/test_drone_press.cjs [FOLDER for pictures]
const assert=require('assert');
const {serve,launch}=require('./browser.cjs');
const server=serve(),pics=process.argv[2];
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await launch({args:['--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>errors.push(e.stack));await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
  await page.evaluate(async()=>{const p=await (await fetch('/defaults/programs/flight-pi.json')).json();const c=JSON.parse(p.constants);c.levelX=[1,0,0];c.levelZ=[0,0,1];setSoftware({files:p.files,panel:p.panel,constants:JSON.stringify(c)},'test');});
  await page.waitForFunction(()=>brt.ready&&brt.rt?.C.panel.knobs.some(k=>k.ack));
  await page.evaluate(()=>{if(!running){running=true;renderRun?.();}runtimeCtl('run');});
  await page.waitForFunction(()=>runtimeState()[0]==='Running');
  const see=()=>page.evaluate(()=>{const row=n=>document.querySelector(`#progControls [data-knob="${n}"]`)?.closest('.rt-knob'),r=row('fly');return{ack:r?.dataset.ack||'',why:r?.querySelector('.ack-why:not([hidden])')?.textContent||'',on:r?.querySelector('.rt-switch')?.getAttribute('aria-pressed'),phase:brt.rt.pi.show[0],logs:brt.rt.logs.slice(-3).map(l=>l.text),card:[...document.querySelectorAll('#cardBtns .btn[data-ack]')].map(b=>b.textContent+':'+b.dataset.ack),banner:document.getElementById('liftoff').hidden?'':document.getElementById('liftoff').textContent.trim().replace(/\s+/g,' ')};});
  // every control that must be answered is, in each state of the flight program: done, or refused with a reason
  const all=async(state,skip)=>{const r=await page.evaluate(async skip=>{const out={},R=brt.rt;for(const k of R.C.panel.knobs.filter(k=>k.ack&&!skip.includes(k.name))){const was=R.knobs[k.name];if(k.kind==='button')runtimeKnob(k.name,1);else runtimeKnob(k.name,was?0:1);
      let s=null;for(let i=0;i<400;i++){await new Promise(r=>setTimeout(r,50));s=pressState(k.name);if(s&&s.s!=='wait')break;}out[k.name]=s?s.s+(s.why?': '+s.why:''):'nothing';
      if(k.kind!=='button'&&(R.knobs[k.name]!==was)){runtimeKnob(k.name,was);for(let i=0;i<200;i++){await new Promise(r=>setTimeout(r,50));s=pressState(k.name);if(s&&s.s!=='wait')break;}}}return out;},skip);
    assert(Object.values(r).every(v=>v==='ok'||/^no: (?!no answer|it didn)/.test(v)),state+': '+JSON.stringify(r,null,1));console.log('ok   every one answered, '+state+': '+Object.entries(r).map(([k,v])=>k+' '+v).join(' | '));
    await page.evaluate(()=>{PRESS.state={};ARM.note=null;});await page.waitForTimeout(300);};
  const shot=async n=>{if(pics)await page.screenshot({path:`${pics}/${n}.png`});};
  await page.evaluate(()=>{UI_PANELS.select('control');});await page.waitForSelector('#progControls [data-knob="fly"]');
  await all('disarmed',['arm']);
  await page.evaluate(()=>{brt.rt.knobs.sequential=1;});await page.click('#progControls [data-knob="arm"]');
  await page.waitForFunction(()=>brt.rt.pi.show[0]===1);await page.waitForTimeout(200);
  await page.click('#progControls [data-knob="fly"]');
  await page.waitForFunction(()=>document.querySelector('#progControls [data-knob="fly"]').closest('.rt-knob').dataset.ack==='no');const a=await see();await shot('refused');
  assert(/still arming/.test(a.why)&&a.on==='false'&&/still arming/.test(a.banner),'refused while arming: '+JSON.stringify(a));console.log('ok   Take off while arming: a cross, why, the switch back off, the banner');
  await page.waitForFunction(()=>brt.rt.pi.show[0]===2,{timeout:60000});
  await all('armed, idling',['arm','fly']);
  await page.click('#progControls [data-knob="fly"]');await page.waitForFunction(()=>document.querySelector('#progControls [data-knob="fly"]').closest('.rt-knob').dataset.ack==='ok',{timeout:15000});const b=await see();await shot('taken');
  assert(b.phase>=3&&b.on==='true'&&!b.why,'taken: '+JSON.stringify(b));console.log('ok   once armed: a tick, and it lifts off');
  await page.waitForFunction(()=>brt.rt.pi.show[0]===5,{timeout:90000});
  await all('flying',['arm','fly']);
  await page.click('#progControls [data-knob="holdPosition"]');await page.waitForFunction(()=>document.querySelector('#progControls [data-knob="holdPosition"]').closest('.rt-knob').dataset.ack==='ok',{timeout:15000});console.log('ok   Hold position: a tick');
  // the FC lab: one press there is one press, its state on its row
  await page.click('#viewLab');await page.waitForFunction(()=>LAB.frame?.contentWindow?.fcIde&&LAB.frame.contentDocument.querySelector('[data-knob-row="holdPosition"] .rt-press'));await page.waitForTimeout(600);
  assert.strictEqual(await page.evaluate(()=>brt.rt.pi.show[0]),5,'it flies on as the FC lab opens');console.log('ok   opening the FC lab leaves it flying');
  const held=()=>page.evaluate(()=>brt.rt.logs.filter(l=>/position hold (on|off)$/.test(l.text)).map(l=>l.step+' '+l.text)),h0=await held();
  await page.evaluate(()=>LAB.frame.contentDocument.querySelector('[data-knob-row="holdPosition"] .rt-press').click());
  await page.waitForFunction(()=>LAB.frame.contentDocument.querySelector('[data-knob-row="holdPosition"]').dataset.ack==='ok',{timeout:15000});await shot('lab');await page.waitForTimeout(500);
  const h1=(await held()).filter(x=>!h0.includes(x));assert.strictEqual(h1.length,1,'one press in the FC lab is one press to the program: '+JSON.stringify([h0,h1,await page.evaluate(()=>brt.rt.logs.slice(-6).map(l=>l.text))]));console.log('ok   the FC lab: a tick, and one press is one');
  // refused there: its own switch goes back off and stays off
  const no=()=>page.evaluate(()=>brt.rt.logs.filter(l=>/manual refused/.test(l.text)).map(l=>l.step)),no0=await no();
  await page.evaluate(()=>LAB.frame.contentDocument.querySelector('[data-knob-row="manual"] .rt-switch').click());
  await page.waitForFunction(()=>LAB.frame.contentDocument.querySelector('[data-knob-row="manual"]').dataset.ack==='no',{timeout:15000});await page.waitForTimeout(800);await shot('lab-refused');
  const m=await page.evaluate(()=>({here:brt.rt.knobs.manual,lab:LAB.frame.contentDocument.querySelector('[data-knob-row="manual"] .rt-switch').getAttribute('aria-pressed')}));m.n=(await no()).filter(x=>!no0.includes(x)).length;
  assert.deepStrictEqual(m,{here:0,lab:'false',n:1},'refused in the FC lab: '+JSON.stringify(m));console.log('ok   refused in the FC lab: its switch back off, once');
  assert.deepStrictEqual(errors,[]);
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
