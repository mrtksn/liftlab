#!/usr/bin/env node
'use strict';
// Beside each knob (program-tuning.js knobKeepMark): Saved while it stands where the program starts it, Save when moved;
// Save makes that one knob's place where the design's program starts it (after a reload too). Switches that start off
// every time (Arm, Take off), the sticks, the motor test, buttons and a manual throttle (keep false) have none.
const assert=require('assert');
const {serve,launch}=require('./browser.cjs');
const server=serve();
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage({viewport:{width:1600,height:1000}}),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
  page.on('dialog',d=>{errors.push('a dialog: '+d.message());d.dismiss();});
  const ready=()=>page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready&&runtimeOn());
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});await ready();
  const go=(fn,a)=>page.evaluate(fn,a);
  // The design's own flight program, and the Control tab
  await go(async()=>{const p=await fetch('/defaults/programs/flight-pi.json').then(r=>r.json());setSoftware({files:p.files,panel:p.panel,constants:p.constants},'test');UI_PANELS.readouts.select('control');});
  await ready();
  const start=n=>go(n=>JSON.parse(softwareOf().project.panel).knobs.find(k=>k.name===n).value,n);
  const state=(root,n)=>page.locator(`${root} [data-keep="${n}"]`).getAttribute('data-state');
  const slider=page.locator('#progControls input[type=range][data-knob="moveTime"]');await slider.waitFor();
  const mark=page.locator('#progControls [data-keep="moveTime"]'),v0=await start('moveTime');
  await page.waitForTimeout(400);assert.strictEqual(await state('#progControls','moveTime'),'saved');
  // Which knobs carry one: the settings, and the switches that keep; never Arm, Take off, the sticks, the manual throttle (keep false), a button
  const has=await go(()=>Object.fromEntries([...document.querySelectorAll('#progControls .rt-knob')].map(r=>[r.querySelector('[data-knob]').dataset.knob,!!r.querySelector('button[data-keep]')])));
  for(const n of ['moveTime','turnDeg','fwdSpeed','sequential'])assert(has[n],n+' has no indicator');
  for(const n of ['arm','fly','manual','throttle','roll','climb','testThrottle','turn','stop'])assert(!has[n],n+' has an indicator');
  // Moved: changed, Save offered, its row marked; back where it starts: saved again
  const move=async f=>{await slider.evaluate((n,f)=>{n.value=+n.min+(n.max-n.min)*f;n.dispatchEvent(new Event('input',{bubbles:true}));},f);return +await slider.inputValue();};
  let v=await move(.75);assert.notStrictEqual(v,v0);
  await page.waitForFunction(()=>document.querySelector('#progControls [data-keep="moveTime"]').dataset.state==='changed');
  assert.strictEqual(await mark.innerText(),'Save');assert(!await mark.isDisabled());
  assert(await page.locator('#progControls .rt-knob.is-changed [data-knob="moveTime"]').count(),'the moved row isn\'t marked');
  assert.strictEqual(await state('#progControls','turnDeg'),'saved','another slider counts as changed');
  await go(v=>runtimeKnob('moveTime',v),v0);
  await page.waitForFunction(()=>document.querySelector('#progControls [data-keep="moveTime"]').dataset.state==='saved');
  // Save: the design's program starts there, only that one; the simulator flies on with it
  v=await move(.25);await go(()=>runtimeKnob('fwdSpeed',0.6));
  await page.waitForFunction(()=>document.querySelector('#progControls [data-keep="fwdSpeed"]').dataset.state==='changed');
  const f0=await start('fwdSpeed');
  await mark.click();
  await page.waitForFunction(()=>document.querySelector('#progControls [data-keep="moveTime"]').dataset.state==='saved');
  assert(Math.abs(await start('moveTime')-v)<1e-9,'not saved in the design');
  assert.strictEqual(await start('fwdSpeed'),f0,'Save saved another knob too');
  assert.strictEqual(await state('#progControls','fwdSpeed'),'changed');
  assert.strictEqual(await go(()=>rtNow().knobs.moveTime),v);
  // A switch that keeps (it starts on): off, Save, saved off
  await go(()=>runtimeKnob('sequential',0));await page.waitForFunction(()=>document.querySelector('#progControls [data-keep="sequential"]').dataset.state==='changed');
  await page.locator('#progControls [data-keep="sequential"]').click();
  await page.waitForFunction(()=>document.querySelector('#progControls [data-keep="sequential"]').dataset.state==='saved');
  assert.strictEqual(await start('sequential'),0);
  // and after a reload
  await page.reload({waitUntil:'networkidle'});await ready();await go(()=>UI_PANELS.readouts.select('control'));
  await slider.waitFor();assert.strictEqual(+await slider.inputValue(),v,'not saved after a reload');
  await page.waitForTimeout(400);assert.strictEqual(await state('#progControls','moveTime'),'saved');
  // The Tuning tab has the same, beside each of its knobs
  await go(()=>UI_PANELS.editor.select('tuning'));const ts=page.locator('#paneTuning .rt-knob input[type=range]').first();await ts.waitFor();
  const tn=await ts.getAttribute('data-knob');await ts.evaluate(n=>{n.value=+n.min+(n.max-n.min)*.6;n.dispatchEvent(new Event('input',{bubbles:true}));});
  const tv=+await ts.inputValue();
  await page.waitForFunction(n=>document.querySelector(`#paneTuning [data-keep="${n}"]`).dataset.state==='changed',tn);
  await page.locator(`#paneTuning [data-keep="${tn}"]`).click();
  await page.waitForFunction(n=>document.querySelector(`#paneTuning [data-keep="${n}"]`).dataset.state==='saved',tn);
  assert(Math.abs(await start(tn)-tv)<1e-9,'Tuning\'s Save didn\'t save');
  assert.deepStrictEqual(errors,[]);
  console.log('Saved or Save beside each knob: settings only, one at a time, in the design and after a reload, in Control and Tuning: passed');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
