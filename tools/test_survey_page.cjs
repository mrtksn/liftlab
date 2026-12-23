#!/usr/bin/env node
'use strict';
// Room Survey's page in LiftLab's window, with a real survey server (survey/server.py, from .venv) on two made-up walks
// (survey/test_rooms.py): it waits for the server, Rooms, a room's next step and results, Esc one level at a time, a
// map made in LiftLab, rename, trash and Undo, and Record without a camera.
const assert=require('assert'),fs=require('fs'),net=require('net'),os=require('os'),path=require('path');
const {spawn,execFileSync}=require('child_process');
const {root,serve,launch}=require('./browser.cjs');
const python=[path.join(root,'.venv/bin/python'),'python3'].find(p=>p==='python3'||fs.existsSync(p)),survey=path.join(root,'survey');
const HALL='20261121-090000-aaaaa',KITCHEN='20261122-100049-bbbbb';

(async()=>{
  const tmp=fs.mkdtempSync(path.join(os.tmpdir(),'survey-page-')),rooms=path.join(tmp,'rooms'),bin=path.join(tmp,'bin');
  fs.mkdirSync(rooms);fs.mkdirSync(bin);
  // No camera: ssh answers as it does when the drone is off, and nothing leaves this computer.
  fs.writeFileSync(path.join(bin,'ssh'),'#!/bin/sh\necho "ssh: connect to host drone.local port 22: Host is down" >&2\nexit 255\n',{mode:0o755});
  execFileSync(python,['-B','-c',`import sys, test_rooms as t
t.make_walk(sys.argv[1], "${HALL}", units="relative")
t.write_surfaces(t.make_walk(sys.argv[1], "${KITCHEN}", units="m", gravity_aligned=True))`,rooms],{cwd:survey});
  const port=await new Promise(done=>{const s=net.createServer().listen(0,'127.0.0.1',()=>{const {port}=s.address();s.close(()=>done(port));});});
  const site=serve();await new Promise(done=>site.listen(0,'127.0.0.1',done));
  let browser,server;
  try{
    browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
    const page=await (await browser.newContext({viewport:{width:1440,height:900}})).newPage(),errors=[];
    page.setDefaultTimeout(12000);
    page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});
    await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
    await page.addInitScript(at=>localStorage.setItem('liftlab.survey.companion',at),'http://127.0.0.1:'+port);
    await page.goto('http://127.0.0.1:'+site.address().port,{waitUntil:'load'});
    await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&objectLibrary.ready&&maps.ready);

    // One bar, and without its server the page says how to start it, then carries on by itself.
    await page.evaluate(()=>openRoomSurvey());
    await page.waitForSelector('#surveyDlg[data-ready]');
    const frame=await (await page.$('#surveyFrame')).contentFrame();
    assert(!await page.isVisible('#surveyClose')&&await frame.isVisible('#barClose'),'one bar');
    await frame.getByText('Room Survey.command').first().waitFor();
    server=spawn(python,['-B','server.py','--port',port,'--output',rooms],{cwd:survey,env:{...process.env,PATH:bin+':'+process.env.PATH},stdio:'ignore'});
    await frame.waitForSelector('.room-open');

    // Rooms: newest first, each with its photo and next step.
    const cards=await frame.$$eval('#roomCards > *',list=>list.map(c=>c.innerText.replace(/[\s⋯]+/g,' ').trim()));
    assert.strictEqual(cards.length,2);
    assert(/^22 Nov, 10:00 0:01, 75% mapped Next: create its LiftLab map/.test(cards[0]),cards[0]);
    assert(/^21 Nov, 09:00 .*Next: (build surfaces|surfaces: needs the depth model)$/.test(cards[1]),cards[1]);   // (as this computer has the model or not)
    await frame.waitForFunction(()=>[...document.querySelectorAll('.room-open img')].every(i=>i.complete&&i.naturalWidth));

    // Rename, from its menu.
    const menu=async(at,label)=>{await frame.locator('#roomCards > *').nth(at).locator('[aria-haspopup]').click();await frame.locator('.ui-menu-item',{hasText:label}).click();};
    await menu(0,'Rename');
    await page.keyboard.press('ControlOrMeta+A');await page.keyboard.type('Küche');await page.keyboard.press('Enter');
    await frame.waitForFunction(()=>document.querySelector('.room-open').innerText.includes('Küche'));

    // Trash, and Undo.
    await menu(1,'Move to trash');
    await frame.waitForFunction(()=>document.querySelectorAll('.room-open').length===1);
    assert(!fs.existsSync(path.join(rooms,HALL)));
    await frame.locator('#toast button').click();
    await frame.waitForFunction(()=>document.querySelectorAll('.room-open').length===2);
    assert(fs.existsSync(path.join(rooms,HALL,'survey.json')));

    // A room without surfaces: they are next, also without a size or a level; what they need is said, not skipped.
    const at=()=>frame.evaluate(()=>location.hash),esc=async want=>{await page.keyboard.press('Escape');await frame.waitForFunction(h=>location.hash===h,want);};
    await frame.locator('.room-open').nth(1).click();
    await frame.locator('#nextStep',{hasText:'Build surfaces'}).waitFor();
    if(/needs the depth model/.test(cards[1])){
      await frame.locator('#nextStep',{hasText:'survey/requirements.txt'}).waitFor();
      assert.strictEqual(await frame.locator('#nextStep button').count(),0);
      await frame.locator('#resultList',{hasText:'Needs the depth model'}).waitFor();
    }
    assert.strictEqual(await frame.locator('#fixSize').innerText().then(t=>/Not set/.test(t)),true);
    await esc('#rooms');

    // The other has everything: from its pipeline, Esc goes back one level at a time.
    await frame.locator('.room-open').first().click();
    await frame.locator('#nextStep',{hasText:'Create its LiftLab map'}).waitFor();
    await frame.waitForFunction(()=>scene.layers.some(l=>l.solid?.closed));
    await frame.getByText("How it's made").first().click();
    await frame.waitForSelector('.node-card');
    assert.strictEqual(await at(),`#room=${KITCHEN}/pipeline`);
    await frame.click('#barSetup');await page.keyboard.press('Escape');
    await frame.waitForFunction(()=>!document.querySelector('dialog[open]'));
    assert.strictEqual(await at(),`#room=${KITCHEN}/pipeline`,'Esc closes Setup first');
    await esc(`#room=${KITCHEN}`);

    // Its LiftLab map: the import opens in LiftLab; the room is done once the map is there, not before.
    await frame.locator('#nextStep button').click();
    await page.waitForFunction(()=>!surveyDlg.open&&partImport.active&&partImport.draft&&!partImport.busy);
    assert.strictEqual(await page.evaluate(()=>partImport.draft.name),'Küche');
    await frame.waitForFunction(()=>/Create its LiftLab map/.test(document.getElementById('nextStep').innerText));
    await page.click('#objectImportSave');
    await page.waitForFunction(()=>maps.current&&!maps.busy&&worldObjects.list[0]?.collision==='mesh');
    await page.evaluate(()=>openRoomSurvey());
    await frame.locator('#nextStep',{hasText:'Its LiftLab map is made'}).waitFor();
    assert(JSON.parse(fs.readFileSync(path.join(rooms,KITCHEN,'walk.json'))).world);

    // Record without a camera: it says why, keeps trying, and can't start.
    await esc('#rooms');
    await frame.click('#newSurvey');
    await frame.locator('#cameraWait',{hasText:'Host is down. Trying again by itself.'}).waitFor();
    assert(await frame.isDisabled('#record'));
    await esc('#rooms');

    // Esc on the first screen closes the window, also with the Map editor open behind it.
    assert(await page.evaluate(()=>worldEditOn()));
    await page.keyboard.press('Escape');
    await page.waitForFunction(()=>!surveyDlg.open);
    assert(await page.evaluate(()=>worldEditOn()),'Esc stayed in the window');
    // LiftLab can open a part of Setup.
    await page.evaluate(()=>openRoomSurvey({setup:'camera'}));
    await frame.waitForSelector('#setup[open] #setup-camera[open]');
    assert.deepStrictEqual(errors,[]);
    console.log('Room Survey in LiftLab: the server screen, Rooms, a room, Esc, its LiftLab map, rename, trash and Record passed');
  }catch(e){console.error(e);process.exitCode=1;}
  finally{await browser?.close();server?.kill();site.close();fs.rmSync(tmp,{recursive:true,force:true});}
})();
