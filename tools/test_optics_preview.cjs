#!/usr/bin/env node
'use strict';
// Range and camera guides in Computers and Airframe.
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..'),server=http.createServer((req,res)=>{
 const file=path.resolve(root,'.'+decodeURIComponent(new URL(req.url,'http://localhost').pathname.replace(/^\/$/,'/index.html')));
 if(!file.startsWith(root+path.sep)){res.writeHead(403).end();return;}
 fs.readFile(file,(e,b)=>{if(e){res.writeHead(404).end();return;}res.setHeader('Cache-Control','no-store');res.setHeader('Content-Type',file.endsWith('.js')?'application/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':'application/octet-stream');res.end(b);});
});
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 const page=await browser.newPage({viewport:{width:1700,height:1100}}),errors=[];
 await page.emulateMedia({reducedMotion:'reduce'});page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());
 await page.goto(process.env.LIVE_URL||'http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
 await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&brt.ready);
 await page.evaluate(()=>{if(!fleet.selected)fleetSelect(fleet.drones[0].id);running=false;setTerrain('open',1);UI_PANELS.editor.select('form');});
 const ids=await page.evaluate(()=>{
   const tof=mkSensor('tof','ToF preview',.18,0,.08), flow=mkSensor('flow','Flow preview',-.16,0,.07,{mount:[180,0,0]});
   const camera=mkMass('Video',.14,.1,.06,{size:[.03,.03,.02],camera:{fov:90,w:800,h:400,pan:15,tilt:10}});
   cfg.comps.push(tof,flow,camera);structural();compFocus(null);
   return [tof.id,flow.id,camera.id];
 });
 await page.waitForFunction(id=>bench.ex===1&&!bench.zoom&&bench.items.has('part:'+id),ids[0]);
 const point=await page.evaluate(id=>{
   camera.updateMatrixWorld();
   const q=pickGroups.get(id).getWorldPosition(new THREE.Vector3()).project(camera),r=renderer.domElement.getBoundingClientRect();
   return [r.left+(q.x+1)*r.width/2,r.top+(1-q.y)*r.height/2];
 },ids[0]);
 await page.mouse.move(...point);
 await page.waitForFunction(()=>opticsPreview.key==='range'&&bench.hoverBox.visible,null,{timeout:5000});
 const bounds=await page.evaluate(()=>bench.hoverBox.box.getSize(new THREE.Vector3()).toArray());
 [.02,.013,.00665].forEach((n,i)=>assert(Math.abs(bounds[i]-n)<1e-6,'ToF outline '+bounds));
 await page.mouse.move(2,2);
 await page.waitForFunction(()=>!opticsPreview.group);
 const select=async(kind,id)=>page.evaluate(([kind,id])=>compFocus({kind,id}),[kind,id]);
 await select('device',ids[0]);
 await page.waitForFunction(()=>opticsPreview.group?.children[2]?.visible);
 assert(await page.evaluate(()=>Math.abs(opticsPreview.group.position.z+opticsPreview.group.children[2].position.z)<1e-6));
 if(process.env.OPTICS_SHOTS){await page.waitForTimeout(1600);await page.screenshot({path:'/tmp/optics-range.png'});}
 await select('device',ids[1]);
 await page.waitForFunction(()=>opticsPreview.label.textContent.includes('No surface in range'));
 assert(await page.evaluate(()=>opticsPreview.group.children[0].visible&&opticsPreview.group.children[0].scale.z===4));
 await select('part',ids[2]);
 await page.waitForFunction(()=>opticsPreview.key?.startsWith('rect'));
 if(process.env.OPTICS_SHOTS){await page.waitForTimeout(1800);await page.screenshot({path:'/tmp/optics-camera.png'});}
 await page.evaluate(id=>{
   const check=(ok,msg)=>{if(!ok)throw Error(msg);};
   const c=compById(id),s=cameraSpec(c),p=cameraFootprint(s)[0];
   check(Math.abs(p.y/p.x-1)<1e-6&&Math.abs(p.z/p.x-.5)<1e-6,'horizontal FOV and aspect');
   const axis=new THREE.Vector3(1,0,0).applyQuaternion(opticsPreview.group.quaternion);
   check(axis.distanceTo(new THREE.Vector3(onboard.pose.R[0],onboard.pose.R[3],onboard.pose.R[6]))<1e-6,'camera pan and tilt');
   for(const lens of ['equidistant','equisolid','stereographic']){
     const rim=cameraFootprint({...s,lens,fov:220});
     check(Math.abs(rim[0].x-Math.cos(110*D2R))<1e-6&&rim.every(v=>Math.abs(v.length()-1)<1e-6),'fisheye '+lens);
   }
   c.camera.lens='equidistant';c.camera.fov=210;
 },ids[2]);
 await page.waitForFunction(()=>opticsPreview.key?.startsWith('equidistant'));
 // The old radius estimate left both ends floating on thin packs and motors.
 await select('wiring',null);
 await page.waitForFunction(()=>!bench.zoom&&bench.wires.every(w=>w.mesh));
 const attached=await page.evaluate(()=>{
   function surfaceDistance(mesh,point) {
     const g=mesh.geometry, pos=g.attributes.position, triangle=new THREE.Triangle(), closest=new THREE.Vector3();
     const p=mesh.worldToLocal(point.clone());
     let best=Infinity;
     for(let i=0;i<(g.index?.count||pos.count);i+=3){
       const vertex=j=>new THREE.Vector3().fromBufferAttribute(pos,g.index?g.index.getX(j):j);
       triangle.set(vertex(i),vertex(i+1),vertex(i+2)).closestPointToPoint(p,closest);
       best=Math.min(best,p.distanceTo(closest));
     }
     return best;
   }
   const wires=bench.wires.filter(w=>w.kind==='power'&&bench.items.get(w.b.key).comp?.type==='motor');
   benchHiWire(wires[0].id);
   return wires.map(w=>[w.a,w.b].map((end,i)=>{
     const it=bench.items.get(end.key), p=w.mesh.localToWorld(w.mesh.geometry.parameters.path.getPoint(i));
     const body=i?parts.get(it.comp.id).body:it.obj;
     return surfaceDistance(body,p);
   }));
 });
 assert.strictEqual(attached.length,4);
 assert(attached.flat().every(d=>d<1e-6),'Floating cable ends '+JSON.stringify(attached));
 if(process.env.OPTICS_SHOTS){await page.waitForTimeout(900);await page.screenshot({path:'/tmp/optics-power.png'});}
 // Legacy Pi and camera sharing one saved mass. Only the camera owns the view.
 const before=await page.evaluate(id=>{
   const c=compById(id),pi=boardOf('nav');
   c.boardId=pi.id;c.name=pi.name;structural();renderComputers(true);compFocus(null);
   return [cfg.comps.length,c.mass,...c.pos];
 },ids[2]);
 await page.waitForFunction(()=>bench.wires.some(w=>w.kind==='csi'&&w.mesh)&&bench.ex===1);
 assert(await page.evaluate(id=>{
   const pi=bench.items.get('board:'+boardOf('nav').id),module=bench.items.get('part:'+id);
   const w=bench.wires.find(w=>w.kind==='csi'),path=w.mesh.geometry.parameters.path;
   return pi.obj!==module.obj && !pi.comp && pi.size[0]===.065 && module.kind==='camera' &&
     w.mesh.material.vertexColors && [pi,module].every((it,i)=>
       it.socket.g.localToWorld(it.socket.at.clone()).distanceTo(w.mesh.localToWorld(path.getPoint(i)))<1e-6);
 },ids[2]));
 const pi=await page.evaluate(()=>boardOf('nav').id);
 await select('board',pi);
 if(process.env.OPTICS_SHOTS){await page.waitForTimeout(1800);await page.screenshot({path:'/tmp/optics-pi.png'});}
 await page.waitForFunction(()=>!opticsPreview.group);
 await page.waitForFunction(()=>!bench.zoom&&!cam.anim);
 const ribbonPoint=await page.evaluate(()=>{
   const mesh=bench.wires.find(w=>w.kind==='csi').mesh,r=renderer.domElement.getBoundingClientRect();
   for(const t of [.5,.4,.6,.3,.7]){
     const q=mesh.localToWorld(mesh.geometry.parameters.path.getPoint(t)).project(camera);
     const clientX=r.left+(q.x+1)*r.width/2,clientY=r.top+(1-q.y)*r.height/2;
     if(benchPick({clientX,clientY})?.wire===mesh.userData.wire)return [clientX,clientY];
   }
 });
 assert(ribbonPoint,'No pickable ribbon segment');
 await page.mouse.click(...ribbonPoint);
 await page.locator('.trace-dialog').waitFor({timeout:5000});
 if(process.env.OPTICS_SHOTS)await page.screenshot({path:'/tmp/optics-ribbon.png'});
 await page.keyboard.press('Escape');await page.mouse.move(2,2);
 await select('part',ids[2]);
 await page.waitForFunction(()=>opticsPreview.key?.startsWith('equidistant'));
 await page.locator('#compDetail .wire-row').filter({hasText:'CSI'}).click();
 assert(await page.locator('.trace-dialog').getByText('Camera port',{exact:true}).isVisible());
 await page.keyboard.press('Escape');
 assert.deepStrictEqual(await page.evaluate(id=>{const c=compById(id);return [cfg.comps.length,c.mass,...c.pos];},ids[2]),before);
 await select('wiring',null);
 if(process.env.OPTICS_SHOTS){await page.waitForTimeout(1600);await page.screenshot({path:'/tmp/optics-csi.png'});}
 await page.evaluate(()=>placeBoardBody(boardOf('nav')));
 await page.waitForFunction(()=>bench.wires.some(w=>w.kind==='csi'&&w.mesh)&&!bench.items.get('board:'+boardOf('nav').id).virtual);
 await select('part',ids[2]);
 const socket=page.locator('#camera-csi-'+ids[2]);
 await socket.dispatchEvent('pointerdown');await socket.selectOption('');
 await page.waitForFunction(()=>!bench.wires.some(w=>w.kind==='csi'));
 await socket.dispatchEvent('pointerdown');await socket.selectOption(String(pi));
 await page.waitForFunction(()=>bench.wires.some(w=>w.kind==='csi'&&w.mesh));
 // Flow and video configured for the same Pi share a physical CSI module.
 await page.evaluate(([flow,pi])=>{
   const C=computers(); C.wiring??={}; C.wiring.parts??={};
   C.wiring.parts[flow]={...C.wiring.parts[flow],board:pi,driver:'picam'};
   structural();renderComputers(true);
 },[ids[1],pi]);
 await page.waitForFunction(([flow,module])=>{
   const ribbon=bench.wires.filter(w=>w.kind==='csi');
   return ribbon.length===1 && ribbon[0].b.key==='part:'+module &&
     !bench.items.has('part:'+flow) && !pickGroups.get(flow).visible;
 },[ids[1],ids[2]]);
 await select('device',ids[1]);
 await page.waitForFunction(()=>opticsPreview.key?.startsWith('equidistant'));
 assert(await page.locator('#compDetail').getByText(/Optical flow shares the CSI ribbon/).isVisible());
 await page.locator('#compDetail .wire-row').filter({hasText:'CSI'}).click();
 assert(await page.locator('.trace-dialog').getByText('Camera port',{exact:true}).isVisible());
 await page.keyboard.press('Escape');
 await page.evaluate(id=>{UI_PANELS.editor.select('air');setEditMode(true);selectComp(id);},ids[2]);
 await page.waitForFunction(()=>!bench.on&&opticsPreview.group&&edit.sel!=null);
 assert(await page.evaluate(()=>{
   onboardHideAids(true);const hidden=!opticsPreview.group.visible;onboardHideAids(false);
   return hidden&&opticsPreview.group.visible;
 }));
 await page.evaluate(id=>selectComp(id),ids[0]);
 await page.waitForFunction(()=>opticsPreview.key==='range');
 assert(await page.evaluate(()=>selBox.box.getSize(new THREE.Vector3()).length()<.026));
 await page.evaluate(()=>{selectComp(null);setHover(null);});
 await page.waitForFunction(()=>!opticsPreview.group&&opticsPreview.label.hidden);
 assert.deepStrictEqual(errors,[]);console.log('Sensor bounds, hover, range hit/miss, camera optics, CSI ribbon and board assignment, cable surfaces, selection and guide cleanup passed.');
}finally{if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
