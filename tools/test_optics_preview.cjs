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
 assert.deepStrictEqual(errors,[]);console.log('Sensor bounds, hover, range hit/miss, camera optics, cable surfaces, selection and guide cleanup passed.');
}finally{if(browser)await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1;});
