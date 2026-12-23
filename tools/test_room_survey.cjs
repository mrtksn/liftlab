#!/usr/bin/env node
'use strict';
// Room Survey → World: a surface the survey page posts from LiftLab's Room Survey dialog becomes an object library
// import in the Map editor (js/room-survey.js), faces turned toward the walk, and placed copies collide with it.
const assert=require('assert');
const {serve,launch,flying}=require('./browser.cjs');
const types={'.js':'application/javascript','.css':'text/css','.html':'text/html','.json':'application/json','.wasm':'application/wasm'};
const server=serve();

// A 4 × 3 m room, 2.5 m high, Z up: floor, four walls (the front one with a doorway), no ceiling; the walk in the middle.
const W=4,D=3,H=2.5;
const room={type:'liftlab-survey-scene',id:'t1',name:'Gaussian surface mesh · 20261122-100049-c7a0f',units:'m',levelled:true,
  polygons:[
    {outer:[[0,0,0],[0,D,0],[W,D,0],[W,0,0]]},                                     // floor, wound to face down
    {outer:[[0,0,0],[W,0,0],[W,0,H],[0,0,H]],holes:[[[1.5,0,0.01],[2.5,0,0.01],[2.5,0,2],[1.5,0,2]]]},   // front, with a door
    {outer:[[0,D,0],[0,D,H],[W,D,H],[W,D,0]]},
    {outer:[[0,0,0],[0,0,H],[0,D,H],[0,D,0]]},
    {outer:[[W,0,0],[W,D,0],[W,D,H],[W,0,H]]},
    {outer:[[0,0,H],[W,0,H],[W,D,H]]},                                             // a triangle (a Triangle list output)
  ],
  points:[[1,1,1,255,0,0],[2,2,1,0,255,0],[3,1,2,0,0,255]],paths:[[[1,1.5,1.2],[2,1.5,1.2],[3,1.5,1.2]]],
  viewpoints:[[1,1.5,1.2],[2,1.5,1.2],[3,1.5,1.2]]};

(async()=>{await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));let browser;
try{
  browser=await launch({args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await (await browser.newContext({viewport:{width:1600,height:1000}})).newPage(),errors=[];
  page.on('pageerror',e=>{errors.push(e.stack);console.error(e.stack);});
  await page.route(/fonts\.google|goatcounter|gc\.zgo/,r=>r.abort());await page.addInitScript(flying);
  await page.goto('http://127.0.0.1:'+server.address().port,{waitUntil:'networkidle'});
  await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&objectLibrary.ready);

  await page.click('#viewWorld');await page.click('#newMap');
  await page.setInputFiles('#surveyFile',{name:'survey.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify({
    format:'liftlab-room-survey-v1',run:'file test',units:'m',points:room.points,poses:room.viewpoints.map(xyz=>({xyz}))
  }))});
  await page.waitForSelector('#objectConfirm');
  assert.strictEqual(await page.textContent('#objectConfirm'),'Create map');
  await page.click('#objectClose');
  assert(await page.evaluate(()=>!maps.current&&worldObjects.list.length===0));
  await page.evaluate(()=>worldTabSet(false));

  // The frame posts, as the survey page does (survey/graph.js sendWorld); replies come back to it.
  const send=data=>page.evaluate(data=>new Promise(resolve=>{
    const w=document.getElementById('surveyFrame').contentWindow;
    w.addEventListener('message',e=>{if(e.data?.type==='liftlab-survey-reply')resolve(e.data);},{once:true});
    w.eval('parent.postMessage('+JSON.stringify(data)+',parent.location.origin)');
  }),data);

  // Malformed surfaces are refused and nothing opens.
  let reply=await send({...room,polygons:[{outer:[[0,0,0],[1,0]]}]});
  assert(!reply.ok&&/malformed/.test(reply.text),JSON.stringify(reply));
  assert(await page.evaluate(()=>!partImport.active));
  // Another window's message is ignored.
  await page.evaluate(r=>postMessage(r,location.origin),room);await page.waitForTimeout(200);
  assert(await page.evaluate(()=>!partImport.active),'a message from the page itself must not import');

  await page.evaluate(()=>{window.made=[];document.getElementById('surveyFrame').contentWindow.addEventListener('message',e=>{if(e.data?.type==='liftlab-survey-made')made.push(e.data.room);});});
  reply=await send({...room,room:'walk-1'});
  assert(reply.ok,reply.text);
  await page.waitForFunction(()=>partImport.active&&partImport.draft&&!partImport.busy);
  let r=await page.evaluate(()=>{const c=partImport.draft;return {world:wedit.on,selected:!!fleet.selected,context:partImport.context,up:c.model.up,units:c.model.units,
    size:c.model.rawSize.map(v=>v*c.model.scale),say:$('#objectHint').textContent,name:c.name,dlg:$('#surveyDlg').open,
    obj:new TextDecoder().decode(worldObjects.files.get(c.model.fileId).files[0].data)};});
  assert(r.world&&!r.selected&&r.context==='world'&&!r.dlg,'opens in the Map editor: '+JSON.stringify({...r,obj:''}));
  assert.strictEqual(r.up,'z');assert.strictEqual(r.units,'m');
  [W,D,H].forEach((v,i)=>assert(Math.abs(r.size[i]-v)<1e-6,'size '+r.size));
  assert(/triangles, 3 points and 1 path from the survey\./.test(r.say)&&/metres/.test(r.say),r.say);
  const drawn=await page.evaluate(()=>{const kinds={};partImport.body?.traverse?.(o=>{if(o.isPoints)kinds.points=[o.geometry.attributes.position.count,o.material.size,!!o.geometry.attributes.color];if(o.isLine)kinds.line=o.geometry.attributes.position.count;});return kinds;});
  assert(drawn.points&&drawn.points[0]===3&&drawn.points[1]>=3&&drawn.points[2]&&drawn.line===4,'points and path drawn '+JSON.stringify(drawn));
  assert(r.name.startsWith('Gaussian surface mesh'),r.name);

  // Every face points into the room (toward the walk), and the doorway is left open.
  const v=[],faces=[];
  for(const line of r.obj.split('\n')){const t=line.split(' ');if(t[0]==='v')v.push(t.slice(1,4).map(Number));if(t[0]==='f')faces.push(t.slice(1).map(i=>v[i-1]));}
  assert(faces.length>=12,'faces '+faces.length);
  for(const [a,b,c] of faces){
    const n=[(b[1]-a[1])*(c[2]-a[2])-(b[2]-a[2])*(c[1]-a[1]),(b[2]-a[2])*(c[0]-a[0])-(b[0]-a[0])*(c[2]-a[2]),(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])];
    const m=[0,1,2].map(k=>(a[k]+b[k]+c[k])/3),to=[2-m[0],1.5-m[1],1.2-m[2]];
    assert(n[0]*to[0]+n[1]*to[1]+n[2]*to[2]>0,'face turned away from the walk at '+m);
  }
  const inside=([a,b,c],[x,z])=>{const s=(p,q)=>(x-q[0])*(p[2]-q[2])-(p[0]-q[0])*(z-q[2]),d=[s(a,b),s(b,c),s(c,a)];return d.every(v=>v>=0)||d.every(v=>v<=0);};
  assert(!faces.some(f=>f.every(q=>q[1]===0)&&inside(f,[2,1])),'doorway filled');
  assert(faces.some(f=>f.every(q=>q[1]===0)&&inside(f,[.5,1])),'front wall missing');

  // A second scene while this import is open: refused, saying why.
  const busy=await send({...room,id:'t1b'});
  assert(!busy.ok&&/Another import or edit is open/.test(busy.text),JSON.stringify(busy));

  assert.deepStrictEqual(await page.evaluate(()=>made),[],'the map is not made before Create map');
  await page.click('#objectConfirm');
  await page.waitForFunction(()=>maps.current&&!maps.busy&&worldObjects.list[0]?.collision==='mesh');
  await page.waitForFunction(()=>made.length);
  assert.deepStrictEqual(await page.evaluate(()=>made),['walk-1']);
  const first=await page.evaluate(()=>maps.current);
  assert(await page.evaluate(()=>terrain.kind==='open'&&worldObjects.list.length===1));

  // Only points and a path: drawn, nothing to collide with.
  await page.evaluate(()=>worldTabSet(false));
  reply=await send({...room,id:'t5',polygons:[]});assert(reply.ok,reply.text);
  await page.waitForFunction(()=>partImport.active&&partImport.draft&&!partImport.busy);
  r=await page.evaluate(()=>({say:$('#objectHint').textContent,hint:partImport.hints.worldCollision}));
  assert(/^3 points and 1 path from the survey \(no surfaces/.test(r.say)&&r.hint==='boxes',JSON.stringify(r));
  await page.locator('#objectConfirm').click();
  await page.waitForFunction(id=>maps.current!==id&&!maps.busy&&worldObjects.list.length===1&&worldObjects.list[0].base,first);
  r=await page.evaluate(()=>{const o=worldObjects.list[0];let pts=0;o.base.traverse(m=>{if(m.isPoints)pts+=m.geometry.attributes.position.count;});return {boxes:o.boxes.length,pts};});
  assert(r.boxes===0&&r.pts===3,'points-only copy '+JSON.stringify(r));
  await page.evaluate(()=>worldTabSet(false));
  await page.click('#viewWorld');
  await page.locator('#tabWorldCollision').click();
  await page.getByText('Add box',{exact:true}).click();
  const setNumber=async(selector,value)=>{
    const field=page.locator(selector);
    await field.fill(String(value));await field.press('Enter');
  };
  await setNumber('[aria-label="Box Size Z"]',3);
  await setNumber('[aria-label="Box Centre X"]',2);
  await page.locator('#tabWorldTransform').click();
  await setNumber('#worldObjroll',90);
  assert(await page.evaluate(()=>Math.abs(worldObjects.list[0].boxes[0].lo[1]+2)<1e-6&&!solidVis));
  await setNumber('#worldObjroll',0);
  await page.evaluate(()=>worldObjectsRestore(worldObjectsSnapshot()));
  await page.waitForFunction(()=>worldObjects.list[0].base);
  assert(await page.evaluate(()=>{const o=worldObjects.list[0];return o.boxRefs.length===1&&o.boxes[0].lo[0]===1.5&&o.boxes[0].hi[2]===2;}));
  await page.locator('#tabWorldCollision').click();
  await page.getByText('Remove box',{exact:true}).click();
  assert(await page.evaluate(()=>!worldObjects.list[0].boxes.length));
  await page.getByText('Generate boxes',{exact:true}).click();
  assert(await page.evaluate(()=>worldObjects.list[0].boxes.length===3&&!!solidVis),'Generate from scan points only');
  await page.evaluate(()=>worldTabSet(false));
  reply=await send({...room,id:'t6',polygons:[],points:[],paths:[]});
  assert(!reply.ok&&/nothing to send/.test(reply.text),reply.text);

  // A few points far off don't stretch the room: they are left out, and it says so.
  const cloud=Array.from({length:300},(_,i)=>[W*((i*37)%100)/99,D*((i*61)%100)/99,H*((i*17)%100)/99,90,90,90]);
  await page.evaluate(()=>worldTabSet(false));
  reply=await send({...room,id:'t7',name:'Küche, 22 Nov, 10:00',points:[...cloud,[40,1,1,0,0,0],[1,1,-60,0,0,0]]});assert(reply.ok,reply.text);
  await page.waitForFunction(()=>partImport.active&&partImport.draft&&!partImport.busy);
  r=await page.evaluate(()=>({name:partImport.draft.name,size:partImport.draft.model.rawSize,say:$('#objectHint').textContent}));
  [W,D,H].forEach((v,i)=>assert(Math.abs(r.size[i]-v)<1e-6,'size with stray points '+r.size));
  assert(/ 300 points .*2 stray points left out\./.test(r.say),r.say);
  assert.strictEqual(r.name,'Küche, 22 Nov, 10:00');
  await page.evaluate(()=>{objectDialogClose();worldTabSet(false);});

  // A map without metres, sized from the ToF estimate the output carried; a measured map ignores one.
  await page.evaluate(()=>worldTabSet(false));
  const half=v=>v.map(x=>x/2),relative={...room,id:'t3',units:'relative',viewpoints:room.viewpoints.map(half),
    polygons:room.polygons.map(p=>({outer:p.outer.map(half),holes:(p.holes||[]).map(h=>h.map(half))})),points:[],paths:[],
    scale:{metres_per_unit:2,median_error_m:.157,p80_error_m:.435,hits:36,eligible:46}};
  reply=await send(relative);assert(reply.ok,reply.text);
  await page.waitForFunction(()=>partImport.active&&partImport.draft&&!partImport.busy);
  r=await page.evaluate(()=>({units:partImport.draft.model.units,size:partImport.draft.model.rawSize.map(v=>v*partImport.draft.model.scale),say:$('#objectHint').textContent}));
  assert.strictEqual(r.units,'custom');[W,D,H].forEach((v,i)=>assert(Math.abs(r.size[i]-v)<1e-6,'ToF size '+r.size));
  assert(/2 m per survey unit, readings within 16 cm \(80% within 44 cm\) on 36 of 46/.test(r.say),r.say);
  await page.evaluate(()=>{objectDialogClose();worldTabSet(false);});
  reply=await send({...relative,id:'t4',scale:{metres_per_unit:-1}});assert(reply.ok,reply.text);
  await page.waitForFunction(()=>partImport.active&&partImport.draft&&!partImport.busy);
  r=await page.evaluate(()=>({scale:partImport.draft.model.scale,say:$('#objectHint').textContent}));
  assert(r.scale===1&&/set the room's longest side/.test(r.say),JSON.stringify(r));
  await page.evaluate(()=>{objectDialogClose();worldTabSet(false);});

  // A closed room, as the survey's surfaces are: solid where its photos saw a surface, a flight inside starts where it said, and its size is
  // the inside's. A crate stands in it. Drawn from inside only, so it never fades; what nobody saw is faint.
  const shellOf=(lo,hi,n,crate)=>{
    const vertices=[],faces=[],ids=new Map(),id=q=>{const k=q.map(x=>x.toFixed(5)).join();if(!ids.has(k)){ids.set(k,vertices.length);vertices.push(q);}return ids.get(k);};
    const side=(lo,hi,n,inward)=>{for(let k=0;k<3;k++)for(const s of [0,1])for(let i=0;i<n;i++)for(let j=0;j<n;j++){
      const u=(k+1)%3,v=(k+2)%3,c=[[i,j],[i+1,j],[i+1,j+1],[i,j+1]].map(([a,b])=>{const q=[0,0,0];q[k]=s?hi[k]:lo[k];q[u]=lo[u]+(hi[u]-lo[u])*a/n;q[v]=lo[v]+(hi[v]-lo[v])*b/n;return id(q);});
      if(!s!==inward)c.reverse();faces.push([c[0],c[1],c[2]],[c[0],c[2],c[3]]);}};
    side(lo,hi,n,true);side(crate[0],crate[1],2,false);
    return {vertices,faces,seen:faces.length-100,colours:vertices.map(()=>[180,120,90]),start:[1.2,1.5,0]};
  };
  const shell=shellOf([0,0,0],[6,4,2.5],14,[[2.6,.01,.01],[3.2,2.2,2.3]]);
  assert.strictEqual((await send({...room,id:'s0',polygons:[],points:[],paths:[],shell:{...shell,faces:[[0,1,99999]]}})).ok,false);
  reply=await send({...room,id:'s1',room:'walk-2',name:'Closed room',polygons:[],points:[],paths:[],shell});assert(reply.ok,reply.text);
  await page.waitForFunction(()=>partImport.active&&partImport.draft&&!partImport.busy);
  r=await page.evaluate(()=>({say:$('#objectHint').textContent,size:partImport.draft.model.rawSize}));
  assert(/^2,400 triangles from the survey\. Inside, the room is 6\.0 × 4\.0 × 2\.5 m;/.test(r.say),r.say);
  [6.3,4.3,2.8].forEach((v,i)=>assert(Math.abs(r.size[i]-v)<1e-5,'outer size '+r.size));
  // (the open map's boxes were changed and not saved: it asks, and stays open on Cancel)
  const openMap=await page.evaluate(()=>maps.current);
  await page.click('#objectConfirm');await page.locator('#saveAsk button[value=cancel]').click();
  await page.waitForFunction(openMap=>maps.current===openMap&&partImport.active&&!partImport.busy&&!$('#objectConfirm').disabled,openMap,{timeout:5000});
  await page.click('#objectConfirm');await page.locator('#saveAsk button[value=discard]').click();
  await page.waitForFunction(()=>made.includes('walk-2')&&!maps.busy&&worldObjects.list[0]?.collision==='mesh'&&worldObjects.list[0].base);
  const solid=()=>page.evaluate(()=>{
    const o=worldObjects.list[0],b=terrain.boxes.find(b=>b.mesh),at=p=>!!solidAt(p,terrainNear(p,.5)),kinds={};
    o.base.traverse(m=>{if(m.isMesh)kinds[m.name]=[m.visible,m.material===worldObjMats.fade];});
    return {closed:b.mesh.closed,shut:!!objectRoom(o),triangles:[o.triangles.length/9,o.shell.length/9],floor:+surfaceBelow([0,0,1]).toFixed(3),start:at([0,0,.8]),crate:at([1.7,-.5,1]),behind:at([4.9,0,1]),over:at([0,0,2.6]),
      wall:+terrainRay([0,0,1],[-1,0,0],9).toFixed(3),kinds};});
  const before=await solid();
  assert.deepStrictEqual({...before,kinds:0},{closed:false,shut:true,triangles:[2300,2412],floor:.01,start:false,crate:false,behind:false,over:false,wall:1.2,kinds:0});
  assert.strictEqual(before.kinds['outside-colonly']?.[0],false,JSON.stringify(before.kinds));
  assert.deepStrictEqual([before.kinds['unseen-faint'],before.kinds.room],[[true,true],[true,false]]);

  // It is kept over a reload without its triangles in the browser's small storage, and is as solid as before.
  await page.evaluate(()=>{worldTabSet(false);fleetSave();});
  const lean=await page.evaluate(()=>JSON.parse(localStorage.getItem(FLEET_LS)).objects[0]);
  assert(lean.fromFile&&!lean.triangles);
  await page.reload();
  await page.waitForFunction(()=>typeof fleet!=='undefined'&&fleet.ready&&maps.ready&&brt.ready&&worldObjects.list[0]&&!worldObjects.list[0].loading);
  assert.deepStrictEqual(await solid(),before);

  // In flight: up from there, a route round the crate, and the wall is where it stops.
  r=await page.evaluate(async()=>{
    running=false;fleetSelect(fleet.drones[0].id);doReset();await testLift('quadx');
    if(!await testFly(25,()=>!flyToUnavailable()||S.crashed)||S.crashed)throw Error('no hover: '+(S.crashed||flyToUnavailable()));
    const mesh=terrain.boxes.find(b=>b.mesh),up=S.p.slice(),grid=worldGrid(S.p),radius=routeRadius(),plan=roomPlanner(grid,radius+.22);plan.trackingFree=roomPlanner(grid,radius).free;
    const eye=[up[0]-3,up[1]-3,3],to=sub(up,eye);worldObjectsFade(eye,[{d:unit(to),L:nrm(to)}]);const faded=!!worldObjects.list[0].faded;
    const route=plan.plan(routeCell(grid,S.p),routeCell(grid,[4,.4,S.p[2]])),why=startRoomFlight(grid,plan,route,roomWorldVersion(),radius);
    let least=9;if(why)throw Error(why);
    await testFly(60,()=>{const c=meshContact(sub(S.p,mesh.origin),2,mesh.mesh);if(c)least=Math.min(least,2-c.depth);return !fleet.selected.routeRun||S.crashed;});
    const there=S.p.slice(),said=fleet.selected.routeMessage,crashed=S.crashed;let through=false;
    flyTo(S.p[0]+3,S.p[1],S.p[2],null,'Through the wall');
    await testFly(8,()=>through=S.p[0]>4.85||!!meshInside(mesh.mesh,sub(S.p,mesh.origin)));
    return {up,faded,cells:[grid.res,grid.n],distance:route.distance,there,said,crashed,least,through,end:S.p.slice()};
  });
  assert(!r.faded&&r.cells[0]<.07&&r.cells[1][0]*r.cells[0]<6.5,JSON.stringify(r));
  assert(!r.crashed&&/reached/i.test(r.said)&&Math.hypot(r.there[0]-4,r.there[1]-.4)<.3&&r.distance>4.5&&r.least>.4,JSON.stringify(r));
  assert(!r.through&&r.end[0]<4.8,JSON.stringify(r));

  // A second drone stands on the room's floor too, not on its roof or in its wall.
  r=await page.evaluate(()=>{running=false;const d=fleetCreate('quadx');fleetSelect(d.id);doReset();const p=S.p.slice(),near=terrainNear(p,.5),solid=solidAt(add(p,[0,0,.1]),near);fleetRemove(d.id);return {p,solid};});
  assert(r.p[2]<.2&&r.p[0]>-1.2&&r.p[0]<4.8&&!r.solid,JSON.stringify(r));
  // One that was far off on another map starts in the room when it opens, beside the one that is there.
  r=await page.evaluate(()=>{const d=fleetCreate('quadx');Object.assign(d.state.setpoint,{x:25,y:25});fleetIntoRoom();fleetResetAll();const [a,b]=fleet.drones.map(d=>d.state.S.p.slice(0,2)),out={a,b,apart:Math.hypot(a[0]-b[0],a[1]-b[1]),same:roomAround([...a,.6])===roomAround([...b,.6])&&!!roomAround([...b,.6])};fleetRemove(d.id);return out;});
  assert(r.same&&r.apart>.6,JSON.stringify(r));
  await page.evaluate(()=>{fleetSelect(null);window.made=[];});

  // Too many triangles for a map object: refused with the reason.
  const many={...room,id:'t2',polygons:Array.from({length:100001},(_,i)=>({outer:[[i,0,0],[i+1,0,0],[i,1,0]]}))};
  reply=await send(many);
  assert(!reply.ok&&/100,000/.test(reply.text),reply.text);

  assert(await page.evaluate(first=>maps.current!==first && maps.list.find(m=>m.id===first).name!==maps.list.find(m=>m.id===maps.current).name,first));
  await page.click('#viewWorld');await page.click('#newMap');
  await page.fill('#newMapName','Empty test');
  await page.click('#blankMap button');
  await page.waitForFunction(()=>!maps.busy&&worldObjects.list.length===0&&terrain.kind==='open');
  await page.reload();
  await page.waitForFunction(()=>maps.ready);
  await page.locator('#tabWorldMap').click();await page.locator('[data-map="'+first+'"]').click();
  await page.waitForFunction(()=>!maps.busy&&worldObjects.list[0]?.collision==='mesh');
  assert.deepStrictEqual(errors,[]);
  console.log('Room survey to a map: surfaces, points and paths, orientation, doorway, mesh collision, ToF size, a closed room (kept over a reload, a route and a wall in it) and refusals passed');
}catch(e){console.error(e);process.exitCode=1;}finally{await browser?.close();server.close();}})();
