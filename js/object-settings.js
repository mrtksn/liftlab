'use strict';
// The Object library's second step: the object you chose or just imported, in a 3D view of its own beside its settings
// (what the file holds, its size, its place, its solid shape and, on a drone, its weight), and the button that places
// it. Nothing is on the map or the drone before that button. The four ways here (partImport.kind):
//   new       a file just read: in the library at once, its entry follows what is set here
//   library   an entry chosen in the gallery: its copy is set here; Save to library makes that the next copies' start
//   copy      a part of the drone, opened again (Edit object copy…, part-edit-ui.js)
//   map       a survey's room (room-survey.js), which becomes a map of its own (maps.js createSurveyMap)
// partImport.draft is a drone part (mkMass) for both places: its geometry is centred, in metres, in its own axes.

const objectLive=g=>partImport.active&&partImport.generation===g;
const objectDensity=200;   // [kg/m³] a starting weight, over the solid shape, held within these [kg]:
const objectStartMass=c=>clamp(partSolidMass(c).volume*objectDensity,.005,20);

/* ───────── begin and end ───────── */
function objectSessionBegin(context,kind) {
  if(partImport.active||maps.busy||!fleetCanSelect(false,objectDialog.node)||(context==='drone'&&!fleet.selected)||(context==='world'&&(!wedit.on||wedit.busy)))return false;
  Object.assign(partImport,{active:true,busy:true,context,kind,draft:null,asset:null,editId:null,rec:null,read:null,unsaved:false,mount:'',offset:[0,0,0],moved:false,place:null,
    owner:fleet.selected,hints:{},wasEditing:editMode,wasRunning:running,showSolid:false,showNear:true,massAuto:true,pick:null,marks:false});
  partImport.generation++;
  if(context==='drone')setEditMode(true);else running=false;
  fleet.pendingEdits++;
  if(!objectDialog.node)objectDialogOpen(context);
  objectDialogStep('settings');objectSetupBuild();
  return true;
}
function objectSessionEnd() {
  const P=partImport;P.stage?.remove();objectModelFree(P.read);
  for(const k of ['stage','read','body','solid','near','drone','outline','dots','draft','rec','asset'])P[k]=null;
  P.generation++;P.busy=false;P.pick=null;
  if(P.active)fleet.pendingEdits--;P.active=false;
}
function objectSessionCancel(keep=true) {
  const P=partImport;if(!P.active)return;
  const {kind,context,rec,wasEditing,wasRunning}=P;
  if(keep&&kind==='new'&&P.asset)objectEntryKeep().catch(()=>{});   // (a new object is in the library already: it stays as it was left)
  objectSessionEnd();
  if(rec&&(kind==='map'||kind==='new'))worldObjects.files.delete(rec.id);   // (the library's files are read when they are needed)
  if(context==='drone'){if(!wasEditing)setEditMode(false);}else running=wasRunning;
}
async function objectSettingsBack() {
  const P=partImport,g=P.generation;if(P.busy&&P.draft)return;
  if(P.kind==='new'&&P.asset){P.busy=true;await objectEntryKeep().catch(()=>{});if(!objectLive(g))return;}
  objectSessionCancel(false);objectDialogStep('library');
}
function objectSettingsDone() {objectSessionEnd();objectDialogClose();}

/* ───────── the ways in ───────── */
// Files picked: into the library, and on to the settings. hints, from a program that made the model (survey/ sends
// rooms): newMap (it becomes a map of its own), up ('y'|'z'), units (a WORLD_OBJ_UNITS key or 'custom'), scale (metres
// per file unit, for 'custom'), worldCollision (placed copies' start, 'boxes'|'mesh') and say (a note over the settings).
async function objectImportStart(files,context,hints={}) {
  if(partImport.active||!objectSessionBegin(context,hints.newMap?'map':'new'))return false;
  const P=partImport,g=P.generation;P.hints=hints;
  try {
    const parts=await Promise.all([...files].map(async f=>({name:f.name,data:await f.arrayBuffer()})));
    if(!objectLive(g))return false;
    if(parts.reduce((s,p)=>s+p.data.byteLength,0)>128*1024*1024)throw new Error('Model files exceed 128 MB');
    const main=parts.find(p=>WORLD_OBJ_FORMATS[extOf(p.name)]);if(!main)throw new Error('Choose a GLB, glTF, OBJ or STL model');
    const rec={id:newObjId('asset-'),name:main.name,files:parts},up=hints.up||(extOf(main.name)==='stl'?'z':'y'),read=await objectModelRead(rec,up);
    if(!objectLive(g)){objectModelFree(read);return false;}
    P.read=read;P.rec=rec;
    const units=WORLD_OBJ_UNITS[hints.units]||hints.units==='custom'?hints.units:guessUnits(extOf(main.name),read.size);
    const c=objectDraft({fileId:rec.id,name:main.name.replace(/\.[^.]+$/,'').slice(0,60)||'Object',units,up,rawSize:read.size,scale:WORLD_OBJ_UNITS[units]?.k??(hints.scale>0?hints.scale:1),worldCollision:hints.worldCollision});
    worldObjects.files.set(rec.id,rec);
    if(P.kind==='new'){
      const asset={...objectAsset(c),...(hints.worldCollision?{worldCollision:hints.worldCollision}:{})};
      try{await objectLibraryKeep(asset,rec);if(objectLive(g))P.asset=asset;}catch(e){if(objectLive(g)){P.unsaved=true;P.note=e.message+'.';}}
      if(!objectLive(g))return false;
    }
    P.draft=c;objectSettingsShow();objectSay(P.unsaved?P.note:'');
    return true;
  }catch(e){
    if(objectLive(g)){
      const say='Could not import object: '+e.message;objectSessionCancel();
      if(hints.newMap)objectDialogClose();else{objectDialogStep('library');objectSay(say);}
      if(context==='world')worldEditSay(say);
    }
    return false;
  }
}
// An entry of the library, or (existing) a part of the drone to change.
async function objectUseStart(asset,context,existing=null) {
  if(!objectSessionBegin(context,existing?'copy':'library'))return;
  const P=partImport,g=P.generation,held=existing?null:objectGalleryTake(asset.id,asset.up);
  try {
    const rec=await objectFileRead(asset.fileId),read=held||await objectModelRead(rec,asset.up);
    if(!objectLive(g)){objectModelFree(read);return;}
    if(!rec){objectModelFree(read);throw new Error('Its model file is not in this browser');}
    P.rec=rec;P.read=read;P.asset=existing?null:asset;
    let c;
    if(existing){
      c=objectClone(existing);c.id=uid++;P.editId=existing.id;P.massAuto=false;P.mount=(existing.parent??'')+(existing.parentPoint?'|'+existing.parentPoint:'');
      if(!c.model.triangles)partSolidifyDraft(c,read.base);
      P.draft=c;P.offset=sub(existing.pos,objectSeat());
    }else c=objectDraft(asset);
    P.draft=c;objectSettingsShow();
  }catch(e){
    if(!objectLive(g))return;
    const say='Could not open '+asset.name+': '+e.message;objectSessionCancel();
    if(existing){objectDialogClose();designNote(say);}else{objectDialogStep('library');objectSay(say);}
  }
}
// A new copy, as its entry says it starts.
function objectDraft(asset) {
  const P=partImport,drone=P.context==='drone',start=drone&&asset.droneDefaults?asset:null;
  const c=mkMass(asset.name,0,0,0,{shape:'model',battery:false,category:'payload',rotation:[0,0,0],
    model:{fileId:asset.fileId,rawSize:asset.rawSize.slice(),scale:asset.scale,units:asset.units,up:asset.up,detail:(drone?asset.droneDetail:asset.worldDetail)||'medium',collision:'boxes',boxes:[]}});
  partSolidifyDraft(c,P.read.base);
  c.cog=partSolidMass(c).center;c.mass=objectStartMass(c);c.points=[{id:'top',name:'Top mount',pos:[0,0,c.size[2]/2]}];c.selfPoint='top';
  if(start){
    if(start.droneScale){partScale(c,Math.max(...c.model.rawSize)*start.droneScale);c.model.units=start.droneUnits||'custom';}
    Object.assign(c,objectClone(start.droneDefaults),{id:c.id,pos:[0,0,0],size:c.size,model:c.model});delete c.parent;delete c.parentPoint;
    c.model.collision=start.droneCollision||'boxes';P.massAuto=false;
  }else if(!drone){
    c.model.collision=asset.worldCollision==='mesh'&&c.model.triangles?'mesh':'boxes';
    if(asset.worldRotation)c.rotation=asset.worldRotation.slice();
    P.place=[+cam.target.x.toFixed(2),+cam.target.y.toFixed(2),0];
  }
  return c;
}

/* ───────── the library's entry ───────── */
// A new object's entry follows its settings; an older one's changes only with Save to library.
async function objectEntryKeep() {
  const P=partImport,g=P.generation,c=P.draft,old=P.asset;if(!c||!old)return;
  const now=objectAsset(c),asset={...old,name:now.name,up:now.up,rawSize:now.rawSize},turned=old.up!==now.up;
  if(P.context==='world'||P.kind==='new')Object.assign(asset,{units:now.units,scale:now.scale});
  if(P.context==='world'){
    Object.assign(asset,{worldCollision:c.model.collision,worldDetail:c.model.detail,worldRotation:c.rotation.slice()});
    if(asset.droneDefaults){asset.droneDefaults=objectClone(asset.droneDefaults);asset.droneDefaults.name=c.name;if(turned)objectAxesTurn(asset.droneDefaults,now.up);}
  }else{Object.assign(asset,objectDroneStart(c));if(turned)delete asset.worldRotation;}
  await objectLibraryKeep(asset);if(objectLive(g))P.asset=asset;
}
async function objectSettingsKeep() {
  const P=partImport;if(P.busy||!P.draft)return;
  try{await objectEntryKeep();objectSay('Saved. The next copies start like this one.');}catch(e){objectSay('Could not save it: '+e.message);}
}
// The file's other axis is up now: what was placed on the shape in its own axes goes round with it.
function objectAxesTurn(c,up) {
  const turn=([x,y,z])=>up==='y'?[x,-z,y]:[x,z,-y];
  if(c.cog)c.cog=turn(c.cog);for(const p of c.points||[])p.pos=turn(p.pos);
}

/* ───────── the view beside the settings ───────── */
function objectSetupBuild() {
  const P=partImport,drone=P.context==='drone',box=$('#objectSetup'),look=v=>{const at=VIEWS[v];P.stage.look(at.az,at.el);};
  P.stage=new ObjectStage({label:'The object, in 3D. Arrow keys turn it, + and − zoom, 0 shows all of it.',onTap:objectSettingsPick});
  if(drone)P.stage.el=.16;   // (from about its height: what hangs under it shows)
  P.stage.shown=false;P.stage.say('Reading the model…');P.stage.onTheme=()=>{objectFigureFree(P.near);P.near=null;objectNearSync();};
  P.stage.node.append(el('div',{class:'object-stage__bar'},
    ...['iso','front','side','top'].map(v=>UI.button({class:'btn xs','data-object-view':v,onclick:()=>look(v==='side'?'left':v)},v[0].toUpperCase()+v.slice(1))),
    P.kind==='map'?null:UI.button({class:'btn xs tog',id:'objectNear','aria-pressed':'true',title:drone?'Show the drone it goes on':'Show what is around it on the map',
      onclick:e=>{P.showNear=!P.showNear;e.currentTarget.setAttribute('aria-pressed',String(P.showNear));objectStageSync();P.stage.fit();}},drone?'Drone':'Map')));
  P.panel=el('div',{class:'object-panel'});
  P.foot=el('div',{class:'object-foot'});
  box.replaceChildren(P.stage.node,P.panel,P.foot);
}
function objectSettingsShow() {
  const P=partImport,c=P.draft;P.busy=false;
  if(P.context==='drone'){P.drone=objectDroneFigure(P.editId);P.drone.userData.draw=()=>P.stage?.draw();P.stage.scene.add(P.drone);P.moved=P.editId!=null;}
  P.body=new THREE.Group();P.body.add(P.read.base);P.stage.root.add(P.body);
  P.stage.say(objectGl.renderer?'':'No 3D picture: this browser has no WebGL left.');
  P.stage.shown=true;objectPanelRender();objectStageSync();
  P.stage.canvas.focus({preventScroll:true});   // (its arrow keys work at once; on a phone no keyboard comes up)
}
// Where the drone's part goes: at its mount, moved by what was set apart from it.
function objectSeat() {
  const P=partImport,c=P.draft,[id,point]=P.mount.split('|'),a=id?compById(+id):null;
  return mountPlace(c,a,point||null,c.selfPoint||null)||(P.editId!=null?compById(P.editId).pos:a?.pos||[0,0,0]);
}
const objectDronePos=()=>add(objectSeat(),partImport.offset);
// Until it is moved, an object on the frame hangs right under what is there, not inside the hub; on a mounting point or a holder, at it.
function objectOffsetStart() {
  const P=partImport,c=P.draft;if(P.mount||c.selfPoint!=='top')return [0,0,0];
  const box=new THREE.Box3(),half=c.size.map(v=>v/2);let low=0;
  const under=(lo,hi)=>{if([0,1].every(k=>lo[k]<half[k]&&hi[k]>-half[k]))low=Math.min(low,lo[2]);};
  P.drone.updateMatrixWorld(true);P.drone.traverse(m=>{if(m.isMesh&&m.material===objectMats().drone){box.setFromObject(m);under(box.min.toArray(),box.max.toArray());}});
  for(const x of cfg.comps)if(x.model&&x.id!==P.editId){const R=massRot(x),e=[0,1,2].map(k=>x.size.reduce((s,v,j)=>s+Math.abs(R[3*k+j])*v/2,0));under(sub(x.pos,e),add(x.pos,e));}
  return [0,0,+low.toFixed(4)];
}
// A map's object stands on its lowest point, turned as it is: how far that is under its middle.
function objectDrop(c) {
  const R=massRot(c),t=c.model.triangles;let low=Infinity;
  if(t)for(let i=0;i<t.length;i+=3)low=Math.min(low,R[6]*t[i]+R[7]*t[i+1]+R[8]*t[i+2]);
  else for(let i=0;i<8;i++)low=Math.min(low,[0,1,2].reduce((s,k)=>s+R[6+k]*c.size[k]*(i>>k&1?.5:-.5),0));
  return -low;
}
const objectMapMiddle=()=>{const P=partImport;return add(P.place||[0,0,0],[0,0,objectDrop(P.draft)]);};
// The view and the lines that name sizes follow the draft.
function objectStageSync() {
  const P=partImport,c=P.draft;if(!c||!P.body)return;
  if(P.drone&&!P.moved)P.offset=objectOffsetStart();
  const drone=P.context==='drone',at=drone?objectDronePos():objectMapMiddle(),r=Math.hypot(...c.size)/2,m=objectMats();
  P.body.position.set(...at);P.body.setRotationFromMatrix(m4of(massRot(c)));P.read.base.scale.setScalar(c.model.scale);
  // the solid shape: made again when it is another one, scaled with the object otherwise
  const shape=P.showSolid?[c.model.collision,c.model.detail,c.model.up].join():'';
  if(P.solid?.userData.shape!==shape||!shape){
    if(P.solid){P.body.remove(P.solid);disposeGroup(P.solid);P.solid=null;}
    if(shape){
      P.solid=collisionVisual(c.model.collision,c.model.triangles,partBoxes(c));P.solid.userData={shape,scale:c.model.scale,noPick:true};
      P.solid.material=m.solid;for(const x of P.solid.children)x.material=m.wire;P.body.add(P.solid);
    }
  }
  P.solid?.scale.setScalar(c.model.scale/P.solid.userData.scale);
  // its centre of mass and mounting points, while they are being set
  if(P.dots){P.body.remove(P.dots);disposeGroup(P.dots);P.dots=null;}
  if(drone&&P.marks){
    P.dots=new THREE.Group();P.dots.userData.noPick=true;const dot=new THREE.SphereGeometry(Math.max(.003,r*.03),12,8);
    for(const [pos,mat] of [...partPoints(c).map(p=>[p.pos,m.point]),[partCog(c),m.cog]]){const s=new THREE.Mesh(dot,mat);s.position.set(...pos);s.renderOrder=30;s.userData.noPick=true;P.dots.add(s);}
    P.body.add(P.dots);
  }
  const middle=new THREE.Vector3(...at);
  if(P.drone){   // (outlined as a chosen part is in the view, so a small one shows among the others)
    if(!P.outline){const box=new THREE.BoxGeometry(1,1,1);P.outline=new THREE.LineSegments(new THREE.EdgesGeometry(box),m.box);box.dispose();P.outline.renderOrder=25;P.outline.userData.noPick=true;P.body.add(P.outline);}
    P.outline.scale.set(...c.size.map(v=>v*1.02));P.outline.visible=P.drone.visible=P.showNear;
  }
  if(P.drone&&P.showNear){   // the drone and the object, both in view
    P.stage.frame(middle,Math.max(r,middle.length()+cReach*.85));   // (round the object, so zooming in goes to it)
  }else P.stage.frame(middle,P.context==='world'&&P.showNear?r*1.3:r);
  objectNearSync();
  const dims=$('#partImportDims');if(dims)dims.textContent=objectDims(c.size)+' (W × D × H)';
  const solid=$('#objectSolidSay');if(solid){const mesh=c.model.collision==='mesh',n=mesh?c.model.triangles.length/9:c.model.boxes.length;solid.textContent=!drone&&!mesh&&c.rotation.some(v=>v%90)?'Turned, it takes more boxes: they keep to the map\'s axes.':n.toLocaleString('en-US')+(mesh?' triangle':' box')+(n===1?'':mesh?'s':'es');}
  if($('#partImportMass'))$('#partImportMass').value=+c.mass.toFixed(4);
  if(drone&&$('#objectPos0'))objectDronePos().forEach((v,k)=>{$('#objectPos'+k).value=+v.toFixed(4);});
  if($('#objectOnTop')){const top=surfaceBelow([P.place[0],P.place[1],5000]);$('#objectOnTop').hidden=!(top>P.place[2]+.005);}
}
// What is around it on the map: looked up again when it goes somewhere else or its size changes much.
function objectNearSync() {
  const P=partImport,c=P.draft;if(!c||P.context!=='world'||!P.stage)return;
  const at=P.place||[0,0,0],reach=Math.max(2,1.6*Math.hypot(...c.size)),key=[...at,Math.round(Math.log2(reach)*4)].join();
  if(P.near?.userData.key!==key){
    objectFigureFree(P.near);const {group,step}=P.kind==='map'?objectSurroundings([0,0,-1e4],reach):objectSurroundings(at,reach);
    P.near=group;group.userData={key,step};P.stage.scene.add(group);
  }
  P.near.visible=P.showNear;if(objectGl.renderer)P.stage.say(P.showNear?'Grid: '+(P.near.userData.step<1?P.near.userData.step*100+' cm':P.near.userData.step+' m'):'');P.stage.draw();
}
function objectSettingsPick(e) {
  const P=partImport,c=P.draft;if(!P.pick||!c)return;
  const hit=P.stage.ray(e).intersectObject(P.read.base,true).find(h=>h.object.isMesh&&h.object.visible);if(!hit)return;
  const p=P.body.worldToLocal(hit.point.clone()).toArray();
  if(P.pick==='cog')c.cog=p;else{const point=c.points.find(q=>q.id===P.pick);if(point)point.pos=p;}
  P.pick=null;P.stage.node.classList.remove('picking');objectPointsRender();objectStageSync();
}

/* ───────── the settings ───────── */
function objectScaleField({id,get,set,max=10,limit=1000,numberId,disabled=false}) {
  const field=numField(id,{label:'Longest side',u:'m',min:.005,max,step:.005,dp:3,hard:true,hmin:.005,hmax:limit,ends:['5 mm',max+' m']},get,set);
  if(numberId)field.node.querySelector('input[type=number]').id=numberId;
  if(disabled)field.node.querySelectorAll('input').forEach(input=>input.disabled=true);
  return field;
}
function objectRoleFields(c,changed) {
  const role=UI.select({id:'objectRole'},...Object.entries({payload:'Payload',battery:'Battery',wing:'Wing'}).map(([value,text])=>el('option',{value,text})));role.value=c.battery?'battery':isWing(c)?'wing':'payload';
  role.addEventListener('change',()=>{c.battery=role.value==='battery';c.batteryAutoMass=false;c.aero=role.value==='wing'?'wing':'prism';if(c.battery)c.category='power';else if(isWing(c))c.category='structure';changed();});
  return UI.field({label:'Use as'},role);
}
function objectPanelRender() {
  const P=partImport,c=P.draft,open=new Set([...P.panel.querySelectorAll('details[open][id]')].map(n=>n.id)),at=P.panel.scrollTop;
  keepFocus(()=>{
    P.panel.replaceChildren(...[objectNameFields(c),P.context==='drone'?objectMountFields(c):P.kind==='map'?null:objectPlaceFields(c),P.context==='drone'?objectWeightFields(c):null,P.kind==='map'?null:objectSolidFields(c)].filter(Boolean));
    const text={drone:P.editId!=null?'Save copy':'Attach to drone',world:P.kind==='map'?'Create map':'Place on the map'}[P.context];
    P.foot.replaceChildren(...[P.kind==='library'?UI.button({class:'btn',id:'objectKeep',title:'The next copies start with these settings. Copies already placed stay as they are.',onclick:objectSettingsKeep},'Save to library'):null,
      UI.button({class:'btn primary',id:'objectConfirm',onclick:objectSettingsConfirm},text)].filter(Boolean));
    for(const id of open){const n=document.getElementById(id);if(n)n.open=true;}
  });
  P.panel.scrollTop=at;
}
const objectGroup=(title,...kids)=>UI.section({},title?el('h3',{text:title}):null,...kids);
// Changed size: the weight follows until it is set by hand.
function objectResize(c,longest) {
  partScale(c,longest);if(partImport.massAuto)c.mass=objectStartMass(c);objectStageSync();
}
function objectNameFields(c) {
  const P=partImport,map=P.kind==='map',drone=P.context==='drone';
  const name=UI.input({id:'partImportName',type:'text',value:c.name,maxlength:60});name.addEventListener('input',()=>{c.name=name.value.trim()||'Object';});
  const units=UI.select({id:'objectImportUnits'},...Object.entries(WORLD_OBJ_UNITS).map(([key,u])=>el('option',{value:key,text:u.label})),el('option',{value:'custom',text:'Custom size'}));units.value=c.model.units||'custom';
  const longest=Math.max(...c.size),size=objectScaleField({id:'partImportScale',numberId:'partImportSize',max:drone?2:Math.max(10,Math.ceil(longest*2)),limit:drone?10:1000,get:()=>Math.max(...c.size),
    set:n=>{c.model.units='custom';units.value='custom';objectResize(c,n);}});
  units.addEventListener('change',()=>{const u=WORLD_OBJ_UNITS[units.value];c.model.units=units.value;if(u){objectResize(c,Math.max(...c.model.rawSize)*u.k);objectPanelRender();}});
  const up=UI.select({id:'objectImportUp'},el('option',{value:'y',text:'Y up'}),el('option',{value:'z',text:'Z up'}));up.value=c.model.up;
  up.addEventListener('change',()=>{
    try{objectModelStand(P.read,up.value);P.body.add(P.read.base);c.model.up=up.value;c.model.rawSize=P.read.size.slice();objectAxesTurn(c,up.value);partSolidifyDraft(c,P.read.base);
      if(P.massAuto)c.mass=objectStartMass(c);const top=c.points?.find(p=>p.id==='top');if(top&&P.massAuto)top.pos=[0,0,c.size[2]/2];
      if(P.solid)P.solid.userData.shape=null;objectPanelRender();objectStageSync();}catch(e){objectSay(e.message);}
  });
  return objectGroup('',P.hints.say?el('p',{class:'hint',id:'objectHint',text:P.hints.say}):null,
    UI.field({label:map?'Map name':'Name'},name),el('div',{class:'object-pair'},UI.field({label:'File units'},units),UI.field({label:'Up in file'},up)),
    size.node,el('p',{id:'partImportDims',class:'hint'}),
    map?el('p',{class:'hint',text:P.hints.start?'Flights start on the clearest part of its floor.':'This scan will be centered on a map of its own.'}):null);
}
const objectTurnField=c=>UI.field({label:'Rotation (°)'},partVecInputs('objectCopyRotation','Object rotation in degrees',c.rotation||[0,0,0],(k,v)=>{c.rotation[k]=v;objectStageSync();},5));
function objectPlaceFields(c) {
  const P=partImport;
  return objectGroup('Position',UI.field({label:'On the map (m)'},partVecInputs('objectPos','Position',P.place,(k,v)=>{P.place[k]=v;objectStageSync();},.05)),objectTurnField(c),
    UI.button({class:'btn sm',id:'objectOnTop',title:'Something is there: stand on it',onclick:()=>{P.place[2]=+surfaceBelow([P.place[0],P.place[1],5000]).toFixed(3);objectPanelRender();objectStageSync();}},'Put on top of what is there'));
}
function objectMountFields(c) {
  const P=partImport,mount=UI.select({id:'partImportMount'},...partMountOptions(c).map(([v,t])=>el('option',{value:v,text:t})));mount.value=P.mount;
  mount.addEventListener('change',()=>{P.mount=mount.value;P.offset=[0,0,0];P.moved=false;objectStageSync();});
  const own=UI.select({id:'partImportSelf'},el('option',{value:'',text:'Drawing origin'}),...partPoints(c).map(p=>el('option',{value:p.id,text:p.name})));
  own.value=c.selfPoint||'';own.addEventListener('change',()=>{c.selfPoint=own.value||null;P.offset=[0,0,0];P.moved=false;objectStageSync();});
  return objectGroup('Position',el('div',{class:'object-pair'},UI.field({label:'Attach to'},mount),UI.field({label:'Held by its'},own)),
    UI.field({label:'From the hub (m)'},partVecInputs('objectPos','Position',objectDronePos(),(k,v)=>{P.offset[k]=v-objectSeat()[k];P.moved=true;objectStageSync();},.005)),objectTurnField(c));
}
function objectWeightFields(c) {
  const P=partImport,mass=UI.input({type:'number',id:'partImportMass',min:.0001,step:.01,value:+c.mass.toFixed(4)});
  const guess=P.massAuto?el('p',{class:'hint',text:'Estimated from its solid shape. Set what it really weighs.'}):null;
  mass.addEventListener('change',()=>{const n=Number(mass.value);if(n>0&&Number.isFinite(n)){c.mass=n;P.massAuto=false;guess?.remove();}else mass.value=c.mass;});
  const category=UI.select({id:'partImportCategory'},...Object.entries(PART_CATEGORIES).map(([k,v])=>el('option',{value:k,text:v})));category.value=c.category;category.addEventListener('change',()=>{c.category=category.value;});
  const points=UI.details({title:'Center of mass & attachment points',id:'objectPointsFold',class:'fold sub',open:P.marks,onToggle:open=>{P.marks=open;P.pick=null;P.stage?.node.classList.remove('picking');objectStageSync();}},el('div',{id:'partImportVectors'}));
  P.pointsBox=points.querySelector('#partImportVectors');objectPointsRender();
  return objectGroup('On the drone',el('div',{class:'object-pair'},objectRoleFields(c,()=>{objectPanelRender();objectStageSync();}),UI.field({label:'Category'},category)),
    UI.field({label:'Weight (kg)'},mass),guess,points,flightPhysicsFields(c,()=>{}));
}
function objectPointsRender() {
  const P=partImport,c=P.draft,box=P.pointsBox;if(!c||!box)return;
  const pick=(kind,text)=>UI.button({class:'btn sm',onclick:()=>{P.pick=kind;P.stage.node.classList.add('picking');objectSay('Click the object where '+text+' is.');}},'Pick on object');
  const changed=()=>{const own=$('#partImportSelf');if(own){own.replaceChildren(el('option',{value:'',text:'Drawing origin'}),...partPoints(c).map(p=>el('option',{value:p.id,text:p.name})));own.value=c.selfPoint||'';}objectStageSync();};
  box.replaceChildren(el('span',{class:'lbl',text:'Center of mass (m)'}),partVecInputs('partImportCog','Center of mass',partCog(c),(k,v)=>{c.cog[k]=v;objectStageSync();}),pick('cog','its center of mass'),
    ...partPoints(c).map(p=>{
      const name=UI.input({type:'text',value:p.name,maxlength:60,'aria-label':'Attachment point name'});name.addEventListener('change',()=>{p.name=name.value.trim()||'Point';objectPointsRender();changed();});
      return el('div',{class:'part-point'},name,partVecInputs('partImportPoint-'+p.id+'-','Attachment '+p.name,p.pos,(k,v)=>{p.pos[k]=v;objectStageSync();}),
        el('div',{class:'hrow'},pick(p.id,p.name),UI.button({class:'btn sm',onclick:()=>{c.points=c.points.filter(x=>x!==p);if(c.selfPoint===p.id)c.selfPoint=null;objectPointsRender();changed();}},'Remove point')));}),
    UI.button({class:'btn sm',id:'partImportPointAdd',onclick:()=>{c.points.push({id:newObjId('p'),name:'Point '+(c.points.length+1),pos:[0,0,0]});objectPointsRender();changed();}},'Add attachment point'));
}
function objectSolidFields(c) {
  const P=partImport,redraw=()=>{objectPanelRender();objectStageSync();};
  if(!c.model.triangles)return objectGroup('Solid shape',el('p',{class:'hint',text:'Only points or lines: nothing to collide with. Collision can add boxes once it is placed.'}));
  return objectGroup('Solid shape',solidShapeControls({detail:c.model.detail,shown:P.showSolid,id:'partImportSolid',collision:c.model.collision||'boxes',
    onDetail:detail=>{
      if(detail===c.model.detail)return;const was=c.model.detail;c.model.detail=detail;P.showSolid=true;
      try{partSolidifyDraft(c,P.read.base);objectSay('');}catch(e){c.model.detail=was;objectSay('Could not change the solid shape: '+e.message);}
      if(P.massAuto)c.mass=objectStartMass(c);redraw();},
    onCollision:key=>{c.model.collision=key;P.showSolid=true;redraw();},
    onShown:shown=>{P.showSolid=shown;objectStageSync();}}),el('p',{class:'hint',id:'objectSolidSay'}));
}

/* ───────── placing it ───────── */
async function objectSettingsConfirm() {
  const P=partImport,g=P.generation;if(P.busy||!P.draft)return;
  P.busy=true;const say=$('#objectConfirm').textContent;$('#objectConfirm').disabled=true;objectSay('');
  try {
    if(P.kind==='map')await createSurveyMap(P.draft,g);
    else{
      if(P.kind==='new'&&P.asset)await objectEntryKeep().catch(()=>{});
      if(objectLive(g))await (P.context==='drone'?objectAttach(g):objectPlace(g));
    }
  }catch(e){if(objectLive(g))objectSay('Could not '+say[0].toLowerCase()+say.slice(1)+': '+(e.message||e));}
  finally{if(objectLive(g)){P.busy=false;$('#objectConfirm').disabled=false;}}
}
async function objectPlace(g) {
  const P=partImport,c=P.draft,m=c.model,{base,size}=standModel(await parseModel(P.rec),m.up);
  if(!objectLive(g)||!wedit.on){disposeGroup(base);return;}
  // A map's object is held by the middle of its base (world-objects.js); the draft by its own middle.
  const R=massRot(c),turn=a=>((a%360)+540)%360-180,[roll,pitch,yaw]=(c.rotation||[0,0,0]).map(turn),pos=sub(objectMapMiddle(),m3v(R,[0,0,c.size[2]/2])).map(v=>+v.toFixed(4)||0);
  const o={id:newObjId('o'),fileId:m.fileId,name:c.name,pos,roll,pitch,yaw,scale:m.scale,units:m.units,up:m.up,detail:m.detail,collision:m.triangles?m.collision:'boxes',size,boxes:[],unsaved:P.unsaved||undefined};
  objGroup(o);showModel(o,base);
  try{worldObjSolidify(o);}catch(e){disposeObj(o);throw e;}
  const running0=P.wasRunning;objectSettingsDone();running=running0;
  worldObjects.list.push(o);worldObjectsChanged();worldEditChanged();worldEditSay('');worldEditSelect(o.id);worldEditLookAt(o);worldEditRender();mapUiSync();
}
async function objectAttach(g) {
  const P=partImport,c=P.draft;if(fleet.selected!==P.owner)return;
  validatePartGeometry(c);
  const original=P.editId!=null?compById(P.editId):null;
  if(original&&childrenOf(original).map(x=>x.parentPoint).filter(Boolean).some(id=>!c.points.some(p=>p.id===id)))throw new Error('other parts hang on a point you removed');
  const kept=await worldFilePut(P.rec);worldObjects.files.set(P.rec.id,P.rec);
  await partModelBase(c);   // (read for the view: the part shows as itself from its first frame)
  if(!objectLive(g))return;
  const pos=objectDronePos(),mount=P.mount;
  if(original){
    partScale(original,Math.max(...c.size));partOrientMass(original,massRot(c));
    for(const point of c.points)if(partPoints(original).some(p=>p.id===point.id))partMovePoint(original,point.id,point.pos.slice());
    const id=original.id,parent=original.parent,parentPoint=original.parentPoint;Object.assign(original,c,{id,pos:original.pos.slice(),parent,parentPoint});partChooseMount(original,mount);
    const d=sub(pos,original.pos);if(nrm(d)>1e-9){original.pos=pos;shiftSubtree(original,d);}
    c.id=id;
  }else{cfg.comps.push(c);partChooseMount(c,mount);c.pos=pos;}
  objectSettingsDone();openSet.clear();openSet.add(c.id);structural();selectComp(c.id);
  designNote((original?'Updated ':'Added ')+c.name+(kept?'.':'. The browser could not keep its files: export the design before closing this page.'));
}
