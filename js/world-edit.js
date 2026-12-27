'use strict';
// The Map editor: a tab beside Simulator and FC lab (the View tabs: fc-lab-host.js viewTabs). It has the Simulator's
// layout, the 3D view between two panels of tabs (dock.js), with the map's tabs in them in place of the drone's
// (ui-shell.js): the map on the left (Map: maps.js, Objects, Environment, Seeds), the selected object on the right
// (Transform, Collision, Animation). The bar over the view names the open map and has the tools that work in the view.
// (In the code the map is still `world`: its ids, classes and saved data would only break by following the name.)
// The simulation pauses while you edit (as in the drone's edit mode); Run lets it carry on here, to try the wind, say,
// with the objects held still, and leaving the tab carries on where it was.
// The objects are picked and moved with the drone editor's handles: arrows move along one axis, squares
// within a plane, and rings rotate about each world axis. Positions snap to 5 cm (50 cm in the
// full-scale city) and turns to 5°; hold Shift for a tenth of that / 1°. New objects come from a 3D model
// file (world-objects.js), which is made solid as it's placed. Turning an object, resizing it or changing its
// detail makes it solid again; moving it just carries its solid shape along.

// tab: the Map editor is open; drone: the one selected before, back when it closes; cams: where the camera was, there
// and here; on: its objects can be edited (the tab is open and the simulation waits); showSolid: the selected object's
// solid shape is drawn (the bar's button; always at first in the Collision tab: solidTab, and solidWas for after it)
const wedit = { tab: false, drone: null, cams: {}, on: false, sel: null, hover: null, wasRunning: false, changed: false, tool:"move", showSolid:false, solidTab:false, solidWas:false, busy: false, say: '' };
const worldEditOn = () => wedit.on, worldTabOn = () => wedit.tab;

/* ───────── the tab ───────── */
const camTake = () => ({ target: cam.target.clone(), pan: cam.pan.clone(), dist: cam.dist, az: cam.az, el: cam.el });
const camPut = c => { cam.target.copy(c.target); cam.pan.copy(c.pan); cam.dist = c.dist; cam.az = c.az; cam.el = c.el; cam.anim = null; };
const worldKey = () => [maps.current, terrain.kind, terrain.seed].join(':');
// Opens or leaves it; false when it can't (fleetCanSelect says why). Leaving selects the drone it was opened with, or `drone`.
function worldTabSet(on, drone = wedit.drone) {
  if (on === wedit.tab) return true;
  if (on) {
    if (!fleet.ready) return false;
    const from = fleet.selected?.id || null, sim = camTake();
    wedit.tab = true;   // (the page without a drone is the editor's, from its first frame)
    if (!fleetSelect(null)) { wedit.tab = false; fleetSelectionUi(); return false; }
    if (labOpen()) closeFcLab();
    wedit.drone = from; wedit.cams.sim = sim;
    fleetSelectionUi(); worldPanesSync(); worldEditSet(true);   // (the panels are first filled here)
    const one = worldObjects.list.length === 1 && worldObjects.list[0], seen = wedit.cams.world;
    if (one) worldEditSelect(one.id);
    if (seen && seen.of === worldKey()) camPut(seen); else if (one) worldEditLookAt(one);   // (a world seen before: as it was left)
  } else {
    if (wedit.busy || partImport.active) return false;
    worldEditSet(false);
    wedit.cams.world = { ...camTake(), of: worldKey() };
    wedit.tab = false; wedit.drone = null;
    if (!drone || !fleetSelect(drone)) fleetRenderSelector();
    if (wedit.cams.sim) camPut(wedit.cams.sim);
  }
  viewTabs(); fleetSave();
  return true;
}
function worldEditSet(on) {
  if (on === wedit.on || (on && !wedit.tab)) return;
  worldMotionClose();
  wedit.on = on;
  if(on)wedit.tool='move';
  if(!on&&gizmo)gizmo.children.forEach(ch=>{if(["move","plane"].includes(ch.userData.group))ch.visible=true;});
  if (on) { wedit.wasRunning = running; running = false; wedit.changed = false; releaseAll();worldMotionReset(); }
  else {
    worldEditSelect(null); setHover(null);
    if (wedit.changed) worldEditClearDrones();
    running = wedit.wasRunning; fleetSave();
  }
  renderRun();
  $('.view').classList.toggle('editing', on);
  worldEditRender(); worldEditMsg();worldMotionControls();
}
// Pause, pressed in the editor: editing again, and it stays paused after the editor too
function worldEditPause() { worldEditSet(true); wedit.wasRunning = false; }
// Drones the objects were moved onto start again (at their targets, or at the start point if that's blocked too).
function worldEditClearDrones() {
  for (const d of fleet.drones) withDrone(d, () => { if (terrainNear(S.p, cReach + 0.05).some(b => b.obj != null)) resetSim(); });
}
function worldEditSelect(id) {
  const other=id!==wedit.sel;
  if(other){worldMotionClose();wedit.boxIndex=undefined;}
  wedit.hover=null;wedit.sel = id;
  if(id&&other){   // (its settings in sight, if other tabs share their panel)
    const tabs=WORLD_OBJECT_TABS.map(t=>t.key).filter(k=>UI_PANELS.panelOf(k));
    if(tabs.length&&!tabs.some(k=>UI_PANELS.active(k)))UI_PANELS.select(tabs[0]);
  }
  if(!worldObj(id)?.base)wedit.tool='move';
  worldEditSolidShown(worldObj(id));
  worldEditRender(); worldEditMsg();
}
// A tab came into sight or left it: the Collision tab shows the solid shape, and the animation editor stays with its tab
function worldPanesSync(){
  const solid=UI_PANELS.active('world-collision'),left=worldMotionEditor.id&&!UI_PANELS.active('world-animation');
  if(left)worldMotionClose();
  if(solid!==wedit.solidTab){
    wedit.solidTab=solid;
    if(solid){wedit.solidWas=wedit.showSolid;wedit.showSolid=true;}else wedit.showSolid=wedit.solidWas;
    worldEditSolidShown(worldObj(wedit.sel));
  }else if(!left)return;
  worldEditRender();
}
document.addEventListener('docklayout',worldPanesSync);
const worldEditChanged = () => { wedit.changed = true; fleetSave(); };
function worldEditMsg(text) {
  const m = $('#worldEditMsg'); if (!m) return;
  const o = worldObj(wedit.sel);
  if(worldMotionEditor.id&&o){m.textContent='Animation: preview it with the timeline. Esc: done.';return;}
  const hints={move:'Drag an arrow to move, a ring to rotate.',scale:'Drag any axis to resize it.'};
  m.textContent=text||(!o?'Click an object to select it.':hints[wedit.tool]+' Shift: finer.');
}
function worldTool(tool){
  if(edit.drag||worldMotionEditor.id)return;
  wedit.tool=tool;
  worldEditRender();worldEditMsg();
}
for(const button of document.querySelectorAll('#worldEditBar [data-tool]'))button.onclick=()=>worldTool(button.dataset.tool);
$('#worldFrame').onclick=()=>{const o=worldObj(wedit.sel);if(o)worldEditLookAt(o);};
$('#worldObjSolid').onclick=()=>{wedit.showSolid=!wedit.showSolid;worldEditSolidShown(worldObj(wedit.sel));worldEditRender();};
$('#worldObjEdit').onclick=()=>worldEditPause();
$('#createWorldBox').onclick=()=>{const o=createWorldBox([cam.target.x,cam.target.y,0],[1,1,1]);worldEditSelect(o.id);worldEditLookAt(o);};
$('#createWorldRamp').onclick=()=>{const o=createWorldBox([cam.target.x,cam.target.y,0],[1.5,1,.3],null,true);worldEditSelect(o.id);worldEditLookAt(o);};
$('#worldObjectLibrary').onclick=()=>objectLibraryOpen('world');
$('#worldObjImport').onclick=()=>$('#worldObjFile').click();
$('#worldObjFile').onchange=e=>{const f=e.target.files;if(f&&f.length)worldEditImport(f);e.target.value='';};
window.addEventListener('keydown',e=>{
  if(!wedit.on||worldMotionEditor.id||partImport.active||typingIn(e.target)||e.metaKey||e.ctrlKey||e.altKey||document.querySelector('dialog[open]'))return;
  const tool={KeyW:'move',KeyE:'move',KeyR:'scale',KeyF:'frame'}[e.code];
  if(!tool)return;
  e.preventDefault();e.stopImmediatePropagation();
  if(!e.repeat){if(tool==='frame')$('#worldFrame').click();else worldTool(tool);}
},true);
const moveStep = fine => (bigWorld() ? 0.5 : 0.05) / (fine ? 10 : 1);

/* ───────── the panels ───────── */
// The sections and their headings are in index.html and stay, so their pins and the section row do too; what is in them
// is filled here, and a section with nothing to say is hidden.
function worldFill(id,nodes){
  const box=$('#'+id);
  box.replaceChildren(...(nodes||[]).filter(Boolean));
  box.closest('.sec').hidden=!nodes;
}
const worldHint=text=>el('p',{class:'hint',text});
function worldEditRender(){keepFocus(worldEditRender1);}
function worldEditRender1(){
  if(typeof worldSoundCapture==='function')worldSoundCapture();
  const o=worldObj(wedit.sel);
  $('#worldEditBar').hidden=!wedit.on;
  $('#worldFrame').disabled=$('#worldObjSolid').disabled=!o;
  $('#worldObjSolid').setAttribute('aria-pressed',String(wedit.showSolid));
  for(const button of document.querySelectorAll('#worldEditBar [data-tool]')){
    button.setAttribute('aria-pressed',String(wedit.tool===button.dataset.tool));
    button.disabled=!!worldMotionEditor.id||!!(o&&!o.base&&button.dataset.tool!=='move');
  }
  for(const id of ['viewSim','viewLab'])$('#'+id).disabled=wedit.tab&&!!wedit.busy;   // (a model being read stays with its editor)
  worldObjectsRender();
  for(const n of document.querySelectorAll('.world-none')){
    n.hidden=!!o;
    n.replaceChildren(worldHint(wedit.on?'Select an object, in the view or under Objects.':'The simulation is running. Pause it to edit objects.'));
  }
  for(const n of document.querySelectorAll('[data-world-name]'))n.textContent=o?.name||'';
  worldTransformRender(o);worldCollisionRender(o);worldAnimationRender(o);
}

/* ───────── Objects ───────── */
// The world's objects and the city's own blocks, listed as the Simulator lists a drone's parts. A block becomes a saved
// object only when it's selected.
function worldEntries(){
  const dims=size=>size.map(v=>v.toFixed(2)).join(' × ')+' m',at=p=>'('+p.map(v=>+v.toFixed(1)||0).join(', ')+')';
  const collator=new Intl.Collator(undefined,{numeric:true,sensitivity:'base'}),sort=list=>list.sort((a,b)=>collator.compare(a.name+a.sum,b.name+b.sum));
  return {
    own:sort(worldObjects.list.map(o=>({id:o.id,del:{label:'Remove '+o.name,title:'Remove',run:()=>worldEditRemove(worldObj(o.id))},name:o.name,tag:o.cityKey?'City':o.ramp?'Ramp':o.primitiveBox?'Box':'Model',
      sum:dims(o.size.map(v=>v*o.scale))+' · '+at(o.pos)+(o.animation?' · animated':'')}))),
    city:sort(terrain.city.map(b=>({id:'city:'+b.cityKey,block:b,tag:'City',name:(b.what||'Block').replace(/^an? /,'').replace(/^./,c=>c.toUpperCase()),
      sum:dims(sub(b.hi,b.lo))+' · '+at(b.lo.map((v,i)=>(v+b.hi[i])/2))}))),
  };
}
function worldEntryPick(e){
  const id=e.block?editCityBlock(e.block):e.id;
  wedit.fromList=true;
  try{worldEditSelect(id);}finally{wedit.fromList=false;}
  worldEditLookAt(worldObj(id));
  if(e.block)document.querySelector(`#worldObjList [data-world-object="${CSS.escape(id)}"]`)?.focus({preventScroll:true});   // (its row moved up there)
}
// One list, of objects or of maps (maps.js), built again only when something in it changed. A long one can be filtered.
// entries: {id, attrs, tag, name, sum, on: the one selected, off: can't be used now, pick(), del: {label, title, run()}?}
function worldListRender(box,entries,what,hint='Filter by name or position'){
  const sig=JSON.stringify(entries.map(e=>[e.id,e.tag,e.name,e.sum,e.on,e.off]));
  if(box._sig===sig)return;
  box._sig=sig;
  let find=box.querySelector('input'),list=box.querySelector('.complist'),none=box.querySelector('.hint');
  if(!list){
    find=UI.input({type:'search',placeholder:hint,'aria-label':'Filter '+what});
    find.oninput=()=>filter();
    list=el('div',{class:'complist',role:'group','aria-label':what});none=worldHint('No match.');
    box.replaceChildren(find,list,none);
  }
  const filter=()=>{
    const q=find.hidden?'':find.value.trim().toLowerCase();let n=0;
    for(const row of list.children){row.hidden=!row.dataset.find.includes(q);n+=!row.hidden;}
    none.hidden=!q||n>0;
  };
  find.hidden=entries.length<=10;find.oninput=filter;
  list.replaceChildren(...entries.map(e=>{
    const head=UI.button({class:'comp-head',...e.attrs,'data-focus-key':'wobj-'+e.id,'aria-current':e.on?'true':null,disabled:e.off||undefined,title:e.name+' · '+e.sum,onclick:e.pick},
      el('span',{class:'tag ui-tag',text:e.tag}),el('span',{class:'comp-name',text:e.name}),el('span',{class:'comp-sum',text:e.sum}));
    const del=e.del?UI.button({class:'icon-btn','aria-label':e.del.label,title:e.del.title,text:'×','data-focus-key':'wdel-'+e.id,disabled:e.off||undefined,onclick:e.del.run}):null;
    return UI.card({class:'comp'+(e.on?' sel':''),'data-find':(e.name+' '+e.sum).toLowerCase()},el('div',{class:'comp-top'},head,del));
  }));
  filter();
}
function worldObjectsRender(){
  const {own,city}=worldEntries(),busy=wedit.busy||maps.busy;
  $('#worldRunning').hidden=wedit.on;
  for(const id of ['createWorldBox','createWorldRamp','worldObjImport','worldObjectLibrary'])$('#'+id).disabled=!wedit.on||!!busy;
  $('#worldObjImport').textContent=wedit.busy?'Reading…':'Import…';
  $('#worldObjCount').textContent=own.length||'';$('#worldCityCount').textContent=city.length||'';
  $('#worldObjEmpty').hidden=own.length>0;$('#worldObjList').hidden=!own.length;$('#worldCitySec').hidden=!city.length;
  for(const e of [...own,...city])Object.assign(e,{attrs:{'data-world-object':e.id},on:e.id===wedit.sel,off:!wedit.on,pick:()=>worldEntryPick(e)});
  const was=$('#worldObjList')._sel;$('#worldObjList')._sel=wedit.sel;
  worldListRender($('#worldObjList'),own,'Objects');worldListRender($('#worldCityList'),city,'City blocks');
  if(wedit.sel&&wedit.sel!==was&&!wedit.fromList)worldRowReveal();
}
// Picked in the view: its row in sight, in a panel that scrolls by itself
function worldRowReveal(){
  const row=document.querySelector(`#worldObjList [data-world-object="${CSS.escape(wedit.sel)}"]`)?.closest('.comp'),panel=row?.closest('.panel');
  if(!panel||!row.offsetParent||getComputedStyle(panel).overflowY==='visible')return;
  const bars=[...panel.querySelectorAll(':scope > .tabs, :scope > .section-nav')].reduce((h,n)=>h+n.offsetHeight,0);
  const r=row.getBoundingClientRect(),p=panel.getBoundingClientRect(),above=r.top-p.top-bars,below=r.bottom-p.bottom+$('#mapSay').offsetHeight;
  if(above<0)panel.scrollTop+=above;else if(below>0)panel.scrollTop+=below;
}
function worldEditRemove(o){
  if(!o||!confirm(o.cityKey?`Restore the original city block and discard edits to ${o.name}?`:`Remove ${o.name} from the map?`))return;
  const sel=wedit.sel;
  if(worldMotionEditor.id===o.id)worldMotionClose();
  worldObjRemove(o);worldEditChanged();
  worldEditSelect(sel===o.id?null:sel);
}
function solidDetailControl(value, onChange, disabled = false) {
  return el('div', { class: 'seg seg-fill', role: 'group', 'aria-label': 'Solid shape detail' }, ...Object.entries(WORLD_OBJ_DETAIL).map(([key, d]) =>
    UI.button({ 'data-solid-detail': key, 'aria-pressed': String(key === value), disabled: disabled || undefined, onclick: () => onChange(key) }, d.label)));
}
// State stays with each editor; this UI block is identical for world and drone solids.
function solidShapeControls({ detail, shown, id, onDetail, onShown, disabled = false, description, collision = 'boxes', onCollision }) {
  const checkbox = UI.input({ type: 'checkbox', id }); checkbox.checked = shown;
  checkbox.addEventListener('change', () => onShown(checkbox.checked));
  return el('div', { class: 'solid-shape-controls' },
    onCollision ? UI.field({label:'Collision geometry'}, el('div',{class:'seg',role:'group','aria-label':'Collision geometry'}, ...[['mesh','Follows model'],['boxes','Filled boxes']].map(([key,label])=>UI.button({'data-collision':key,'aria-pressed':String(collision===key),disabled:disabled||undefined,onclick:()=>onCollision(key)},label)))) : null,
    collision === 'boxes' ? UI.field({ label: 'Box detail' }, solidDetailControl(detail, onDetail, disabled)) : el('p',{class:'hint',text:'Uses the model’s triangle surfaces. Closed meshes enclose a volume; open meshes act as surfaces.'}),
    description ? el('p', { class: 'hint', text: description }) : null,
    el('label', { class: 'check' }, checkbox, ' Show the solid shape'));
}
/* ───────── Collision ───────── */
function worldCollisionRender(o){
  if(!o){worldFill('worldSolidBody');worldFill('worldBoxBody');return;}
  const button=(label,onclick,attrs)=>UI.button({class:'btn sm',onclick,...attrs},label);
  const refresh=()=>{worldEditSolidShown(o);worldEditChanged();worldEditRender();};
  // How it grips what stands or rolls on it, against a dry floor (blank: as the ground: the Environment tab)
  const own=UI.input({type:'number',class:'num',id:'worldObjGrip',min:0,step:.05,value:o.grip==null?'':String(o.grip),placeholder:String(envr.grip),'aria-label':'Grip, against a dry floor',title:'1: a dry floor. 0.1: ice. Blank: as the ground.'});
  own.onkeydown=e=>{if(e.key==='Enter')own.blur();};
  own.onchange=()=>{const v=own.valueAsNumber;if(own.value!==''&&!(v>=0)){own.value=o.grip??'';return;}o.grip=gripKept(v);worldObjectsChanged();worldEditChanged();};
  const grip=()=>worldRow('Grip',own,worldUnit('×'));
  const rebuild=(mode=o.collision,detail=o.detail)=>{
    if(o.boxRefs&&!confirm('Replace all edited boxes with shapes generated from the model?'))return;
    o.collision=mode;o.detail=detail;wedit.showSolid=true;
    delete o.boxRefs;wedit.boxIndex=undefined;worldObjSolidify(o);refresh();
  };
  if(!o.base){worldFill('worldSolidBody',[worldHint(o.loading?'Reading the model…':'Its model file isn\'t in this browser: it keeps the solid shape it was saved with.'),grip()]);worldFill('worldBoxBody');return;}
  // Saved box-mode maps omit triangles. Inspect the source before offering mesh mode.
  let mesh=false,points=false;
  o.base.traverse(m=>{if(m.isMesh&&m.geometry.attributes.position?.count>=3)mesh=true;if(m.isPoints)points=true;});
  const solid=[],room=modelRoom(o.base);
  if(mesh){
    solid.push(el('div',{class:'seg seg-fill',role:'group','aria-label':'Collision geometry'},
      ...[['mesh','Follows model'],['boxes',room?'Boxes':'Filled boxes']].map(([key,label])=>UI.button({
        'data-collision':key,'aria-pressed':String((o.collision||'boxes')===key),
        onclick:()=>{if(key!==o.collision)rebuild(key);}
      },label))));
  }
  if(mesh||points){
    let detail=o.detail;
    const levels=solidDetailControl(detail,key=>{
      detail=key;
      for(const node of levels.children)node.setAttribute('aria-pressed',String(node.dataset.solidDetail===key));
      if(mesh&&!o.boxRefs&&o.collision!=='mesh')rebuild('boxes',key);
    });
    solid.push(UI.field({label:'Box detail'},levels),el('div',{class:'hrow'},button('Generate boxes',()=>{
      if(mesh)return rebuild('boxes',detail);
      if(o.boxes.length&&!confirm('Replace existing boxes with boxes around scan points?'))return;
      generatePointBoxes(o,detail);wedit.showSolid=true;wedit.boxIndex=0;refresh();
    })));
    if(!mesh)solid.push(worldHint('Boxes follow occupied scan cells. Sparse scans can leave gaps. The camera path is excluded.'));
  }
  if(o.coarsened)solid.push(worldHint(`${WORLD_OBJ_DETAIL[o.detail].label} would make more than ${WORLD_OBJ_MAX_BOXES} boxes: it's ${WORLD_OBJ_DETAIL[o.coarsened].label.toLowerCase()}.`));
  if(room)solid.push(worldHint('Solid where the photos saw a surface. The faint parts, where nobody looked, are not.'));
  if(o.collision==='mesh')solid.push(worldHint(((o.triangles?.length||0)/9).toLocaleString('en-US')+' triangles. Generate boxes to edit individual shapes.'));
  solid.push(grip());
  worldFill('worldSolidBody',solid);
  if(o.collision==='mesh'){worldFill('worldBoxBody');return;}
  $('#worldBoxCount').textContent=o.boxes.length||'';
  const i=Math.min(wedit.boxIndex??0,o.boxes.length-1), b=o.boxes[i],rows=[];
  function change(boxes,index,changed){
    const refs=o.boxRefs?.slice()||o.boxes.map(x=>boxReference(o,x));
    if(changed)refs[index]=boxReference(o,boxes[index]);
    else refs.splice(i,1);
    o.boxRefs=refs;o.boxes=boxes;o.collision='boxes';o.h=0;o.coarsened=null;
    wedit.boxIndex=Math.max(0,index);wedit.showSolid=true;
    worldObjectsChanged();refresh();
  }
  const actions=el('div',{class:'hrow'});
  if(o.boxes.length<6000)actions.append(button('Add box',()=>{
    change([...o.boxes,{lo:[-.5,-.5,0],hi:[.5,.5,1]}],o.boxes.length,true);
  }));
  if(!b){worldFill('worldBoxBody',[worldHint('No collision shapes. Add a box for a floor, wall or other solid.'),actions]);return;}
  const select=UI.select({'aria-label':'Collision box'},...o.boxes.map((_,j)=>el('option',{value:String(j),text:'Box '+(j+1)+' of '+o.boxes.length})));
  select.value=String(i);
  select.onchange=()=>{wedit.boxIndex=+select.value;wedit.showSolid=true;worldEditSolidShown(o);worldEditRender();};
  actions.append(button('Remove box',()=>change(o.boxes.filter((_,j)=>i!==j),i-1,false)));
  rows.push(worldHint('Click a box in the view to select it. Centre is relative to the object, along the map\'s X, Y and Z.'),select,worldAxes());
  for(const size of [false,true]){
    const label=size?'Size':'Centre';
    const fields=b.lo.map((lo,k)=>{
      const hi=b.hi[k],value=size?hi-lo:(hi+lo)/2;
      const input=UI.input({type:'number',class:'num',step:.01,value:String(+value.toFixed(5)),'aria-label':'Box '+label+' '+'XYZ'[k]});
      input.onkeydown=e=>{if(e.key==='Enter')input.blur();};
      input.onchange=()=>{
        const v=input.valueAsNumber;
        if(!Number.isFinite(v)||Math.abs(v)>100000||(size&&v<.0001)){input.value=value;return;}
        const c=size?(hi+lo)/2:v,h=size?v/2:(hi-lo)/2;
        const boxes=o.boxes.slice(),next=boxes[i]={lo:b.lo.slice(),hi:b.hi.slice()};
        next.lo[k]=c-h;next.hi[k]=c+h;change(boxes,i,true);
      };
      return input;
    });
    rows.push(worldRow(label,...fields,worldUnit('m')));
  }
  rows.push(actions);
  if(o.boxRefs)rows.push(worldHint('Custom boxes stay aligned with the map\'s axes. Generating again replaces manual edits.'));
  worldFill('worldBoxBody',rows);
}

/* ───────── Transform ───────── */
const worldRow=(label,...k)=>el('div',{class:'world-obj-row'},el('span',{class:'world-obj-lab',text:label}),el('div',{class:'world-obj-ctl'},...k));
const worldUnit=text=>el('span',{class:'unit',text});
const worldAxes=()=>el('div',{class:'we-axes','aria-hidden':'true'},...['X','Y','Z'].map(text=>el('b',{text})));
function worldTransformRender(o){
  if(!o){for(const id of ['worldObjBody','worldPlaceBody','worldSizeBody'])worldFill(id);return;}
  const can = !!o.base, f2 = x => (+x).toFixed(2), num = (id, label, value, step, set, attrs = {}) => {
    const inp = UI.input({ type: 'number', class: 'num', id, step, value: String(value), 'aria-label': label, ...attrs });
    inp.addEventListener('change', () => { const v = parseFloat(inp.value); if (Number.isFinite(v)) { set(v); worldEditChanged(); worldEditRender(); } else inp.value = String(value); });
    inp.addEventListener('keydown', e => { if (e.key === 'Enter') inp.blur(); });
    return inp;
  };
  const name = UI.input({ type: 'text', id: 'worldObjName', maxlength: 60, value: o.name, 'aria-label': 'Name' });
  name.addEventListener('change', () => { o.name = name.value.trim().slice(0, 60) || 'Object'; worldObjectsChanged(); worldEditChanged(); worldEditRender(); worldEditMsg(); });
  const notes = [];
  if (o.missing) notes.push('Its model file isn\'t in this browser, so it\'s drawn as its solid shape. It can be moved, not turned or resized.');
  if (o.unsaved) notes.push('This browser couldn\'t keep the model file: next time the object is drawn as its solid shape.');
  worldFill('worldObjBody',[name,
    ...notes.map(t => el('p', { class: 'hint warn', text: t })),
    el('div', { class: 'hrow' },
      UI.button({ class: 'btn sm', title: 'Another one beside it', onclick: () => { const c = worldObjDuplicate(o); worldEditChanged(); worldEditSelect(c.id); } }, 'Duplicate'),
      UI.button({ class: 'btn sm', id: 'worldObjRemove', title: 'Take it off the map', onclick: () => worldEditRemove(o) }, 'Remove'))]);

  const at = [0, 1, 2].map(i => num('worldObjPos' + i, 'XYZ'[i] + ' position in metres', f2(o.pos[i]), moveStep(false), v => { o.pos[i] = clamp(v, -5000, 5000); worldEditMoved(o); }));
  const turn = num('worldObjYaw', 'Turn in degrees', Math.round(o.yaw * 10) / 10, 5, v => { const centre=editorPivot(o);o.yaw = ((v % 360) + 540) % 360 - 180; rotateAroundCentre(o,centre);worldObjTurned(o); worldEditSolidShown(o); }, { disabled: !can || undefined });
  worldFill('worldPlaceBody',[worldAxes(),
    worldRow('Position', ...at, worldUnit('m')),
    worldRow('Rotation', ...['roll','pitch'].map((key,i)=>num('worldObj'+key,'XYZ'[i]+' rotation in degrees',+(o[key]||0).toFixed(2),5,v=>{
      const centre=editorPivot(o);o[key]=v%360;rotateAroundCentre(o,centre);worldObjTurned(o);worldEditSolidShown(o);
    },{disabled:!can||undefined})), turn, worldUnit('°')),
    el('div',{class:'hrow'},UI.button({ class: 'btn sm', title: 'Place the object on the ground', onclick: () => { o.pos[2] -= editorBounds(o).lo[2]; worldEditMoved(o); worldEditChanged(); worldEditRender(); } }, 'Place on ground'))]);

  const dims = o.size.map(x => x * o.scale);
  const scale=objectScaleField({id:'worldObjSize',numberId:'worldObjSizeNumber',disabled:!can,get:()=>Math.max(...o.size)*o.scale,set:n=>{
    const centre=editorPivot(o);
    const ratio=n/(Math.max(...o.size)*o.scale);o.scale*=ratio;o.units='custom';o.h*=ratio;
    o.boxes=o.boxes.map(b=>({lo:b.lo.map(v=>v*ratio),hi:b.hi.map(v=>v*ratio)}));
    for(const k of ['triangles','shell'])if(o[k])o[k]=o[k].map(v=>v*ratio);
    rotateAroundCentre(o,centre);worldObjectsChanged();worldEditSolidShown(o);worldEditChanged();
    o.pos.forEach((v,i)=>{$("#worldObjPos"+i).value=+v.toFixed(4);});
    if(o.primitiveBox)o.size.forEach((v,i)=>{$('#boxDimension'+i).value=+(v*o.scale).toFixed(3);});
    $('#worldCopyDims').textContent=worldDims(o);
    worldObjectsRender();worldCollisionRender(o);
  }});
  worldFill('worldSizeBody',[
    o.primitiveBox?worldRow('W × D × H',...dims.map((v,i)=>num('boxDimension'+i,['Width','Depth','Height'][i]+' in metres',+v.toFixed(3),.05,n=>{
      if(n<.005||n>1000)return;
      if(o.boxRefs&&!confirm('Resize the box and replace its custom collision shapes?'))return;
      const size=dims.slice();size[i]=n;
      delete o.boxRefs;wedit.boxIndex=undefined;
      setBoxModel(o,size);worldEditSolidShown(o);
    },{min:.005,max:1000})),worldUnit('m')):null,
    scale.node,
    el('p', { class: 'hint world-obj-dims', id:'worldCopyDims', text: worldDims(o) })]);
}
const worldDims=o=>o.size.map(v=>(v*o.scale).toFixed(2)).join(' × ')+' m (W × D × H)'+(o.ramp?' · '+(Math.atan2(o.size[2],o.size[0])*R2D).toFixed(1)+'° slope':'');

/* ───────── Animation (its fields: world-animation.js) ───────── */
function worldAnimationRender(o){
  const f=o?worldMotionFields(o):{};
  worldFill('worldMotionBody',f.motion);worldFill('worldPreviewBody',f.preview);worldFill('worldTriggerBody',f.trigger);worldFill('worldSoundBody',f.sounds);
}
function worldEditMoved(o) { if(o.animation){worldMotionApply(o,0);worldMotionGuides();}else placeGroup(o); worldObjectsChanged(); if (solidVis) solidVis.position.set(...o.pos); }
function worldEditSolidShown(o) { worldObjShowSolid(wedit.showSolid && o && wedit.sel === o.id ? o : null); }
function worldEditSay(t) { wedit.say = t; const n = $('#worldObjSay'); if (n) n.textContent = t; }
// standModel centres X/Y and places the bottom at Z=0. Keep that
// stored origin for old maps, but rotate around the same point as the handles.
function editorPivot(o){
  return new THREE.Vector3(0,0,o.size[2]*o.scale/2).applyEuler(objectAngles(o)).add(new THREE.Vector3(...o.pos));
}
function rotateAroundCentre(o,centre){
  const shift=centre.clone().sub(editorPivot(o));
  o.pos=o.pos.map((x,i)=>Number((x+shift.getComponent(i)).toFixed(12))||0);
  placeGroup(o);
}
function editorBounds(o){
  if(!o.base)return worldObjBounds(o);
  o.g.updateMatrixWorld(true);
  const b=new THREE.Box3().setFromObject(o.g);
  return b.isEmpty()?worldObjBounds(o):{lo:b.min.toArray(),hi:b.max.toArray()};
}
function worldEditLookAt(o) { worldEditLookAtBounds(editorBounds(o)); }
// All there is on the map, from above and a little to the side
function worldEditLookAtAll() {
  const B = worldObjects.list.map(editorBounds); if (!B.length) return;
  worldEditLookAtBounds({ lo: [0, 1, 2].map(k => Math.min(...B.map(b => b.lo[k]))), hi: [0, 1, 2].map(k => Math.max(...B.map(b => b.hi[k]))) }, 1.4); Object.assign(cam, { el: 0.75 });
}
function worldEditLookAtBounds(b, k = 2.2) {
  const c = new THREE.Vector3((b.lo[0] + b.hi[0]) / 2, (b.lo[1] + b.hi[1]) / 2, (b.lo[2] + b.hi[2]) / 2);
  cam.target.copy(c); cam.pan.set(0, 0, 0); cam.dist = clamp(Math.max(...sub(b.hi, b.lo)) * k, 0.6, maxDist()); cam.anim = null;
}
async function worldEditImport(files) { return objectImportStart(files,'world'); }

/* ───────── picking and dragging, through the drone editor's handles (editor.js) ───────── */
// Promote only the clicked procedural block. Its source key suppresses the
// original in both rendering and physics. The OBJ travels with exported maps.
function blockLabel(b){
  return (b.what||'Block')+' · '+b.lo.map((v,i)=>((v+b.hi[i])/2).toFixed(1)).join(', ')+' m';
}
function editCityBlock(b){
  const existing=worldObjects.list.find(o=>o.cityKey===b.cityKey);
  if(existing)return existing.id;
  const size=sub(b.hi,b.lo),pos=[b.lo[0]+size[0]/2,b.lo[1]+size[1]/2,b.lo[2]];
  return createWorldBox(pos,size,b).id;
}
function createWorldBox(pos,size,block,ramp){
  const o={id:newObjId('o'),cityKey:block?.cityKey,name:block?.what||(ramp?'Ramp':'Box'),pos,size,yaw:0,scale:1,units:'m',up:'z',detail:'medium',collision:ramp?'mesh':'boxes',ramp,boxes:[]};
  objGroup(o);worldObjects.list.push(o);setBoxModel(o,size);worldEditChanged();
  return o;
}
// A box, or a ramp: it rises along its X, from the ground at one end to its height at the other
function boxGeometry(size,ramp){
  if(!ramp)return new THREE.BoxGeometry(...size).translate(0,0,size[2]/2);
  const a=size[0]/2,b=size[1]/2,h=size[2],P=[[-a,-b,0],[-a,b,0],[a,-b,0],[a,b,0],[a,-b,h],[a,b,h]],at=[0,1,3, 0,3,2, 2,3,5, 2,5,4, 0,4,5, 0,5,1, 0,2,4, 1,5,3];
  const geo=new THREE.BufferGeometry();geo.setAttribute('position',new THREE.Float32BufferAttribute(at.flatMap(i=>P[i]),3));geo.setIndex(at.map((_,i)=>i));geo.computeVertexNormals();return geo;
}
// Turned off the map's axes, it follows its model: filled boxes would make stairs of its sides
function worldObjTurned(o){
  if(o.primitiveBox&&o.collision==='boxes'&&!o.boxRefs&&[o.roll,o.pitch,o.yaw].some(a=>Math.abs(Math.sin((a||0)*2*D2R))>1e-9))o.collision='mesh';
  worldObjSolidify(o);
}
// Give resized copies independent model files so duplicates and saved maps retain their dimensions.
function setBoxModel(o,size){
  const geo=boxGeometry(size,o.ramp);
  const lines=[],a=geo.attributes.position;
  for(let i=0;i<a.count;i++)lines.push('v '+[a.getX(i),a.getY(i),a.getZ(i)].join(' '));
  for(let i=0;i<geo.index.count;i+=3)lines.push('f '+[0,1,2].map(j=>geo.index.getX(i+j)+1).join(' '));
  const rec={id:newObjId('f'),name:o.name,files:[{name:'block.obj',data:new TextEncoder().encode(lines.join('\n')+'\n').buffer}]};
  Object.assign(o,{primitiveBox:true,fileId:rec.id,size,scale:1,units:'m'});
  worldObjects.files.set(rec.id,rec);
  worldFilePut(rec).then(ok=>{if(o.fileId===rec.id)o.unsaved=!ok;});
  showModel(o,new THREE.Mesh(geo,worldObjMats.plain));
  worldObjSolidify(o);
}
function pickWorldObj(e,select=false) {
  rayFrom(e);
  const params=raycaster.params, pt=params.Points.threshold, line=params.Line.threshold;
  params.Points.threshold=params.Line.threshold=Math.max(.002,cam.dist*8/vpEl.clientHeight);
  const hits=raycaster.intersectObject(worldObjG,true);
  raycaster.intersectObjects(bldg.map(b=>b.m),false,hits);
  params.Points.threshold=pt;params.Line.threshold=line;
  for (const h of hits) {
    if (!h.object.isMesh&&!h.object.isPoints&&!h.object.isLine) continue;
    const block=h.object.userData.cityBlock;
    if(block)return select?editCityBlock(block):block;
    let g = h.object; while (g && g.userData.worldObjId == null) g = g.parent;
    if (g) return g.userData.worldObjId;
  }
  return null;
}
function worldPointerDown(e) {
  if(partImport.active)return false;
  if(worldMotionPick(e))return true;
  if (e.button !== 0) return false;
  const h = pickHandle(e);
  if (h && worldStartDrag(h, e)) return true;
  edit.down = { x: e.clientX, y: e.clientY };
  return false;   // let the camera orbit
}
function worldPointerMove(e, orbiting) {
  if(partImport.active)return false;
  if (edit.drag) { if (e.pointerId === edit.drag.pointerId) worldDragTo(e); return true; }
  const tip = $('#pickTip');
  if (orbiting) { wedit.hover = null; tip.hidden = true; return false; }
  if (pickHandle(e)) { vpEl.style.cursor = 'grab'; wedit.hover = null; tip.hidden = true; return false; }
  const picked=pickWorldObj(e),block=picked?.cityKey?picked:null;
  const id=block?null:picked,o=worldObj(id);wedit.hover=id;
  if(block){
    wedit.hover=block;
    const r=$('.view').getBoundingClientRect();
    vpEl.style.cursor='pointer';tip.hidden=false;tip.textContent=blockLabel(block)+' · Click to edit';
    tip.style.left=(e.clientX-r.left+14)+'px';tip.style.top=(e.clientY-r.top+12)+'px';
    return false;
  }
  vpEl.style.cursor = o ? 'pointer' : '';
  tip.hidden = !o;
  if (o) { const r = $('.view').getBoundingClientRect(); tip.textContent = `${o.name} · ${o.boxes.length} boxes`; tip.style.left = (e.clientX - r.left + 14) + 'px'; tip.style.top = (e.clientY - r.top + 12) + 'px'; }
  return false;
}
function worldPointerUp(e) {
  if(partImport.active)return true;
  if (edit.drag) {
    if(e.pointerId!==edit.drag.pointerId)return true;
    const click=!edit.drag.moved;
    worldEndDrag();
    if(!click)return true;
    edit.down={x:e.clientX,y:e.clientY};
  }
  if (edit.down && Math.hypot(e.clientX - edit.down.x, e.clientY - edit.down.y) < 5) {
    rayFrom(e);
    const hit=solidVis?.isInstancedMesh&&raycaster.intersectObject(solidVis,false)[0];
    const id=pickWorldObj(e,true);
    if(hit&&(!id||id===wedit.sel)){wedit.boxIndex=hit.instanceId;worldEditSelect(wedit.sel);}
    else worldEditSelect(id);
  }
  edit.down = null; return false;
}
function worldStartDrag(h, e) {
  const o = worldObj(wedit.sel); if (!o || h.kind === 'travel') return false;
  const P0 = gizmo.position.clone(), ray = rayFrom(e), a = new THREE.Vector3(...AXES[h.axis]);
  const d = { world: true, h, o, P0, pointerId: e.pointerId, pos0: o.pos.slice(), x:e.clientX,y:e.clientY, scaleTool:wedit.tool==='scale'&&!!o.base,initialSize:Math.max(...o.size)*o.scale,handleLength:gizmo.scale.x,startRotation:o.g.quaternion.clone() };
  if (h.kind === 'move') { d.t0 = closestOnAxis(ray, P0, a); if (d.t0 == null) return false; }
  else { d.p0 = onPlane(ray, P0, a); if (!d.p0) return false; }
  if (h.kind === 'rot' && solidVis) solidVis.visible = false;   // (made solid again when it's let go)
  edit.drag = d; vpEl.setPointerCapture(e.pointerId); vpEl.style.cursor = 'grabbing';
  highlightHandle(h); return true;
}
// Update in place during a drag so the inspector keeps its scroll position.
function worldDragFields(o){
  const put=(id,value)=>{const input=document.getElementById(id);if(input)input.value=+value.toFixed(4);};
  o.pos.forEach((v,i)=>put('worldObjPos'+i,v));
  put('worldObjroll',o.roll||0);put('worldObjpitch',o.pitch||0);put('worldObjYaw',o.yaw);
  if(edit.drag?.scaleTool){
    const dims=o.size.map(v=>v*o.scale);
    put('worldObjSizeNumber',Math.max(...dims));
    dims.forEach((v,i)=>put('boxDimension'+i,v));
    $('#worldCopyDims').textContent=worldDims(o);
  }
}
function worldDragTo(e) {
  const d = edit.drag, o = d.o, fine = e.shiftKey, ray = rayFrom(e), a = new THREE.Vector3(...AXES[d.h.axis]), step = moveStep(fine);
  if(!d.moved&&Math.hypot(e.clientX-d.x,e.clientY-d.y)<3)return;
  d.moved=true;
  if (d.h.kind === 'move') {
    const t = closestOnAxis(ray, d.P0, a); if (t == null) return;
    if(d.scaleTool){
      const size=clamp(d.initialSize*Math.exp((t-d.t0)/d.handleLength*(fine?.15:1)),.005,1000);
      o.scale=size/Math.max(...o.size);rotateAroundCentre(o,d.P0);
      if(solidVis)solidVis.visible=false;
      worldDragFields(o);
      worldEditMsg('Longest side '+size.toFixed(3)+' m');
      return;
    }
    o.pos[d.h.axis] = +clamp(snapTo(d.pos0[d.h.axis] + t - d.t0, step), -5000, 5000).toFixed(4);
  } else if (d.h.kind === 'plane') {
    const p = onPlane(ray, d.P0, a); if (!p) return;
    for (let i = 0; i < 3; i++) if (i !== d.h.axis) o.pos[i] = +clamp(snapTo(d.pos0[i] + p.getComponent(i) - d.p0.getComponent(i), step), -5000, 5000).toFixed(4);
  } else {
    const p = onPlane(ray, d.P0, a); if (!p) return;
    const v0 = d.p0.clone().sub(d.P0), v1 = p.clone().sub(d.P0);
    const ang = snapTo(Math.atan2(new THREE.Vector3().crossVectors(v0, v1).dot(a), v0.dot(v1)) * R2D, fine ? 1 : 5);
    const q=new THREE.Quaternion().setFromAxisAngle(a,ang*D2R).multiply(d.startRotation);
    const r=new THREE.Euler().setFromQuaternion(q,'ZYX');
    o.roll=r.x*R2D;o.pitch=r.y*R2D;o.yaw=r.z*R2D;d.turned=true;
    rotateAroundCentre(o,d.P0);
    worldDragFields(o);
    worldEditMsg(`${o.name}: rotated ${ang}°. Its solid shape follows when you let go.`);
    return;
  }
  worldEditMoved(o);
  worldDragFields(o);
  worldEditMsg(`${o.name}: at (${o.pos.map(x => x.toFixed(2)).join(', ')}) m`);
}
function worldEndDrag() {
  const d = edit.drag; edit.drag = null; vpEl.style.cursor = ''; highlightHandle(null);
  if (!d) return;
  if(d.scaleTool&&d.moved){d.o.units='custom';worldObjSolidify(d.o);worldEditSolidShown(d.o);worldEditChanged();}
  if (d.h.kind === 'rot') { if (d.turned) worldObjTurned(d.o); worldEditSolidShown(d.o); }
  if (d.turned || d.o.pos.some((x, i) => x !== d.pos0[i])) worldEditChanged();
  worldEditRender(); worldEditMsg();
}
// Each frame (from editor.js updateEditView): the handles on the selected object, the outlines. True while editing.
function worldEditView() {
  if(wedit.on&&partImport.active){travelG.visible=gizmo.visible=selBox.visible=hoverBox.visible=false;return true;}
  if (!wedit.on) return false;
  if(worldMotionEditor.id){travelG.visible=gizmo.visible=selBox.visible=hoverBox.visible=false;return true;}
  travelG.visible = false;
  if (wedit.sel && !worldObj(wedit.sel)) worldEditSelect(null);
  const o = worldObj(wedit.sel), hv = wedit.hover?.cityKey ? wedit.hover : wedit.hover !== wedit.sel ? worldObj(wedit.hover) : null;
  const outline = (helper, x) => { helper.visible = !!x; if (x) { const b = x.lo ? x : editorBounds(x); helper.box.min.set(...b.lo); helper.box.max.set(...b.hi); } };
  outline(selBox, o); outline(hoverBox, hv);
  gizmo.visible = !!o;
  if (o) {
    gizmo.position.copy(editorPivot(o));
    gizmo.scale.setScalar(viewDist(gizmo.position) * 0.16);
    const tool=o.base?wedit.tool:'move';
    gizmo.children.forEach(ch=>{
      const group=ch.userData.group;
      if(group==='rot')ch.visible=!!o.base&&tool==='move';
      if(group==='move'){
        ch.visible=true;
        ch.getObjectByName('moveTip').visible=tool!=='scale';
        ch.getObjectByName('scaleTip').visible=tool==='scale';
      }
      if(group==='plane')ch.visible=tool==='move';
    });
  }
  return true;
}

window.addEventListener('keydown', e => {
  if (!wedit.on || partImport.active || e.defaultPrevented || e.metaKey || e.ctrlKey || e.altKey || typingIn(e.target)) return;
  if (e.code === 'Escape'&&worldMotionEditor.id){worldMotionClose();worldEditRender();e.preventDefault();return;}
  if (e.code === 'Escape' && wedit.sel) { worldEditSelect(null); e.preventDefault(); }
});
