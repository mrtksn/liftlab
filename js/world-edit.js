'use strict';
// The World editor: a tab beside Simulator and FC lab (the View tabs: fc-lab-host.js viewTabs). It has the 3D view
// to itself, with the world's tools in place of the drone's: maps in the toolbar, objects and environment in the panel.
// The simulation pauses while you edit (as in the drone's edit mode); Run lets it carry on here, to try the wind, say,
// with the objects held still, and leaving the tab carries on where it was.
// The objects are picked and moved with the drone editor's handles: arrows move along one axis, squares
// within a plane, and rings rotate about each world axis. Positions snap to 5 cm (50 cm in the
// full-scale city) and turns to 5°; hold Shift for a tenth of that / 1°. New objects come from a 3D model
// file (world-objects.js), which is made solid as it's placed. Turning an object, resizing it or changing its
// detail makes it solid again; moving it just carries its solid shape along.

// tab: the World editor is open; drone: the one selected before, back when it closes; cams: where the camera was, there
// and here; on: its objects can be edited (the tab is open and the simulation waits); section: the panel's page
const wedit = { tab: false, drone: null, cams: {}, section: 'objects', on: false, sel: null, hover: null, wasRunning: false, changed: false, tool:"move",page:"Transform",showSolid:false, busy: false, say: '' };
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
    fleetSelectionUi(); worldEditSet(true);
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
function worldPage(section) {
  if (worldMotionEditor.id) return;
  wedit.section = section;
  for (const b of document.querySelectorAll('[data-world-page]')) b.setAttribute('aria-pressed', String(b.dataset.worldPage === section));
  $('#worldPageObjects').hidden = section !== 'objects'; $('#worldPageEnvironment').hidden = section === 'objects';
  $('#worldEditBar').hidden = !wedit.on || section !== 'objects';
}
for (const b of document.querySelectorAll('[data-world-page]')) b.onclick = () => worldPage(b.dataset.worldPage);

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
  worldPage(wedit.section);
  worldEditRender(); worldEditMsg();worldMotionControls();
}
// Pause, pressed in the editor: editing again, and it stays paused after the editor too
function worldEditPause() { worldEditSet(true); wedit.wasRunning = false; }
// Drones the objects were moved onto start again (at their targets, or at the start point if that's blocked too).
function worldEditClearDrones() {
  for (const d of fleet.drones) withDrone(d, () => { if (terrainNear(S.p, cReach + 0.05).some(b => b.obj != null)) resetSim(); });
}
function worldEditSelect(id) {
  if(id!==wedit.sel){wedit.page="Transform";wedit.showSolid=false;worldMotionClose();wedit.boxIndex=undefined;}
  wedit.hover=null;wedit.sel = id;
  if(id&&wedit.section!=='objects')worldPage('objects');   // (picked in the view: its settings)
  if(!worldObj(id)?.base)wedit.tool='move';
  worldObjShowSolid(wedit.showSolid ? worldObj(id) : null);
  worldEditRender(); worldEditMsg();
}
const worldEditChanged = () => { wedit.changed = true; fleetSave(); };
function worldEditMsg(text) {
  const m = $('#worldEditMsg'); if (!m) return;
  const o = worldObj(wedit.sel);
  if(worldMotionEditor.id&&o){m.textContent=`${o.name}: preview the motion with the timeline; its solid shape follows. Esc closes the animation editor.`;return;}
  const hints={move:'Drag arrows to move or rings to rotate.',scale:'Drag any axis to resize uniformly.'};
  m.textContent=text||(!o?'Select an object in the scene or add one below.':hints[wedit.tool]+' Shift for fine control.');
}
function worldTool(tool){
  if(edit.drag||worldMotionEditor.id)return;
  wedit.tool=tool;
  worldEditRender();worldEditMsg();
}
for(const button of document.querySelectorAll('#worldEditBar [data-tool]'))button.onclick=()=>worldTool(button.dataset.tool);
$('#worldFrame').onclick=()=>{const o=worldObj(wedit.sel);if(o)worldEditLookAt(o);};
window.addEventListener('keydown',e=>{
  if(!wedit.on||worldMotionEditor.id||partImport.active||typingIn(e.target)||e.metaKey||e.ctrlKey||e.altKey||document.querySelector('dialog[open]'))return;
  const tool={KeyW:'move',KeyE:'move',KeyR:'scale',KeyF:'frame'}[e.code];
  if(!tool)return;
  e.preventDefault();e.stopImmediatePropagation();
  if(!e.repeat){if(tool==='frame')$('#worldFrame').click();else worldTool(tool);}
},true);
const moveStep = fine => (bigWorld() ? 0.5 : 0.05) / (fine ? 10 : 1);

/* ───────── the panel: Objects ───────── */
// Generated scenery becomes a saved object only when selected. Keep one
// picker and one selection regardless of how the geometry was created.
function worldObjectPicker(){
  const entries=[
    ...worldObjects.list.map(o=>({id:o.id,name:o.name,position:o.pos})),
    ...terrain.city.map(b=>({id:'city:'+b.cityKey,name:b.what||'Block',position:b.lo.map((v,i)=>(v+b.hi[i])/2),block:b}))
  ];
  const counts=new Map();
  for(const e of entries)counts.set(e.name,(counts.get(e.name)||0)+1);
  const collator=new Intl.Collator(undefined,{numeric:true,sensitivity:'base'});
  for(const e of entries){
    const xyz=e.position.map(v=>+v.toFixed(2)).join(', ');
    e.label=counts.get(e.name)>1?e.name+' · '+xyz+' m':e.name;
    e.search=(e.name+' '+xyz).toLowerCase();
  }
  entries.sort((a,b)=>collator.compare(a.label,b.label));
  const select=UI.select({id:'worldObjectPicker','aria-label':'World object',disabled:!entries.length||undefined});
  const search=UI.input({type:'search',placeholder:'Filter by name or position','aria-label':'Filter world objects',hidden:true});
  const filter=UI.button({class:'btn sm','aria-expanded':'false',onclick:()=>{
    search.hidden=!search.hidden;
    filter.setAttribute('aria-expanded',String(!search.hidden));
    search.value='';populate();
    if(!search.hidden)search.focus();
  }},'Filter');
  function populate(){
    const q=search.value.trim().toLowerCase();
    const matches=entries.filter(e=>e.search.includes(q));
    select.replaceChildren(el('option',{value:'',text:!entries.length?'Empty world':q?matches.length+' matches':wedit.sel?'Clear selection':'Select an object…'}),
      ...matches.map(e=>el('option',{value:e.id,text:e.label})));
    select.value=matches.some(e=>e.id===wedit.sel)?wedit.sel:'';
    select.title=select.selectedOptions[0]?.textContent||'';
  }
  search.oninput=populate;
  select.onchange=()=>{
    const entry=entries.find(e=>e.id===select.value);
    const id=entry?.block?editCityBlock(entry.block):entry?.id||null;
    worldEditSelect(id);
    if(id)worldEditLookAt(worldObj(id));
  };
  populate();
  return el('div',{class:'we-picker'},el('div',{class:'hrow'},select,entries.length>10?filter:null),search);
}
function worldEditRender() {
  if(typeof worldSoundCapture==='function')worldSoundCapture();
  const box = $('#worldObjBody'); if (!box) return;
  const n = worldObjects.list.length+terrain.city.length;
  const selected=worldObj(wedit.sel);
  $('#worldFrame').disabled=!selected;
  for(const button of document.querySelectorAll('#worldEditBar [data-tool]')){
    button.setAttribute('aria-pressed',String(wedit.tool===button.dataset.tool));
    button.disabled=!!worldMotionEditor.id||!!(selected&&!selected.base&&button.dataset.tool!=='move');
  }
  for(const id of ['viewSim','viewLab'])$('#'+id).disabled=wedit.tab&&!!wedit.busy;   // (a model being read stays with its editor)
  $('#worldObjCount').textContent = n ? String(n) : '';
  if (!wedit.on) {
    box.replaceChildren(
      el('p',{class:'hint',text:'The simulation is running, so objects stay where they are.'}),
      UI.button({ class: 'btn', id: 'worldObjEdit', title: 'Pause the simulation (K) and edit the objects', onclick: worldEditPause }, 'Pause and edit'));
    return;
  }
  if(worldMotionEditor.id===wedit.sel&&worldObj(wedit.sel)){box.replaceChildren(worldObjFields(worldObj(wedit.sel)));return;}
  const keep = document.activeElement && box.contains(document.activeElement) ? document.activeElement.id : null;
  const file = UI.input({ type: 'file', id: 'worldObjFile', accept: '.glb,.gltf,.obj,.stl,.bin,.png,.jpg,.jpeg,.webp,.ktx2', multiple: true, hidden: true });
  file.addEventListener('change', () => { const f = file.files; if (f && f.length) worldEditImport(f); file.value = ''; });
  const kids = [
    el('div', { class: 'hrow we-add' },
      UI.button({ class: 'btn', id: 'worldObjImport', disabled: wedit.busy || maps.busy || undefined, title: 'Read a 3D model and place it here, solid', onclick: () => file.click() }, wedit.busy ? 'Reading…' : 'Import…'),
      UI.button({class:'btn',id:'createWorldBox',onclick:()=>{
        const o=createWorldBox([cam.target.x,cam.target.y,0],[1,1,1]);
        worldEditSelect(o.id);worldEditLookAt(o);
      }},'+ Box'),
      UI.button({class:'btn',id:'worldObjectLibrary',onclick:()=>objectLibraryOpen('world')},'Library…'),
      file),
    el('p', { class: 'world-obj-say', id: 'worldObjSay', role: 'status', text: wedit.say }),
  ];
  kids.unshift(worldObjectPicker());
  const o = worldObj(wedit.sel);
  if(o)kids.push(worldObjFields(o));

  box.replaceChildren(...kids);
  if (keep && document.getElementById(keep)) document.getElementById(keep).focus();
}
function solidDetailControl(value, onChange, disabled = false) {
  return el('div', { class: 'seg', role: 'group', 'aria-label': 'Solid shape detail' }, ...Object.entries(WORLD_OBJ_DETAIL).map(([key, d]) =>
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
    el('label', { class: 'world-obj-chk' }, checkbox, ' Show the solid shape'));
}
function worldObjCollisionFields(o) {
  const button=(label,onclick)=>UI.button({class:'btn sm',onclick},label);
  const hint=text=>el('p',{class:'hint',text});
  const refresh=()=>{worldEditSolidShown(o);worldEditChanged();worldEditRender();};
  const rebuild=(mode=o.collision,detail=o.detail)=>{
    if(o.boxRefs&&!confirm('Replace all edited boxes with shapes generated from the model?'))return;
    o.collision=mode;o.detail=detail;wedit.showSolid=true;
    delete o.boxRefs;wedit.boxIndex=undefined;worldObjSolidify(o);refresh();
  };
  const panel=el('div',{class:'solid-shape-controls'},el('strong',{text:'Collision geometry'}));
  const show=UI.input({type:'checkbox',id:'worldObjSolid'});
  show.checked=wedit.showSolid;
  show.onchange=()=>{wedit.showSolid=show.checked;worldEditSolidShown(o);worldEditRender();};
  panel.append(el('label',{class:'world-obj-chk'},show,' Show collision shapes'));
  if(!o.base)return panel;
  // Saved box-mode maps omit triangles. Inspect the source before offering mesh mode.
  let mesh=false,points=false;
  o.base.traverse(m=>{if(m.isMesh&&m.geometry.attributes.position?.count>=3)mesh=true;if(m.isPoints)points=true;});
  if(mesh){
    panel.append(el('div',{class:'seg',role:'group','aria-label':'Collision geometry'},
      ...[['mesh','Follows model'],['boxes','Filled boxes']].map(([key,label])=>UI.button({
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
    panel.append(UI.field({label:'Box detail'},levels),button('Generate boxes',()=>{
      if(mesh)return rebuild('boxes',detail);
      if(o.boxes.length&&!confirm('Replace existing boxes with boxes around scan points?'))return;
      generatePointBoxes(o,detail);wedit.showSolid=true;wedit.boxIndex=0;refresh();
    }));
    if(!mesh)panel.append(hint('Boxes follow occupied scan cells. Sparse scans can leave gaps. The camera path is excluded.'));
  }
  if(o.collision==='mesh'){
    panel.append(hint(o.triangles.length/9+' triangles. Generate boxes to edit individual shapes.'));
    return panel;
  }
  if(o.boxRefs)panel.append(hint('Custom boxes stay aligned with world axes. Generating again replaces manual edits.'));
  const i=Math.min(wedit.boxIndex??0,o.boxes.length-1), b=o.boxes[i];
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
  panel.append(actions);
  if(!b){panel.append(hint('No collision shapes. Add a box for a floor, wall or other solid.'));return panel;}
  const select=UI.select({'aria-label':'Collision box'},...o.boxes.map((_,j)=>el('option',{value:String(j),text:'Box '+(j+1)+' of '+o.boxes.length})));
  select.value=String(i);
  select.onchange=()=>{wedit.boxIndex=+select.value;wedit.showSolid=true;worldEditSolidShown(o);worldEditRender();};
  actions.append(select,button('Remove box',()=>change(o.boxes.filter((_,j)=>i!==j),i-1,false)));
  panel.append(hint('Show shapes and click a box to select it. Centre is relative to the object origin along world X, Y and Z. Values are in metres.'));
  for(const size of [false,true]){
    const label=size?'Size':'Centre';
    const fields=b.lo.map((lo,k)=>{
      const hi=b.hi[k],value=size?hi-lo:(hi+lo)/2;
      const input=UI.input({type:'number',class:'num',step:.01,value:String(+value.toFixed(5)),'aria-label':'Box '+label+' '+'XYZ'[k]});
      input.style.width='30%';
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
    panel.append(el('div',{class:'world-obj-row'},el('span',{class:'world-obj-lab',text:label}),el('div',{class:'world-obj-ctl'},...fields)));
  }
  return panel;
}
function worldObjFields(o) {
  if(worldMotionEditor.id===o.id)return el('div',{class:'world-obj-fields'},worldMotionFields(o),worldObjCollisionFields(o));
  const can = !!o.base, f2 = x => (+x).toFixed(2), num = (id, label, value, step, set, attrs = {}) => {
    const inp = UI.input({ type: 'number', class: 'num', id, step, value: String(value), 'aria-label': label, ...attrs });
    inp.addEventListener('change', () => { const v = parseFloat(inp.value); if (Number.isFinite(v)) { set(v); worldEditChanged(); worldEditRender(); } else inp.value = String(value); });
    inp.addEventListener('keydown', e => { if (e.key === 'Enter') inp.blur(); });
    return inp;
  };
  const row = (label, ...k) => el('div', { class: 'world-obj-row' }, el('span', { class: 'world-obj-lab', text: label }), el('div', { class: 'world-obj-ctl' }, ...k));
  const name = UI.input({ type: 'text', id: 'worldObjName', maxlength: 60, value: o.name, 'aria-label': 'Name' });
  name.addEventListener('change', () => { o.name = name.value.trim().slice(0, 60) || 'Object'; worldObjectsChanged(); worldEditChanged(); worldEditRender(); worldEditMsg(); });
  const at = [0, 1, 2].map(i => num('worldObjPos' + i, 'XYZ'[i] + ' position in metres', f2(o.pos[i]), moveStep(false), v => { o.pos[i] = clamp(v, -5000, 5000); worldEditMoved(o); }));
  const turn = num('worldObjYaw', 'Turn in degrees', Math.round(o.yaw * 10) / 10, 5, v => { const centre=editorPivot(o);o.yaw = ((v % 360) + 540) % 360 - 180; rotateAroundCentre(o,centre);worldObjSolidify(o); worldEditSolidShown(o); }, { disabled: !can || undefined });
  const scale=objectScaleField({id:'worldObjSize',numberId:'worldObjSizeNumber',disabled:!can,get:()=>Math.max(...o.size)*o.scale,set:n=>{
    const centre=editorPivot(o);
    const ratio=n/(Math.max(...o.size)*o.scale);o.scale*=ratio;o.units='custom';o.h*=ratio;
    o.boxes=o.boxes.map(b=>({lo:b.lo.map(v=>v*ratio),hi:b.hi.map(v=>v*ratio)}));
    if(o.triangles)o.triangles=o.triangles.map(v=>v*ratio);
    rotateAroundCentre(o,centre);worldObjectsChanged();worldEditSolidShown(o);worldEditChanged();
    o.pos.forEach((v,i)=>{$("#worldObjPos"+i).value=+v.toFixed(4);});
    const inspector=$('#worldObjSolid')?.closest('.solid-shape-controls');
    if(o.primitiveBox)o.size.forEach((v,i)=>{$('#boxDimension'+i).value=+(v*o.scale).toFixed(5);});
    if(inspector)inspector.replaceWith(worldObjCollisionFields(o));
    $('#worldCopyDims').textContent=o.size.map(v=>(v*o.scale).toFixed(2)).join(' × ')+' m (width × depth × height)';
  }});
  const dims = o.size.map(x => x * o.scale);
  const notes = [];
  if (o.coarsened) notes.push(`${WORLD_OBJ_DETAIL[o.detail].label} would make more than ${WORLD_OBJ_MAX_BOXES} boxes: it's ${WORLD_OBJ_DETAIL[o.coarsened].label.toLowerCase()}.`);
  if (o.missing) notes.push('Its model file isn\'t in this browser, so it\'s drawn as its solid shape. It can be moved, not turned or resized.');
  if (o.unsaved) notes.push('This browser couldn\'t keep the model file: next time the object is drawn as its solid shape.');

  return el('div', { class: 'world-obj-fields' },
    row('Name', name),
    el('div',{class:'seg we-tabs',role:'group','aria-label':'Object properties'},...['Transform','Collision','Animation'].map(page=>UI.button({
      'data-page':page,'aria-pressed':String(wedit.page===page),onclick:()=>{
        wedit.page=page;wedit.showSolid=page==='Collision';worldEditSolidShown(o);worldEditRender();
      }
    },page))),
    el('div',{class:'we-transform',hidden:wedit.page!=='Transform'||undefined},
    el('div',{class:'we-axes','aria-hidden':'true'},...['X','Y','Z'].map(text=>el('b',{text}))),
    row('Position', ...at, el('span', { class: 'unit', text: 'm' })),
    row('Rotation', ...['roll','pitch'].map((key,i)=>num('worldObj'+key,'XYZ'[i]+' rotation in degrees',+(o[key]||0).toFixed(2),5,v=>{
      const centre=editorPivot(o);o[key]=v%360;rotateAroundCentre(o,centre);worldObjSolidify(o);worldEditSolidShown(o);
    },{disabled:!can||undefined})), turn, el('span', { class: 'unit', text: '°' })),
    o.primitiveBox?row('W × D × H',...dims.map((v,i)=>num('boxDimension'+i,['Width','Depth','Height'][i]+' in metres',+v.toFixed(5),.05,n=>{
      if(n<.005||n>1000)return;
      if(o.boxRefs&&!confirm('Resize the box and replace its custom collision shapes?'))return;
      const size=dims.slice();size[i]=n;
      delete o.boxRefs;wedit.boxIndex=undefined;
      setBoxModel(o,size);worldEditSolidShown(o);
    },{min:.005,max:1000})),el('span',{class:'unit',text:'m'})):null,
    scale.node,
    el('p', { class: 'hint world-obj-dims', id:'worldCopyDims', text: `${dims.map(f2).join(' × ')} m (width × depth × height)` }),
    ),
    wedit.page==='Collision'?worldObjCollisionFields(o):null,
    wedit.page==='Animation'?worldMotionFields(o):null,
    ...notes.map(t => el('p', { class: 'hint world-obj-note', text: t })),
    el('div', { class: 'hrow world-obj-acts' },
      UI.button({ class: 'btn sm', title: 'Place the object on the ground', onclick: () => { o.pos[2] -= editorBounds(o).lo[2]; worldEditMoved(o); worldEditChanged(); worldEditRender(); } }, 'Place on ground'),
      UI.button({ class: 'btn sm', title: 'Another one beside it', onclick: () => { const c = worldObjDuplicate(o); worldEditChanged(); worldEditSelect(c.id); } }, 'Duplicate'),
      UI.button({ class: 'btn sm', id: 'worldObjRemove', title: 'Take it out of the world', onclick: () => { if (!confirm(o.cityKey?`Restore the original city block and discard edits to ${o.name}?`:`Remove ${o.name} from the world?`)) return; worldObjRemove(o); worldEditChanged(); worldEditSelect(null); } }, o.cityKey?'Restore city block':'Remove')));
}
function worldEditMoved(o) { if(o.animation){worldMotionApply(o,0);worldMotionGuides();}else placeGroup(o); worldObjectsChanged(); if (solidVis) solidVis.position.set(...o.pos); }
function worldEditSolidShown(o) { worldObjShowSolid(wedit.showSolid && wedit.sel === o.id ? o : null); }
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
function worldEditLookAt(o) {
  const b = editorBounds(o), c = new THREE.Vector3((b.lo[0] + b.hi[0]) / 2, (b.lo[1] + b.hi[1]) / 2, (b.lo[2] + b.hi[2]) / 2);
  cam.target.copy(c); cam.pan.set(0, 0, 0); cam.dist = clamp(Math.max(...sub(b.hi, b.lo)) * 2.2, 0.6, maxDist()); cam.anim = null;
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
function createWorldBox(pos,size,block){
  const o={id:newObjId('o'),cityKey:block?.cityKey,name:block?.what||'Box',pos,size,yaw:0,scale:1,units:'m',up:'z',detail:'medium',collision:'boxes',boxes:[]};
  objGroup(o);worldObjects.list.push(o);setBoxModel(o,size);worldEditChanged();
  return o;
}
// Give resized copies independent model files so duplicates and saved maps retain their dimensions.
function setBoxModel(o,size){
  const geo=new THREE.BoxGeometry(...size).translate(0,0,size[2]/2);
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
    $('#worldCopyDims').textContent=dims.map(v=>v.toFixed(2)).join(' × ')+' m (width × depth × height)';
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
  if (d.h.kind === 'rot') { if (d.turned) worldObjSolidify(d.o); worldEditSolidShown(d.o); }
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
worldEditRender();
