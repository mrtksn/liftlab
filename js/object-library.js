'use strict';
// The Object library: the 3D models you imported, for the map and the drones alike. Its window has two steps: the
// gallery (here), where each object is in 3D and can be turned, and the settings (object-settings.js), where the one
// you chose or just imported is sized and placed. An entry keeps the model's files and how a new copy starts; a copy
// placed on the map or a drone has its own settings from then on.
//
// An entry: { id, fileId, name, up, units, scale, rawSize (file units), at (when it came), worldCollision, worldDetail,
// worldRotation (a map copy's start), droneDefaults, droneScale, droneUnits, droneCollision, droneDetail (a drone copy's start) }.
const objectLibrary={list:[],ready:false,deleted:new Set()};
const OBJECT_GALLERY_KEEP=16;      // models held at once; of those out of sight, the ones over this are let go (their picture stays)
const OBJECT_GALLERY_FILTER=8;     // more objects than this: a box to find one by name
const LIBRARY_REMOVED_LS='liftlab-object-library-removed';
try {objectLibrary.deleted=new Set(JSON.parse(localStorage.getItem(LIBRARY_REMOVED_LS)||'[]'));} catch (_) {}
const objectRemovedSave=()=>{try {localStorage.setItem(LIBRARY_REMOVED_LS,JSON.stringify([...objectLibrary.deleted]));}catch(_){}};
const objectClone=value=>JSON.parse(JSON.stringify(value));
const objectDims=size=>{const cm=Math.max(...size)<1;return size.map(v=>(cm?v*100:v).toFixed(cm?1:2)).join(' × ')+(cm?' cm':' m');};

/* ───────── the entries ───────── */
async function objectLibraryDb(mode,fn) {
  const db=await worldDbOpen();
  return new Promise((ok,no)=>{const tx=db.transaction('library',mode),req=fn(tx.objectStore('library'));tx.oncomplete=()=>ok(req?.result);tx.onerror=()=>no(tx.error);tx.onabort=()=>no(tx.error);});
}
function objectAsset(c) {
  return {id:c.model.fileId,fileId:c.model.fileId,name:c.name,up:c.model.up,units:c.model.units||'custom',scale:c.model.scale,rawSize:c.model.rawSize.slice()};
}
async function objectLibraryKeep(asset,rec) {
  if(rec&&!await worldFilePut(rec))throw new Error('This browser could not keep the model file. Export the map or the design to keep its copies');
  const at=objectLibrary.list.findIndex(a=>a.id===asset.id);asset.at??=Date.now();
  await objectLibraryDb('readwrite',s=>s.put(asset));
  if(at>=0)objectLibrary.list.splice(at,1,asset);else objectLibrary.list=[asset,...objectLibrary.list.filter(a=>a.id!==asset.id)];
  objectLibrary.deleted.delete(asset.id);objectRemovedSave();
  return asset;
}
async function objectLibraryRemove(asset) {   // (its file stays: copies on maps and drones are drawn from it)
  await objectLibraryDb('readwrite',s=>s.put({id:asset.id,deleted:true}));
  objectLibrary.list=objectLibrary.list.filter(a=>a.id!==asset.id);objectLibrary.deleted.add(asset.id);objectRemovedSave();
}
async function objectLibraryAdopt(c) {
  if(!objectLibrary.ready)return;   // (a design opened before the library is read: objectLibraryInit looks at it then, and its entry stays as it was saved)
  const asset=objectAsset(c);if(objectLibrary.deleted.has(asset.id)||objectLibrary.list.some(a=>a.id===asset.id))return;
  try {await objectLibraryKeep(asset); }catch(_){} // Existing placed copies remain usable without library storage.
}
async function objectLibraryInit() {
  try {const records=await objectLibraryDb('readonly',s=>s.getAll());for(const a of records)if(a.deleted)objectLibrary.deleted.add(a.id);objectLibrary.list=records.filter(a=>!a.deleted).sort((a,b)=>(b.at||0)-(a.at||0));}catch(e){designNote('Object library storage is unavailable: '+e.message);}
  objectLibrary.ready=true;
  // One-time migration retains the old templates as a backup and preserves their physical defaults.
  for(const c of partLibrary){if(objectLibrary.deleted.has(c.model.fileId)||objectLibrary.list.some(a=>a.id===c.model.fileId))continue;
    try {await objectLibraryKeep({...objectAsset(c),...objectDroneStart(c)});}catch(_){}
  }
  await objectLibraryAdoptPlaced();
}
async function objectLibraryAdoptPlaced() {
  if(!objectLibrary.ready)return;
  for(const d of fleet.drones)for(const c of d.state.cfg.comps)if(c.model)await objectLibraryAdopt(c);
  // (a built-in map's own models are on that map: the library is for what you bring)
  for(const o of worldObjects.list){if(MADE_MAPS.some(m=>o.fileId.startsWith(m.id+'-'))||objectLibrary.deleted.has(o.fileId)||objectLibrary.list.some(a=>a.id===o.fileId))continue;
    try {await objectLibraryKeep({id:o.fileId,fileId:o.fileId,name:o.name,up:o.up,units:o.units,scale:o.scale,rawSize:o.size.slice()});}catch(_){}
  }
}
// How the next copy on a drone starts: everything of this one but where it sits. It never replaces the entry's own size.
function objectDroneStart(c) {
  const defaults=objectClone(c);for(const k of ['id','parent','parentPoint','model','size'])delete defaults[k];defaults.pos=[0,0,0];
  return {droneDefaults:defaults,droneScale:c.model.scale,droneUnits:c.model.units||'custom',droneCollision:c.model.collision||'boxes',droneDetail:c.model.detail};
}
async function objectLibrarySaveCopy(c) {
  const asset={...(objectLibrary.list.find(a=>a.id===c.model.fileId)||objectAsset(c)),...objectDroneStart(c)};
  try{await objectLibraryKeep(asset);return true;}catch(e){designNote('Could not save it to the library: '+e.message);return false;}
}

/* ───────── the window ───────── */
const objectDialog={node:null,context:'drone',step:'library'};
const objectSay=text=>{const n=$('#objectImportSay');if(n)n.textContent=text||'';};
function objectLibraryOpen(context) {
  if(objectDialog.node||partImport.active||!objectLibrary.ready)return;
  objectDialogOpen(context);objectDialogStep('library');
}
function objectDialogOpen(context) {
  objectDialog.context=context;
  const file=UI.input({type:'file',id:'objectLibraryFile',accept:$('#partModelFile').accept,multiple:'',hidden:''});
  file.addEventListener('change',()=>{const files=[...file.files];file.value='';if(files.length)objectImportStart(files,context);});
  const dlg=objectDialog.node=el('dialog',{id:'objectLibraryDlg',class:'ask ui-dialog object-dialog','aria-labelledby':'objectLibraryTitle'},
    el('div',{class:'dialog-toolbar'},
      UI.button({class:'btn',id:'objectBack',onclick:objectSettingsBack},'‹ Library'),
      el('h2',{id:'objectLibraryTitle'}),
      el('div',{class:'dialog-actions'},UI.button({class:'btn primary',id:'objectLibraryImport',onclick:()=>file.click()},'Import 3D object…'),
        UI.button({class:'btn',id:'objectClose',onclick:objectDialogClose},'Close'))),
    file,el('p',{class:'note','data-design-note':'',role:'status',hidden:''}),
    el('div',{class:'object-gallery',id:'objectGallery'}),el('div',{class:'object-setup',id:'objectSetup'}),
    el('p',{class:'hint object-say',id:'objectImportSay',role:'status'}));
  dlg.addEventListener('cancel',e=>{if(e.target!==dlg)return;e.preventDefault();objectDialogClose();});
  dlg.addEventListener('close',()=>{if(objectDialog.node===dlg)objectDialogClose();});
  document.body.append(dlg);dlg.showModal();objectGlOpen();
}
function objectDialogStep(step) {
  const dlg=objectDialog.node,settings=step==='settings',map=partImport.kind==='map';objectDialog.step=step;dlg.dataset.step=step;
  $('#objectLibraryTitle').textContent=!settings?'Object library':map?'New map from the survey':'Settings';
  $('#objectGallery').hidden=settings;$('#objectSetup').hidden=!settings;$('#objectLibraryImport').hidden=settings;
  $('#objectBack').hidden=!settings||['map','copy'].includes(partImport.kind);$('#objectClose').textContent=settings?'Cancel':'Close';
  objectSay('');
  if(!settings)objectGalleryRender();
}
// Closing, whichever way: what is being set up is dropped, and everything the pictures held goes.
function objectDialogClose() {
  const dlg=objectDialog.node;if(!dlg)return;
  objectDialog.node=null;if(partImport.active)objectSessionCancel();
  objectGallery.cards.clear();objectGallery.waiting.length=0;objectGallery.seen?.disconnect();objectGallery.seen=null;
  objectGlClose();if(dlg.open)dlg.close();dlg.remove();
}

/* ───────── the gallery ───────── */
const objectGallery={cards:new Map(),waiting:[],reading:false,seen:null};   // cards: entry id → {asset, node, stage, read, seenAt}
function objectGalleryRender() {
  const box=$('#objectGallery'),list=objectLibrary.list;
  objectGallery.seen??=new IntersectionObserver(objectGallerySeen,{root:box,rootMargin:'120px'});
  if(!box.firstChild)box.append(el('div',{class:'object-find'},(()=>{
    const find=UI.input({type:'search',id:'objectFind',placeholder:'Filter by name','aria-label':'Filter objects'});find.addEventListener('input',objectGalleryFilter);return find;})()),
    el('div',{class:'object-grid',role:'list'}),el('p',{class:'hint',id:'objectNone'}));
  const grid=box.querySelector('.object-grid');
  for(const [id,card] of objectGallery.cards)if(!list.some(a=>a.id===id))objectCardRemove(card);
  for(const asset of list){
    let card=objectGallery.cards.get(asset.id);
    if(card&&(card.asset.up!==asset.up)){objectCardRemove(card);card=null;}   // (it stands another way now)
    if(!card){card=objectCard(asset);objectGallery.cards.set(asset.id,card);objectGallery.seen.observe(card.node);}
    card.asset=asset;card.name.textContent=card.name.title=asset.name;
    const drone=objectDialog.context==='drone'&&asset.droneScale;card.dims.textContent=objectDims(asset.rawSize.map(v=>v*(drone||asset.scale)));
    grid.append(card.node);
  }
  box.querySelector('.object-find').hidden=list.length<=OBJECT_GALLERY_FILTER;
  objectGalleryFilter();
}
function objectGalleryFilter() {
  const find=$('#objectFind'),q=find.closest('[hidden]')?'':find.value.trim().toLowerCase();let n=0;
  for(const c of objectGallery.cards.values()){c.node.hidden=!c.asset.name.toLowerCase().includes(q);n+=!c.node.hidden;}
  $('#objectNone').textContent=n?'':q?'No match.':'The 3D models you import are kept here: GLB, glTF, OBJ or STL.';
}
function objectCard(asset) {
  const card={asset,read:null,failed:false,seenAt:0},use=()=>{if(!card.failed)objectUseStart(card.asset,objectDialog.context);};
  card.stage=new ObjectStage({label:asset.name+', in 3D. Arrow keys turn it, + and − zoom, Enter chooses it.',page:true,onTap:use});card.stage.shown=false;card.stage.hold=true;
  card.name=el('strong',{class:'object-card__name'});card.dims=el('p',{class:'hint'});
  card.use=UI.button({class:'btn','data-object-use':asset.id,'aria-label':'Choose '+asset.name,onclick:use},'Choose');
  card.node=UI.card({class:'object-card',role:'listitem'},card.stage.node,
    el('div',{class:'object-card__foot'},el('div',{class:'object-card__text'},card.name,card.dims),card.use,
      UI.button({class:'icon-btn',title:'Remove from the library','aria-label':'Remove library object '+asset.name,onclick:()=>objectCardDrop(card)},'×')));
  return card;
}
function objectCardRemove(card) {
  objectGallery.seen?.unobserve(card.node);objectModelFree(card.read);card.read=null;card.stage.remove();card.node.remove();
  if(objectGallery.cards.get(card.asset.id)===card)objectGallery.cards.delete(card.asset.id);
}
async function objectCardDrop(card) {
  const asset=card.asset;
  try {await objectLibraryRemove(asset);}catch(e){objectSay('Could not remove it: '+e.message);return;}
  if(!objectDialog.node)return;
  objectGalleryRender();objectSay(asset.name+' removed. Copies already placed stay. ');
  $('#objectImportSay').append(UI.button({class:'ui-link object-undo',onclick:async()=>{
    try{await objectLibraryKeep(asset);if(!objectDialog.node)return;objectSay('');objectGalleryRender();}catch(e){objectSay('Could not put it back: '+e.message);}}},'Undo'));
}
// Cards come into sight and leave it: a model is read when its card is first seen, one at a time.
function objectGallerySeen(entries) {
  for(const e of entries){const card=[...objectGallery.cards.values()].find(c=>c.node===e.target);if(!card)continue;
    card.stage.shown=e.isIntersecting;
    if(!e.isIntersecting)continue;
    card.seenAt=performance.now();
    if(card.read)card.stage.draw();else if(!card.failed&&!objectGallery.waiting.includes(card))objectGallery.waiting.push(card);
  }
  objectGalleryRead();
}
async function objectGalleryRead() {
  if(objectGallery.reading)return;objectGallery.reading=true;
  try {
    for(let card;(card=objectGallery.waiting.shift());){
      const here=()=>objectGallery.cards.get(card.asset.id)===card;
      if(card.read||!here()||!card.stage.shown)continue;
      if(!card.drawn)card.stage.say('Reading…');
      try {
        const read=await objectModelRead(await objectFileRead(card.asset.fileId),card.asset.up);
        if(!here()){objectModelFree(read);continue;}
        objectCardShow(card,read);objectGalleryTrim();
      }catch(e){if(!here())continue;card.failed=true;card.use.disabled=true;card.stage.say(e.message);}
      await new Promise(ok=>setTimeout(ok));   // (a frame between two models: the page stays usable)
    }
  } finally {objectGallery.reading=false;}
}
function objectCardShow(card,read) {
  card.read=read;card.drawn=true;card.stage.hold=false;card.stage.root.add(read.base);card.stage.frame(new THREE.Vector3(),Math.hypot(...read.size)/2);
  card.stage.say(objectGl.renderer?'':'No 3D picture: this browser has no WebGL left.');
}
function objectGalleryTrim() {
  const held=[...objectGallery.cards.values()].filter(c=>c.read),away=held.filter(c=>!c.stage.shown).sort((a,b)=>a.seenAt-b.seenAt);
  for(const card of away.slice(0,Math.max(0,held.length-OBJECT_GALLERY_KEEP))){const read=objectGalleryTake(card.asset.id,card.read.up);objectModelFree(read);}
}
// The chosen card's model goes on to the settings; the card reads it again when it is next seen.
function objectGalleryTake(id,up) {
  const card=objectGallery.cards.get(id),read=card?.read;if(!read||read.up!==up)return null;
  card.stage.hold=true;card.stage.root.remove(read.base);card.read=null;return read;
}
$('#objectLibraryOpen').addEventListener('click',()=>{$('#addPartDlg').close();objectLibraryOpen('drone');});
objectLibraryInit();
