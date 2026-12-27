'use strict';
// The maps: the ones built in (three laid out by the code, terrain.js, and those that come as map files, defaults/maps), and
// those saved in this browser. The Map tab of the Map editor lists, opens, makes, renames,
// saves and deletes them; the Simulator's toolbar only opens one. (In the code the open map is still `world…`, and so it
// is in what browsers and map files already hold.)
// A saved map owns a complete snapshot and copies of its model files in IndexedDB.
// Portable JSON embeds those files as base64; active fleet/drone data is never replaced.
const MAP_FORMAT = 'liftlab-map', MAP_MAX_BYTES = 128 * 1024 * 1024;
// current: the open map's id, null for a built-in one; title: the name of an open one that couldn't be kept here
const maps = { list: [], current: null, title: '', ready: false, busy: false, db: null };
// The map files LiftLab ships: read when one is opened. They open like a saved map, but stay as they come: Save as… keeps changes.
const MADE_MAPS = LL_DEFAULTS.maps.map(m => ({ ...m, id: 'made-' + m.id, file: `defaults/maps/${m.id}.liftlab-map.json?v=${m.v}`, made: true, world: null, files: [], sounds: [] }));
async function mapMade(m) {
  if (m.world) return m;
  const r = await fetch(m.file); if (!r.ok) throw new Error(`“${m.name}” could not be loaded (${r.status})`);
  const d = mapDecode(await r.json(), id => `${m.id}-${id}`);   // (the same names for its models each time: the browser keeps them once)
  return Object.assign(m, { world: d.world, files: d.files, sounds: d.sounds });
}
const mapSnapshot = () => ({ map: { kind: terrain.kind, seed: terrain.seed }, objects: worldObjectsSnapshot(), seeds: { ...worldSeeds }, environment: { ...envr } });
function mapSay(t) { $('#mapSay').textContent = t; }
function mapDbOpen() {
  if (!maps.db) maps.db = new Promise((ok, no) => {
    const r = indexedDB.open('liftlab-maps', 1);
    r.onupgradeneeded = () => r.result.createObjectStore('maps', { keyPath: 'id' });
    r.onsuccess = () => ok(r.result); r.onerror = () => no(r.error);
  }).catch(e => { maps.db = null; throw e; });
  return maps.db;
}
async function mapDbDo(mode, fn) {
  const db = await mapDbOpen();
  return new Promise((ok, no) => {
    const t = db.transaction('maps', mode), r = fn(t.objectStore('maps'));
    t.oncomplete = () => ok(r.result); t.onerror = () => no(t.error); t.onabort = () => no(t.error);
  });
}
async function mapsInit() {
  try { maps.list = await mapDbDo('readonly', s => s.getAll()); }
  catch (e) { mapSay('Saved maps are unavailable in this browser. You can still export and import map files.'); }
  maps.ready = true;
  if (!mapCurrent()) maps.current = null;
  mapUiSync();
  const m = mapCurrent(); if (m?.made) mapMade(m).then(mapStateSync, () => {});   // (to tell whether it was changed)
}
const mapById = id => maps.list.find(m => m.id === id) || MADE_MAPS.find(m => m.id === id);
const mapCurrent = () => mapById(maps.current);
const mapKept = () => { const m = mapCurrent(); return m?.made ? undefined : m; };   // (the open one, if it is a saved one)
const mapTitle = () => mapCurrent()?.name || maps.title || TERRAINS[terrain.kind].label;
const mapsBusy = () => maps.busy || wedit.busy || worldSounds.uploads>0 || !maps.ready;
// What makes a map itself, to tell whether the open one was changed. What follows from the rest (solid shapes read from
// a file, its size) is left out, and what an older map doesn't say is as it is by default.
function mapSig(w) {
  const env = w.environment || {}, seeds = w.seeds || {};
  return JSON.stringify([w.map.kind, w.map.seed, SEED_KEYS.map(k => seeds[k] ?? DEFAULT_SEEDS[k]), Object.keys(DEFAULT_ENVIRONMENT).map(k => env[k] ?? DEFAULT_ENVIRONMENT[k]),
    w.objects.map(o => [o.id, o.cityKey || '', o.name, o.fileId, o.pos, o.yaw || 0, o.roll || 0, o.pitch || 0, o.scale, o.up, o.collision || 'boxes', o.detail, o.primitiveBox ? o.size : 0, o.ramp ? 1 : 0, o.grip ?? null, o.boxRefs || 0, o.animation ? worldMotionValidate(o.animation) : 0])]);
}
// Something of the open map would be lost if another took its place
function mapChanged() { const m = mapCurrent(); return m ? !!m.world && mapSig(m.world) !== mapSig(mapSnapshot()) : worldObjects.list.length > 0; }
function mapUiSync() {
  const sel = $('#terrainSel'), current = mapCurrent(), kept = mapKept(), busy = mapsBusy();
  const signature = JSON.stringify(maps.list.map(m => [m.id, m.name]));
  if (sel.dataset.maps !== signature) {
    sel.replaceChildren(el('optgroup', { label: 'Built-in maps' }, ...Object.entries(TERRAINS).map(([k, m]) => el('option', { value: k, text: m.label })), ...MADE_MAPS.map(m => el('option', { value: m.id, text: m.name }))));
    if (maps.list.length) sel.append(el('optgroup', { label: 'Saved maps' }, ...mapsByName().map(m => el('option', { value: m.id, text: m.name }))));
    sel.dataset.maps = signature;
  }
  sel.value = current ? current.id : terrain.kind;
  sel.disabled = busy;
  $('#terrainNew').disabled = busy || terrain.kind === 'open';
  for (const id of ['newMap', 'mapImport', 'mapSaveAs', 'mapExport', 'mapReset']) $('#' + id).disabled = busy;
  $('#mapSave').disabled = busy || !kept;
  mapListRender(busy);
  const name = $('#mapName'), of = current?.id || '';
  if (document.activeElement !== name || name.dataset.map !== of) { name.value = mapTitle(); name.dataset.map = of; }   // (not while it's typed in)
  name.disabled = !kept;
  setText($('#mapBarName'), mapTitle());
  mapStateSync();
}
const mapsByName = () => maps.list.slice().sort((a, b) => a.name.localeCompare(b.name, undefined, { numeric: true, sensitivity: 'base' }));
function mapListRender(off) {
  const open = maps.current || terrain.kind, when = t => new Date(t).toLocaleString([], { day: 'numeric', month: 'short', hour: '2-digit', minute: '2-digit' });
  const row = (id, tag, name, sum, del) => ({ id, attrs: { 'data-map': id }, tag, name, sum, on: id === open, off, pick: () => mapOpen(id), del });
  worldListRender($('#mapList'), [
    ...Object.entries(TERRAINS).map(([k, m]) => row(k, 'Built in', m.label, m.about)),
    ...MADE_MAPS.map(m => row(m.id, 'Built in', m.name, m.about)),
    ...mapsByName().map(m => { const n = m.world.objects.length;
      return row(m.id, 'Saved', m.name, [m.world.map.kind !== 'open' && TERRAINS[m.world.map.kind].label, `${n} object${n === 1 ? '' : 's'}`, m.at && when(m.at)].filter(Boolean).join(' · '), { label: 'Delete ' + m.name, title: 'Delete', run: () => mapDelete(m.id) }); }),
  ], 'Maps', 'Filter by name');
  $('#mapCount').textContent = maps.list.length ? maps.list.length + ' saved' : '';
}
// "Unsaved changes", as the airframe's design says it. Kept up while the Map tab shows (fleet.js fleetSave calls it).
function mapStateSync() {
  if (!wedit.tab || !UI_PANELS.active('world-map')) return;
  const current = mapCurrent(), changed = mapChanged();
  setText($('#mapState'), mapKept() ? (changed ? 'unsaved changes' : 'saved') : changed || !current && maps.title ? 'not saved' : 'built in');
  $('#mapKeep').hidden = !!mapKept();
}
let mapStateT = 0;
function mapStateSoon() { clearTimeout(mapStateT); mapStateT = setTimeout(mapStateSync, 150); }
async function mapTask(fn) {
  if (maps.busy || wedit.busy || worldSounds.uploads>0 || edit.drag || !maps.ready) { mapUiSync(); return false; }
  maps.busy = true; mapUiSync(); worldEditRender();
  try { await fn(); return true; }
  catch (e) { mapSay('Could not complete the map operation: ' + (e.message || e)); return false; }
  finally { maps.busy = false; mapUiSync(); worldEditRender(); }
}
async function mapCollect(name) {
  await Promise.all(worldObjects.list.map(o => o.reading));   // (a big mesh's surface comes with its file)
  const world = mapSnapshot(), files = [];
  for (const id of new Set(world.objects.map(o => o.fileId))) {
    const rec = worldObjects.files.get(id) || await worldFileGet(id);
    if (rec) files.push(rec);
  }
  const sounds=[];for(const id of worldSoundRefs(world.objects)){const a=await worldSoundAsset(id);if(!a)throw new Error('A sound file is missing; upload a replacement before saving or exporting');sounds.push(a);}
  return { name, world, files, sounds };
}
const mapMissing = m => new Set(m.world.objects.filter(o => !m.files.some(f => f.id === o.fileId)).map(o => o.fileId)).size;
const mapModelNote = m => mapMissing(m) ? ' Some original model files are missing; those objects keep their solid shapes but cannot be turned or resized.' : '';
// Keeps what is here now: in the open map, or as another one
async function mapSave(name = mapTitle(), another = !mapKept()) {
  return mapTask(async () => {
    const current = another ? null : mapKept();
    const m = { ...await mapCollect(unusedMapName(name, current?.id)), id: current?.id || newObjId('map-'), at: Date.now() };
    await mapDbDo('readwrite', s => s.put(m));
    maps.list = [m, ...maps.list.filter(x => x.id !== m.id)]; maps.current = m.id; maps.title = '';
    fleetSave(); mapSay(`Saved “${m.name}” in this browser.` + mapModelNote(m));
  });
}
function mapRename(name) {
  const m = mapKept(); name = name.trim();
  if (!m || !name || name === m.name || maps.busy) return mapUiSync();
  const was = m.name; m.name = unusedMapName(name, m.id); mapUiSync(); mapSay(`“${was}” is now “${m.name}”.`);
  mapDbDo('readwrite', s => s.put(m)).catch(e => { m.name = was; mapUiSync(); mapSay('Could not rename the map: ' + (e.message || e)); });
}
// Before another map takes this one's place: what isn't saved is saved, dropped, or kept open. Resolves true to go ahead.
async function mapLeave(next) {
  if (!mapChanged()) return true;
  const m = mapKept();
  return askSaveFirst({ title: 'Save this map first?', name: m ? m.name : unusedMapName(mapTitle()), untitled: 'Untitled map', save: name => mapSave(name),
    why: (m ? `You changed “${m.name}” since you last saved it.` : mapCurrent() ? `You changed ${mapTitle()} and haven’t saved it.` : `You added objects to ${mapTitle()} and haven’t saved them.`) + ` ${next} takes its place.` });
}
async function mapApply(m, id) {
  if (!fleetCanSelect()) throw new Error('Finish the current drone operation before switching maps');
  // Copies in each map outlive deletion of objects from the active world.
  let kept = true;
  for (const f of m.files) { worldObjects.files.set(f.id, f); if (!await worldFilePut(f)) kept = false; }
  for(const a of m.sounds||[]){worldSoundAssetValidate(a);worldSounds.files.set(a.id,a);worldSounds.failed.delete(a.id);worldSounds.assets.set(a.id,{id:a.id,name:a.name,type:a.type,duration:a.duration});try{await worldDbDo('readwrite',s=>s.put(a),'audio');}catch{kept=false;}}
  worldEditSelect(null); wedit.hover = null;
  worldObjectsRestore(m.world.objects);
  if(typeof objectLibraryAdoptPlaced === "function")await objectLibraryAdoptPlaced();
  maps.current = id; maps.title = id ? '' : m.name || '';
  replayWorldChanged();
  applyWorld({ ...m.world, terrain: m.world.map, environment: { ...DEFAULT_ENVIRONMENT, ...m.world.environment } });
  fleetIntoRoom(); userWorldReset(); fleetSave();
  if (wedit.on) wedit.changed = false;
  worldEditRender(); worldEditMsg();
  mapSay(`Opened “${m.name || TERRAINS[m.world.map.kind].label}”: every flight started again.` + mapModelNote(m) + (kept ? '' : ' Model or sound files could not be kept for reload; save or export the map.'));
  return kept;
}
// A built-in map as it comes: no objects. The environment and the seeds stay as they are.
const mapBuiltIn = (kind, w = {}) => ({ name: '', world: { ...mapSnapshot(), map: { kind, seed: terrain.seed }, objects: [], ...w }, files: [] });
async function mapSelect(value) {
  return mapTask(async () => {
    if (TERRAINS[value]) return mapApply(mapBuiltIn(value), null);
    const m = mapById(value);
    if (!m) throw new Error('This saved map is unavailable');
    await mapApply(m.made ? await mapMade(m) : m, m.id);
  });
}
// Picked by a person, in the Map tab or the toolbar
async function mapOpen(value) {
  if (value === (maps.current || terrain.kind)) return true;
  const name = TERRAINS[value]?.label || mapById(value)?.name;
  if (!await mapLeave(`“${name}”`) || !await mapSelect(value)) { mapUiSync(); return false; }
  if (wedit.on && worldObjects.list.length === 1) { const o = worldObjects.list[0]; worldEditSelect(o.id); worldEditLookAt(o); }   // (a room: in sight, as when the editor opens)
  else if (wedit.on) worldEditLookAtAll();
  return true;
}
// The open map as it was: as it was last saved, or as it comes when it's built in
async function mapReset() {
  const m = mapCurrent(), n = worldObjects.list.length;
  if (m ? mapChanged() && !confirm(m.made ? `Put ${m.name} back as it comes? Your changes to it are lost.` : `Put “${m.name}” back as you last saved it? Your changes since then are lost.`)
    : n && !confirm(`Put ${mapTitle()} back as it comes? ${n === 1 ? 'The object' : 'All ' + n + ' objects'} in it that you haven’t saved will be lost.`)) return false;
  return mapTask(async () => {
    const original = { map: { kind: terrain.kind, seed: 1 }, seeds: { ...DEFAULT_SEEDS }, environment: { ...DEFAULT_ENVIRONMENT } };
    if (m) await mapApply(m.made ? await mapMade(m) : m, m.id);
    else if (n || terrain.seed !== 1 || maps.title) await mapApply(mapBuiltIn(terrain.kind, original), null);
    else applyWorld({ ...original, terrain: original.map });   // (the environment and seeds alone: the flights carry on)
    mapSay(m && !m.made ? `“${m.name}” is as you last saved it.` : `${mapTitle()} is as it comes.`);
  });
}
async function mapDelete(id) {
  const m = maps.list.find(m => m.id === id); if (!m) return false;
  const open = m.id === maps.current, next = m.world.map.kind;
  if (!confirm(`Delete “${m.name}”? This can’t be undone.` + (open ? ` ${TERRAINS[next].label} opens in its place.` : ''))) return false;
  return mapTask(async () => {
    if (open && !fleetCanSelect()) throw new Error('Finish the current drone operation first');
    await mapDbDo('readwrite', s => s.delete(m.id)); maps.list = maps.list.filter(x => x.id !== m.id);
    if (open) await mapApply(mapBuiltIn(next), null);
    mapSay(`Deleted “${m.name}”.` + (open ? ` ${TERRAINS[next].label} is open: every flight started again.` : ''));
  });
}
function mapEncode(buffer) {
  const bytes = new Uint8Array(buffer); let s = '';
  for (let i = 0; i < bytes.length; i += 32768) s += String.fromCharCode(...bytes.subarray(i, i + 32768));
  return btoa(s);
}
async function mapExport() {
  return mapTask(async () => {
    const m = await mapCollect(mapTitle());
    const json = JSON.stringify({ format: MAP_FORMAT, version: 1, ...m, sounds:m.sounds.map(a=>({...a,data:mapEncode(a.data)})), files: m.files.map(f => ({ id: f.id, name: f.name, files: f.files.map(a => ({ name: a.name, data: mapEncode(a.data) })) })) });
    const blob = new Blob([json], { type: 'application/json' });
    if (blob.size > MAP_MAX_BYTES) throw new Error('The map file exceeds the 128 MB import limit');
    const url = URL.createObjectURL(blob), a = document.createElement('a');
    a.href = url; a.download = (m.name.replace(/[^a-z0-9_-]+/gi, '-').replace(/^-|-$/g, '') || 'map') + '.liftlab-map.json';
    a.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
    mapSay(`Exported “${m.name}”.` + mapModelNote(m));
  });
}
// Validate the entire document before storing or changing the active world.
// keep: the ids its models and sounds get, from those in the file; else new ones
function mapDecode(doc, keep) {
  const bad = t => { throw new Error('Invalid map file: ' + t); };
  if (!doc || doc.format !== MAP_FORMAT || doc.version !== 1) bad('expected a LiftLab map, version 1');
  const w = doc.world;
  const seed = v => Number.isInteger(v) && v >= 1 && v <= 0xFFFFFFFF;
  const vec = (a, limit, nonnegative = false) => Array.isArray(a) && a.length === 3 && a.every(v => Number.isFinite(v) && Math.abs(v) <= limit && (!nonnegative || v >= 0));
  if (!w || !Object.hasOwn(TERRAINS, w.map?.kind) || !seed(w.map.seed)) bad('map layout or seed');
  if (!w.seeds || !SEED_KEYS.every(k => seed(w.seeds[k]))) bad('random seeds');
  // Slider endpoints are hints: typed wind, heading, spread and temperature can exceed them.
  const ranges = { wind: [0, Infinity], windDir: [-Infinity, Infinity], turb: [0, 1], spread: [0, Infinity], texture: [0, 1], light: [0, 1], ambient: [-Infinity, Infinity], pressure: [20000, 120000], grip: [0, Infinity], rotorSamples: [1, 5] }, environment = {};
  for (const k of Object.keys(DEFAULT_ENVIRONMENT)) {
    if (k === 'fields') { try { environment.fields = worldFieldsDecode(w.environment?.fields ?? DEFAULT_ENVIRONMENT.fields); } catch (e) { bad('environment: ' + e.message); } continue; }
    const v = w.environment?.[k] ?? (['grip', 'structure'].includes(k) ? DEFAULT_ENVIRONMENT[k] : undefined);   // (a map from before it: as it was then)
    if (typeof DEFAULT_ENVIRONMENT[k] === 'boolean' ? typeof v !== 'boolean' : !Number.isFinite(v) || v < ranges[k][0] || v > ranges[k][1]) bad('environment: ' + k);
    if (k === 'rotorSamples' && ![1, 5].includes(v)) bad('rotor sampling');
    environment[k] = v;
  }
  if (!Array.isArray(w.objects) || w.objects.length > 1000) bad('object list');
  const ids = new Set(); let boxes = 0;
  const objects = w.objects.map(o => {
    if (!o || typeof o.id !== 'string' || !o.id || ids.has(o.id) || typeof o.fileId !== 'string' || !vec(o.pos, 5000) || !vec(o.size, 1e7, true) || !Number.isFinite(o.yaw) || Math.abs(o.yaw) > 360 || !Number.isFinite(o.scale) || o.scale <= 0 || o.scale > 1e5 || !Number.isFinite(o.h) || o.h < 0 || !Object.hasOwn(WORLD_OBJ_DETAIL, o.detail) || !['y', 'z'].includes(o.up)) bad('object transform');
    validateCollisionGeometry(o.collision,o.triangles);worldMotionValidate(o.animation);
    ids.add(o.id);
    if (!Array.isArray(o.boxes) || o.boxes.length % 6 || o.boxes.length > 36000 || (boxes += o.boxes.length / 6) > 600000 || !o.boxes.every(x => Number.isFinite(x) && Math.abs(x) <= 1e6)) bad('solid shapes');
    for (let i = 0; i < o.boxes.length; i += 6) for (let k = 0; k < 3; k++) if (o.boxes[i + k] > o.boxes[i + k + 3]) bad('solid shape bounds');
    checkBoxRefs(o);
    if(![o.roll??0,o.pitch??0].every(v=>Number.isFinite(v)&&Math.abs(v)<=360))bad('object rotation');
    if (o.grip != null && gripKept(o.grip) === undefined) bad('object grip');
    return {primitiveBox:o.primitiveBox===true,...(o.ramp===true?{ramp:true}:{}),cityKey:typeof o.cityKey==="string"?o.cityKey:undefined,roll:o.roll||0,pitch:o.pitch||0,boxRefs:o.boxRefs?.map(r=>r.slice()), id: o.id, fileId: o.fileId, name: String(o.name || 'Object').slice(0, 60), pos: o.pos.slice(), size: o.size.slice(), yaw: o.yaw, scale: o.scale, h: o.h, up: o.up, units: Object.hasOwn(WORLD_OBJ_UNITS, o.units) ? o.units : 'custom', detail: o.detail, collision:o.collision || "boxes", ...(o.grip == null ? {} : { grip: o.grip }), ...(o.collision === "mesh" ? {triangles:o.triangles.slice()} : {}), boxes: o.boxes.slice(), ...(o.animation?{animation:worldMotionValidate(o.animation)}:{}) };
  });
  if (!Array.isArray(doc.files) || doc.files.length > objects.length) bad('model files');
  const fileIds = new Set(); let bytes = 0;
  const files = doc.files.map(f => {
    if (!f || typeof f.id !== 'string' || fileIds.has(f.id) || !objects.some(o => o.fileId === f.id) || !Array.isArray(f.files) || !f.files.length || f.files.length > 500) bad('model file group');
    fileIds.add(f.id); const names = new Set();
    const parts = f.files.map(p => {
      if (!p || typeof p.name !== 'string' || !p.name || p.name.length > 256 || names.has(p.name) || typeof p.data !== 'string' || p.data.length % 4 || !/^[A-Za-z0-9+/]*={0,2}$/.test(p.data)) bad('embedded model data');
      names.add(p.name); bytes += p.data.length * 3 / 4; if (bytes > MAP_MAX_BYTES) bad('model files exceed 128 MB');
      const s = atob(p.data), data = new Uint8Array(s.length); for (let i = 0; i < s.length; i++) data[i] = s.charCodeAt(i);
      return { name: p.name, data: data.buffer };
    });
    if (!parts.some(p => Object.hasOwn(WORLD_OBJ_FORMATS, extOf(p.name)))) bad('missing 3D model');
    // Imported identifiers cannot overwrite model files belonging to another local map.
    const id = keep ? keep(f.id) : newObjId('f'); for (const o of objects) if (o.fileId === f.id) o.fileId = id;
    return { id, name: String(f.name || parts[0].name).slice(0, 256), files: parts };
  });
  const refs=new Set(worldSoundRefs(objects)),soundIds=new Set();if(!Array.isArray(doc.sounds??[])||(doc.sounds??[]).length>refs.size)bad('sound file list');
  const sounds=(doc.sounds??[]).map(a=>{
    if(!a||soundIds.has(a.id)||!refs.has(a.id)||typeof a.data!=='string'||a.data.length%4||!a.data.length||a.data.length>Math.ceil(WORLD_SOUND_MAX_BYTES/3)*4||!/^[A-Za-z0-9+/]*={0,2}$/.test(a.data))bad('embedded sound data');
    soundIds.add(a.id);bytes+=a.data.length*3/4;if(bytes>MAP_MAX_BYTES)bad('embedded files exceed 128 MB');
    const raw=atob(a.data),data=Uint8Array.from(raw,c=>c.charCodeAt(0)).buffer;worldSoundAssetValidate({...a,data});
    const id=keep?keep(a.id):newObjId('snd-');for(const o of objects)for(const cue of Object.values(o.animation?.sounds||{}))if(cue.fileId===a.id)cue.fileId=id;
    return {id,name:a.name,type:a.type,duration:a.duration,data};
  });
  if(soundIds.size!==refs.size)bad('missing sound files');
  return { name: String(doc.name || 'Imported map').trim().slice(0, 60) || 'Imported map', world: { map: { kind: w.map.kind, seed: w.map.seed }, seeds: Object.fromEntries(SEED_KEYS.map(k => [k, w.seeds[k]])), environment, objects }, files, sounds };
}
async function mapImport(file) {
  return mapTask(async () => {
    if (file.size > MAP_MAX_BYTES) throw new Error('The map file exceeds 128 MB');
    const m = { ...mapDecode(JSON.parse(await file.text())), id: newObjId('map-'), at: Date.now() };
    await worldSoundPrepare(m.sounds);
    // Import still works when browser storage is unavailable; report that saving failed.
    let saved = true;
    try { await mapDbDo('readwrite', s => s.put(m)); maps.list.unshift(m); }
    catch (e) { saved = false; }
    const kept=await mapApply(m, saved ? m.id : null);
    mapSay(`Imported “${m.name}”. ` + (saved ? 'It is saved in this browser.' : 'This browser could not save the map; keep the imported file.') + mapModelNote(m) + (kept?'':' Original model or sound files could not be kept separately for reload; keep the saved or exported map.'));
  });
}
$('#mapSave').addEventListener('click', () => mapSave());
$('#mapName').addEventListener('change', e => mapRename(e.target.value));
$('#mapName').addEventListener('keydown', e => { if (e.key === 'Enter') { e.preventDefault(); e.target.blur(); } });
$('#mapSaveAs').addEventListener('click', () => { $('#mapSaveName').value = unusedMapName(mapTitle()); $('#mapSaveDlg').showModal(); $('#mapSaveName').select(); });
$('#mapSaveForm').addEventListener('submit', e => { e.preventDefault(); $('#mapSaveDlg').close(); mapSave($('#mapSaveName').value, true); });
$('#mapExport').addEventListener('click', mapExport);
$('#mapReset').addEventListener('click', mapReset);
$('#mapImport').addEventListener('click', () => $('#mapFile').click());
$('#mapFile').addEventListener('change', async e => { const file = e.target.files[0]; e.target.value = ''; if (file && await mapLeave('The map in the file')) mapImport(file); });
document.addEventListener('docklayout', mapStateSync);

// A name no other map has (id: the map it is for, whose own name doesn't count)
function unusedMapName(label, id) {
  return freeName(label, [...maps.list.filter(m=>m.id!==id).map(m=>m.name),...MADE_MAPS.map(m=>m.name),...Object.values(TERRAINS).map(t=>t.label)], 'Untitled map');
}

// The new map is kept before it opens, so a failure leaves the open one alone. (What was changed in that one was asked
// about before: mapLeave.)
async function createMap(label,objects=[],files=[]) {
  const ok=await mapTask(async()=>{
    if(!fleetCanSelect()) throw Error('Finish the current edit first.');
    const m={id:newObjId('map-'),name:unusedMapName(label),at:Date.now(),files,sounds:[],
      world:{...mapSnapshot(),map:{kind:'open',seed:1},objects}};
    await mapDbDo('readwrite',s=>s.put(m));
    maps.list.unshift(m);
    if(!worldTabSet(true)) throw Error('The map is saved. Open it when the current edit ends.');
    await mapApply(m,m.id);
    if(objects.length){
      const room=worldObj(objects[0].id);
      worldEditSelect(room.id);
      worldEditLookAt(room);
    }
  });
  if(!ok) throw Error($('#mapSay').textContent || 'Finish the current edit before making a map.');
}

// A survey's room as a map of its own; false when the open map keeps its place
async function createSurveyMap(c,generation){
  if(!await mapLeave(`“${c.name}”`)||generation!==partImport.generation)return false;
  const asset=objectAsset(c), rec=worldObjects.files.get(asset.fileId);
  const {base,size}=standModel(await parseModel(rec),asset.up);
  if(generation!==partImport.generation){disposeGroup(base);return false;}
  // Flights start at the map's origin: the room stands with its take-off place there, its floor just over the ground.
  const start=asset.up==='z'&&partImport.hints.start, moved=base.children[0].position.toArray();
  const pos=start?start.map((v,k)=>-(v+moved[k])*asset.scale+(k===2?.01:0)):[0,0,0];
  const room={id:newObjId('o'),fileId:asset.fileId,name:asset.name,pos,yaw:0,
    scale:asset.scale,units:asset.units,up:asset.up,detail:'medium',collision:partImport.hints.worldCollision,size,boxes:[]};
  let objects;
  const made=partImport.hints.made;
  objGroup(room);
  try {
    showModel(room,base);
    worldObjSolidify(room);
    objects=worldObjectsSnapshot([room]);
  } finally { disposeObj(room); }
  objectSettingsDone();
  try { await createMap(room.name,objects,[rec]); made?.(); }
  catch(e){worldEditSay(e.message);mapSay(e.message);}
  return true;
}

$('#newMap').onclick=()=>{
  $('#surveyStatus').textContent='';
  $('#newMapName').value=unusedMapName('Untitled map');
  $('#newMapDlg').showModal();
  $('#newMapName').select();
};
$('#blankMap').onsubmit=async e=>{
  e.preventDefault();
  const name=$('#newMapName').value;
  $('#newMapDlg').close();
  if(!await mapLeave('An empty map'))return;
  try { await createMap(name); }
  catch(err){$('#surveyStatus').textContent=err.message;$('#newMapDlg').showModal();}
};
