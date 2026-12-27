'use strict';
// Designs: undo and redo of airframe edits, a library of saved designs, and design files.
//
// A design is the airframe (frame mass and every part) with its computers, its wiring and its flight program. The
// flight's state isn't part of it.
//
// Saved designs live in your account when this page runs as a published artifact (private to you, on any
// device), otherwise in this browser. They are named, saved, imported and exported in the Drone gallery
// (drone-gallery.js); a design file goes anywhere, such as into the project's repository.

/* ───────── undo / redo ───────── */
// How fast each speed is: LiftLab's (defaults/settings.json), and the design's own where it has one (cfg.speeds).
// h, v: the most sideways and up [m/s]; yaw: turning [°/s]; stick: how far a key moves a program's stick (0 to 1).
const PILOT_LEVELS = LL_DEFAULTS.settings.speeds;
const PILOT_FIELDS = { stick: ['Stick', '%', 0.05, 1] };
const pilotSpeed = k => ({ ...(PILOT_LEVELS[k] || PILOT_LEVELS.normal), ...(cfg.speeds?.[k] || {}) });
// As a design keeps them: only what differs from LiftLab's; null when nothing does
function pilotSpeedsFix(o) {
  const out = {};
  for (const k in PILOT_LEVELS) for (const [f, [, , lo, hi]] of Object.entries(PILOT_FIELDS)) { const v = +o?.[k]?.[f]; if (Number.isFinite(v) && v >= lo && v <= hi && v !== PILOT_LEVELS[k][f]) (out[k] ||= {})[f] = v; }
  return Object.keys(out).length ? out : null;
}
let undoKey = null;   // set by edited(): repeated edits to one field within a moment are one step
let undo = { stack: [], i: -1, lastKey: null, lastT: 0, restoring: false };
const designOf = () => ({ frame: cfg.frame.mass, frameShape: frameShapeOf(), comps: cfg.comps, battery: cfg.battery, environment: flightEnvironment(), computers: computers(), ...(pilotSpeedsFix(cfg.speeds) ? { speeds: pilotSpeedsFix(cfg.speeds) } : {}), software: softwareOf() });
const designSnap = () => JSON.stringify(designOf());

// Called from save() after every change. Records a step when the design itself changed.
function markDesign() {
  const key = undoKey; undoKey = null;
  if (undo.restoring || !undo.stack.length) return;
  const s = designSnap();
  if (undo.stack[undo.i] === s) { renderDesignState(); return; }
  const now = performance.now();
  if (key && key === undo.lastKey && now - undo.lastT < 1000 && undo.i > 0 && undo.i === undo.stack.length - 1) {
    undo.stack[undo.i] = s;
    if (undo.stack[undo.i - 1] === s) { undo.stack.pop(); undo.i--; undo.lastKey = null; renderUndo(); renderDesignState(); return; }   // (back where it was: no step)
  }
  else {
    undo.stack.length = undo.i + 1; undo.stack.push(s); undo.i++;
    if (undo.stack.length > 300) { undo.stack.shift(); undo.i--; }
  }
  undo.lastKey = key; undo.lastT = now;
  renderUndo(); renderDesignState();
}
function restoreSnap(s) {
  const d = JSON.parse(s);
  let restart = false;
  undo.restoring = true;
  try {
    cfg.frame.mass = d.frame; setFrameShape(d.frameShape); cfg.comps = d.comps; cfg.battery = { ...defaultBattery(d.battery?.type), ...(d.battery || {}) }; uid = Math.max(uid, ...cfg.comps.map(c => c.id + 1));
    flightRestoreEnvironment(d.environment);
    if (d.computers) {   // (other boards or tasks: they start again, as when you change them yourself)
      const was = JSON.stringify(computers()); cfg.computers = fixComputers(d.computers); if (typeof syncFlightUi === 'function') syncFlightUi();
      if (JSON.stringify(cfg.computers) !== was) restart = true;
    }
    if (JSON.stringify(fixSoftware(d.software)) !== JSON.stringify(softwareOf())) { cfg.software = fixSoftware(d.software); restart = true; }   // (its software: the boards start again with it)
    cfg.speeds = pilotSpeedsFix(d.speeds) || undefined; vbSync();
    frameMassField.refresh(); renderFrameShape(); structural();
    if (typeof renderBattery === 'function') renderBattery();
    if (typeof edit !== 'undefined' && edit.sel != null) selectComp(compById(edit.sel) ? edit.sel : null);
  } finally { undo.restoring = false; }
  if (restart) doReset();
  undo.lastKey = null; renderUndo(); renderDesignState();
}
function undoStep() { if (undo.i > 0) { undo.i--; restoreSnap(undo.stack[undo.i]); } }
function redoStep() { if (undo.i < undo.stack.length - 1) { undo.i++; restoreSnap(undo.stack[undo.i]); } }
function renderUndo() {
  for (const b of document.querySelectorAll('#undoBtn,#undoBtn2,[data-design-history=undo]')) b.disabled = undo.i <= 0;
  for (const b of document.querySelectorAll('#redoBtn,#redoBtn2,[data-design-history=redo]')) b.disabled = undo.i >= undo.stack.length - 1;
}
window.addEventListener('keydown', e => {
  if (typeof partImport !== 'undefined' && partImport.active) return;
  if (!(e.ctrlKey || e.metaKey) || e.altKey || typingIn(e.target) || document.querySelector('dialog[open]')) return;   // text fields keep their own undo
  if (typeof fleet !== 'undefined' && fleet.ready && !fleet.selected) return;
  const k = e.key.toLowerCase();
  if (k === 'z' && !e.shiftKey) { e.preventDefault(); undoStep(); }
  else if ((k === 'z' && e.shiftKey) || k === 'y') { e.preventDefault(); redoStep(); }
});

/* ───────── saved designs ───────── */
let designs = { list: [], cur: null, name: '', preset: null, savedKey: null, baseKey: null, col: null, where: 'browser' };   // cur: the saved design it is; preset: the layout it started from (until saved under a name)
// What of a drone is its own, to tell whether it was changed: the environment is the map's, for every drone at once
const designKey = () => { const { environment, ...own } = designOf(); return JSON.stringify(own); };
// Changed and not saved: different from how it was loaded (a layout, a design, a file) and from its last save.
const designChanged = () => { const k = designKey(); return k !== designs.baseKey && !(designs.cur && k === designs.savedKey); };
const LSD = 'drone-force-bench-v1-designs';
const claudeUse = name => (window.claude && typeof window.claude.use === 'function') ? window.claude.use(name).catch(() => null) : Promise.resolve(null);
const localDesigns = () => { try { const l = JSON.parse(localStorage.getItem(LSD) || '[]'); return Array.isArray(l) ? l : []; } catch (e) { return []; } };
const writeLocal = list => { try { localStorage.setItem(LSD, JSON.stringify(list)); return true; } catch (e) { return false; } };
const newId = () => 'd' + Date.now().toString(36) + Math.random().toString(36).slice(2, 7);
const sortList = l => l.sort((a, b) => (b.savedAt || 0) - (a.savedAt || 0));
function designListSet(l) {   // (one library, whichever drone is selected)
  designs.list = sortList(l);
  if (typeof fleet !== 'undefined' && fleet.ready) for (const d of fleet.drones) d.state.designs.list = designs.list;
}
// A name no other saved design has (id: the one it is for, whose own name doesn't count)
const designFreeName = (label, id) => freeName(label, designs.list.filter(d => d.id !== id).map(d => d.name), 'Untitled design');

// The library: in your account when the page can reach it, else this browser.
async function initDesignStore() {
  designListSet(localDesigns()); renderDesigns();
  const [db, user] = await Promise.all([claudeUse('db'), claudeUse('user')]);
  const id = user ? await user.id().catch(() => null) : null;
  if (!db || !id) return;
  try { designs.col = db.collection('data/users/' + id); } catch (e) { return; }
  designs.where = 'account';
  designs.col.onSnapshot(snap => {
    designListSet(snap.docs.map(d => ({ id: d.id, ...d.data() })).filter(d => d.design && Array.isArray(d.design.comps)));
    renderDesigns();
  }, () => { designs.col = null; designs.where = 'browser'; designListSet(localDesigns()); renderDesigns(); });
  renderDesigns();
}
async function storeDesign(rec) {   // a new one, or in place of the one with its id
  if (designs.col) {
    try { await designs.col.doc(rec.id).set({ name: rec.name, savedAt: rec.savedAt, design: rec.design }); designListSet([...designs.list.filter(d => d.id !== rec.id), rec]); return true; }
    catch (e) {
      if (e && e.code === 'quota_exceeded') { designNote('Your saved designs are full. Delete some to save more.'); return false; }
      designs.col = null; designs.where = 'browser';   // can't write here: keep them in this browser instead
    }
  }
  const l = localDesigns().filter(d => d.id !== rec.id); l.push(rec);
  if (!writeLocal(l)) { designNote('This browser won\'t store it. Export it to a file instead.'); return false; }
  designListSet(l); return true;
}
async function removeDesign(id) {
  if (designs.col) { try { await designs.col.doc(id).delete(); } catch (e) { designNote('Couldn\'t delete it just now.'); return; } designListSet(designs.list.filter(d => d.id !== id)); }
  else { const l = localDesigns().filter(d => d.id !== id); writeLocal(l); designListSet(l); }
  renderDesigns();
}

// After a design is opened, or a preset loaded (id null). changed: it is not as it was saved (a drone brought back after a reload)
function designLoaded(id, name, changed = false) {
  if(typeof HW_UI!=='undefined')HW_UI.drafts.clear();
  Object.assign(designs, { cur: id, name: name || '', preset: null, savedKey: null, baseKey: null, pendingClean: !changed });
}
// Saves a drone as it is now, its name too: in the saved design it is, or (over: null) as a new one. The drone is that
// one from then on. Resolves to the saved design, or null (the note says why).
const designRecord = d => designs.list.find(x => x.id === d.state.designs.cur) || null;
let designSaving = false;
async function saveDesign(d = fleet.selected || fleet.active, { name = fleetName(d), over = designRecord(d)?.id } = {}) {
  if (designSaving) return null;
  name = designFreeName(name, over);
  const own = d.state.designs, was = designs.list.find(x => x.id === over)?.name, [snapshot, key] = withDrone(d, () => [designSnap(), designKey()]);
  let rec = null; designSaving = true;
  try {
    const design = JSON.parse(snapshot);
    rec = { id: over || newId(), name, savedAt: Date.now(), design: design.comps.some(c => c.model) ? await partDesignWithAssets(design) : design };
    if (!await storeDesign(rec)) rec = null;
  } catch (e) { rec = null; designNote('Could not save it: ' + (e.message || e)); }
  finally { designSaving = false; }
  if (!rec) return null;
  Object.assign(own, { cur: rec.id, name, preset: null, savedKey: key, baseKey: key }); d.name = name;
  for (const x of fleet.drones) if (x !== d && x.state.designs.cur === rec.id) { Object.assign(x.state.designs, { name, savedKey: key }); if (x.name === was) x.name = name; }   // (another of the same design: what is saved is this one now, and one that goes by its name follows)
  designNote(`${over ? 'Updated' : 'Saved'} “${name}”.`);
  renderDesigns(); save(); return rec;
}
// Is a drone in the library just as it is now, under its name?
const designKept = d => { const r = designRecord(d); return !!r && r.name === fleetName(d) && withDrone(d, () => designs.savedKey === designKey()); };
// Another name for a saved design; the drones on the map that go by it follow
async function renameDesign(rec, name) {
  const was = rec.name; name = name.trim() && designFreeName(name, rec.id);
  if (!name || name === was || !await storeDesign({ ...rec, name })) return;
  for (const d of fleet.drones) if (d.state.designs.cur === rec.id) { d.state.designs.name = name; if (d.name === was) d.name = name; }
  renderDesigns(); fleetSave();
}
// Its airframe, battery and computers in the drone's place, as copies: nothing else hears of it (drone-gallery.js draws with it)
function designInto(d) {
  cfg.frame.mass = +d.frame || 0.45; setFrameShape(d.frameShape);
  cfg.comps = migrateComps(JSON.parse(JSON.stringify(d.comps)), !d.computers);
  cfg.battery = { ...defaultBattery(d.battery?.type), ...(d.battery || {}) };
  if (d.computers) cfg.computers = fixComputers(d.computers);   // (a design saved before boards keeps the ones you have)
}
function applyDesign(d) {
  for (const c of d.comps) validatePartGeometry(c);
  if (d.frameShape) validatePartGeometry(d.frameShape);
  partAssetsRestore(d);
  designInto(d); flightRestoreEnvironment(d.environment);
  cfg.speeds = pilotSpeedsFix(d.speeds) || undefined;   // its flying speeds, where they aren't LiftLab's (pilot.js)
  if (typeof syncFlightUi === 'function') setTimeout(syncFlightUi);
  uid = Math.max(uid, ...cfg.comps.map(c => c.id + 1));
  cfg.software = fixSoftware(d.software) || designProgram();   // its flight program (one saved when LiftLab had a flight control of its own: LiftLab's)
  openSet.clear();
  if (typeof edit !== 'undefined' && edit.sel != null) selectComp(null);
}
function openDesign(rec) {   // in the selected drone's place, which takes its name
  applyDesign(rec.design); designLoaded(rec.id, rec.name); if (fleet.selected) fleet.selected.name = rec.name; afterLoad(); camMeet();
}

/* ───────── design files ───────── */
const FILE_FORMAT = 'drone-force-bench-design';
async function exportDesign(name, design) {
  try { design = await partDesignWithAssets(design); }
  catch (e) { designNote('Could not export: ' + (e.message || e)); return; }
  const body = JSON.stringify({ format: FILE_FORMAT, version: 1, name, savedAt: new Date().toISOString(), design }, null, 1);
  const filename = (name.replace(/[^\w\- ]+/g, '').trim().replace(/\s+/g, '-') || 'design') + '.json';
  const dl = await claudeUse('downloads');
  if (dl) {
    try { await dl.save({ filename, data: body }); designNote(`Saved ${filename}.`); return; }
    catch (e) { if (e && e.code === 'declined') return; if (e && e.code === 'rate_limited') { designNote('A save is already waiting for you.'); return; } }
  }
  try {   // outside the artifact viewer: an ordinary browser download
    const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([body], { type: 'application/json' })); a.download = filename;
    document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(a.href), 5000);
    designNote(`Saved ${filename}.`);
  } catch (e) { designNote('This page can\'t save files here.'); }
}
function readDesignFile(text) {   // a design file, or a design copied from the page's own storage
  const o = JSON.parse(text);
  if (o.liftlab === 'everything') throw new Error('a backup of everything: Back up… restores it');
  const d = o.format === FILE_FORMAT ? o.design : o.cfg ? { frame: o.cfg.frame && o.cfg.frame.mass, frameShape: o.cfg.frame, comps: o.cfg.comps, battery: o.cfg.battery, computers: o.cfg.computers, environment: o.cfg.environment, speeds: o.cfg.speeds, software: o.cfg.software } : o;
  if (!d || !Array.isArray(d.comps) || !d.comps.every(c => c && typeof c.type === 'string' && Array.isArray(c.pos))) throw new Error('not a design');
  for (const c of d.comps) validatePartGeometry(c);
  if (d.frameShape) validatePartGeometry(d.frameShape);
  partAssetsDecode(d);
  for (const c of d.comps) { if (c.propPhysics?.rows) FlightPhysics.propTable(c.propPhysics.rows); if (c.polar) FlightPhysics.polar(c.polar); }
  if (d.frameShape?.polar) FlightPhysics.polar(d.frameShape.polar);
  const keep = { frame: d.frame, frameShape: d.frameShape, comps: d.comps };   // (and the rest of the drone, when the file has it)
  if (d.modelFiles) {
    keep.modelFiles = d.modelFiles.map(f => { const id = newObjId('part-file-'); for (const c of keep.comps) if (c.model?.fileId === f.id) c.model.fileId = id; return { ...f, id }; });
  }
  if (d.battery && typeof d.battery === 'object') keep.battery = d.battery;
  if (d.environment && typeof d.environment === 'object') keep.environment = d.environment;
  if (d.computers && Array.isArray(d.computers.boards)) keep.computers = d.computers;
  if (pilotSpeedsFix(d.speeds)) keep.speeds = pilotSpeedsFix(d.speeds);
  if (fixSoftware(d.software)) keep.software = fixSoftware(d.software);
  return { name: (o.name || '').toString().slice(0, 60), design: keep };
}
/* ───────── unsaved changes ───────── */
// The one question before something replaces work nobody saved, the drone's or the map's (maps.js): save it, throw it
// away, or stay. save(name) resolves true once it's kept. Resolves true to go ahead.
function askSaveFirst({ title, why, name, untitled, save }) {
  const dlg = $('#saveAsk'), field = $('#saveAskName');
  $('#saveAskTitle').textContent = title; $('#saveAskWhy').textContent = why; field.value = name; field.placeholder = untitled;
  return new Promise(resolve => {
    dlg.returnValue = '';
    dlg.addEventListener('close', async () => resolve(dlg.returnValue === 'discard' || (dlg.returnValue === 'save' && !!await save((field.value || '').trim() || untitled))), { once: true });
    dlg.showModal(); field.focus(); field.select();
  });
}
// Before something replaces the selected drone's design: if it has changes nobody saved, ask to save them,
// throw them away, or stay. Resolves true to go ahead (and runs `then`), false to stay.
async function askToSave(what, then) {
  if (designChanged()) {
    const cur = designs.cur && designs.list.find(d => d.id === designs.cur);
    if (!await askSaveFirst({ title: 'Save this drone first?', name: cur ? cur.name : fleetName(fleet.selected || fleet.active), untitled: 'Untitled design',
      why: (cur ? `You changed “${cur.name}” since you last saved it.` : 'You changed this drone and haven’t saved it.') + ` Opening “${what}” replaces it.`,
      async save(n) {   // (another name: a new one)
        if (await saveDesign(undefined, { name: n, over: cur && cur.name === n ? cur.id : null })) return true;
        designNote('Couldn’t save the design, so nothing was replaced.'); return false;
      } })) return false;
  }
  if (then) then();
  return true;
}

/* ───────── panel ───────── */
let noteTimer = 0;
function designNote(t) {
  const notes = [...document.querySelectorAll('#designNote, [data-design-note]')], open = notes.some(n => n.closest('dialog[open]'));   // (a window that says it itself)
  for (const n of notes) { n.textContent = t; n.hidden = !t || open && n.id === 'designNote'; }
  clearTimeout(noteTimer); if (t) noteTimer = setTimeout(() => notes.forEach(n => { n.hidden = true; }), 6000);
}
// Has a drone been edited since it was opened or saved, its name too? Kept on it (d.unsaved): asked of the one being
// edited at each save(), and of all of them when the library or the drones change.
function designSettle() {
  if (designs.pendingClean) { designs.pendingClean = false; const k = designKey(); designs.savedKey = designs.cur ? k : null; designs.baseKey = k; }
}
function designEdited(d) {
  const rec = designRecord(d), renamed = !!rec && rec.name !== fleetName(d);
  return d.unsaved = withDrone(d, () => { designSettle(); return designChanged(); }) || renamed;
}
// Those have a dot, on the Drone gallery's button and in the gallery on their Save
function renderDesignState(all = false) {
  const F = typeof fleet !== 'undefined' && fleet.ready ? fleet : null; if (!F) { designSettle(); return; }
  for (const d of all ? F.drones : F.active ? [F.active] : []) designEdited(d);
  const b = $('#droneGalleryBtn'), names = F.drones.filter(d => d.unsaved).map(fleetName).join(', '), title = names ? 'Unsaved changes: ' + names : b.dataset.title ||= b.title;
  b.classList.toggle('unsaved', !!names); if (b.title !== title) { b.title = title; b.setAttribute('aria-label', robotSays('Drone gallery') + (names ? ', unsaved changes: ' + names : '')); }
  droneGalleryStates();
  if (!F.selected || F.active === F.selected) fleetRenderSelector();   // (else another drone's turn)
}
function renderDesigns() { renderDesignState(true); droneGallerySync(); }   // the library, what is saved of a drone, or the drones there are, changed
function initDesigns(boot) {
  if (boot) { designs.cur = boot.cur; designs.name = boot.name; designs.preset = boot.name ? null : boot.preset || null; designs.savedKey = boot.cur && boot.clean ? designKey() : null; }
  else designs.preset = 'quadx';   // (a first visit opens on the Quad X layout)
  if (!boot || !boot.edited) designs.baseKey = designKey();   // the drone on screen is as it was loaded
  document.addEventListener('click',e=>{const b=e.target.closest('[data-design-history]');if(!b||b.disabled)return;(b.dataset.designHistory==='undo'?undoStep:redoStep)();});
  document.querySelectorAll('[data-close-dialog]').forEach(b => b.addEventListener('click', () => b.closest('dialog').close()));
  for (const id of ['undoBtn', 'undoBtn2']) $('#' + id).addEventListener('click', undoStep);
  for (const id of ['redoBtn', 'redoBtn2']) $('#' + id).addEventListener('click', redoStep);
  undo.stack = [designSnap()]; undo.i = 0; renderUndo();
  initDesignStore(); save();
}
