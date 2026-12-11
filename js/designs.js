'use strict';
// Designs: undo and redo of airframe edits, a library of saved designs, and design files.
//
// A design is the airframe: frame mass, every part and the steering mode, with its computers, edited formulas
// and tuning (the controller's gains). Flight state and learning aren't part of it.
//
// Saved designs live in your account when this page runs as a published artifact (private to you, on any
// device), otherwise in this browser. "Save to file" and "Open file…" move a design anywhere, such as into
// the project's repository.

/* ───────── undo / redo ───────── */
// How fast each speed is: LiftLab's (defaults/settings.json), and the design's own where it has one (cfg.speeds).
// h, v: the most sideways and up [m/s]; yaw: turning [°/s]; stick: how far a key moves a program's stick (0 to 1).
const PILOT_LEVELS = LL_DEFAULTS.settings.speeds;
const PILOT_FIELDS = { h: ['Sideways', 'm/s', 0.1, 30], v: ['Up and down', 'm/s', 0.1, 15], yaw: ['Turning', '°/s', 5, 720], stick: ['Stick', '%', 0.05, 1] };
const pilotSpeed = k => ({ ...(PILOT_LEVELS[k] || PILOT_LEVELS.normal), ...(cfg.speeds?.[k] || {}) });
// As a design keeps them: only what differs from LiftLab's; null when nothing does
function pilotSpeedsFix(o) {
  const out = {};
  for (const k in PILOT_LEVELS) for (const [f, [, , lo, hi]] of Object.entries(PILOT_FIELDS)) { const v = +o?.[k]?.[f]; if (Number.isFinite(v) && v >= lo && v <= hi && v !== PILOT_LEVELS[k][f]) (out[k] ||= {})[f] = v; }
  return Object.keys(out).length ? out : null;
}
let undoKey = null;   // set by edited(): repeated edits to one field within a moment are one step
let undo = { stack: [], i: -1, lastKey: null, lastT: 0, restoring: false };
const designOf = () => ({ frame: cfg.frame.mass, frameShape: frameShapeOf(), comps: cfg.comps, mode, battery: cfg.battery, environment: flightEnvironment(), computers: computers(), laws: lawSet(), tuning: tuneOf(), motorTiming: motorTimingFix(cfg.motorTiming), ...(pilotSpeedsFix(cfg.speeds) ? { speeds: pilotSpeedsFix(cfg.speeds) } : {}), programs: programs(), apps: apps(), software: softwareOf() });
// The motors' measured timing (Tune → Rope spin test): spin-up and delay [s], or null.
function motorTimingFix(m) { return m && m.lag > 0 && m.lag < 1 && m.delay >= 0 && m.delay < 0.5 ? { lag: +m.lag, delay: +m.delay, measured: m.measured && typeof m.measured === 'object' ? { ...m.measured } : null, at: +m.at || 0 } : null; }
const designSnap = () => JSON.stringify(designOf());

// Called from save() after every change. Records a step when the design itself changed.
function markDesign() {
  const key = undoKey; undoKey = null;
  if (undo.restoring || !undo.stack.length) return;
  const s = designSnap();
  if (undo.stack[undo.i] === s) { renderDesignState(); return; }
  const now = performance.now();
  if (key && key === undo.lastKey && now - undo.lastT < 1000 && undo.i > 0 && undo.i === undo.stack.length - 1) undo.stack[undo.i] = s;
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
    cfg.frame.mass = d.frame; setFrameShape(d.frameShape); cfg.comps = d.comps; cfg.battery = { ...defaultBattery(), ...(d.battery || {}) }; uid = Math.max(uid, ...cfg.comps.map(c => c.id + 1));
    flightRestoreEnvironment(d.environment);
    if (d.computers) {   // (other boards or tasks: they start again, as when you change them yourself)
      const was = JSON.stringify(computers()); cfg.computers = fixComputers(d.computers); if (typeof syncFlightUi === 'function') syncFlightUi();
      if (JSON.stringify(cfg.computers) !== was) { brt.sig = null; restart = true; }
    }
    if (d.laws) setLaws(d.laws, true);
    if (JSON.stringify(fixPrograms(d.programs)) !== JSON.stringify(programs())) { cfg.programs = fixPrograms(d.programs); restart = true; }   // (programs: the boards start again with them)
    if (JSON.stringify(fixApps(d.apps)) !== JSON.stringify(apps())) { cfg.apps = fixApps(d.apps); restart = true; }   // (and apps)
    if (JSON.stringify(fixSoftware(d.software)) !== JSON.stringify(softwareOf())) { cfg.software = fixSoftware(d.software); restart = true; }   // (its software: the boards start again with it)
    if (JSON.stringify(motorTimingFix(d.motorTiming)) !== JSON.stringify(motorTimingFix(cfg.motorTiming))) { cfg.motorTiming = motorTimingFix(d.motorTiming) || undefined; if (typeof refreshTuning === 'function') refreshTuning(); }
    cfg.speeds = pilotSpeedsFix(d.speeds) || undefined; pilotSpeedTitles();
    if (!tuneSame(d.tuning, tuneOf())) { cfg.tuning = tuneFix(d.tuning); if (typeof refreshTuning === 'function') refreshTuning(); if (!restart) rnRestage(30); }
    setMode(d.mode, false); frameMassField.refresh(); renderFrameShape(); structural();
    if (typeof renderBattery === 'function') renderBattery();
    if (typeof edit !== 'undefined' && edit.sel != null) selectComp(compById(edit.sel) ? edit.sel : null);
  } finally { undo.restoring = false; }
  if (restart) doReset();
  undo.lastKey = null; renderUndo(); renderDesignState();
}
function undoStep() { if (undo.i > 0) { undo.i--; restoreSnap(undo.stack[undo.i]); } }
function redoStep() { if (undo.i < undo.stack.length - 1) { undo.i++; restoreSnap(undo.stack[undo.i]); } }
function renderUndo() {
  for (const b of document.querySelectorAll('#undoBtn,#undoBtn2,[data-design-history=undo]')) b.disabled = undo.i <= 0 || (b.closest('#installDlg') && typeof installHistoryLocked==='function' && installHistoryLocked());
  for (const b of document.querySelectorAll('#redoBtn,#redoBtn2,[data-design-history=redo]')) b.disabled = undo.i >= undo.stack.length - 1 || (b.closest('#installDlg') && typeof installHistoryLocked==='function' && installHistoryLocked());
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
let designs = { list: [], cur: null, name: '', preset: null, savedSnap: null, baseSnap: null, col: null, where: 'browser' };   // preset: the layout it started from (until saved under a name)
// Changed and not saved: different from how it was loaded (a layout, a design, a file) and from its last save.
const designChanged = () => { const s = designSnap(); return s !== designs.baseSnap && !(designs.cur && s === designs.savedSnap); };
const LSD = 'drone-force-bench-v1-designs';
const claudeUse = name => (window.claude && typeof window.claude.use === 'function') ? window.claude.use(name).catch(() => null) : Promise.resolve(null);
const localDesigns = () => { try { const l = JSON.parse(localStorage.getItem(LSD) || '[]'); return Array.isArray(l) ? l : []; } catch (e) { return []; } };
const writeLocal = list => { try { localStorage.setItem(LSD, JSON.stringify(list)); return true; } catch (e) { return false; } };
const newId = () => 'd' + Date.now().toString(36) + Math.random().toString(36).slice(2, 7);
const sortList = l => l.sort((a, b) => (b.savedAt || 0) - (a.savedAt || 0));

// The library: in your account when the page can reach it, else this browser.
async function initDesignStore() {
  designs.list = sortList(localDesigns()); renderDesigns();
  const [db, user] = await Promise.all([claudeUse('db'), claudeUse('user')]);
  const id = user ? await user.id().catch(() => null) : null;
  if (!db || !id) return;
  try { designs.col = db.collection('data/users/' + id); } catch (e) { return; }
  designs.where = 'account';
  designs.col.onSnapshot(snap => {
    designs.list = sortList(snap.docs.map(d => ({ id: d.id, ...d.data() })).filter(d => d.design && Array.isArray(d.design.comps)));
    renderDesigns();
  }, () => { designs.col = null; designs.where = 'browser'; designs.list = sortList(localDesigns()); renderDesigns(); });
  renderDesigns();
}
async function storeDesign(rec) {
  if (designs.col) {
    try { await designs.col.doc(rec.id).set({ name: rec.name, savedAt: rec.savedAt, design: rec.design }); return true; }
    catch (e) {
      if (e && e.code === 'quota_exceeded') { designNote('Your saved designs are full. Delete some to save more.'); return false; }
      designs.col = null; designs.where = 'browser';   // can't write here: keep them in this browser instead
    }
  }
  const l = localDesigns().filter(d => d.id !== rec.id); l.push(rec);
  if (!writeLocal(l)) { designNote('This browser won\'t store it. Use Import / export → Export design instead.'); return false; }
  designs.list = sortList(l); return true;
}
async function removeDesign(id) {
  if (designs.col) { try { await designs.col.doc(id).delete(); return; } catch (e) { designNote('Couldn\'t delete it just now.'); return; } }
  const l = localDesigns().filter(d => d.id !== id); writeLocal(l); designs.list = sortList(l); renderDesigns();
}

function designLoaded(id, name) {   // after a design is opened, or a preset loaded (id null)
  if(typeof HW_UI!=='undefined')HW_UI.drafts.clear();
  designs.cur = id; designs.name = name || ''; designs.preset = null; designs.pendingClean = true;
  const inp = document.getElementById('designName'); if (inp) inp.value = designs.name;
}
async function saveDesign(asNew = false) {
  if ($('#designSave').disabled) return false;
  const inp = $('#designName'), name = (inp.value || '').trim() || 'Untitled design';
  const same = designs.list.find(d => d.name === name);
  if (asNew && same) { designNote('That name is already saved. Choose another name for this copy.'); inp.focus(); inp.select(); return false; }
  const snapshot = designSnap();
  const btn = $('#designSave'); btn.disabled = true; $('#designSaveAs').disabled = true;
  const design = JSON.parse(snapshot);
  let rec, ok;
  try {
    rec = { id: asNew ? newId() : same ? same.id : (designs.cur && designs.list.find(d => d.id === designs.cur && d.name === name) ? designs.cur : newId()), name, savedAt: Date.now(), design: design.comps.some(c => c.model) ? await partDesignWithAssets(design) : design };
    ok = await storeDesign(rec);
  } catch (e) { designNote('Could not save the design: ' + (e.message || e)); }
  finally { btn.disabled = false; $('#designSaveAs').disabled = false; }
  if (!ok) return false;
  designs.cur = rec.id; designs.name = name; designs.preset = null; inp.value = name; designs.savedSnap = designs.baseSnap = snapshot;
  designNote(same ? `Updated “${name}”.` : `Saved “${name}”.`);
  renderDesigns(); save(); return true;
}
function applyDesign(d) {
  for (const c of d.comps) validatePartGeometry(c);
  if (d.frameShape) validatePartGeometry(d.frameShape);
  partAssetsRestore(d);
  cfg.frame.mass = +d.frame || 0.45; setFrameShape(d.frameShape);
  cfg.comps = migrateComps(JSON.parse(JSON.stringify(d.comps)));
  cfg.battery = { ...defaultBattery(), ...(d.battery || {}) };
  flightRestoreEnvironment(d.environment);
  if (d.computers) cfg.computers = fixComputers(computersWithRadio(d.computers));   // (a design saved before boards keeps the ones you have)
  if (d.laws) setLaws(d.laws);   // its formulas (a design saved before formulas were part of it keeps the ones you have)
  cfg.tuning = tuneFix(d.tuning);   // its gains (one saved before tuning was part of it flew on the defaults)
  cfg.motorTiming = motorTimingFix(d.motorTiming) || undefined;   // its motors' measured timing (Rope spin test), if any
  cfg.speeds = pilotSpeedsFix(d.speeds) || undefined;   // its flying speeds, where they aren't LiftLab's (pilot.js)
  cfg.programs = fixPrograms(d.programs);   // its programs (none in a design saved before they existed)
  cfg.apps = fixApps(d.apps);   // its apps (likewise)
  cfg.software = fixSoftware(d.software);   // its own software (none: the flight control, as a design saved before it)
  if (typeof syncFlightUi === 'function') setTimeout(syncFlightUi);
  uid = Math.max(uid, ...cfg.comps.map(c => c.id + 1));
  setMode(['level', 'mixed'].includes(d.mode) ? d.mode : 'tilt', false); openSet.clear();
  if (typeof edit !== 'undefined' && edit.sel != null) selectComp(null);
}
function openDesign(rec) {
  applyDesign(rec.design); designLoaded(rec.id, rec.name); afterLoad();
}

/* ───────── design files ───────── */
const FILE_FORMAT = 'drone-force-bench-design';
async function exportDesign(rec) {
  const name = rec ? rec.name : (designs.name || $('#droneName').value || 'Untitled design');
  let design;
  try { design = await partDesignWithAssets(rec ? rec.design : JSON.parse(designSnap())); }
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
  const d = o.format === FILE_FORMAT ? o.design : o.cfg ? { frame: o.cfg.frame && o.cfg.frame.mass, frameShape: o.cfg.frame, comps: o.cfg.comps, mode: o.mode, battery: o.cfg.battery, computers: o.cfg.computers, environment: o.cfg.environment, laws: o.laws, tuning: o.cfg.tuning, motorTiming: o.cfg.motorTiming, speeds: o.cfg.speeds, programs: o.cfg.programs, apps: o.cfg.apps, software: o.cfg.software } : o;
  if (!d || !Array.isArray(d.comps) || !d.comps.every(c => c && typeof c.type === 'string' && Array.isArray(c.pos))) throw new Error('not a design');
  for (const c of d.comps) validatePartGeometry(c);
  if (d.frameShape) validatePartGeometry(d.frameShape);
  partAssetsDecode(d);
  for (const c of d.comps) { if (c.propPhysics?.rows) FlightPhysics.propTable(c.propPhysics.rows); if (c.polar) FlightPhysics.polar(c.polar); }
  if (d.frameShape?.polar) FlightPhysics.polar(d.frameShape.polar);
  const keep = { frame: d.frame, frameShape: d.frameShape, comps: d.comps, mode: d.mode };   // (and the rest of the drone, when the file has it)
  if (d.modelFiles) {
    keep.modelFiles = d.modelFiles.map(f => { const id = newObjId('part-file-'); for (const c of keep.comps) if (c.model?.fileId === f.id) c.model.fileId = id; return { ...f, id }; });
  }
  if (d.battery && typeof d.battery === 'object') keep.battery = d.battery;
  if (d.environment && typeof d.environment === 'object') keep.environment = d.environment;
  if (d.computers && Array.isArray(d.computers.boards)) keep.computers = d.computers;
  if (d.tuning && typeof d.tuning === 'object') keep.tuning = tuneFix(d.tuning);
  if (motorTimingFix(d.motorTiming)) keep.motorTiming = motorTimingFix(d.motorTiming);
  if (pilotSpeedsFix(d.speeds)) keep.speeds = pilotSpeedsFix(d.speeds);
  if (Array.isArray(d.programs)) keep.programs = fixPrograms(d.programs);
  if (Array.isArray(d.apps)) keep.apps = fixApps(d.apps);
  if (fixSoftware(d.software)) keep.software = fixSoftware(d.software);
  if (d.laws && typeof d.laws === 'object') keep.laws = Object.fromEntries(Object.entries(d.laws).filter(([k, v]) => typeof v === 'string' && LAWS[k]));
  return { name: (o.name || '').toString().slice(0, 60), design: keep };
}
async function importDesign(file) {
  try {
    const got = readDesignFile(await file.text()), name = got.name || file.name.replace(/\.json$/i, '');
    $('#designFilesDlg').close();
    if (!await askToSave(name)) return;
    applyDesign(got.design); designLoaded(null, name); afterLoad();
    designNote(`Opened ${file.name}. Save to keep it in your designs.`);
  } catch (e) { designNote(`${file.name} isn't a design file.`); }
}

/* ───────── unsaved changes ───────── */
// Before something replaces the airframe on screen: if it has changes nobody saved, ask to save them,
// throw them away, or stay. Resolves true to go ahead (and runs `then`), false to stay.
function askToSave(what, then) {
  return new Promise(resolve => {
    const go = () => { if (then) then(); resolve(true); };
    const dlg = document.getElementById('saveAsk');
    if (!designChanged() || !dlg || typeof dlg.showModal !== 'function') { go(); return; }
    const cur = designs.cur && designs.list.find(d => d.id === designs.cur), name = $('#saveAskName');
    $('#saveAskWhy').textContent = (cur ? `You changed “${cur.name}” since you last saved it.` : 'You changed this airframe and haven’t saved it.') + ` Opening “${what}” replaces it.`;
    name.value = cur ? cur.name : (($('#designName').value || '').trim());
    dlg.returnValue = '';
    dlg.addEventListener('close', async () => {
      const r = dlg.returnValue;
      if (r === 'discard') { go(); return; }
      if (r !== 'save') { resolve(false); return; }
      let n = (name.value || '').trim() || 'Untitled design';   // never write over a different saved design from here
      const taken = x => designs.list.some(d => d.name === x && d.id !== designs.cur);
      if (taken(n)) { const b = n; for (let k = 2; taken(n); k++) n = `${b} (${k})`; }
      $('#designName').value = n;
      await saveDesign();
      if (designs.savedSnap === designSnap()) go(); else { designNote('Couldn’t save the design, so nothing was replaced.'); resolve(false); }
    }, { once: true });
    dlg.showModal(); name.focus(); name.select();
  });
}

/* ───────── panel ───────── */
let noteTimer = 0;
function designNote(t) {
  const notes = [...document.querySelectorAll('#designNote, [data-design-note]')];
  for (const n of notes) { n.textContent = t; n.hidden = !t; }
  clearTimeout(noteTimer); if (t) noteTimer = setTimeout(() => notes.forEach(n => { n.hidden = true; }), 6000);
}
function renderDesignState() {
  const st = document.getElementById('designState'); if (!st) return;
  if (designs.pendingClean) { designs.pendingClean = false; designs.savedSnap = designs.cur ? designSnap() : null; designs.baseSnap = designSnap(); }
  const dirty = !designs.cur || designs.savedSnap !== designSnap();
  st.textContent = designs.cur ? (dirty ? 'unsaved changes' : 'saved') : '';
  syncAirLabel();
}
// The Airframe button in the header says what's on screen: the saved design's name, or the layout it started from,
// with * once it's changed. Share works for anything but a layout as it comes (there's nothing to share there).
function syncAirLabel() {
  const P = designs.preset && PRESETS[designs.preset], changed = designChanged();
  const sh = document.getElementById('designShare'); if (sh) { const off = !!P && !designs.name && !changed; sh.disabled = off; sh.title = off ? 'A layout as it comes: change it or open a design to share it (or open a shared one from the Layouts menu)' : 'Share this design with a link'; }
  if (typeof fleet !== 'undefined' && fleet.ready) {
    const b = document.querySelector('#presetSlot .mb-btn'); if (b) { setText(b.querySelector('span'),'Add drone…'); b.title='Add an airframe or saved design to the shared world'; b.setAttribute('aria-label','Add drone'); }
    fleetRenderSelector(); return;
  }
  const base = designs.name || (P ? P.label.replace(/\s*\(.*\)\s*$/, '') : 'Untitled design'), txt = base + (changed ? '*' : '');
  const b = document.querySelector('#presetSlot .mb-btn'); if (b) { const s = b.querySelector('span'); if (s && s.textContent !== txt) s.textContent = txt; b.title = `${designs.name || (P ? P.label : 'Untitled design')}${changed ? ' (changed since it was opened or saved)' : ''}. Pick a layout or one of your saved designs.`; b.setAttribute('aria-label', 'Airframe: ' + b.title); }
}
const designSummary = d => {
  const cs = d.design.comps, n = t => cs.filter(c => c.type === t).length, parts = [];
  const m = n('motor'), j = n('joint');
  parts.push(`${m} motor${m === 1 ? '' : 's'}`); if (j) parts.push(`${j} servo${j === 1 ? '' : 's'}`);
  if (d.savedAt) parts.push(new Date(d.savedAt).toLocaleString([], { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' }));
  return parts.join(' · ');
};
function renderDesigns() {
  const box = document.getElementById('designList'); if (!box) return;
  box.textContent = '';
  for (const d of designs.list) {
    const open = UI.button( { class: 'dname', type: 'button', title: 'Open this design', text: d.name || 'Untitled design' });
    open.addEventListener('click', () => { $('#designManageDlg').close(); askToSave(d.name || 'Untitled design', () => openDesign(d)); });
    const exp = UI.button( { class: 'icon-btn dexp', type: 'button', title: 'Export to a file', 'aria-label': 'Save ' + d.name + ' to a file', text: '⤓' });
    exp.addEventListener('click', () => exportDesign(d));
    const del = UI.button( { class: 'icon-btn', type: 'button', title: 'Delete', 'aria-label': 'Delete ' + d.name, text: '×' });
    del.addEventListener('click', () => {   // two clicks: the first asks
      if (del.dataset.armed) { removeDesign(d.id); return; }
      del.dataset.armed = '1'; del.textContent = 'Delete?'; del.classList.add('armed');
      setTimeout(() => { if (del.isConnected) { delete del.dataset.armed; del.textContent = '×'; del.classList.remove('armed'); } }, 3000);
    });
    box.append(el('div', { class: 'drow' + (d.id === designs.cur ? ' cur' : '') }, el('div', { class: 'dtext' }, open, el('span', { class: 'dmeta', text: designSummary(d) })), exp, del));
  }
  if (!designs.list.length) box.append(el('p', { class: 'hint', text: 'No saved designs yet.' }));
  for (const id of ['designsCount', 'designLibraryCount']) setText($('#' + id), String(designs.list.length));
  const where = document.getElementById('designWhere');
  if (where) where.textContent = designs.where === 'account' ? 'Saved designs are kept in your account, private to you.' : 'Saved designs are kept in this browser only. Export one (⤓) for a copy you can keep anywhere.';
  // (the Layouts menu in the top bar lists these when it opens: ui.js presetMenu)
  renderDesignState();
}
function initDesigns(boot) {
  if (boot) { designs.cur = boot.cur; designs.name = boot.name; designs.preset = boot.name ? null : boot.preset || null; $('#designName').value = boot.name; designs.savedSnap = boot.cur && boot.clean ? designSnap() : null; }
  else designs.preset = 'quadx';   // (a first visit opens on the Quad X layout)
  if (!boot || !boot.edited) designs.baseSnap = designSnap();   // the airframe on screen is as it was loaded
  $('#designSaveAs').addEventListener('click', () => {
    let name = designs.name || $('#droneName').value || 'Untitled design';
    const base = name;
    for (let k = 2; designs.list.some(d => d.name === name); k++) name = `${base} (${k})`;
    $('#designName').value = name; designNote(''); $('#designSaveDlg').showModal();
    $('#designName').focus(); $('#designName').select();
  });
  $('#designSaveForm').addEventListener('submit', async e => {
    e.preventDefault(); if ($('#designSave').disabled) return;
    if (await saveDesign(true)) $('#designSaveDlg').close();
  });
  $('#designFiles').addEventListener('click', () => { designNote(''); $('#designFilesDlg').showModal(); });
  $('#designManage').addEventListener('click', () => { designNote(''); renderDesigns(); $('#designManageDlg').showModal(); });
  document.addEventListener('click',e=>{const b=e.target.closest('[data-design-history]');if(!b||b.disabled)return;if(b.closest('#installDlg'))installHistory(b.dataset.designHistory);else (b.dataset.designHistory==='undo'?undoStep:redoStep)();});
  document.querySelectorAll('[data-close-dialog]').forEach(b => b.addEventListener('click', () => b.closest('dialog').close()));
  $('#designExport').addEventListener('click', () => exportDesign(null));
  $('#designImport').addEventListener('click', () => $('#designFile').click());
  $('#designFile').addEventListener('change', e => { const f = e.target.files[0]; e.target.value = ''; if (f) importDesign(f); });
  for (const id of ['undoBtn', 'undoBtn2']) $('#' + id).addEventListener('click', undoStep);
  for (const id of ['redoBtn', 'redoBtn2']) $('#' + id).addEventListener('click', redoStep);
  undo.stack = [designSnap()]; undo.i = 0; renderUndo();
  initDesignStore(); save();
}
