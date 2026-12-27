'use strict';
// The Drone gallery (its button is in the top bar): where drones are named, saved, added, shared, imported and exported.
// First the drones on the map, a row each; under them every one there is to add: those you saved (the design library,
// designs.js) and the layouts LiftLab comes with, a card each, in 3D with its main figures.
//
// A card's picture and figures come from the design itself, put in a drone's place for a moment (droneGalleryRead), so
// they are what the simulator would fly. The pictures are the Object library's (object-preview.js): one renderer, made
// when a window opens and gone when it closes.
const droneGallery = { node: null, cards: new Map(), waiting: [], reading: false, seen: null };   // cards: key → { it, sig, node, stage, facts, name, figure }
const DRONE_GALLERY_FILTER = 8;   // more saved drones than this: a box to find one by name

/* ───────── what there is to show ───────── */
// { key, sig (another one: drawn again), name, sub, title, put() (it, in a drone's place), use(), design() (to share or export), rename(name);
//   drone: the one on the map; saved: the saved design }
const droneLayoutName = p => { const m = /^(.*?)\s*(?:\((.*)\))?$/.exec(p.label); return { name: m[1], sub: m[2] || '' }; };
const droneCount = (n, one) => `${n} ${one}${n === 1 ? '' : 's'}`;
function droneGalleryItems() {
  return {
    here: fleet.drones.map(d => ({ key: 'm:' + d.id, sig: '', drone: d, name: fleetName(d), use: () => droneGalleryPick(d), design: () => withDrone(d, () => JSON.parse(designSnap())), rename: name => { fleetRename(d, name); droneGalleryRender(); } })),
    mine: designs.list.map(d => ({ key: 'd:' + d.id, sig: String(d.savedAt || ''), name: d.name || 'Untitled design', sub: d.savedAt ? new Date(d.savedAt).toLocaleDateString([], { day: 'numeric', month: 'short', year: 'numeric' }) : '',
      saved: d, put: () => { droneGalleryFiles(d.design); designInto(d.design); }, design: () => d.design, rename: name => renameDesign(d, name),
      use: () => droneGalleryAdd(() => fleetCreate('quadx', { design: d.design, name: d.name, designName: d.name, designId: d.id })) })),
    layouts: Object.entries(PRESETS).map(([k, p]) => ({ key: 'p:' + k, sig: '', ...droneLayoutName(p), title: LL_DEFAULTS.layouts[k].about, put: () => presetInto(k), use: () => droneGalleryAdd(() => fleetCreate(k)) })),
  };
}
// The model files a saved design carries, for its picture: only where this page hasn't got them
function droneGalleryFiles(design) {
  if (design.modelFiles && design.comps.some(c => c.model && !worldObjects.files.has(c.model.fileId))) for (const f of partAssetsDecode(design)) if (!worldObjects.files.has(f.id)) worldObjects.files.set(f.id, f);
}
// Its figure and its figures. One on the map is read as it is; another in a drone made for the moment: nothing on screen hears of it.
function droneGalleryRead(it) {
  const read = () => ({ figure: objectDroneFigure(null, true), stats: droneDesignStats(), flies: robotFlies(), drive: driveCalc(), driven: wheelMotors().length, wheels: wheels().length, turning: joints().length, pack: { ...battCfg() } });
  return it.drone ? withDrone(it.drone, read) : withDrone({ state: droneCopy(droneTemplate) }, () => { it.put(); flightPrepare(); return read(); });
}
const droneMass = kg => kg < 0.9995 ? Math.round(kg * 1000) + ' g' : kg.toFixed(2) + ' kg';
function droneFacts({ stats: s, flies, drive, driven, wheels, turning, pack }, box) {
  const size = box.getSize(new THREE.Vector3());
  return [['Size', `${Math.round(size.x * 100)} × ${Math.round(size.y * 100)} cm`], ['Mass', droneMass(s.mass)],
    ...(drive ? [['Wheels', `${wheels}, ${driven} driven`], ['Speed', drive.speed || drive.side ? `${(drive.speed || drive.side).toFixed(1)} m/s` : '–']]
      : flies || !turning ? [['Motors', turning ? `${s.motors} + ${droneCount(turning, 'joint')}` : s.motors || 'none'], ['Thrust', s.motors ? s.tw.toFixed(1) + '× weight' : '–']] : [['Joints', turning]]),
    ['Battery', `${pack.cells}S · ${+pack.capacity.toFixed(2)} Ah`]];
}

/* ───────── the window ───────── */
function droneGalleryOpen() {
  if (droneGallery.node || !fleet.ready) return;
  const set = (key, title, ...more) => el('section', { class: 'drone-set', 'data-set': key, 'aria-labelledby': 'droneSet-' + key }, el('div', { class: 'drone-set__head' }, el('h3', { class: 'ui-heading', id: 'droneSet-' + key, text: title }), ...more), el('div', { class: key === 'here' ? 'drone-here' : 'object-grid', role: 'list' }));
  const find = UI.input({ type: 'search', id: 'droneFind', placeholder: 'Filter by name', 'aria-label': 'Filter drones', oninput: droneGalleryFilter });
  const dlg = droneGallery.node = el('dialog', { id: 'droneGalleryDlg', class: 'ask ui-dialog object-dialog', 'aria-labelledby': 'droneGalleryTitle' },
    el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'droneGalleryTitle', text: 'Drone gallery' }),
      el('div', { class: 'dialog-actions' }, UI.button({ class: 'btn', id: 'droneImport', 'aria-haspopup': 'dialog', onclick: droneImportOpen }, 'Import…'), UI.button({ class: 'btn', id: 'droneGalleryClose', onclick: droneGalleryClose }, 'Close'))),
    el('p', { class: 'note', 'data-design-note': '', role: 'status', hidden: '' }),
    el('div', { class: 'object-gallery drone-gallery' }, set('here', 'On the map'), el('div', { class: 'object-find' }, find),
      set('mine', 'My drones', el('span', { class: 'hint', id: 'droneWhere' }), UI.button({ class: 'btn sm', id: 'droneBackup', 'aria-haspopup': 'dialog', onclick: () => { $('#moveNote').hidden = true; $('#backupDlg').showModal(); } }, 'Back up…')),
      set('layouts', 'Layouts'), el('p', { class: 'hint', id: 'droneNone', hidden: '', text: 'No match.' })));
  dlg.querySelector('[data-set=mine]').append(el('p', { class: 'hint', id: 'droneMineNone', text: 'None saved yet.' }));
  robotWords(dlg); dlg.addEventListener('close', e => { if (e.target === dlg) droneGalleryClose(); });
  document.body.append(dlg); dlg.showModal(); objectGlOpen();
  droneGallery.seen = new IntersectionObserver(droneGallerySeen, { root: dlg.querySelector('.drone-gallery'), rootMargin: '120px' });
  droneGalleryRender();
}
function droneGalleryClose() {
  const dlg = droneGallery.node; if (!dlg) return;
  droneGallery.node = null; droneGallery.cards.clear(); droneGallery.waiting.length = 0; droneGallery.seen.disconnect(); droneGallery.seen = null;
  objectGlClose(); if (dlg.open) dlg.close(); dlg.remove();
}
// Adds one with make(), a drone or null: then the window has done its job. Refused, it stays and its note says why.
function droneGalleryAdd(make) {
  if (!make()) return false;
  droneGalleryDone(); return true;
}
function droneGalleryPick(d) { if (fleetSelect(d.id)) droneGalleryDone(); }
function droneGalleryDone() { droneGalleryClose(); if (document.activeElement?.id === 'droneGalleryBtn') document.activeElement.blur(); }   // (its button doesn't keep the keyboard: Space flies)
function droneGallerySync() { if (droneGallery.node) droneGalleryRender(); }   // (what is saved changed: designs.js)

/* ───────── what is done with one ───────── */
function droneGalleryRemove(d) {
  if (confirm(`Take ${fleetName(d)} off the map?` + (designKept(d) ? '' : ' It isn’t saved as it is now.')) && fleetRemove(d.id)) droneGalleryRender();
}
async function droneGallerySave(d) {
  if (!await saveDesign(d)) return;
  if (d === fleet.selected && LAB.frame?.contentWindow?.fcIde?.status?.().unsaved) designNote(`Saved “${fleetName(d)}”, without what isn’t saved yet in the FC lab.`);
}
function droneSaveAsOpen(d) {
  const name = $('#droneSaveName'); droneGallery.saving = d; designNote('');
  name.value = designFreeName(fleetName(d)); $('#droneSaveDlg').showModal(); name.focus(); name.select();
}
$('#droneSaveForm').addEventListener('submit', async e => {
  e.preventDefault(); const field = $('#droneSaveName'), name = field.value.trim(); if (!name) return;
  if (designs.list.some(d => d.name === name)) { designNote('That name is taken.'); field.focus(); field.select(); return; }   // (never over another one)
  const rec = await saveDesign(droneGallery.saving, { name, over: null }); if (!rec) return;
  $('#droneSaveDlg').close(); droneGalleryShow('d:' + rec.id);
});
// In the selected drone's place, where that one is; for the drone it is itself: back to how it was saved
function droneReplaceItem(rec) {
  const d = fleet.selected; if (!d) return [];
  if (designRecord(d) !== rec) return [[`Put in place of ${fleetName(d)}`, async () => { if (await askToSave(rec.name, () => openDesign(rec))) droneGalleryDone(); }]];
  return designKept(d) ? [] : [['Undo changes since saved', () => { if (confirm(`Put ${fleetName(d)} back to how it was saved?`)) { openDesign(rec); droneGalleryDone(); } }]];
}
function droneGalleryDelete(rec) { if (confirm(robotSays(`Delete “%”? Drones on the map stay.`).replace('%', () => rec.name))) removeDesign(rec.id); }
// A card brought into sight and marked, after it was saved or imported
function droneGalleryShow(key) {
  $('#droneFind').value = ''; droneGalleryFilter();
  for (const [k, c] of droneGallery.cards) c.node.classList.toggle('new', k === key);
  droneGallery.cards.get(key)?.node.scrollIntoView({ block: 'nearest' });
}

/* ───────── import: a shared link or code (share.js), or a file ───────── */
function droneImportOpen() {
  $('#droneImportText').value = ''; droneImportSay(''); $('#droneImportDlg').showModal(); $('#droneImportText').focus();
}
function droneImportSay(t) { const n = $('#droneImportMsg'); n.textContent = t; n.className = 'hint bad'; }
// Into your drones; where the browser keeps no more, on the map
async function droneImport(read) {
  let got; droneImportSay('');
  try { got = await read(); } catch (e) { droneImportSay(e.message); return; }
  const rec = { id: newId(), name: designFreeName(got.name || 'Imported drone'), savedAt: Date.now(), design: got.design }, kept = await storeDesign(rec);
  $('#droneImportDlg').close();
  if (kept) { renderDesigns(); droneGalleryShow('d:' + rec.id); designNote(`Imported “${rec.name}”.`); }
  else if (droneGalleryAdd(() => fleetCreate('quadx', { design: rec.design, name: rec.name, designName: rec.name }))) designNote(`“${rec.name}” is on the map only: this browser has no room to save it.`);
}
$('#droneImportGo').addEventListener('click', () => droneImport(() => readDesignCode($('#droneImportText').value)));
$('#droneImportPick').addEventListener('click', () => $('#droneImportFile').click());
$('#droneImportFile').addEventListener('change', e => {
  const f = e.target.files[0]; e.target.value = ''; if (!f) return;
  droneImport(async () => {
    try { const got = readDesignFile(await f.text()); return { ...got, name: got.name || f.name.replace(/\.json$/i, '') }; }
    catch (err) { throw new Error(/^a backup/.test(err.message) ? `${f.name} is ${err.message}.` : `${f.name} isn’t a drone.`); }
  });
});

function droneGalleryRender() {
  const items = droneGalleryItems(), G = droneGallery, all = Object.values(items).flat();
  for (const [key, card] of G.cards) { const it = all.find(x => x.key === key); if (!it || it.sig !== card.sig) droneCardRemove(card); }
  for (const [set, list] of Object.entries(items)) {
    const grid = G.node.querySelector(`[data-set=${set}] [role=list]`);
    for (const it of list) {
      let card = G.cards.get(it.key); if (!card) { card = set === 'here' ? droneHereCard(it) : droneCard(it); G.cards.set(it.key, card); G.seen.observe(card.node); }
      card.it = it; card.call(it.name);
      if (set === 'here') { card.node.classList.toggle('cur', it.drone === fleet.selected); droneSaveState(card); card.del.disabled = fleet.drones.length < 2; card.del.title = card.del.disabled ? 'The only drone on the map stays' : 'Take it off the map'; }
      grid.append(card.node);
    }
  }
  G.node.querySelector('.object-find').hidden = items.mine.length <= DRONE_GALLERY_FILTER;
  setText($('#droneWhere'), designs.where === 'account' ? 'In your account' : 'In this browser only');
  droneGalleryFilter();
}
function droneGalleryFilter() {
  const find = $('#droneFind'), q = find.closest('[hidden]') ? '' : find.value.trim().toLowerCase(); let n = 0;
  for (const c of droneGallery.cards.values()) if (!c.it.drone) { c.node.hidden = !`${c.it.name} ${c.it.sub}`.toLowerCase().includes(q); n += !c.node.hidden; }
  for (const set of ['mine', 'layouts']) { const box = droneGallery.node.querySelector(`[data-set=${set}]`); box.hidden = !!q && ![...box.querySelector('[role=list]').children].some(x => !x.hidden); }
  $('#droneMineNone').hidden = !!designs.list.length; $('#droneNone').hidden = !!n;
}

/* ───────── the cards ───────── */
const DRONE_SHARE_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="3.5" r="1.8"/><circle cx="12" cy="12.5" r="1.8"/><circle cx="4" cy="8" r="1.8"/><path d="m5.6 7.1 4.8-2.7M5.6 8.9l4.8 2.7"/></svg>';
const DRONE_MORE_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true" fill="currentColor"><circle cx="3.5" cy="8" r="1.4"/><circle cx="8" cy="8" r="1.4"/><circle cx="12.5" cy="8" r="1.4"/></svg>';
const DRONE_PEN_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.3" stroke-linejoin="round"><path d="M3 13l.7-3L10.9 2.8a1 1 0 0 1 1.4 0l.9.9a1 1 0 0 1 0 1.4L6 12.3 3 13z"/></svg>';
function droneCardStart(it, does) {
  const card = { it, sig: it.sig, figure: null, says: [] };   // says: [node, what a screen reader hears, % its name]: it can get another name
  card.stage = new ObjectStage({ label: '', page: true, onTap: () => card.it.use() }); card.stage.shown = false; card.stage.hold = true;
  card.say = (node, text) => { card.says.push([node, text]); return node; };
  card.say(card.stage.canvas, `%, in 3D. Arrow keys turn it, + and − zoom, Enter ${does} it.`);
  card.name = it.rename ? droneNameField(card) : el('strong', { class: 'object-card__name' });
  card.call = name => {
    if (!it.rename) { setText(card.name, name); card.name.title = name; } else if (document.activeElement !== card.field) card.field.value = name;
    for (const [node, text] of card.says) node.setAttribute('aria-label', text.replace('%', name));
  };
  return card;
}
// Its name, to type another in: Enter or leaving it keeps it, Esc leaves it as it was
function droneNameField(card) {
  const field = card.field = card.say(UI.input({ class: 'drone-name', type: 'text', maxlength: '60', autocomplete: 'off', spellcheck: 'false', title: 'Rename' }), 'Name of %');
  field.addEventListener('change', async () => { await card.it.rename(field.value); field.value = card.it.name; });
  field.addEventListener('keydown', e => {
    if (e.key === 'Enter') field.blur();
    else if (e.key === 'Escape') { e.preventDefault(); field.value = card.it.name; field.blur(); }
  });
  return el('label', { class: 'drone-name-row' }, field, el('span', { class: 'drone-pen', html: DRONE_PEN_ICON }));
}
const droneShareButton = card => card.say(UI.button({ class: 'icon-btn drone-icon drone-share', 'data-drone-share': card.it.key, title: 'Share with a link', html: DRONE_SHARE_ICON, onclick: () => openShare(card.it.name, card.it.design()) }), 'Share %');
// What else there is to do with it. items: [[what, does()]], after Rename and Export
function droneMoreButton(card, items) {
  const all = () => [['Rename', () => { card.field.focus(); card.field.select(); }], ['Export to a file', () => exportDesign(card.it.name, card.it.design())], ...items()];
  const menu = menuButton({ icon: DRONE_MORE_ICON, over: true, cls: 'drone-icon', label: 'More', title: 'Rename, export …', items: () => all().map(([label], value) => ({ value, label })), onPick: i => all()[i][1]() });
  card.say(menu.btn, 'More for %'); menu.btn.dataset.droneMore = card.it.key; return menu.node;
}
function droneCard(it) {   // one to add
  const card = droneCardStart(it, 'adds'), sub = it.sub || '\u00a0'; card.facts = el('dl', { class: 'drone-facts' });
  card.node = UI.card({ class: 'object-card drone-card3d', role: 'listitem', 'data-drone-item': it.key, title: it.title || null }, card.stage.node,
    el('div', { class: 'object-card__foot' }, card.name, el('div', { class: 'drone-acts' }, el('p', { class: 'hint', text: sub, title: it.sub || null }),
      ...(it.saved ? [droneShareButton(card), droneMoreButton(card, () => [...droneReplaceItem(card.it.saved), ['Delete', () => droneGalleryDelete(card.it.saved)]])] : []),
      card.say(UI.button({ class: 'btn', 'data-drone-add': it.key, onclick: () => card.it.use() }, 'Add'), 'Add %'))),
    card.facts);
  return card;
}
function droneHereCard(it) {   // one on the map: a row
  const card = droneCardStart(it, 'selects'), d = it.drone; card.facts = el('p', { class: 'hint' });
  card.del = card.say(UI.button({ class: 'icon-btn', 'data-drone-remove': d.id, onclick: () => droneGalleryRemove(d) }, '×'), 'Take % off the map');
  card.save = UI.button({ class: 'btn sm', 'data-drone-save': d.id, onclick: () => droneGallerySave(d) }, 'Save');
  card.node = UI.card({ class: 'drone-row', role: 'listitem', 'data-drone-item': it.key }, card.stage.node, el('div', { class: 'drone-row__body' }, el('div', { class: 'drone-row__top' }, card.name, card.del), card.facts,
    el('div', { class: 'drone-acts' }, card.save, card.say(UI.button({ class: 'btn sm', 'data-drone-save-as': d.id, 'aria-haspopup': 'dialog', title: 'Keep it as a new drone, under another name', onclick: () => droneSaveAsOpen(d) }, 'Save as…'), 'Save % as a new drone'),
      droneShareButton(card), droneMoreButton(card, () => []))));
  return card;
}
function droneSaveState(card) {   // Save, with a dot when it was edited; Saved when there is nothing to save
  const d = card.it.drone, kept = designKept(d), rec = designRecord(d), b = card.save, edited = !kept && !!d.unsaved;
  setText(b, kept ? 'Saved' : 'Save'); b.disabled = kept; b.classList.toggle('unsaved', edited); b.setAttribute('aria-label', `${kept ? 'Saved' : 'Save'} ${fleetName(d)}${edited ? ', unsaved changes' : ''}`);
  b.title = kept ? 'Saved as it is now' : (edited ? 'Unsaved changes. ' : '') + (rec ? `Update “${rec.name}” in ${robotSays('My drones')}` : robotSays('Keep it in My drones'));
}
function droneGalleryStates() { if (droneGallery.node) for (const c of droneGallery.cards.values()) if (c.it.drone) droneSaveState(c); }
function droneCardRemove(card) {
  droneGallery.seen.unobserve(card.node); card.stage.remove(); objectFigureFree(card.figure); card.node.remove(); droneGallery.cards.delete(card.it.key);
}
// A card is read when it first comes into sight, one a turn, so the window opens at once and the simulator goes on under it.
function droneGallerySeen(entries) {
  for (const e of entries) {
    const card = [...droneGallery.cards.values()].find(c => c.node === e.target); if (!card) continue;
    card.stage.shown = e.isIntersecting; if (!e.isIntersecting) continue;
    if (card.figure) card.stage.draw(); else if (!card.failed && !droneGallery.waiting.includes(card)) droneGallery.waiting.push(card);
  }
  droneGalleryNext();
}
async function droneGalleryNext() {
  const G = droneGallery; if (G.reading) return; G.reading = true;
  try {
    for (let card; (card = G.waiting.shift());) {
      if (G.cards.get(card.it.key) !== card || card.figure) continue;
      try { droneCardShow(card, droneGalleryRead(card.it)); } catch (e) { card.failed = true; card.stage.say('No picture: ' + e.message); }
      await new Promise(ok => setTimeout(ok));
    }
  } finally { G.reading = false; }
}
function droneCardShow(card, read) {
  const fig = card.figure = read.figure, box = new THREE.Box3();
  const fit = () => {   // (again when an imported part's model has come)
    const facts = droneFacts(read, boxOf(fig, box, o => o !== fig.userData.nose)), s = boxOf(fig, box, () => true).getSize(new THREE.Vector3());   // (its size without the red mark at the front)
    card.stage.frame(box.getCenter(new THREE.Vector3()), Math.max(Math.hypot(s.x, s.y) * 0.42, Math.hypot(s.y, s.z) / 2, Math.hypot(s.x, s.z) / 2));   // (flat and wide, as most are: it fills the picture's width)
    if (card.it.drone) setText(card.facts, `${read.drive ? droneCount(read.wheels, 'wheel') : read.flies || !read.turning ? droneCount(read.stats.motors, 'motor') : droneCount(read.turning, 'joint')} · ${droneMass(read.stats.mass)}`);
    else card.facts.replaceChildren(...facts.map(([k, v]) => el('div', {}, el('dt', { text: k }), el('dd', { text: v }))));
  };
  card.stage.hold = false; card.stage.root.add(fig); fig.userData.draw = fit; fit();
  card.stage.say(objectGl.renderer ? '' : 'No 3D picture: this browser has no WebGL left.');
}
$('#droneGalleryBtn').addEventListener('click', droneGalleryOpen);
