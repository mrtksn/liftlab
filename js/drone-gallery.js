'use strict';
// The Drones window (+ Add drone in the top bar): the drones on the map, each to share with a link (share.js) or take off
// it, and under them every drone there is to add: the designs you saved and the layouts LiftLab comes with, each in 3D
// with its main figures. A design somebody shared comes in here too.
//
// A card's picture and figures come from the design itself, put in a drone's place for a moment (droneGalleryRead), so
// they are what the simulator would fly. The pictures are the Object library's (object-preview.js): one renderer, made
// when a window opens and gone when it closes.
const droneGallery = { node: null, cards: new Map(), waiting: [], reading: false, seen: null };   // cards: key → { it, sig, node, stage, facts, name, figure }
const DRONE_GALLERY_FILTER = 8;   // more saved designs than this: a box to find one by name

/* ───────── what there is to show ───────── */
// { key, sig (another one: drawn again), name, sub, title, put() (it, in a drone's place), use(), design() (to share it) }
const droneLayoutName = p => { const m = /^(.*?)\s*(?:\((.*)\))?$/.exec(p.label); return { name: m[1], sub: m[2] || '' }; };
const droneCount = (n, one) => `${n} ${one}${n === 1 ? '' : 's'}`;
function droneGalleryItems() {
  return {
    here: fleet.drones.map(d => ({ key: 'm:' + d.id, sig: '', drone: d, name: fleetName(d), use: () => droneGalleryPick(d), design: () => withDrone(d, designOf) })),
    mine: designs.list.map(d => ({ key: 'd:' + d.id, sig: String(d.savedAt || ''), name: d.name || 'Untitled design', sub: d.savedAt ? new Date(d.savedAt).toLocaleDateString([], { day: 'numeric', month: 'short', year: 'numeric' }) : '',
      put: () => { droneGalleryFiles(d.design); designInto(d.design); }, design: () => d.design,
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
  const read = () => ({ figure: objectDroneFigure(null, true), stats: droneDesignStats(), servos: cfg.comps.filter(c => c.type === 'joint').length, pack: { ...battCfg() } });
  return it.drone ? withDrone(it.drone, read) : withDrone({ state: droneCopy(droneTemplate) }, () => { it.put(); flightPrepare(); return read(); });
}
const droneMass = kg => kg < 0.9995 ? Math.round(kg * 1000) + ' g' : kg.toFixed(2) + ' kg';
function droneFacts({ stats: s, servos, pack }, box) {
  const size = box.getSize(new THREE.Vector3());
  return [['Size', `${Math.round(size.x * 100)} × ${Math.round(size.y * 100)} cm`], ['Mass', droneMass(s.mass)],
    ['Motors', servos ? `${s.motors} + ${droneCount(servos, 'servo')}` : s.motors || 'none'], ['Thrust', s.motors ? s.tw.toFixed(1) + '× weight' : '–'],
    ['Battery', `${pack.cells}S · ${+pack.capacity.toFixed(2)} Ah`]];
}

/* ───────── the window ───────── */
function droneGalleryOpen() {
  if (droneGallery.node || !fleet.ready) return;
  const set = (key, title) => el('section', { class: 'drone-set', 'data-set': key, 'aria-labelledby': 'droneSet-' + key }, el('h3', { class: 'ui-heading', id: 'droneSet-' + key, text: title }), el('div', { class: key === 'here' ? 'drone-here' : 'object-grid', role: 'list' }));
  const find = UI.input({ type: 'search', id: 'droneFind', placeholder: 'Filter by name', 'aria-label': 'Filter drones', oninput: droneGalleryFilter });
  const dlg = droneGallery.node = el('dialog', { id: 'droneGalleryDlg', class: 'ask ui-dialog object-dialog', 'aria-labelledby': 'droneGalleryTitle' },
    el('div', { class: 'dialog-toolbar' }, el('h2', { id: 'droneGalleryTitle', text: 'Drones' }),
      el('div', { class: 'dialog-actions' }, UI.button({ class: 'btn', id: 'droneShared', onclick: openShareIn }, 'Open a shared design…'), UI.button({ class: 'btn', id: 'droneGalleryClose', onclick: droneGalleryClose }, 'Close'))),
    el('p', { class: 'note', 'data-design-note': '', role: 'status', hidden: '' }),
    el('div', { class: 'object-gallery drone-gallery' }, set('here', 'On the map'), el('div', { class: 'object-find' }, find), set('mine', 'My designs'), set('layouts', 'Layouts'), el('p', { class: 'hint', id: 'droneNone', hidden: '', text: 'No match.' })));
  dlg.addEventListener('close', e => { if (e.target === dlg) droneGalleryClose(); });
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
function droneGalleryDone() { droneGalleryClose(); if (document.activeElement?.id === 'droneAdd') document.activeElement.blur(); }   // (its button doesn't keep the keyboard: Space flies)
function droneGalleryRemove(d) {
  if (confirm(`Take ${fleetName(d)} off the map? Saved designs are kept.`) && fleetRemove(d.id)) droneGalleryRender();
}
function droneGallerySync() { if (droneGallery.node) droneGalleryRender(); }   // (the saved designs changed: designs.js)

function droneGalleryRender() {
  const items = droneGalleryItems(), G = droneGallery, all = Object.values(items).flat();
  for (const [key, card] of G.cards) { const it = all.find(x => x.key === key); if (!it || it.sig !== card.sig) droneCardRemove(card); }
  for (const [set, list] of Object.entries(items)) {
    const box = G.node.querySelector(`[data-set=${set}]`), grid = box.lastChild; box.hidden = !list.length;
    for (const it of list) {
      let card = G.cards.get(it.key); if (!card) { card = set === 'here' ? droneHereCard(it) : droneCard(it); G.cards.set(it.key, card); G.seen.observe(card.node); }
      card.it = it; setText(card.name, it.name); card.name.title = it.name;
      if (set === 'here') { card.node.classList.toggle('cur', it.drone === fleet.selected); card.del.disabled = fleet.drones.length < 2; card.del.title = card.del.disabled ? 'The only drone on the map stays' : 'Take it off the map'; }
      grid.append(card.node);
    }
  }
  G.node.querySelector('.object-find').hidden = items.mine.length <= DRONE_GALLERY_FILTER;
  droneGalleryFilter();
}
function droneGalleryFilter() {
  const find = $('#droneFind'), q = find.closest('[hidden]') ? '' : find.value.trim().toLowerCase(); let n = 0;
  for (const c of droneGallery.cards.values()) if (!c.it.drone) { c.node.hidden = !`${c.it.name} ${c.it.sub}`.toLowerCase().includes(q); n += !c.node.hidden; }
  for (const set of ['mine', 'layouts']) { const box = droneGallery.node.querySelector(`[data-set=${set}]`); box.hidden = ![...box.lastChild.children].some(x => !x.hidden); }
  $('#droneNone').hidden = !!n;
}

/* ───────── the cards ───────── */
const DRONE_SHARE_ICON = '<svg viewBox="0 0 16 16" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="3.5" r="1.8"/><circle cx="12" cy="12.5" r="1.8"/><circle cx="4" cy="8" r="1.8"/><path d="m5.6 7.1 4.8-2.7M5.6 8.9l4.8 2.7"/></svg>';
const droneShareButton = card => UI.button({ class: 'icon-btn drone-share', 'data-drone-share': card.it.key, title: 'Share it with a link', 'aria-label': 'Share ' + card.it.name, html: DRONE_SHARE_ICON, onclick: () => openShare(card.it.name, card.it.design()) });
function droneCardStart(it, does) {
  const card = { it, sig: it.sig, figure: null };
  card.stage = new ObjectStage({ label: `${it.name}, in 3D. Arrow keys turn it, + and − zoom, Enter ${does} it.`, page: true, onTap: () => card.it.use() }); card.stage.shown = false; card.stage.hold = true;
  card.name = el('strong', { class: 'object-card__name' });
  return card;
}
function droneCard(it) {   // one to add
  const card = droneCardStart(it, 'adds'); card.facts = el('dl', { class: 'drone-facts' });
  card.node = UI.card({ class: 'object-card drone-card3d', role: 'listitem', 'data-drone-item': it.key, title: it.title || null }, card.stage.node,
    el('div', { class: 'object-card__foot' }, el('div', { class: 'object-card__text' }, card.name, el('p', { class: 'hint', text: it.sub || '\u00a0', title: it.sub || null })),
      it.design ? droneShareButton(card) : null, UI.button({ class: 'btn', 'data-drone-add': it.key, 'aria-label': 'Add ' + it.name, onclick: () => card.it.use() }, 'Add')),
    card.facts);
  return card;
}
function droneHereCard(it) {   // one on the map: a row
  const card = droneCardStart(it, 'selects'); card.facts = el('p', { class: 'hint' });
  card.del = UI.button({ class: 'icon-btn', 'data-drone-remove': it.drone.id, 'aria-label': `Take ${it.name} off the map`, onclick: () => droneGalleryRemove(it.drone) }, '×');
  card.node = UI.card({ class: 'drone-row', role: 'listitem', 'data-drone-item': it.key }, card.stage.node, el('div', { class: 'object-card__text' }, card.name, card.facts), droneShareButton(card), card.del);
  return card;
}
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
    if (card.it.drone) setText(card.facts, `${droneCount(read.stats.motors, 'motor')} · ${droneMass(read.stats.mass)}`);
    else card.facts.replaceChildren(...facts.map(([k, v]) => el('div', {}, el('dt', { text: k }), el('dd', { text: v }))));
  };
  card.stage.hold = false; card.stage.root.add(fig); fig.userData.draw = fit; fit();
  card.stage.say(objectGl.renderer ? '' : 'No 3D picture: this browser has no WebGL left.');
}
$('#droneAdd').addEventListener('click', droneGalleryOpen);
