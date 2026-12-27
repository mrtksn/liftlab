'use strict';
// The Ground tab: what comes from the drone (the same telemetry snapshots as Flight: telemetry.js), and the links that
// carry it (link.js: the design's list, shown and edited here).

const GS_UI = { built: false, w: {}, next: 0, links: '' };
// The way the drone came over the last seconds, for the Surroundings gauge: off its spot, in axes that don't turn with it (so
// the gauge can turn it under the nose). Begun again when it stops holding: another spot then.
const GS_WAY = { s: 10, every: 0.1, at: [] };
TELEMETRY.listeners.add(sample => {
  const p = sample?.goals?.place, W = GS_WAY.at; if (!p) { W.length = 0; return; }
  if (W.length && sample.time - W[W.length - 1][0] < GS_WAY.every) return;
  const y = (sample.attitude?.yaw || 0) * D2R, c = Math.cos(y), s = Math.sin(y);
  W.push([sample.time, c * p.forward - s * p.left, s * p.forward + c * p.left]); while (W[0][0] < sample.time - GS_WAY.s) W.shift();
});
// How near to the floor and how far above it the program may fly: its sliders floorMin and floorMax, or null
function gsLimits() {
  const R = rtNow(), v = n => { const k = R?.C.panel.knobs.find(k => k.name === n); return k ? +(R.knobs?.[n] ?? k.value) : NaN; }, min = v('floorMin'), max = v('floorMax');
  return Number.isFinite(min) && Number.isFinite(max) ? { min, max: Math.max(min, max) } : null;
}
function gsWay(sample) {   // [[forward, left]…] as the drone points now, to where it is
  const p = sample.goals.place, y = (sample.attitude?.yaw || 0) * D2R, c = Math.cos(y), s = Math.sin(y);
  return [...GS_WAY.at.map(([, X, Y]) => [c * X + s * Y, c * Y - s * X]), [p.forward, p.left]];
}
// Pinned instruments (by title) sit in a strip at the top of the Ground tab that stays put while the rest scrolls.
const gsPins = {
  get() { try { return new Set(JSON.parse(localStorage.getItem('liftlab.gs.pins') || '[]').map(k => k === 'Position' ? 'Surroundings' : k)); } catch (e) { return new Set(); } },
  set(p) { try { localStorage.setItem('liftlab.gs.pins', JSON.stringify([...p])); } catch (e) {} GS_UI.built = false; renderGs(true); },
  toggle(key) { if (overHas('paneGs|' + key)) { overBack('paneGs|' + key); return; } const p = this.get(); if (!p.delete(key)) p.add(key); this.set(p); },
  drop(key) { const p = this.get(); if (p.delete(key)) this.set(p); },
  keep(key) { this.set(this.get().add(key)); },
};
// An instrument's pin: a toggle in its heading
function gsPinButton(key) {
  const b = UI.button({ type: 'button', class: 'gs-pin' }); cardPinShow(b, key, gsPins.get().has(key), overHas('paneGs|' + key));
  b.innerHTML = '<svg viewBox="0 0 16 16" aria-hidden="true"><path d="M6 1.5h4l-.6 4.2 2.6 2.3v1H8.6V14L8 15l-.6-1V9H4V8l2.6-2.3z"/></svg>';
  b.addEventListener('click', () => gsPins.toggle(key));
  return b;
}
function buildGs() {
  const pane = $('#paneGs');
  // The real-drone action keeps its bound handlers and focus across rebuilds.
  for (const child of [...pane.children]) if (child.id !== 'liveConnectSec') child.remove();
  const W = GS_UI.w = { mode: GSW.badge(), horizon: GSW.horizon(), tape: GSW.tape(), goes: GSW.facts([['does', 'Now'], ['speed', 'Speed'], ['heading', 'Heading'], ['start', 'From start'], ['above', 'Above start']]),
    hold: GSW.badge(), spot: GSW.spot(), facts: GSW.facts([['floor', 'Above floor'], ['start', 'Above start'], ['baro', 'Barometer'], ['off', 'Off by'], ['speed', 'Speed'], ['quality', 'Camera'], ['match', 'Floor match']]), side: GSW.side() };
  GS_UI.keys = [GSW.key(), GSW.key()]; W.tape.el.dataset.robot = 'fly'; W.goes.el.dataset.robot = 'ground';   // (a height to fly at, or how it drives)
  const pins = gsPins.get(), pinned = el('div', { class: 'gs-pinned', id: 'gsPinned' }), instruments = el('div', { class: 'gs-instruments' });
  const place = (section, title) => {   // its heading with its pin, then where it goes: the top strip or the list
    section.dataset.pin = title;
    const h = section.querySelector('h3'); h.classList.add('gs-instrument-head'); h.append(gsPinButton(title));
    (pins.has(title) ? pinned : instruments).append(section);
  };
  place(fvAirframeNode(), 'Airframe');
  place(el('section', { class: 'gs-instrument' }, el('h3', {}, el('span', { text: 'Flight', 'data-robot-text': 'Motion' })), el('div', { class: 'gs-moderow' }, W.mode.el, GS_UI.keys[0]), el('div', { class: 'w-flight' }, W.horizon.el, W.tape.el, W.goes.el)), 'Flight');
  place(GS_UI.place = el('section', { class: 'gs-instrument', id: 'gsSurroundings' }, el('h3', { text: 'Surroundings' }), el('div', { class: 'gs-moderow' }, W.hold.el, GS_UI.keys[1]), el('div', { class: 'w-flight' }, W.spot.el, W.facts.el), W.side.el), 'Surroundings');
  place(onboardCard(), 'Camera');
  pinned.hidden = !pinned.childElementCount; pane.prepend(pinned);
  pane.append(
    UI.section({ class: 'sec gs-sec', id: 'gsTelemetrySec' }, el('h2', { text: 'Telemetry' }), el('p', { class: 'hint', id: 'gsTelemetrySource' }), instruments),
    UI.section({ class: 'sec gs-sec', id: 'gsLinksSec' }, el('h2', { text: 'Links' }), el('p', { class: 'hint', text: 'The drone uses the first one that works. The rest stand by.', 'data-robot-text': 'It uses the first one that works. The rest stand by.' }),
      el('div', { class: 'gs-links', id: 'gsLinks', role: 'list' }), el('div', { id: 'gsLinkShared' })));
  GS_UI.links = ''; GS_UI.built = true; robotWords(pane); cardPinsDecorate();   // (one over the 3D view is there at once)
}

/* ── the links ── */
const linkOpen = new Set();   // the ones whose settings are unfolded
function linkRow(l, i, n) {
  const K = LINK_KINDS[l.kind], T = radioType(l.kind), id = 'gsLink-' + l.kind;
  const on = el('input', { type: 'checkbox', id, 'aria-label': `Use ${K.label}` }); on.checked = l.on;
  on.addEventListener('change', () => { if (on.checked) linkOpen.add(l.kind); linkSet(l.kind, { on: on.checked }); dlLinksChanged(); renderGs(true); });
  const move = (by, label, text) => { const b = UI.button({ class: 'btn sm', id: `${id}-${by < 0 ? 'up' : 'down'}`, text, title: label, 'aria-label': `${label}: ${K.label}`, onclick: () => { linkMove(l.kind, by); dlLinksChanged(); renderGs(true); } }); b.disabled = !(i + by >= 0 && i + by < n); return b; };
  const set = (key, v) => { linkSet(l.kind, { [key]: v }); dlLinksChanged(); };
  const pick = (key, label, options, hint) => UI.field({ label, class: 'gs-sel', ...(hint ? { hint } : {}) }, UI.choice({ id: `${id}-${key}`, label, options, value: l[key], onChange: v => set(key, +v) }));
  const tick = (key, label) => { const x = el('input', { type: 'checkbox', id: `${id}-${key}` }); x.checked = l[key]; x.addEventListener('change', () => set(key, x.checked)); return el('label', { class: 'check' }, x, label); };
  const port = (key, label, ok = linkPortOk, most = 61) => {
    const x = UI.input({ type: 'text', id: `${id}-${key}`, value: l[key], maxlength: String(most), spellcheck: 'false', autocomplete: 'off' });
    x.addEventListener('change', () => { const v = x.value.trim(); if (!ok(v)) { x.setAttribute('aria-invalid', 'true'); return; } x.removeAttribute('aria-invalid'); set(key, v); });
    return UI.field({ label, class: 'gs-sel gs-port' }, x);
  };
  const nums = (T.fields || []).filter(f => !f.choices).map(f => hardwareTypeField(K.label, `${id}-${f.path[0]}`, f, radioSetting(l, f.path[0], T), v => set(f.path[0], v)));
  const more = UI.details({ class: 'gs-link-more', title: 'Settings', open: linkOpen.has(l.kind) },
    el('div', { class: 'gs-row' }, pick('hz', 'Telemetry', LINK_HZ), tick('logs', 'Program logs'), tick('files', 'Programs and logs'), 'pictures' in l ? tick('pictures', 'Camera pictures') : null),
    K.settings.length || nums.length ? el('div', { class: 'gs-row' }, ...K.settings.map(s => pick(s.key, s.label, s.options)), ...nums) : null,
    K.ends ? el('div', { class: 'gs-row' }, port('port', `${K.ends[0]}, on the drone's Pi`), 'ce' in l ? pick('ce', 'CE pin', boardGpio((boardOf('nav') || {}).kind).map(p => [p, 'GPIO ' + p])) : null, port('ground', `${K.ends[1]}, on this computer`)) : null,
    'broker' in l ? el('div', { class: 'gs-row' }, port('broker', 'Broker', linkBrokerOk, 95)) : null,
    el('p', { class: 'hint', text: K.wire }),
    el('div', { class: 'dactions' }, ['espnow', 'ble', 'nrf24'].includes(T.carrier) ? UI.button({ class: 'btn sm', text: 'Install an ESP32 radio…', onclick: () => openInstall('radio') }) : null,
      typeEditBtn('radios', l.kind, t => { linkUse(l.kind, t.id); linkOpen.add(t.id); dlLinksChanged(); renderGs(true); }, 'type-edit-link-' + l.kind)));
  more.addEventListener('toggle', () => { if (more.open) linkOpen.add(l.kind); else linkOpen.delete(l.kind); });
  return el('div', { class: 'gs-link' + (l.on ? '' : ' is-off'), role: 'listitem', 'data-link': l.kind },
    el('div', { class: 'gs-link-head' }, el('label', { class: 'check' }, on, el('b', { text: K.label })), el('span', { class: 'gs-link-state', 'data-state': l.kind }), move(-1, 'Use it earlier', '↑'), move(1, 'Use it later', '↓')), more);
}
function linkSharedRow() {
  const inp = UI.input({ type: 'text', id: 'gsLinkPhrase', value: linkPhrase(), maxlength: '31', spellcheck: 'false', autocomplete: 'off' });
  const take = () => { const p = linkPhraseOk(inp.value); if (!p) { inp.setAttribute('aria-invalid', 'true'); return; } inp.removeAttribute('aria-invalid'); inp.value = p; if (p !== linkPhrase()) { instSave('linkPhrase', p); dlLinksChanged(); } };
  inp.addEventListener('change', take); inp.addEventListener('keydown', e => { if (e.key === 'Enter') { e.preventDefault(); take(); } });
  return [UI.field({ label: 'Link phrase', class: 'gs-sel gs-port', hint: 'Both ends sign with it, so another page can\'t take the drone. Kept in this browser.' }, inp),
    el('p', { class: 'hint', text: 'After a change here, Upload (Computers) puts the links on the drone\'s Pi too.' })];
}
function renderLinks() {
  const list = linksAll(), key = JSON.stringify([list, linkPhrase(), typesRev]);
  if (key !== GS_UI.links) {
    GS_UI.links = key;
    keepFocus(() => { $('#gsLinks').replaceChildren(...list.map((l, i) => linkRow(l, i, list.length))); $('#gsLinkShared').replaceChildren(...(linksTunnel() ? linkSharedRow() : [])); robotWords($('#gsLinksSec')); });
  }
  for (const s of document.querySelectorAll('#gsLinks [data-state]')) {
    const [text, tone] = dlLinkState(s.dataset.state); setText(s, text); s.dataset.tone = tone;
  }
}
// Show the links (Computers → its Links buttons)
function openLinks() { document.querySelectorAll('dialog[open]').forEach(d => d.close()); UI_PANELS.select('gs'); renderGs(true); $('#gsLinksSec').scrollIntoView({ block: 'start' }); }

function renderGs(force) {
  if (paneAsleep('paneGs')) return;
  const now = performance.now(); if (!force && now < GS_UI.next) return; GS_UI.next = now + 200;
  const { source, sample } = TELEMETRY;
  if (GS_UI.generation !== TELEMETRY.generation) { GS_UI.generation = TELEMETRY.generation; GS_UI.built = false; }
  if (!GS_UI.built) keepFocus(buildGs);
  const W = GS_UI.w, t = source.live ? now / 1000 : S.t;
  setText($('#gsTelemetrySource'), telemetryTitle());
  renderLinks();
  // (a program that holds no place has no Surroundings; the strip of pinned ones goes with its last)
  const panel = rtNow()?.C.panel; GS_UI.place.hidden = !rtHoldsPlace(panel); $('#gsCamera').hidden = !onboard.pose;
  { const strip = $('#gsPinned'); strip.hidden = ![...strip.children].some(x => !x.hidden); }
  GS_UI.keys[0].hidden = !sample?.goals?.lean && sample?.goals?.climb === undefined;
  if (sample) {
    const seen = field => sample.at?.[field] ?? (source.live ? sample.received : sample.time);
    if (sample.state) W.mode.set(sample.state, seen('state'), /Error|Halted|Crashed/.test(sample.state) ? 'bad' : '');
    const g = sample.goals, at = g && seen('goals');
    W.horizon.goal(g?.lean ? { roll: g.lean.roll * D2R, pitch: g.lean.pitch * D2R } : null, at);
    W.tape.goal(g?.climb ?? null, at);
    if (!robotFlies()) {
      const now = rtStateNow(panel, sample.show), m = g?.map, v = g?.speed, a = sample.attitude?.yaw, far = x => Math.abs(x) < 1 ? `${Math.round(x * 100)} cm` : `${x.toFixed(2)} m`;
      W.goes.set({ does: now?.[0], speed: v && `${Math.hypot(v.forward, v.left).toFixed(2)} m/s`, heading: Number.isFinite(a) ? `${Math.round(-a) || 0}°` : undefined, start: m && far(Math.hypot(m.x, m.y)), above: m && far(m.above) }, at ?? seen('attitude'));
    }
    const m = g?.map, P = m && SPACE_NOW.P, met = x => Number.isFinite(x) ? `${x.toFixed(2)} m` : undefined;
    W.side.el.hidden = !m;
    if (m) W.side.set(P, g, gsLimits(), at);
    if (g && (g.hold !== undefined || g.place)) {
      const cm = x => x < 1 ? `${Math.round(x * 100)} cm` : `${x.toFixed(2)} m`;
      W.hold.set(g.hold === undefined ? 'Holding' : RT_HOLD[g.hold] ?? String(g.hold), at, ['', 'warn', 'good', 'bad', 'bad'][g.hold ?? 2] || '');
      W.spot.set(g, g.place ? gsWay(sample) : [], at, P, P && SPACE_NOW.F);
      W.facts.set({ floor: met(m ? m.above - m.floor : g.height ?? (g.range > 0 ? g.range : undefined)), start: met(m?.above), baro: met(P && P.baro0 != null ? P.baro - P.baro0 : undefined), off: g.place && cm(Math.hypot(g.place.forward, g.place.left)), speed: g.speed && `${Math.hypot(g.speed.forward, g.speed.left).toFixed(2)} m/s`,
        quality: g.quality === undefined ? undefined : `${Math.round(g.quality * 100)} %`, match: m && spaceMatch() }, at);
    }
    if (sample.attitude) {
      const { roll, pitch, yaw } = sample.attitude;
      W.horizon.set({ roll: roll * D2R, pitch: pitch * D2R, yaw: Number.isFinite(yaw) ? yaw * D2R : 0 }, seen('attitude'));
    }
    const h = heightNow(sample); if (Number.isFinite(h)) W.tape.height(h, seen(g?.height !== undefined ? 'goals' : 'baro'));
    if (Number.isFinite(sample.range)) W.tape.range(sample.range, seen('range'));
    if (Number.isFinite(sample.climb)) W.tape.climb(sample.climb, seen('baro'));
  }
  for (const w of Object.values(W)) w.age(t);
}
