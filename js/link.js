'use strict';
// The links between the ground and the drone's Pi. The design has a list of them (computers().links), first the one
// to use when several are up: each carries the same things (runner/link), so the drone flies over whichever is there.
// What a slow one carries is its own choice: how often the telemetry comes (hz, 0: as it's made), the program's log
// lines (logs), programs and flight logs (files), and the cameras' pictures (pictures: space.js; where a link has little room only the newest of each camera go, after all the rest). Commands and the panel's knobs always go, before the rest.
// LiftLab's own list: defaults/settings.json. Ground → Links shows and edits it.
//
//   port     the radio's port on the drone's Pi (the nRF24L01: its SPI device, and ce its CE GPIO)
//   ground   the radio's port on the ground computer
//   broker   MQTT's, HOST:PORT/PREFIX, the same for both ends

const LINK_HZ = [[0, 'All'], [50, '50 Hz'], [25, '25 Hz'], [10, '10 Hz'], [5, '5 Hz'], [2, '2 Hz'], [1, '1 Hz']];
// The radios: a type each (defaults/types/radios/, docs/types.md), a link's kind. Its carrier says how the link program talks to it.
const LINK_KINDS = typesTable('radios');   // id → { label, wire, ends, settings: those with choices }
// The carriers the link program has, and the settings of its radio it is told (runner/link/link_cfg.h)
const LINK_CARRIERS = { wifi: [], elrs: ['rate', 'ratio', 'power'], espnow: ['channel', 'lr'], ble: [], serial: ['baud', 'half'], nrf24: ['kbps'], mqtt: [] };
const linkCarrier = l => radioType(l.kind).carrier;
/* ── what a radio does: its type's code ── */
//   function model(p, params) { … return { room, late }; }
// p.bytes: the size of a message. It returns the room it has [bytes a second], as the link program reckons with, and how late that
// message comes over it one way [s]. It is asked whenever LiftLab plans, so it keeps nothing.
const RADIO_CODE = { made: new Map(), of: new WeakMap() }, RADIO_ST = new WeakMap(), RADIO_NONE = Object.freeze({ room: 0, late: Infinity });
const radioSetNames = T => Object.keys(T.params || {}).filter(k => typeof T.params[k] === 'number');
const radioSetting = (l, k, T = radioType(l.kind)) => l[k] ?? T.params[k];
const radioModel = T => modelOf(RADIO_CODE, T, () => JSON.stringify([T.model, radioSetNames(T)]), () => {
  const { num, rec } = RT, nums = names => rec(Object.fromEntries(names.map(k => [k, num]))); return { names: ['p', 'params'], args: [nums(['bytes']), nums(radioSetNames(T))], ret: nums(['room', 'late']) };
}, radioSetNames);
// What a link does for a message of so many bytes (T: another radio on its settings): { room, late }
function linkAir(l, bytes = 0, T = radioType(l.kind)) {
  const m = radioModel(T); let st = RADIO_ST.get(T); if (!st) RADIO_ST.set(T, st = { out: {} }); if (m.error) { deviceSays(st, 'Radio', T.label, m.error); return RADIO_NONE; }
  const A = deviceArena(st, m); A[m.at.bytes] = bytes; for (let i = 0; i < m.names.length; i++) A[m.set + i] = radioSetting(l, m.names[i], T);
  const on = deviceSays(st, 'Radio', T.label, modelRun(m, st, st.out)); return on && on.room > 0 && on.late >= 0 ? on : RADIO_NONE;
}
const linkRoom = l => linkAir(l).room;
const linkLate = (l, bytes = 0) => linkAir(l, bytes).late;
// What the link program reckons a radio has room for by itself: LiftLab's own radio of that carrier, set the same (runner/link/dfb_link.c path_of)
const linkOwnRoom = l => { const k = linkCarrier(l); return linkAir(Object.fromEntries(LINK_CARRIERS[k].map(s => [s, radioSetting(l, s)])), 0, TYPES_SHIPPED.radios[k]).room; };
function radioTypeErrors(t) {
  const e = [], P = t.params, own = LINK_CARRIERS[t.carrier]; if (!own) return ['carrier: how the link program talks to it, one of ' + Object.keys(LINK_CARRIERS).join(', ')];
  for (const k of own) if (!Number.isFinite(P[k])) e.push('params.' + k + ': the link program needs it for ' + t.carrier);
  for (const k of Object.keys(P)) if (LINK_OWN.includes(k)) e.push('params.' + k + ': a link has a ' + k + ' of its own, name it another way');
  if (!['wifi', 'mqtt'].includes(t.carrier) && !(Array.isArray(t.ends) && t.ends.length === 2 && t.ends.every(x => typeof x === 'string' && x.trim() && x.length <= 60))) e.push('ends: what is at the drone\'s end and at the ground\'s, two names');
  if (t.wire != null && (typeof t.wire !== 'string' || t.wire.length > 300)) e.push('wire: how it is wired, up to 300 characters');
  if (typeof t.model !== 'string' || t.model.length > 20000 || !/\bfunction\s+model\s*\(/.test(t.model)) e.push('model: rn code, function model(p, params), up to 20000 characters');
  else if (typeof rnCompileAll === 'function' && !e.length) { const m = radioModel(t); if (m.error) e.push('model: ' + m.error); }
  return e;
}
// What a link is besides its radio's settings, kept in the design with them
const LINK_OWN = ['kind', 'on', 'hz', 'logs', 'files', 'pictures', 'port', 'ground', 'broker', 'ce'];
const linkBothWays = l => !(linkCarrier(l) === 'serial' && radioSetting(l, 'half') > 1);   // (a laser that only sends up, or down, carries no conversation)
const LINKS_DEFAULT = LL_DEFAULTS.settings.links;
const linkPortOk = s => typeof s === 'string' && /^\/[A-Za-z0-9_./-]{1,60}$/.test(s);
const linkBrokerOk = s => typeof s === 'string' && s.length < 96 && /^[A-Za-z0-9.-]{1,63}(:\d{1,5})?(\/[A-Za-z0-9_-]+)*$/.test(s);
// Keep it valid: every radio once, in the list's own order, each setting one that exists, one of a carrier on at a time (the link
// program has one of each). LiftLab's are always there; one of your own once it has been used.
function fixLinks(list) {
  const was = Array.isArray(list) ? list.filter(l => l && radioType(l.kind)) : [], kinds = [...new Set([...was, ...LINKS_DEFAULT].map(l => l.kind))], on = new Set();
  return kinds.map(kind => {
    const T = radioType(kind), d = LINKS_DEFAULT.find(l => l.kind === T.carrier), o = was.find(l => l.kind === kind) || {}, out = { ...d, kind, on: d.on && kind === T.carrier };
    for (const k of ['on', 'logs', 'files', 'pictures']) if (k in d && typeof o[k] === 'boolean') out[k] = o[k];
    if (LINK_HZ.some(([v]) => v === o.hz)) out.hz = o.hz;
    for (const s of LINK_KINDS[kind].settings) out[s.key] = s.options.some(([v]) => v === +o[s.key]) ? +o[s.key] : T.params[s.key];
    for (const f of T.fields || []) if (!f.choices && Number.isFinite(o[f.path?.[0]]) && o[f.path[0]] >= (f.hmin ?? f.min) && o[f.path[0]] <= (f.hmax ?? f.max)) out[f.path[0]] = o[f.path[0]];   // (one you set: else its type's)
    for (const k of ['port', 'ground']) if (k in d && linkPortOk(o[k])) out[k] = o[k];
    if ('broker' in d && linkBrokerOk(o.broker)) out.broker = o.broker;
    if ('ce' in d && Number.isInteger(o.ce) && o.ce >= 0 && o.ce <= 27) out.ce = o.ce;
    if (out.on) { out.on = !on.has(T.carrier); on.add(T.carrier); }
    return out;
  });
}
const groundLinks = (C = computers()) => C.links || (C.links = fixLinks());
const linksOn = C => groundLinks(C).filter(l => l.on);
// All there are to choose from: the design's, then your own radios it hasn't used
const linksAll = (C = computers()) => { const L = groundLinks(C); return [...L, ...Object.keys(TYPES.radios).filter(k => !L.some(l => l.kind === k)).map(k => fixLinks([{ kind: k }])[0])]; };
// The link of a carrier: the one that is on, else the first there is
const linkOf = (carrier, L = groundLinks()) => L.find(l => l.on && linkCarrier(l) === carrier) || L.find(l => linkCarrier(l) === carrier);
// One link changed (or moved up the list: by −1 or 1): an undo step, and nothing in the simulator starts again
function linkSet(kind, change, why) {
  const C = computers(), carrier = radioType(kind).carrier, list = linksAll(C).filter(l => l.kind === kind || groundLinks(C).includes(l)).map(l => l.kind === kind ? { ...l, ...change } : change.on && linkCarrier(l) === carrier ? { ...l, on: false } : l);
  C.links = fixLinks(list); undoKey = 'link:' + kind + ':' + (why || Object.keys(change)[0]); save();
}
// A link gets another radio (its type edited into one of your own): its settings and its place stay, and the one it had is off
function linkUse(kind, id) {
  const C = computers(), L = groundLinks(C), list = linksAll(C).filter(l => l.kind !== id && (l.kind === kind || L.includes(l))).flatMap(l => l.kind === kind ? [{ ...l, kind: id }, { ...l, on: false }] : [l]);
  C.links = fixLinks(list); undoKey = null; save();
}
function linkMove(kind, by) {
  const C = computers(), list = linksAll(C), i = list.findIndex(l => l.kind === kind), j = i + by;
  if (!list[j]) return;
  [list[i], list[j]] = [list[j], list[i]]; C.links = list; undoKey = null; save();
}
// The phrase both ends sign their packets with: this browser's, not the design's (a shared design doesn't carry it)
const LINK_PHRASE = 'liftlab';
const linkPhraseOk = p => { p = String(p ?? '').trim(); return /^[\x20-\x7e]{1,31}$/.test(p) ? p : null; };
const linkPhrase = () => linkPhraseOk(instPref('linkPhrase', LINK_PHRASE)) || LINK_PHRASE;
// More than Wi-Fi is on: everything goes through the link program at both ends (runner/link), Wi-Fi too
const linksTunnel = (C = computers()) => linksOn(C).some(l => linkCarrier(l) !== 'wifi');
// What the link program reads (runner/link/link_cfg.h), a line a link, first the one to use first. end: 'port' (the
// drone's Pi: its links.txt) or 'ground' (this computer: the bridge gets it when the page connects)
function linksText(end, C = computers()) {
  const on = linksOn(C), line = l => { const k = linkCarrier(l); return k === 'wifi' ? 'link=wifi' : ['link=' + k, l.broker || l[end], ...LINK_CARRIERS[k].map(s => `${s}=${radioSetting(l, s)}`), ...(k === 'nrf24' ? [`ce=${l.ce}`] : [])].join(','); };
  // a radio with another room than the link program reckons with by itself (a line older ones pass over)
  const rooms = on.filter(l => Math.abs(linkRoom(l) - linkOwnRoom(l)) >= 1).map(l => `#room=${linkCarrier(l)},${Math.round(linkRoom(l))}`);
  return [`bind=${linkPhrase()}`, ...on.map(line), ...rooms].join('\n') + '\n';
}
