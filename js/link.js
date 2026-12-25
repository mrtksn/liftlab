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
const linkNums = (list, unit) => list.map(v => [v, v + ' ' + unit]);
const LINK_KINDS = {
  wifi: { label: 'Wi-Fi', settings: [], wire: 'Built into the Pi, or a USB adapter · no wiring' },
  elrs: { label: 'ExpressLRS 2.4 GHz', wire: 'CRSF UART through a USB serial adapter · share GND',
    ends: ['Receiver', 'Transmitter module'],
    settings: [
      { key: 'rate', label: 'Packet rate', options: linkNums([50, 150, 250, 500], 'Hz') },
      { key: 'ratio', label: 'Telemetry', options: [2, 4, 8, 16, 32, 64, 128].map(v => [v, '1:' + v]) },
      { key: 'power', label: 'Power', options: linkNums([10, 25, 100, 250, 500, 1000], 'mW') }] },
  espnow: { label: 'ESP-NOW', wire: 'An ESP32 on USB', ends: ['ESP32 radio', 'ESP32 radio'],
    settings: [
      { key: 'channel', label: 'Wi-Fi channel', options: Array.from({ length: 13 }, (_, i) => [i + 1, 'Channel ' + (i + 1)]) },
      { key: 'lr', label: 'Long range', options: [[0, 'Off (1 Mbit/s)'], [1, 'On (0.5 Mbit/s, further)']] }] },
  ble: { label: 'Bluetooth LE', wire: 'An ESP32-S3 or C3 on USB', ends: ['ESP32 radio', 'ESP32 radio'], settings: [] },
  serial: { label: 'Serial line (laser, fibre, radio modem)', wire: 'The line\'s output to RX, its input to TX · share GND', ends: ['Serial port', 'Serial port'],
    settings: [
      { key: 'baud', label: 'Speed', options: linkNums([19200, 38400, 57600, 115200, 230400, 460800, 921600], 'baud') },
      { key: 'half', label: 'Direction', options: [[0, 'Both ways at once'], [1, 'One way at a time'], [2, 'Up only'], [3, 'Down only']] }] },
  nrf24: { label: 'nRF24L01 2.4 GHz', wire: 'SPI · 3.3 V with a 10 µF capacitor at the module. On an ESP32 (SCK, MOSI, MISO, CSN, CE): GPIO 18, 23, 19, 5, 4; S3 12, 11, 13, 10, 9; C3 4, 6, 5, 7, 3', ends: ['SPI device', 'Port (an ESP32 on USB, or a Pi\'s SPI)'],
    settings: [{ key: 'kbps', label: 'Data rate', options: [[250, '250 kbit/s (furthest)'], [1000, '1 Mbit/s'], [2000, '2 Mbit/s']] }] },
  mqtt: { label: 'MQTT', settings: [], wire: 'A broker both ends reach, such as mosquitto: HOST:PORT/PREFIX. It has no login: use a private network.' },
};
// What a link has room for [bytes a second], as the link program reckons with (runner/link/dfb_link.c path_of), and how late a
// message comes over it one way [s]: what the radio itself takes (hop, typical, not measured), and its bytes at that speed
const LINK_AIR = {
  wifi: () => [400e3, 0.004], mqtt: () => [100e3, 0.015], espnow: l => [l.lr ? 12e3 : 40e3, 0.004], ble: () => [12e3, 0.015],
  nrf24: l => [l.kbps === 250 ? 3e3 : l.kbps === 1000 ? 8e3 : 12e3, 0.003],
  elrs: l => [Math.max(15, 3.5 * Math.min(l.rate / l.ratio, l.rate / 2)), 1 / l.rate],
  serial: l => [0.085 * l.baud / (l.half === 1 ? 2 : 1), 0.002],
};
const linkRoom = l => LINK_AIR[l.kind](l)[0];
const linkLate = (l, bytes = 0) => { const [room, hop] = LINK_AIR[l.kind](l); return hop + bytes / room; };
const linkBothWays = l => !(l.kind === 'serial' && l.half > 1);   // (a laser that only sends up, or down, carries no conversation)
const LINKS_DEFAULT = LL_DEFAULTS.settings.links;
const linkPortOk = s => typeof s === 'string' && /^\/[A-Za-z0-9_./-]{1,60}$/.test(s);
const linkBrokerOk = s => typeof s === 'string' && s.length < 96 && /^[A-Za-z0-9.-]{1,63}(:\d{1,5})?(\/[A-Za-z0-9_-]+)*$/.test(s);
// Keep it valid: every kind once, in the list's own order, each setting one that exists
function fixLinks(list) {
  const was = Array.isArray(list) ? list.filter(l => l && LINK_KINDS[l.kind]) : [], kinds = [...new Set([...was, ...LINKS_DEFAULT].map(l => l.kind))];
  return kinds.map(kind => {
    const d = LINKS_DEFAULT.find(l => l.kind === kind), o = was.find(l => l.kind === kind) || {}, out = { ...d };
    for (const k of ['on', 'logs', 'files', 'pictures']) if (k in d && typeof o[k] === 'boolean') out[k] = o[k];
    if (LINK_HZ.some(([v]) => v === o.hz)) out.hz = o.hz;
    for (const s of LINK_KINDS[kind].settings) if (s.options.some(([v]) => v === +o[s.key])) out[s.key] = +o[s.key];
    for (const k of ['port', 'ground']) if (k in d && linkPortOk(o[k])) out[k] = o[k];
    if ('broker' in d && linkBrokerOk(o.broker)) out.broker = o.broker;
    if ('ce' in d && Number.isInteger(o.ce) && o.ce >= 0 && o.ce <= 27) out.ce = o.ce;
    return out;
  });
}
const groundLinks = (C = computers()) => C.links || (C.links = fixLinks());
const linksOn = C => groundLinks(C).filter(l => l.on);
// One link changed (or moved up the list: by −1 or 1): an undo step, and nothing in the simulator starts again
function linkSet(kind, change, why) {
  const C = computers(), list = groundLinks(C).map(l => l.kind === kind ? { ...l, ...change } : l);
  C.links = fixLinks(list); undoKey = 'link:' + kind + ':' + (why || Object.keys(change)[0]); save();
}
function linkMove(kind, by) {
  const C = computers(), list = groundLinks(C).slice(), i = list.findIndex(l => l.kind === kind), j = i + by;
  if (!list[j]) return;
  [list[i], list[j]] = [list[j], list[i]]; C.links = list; undoKey = null; save();
}
// The phrase both ends sign their packets with: this browser's, not the design's (a shared design doesn't carry it)
const LINK_PHRASE = 'liftlab';
const linkPhraseOk = p => { p = String(p ?? '').trim(); return /^[\x20-\x7e]{1,31}$/.test(p) ? p : null; };
const linkPhrase = () => linkPhraseOk(instPref('linkPhrase', LINK_PHRASE)) || LINK_PHRASE;
// More than Wi-Fi is on: everything goes through the link program at both ends (runner/link), Wi-Fi too
const linksTunnel = (C = computers()) => linksOn(C).some(l => l.kind !== 'wifi');
// What the link program reads (runner/link/link_cfg.h), a line a link, first the one to use first. end: 'port' (the
// drone's Pi: its links.txt) or 'ground' (this computer: the bridge gets it when the page connects)
function linksText(end, C = computers()) {
  const own = { elrs: ['rate', 'ratio', 'power'], espnow: ['channel', 'lr'], ble: [], serial: ['baud', 'half'], nrf24: ['kbps'], mqtt: [] };
  return [`bind=${linkPhrase()}`, ...linksOn(C).map(l => l.kind === 'wifi' ? 'link=wifi' : ['link=' + l.kind, l.broker || l[end], ...own[l.kind].map(k => `${k}=${l[k]}`), ...(l.kind === 'nrf24' ? [`ce=${l.ce}`] : [])].join(','))].join('\n') + '\n';
}
