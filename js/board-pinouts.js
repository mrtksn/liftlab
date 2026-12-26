'use strict';
// Board models: which pins a board brings out, in the order they sit on its headers. The chip (BOARD_KINDS, firmware)
// decides what a GPIO can do; the model says where it is on the board you hold. Built-in models cover common ESP32
// DevKits and the Pi's 40-pin header; a design can edit any of them or add its own (C.wiring.models, saved with the
// design), and each board picks one (C.wiring.boards[id].model).
//
// A model: { label, kinds: chip kinds it fits, layout: 'sides' (two rows on the board's long edges, a DevKit) or
// 'header' (one 2-row header, a Pi: odd pins in the first column; pin 1 drawn square, as its pad is), top: what the
// top of the drawing is, hold: how to hold the board to match the drawing, rows: the two columns' names, cols: two
// columns, top to bottom, each pin a line: a label, '=GPIO' for a GPIO (D15=15, RX2=16), or a supply as it's
// printed (3V3, 5V, VIN, GND, EN); back (optional): the solder pads on the underside, up to 4 columns as you see them
// with the board turned over and the same end still up, each top to bottom, '' where a row has none }.
const BUILTIN_BOARD_MODELS = {
  'esp32-devkit30': { label: 'ESP32 DevKit V1 (30 pins)', kinds: ['esp32'], layout: 'sides', top: 'USB end',
    hold: 'Components facing you (the ESP32 module\'s metal can and the chips on top), the USB connector at the top.',
    cols: [['3V3','GND','D15=15','D2=2','D4=4','RX2=16','TX2=17','D5=5','D18=18','D19=19','D21=21','RX0=3','TX0=1','D22=22','D23=23'],
           ['VIN','GND','D13=13','D12=12','D14=14','D27=27','D26=26','D25=25','D33=33','D32=32','D35=35','D34=34','VN=39','VP=36','EN']] },
  'esp32-devkitc38': { label: 'ESP32-DevKitC (38 pins)', kinds: ['esp32'], layout: 'sides', top: 'USB end',
    hold: 'Components facing you (the ESP32 module\'s metal can on top), the USB connector at the top.',
    cols: [['CLK=6','SD0=7','SD1=8','15=15','2=2','0=0','4=4','16=16','17=17','5=5','18=18','19=19','GND','21=21','RX=3','TX=1','22=22','23=23','GND'],
           ['5V','CMD=11','SD3=10','SD2=9','13=13','GND','12=12','14=14','27=27','26=26','25=25','33=33','32=32','35=35','34=34','SVN=39','SVP=36','EN','3V3']] },
  'esp32s3-devkitc1': { label: 'ESP32-S3-DevKitC-1 (44 pins)', kinds: ['s3'], layout: 'sides', top: 'antenna end (USB at the bottom)',
    hold: 'Components facing you, the module\'s antenna end at the top and the two USB connectors at the bottom.',
    cols: [['3V3','3V3','RST','4=4','5=5','6=6','7=7','15=15','16=16','17=17','18=18','8=8','3=3','46=46','9=9','10=10','11=11','12=12','13=13','14=14','5V','GND'],
           ['GND','TX=43','RX=44','1=1','2=2','42=42','41=41','40=40','39=39','38=38','37=37','36=36','35=35','0=0','45=45','48=48','47=47','21=21','20=20','19=19','GND','GND']] },
  'esp32s3-supermini': { label: 'ESP32-S3 Super Mini (18 pins, 20 back pads)', kinds: ['s3mini'], layout: 'sides', top: 'USB end',
    hold: 'Components facing you (the chip and the BOOT/RESET buttons on top), the USB-C connector at the top. For the back pads turn it over, USB still at the top. B+ and B- are for a single 3.7 V lithium cell.',
    cols: [['TX=43','RX=44','1=1','2=2','3=3','4=4','5=5','6=6','7=7'], ['5V','GND','3V3','13=13','12=12','11=11','10=10','9=9','8=8']],
    back: [['','34=34','33=33','21=21','18=18','17=17','16=16','15=15','14=14'], ['B+','38=38','37=37','36=36','35=35'], ['B-'],
           ['','48=48','47=47','46=46','45=45','42=42','41=41','40=40','39=39']] },
  'esp32c3-supermini': { label: 'ESP32-C3 SuperMini (16 pins)', kinds: ['c3'], layout: 'sides', top: 'USB end',
    hold: 'Components facing you (the chip and the BOOT/RESET buttons on top), the USB-C connector at the top.',
    cols: [['5V','GND','3V3','4=4','3=3','2=2','1=1','0=0'], ['5=5','6=6','7=7','8=8','9=9','10=10','RX=20','TX=21']] },
  'pi-header40': { label: 'Raspberry Pi 40-pin header', kinds: ['pizero','pizero2','pi4','strong'], layout: 'header', top: 'pin 1 end: the microSD card end on a Zero',
    hold: 'Components facing you, the header on the right, the microSD card end up (a Pi 4: the end away from the USB ports). Pin 1 is the square pad; odd pins are on the inner row, even pins on the row along the board\'s edge.',
    rows: ['odd · inner row', 'even · edge row'],
    cols: [['3V3','SDA=2','SCL=3','GPIO4=4','GND','GPIO17=17','GPIO27=27','GPIO22=22','3V3','MOSI=10','MISO=9','SCLK=11','GND','ID_SD=0','GPIO5=5','GPIO6=6','GPIO13=13','GPIO19=19','GPIO26=26','GND'],
           ['5V','5V','GND','TXD=14','RXD=15','GPIO18=18','GND','GPIO23=23','GPIO24=24','GND','GPIO25=25','CE0=8','CE1=7','ID_SC=1','GND','GPIO12=12','GND','GPIO16=16','GPIO20=20','GPIO21=21']] },
};
const BOARD_MODEL_MAX_PINS = 60, BOARD_BACK_COLS = 4;
function parsePinLine(s) {
  s = String(s).trim(); const i = s.lastIndexOf('='), label = (i >= 0 ? s.slice(0, i) : s).trim(), g = i >= 0 ? s.slice(i + 1).trim() : '';
  const gpio = g === '' ? null : /^\d{1,2}$/.test(g) ? Number(g) : NaN;
  const up = label.toUpperCase().replace(/\s/g, '');
  const fn = gpio !== null ? 'gpio' : /^(3V3|3\.3V?|3V)$/.test(up) ? '3v3' : /^(5V|VIN|VBUS|VCC5)$/.test(up) ? '5v' : /^(GND|G|VSS)$/.test(up) ? 'gnd' : 'other';
  return { label: label || (gpio !== null ? String(gpio) : '?'), gpio, fn };
}
// The models a design can use: built-ins with its edits on top, and its own.
function boardModels(C) { return { ...BUILTIN_BOARD_MODELS, ...((C && C.wiring && C.wiring.models) || {}) }; }
const modelsForKind = (C, kind) => Object.entries(boardModels(C)).filter(([, m]) => Array.isArray(m.kinds) && m.kinds.includes(kind));
function boardModelId(C, b) {
  if (!b) return null;
  const want = C && C.wiring && C.wiring.boards && C.wiring.boards[b.id] && C.wiring.boards[b.id].model, M = boardModels(C);
  if (want && M[want] && M[want].kinds.includes(b.kind)) return want;
  const first = modelsForKind(C, b.kind)[0]; return first ? first[0] : null;
}
// The board's model with its pins parsed: { id, label, layout, top, cols: [[{label, gpio, fn, num}]], back: [[…]] } or
// null. Where the drawings put a pin: its side (0 left, 1 right), its line, and how many pads it sits in from the edge.
// The back is drawn under the front from line backAt; columns on the same side take turns, so each pad's lead is free.
function boardModel(C, b) {
  const id = boardModelId(C, b); if (!id) return null; const m = boardModels(C)[id];
  const cols = (m.cols || [[], []]).slice(0, 2).map((col, c) => col.map((s, i) => ({ ...parsePinLine(s), num: m.layout === 'header' ? 2 * i + 1 + c : null, col: c, row: i, side: c, line: i, inset: 0 })));
  const src = (m.back || []).slice(0, BOARD_BACK_COLS), half = src.length / 2, turns = Math.ceil(half), front = Math.max(cols[0].length, (cols[1] || []).length), backAt = front + 3;
  const back = src.map((col, c) => col.map((s, i) => { const side = c < half ? 0 : 1, inset = side ? src.length - 1 - c : c; return String(s).trim() ? { ...parsePinLine(s), num: null, col: 2 + c, row: i, back: true, side, inset, line: backAt + i * turns + inset } : null; }).filter(Boolean));
  const lines = back.length ? backAt + turns * Math.max(...src.map(c => c.length)) : front;
  return { id, label: m.label, layout: m.layout === 'header' ? 'header' : 'sides', top: m.top || '', hold: m.hold || '', rows: Array.isArray(m.rows) ? m.rows : m.layout === 'header' ? ['odd pins', 'even pins'] : ['left row', 'right row'], cols, back, front, backAt, lines, builtin: !!BUILTIN_BOARD_MODELS[id], edited: !!(BUILTIN_BOARD_MODELS[id] && C.wiring && C.wiring.models && C.wiring.models[id]) };
}
const modelPins = M => M ? [...M.cols[0], ...M.cols[1], ...M.back.flat()] : [];
// A model's problems: a GPIO listed twice, a bad line.
function boardModelErrors(m) {
  const e = [], seen = new Set();
  if (!m.label || !String(m.label).trim()) e.push('a name');
  const cols = m.cols || [], back = m.back || [], all = [...cols.flat(), ...back.flat().filter(s => String(s).trim())];
  if (cols.length !== 2) e.push('two columns of pins');
  if (back.length > BOARD_BACK_COLS) e.push('at most ' + BOARD_BACK_COLS + ' columns of back pads');
  if (all.length > BOARD_MODEL_MAX_PINS) e.push('at most ' + BOARD_MODEL_MAX_PINS + ' pins');
  for (const s of all) { const p = parsePinLine(s); if (Number.isNaN(p.gpio) || (p.gpio !== null && p.gpio > 48)) e.push('“' + s + '”: after = comes a GPIO number (0–48)'); else if (p.gpio !== null) { if (seen.has(p.gpio)) e.push('GPIO ' + p.gpio + ' is listed twice'); seen.add(p.gpio); } }
  return e;
}
// How a GPIO is named on the board ("D15", "pin 10 · RXD"), or null when it isn't on the board's headers.
function boardGpioName(C, b, gpio) {
  const M = boardModel(C, b); if (!M) return 'GPIO ' + gpio;
  const p = modelPins(M).find(p => p.gpio === gpio); if (!p) return null;
  return M.layout === 'header' ? 'pin ' + p.num + ' (GPIO ' + gpio + ')' : p.label + (String(p.label) === String(gpio) ? '' : ' (GPIO ' + gpio + ')');
}
// The same, short for a drawing's labels: D35 rather than D35 (GPIO 35) when the silkscreen already says the number.
function boardGpioShort(C, b, gpio) {
  const M = boardModel(C, b), p = M && modelPins(M).find(p => p.gpio === gpio);
  if (p && M.layout !== 'header' && new RegExp('(^|\\D)' + gpio + '$').test(p.label)) return p.label;
  return boardGpioName(C, b, gpio) || 'GPIO ' + gpio;
}

// What each pin of a board is wired to: Map key (a GPIO number, or '3v3' / '5v' / 'gnd') → [{text, kind}].
function boardPinUses(C, comps, b) {
  const uses = new Map(), add = (k, text, kind) => { if (!uses.has(k)) uses.set(k, []); uses.get(k).push({ text, kind }); };
  const supply = { '3v3': new Set(), '5v': new Set(), gnd: new Map() };
  const sensors = comps.filter(c => sensorOnI2c(c) && hardwareOwner(C, c) === b);
  for (const cl of hardwarePinClaims(C, comps, b)) {
    const k = cl.key, part = /^part(\d+)$/.exec(k), gps = /^gps(Tx|Rx)(\d+)$/.exec(k);
    if (k === 'sda' || k === 'scl') { add(cl.pin, k.toUpperCase() + ' → ' + (sensors.map(c=>c.name).join(', ') || 'I²C'), k); sensors.forEach(c => { supply['3v3'].add(c.name); supply.gnd.set('part:'+c.id,c.name); }); }
    else if (k === 'battery2') add(cl.pin, cl.name, 'signal');
    else if (k.startsWith('imupow')) add(cl.pin, cl.name, 'signal');
    else if (k.startsWith('spin')) add(cl.pin, cl.name, 'signal');
    else if (k === 'battery') { add(cl.pin, 'Battery divider midpoint', 'signal'); supply.gnd.set('divider','battery divider'); }
    else if (cl.bus || cl.part != null) {   // a joint's wire, or its bus's (motor-wiring.js)
      const u = jointUse(C, comps, b, cl); add(cl.pin, u.text, u.kind);
      if (cl.bus === 'can') { supply['3v3'].add('CAN transceiver'); supply.gnd.set('can', 'CAN transceiver'); }
      for (const c of cl.bus ? busJoints(C, comps, b, cl.bus) : comps.filter(c => c.id === cl.part)) { supply.gnd.set('part:'+c.id,c.name); if (motorTypeOf(c).signal === 'pulse') supply['5v'].add(c.name); else if (cl.role === 'in' && !cl.bus) supply['3v3'].add(c.name + ' encoder'); }
    }
    else if (cl.link) { add(cl.pin, cl.name, k === 'radioTx' ? 'tx' : k === 'radioRx' ? 'rx' : 'signal'); const n = LINK_KINDS[cl.link].ends[0]; if (cl.link === 'nrf24') supply['3v3'].add(n); supply.gnd.set(cl.link, n); }
    else if (part) {
      const c = comps.find(c => c.id === +part[1]); if (!c) continue; const p = hardwarePart(C, c, comps);
      add(cl.pin, (c.type === 'motor' ? (p.driver === 'brushed' ? 'MOSFET gate' : 'ESC signal') : 'Latch') + ' → ' + c.name, 'pwm');
      supply.gnd.set('part:'+c.id,c.name); if (c.type !== 'motor') supply['5v'].add(c.name);
    }
    else if (gps) { const c = comps.find(c => c.id === +gps[2]); add(cl.pin, gps[1] === 'Tx' ? 'TX → ' + c.name + ' RX' : 'RX ← ' + c.name + ' TX', gps[1] === 'Tx' ? 'tx' : 'rx'); supply['3v3'].add(c.name); supply.gnd.set('part:'+c.id,c.name); }
  }
  for (const L of boardLinks(C, comps)) linkPinUses(C, L, b, add, supply);   // the companion's serial link, from either end
  for (const [k, set] of Object.entries(supply)) if (set.size) add(k, (k === 'gnd' ? 'GND → ' : k === '5v' ? '5 V → ' : '3.3 V → ') + [...set.values()].join(', '), k === 'gnd' ? 'gnd' : k === '5v' ? 'v5' : 'v33');
  if(uses.has('gnd'))uses.get('gnd')[0].peers=supply.gnd;
  return uses;
}

// A board link's pins on board b: its TX, RX and the shared ground (a Pi's GPIO 14/15, or the flight
// controller's link UART, wired to the Pi or to a USB serial adapter).
function linkPinUses(C, L, b, add, supply) {
  if (!L.pi) return;
  const fl = fcLinkPins(C, L.a); if (!fl) return;
  const gpio = L.port === '/dev/serial0', far = gpio ? L.b.name + ' ' : 'USB adapter ';
  if (b === L.a) { add(fl.tx, 'TX → ' + far + (gpio ? boardGpioShort(C, L.b, 15) : 'RX'), 'tx'); add(fl.rx, 'RX ← ' + far + (gpio ? boardGpioShort(C, L.b, 14) : 'TX'), 'rx'); supply.gnd.set('board:'+L.b.id,gpio ? L.b.name : 'USB adapter'); }
  if (b === L.b && gpio) { add(15, 'RX ← ' + L.a.name + ' ' + boardGpioShort(C, L.a, fl.tx), 'rx'); add(14, 'TX → ' + L.a.name + ' ' + boardGpioShort(C, L.a, fl.rx), 'tx'); supply.gnd.set('board:'+L.a.id,L.a.name); }
}
// Only the link's pins, for its own drawing.
function linkOnlyUses(C, L, b) {
  const uses = new Map(), add = (k, text, kind) => { if (!uses.has(k)) uses.set(k, []); uses.get(k).push({ text, kind }); }, supply = { gnd: new Map() };
  linkPinUses(C, L, b, add, supply);
  if (supply.gnd.size) add('gnd', 'GND → ' + [...supply.gnd.values()].join(', '), 'gnd');
  if(uses.has('gnd'))uses.get('gnd')[0].peers=supply.gnd;
  return uses;
}
// The link drawn: each end's board with just the link's pins labelled (null when there are no wires).
function boardLinkView(C, L) {
  const ends = [L.a, L.b].filter(b => boardModel(C, b) && linkOnlyUses(C, L, b).size);
  if (!ends.length) return null;
  const box = el('div', { class: 'pd-link' });
  for (const b of ends) box.append(boardPinoutView(C, b, { uses: linkOnlyUses(C, L, b) }));
  if (L.port !== '/dev/serial0') box.append(el('p', { class: 'hint', text: 'The other end is a USB-to-UART adapter plugged into ' + L.b.name + ' (' + L.port + '): its RX, TX and GND go to the pins above.' }));
  return box;
}

// One board drawn with its headers, each pin in use labelled on its own line beside it (no wires to cross).
const PD = { pitch: 21, labelW: 310, sidesW: 118, headerW: 96, top: 52, chars: 44 };
const pdEsc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
// Supply nets have no saved physical pad. Use a stable representative across
// the picker, Board view and 3D, including the Pi UART diagram's pin 9 return.
const physicalPadKey=p=>'pad:'+p.col+':'+p.row;
function groundPad(C,M,board,peer){
  const saved=C.wiring?.grounds?.[board+'>'+peer];
  return modelPins(M).find(p=>p.fn==='gnd'&&physicalPadKey(p)===saved)||boardSupplyPads(M).gnd;
}
function boardSupplyPads(M) {
  const pins = modelPins(M).sort((a,b)=>a.line-b.line || a.col-b.col);
  const pads = {};
  for (const k of ['3v3','5v','gnd']) {
    const candidates = pins.filter(p => p.fn === k);
    if (candidates.length) pads[k] = candidates.find(p=>k==='gnd' && p.num===9) || candidates[0];
  }
  return pads;
}
function boardPinoutSvg(C, comps, b, opt = {}) {
  const M = boardModel(C, b); if (!M) return '';
  const uses = opt.uses || boardPinUses(C, comps, b), header = M.layout === 'header', bw = header ? PD.headerW : PD.sidesW;
  const rows = M.front, bx = PD.labelW + 20, H = PD.top + M.lines * PD.pitch + 44, W = bx + bw + PD.labelW + 20;
  const out = [];
  const supplyPin = boardSupplyPads(M), grounds=new Map();
  for(const [peer,name] of uses.get('gnd')?.[0]?.peers || []){
    const pad=groundPad(C,M,'board:'+b.id,peer);
    if(pad){const key=physicalPadKey(pad);grounds.set(key,[...(grounds.get(key)||[]),name]);}
  }
  out.push('<rect class="pd-board" x="' + bx + '" y="' + (PD.top - 14) + '" width="' + bw + '" height="' + (rows * PD.pitch + 16) + '" rx="8"/>');
  out.push('<rect class="pd-tab" x="' + (bx + bw * 0.25) + '" y="' + (PD.top - 20) + '" width="' + (bw * 0.5) + '" height="10" rx="2"><title>' + pdEsc(M.top || 'top') + '</title></rect>');   // (the end that's up: its connector)
  out.push('<text class="pd-title" x="' + (bx + bw / 2) + '" y="16" text-anchor="middle">' + pdEsc(b.name + ' · ' + M.label) + '</text>');
  out.push('<text class="pd-top" x="' + (bx + bw / 2) + '" y="' + (PD.top - 25) + '" text-anchor="middle">↑ ' + pdEsc(M.top || 'top') + '</text>');
  const by = PD.top + rows * PD.pitch + 16;   // the rows' names under the board
  out.push('<text class="pd-rows" x="' + (bx + (header ? 16 : 10)) + '" y="' + by + '" text-anchor="end">' + pdEsc(M.rows[0]) + ' ↑</text><text class="pd-rows" x="' + (bx + bw - (header ? 16 : 10)) + '" y="' + by + '" text-anchor="start">↑ ' + pdEsc(M.rows[1]) + '</text>');
  if (M.back.length) {   // the underside, turned over with the same end up
    const y = PD.top + M.backAt * PD.pitch;
    out.push('<rect class="pd-board" x="' + bx + '" y="' + (y - 14) + '" width="' + bw + '" height="' + ((M.lines - M.backAt) * PD.pitch + 7) + '" rx="8"/><rect class="pd-tab" x="' + (bx + bw * 0.25) + '" y="' + (y - 20) + '" width="' + (bw * 0.5) + '" height="10" rx="2"/>');
    out.push('<text class="pd-top" x="' + (bx + bw / 2) + '" y="' + (y - 25) + '" text-anchor="middle">↑ the back, turned over</text>');
  }
  for (const p of modelPins(M)) {
    const c = p.side, y = PD.top + p.line * PD.pitch, in_ = (header ? 16 : 10) + 24 * p.inset, x = bx + (c ? bw - in_ : in_), side = c ? 1 : -1;
    const key = p.fn === 'gpio' ? p.gpio : p.fn;
    let list = uses.get(key) || [];
    if (p.fn !== 'gpio' && supplyPin[key] !== p) list = [];
    if(key==='gnd'&&grounds.size){
      const names=grounds.get(physicalPadKey(p));
      list=names?[{kind:'gnd',text:'GND → '+names.join(', ')}]:[];
    }
    const on = list.length > 0, inner = header ? (c ? bx + bw - 28 : bx + 28) : x - side * 10;
    const tip = '<title>' + pdEsc(p.label + (p.num ? ' · header pin ' + p.num : '') + (p.num === 1 ? ' (the square pad)' : '') + (p.back ? ' · back pad' : '') + (p.gpio !== null ? ' · GPIO ' + p.gpio : '')) + '</title>', r = on ? 5 : 3.6;
    // One continuous target from the silk number through the gap to the label.
    const text = (p.gpio !== null && String(p.gpio) !== p.label ? 'GPIO ' + p.gpio + ' · ' : '') + list.map(u => u.text).join('; ');
    const short = text.length > PD.chars ? text.slice(0, PD.chars - 1) + '…' : text;
    const labelWidth = Math.min(PD.labelW-4, 18+short.length*6.8);
    const reach = on ? labelWidth + 16 : opt.edit && opt.edit.field.pins.includes(p.gpio) ? 94 : 0;
    const hitX = c ? bx + bw / 2 : bx - reach;
    out.push('<g'+(p.gpio != null ? ' data-gpio="'+p.gpio+'"' : '')+'><rect fill="transparent" x="'+hitX+'" y="'+(y-PD.pitch/2)+'" width="'+(bw/2+reach)+'" height="'+PD.pitch+'"/>');
    out.push(p.num === 1 ? '<rect class="pd-pin pd-pin1' + (on ? ' on' : '') + '" x="' + (x - r - 0.5) + '" y="' + (y - r - 0.5) + '" width="' + (2 * r + 1) + '" height="' + (2 * r + 1) + '">' + tip + '</rect>'
      : '<circle class="pd-pin pd-' + p.fn + (on ? ' on' : '') + '" cx="' + x + '" cy="' + y + '" r="' + r + '">' + tip + '</circle>');
    const silk = header ? String(p.num) : p.label;
    out.push('<text class="pd-silk' + (on ? ' on' : '') + '" x="' + inner + '" y="' + (y + 4) + '" text-anchor="' + (c ? 'end' : 'start') + '">' + pdEsc(silk) + '</text>');
    if (opt.edit && !on && p.gpio != null && opt.edit.field.pins.includes(p.gpio)) {
      out.push('<text class="pd-free" x="'+(c?bx+bw+16:bx-16)+'" y="'+(y+4)+'" text-anchor="'+(c?'start':'end')+'">GPIO '+p.gpio+'</text>');
    }
    if (on) {
      const kind = list[0].kind, lx = c ? bx + bw + 16 : bx - 16;
      out.push('<line class="pd-lead pd-' + kind + '" x1="' + x + '" y1="' + y + '" x2="' + lx + '" y2="' + y + '"/>');
      out.push('<g class="pd-tag pd-' + kind + '"><title>' + pdEsc(text) + '</title><rect x="' + (c ? lx : lx - labelWidth) + '" y="' + (y - 9) + '" width="' + labelWidth + '" height="18" rx="4"/><text x="' + (c ? lx + 7 : lx - 7) + '" y="' + (y + 4) + '" text-anchor="' + (c ? 'start' : 'end') + '">' + pdEsc(short) + '</text></g>');
    }
    out.push('</g>');
  }
  return '<svg class="pinout-diagram" viewBox="0 0 ' + W + ' ' + H + '" width="' + W + '" height="' + H + '" role="img" aria-label="' + pdEsc(b.name + ' pinout and wiring') + '">' + out.join('') + '</svg>';
}
const PD_LEGEND = { sda: 'I²C SDA', scl: 'I²C SCL', pwm: 'PWM (ESC, servo)', tx: 'UART out (TX)', rx: 'UART in (RX)', signal: 'Other signal', v33: '3.3 V', v5: '5 V', gnd: 'GND' };
function pinoutLegend() { return el('div', { class: 'pd-legend' }, ...Object.entries(PD_LEGEND).map(([k, t]) => el('span', {}, el('i', { class: 'pd-swatch pd-' + k }), t))); }
function boardPinoutView(C, b, opt = {}) {
  const M = boardModel(C, b), box = el('div', { class: 'pd-scroll' }); box.innerHTML = boardPinoutSvg(C, cfg.comps, b, opt) || '';
  if (M && typeof bindGpioDiagram === 'function') bindGpioDiagram(box,b,opt.edit);
  if (M && !opt.edit) box.append(el('p', { class: 'pd-hold', text: 'Hold it: ' + (M.hold || M.top + ' at the top, components facing you.') + (M.layout === 'header' ? ' Pin 1 is drawn square.' : '') }));
  return box;
}

// The back pads as text, for the editor: a line per row, its columns apart by |.
const backPadLines = back => !back || !back.length ? '' : Array.from({ length: Math.max(...back.map(c => c.length)) }, (_, i) => back.map(c => c[i] || '').join(' | ').trimEnd()).join('\n');
function parseBackPads(text) {
  const rows = text.replace(/\s+$/, '').split('\n').map(l => l.split('|').map(s => s.trim())), n = Math.max(...rows.map(r => r.length));
  return Array.from({ length: n }, (_, c) => { const col = rows.map(r => r[c] || ''); while (col.length && !col[col.length - 1]) col.pop(); return col; });
}
// The board's model picker and the pinout editor (in the board's dialog).
function boardModelSection(C, b, editWiringFn) {
  const M = boardModel(C, b), wrap = el('div', { class: 'pd-section' });
  if (!M) { wrap.append(el('p', { class: 'hint', text: 'No pinout for ' + (BOARD_KINDS[b.kind]?.label || b.kind) + ' yet: add a board model below.' })); }
  const choices = modelsForKind(C, b.kind).map(([id, m]) => [id, m.label + (BUILTIN_BOARD_MODELS[id] ? (C.wiring?.models?.[id] ? ' (edited)' : '') : ' (yours)')]);
  const setModel = id => editWiringFn(w => { w.boards[b.id] = { ...(w.boards[b.id] || {}), model: id }; }, b.id + 'model');
  if (choices.length) wrap.append(hardwareField('Board model', hardwareSelect(b.name + ' board model', 'pd-model-' + b.id, choices, M ? M.id : '', setModel)));
  if (M) wrap.append(boardPinoutView(C, b), pinoutLegend(), el('p', { class: 'hint', text: 'Each pin in use is labelled with what it goes to. Boards vary: check the silkscreen, and edit the pinout below if yours differs.' }));
  // the editor: a model's pins as two columns of lines
  const src = M ? boardModels(C)[M.id] : { label: (BOARD_KINDS[b.kind]?.label || b.kind) + ' board', kinds: [b.kind], layout: 'sides', top: 'USB end', cols: [[], []] };
  const draft = { label: src.label, layout: src.layout || 'sides', top: src.top || '', hold: src.hold || '', rows: (src.rows || []).join(', '), cols: [(src.cols?.[0] || []).join('\n'), (src.cols?.[1] || []).join('\n')], back: backPadLines(src.back) };
  const err = el('p', { class: 'bad', hidden: true });
  const save = id => {
    const m = { label: draft.label.trim().slice(0, 48), kinds: id && boardModels(C)[id] ? boardModels(C)[id].kinds : [b.kind], layout: draft.layout, top: draft.top.trim().slice(0, 64), hold: draft.hold.trim().slice(0, 300), ...(draft.rows.trim() ? { rows: draft.rows.split(',').map(s => s.trim().slice(0, 24)).slice(0, 2) } : {}), cols: draft.cols.map(t => t.split('\n').map(s => s.trim()).filter(Boolean)), ...(draft.back.trim() ? { back: parseBackPads(draft.back) } : {}) };
    const e = boardModelErrors(m); if (e.length) { err.hidden = false; err.textContent = 'Not saved: ' + e.join('; '); return; }
    const newId = id || 'custom-' + Date.now().toString(36);
    editWiringFn(w => { w.models = { ...(w.models || {}), [newId]: m }; if (!id) w.boards[b.id] = { ...(w.boards[b.id] || {}), model: newId }; }, b.id + 'pinout');
  };
  const name = UI.input({ type: 'text', value: draft.label, 'aria-label': 'Model name' }); name.addEventListener('input', () => { draft.label = name.value; });
  const top = UI.input({ type: 'text', value: draft.top, 'aria-label': 'Top of the drawing' }); top.addEventListener('input', () => { draft.top = top.value; });
  const hold = UI.input({ type: 'text', value: draft.hold, 'aria-label': 'How to hold it' }); hold.addEventListener('input', () => { draft.hold = hold.value; });
  const rowNames = UI.input({ type: 'text', value: draft.rows, 'aria-label': 'Row names', placeholder: 'odd · inner row, even · edge row' }); rowNames.addEventListener('input', () => { draft.rows = rowNames.value; });
  const layout = hardwareSelect('Layout', 'pd-layout-' + b.id, [['sides', 'Two rows on the long edges (a DevKit)'], ['header', 'One 2-row header, odd pins first (a Pi)']], draft.layout, v => { draft.layout = v; });
  const col = i => { const t = el('textarea', { class: 'pd-col', rows: 16, spellcheck: 'false', 'aria-label': (i ? 'Right' : 'Left') + ' column of pins' }); t.value = draft.cols[i]; t.addEventListener('input', () => { draft.cols[i] = t.value; }); return t; };
  const back = el('textarea', { class: 'pd-col', rows: 9, spellcheck: 'false', 'aria-label': 'Pads on the back' }); back.value = draft.back; back.addEventListener('input', () => { draft.back = back.value; });
  const buttons = el('div', { class: 'pd-buttons' });
  if (M) buttons.append(UI.button({ class: 'btn primary', text: M.builtin ? 'Save my edits to this model' : 'Save the pinout', onclick: () => save(M.id) }));
  buttons.append(UI.button({ class: 'btn', text: M ? 'Save as a new board model' : 'Add this board model', onclick: () => save(null) }));
  if (M && M.edited) buttons.append(UI.button({ class: 'btn', text: 'Back to the built-in pinout', onclick: () => editWiringFn(w => { const x = { ...(w.models || {}) }; delete x[M.id]; w.models = x; }, b.id + 'pinout') }));
  if (M && !M.builtin) buttons.append(UI.button({ class: 'btn', text: 'Delete this model', onclick: () => editWiringFn(w => { const x = { ...(w.models || {}) }; delete x[M.id]; w.models = x; for (const s of Object.values(w.boards || {})) if (s.model === M.id) delete s.model; }, b.id + 'pinout') }));
  wrap.append(hardwareDetails('pinout' + b.id, M ? 'Edit the pinout, or add a board model' : 'Add a board model',
    el('p', { class: 'hint', text: 'One pin per line, top to bottom, as printed on the board: a GPIO as LABEL=GPIO (D15=15, RX2=16, TXD=14), a supply or other pin as its label (3V3, 5V, VIN, GND, EN). Edits are saved with this design. A new model fits ' + (BOARD_KINDS[b.kind]?.label || b.kind) + ' boards: its firmware and GPIO rules stay the chip\'s.' }),
    el('div', { class: 'hw-fields' }, hardwareField('Model name', name), hardwareField('Top of the drawing (the end that\'s up)', top), hardwareField('Layout', layout), hardwareField('Row names (left, right)', rowNames)),
    hardwareField('How to hold it to match the drawing (which side faces you, where pin 1 is)', hold),
    el('div', { class: 'pd-cols' }, hardwareField('Left column', col(0)), hardwareField('Right column', col(1))),
    hardwareField('Pads on the back, if it has any: turn it over, the same end up; a row per line, | between columns', back), err, buttons));
  return wrap;
}
if (typeof module !== 'undefined') module.exports = { BUILTIN_BOARD_MODELS, parsePinLine, boardModel, boardModelErrors, boardPinUses, boardPinoutSvg };

// The power wiring drawn: the battery's + and − to the ESCs (or MOSFET stages) and to each board's supply (a converter's
// 5 V out to the board's 5 V / VIN pin, another board's 5 V pin, or USB), the voltage divider to the ADC pin, one ground.
function supplyPinName(C, b) {
  const M = boardModel(C, b), p = modelPins(M).find(p => p.fn === '5v');
  return p ? (M.layout === 'header' ? 'pin ' + p.num + ' (' + p.label + ')' : p.label) : '5 V';
}
function groundPinName(C, b) {
  const M = boardModel(C, b), p = modelPins(M).find(p => p.fn === 'gnd');
  return p ? (M.layout === 'header' ? 'pin ' + p.num + ' (GND)' : 'GND') : 'GND';
}
function powerDiagramSvg(C, comps) {
  // Each source has a box on the left and a + lane of its own (lanes left of the middle column, the first source's the
  // rightmost); with more than one, their − meet on a ground spine at the far left.
  const srcs = powerSources(C, comps), packs = srcs.length ? srcs : [null], np = packs.length, many = np > 1, idOf = s => s ? s.id : null;
  const dx = 12 * (np - 1) + (many ? 14 : 0), x1 = 12 + (many ? 14 : 0), w1 = 150, xg = 204 + dx, x2 = 226 + dx, w2 = 220, x3 = 506 + dx, w3 = 206, W = 734 + dx, top = 52, out = [];
  const laneX = new Map(packs.map((s, i) => [idOf(s), 186 + dx - 12 * i])), spine = 12;
  const box = (x, y, w, h, kind, lines) => {
    out.push('<g class="pw-box pd-' + kind + '"><rect x="' + x + '" y="' + y + '" width="' + w + '" height="' + h + '" rx="6"/>');
    lines.forEach((t, i) => out.push('<text class="' + (i ? 'pw-sub' : 'pw-t') + '" x="' + (x + 9) + '" y="' + (y + 17 + i * 15) + '">' + pdEsc(t) + '</text>'));
    out.push('</g>');
  };
  const wire = (kind, pts) => out.unshift('<polyline class="pd-lead pd-' + kind + '" fill="none" points="' + pts.map(p => p.join(',')).join(' ') + '"/>');
  const dot = (kind, x, y) => out.push('<circle class="pw-dot pd-' + kind + '" cx="' + x + '" cy="' + y + '" r="3.5"/>');
  const on = s => !!s && sourceOn(C, s), srcOf = key => { const s = consumerSource(C, comps, key); return s && laneX.has(s.id) ? s.id : null; };
  // the sources, stacked on the left
  const batH = 64, at0 = new Map(); let yp = top;
  for (const s of packs) { at0.set(idOf(s), yp); yp += batH + 14; }
  // the middle column: an ESC or MOSFET stage per motor (on its source), what drives each joint that isn't on the servos' 5 V,
  // a converter per kind and source, the parts with a draw
  const mid = [];
  for (const c of comps.filter(c => c.type === 'motor')) {
    const p = hardwarePart(C, c, comps), owner = hardwareOwner(C, c), brushed = p.driver === 'brushed';
    mid.push({ kind: 'pwm', pack: srcOf('motor:' + c.id), lines: [(brushed ? 'MOSFET stage' : 'ESC') + ' → ' + c.name, 'signal ← ' + (owner && p.pin >= 0 ? owner.name + ' ' + boardGpioShort(C, owner, p.pin) : 'not wired')], h: 42 });
  }
  for (const c of comps.filter(c => c.type === 'joint' && !jointOnServoRail(c))) {   // (its bridge or MOSFET; a bus motor has its own inside)
    const T = motorTypeOf(c), b = hardwareOwner(C, c), chip = motorChip(c, T, C), onBus = MOTOR_BUSES.includes(T.signal), w = jointWired(C, comps, c, p => boardGpioShort(C, b, p));
    const at = w.facts.filter(([k]) => k === 'Pins' || k === 'Signal').map(f => f[1])[0];
    mid.push({ kind: 'pwm', pack: srcOf('motor:' + c.id), lines: [onBus ? c.name : (chip ? chipName(chip) : 'MOSFET stage') + ' → ' + c.name, onBus ? w.text : 'signal ← ' + (b && w.ok ? b.name + ' ' + at : 'not wired')], h: 42 });
  }
  const supplies = new Map(C.boards.map(b => [b, boardSupplyOf(C, b, comps)])), conv = new Map();
  for (const b of C.boards) {
    const S = supplies.get(b); if (S.kind !== 'boost5' && S.kind !== 'reg5') continue;
    const id = S.src && laneX.has(S.src.id) ? S.src.id : null, key = S.kind + ':' + id; if (conv.has(key)) continue;
    const m = { kind: 'v5', pack: id, lines: [POWER_SUPPLIES[S.kind].short + (many && S.src ? ' · ' + S.src.name : ''), 'in: ' + S.spec.vmin.toFixed(1) + '–' + S.spec.vmax.toFixed(1) + ' V · out: 5 V'], h: 42 };
    conv.set(key, m); mid.push(m);
  }
  for (const c of comps.filter(c => c.type === 'mass' && !c.battery && c.deviceW > 0)) mid.push({ kind: 'signal', pack: srcOf('part:' + c.id), lines: [c.name, 'draws ' + c.deviceW + ' W'], h: 42 });
  let y = top; for (const m of mid) { m.y = y; y += m.h + 14; }
  // the right column: the boards
  let yb = top; const at = new Map();
  for (const b of C.boards) { at.set(b, { y: yb, h: 56 }); yb += 56 + 16; }
  const core = C.boards.find(b => b.tasks.includes('core')), bus = core && hardwareBus(C, core), esp = core && ESP_PROFILES[core.kind];
  const mp = mainPack(C, comps), sense = esp && bus.batteryPin >= 0 && mp && laneX.has(mp.id);
  const P2 = esp && bus.batteryPin2 >= 0 ? sensedPack2(C, comps) : null;   // a second divider, on another pack
  const divY = yp + 12, divH = 72, divY2 = divY + (sense ? divH + 12 : 0);
  const rail = Math.max(y, yb, P2 ? divY2 + divH + 14 : sense ? divY + divH + 14 : yp, top + batH + 30) + 10, H = rail + 26;
  // + lanes, one per source; the ground rail
  const lanes = new Map(packs.map(s => [idOf(s), []])), neg = [];
  for (const s of packs) {
    const py = at0.get(idOf(s)), live = on(s), P = s ? sourceSpec(C, s, comps) : { cells: 1, vmin: 3, vmax: 4.2 }, bat = !s || s.kind === 'battery';
    const sub = bat ? P.cells + 'S · ' + P.vmin.toFixed(1) + '–' + P.vmax.toFixed(1) + ' V' : P.volts + ' V · up to ' + P.maxA + ' A';
    box(x1, py, w1, batH, live ? (bat ? 'vbat' : 'v5') : 'signal', [s ? s.name : 'Battery', sub, !live ? 'not connected' : !bat ? 'off the drone' : many ? (P.main ? 'main pack' : 'battery') : '+ red · − black']);
    if (!live) continue;
    const lx = laneX.get(s.id); wire('vbat', [[x1 + w1, py + 18], [lx, py + 18]]); lanes.get(s.id).push(py + 18);
    if (many) wire('gnd', [[x1, py + batH - 12], [spine, py + batH - 12]]);
  }
  if (many) wire('gnd', [[spine, top + batH - 12], [spine, rail]]); else wire('gnd', [[x1 + 30, top + batH], [x1 + 30, rail]]);
  for (const m of mid) {
    box(x2, m.y, w2, m.h, m.kind, m.lines);
    const lx = m.pack != null && laneX.get(m.pack);
    if (lx) { wire('vbat', [[lx, m.y + 13], [x2, m.y + 13]]); lanes.get(m.pack).push(m.y + 13); dot('vbat', lx, m.y + 13); }
    wire('gnd', [[xg, m.y + m.h - 10], [x2, m.y + m.h - 10]]); neg.push(m.y + m.h - 10); dot('gnd', xg, m.y + m.h - 10);
  }
  const divider = (dy, s, ratio, pin) => {   // a voltage divider from a pack's + to an ADC pin
    const R = dividerResistors(ratio), lx = laneX.get(s.id);
    box(x1, dy, w1, divH, 'signal', ['Voltage divider' + (many ? ' · ' + s.name : ''), 'R1 ' + R.r1 + ' kΩ: + → mid', 'R2 ' + R.r2 + ' kΩ: mid → GND', 'mid → ADC pin ' + boardGpioShort(C, core, pin)]);
    wire('vbat', [[x1 + w1, dy + 14], [lx, dy + 14]]); lanes.get(s.id).push(dy + 14); dot('vbat', lx, dy + 14);
    wire('gnd', many ? [[spine, dy + divH - 10], [x1, dy + divH - 10]] : [[x1 + 60, dy + divH], [x1 + 60, rail]]);
  };
  if (sense) divider(divY, mp, bus.batteryDivider, bus.batteryPin);   // the main pack: the flight controller corrects the throttle for its sag
  if (P2 && laneX.has(P2.id)) divider(divY2, P2, bus.batteryDivider2, bus.batteryPin2);
  if (neg.length) wire('gnd', [[xg, Math.min(...neg)], [xg, rail]]);
  // the boards: 5 V from a converter, straight from a source, another board's pin, or their USB port; grounds to the right
  const convs = [...conv.values()], lane5 = m => x3 - 48 + 8 * Math.min(2, convs.indexOf(m)), direct = x3 - 24, fromLane = x3 - 12, gx = x3 + w3 + 10, fed = new Map();
  for (const b of C.boards) {
    const S = supplies.get(b), a = at.get(b), yin = a.y + 30, id = S.src && laneX.has(S.src.id) ? S.src.id : null, own = S.kind === 'usb' || (S.src && S.src.own);
    box(x3, a.y, w3, a.h, own ? 'signal' : 'v5', [b.name, own ? 'powered from its USB port' : '5 V in: ' + supplyPinName(C, b) + ((S.kind === 'direct' || S.kind === 'direct5') && S.src ? ' ← ' + (many ? S.src.name : 'battery') + ' +' : ''), 'GND: ' + groundPinName(C, b)]);
    const c = (S.kind === 'boost5' || S.kind === 'reg5') && conv.get(S.kind + ':' + id);
    if (c) { const lx = lane5(c); wire('v5', [[lx, yin], [x3, yin]]); if (!fed.has(c)) fed.set(c, { x: lx, ys: [] }); fed.get(c).ys.push(yin); }
    if ((S.kind === 'direct' || S.kind === 'direct5') && id != null) { const lx = laneX.get(id), k = packs.findIndex(s => idOf(s) === id); wire('vbat', [[lx, at0.get(id) + 18], [lx, top - 22 + 4 * k], [direct, top - 22 + 4 * k], [direct, yin], [x3, yin]]); }
    if (S.kind === 'board' && S.from) { const f = at.get(S.from); wire('v5', [[x3, f.y + 30], [fromLane, f.y + 30], [fromLane, yin], [x3, yin]]); }
    wire('gnd', [[x3 + w3, a.y + a.h - 10], [gx, a.y + a.h - 10]]);
  }
  for (const [id, L] of lanes) if (L.length > 1) wire('vbat', [[laneX.get(id), Math.min(...L)], [laneX.get(id), Math.max(...L)]]);
  if (C.boards.length) wire('gnd', [[gx, top + 46], [gx, rail], [many ? spine : x1 + 30, rail]]); else wire('gnd', [[xg, rail], [many ? spine : x1 + 30, rail]]);
  for (const [c, F] of fed) { const yo = c.y + c.h / 2; wire('v5', [[x2 + w2, yo], [F.x, yo], [F.x, Math.min(yo, ...F.ys)], [F.x, Math.max(yo, ...F.ys)]]); }
  out.push('<text class="pw-rail" x="' + (x1 + 36) + '" y="' + (rail - 5) + '">' + (many ? 'GND: one common ground (every source\'s −, every ESC and board)' : 'GND: one common ground (battery −, every ESC and board)') + '</text>');
  out.push('<text class="pd-title" x="' + x1 + '" y="20">Power wiring</text>');
  return '<svg class="pinout-diagram power-diagram" viewBox="0 0 ' + W + ' ' + H + '" width="' + W + '" height="' + H + '" role="img" aria-label="Power wiring">' + out.join('') + '</svg>';
}
const PW_LEGEND = { vbat: 'Source + (pack or supply voltage)', v5: '5 V', gnd: 'GND', pwm: 'Motor driver', signal: 'Sensing' };
function powerDiagramView(C, comps) {
  const box = el('div', { class: 'pd-scroll' }); box.innerHTML = powerDiagramSvg(C, comps);
  return el('div', {}, box, el('div', { class: 'pd-legend' }, ...Object.entries(PW_LEGEND).map(([k, t]) => el('span', {}, el('i', { class: 'pd-swatch pd-' + k }), t))));
}
