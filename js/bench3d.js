'use strict';
// The Computers tab's 3D bench. With the tab open, the view draws the design level (as Edit does), its
// electronics pulled apart (an exploded view) and the rest of the airframe faded behind them. Each board is drawn as a
// board: its plate and its header pins where its model (board-pinouts.js) puts them, the pins in use coloured by what
// they carry. What is picked in the list (or clicked in the view) is closed in on, and its wires are drawn from the pin
// they leave to the part they reach; the wiring view draws all of them. Nothing here is saved: it only reads the design
// and its wiring (hardware.js), so every wire shown is one the install guide asks for.

const bench = { on: false, want: true, wasEdit: false, view: null, phys: null, hoverKey: null, hiWire: null, ex: 0, exT: 0, t0: 0,
  items: new Map(), wires: [], group: null, ghosts: [], layer: null, labels: [], zoom: null, dirty: true, hoverBox: null, sig: '' };

// What each kind of board looks like when it has no part of its own on the airframe [m], what Put it on the airframe
// weighs [kg], and its plate's colour: its type's body (types.js).
const BENCH_BODY = typesTable('benchBody');
const boardCsi = b => (boardLinux(b.kind) || {}).camera === 'csi';   // (a board with a camera socket: its type says)
const benchBody = kind => BENCH_BODY[kind] || BENCH_BODY.esp32;

// Electronics: what the Computers tab manages rather than the Airframe tab. Sensors always; a rigid mass when it says so
// (c.elec), or by default when it powers something, draws power, carries a camera, is a board's body or is named like
// electronics (a converter, a cable, a power monitor). The part's own Electronics switch overrides the guess.
const ELEC_NAME = /\b(boards?|pcb|perfboard|esp\d*|esp32\S*|pi|raspberry|controller|fc|converter|regulator|bec|boost|buck|monitor|ina\d+|xt\d+|leads?|wires?|wiring|cables?|usb|receiver|camera|vtx|module|headers?|battery|lipo)\b/i;
function partIsElec(c) {
  if (!c) return false;
  if (c.type === 'sensor') return true;
  if (c.type !== 'mass' || c.cargo || (typeof isWing === 'function' && isWing(c))) return false;
  if (typeof c.elec === 'boolean') return c.elec;
  return !!(c.battery || (c.boardId != null && c.boardId !== -1) || c.deviceW > 0 || c.camera || (!c.model && ELEC_NAME.test(c.name || '')));   // (an imported object only when it says so)
}
// A board's body: the rigid mass that is that board (c.boardId), or one named like it that no board claims yet.
// boardId -1 on a mass says it's no board's.
function boardBodyOf(b, comps = cfg.comps) {
  if (!b || typeof b.id !== 'number') return null;
  const own = comps.find(c => c.type === 'mass' && c.boardId === b.id); if (own) return own;
  const norm = s => String(s || '').trim().toLowerCase(), names = [b.name, BOARD_KINDS[b.kind] && BOARD_KINDS[b.kind].label].map(norm).filter(Boolean);
  const boards = computers().boards, taken = new Set(boards.map(x => x !== b && comps.find(c => c.type === 'mass' && c.boardId === x.id)).filter(Boolean));
  for (const x of boards) { if (x === b) break; const g = comps.find(c => c.type === 'mass' && c.boardId == null && !c.battery && [x.name, BOARD_KINDS[x.kind] && BOARD_KINDS[x.kind].label].map(norm).includes(norm(c.name))); if (g) taken.add(g); }   // (an earlier board's guess wins)
  return comps.find(c => c.type === 'mass' && c.boardId == null && !c.battery && !taken.has(c) && names.includes(norm(c.name))) || null;
}
const boardOfBody = (c, C = computers()) => c && c.type === 'mass' ? C.boards.find(b => boardBodyOf(b) === c) || null : null;
function keepCameraConnection(b) {
  const previous=combinedPiCamera(computers(),b);
  if (previous) { previous.csiBoardId ??= b.id; previous.boardId=-1; }
}
// Put a board on the airframe: a part the size and weight of the board, on the frame above the hub.
function placeBoardBody(b) {
  keepCameraConnection(b);
  const B = benchBody(b.kind), n = computers().boards.indexOf(b), c = mkMass(b.name, 0, 0, frameDims()[2] / 2 + B.size[2] / 2 + 0.004 + 0.014 * Math.max(0, n), { mass: B.mass, size: B.size.slice() });
  c.boardId = b.id; c.elec = true; c.known = true; cfg.comps.push(c); undoKey = 'boardbody' + b.id; structural(); return c;
}
function linkBoardBody(b, id) {   // this part is that board ('' : no part)
  keepCameraConnection(b);
  for (const c of cfg.comps) if (c.type === 'mass' && c.boardId === b.id) c.boardId = -1;
  const c = compById(Number(id)); if (c) { c.boardId = b.id; c.elec = true; }
  undoKey = 'boardbody' + b.id; structural(); if (typeof renderComputers === 'function') renderComputers(true);
}
const benchSizeOf = c => {
  if (c.type === 'sensor') return ((sensorTypeOf(c) || {}).body || {}).size || [0.02, 0.02, 0.01];   // (its type's board size)
  if (c.type === 'mass' && !c.model) return c.shape === 'sphere' ? [2 * c.radius, 2 * c.radius, 2 * c.radius] : c.shape === 'cylinder' ? [2 * c.radius, 2 * c.radius, c.length] : c.size.slice();
  if (c.type === 'motor') { const r = propR(c); return [2 * r, 2 * r, 0.03]; }
  return [0.04, 0.03, 0.03];
};

// A board assignment identifies a mass, while CSI identifies a cable. Older
// designs sometimes used the same mass for the Pi and the camera viewpoint.
// Keep that viewpoint and the single mass. Separate the drawings on the bench.
function csiOwner(C,c,comps=cfg.comps) {
  if (c.type==='sensor' && c.kind==='flow' && hardwarePart(C,c,comps).driver==='picam') {
    const b=hardwareOwner(C,c);
    return b && boardCsi(b) ? b : null;
  }
  if (c.type!=='mass' || !c.camera) return null;
  return C.boards.find(b=>boardCsi(b) &&
    (c.csiBoardId!=null ? b.id===c.csiBoardId : boardBodyOf(b,comps)===c)) || null;
}
// A Pi camera configured for flow can also have a camera part for video
// and mapping. The single CSI port connects both roles to the same module.
function sharedFlowCamera(C,c,comps=cfg.comps) {
  if (c.type!=='sensor' || c.kind!=='flow') return null;
  const owner=csiOwner(C,c,comps);
  if (!owner) return null;
  const modules=comps.filter(part=>part.type==='mass' && csiOwner(C,part,comps)===owner);
  return modules.length===1 ? modules[0] : null;
}
function combinedPiCamera(C,b,comps=cfg.comps) {
  if (!b.kind || !boardCsi(b)) return null;
  const c=boardBodyOf(b,comps);
  return c?.camera ? c : null;
}
function cameraModuleName(C,c) {
  if (!c.camera) return c.name;
  const b=csiOwner(C,c) || boardOfBody(c,C);
  return b && (boardBodyOf(b)===c || b.name===c.name) ? b.name+' camera' : c.name;
}
function benchBox(parent,size,at,color) {
  const m=new THREE.Mesh(new THREE.BoxGeometry(...size),new THREE.MeshLambertMaterial({color}));
  m.position.set(...at); parent.add(m); return m;
}
function piConnector(g,L,W,zero) {
  const x=zero ? -L/2+.002 : -.008;
  benchBox(g,[.004,.016,.0024],[x,0,.002],'#eee7d9');
  benchBox(g,[.0016,.016,.001],[x+.001,0,.0034],'#35383b');
  if (zero) {
    // The two micro USB ports and HDMI sit opposite the GPIO header.
    for (const [dx,width] of [[-.018,.008],[-.005,.008],[.016,.012]])
      benchBox(g,[width,.006,.003],[dx,W/2-.002,.0023],'#c2c9ce');
  }
  return {g,at:new THREE.Vector3(x-.002,0,.002),width:zero ? .011 : .016};
}
function benchCameraModule(c,pg) {
  // The optical centre stays at the saved viewpoint. Put the PCB behind
  // the lens, with its normal following the same pan/tilt as onboard video.
  const g=new THREE.Group(), spec=cameraSpec(c);
  if (spec) g.setRotationFromMatrix(m4of(eulerR(0,-spec.tilt,spec.pan)));
  else g.rotation.y=Math.PI/2; // optical flow looks along local -Z
  pg.add(g);
  if (pg.isMesh) {
    pg.userData.benchHidden=true;
    pg.material=new THREE.MeshBasicMaterial({transparent:true,opacity:0,depthWrite:false});
  }
  else for (const child of pg.children) if (child!==g) child.visible=false;
  benchBox(g,[.0016,.025,.024],[-.006,0,0],'#237847');
  benchBox(g,[.003,.010,.010],[-.004,0,0],'#24282e');
  for (const [r,h,x,color] of [[.0046,.004,-.0025,0x111820],[.0031,.0006,-.0003,0x396e93]]) {
    const lens=new THREE.Mesh(new THREE.CylinderGeometry(r,r,h,24).rotateZ(Math.PI/2),new THREE.MeshPhongMaterial({color}));
    lens.position.x=x; g.add(lens);
  }
  for (const y of [-.010,.010]) for (const z of [-.009,.009]) {
    const ring=new THREE.Mesh(new THREE.TorusGeometry(.0012,.00035,6,16).rotateY(Math.PI/2),new THREE.MeshBasicMaterial({color:0xe2c573}));
    ring.position.set(-.005,y,z);g.add(ring);
  }
  benchBox(g,[.002,.018,.004],[-.007,0,-.010],'#ebe5d9');
  return {g,at:new THREE.Vector3(-.007,0,-.012),width:.016};
}

// Sweep a flat, striped flex cable between the two sockets. Transport the
// width vector along the bend and gradually match the camera socket's roll.
function csiRibbon(curve,A,B,inv) {
  const widthAxis=port=>new THREE.Vector3(0,1,0).transformDirection(port.g.matrixWorld).transformDirection(inv);
  const steps=40, frames=curve.computeFrenetFrames(steps,false);
  const roll=(axis,i)=>Math.atan2(axis.dot(frames.binormals[i]),axis.dot(frames.normals[i]));
  const start=roll(widthAxis(A),0);
  let twist=roll(widthAxis(B),steps)-start;
  twist-=Math.round(twist/Math.PI)*Math.PI;
  const positions=[],colors=[],indices=[],bands=23;
  for (let i=0;i<=steps;i++) {
    const t=i/steps, p=curve.getPointAt(t), angle=start+twist*t;
    const axis=frames.normals[i].clone().multiplyScalar(Math.cos(angle)).addScaledVector(frames.binormals[i],Math.sin(angle));
    const width=A.width+(B.width-A.width)*t;
    for (let j=0;j<bands;j++) {
      const k=positions.length/3, shade=j%2 ? .65 : 1;
      for (const u of [j,j+1]) {
        positions.push(...p.clone().addScaledVector(axis,width*(u/bands-.5)).toArray());
        colors.push(1,shade,shade*.6);
      }
      if (i) { const prev=k-2*bands; indices.push(prev,prev+1,k,k,prev+1,k+1); }
    }
  }
  const geo=new THREE.BufferGeometry();
  geo.setAttribute('position',new THREE.Float32BufferAttribute(positions,3));
  geo.setAttribute('color',new THREE.Float32BufferAttribute(colors,3));
  geo.setIndex(indices); geo.parameters={path:curve};
  return geo;
}

/* ───────── wires: what connects to what, from the saved wiring ───────── */
const WIRE_KINDS = { csi:'CSI ribbon', sda: 'I²C SDA', scl: 'I²C SCL', pwm: 'PWM signal', tx: 'UART TX', rx: 'UART RX', signal: 'Signal', v33: '3.3 V', v5: '5 V', power: 'Power', gnd: 'GND', radio: 'Radio link' };
const benchColors = {};
function benchColor(kind) {
  if (benchColors[kind]) return benchColors[kind];
  const probe = el('i', { class: 'pd-' + (kind === 'power' ? 'v5' : kind === 'radio' ? 'signal' : kind) }); probe.style.display = 'none'; document.body.append(probe);
  const v = getComputedStyle(probe).getPropertyValue('--pd-c').trim() || '#888'; probe.remove();
  return (benchColors[kind] = v);
}
// Every wire of the design: { id, a: {key, pin}, b: {key, pin}, kind, text, view } — a and b are bench item keys, pin a
// GPIO number or a supply ('3v3', '5v', 'gnd') on a board, or null for a part (the wire goes to the part itself).
function benchWires(C = computers(), comps = cfg.comps) {
  const out = [], seen = new Set();
  const put = (a, b, kind, text, view, extra = {}) => { const id = a.key + '|' + a.pin + '>' + b.key + '|' + b.pin + ':' + kind; if (seen.has(id)) return; seen.add(id); out.push({ id, a, b, kind, text, view, ...extra }); };
  const bk = b => 'board:' + b.id, pk = c => 'part:' + c.id;
  const pinName = (b, g) => { const s = typeof boardGpioShort === 'function' ? boardGpioShort(C, b, g) : 'GPIO ' + g; return /^\d+$/.test(s) ? 'GPIO ' + s : s; };
  for (const b of C.boards) {
    const claims = typeof hardwarePinClaims === 'function' ? hardwarePinClaims(C, comps, b) : [];
    const i2c = comps.filter(c => sensorOnI2c(c) && hardwareOwner(C, c) === b);
    // Keep the supply and return connections that the board pinout used to
    // label over the model. A switched IMU already has its own power wire.
    const rail = (c,pin,kind,name) => put({key:bk(b),pin},{key:pk(c),pin:null},kind,
      b.name+' '+name+' → '+c.name,{kind:'device',id:c.id});
    if (claims.some(cl=>cl.key==='sda'||cl.key==='scl')) for (const c of i2c) {
      if (!claims.some(cl=>cl.key==='imupow'+c.id)) rail(c,'3v3','v33','3V3');
      rail(c,'gnd','gnd','GND');
    }
    for (const cl of claims) {
      const k = cl.key, part = /^part(\d+)$/.exec(k), gps = /^gps(Tx|Rx)(\d+)$/.exec(k), pow = /^imupow(\d+)$/.exec(k);
      if (k === 'sda' || k === 'scl') for (const c of i2c) put({ key: bk(b), pin: cl.pin }, { key: pk(c), pin: null }, k, pinName(b, cl.pin) + ' → ' + c.name + ' ' + k.toUpperCase(), { kind: 'device', id: c.id });
      else if (k === 'battery' || k === 'battery2') { const P = k === 'battery' ? mainPack(C, comps) : sensedPack2(C, comps); if (P) put({ key: bk(b), pin: cl.pin }, { key: pk(P), pin: null }, 'signal', pinName(b, cl.pin) + ' ← ' + P.name + ' voltage divider', { kind: 'power', id: P.id }); }
      else if (cl.link) put({ key: bk(b), pin: cl.pin }, { key: 'radio:' + cl.link, pin: null }, k === 'radioRx' ? 'rx' : k === 'radioTx' ? 'tx' : 'signal', pinName(b, cl.pin) + ' · ' + cl.name, { kind: 'radio', id: cl.link });
      else if (cl.part != null) { const c = comps.find(x => x.id === cl.part);   // (a joint's: motor-wiring.js)
        rail(c, 'gnd', 'gnd', 'GND'); if (motorTypeOf(c).signal === 'pulse') rail(c, '5v', 'v5', '5 V'); else if (cl.role === 'in') rail(c, '3v3', 'v33', '3V3');
        put({ key: bk(b), pin: cl.pin }, { key: pk(c), pin: null }, cl.role === 'in' ? 'signal' : 'pwm', pinName(b, cl.pin) + (cl.role === 'in' ? ' ← ' : ' → ') + c.name + ' ' + jointSignal(C, c, cl.line), { kind: 'device', id: c.id }); }
      else if (cl.bus) { const L = busJoints(C, comps, b, cl.bus);   // (from the board to the first motor, and on from one to the next)
        rail(L[0], 'gnd', 'gnd', 'GND'); if (cl.pin >= 0) put({ key: bk(b), pin: cl.pin }, { key: pk(L[0]), pin: null }, jointUse(C, comps, b, cl).kind, pinName(b, cl.pin) + (cl.role === 'in' ? ' ← ' : ' → ') + cl.name, { kind: 'device', id: L[0].id });
        for (let i = 1; i < L.length; i++) put({ key: pk(L[i - 1]), pin: null }, { key: pk(L[i]), pin: null }, 'signal', MOTOR_BUS_PINS[cl.bus].name + ': ' + L[i - 1].name + ' → ' + L[i].name, { kind: 'device', id: L[i].id }); }
      else if (part) { const c = comps.find(x => x.id === +part[1]); if (c) {
        rail(c,'gnd','gnd',c.type==='motor'?'ESC signal ground':'GND');
        if (c.type!=='motor') rail(c,'5v','v5','5 V');
        const p = hardwarePart(C, c, comps); put({ key: bk(b), pin: cl.pin }, { key: pk(c), pin: null }, 'pwm', pinName(b, cl.pin) + ' → ' + c.name + ' ' + (c.type === 'motor' ? (p.driver === 'brushed' ? 'MOSFET gate' : 'ESC signal') : 'latch'), { kind: 'device', id: c.id }); } }
      else if (gps) { const c = comps.find(x => x.id === +gps[2]); if (c) put({ key: bk(b), pin: cl.pin }, { key: pk(c), pin: null }, gps[1] === 'Tx' ? 'tx' : 'rx', pinName(b, cl.pin) + ' · ' + cl.name, { kind: 'device', id: c.id }); }
      else if (/^spin\d+\./.test(k)) { const c = comps.find(x => x.id === +/^spin(\d+)/.exec(k)[1]); if (c) put({ key: bk(b), pin: cl.pin }, { key: pk(c), pin: null }, 'signal', pinName(b, cl.pin) + (cl.role === 'out' ? ' → ' : ' ← ') + cl.name, { kind: 'device', id: c.id }); }
      else if (pow) { const c = comps.find(x => x.id === +pow[1]); if (c) put({ key: bk(b), pin: cl.pin }, { key: pk(c), pin: null }, 'v33', pinName(b, cl.pin) + ' → ' + c.name + ' power switch', { kind: 'device', id: c.id }); }
    }
  }
  for (const c of comps.filter(c => c.type === 'sensor' && c.kind === 'fix')) {   // a GPS on a USB serial adapter
    const b = hardwareOwner(C, c), p = b && hardwarePart(C, c, comps);
    if (b && (p.port || '/dev/ttyUSB0') !== '/dev/serial0') put({ key: bk(b), pin: null }, { key: pk(c), pin: null }, 'signal', b.name + ' USB (' + (p.port || '/dev/ttyUSB0') + ') ← ' + c.name + ' through a USB serial adapter', { kind: 'device', id: c.id }, { dashed: true });
  }
  for (const L of (typeof boardLinks === 'function' ? boardLinks(C, comps) : [])) {
    const view = { kind: 'link', id: L.b.id };
    if (!L.pi) { put({ key: bk(L.a), pin: null }, { key: bk(L.b), pin: null }, 'radio', L.a.name + ' ↔ ' + L.b.name + ' · simulated link', view, { dashed: true }); continue; }
    const fl = fcLinkPins(C, L.a); if (!fl) continue;
    if (L.port === '/dev/serial0') {
      put({ key: bk(L.a), pin: fl.tx }, { key: bk(L.b), pin: 15 }, 'tx', L.a.name + ' ' + pinName(L.a, fl.tx) + ' TX → ' + L.b.name + ' ' + pinName(L.b, 15) + ' RX', view);
      put({ key: bk(L.b), pin: 14 }, { key: bk(L.a), pin: fl.rx }, 'rx', L.b.name + ' ' + pinName(L.b, 14) + ' TX → ' + L.a.name + ' ' + pinName(L.a, fl.rx) + ' RX', view);
      put({ key: bk(L.a), pin: 'gnd' }, { key: bk(L.b), pin: 'gnd' }, 'gnd', L.a.name + ' GND ↔ ' + L.b.name + ' GND', view);
    } else put({ key: bk(L.a), pin: fl.tx }, { key: bk(L.b), pin: null }, 'signal', L.a.name + ' ' + pinName(L.a, fl.tx) + '/' + pinName(L.a, fl.rx) + ' ↔ USB serial adapter → ' + L.b.name + ' ' + L.port, view, { dashed: true });
  }
  // power: each source to what it powers (a board through its 5 V input, a motor's ESC, a part with a draw of its own)
  const srcKey = s => s.kind === 'battery' ? pk(s.part) : 'source:' + s.id;
  for (const k of powerConsumers(C, comps)) {
    const s = consumerSource(C, comps, k.key); if (!s) continue;
    if (k.kind === 'board') {
      const S = boardSupplyOf(C, k.board, comps);
      if (S.kind === 'board' && S.from) { put({ key: bk(S.from), pin: '5v' }, { key: bk(k.board), pin: '5v' }, 'v5', S.from.name + ' 5 V pin → ' + k.board.name + ' 5 V', { kind: 'board', id: k.board.id }); continue; }
      put({ key: srcKey(s), pin: null }, { key: bk(k.board), pin: '5v' }, 'power', s.name + ' → ' + k.board.name + ' (' + supplyOf(S.kind).short + ')', { kind: 'power', id: s.id });
    } else if (k.kind === 'motor') put({ key: srcKey(s), pin: null }, { key: pk(k.part), pin: null }, 'power', s.name + ' → ' + k.name, { kind: 'power', id: s.id });
    else if (k.kind === 'part') put({ key: srcKey(s), pin: null }, { key: pk(k.part), pin: null }, 'power', s.name + ' → ' + k.name, { kind: 'power', id: s.id });
  }
  for (const c of comps) {
    const b=csiOwner(C,c,comps);
    if (b && !sharedFlowCamera(C,c,comps)) put({key:bk(b),pin:null},{key:pk(c),pin:null},'csi',
      b.name+' CSI ↔ '+cameraModuleName(C,c)+' · flat ribbon',{kind:c.type==='sensor'?'device':'part',id:c.id});
  }
  const pi = C.boards.find(b => b.tasks.includes('nav') && !ESP_PROFILES[b.kind]);
  if (pi) for (const l of linksOn(C)) {
    const K = LINK_KINDS[l.kind], key = 'radio:' + l.kind, wired = out.some(w => w.b.key === key);
    if (l.port && !wired) put({ key: bk(pi), pin: null }, { key, pin: null }, 'signal', `${pi.name} USB (${l.port}) ↔ ${K.ends[0]} · ${K.label}`, { kind: 'radio', id: l.kind });
    put({ key: 'board:ground', pin: null }, { key: l.port ? key : bk(pi), pin: null }, 'radio', `${C.ground.name} ⇢ ${K.label}`, { kind: 'radio', id: l.kind }, { dashed: true });
  }
  return out;
}

/* ───────── the board drawn as a board ───────── */
// Its plate, a module or chip on top and its headers, the pins where the board model puts them. pins: key → local
// position of the pin's tip ('g' + GPIO, and the first 3v3 / 5v / gnd), with which column it's in.
function benchPcb(C, b, dims) {
  const g = new THREE.Group(), M = typeof boardModel === 'function' ? boardModel(C, b) : null, B = benchBody(b.kind);
  const alongX = dims[0] >= dims[1], L = Math.max(dims[0], dims[1]), W = Math.min(dims[0], dims[1]), T = 0.0016;
  if (!alongX) g.rotation.z = Math.PI / 2;   // build along X, turn to the part's long side
  const mat = c => new THREE.MeshLambertMaterial({ color: c });
  const plate = new THREE.Mesh(new THREE.BoxGeometry(L, W, T), mat(B.plate)); g.add(plate);
  const top = T / 2, pi = !BOARD_KINDS[b.kind] || !BOARD_KINDS[b.kind].mcu, usbEnd = M && /^USB/i.test(M.top) ? 1 : -1;   // (the model's rows start at +X)
  if (pi) {   // a Pi: the SoC in the middle, the SD card at one end
    const soc = new THREE.Mesh(new THREE.BoxGeometry(Math.min(0.012, L * 0.2), Math.min(0.012, W * 0.45), 0.0012), mat('#30343a')); soc.position.set(-L * 0.08, 0, top + 0.0006); g.add(soc);
    const sd = new THREE.Mesh(new THREE.BoxGeometry(0.011, Math.min(0.012, W * 0.4), 0.0012), mat('#b9bec5')); sd.position.set(L / 2 - 0.0055, 0, top + 0.0006); g.add(sd);
  } else if (B.bareChip) {   // the chip itself on the board, a chip antenna at the end away from the USB socket
    const chip = new THREE.Mesh(new THREE.BoxGeometry(0.007, 0.007, 0.0009), mat('#2b2f35')); chip.position.set(-usbEnd * L * 0.06, 0, top + 0.00045); g.add(chip);
    const ant = new THREE.Mesh(new THREE.BoxGeometry(0.002, 0.0055, 0.0011), mat('#c9543f')); ant.position.set(-usbEnd * (L / 2 - 0.002), 0, top + 0.00055); g.add(ant);
  } else {     // an ESP32: its module (the metal can and the antenna) at one end, the USB socket at the other
    const mw = Math.min(0.018, W * 0.7), ml = Math.min(0.025, L * 0.42);
    const can = new THREE.Mesh(new THREE.BoxGeometry(ml * 0.7, mw, 0.0028), mat('#aeb4bb')); can.position.set(-usbEnd * (L / 2 - ml * 0.65), 0, top + 0.0014); g.add(can);
    const ant = new THREE.Mesh(new THREE.BoxGeometry(ml * 0.3, mw, 0.0008), mat('#1b1f24')); ant.position.set(-usbEnd * (L / 2 - ml * 0.15), 0, top + 0.0004); g.add(ant);
  }
  if (!pi) { const usb = new THREE.Mesh(new THREE.BoxGeometry(0.006, Math.min(0.009, W * 0.5), 0.0028), mat('#9aa0a8')); usb.position.set(usbEnd * (L / 2 - 0.003), 0, top + 0.0014); g.add(usb); }
  const pins = new Map(), cols = M ? M.cols : [[], []], pitch = 0.00254;
  const used = typeof boardPinUses === 'function' && typeof b.id === 'number' ? boardPinUses(C, cfg.comps, b) : new Map();
  const n = Math.max(cols[0].length, cols[1].length, 1), step = Math.min(pitch, (L - 0.006) / n), x0 = (n - 1) * step / 2;
  const header = (y, len) => { const h = new THREE.Mesh(new THREE.BoxGeometry(len, 0.0025, 0.0025), mat('#15181c')); h.position.set(0, y, top + 0.00125); g.add(h); };
  const gold = mat('#d6b25e'), rowY = M && M.layout === 'header' ? [-(W / 2 - 0.0045), -(W / 2 - 0.002)] : [W / 2 - 0.0016, -(W / 2 - 0.0016)];
  if (M) for (let ci = 0; ci < 2; ci++) {
    if (!cols[ci].length) continue;
    header(rowY[ci], cols[ci].length * step);
    cols[ci].forEach((p, i) => {
      const x = (M.layout === 'header' ? x0 - i * step : x0 - i * step), key = p.gpio !== null ? 'g' + p.gpio : p.fn;
      const u = used.get(p.gpio !== null ? p.gpio : p.fn === '3v3' ? '3v3' : p.fn === '5v' ? '5v' : p.fn === 'gnd' ? 'gnd' : null);
      const pinM = new THREE.Mesh(new THREE.BoxGeometry(0.0007, 0.0007, 0.006), u && p.gpio !== null ? new THREE.MeshBasicMaterial({ color: benchColor(u[0].kind === 'pwm' ? 'pwm' : u[0].kind) }) : gold);
      pinM.position.set(x, rowY[ci], top + 0.003); g.add(pinM);
      const at = new THREE.Vector3(x, rowY[ci], top + 0.006);
      const target = { at, col: ci, label: p.label, num: p.num };
      pins.set('pad:'+ci+':'+i, target);
      if (!pins.has(key)) pins.set(key, target);
    });
  }
  if (M && M.back.length) {   // the pads on the underside: its columns run the other way, seen from above
    const nr = Math.max(...M.back.flat().map(p => p.row)) + 1, sx = Math.min(pitch, (L - 0.006) / nr), wy = W / 2 - 0.0036;
    for (const p of M.back.flat()) {
      const x = ((nr - 1) / 2 - p.row) * sx, y = M.back.length > 1 ? wy * (2 * (p.col - 2) / (M.back.length - 1) - 1) : 0, u = p.gpio !== null && used.get(p.gpio);
      const pad = new THREE.Mesh(new THREE.BoxGeometry(0.0012, 0.0012, 0.0002), u ? new THREE.MeshBasicMaterial({ color: benchColor(u[0].kind) }) : gold); pad.position.set(x, y, -top - 0.0001); g.add(pad);
      const target = { at: new THREE.Vector3(x, y, -top - 0.0002), col: p.col, label: p.label, num: null, under: true }, key = p.gpio !== null ? 'g' + p.gpio : p.fn;
      pins.set('pad:' + p.col + ':' + p.row, target); if (!pins.has(key)) pins.set(key, target);
    }
  }
  for (const [k, fn] of [['3v3', '3v3'], ['5v', '5v'], ['gnd', 'gnd']]) if (!pins.has(k)) pins.set(k, { at: new THREE.Vector3(-L / 2 + 0.004, 0, top + 0.002), col: 0, label: fn.toUpperCase() });
  g.userData.pinTargets = pins; g.userData.size = [L, W]; g.userData.alongX = alongX;
  const socket=boardCsi(b) ? piConnector(g,L,W,!!benchBody(b.kind).zeroCamera) : null;
  return { g, pins, socket };
}

/* ───────── entering and leaving ───────── */
const benchTabOpen = () => typeof UI_PANELS !== 'undefined' && !$('#paneForm').hidden;
function benchSync() {
  const can = bench.want && benchTabOpen() && typeof fleet !== 'undefined' && fleet.ready && !!fleet.selected
    && !(typeof partImport !== 'undefined' && partImport.active) && !(typeof worldEditOn === 'function' && worldEditOn());
  if (can && !bench.on) benchEnter(); else if (!can && bench.on) benchLeave();
  benchBarSync();
}
function benchEnter() {
  bench.on = true; bench.wasEdit = editMode; bench.ex = 0; bench.exT = 0; bench.phys = null; bench.t0 = performance.now(); bench.dirty = true; bench.view = typeof COMP !== 'undefined' ? COMP.focus : null;
  const r = running;   // (only the view changes: the flight, or the pause, carries on, so Live data and apps keep running)
  if (!editMode) { setEditMode(true); running = r; editWasRunning = r; renderRun(); } else { selectComp(null); setHover(null); $('#editBar').hidden = true; }
  if (cam.el < 0.35) cam.el = 0.55;
  bench.zoom = { fit: true, to: 0.8, t0: performance.now() };
  droneShown = '';   // redraw for the bench
}
function benchLeave() {
  benchPhysEnd();
  bench.on = false; benchClearLabels(); bench.items = new Map(); bench.wires = []; bench.group = null; bench.ghosts = [];
  if (bench.hoverBox) bench.hoverBox.visible = false;
  if (editMode) { if (bench.wasEdit && !$('#paneAir').hidden) { $('#editBar').hidden = false; updateEditMsg(); } else { const r = bench.wasEdit ? editWasRunning : running; editWasRunning = r; setEditMode(false); } }
  droneShown = '';
}
// Called by setEditMode(false) from elsewhere (Run, a flight starting): the bench closes with it.
function benchEditEnded() { if (!bench.on) return; bench.phys = null; bench.on = false; benchClearLabels(); bench.items = new Map(); bench.wires = []; bench.group = null; bench.ghosts = []; droneShown = ''; benchBarSync(); }
function benchBarSync() {
  const bar = $('#benchBar'); if (!bar) return; bar.hidden = !bench.on;
  $('.view').classList.toggle('benching', bench.on);   // (the drone card steps aside while the sim is paused for the bench)
  const wiring = !!(bench.view && bench.view.kind === 'wiring');
  bar.querySelectorAll('[data-bench-mode]').forEach(b => b.setAttribute('aria-pressed', String((b.dataset.benchMode === 'wiring') === wiring)));
  const msg = $('#benchMsg'); if (msg) msg.textContent = bench.on ? benchMessage() : '';
  const inspect = $('#benchInspect'); if (inspect) { inspect.setAttribute('aria-pressed', String(bench.on)); inspect.title = bench.on ? 'Back to watching it move' : 'Show the electronics pulled apart in the view'; }
}
function benchMessage() {
  const v = bench.view;
  if (!v) return 'Exploded view · click a part or pick one in the list to close in on it.' + (running ? robotFlies() ? ' The drone flies on: Fly shows it.' : ' The simulation goes on: Watch shows it.' : '');
  if (bench.phys != null) { const c = compById(bench.phys); return (c ? c.name : 'The part') + ': drag the arrows or squares to move it, the rings to turn it. Shift for fine steps; Esc or Done when it sits right.'; }
  if (v.kind === 'wiring') return 'Hover to trace a wire. Select a cable or sidebar row for Board view.';
  const it = benchFocusKeys(v).map(k => bench.items.get(k)).filter(Boolean)[0];
  return (it ? it.name : 'Selected') + ' · its wires are drawn; Esc or click empty space to step back.';
}
// The bench follows what the Computers list has open.
function benchFocus(view) {
  if (bench.phys != null && !(view && (view.id===bench.phys && ['device','part'].includes(view.kind)) || view && view.kind === 'board' && boardBodyOf(computers().boards.find(b => b.id === view.id)) === compById(bench.phys))) benchPhysEnd();
  bench.view = view || null; bench.hiWire = null; bench.dirty = true;
  if (view) bench.want = true;
  benchSync();
  if (!bench.on) return;
  const focusKeys=benchFocusKeys(bench.view), keys = benchFramingKeys(focusKeys), its = keys.map(k => bench.items.get(k)).filter(Boolean);
  const wiring = bench.view && bench.view.kind === 'wiring';
  const r = its.length ? Math.max(...its.map(i => Math.max(i.size[0], i.size[1]))) : 0, board = its.length === 1 && its[0].kind === 'board';
  bench.zoom = { fit: wiring || !its.length || keys.length>focusKeys.length, to: wiring || !its.length ? 0.9 : its.length > 1 ? 0.55 : board ? Math.max(0.15, r * 3.4) : Math.min(0.6, Math.max(0.17, r * 4.5)), t0: performance.now() };
  const el1 = board ? 1.0 : its.length ? 0.75 : 0.6;   // a board from above, so its pin rows show
  if (Math.abs(cam.el - el1) > 0.05) cam.anim = { az0: cam.az, el0: cam.el, daz: 0, el1, t0: performance.now(), dur: 450 };
  benchBarSync();
}
// Frame both ends of a camera ribbon without selecting the other end.
function benchFramingKeys(keys) {
  const pair=bench.wires.find(w=>w.kind==='csi' && (keys.includes(w.a.key)||keys.includes(w.b.key)));
  return pair ? [...new Set([...keys,pair.a.key,pair.b.key])] : keys;
}
function benchFocusKeys(v) {
  if (!v) return [];
  const C = computers();
  if (v.kind === 'board') return ['board:' + v.id];
  if (v.kind === 'power') return [bench.items.has('part:' + v.id) ? 'part:' + v.id : 'source:' + v.id];
  if (v.kind === 'device' || v.kind === 'part') {
    const camera=bench.sharedFlow?.get(v.id);
    return ['part:'+(camera?.id ?? v.id)];
  }
  if (v.kind === 'link') { const L = boardLinks(C).find(L => L.b.id === v.id); return L ? ['board:' + L.a.id, 'board:' + L.b.id] : []; }
  if (v.kind === 'radio') { const b = boardOf('nav'); return [...(b ? ['board:' + b.id] : []), 'radio:' + v.id]; }
  return [];
}
const benchViewOf = key => {
  const it = bench.items.get(key); if (!it) return null;
  if (it.kind === 'board') return { kind: 'board', id: it.board === computers().ground ? 'ground' : it.board.id };
  if (it.kind === 'source') return { kind: 'power', id: it.source.id };
  if (it.kind === 'radio') return { kind: 'radio' };
  const c = it.comp; if (!c) return null;
  if (c.type === 'mass' && c.battery) return { kind: 'power', id: c.id };
  if (c.type === 'sensor' || ['motor', 'joint', 'latch'].includes(c.type)) return { kind: 'device', id: c.id };
  return { kind: 'part', id: c.id };
};

/* ───────── building the bench (after the drone is drawn) ───────── */
function benchRebuild() {
  if (!bench.on || !editMode) return;
  const C = computers(), comps = cfg.comps;
  bench.items = new Map(); bench.ghosts = []; bench.dirty = true;
  bench.sharedFlow=new Map();
  for (const c of comps) {
    const camera=sharedFlowCamera(C,c,comps);
    if (camera) bench.sharedFlow.set(c.id,camera);
  }
  const owner = o => { let p = o; while (p && p !== drone && p.userData.compId == null) p = p.parent; return p && p !== drone ? p.userData.compId : null; };
  const inside = (o, g) => { for (let p = o; p; p = p.parent) if (p === g) return true; return false; };
  const elec = new Set(comps.filter(c=>partIsElec(c)||csiOwner(C,c,comps)).map(c => c.id));
  const wired = new Set(comps.filter(c => ['motor', 'joint', 'latch'].includes(c.type)).map(c => c.id));
  const meshes = []; drone.traverse(o => { if (o.isMesh || o.isLine) meshes.push(o); });
  for (const o of meshes) {
    const id = owner(o), pg = id != null ? pickGroups.get(id) : null;
    if (id != null && elec.has(id)) { if (!pg || !inside(o, pg)) o.visible = false; else if (o.material && !Array.isArray(o.material)) { o.userData.benchOrig = o.material; o.material = o.material.clone(); o.material.transparent = true; } continue; }
    if (o.isLine || (o.material && o.material.isLineBasicMaterial)) { o.visible = false; continue; }
    const orig = o.material; if (!orig || Array.isArray(orig)) continue;
    const ghost = new THREE.MeshBasicMaterial({ color: orig.color ? orig.color.clone().lerp(colorOf('--panel'), 0.35) : colorOf('--muted'), transparent: true, opacity: 0.14, depthWrite: false, side: THREE.DoubleSide });
    const pp = id != null && parts.get(id), prop = pp && (o === pp.disc || o === pp.stub || o === pp.wake);
    o.material = ghost; o.userData.benchGhost = true; bench.ghosts.push({ o, orig, ghost, id: id != null && wired.has(id) && inside(o, pg) && !prop ? id : null });
  }
  bench.group = new THREE.Group(); bench.group.userData.noPick = true; drone.add(bench.group);
  const add = (key, it) => bench.items.set(key, { key, off: new THREE.Vector3(), dim: false, ...it });
  // boards: their own part drawn as a board, or (not on the airframe yet) a board standing in above the hub
  const fz = frameDims()[2] / 2;
  let dock = 0;
  for (const b of C.boards) {
    const combined=combinedPiCamera(C,b,comps);
    const body = combined ? null : boardBodyOf(b, comps), pg = body && pickGroups.get(body.id), boxy = body && !body.model && body.shape === 'box';
    const dims = boxy && !benchBody(b.kind).fixedSize ? body.size : benchBody(b.kind).size, pcb = benchPcb(C, b, dims);
    let obj;
    if (pg) {
      obj = pg;
      if (boxy && obj.isMesh) { obj.material = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false }); obj.userData.benchHidden = true; }
      else pcb.g.position.z = benchSizeOf(body)[2] / 2 + 0.003;
      obj.add(pcb.g);
    } else {
      obj = new THREE.Group(); obj.position.set(0, 0, fz + 0.045 + 0.02 * dock++); obj.add(pcb.g); bench.group.add(obj);
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(dims[0] + 0.006, dims[1] + 0.006, 0.01)), new THREE.LineDashedMaterial({ color: colorOf('--muted'), dashSize: 0.004, gapSize: 0.003 }));
      edges.computeLineDistances(); obj.add(edges);
    }
    add('board:' + b.id, { kind: 'board', board: b, comp: body || null, obj, pcb, socket:pcb.socket, pins: pcb.pins, base: obj.position.clone(), p: body ? body.pos.slice() : obj.position.toArray(), size: dims.slice(), virtual: !body, explode: true, name: b.name });
  }
  {   // the ground computer, off the drone
    const g = C.ground, dims = benchBody(g.kind).size.map(v => v * 0.6), pcb = benchPcb(C, { ...g, id: 'ground' }, benchBody(g.kind).size), obj = new THREE.Group();
    obj.add(pcb.g); obj.position.set(-0.42, 0.28, -0.02); bench.group.add(obj);
    add('board:ground', { kind: 'board', board: g, obj, pcb, pins: pcb.pins, base: obj.position.clone(), p: obj.position.toArray(), size: dims, virtual: true, offboard: true, explode: false, name: g.name + ' (ground)' });
  }
  for (const s of powerSources(C, comps).filter(s => s.kind !== 'battery')) {   // a USB port or a bench supply, off the drone
    const obj = new THREE.Group(), n = [...bench.items.values()].filter(i => i.kind === 'source').length, { size = [0.05, 0.035, 0.02], color = '#3d4450' } = supplyType(s.src.kind).body || {};
    const box = new THREE.Mesh(new THREE.BoxGeometry(...size), new THREE.MeshLambertMaterial({ color, transparent: true })); obj.add(box);
    obj.position.set(-0.42, -0.25 - 0.08 * n, -0.02); bench.group.add(obj);
    add('source:' + s.id, { kind: 'source', source: s, obj, base: obj.position.clone(), p: obj.position.toArray(), size: size.slice(), virtual: true, offboard: true, explode: false, name: s.name });
  }
  // the radio module, when the telemetry board wires one
  const wires = benchWires(C, comps);
  const cameras=new Set(wires.filter(w=>w.kind==='csi').map(w=>w.b.key));
  for (const b of C.boards) { const c=combinedPiCamera(C,b,comps); if (c) cameras.add('part:'+c.id); }
  linksOn(C).filter(l => l.port).forEach((l, i) => {
    const key = 'radio:' + l.kind; if (!wires.some(w => w.b.key === key)) return;
    const pb = boardOf('nav'), at = pb && bench.items.get('board:' + pb.id), obj = new THREE.Group();
    obj.add(new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.012, 0.004), new THREE.MeshLambertMaterial({ color: '#2b3442', transparent: true })));
    const ant = rod([0, 0.004, 0.002], [0, 0.004, 0.03], 0.0007, new THREE.MeshLambertMaterial({ color: '#c9ccd1' })); if (ant) obj.add(ant);
    obj.position.copy(at ? at.base : new THREE.Vector3()).add(new THREE.Vector3(0.025 * i, 0.05, 0.02)); bench.group.add(obj);
    add(key, { kind: 'radio', id: l.kind, obj, base: obj.position.clone(), p: obj.position.toArray(), size: [0.018, 0.012, 0.004], virtual: true, explode: true, name: `${LINK_KINDS[l.kind].ends[0]} · ${LINK_KINDS[l.kind].label}` });
  });
  // the rest of the electronics, and the parts a board drives (they stay where they are)
  for (const c of comps) {
    const pg = pickGroups.get(c.id); if (!pg) continue;
    if (bench.sharedFlow.has(c.id)) { pg.visible=false; continue; }
    if (cameras.has('part:'+c.id)) {
      const socket=benchCameraModule(c,pg);
      add('part:'+c.id,{kind:'camera',comp:c,obj:pg,socket,base:pg.position.clone(),p:c.pos.slice(),
        size:[.008,.025,.024],explode:true,name:cameraModuleName(C,c)});
      continue;
    }
    if (elec.has(c.id)) { if ([...bench.items.values()].some(i => i.comp === c)) continue; add('part:' + c.id, { kind: c.battery ? 'battery' : c.type === 'sensor' ? 'sensor' : 'part', comp: c, obj: pg, base: pg.position.clone(), p: c.pos.slice(), size: benchSizeOf(c), explode: true, name: c.name }); }
    else if (wired.has(c.id)) add('part:' + c.id, { kind: 'output', comp: c, obj: pg, base: pg.position.clone(), p: c.pos.slice(), size: benchSizeOf(c), explode: false, name: c.name });
  }
  for (const it of bench.items.values()) {   // its meshes, for dimming
    it.meshes = []; it.obj.traverse(o => { if (o.isMesh && o.material && !Array.isArray(o.material) && !o.userData.benchHidden && !o.userData.benchGhost) { if (!o.material.transparent) { o.material = o.material.clone(); o.material.transparent = true; } it.meshes.push(o); } });
  }
  benchLayout();
  bench.wires = wires.filter(w => bench.items.has(w.a.key) && bench.items.has(w.b.key));
  // Resolve repeated supply pads exactly as the pinout drawing does.
  for (const w of bench.wires) {
    w.mesh = null;
    if (w.kind==='csi') {
      // A schematic Pi has no saved orientation. Face its socket toward
      // the module so the ribbon does not double back through the PCB.
      const pi=bench.items.get(w.a.key), module=bench.items.get(w.b.key);
      if (pi.virtual) {
        const delta=module.base.clone().add(module.off).sub(pi.base).sub(pi.off);
        pi.obj.rotation.z=Math.atan2(-delta.y,-delta.x);
      }
    }
    for (const end of [w.a,w.b]) {
      if (!['3v3','5v','gnd'].includes(end.pin)) continue;
      const b=bench.items.get(end.key).board;
      const peer=end===w.a?w.b:w.a;
      const pad=b && (end.pin==='gnd'?groundPad(C,boardModel(C,b),end.key,peer.key):boardSupplyPads(boardModel(C,b))[end.pin]);
      if (pad) end.padKey='pad:'+pad.col+':'+pad.row;
    }
  }
  if (!bench.hoverBox) { bench.hoverBox = new THREE.Box3Helper(new THREE.Box3(), 0xffffff); bench.hoverBox.material.depthTest = false; bench.hoverBox.renderOrder = 19; bench.hoverBox.visible = false; scene.add(bench.hoverBox); }
  bench.hoverBox.material.color = colorOf('--mark');
  if (bench.layer) bench.layer.textContent = ''; bench.labels = [];
}
// The exploded places: each electronic part moved out from the hub, then pushed apart until none overlaps another or
// the hub, so a stack (a board on a converter on the battery) fans out and every part can be seen and picked.
function benchLayout() {
  const its = [...bench.items.values()].filter(i => i.explode);
  const hub = frameDims(), q = its.map(i => new THREE.Vector3(...i.p)), r = its.map(i => 0.5 * Math.hypot(i.size[0], i.size[1], Math.min(i.size[2], 0.03)) + 0.006);
  for (let i = 0; i < its.length; i++) {
    const p = q[i], h = Math.hypot(p.x, p.y);
    if (h > 1e-4) { p.x *= 1.35; p.y *= 1.35; }
    p.z += (p.z >= -0.005 ? 1 : -1) * (0.035 + 0.01 * (i % 3));
  }
  for (let iter = 0; iter < 120; iter++) {
    let moved = false;
    for (let i = 0; i < its.length; i++) for (let j = i + 1; j < its.length; j++) {
      const d = q[j].clone().sub(q[i]), min = (r[i] + r[j]) * 1.05; let L = d.length();
      if (L >= min) continue;
      if (L < 1e-5) { const a = (i * 2.399 + j * 0.7); d.set(Math.cos(a), Math.sin(a), 0.35); L = d.length(); }
      d.multiplyScalar((min - L) / L * 0.5); d.z *= 0.6; q[i].sub(d); q[j].add(d); moved = true;
    }
    for (let i = 0; i < its.length; i++) {   // keep out of the hub
      const p = q[i], inX = Math.abs(p.x) < hub[0] / 2 + r[i] * 0.7, inY = Math.abs(p.y) < hub[1] / 2 + r[i] * 0.7, gap = hub[2] / 2 + r[i] * 0.6;
      if (inX && inY && Math.abs(p.z) < gap) { p.z = (p.z >= 0 ? 1 : -1) * gap; moved = true; }
    }
    if (!moved) break;
  }
  its.forEach((it, i) => it.off.copy(q[i]).sub(new THREE.Vector3(...it.p)));
}

/* ───────── every frame ───────── */
const benchEase = u => u * u * (3 - 2 * u);
const benchTmp = new THREE.Vector3();
// Only the motor housing is an electrical endpoint. Its prop disc, wake
// and arrows can be many times larger. Ignore hidden helpers on other parts too.
function benchBodies(it) {
  if (it.comp?.type==='motor') return [parts.get(it.comp.id).body];
  const meshes=[];
  it.obj.traverseVisible(o=>{
    if (o.isMesh && !o.userData.mountAxis && !o.userData.benchHidden && o.material?.opacity!==0) meshes.push(o);
  });
  return meshes;
}
function benchWorldPin(it,pin) {
  const p=it.pins?.get(typeof pin==='number'?'g'+pin:pin);
  return p ? it.pcb.g.localToWorld(p.at.clone()) : null;
}
// Which way a wire leaves a board's pin: up, or down from a pad on its underside.
const benchPinWay=(it,pin)=>new THREE.Vector3(0,0,it.pins.get(typeof pin==='number'?'g'+pin:pin)?.under?-1:1);
const benchTerminalGeometry=new THREE.SphereGeometry(1,10,8);
function benchSurface(it,toward) {
  const bodies=benchBodies(it), center=it.obj.getWorldPosition(new THREE.Vector3());
  // Approach from the cable arch. Intersect the actual rotated surface,
  // including thin batteries whose length says nothing about their thickness.
  const outward=toward.clone().sub(center).setZ(0).normalize().multiplyScalar(.8);
  outward.z=1; outward.normalize();
  const ray=new THREE.Raycaster(center.clone().addScaledVector(outward,10),outward.negate());
  const hit=ray.intersectObjects(bodies,false)[0];
  if (hit) return hit.point;
  // An offset or hollow imported model may have no surface through its origin.
  // Aim at an actual triangle instead of leaving the wire in empty space.
  for (const body of bodies) {
    const positions=body.geometry.attributes.position;
    if (!positions?.count) continue;
    const point=new THREE.Vector3().fromBufferAttribute(positions,0);
    if (body.isInstancedMesh && body.count) {
      const matrix=new THREE.Matrix4(); body.getMatrixAt(0,matrix); point.applyMatrix4(matrix);
    }
    return point.applyMatrix4(body.matrixWorld);
  }
  return center;
}
// Joint previews and asynchronously loaded models can move an endpoint even
// after the exploded animation stops. Compare in drone space, ignoring flight.
function benchAttachmentsMoved() {
  drone.updateWorldMatrix(true,true);
  const inv=new THREE.Matrix4().copy(drone.matrixWorld).invert();
  let changed=false;
  for (const it of bench.items.values()) {
    const body=it.comp?.type==='motor'?parts.get(it.comp.id).body:it.obj;
    const local=new THREE.Matrix4().multiplyMatrices(inv,body.matrixWorld);
    const model=it.comp?.model ? body.children[0] : null;
    if (it.lastModel!==model || !it.lastPose || local.elements.some((n,i)=>Math.abs(n-it.lastPose.elements[i])>1e-7)) {
      it.lastPose=local; it.lastModel=model; changed=true;
    }
  }
  return changed;
}
function benchFrame(hub) {
  if (!bench.on || !bench.group) return null;
  const now = performance.now();
  const dt = Math.min(0.1, (now - (bench.lastT || now)) / 1000); bench.lastT = now;
  const goal = bench.phys != null ? 0 : 1, was = bench.ex;   // (put back together while a part is placed: its handles act where it really is)
  bench.exT = goal > bench.exT ? Math.min(goal, bench.exT + dt / 0.55) : Math.max(goal, bench.exT - dt / 0.4); bench.ex = benchEase(bench.exT);
  const moving = bench.ex !== was;
  const v = bench.view, wiring = !!(v && v.kind === 'wiring'), focus = new Set(benchFocusKeys(v));
  const related = new Set(focus), hiWires = new Set();
  for (const w of bench.wires) if (wiring ? (!bench.hiWire || bench.hiWire === w.id) : focus.has(w.a.key) || focus.has(w.b.key)) { hiWires.add(w.id); if (!wiring || bench.hiWire) { related.add(w.a.key); related.add(w.b.key); } }
  if (wiring && !bench.hiWire) for (const w of bench.wires) { related.add(w.a.key); related.add(w.b.key); }
  // The flow origin is editable in the assembled view. During wiring
  // inspection its sidebar entry points to the shared camera module.
  for (const id of bench.sharedFlow.keys()) {
    const group=pickGroups.get(id);
    if (group) group.visible=bench.phys===id;
  }
  // places and fading
  for (const it of bench.items.values()) {
    if (it.explode) it.obj.position.copy(it.base).addScaledVector(it.off, bench.ex);
    const on = !v || related.has(it.key), op = on ? 1 : 0.22;
    for (const m of it.meshes) { m.material.opacity = op; m.material.depthWrite = on; }
  }
  for (const g of bench.ghosts) {   // the airframe: faded, but a part a board drives keeps its colour while its wire shows
    const show = g.id != null && related.has('part:' + g.id) && (wiring || focus.size);
    g.o.material = show ? g.orig : g.ghost;
  }
  for (const p of parts.values()) { if (p.arrow) p.arrow.visible = false; if (p.spin) p.spin.visible = false; if (p.wake) p.wake.visible = false; if (p.beam) p.beam.visible = false; }
  const hovered=bench.items.get(bench.hoverKey);
  if (hovered) {
    const bodies=new Set(benchBodies(hovered));
    boxOf(hovered.obj,bench.hoverBox.box,o=>bodies.has(o));
  }
  bench.hoverBox.visible=!!hovered && !bench.hoverBox.box.isEmpty();
  for (const rv of rangeVis.values()) rv.g.visible = false;
  if (cogDot) cogDot.visible = false; if (modelRing) modelRing.visible = false;
  // wires
  if (bench.dirty) benchBarSync();
  if (moving || bench.dirty || bench.wiresDirty || ((v || bench.wires.some(w=>w.kind==='csi')) && benchAttachmentsMoved())) benchDrawWires(hiWires, wiring);
  bench.dirty = false; bench.wiresDirty = false;
  // labels
  benchLabels(focus, related);
  // camera: closes in on what's open (once, as it opens: after that the wheel is yours)
  if (bench.zoom) { cam.dist += (bench.zoom.to - cam.dist) * (1 - Math.exp(-dt * 9)); if (Math.abs(bench.zoom.to - cam.dist) < 0.004 || now - bench.zoom.t0 > 3000) bench.zoom = null; }
  const keys = focus.size ? benchFramingKeys([...focus]) : wiring ? bench.wires.flatMap(w => [w.a.key, w.b.key]) : [...bench.items.values()].filter(i => i.explode || !v).map(i => i.key);
  const box = new THREE.Box3();
  for (const k of keys) { const it = bench.items.get(k); if (it && (!it.offboard || focus.has(k))) box.expandByPoint(it.obj.getWorldPosition(benchTmp)); }
  if (box.isEmpty()) return null;
  if (bench.zoom && bench.zoom.fit) { const s = box.getSize(new THREE.Vector3()); bench.zoom.to = Math.min(1.4, Math.max(0.35, Math.hypot(s.x, s.y, s.z) * (wiring ? 1.85 : 1.35))); }
  return box.getCenter(new THREE.Vector3());
}
function benchDrawWires(hi, wiring) {
  for (const w of bench.wires) { if (w.mesh) { bench.group.remove(w.mesh); w.mesh.geometry.dispose(); w.mesh.material.dispose(); w.mesh = null; } }

  drone.updateWorldMatrix(true, true);
  const inv = new THREE.Matrix4().copy(drone.matrixWorld).invert();
  for (const w of bench.wires) {
    const ribbon=w.kind==='csi', on=hi.has(w.id) || (ribbon && !bench.view);
    if (!wiring && !on) continue;
    const A = bench.items.get(w.a.key), B = bench.items.get(w.b.key);
    let pa=benchWorldPin(A,w.a.padKey || w.a.pin), pb=benchWorldPin(B,w.b.padKey || w.b.pin);
    if (ribbon) {
      pa=A.socket.g.localToWorld(A.socket.at.clone());
      pb=B.socket.g.localToWorld(B.socket.at.clone());
    }
    if (!pa) pa=benchSurface(A,pb || B.obj.getWorldPosition(new THREE.Vector3()));
    if (!pb) pb=benchSurface(B,pa);
    pa.applyMatrix4(inv); pb.applyMatrix4(inv);
    const d = pa.distanceTo(pb), h = Math.min(0.06, 0.18 * d + 0.008), up = new THREE.Vector3(0, 0, 1);
    const ua = A.pins && w.a.pin != null ? benchPinWay(A, w.a.padKey || w.a.pin) : pb.clone().sub(pa).setZ(0).normalize().multiplyScalar(0.5).add(up).normalize();
    const ub = B.pins && w.b.pin != null ? benchPinWay(B, w.b.padKey || w.b.pin) : pa.clone().sub(pb).setZ(0).normalize().multiplyScalar(0.5).add(up).normalize();
    if (ribbon) {
      ua.set(-1,0,0).transformDirection(A.socket.g.matrixWorld).transformDirection(inv);
      ub.set(0,0,-1).transformDirection(B.socket.g.matrixWorld).transformDirection(inv);
    }
    if (w.view.kind === 'link' && !w.dashed) {
      // Fan the two data lines to opposite sides of the shared return.
      const offset = w.kind === 'tx' ? 0.023 : w.kind === 'rx' ? -0.023 : 0;
      const spread = new THREE.Vector3(offset, 0, Math.abs(offset)*0.35).divideScalar(h);
      ua.add(spread); ub.add(spread);
    }
    const curve = new THREE.CubicBezierCurve3(pa, pa.clone().addScaledVector(ua, h), pb.clone().addScaledVector(ub, h), pb);
    const thick = w.kind === 'power' ? 0.0011 : w.kind === 'radio' ? 0.0005 : 0.0006, strong = on && (!bench.hiWire || bench.hiWire === w.id);
    const mat = new THREE.MeshBasicMaterial({ color: benchColor(w.kind), transparent: true, opacity: strong ? (w.dashed ? 0.55 : 0.95) : 0.16, depthWrite: strong });
    if (ribbon) { mat.side=THREE.DoubleSide; mat.vertexColors=true; }
    const geometry=ribbon ? csiRibbon(curve,A.socket,B.socket,inv) :
      new THREE.TubeGeometry(curve,28,thick*(bench.hiWire===w.id?1.8:1),6,false);
    w.mesh=new THREE.Mesh(geometry,mat);
    w.mesh.userData.wire = w.id;
    if (!w.dashed && !ribbon) for (const point of [pa,pb]) {
      const cap=new THREE.Mesh(benchTerminalGeometry,mat);
      cap.position.copy(point); cap.scale.setScalar(thick*(bench.hiWire===w.id?2.6:1.45));
      cap.userData.wire=w.id; w.mesh.add(cap);
    }
    bench.group.add(w.mesh);
  }
}

/* ───────── labels over the view ───────── */
// Shared names for the hover callout and connection diagram.
function benchWireTitle(w) {
  if (w.view.kind === 'link' && w.kind !== 'radio')
    return w.kind === 'gnd' ? 'UART · shared ground' : w.dashed ? 'UART · USB adapter' : 'UART · TX → RX';
  return WIRE_KINDS[w.kind] || w.kind;
}
// Only the active wire gets a callout. Keep it transparent to pointer events
// so the cable remains pickable even in a small viewport.
function benchLeader() {
  const w = bench.hiWire && bench.wires.find(v => v.id === bench.hiWire);
  if (!w?.mesh || !bench.layer) { bench.callout?.remove(); return; }
  const r = renderer.domElement.getBoundingClientRect(), box = bench.layer.getBoundingClientRect();
  const curve = w.mesh.geometry.parameters.path;
  const project = t => {
    const q = w.mesh.localToWorld(curve.getPoint(t)).project(camera);
    return { x:r.left-box.left+(q.x+1)*r.width/2, y:r.top-box.top+(1-q.y)*r.height/2, z:q.z };
  };
  // Follow the portion under the pointer, or the visible middle for sidebar hover.
  let target, best = Infinity;
  for (let i=0;i<=48;i++) {
    const p=project(i/48);
    if (Math.abs(p.z)>1 || p.x<0 || p.x>box.width || p.y<0 || p.y>box.height) continue;
    const d=bench.wirePointer ? Math.hypot(p.x+box.left-bench.wirePointer.x,p.y+box.top-bench.wirePointer.y) : Math.abs(i-24);
    if (d<best) { best=d; target=p; }
  }
  if (!target) { bench.callout?.remove(); return; }
  if (!bench.callout?.isConnected || bench.callout.dataset.id!==w.id) {
    bench.callout?.remove();
    const svg=document.createElementNS('http://www.w3.org/2000/svg','svg');
    svg.innerHTML='<line stroke="var(--panel)" stroke-width="5"/><line stroke="currentColor" stroke-width="2"/><circle r="5" fill="currentColor" stroke="var(--panel)" stroke-width="2"/>';
    bench.callout=el('section',{class:'cable-callout','data-id':w.id,'aria-hidden':'true'},svg,
      el('section',{},el('strong',{text:benchWireTitle(w)}),el('span',{text:w.text})));
    bench.callout.style.setProperty('--cable',benchColor(w.kind));
    bench.layer.append(bench.callout);
  }
  const [svg,tag]=bench.callout.children, {x,y}=target;
  const width=tag.offsetWidth, height=tag.offsetHeight, right=x<box.width/2;
  const clamp=(n,max)=>Math.max(8,Math.min(n,max-8));
  const left=clamp(right?x+65:x-65-width,box.width-width);
  const top=clamp(y>height+100?y-height-45:y+45,box.height-height);
  tag.style.transform='translate('+left+'px,'+top+'px)';
  for (const line of svg.querySelectorAll('line')) {
    line.setAttribute('x1',right?left:left+width); line.setAttribute('y1',top+height/2);
    line.setAttribute('x2',x); line.setAttribute('y2',y);
  }
  svg.lastChild.setAttribute('cx',x); svg.lastChild.setAttribute('cy',y);
}

function benchRibbonView(w) {
  const a=bench.items.get(w.a.key), b=bench.items.get(w.b.key);
  const dialog=el('dialog',{class:'trace-dialog ui-dialog','aria-label':'Board view'});
  const drawing=el('div',{html:`<svg viewBox="0 0 720 220" role="img" aria-label="Camera ports joined by a flat ribbon">
    <rect x="24" y="44" width="288" height="132" rx="13" fill="#246342"/>
    <rect x="41" y="57" width="247" height="17" rx="4" fill="#17232c"/>
    ${Array.from({length:20},(_,i)=>'<circle cx="'+(51+i*12)+'" cy="62" r="2.5" fill="#e2bd68"/><circle cx="'+(51+i*12)+'" cy="69" r="2.5" fill="#e2bd68"/>').join('')}
    <rect x="24" y="93" width="48" height="39" fill="#bcc6cf"/>
    <rect x="132" y="88" width="52" height="48" rx="3" fill="#18232c"/>
    <path d="M65 150h46v30H65z M167 158h31v22h-31z M228 158h31v22h-31z" fill="#b4c0ca"/>
    <rect x="554" y="43" width="138" height="134" rx="10" fill="#246342"/>
    <circle cx="629" cy="110" r="36" fill="#15202a"/><circle cx="629" cy="110" r="22" fill="#39638b"/><circle cx="636" cy="102" r="7" fill="#acceeb"/>
    <path d="M305 90H560V130H305Z" fill="#efaf39"/>
    ${Array.from({length:9},(_,i)=>'<path d="M305 '+(94+i*4)+'h255" stroke="#a86719"/>').join('')}
    <path d="M292 81h19v58h-19z M554 81h19v58h-19z" fill="#dddcd5" stroke="#4c5760"/>
    <g fill="var(--ink)" text-anchor="middle" font-size="16"><text x="428" y="72">CSI ribbon</text><text x="301" y="204">Camera port</text><text x="564" y="204">Module connector</text></g>
  </svg>`});
  dialog.append(el('header',{},el('strong',{text:'Board view'}),el('button',{type:'button',class:'btn',text:'Close',onclick:()=>dialog.close()})),
    el('p',{text:a.name+' ↔ '+b.name}),drawing,
    el('p',{text:'The ribbon carries camera data and power through the CSI port. It uses no GPIO header pins. Connector positions are schematic.'}));
  dialog.addEventListener('close',()=>{dialog.remove();benchHiWire(null);},{once:true});
  benchHiWire(null); document.body.append(dialog); dialog.showModal();
}
// Diagram preferences are separate from the saved design and simulator pose.
function diagramOrientation(key) {
  let saved;
  try { saved=JSON.parse(localStorage.getItem(key)); } catch {}
  return {
    turns:[0,1,2,3].includes(saved?.turns) ? saved.turns : 0,
    flipped:saved?.flipped===true,
    swapped:saved?.swapped===true,
    save() {
      const {turns,flipped,swapped}=this;
      try { localStorage.setItem(key,JSON.stringify({turns,flipped,swapped})); } catch {}
    }
  };
}
function diagramRotate(orientation) {
  orientation.turns=(orientation.turns+(orientation.flipped?3:1))%4;
}
// Switching direction keeps the physical headers in the same place.
function benchBoardView(selected) {
  if (selected.kind==='csi') return benchRibbonView(selected);
  const C=computers(), pair=new Set([selected.a.key,selected.b.key]);
  const wires=bench.wires.filter(w=>pair.has(w.a.key)&&pair.has(w.b.key));
  const first=wires.find(w=>w.view.kind==='link'&&w.kind==='tx') || wires[0];
  const plate=diagramOrientation('liftlab.plateOrientation:'+JSON.stringify([fleet.selected?.id,...[...pair].sort()]));
  const boards=[first.a,first.b].map(end=>{
    const it=bench.items.get(end.key), model=it.board && boardModel(C,it.board);
    const pins=modelPins(model);
    const height=pins.length ? Math.max(...pins.map(p=>p.line+1))*23+18 : 136;
    const key='liftlab.boardOrientation:'+JSON.stringify([fleet.selected?.id,it.board?.id,model?.id]);
    return {it,model,pins,height,orientation:model && diagramOrientation(key)};
  });
  const dialog=el('dialog',{class:'trace-dialog ui-dialog','aria-label':'Board view'});
  const summary=el('p',{'aria-live':'polite'}), plane=el('div',{class:'trace-plane'});
  const drawing=el('div',{}), controls=el('nav',{'aria-label':'Connections between these parts'});
  const head=el('header',{class:'trace-head'}), notes=el('details',{},el('summary',{text:'How to orient the boards'}));
  const sheet=el('section',{class:'trace-sheet'},head,plane);
  let selectedWire=selected;
  const guide=el('div',{class:'gpio-board-guide'});
  const draft=gpioDraft(dialog,()=>select(selectedWire),refreshPair);
  function refreshPair(field,n,nextWire){
    const old=selectedWire,scroll=dialog.scrollTop;
    dialog.close();
    // Rebuild the same pair with fresh endpoints, labels and supply pads.
    rebuildDrone();
    const samePair=w=>w.a.key===old.a.key&&w.b.key===old.b.key;
    const moved=end=>field&&end.key==='board:'+field.board&&end.pin===n;
    const next=bench.wires.find(w=>w.id===nextWire?.id) ||
      bench.wires.find(w=>samePair(w)&&(moved(w.a)||moved(w.b))) ||
      bench.wires.find(w=>samePair(w)&&w.kind===old.kind);
    if(next)benchBoardView(next).scrollTop=scroll;
  }
  const iconButton=(name,icon,orientation,action)=>el('button',{type:'button',class:'btn sm icon',
    title:name,'aria-label':name,onclick:()=>{action(); orientation.save(); select(selectedWire);}},
    icon);
  const orientationGlyph=text=>el('span',{'aria-hidden':'true',text});
  const mirrorGlyph=()=>el('span',{'aria-hidden':'true',html:'<svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-linejoin="round"><path d="M8 1v14M6 4v8H1zM10 4v8h5z"/></svg>'});
  const flipPlate=iconButton('Flip plate',mirrorGlyph(),plate,()=>{plate.flipped=!plate.flipped;});
  const swapBoards=iconButton('Swap board positions',orientationGlyph('⇄'),plate,()=>{plate.swapped=!plate.swapped;});
  const plateControls=el('div',{class:'trace-orientation trace-plate',role:'group','aria-label':'Whole plate orientation'},
    el('span',{text:'Plate'}),
    iconButton('Rotate plate',orientationGlyph('↻'),plate,()=>diagramRotate(plate)),
    flipPlate,swapBoards,
    iconButton('Reset plate layout',orientationGlyph('⟲'),plate,()=>{plate.turns=0;plate.flipped=false;plate.swapped=false;}));
  for (const board of boards) {
    const {it,model,orientation}=board;
    const heading=el('div',{},el('strong',{text:it.name}),el('span',{text:model?.label || it.comp?.type || it.kind}));
    board.heading=heading;
    head.append(heading);
    if (!model) { heading.append(el('small',{text:'Schematic endpoint'})); continue; }
    board.orientationLabel=el('small',{'aria-live':'polite'});
    board.flipButton=iconButton('Flip '+it.name,mirrorGlyph(),orientation,()=>{orientation.flipped=!orientation.flipped;});
    heading.append(board.orientationLabel,
      el('div',{class:'trace-orientation',role:'group','aria-label':it.name+' diagram orientation'},
        iconButton('Rotate '+it.name,orientationGlyph('↻'),orientation,()=>diagramRotate(orientation)),
        board.flipButton,
        iconButton('Reset '+it.name+' orientation',orientationGlyph('⟲'),orientation,()=>{orientation.turns=0; orientation.flipped=false;})));
    notes.append(el('p',{text:it.name+' · '+(model.hold || model.top)}));
  }
  const connections=wires.map((w,index)=>{
    const forward=w.a.key===first.a.key, uart=w.view.kind==='link' && ['tx','rx'].includes(w.kind);
    const ends=boards.map(({it,pins},i)=>{
      const source=(i===0)===forward, {pin,padKey}=source?w.a:w.b;
      const pad=pins.find(p=>padKey ? padKey==='pad:'+p.col+':'+p.row : pin!=null && (typeof pin==='number'?p.gpio===pin:p.fn===pin));
      const role=uart?(source?'TX':'RX'):'';
      let name=typeof pin==='number'?'GPIO '+pin:pad?.label || pin?.toUpperCase();
      if (pad?.num) name='Pin '+pad.num+' · '+name;
      if (!name) name=it.comp?.type==='motor' && w.kind==='pwm' ? (/MOSFET/.test(w.text)?'MOSFET gate':'ESC signal') : WIRE_KINDS[w.kind];
      return {pad,pin,name,role};
    });
    const direction=w.text.includes('←') ? !forward : forward;
    const directed=uart || /[→←]/.test(w.text);
    const title=uart?'UART':benchWireTitle(w), color=benchColor(w.kind);
    const y=64+index*82;
    const endpoint=({name,role,pad})=>{
      const text=name+(role?' · '+role:'');
      const split=pad?.num ? text.indexOf(' · ') : -1;
      return split<0 ? el('span',{text}) : el('span',{},text.slice(0,split),' · ',el('span',{class:'trace-pin-function',text:text.slice(split+3)}));
    };
    const titleNode=el('small',{text:title}), arrow=el('b',{});
    const endLabels=ends.map(endpoint);
    const button=el('button',{type:'button',title:w.text,onclick:()=>chooseWire(w)},titleNode,...endLabels);
    button.style.setProperty('--cable',color);
    controls.append(button);
    return {w,ends,button,color,y,endLabels,titleNode,arrow,directed,direction,endpoint};
  });
  // Store both ends in one undoable design edit. Ground has no firmware GPIO.
  const groundFields=new Map();
  for(const c of connections){
    if(c.w.kind!=='gnd')continue;
    const choices=boards.map((b,i)=>c.ends[i].pin==='gnd'?b.pins.filter(p=>p.fn==='gnd'):[]);
    if(!choices.some(ps=>ps.length>1))continue;
    const value=JSON.stringify(c.ends.map(e=>e.pad?physicalPadKey(e.pad):null));
    groundFields.set(c.w.id,{ground:true,choices,value,label:c.w.text,apply:(w,next)=>{
      w.grounds??={};
      JSON.parse(next).forEach((pad,i)=>{
        if(pad)w.grounds[boards[i].it.key+'>'+boards[1-i].it.key]=pad;
      });
    }});
  }
  function chooseWire(w,field){
    field??=groundFields.get(w.id);
    if(!field){
      const c=connections.find(c=>c.w.id===w.id);
      for(const [i,{it,model}] of boards.entries()){
        if(!model)continue;
        const candidates=gpioMap(it.board).get(c.ends[i].pin)?.fields;
        if(candidates?.length===1){field=candidates[0];break;}
      }
    }
    if(dialog.open&&w.id===selectedWire.id&&field===draft.field)return;
    draft.begin(field);select(w);
  }
  function select(w) {
    const viewport=sheet.parentElement, top=dialog.scrollTop, left=viewport.scrollLeft;
    selectedWire=w;
    const editing=draft.field;
    guide.replaceChildren();
    if(editing?.ground){
      const shared=[];
      boards.forEach(({it},i)=>{
        const key=JSON.parse(draft.value)[i];
        if(!key)return;
        const others=bench.wires.filter(other=>other.id!==w.id&&other.kind==='gnd'&&
          [other.a,other.b].some(end=>end.key===it.key&&end.padKey===key))
          .map(other=>bench.items.get(other.a.key===it.key?other.b.key:other.a.key)?.name).filter(Boolean);
        if(others.length)shared.push(it.name+' shares this pad with '+others.join(', ')+'.');
      });
      guide.textContent='Common ground · Choose any highlighted GND pad, including one already in use. This moves only this wire and reserves no GPIO.'+(draft.value!==editing.value?' · Unsaved':'');
      if(shared.length)guide.append(el('p',{class:'gpio-impact ui-notice',text:shared.join(' ')}));
    }else if(editing)guide.append(gpioGuide(editing,draft.value,draft.design));
    else guide.textContent='Select a signal connection or a wired GPIO to edit it.';
    const U=w.view.kind==='link'&&['tx','rx'].includes(w.kind)&&boards.map(b=>b.it.board&&(boardLinux(b.it.board.kind)||{}).uart).find(Boolean);
    if(U){   // a Linux board's serial port is its type's, not a choice
      const pinOf=(b,g)=>{const s=typeof boardGpioName==='function'&&boardGpioName(computers(),b,g);const m=/pin (\d+)/.exec(s||'');return m?' (pin '+m[1]+')':'';},B=boards.find(b=>b.it.board&&boardLinux(b.it.board.kind)).it.board;
      guide.append(el('p',{class:'gpio-impact ui-notice',text:B.name+'\'s UART is fixed for '+U.port+' in LiftLab. TX uses GPIO '+U.tx+pinOf(B,U.tx)+' and RX uses GPIO '+U.rx+pinOf(B,U.rx)+'.'}));
    }
    const vertical=plate.turns%2===1;
    let reversed=plate.swapped;
    if (plate.turns>=2) reversed=!reversed;
    if (plate.flipped && !vertical) reversed=!reversed;
    const order=reversed ? [1,0] : [0,1];
    const layout=order.map(index=>{
      const {height,orientation}=boards[index];
      // Apply the plate transform outside the individual board transform.
      const turns=((orientation?.turns ?? 0)+(orientation?.flipped?-plate.turns:plate.turns)+4)%4;
      const flipped=(orientation?.flipped ?? false)!==plate.flipped;
      return {index,turns,flipped,width:turns%2?height:150,height:turns%2?150:height};
    });
    const widths=layout.map(b=>b.width+70);
    const cardWidth=312;
    const width=vertical ? Math.max(600,...widths) : widths[0]+380+widths[1];
    const cardLeft=vertical ? (width-cardWidth)/2 : widths[0]+34;
    const cardOffset=vertical ? layout[0].height+56 : 0;
    const H=vertical ? cardOffset+48+wires.length*82+layout[1].height+44 :
      Math.max(292,...layout.map(b=>b.height+62),100+wires.length*82);
    const minWidth=width*700/820;
    sheet.style.minWidth=minWidth+'px';
    dialog.style.width='min('+Math.max(vertical?700:940,Math.ceil(minWidth)+52)+'px, 95vw)';
    head.style.gridTemplateColumns=vertical?'1fr 1fr':widths[0]+'fr 380fr '+widths[1]+'fr';
    plane.style.setProperty('--trace-card-left',100*cardLeft/width+'%');
    plane.style.setProperty('--trace-card-width',100*cardWidth/width+'%');
    flipPlate.setAttribute('aria-pressed',String(plate.flipped));
    swapBoards.setAttribute('aria-pressed',String(plate.swapped));
    const active=connections.find(c=>c.w.id===w.id);
    const {color}=active, y=active.y+cardOffset;
    // Project the draft onto this diagram only. Keep the original endpoints for
    // finding the wire again when switching cards or saving a rotated layout.
    for(const c of connections)c.preview=c.ends.map((end,i)=>{
      const ground=groundFields.get(c.w.id);
      if(ground?.choices[i].length){
        const pad=ground.choices[i].find(p=>physicalPadKey(p)===JSON.parse(draft.get(ground))[i]);
        return {...end,pad,name:pad.num?'Pin '+pad.num+' · GND':'GND'};
      }
      if(typeof end.pin!=='number'||!boards[i].model)return end;
      const f=gpioMap(boards[i].it.board).get(end.pin)?.fields[0];
      const n=draft.get(f);
      if(n==null||n===end.pin)return end;
      const pad=boards[i].pins.find(p=>p.gpio===n);
      return {...end,pin:n,pad,name:(pad?.num?'Pin '+pad.num+' · ':'')+gpioName(n)};
    });
    const ends=active.preview;
    summary.textContent=editing&&!editing.ground&&draft.value!==editing.value ?
      ends.map((e,i)=>boards[i].it.name+' '+e.name+(e.role?' '+e.role:'')).join(active.direction?' → ':' ← ') : w.text;
    for (const c of connections) {
      const forward=c.direction!==reversed;
      c.arrow.textContent=c.w.kind==='gnd' ? '—' : c.directed ?
        (vertical ? (forward?'↓':'↑') : (forward?'→':'←')) : (vertical?'↕':'↔');
      const labels=c.preview.map(c.endpoint);
      c.button.title=c===active?summary.textContent:c.w.text;
      c.button.replaceChildren(c.titleNode,labels[order[0]],c.arrow,labels[order[1]]);
      c.button.setAttribute('aria-pressed',String(c===active));
      c.button.style.top=(100*(c.y+cardOffset)/H)+'%';
    }
    const shapes=[], traces=[], terminals=[];
    const label=(x,y,t,attrs='')=>shapes.push('<text x="'+x+'" y="'+y+'" text-anchor="middle" '+attrs+'>'+pdEsc(t)+'</text>');
    layout.forEach(({index,turns,flipped,width:boardWidth,height:boardHeight},slot)=>{
      const board=boards[index], {it,model,pins,height,orientation}=board;
      board.heading.style.gridColumn=slot ? (vertical?'2':'3') : '1';
      board.heading.style.gridRow='1';
      const side=slot?-1:1, halfWidth=boardWidth/2, halfHeight=boardHeight/2;
      const x=vertical ? width/2 : slot ? width-widths[slot]/2 : widths[slot]/2;
      const cy=vertical ? (slot ? H-22-halfHeight : 34+halfHeight) : (model ? 15+halfHeight : H/2);
      const {pad,pin}=ends[index], sideways=turns%2;
      let px=x+side*halfWidth, py=cy, exitY=py;
      if (vertical) label(x,cy-halfHeight-15,it.name,'font-size="16" font-weight="700"');
      if (model && pins.length) {
        const angle=turns*Math.PI/2, cos=Math.round(Math.cos(angle)), sin=Math.round(Math.sin(angle));
        const mirror=flipped ? -1 : 1;
        const point=(u,v)=>[x+mirror*(cos*u-sin*v),cy+sin*u+cos*v];
        const transform='translate('+x+' '+cy+') scale('+mirror+' 1) rotate('+(90*turns)+')';
        const arrows=flipped?['↑','←','↓','→']:['↑','→','↓','←'];
        const top=(model.top || 'Top')+(flipped?' · reverse side':'');
        board.orientationLabel.textContent=arrows[turns]+' '+top;
        board.flipButton.setAttribute('aria-pressed',String(orientation.flipped));
        shapes.push('<g transform="'+transform+'">'+(model.back.length?[[0,model.front*23+18],[model.backAt*23,(model.lines-model.backAt)*23+18]]:[[0,height]]).map(([y,h])=>'<rect x="-75" y="'+(y-height/2)+'" width="150" height="'+Math.min(h,height-y)+'" rx="11" fill="#205b40" stroke="#103e2b" stroke-width="2"/>').join(''),
          '<rect x="-33" y="'+(-height/2-7)+'" width="66" height="13" rx="3" fill="#c0c9cf" stroke="#66747e"/></g>');
        if (model.back.length) label(...point(0,model.backAt*23-10-height/2),'The back','font-size="13"');
        for (const p of pins) {
          const sign=p.side?1:-1, row=21+p.line*23-height/2;
          const [padX,padY]=point(sign*(59-21*p.inset),row);
          const [textX,textY]=point(sign*(32-18*p.inset),row);
          const match=connections.find(c=>c.preview[index].pad===p), on=p===pad;
          const tip=pdEsc((p.num?'Pin '+p.num+' · ':'')+p.label+(p.gpio!=null?' · GPIO '+p.gpio:''));
          const attrs='fill="'+(on?color:match?match.color:'#d6b968')+'" stroke="'+(match?'white':'#997d38')+'" stroke-width="'+(match?2:1)+'"';
          const ground=editing?.ground&&editing.choices[index].includes(p);
          const padAttrs=ground?' data-ground="'+physicalPadKey(p)+'" data-side="'+index+'" data-state="'+(on?'current':'available')+'" role="button" tabindex="0" aria-pressed="'+on+'" aria-label="'+pdEsc(it.name)+' GND '+(p.num?'pin '+p.num:'column '+(p.col+1)+' row '+(p.row+1))+'"':'';
          shapes.push('<g'+(match?' style="--wire-fill:'+match.color+'"':'')+padAttrs+(p.gpio!=null?' data-board-index="'+index+'" data-gpio="'+p.gpio+'"':'')+'><rect fill="transparent" x="'+(Math.min(padX,textX)-10)+'" y="'+(Math.min(padY,textY)-10)+'" width="'+(Math.abs(padX-textX)+20)+'" height="'+(Math.abs(padY-textY)+20)+'"/><title>'+tip+'</title>'+(p.num===1?'<rect x="'+(padX-5)+'" y="'+(padY-5)+'" width="10" height="10" '+attrs+'/>':'<circle cx="'+padX+'" cy="'+padY+'" r="'+(match?5:4)+'" '+attrs+'/>'));
          label(textX,textY+5,model.layout==='header'?p.num:p.label,
            'font-size="15" fill="'+(match?'white':'#d4e5da')+'" font-weight="'+(match?800:400)+'"');
          shapes.push('</g>');
          if (on) {
            px=padX; py=padY;
            // Horizontal boards route out past the top or bottom edge.
            // Upright outer pins cross between rows to keep the labels clear.
            exitY=py+(sideways?Math.sign(py-cy)*24:(px-x)*side<0?11:0);
          }
        }
        if (!pad) {
          py=cy+(sideways?75:height/2)+28; exitY=py;
          px=x+side*halfWidth;
          label(x,py,pin==null?'External link':'Pin unmapped','font-size="13"');
        }
      } else {
        const motor=it.comp?.type==='motor';
        shapes.push('<rect x="'+(x-75)+'" y="'+(py-68)+'" width="150" height="136" rx="14" fill="var(--panel)" stroke="var(--line)"/>');
        if (motor) shapes.push('<circle cx="'+x+'" cy="'+py+'" r="45" fill="#344454" stroke="#8999a8" stroke-width="5"/><circle cx="'+x+'" cy="'+py+'" r="14" fill="#bcc7ce"/>');
        else shapes.push('<rect x="'+(x-46)+'" y="'+(py-40)+'" width="92" height="80" rx="6" fill="#246345"/><rect x="'+(x-22)+'" y="'+(py-22)+'" width="44" height="44" fill="#18232d"/>');
      }
      const outside=x+side*(halfWidth+12);
      let path='M'+px+' '+py+' V'+exitY+' H'+outside;
      if (vertical) {
        const gutter=slot ? cardLeft-20 : cardLeft+cardWidth+20;
        const socket=slot ? cardLeft : cardLeft+cardWidth;
        path+=' H'+gutter+' V'+y+' H'+socket;
      } else {
        const edge=widths[0]+(slot?380:0), socket=edge+side*34;
        path+=' C'+edge+' '+exitY+' '+edge+' '+y+' '+socket+' '+y;
      }
      for (const [stroke,width] of [['var(--panel)',5],[color,3]])
        traces.push('<path d="'+path+'" fill="none" stroke="'+stroke+'" stroke-width="'+width+'" stroke-linejoin="round" '+(w.dashed?'stroke-dasharray="6 4"':'')+'/>');
      terminals.push('<circle data-terminal="" cx="'+px+'" cy="'+py+'" r="7" fill="'+color+'" stroke="white" stroke-width="3"/>');
    });
    drawing.innerHTML='<svg role="img" aria-label="'+pdEsc(summary.textContent)+'" viewBox="0 0 '+width+' '+H+'" fill="var(--ink)">'+shapes.concat('<g pointer-events="none">',traces,terminals,'</g>').join('')+'</svg>';
    if(editing?.ground){
      for(const g of drawing.querySelectorAll('[data-ground]')){
        const pick=()=>{
          const pads=JSON.parse(draft.value);
          pads[Number(g.dataset.side)]=g.dataset.ground;
          draft.move(JSON.stringify(pads));
        };
        g.addEventListener('click',pick);
        g.addEventListener('keydown',e=>{if(['Enter',' '].includes(e.key)){e.preventDefault();pick();}});
      }
    }
    boards.forEach(({it,model},index)=>{
      if(!model)return;
      const signal=editing&&!editing.ground;
      if(signal && editing.board!==it.board.id)return;
      bindGpioDiagram(drawing,it.board,signal?draft:null,index,field=>{
        const match=connections.find(c=>c.ends[index].pin===field.value);
        if(match)chooseWire(match.w,field);
      },new Set(connections.map(c=>c.preview[index].pin)),refreshPair,draft);
    });
    dialog.scrollTop=top;
    viewport.scrollLeft=left;
  }
  plane.append(drawing,controls);
  dialog.append(el('header',{},el('strong',{text:'Board view'}),draft.actions),
    plateControls,el('div',{class:'trace-info'},summary,guide),el('section',{class:'trace-scroll'},sheet));
  if (notes.children.length>1) dialog.append(notes);
  dialog.addEventListener('close',()=>{dialog.remove();benchHiWire(null);},{once:true});
  $('#pickTip').hidden=true; benchHiWire(null);
  document.body.append(dialog); chooseWire(selected); dialog.showModal();return dialog;
}

function benchClearLabels() {
  if (bench.hoverBox) bench.hoverBox.visible=false;
  bench.hoverKey=null; bench.layer?.replaceChildren(); bench.labels = []; bench.wirePointer = null; bench.hiWire = null;
}
function benchLabels(focus, related) {
  if (!bench.layer) { bench.layer = el('div', {class:'bench-layer'}); $('.view').append(bench.layer); }
  const visible = bench.view && bench.wires.some(w=>w.mesh);
  // Keep names in the parts overview. Cable rows identify both ends in connected views.
  const items = visible ? [] : [...bench.items.values()].filter(it=>bench.view ? related.has(it.key) : it.explode || it.offboard);
  if (items.length!==bench.labels.length || items.some((it,i)=>bench.labels[i].it!==it)) {
    for (const l of bench.labels) l.n.remove();
    bench.labels=items.map(it=>{
      const n=el('div',{class:'bench-tag'+(focus.has(it.key)?' focus':''),text:it.name});
      bench.layer.append(n); return {it,n};
    });
  }
  if (!items.length) return;
  const r=vpEl.getBoundingClientRect(), vr=bench.layer.getBoundingClientRect(), placed=[];
  for (const {it,n} of bench.labels) {
    const q=it.obj.getWorldPosition(new THREE.Vector3()); q.z+=Math.max(.008,it.size[2]/2+.006); q.project(camera);
    const x=r.left-vr.left+(1+q.x)*r.width/2, y=r.top-vr.top+(1-q.y)*r.height/2-6;
    n.hidden=false;
    const w=n.offsetWidth,h=n.offsetHeight;
    const dy=[0,-1,-2,1].find(t=>!placed.some(p=>Math.abs(p.x-x)<(p.w+w)/2+2 && Math.abs(p.y-y-t*(h+2))<h+1));
    n.hidden=dy==null || Math.abs(q.z)>1;
    if (!n.hidden) { const top=y+dy*(h+2); placed.push({x,y:top,w}); n.style.transform='translate('+x+'px,'+top+'px)'; }
  }
}
/* ───────── pointing at things ───────── */
const benchRay = new THREE.Raycaster();
function benchPick(e) {
  const r = renderer.domElement.getBoundingClientRect();
  benchRay.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), camera);
  benchRay.params.Line.threshold = 0.002;
  const targets = [...bench.items.values()].filter(i => i.kind !== 'output' || (bench.view && bench.view.kind === 'wiring')).map(i => i.obj);
  const wires = bench.wires.filter(w => w.mesh).map(w => w.mesh);
  for (const h of benchRay.intersectObjects([...targets, ...wires], true)) {
    if (h.object.isLine || !h.object.visible || h.object.userData.benchHidden) continue;
    let parent=h.object.parent;
    while (parent && parent.visible) parent=parent.parent;
    if (parent) continue;
    if (h.object.userData.wire) return {wire:h.object.userData.wire,d:h.distance};
    for (const it of bench.items.values()) { let o = h.object; while (o && o !== it.obj) o = o.parent; if (o) return { key: it.key, d: h.distance }; }
  }
  // A thin cable can be less than a pixel wide. Pick the nearest projected
  // segment within six CSS pixels when the ray missed all solid objects.
  let best = null, distance = 36;
  for (const mesh of wires) {
    let prev;
    for (const point of mesh.geometry.parameters.path.getPoints(28)) {
      const q=mesh.localToWorld(point).project(camera);
      const p=new THREE.Vector2(r.left+(q.x+1)*r.width/2-e.clientX,r.top+(1-q.y)*r.height/2-e.clientY);
      if (prev && Math.abs(q.z)<1) {
        const v=p.clone().sub(prev), t=Math.max(0,Math.min(1,-prev.dot(v)/(v.lengthSq()||1)));
        const d=prev.addScaledVector(v,t).lengthSq();
        if (d<distance) { distance=d; best={wire:mesh.userData.wire}; }
      }
      prev=p;
    }
  }
  return best;
}
function benchPointerMove(e, orbiting) {
  if (orbiting) { benchHover(null); return false; }
  const h = benchPick(e); benchHover(h);
  bench.wirePointer = h?.wire ? {x:e.clientX,y:e.clientY} : null;
  const tip = $('#pickTip');
  if (h && !h.wire) {
    const r = $('.view').getBoundingClientRect(), it = bench.items.get(h.key);
    tip.textContent = it.name + (it.board ? ' · '+BOARD_KINDS[it.board.kind].label : '') + ' · click to open'; tip.hidden = !tip.textContent;
    tip.style.left = (e.clientX - r.left + 14) + 'px'; tip.style.top = (e.clientY - r.top + 12) + 'px';
  } else tip.hidden = true;
  vpEl.style.cursor = h ? 'pointer' : '';
  return false;
}
function benchHover(h) {
  bench.hoverKey = h?.key || null;
  if (!bench.hoverKey) $('#pickTip').hidden=true;
  const wire = h && h.wire || null;
  benchHiWire(wire);
}
function benchHiWire(id) {
  bench.wirePointer = null;
  if (bench.hiWire === id) return;
  bench.hiWire = id; bench.wiresDirty = true;
  document.querySelectorAll('[data-wire]').forEach(n => n.classList.toggle('hi', n.dataset.wire === id));
}
function benchClick(e) {
  const h = benchPick(e);
  let view = null;
  if (h && h.key) view = benchViewOf(h.key);
  else if (h && h.wire) return benchBoardView(bench.wires.find(w=>w.id===h.wire));
  if (typeof compFocus === 'function') compFocus(view, { from3d: true });
}
if (typeof vpEl !== 'undefined') vpEl.addEventListener('pointerleave',()=>{if(bench.on) benchHover(null);});
if (typeof vpEl !== 'undefined') for (const t of ['wheel', 'pointerdown', 'touchstart']) vpEl.addEventListener(t, () => { bench.zoom = null; }, { passive: true });   // (your own zoom wins)
window.addEventListener('keydown', e => {
  if (!bench.on || e.defaultPrevented || typingIn(e.target)) return;
  if (e.code === 'Escape' && !document.querySelector('dialog[open]')) { e.preventDefault(); if (bench.phys != null) { benchPhys(null); return; } if (bench.view && typeof compFocus === 'function') compFocus(null); }
});

/* ───────── the bar over the view ───────── */
document.querySelectorAll('#benchBar [data-bench-mode]').forEach(b => b.addEventListener('click', () => {
  if (typeof compFocus !== 'function') return;
  if (b.dataset.benchMode === 'wiring') compFocus({ kind: 'wiring' }); else compFocus(bench.view && bench.view.kind === 'wiring' ? null : bench.view);
}));
$('#benchDone')?.addEventListener('click', () => { bench.want = false; benchSync(); if (typeof renderComputers === 'function') renderComputers(true); });
$('#addElecGo')?.addEventListener('click', () => { $('#addPartDlg').close(); UI_PANELS.select('form'); archOpen(); typeLibraryOpen({ add: true, tab: 'sensors' }); });

/* ───────── placing a part: Airframe's handles, on the assembled design ───────── */
// Edit physical properties puts the exploded view back together and gives the part Edit's handles (arrows move along
// an axis, squares within a plane, rings turn it), with its fields in the list. Done, another row or Esc ends it.
function benchPhys(id) {
  const c = id != null ? compById(id) : null;
  if (!c || !bench.on) { benchPhysEnd(); if (typeof renderComputers === 'function') renderComputers(true); return; }
  bench.phys = c.id; edit.sel = c.id; edit.hover = null; edit.refocus = true; bench.dirty = true;
  bench.zoom = { to: Math.min(0.6, Math.max(0.3, cam.dist)), t0: performance.now() };
  if (typeof renderComputers === 'function') renderComputers(true);
  benchBarSync();
}
function benchPhysEnd() {
  if (bench.phys == null) return;
  if (edit.drag) endDrag();
  bench.phys = null; edit.sel = null; bench.dirty = true; benchBarSync();
}
