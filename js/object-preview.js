'use strict';
// The 3D pictures in the Object library: a card's (object-library.js) and the settings' (object-settings.js); and the
// Drone gallery's (drone-gallery.js).
//
// One renderer of their own draws them all, one after the other, and each picture is copied to its own canvas: a page
// may hold only a few WebGL contexts, and a library any number of objects. It is made when the library opens and goes,
// with everything it holds, when it closes. Nothing here touches the simulator's scene: a model is read again from its
// file and drawn with the materials below, so the drone's floor camera and the daylight (daylight.js) never see it.

const OBJECT_VIEW = { fov: 32, az: -0.9, el: 0.42, near: 0.12, far: 5, margin: 1.04 };   // (near and far: how close and far zooming goes, 1 = all of it in view)
const objectGl = { renderer: null, stages: new Set(), raf: 0, mats: null };

const objectTone = name => new THREE.Color(tok(name));   // the theme's own, whatever the sky over the map
const OBJECT_TONES = { plain: '--day-bldg-3', fade: '--day-bldg-3', drone: '--frame', prop: '--thrust', nose: '--ax-x', solid: '--mark', wire: '--mark', box: '--mark', cog: '--grav', point: '--mark',
  near: '--ink', nearEdge: '--muted', axisX: '--ax-x', axisY: '--ax-y',
  ownFrame: '--frame', ownProp: '--thrust', ownMass: '--mass', ownSensor: '--sensor', ownCable: '--cable', ownCargo: '--cargo', ownWing: '--wing' };
function objectMats() {
  if (objectGl.mats) return objectGl.mats;
  const see = { transparent: true, depthWrite: false }, top = { depthTest: false, transparent: true };
  const m = objectGl.mats = {
    plain: new THREE.MeshStandardMaterial({ roughness: 0.85, metalness: 0.05 }),
    fade: new THREE.MeshStandardMaterial({ roughness: 0.95, opacity: 0.14, ...see }),
    drone: new THREE.MeshStandardMaterial({ roughness: 0.7, metalness: 0.1, transparent: true, opacity: 0.3 }),   // (seen through: what goes inside it shows)
    prop: new THREE.MeshBasicMaterial({ opacity: 0.1, side: THREE.DoubleSide, ...see }),
    nose: new THREE.MeshBasicMaterial({ side: THREE.DoubleSide }),
    solid: new THREE.MeshBasicMaterial({ opacity: 0.22, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -2, ...see }),
    wire: new THREE.LineBasicMaterial({ opacity: 0.6, ...see }),
    box: new THREE.LineBasicMaterial(top), cog: new THREE.MeshBasicMaterial(top), point: new THREE.MeshBasicMaterial(top),
    near: new THREE.MeshBasicMaterial({ opacity: 0.07, ...see }),
    nearEdge: new THREE.LineBasicMaterial({ opacity: 0.4, ...see }),
    axisX: new THREE.LineBasicMaterial(), axisY: new THREE.LineBasicMaterial(),
    ownFrame: new THREE.MeshStandardMaterial({ roughness: 0.6, metalness: 0.2 }), ownProp: new THREE.MeshBasicMaterial({ opacity: 0.25, side: THREE.DoubleSide, ...see }),   // (as in the view: view3d.js buildMaterials)
    ownMass: new THREE.MeshStandardMaterial({ roughness: 0.7 }), ownSensor: new THREE.MeshStandardMaterial({ roughness: 0.5 }), ownCable: new THREE.MeshStandardMaterial({ roughness: 0.5 }),
    ownCargo: new THREE.MeshStandardMaterial({ roughness: 0.8 }), ownWing: new THREE.MeshStandardMaterial({ roughness: 0.5, metalness: 0.1 }),
  };
  objectTones(); return m;
}
function objectTones() { for (const [k, name] of Object.entries(OBJECT_TONES)) objectGl.mats?.[k].color.copy(objectTone(name)); }
// The theme changed (ui.js): the pictures' background is the page's own, their colours are set again.
function objectPreviewTheme() { objectTones(); for (const s of objectGl.stages) { s.onTheme?.(); s.draw(); } }

function objectGlOpen() {
  if (objectGl.renderer) return true;
  try { objectGl.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true }); } catch (_) { return false; }
  objectGl.renderer.setClearColor(0x000000, 0);
  objectGl.renderer.domElement.addEventListener('webglcontextrestored', () => { for (const s of objectGl.stages) s.draw(); });
  return true;
}
function objectGlClose() {
  cancelAnimationFrame(objectGl.raf); objectGl.raf = 0;
  for (const s of [...objectGl.stages]) s.remove();
  const r = objectGl.renderer; objectGl.renderer = null; objectGl.mats = null;
  if (r) { r.dispose(); r.forceContextLoss(); }   // (all it held goes with its context)
}
function objectGlAsk() {
  if (!objectGl.raf) objectGl.raf = requestAnimationFrame(() => {
    objectGl.raf = 0;
    for (const s of objectGl.stages) if (s.dirty && s.shown && !s.hold) s.render();
  });
}

/* ───────── a model for the pictures ───────── */
// Read from its file, apart from the one the map or a drone draws: { model, base, size }. base holds it stood up with
// the middle of its bounding box at the origin, in file units.
async function objectModelRead(rec, up) {
  if (!rec) throw new Error('Its model file is not in this browser');
  const model = await parseModel(rec), m = objectMats();
  model.traverse(o => { if (o.material === worldObjMats.plain) o.material = m.plain; else if (o.material === worldObjMats.fade) o.material = m.fade; });
  return objectModelStand({ model }, up);
}
function objectModelStand(read, up) {   // (again with the other way up: the same model)
  read.model.parent?.remove(read.model);
  const { base, size } = standModel(read.model, up);
  base.children[0].position.z -= size[2] / 2;
  return Object.assign(read, { base, size, up });
}
const objectFileRead = async id => worldObjects.files.get(id) || await worldFileGet(id);
function objectModelFree(read) {
  const own = new Set(Object.values(objectGl.mats || {}));
  read?.model.traverse(o => {
    o.geometry?.dispose();
    for (const mat of [].concat(o.material || [])) if (!own.has(mat)) {
      for (const v of Object.values(mat)) if (v?.isTexture) { v.dispose(); v.image?.close?.(); }
      mat.dispose();
    }
  });
}

/* ───────── a picture you can turn ───────── */
// o: { label, page: it sits on a page that scrolls (the wheel and a finger up or down scroll it; a pinch zooms), onTap(event) }
class ObjectStage {
  constructor(o) {
    this.o = o; this.az = OBJECT_VIEW.az; this.el = OBJECT_VIEW.el; this.zoom = 1;
    this.center = new THREE.Vector3(); this.pan = new THREE.Vector3(); this.radius = 1;
    this.shown = true; this.hold = false; this.dirty = false;   // (shown: in sight; hold: its model is away, so the last picture stays)
    this.ptrs = new Map();
    this.canvas = el('canvas', { class: 'object-stage__canvas', tabindex: '0', role: 'img', 'aria-label': o.label });
    this.note = el('p', { class: 'object-stage__note hint' });
    this.node = el('div', { class: 'object-stage' + (o.page ? ' object-stage--page' : '') }, this.canvas, this.note);
    this.scene = new THREE.Scene(); this.camera = new THREE.PerspectiveCamera(OBJECT_VIEW.fov, 1, 0.01, 100); this.camera.up.set(0, 0, 1);
    const sky = new THREE.HemisphereLight(0xffffff, 0x8a8a8a, 0.62), key = new THREE.DirectionalLight(0xffffff, 0.5);
    sky.position.set(0, 0, 1); key.position.set(-0.7, 0.5, 1); this.camera.add(key, key.target);   // (the light comes over your shoulder, so a side turned to you is lit)
    this.root = new THREE.Group(); this.scene.add(sky, this.camera, this.root);
    this.listen(); this.size = new ResizeObserver(() => this.draw()); this.size.observe(this.canvas);
    objectGl.stages.add(this);
  }
  say(text) { this.note.textContent = text || ''; }
  draw() { this.dirty = true; objectGlAsk(); }
  frame(center, radius) { this.center.copy(center); this.radius = Math.max(radius, 1e-6); this.draw(); }
  fit() { this.zoom = 1; this.pan.set(0, 0, 0); this.draw(); }
  look(az, elev) { this.az = az; this.el = elev; this.fit(); }
  turn(dx, dy) { this.az -= dx * 0.008; this.el = clamp(this.el + dy * 0.006, -EL_MAX, EL_MAX); this.draw(); }
  zoomBy(k) { this.zoom = clamp(this.zoom * k, OBJECT_VIEW.near, OBJECT_VIEW.far); this.draw(); }
  dist() {   // the sphere round it fills the narrower side
    const v = OBJECT_VIEW.fov * D2R / 2, half = Math.min(v, Math.atan(Math.tan(v) * this.camera.aspect));
    return this.radius / Math.sin(half) * OBJECT_VIEW.margin * this.zoom;
  }
  slide(dx, dy) {
    const k = 2 * this.dist() * Math.tan(OBJECT_VIEW.fov * D2R / 2) / Math.max(1, this.canvas.clientHeight), e = this.camera.matrixWorld;
    this.pan.addScaledVector(new THREE.Vector3().setFromMatrixColumn(e, 0), -dx * k).addScaledVector(new THREE.Vector3().setFromMatrixColumn(e, 1), dy * k);
    this.draw();
  }
  aim() {
    const d = this.dist(), c = Math.cos(this.el), at = this.center.clone().add(this.pan);
    this.camera.position.set(at.x + d * c * Math.cos(this.az), at.y + d * c * Math.sin(this.az), at.z + d * Math.sin(this.el));
    this.camera.near = d * 0.02; this.camera.far = d + this.radius * 40; this.camera.updateProjectionMatrix(); this.camera.lookAt(at); this.camera.updateMatrixWorld(true);
  }
  render() {
    const r = objectGl.renderer, cv = this.canvas, k = Math.min(devicePixelRatio || 1, 2), w = Math.round(cv.clientWidth * k), h = Math.round(cv.clientHeight * k);
    if (!r || !w || !h) return;
    this.dirty = false;
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
    const gl = r.domElement; if (gl.width < w || gl.height < h) r.setSize(Math.max(gl.width, w), Math.max(gl.height, h), false);
    this.camera.aspect = w / h; this.before?.(); this.aim();
    r.setViewport(0, 0, w, h); r.setScissor(0, 0, w, h); r.setScissorTest(true); r.clear(); r.render(this.scene, this.camera);
    const g = cv.getContext('2d'); g.clearRect(0, 0, w, h); g.drawImage(gl, 0, gl.height - h, w, h, 0, 0, w, h);
  }
  ray(e) {
    const r = this.canvas.getBoundingClientRect(), ray = new THREE.Raycaster();
    this.aim(); this.scene.updateMatrixWorld(true);
    ray.setFromCamera(new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2), this.camera); return ray;
  }
  listen() {
    const cv = this.canvas, P = this.ptrs, page = this.o.page; let far = 0, moved = 0;
    const gap = () => { const [a, b] = [...P.values()]; return Math.hypot(a.x - b.x, a.y - b.y); };
    cv.addEventListener('pointerdown', e => {
      if (e.button > (page ? 0 : 2)) return;
      if (!P.size) moved = 0; else moved = Infinity;
      P.set(e.pointerId, { x: e.clientX, y: e.clientY, slide: !page && (e.button > 0 || e.ctrlKey || e.metaKey || e.shiftKey) });
      try { cv.setPointerCapture(e.pointerId); } catch (_) {}
      if (P.size === 2) far = gap();
    });
    cv.addEventListener('pointermove', e => {
      const p = P.get(e.pointerId); if (!p) return;
      const dx = e.clientX - p.x, dy = e.clientY - p.y; moved += Math.hypot(dx, dy); p.x = e.clientX; p.y = e.clientY;
      if (P.size === 2) { const d = gap(); if (far > 0 && d > 0) this.zoomBy(far / d); far = d; if (!page) this.slide(dx / 2, dy / 2); return; }
      if (moved < 4) return;
      if (p.slide) this.slide(dx, dy); else this.turn(dx, dy);
    });
    const up = e => { if (!P.delete(e.pointerId)) return; if (e.type === 'pointerup' && !P.size && moved < 4 && e.button === 0) this.o.onTap?.(e); };
    cv.addEventListener('pointerup', up); cv.addEventListener('pointercancel', up); cv.addEventListener('lostpointercapture', up);
    cv.addEventListener('contextmenu', e => { if (!page) e.preventDefault(); });
    cv.addEventListener('wheel', e => {   // (a pinch on a trackpad is a wheel with Ctrl)
      if (page && !e.ctrlKey) return;
      e.preventDefault(); this.zoomBy(Math.exp(e.deltaY * (e.ctrlKey ? 0.01 : 0.0015)));
    }, { passive: false });
    if (!page) cv.addEventListener('dblclick', () => this.fit());
    cv.addEventListener('keydown', e => {
      if (e.metaKey || e.altKey || e.ctrlKey) return;
      const by = { ArrowLeft: [-14, 0], ArrowRight: [14, 0], ArrowUp: [0, 14], ArrowDown: [0, -14] }[e.key];
      if (by) this.turn(...by); else if (e.key === '+' || e.key === '=') this.zoomBy(1 / 1.15); else if (e.key === '-') this.zoomBy(1.15);
      else if (e.key === '0') this.fit(); else if (e.key === 'Enter' && this.o.onTap && page) this.o.onTap(e); else return;
      e.preventDefault(); e.stopPropagation();   // (not a flight key while a picture has the keyboard)
    });
  }
  remove() { this.size.disconnect(); objectGl.stages.delete(this); this.onRemove?.(); }
}

/* ───────── what stands round it in the settings ───────── */
// The airframe at rest in its body axes: in one quiet colour, without the part being edited (except), or in the view's
// colours (own: the Drone gallery, drone-gallery.js). Its own copy: the drone in the view may be flying.
const OBJECT_OWN = { prop: 'ownProp', mass: 'ownMass', servo: 'ownMass', sensor: 'ownSensor', payload: 'ownCable', cargo: 'ownCargo', wing: 'ownWing' };   // (a part's material in the view → its one here; the rest are the frame's)
function objectDroneFigure(except = null, own = false) {
  const m = objectMats(), g = new THREE.Group(), comps = cfg.comps.filter(c => c.id !== except), frame = own ? m.ownFrame : m.drone;
  const paint = new Map(own ? Object.entries(OBJECT_OWN).map(([k, to]) => [mats[k], m[to]]) : [[mats.prop, m.prop]]);
  const tone = o => { o.traverse(x => { if (x.isMesh) x.material = paint.get(x.material) || (own && [...madeMats.values()].includes(x.material) ? x.material : frame); }); return o; };   // (what a part is made of keeps its colour)
  const low = c => add(c.pos, [0, 0, -c.length]);   // (where a load hangs on its cable)
  const plain = comps.filter(c => !c.model).map(c => !own ? c : c.type === 'hang' ? { ...c, pos: low(c) } : c.cargo ? c : { ...c, origin: 0 });   // (looseGroup takes what has no origin for cargo)
  const hub = frameDims(), hubMat = own ? madeMat(cfg.frame, frame) : frame, body = new THREE.Mesh(frameWing() ? airfoilGeo(...hub) : new THREE.BoxGeometry(...hub), own && frameWing() ? m.ownWing : hubMat);
  body.setRotationFromMatrix(m4of(frameRot())); g.add(body, tone(looseGroup({ parts: plain })));
  const put = (c, o) => { const part = new THREE.Group(); part.position.set(...c.pos); part.setRotationFromMatrix(m4of(massRot(c))); part.add(o); g.add(part); g.userData.draw?.(); };
  for (const c of comps) {
    const arm = beamVisual(partMountOrigin(c), c.pos, armMade(c), 0.007, hubMat); if (arm) g.add(own ? arm : tone(arm));
    const cable = own && c.type === 'hang' && rod(c.pos, low(c), 0.002, m.ownCable); if (cable) g.add(cable);
    if (c.model) partModelBase(c).then(base => {   // (an imported part: its shape in the same colour, or as it is)
      if (!g.parent) return;
      const copy = partCloneModel(base); copy.scale.setScalar(c.model.scale);
      copy.traverse(x => { if (x.isMesh) x.material = own ? objectOwnMat(x.material) : m.drone; }); put(c, copy);
    }).catch(() => { if (own && g.parent) put(c, new THREE.Mesh(new THREE.BoxGeometry(...c.size), m.ownMass)); });   // (its file is gone: its size)
  }
  const nose = rod([hub[0] / 2, 0, 0], [hub[0] / 2 + 0.045, 0, 0], 0.006, m.nose); if (nose) g.add(g.userData.nose = nose);   // (the front, red as in the view)
  return g;
}
// An imported model's material for a picture: a copy, so the view's daylight on the model there stays out of it.
function objectOwnMat(mat) {
  if (Array.isArray(mat)) return mat.map(objectOwnMat);
  const m = objectMats(); return mat === worldObjMats.plain ? m.plain : mat === worldObjMats.fade ? m.fade : mat.clone();
}
// The solids of the map round a place, seen through, and the ground's grid: { group, step } (step: the grid's squares, in metres).
const OBJECT_NEAR_BOXES = 400, OBJECT_NEAR_EDGES = 4000;   // (the most boxes drawn; the most triangles an object has its edges drawn for)
function objectSurroundings(at, reach) {
  const m = objectMats(), g = new THREE.Group(), shapes = [], placed = new Set(), lines = [];
  for (const b of terrainNear(at, reach)) if (b.obj == null) shapes.push(b); else placed.add(worldObj(b.obj));
  for (const o of placed) {   // your own objects: as they are, not as the many boxes they may be filled with
    if (!o) continue;
    if (!o.triangles?.length || o.animation) { shapes.push(worldObjBounds(o)); continue; }
    const geo = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(o.triangles, 3)), copy = new THREE.Mesh(geo, m.near); copy.position.set(...o.pos); g.add(copy);
    if (o.triangles.length < OBJECT_NEAR_EDGES * 9) { const edge = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 30), m.nearEdge); edge.position.copy(copy.position); g.add(edge); }
  }
  const mid = b => Math.hypot((b.lo[0] + b.hi[0]) / 2 - at[0], (b.lo[1] + b.hi[1]) / 2 - at[1]);
  if (shapes.length > OBJECT_NEAR_BOXES) { shapes.sort((a, b) => mid(a) - mid(b)); shapes.length = OBJECT_NEAR_BOXES; }
  if (shapes.length) {
    const fill = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), m.near, shapes.length), M = new THREE.Matrix4(), q = new THREE.Quaternion();
    shapes.forEach((b, i) => {
      const c = b.lo.map((v, k) => (v + b.hi[k]) / 2), s = b.lo.map((v, k) => Math.max(1e-4, b.hi[k] - v)), p = n => [0, 1, 2].map(k => n >> k & 1 ? b.hi[k] : b.lo[k]);
      M.compose(new THREE.Vector3(...c), q, new THREE.Vector3(...s)); fill.setMatrixAt(i, M);
      for (const [n, o] of [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]]) lines.push(...p(n), ...p(o));
    });
    fill.frustumCulled = false; g.add(fill);
    g.add(new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(lines, 3)), m.nearEdge));
  }
  const raw = reach / 6, ten = 10 ** Math.floor(Math.log10(raw)), step = [1, 2, 5, 10].map(k => k * ten).find(s => s >= raw), cells = 2 * Math.ceil(reach / step);
  const grid = new THREE.GridHelper(cells * step, cells, objectTone('--grid-strong'), objectTone('--grid-strong')); grid.rotation.x = Math.PI / 2;
  grid.position.set(Math.round(at[0] / step) * step, Math.round(at[1] / step) * step, 0); g.add(grid);
  return { group: g, step };
}
function objectFigureFree(g) {   // (its materials are the shared ones, but the grid's)
  if (!g) return;
  g.parent?.remove(g); g.traverse(o => { o.geometry?.dispose(); if (o.type === 'GridHelper') o.material.dispose(); });
}
