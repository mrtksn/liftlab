'use strict';
// Onboard cameras. Any rigid mass can carry a camera (c.camera): a video board, an FPV camera, a Pi camera. The Ground
// tab's Camera card shows what the selected drone's camera sees (over the 3D view, if it is put there: card-over.js), at the
// camera's own resolution and frame rate, from where the part is on the airframe (its joints and the drone's attitude included). The camera looks along the part's +X
// (forward), turned by its tilt (+ up, −90° straight down) and pan (+ left); the picture's top is the part's +Z.
// Several cameras: the card's switch button steps through them, as a two-camera video board's app does.
// The lens: a normal (rectilinear) one keeps straight lines straight, up to 170° across; a fisheye bends them, and
// sees as far as 240° across (a circle of picture with black around it past the lens's edge). Three fisheye
// projections, as lens makers specify them: equidistant (r = f·θ, most FPV and action cameras), equisolid
// (r = 2f·sin θ/2) and stereographic (r = 2f·tan θ/2, less squeezed at the edge). A fisheye picture is made from the
// six views round the camera, mapped through the lens.
// Not modelled: exposure, motion blur, compression and the video link's delay.

const CAMERA_DEFAULTS = Object.freeze({ fov: 90, w: 640, h: 360, fps: 25, tilt: 0, pan: 0, lens: 'rect' });
const CAMERA_LIMITS = { fov: [20, 170], w: [64, 1920], h: [48, 1440], fps: [1, 120], tilt: [-90, 90], pan: [-180, 180] };
const CAMERA_LENSES = { rect: 'Normal (rectilinear)', equidistant: 'Fisheye · equidistant', equisolid: 'Fisheye · equisolid', stereographic: 'Fisheye · stereographic' };
const CAMERA_FISHEYE_FOV = 240;
// The camera's settings, filled in and kept in range (a hand-edited design file may hold anything).
function cameraSpec(c) {
  const o = c && c.camera; if (!o || typeof o !== 'object') return null;
  const s = {}; for (const [k, [lo, hi]] of Object.entries(CAMERA_LIMITS)) s[k] = Number.isFinite(+o[k]) ? clamp(+o[k], lo, hi) : CAMERA_DEFAULTS[k];
  s.lens = CAMERA_LENSES[o.lens] ? o.lens : 'rect';
  if (s.lens !== 'rect' && Number.isFinite(+o.fov)) s.fov = clamp(+o.fov, CAMERA_LIMITS.fov[0], CAMERA_FISHEYE_FOV);
  s.w = Math.round(s.w); s.h = Math.round(s.h); return s;
}
const cameraParts = () => cfg.comps.filter(c => c.type === 'mass' && cameraSpec(c));

const onboard = { pick: null, pose: null, rt: null, rtKey: '', last: -Infinity, drawn: 0, quad: null, cam: null, el: null, hidden: [] };

// Where the chosen camera is and which way it looks, for the selected drone: called from fleetScene while that drone's
// state is the current one.
function onboardCamCapture() {
  const list = cameraParts(); onboard.list = list.map(c => ({ id: c.id, name: c.name }));
  let c = list.find(x => x.id === onboard.pick) || list[0];
  if (!c || (typeof onBoard === 'function' && !onBoard(c))) { onboard.pose = null; return; }
  onboard.pick = c.id;
  const s = cameraSpec(c), R = editMode ? [1, 0, 0, 0, 1, 0, 0, 0, 1] : qmat(S.q);
  const P = poseOf(c, editMode && typeof previewAngle === 'function' ? previewAngle : angleTrue);
  const Rc = m3m(m3m(R, m3m(P.R, massRot(c))), eulerR(0, -s.tilt, s.pan));
  onboard.pose = { id: c.id, name: c.name, s, p: add(S.p, m3v(R, P.p)), R: Rc, t: S.t, edit: editMode };
}

function onboardSetup() {
  if (onboard.quad) return;
  onboard.cam = new THREE.PerspectiveCamera(60, 16 / 9, 0.01, 400); onboard.cam.up.set(0, 0, 1);
  const qs = new THREE.Scene(), qc = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.MeshBasicMaterial({ depthTest: false, depthWrite: false }));
  qs.add(mesh); onboard.quad = { scene: qs, cam: qc, mesh };
}
// The card (gs-ui.js puts it among the Ground tab's instruments, a new one each time the tab is built)
function onboardCard() {
  const name = el('small', { class: 'gs-picture-name' }), cv = el('canvas', { role: 'img', 'aria-label': 'What the camera sees' }), shot = el('div', { class: 'gs-shot' }, cv);
  const next = UI.button({ class: 'btn sm', type: 'button', title: 'Next camera', 'aria-label': 'Next camera', text: '⇄',
    onclick: () => { const L = onboard.list || []; if (L.length < 2) return; const i = L.findIndex(x => x.id === onboard.pick); onboard.pick = L[(i + 1) % L.length].id; onboard.last = -Infinity; } });
  const box = el('section', { class: 'gs-instrument gs-picture', id: 'gsCamera' }, el('h3', { text: 'Camera' }), shot); box.firstChild.append(name, next);
  onboard.el = { box, name, next, shot, cv: overWatch(cv), pic: null }; onboard.last = -Infinity; return box;
}

// A fisheye picture: the cube of views round the camera, then a pass that turns each pixel into the direction the lens
// sends it (camera axes: x right, y up, looking along −z) and reads the cube there.
const FISHEYE_LENS = { equidistant: 0, equisolid: 1, stereographic: 2 };
function onboardFisheye(s) {
  const face = Math.min(1024, Math.max(256, 2 ** Math.ceil(Math.log2(Math.max(s.w, s.h) * 0.75))));
  if (!onboard.cube || onboard.cubeSize !== face) {
    if (onboard.cube) onboard.cube.rt.dispose();
    const rt = new THREE.WebGLCubeRenderTarget(face, { generateMipmaps: false, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter });
    onboard.cube = { rt, cam: new THREE.CubeCamera(0.01, 400, rt) }; onboard.cubeSize = face;
  }
  if (!onboard.fish) {
    const mat = new THREE.ShaderMaterial({ depthTest: false, depthWrite: false,
      uniforms: { tCube: { value: null }, basis: { value: new THREE.Matrix3() }, halfFov: { value: 1 }, aspect: { value: 1 }, lens: { value: 0 } },
      vertexShader: 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
      fragmentShader: [
        'uniform samplerCube tCube; uniform mat3 basis; uniform float halfFov; uniform float aspect; uniform int lens; varying vec2 vUv;',
        'void main(){',
        '  vec2 p = vec2(vUv.x * 2.0 - 1.0, (vUv.y * 2.0 - 1.0) / aspect); float r = length(p), th;',   // r = 1 at the picture's left and right edges
        '  if (lens == 0) th = r * halfFov;',
        '  else if (lens == 1) { float f = 0.5 / sin(halfFov * 0.5), q = r / (2.0 * f); if (q > 1.0) { gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0); return; } th = 2.0 * asin(q); }',
        '  else { float f = 0.5 / tan(halfFov * 0.5); th = 2.0 * atan(r / (2.0 * f)); }',
        '  if (th > ' + (CAMERA_FISHEYE_FOV / 2 * Math.PI / 180).toFixed(4) + ') { gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0); return; }',   // past the lens
        '  float ph = atan(p.y, p.x); vec3 d = vec3(sin(th) * cos(ph), sin(th) * sin(ph), -cos(th));',
        '  gl_FragColor = textureCube(tCube, basis * d);',
        '}'].join('\n') });
    const sc = new THREE.Scene(); sc.add(new THREE.Mesh(new THREE.PlaneGeometry(2, 2), mat));
    onboard.fish = { scene: sc, mat };
  }
  return onboard.fish;
}

// The world as it is, while a camera takes its picture: without the drawing aids (force arrows, markers, trails, rings, the
// grid, the outlines), and what is see-through because it stands between you and the drone (view3d.js updateCity) solid again.
// (Without daylight the grid is all the ground the picture beside the view has: it stays there. noGrid: not even then)
function onboardHideAids(hide, noGrid = day.live) {
  if (!hide) { for (const [o, k, was] of onboard.hidden.reverse()) o[k] = was; onboard.hidden.length = 0; return; }
  const put = (o, k, v) => { if (o[k] !== v) { onboard.hidden.push([o, k, o[k]]); o[k] = v; } }, off = o => { if (o && o.visible) put(o, 'visible', false); };
  if (noGrid) { off(grid); off(day.plainGrid); for (const B of bldg) off(B.e); }
  for (const B of bldg) if (B.faded) put(B.m, 'material', mats.bldg);
  if (typeof worldObjects !== 'undefined') for (const o of worldObjects.list) if (o.faded) o.g?.traverse(m => { if (m.isMesh && m.userData.mat0) put(m, 'material', m.userData.mat0); });
  off(worldFx); off(cogDot); off(modelRing); for (const o of scene.children) if (o.userData.aid) off(o);
  if (typeof worldObjG !== 'undefined') worldObjG.traverse(o => { if (o.isLine) off(o); });   // (a walk's path in a surveyed room: no thing)
  if (typeof opticsPreview !== 'undefined') off(opticsPreview.group);
  drone.traverse(o => { if (o !== drone && (o.type === 'ArrowHelper' || o.isLine || o.userData.noPick)) off(o); });
}

// The card's name, shape and switch button
function onboardSays(P, aspect, about) {
  const E = onboard.el, n = (onboard.list || []).length, r = aspect.toFixed(4);
  setText(E.name, P.name + (n > 1 ? ` ${onboard.list.findIndex(x => x.id === P.id) + 1}/${n}` : '')); E.next.hidden = n < 2; if (E.shot.title !== about) E.shot.title = about;
  if (E.box.dataset.ratio !== r) { E.box.dataset.ratio = r; E.shot.style.aspectRatio = r; }
}
// The connected drone's camera that streams (camera-source.js): what it really sees
function onboardStream(P) {
  const E = onboard.el, c = droneOn() && !TELEMETRY.source?.log && cameraParts().find(c => c.id === P.id), url = c && cameraFrom(c) === 'http' && c.camera.url;
  if (!url) { if (E.pic) E.pic.hidden = true; return false; }
  if (!E.pic) E.shot.append(E.pic = el('img', { alt: 'What it sees now' }));
  const v = streamLook(url, Math.min(P.s.fps, 12)), a = v.about?.size; onboardSays(P, a ? a[0] / a[1] : P.s.w / P.s.h, `${P.name}: ${url} · ${streamSays(v)}`);
  if (v.img && E.pic.src !== v.img.src) E.pic.src = v.img.src; E.pic.hidden = false; E.pic.style.opacity = v.says ? 0.35 : 1; return true;
}

// Each frame, before the view itself is drawn: the picture is made on the view's canvas, taken from there, and drawn over
function onboardCamRender() {
  const P = onboard.pose, E = onboard.el;
  if (!P || !E || !overSeen(E.cv) || !fleet.selected || (typeof bench !== 'undefined' && bench.on)) return;   // (the Computers bench has the drone apart: the picture waits)
  onboardSetup();
  if (onboardStream(P)) return;
  const s = P.s, aspect = s.w / s.h, key = s.w + 'x' + s.h;
  if (!onboard.rt || onboard.rtKey !== key) {
    if (onboard.rt) onboard.rt.dispose();
    onboard.rt = new THREE.WebGLRenderTarget(s.w, s.h, { minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter });
    onboard.rtKey = key; onboard.quad.mesh.material.map = onboard.rt.texture; onboard.quad.mesh.material.needsUpdate = true; onboard.last = -Infinity;
  }
  // A new frame when the camera's frame interval has passed in simulated time (or the world restarted, or it's
  // being edited): a slow camera's picture steps, as it does on a real video link. While the time stands still, the map may
  // still change: a new one twice a second.
  const now = performance.now(), idle = P.t === onboard.last && now - onboard.drawn > 500; let fresh = false;
  if (P.edit || idle || P.t < onboard.last || P.t - onboard.last >= 1 / s.fps - 1e-9 || onboard.lastId !== P.id) {
    const cam = onboard.cam, R = P.R, col = j => new THREE.Vector3(R[j], R[3 + j], R[6 + j]);
    const back = col(0).negate(), up = col(2), right = col(1).negate();   // (camera axes: x right, y up, looking along −z)
    cam.position.set(...P.p); cam.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(right, up, back));
    cam.aspect = aspect; cam.fov = 2 * Math.atan(Math.tan(Math.min(s.fov, 170) * D2R / 2) / aspect) / D2R; cam.updateProjectionMatrix(); cam.updateMatrixWorld();
    onboardHideAids(true);
    try {
      if (s.lens === 'rect') { renderer.setRenderTarget(onboard.rt); renderer.clear(); renderer.render(scene, cam); }
      else {   // a fisheye: the six views round it, then through the lens
        const F = onboardFisheye(s); onboard.cube.cam.position.set(...P.p); onboard.cube.cam.update(renderer, scene);
        const u = F.mat.uniforms; u.tCube.value = onboard.cube.rt.texture; u.basis.value.setFromMatrix4(new THREE.Matrix4().makeBasis(right, up, back));
        u.halfFov.value = s.fov * D2R / 2; u.aspect.value = aspect; u.lens.value = FISHEYE_LENS[s.lens];
        renderer.setRenderTarget(onboard.rt); renderer.clear(); renderer.render(F.scene, onboard.quad.cam);
      }
    } finally { renderer.setRenderTarget(null); onboardHideAids(false); }
    onboard.last = P.t; onboard.lastId = P.id; onboard.drawn = now; fresh = true;
  }
  onboardSays(P, aspect, `${P.name}: ${s.w}×${s.h} at ${s.fps} fps, ${Math.round(s.fov)}° across, ${CAMERA_LENSES[s.lens].toLowerCase()} lens`);
  // as big as the card shows it, or as the camera's own, whichever is less
  const gl = renderer.domElement, dpr = renderer.getPixelRatio(), k = Math.min(1, gl.width / s.w, gl.height / s.h, E.cv.clientWidth * dpr / s.w), w = Math.round(s.w * k), h = Math.round(s.h * k); if (!w || !h) return;
  if (E.cv.width !== w || E.cv.height !== h) { E.cv.width = w; E.cv.height = h; fresh = true; } if (!fresh) return;
  const auto = renderer.autoClear, W = gl.width / dpr, H = gl.height / dpr, x = (w + 0.01) / dpr, y = (h + 0.01) / dpr;
  renderer.setScissorTest(true); renderer.setViewport(0, 0, x, y); renderer.setScissor(0, 0, x, y);
  renderer.autoClear = false; renderer.render(onboard.quad.scene, onboard.quad.cam); renderer.autoClear = auto;
  renderer.setScissorTest(false); renderer.setViewport(0, 0, W, H);
  E.cv.getContext('2d', { alpha: false }).drawImage(gl, 0, gl.height - h, w, h, 0, 0, w, h);
}
