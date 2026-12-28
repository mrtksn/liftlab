'use strict';
// Go to: a spot picked in the 3D view, and the simulated drone finds its way there (fly-to.js goTo). While it is on, the
// pointer shows the spot, how high the drone will be over it and the way it would take; a click sends it. The way it is
// flying is drawn too, whoever sent it.
const go = { on: false, spot: null, way: null, said: '', next: 0, at: null, run: null, lines: null };
const goGone = () => live.on ? '' : droneOn() ? 'only the simulated drone flies to a spot' : flyToFits(brt.rt) ? '' : 'the program has no position hold with sticks';
function goSet(on) {
  go.on = !!on && !goGone(); go.spot = go.way = go.at = null; go.said = ''; vpEl.classList.toggle('going', go.on);
  if (!go.on) fleetClearHover();
  vbSync();
}
// What the pointer is on, as it is drawn: the ground, the map's objects, a city's buildings. { p, n }, or null
const goNormal = new THREE.Matrix3();
function goHit(e) {
  const ray = rayFrom(e), o = ray.origin.toArray(), d = ray.direction.toArray(), seen = m => { for (; m; m = m.parent) if (!m.visible) return false; return true; };
  let best = d[2] < -1e-6 ? { t: -o[2] / d[2], n: [0, 0, 1] } : null;
  const hits = raycaster.intersectObject(worldObjG, true); raycaster.intersectObjects(bldg.map(b => b.m), false, hits);
  const h = hits.filter(h => h.object.isMesh && h.face && seen(h.object)).sort((a, b) => a.distance - b.distance)[0];
  if (h && (!best || h.distance < best.t)) { const n = h.face.normal.clone().applyMatrix3(goNormal.getNormalMatrix(h.object.matrixWorld)).normalize().toArray(); best = { t: h.distance, n: dot(n, d) > 0 ? scl(n, -1) : n }; }
  return best && best.t < 200 ? { p: add(o, scl(d, best.t)), n: best.n } : null;
}
// How high it flies: as it does now; standing, about where its take-off brings it
const goHeight = low => flyToLost() === '' ? S.p[2] : spawnAt[2] + Math.max(low, 0.8);
// Where the drone's middle goes for that: over a floor or a table as high as it flies now (or as high as it has to), in
// front of a wall, under a ceiling
function goSpot(e) {
  const hit = goHit(e); if (!hit) return null;
  const { p, n } = hit, R = brt.rt, band = flyBand(R), clear = routeRadius() + ROUTE_MAP.ways[0].allow, low = Math.max(clear, band.low);
  const z = n[2] > 0.5 ? clamp(goHeight(low), p[2] + low, Math.max(p[2] + low, p[2] + band.high)) : p[2] + n[2] * clear;
  if (n[2] > 0.5) return [p[0], p[1], z];
  const at = [p[0] + n[0] * clear, p[1] + n[1] * clear], floor = surfaceBelow([...at, p[2] + 0.1]); return [...at, clamp(z, floor + low, Math.max(floor + low, floor + band.high))];
}
const goLong = (from, points) => points.reduce(([L, a], p) => [L + nrm(sub(p, a)), p], [0, from])[0];
// The way it would take to a spot: { points, short, text }
function goLook(spot) {
  if (liveGoes()) return { points: [spot], short: 0, text: `Go here · ${goLong(S.p, [spot]).toFixed(1)} m${liveGoNote()}` };   // (the drone finds the way itself: live-map.js)
  const stands = flyToLost() !== '', from = stands ? [S.p[0], S.p[1], goHeight(Math.max(routeRadius() + ROUTE_MAP.ways[0].allow, flyBand(brt.rt).low))] : S.p;
  const w = S.crashed ? 'It has crashed: Reset starts it again.' : flyWay(from, spot); if (typeof w === 'string') return { points: [], short: 0, text: w };
  const points = [...(stands ? [from] : []), ...(w ? w.points : [spot])], short = w ? w.aside : 0, far = goLong(S.p, points).toFixed(1) + ' m';
  return { points, short, text: `${short > 0.3 ? `As near as it fits, ${short.toFixed(1)} m short` : stands ? 'Take off and go here' : 'Go here'} · ${far}` };
}
function goClick(e) {
  if (!go.on || goGone()) return false;
  const spot = goSpot(e); if (!spot) return true;
  const why = userAction('goto', spot.map(v => +v.toFixed(3)));
  if (why) pressNote('Go to', why, 'warn'); else if (!running) vbSimOn();
  go.at = null; go.next = 0; return true;
}
// Drawn as rods with dots at the turns, a ring where it ends and a thin line from there down to the floor; seen through the
// furniture, as thick on the screen from anywhere
function goDraw(name, from, points, live) {
  const V = go.lines ||= {}, G = V[name] ||= (() => {
    const mat = new THREE.MeshBasicMaterial({ transparent: true, opacity: live ? 0.95 : 0.5, depthTest: false, depthWrite: false }), make = geo => { const m = new THREE.InstancedMesh(geo, mat, 64); m.renderOrder = 23; m.frustumCulled = false; m.userData.noPick = true; m.raycast = () => {}; return m; };
    const g = new THREE.Group(); g.add(make(new THREE.CylinderGeometry(1, 1, 1, 8).rotateX(Math.PI / 2)), make(new THREE.SphereGeometry(1, 12, 8)), new THREE.Mesh(new THREE.TorusGeometry(1, 0.08, 6, 40), mat)); g.children[2].renderOrder = 23; g.children[2].raycast = () => {}; g.userData.aid = true; scene.add(g); return g;
  })();
  G.visible = !!points?.length; if (!G.visible) return;
  const [rods, dots, ring] = G.children, all = [from, ...points].slice(0, 62), M = new THREE.Matrix4(), q = new THREE.Quaternion(), z = new THREE.Vector3(0, 0, 1); rods.material.color.copy(colorOf('--mark'));
  const thick = p => clamp((camera.isOrthographicCamera ? cam.dist : camera.position.distanceTo(new THREE.Vector3(...p))) * 0.0014, 0.002, 0.2) * (live ? 1.25 : 1);
  const end = all.at(-1), turns = all.length; all.push([end[0], end[1], surfaceBelow(end)]); rods.count = turns; dots.count = turns - 1;
  for (let i = 1; i <= turns; i++) {
    const a = all[i - 1], d = sub(all[i], a), L = nrm(d), r = thick(all[i]) * (i === turns ? 0.5 : 1); q.setFromUnitVectors(z, new THREE.Vector3(...(L > 1e-6 ? scl(d, 1 / L) : [0, 0, 1])));
    rods.setMatrixAt(i - 1, M.compose(new THREE.Vector3(...add(a, scl(d, 0.5))), q, new THREE.Vector3(r, r, Math.max(L, 1e-6))));
    if (i !== turns - 1) dots.setMatrixAt(i === turns ? turns - 2 : i - 1, M.compose(new THREE.Vector3(...all[i]), q, new THREE.Vector3(2.4 * r, 2.4 * r, 2.4 * r)));
  }
  rods.instanceMatrix.needsUpdate = dots.instanceMatrix.needsUpdate = true;
  ring.position.set(...end); ring.scale.setScalar(Math.max(0.09, thick(end) * 6));
}
// Every frame, for the drone in view (fleet.js): the way it flies, and with Go to on the one under the pointer
function goScene(point) {
  if (go.on && (goGone() || editMode || worldTabOn())) goSet(false);
  const d = fleet.selected, run = d && d === fleet.active && view.target && !editMode && !worldTabOn() ? d.routeRun : null;
  goDraw('run', S.p, run ? run.points.slice(run.index).map(p => p.p) : liveWay(), true);
  if (go.run && !d?.routeRun && !d?.goNext && go.run === d && d.routeMessage) { const ok = /^Spot reached/.test(d.routeMessage); if (!/^(Started again|You took over|Holding here|Landing)/.test(d.routeMessage)) pressNote('Go to', d.routeMessage, ok ? 'good' : 'warn', false); }
  go.run = d?.goNext || d?.routeRun?.what === 'Spot' ? d : null;
  const tip = $('#droneHover');
  if (!go.on || !point || ptrs.size || !d) { goDraw('look', S.p, null); if (go.on) tip.hidden = true; return; }
  if (performance.now() >= go.next || !go.at) {
    const t = performance.now(), at = goSpot(point); go.at = point; go.spot = at; go.way = at ? goLook(at) : null; go.next = performance.now() + Math.max(60, 3 * (performance.now() - t));
  }
  goDraw('look', S.p, go.way?.points); tip.hidden = !go.way; if (!go.way) return;
  setText(tip, go.way.text); const r = vpEl.parentElement.getBoundingClientRect();
  tip.style.left = clamp(point.clientX - r.left + 14, 8, Math.max(8, r.width - tip.offsetWidth - 8)) + 'px'; tip.style.top = clamp(point.clientY - r.top + 14, 8, Math.max(8, r.height - tip.offsetHeight - 8)) + 'px';
}
document.addEventListener('keydown', e => { if (e.key === 'Escape' && go.on && !document.querySelector('dialog[open]')) { goSet(false); e.stopPropagation(); } }, true);
