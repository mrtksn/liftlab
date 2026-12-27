'use strict';
// Geometry coordinates are metres in a part's own axes, centred on its drawing origin.
// CoM is independent of that origin. Each part has one structural parent and any number of mounting sites.
const PART_CATEGORIES = { payload: 'Payload', structure: 'Structure & motion', power: 'Power', propulsion: 'Propulsion', sensors: 'Sensors' };
const partCog = c => Array.isArray(c.cog) ? c.cog : [0, 0, 0];
function partRot(c) {
  if (c.type === 'mass') return massRot(c);
  if (c.type === 'link') return rodFrameOf(c);
  if (c.type === 'sensor') return eulerR(...(c.mount || [0, 0, 0]));
  if (c.type === 'motor') return frameFrom(mountDir(c), [1, 0, 0]);
  if (c.type === 'wheel') return wheelRot(c);
  return [1, 0, 0, 0, 1, 0, 0, 0, 1];
}
function partMassRest(c) {
  const origin = c.type === 'link' ? add(c.pos, scl(linkDir(c), c.length / 2)) : c.type === 'joint' && jointCase(c).solid ? jointCase(c).pos : c.pos || [0, 0, 0];
  return add(origin, m3v(partRot(c), partCog(c)));
}
function partPoints(c) {
  if (Array.isArray(c.points)) return c.points;
  if (c.type === 'link') return [{ id: 'base', name: 'Base', pos: [0, 0, 0] }, { id: 'tip', name: 'Tip', pos: [c.length, 0, 0] }];
  if (c.type === 'joint') return [{ id: 'output', name: 'Output', pos: [0, 0, 0] }];
  if (c.type === 'latch') return [{ id: 'hook', name: 'Hook', pos: latchHook(c) }];
  return [];
}
function partPointRest(c, id) {
  const q = partPoints(c).find(p => p.id === id);
  return add(c.pos || [0, 0, 0], m3v(partRot(c), q?.pos || [0, 0, 0]));
}
function partMountOrigin(c) {
  const p = parentOf(c);
  if (c.parentPoint) return partPointRest(p || cfg.frame, c.parentPoint);
  return p?.type === 'link' ? linkTip(p) : p?.pos || [0, 0, 0];
}
const partBoxCache = new WeakMap();
function partBoxes(c) {
  let list = partBoxCache.get(c.model.boxes);
  if (!list) { list = c.model.boxes.map(b => ({ lo: b.slice(0, 3), hi: b.slice(3, 6) })); partBoxCache.set(c.model.boxes, list); }
  return list;
}
const partBoxCenter = b => b.lo.map((v, k) => (v + b.hi[k]) / 2);
const partBoxSize = b => b.lo.map((v, k) => b.hi[k] - v);
function partSolidMass(c) {
  const boxes = partBoxes(c), vol = b => partBoxSize(b).reduce((a, v) => a * Math.max(v, 1e-9), 1);
  const volume = boxes.reduce((s, b) => s + vol(b), 0), center = [0, 0, 0];
  for (const b of boxes) { const f = vol(b) / volume, p = partBoxCenter(b); for (let k = 0; k < 3; k++) center[k] += f * p[k]; }
  return { volume, center };
}
const partInertiaCache = new WeakMap();
function partSolidInertia(c) {
  const old = partInertiaCache.get(c), key = c.mass + ':' + partCog(c).join() + ':' + (c.rotation || []).join() + ':' + (c.inc || 0);
  if (old?.boxes === c.model.boxes && old.key === key) return old.I;
  const { volume } = partSolidMass(c), J = Array(9).fill(0), cm = partCog(c);
  for (const b of partBoxes(c)) {
    const size = partBoxSize(b), m = c.mass * size.reduce((a, v) => a * Math.max(v, 1e-9), 1) / volume;
    const I = boxI(m, ...size), d = sub(partBoxCenter(b), cm), dd = dot(d, d);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) J[i * 3 + j] += I[i * 3 + j] + m * ((i === j ? dd : 0) - d[i] * d[j]);
  }
  const R = massRot(c), I = m3m(m3m(R, J), m3T(R));
  partInertiaCache.set(c, { boxes: c.model.boxes, key, I }); return I;
}
function partSolidContacts(c) {
  if (c.model.collision === "mesh") return partMeshContacts(c);
  const R = massRot(c), points = [], seen = new Set();
  for (const b of partBoxes(c)) for (const p of boxPoints(add(c.pos, m3v(R, partBoxCenter(b))), partBoxSize(b), R)) {
    const key = p.rest.map(v => v.toFixed(5)).join() + ':' + p.r;
    if (!seen.has(key)) { seen.add(key); points.push(p); }
  }
  return points;
}
function partScale(c, longest) {
  const ratio = longest / Math.max(...c.size);
  if (!(Number.isFinite(ratio) && ratio > 0)) return;
  const children = typeof cfg !== 'undefined' ? childrenOf(c).map(x => [x, partMountOrigin(x)]) : [];
  const anchor = c.selfPoint && cfg.comps.includes(c) ? partPointRest(c, c.selfPoint) : null;
  c.size = c.size.map(v => v * ratio); c.model.scale *= ratio;
  c.model.boxes = c.model.boxes.map(b => b.map(v => v * ratio));
  if (c.model.triangles) c.model.triangles = c.model.triangles.map(v => v * ratio);
  c.cog = partCog(c).map(v => v * ratio);
  if (c.points) for (const p of c.points) p.pos = p.pos.map(v => v * ratio);
  if (anchor) c.pos = add(c.pos, sub(anchor, partPointRest(c, c.selfPoint)));
  for (const [x, before] of children) { const d = sub(partMountOrigin(x), before); x.pos = add(x.pos, d); shiftSubtree(x, d); }
}
function partOrientMass(c, next) {
  const before = massRot(c), own = partPoints(c).find(p => p.id === c.selfPoint), pivot = own ? partPointRest(c, own.id) : c.pos.slice();
  setMassRot(c, next);
  if (own) c.pos = sub(pivot, m3v(next, own.pos));
  rotateSubtree(c, m3m(next, m3T(before)), pivot); snapHolder(c);
}
function validatePartGeometry(c) {
  const vec = a => Array.isArray(a) && a.length === 3 && a.every(v => Number.isFinite(v) && Math.abs(v) <= 5000);
  if (c.cog != null && !vec(c.cog)) throw new Error('Invalid center of mass');
  if (c.rotation != null && !vec(c.rotation)) throw new Error('Invalid object rotation');
  if (c.camera != null && (typeof c.camera !== 'object' || Array.isArray(c.camera) || Object.entries(c.camera).some(([k, v]) => k === 'lens' || k === 'from' || k === 'url' ? typeof v !== 'string' || v.length > (k === 'url' ? 300 : 40) : !Number.isFinite(v)))) throw new Error('Invalid camera settings');   // (lens: its kind, onboard-cam.js CAMERA_LENSES; from, url: where its pictures come from, camera-source.js)
  if (c.points != null) {
    if (!Array.isArray(c.points) || c.points.length > 1024) throw new Error('Invalid attachment points');
    const ids = new Set();
    for (const p of c.points) { if (!p || typeof p.id !== 'string' || !p.id || p.id.length > 80 || p.id.includes('|') || ids.has(p.id) || typeof p.name !== 'string' || p.name.length > 60 || !vec(p.pos)) throw new Error('Invalid attachment point'); ids.add(p.id); }
  }
  if (c.model != null) {
    const m = c.model;
    validateCollisionGeometry(m.collision, m.triangles);
    const raw = Array.isArray(m.rawSize) && m.rawSize.length === 3 && m.rawSize.every(v => Number.isFinite(v) && v >= 0) && Math.max(...m.rawSize) > 0;
    if (c.type !== 'mass' || c.shape !== 'model' || typeof m.fileId !== 'string' || !m.fileId || !Number.isFinite(c.mass) || c.mass <= 0 || !vec(c.size) || c.size.some(v => v <= 0) || !Number.isFinite(m.scale) || m.scale <= 0 || !raw || !['y', 'z'].includes(m.up) || !['coarse', 'medium', 'fine'].includes(m.detail) || !Array.isArray(m.boxes) || !m.boxes.length || m.boxes.length > 6000) throw new Error('Invalid imported part');
    for (const b of m.boxes) if (!Array.isArray(b) || b.length !== 6 || !b.every(Number.isFinite) || b.some(v => Math.abs(v) > 5000) || [0, 1, 2].some(k => b[k] >= b[k + 3])) throw new Error('Invalid imported solid shape');
  }
}

// Portable design validation is independent of the browser import UI and model readers.
function partAssetsDecode(design) {
  const files = design.modelFiles; if (!files) return [];
  if (!Array.isArray(files) || files.length > design.comps.length) throw new Error('Invalid part model files');
  const ids = new Set(); let bytes = 0;
  return files.map(f => {
    if (!f || typeof f.id !== 'string' || ids.has(f.id) || !design.comps.some(c => c.model?.fileId === f.id) || !Array.isArray(f.files) || !f.files.length || f.files.length > 500) throw new Error('Invalid part model file group');
    ids.add(f.id);
    const names = new Set(), parts = f.files.map(p => {
      if (!p || typeof p.name !== 'string' || !p.name || p.name.length > 256 || names.has(p.name) || typeof p.data !== 'string' || p.data.length % 4 || !/^[A-Za-z0-9+/]*={0,2}$/.test(p.data) || (bytes += p.data.length * .75) > 128 * 1024 * 1024) throw new Error('Invalid part model data');
      names.add(p.name); const text = atob(p.data), data = new Uint8Array(text.length);
      for (let i = 0; i < text.length; i++) data[i] = text.charCodeAt(i);
      return { name: p.name, data: data.buffer };
    });
    if (!parts.some(p => ['glb', 'gltf', 'obj', 'stl'].includes(p.name.split('.').pop().toLowerCase()))) throw new Error('Missing part model');
    return { id: f.id, name: String(f.name || parts[0].name), files: parts };
  });
}

// Triangle surfaces are used directly for collision; boxes remain the volume/inertia estimate.
const MESH_MAX_TRIANGLES = 100000;
function validateCollisionGeometry(mode, triangles) {
  if (mode != null && !['boxes', 'mesh'].includes(mode)) throw new Error('Invalid collision geometry');
  if (triangles != null && (!Array.isArray(triangles) || !triangles.length || triangles.length % 9 || triangles.length > MESH_MAX_TRIANGLES * 9 || !triangles.every(v => Number.isFinite(v) && Math.abs(v) <= 1e6))) throw new Error('Invalid collision mesh');
  if (mode === 'mesh' && !triangles?.length) throw new Error('Collision mesh is missing');
}
// Whether a mesh has an inside: every edge joins two triangles, or an even number where parts of it touch. Not where two
// triangles leave an edge the same way: they lie on each other (a sheet drawn from both sides), and a ray counts them once.
const meshCorner = p => p.map(x => x.toPrecision(9)).join(), meshEdge = (a, b) => a < b ? a + '|' + b : b + '|' + a;
function meshClosed(edges, triangles) {
  const touching = new Map();
  for (const [key, count] of edges) if (count !== 2) { if (count % 2) return false; touching.set(key, []); }
  if (touching.size) for (let i = 0; i < triangles.length; i += 9) {
    const v = [0, 3, 6].map(k => triangles.slice(i + k, i + k + 3)), keys = v.map(meshCorner);
    if (new Set(keys).size === 3) for (let k = 0; k < 3; k++) {
      const ways = touching.get(meshEdge(keys[k], keys[(k + 1) % 3])); if (!ways) continue;
      const along = unit(sub(v[(k + 1) % 3], v[k])), out = sub(v[(k + 2) % 3], v[k]), way = sub(out, scl(along, dot(out, along))), length = nrm(way);
      if (length < 1e-12) continue;
      const n = scl(way, 1 / length); if (ways.some(w => nrm(sub(w, n)) < 1e-4)) return false; ways.push(n);
    }
  }
  return true;
}
const meshCache = new WeakMap();
function collisionMesh(triangles) {
  if (meshCache.has(triangles)) return meshCache.get(triangles);
  const tris = [];
  const edges = new Map();   // (how many triangles each edge joins: every one counts, a sliver too thin to touch as well)
  for (let i = 0; i < triangles.length; i += 9) {
    const v = [triangles.slice(i, i + 3), triangles.slice(i + 3, i + 6), triangles.slice(i + 6, i + 9)];
    const keys = v.map(meshCorner);
    if (new Set(keys).size === 3) for (let k = 0; k < 3; k++) { const key = meshEdge(keys[k], keys[(k + 1) % 3]); edges.set(key, (edges.get(key) || 0) + 1); }
    if (nrm(crs(sub(v[1], v[0]), sub(v[2], v[0]))) < 1e-12) continue;
    tris.push({ v, lo: [0,1,2].map(k => Math.min(...v.map(p => p[k]))), hi: [0,1,2].map(k => Math.max(...v.map(p => p[k]))) });
  }
  const build = list => {
    const lo = [0,1,2].map(k => Math.min(...list.map(t => t.lo[k]))), hi = [0,1,2].map(k => Math.max(...list.map(t => t.hi[k])));
    if (list.length <= 12) return {lo,hi,tris:list};
    const span = sub(hi,lo), most = Math.max(...span), axis = span.indexOf(most);
    // The few that reach over most of it (the box around a room) apart from the rest, or every question would go through them all
    const wide = list.filter(t => Math.max(...sub(t.hi, t.lo)) > most / 2); if (wide.length && wide.length < list.length / 2) return {lo,hi,left:build(list.filter(t => !wide.includes(t))),right:build(wide)};
    list.sort((a,b) => a.lo[axis]+a.hi[axis]-b.lo[axis]-b.hi[axis]);
    const mid = list.length >> 1; return {lo,hi,left:build(list.slice(0,mid)),right:build(list.slice(mid))};
  };
  const mesh = tris.length ? build(tris) : {lo:[0,0,0],hi:[0,0,0],tris:[]}; mesh.closed=tris.length>=4&&meshClosed(edges,triangles);meshCache.set(triangles,mesh); return mesh;
}
function meshCandidates(mesh, p, r, visit) {
  const distance = b => Math.hypot(...p.map((v,k) => Math.max(b.lo[k]-v,0,v-b.hi[k])));
  const walk = b => {if (distance(b)>r) return; if (b.tris) b.tris.forEach(visit); else {walk(b.left);walk(b.right);} }; walk(mesh);
}
function triangleClosest(p, v) {
  const [a,b,c]=v, ab=sub(b,a), ac=sub(c,a), ap=sub(p,a), d1=dot(ab,ap), d2=dot(ac,ap);
  if(d1<=0&&d2<=0)return a;
  const bp=sub(p,b),d3=dot(ab,bp),d4=dot(ac,bp);if(d3>=0&&d4<=d3)return b;
  const vc=d1*d4-d3*d2;if(vc<=0&&d1>=0&&d3<=0)return add(a,scl(ab,d1/(d1-d3)));
  const cp=sub(p,c),d5=dot(ab,cp),d6=dot(ac,cp);if(d6>=0&&d5<=d6)return c;
  const vb=d5*d2-d1*d6;if(vb<=0&&d2>=0&&d6<=0)return add(a,scl(ac,d2/(d2-d6)));
  const va=d3*d6-d5*d4;if(va<=0&&d4-d3>=0&&d5-d6>=0)return add(b,scl(sub(c,b),(d4-d3)/(d4-d3+d5-d6)));
  const den=1/(va+vb+vc);return add(a,add(scl(ab,vb*den),scl(ac,vc*den)));
}
function triangleRay(o,d,v) {
  const e1=sub(v[1],v[0]),e2=sub(v[2],v[0]),h=crs(d,e2),det=dot(e1,h);if(Math.abs(det)<1e-12)return Infinity;
  const s=sub(o,v[0]),u=dot(s,h)/det;if(u < -1e-9 || u > 1+1e-9)return Infinity;
  const q=crs(s,e1),w=dot(d,q)/det;if(w < -1e-9 || u+w > 1+1e-9)return Infinity;
  const t=dot(e2,q)/det;return t>=-1e-9?Math.max(0,t):Infinity;
}
// The same tree laid out in plain numbers, depth first: a drone near a surveyed room's floor asks it thousands of times a
// second. box: each node's lo and hi; next: where to go on when a node is missed; leaf nodes have their triangles from..to;
// tri: a corner and the two sides from it; edge: each triangle's lo and hi.
function meshFlat(mesh) {
  if (mesh.flat) return mesh.flat;
  const nodes = [], list = [], walk = b => { const n = { b, from: list.length, to: 0, next: 0 }; nodes.push(n); if (b.tris) list.push(...b.tris); else { walk(b.left); walk(b.right); } n.to = b.tris ? list.length : -1; n.next = nodes.length; }; walk(mesh);
  const F = { list, box: new Float64Array(nodes.length * 6), next: new Int32Array(nodes.length), from: new Int32Array(nodes.length), to: new Int32Array(nodes.length), tri: new Float64Array(list.length * 9), edge: new Float64Array(list.length * 6) };
  nodes.forEach((n, i) => { F.box.set(n.b.lo, i * 6); F.box.set(n.b.hi, i * 6 + 3); F.next[i] = n.next; F.from[i] = n.from; F.to[i] = n.to; });
  list.forEach((t, i) => { F.tri.set(t.v[0], i * 9); F.tri.set(sub(t.v[1], t.v[0]), i * 9 + 3); F.tri.set(sub(t.v[2], t.v[0]), i * 9 + 6); F.edge.set(t.lo, i * 6); F.edge.set(t.hi, i * 6 + 3); });
  return mesh.flat = F;
}
function meshRayHits(mesh,o,d,max=Infinity) {
  const {list,box,next,from,to,tri}=meshFlat(mesh),hits=[],nodes=next.length,ox=o[0],oy=o[1],oz=o[2],dx=d[0],dy=d[1],dz=d[2];
  for(let i=0;i<nodes;){
    let lo=0,hi=max,meets=true;
    for(let k=0;k<3;k++){
      const at=o[k],way=d[k],l=box[i*6+k],h=box[i*6+3+k];
      if(Math.abs(way)<1e-12){if(at<l||at>h){meets=false;break;}continue;}
      const a=(l-at)/way,z=(h-at)/way;
      if(a<z){if(a>lo)lo=a;if(z<hi)hi=z;}else{if(z>lo)lo=z;if(a<hi)hi=a;}
      if(lo>hi){meets=false;break;}
    }
    if(!meets){i=next[i];continue;}
    for(let j=from[i];j<to[i];j++){   // (as triangleRay)
      const n=j*9,ax=tri[n+3],ay=tri[n+4],az=tri[n+5],bx=tri[n+6],by=tri[n+7],bz=tri[n+8];
      const hx=dy*bz-dz*by,hy=dz*bx-dx*bz,hz=dx*by-dy*bx,det=ax*hx+ay*hy+az*hz;if(Math.abs(det)<1e-12)continue;
      const sx=ox-tri[n],sy=oy-tri[n+1],sz=oz-tri[n+2],u=(sx*hx+sy*hy+sz*hz)/det;if(u < -1e-9 || u > 1+1e-9)continue;
      const qx=sy*az-sz*ay,qy=sz*ax-sx*az,qz=sx*ay-sy*ax,w=(dx*qx+dy*qy+dz*qz)/det;if(w < -1e-9 || u+w > 1+1e-9)continue;
      const s=(bx*qx+by*qy+bz*qz)/det;if(!(s>=-1e-9))continue;
      const distance=Math.max(0,s);if(Number.isFinite(distance)&&distance<=max)hits.push({distance,v:list[j].v});
    }
    i++;
  }
  return hits.sort((a,b)=>a.distance-b.distance);
}
// Where a big mesh's surface is, in cells: a drone in a surveyed room is nowhere near most of its tens of thousands of
// triangles. A cell the surface may pass through is 2; the others are open (0) or inside the solid (1) as a whole, so one
// ray settles all that hang together. For a cell the surface is in, `to` is the nearest settled one: whether a point there
// is inside takes only the way to that cell. Small meshes do without (null).
const MESH_CELLS = { from: 400, across: 96 };   // triangles a mesh has to have; cells along its longest side
function meshCells(mesh) {
  if (mesh.cells !== undefined) return mesh.cells;
  let count = 0; const tris = [], walk = b => { if (b.tris) { count += b.tris.length; tris.push(b.tris); } else { walk(b.left); walk(b.right); } }; walk(mesh);
  if (count < MESH_CELLS.from) return mesh.cells = null;
  const res = Math.max(...sub(mesh.hi, mesh.lo)) / MESH_CELLS.across, n = [0, 1, 2].map(k => Math.floor((mesh.hi[k] - mesh.lo[k]) / res) + 1), at = new Uint8Array(n[0] * n[1] * n[2]).fill(3);
  const cell = (v, k) => Math.max(0, Math.min(n[k] - 1, Math.floor((v - mesh.lo[k]) / res)));
  for (const list of tris) for (const t of list) {
    const lo = t.lo.map((v, k) => cell(v - 1e-6, k)), hi = t.hi.map((v, k) => cell(v + 1e-6, k));
    for (let z = lo[2]; z <= hi[2]; z++) for (let y = lo[1]; y <= hi[1]; y++) for (let x = lo[0]; x <= hi[0]; x++) at[x + n[0] * (y + n[1] * z)] = 2;
  }
  const row = n[0], layer = n[0] * n[1], centre = i => [i % row, Math.floor(i / row) % n[1], Math.floor(i / layer)].map((v, k) => mesh.lo[k] + (v + 0.5) * res);
  const around = (j, visit) => {
    const a = j % row, b = Math.floor(j / row) % n[1], c = Math.floor(j / layer);
    if (a > 0) visit(j - 1); if (a < row - 1) visit(j + 1); if (b > 0) visit(j - row); if (b < n[1] - 1) visit(j + row); if (c > 0) visit(j - layer); if (c < n[2] - 1) visit(j + layer);
  };
  const to = new Int32Array(at.length).fill(-1); let edge = [];
  for (let i = 0; i < at.length; i++) if (at[i] === 3) {   // (3: not settled yet)
    const kind = meshRayInside(mesh, centre(i)) ? 1 : 0, queue = [i]; at[i] = kind;
    while (queue.length) around(queue.pop(), j => { if (at[j] === 3) { at[j] = kind; queue.push(j); } });
  }
  for (let i = 0; i < at.length; i++) if (at[i] < 2) { to[i] = i; around(i, j => { if (at[j] === 2 && edge.at(-1) !== i) edge.push(i); }); }
  while (edge.length) { const next = []; for (const i of edge) around(i, j => { if (to[j] < 0) { to[j] = to[i]; next.push(j); } }); edge = next; }
  return mesh.cells = { at, n, res, to, centre };
}
// Whether the solid shuts in the space inside it, so that nothing in there gets out (a surveyed room; not a house with an open door)
function meshShuts(mesh) {
  const g = mesh.closed && meshCells(mesh); if (!g) return false;
  if (g.shuts === undefined) {
    const [nx, ny, nz] = g.n; g.shuts = true;
    for (let i = 0; i < g.at.length && g.shuts; i++) if (!g.at[i]) { const x = i % nx, y = Math.floor(i / nx) % ny, z = Math.floor(i / (nx * ny)); if (!x || !y || !z || x === nx - 1 || y === ny - 1 || z === nz - 1) g.shuts = false; }
  }
  return g.shuts;
}
// True when no surface comes within r of p, and p isn't in the solid.
function meshClear(mesh, p, r) {
  const g = meshCells(mesh); if (!g) return false;
  const lo = [0, 0, 0], hi = [0, 0, 0];
  for (let k = 0; k < 3; k++) {
    lo[k] = Math.floor((p[k] - r - mesh.lo[k]) / g.res); hi[k] = Math.floor((p[k] + r - mesh.lo[k]) / g.res);
    if (hi[k] < 0 || lo[k] >= g.n[k]) return true;   // (beyond it)
    if (hi[k] - lo[k] > 4) return false;             // (a big reach: not worth it)
    lo[k] = Math.max(0, lo[k]); hi[k] = Math.min(g.n[k] - 1, hi[k]);
  }
  for (let z = lo[2]; z <= hi[2]; z++) for (let y = lo[1]; y <= hi[1]; y++) for (let x = lo[0]; x <= hi[0]; x++) if (g.at[x + g.n[0] * (y + g.n[1] * z)]) return false;
  return true;
}
function meshInside(mesh,p) {
  if(!mesh.closed||p[0]<=mesh.lo[0]||p[0]>=mesh.hi[0]||p[1]<=mesh.lo[1]||p[1]>=mesh.hi[1]||p[2]<=mesh.lo[2]||p[2]>=mesh.hi[2])return false;
  const g=meshCells(mesh);if(!g)return meshRayInside(mesh,p);
  const i=Math.floor((p[0]-mesh.lo[0])/g.res)+g.n[0]*(Math.floor((p[1]-mesh.lo[1])/g.res)+g.n[1]*Math.floor((p[2]-mesh.lo[2])/g.res)),to=g.to[i];
  if(g.at[i]<2)return g.at[i]===1;
  if(to<0)return meshRayInside(mesh,p);   // (surface everywhere)
  const way=sub(g.centre(to),p),length=nrm(way);
  return meshCrossings(mesh,p,scl(way,1/length),length)%2?g.at[to]===0:g.at[to]===1;
}
// How many times a ray goes through the surface (where triangles meet counts once)
function meshCrossings(mesh,o,d,max) {
  let count=0,last=-Infinity;
  for(const h of meshRayHits(mesh,o,d,max))if(h.distance>1e-8&&h.distance-last>1e-7){count++;last=h.distance;}
  return count;
}
function meshRayInside(mesh,p) {
  if(!mesh.closed||p.some((v,k)=>v<=mesh.lo[k]||v>=mesh.hi[k]))return false;
  return meshCrossings(mesh,p,unit([1,.37139,.21713]))%2===1;
}
// The nearest of a mesh's surface to p, no farther than `most`: { q: the place, v: its triangle, d }, or null
function meshNearest(mesh,p,most) {
  const x=p[0],y=p[1],z=p[2],{list,box,next,from,to,edge}=meshFlat(mesh);let best=null,distance=most;
  const gap=(a,i)=>{i*=6;const u=Math.max(a[i]-x,0,x-a[i+3]),v=Math.max(a[i+1]-y,0,y-a[i+4]),w=Math.max(a[i+2]-z,0,z-a[i+5]);return u*u+v*v+w*w;};   // (squared)
  const near=g=>g<=distance*distance*(1+1e-12);
  const nearest=i=>{
    if(to[i]>=0){for(let j=from[i];j<to[i];j++)if(near(gap(edge,j))){const v=list[j].v,q=triangleClosest(p,v),d=nrm(sub(p,q));if(d<=distance){distance=d;best={q,v,d};}}return;}
    const left=i+1,right=next[left],l=gap(box,left),r=gap(box,right),first=l<=r;
    if(near(first?l:r))nearest(first?left:right);
    if(near(first?r:l))nearest(first?right:left);
  };if(near(gap(box,0)))nearest(0);
  return best;
}
const faceNormal=(v,way)=>{const n=unit(crs(sub(v[1],v[0]),sub(v[2],v[0])));return dot(n,way)<0?scl(n,-1):n;};   // (the side `way` points to)
// An open surface has no inside (a surveyed room: what its photos saw, and nothing behind it). So a point that went through
// it remembers that: where, and which way is out. It is pushed back that way until it is out again, or has slid past the
// surface's edge. Everything a sphere at p touches: [{ depth, n }]. memo: as for meshContact, of the same point every step.
const SHEET_DEEP=.1;   // [m] as far behind it as a point is still held
function sheetContacts(p,r,mesh,prev,memo) {
  const all=memo.sheets||=new WeakMap();let K=all.get(mesh);if(!K)all.set(mesh,K={p:null,room:0,through:[]});
  const length=prev?nrm(sub(p,prev)):0;
  if(!K.through.length){
    const within=q=>Math.hypot(q[0]-K.p[0],q[1]-K.p[1],q[2]-K.p[2]);
    if(K.room&&within(p)+r<K.room&&(!prev||within(prev)<K.room))return [];
    if(length<.1&&meshClear(mesh,p,r+.1)){K.p=p;K.room=r+.1;return [];}
  }
  const was=K.through,near=meshNearest(mesh,p,Math.max(r+.04,length));K.room=0;
  K.through=was.filter(h=>{
    if(dot(sub(p,h.q),h.n)>=0)return false;
    const hit=meshRayHits(mesh,p,h.n,SHEET_DEEP)[0];if(!hit)return false;
    const q=add(p,scl(h.n,hit.distance)),n=faceNormal(hit.v,h.n);if(dot(n,h.n)>.3)h.n=n;h.q=q;return true;
  });
  if(length>1e-9&&near&&near.d<=length*(1+1e-9)){
    const way=scl(sub(p,prev),1/length),back=scl(way,-1);
    for(const hit of meshRayHits(mesh,prev,way,length)){
      const n=faceNormal(hit.v,back),q=add(prev,scl(way,hit.distance));
      if(was.some(h=>dot(h.n,n)<-.5)||K.through.some(h=>dot(h.n,n)>.5)||dot(sub(p,q),n)>=0)continue;   // (on its way out; the same surface again; it only touched it)
      K.through.push({n,q});
    }
  }
  if(K.through.length)return K.through.map(h=>({depth:r+dot(sub(h.q,p),h.n),n:h.n}));
  if(near&&near.d<r)return [{depth:r-near.d,n:near.d>1e-9?scl(sub(p,near.q),1/near.d):faceNormal(near.v,prev?sub(prev,p):[0,0,1])}];
  K.p=p;K.room=near?near.d:Math.max(r+.04,length);return [];
}
// memo: what a contact point remembers from step to step, { mesh, p, room }: at p it was outside, with nothing nearer than
// `room`. As long as it stays in that ball there is nothing to look for, and most of a drone's points do.
function meshContact(p,r,mesh,prev,memo) {
  if(memo){
    const within=q=>Math.hypot(q[0]-memo.p[0],q[1]-memo.p[1],q[2]-memo.p[2]);
    if(memo.mesh===mesh&&within(p)+r<memo.room&&(!prev||within(prev)<memo.room))return null;
    if((!prev||nrm(sub(p,prev))<.1)&&meshClear(mesh,p,r+.1)){memo.mesh=mesh;memo.p=p;memo.room=r+.1;return null;}
  }
  if(meshClear(mesh,p,Math.max(r,prev?nrm(sub(p,prev)):0)))return null;   // (nor on its way here)
  const inside=meshInside(mesh,p),best=meshNearest(mesh,p,inside?Infinity:memo?r+.04:r),distance=best?best.d:memo?r+.04:r;
  // Previous-position crossing handles thin/open surfaces and prevents escaping through the far face. A part on its way
  // out of a solid crosses its face too: that is no hit.
  let inThere;const wasInside=()=>inThere??=mesh.closed&&meshInside(mesh,prev);
  if(prev){const travel=sub(p,prev),length=nrm(travel);if(length>1e-9&&distance<=length*(1+1e-9)){   // (a surface farther off than it came is not one it went through)
    const hit=meshRayHits(mesh,prev,scl(travel,1/length),length)[0];if(hit&&hit.distance>1e-8&&!wasInside()){let n=unit(crs(sub(hit.v[1],hit.v[0]),sub(hit.v[2],hit.v[0])));if(dot(n,travel)>0)n=scl(n,-1);return {depth:Math.max(0,r-dot(sub(p,add(prev,scl(travel,hit.distance/length))),n)),n};}}}
  if(!best || (!inside && distance>=r)){if(memo&&!inside){memo.mesh=mesh;memo.p=p;memo.room=distance;}return null;}
  let n=distance>1e-9?unit(sub(inside?best.q:p,inside?p:best.q)):unit(crs(sub(best.v[1],best.v[0]),sub(best.v[2],best.v[0])));
  if(!inside&&prev&&dot(n,sub(prev,best.q))<0&&!wasInside())n=scl(n,-1);   // (inside a solid, or just out of it, the nearest face is the way out wherever it was a moment ago)
  return {depth:inside?r+distance:r-distance,n};
}
function partMeshContacts(c) {
  const out=[],seen=new Set(),R=massRot(c),tri=c.model.triangles,big=Math.max(...c.size),small=big<=BOX_SMALL,spacing=small?big/4:Math.max(BOX_STEP,big/16);
  const put=(p,key)=>{if(!seen.has(key)){seen.add(key);out.push({rest:add(c.pos,m3v(R,p)),r:0});}};
  // Match the simulator's existing surface-contact sampling, using the mesh rather than voxel faces.
  for(let i=0;i<tri.length;i+=9){const v=[tri.slice(i,i+3),tri.slice(i+3,i+6),tri.slice(i+6,i+9)];
    const steps=small?1:Math.max(1,Math.min(16,Math.ceil(Math.max(nrm(sub(v[1],v[0])),nrm(sub(v[2],v[0])),nrm(sub(v[2],v[1])))/spacing)));
    for(let a=0;a<=steps;a++)for(let b=0;b<=steps-a;b++){const p=add(v[0],add(scl(sub(v[1],v[0]),a/steps),scl(sub(v[2],v[0]),b/steps))),key=p.map(x=>Math.round(x/spacing)).join();put(p,key);}
  }
  // Keep extreme surface points even when a thin part's two faces share a sampling cell.
  for(let axis=0;axis<3;axis++)for(const sign of [-1,1]){let index=0;for(let i=3;i<tri.length;i+=3)if(sign*tri[i+axis]>sign*tri[index+axis])index=i;const p=tri.slice(index,index+3),rest=add(c.pos,m3v(R,p));if(!out.some(q=>nrm(sub(q.rest,rest))<1e-7))put(p,'extreme-'+axis+'-'+sign);}
  return out;
}
