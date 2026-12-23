'use strict';
const partModels = new Map();
// The object being set up in the Object library's settings (object-settings.js): active holds the drone and the map where they are.
const partImport = { active: false, busy: false, draft: null, owner: null, generation: 0 };
const PART_LIBRARY_LS = 'liftlab-imported-parts-v1';
let partLibrary = [];
try {
  const saved = JSON.parse(localStorage.getItem(PART_LIBRARY_LS) || '[]');
  if (Array.isArray(saved)) partLibrary = saved.filter(c => { try { validatePartGeometry(c); return !!c.model; } catch { return false; } });
} catch (_) {}
async function partModelBase(c) {
  const key = c.model.fileId + ':' + c.model.up;
  if (!partModels.has(key)) partModels.set(key, (async () => {
    const rec = worldObjects.files.get(c.model.fileId) || await worldFileGet(c.model.fileId);
    if (!rec) throw new Error('Original model file is unavailable');
    worldObjects.files.set(rec.id, rec);
    const { base, size } = standModel(await parseModel(rec), c.model.up);
    base.children[0].position.z -= size[2] / 2; return base;
  })().catch(e => { partModels.delete(key); throw e; }));
  return partModels.get(key);
}
function partCloneModel(base) {
  const clone = base.clone(true);
  clone.traverse(o => { if (o.geometry) o.geometry = o.geometry.clone(); });
  return clone;
}
function partModelVisual(c) {
  const group = new THREE.Group(); group.setRotationFromMatrix(m4of(massRot(c)));
  const fallback = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), mats.mass, c.model.boxes.length), M = new THREE.Matrix4();
  for (const [i, b] of partBoxes(c).entries()) { M.compose(new THREE.Vector3(...partBoxCenter(b)), new THREE.Quaternion(), new THREE.Vector3(...partBoxSize(b))); fallback.setMatrixAt(i, M); }
  group.add(fallback);
  partModelBase(c).then(base => {
    if (!group.parent) return;
    group.remove(fallback); fallback.geometry.dispose();
    const model = partCloneModel(base); model.scale.setScalar(c.model.scale); group.add(model);
  }).catch(() => { group.userData.missingModel = true; });
  return group;
}
function partAssetsRestore(design) {
  if(typeof objectLibraryAdopt === 'function')for(const c of design.comps)if(c.model)objectLibraryAdopt(c);
  for (const f of partAssetsDecode(design)) { worldObjects.files.set(f.id, f); worldFilePut(f).then(ok => { if (!ok) designNote('Model files could not be kept in this browser. Keep the design file.'); }); }
}
async function partDesignWithAssets(design) {
  const packed = [], existing = partAssetsDecode(design);
  for (const id of new Set(design.comps.map(c => c.model?.fileId).filter(Boolean))) {
    const f = worldObjects.files.get(id) || existing.find(f => f.id === id) || await worldFileGet(id);
    if (!f) throw new Error('An original part model is missing. Re-import it before saving or sharing a portable design. Its solid shape is still available.');
    packed.push({ id: f.id, name: f.name, files: f.files.map(p => ({ name: p.name, data: mapEncode(p.data) })) });
  }
  return { ...design, ...(packed.length ? { modelFiles: packed } : {}) };
}
function partSolidifyDraft(c, base) {
  const group = new THREE.Group(), model = partCloneModel(base); model.scale.setScalar(c.model.scale); group.add(model); group.updateMatrixWorld(true);
  const tri = [], v = new THREE.Vector3();
  const room = modelRoom(base); let whole = 0;   // (a surveyed room: solid where its photos saw a surface)
  group.traverse(m => { if (!m.isMesh || !m.geometry?.attributes.position) return;
    whole += (m.geometry.index || m.geometry.attributes.position).count / 3; if (!partSolid(m.name)) return;
    const a = m.geometry.attributes.position, ix = m.geometry.index, n = ix ? ix.count : a.count;
    for (let k = 0; k < n - n % 3; k++) { v.fromBufferAttribute(a, ix ? ix.getX(k) : k).applyMatrix4(m.matrixWorld); tri.push(v.x, v.y, v.z); }
  });
  disposeGroup(group);
  if (whole > MESH_MAX_TRIANGLES) throw new Error(Math.floor(whole).toLocaleString('en-US') + ' triangles: an object takes ' + MESH_MAX_TRIANGLES.toLocaleString('en-US') + ' at most. Simplify the model first');
  const levels = Object.keys(WORLD_OBJ_DETAIL); let level = levels.indexOf(c.model.detail), result;
  do { result = voxelBoxes(Float32Array.from(tri), WORLD_OBJ_DETAIL[levels[level]].cells, false, !room); if (result.boxes.length <= WORLD_OBJ_MAX_BOXES) break; } while (level-- > 0);
  // A drone part needs a solid for its mass; a world object may be only points or lines to look at (a survey's).
  if (!result.boxes.length && partImport.context !== 'world') throw new Error('The model has no solid surfaces');
  c.model.triangles=tri.length?tri:undefined; validateCollisionGeometry(c.model.collision,tri.length?tri:null);
  c.model.detail = levels[Math.max(0, level)]; c.model.boxes = result.boxes.map(b => [...b.lo, ...b.hi]);
  c.size = c.model.rawSize.map(v => Math.max(.0001, v * c.model.scale));
}
$('#partModelImport').addEventListener('click', () => { $('#addPartDlg').close(); $('#partModelFile').click(); });
$('#partModelFile').addEventListener('change', e => { const files = [...e.target.files]; e.target.value = ''; if (files.length) objectImportStart(files, 'drone'); });
