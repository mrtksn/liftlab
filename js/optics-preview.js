'use strict';
// Editor-only guides live outside the drone. They cannot change picking,
// bounding boxes, physics, or the image rendered by an onboard camera.
const opticsPreview = { group:null, label:null, key:null };

function cameraFootprint(s) {
  // In the camera mount frame +X is forward, -Y is image right, +Z is up.
  const half=s.fov*D2R/2, aspect=s.w/s.h;
  if (s.lens==='rect') {
    const w=Math.tan(half), h=w/aspect, depth=1/Math.max(1,w,h);
    return [[1,w,h],[1,-w,h],[1,-w,-h],[1,w,-h]].map(p=>new THREE.Vector3(...p).multiplyScalar(depth));
  }
  // Sample the image boundary in polar coordinates. Clip it to the same
  // angular limit as the fisheye shader, including the rounded corners.
  const limit=CAMERA_FISHEYE_FOV*D2R/2, points=[];
  for (let i=0;i<128;i++) {
    const a=i*Math.PI/64, u=Math.cos(a), v=Math.sin(a);
    const r=1/Math.max(Math.abs(u),aspect*Math.abs(v));
    const theta=Math.min(limit,s.lens==='equisolid' ? 2*Math.asin(Math.min(1,r*Math.sin(half/2))) :
      s.lens==='stereographic' ? 2*Math.atan(r*Math.tan(half/2)) : r*half);
    points.push(new THREE.Vector3(Math.cos(theta),-u*Math.sin(theta),v*Math.sin(theta)));
  }
  return points;
}

function buildCameraGuide(group,s) {
  const rim=cameraFootprint(s), faces=[], lines=[], origin=new THREE.Vector3();
  for (let i=0;i<rim.length;i++) {
    const a=rim[i], b=rim[(i+1)%rim.length];
    faces.push(origin,a,b); lines.push(a,b);
    if (i%(rim.length/4)===0) lines.push(origin,a);
  }
  const geometry=points=>new THREE.BufferGeometry().setFromPoints(points);
  const style={color:0x2288e8,transparent:true,depthWrite:false};
  group.add(new THREE.Mesh(geometry(faces),new THREE.MeshBasicMaterial({...style,opacity:.12,side:THREE.DoubleSide})));
  group.add(new THREE.LineSegments(geometry(lines),new THREE.LineBasicMaterial({...style,opacity:.95})));
  // The centre line and arrow also disambiguate very wide lenses.
  const tip=s.lens==='rect'?rim[0].x:1;
  const arrow=new THREE.ArrowHelper(new THREE.Vector3(1,0,0),origin,tip,0x2288e8,tip*.14,tip*.06);
  // ArrowHelper shares its geometry across instances. Own these copies for disposal.
  arrow.line.geometry=arrow.line.geometry.clone(); arrow.cone.geometry=arrow.cone.geometry.clone();
  group.add(arrow);
}

function buildRangeGuide(group) {
  const line=new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3(0,0,-1)]),
    new THREE.LineDashedMaterial({color:0x009fbb,transparent:true,depthTest:false,depthWrite:false}));
  line.computeLineDistances();
  const solid=new THREE.Mesh(new THREE.CylinderGeometry(1,1,1,10).rotateX(Math.PI/2),
    new THREE.MeshBasicMaterial({color:0x009fbb,transparent:true,opacity:.9,depthTest:false,depthWrite:false}));
  const dot=new THREE.Mesh(new THREE.SphereGeometry(1,16,10),
    new THREE.MeshBasicMaterial({color:0x009fbb,transparent:true,depthTest:false,depthWrite:false}));
  for (const o of [line,solid,dot]) o.renderOrder=18;
  group.add(line,solid,dot);
}

function updateRangeGuide(group,c,scale) {
  // Cast from the displayed mount, including its exploded offset. This is a
  // geometric preview, independent of delayed or noisy flight telemetry.
  const direction=new THREE.Vector3(0,0,-1).applyQuaternion(group.quaternion);
  const max=c.maxRange, min=c.minRange || 0;
  const hit=terrainRay(group.position.toArray(),direction.toArray(),max);
  const found=Number.isFinite(hit) && hit>=0, distance=found?hit:max, near=found && hit<min;
  const [line,solid,dot]=group.children;
  line.visible=!found; line.scale.z=distance;
  line.material.dashSize=.018*scale; line.material.gapSize=.009*scale;
  line.material.scale=distance;
  solid.visible=dot.visible=found;
  solid.scale.set(.0015*scale,.0015*scale,distance); solid.position.z=-distance/2;
  dot.position.z=-distance; dot.scale.setScalar(.006*scale);
  const color=near?0xe88b20:0x009fbb;
  solid.material.color.setHex(color); dot.material.color.setHex(color);
  return (found ? distance.toFixed(2)+' m'+(near?' · below minimum':' to surface') : 'No surface in range')+
    ' · '+min+'–'+max+' m';
}

function updateOpticsPreview() {
  const state=opticsPreview;
  const ids=!fleet.selected || !editMode || partImport.active || worldEditOn() ? [] :
    bench.on ? [bench.hoverKey,...benchFocusKeys(bench.view)].map(k=>bench.items.get(k)?.comp?.id) : [edit.hover,edit.sel];
  const c=ids.map(id=>id==null?null:compById(id)).find(p=>p && pickGroups.has(p.id) &&
    ((p.type==='sensor' && ['tof','flow'].includes(p.kind)) || (p.type==='mass' && p.camera)));
  const spec=c && cameraSpec(c);
  const key=!c?null:spec?[spec.lens,spec.fov,spec.w,spec.h].join('/'):'range';
  if (key!==state.key) {
    if (state.group) {
      scene.remove(state.group);
      state.group.traverse(o=>{o.geometry?.dispose();o.material?.dispose();});
      state.group=null;
    }
    state.key=key;
    if (!c) { state.label.hidden=true; return; }
    if (!state.label) {
      state.label=el('div',{class:'optics-preview ui-float'});
      $('.view').append(state.label);
    }
    state.group=new THREE.Group(); state.group.userData.noPick=true;
    if (spec) buildCameraGuide(state.group,spec); else buildRangeGuide(state.group);
    scene.add(state.group);
  }
  if (!c) return;
  const g=state.group, mount=pickGroups.get(c.id);
  mount.getWorldPosition(g.position); mount.getWorldQuaternion(g.quaternion);
  const scale=Math.max(.08,cam.dist);
  let detail;
  if (spec) {
    g.quaternion.multiply(new THREE.Quaternion().setFromRotationMatrix(m4of(eulerR(0,-spec.tilt,spec.pan))));
    g.scale.setScalar(scale*.26);
    detail=spec.fov+'° horizontal · '+spec.w+'×'+spec.h+' · '+CAMERA_LENSES[spec.lens];
  } else detail=updateRangeGuide(g,c,scale);
  state.label.hidden=false;
  setText(state.label,(bench.on ? bench.items.get('part:'+c.id)?.name || c.name : c.name)+' · '+(spec?'Field of view':'Range preview')+' · '+detail);
}
