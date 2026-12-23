'use strict';
// The room in 3D, the timeline and the inspecting tools. graph.js makes what is drawn; app.js is the screens around it.
const $ = id => document.getElementById(id);
let state, version = -1, model, active = false, yaw = -.38, pitch = .42, zoom = 1;
let replayMark=null, orbitPerspective=false;
let droneView=false, droneZoom=1, droneYaw=0, dronePitch=0;
let posesByFrame=new Map();
let timeline=[], timelineRun, replay=false, cursor=0, animation=0, displayedFrame;
let routeSegments=[];
// How the viewer draws a route segment, by how its poses were made (see replay-path.js), and how it says so.
const routeSource={interpolated:'Replay path · straight line between mapped poses',extrapolated:'Replay path · extended from the mapped speed',
  held:'Replay path · held at the end pose (no speed to extend with)'};
const routeStyles={
  mapped:{get color(){return tone('--good');},dash:[]},
  interpolated:{get color(){return tone('--warn');},dash:[7,5]},
  extrapolated:{get color(){return tone('--src-sim');},dash:[2,5]},
  jump:{get color(){return tone('--muted');},dash:[1,6]}
};
// The timeline's colour for a frame: how its pose was made, else none.
function timelineTone(pose,estimate=estimateOf(pose)){
  return estimate?routeStyles[estimate].color:pose?tone('--good'):tone('--line-strong');
}
// A colour between two theme colours (hex), t from 0 to 1: the route's pose dots, by time along the walk.
function mixTone(a,b,t){
  const rgb=h=>{const x=h.replace('#','');return [0,2,4].map(i=>parseInt(x.length===3?x[i/2]+x[i/2]:x.slice(i,i+2),16));};
  const [p,q]=[rgb(tone(a)),rgb(tone(b))];
  return 'rgb('+p.map((v,i)=>Math.round(v+(q[i]-v)*t)).join(',')+')';
}
let gapRanges=[], gapRequest=0;
let estimate=null, tracking=false, estimating=false, generation=0;
let centre = [0,0,0], extent = 1, panX = 0, panY = 0, drag;
const canvas = $('map'), ctx = canvas.getContext('2d');
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const normalized=v=>v.map(x=>x/Math.hypot(...v));

const identityLevel=()=>[[1,0,0],[0,1,0],[0,0,1]];
const dot3=(a,b)=>a.reduce((sum,v,i)=>sum+v*b[i],0);
const columns=m=>m[0].map((_,i)=>m.map(row=>row[i]));
const multiply=(a,b)=>a.map(row=>columns(b).map(col=>dot3(row,col)));
let correction=identityLevel(),editingLevel=false,ringAxes=null,ringDrag=null;
// The room's level is the one set by hand, else its floor's, which its surfaces found, else the map's own.
// A level set by hand belongs to the room: the server keeps it (rooms.py). One kept in this browser by the page before
// this one moves there the first time its room opens.
const levelKey=m=>'room-survey-level:'+m.run+':'+(m.feature_index||'preview');
const isRotation=m=>Array.isArray(m)&&m.length===3&&m.every(r=>Array.isArray(r)&&r.length===3&&r.every(Number.isFinite));
const isLevelled=m=>m.some((r,i)=>r.some((v,j)=>Math.abs(v-(i===j?1:0))>1e-9));
function loadCorrection(m){
  correction=[m?.level_by_hand,m?.level_by_floor].find(isRotation)||identityLevel();
  if(!m||m.level_by_hand)return;
  try{
    const kept=JSON.parse(localStorage.getItem(levelKey(m)));
    if(!isRotation(kept)||!isLevelled(kept))return;
    correction=kept;
    if(!state.recording&&!roomOf(m.run)?.building)
      act('level',{name:m.run,rotation:kept}).then(ok=>{if(ok)localStorage.removeItem(levelKey(m));});
  }catch{}
}
let levelBefore=null;
function editOrientation(on,keep=true){
  if(on===editingLevel)return;
  editingLevel=on;
  $('levelRings').toggleAttribute('hidden',!on);$('levelTools').hidden=!on;
  if(on){
    levelBefore=correction;setDroneView(false);
    viewBefore=[yaw,pitch,orbitPerspective];levelFrom('front');
  }else{
    if(!droneView)[yaw,pitch,orbitPerspective]=viewBefore;
    fitMapView();
  }
  if(!on&&!keep)correction=levelBefore;
  else if(!on&&model&&JSON.stringify(correction)!==JSON.stringify(levelBefore)){
    model.level_by_hand=isLevelled(correction)?correction:null;
    if(!model.level_by_hand)loadCorrection(model);           // (undone: back to the floor's, or the map's own)
    act('level',{name:model.run,rotation:model.level_by_hand});
  }
  draw();
}
// Levelling is done from the side, where the floor is a line: from the front, then from its side.
let viewBefore=[0,0,false];
function levelFrom(side){
  orbitPerspective=false;setOverview(...presets[side]);
  for(const name of ['front','side'])$('level'+(name==='front'?'Front':'Side')).setAttribute('aria-pressed',name===side);
}
function rotateLevel(axis,angle,base){
  const r=identityLevel(),j=(axis+1)%3,k=(axis+2)%3;
  r[j][j]=r[k][k]=Math.cos(angle);
  r[j][k]=-Math.sin(angle);r[k][j]=Math.sin(angle);
  correction=multiply(r,base);draw();
}
const rings=['--ax-x','--ax-y','--ax-z'].map((color,axis)=>{
  const ring=document.createElementNS('http://www.w3.org/2000/svg','path');
  ring.style.stroke='var('+color+')';ring.setAttribute('tabindex','0');ring.setAttribute('role','slider');
  ring.setAttribute('aria-label','Rotate around '+'XYZ'[axis]+' axis');
  const title=document.createElementNS(ring.namespaceURI,'title');
  title.textContent='Drag to rotate about '+'XYZ'[axis]+' · arrow keys adjust 1°';ring.append(title);
  $('levelRings').append(ring);
  ring.onkeydown=e=>{
    if(!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(e.key))return;
    e.preventDefault();rotateLevel(axis,(['ArrowRight','ArrowUp'].includes(e.key)?1:-1)*Math.PI/180,correction);
  };
  ring.onpointerdown=e=>{
    if(e.button!==0||!ringAxes)return;
    const box=$('levelRings').getBoundingClientRect(),scale=box.width/200;
    const x=(e.clientX-box.left-box.width/2)/scale,y=(e.clientY-box.top-box.height/2)/scale;
    const points=ringCurve(axis,ringAxes);
    const index=points.reduce((best,v,i)=>Math.hypot(v[0]-x,v[1]-y)<Math.hypot(points[best][0]-x,points[best][1]-y)?i:best,0);
    const a=points[(index+71)%72],b=points[(index+1)%72];
    let dx=b[0]-a[0],dy=b[1]-a[1],n=Math.hypot(dx,dy);
    if(n<.1){dx=1;dy=0;n=1;}
    ringDrag={id:e.pointerId,x:e.clientX,y:e.clientY,dx:dx/n,dy:dy/n,scale,base:correction};
    ring.setPointerCapture(e.pointerId);e.preventDefault();
  };
  ring.onpointermove=e=>{
    const d=ringDrag;if(!d||d.id!==e.pointerId)return;
    rotateLevel(axis,((e.clientX-d.x)*d.dx+(e.clientY-d.y)*d.dy)/(76*d.scale),d.base);
  };
  ring.onpointerup=ring.onpointercancel=ring.onlostpointercapture=()=>{ringDrag=null;};
  return ring;
});
function ringCurve(axis,axes){
  const j=(axis+1)%3,k=(axis+2)%3;
  return Array.from({length:72},(_,i)=>{
    const t=i*Math.PI/36;
    return axes.slice(0,2).map(row=>76*(row[j]*Math.cos(t)+row[k]*Math.sin(t)));
  });
}
$('levelDone').onclick=()=>editOrientation(false);
$('levelCancel').onclick=()=>editOrientation(false,false);
$('levelFront').onclick=()=>levelFrom('front');
$('levelSide').onclick=()=>levelFrom('side');
$('levelUndo').onclick=()=>{correction=identityLevel();draw();};

// The path the viewer follows in replay and draws as a route, from its connected layers only: a replay path (poses that
// say how they were made, from the Replay path node), else another camera path, else a camera map's poses.
function displayedLayer(){
  const layers=scene.layers.filter(l=>l.poses?.length);
  return layers.find(l=>l.poses.some(p=>p.source))||layers.find(l=>l.type==='Camera path')||layers.find(l=>l.type==='Camera map')||null;
}
function displayedPoses(){return displayedLayer()?.poses||[];}
// Where the camera was at each photo: as the viewer draws it, else as the room's map has it.
function knownPoses(){const shown=displayedPoses();return shown.length||!model||model.run!==timelineRun?shown:model.poses;}
// A pose's kind of estimate, or '' for a given (mapped) pose.
const estimateOf=pose=>pose?.source&&pose.source!=='mapped'?(pose.source==='held'?'extrapolated':pose.source):'';
// Route segments between consecutive poses: styled by the estimated end (routeStyles), or as a jump when given poses
// are not on consecutive recorded frames and nothing estimated the frames between.
function updateReplayRoute(){
  const poses=displayedPoses(),order=new Map(timeline.map((f,i)=>[f.id,i]));
  routeSegments=[];
  for(let i=1;i<poses.length;i++){
    const a=poses[i-1],b=poses[i],estimate=estimateOf(b)||estimateOf(a);
    const ia=order.get(a.frame),ib=order.get(b.frame);
    const kind=estimate||(ia!=null&&ib!=null&&ib>ia+1?'jump':'mapped');
    routeSegments.push({kind,points:[a.xyz,b.xyz]});
  }
  updateRouteLegend();
}
function updateRouteLegend(){if(typeof renderShown==='function')renderShown();}

function droneCamera(){
  const id=timeline[cursor]?.id;
  const pose=posesByFrame.get(id);
  const xyz=pose?.xyz,axes=cameraAxes(pose);
  if(!xyz||!axes)return null;
  const status=estimateOf(pose)?routeSource[pose.source]:pose.direction==='blended'?'Camera direction blended between mapped poses'
    :!pose.rotation?'Camera roll estimated from map up':'';

  const [right,down,forward]=axes;
  const yawCos=Math.cos(droneYaw), yawSin=Math.sin(droneYaw);
  const turnRight=right.map((v,i)=>v*yawCos-forward[i]*yawSin);
  const turnForward=forward.map((v,i)=>v*yawCos+right[i]*yawSin);
  const pitchCos=Math.cos(dronePitch), pitchSin=Math.sin(dronePitch);
  return {xyz,status,axes:[
    turnRight,
    down.map((v,i)=>v*pitchCos-turnForward[i]*pitchSin),
    turnForward.map((v,i)=>v*pitchCos+down[i]*pitchSin)
  ]};
}

function clipNear(points, near, closed=true){
  return clipHeight(points,near,closed,true);
}

function clipHeight(points,height,closed,keepAbove,up=null){
  const elevation=p=>up?dot3(up,p):p[2];
  const inside=p=>keepAbove?elevation(p)>=height:elevation(p)<=height;
  const visible=[];
  if(!closed && inside(points[0]))visible.push(points[0]);
  for(let i=closed?0:1;i<points.length;i++){
    const a=points[(i+points.length-1)%points.length], b=points[i];
    if(inside(a)!==inside(b) && elevation(a)!==height && elevation(b)!==height){
      const t=(height-elevation(a))/(elevation(b)-elevation(a));
      visible.push(a.map((v,i)=>v+t*(b[i]-v)));
    }
    if(inside(b))visible.push(b);
  }
  return visible;
}

// Index the projected triangles by screen tile. Only faces covering a landmark's
// sightline can hide it. Smaller depth is closer in both projection modes.
class SurfaceVisibility {
  constructor(width,height){
    this.tile=32;
    this.cols=Math.ceil(width/this.tile);
    this.rows=Math.ceil(height/this.tile);
    this.bins=new Array(this.cols*this.rows);
    this.members=new Set();
  }

  addFace(screen,landmarks){
    for(const id of landmarks)this.members.add(id);
    // A triangle clipped at the drone camera's near plane can have four corners.
    for(let i=1;i+1<screen.length;i++){
      const [ax,ay,az]=screen[0], [bx,by,bz]=screen[i], [cx,cy,cz]=screen[i+1];
      const dx=bx-ax, dy=by-ay, ex=cx-ax, ey=cy-ay;
      const det=dx*ey-dy*ex;
      if(Math.abs(det)<1e-9)continue;
      const face={ax,ay,az,ux:ey/det,uy:-ex/det,vx:-dy/det,vy:dx/det,dz1:bz-az,dz2:cz-az};
      this.indexFace(face, [screen[0],screen[i],screen[i+1]]);
    }
  }

  indexFace(face, outline){
    let xmin=Infinity, xmax=-Infinity, ymin=Infinity, ymax=-Infinity;
    for(const [x,y] of outline){
      xmin=Math.min(xmin,x); xmax=Math.max(xmax,x);
      ymin=Math.min(ymin,y); ymax=Math.max(ymax,y);
    }
    const left=Math.max(0,Math.floor(xmin/this.tile)), right=Math.min(this.cols-1,Math.floor(xmax/this.tile));
    const top=Math.max(0,Math.floor(ymin/this.tile)), bottom=Math.min(this.rows-1,Math.floor(ymax/this.tile));
    for(let row=top;row<=bottom;row++){
      for(let col=left;col<=right;col++)(this.bins[row*this.cols+col]??=[]).push(face);
    }
  }

  addPolygon(rings,landmarks){
    for(const id of landmarks)this.members.add(id);
    const outer=rings[0], [ax,ay,az]=outer[0];
    // Use a wide projected triangle to determine the plane's screen-depth gradient.
    let b=outer[0], best=0;
    for(const v of outer){
      const d=(v[0]-ax)**2+(v[1]-ay)**2;
      if(d>best){best=d;b=v;}
    }
    const dx=b[0]-ax, dy=b[1]-ay, dz=b[2]-az;
    let det=0, c=b;
    for(const v of outer){
      const area=dx*(v[1]-ay)-dy*(v[0]-ax);
      if(Math.abs(area)>Math.abs(det)){det=area;c=v;}
    }
    if(Math.abs(det)<1e-9)return;
    const gx=(dz*(c[1]-ay)-dy*(c[2]-az))/det;
    const gy=(dx*(c[2]-az)-dz*(c[0]-ax))/det;
    this.indexFace({rings,ax,ay,az,gx,gy},outer);
  }

  hides([x,y,z]){
    const col=Math.floor(x/this.tile), row=Math.floor(y/this.tile);
    if(col<0 || row<0 || col>=this.cols || row>=this.rows)return false;
    const faces=this.bins[row*this.cols+col];
    if(!faces)return false;
    for(const f of faces){
      const dx=x-f.ax, dy=y-f.ay;
      if(f.rings){
        const depth=f.az+dx*f.gx+dy*f.gy;
        if(z-depth <= 1e-8*Math.max(1,Math.abs(z),Math.abs(depth)))continue;
        let inside=false;
        for(const ring of f.rings){
          for(let i=0,j=ring.length-1;i<ring.length;j=i++){
            const a=ring[i], b=ring[j];
            if((a[1]>y)!==(b[1]>y) && x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0])inside=!inside;
          }
        }
        if(inside)return true;
        continue;
      }
      const u=f.ux*dx+f.uy*dy, v=f.vx*dx+f.vy*dy;
      if(u < -1e-9 || v < -1e-9 || u+v > 1+1e-9)continue;
      const depth=f.az+u*f.dz1+v*f.dz2;
      // Retain landmarks lying on the face, including its own boundary vertices.
      if(z-depth > 1e-8*Math.max(1,Math.abs(z),Math.abs(depth)))return true;
    }
    return false;
  }
}

// Compare nearby visible depths to darken the receiving side of a crease.
// Fit depth across each face so tilting a flat wall does not shadow its triangles.
function paintContactShadows(context, patches, width, height) {
  if (!patches.length || !width || !height) return;
  const scale=Math.min(1,320/Math.max(width,height));
  const buffer=document.createElement('canvas');
  buffer.width=Math.max(1,Math.round(width*scale));
  buffer.height=Math.max(1,Math.round(height*scale));
  const raster=buffer.getContext('2d',{willReadFrequently:true});
  raster.scale(buffer.width/width,buffer.height/height);
  let lo=Infinity, hi=-Infinity;
  for(const {rings} of patches) for(const [, , z] of rings[0]){
    lo=Math.min(lo,z); hi=Math.max(hi,z);
  }
  if(!(hi>lo)) return;
  for(const {rings,path} of patches){
    const [a,b,...rest]=rings[0];
    const bx=b[0]-a[0], by=b[1]-a[1], bz=(b[2]-a[2])/(hi-lo);
    const level=(a[2]-lo)/(hi-lo);
    const gray=Math.round(level*255);
    raster.fillStyle=`rgb(${gray},${gray},${gray})`;
    for(const c of rest){
      const cx=c[0]-a[0], cy=c[1]-a[1], det=bx*cy-by*cx;
      if(Math.abs(det)<1e-5) continue;
      const cz=(c[2]-a[2])/(hi-lo);
      const gx=(bz*cy-by*cz)/det, gy=(bx*cz-bz*cx)/det;
      const norm=gx*gx+gy*gy;
      if(norm>1e-14){
        const dx=gx/norm, dy=gy/norm;
        const x=a[0]-dx*level, y=a[1]-dy*level;
        const ramp=raster.createLinearGradient(x,y,x+dx,y+dy);
        ramp.addColorStop(0,'black'); ramp.addColorStop(1,'white');
        raster.fillStyle=ramp;
      }
      break;
    }
    raster.fill(path,'evenodd');
  }
  const w=buffer.width,h=buffer.height;
  const pixels=raster.getImageData(0,0,w,h);
  const output=raster.createImageData(w,h);
  for(let y=0;y<h;y++) for(let x=0;x<w;x++){
    const i=4*(y*w+x);
    if(pixels.data[i+3]<245) continue;
    let shadow=0;
    for(let step=1;step<=4 && step<=x && step<=y;step++){
      const j=i-4*step*(w+1);
      if(pixels.data[j+3]<245) continue;
      const delta=pixels.data[i]-pixels.data[j];
      if(delta>3) shadow+=Math.min(1,(delta-3)/12)*(5-step);
    }
    output.data[i+3]=shadow*7;
  }
  raster.putImageData(output,0,0);
  context.drawImage(buffer,0,0,width,height);
}

function draw() {
  if(typeof viewerFrames!=='function')return;   // graph.js loads after this file
  const w=canvas.clientWidth, h=canvas.clientHeight, d=devicePixelRatio;
  canvas.width=w*d; canvas.height=h*d; ctx.setTransform(d,0,0,d,0,0);
  const status=$('droneStatus');
  status.hidden=true;
  $('recenterDrone').hidden=!droneView || (!droneYaw && !dronePitch);
  viewerFrames();
  if (!model&&!graphLayers().length) return;
  const cy=Math.cos(yaw), sy=Math.sin(yaw), cp=Math.cos(pitch), sp=Math.sin(pitch);
  const worldAxes=[[cy,-sy,0],[-sy*sp,-cy*sp,-cp],[sy*cp,cy*cp,-sp]];
  const orbitAxes=multiply(worldAxes,correction);
  if(editingLevel){
    ringAxes=worldAxes;
    rings.forEach((ring,i)=>ring.setAttribute('d','M'+ringCurve(i,worldAxes).map(p=>p.join(',')).join(' L')+' Z'));
  }
  const scale=Math.min(w,h)*zoom/extent;
  const focal=h*.5*(droneView?droneZoom:1)/Math.tan((droneView?75:45)*Math.PI/360);
  const origin=droneView?[w/2,h/2]:[w/2+panX,h/2+panY];
  const camera=droneView?droneCamera():orbitPerspective&&scale>0?
    {axes:orbitAxes,xyz:centre.map((v,i)=>v-orbitAxes[2][i]*focal/scale)}:null;
  const axes=camera?.axes||orbitAxes;
  updateAxisGizmo(droneView?multiply(axes,columns(correction)):worldAxes);
  if(droneView&&!posesByFrame.size){setDroneView(false);return;}
  if(droneView && !camera){
    status.textContent='No position here';
    status.hidden=false;
    return;
  }
  if(camera?.status){
    status.textContent=camera.status;
    status.hidden=false;
  }
  const near=model?.units==='m'?.02:Math.max(1e-5,extent*.002);
  const cameraPoint=p=>camera.axes.map(([x,y,z])=>
    x*(p[0]-camera.xyz[0])+y*(p[1]-camera.xyz[1])+z*(p[2]-camera.xyz[2]));
  // Reciprocal depth varies linearly across a perspective triangle in screen space.
  const projectCamera=([x,y,z])=>[origin[0]+focal*x/z,origin[1]+focal*y/z,-1/z];
  const depth=p=>dot3(orbitAxes[2],p);
  const projectWithDepth=p=>{
    if(camera){
      const viewpoint=cameraPoint(p);
      return viewpoint[2]>=near?projectCamera(viewpoint):null;
    }
    const delta=p.map((v,i)=>v-centre[i]);
    return [origin[0]+dot3(orbitAxes[0],delta)*scale,origin[1]+dot3(orbitAxes[1],delta)*scale,depth(delta)];
  };
  const project=p=>projectWithDepth(p)?.slice(0,2);
  let visibility;
  const args=[ctx,w,h,camera?.xyz||centre,axes,origin,camera?focal:scale,!!camera,near];
  viewerFrames();
  const layers=graphLayers();
  $('mapempty').hidden=layers.length>0||scene.feeds.length>0||scene.replayViews.length>0;
  const clouds=layers.filter(item=>item.points);
  const projected=[];
  for(const layer of layers){
    layer.splats?.paint(...args);
    if(layer.solid){
      layer.solid.paint(...args,!!layer.splats);
      if(clouds.length){
        visibility??=new SurfaceVisibility(w,h);
        layer.solid.indexVisibility(visibility,projectWithDepth,camera?cameraPoint:null,near,projectCamera);
      }
    }
    const mesh=layer.mesh;
    if(!mesh?.patches?.length)continue;
    if(clouds.length)visibility??=new SurfaceVisibility(w,h);
    const patches=shownPatches(layer).flatMap(({p,outer:outerRing,holes})=>{
      const rings=[outerRing,...holes];
      if(!camera)return [{p,rings:rings.map(r=>r.map(projectWithDepth)),
        z:outerRing.reduce((sum,v)=>sum+depth(v),0)/outerRing.length}];
      const clipped=rings.map(r=>clipNear(r.map(cameraPoint),near));
      const outer=clipped[0];
      if(outer.length<3)return [];
      return [{p,rings:clipped.filter(r=>r.length>=3).map(r=>r.map(projectCamera)),
        z:outer.reduce((sum,v)=>sum+v[2],0)/outer.length}];
    });
    for(const patch of patches)projected.push(patch);
  }
  if(projected.length){
    const patches=projected.sort((a,b)=>b.z-a.z);
    for(const patch of patches){
      const {p,rings}=patch;
      const [a,b,c]=p.vertices;
      const normal=p.normal||cross(b.map((v,i)=>v-a[i]),c.map((v,i)=>v-a[i]));
      const length=Math.hypot(...normal)||1;
      const [nx,ny,nz]=axes.map(axis=>axis.reduce((sum,v,i)=>sum+v*normal[i],0)/length);
      const eyeRay=camera?cameraPoint(a):[0,0,1];
      const sign=nx*eyeRay[0]+ny*eyeRay[1]+nz*eyeRay[2]>0?-1:1;
      const diffuse=Math.max(0,sign*(-.55*nx-.67*ny-.50*nz));
      const gray=Math.round(72+166*diffuse);
      ctx.fillStyle=`rgb(${gray},${gray},${gray})`;
      const path=new Path2D();
      for(const ring of rings){
        ring.forEach(([x,y],i)=>i?path.lineTo(x,y):path.moveTo(x,y));
        path.closePath();
      }
      ctx.fill(path,'evenodd');
      patch.path=path;
      if(p.holes)visibility?.addPolygon(rings,p.landmarks);
      else visibility?.addFace(rings[0],p.landmarks);
    }
    paintContactShadows(ctx,patches,w,h);
  }
  for(const layer of clouds){
    const vertices=[];
    layer.points.forEach((p,id)=>{
      const screen=projectWithDepth(p);
      if(!screen || visibility?.hides(screen))return;
      const [x,y]=screen;
      if(visibility?.members.has(id)){
        vertices.push(screen);
      }else{
        ctx.fillStyle='rgb('+p.slice(3,6).map(v=>Math.round(v)).join(',')+')';   // the colours as recorded
        ctx.fillRect(x-1,y-1,2,2);
      }
    });
    ctx.fillStyle=tone('--ink');
    for(const [x,y] of vertices)ctx.fillRect(x-2,y-2,4,4);
  }
  for(const layer of layers)if(layer.line&&layer!==displayedLayer()){   // (the followed path is drawn as the route)
    ctx.beginPath();ctx.strokeStyle=tone('--good');ctx.lineWidth=2;
    let connected=false;
    for(const point of layer.line){
      const xy=projectWithDepth(point);
      if(!xy){connected=false;continue;}
      if(connected)ctx.lineTo(xy[0],xy[1]);else ctx.moveTo(xy[0],xy[1]);
      connected=true;
    }
    ctx.stroke();
  }
  if(!camera && estimate?.xyz && viewBindings().some(p=>p.type==='Camera map')){
    const a=project(estimate.xyz), v=estimate.rotation.map(row=>row[2]);
    const b=project(estimate.xyz.map((x,i)=>x+v[i]*extent*.10));
    ctx.strokeStyle=ctx.fillStyle=tone(estimate.lost?'--bad':'--mark');ctx.lineWidth=3;
    ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();
    ctx.beginPath();ctx.arc(...a,6,0,Math.PI*2);ctx.fill();
  }
  const gaussian=!!activeGaussian;
  if(gaussian && !$('tofEvidence').hidden && $('tofEvidence').open)drawTofEvidence(project,cameraPoint,projectCamera,camera,near);
  if(gaussian && !camera)drawClearanceEnvelope(project,scale);
  if(!$('route').checked||!displayedPoses().length)return;
  ctx.lineWidth=2;
  for(const [kind,style] of Object.entries(routeStyles)){
    ctx.strokeStyle=style.color;
    ctx.setLineDash(style.dash);
    ctx.beginPath();
    for(const segment of routeSegments){
      if(segment.kind!==kind)continue;
      const screen=camera?clipNear(segment.points.map(cameraPoint),near,false).map(projectCamera):
        segment.points.map(project);
      if(screen.length===2){
        ctx.moveTo(screen[0][0],screen[0][1]);
        ctx.lineTo(screen[1][0],screen[1][1]);
      }
    }
    ctx.stroke();
  }
  ctx.setLineDash([]);
  for(const p of displayedPoses()){
    const screen=project(p.xyz);
    if(!screen)continue;
    const [x,y]=screen;
    const fraction=parseInt(p.frame)/Math.max(1,(state?.frames||1)-1);
    ctx.fillStyle=p.source==='extrapolated'?routeStyles.extrapolated.color:mixTone('--good','--warn',fraction);
    ctx.fillRect(x-2,y-2,4,4);
  }
  const poses=displayedPoses(), first=poses[0], last=poses.at(-1);
  const marker=(pose,label,color,below=false)=>{
    const screen=project(pose.xyz);
    if(!screen)return;
    const [x,y]=screen;
    ctx.fillStyle=color; ctx.beginPath(); ctx.arc(x,y,5,0,Math.PI*2); ctx.fill();
    ctx.font='600 12px system-ui';
    const tx=Math.min(w-ctx.measureText(label).width-8,Math.max(5,x+9));
    const ty=Math.min(h-5,Math.max(13,y+(below?17:-10)));
    ctx.strokeStyle=tone('--viewport');ctx.lineWidth=4;ctx.strokeText(label,tx,ty);ctx.fillText(label,tx,ty);
  };
  // (while recording, the arrow is where the camera is now)
  if(!state.recording)marker(first,parseInt(first.frame)===0?'Start':'First position',tone('--good'));
  if(!state.recording)marker(last,parseInt(last.frame)===state.frames-1?'Finish':'Last position',tone('--warn'),true);
  const replayId=timeline[cursor]?.id, selected=!droneView&&replay&&posesByFrame.get(replayId);
  const selectedScreen=selected&&project(selected.xyz);
  if(selectedScreen){
    const [x,y]=selectedScreen, estimate=estimateOf(selected);
    ctx.strokeStyle=estimate?routeStyles[estimate].color:tone('--mark');
    ctx.lineWidth=3;ctx.beginPath();ctx.arc(x,y,9,0,Math.PI*2);ctx.stroke();
  }
}
function fitMapView(){
  if(!canvas.clientWidth||!canvas.clientHeight)return false;
  const samples=[];
  for(const layer of graphLayers()){
    if(layer.line&&!layer.poses)for(const point of layer.line)samples.push(point);
    if(layer.points?.length){
      for(let i=0;i<layer.points.length;i+=Math.max(1,Math.floor(layer.points.length/2000)))samples.push(layer.points[i]);
    }
    for(const face of layer.mesh?.patches||[])samples.push(...face.vertices);
    if(layer.solid)for(const v of layer.solid.vertices)samples.push(v);
    if(layer.splats)for(let i=0;i<layer.splats.xyz.length;i+=3*Math.max(1,Math.floor(layer.splats.order.length/2000)))samples.push(layer.splats.xyz.subarray(i,i+3));
  }
  // (an end extended from the last speed is a guess that can run far off)
  for(const pose of displayedPoses())if(pose.source!=='extrapolated')samples.push(pose.xyz);
  if(!samples.length) return false;
  // The room without its few stray points: those beyond the middle 98% on any axis don't decide the view.
  const min=[],max=[];
  for(let i=0;i<3;i++){
    const sorted=samples.map(p=>p[i]).sort((a,b)=>a-b),skip=Math.floor(sorted.length*.01);
    min[i]=sorted[skip];max[i]=sorted[sorted.length-1-skip];
  }
  centre=min.map((n,i)=>(n+max[i])/2);
  let halfWidth=0,halfHeight=0;
  for(const p of samples){
    if(p.length>=3&&[0,1,2].some(i=>p[i]<min[i]||p[i]>max[i]))continue;
    const x=p[0]-centre[0],y=p[1]-centre[1],z=p[2]-centre[2];
    halfWidth=Math.max(halfWidth,Math.abs(x*Math.cos(yaw)-y*Math.sin(yaw)));
    halfHeight=Math.max(halfHeight,Math.abs(z*Math.cos(pitch)+(x*Math.sin(yaw)+y*Math.cos(yaw))*Math.sin(pitch)));
  }
  const w=canvas.clientWidth,h=canvas.clientHeight;
  extent=Math.max(1e-5,2.2*Math.min(w,h)*Math.max(halfWidth/w,halfHeight/h));
  zoom=1;
  panX=panY=0;
  return true;
}
function showMap(m) {
  const sameMap=m && model && m.run===model.run && m.units===model.units &&
    m.feature_index && m.feature_index===model.feature_index;
  if(!sameMap){loadCorrection(m);if(editingLevel)editOrientation(false,false);}
  else if(!editingLevel&&JSON.stringify(m.level_by_floor)!==JSON.stringify(model.level_by_floor))loadCorrection(m);   // (its surfaces found the floor)
  const walkChanged=m?.run!==model?.run, live=!!state?.recording;
  model=m;
  // While a walk is recorded there is no pipeline: its live map is drawn as it is.
  if(live)scene={layers:m?[{type:'Camera map',source:'live',port:'map',points:m.points,poses:m.poses}]:[],feeds:[],replayViews:[],panels:[]};
  posesByFrame=new Map(knownPoses().map(p=>[p.frame,p]));
  updateViewControls();
  updateGaps();
  updateReplayRoute();
  $('estimate').disabled=$('continuous').disabled=!m;
  renderNumbers();
  if(live){if(!sameMap)fitMapView();}
  else{
    // Another walk opens its result; a rebuilt map of the same walk keeps the graph being edited.
    if(walkChanged)restorePipeline(state.run);
    else if(m && !pipelineRunning)refreshPipeline(sameMap);
  }
  draw();
}
function renderNumbers(){
  const m=model,rows=!m?[['Photos',(state?.frames||0).toLocaleString()]]:[['Photos',state.frames.toLocaleString()],
    ['Placed in the map',(m.registered_views??m.poses.length)+' / '+m.views],['Positions with recovered ones',m.poses.length.toLocaleString()],
    ['3D landmarks',m.points.length.toLocaleString()],['Reprojection error',m.mean_error_px+' px'],
    ['Size',m.units==='m'?(m.reference?'metres, from the marked distance':m.tof_scale?'metres, from the distance sensor':'metres'):'relative'],
    ['Level',m.level_by_hand?'by hand':m.level_by_floor?'the floor':isLevelled(correction)?'by hand':m.gravity_aligned?'IMU'+(m.up_fit?' ±'+m.up_fit.uncertainty_deg+'°':''):m.level_status||'not level'],
    ['Walk',m.run]];
  $('numbers').replaceChildren(...rows.flatMap(([k,v])=>{const a=document.createElement('dt'),b=document.createElement('dd');a.textContent=k;b.textContent=v;return [a,b];}));
}
canvas.onpointerdown=e=>{
  if(e.button!==0 || drag || (droneView && !droneCamera()))return;
  drag={id:e.pointerId,x:e.clientX,y:e.clientY};
  canvas.setPointerCapture(e.pointerId);
};
canvas.onpointermove=e=>{
  if(drag?.id!==e.pointerId)return;
  const dx=e.clientX-drag.x, dy=e.clientY-drag.y;
  drag.x=e.clientX;
  drag.y=e.clientY;
  if(droneView){
    droneYaw=(droneYaw+dx*.008)%(2*Math.PI);
    dronePitch=Math.max(-Math.PI/2,Math.min(Math.PI/2,dronePitch+dy*.008));
  }else if(e.metaKey || e.altKey){
    panX+=dx;
    panY+=dy;
  }else{
    $('mapHelp').hidden=true;
    yaw+=dx*.008;
    pitch=Math.max(-Math.PI/2,Math.min(Math.PI/2,pitch+dy*.008));
  }
  draw();
};
canvas.onpointerup=canvas.onpointercancel=canvas.onlostpointercapture=e=>{
  if(drag?.id===e.pointerId)drag=null;
};
canvas.onwheel=e=>{
  e.preventDefault();
  const change=Math.exp(-e.deltaY*.002);
  if(droneView)droneZoom=Math.max(.65,Math.min(4,droneZoom*change));
  else zoom=Math.max(.15,Math.min(12,zoom*change));
  draw();
};
new ResizeObserver(draw).observe(canvas);
// What the server says, twice a second (app.js polls) and after every action. A room's recording and map are read when
// its screen shows them (app.js mapWanted): the list of rooms never waits for them.
let updating=null;
function update(){return updating??=readState().finally(()=>{updating=null;});}
async function refresh(){if(updating)await updating.catch(()=>{});return update();}
async function readState(){
  const s=await (await fetch(API+'/state')).json(); state=s;
  screenState(s);
  if(!mapWanted())return;
  const run=s.recording?null:s.run;
  if(run!==timelineRun){
    pauseReplay();
    clearGapEvidence();
    const response=run&&await fetch(API+'/timeline?'+new URLSearchParams({run}));
    if(response&&!response.ok)return;                      // (another walk was opened meanwhile: the next read has it)
    timeline=response?await response.json():[];
    timelineRun=run; displayedFrame=null; cursor=0;
    updateGaps();
    updateReplayRoute();
    $('timeline').max=timeline.at(-1)?.ms||0;
    $('timeline').value=0;
    replay=timeline.length>0;
    refreshReplay();
  }
  if(s.version!==version) {
    const m=s.hasMap?await(await fetch(API+'/survey.json')).json():null;
    if(m&&m.run!==s.run)return;
    resetTracking(); showMap(m); version=s.version;
    refreshReplay();
  }
  updatePipelineButton();
  showFollowed(s);
}
// Do something on the server; what went wrong is said under the bar. Resolves to its answer, or null.
async function act(key,body={}) {
  if(active){await active;}
  let done;active=new Promise(resolve=>{done=resolve;});
  try{
    const r=await fetch(API+'/'+key,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const v=await r.json(); if(!r.ok)throw Error(v.error);
    problem(''); await refresh();
    return v;
  }catch(e){problem(e instanceof TypeError?'The survey server didn\'t answer.':e.message);return null;}
  finally{active=false;done();}
}
// The camera on the live map, while recording: where it was last placed, red once the picture stops matching.
function showFollowed(s){
  if(!s.recording)return;
  const f=s.following,next=f?.xyz?{xyz:f.xyz,rotation:f.rotation,lost:f.state==='lost'}:null;
  if(JSON.stringify(next)!==JSON.stringify(estimate)){estimate=next;draw();}
}
function resetTracking(){
  generation++;tracking=false;estimate=null;$('continuous').textContent='Keep finding';
  $('matches').hidden=true;$('tracking').textContent='';draw();
}
async function locate(){
  if(estimating||!state||!model)return;
  estimating=true;const token=generation,source=$('source').value;
  try{
    const r=await fetch(API+'/locate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({
      run:state.run,source,frame:parseInt(timeline[cursor]?.id),minimum:+$('minimum').value})});
    const q=await r.json();if(token!==generation)return;
    if(!r.ok||q.version!==version)throw Error(q.error||'The map changed');
    const img=new Image();img.src='data:image/jpeg;base64,'+q.image;await img.decode();if(token!==generation)return;
    estimate=q;draw();const el=$('matches');el.width=img.naturalWidth;el.height=img.naturalHeight;
    const c=el.getContext('2d');el.hidden=false;c.drawImage(img,0,0);
    c.fillStyle=tone('--good');for(const [x,y] of q.pixels||[])c.fillRect(x-2,y-2,4,4);
    $('tracking').textContent=q.status+': '+q.inliers+' of '+q.matches+' matches agree';
  }catch(e){if(token===generation){resetTracking();$('tracking').textContent=e.message;}}
  finally{estimating=false;}
}
$('estimate').onclick=locate;$('continuous').onclick=()=>{tracking=!tracking;$('continuous').textContent=tracking?'Stop':'Keep finding';if(tracking)locate();};
setInterval(()=>{if(tracking&&!document.hidden)locate();},750);
$('source').onchange=resetTracking;
// Files of the Gaussian map the viewer shows, including non-default training variants.
function gaussianUrl(file){
  return API+'/gaussian-artifact?'+new URLSearchParams({run:model.run,index:activeGaussian?.index||model.feature_index,variant:activeGaussian?.variant||'',file});
}
let clearanceReport=null, clearanceKey='';
const clearanceStates={
  fits:{label:'Fits observed space',get color(){return tone('--good');}},
  conflict:{label:'Obstacle conflict',get color(){return tone('--bad');}},
  unknown:{label:'Unknown space',get color(){return tone('--warn');}},
  missing:{label:'No reliable pose',get color(){return tone('--muted');}}
};
function envelopeRadius(){
  const body=$('bodyRadius'), margin=$('clearanceMargin');
  if(!body.value || !margin.value || !body.validity.valid || !margin.validity.valid)return null;
  return (body.valueAsNumber+margin.valueAsNumber)/100;
}
function clearanceState(row,radius){
  if(!row)return 'missing';
  if(row.obstacle_m!==null && row.obstacle_m<=radius)return 'conflict';
  return row.observed_m>radius?'fits':'unknown';
}
function syncClearance(){
  if(!clearanceReport || timelineRun!==model?.run)return;
  const frame=timeline[cursor], radius=envelopeRadius();
  if(!frame)return;
  $('clearanceSeek').value=frame.ms;
  const info=$('clearanceReading');
  if(radius===null){info.textContent='Enter a positive body radius and a nonnegative margin within the shown limits.';return;}
  const row=clearanceReport.frames[frame.id], result=clearanceStates[clearanceState(row,radius)];
  let detail=clock(frame.ms/1000)+' · '+result.label;
  if(row){
    detail+=' · '+row.pose+' pose · nearest occupied cell '+
      (row.obstacle_m===null?'unavailable':Math.round(row.obstacle_m*100)+' cm')+
      ' · observed free radius '+Math.round(100*Math.min(row.observed_m,row.obstacle_m??Infinity))+' cm';
  }
  info.textContent=detail;
}
function paintClearanceTrack(){
  const plot=$('clearancePlot'), width=plot.clientWidth;
  if(!width || !clearanceReport || !timeline.length || timelineRun!==model?.run)return;
  const radius=envelopeRadius(), d=devicePixelRatio, duration=timeline.at(-1).ms||1;
  plot.width=Math.ceil(width*d);plot.height=Math.ceil(plot.clientHeight*d);
  $('clearanceSeek').max=duration;
  const counts={fits:0,conflict:0,unknown:0,missing:0};
  const legend=$('clearanceCounts');
  legend.replaceChildren();
  if(radius===null){syncClearance();return;}
  const paint=plot.getContext('2d');
  for(let i=0;i<timeline.length;i++){
    const frame=timeline[i], state=clearanceState(clearanceReport.frames[frame.id],radius);
    const begin=i?(timeline[i-1].ms+frame.ms)/2:0;
    const end=i+1<timeline.length?(frame.ms+timeline[i+1].ms)/2:duration;
    paint.fillStyle=clearanceStates[state].color;
    paint.fillRect(begin/duration*plot.width,0,Math.max(1,(end-begin)/duration*plot.width),plot.height);
    counts[state]++;
  }
  for(const [state,count] of Object.entries(counts)){
    const item=document.createElement('span');
    item.style.color=clearanceStates[state].color;
    item.textContent=clearanceStates[state].label+' · '+count;
    legend.append(item);
  }
  syncClearance();
}
async function refreshClearance(){
  const open=model && activeGaussian && !$('clearancePanel').hidden && $('clearancePanel').open;
  const key=open?gaussianUrl('clearance-v1/report.json')+'&version='+state.version:'';
  if(clearanceKey===key)return;
  clearanceKey=key;clearanceReport=null;
  $('clearanceControls').hidden=true;
  if(!key)return;
  const status=$('clearanceStatus');
  status.textContent='Opening clearance map…';
  try{
    const response=await fetch(key);
    if(clearanceKey!==key)return;
    if(response.status===404){
      status.textContent='Build Free space first.';return;
    }
    if(!response.ok)throw Error('Could not load clearance data.');
    const data=await response.json();
    if(clearanceKey!==key)return;
    clearanceReport=data;
    status.textContent=data.views+' camera views · '+data.placed_ranges.toLocaleString()+' / '+
      data.valid_ranges.toLocaleString()+' valid '+data.range_source+' readings placed · '+
      (100*data.voxel_m).toFixed(1)+' cm cells · '+data.scale_source+
      (data.scale_check_error==null?'':' ('+Math.round(data.scale_check_error*100)+'% median range discrepancy on scale check)')+
      ' · '+data.mount;
    $('clearanceGrid').href=gaussianUrl('clearance-v1/grid.npz');
    $('clearanceControls').hidden=false;
    paintClearanceTrack();draw();
  }catch(error){if(clearanceKey===key){status.textContent=error.message;clearanceKey='';}}
}
function drawClearanceEnvelope(project,screenScale){
  if(!clearanceReport || !replay || timelineRun!==model?.run)return;
  const radius=envelopeRadius(), row=clearanceReport.frames[timeline[cursor]?.id];
  if(!row || radius===null)return;
  const point=project(row.xyz);
  if(!point)return;
  const color=clearanceStates[clearanceState(row,radius)].color;
  ctx.save();ctx.strokeStyle=color;ctx.fillStyle=color+'40';ctx.lineWidth=3;
  ctx.beginPath();ctx.arc(point[0],point[1],Math.max(4,radius*screenScale/clearanceReport.scale),0,2*Math.PI);
  ctx.fill();ctx.stroke();ctx.restore();
}
$('clearancePanel').ontoggle=()=>{refreshClearance();paintClearanceTrack();draw();};
for(const id of ['bodyRadius','clearanceMargin'])$(id).oninput=()=>{paintClearanceTrack();draw();};
$('clearanceSeek').oninput=()=>{pauseReplay();replay=true;seek($('clearanceSeek').valueAsNumber);};
new ResizeObserver(paintClearanceTrack).observe($('clearancePlot'));

let evidenceKey='', evidenceTicket=0, evidenceRows=[], shownRays=[];

function selectTofRays(){
  const filter=$('tofRayFilter').value;
  shownRays=evidenceRows.filter(r=>filter==='all' || (r.validation && (filter!=='miss' || !r.hit)));
  $('tofRayFrame').replaceChildren(new Option('Choose a frame',''),...shownRays.map(r=>
    new Option('Frame '+parseInt(r.frame)+' · '+(r.hit?'hit':'miss')+' · '+r.measured_m.toFixed(2)+' m',r.frame)));
  for(const id of ['tofRayFrame','tofPrev','tofNext'])$(id).disabled=!shownRays.length;
  syncTofReading(); draw();
}

function syncTofReading(){
  if(!evidenceKey || $('tofEvidenceControls').hidden)return;
  const id=replay && timeline[cursor]?.id;
  const row=shownRays.find(r=>r.frame===id);
  $('tofRayFrame').value=row?.frame||'';
  const detail=$('tofRayDetail');
  if(!shownRays.length){detail.textContent='No readings match this filter.';return;}
  if(!row){detail.textContent='Choose a reading to see its recorded photo and beam.';return;}
  let info='Frame '+parseInt(id)+' · '+(row.validation?'validation':'comparison set')+' · measured '+row.measured_m.toFixed(2)+' m';
  if(!row.hit)info+=' · ray misses the mesh';
  else if(row.mesh_m!=null){
    const diff=row.mesh_m-row.measured_m;
    info+=' · first mesh hit '+row.mesh_m.toFixed(2)+' m · '+Math.abs(100*diff).toFixed(1)+' cm '+(diff>=0?'beyond':'before')+' the return';
  }else info+=' · ray intersects the mesh';
  detail.textContent=info;
}

async function refreshTofEvidence(){
  const enabled=model && activeGaussian && $('tofEvidence').open;
  const key=enabled?gaussianUrl('tof-evidence.json')+'&'+new URLSearchParams({mesh:activeMesh||'mesh-v1',version:state.version}):'';
  if(evidenceKey===key)return;
  evidenceKey=key;
  const ticket=++evidenceTicket;
  evidenceRows=[]; shownRays=[];
  $('tofEvidenceControls').hidden=true; $('tofRayDetail').textContent='';
  if(!enabled)return;
  $('tofEvidenceStatus').textContent='Checking recorded ranges against the saved mesh…';
  try{
    const response=await fetch(key);
    if(!response.ok)throw Error(await response.text());
    const {summary,readings}=await response.json();
    if(ticket!==evidenceTicket)return;
    evidenceRows=readings;
    const held=readings.filter(r=>r.validation), misses=held.filter(r=>!r.hit);
    const scale=summary.units==='m'?'metric map':summary.candidate_metres_per_unit?
      'provisional scale '+summary.candidate_metres_per_unit.toFixed(3)+' m/unit':'unscaled map';
    $('tofEvidenceStatus').textContent=misses.length+' misses / '+held.length+' validation rays · '+readings.length+
      ' paired, registered readings · '+summary.beam+' · '+scale+'. '+
      (summary.reason||'Orange diamonds mark missed rays, teal dots mark returns on rays that hit. A white cross marks the selected mesh intersection.');
    $('tofEvidenceControls').hidden=!readings.length;
    selectTofRays();
  }catch(error){
    if(ticket!==evidenceTicket)return;
    $('tofEvidenceStatus').textContent=error.message;
    evidenceKey='';
  }
}

function drawTofEvidence(project,cameraPoint,projectCamera,camera,near){
  const current=replay && timeline[cursor]?.id;
  ctx.save();
  function marker(row,selected){
    const end=row.endpoint && project(row.endpoint);
    const color=row.hit?tone('--src-tlm'):tone('--drag');
    if(selected && row.endpoint){
      const beam=camera?clipNear([row.origin,row.endpoint].map(cameraPoint),near,false).map(projectCamera):[project(row.origin),end];
      if(beam.length===2){
        ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(...beam[0].slice(0,2));ctx.lineTo(...beam[1].slice(0,2));ctx.stroke();
      }
    }
    if(end){
      const [x,y]=end, r=selected?7:row.hit?2.8:4.5;
      ctx.fillStyle=color;ctx.strokeStyle=tone('--viewport');ctx.lineWidth=1.3;ctx.beginPath();
      if(row.hit)ctx.arc(x,y,r,0,Math.PI*2);
      else{ctx.moveTo(x,y-r);ctx.lineTo(x+r,y);ctx.lineTo(x,y+r);ctx.lineTo(x-r,y);ctx.closePath();}
      ctx.fill();ctx.stroke();
      if(selected){ctx.strokeStyle=tone('--ink');ctx.beginPath();ctx.arc(x,y,r+3,0,Math.PI*2);ctx.stroke();}
    }
    const hit=selected && row.intersection && project(row.intersection);
    if(hit){
      const [x,y]=hit;
      ctx.beginPath();ctx.moveTo(x-5,y);ctx.lineTo(x+5,y);ctx.moveTo(x,y-5);ctx.lineTo(x,y+5);
      ctx.strokeStyle=tone('--viewport');ctx.lineWidth=4;ctx.stroke();ctx.strokeStyle=tone('--ink');ctx.lineWidth=2;ctx.stroke();
    }
  }
  // Draw misses and the selected frame last so they stay visible in dense clusters.
  for(const hit of [true,false])for(const row of shownRays)if(row.hit===hit && row.frame!==current)marker(row,false);
  const selected=shownRays.find(r=>r.frame===current);
  if(selected)marker(selected,true);
  ctx.restore();
}

function jumpToTofFrame(id){
  const frame=timeline.find(f=>f.id===id);
  if(!frame || timelineRun!==model?.run)return;
  replay=true;
  jumpToEndpoint(frame);
}
function stepTofReading(forward){
  const id=timeline[cursor]?.id||'';
  const row=forward?(shownRays.find(r=>r.frame>id)||shownRays[0]):
    (shownRays.findLast(r=>r.frame<id)||shownRays.at(-1));
  if(row)jumpToTofFrame(row.frame);
}
$('tofEvidence').ontoggle=()=>{refreshTofEvidence();draw();};
$('tofRayFilter').onchange=selectTofRays;
$('tofRayFrame').onchange=()=>jumpToTofFrame($('tofRayFrame').value);
$('tofPrev').onclick=()=>stepTofReading(false);
$('tofNext').onclick=()=>stepTofReading(true);

$('gaussianTestFrame').onchange=()=>gaussianPair();
function gaussianPair(){
  const frame=$('gaussianTestFrame').value;
  if(!frame)return;
  $('gaussianPhoto').src=gaussianUrl('reference/'+frame);
  $('gaussianRender').src=gaussianUrl('renders/'+frame.replace('.jpg','.png'));
}
function updateViewControls(){
  const none=!model||!timeline.length;
  if(none)droneView=false;
  $('viewCamera').disabled=none;
  $('viewOrbit').setAttribute('aria-pressed',!droneView);$('viewCamera').setAttribute('aria-pressed',droneView);
  $('mapHelp').textContent=droneView?'Drag to look around':'Drag to turn, ⌘ drag to move, scroll to zoom';
}
// Orbit the room, or stand where the camera stood at the timeline's photo.
function setDroneView(on){
  if(on===droneView)return;
  droneView=on;
  if(on){
    if(editingLevel)editOrientation(false,false);
    replay=true;droneZoom=1;droneYaw=dronePitch=0;
  }
  refreshReplay();
}
$('viewOrbit').onclick=()=>setDroneView(false);
$('viewCamera').onclick=()=>setDroneView(true);
$('recenterDrone').onclick=()=>{
  droneYaw=dronePitch=0;
  draw();
};
function setOverview(angle,pitchAngle){
  droneView=false;
  updateViewControls();
  yaw=angle;
  pitch=pitchAngle;
  fitMapView();
  draw();
}
const presets={top:[0,Math.PI/2],bottom:[0,-Math.PI/2],front:[Math.PI,0],
  back:[0,0],side:[-Math.PI/2,0],left:[Math.PI/2,0],iso:[-Math.PI/4,Math.asin(1/Math.sqrt(3))]};
$('resetView').onclick=()=>setOverview(...presets.iso);
for(const name of ['persp','ortho'])$(name).onclick=()=>{
  droneView=false;orbitPerspective=name==='persp';updateViewControls();draw();
};
const gizmoNodes=[];
for(const [axis,sides,color] of [[0,['left','side'],'var(--ax-x)'],[1,['back','front'],'var(--ax-y)'],[2,['bottom','top'],'var(--ax-z)']]){
  for(const sign of [-1,1]){
    const svg=tag=>document.createElementNS('http://www.w3.org/2000/svg',tag);
    const group=svg('g'),line=svg('line'),circle=svg('circle'),label=svg('text'),title=svg('title');
    const axisName=(sign>0?'+':'−')+'XYZ'[axis];
    title.textContent='Look from '+axisName;
    group.setAttribute('role','button');group.setAttribute('tabindex','0');group.setAttribute('aria-label',title.textContent);
    line.setAttribute('stroke',color);line.setAttribute('stroke-width','2');
    line.setAttribute('x1','42');line.setAttribute('y1','42');
    circle.setAttribute('r','7.5');circle.style.fill=sign>0?color:'var(--panel)';circle.style.stroke=color;
    label.textContent=sign>0?'XYZ'[axis]:'';
    group.append(title,line,circle,label);$('axisGizmo').append(group);
    group.onclick=()=>setOverview(...presets[sides[sign>0?1:0]]);
    group.onkeydown=e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();group.onclick();}};
    gizmoNodes.push({axis,sign,group,line,circle,label});
  }
}
function updateAxisGizmo(axes){
  $('persp').setAttribute('aria-pressed',droneView||orbitPerspective);
  $('ortho').setAttribute('aria-pressed',!droneView&&!orbitPerspective);
  const ordered=gizmoNodes.slice().sort((a,b)=>b.sign*axes[2][b.axis]-a.sign*axes[2][a.axis]);
  ordered.forEach(({axis,sign,group,line,circle,label},index)=>{
    const x=42+31*sign*axes[0][axis],y=42+31*sign*axes[1][axis];
    line.setAttribute('x2',x);line.setAttribute('y2',y);
    circle.setAttribute('cx',x);circle.setAttribute('cy',y);
    label.setAttribute('x',x);label.setAttribute('y',y);
    const svg=$('axisGizmo');
    if(svg.children[index]!==group)svg.insertBefore(group,svg.children[index]);
  });
}
$('range').onclick=async()=>{try{const r=await fetch(API+'/range',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({address:Number($('address').value)})});
const q=await r.json();$('reading').textContent=r.ok?'Raw reading '+q.raw+' (about cm). Check it against a wall you have measured.':q.error;}catch(e){$('reading').textContent=e.message;}};
$('balloonCut').oninput=()=>{
  const percent=$('balloonCut').value;
  $('balloonCutValue').value=percent+'%';
  $('balloonCut').setAttribute('aria-valuetext',percent+' percent of balloon height');
  for(const layer of graphLayers())if(layer.cut!=null)layer.cut=+percent;
  draw();
};
let rightKey='';
function timingText(t){
  if(!t)return '';
  const stages=Object.entries(t.stages||{}).map(([name,seconds])=>name+' '+seconds.toFixed(2)+' s');
  return [t.seconds.toFixed(2)+' s total',t.frames?Math.round(1000*t.seconds/t.frames)+' ms/frame · '+(t.frames/t.seconds).toFixed(1)+' fps':'',...stages].filter(Boolean).join(' · ');
}
// The surface patches a mesh layer shows now: during replay, those built by the replay frame (for surfaces that grow
// over a walk), and each cut at the height cut. Drawing and Create LiftLab map both use this.
function shownPatches(layer){
  const mesh=layer.mesh;
  if(!mesh?.patches?.length)return [];
  const timed=mesh.patches.some(p=>p.first!=null);
  const frame=timed && replay && $('surfaceTime').checked && timeline[cursor]?.id;
  const visible=frame ? mesh.patches.filter(p=>p.first<=frame).concat(
    mesh.retired.filter(p=>p.first<=frame && frame<p.until)) : mesh.patches;
  const cutPercent=Number(layer.cut??0);
  if(mesh.heightRange && mesh.heightRange.up!==correction[2]){
    let min=Infinity,max=-Infinity;
    for(const face of mesh.patches)for(const v of face.vertices){
      const z=dot3(correction[2],v);min=Math.min(min,z);max=Math.max(max,z);
    }
    mesh.heightRange={min,max,up:correction[2]};
  }
  const cut=mesh.heightRange && cutPercent>0
    ? mesh.heightRange.max-(mesh.heightRange.max-mesh.heightRange.min)*cutPercent/100 : null;
  return visible.flatMap(p=>{
    const outer=cut===null?p.vertices:clipHeight(p.vertices,cut,true,false,correction[2]);
    return outer.length<3?[]:[{p,outer,holes:p.holes||[]}];
  });
}
function refreshDisplayedPath(){
  posesByFrame=new Map(knownPoses().map(p=>[p.frame,p]));
  updateReplayRoute();updateGaps();refreshReplay();
}
function comparisonUrl(method,frame){
  const query=depthQuery();
  const endpoint=method==='photo'?API+'/depth-input.jpg?':API+'/frame-depth.png?';
  return endpoint+new URLSearchParams({...query,method,frame});
}
function refreshComparison(frame){
  const enabled=replay&&$('compareFrames').checked;
  $('leftSourceLabel').textContent=enabled?'Left':'Show';
  for(const id of ['comparisonRight','wipe','wipeLine','rightChoice'])$(id).hidden=!enabled;
  if(!enabled||!frame||!depthQuery().index){rightKey='';return;}
  const url=comparisonUrl($('rightSource').value,frame.id);
  if(rightKey===url)return;
  rightKey=url;
  $('rightMissing').hidden=true;
  $('rightPhoto').style.visibility='hidden';
  $('rightPhoto').src=url;
}
$('rightPhoto').onload=()=>{$('rightPhoto').style.visibility='';$('rightMissing').hidden=true;};
$('rightPhoto').onerror=()=>{$('rightMissing').hidden=false;};
$('compareFrames').onchange=()=>{displayedFrame=null;refreshReplay();};
$('rightSource').onchange=()=>refreshComparison(timeline[cursor]);
$('wipe').oninput=()=>$('wipe').parentElement.style.setProperty('--split',$('wipe').value+'%');
let profileKey='', profileTick=0;
async function refreshProfile(){
  const panel=$('profilePanel'), query=depthQuery();
  if(!panel.open||!replay||!query.index)return;
  const key=query.run+'/'+query.index;
  if(key===profileKey&&Date.now()-profileTick<15000)return;
  const body=$('timingTable');
  if(key!==profileKey)body.textContent='Reading timings…';
  profileKey=key;profileTick=Date.now();
  const rows=await Promise.all(Array.from($('frameMethod').options).slice(1).map(async opt=>{
    try{
      const res=await fetch(API+'/frame-depth-status?'+new URLSearchParams({...query,method:opt.value}));
      const data=await res.json(), t=data.timing||data.benchmark;
      return {name:opt.text,t,kind:data.timing?'Build':'Benchmark'};
    }catch{return {name:opt.text};}
  }));
  if(profileKey!==key)return;
  const table=document.createElement('table');
  const header=table.createTHead().insertRow();
  for(const title of ['Method / stages','Frames','Total','ms/frame','fps']){
    const th=document.createElement('th');th.textContent=title;header.append(th);
  }
  const tbody=table.createTBody();
  for(const {name,t,kind} of rows){
    const row=tbody.insertRow();
    const cell=row.insertCell();
    if(!t?.frames){cell.textContent=name;const blank=row.insertCell();blank.colSpan=4;blank.textContent='Timing unavailable';continue;}
    const details=document.createElement('details'),summary=document.createElement('summary');
    details.open=Array.from(body.querySelectorAll('details[open] > summary')).some(item=>item.textContent===name);
    summary.textContent=name;details.append(summary);
    for(const [stage,seconds] of Object.entries(t.stages)){
      const line=document.createElement('div');
      line.textContent=stage+' · '+seconds.toFixed(2)+' s'+
        (['Infer frames and write arrays','Render and save'].includes(stage)?' · '+Math.round(seconds*1000/t.frames)+' ms/frame':'');
      details.append(line);
    }
    cell.append(details);
    for(const value of [kind+' · '+t.frames,t.seconds.toFixed(2)+' s',Math.round(t.seconds*1000/t.frames),(t.frames/t.seconds).toFixed(1)]){
      row.insertCell().textContent=value;
    }
  }
  body.replaceChildren(table);
}
$('profilePanel').ontoggle=refreshProfile;
let depthStatusKey='', depthPollTime=0, frameDepthStatus={};
function depthQuery(){
  return {run:timelineRun||'',index:model?.run===timelineRun ? model.feature_index||'' : '',method:$('frameMethod').value||'photo'};   // (until the methods are read, the photo)
}
function describeFrameDepth(){
  const {method,index}=depthQuery(), info=$('frameDepthStatus'), build=$('buildFrameDepth');
  const timing=frameDepthStatus.timing||frameDepthStatus.benchmark;
  $('depthTiming').textContent=method==='photo'||!timing?'':(frameDepthStatus.benchmark&&!frameDepthStatus.timing?'Benchmark · '+timing.frames+' photos · ':'')+timingText(timing);
  if(method==='photo'){
    const results=Object.values(frameDepthStatus);
    const available=results.filter(row=>row.available);
    const missing=available.some(row=>!row.complete&&!row.running);
    build.hidden=!index||!missing;
    build.disabled=!!state?.busy;
    build.textContent='Make the missing depth';
    const running=Object.keys(frameDepthStatus).filter(key=>frameDepthStatus[key].running).map(key=>
      Array.from($('frameMethod').options).find(option=>option.value===key)?.text);
    info.textContent=results.length ? available.filter(row=>row.complete).length+' of '+available.length+' depth methods ready'+
      (running.length?', making '+running.join(', '):'') : '';
    return;
  }
  build.textContent='Make depth for every photo';
  build.hidden=!index||frameDepthStatus.saved===timeline.length;
  build.disabled=!!state?.busy||frameDepthStatus.running||frameDepthStatus.available===false;
  const scale=method==='apple'?'Estimated metres · yellow near, purple 8 m+':'Relative depth · colours scaled per frame';
  const pose=frameDepthStatus.poses?.[timeline[cursor]?.id];
  info.textContent=!index?'Build the map first':
    [scale,frameDepthStatus.saved==null?'':frameDepthStatus.saved+' / '+timeline.length+' ready',pose,frameDepthStatus.running?'Working':'',frameDepthStatus.available===false?'Build Photoreal first':method==='gaussian'?'Black: no surface':''].filter(Boolean).join(' · ');
}
async function pollFrameDepth(){
  const query=depthQuery(), key=new URLSearchParams(query).toString();
  if(key!==depthStatusKey){depthStatusKey=key;depthPollTime=0;frameDepthStatus={};}
  describeFrameDepth();
  if(!query.index||(frameDepthStatus.total===timeline.length&&frameDepthStatus.saved===timeline.length)||Date.now()-depthPollTime<2500)return;
  depthPollTime=Date.now();
  try{
    const res=await fetch(API+'/frame-depth-status?'+new URLSearchParams({...query,method:query.method==='photo'?'all':query.method}));
    if(!res.ok)return;
    const next=await res.json();
    if(key!==depthStatusKey)return;
    const retry=next.saved!==frameDepthStatus.saved&&!$('depthMissing').hidden;
    const newlyComplete=next.saved===timeline.length && frameDepthStatus.saved!==next.saved;
    frameDepthStatus=next; describeFrameDepth();
    if(retry){displayedFrame=null;refreshReplay();}
  }catch{}
}
$('frameMethod').onchange=()=>{displayedFrame=null;refreshReplay();};
$('buildFrameDepth').onclick=()=>{const query=depthQuery();return act('build-frame-depth',{...query,method:query.method==='photo'?'all':query.method});};
$('replayImage').onerror=()=>{if(replay){$('replayImage').style.visibility='hidden';$('depthMissing').hidden=false;}};
$('replayImage').onload=()=>{$('replayImage').style.visibility='';$('depthMissing').hidden=true;};
const inspectingDepth=()=>!$('inspectPanel').hidden&&$('depthPanel').open;
$('depthPanel').ontoggle=()=>{
  setPhotoSize($('depthPanel').open);
  if(!$('depthPanel').open){$('frameMethod').value='photo';$('compareFrames').checked=false;}   // (closed, the photo is a photo again)
  displayedFrame=null;refreshReplay();
};
function updateCamera(){
  refreshComparison(timeline[cursor]);
  if(replay&&inspectingDepth()){pollFrameDepth();refreshProfile();}
  $('replayPanel').hidden=$('photoInset').hidden=!replay;
}
function setPhotoSize(large){
  $('photoInset').classList.toggle('large',large);
  $('photoSize').setAttribute('aria-pressed',large);$('photoSize').textContent=large?'Smaller':'Larger';
}
$('photoSize').onclick=()=>setPhotoSize(!$('photoInset').classList.contains('large'));
$('replayImage').onclick=$('photoSize').onclick;
let timelineMarks=[];                                     // [{ms, label}]: the two ends of a distance (app.js)
function drawTimeline(){
  const plot=$('timelinePlot'), width=plot.clientWidth, height=plot.clientHeight;
  if(!width||!timeline.length)return;
  const d=devicePixelRatio;
  plot.width=width*d;plot.height=height*d;
  const g=plot.getContext('2d');g.scale(d,d);
  const duration=Math.max(1,timeline.at(-1).ms);
  const x=ms=>ms/duration*width;
  // Each photo colours the time until the next one, so the line has no holes that mean nothing.
  for(const [i,frame] of timeline.entries()){
    const pose=posesByFrame.get(frame.id),left=x(frame.ms),right=i+1<timeline.length?x(timeline[i+1].ms):width;
    g.fillStyle=timelineTone(pose,estimateOf(pose));
    g.fillRect(left,height/2-3,Math.max(1,right-left+.5),6);
  }
  g.font='11px system-ui';g.textAlign='center';g.textBaseline='top';
  for(const mark of timelineMarks){
    const at=Math.min(width-6,Math.max(6,x(mark.ms)));
    g.fillStyle=tone('--ink');g.fillRect(at-1,2,2,height-4);g.fillText(mark.label,at+(at>width-14?-8:8),0);
  }
  const at=Math.min(width-1.5,Math.max(1.5,x(timeline[cursor].ms)));
  g.fillStyle=tone('--ink');g.fillRect(at-1.5,0,3,height);
}
new ResizeObserver(drawTimeline).observe($('timelinePlot'));
function replaySnapshot(){
  const frame=timeline[cursor];
  return frame?{frameId:frame.id,index:cursor,timeMs:frame.ms}:null;
}
function showReplayBinding(){
  const el=$('codeCursor');
  const frame=replaySnapshot();
  el.textContent=$('bindReplay').checked?(frame?'Current cursor · '+JSON.stringify(frame):'No replay frame is loaded'):'Cursor disabled for this node';
}
function refreshReplay(){
  showReplayBinding();
  syncClearance();
  syncTofReading();
  updateViewControls();
  updateCamera();
  const frame=timeline[cursor];
  if(!replay||!frame){draw();return;}
  const query=depthQuery();
  const compare=$('compareFrames').checked;
  const key=[timelineRun,frame.id,query.method,query.index,compare].join('/');
  if(displayedFrame!==key){
    displayedFrame=key;
    $('replayImage').style.visibility='hidden';
    $('depthMissing').hidden=true;
    if((query.method==='photo'&&!compare)||query.index){
      $('replayImage').src=compare?comparisonUrl(query.method,frame.id):(query.method==='photo'?API+'/recorded.jpg?':API+'/frame-depth.png?')+new URLSearchParams({...query,frame:frame.id});
    }else{
      $('replayImage').removeAttribute('src');
      $('depthMissing').hidden=false;
    }
  }
  const now=clock(frame.ms/1000);
  $('frameNo').textContent=now+' / '+clock(timeline.at(-1).ms/1000);
  $('timeline').setAttribute('aria-valuetext',now);
  const shown=posesByFrame.get(frame.id), hasPose=!estimateOf(shown)&&shown;
  $('photoTime').textContent='Photo at '+now;
  $('photoTime').title='Photo '+parseInt(frame.id)+(frame.tof_m!=null?', distance '+frame.tof_m.toFixed(2)+' m':', no distance reading')+(frame.gyro?'':', no motion reading');
  $('timelineStatus').textContent=estimateOf(shown)?routeSource[shown.source]:hasPose
    ? (hasPose.method==='depth_track'?'This photo was placed from depth':hasPose.method==='aligned_window'?'This photo was placed with its neighbours':hasPose.method?'This photo was placed from nearby ones':'This photo is in the map')
    : !model?'':model.sampled_frames?.includes(frame.id)
      ? 'This photo was tried and didn\'t fit the map'
      : 'This photo has no position';
  $('inspectGap').disabled=!model?.feature_index||!!hasPose||!!roomOf(state?.run)?.building;
  sizeMoved();
  drawTimeline();draw();
}
function seek(ms){
  let left=0,right=timeline.length-1;
  while(left<right){
    const mid=Math.floor((left+right)/2);
    if(timeline[mid].ms<ms)left=mid+1;else right=mid;
  }
  const previous=timeline[left-1];
  const next=previous&&ms-previous.ms<timeline[left].ms-ms?left-1:left;
  if(cursor!==next){cursor=next;resetTracking();clearGapEvidence();}
  $('timeline').value=ms;
  refreshReplay();
}
function pauseReplay(){
  cancelAnimationFrame(animation);animation=0;$('play').classList.remove('playing');$('play').setAttribute('aria-label','Play');
}
$('timeline').oninput=()=>{pauseReplay();seek(+$('timeline').value);};
function jumpToEndpoint(frame){
  pauseReplay();
  seek(frame.ms);
}
$('play').onclick=()=>{
  if(animation){pauseReplay();return;}
  if(cursor===timeline.length-1)seek(0);
  const begin=performance.now()-timeline[cursor].ms;
  $('play').classList.add('playing');$('play').setAttribute('aria-label','Pause');
  const tick=now=>{
    const end=timeline.at(-1).ms;
    const ms=Math.min(end,now-begin);
    if(ms>=end){seek(end);pauseReplay();return;}
    if(ms>=timeline[cursor].ms+40)seek(ms);
    animation=requestAnimationFrame(tick);
  };
  animation=requestAnimationFrame(tick);
};
function updateGaps(){
  const mapped=new Set(knownPoses().filter(p=>!estimateOf(p)).map(p=>p.frame));
  gapRanges=[];
  if(model){
    let start=null;
    for(let i=0;i<=timeline.length;i++){
      if(i===timeline.length||mapped.has(timeline[i].id)){
        if(start!==null&&i-start>=2)
          gapRanges.push({first:timeline[start],last:timeline[i-1],count:i-start});
        start=null;
      }else if(start===null)start=i;
    }
  }
  $('nextGap').hidden=!gapRanges.length;
  $('gapCount').textContent=gapRanges.length||'';
  $('gapList').replaceChildren(...gapRanges.map(gap=>{
    const row=document.createElement('button'),time=document.createElement('span'),count=document.createElement('small');
    row.type='button';row.className='row';time.textContent=clock(gap.first.ms/1000)+' to '+clock(gap.last.ms/1000);
    count.textContent=gap.count+' photos';row.append(time,count);
    row.onclick=()=>{pauseReplay();seek(gap.first.ms);};return row;
  }));
}
$('nextGap').onclick=()=>{
  const now=timeline[cursor].ms,next=gapRanges.find(gap=>gap.first.ms>now)||gapRanges[0];
  pauseReplay();seek(next.first.ms);
};
function clearGapEvidence(){
  gapRequest++;
  $('gapEvidence').hidden=true;
}
$('inspectGap').onclick=async()=>{
  const token=++gapRequest, frame=parseInt(timeline[cursor].id);
  const output=$('gapEvidence');output.hidden=false;output.textContent='Checking…';
  try{
    const response=await fetch(API+'/locate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({
      run:state.run,source:'replay',frame,minimum:12})});
    const data=await response.json();
    if(!response.ok)throw Error(data.error);
    if(token!==gapRequest)return;
    output.textContent=data.matches<12?data.matches+' matches with the map: 12 are needed to try a position'
      :data.inliers+' of '+data.matches+' matches agree: '+(data.status==='Located'?'it can be placed':'not enough to place it');
  }catch(e){if(token===gapRequest)output.textContent=e.message;}
};
