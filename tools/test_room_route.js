'use strict';
const assert=require('node:assert/strict');
const {roomPlanner,roomClearance,readRoomGrid}=require('../js/room-route.js');
const grid={n:[9,7,5],origin:[-4,-3,1],res:1,cells:new Uint8Array(315).fill(1)};
const id=(x,y,z)=>x+9*(y+7*z);
const a=id(1,3,2), b=id(7,3,2);
let p=roomPlanner(grid,1);
assert.deepEqual(p.plan(a,b).waypoints,[[-2.5,.5,3.5],[3.5,.5,3.5]]);
assert.deepEqual(p.plan(a,a).turns,[a]);
assert.throws(()=>p.plan(0,b),/clear/);
for(let z=0;z<5;z++)for(let y=0;y<7;y++)grid.cells[id(4,y,z)]=2;
assert.throws(()=>roomPlanner(grid,0).plan(a,b),/No route/);
grid.cells[id(4,1,2)]=0;
assert.throws(()=>roomPlanner(grid,0).plan(a,b),/No route/);
grid.cells[id(4,1,2)]=1;
assert.equal(roomPlanner(grid,0).plan(a,b).distance.toFixed(3),(2*Math.hypot(3,2)).toFixed(3));   // (straight to the hole in the wall, straight on from it)
assert.throws(()=>roomPlanner(grid,1).plan(a,b),/No route/);
for(let z=1;z<=3;z++)for(let y=0;y<=2;y++)grid.cells[id(4,y,z)]=1;
assert.equal(roomPlanner(grid,1).plan(a,b).distance.toFixed(3),(2*Math.hypot(1,2)+4).toFixed(3));   // (a cell off the wall, through the middle of the hole)
grid.cells.fill(1);
for(let y=0;y<7;y++)for(let z=0;z<2;z++)grid.cells[id(4,y,z)]=2;
p=roomPlanner(grid,1);
const climb=p.plan(a,b);
assert.ok(climb.distance>6&&climb.distance<7,String(climb.distance));
assert.ok(climb.waypoints.some(v=>v[2]===4.5));
assert.ok(climb.turns.every(i=>p.free[i]));
// The clearance is a ball: something off at a corner of the cube round it is far enough away, straight ahead it isn't.
const open={n:[9,9,9],origin:[0,0,0],res:.1,cells:new Uint8Array(729).fill(1)},at=(x,y,z)=>x+9*(y+9*z);
open.cells[at(7,7,7)]=2;
assert.equal(roomPlanner(open,.35).free[at(4,4,4)],1);                 // (.43 m to the near corner of that cell)
assert.equal(roomPlanner(open,.44).free[at(4,4,4)],0);
open.cells[at(7,7,7)]=1;open.cells[at(7,4,4)]=2;
assert.equal(roomPlanner(open,.35).free[at(4,4,4)],0);                 // (.25 m to its face)
assert.equal(roomPlanner(open,.25).free[at(4,4,4)],1);
assert.equal(roomPlanner(open,.25).free[at(1,4,4)],0);                 // (the map's edge counts as something)
// Among random boxes: the shortest way comes out near the straight one, every point of it keeps its distance, and turns
// only where it has to. What can't be reached is told apart, and the nearest clear spot in reach is found.
{
  const n=[40,34,14],res=.1,cells=new Uint8Array(n[0]*n[1]*n[2]).fill(1),g={n,origin:[0,0,0],res,cells},cell=(x,y,z)=>x+n[0]*(y+n[1]*z);
  let q=11;const rnd=k=>(q=(q*48271)%2147483647)%k,solid=[];
  for(let k=0;k<14;k++){const x=rnd(36),y=rnd(30),w=2+rnd(5),d=2+rnd(5),h=4+rnd(10);for(let z=0;z<Math.min(h,n[2]);z++)for(let v=y;v<Math.min(y+d,n[1]);v++)for(let u=x;u<Math.min(x+w,n[0]);u++)cells[cell(u,v,z)]=2;}
  for(let z=0;z<n[2];z++)for(let y=0;y<n[1];y++)for(let x=0;x<n[0];x++)if(cells[cell(x,y,z)]!==1)solid.push([x,y,z]);
  const far=roomClearance(g,.3),P=roomPlanner(g,.25,{far}),own=roomPlanner(g,.25),clear=[];assert.deepEqual(P.free,own.free);   // (a field made for more is the same for less)
  P.free.forEach((v,i)=>v&&clear.push(i));let flown=0;
  for(let k=0;k<40;k++){
    const s=clear[rnd(clear.length)],e=clear[rnd(clear.length)];
    if(P.partOf(s)!==P.partOf(e)){assert.throws(()=>P.plan(s,e),/No route/);const near=P.nearest(P.metres(e),s);assert.equal(P.partOf(near),P.partOf(s));continue;}
    const r=P.plan(s,e),direct=Math.hypot(...P.metres(s).map((v,i)=>v-P.metres(e)[i]));flown++;
    assert.ok(r.distance>=direct-1e-9);if(P.straight(s,e))assert.equal(r.turns.length,s===e?1:2);
    for(let i=1;i<r.waypoints.length;i++)for(let t=0;t<=1;t+=.1){const at=r.waypoints[i-1].map((v,j)=>v+(r.waypoints[i][j]-v)*t);   // (within half a cell's diagonal of a checked centre)
      for(const c of solid)assert.ok(Math.hypot(...at.map((v,j)=>Math.max(c[j]*res-v,0,v-(c[j]+1)*res)))>.25-.09,'too close');}
  }
  assert.ok(flown>20);
  const some=clear[5];assert.equal(P.nearest(P.metres(some)),some);assert.equal(P.nearest([-9,-9,-9],-1,1),-1);
  // Dear cells are gone round while that is short enough, and gone through when it isn't
  const plain={n:[30,20,5],origin:[0,0,0],res:.1,cells:new Uint8Array(3000).fill(1)},rug=(y0,y1)=>plain.cells.map((v,i)=>{const x=i%30,y=Math.floor(i/30)%20;return x>=12&&x<18&&y>=y0&&y<y1?1:0;}),from=2+30*(10+20*2),onto=27+30*(10+20*2);
  const across=r=>roomPlanner(plain,0,{dear:r}).plan(from,onto),round=across(rug(7,20)),over=across(rug(0,20));
  assert.ok(round.turns.length>2&&round.distance>2.5&&round.distance<2.9&&round.waypoints.some(p=>p[1]<.7),JSON.stringify(round.waypoints));assert.equal(over.turns.length,2);
  // Over open ground nothing is under the map; may says which cells a route can use at all
  const flat={n:[20,20,20],origin:[0,0,0],res:.1,cells:new Uint8Array(8000).fill(1)};
  assert.equal(roomPlanner(flat,.4).free[10+20*(10+20*1)],0);
  const low=roomPlanner(flat,.4,{far:roomClearance(flat,.4,true),may:flat.cells.map((v,i)=>i>=400?1:0)});assert.deepEqual([0,1,2].map(z=>low.free[10+20*(10+20*z)]),[0,1,1]);
}
// Row and layer copies may overlap their own output.
const bytes=Buffer.alloc(48);
bytes.write('DFMP');bytes.writeUInt32LE(1,4);bytes.writeFloatLE(.25,8);
for(const offset of [24,28,32])bytes.writeUInt32LE(2,offset);
bytes.set([1,1,2,1,3,2,4,4],36);
assert.deepEqual([...readRoomGrid(bytes,()=>0).cells],[1,2,1,2,1,2,1,2]);
assert.throws(()=>readRoomGrid(bytes,()=>1),/damaged/);
bytes[43]=5;
assert.throws(()=>readRoomGrid(bytes,()=>0),/damaged/);
console.log('Room routes passed');
