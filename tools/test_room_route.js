'use strict';
const assert=require('node:assert/strict');
const {roomPlanner,readRoomGrid}=require('../js/room-route.js');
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
assert.equal(roomPlanner(grid,0).plan(a,b).distance,10);
assert.throws(()=>roomPlanner(grid,1).plan(a,b),/No route/);
for(let z=1;z<=3;z++)for(let y=0;y<=2;y++)grid.cells[id(4,y,z)]=1;
assert.equal(roomPlanner(grid,1).plan(a,b).distance,10);
grid.cells.fill(1);
for(let y=0;y<7;y++)for(let z=0;z<2;z++)grid.cells[id(4,y,z)]=2;
p=roomPlanner(grid,1);
const climb=p.plan(a,b);
assert.equal(climb.distance,8);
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
