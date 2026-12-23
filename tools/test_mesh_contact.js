#!/usr/bin/env node
'use strict';
// Triangle meshes as solids (js/part-geometry.js): a part pressed into one is pushed back out the way it came, however
// long it was inside; the cells a big mesh is looked up by change no answer; a room that shuts its inside in is known.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const sub=(a,b)=>a.map((v,i)=>v-b[i]),add=(a,b)=>a.map((v,i)=>v+b[i]),scl=(a,s)=>a.map(v=>v*s),dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],nrm=a=>Math.hypot(...a);
const G=vm.createContext({console,sub,add,scl,dot,nrm,unit:a=>scl(a,1/nrm(a)),crs:(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]});
vm.runInContext(fs.readFileSync(path.join(__dirname,'../js/part-geometry.js'),'utf8'),G);

// A box as triangles, each side split into n × n squares; `inward` turns its faces round; `skip` leaves squares out.
function box(lo,hi,n=1,inward=false,skip=()=>false){
  const out=[];
  for(let k=0;k<3;k++)for(const side of [0,1])for(let i=0;i<n;i++)for(let j=0;j<n;j++){
    const u=(k+1)%3,v=(k+2)%3,p=(a,b)=>{const q=[0,0,0];q[k]=side?hi[k]:lo[k];q[u]=lo[u]+(hi[u]-lo[u])*a/n;q[v]=lo[v]+(hi[v]-lo[v])*b/n;return q;};
    if(skip(k,side,i,j))continue;
    const c=[p(i,j),p(i+1,j),p(i+1,j+1),p(i,j+1)];if(!side!==inward)c.reverse();
    out.push(...c[0],...c[1],...c[2],...c[0],...c[2],...c[3]);
  }
  return out;
}
// A part on a contact spring, dropped on a slab: it comes to rest on top, and is never pushed into it.
for(const n of [1,12])for(const r of [0,.02]){
  const slab=G.collisionMesh(box([0,0,0],[1,1,.2],n));assert(slab.closed);
  let p=[.41,.46,.3],v=0,prev,low=1;const h=5e-4;
  for(let i=0;i<6000;i++){
    const c=G.meshContact(p,r,slab,prev);prev=p.slice();let a=-9.81;
    if(c){assert(c.n[2]>.99,'pushed into the slab at step '+i);a+=Math.max(0,3000*c.depth-20*v);}
    v+=a*h;p=[p[0],p[1],p[2]+v*h];low=Math.min(low,p[2]);
  }
  assert(Math.abs(p[2]-(.2+r))<.006,'rests at '+p[2]);assert(low>.15,'sank to '+low);
}
// Fast through something thin: back out the side it came from.
const sheet=G.collisionMesh(box([0,0,0],[1,1,.002],1)),through=G.meshContact([.4,.45,-.01],0,sheet,[.4,.45,.01]);
assert(through&&through.n[2]>0&&through.depth>.009);

// A room as a survey sends it: a shell seen from inside, in an outer box. Free inside, solid between, shut.
const inner=box([.15,.15,.15],[4.15,3.15,2.65],14,true),room=[...inner,...box([0,0,0],[4.3,3.3,2.8])],mesh=G.collisionMesh(room);
assert(mesh.closed&&G.meshCells(mesh)&&G.meshShuts(mesh));
assert(!G.meshInside(mesh,[2,1.5,1])&&G.meshInside(mesh,[.07,1.5,1])&&G.meshInside(mesh,[2,1.5,2.75])&&!G.meshInside(mesh,[-.1,1.5,1]));
const wall=G.meshContact([.2,1.5,1],.1,mesh);assert(wall&&wall.n[0]>.999&&Math.abs(wall.depth-.05)<1e-9);
// With a doorway through both walls its inside is not shut in; an open mesh has none.
const house=G.collisionMesh(box([0,0,0],[4,3,2.5],14,false,(k,side,i,j)=>k===0&&side===1&&i===6&&j<9));
assert(!house.closed&&!G.meshShuts(house)&&!G.meshInside(house,[2,1.5,1]));
const block=G.collisionMesh(box([0,0,0],[1,1,1],14));assert(block.closed&&G.meshShuts(block));   // (solid all through: nothing gets out)
assert.equal(G.meshCells(G.collisionMesh(box([0,0,0],[1,1,1],2))),null);                         // (a small one does without cells)

// Parts of a solid that touch along an edge leave it a solid; a sheet drawn from both sides has no inside.
const touching=G.collisionMesh([...box([0,0,0],[1,1,1]),...box([1,1,0],[2,2,1])]);
assert(touching.closed&&G.meshInside(touching,[.5,.5,.5])&&G.meshInside(touching,[1.5,1.5,.5])&&!G.meshInside(touching,[1.5,.5,.5]));
const side=(k,s)=>k!==0||s!==0,both=G.collisionMesh([...box([0,0,0],[1,1,1],3,false,side),...box([0,0,0],[1,1,1],3,true,side)]);
assert(!both.closed&&!G.meshInside(both,[.001,.5,.5]));

// The cells change no answer.
let seed=7;const rnd=()=>{seed=(seed*1103515245+12345)%2147483648;return seed/2147483648;};
const plain={...mesh,cells:null};let touched=0;
for(let i=0;i<4000;i++){
  const p=i%2?mesh.lo.map((v,k)=>v-.05+rnd()*(mesh.hi[k]-v+.1)):[.15+(rnd()-.5)*.04,.2+rnd()*2.9,.2+rnd()*2.4],q=p.map(v=>v+(rnd()-.5)*.05),r=rnd()*.06;
  assert.equal(G.meshInside(mesh,p),G.meshRayInside(plain,p),'inside at '+p);
  const a=G.meshContact(p,r,mesh,i%3?q:undefined),b=G.meshContact(p,r,plain,i%3?q:undefined);
  assert.equal(!!a,!!b,'contact at '+p);if(a){touched++;assert(Math.abs(a.depth-b.depth)<1e-9&&nrm(sub(a.n,b.n))<1e-9,'contact at '+p);}
}
assert(touched>500);
// Nor does what a point remembers: wandering by the surface slowly and fast, resting, thrown elsewhere, from one mesh to
// another. A point that rests near a surface and touches nothing asks for nothing.
const other=G.collisionMesh(box([0,0,0],[2,3,1],8));touched=0;
for(let w=0;w<60;w++){
  const memo={},step=[0,.0005,.01,.08][w%4],r=w%3?0:.03;let p=[.15+(rnd()-.5)*.3,.2+rnd()*2.6,.2+rnd()*2],was;
  for(let s=0;s<80;s++){
    const m=s%40>35?other:mesh,a=G.meshContact(p,r,m,was,memo),b=G.meshContact(p,r,m,was);
    assert.equal(!!a,!!b,'remembered at '+p);if(a){touched++;assert(Math.abs(a.depth-b.depth)<1e-9&&nrm(sub(a.n,b.n))<1e-9,'remembered at '+p);}
    was=p;p=p.map(v=>v+(rnd()-.5)*step);if(rnd()<.02){p=p.map(v=>v+(rnd()-.5)*.6);if(rnd()<.5)was=undefined;}
  }
}
assert(touched>300,'touched '+touched);
{const memo={},p=[.22,1.4,1.2],real=G.meshInside;let asked=0;G.meshInside=(...a)=>{asked++;return real(...a);};
 for(let s=0;s<50;s++)assert.equal(G.meshContact(p,0,mesh,p,memo),null);G.meshInside=real;assert(asked<=1,'asked '+asked);}
console.log('Mesh contacts passed');
