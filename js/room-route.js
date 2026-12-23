'use strict';

// Same x-fastest grid as Room Survey. Import locally, without
// going through the legacy Pi file receiver.
function readRoomGrid(bytes, checksum) {
  const fail = () => { throw Error('Invalid or damaged Room Survey navigation map.'); };
  const d = new DataView(bytes.buffer, bytes.byteOffset, bytes.length), end = bytes.length - 4;
  if (end < 36 || d.getUint32(0) !== 0x44464d50 || d.getUint32(4,true) !== 1 ||
      d.getUint32(end,true) !== (checksum(bytes.subarray(0,end)) >>> 0)) fail();
  const res = d.getFloat32(8,true), origin = [12,16,20].map(i=>d.getFloat32(i,true));
  const n = [24,28,32].map(i=>d.getUint32(i,true)), size = n[0]*n[1]*n[2];
  if (!size || size > 524288 || !(res > 0) || ![res,...origin].every(Number.isFinite)) fail();
  const cells = new Uint8Array(size);
  let i = 36, at = 0;
  while (i < end) {
    const kind = bytes[i++], back = kind === 3 ? n[0] : kind === 4 ? n[0]*n[1] : 0;
    let count = 0, shift = 0, b;
    do {
      if (i >= end || shift > 21) fail();
      b = bytes[i++]; count += (b & 127) * 2**shift; shift += 7;
    } while (b & 128);
    if (kind > 4 || !count || at < back || at+count > size) fail();
    for (; count; count--,at++) cells[at] = back ? cells[at-back] : kind;
  }
  if (at !== size) fail();
  return {res,origin,n,cells};
}

// How far each cell's centre is from the nearest cell that isn't known free (the whole of that cell; past the map's edge
// too): squared, in cells, and told apart up to `most` metres. The squared distance adds up axis by axis, so three passes
// find it. open: what is under the map is no obstacle (the ground, for a drone that may fly low over it).
function roomClearance({res,n,cells}, most, open=false) {
  const stride = [1,n[0],n[0]*n[1]], size = cells.length, reach = Math.floor(most/res+0.5), step = Float32Array.from({length:reach+1},(_,j)=>j&&(j-0.5)**2);
  let far = Float32Array.from(cells,v=>v===1?1e9:0);
  for (let k=0;k<3;k++) {
    const s=stride[k], len=n[k], next=new Float32Array(size), under=open&&k===2?1e9:0;
    for (let base=0;base<size;base+=len*s) for (let a=base;a<base+s;a++) for (let j=0;j<len;j++) {
      let least=far[a+j*s];
      for (let q=1;q<=reach && step[q]<least;q++)
        least=Math.min(least,(j<q?under:far[a+(j-q)*s])+step[q],(j+q>=len?0:far[a+(j+q)*s])+step[q]);
      next[a+j*s]=least;
    }
    far=next;
  }
  return far;
}

// Moves from a cell to the 26 around it, each with its length and the cells it passes between: all of them have to be
// clear, so a route never cuts a corner.
const ROOM_MOVES = [];
for (let z=-1;z<=1;z++) for (let y=-1;y<=1;y++) for (let x=-1;x<=1;x++) if (x||y||z) {
  const by=[];
  for (const c of [0,z]) for (const b of [0,y]) for (const a of [0,x]) if ((a||b||c) && !by.some(v=>v[0]===a&&v[1]===b&&v[2]===c)) by.push([a,b,c]);
  ROOM_MOVES.push({d:[x,y,z],length:Math.hypot(x,y,z),by});
}

// Routes for a drone that needs `radius` metres clear all round. far: roomClearance of the same map, to that far at least
// (made here without it). may: the cells a route may use at all, 1 or 0 for each (without it, every one). dear: the cells
// better gone round, 1 or 0 for each: a way through them counts DEAR times its length.
const DEAR = 20;
function roomPlanner(grid, radius, {far=null, may=null, dear=null}={}) {
  const {res,origin,n,cells} = grid;
  if (!Number.isFinite(radius) || radius < 0) throw Error('Invalid clearance.');
  const stride = [1,n[0],n[0]*n[1]], size = cells.length;
  const xyz = i => stride.map((s,k)=>Math.floor(i/s)%n[k]);
  const metres = i => xyz(i).map((v,k)=>origin[k]+(v+0.5)*res);
  // A ball around the hub: however the drone tilts or turns, its farthest prop tip stays in it. Clear is a cell whose
  // centre is at least `radius` from every cell that isn't known free.
  const need = (radius/res)**2 - 1e-6, field = far || roomClearance(grid,radius);
  const free = Uint8Array.from(field,(v,i)=>cells[i]===1&&v>=need&&(!may||may[i])?1:0);

  // The parts of the clear space that hang together, numbered from 1
  let parts = null;
  function partOf(i) {
    if (!parts) {
      parts = new Int32Array(size); let count=0; const queue=new Int32Array(size);
      for (let a=0;a<size;a++) if (free[a] && !parts[a]) {
        let from=0, to=0; queue[to++]=a; parts[a]=++count;
        while (from<to) {
          const c=queue[from++], x=c%n[0], y=Math.floor(c/stride[1])%n[1], z=Math.floor(c/stride[2]);
          const visit=j=>{ if (free[j] && !parts[j]) { parts[j]=count; queue[to++]=j; } };
          if (x>0) visit(c-1); if (x<n[0]-1) visit(c+1); if (y>0) visit(c-stride[1]); if (y<n[1]-1) visit(c+stride[1]); if (z>0) visit(c-stride[2]); if (z<n[2]-1) visit(c+stride[2]);
        }
      }
    }
    return parts[i];
  }
  // The clear cell nearest to a point, in the part a cell is in (or in any), no farther than `most`; -1: none. rise: what
  // a metre up or down counts (less than 1: rather over something than beside it)
  function nearest(p, from=-1, most=Infinity, rise=1) {
    const part = from<0 ? 0 : partOf(from); let best=-1, d=(most/res)**2;
    const q=p.map((v,k)=>(v-origin[k])/res-0.5);
    for (let z=0,i=0;z<n[2];z++) {
      const dz=((z-q[2])*rise)**2; if (dz>d) { i+=stride[2]; continue; }
      for (let y=0;y<n[1];y++) {
        const dy=dz+(y-q[1])**2; if (dy>d) { i+=n[0]; continue; }
        for (let x=0;x<n[0];x++,i++) if (free[i]) { const e=dy+(x-q[0])**2; if (e<d && (!part || partOf(i)===part)) { d=e; best=i; } }
      }
    }
    return best;
  }
  // Whether the straight way between two cells stays clear, with no more than `most` of its cells among the dear ones
  function straight(a, b, ok=free, most=Infinity) {
    const p=xyz(a), q=xyz(b), d=q.map((v,k)=>v-p[k]), steps=Math.max(1,Math.ceil(Math.hypot(...d)*4));
    let last=-1, through=0;
    for (let s=0;s<=steps;s++) {
      const i=Math.floor(p[0]+d[0]*s/steps+0.5)+n[0]*(Math.floor(p[1]+d[1]*s/steps+0.5)+n[1]*Math.floor(p[2]+d[2]*s/steps+0.5));
      if (!ok[i]) return false;
      if (dear && i!==last && dear[i] && ++through>most) return false;
      last=i;
    }
    return true;
  }

  // The shortest way from cell to cell (A*; the straight-line rule for the 26 moves never overrates, so each cell is
  // settled once), then pulled tight: only the turns that are needed stay.
  function plan(start,goal) {
    if (!free[start] || !free[goal]) throw Error('Choose both points in clear space.');
    if (partOf(start)!==partOf(goal)) throw Error('No route through known free space at this clearance.');
    const target=xyz(goal), prev=new Int32Array(size).fill(-1), cost=new Float32Array(size).fill(Infinity), closed=new Uint8Array(size), heap=[];
    const moves=ROOM_MOVES.map(m=>({...m,to:m.d[0]+m.d[1]*stride[1]+m.d[2]*stride[2],by:m.by.map(v=>v[0]+v[1]*stride[1]+v[2]*stride[2])}));
    const left=(x,y,z)=>{ let a=Math.abs(x-target[0]),b=Math.abs(y-target[1]),c=Math.abs(z-target[2]),t; if(a<b){t=a;a=b;b=t;} if(b<c){t=b;b=c;c=t;} if(a<b){t=a;a=b;b=t;} return a+(Math.SQRT2-1)*b+(Math.sqrt(3)-Math.SQRT2)*c; };
    const before=(a,b)=>a.f<b.f || (a.f===b.f && a.g>b.g);
    const push=item=>{ let j=heap.length; while (j && before(item,heap[(j-1)>>1])) { heap[j]=heap[(j-1)>>1]; j=(j-1)>>1; } heap[j]=item; };
    const pop=()=>{
      const first=heap[0], last=heap.pop();
      if (heap.length) {
        let j=0;
        while (2*j+1<heap.length) {
          let c=2*j+1;
          if (c+1<heap.length && before(heap[c+1],heap[c])) c++;
          if (!before(heap[c],last)) break;
          heap[j]=heap[c]; j=c;
        }
        heap[j]=last;
      }
      return first.i;
    };
    cost[start]=0; push({i:start,g:0,f:left(...xyz(start))});
    while (heap.length) {
      const i=pop();
      if (closed[i]) continue;
      if (i===goal) break;
      closed[i]=1;
      const x=i%n[0], y=Math.floor(i/stride[1])%n[1], z=Math.floor(i/stride[2]);
      for (const m of moves) {
        const u=x+m.d[0], v=y+m.d[1], w=z+m.d[2];
        if (u<0||v<0||w<0||u>=n[0]||v>=n[1]||w>=n[2]) continue;
        const j=i+m.to, g=cost[i]+m.length*(dear?.[j]?DEAR:1);
        if (closed[j] || g>=cost[j]-1e-6 || !m.by.every(o=>free[i+o])) continue;
        cost[j]=g; prev[j]=i; push({i:j,g,f:g+left(u,v,w)});
      }
    }
    const cells=[goal]; while (cells.at(-1)!==start) cells.push(prev[cells.at(-1)]); cells.reverse();
    const turns=[start], through=[0]; for (const c of cells) through.push(through.at(-1)+(dear?.[c]?1:0));
    for (let i=0;i<cells.length-1;) { let j=cells.length-1; while (j>i+1 && !straight(cells[i],cells[j],free,through[j+1]-through[i])) j--; turns.push(cells[j]); i=j; }
    const waypoints=turns.map(metres);
    return {turns,waypoints,distance:waypoints.slice(1).reduce((s,p,i)=>s+Math.hypot(...p.map((v,k)=>v-waypoints[i][k])),0)};
  }
  return {plan,free,xyz,metres,partOf,nearest,straight};
}
if (typeof module !== 'undefined' && module.exports) module.exports={roomPlanner,roomClearance,readRoomGrid};
