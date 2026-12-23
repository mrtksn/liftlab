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

function roomPlanner({res,origin,n,cells}, radius) {
  if (!Number.isFinite(radius) || radius < 0) throw Error('Invalid clearance.');
  const stride = [1,n[0],n[0]*n[1]], size = cells.length;
  const xyz = i => stride.map((s,k)=>Math.floor(i/s)%n[k]);
  const metres = i => xyz(i).map((v,k)=>origin[k]+(v+0.5)*res);
  // A ball around the hub: however the drone tilts or turns, its farthest prop tip stays in it. Clear is a cell whose
  // centre is at least `radius` from every cell that isn't known free (the whole of that cell; outside the map too).
  // The squared distance adds up axis by axis, so three passes find it.
  const need = (radius/res)**2 - 1e-6, reach = Math.floor(radius/res+0.5), step = Float32Array.from({length:reach+1},(_,j)=>j&&(j-0.5)**2);
  let far = Float32Array.from(cells,v=>v===1?1e9:0);
  for (let k=0;k<3;k++) {
    const s=stride[k], len=n[k], next=new Float32Array(size);
    for (let base=0;base<size;base+=len*s) for (let a=base;a<base+s;a++) for (let j=0;j<len;j++) {
      let least=far[a+j*s];
      for (let q=1;q<=reach && step[q]<least;q++)
        least=Math.min(least,(j<q?0:far[a+(j-q)*s])+step[q],(j+q>=len?0:far[a+(j+q)*s])+step[q]);
      next[a+j*s]=least;
    }
    far=next;
  }
  const free = Uint8Array.from(far,(v,i)=>cells[i]===1&&v>=need?1:0);

  // Six face neighbours keep the swept envelope inside checked cells.
  // Manhattan distance is consistent, so each cell is expanded at most once.
  function plan(start,goal) {
    if (!free[start] || !free[goal]) throw Error('Choose both points in clear space.');
    const target=xyz(goal), prev=new Int32Array(size).fill(-1), cost=new Int32Array(size).fill(-1);
    const closed=new Uint8Array(size), heap=[];
    const before=(a,b)=>a.f<b.f || (a.f===b.f && a.g>b.g);
    function push(i,g,parent) {
      cost[i]=g; prev[i]=parent;
      const p=xyz(i), item={i,g,f:g+p.reduce((h,v,k)=>h+Math.abs(v-target[k]),0)};
      let j=heap.length;
      while (j && before(item,heap[(j-1)>>1])) { heap[j]=heap[(j-1)>>1]; j=(j-1)>>1; }
      heap[j]=item;
    }
    function pop() {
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
    }
    push(start,0,-1);
    while (heap.length) {
      const i=pop();
      if (closed[i]) continue;
      if (i===goal) {
        const turns=[i];
        for (let j=i;prev[j]>=0;j=prev[j]) {
          const p=prev[j];
          if (prev[p]<0 || j-p!==p-prev[p]) turns.push(p);
        }
        turns.reverse();
        return {turns,waypoints:turns.map(metres),distance:cost[i]*res};
      }
      closed[i]=1;
      const p=xyz(i);
      for (let k=0;k<3;k++) for (const sign of [-1,1]) {
        const j=i+sign*stride[k];
        if (p[k]+sign<0 || p[k]+sign>=n[k] || !free[j] || closed[j]) continue;
        if (cost[j]<0 || cost[i]+1<cost[j]) push(j,cost[i]+1,i);
      }
    }
    throw Error('No route through known free space at this clearance.');
  }
  return {plan,free,xyz,metres};
}
if (typeof module !== 'undefined' && module.exports) module.exports={roomPlanner,readRoomGrid};
