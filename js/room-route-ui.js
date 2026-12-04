'use strict';
const roomNavigation = (() => {
  const get = id => document.getElementById('route'+id);
  const canvas=get('Canvas'), ctx=canvas.getContext('2d'), slice=get('Slice');
  // Reserve space for tracking error around the planned centreline. The
  // stop check still enforces the full prop radius plus configured margin.
  const trackingMargin=.22;
  let marker=-1, owner, grid, planner, radius, source, version, points=[], route=null, request=0;
  function select() {
    const d=fleet.selected;
    get('Drone').textContent=d?fleetName(d):'';
    if (owner===d) return;
    floorMappingUI.select(d);
    request++;
    if (owner) {
      if (owner.routeRun) withDrone(owner,()=>endRoomFlight('Route stopped when selection changed.'));
      owner.preview={grid,planner,radius,source,version,points,route,z:slice.value,
        status:get('Status').textContent,description:get('Source').textContent};
    }
    owner=d;
    const saved=d?.preview || {};
    ({grid,planner,radius,source,version,points=[],route=null}=saved);
    get('Status').textContent=saved.status || '';
    get('Source').textContent=saved.description || '';
    get('Panel').hidden=!grid;
    if (grid) { sizeCanvas(); slice.value=saved.z; draw(); }
    mapper.el=null;
    if (d) mapperRender();
    refresh();
  }
  function refresh() {
    if (!owner || owner!==fleet.active) return;
    const run=owner.routeRun;
    const why=!grid?'Choose a map to plan a route.':version==null?'Survey coordinates need World alignment before flight.':
      version!==roomWorldVersion() || radius!==mapperRadius()?'Reload the snapshot after World or clearance changes.':routeUnavailable();
    get('Fly').disabled=!!run || !route || !!why;
    get('Stop').disabled=!run;
    get('Here').disabled=version==null || !!run;
    get('Flight').textContent=run?'Following point '+(run.index+1)+' of '+run.route.turns.length+' using simulated position.':
      [owner.routeMessage,why || 'Use Start at drone, then pick a destination. Following uses simulated position. Pi position hold follows level routes and needs pilot altitude control.'].filter(Boolean).join(' ');
  }
  function sizeCanvas() {
    const [nx,ny,nz]=grid.n;
    canvas.height=Math.max(120,Math.min(960,Math.round(480*ny/nx)));
    slice.max=nz-1;
  }
  const say = text => { get('Status').textContent=text; };
  const fmt = p => p.map(v=>v.toFixed(2)).join(', ');

  function draw() {
    const [nx,ny]=grid.n, z=Number(slice.value), w=canvas.width/nx, h=canvas.height/ny;
    get('Height').textContent=(grid.origin[2]+(z+0.5)*grid.res).toFixed(2)+' m';
    for (let y=0;y<ny;y++) for (let x=0;x<nx;x++) {
      const i=x+nx*(y+ny*z);
      ctx.fillStyle=planner.free[i]?'#d6e7ed':['#17212d','#687888','#ac4747'][grid.cells[i]];
      ctx.fillRect(x*w,(ny-1-y)*h,Math.ceil(w),Math.ceil(h));
    }
    const pos=i=>{const [x,y,k]=planner.xyz(i);return [(x+.5)*w,(ny-y-.5)*h,k];};
    if (route) for (let j=1;j<route.turns.length;j++) {
      const [x,y,k]=pos(route.turns[j-1]), [u,v,l]=pos(route.turns[j]);
      ctx.strokeStyle='#007e60'; ctx.lineWidth=4; ctx.setLineDash(k===z && l===z?[]:[6,5]);
      ctx.beginPath();
      if (k!==l) ctx.arc(x,y,6,0,2*Math.PI);
      else {ctx.moveTo(x,y);ctx.lineTo(u,v);}
      ctx.stroke();
    }
    points.forEach((i,j)=>{
      const [x,y,k]=pos(i);
      ctx.fillStyle=k===z?'#084fab':'#545084';
      ctx.beginPath();ctx.arc(x,y,12,0,2*Math.PI);ctx.fill();
      ctx.fillStyle='white';ctx.font='bold 16px sans-serif';ctx.textAlign='center';ctx.fillText('AB'[j],x,y+5);
    });
    if (version!=null && owner===fleet.active) {
      const i=marker=routeCell(grid,S.p);
      if (i>=0) {
        const [x,y,k]=pos(i);
        ctx.setLineDash([]);ctx.strokeStyle=k===z?'#ef9715':'#916947';ctx.lineWidth=3;
        ctx.beginPath();ctx.arc(x,y,15,0,2*Math.PI);ctx.stroke();
      }
    }
    get('Save').disabled=!route;
    refresh();
  }
  function clear() { endRoomFlight('Route cleared.'); owner.routeMessage=''; points=[];route=null;say('Select a clear start cell.');draw(); }
  function load(map,name,world=true) {
    request++;
    endRoomFlight("Map changed.");
    version=world?roomWorldVersion():null;
    if (!map) throw Error('No map available. Check the map reach or start the camera mapper.');
    radius=mapperRadius();
    planner=roomPlanner(map,radius+(world?trackingMargin:0));
    if (world) planner.trackingFree=roomPlanner(map,radius).free;
    grid=map;source=name;
    sizeCanvas();
    slice.value=Math.max(0,Math.min(grid.n[2]-1,Math.floor((1.5-grid.origin[2])/grid.res)));
    get('Source').textContent=name+' snapshot · '+grid.n.join(' × ')+' cells · '+grid.res.toFixed(3)+' m each · '+radius.toFixed(2)+' m clearance including margin'+(world?' + '+trackingMargin+' m tracking allowance':'')+'. Reload after changes.';
    get('Panel').hidden=false;clear();
  }
  function error(e) {
    endRoomFlight('Map unavailable.'); grid=planner=route=null; points=[]; refresh();
    get('Panel').hidden=true;get('Source').textContent='';say(e.message);
  }
  get('World').onclick=()=>{try {load(mapperBuild(S.p,false),'World');} catch(e){error(e);}};
  get('Seen').onclick=()=>{
    const st=mapper.st;
    if (st && (st.ver!==terrain.ver || st.objects!==worldObjects.ver)) return say('Camera grid is stale. Wait for a fresh observation.');
    try {load(st?.seen && st.map ? {...st.map,cells:st.map.cells.slice()} : null,'Simulated cameras');}
    catch(e){error(e);}
  };
  get('Open').onclick=()=>get('File').click();
  get('File').onchange=async e=>{
    const file=e.target.files[0]; if (!file) return;
    e.target.value='';
    const ticket=++request;
    try {
      if (file.size>4000000) throw Error('Map file too large.');
      const bytes=new Uint8Array(await file.arrayBuffer());
      if (ticket===request) load(readRoomGrid(bytes,crc32),file.name,false);
    } catch(err){if(ticket===request) error(err);}
  };
  slice.oninput=draw;
  get('Clear').onclick=clear;
  get('Here').onclick=()=>{
    const i=routeCell(grid,S.p);
    if (!planner.free[i]) return say('The drone is outside clear space. Hover inside the map first.');
    clear();slice.value=planner.xyz(i)[2];pick(i);
  };
  get('Fly').onclick=()=>{
    if (!route || version==null) return;
    owner.routeMessage=startRoomFlight(grid,planner,route,version,radius);
    refresh();
  };
  get('Stop').onclick=()=>{endRoomFlight('Route stopped.');refresh();};
  canvas.onclick=e=>{
    const rect=canvas.getBoundingClientRect(), [nx,ny]=grid.n;
    const x=Math.floor((e.clientX-rect.left)*nx/rect.width), y=ny-1-Math.floor((e.clientY-rect.top)*ny/rect.height);
    const i=x+nx*(y+ny*Number(slice.value));
    pick(i);
  };
  function pick(i) {
    if (owner.routeRun) return say('Stop the route before changing points.');
    owner.routeMessage='';
    if (!planner.free[i]) {say('That cell lacks known clearance. Pick a light cell.');return;}
    if (points.length===2) points=[];
    points.push(i);route=null;
    const a='A ('+fmt(planner.metres(points[0]))+')';
    if (points.length===1) say(a+' m. Choose the destination.');
    else {
      try {
        route=planner.plan(...points);
        const heights=route.waypoints.map(p=>p[2]);
        let low=Infinity,high=-Infinity;
        for (const h of heights) {low=Math.min(low,h);high=Math.max(high,h);}
        say(a+' → B ('+fmt(planner.metres(i))+') m · '+route.distance.toFixed(2)+' m · '+route.turns.length+' points · height '+low.toFixed(2)+'–'+high.toFixed(2)+' m.');
      } catch(err){say(err.message+' Pick a new start to retry.');}
    }
    draw();
  };
  get('Save').onclick=()=>{
    if (!route) return;
    const data={version:1,source,frame:'map XYZ, Z up',cell_m:grid.res,origin_m:grid.origin,
      clearance_m:radius,tracking_margin_m:version==null?0:trackingMargin,distance_m:route.distance,waypoints_m:route.waypoints};
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}));
    a.download='room-route.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
  };
  setInterval(()=>{
    if (!owner || owner!==fleet.active || document.getElementById('paneNavigation').hidden) return;
    if (grid && version!=null && marker!==routeCell(grid,S.p)) draw(); else refresh();
  },300);
  return {select};
})();
