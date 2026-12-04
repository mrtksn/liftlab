'use strict';

// Simulator only. The outer loop uses the simulated pose in World coordinates.
// The selected program remains responsible for stabilization and altitude.
function roomWorldVersion() { return terrain.ver + "/" + worldObjects.ver; }
function routeCell(grid,p) {
  const q=p.map((v,k)=>Math.floor((v-grid.origin[k])/grid.res));
  return q.every((v,k)=>v>=0 && v<grid.n[k]) ? q[0]+grid.n[0]*(q[1]+grid.n[1]*q[2]) : -1;
}
function routeUnavailable() {
  if (live.state!=='off') return 'Disconnect hardware to follow a simulated route.';
  if (S.crashed || !brt.ready) return 'Wait for the simulator to be ready.';
  if (!runtimeOn()) return brt.navOut?.fly && est.havePos && brt.pilot.phase==='flying' ? '' : 'Start a simulated flight with navigation and wait for hover.';
  const r=brt.rt;
  if (!r?.pi || !['forward','sideways','stop','moveTime','fwdSpeed','sideSpeed'].every(k=>k in r.knobs))
    return 'Following needs the Pi position-hold program with movement commands or the original navigation controller.';
  if (r.pi.panic || r.pi.stopped || r.pi.show[r.C.panel.pi.show.indexOf('holdState')]!==2)
    return 'Hover and engage Pi position hold first. Maintain altitude during the route.';
  return '';
}
function endRoomFlight(reason,hold=true) {
  const d=fleet.active, run=d?.routeRun;
  if (!run) return;
  d.routeRun=null; d.routeMessage=reason;
  if (live.state!=='off') return;
  if (run.rt) { if (run.rt===brt.rt) run.rt.routeCommand={stop:1}; }
  else if (hold && !runtimeOn() && est.havePos) pilotHold();
}
function startRoomFlight(grid,planner,route,version,radius) {
  const d=fleet.selected, why=routeUnavailable();
  if (why) return why;
  if (version!==roomWorldVersion() || radius!==mapperRadius()) return 'Reload the map after World or clearance changes.';
  if (routeCell(grid,S.p)!==route.turns[0]) return 'Choose Start at drone and select a destination.';
  const rt=runtimeOn()?brt.rt:null;
  if (rt && route.waypoints.some(p=>p[2]!==route.waypoints[0][2])) return 'This Pi program follows level routes only. Choose a route at one height.';
  d.routeRun={grid,planner,route,version,radius,rt,index:0,elapsed:0,next:0,settled:0};
  return '';
}
function stepRoomFlight(dt) {
  const d=fleet.active, run=d?.routeRun;
  if (!run) return;
  const {grid,planner,route,rt}=run;
  if (d!==fleet.selected || run.version!==roomWorldVersion() || run.radius!==mapperRadius() || rt!==(runtimeOn()?brt.rt:null))
    return endRoomFlight('Route stopped after a drone, map or controller change.');
  const why=routeUnavailable();
  const manual=[...pilot.held.keys()].some(k=>!rt || !['up','down'].includes(k));
  if (why || manual || brt.superView?.mode>=2) return endRoomFlight(why || 'Route stopped for pilot or supervisor control.');
  if (!(planner.trackingFree || planner.free)[routeCell(grid,S.p)]) return endRoomFlight('Stopped outside the planned clearance.');
  const p=route.waypoints[run.index], delta=p.map((v,k)=>v-S.p[k]);
  const tolerance=Math.max(.035,Math.min(.12,grid.res*.8));
  if (rt && Math.abs(delta[2])>grid.res) return endRoomFlight('Altitude changed. Restore hover and plan again.');
  run.elapsed+=dt;
  if (run.elapsed>90) return endRoomFlight('Waypoint timed out.');
  run.settled=Math.hypot(...(rt?delta.slice(0,2):delta))<tolerance && Math.hypot(...S.v)<.18 ? run.settled+dt : 0;
  if (run.settled>.25) {
    if (++run.index===route.waypoints.length) return endRoomFlight('Route complete. Holding position.');
    run.elapsed=run.next=run.settled=0;
    return;
  }
  if (!rt) {
    // The controller's local estimate can drift from World coordinates.
    // Send a bounded correction in its frame at the ground link's cadence.
    if (run.elapsed<run.next) return;
    run.next=run.elapsed+.18;
    const scale=Math.min(1,.45/Math.max(.001,Math.hypot(...delta)));
    // Offset the velocity error in the position loop as well. Limit the
    // correction when a noisy fix briefly disagrees with simulated motion.
    const gains=cfg.tuning?.pos || {kp:4,kd:3.6};
    const lag=clamp(gains.kd/Math.max(.01,gains.kp),0,1.5);
    [setpoint.x,setpoint.y,setpoint.z]=est.p.map((v,k)=>
      v+scale*delta[k]-.15*S.v[k]+clamp(lag*(est.v[k]-S.v[k]),-.6,.6));
    pilot.vref=[0,0,0];
    return;
  }
  if (run.elapsed<run.next) return;
  run.next=run.elapsed+.25;
  const R=qmat(S.q), yaw=Math.atan2(R[3],R[0]), c=Math.cos(yaw),s=Math.sin(yaw);
  const x=delta[0]-.55*S.v[0],y=delta[1]-.55*S.v[1];
  rt.routeCommand={forward:1,sideways:1,moveTime:.35,
    fwdSpeed:clamp(1.4*(c*x+s*y),-.5,.5),sideSpeed:clamp(1.4*(s*x-c*y),-.5,.5)};
}
// Deliver one pulse on an actual simulated Pi tick. Never mutate the panel
// sliders or the link's outgoing hardware controls.
function applyRoomCommand(R,kv) {
  const cmd=R.routeCommand;
  if (!cmd) return;
  R.routeCommand=null;
  if (live.state!=='off') return;
  R.C.panel.knobs.forEach((k,i)=>{if (Object.hasOwn(cmd,k.name)) kv[i]=cmd[k.name];});
}
