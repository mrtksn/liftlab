#!/usr/bin/env node
'use strict';
const assert = require('assert'), fs = require('fs'), vm = require('vm');
const F = require('../js/flight-physics');
const close = (a,b,tol=1e-6) => assert(Math.abs(a-b) <= tol*Math.max(1,Math.abs(b)), `${a} != ${b}`);
const base = {tmax:6, prop:.035*Math.sqrt(6), fm:.6, mass:.06, tau:.03};
const mp = F.motor(base), omega = mp.Om;
const generic = F.equilibrium(mp,1,16); close(generic.T,6);
const duty = .6, x = -2 + Math.sqrt(4 + 5*duty);
close(F.equilibrium(mp,duty,16).T,6*x*x);
const cold = F.atmosphere(0), warm = F.atmosphere(35);
assert(cold.rho > warm.rho && cold.sound < warm.sound);
close(F.atmosphere(25,50662.5).rho, F.atmosphere(25).rho/2);
close(F.loadAt(mp,omega,.6125).T,3);
const fixed = {...base,motorPhysics:{kind:'brushless',kv:60/(2*Math.PI*mp.Ke),resistance:mp.R,inertia:mp.J,currentLimit:mp.iMax}};
const bigger = F.motor({...fixed,prop:base.prop*1.25}), small = F.motor(fixed);
close(bigger.Ke,small.Ke); close(bigger.R,small.R);
assert(bigger.Om < small.Om && bigger.ratedCurrent > small.ratedCurrent);
const brushed=F.motor({...fixed,motorPhysics:{...fixed.motorPhysics,kind:'brushed',brushDrop:.6}});
assert(F.equilibrium(brushed,1,16).T < F.equilibrium(small,1,16).T);
const rows=F.parsePropTable('RPM, thrust, torque\n6000, 1, .01\n12000, 4, .04');
const table=F.motor({...fixed,propPhysics:{rows,referenceDensity:1.225}});
const mid=F.loadAt(table,9000*2*Math.PI/60); close(mid.T,2.5); close(mid.Q,.025);
close(F.loadAt(table,3000*2*Math.PI/60).T,.25);
assert.throws(()=>F.propTable([[6000,1,.01],[5000,4,.04]]));
assert.throws(()=>F.parsePropTable('6000,1,-.01\n12000,4,.04'));
assert.throws(()=>F.propTable(Array.from({length:65},(_,i)=>[i+1,1,.01])));
assert.throws(()=>F.polar([[0,1,-.1],[5,2,.2]]));
const battery={capacity:1.3,cells:4}, part={type:'mass',battery:true,mass:.18};
F.batteryMass([part],battery); close(part.mass,.18);
battery.capacity=2.6; F.batteryMass([part],battery); close(part.mass,.36);
battery.cells=6; F.batteryMass([part],battery); close(part.mass,.54);
F.batteryMass([part],battery); close(part.mass,.54);
part.batteryAutoMass=false; part.mass=.2; F.batteryMass([part],battery); close(part.mass,.2);
close(F.motor({...base,tmaxC:60}).thermal.G,F.motor({...base,tmaxC:180}).thermal.G);
close(F.motor({...fixed,motorPhysics:{...fixed.motorPhysics,cooling:.4,heatCapacity:20}}).thermal.G,.4);
assert(F.compressibility(.6).thrust===1 && F.compressibility(.9).thrust<1 && F.compressibility(.9).torque>1);
const measuredFast={...table,radius:.5};const end=table.table[1][0];const loss=F.propLoss(measuredFast,end,end*.5/340,340);close(loss.thrust,1);close(loss.torque,1);
const ct=F.motor({...fixed,propPhysics:{ct:.2}}), rated=F.equilibrium(ct,1,16);close(rated.Q*rated.Omega,rated.T**1.5/(.6*Math.sqrt(2*1.225*Math.PI*base.prop**2)));
close(F.step(0,.01,16,{...mp,friction:1},.0005).Omega,0);
const ctx=vm.createContext({Math,console,FlightPhysics:F});
for(const file of ['math.js','laws.js'])vm.runInContext(fs.readFileSync(require('path').join(__dirname,'../js',file),'utf8'),ctx);
function settle(model,dt){let o=0;for(let i=0;i<Math.round(1/dt);i++)o=F.step(o,.6,16,model,dt).Omega;return o;}
close(settle(mp,.0005),F.equilibrium(mp,.6,16).Omega,1e-5);
close(settle(table,.0005),settle(table,.00025),1e-4);
const stiff=F.motor({...fixed,motorPhysics:{kind:'brushless',kv:1000,resistance:.005,inertia:1e-8,currentLimit:500}});
close(settle(stiff,.0005),settle(stiff,.00025),1e-4);
// The simulator's shaft (laws.js), given the torque a motor's model gives (motor-models.js), turns as the reference step does
const step=F.step(1000,.6,16,table,.0005);ctx.mp=table;ctx.on={torque:step.tau,friction:table.friction,damp:table.Ke**2/table.R};
const law=vm.runInContext('shaftStep(1000,on,mp,.0005)',ctx);for(const key of ['Omega','T'])close(law[key],step[key]);
const power=F.equilibrium(mp,.6,16); close(.6*16*power.i,mp.R*power.i**2+mp.Ke*power.i*power.Omega,1e-5);
// A surface only pushes, and friction there holds up to its share of that, then slips
const spring={stiffness:3000,damping:60};ctx.spring=spring;
close(vm.runInContext('groundContact(.001,1,spring)',ctx),0);close(vm.runInContext('groundContact(.01,0,spring)',ctx),30);
{ const slide=(speed,most,steps)=>vm.runInContext(`(()=>{const held=[0,0];let f;for(let i=0;i<${steps};i++)f=gripForce(held,[${speed},0],[${most[0]},${most[1]}],[1,1],.0005);return {f,held};})()`,ctx);
  let r=slide(100,[18,18],1);assert(Math.abs(r.f[0]+18)<1e-9&&r.f[1]===0);                          // (sliding fast: all it can, against it)
  r=slide(0,[18,18],10);close(r.f[0],0);                                                              // (still: nothing)
  r=slide(1e-6,[18,18],3);assert(r.f[0]<0&&r.f[0]>-1&&Math.abs(r.held[0]+3*.1/.0005*1e-6)<1e-12);      // (creeping: a spring to where it held)
  r=slide(100,[0,0],1);close(r.f[0],0);close(r.held[0],0);                                            // (nothing presses it: nothing holds)
  // …and what it holds lies in an ellipse when it holds more one way than the other
  const both=vm.runInContext('gripForce([0,0],[9,9],[20,5],[1,1],.0005)',ctx);assert(Math.abs(Math.hypot(both[0]/20,both[1]/5)-1)<1e-9);
  // Rolling, it gives way by its creep, no matter how fast it rolls or how light it is, and holds no more than it can
  for(const [m,creep] of [[1,.02],[.01,.02],[.01,5],[3,1e-4]]){const r=vm.runInContext(`((m,c)=>{const held=[0,0];let v=0,f;for(let i=0;i<40000;i++){f=gripForce(held,[v,0],[9,9],[m,m],.0005,Infinity,c);v+=(2+f[0])/m*.0005;}return {v,f:f[0]};})(${m},${creep})`,ctx);
    assert(Math.abs(r.f+2)<1e-3&&Math.abs(r.v/(2*creep)-1)<1e-2,`pushed with 2 N it creeps: ${m} kg, ${creep}: `+JSON.stringify(r));}
  assert(Math.abs(vm.runInContext('gripForce([0,0],[5,0],[9,9],[1,1],.0005,Infinity,.02)',ctx)[0]+9)<1e-9);
  // A block on a slope: it stays where the slope is less steep than its friction, and slides as it should where it is steeper
  const block=vm.runInContext(`(mu,deg)=>{const g=9.81,m=.5,a=deg*Math.PI/180,held=[0,0];let x=0,v=0;for(let i=0;i<4000;i++){const f=gripForce(held,[v,0],[mu*m*g*Math.cos(a),mu*m*g*Math.cos(a)],[m,m],.0005);v+=(g*Math.sin(a)+f[0]/m)*.0005;x+=v*.0005;}return {x,v};}`,ctx);
  const stays=block(.6,30),slides=block(.6,35),a=35*Math.PI/180;assert(Math.abs(stays.x)<1e-4&&Math.abs(stays.v)<1e-9,'it stays on 30°: '+JSON.stringify(stays));
  assert(Math.abs(slides.v-2*9.81*(Math.sin(a)-.6*Math.cos(a)))<.01,'and slides down 35°: '+JSON.stringify(slides)); }
const wing=vm.runInContext('wingAero([-10,0,0],.1,.7,1.225,[[0,.5,.1],[10,1,.2]])',ctx);close(wing.F[2],.5*.5*1.225*100*.07);
console.log('Flight physics: motor/prop reference equations, fixed hardware, density, curves, mass, thermal independence, power balance, step convergence, friction and polar checks passed');
