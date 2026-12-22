'use strict';
const assert=require('node:assert/strict'),P=require('../web/planner'),S=require('../web/sim'),Y=require('../web/yard');
const {abs,atan,cos,sin}=Math,N=P.N;
// Substitute the steering sequence directly in the cost. At an inactive optimum
// the independent finite difference derivatives must all be zero.
function check(d){
  const k=Array.from({length:N},(_,i)=>.005*Math.sin(i*.35)),L=1.05,speed=.6,ds=.06;
  const {U,active}=P.solve(.002,.003,d,speed,L,k,.001,.6,.04,'fixed');
  assert.equal(active,false);
  function J(u){
    let z=0,e=.002,h=.003,last=.001;
    for(let i=0;i<N;i++){
      e+=ds*h;h+=ds*(d*u[i]/L-k[i]);
      z+=20*e*e+3*h*h+(u[i]-atan(d*L*k[i]))**2+.2*(u[i]-last)**2;last=u[i]
    }
    return z;
  }
  for(let j=0;j<N;j++){
    const a=U.slice(),b=U.slice();a[j]+=1e-6;b[j]-=1e-6;
    assert.ok(abs(J(a)-J(b))/2e-6<1e-7)
  }
  for(const key in P.costs)for(let z=0;z<10;z++){
    const u0=.4*cos(z);
    const sol=P.solve(sin(z),cos(z),d,1.3,L,k,u0,.55,.03,key);
    let prev=u0;
    for(let u of sol.U){assert.ok(abs(u)<=.5500001&&abs(u-prev)<=.0300001);prev=u}
  }
}
check(-1);check(1);
assert.equal(S.osc(Array(119).fill(0)),-1);
assert.equal(S.osc(Array(140).fill(.12)),0);
assert.equal(S.osc(Array.from({length:140},(_,i)=>.05*sin(.25*i))),1);
assert.equal(S.osc(Array.from({length:140},(_,i)=>.02*sin(.25*i))),0);
const mem={};
assert.equal(P.classify(mem,1,1,.33),'tight');
assert.equal(P.classify(mem,1,1,.30),'tight');
assert.equal(P.classify(mem,1,1,.25),'bend');
assert.equal(P.classify(mem,-1,.6,0),'reverse');
for(const name in Y.routes){
  const a=Y.routes[name],p=S.at(a,0),next=S.at(a,.01);
  assert.ok(a.d*((next.x-p.x)*cos(p.h)+(next.y-p.y)*sin(p.h))>0)
}
for(const m of S.modes)for(const scene in S.scenes){
  const a=S.run({scene,speed:Y.routes[scene]?.d===-1?.6:1.5,lag:0},m);
  assert.ok(a.trace.every(p=>Number.isFinite(p.e)&&abs(p.steer)<35.00001&&abs(p.rate)<30.00001))
}
const reverse=m=>S.starts.map((_,seed)=>S.run({scene:'reverse',lag:3,seed},m).stats);
assert.equal(reverse('raw').filter(r=>r.osc===1).length,2);
assert.equal(reverse('adaptive').filter(r=>r.success).length,5);
assert.equal(S.run({scene:'crossing',lag:0,speed:1.5,crossAt:6,guard:false}).stats.hit,1);
assert.equal(S.run({scene:'crossing',lag:0,speed:1.5,crossAt:6,guard:true}).stats.hit,0);
assert.throws(()=>S.run({scene:'reverse',speed:1.5}));
console.log('PASS: gradient, slew, heading, hysteresis, oscillation, all scenes, contact and regression');
