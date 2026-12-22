/* Low-speed trajectory postprocessor. SI, body heading, signed speed.
   The controller receives only sampled points, never the decision variables. */
'use strict';
const Plan = (() => {
  const dt=.1,N=26,rad=Math.PI/180;
  const clip=(x,l,r)=>Math.min(r,Math.max(l,x)), wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
  const defaults={L:1.05,front:1.35,rear:.35,width:.86,steer:35,rate:30};
  const cache=new Map();
  // [lateral error, heading error, steering vs feedforward, steering difference]
  const costs={fixed:[20,3,1,.2],cruise:[17,3,1,1.4],bend:[29,5,.65,2.6],
    tight:[38,6,.5,3.8],reverse:[6,7,2.8,8],creep:[9,5,2,4],damped:[7,6,1.9,5]};
  function classify(mem,d,v,k){
    const old=mem.kind;
    const m=d<0?'reverse':k>(old==='tight'?.29:.32)?'tight':
      k>(old==='bend'?.055:.085)?'bend':v<(old==='creep'?.46:.35)?'creep':'cruise';
    mem.kind=m;return m;
  }
  // Condense e+=ds*h, h+=ds*(d*u/L-k), u=virtual steering in radians.
  // H depends only on speed bin, wheelbase and preset. Cholesky gives the free minimizer.
  function matrix(ds,L,key){
    const id=[ds,L,key].join(':'); if(cache.has(id))return cache.get(id);
    const [q,p,r,w]=costs[key], b=ds/L;
    const H=new Float64Array(N*N), F=new Float64Array(N*N);
    for(let i=0;i<N;i++)for(let j=0;j<=i;j++){
      let a=(i===j?r+w*(i===N-1?1:2):i===j+1?-w:0);
      for(let t=i;t<N;t++)a+=b*b*(p+q*ds*ds*(t-i)*(t-j));
      H[i*N+j]=H[j*N+i]=a;
      for(let z=0;z<j;z++)a-=F[i*N+z]*F[j*N+z];
      F[i*N+j]=i===j?Math.sqrt(a):a/F[j*N+j];
    }
    const m={q,p,r,w,H,F,b};
    if(cache.size>320)cache.clear();cache.set(id,m);return m;
  }
  function solve(e,h,d,v,L,k,u0,lim,du,key){
    const ds=Math.max(.1,Math.round(v*20)/20)*dt;
    const {q,p,r,w,H,F,b}=matrix(ds,L,key);
    const g=new Float64Array(N),U=new Float64Array(N);
    // free response and adjoint gradient
    const E=new Float64Array(N),A=new Float64Array(N);
    for(let i=0;i<N;i++){e+=ds*h;h-=ds*k[i];E[i]=e;A[i]=h}
    let a=0,c=0;
    for(let i=N-1;i>=0;i--){
      a+=p*A[i]+ds*c;c+=q*E[i];
      g[i]=a*d*b-r*Math.atan(d*L*k[i])-(i===0?w*u0:0);
    }
    for(let i=0;i<N;i++){
      let t=-g[i]; for(let j=0;j<i;j++)t-=F[i*N+j]*U[j];U[i]=t/F[i*N+i];
    }
    for(let i=N-1;i>=0;i--){
      let t=U[i];for(let j=i+1;j<N;j++)t-=F[j*N+i]*U[j];U[i]=t/F[i*N+i];
    }
    // Feasible warm start. Refine active cases using bounded coordinate sweeps.
    let active=false,prev=u0;
    for(let i=0;i<N;i++){
      let z=clip(U[i],Math.max(-lim,prev-du),Math.min(lim,prev+du));
      if(z!==U[i])active=true;prev=U[i]=z;
    }
    if(active)for(let pass=0;pass<4;pass++)for(let j=0;j<N;j++){
      const i=pass%2?j:N-1-j,l=i?U[i-1]:u0,n=i===N-1?U[i]:U[i+1];
      let z=g[i];for(let t=0;t<N;t++)z+=H[i*N+t]*U[t];
      U[i]=clip(U[i]-z/H[i*N+i],Math.max(-lim,l-du,n-du),Math.min(lim,l+du,n+du));
    }
    return {U,active};
  }
  function step(p,v,u,L,delta=dt){
    const s=v*delta,dh=s*Math.tan(u)/L;
    return {x:p.x+s*Math.cos(p.h+dh/2),y:p.y+s*Math.sin(p.h+dh/2),h:wrap(p.h+dh)};
  }
  // ref[i] carries travel curvature k. state.h is body heading, state.u is the
  // steering estimate. ref samples are in time order in a single gear.
  function refine(ref,state,d,speed,mode,mem={},vehicle=defaults){
    if(ref.length<N+1||![1,-1].includes(d)||speed<0)throw Error('invalid horizon');
    const {L,steer,rate}=vehicle;
    const first=ref[0],e=d*((state.y-first.y)*Math.cos(first.h)-(state.x-first.x)*Math.sin(first.h));
    const h=wrap(state.h-first.h);
    const k=ref.map(p=>p.k),peak=Math.max(...k.map(Math.abs));
    const kind=classify(mem,d,speed,peak);
    const margin=mode==='margin';
    if(margin)mode=d<0?'weights':'adaptive';
    const weights=mode==='adaptive'||mode==='nominal'||mode==='weights';
    const bounds=mode==='adaptive'||mode==='nominal'||mode==='limits';
    const estimated=mode==='nominal'?0:(mem.delaySteps||0);
    const lag=estimated+(margin&&estimated>=2?1:0);
    const damp=d>0&&lag>=2;
    const key=weights?(damp?'damped':kind):'fixed';
    const delayV=damp?Math.max(.45,Math.min(peak>.3?.62:1.1,2.55/lag)):1.5;
    const maxV=bounds?Math.min(delayV,d<0?.6:1.5,Math.sqrt(.40/Math.max(.001,peak)),kind==='tight'?.88:1.5):1.5;
    const rateCap=bounds?Math.min(rate,kind==='reverse'?17:kind==='creep'?21:rate):rate;
    // Acceleration envelope independent of branch; preserve lower reference speed.
    const v=Math.min(speed,Math.max(maxV,Math.abs(state.v)-dt*.8));
    const info={kind,key,rateCap,maxV,active:false};
    if(mode==='raw')return {points:ref,info:{...info,key:'none'}};
    const {U,active}=solve(e,h,d,v,L,k,clip(state.u,-steer*rad,steer*rad),steer*rad,rateCap*rad*dt,key);
    info.active=active;
    const points=[];let p=state;
    for(let i=0;i<=N;i++){
      const u=U[Math.min(i,N-1)],vi=d*Math.min(v,Math.abs(ref[i].v));
      points.push({x:p.x,y:p.y,h:p.h,v:vi,k:d*Math.tan(u)/L});
      p=step(p,vi,u,L);
    }
    return {points,info};
  }
  return {dt,N,rad,defaults,wrap,clip,step,refine,solve,costs,classify};
})();
if(typeof module!=='undefined')module.exports=Plan;
