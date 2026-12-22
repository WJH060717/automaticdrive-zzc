'use strict';
const Sim=(()=>{
const P=typeof require==='function'?require('./planner'):Plan;
const Y=typeof require==='function'?require('./yard'):Yard;
const {wrap,clip,rad,dt,N}=P, {sin,cos,hypot,abs,min,max,sqrt}=Math;
const names={raw:'参考直通',fixed:'固定 MPC',weights:'只调权重',limits:'只调约束',nominal:'不计延迟',adaptive:'自适应 MPC',margin:'延迟裕量 MPC'};
const scenes={reverse:'直线倒车',dock:'倒车入位',uturn:'窄道掉头',left:'园区左转',straight:'直道配送',crossing:'行人横穿'};
const starts=[[0,0],[.1,3],[-.1,-3],[.18,-4],[-.18,4]];
const modes=Object.keys(names);
function at(route,s){
  const a=route.pts;let l=0,r=a.length-1;s=clip(s,0,a[r][0]);
  while(r-l>1){let m=(l+r)>>1;if(a[m][0]>s)r=m;else l=m}
  const p=a[l],q=a[r],t=(s-p[0])/(q[0]-p[0]);
  return {x:p[1]+t*(q[1]-p[1]),y:p[2]+t*(q[2]-p[2]),h:wrap(p[3]+t*(q[3]-p[3])+(route.d<0?Math.PI:0)),k:p[4]+t*(q[4]-p[4])};
}
function project(route,p,index){
  const a=route.pts;let z=Infinity,idx=index,s=0,e=0;
  for(let j=max(0,index-4);j<min(a.length-1,index+20);j++){
    const A=a[j],B=a[j+1],x=p.x-A[1],y=p.y-A[2],dx=B[1]-A[1],dy=B[2]-A[2],l=dx*dx+dy*dy;
    const t=clip((x*dx+y*dy)/l,0,1),dd=(x-t*dx)**2+(y-t*dy)**2;
    if(dd<z){z=dd;s=A[0]+t*(B[0]-A[0]);e=(dx*y-dy*x)/sqrt(l);idx=j}
  }
  return {idx,s,e,h:wrap(p.h-at(route,s).h)};
}
// Polygon parity and proper edge crossings. Bucket boundary segments by y.
const bins=new Map(),bucket=y=>Math.floor(y*4);
for(const ring of Y.rings)for(let j=1;j<ring.length;j++){
  const [x,y]=ring[j-1],[u,v]=ring[j];
  for(let i=bucket(min(y,v));i<=bucket(max(y,v));i++){
    if(!bins.has(i))bins.set(i,[]);bins.get(i).push([x,y,u,v]);
  }
}
function inside(x,y){
  let on=false;
  for(const [a,b,c,d] of bins.get(bucket(y))||[])
    if((b>y)!==(d>y)&&x<(c-a)*(y-b)/(d-b)+a)on=!on;
  return on;
}
function offroad(c){
  for(let j=0;j<4;j++){
    const [x,y]=c[j],[u,v]=c[(j+1)%4];
    if(!inside(x,y))return true;
    for(let i=bucket(min(y,v));i<=bucket(max(y,v));i++)for(const [a,b,q,w] of bins.get(i)||[]){
      if(max(a,q)<min(x,u)||min(a,q)>max(x,u))continue;
      if(((u-x)*(b-y)-(v-y)*(a-x))*((u-x)*(w-y)-(v-y)*(q-x))<0 &&
         ((q-a)*(y-b)-(w-b)*(x-a))*((q-a)*(v-b)-(w-b)*(u-a))<0)return true;
    }
  }
  return false;
}
function body(p,V){
  const a=cos(p.h),b=sin(p.h),w=V.width/2;
  return [[V.front,w],[-V.rear,w],[-V.rear,-w],[V.front,-w]].map(([x,y])=>[p.x+a*x-b*y,p.y+b*x+a*y]);
}
function gap(p,y,V){
  const a=cos(p.h),b=sin(p.h),x0=12-p.x,y0=y-p.y;
  return hypot(max(-V.rear-x0*a-y0*b,x0*a+y0*b-V.front,0),max(0,abs(-x0*b+y0*a)-V.width/2))-.3;
}
function changes(a,b=.03){
  let last=0,side=0,count=0,run=0;
  for(const x of a){let c=x>b?1:x<-b?-1:0;run=last===c?run+1:1;last=c;
    if(c&&run===2&&side!==c){if(side)count++;side=c}}
  return count;
}
function osc(a,b=.03){
  if(a.length<120)return -1;
  if(changes(a,b)<4)return 0;
  const ptp=x=>max(...x)-min(...x);
  for(let i=120;i<=a.length;i++){
    const w=a.slice(i-120,i);
    if(changes(w,b)>=4&&ptp(w.slice(60))>=.8*ptp(w.slice(0,60)))return 1;
  }
  return 0;
}
// Same tracker in all branches: finite-horizon error feedback plus
// heading change measured over the first two reference intervals.
function gain(v,d,L){
  let a=20,b=0,c=3,k=0,m=0;const ds=v*dt,B=ds*d/L;
  for(let i=0;i<30;i++){
    k=B*b/(1+B*B*c);m=B*(b*ds+c)/(1+B*B*c);
    const aa=20+a-b*B*k,bb=a*ds+b-b*B*m;
    c=3+a*ds*ds+2*b*ds+c-(b*ds+c)*B*m;a=aa;b=bb;
  }
  return [k,m];
}
function track(points,p,d,g,V){
  const f=points[0],len=dt*(f.v+points[1].v);
  const e=d*((p.y-f.y)*cos(f.h)-(p.x-f.x)*sin(f.h));
  const ff=abs(len)>.001?Math.atan(V.L*wrap(points[2].h-f.h)/len):Math.atan(V.L*d*f.k);
  return {u:clip(ff-g[0]*e-g[1]*wrap(p.h-f.h),-V.steer*rad,V.steer*rad),v:abs(f.v)};
}
const mean=a=>a.reduce((x,y)=>x+y,0)/a.length;
const pct=(a,f=.95)=>a.slice().sort((x,y)=>x-y)[Math.ceil(f*a.length)-1];
const rms=a=>sqrt(mean(a.map(x=>x*x)));
function run(opts,mode='adaptive'){
  const {scene='reverse',lag=3,speed=.6,seed=1,guard=true,crossAt=8}=opts;
  const V={...P.defaults,...opts.vehicle},route=opts.route||Y.routes[scene==='crossing'?'straight':scene];
  const d=route.d,L=route.pts.at(-1)[0],start=at(route,0),end=at(route,L);
  if(!modes.includes(mode)||speed<=0||speed>(d===1?1.5:.6)||!Number.isInteger(lag)||lag<0||lag>18)throw Error('invalid config');
  const [e0,h0]=opts.initial||starts[seed];
  let p={x:start.x-d*e0*sin(start.h),y:start.y+d*e0*cos(start.h),h:wrap(start.h+h0*rad),u:0,v:d*speed};
  const queue=Array(lag).fill(0),g=gain(speed,d,V.L),mem={delaySteps:opts.estimate??lag},trace=[];
  let outcome='timeout',index=0,off=0,closest=Infinity,stopping=false;
  const du=V.rate*rad*dt;
  for(let it=0;it<Math.ceil((L/speed+45)/dt);it++){
    const t=it*dt,py=(t-crossAt)*.85;
    const tick=performance.now(),{idx,s,e,h}=project(route,p,index);index=idx;
    let top=speed;
    if(scene==='crossing'&&guard){
      // Constant-velocity pedestrian occupancy forecast. Latch until clear.
      const to=12-p.x-V.front,arrival=to/max(.15,abs(p.v));
      if(to>0&&arrival<4.5&&py<1.2&&py+.85*(arrival+(V.front+V.rear+.7)/speed)>-1.25)stopping=true;
      if(py>=1.2)stopping=false;
      if(stopping)top=min(top,sqrt(1.6*max(0,to-.95)));
    }
    let ss=s,vs=abs(p.v),ref=[];
    for(let i=0;i<=N;i++){
      const point=at(route,ss),left=max(0,L-ss);
      const vref=min(top,sqrt(1.6*left),left/dt);
      vs=clip(vref,max(0,vs-.1),vs+.07);
      point.v=d*vs;ref.push(point);ss=min(L,ss+vs*dt);
    }
    const {points,info}=P.refine(ref,p,d,abs(ref[0].v),mode,mem,V);
    const cmd=track(points,p,d,g,V);
    const ms=performance.now()-tick;
    queue.push(cmd.u);
    const u=clip(queue.shift(),p.u-du,p.u+du),v=cmd.v;
    const hull=body(p,V),out=opts.history?false:offroad(hull);if(out)off=1;
    const margin=scene==='crossing'?gap(p,py,V):null;
    if(margin!==null)closest=min(closest,margin);
    trace.push({t,x:p.x,y:p.y,h:p.h,s,e,eh:h/rad,v:p.v,a:d*(v-abs(p.v))/dt,steer:p.u/rad,
      rate:(u-p.u)/dt/rad,cmd:cmd.u/rad,kind:info.kind,key:info.key,cap:info.rateCap,active:+info.active,
      gap:margin,off:+out,ms});
    if(abs(e)>2.5||abs(h)>1.45){outcome='diverged';break}
    if(L-s<.004&&v<=.09){outcome='reached';break}
    p={...P.step(p,d*v,u,V.L),u,v:d*v};
  }
  const a=trace,last=a.at(-1),dist=hypot(last.x-end.x,last.y-end.y),hd=abs(wrap(last.h-end.h))/rad;
  const [x0,y0,x1,y1]=Y.slot;
  const bay=scene!=='dock'||body(last,V).every(([x,y])=>x>=x0&&x<=x1&&y>=y0&&y<=y1);
  const success=outcome==='reached'&&dist<=.2&&hd<=5&&!off&&closest>0&&bay;
  const reason=outcome!=='reached'?outcome:closest<=0?'collision':off?'boundary':!bay?'bay':dist>.2?'position':hd>5?'heading':'ok';
  const tail=a.filter(r=>r.t>=1&&abs(r.v)>=.2&&(scene!=='dock'||r.s>=13.5)).map(r=>r.e);
  const err=a.map(r=>abs(r.e)),times=a.map(r=>r.ms);
  const stats={scene,mode,speed,lag,seed,guard:+guard,crossAt,success:+success,reason,steps:a.length,
    mae:mean(err),rms:rms(err),maxE:max(...err),end:dist,heading:hd,yawRms:rms(a.map(r=>r.eh)),
    accelRms:rms(a.map(r=>r.a)),rateRms:rms(a.map(r=>r.rate)),rateMax:max(...a.map(r=>abs(r.rate))),
    duration:last.t,off,hit:+(closest<=0),minGap:isFinite(closest)?closest:null,
    osc:d<0?osc(tail):null,swaps:d<0?changes(tail):null,ms:mean(times),p95:pct(times),
    over:times.filter(t=>t>=100).length,constrained:mean(a.map(r=>r.active))};
  return {stats,trace,route,V};
}
function csv(rows){
  const keys=Object.keys(rows[0]);
  return [keys.join(','),...rows.map(r=>keys.map(k=>r[k]??'').join(','))].join('\n')+'\n';
}
return {run,at,project,osc,body,offroad,names,scenes,starts,modes,mean,csv,track};
})();
if(typeof module!=='undefined')module.exports=Sim;
