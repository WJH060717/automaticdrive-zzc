'use strict';
const $=id=>document.getElementById(id),num=id=>+$ (id).value,fmt=(v,d=2)=>Number(v).toFixed(d);
const reasons={ok:'通过',diverged:'发散',boundary:'越界',bay:'未入位',timeout:'超时',position:'终点超差',heading:'航向超差',collision:'接触行人'};
const kinds={reverse:'倒车',cruise:'巡航',creep:'低速',bend:'转弯',tight:'急弯'};
let traces={},choice='adaptive',scene='reverse',opt,frame=0,playing=false,full=false,metric='e',lastTime=0;
function options(id,entries){$(id).innerHTML=Object.entries(entries).map(([k,v])=>'<option value="'+k+'">'+v+'</option>').join('')}
options('scene',Sim.scenes);options('mode',Sim.names);
options('seed',Object.fromEntries(Sim.starts.map(([x,h],i)=>[i,Math.round(x*100)+' cm　/　'+h+'°'])));
for(let i=0;i<=8;i++)$('estimate').add(new Option(fmt(i/10,1)+' s',i));
function dirty(){
  $('speedText').textContent=fmt(num('speed'))+' m/s';$('lagText').textContent=fmt(num('lag')/10,1)+' s';
  $('crossText').textContent=fmt(num('cross'),1)+' s';$('status').textContent='参数已改变，请运行对照仿真';
}
function tune(){
  const s=$('scene').value,back=['reverse','dock'].includes(s);
  $('speed').max=back?.6:1.5;$('speed').value=$('speed').max;$('lag').value=back?3:0;$('ped').hidden=s!=='crossing';dirty();
}
function reset(){
  metric='e';document.querySelectorAll('.tabs button').forEach(b=>b.classList.toggle('chosen',b.dataset.v==='e'));
  $('scene').value='reverse';$('mode').value='adaptive';$('seed').value='1';$('car').selectedIndex=0;
  $('cross').value=8;$('guard').checked=true;$('estimate').value='-1';tune();run();
}
function run(){
  stop();scene=$('scene').value;
  const vehicle=[{},{L:.92,width:.80,front:1.24,steer:32},{L:1.26,width:1,front:1.65,rear:.45,steer:33}][$('car').selectedIndex];
  opt={scene,vehicle,lag:num('lag'),estimate:num('estimate')<0?num('lag'):num('estimate'),
    seed:num('seed'),speed:num('speed'),guard:$('guard').checked,crossAt:num('cross')};
  for(const m of Sim.modes)traces[m]=Sim.run(opt,m);
  $('status').textContent='已完成 7 组同条件仿真';full=false;
  select($('mode').value,.28);
}
function select(m,frac=0){
  stop();choice=m;$('mode').value=m;
  $('case').textContent=Sim.scenes[scene]+'　·　'+fmt(opt.speed)+' m/s　·　延迟 '+fmt(opt.lag/10,1)+' s';
  $('title').textContent=Sim.scenes[scene]+' · '+Sim.names[m];
  $('frame').max=traces[m].trace.length-1;
  $('rows').innerHTML=['margin','adaptive','raw','fixed','weights','limits','nominal'].map(k=>{
    const r=traces[k].stats;
    return '<tr data-mode="'+k+'" class="'+(k===choice?'picked':'')+'"><td><button>'+Sim.names[k]+'</button></td><td><span class="'+(r.success?'good':'bad')+'">'+reasons[r.reason]+'</span></td>'+
      [fmt(r.mae*100)+' cm',fmt(r.end*100)+' cm',fmt(r.rateRms)+' °/s',fmt(r.accelRms,3)+' m/s²',
       r.osc===null?'—':r.osc===-1?'时长不足':r.osc?'检出':'未检出',fmt(r.duration,1)+' s',r.p95<.001?'＜0.001 ms':fmt(r.p95,3)+' ms'].map(v=>'<td>'+v+'</td>').join('')+'</tr>';
  }).join('');
  const r=traces[m].stats;
  $('note').textContent=(r.minGap===null?'':'本方案最小人车间距 '+fmt(r.minGap)+' m。')+'点选表格行切换回放。偏差取绝对值后求均值。提前发散的试次只统计终止前数据。';
  seek(Math.round(frac*numMax()));
}
function numMax(){return Number($('frame').max)}
function canvas(id){
  const c=$(id),d=Math.min(2,devicePixelRatio||1),w=c.clientWidth,h=c.clientHeight;
  if(!w||!h)return [];
  if(c.width!==Math.round(w*d)||c.height!==Math.round(h*d)){c.width=w*d;c.height=h*d}
  const g=c.getContext('2d');g.setTransform(d,0,0,d,0,0);g.clearRect(0,0,w,h);
  return [g,w,h];
}
function drawMap(r){
  const [g,w,h]=canvas('map');if(!g)return;
  const a=traces[choice],pt=a.route.pts,V=a.V;
  let minX=0,maxX=32,minY=-4,maxY=22;
  if(!full){
    const xs=pt.map(p=>p[1]),ys=pt.map(p=>p[2]);
    minX=Math.min(...xs)-2;maxX=Math.max(...xs)+2;
    minY=Math.min(...ys)-1.5;maxY=Math.max(...ys)+1.5;
    if(scene==='crossing'){minY=-3;maxY=3}
  }
  const scale=Math.min((w-32)/(maxX-minX),(h-104)/(maxY-minY));
  const X=x=>w/2+(x-(maxX+minX)/2)*scale,Y=y=>h/2+12-(y-(minY+maxY)/2)*scale;
  function line(points,color,lw=1,dash=[],fill){
    g.beginPath();points.forEach(([x,y],i)=>i?g.lineTo(X(x),Y(y)):g.moveTo(X(x),Y(y)));
    if(fill){g.closePath();g.fillStyle=fill;g.fill()}
    if(color){g.lineWidth=lw;g.strokeStyle=color;g.setLineDash(dash);g.stroke();g.setLineDash([])}
  }
  const rect=([x,y,u,v],c,f)=>line([[x,y],[x,v],[u,v],[u,y],[x,y]],c,1,[],f);
  g.save();g.beginPath();g.rect(0,0,w,h);g.clip();
  for(let x=-90;x<=105;x+=2)line([[x,-80],[x,90]],'#20404b');
  for(let y=-80;y<=90;y+=2)line([[-90,y],[105,y]],'#20404b');
  for(const [i,ring] of Yard.rings.entries())line(ring,'#5a7581',1,[],i?'#142f3a':'#334e59');
  rect(Yard.slot,'#8ed2b6','#305c5e');rect(Yard.loading,'#6e868d','#3c555f');
  g.textAlign='center';g.font='12px sans-serif';g.fillStyle='#abc6cf';
  if(scale>=14){g.fillText('装 卸 区',X(9),Y(3));g.fillText('泊 位',X(3.1),Y(-2.1)+4)}
  for(let y=-1.4;y<=1.4;y+=.4)line([[11.3,y],[12.7,y]],'#73868b',.16*scale);
  Yard.lanes.forEach(l=>line(l,'#81939c',1,[6,7]));
  line(pt.map(p=>[p[1],p[2]]),'#f0f7f8',1.7,[8,4]);
  const path=(m,color,n)=>line(traces[m].trace.slice(0,n).map(z=>[z.x,z.y]),color,2.5);
  path('raw','#ffae64',frame+1);path(choice,'#46f3cf',frame+1);
  function car(p,color,glass){
    const c=Sim.body(p,V);line(c,'#d6ffff',1,[],color);
    const z=(x,y)=>[p.x+x*Math.cos(p.h)-y*Math.sin(p.h),p.y+x*Math.sin(p.h)+y*Math.cos(p.h)];
    const b=V.front,half=V.width*.42;
    line([z(.58*b,-half),z(.8*b,-half),z(.8*b,half),z(.58*b,half)],null,0,[],glass);
    line([z(.94*b,-half),z(.94*b,half)],'#fff6bd',2);
    line([z(-V.rear+.1,0),z(.42*b,0)],glass,1.5);
  }
  const ghost=traces.raw.trace[Math.min(frame,traces.raw.trace.length-1)];
  if(choice!=='raw'){g.globalAlpha=.67;car(ghost,'#f5a055','#895737');g.globalAlpha=1}
  car(r,'#50e2bd','#174b51');
  if(scene==='crossing'){
    g.fillStyle='#ffbe63';g.beginPath();g.arc(X(12),Y((r.t-opt.crossAt)*.85),scale*.3,0,Math.PI*2);g.fill();
  }
  g.restore();
  $('badge').textContent=kinds[r.kind]+'　'+fmt(r.v,2)+' m/s';
  $('zoom').textContent=full?'聚焦路线':'查看全图';
}
function drawGraph(){
  const [g,w,h]=canvas('plot');if(!g)return;
  const a=traces[choice].trace,b=traces.raw.trace,n=Math.max(a.length,b.length)-1;
  const pick=p=>p[metric]*(metric==='e'?100:1);
  const top=Math.max(.1,...[...a,...b].map(p=>Math.abs(pick(p))))*1.1;
  const X=i=>51+i/n*(w-73),Y=y=>12+(h-38)*(1-y/top)/2;
  g.font='11px sans-serif';g.lineWidth=1;g.fillStyle='#667e86';g.textAlign='right';
  for(let i=-2;i<=2;i++){
    const y=i*top/2;
    g.fillText(fmt(y,top>10?1:2),43,Y(y)+4);
    g.strokeStyle=i?'#e8eef0':'#c8d6dc';g.beginPath();g.moveTo(51,Y(y));g.lineTo(w-22,Y(y));g.stroke();
  }
  g.textAlign='center';
  const steps=w>500?6:4;
  for(let i=0;i<=steps;i++)g.fillText(fmt(i*.1*n/steps,1)+'s',X(n*i/steps),h-5);
  function series(t,color){g.strokeStyle=color;g.lineWidth=2;g.beginPath();
    t.forEach((p,i)=>g.lineTo(X(i),Y(pick(p))));g.stroke()}
  series(b,'#e78636');series(a,'#008473');
  g.strokeStyle='#689394';g.lineWidth=1;g.setLineDash([3,3]);g.beginPath();g.moveTo(X(frame),6);g.lineTo(X(frame),h-21);g.stroke();g.setLineDash([]);
  g.beginPath();g.arc(X(frame),Y(pick(a[frame])),4,0,Math.PI*2);g.fillStyle='#008473';g.fill();
  $('unit').textContent=({e:'横向偏差',rate:'转向变化率',v:'车速',a:'加速度'})[metric]+'　'+fmt(pick(a[frame]))+({e:' cm',rate:' °/s',v:' m/s',a:' m/s²'})[metric];
}
function seek(f){
  frame=Math.max(0,Math.min(numMax(),Math.round(f)));
  $('frame').value=frame;$('time').textContent=fmt(frame*.1,1)+' / '+fmt(numMax()*.1,1)+' s';
  drawMap(traces[choice].trace[frame]);drawGraph();
}
function stop(){playing=false;$('play').textContent='▶';cancelAnimationFrame(stop.token)}
function tick(now){
  if(!playing)return;
  let di=Math.floor((now-lastTime)*num('rate')/100);
  if(di>0){lastTime+=di*100/num('rate');seek(frame+di)}
  if(frame>=numMax())stop();else stop.token=requestAnimationFrame(tick);
}
$('play').onclick=()=>{if(playing)return stop();if(frame===numMax())seek(0);lastTime=performance.now();playing=true;$('play').textContent='Ⅱ';stop.token=requestAnimationFrame(tick)};
$('frame').oninput=()=>{stop();seek(num('frame'))};
$('zoom').onclick=()=>{full=!full;seek(frame)};
$('plot').onclick=e=>{stop();seek((e.offsetX-51)/($('plot').clientWidth-73)*Math.max(numMax(),traces.raw.trace.length-1))};
document.querySelectorAll('.tabs button').forEach(b=>b.onclick=()=>{
  document.querySelector('.tabs .chosen').classList.remove('chosen');b.classList.add('chosen');metric=b.dataset.v;drawGraph();
});
document.querySelectorAll('aside input,aside select').forEach(x=>x.oninput=dirty);
$('scene').onchange=tune;
$('mode').oninput=()=>select($('mode').value,frame/numMax());
$('rows').onclick=e=>{const r=e.target.closest('tr');if(r)select(r.dataset.mode,frame/numMax())};
$('run').onclick=run;$('reset').onclick=reset;$('help').onclick=()=>$('dialog').showModal();$('close').onclick=()=>$('dialog').close();
$('download').onclick=()=>{
  const rows=Sim.modes.flatMap(m=>traces[m].trace.map(row=>({scene,mode:m,seed:opt.seed,speed:opt.speed,
    delay:opt.lag,estimate:opt.estimate,guard:+opt.guard,crossAt:opt.crossAt,...traces[m].V,reason:traces[m].stats.reason,...row})));
  const a=document.createElement('a');a.download=scene+'-mpc.csv';a.href=URL.createObjectURL(new Blob(['\ufeff',Sim.csv(rows)],{type:'text/csv;charset=utf-8'}));a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)
};
function paper(){
  const lines=Results.filter(r=>r.scene===$('filter').value&&r.mode===$('method').value);
  $('paperRows').innerHTML=lines.map(r=>'<tr><td>'+fmt(r.speed)+' m/s</td><td>'+fmt(r.lag/10,1)+' s</td><td>'+r.passed+' / '+r.n+'</td><td><div class="bar"><div style="width:'+100*r.passed/r.n+'%"></div></div></td><td>'+fmt(r.mae_cm)+' cm</td><td>'+fmt(r.rate_rms)+' °/s</td><td>'+r.boundary+'</td><td>'+(r.eligible?r.osc+' / '+r.eligible:'—')+'</td></tr>').join('');
}
$('paper').innerHTML='<article class="card"><h2>服务器实测 · 主对照与改进复测</h2><p>同一组 300 个工况逐一测试六种方案。参考直通通过 132 组，固定 MPC 通过 143 组，自适应 MPC 通过 244 组。追加的延迟裕量方案在同一组工况中通过 281 组。车辆和道路均为模拟参数。没有接入实车或在线 Apollo。</p><div class="hrow"><select id="filter" aria-label="筛选场景"></select><select id="method" aria-label="筛选方案"></select></div><div class="scroll"><table><thead><tr><th>目标速度</th><th>延迟</th><th>通过数</th><th>通过比例</th><th>平均横偏</th><th>转向速率 RMS</th><th>越界数</th><th>振荡 / 可判定</th></tr></thead><tbody id="paperRows"></tbody></table></div></article><article class="card"><h2>结果解读</h2><p>倒车时权重调整缓和了延迟造成的反复修正。前进时按已知延迟降速能减少部分偏离，但会拉长行驶时间。窄道急弯叠加较大延迟时仍会越界。改进方案在前进延迟至少 0.2 秒时多预留一拍降速，倒车保留按工况调权，放宽软件转向速率上限至车体限值。上表每行用五种固定初态，不能据此推断实际道路通过概率。</p><p>另有行人横穿、延迟估计偏差、车身尺寸变化、附加初态和历史道路回放共 704 次。另有两种方案各 600 次新工况对照，延迟裕量方案通过 542 次，自适应方案通过 441 次详见研究资料包。表中的误差包含提前终止的轨迹，请连同通过数查看。</p></article>';
options('filter',Object.fromEntries(Object.entries(Sim.scenes).filter(([k])=>k!=='crossing')));options('method',Sim.names);
$('method').value='adaptive';$('filter').onchange=$('method').onchange=paper;paper();
for(const id of ['live','report'])$(id).onclick=()=>{
  stop();$('paper').hidden=id==='live';$('bench').hidden=id==='report';
  $('live').classList.toggle('chosen',id==='live');$('report').classList.toggle('chosen',id==='report');if(id==='live')seek(frame)
};
window.addEventListener('resize',()=>seek(frame));reset();
