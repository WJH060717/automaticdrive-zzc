'use strict';
// node benchmark/run.js OUTPUT [historical_routes.json]
const fs=require('node:fs'),path=require('node:path'),S=require('../web/sim');
const out=process.argv[2]; if(!out)throw Error('Specify an output folder');
fs.mkdirSync(out,{recursive:true});
const primary=S.modes.filter(m=>m!=='margin');
const rows=[],cases=[],main=['raw','fixed','adaptive'];
const add=(suite,o,methods=main,count=5)=>{
  for(let seed=0;seed<count;seed++)cases.push({suite,opts:{...o,seed},methods});
};
for(const scene of ['straight','left','uturn','dock','reverse']){
  for(const speed of ['reverse','dock'].includes(scene)?[.4,.6]:[1,1.5])
    for(const lag of [0,1,2,3,5,7])add('grid',{scene,speed,lag},primary);
}
for(const crossAt of [6,8,10])for(const guard of [true,false])
  add('pedestrian',{scene:'crossing',speed:1.5,lag:0,crossAt,guard});
for(const scene of ['uturn','left'])for(const estimate of [0,1,2,4,5])
  add('latency',{scene,speed:1.5,lag:3,estimate},['adaptive']);
for(const scene of ['dock','uturn'])for(const lag of [0,3])
  for(const vehicle of [{L:.92,width:.80,front:1.24,steer:32},{L:1.26,width:1,front:1.65,rear:.45,steer:33}])
    add('size',{scene,lag,speed:scene==='dock'?.6:1.5,vehicle});
// Deterministic extra initial conditions outside the original five.
for(const scene of ['reverse','dock','uturn'])for(const lag of [0,3,5])
  for(let j=1;j<=12;j++)add('extra',{scene,lag,speed:scene==='uturn'?1.2:.53,
      initial:[.22*Math.sin(j*2.3),5*Math.cos(3.7*j)]},main,1);
if(process.argv[3])for(const [name,route] of Object.entries(JSON.parse(fs.readFileSync(process.argv[3]))))
  for(const lag of [0,3])add('history',{scene:name,speed:Number(name.split('_')[1]),lag,route,history:true});
for(let k=0;k<3;k++)for(const m of primary)S.run({scene:'dock',lag:k},m);
const fd=fs.openSync(path.join(out,'steps.csv'),'w');
let id=0,n=0;
for(const [pair,{suite,opts,methods}] of cases.entries()){
  const init=opts.initial||S.starts[opts.seed];
  for(let j=0;j<methods.length;j++){
    const m=methods[(j+pair)%methods.length], {stats,trace,V}=S.run(opts,m);
    rows.push({id,pair,suite,...stats,initial_m:init[0],initial_deg:init[1],estimate:opts.estimate??opts.lag,...V});
    if(!id)fs.writeSync(fd,'id,'+Object.keys(trace[0]).join(',')+'\n');
    fs.writeSync(fd,trace.map(r=>id+','+Object.values(r).map(x=>typeof x==='number'?+x.toFixed(7):x).join(',')).join('\n')+'\n');
    n+=trace.length;id++;
  }
}
fs.closeSync(fd);fs.writeFileSync(path.join(out,'trials.csv'),S.csv(rows));
console.log({trials:id,steps:n,pairs:cases.length,node:process.version});
