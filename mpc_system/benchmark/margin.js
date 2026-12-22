'use strict';
// node benchmark/margin.js OUTPUT
const fs=require('node:fs'),path=require('node:path'),S=require('../web/sim');
const out=process.argv[2]; if(!out)throw Error('Specify an output folder');
fs.mkdirSync(out,{recursive:true});
const rows=[],cases=[],main=['raw','fixed','adaptive'];
const add=(suite,o,methods=main,count=5)=>{
  for(let seed=0;seed<count;seed++)cases.push({suite,opts:{...o,seed},methods});
};
// Additional static-lag experiment. Mode selected after viewing the first grid.
const both=['adaptive','margin'];
for(const scene of ['straight','left','uturn','dock','reverse']){
 const back=['reverse','dock'].includes(scene);
 for(const speed of back?[.4,.6]:[1,1.5])for(const lag of [0,1,2,3,5,7])
    add('repeat',{scene,speed,lag},both);
}
let rng=20261222;
function draw(){rng=(Math.imul(1664525,rng)+1013904223)>>>0;return rng/4294967296}
for(const scene of ['straight','left','uturn','dock','reverse']){
 const back=['reverse','dock'].includes(scene);
 for(const speed of back?[.47,.57]:[1.10,1.35])for(const lag of [2,3,4,5,6,7])
   for(let j=0;j<10;j++)add('new',{scene,speed,lag,initial:[.5*(draw()-.5),12*(draw()-.5)]},both,1);
}
for(let k=0;k<3;k++)for(const m of both)S.run({scene:'dock',lag:k},m);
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
