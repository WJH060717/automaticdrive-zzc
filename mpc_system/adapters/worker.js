'use strict';
const P=require('../web/planner'), rl=require('node:readline');
let mem={};
rl.createInterface({input:process.stdin}).on('line',line=>{
  try {
    const q=JSON.parse(line);
    if(q.reset)mem={};
    mem.delaySteps=q.delay||0;
    if(!['adaptive','fixed','raw','margin'].includes(q.mode))throw Error('unknown mode');
    const out=P.refine(q.ref,q.state,q.gear,Math.abs(q.ref[0].v),q.mode,mem);
    if(out.points.some(p=>!Object.values(p).every(Number.isFinite)))throw Error('non-finite trajectory');
    process.stdout.write(JSON.stringify(out)+'\n');
  } catch(err){process.stdout.write(JSON.stringify({error:String(err)})+'\n')}
});
