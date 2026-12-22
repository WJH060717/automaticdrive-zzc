"""Matched tests on both actual path QP outputs."""
import sys,os,pathlib,subprocess,json,numpy as np,csv
from geometry import route
dest=pathlib.Path(sys.argv[1]).resolve()
src=pathlib.Path(__file__).resolve().parent
routes={}
for key in ('stock','taper'):
    x=np.loadtxt(dest/(key+'.csv'),delimiter=',',skiprows=1)
    assert abs(x[0,1]-23)<1e-5 and abs(x[-1,2]+2.1)<.02
    routes[key]=route(x[:,1:3],-1)
js="""
const S=require('./web/sim'), a=[],r=JSON.parse(require('fs').readFileSync(0,'utf-8'));
for(const [path,route] of Object.entries(r))for(let lag of [0,3,5])for(let seed=0;seed<5;seed++)
for(const mode of ['raw','fixed','adaptive'])a.push({path,...S.run({scene:'dock',speed:.6,route,lag,seed},mode).stats});
process.stdout.write(S.csv(a))
"""
txt=subprocess.check_output([os.environ.get('NODE','node'),'-e',js],input=json.dumps(routes).encode(),cwd=src.parent)
(dest/'comparison.csv').write_bytes(txt)
data=list(csv.DictReader(txt.decode().splitlines()))
assert len(data)==90
for key in routes:
    for mode in ('raw','fixed','adaptive'):
        a=[i for i in data if i['path']==key and i['mode']==mode]
        print(key,mode,sum(int(i['success']) for i in a),round(np.mean([float(i['mae']) for i in a]),5))
