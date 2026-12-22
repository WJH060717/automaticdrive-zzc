"""Regenerate the offline fixture from the previous release's park.py.
--history is optional and only writes a separate private fixture."""
import numpy as np,json,pathlib,sys,argparse
root=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root.parent))
from park import paths,PathRef,road,loading,slot,lanes,apron
def points(p):return np.round(p,7).tolist()
def route(a,d):
    r=PathRef(a,d)
    return dict(d=d,pts=points(np.c_[r.s,a,r.theta,r.k]))
if __name__=='__main__':
    arg=argparse.ArgumentParser()
    arg.add_argument('--history',type=pathlib.Path)
    arg.add_argument('--output',type=pathlib.Path)
    args=arg.parse_args()
    if args.history:
        assert args.output
        routes={}
        for f in sorted(args.history.glob('*_path.csv')):
            arr=np.loadtxt(f,skiprows=1,delimiter=',')[:,1:3]
            routes[f.stem[:-5]]=route(arr-arr[0],1)
        assert len(routes)==4
        args.output.write_text(json.dumps(routes),encoding='utf8')
    else:
        data=dict(routes={n:route(a,d) for n,(a,d) in paths().items() if n!='crossing'},
                  rings=[points(r.coords) for r in [road.exterior,*road.interiors]],
                  lanes=[points(a[::3]) for name,a,w,t in lanes],
                  slot=slot.bounds,loading=loading.bounds,apron=apron.bounds)
        js='const Yard='+json.dumps(data,separators=(',',':'))+';\nif(typeof module!=="undefined")module.exports=Yard;\n'
        (args.output or root/'web/yard.js').write_text(js,encoding='utf8')
