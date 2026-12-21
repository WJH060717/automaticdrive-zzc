"""Regression checks against the supplied configurations. No network required."""
import csv, json
import numpy as np
from park import OUT, C, slot, body
from simulate import detect, switches, refs, D, L
def read(p):
    with p.open(encoding='utf8') as f:return list(csv.DictReader(f))
def verify():
    t=np.arange(0,20,D)
    assert detect(np.zeros(len(t)))==0
    assert detect(np.linspace(.1,-.1,len(t)))==0
    assert detect(.1*np.sin(2*np.pi*t/4)*np.exp(-t/2))==0
    assert detect(.1*np.sin(2*np.pi*t/4))==1
    assert detect(np.zeros(50))==-1
    assert switches([.1,-.1,.1,-.1])==0
    for n,ref in refs.items():
        assert np.all(np.diff(ref.s)>0)
        assert np.arctan(np.abs(ref.k)*L).max()<np.deg2rad(C['max_steer_deg'])
    rows=read(OUT/'trials.csv')
    groups=read(OUT/'groups.csv')
    assert len(rows)==260 and len(groups)==52 and len({r['trace'] for r in rows})==260
    worst=0.; points=0
    for r in rows:
        a=np.loadtxt(OUT/'traces'/(r['trace']+'.csv'),delimiter=',',skiprows=1)
        assert np.isfinite(a).all()
        t,x,y,h,v,s,e,ang,feed,cmd,u,rate,clear,off=a.T
        assert len(a)==int(r['steps']) and np.max(abs(np.diff(t)-D))<1e-7
        points+=len(a)
        ref=refs[r['scene']]
        assert np.all(v*ref.d>=0)
        assert np.max(np.abs(v))<=float(r['speed'])+1e-6
        assert np.max(np.abs(u))<=np.deg2rad(C['max_steer_deg'])+1e-6
        assert np.max(abs(np.diff(np.r_[0,u]))/D)<=np.deg2rad(C['max_rate_deg'])+1.1e-6
        ds=D*v[:-1]
        dh=ds*np.tan(u[:-1])/L
        assert np.max(abs(np.angle(np.exp(1j*(np.diff(h)-dh)))))<1e-6
        mid=h[:-1]+.5*dh
        residual=np.hypot(np.diff(x)-ds*np.cos(mid),np.diff(y)-ds*np.sin(mid))
        worst=max(worst,residual.max())
        assert abs(np.mean(abs(e))-float(r['mae_m']))<2e-7
        assert int(off.max())==int(r['outside'])
        assert int(clear.min()<=0)==int(r['collision'])
        if r['scene']=='dock':
            assert int(slot.covers(body(x[-1],y[-1],h[-1])))==int(r['in_bay'])
    assert worst<1e-6
    for g in groups:
        sample=[r for r in rows if (r['scene'],r['speed'],r['delay_steps'],r['yielding'])==
                (g['scene'],g['speed'],g['lag'],g['yielding'])]
        assert len(sample)==5 and len(set(r['initial'] for r in sample))==5
        for key in ['success','outside','collision']:
            assert sum(int(r[key]) for r in sample)==int(g[key])
        assert abs(np.mean([float(r['mae_m']) for r in sample])-float(g['mae']))<2.e-7
        for cm in [2,3,5]:
            assert sum(r['osc_%dcm'%cm]=='1' for r in sample)==int(g['osc%d'%cm])
    return dict(trials=len(rows),groups=len(groups),states=points,largest_position_residual_m=worst,
                detector_examples=6,regression_tests='passed')
if __name__=='__main__':
    result=verify()
    print(result)
    (OUT/'checks.json').write_text(json.dumps(result,indent=2))
