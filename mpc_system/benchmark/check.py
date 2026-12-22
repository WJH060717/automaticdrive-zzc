"""Independent recomputation of geometry, motion and score from step CSV."""
import sys,json,math
from pathlib import Path
import pandas as pd,numpy as np,shapely as sh
from geometry import road,slot
D=Path(sys.argv[1])
a=pd.read_csv(D/'trials.csv').set_index('id')
b=pd.read_csv(D/'steps.csv')
assert a.index.is_unique and a.steps.sum()==len(b)
assert a.groupby('pair')['mode'].nunique().equals(a.groupby('pair').size())
assert (a.groupby('pair')[['lag','speed','initial_m','initial_deg','width','L']].nunique()==1).all().all()
sh.prepare(road)
worst=0;bad=0
for i,g in b.groupby('id',sort=False):
    r=a.loc[i]
    assert abs(g.e.abs().mean()-r.mae)<1.e-6 and abs(np.sqrt(np.mean(g.rate**2))-r.rateRms)<1.e-6
    assert abs(np.sqrt(np.mean(g.a**2))-r.accelRms)<1.e-6
    assert len(g)==r.steps and g.rate.abs().max()<r.rate+.0001 and g.steer.abs().max()<r.steer+.0001
    assert g.a.abs().max()<=1.0001 and g.v.abs().max()<=r.speed+.0001
    assert abs(np.quantile(g.ms,.95,method='inverted_cdf')-r.p95)<1e-6
    x,y,h,v,u=(g[k].to_numpy() for k in ['x','y','h','v','steer'])
    dx=.1*v[1:];dh=dx*np.tan(np.radians(u[1:]))/r.L
    residual=np.hypot(np.diff(x)-dx*np.cos(h[:-1]+dh/2),np.diff(y)-dx*np.sin(h[:-1]+dh/2))
    worst=max(worst,residual.max())
    assert residual.max()<2e-6 and np.max(abs(np.sin(np.diff(h)-dh)))<1e-6
    assert np.allclose(np.diff(u),.1*g.rate.to_numpy()[:-1],atol=2e-6)
    if r.suite=='history':continue
    sn,cs=np.sin(h),np.cos(h)
    corners=[np.c_[x+cs*z-sn*q,y+sn*z+cs*q] for z,q in [(r.front,r.width/2),(-r.rear,r.width/2),(-r.rear,-r.width/2),(r.front,-r.width/2)]]
    shape=sh.polygons(np.stack(corners,axis=1))
    outside=~sh.covers(road,shape)
    bad+=np.count_nonzero(outside!=g.off.to_numpy())
    assert int(outside.any())==r.off
    if r.scene=='crossing':
        clearance=sh.distance(shape,sh.points(np.full(len(g),12.),(g.t.to_numpy()-r.crossAt)*.85))-.3
        assert abs(clearance.min()-r.minGap)<2e-6
    if r.success:
        assert not r.hit and not r.off and r.end<=.2 and r.heading<=5
        if r.scene=='dock':assert sh.covers(slot,shape[-1])
assert bad==0
summary=dict(runs=len(a),steps=len(b),pairs=a.pair.nunique(),max_xy_residual_m=float(worst),footprint_disagreements=int(bad),steps_over_100ms=int(a.over.sum()))
print(summary)
(D/'validated.json').write_text(json.dumps(summary,indent=2))
keys=['suite','scene','mode','speed','lag','guard','crossAt','estimate','L']
def report(g):
    return pd.Series(dict(n=len(g),passed=g.success.sum(),mae_cm=g.mae.mean()*100,
        yaw_rms_deg=g.yawRms.mean(),accel_rms=g.accelRms.mean(),rate_rms=g.rateRms.mean(),
        reached_duration_s=g.loc[g.success==1,'duration'].mean(),boundary=g.off.sum(),contacts=g.hit.sum(),
        eligible=(g.osc>=0).sum(),osc=(g.osc==1).sum(),median_step_p95_ms=g.p95.median()))
a.groupby(keys,sort=False)[['mae','success','yawRms','rateRms','accelRms','duration','off','hit','osc','p95']].apply(report).reset_index().to_csv(D/'groups.csv',index=False,float_format='%.7g')
