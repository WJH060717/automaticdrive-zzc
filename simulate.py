"""Closed loop bicycle simulation, fixed-weight receding horizon lateral tracker."""
import numpy as np, csv, math, json
from functools import lru_cache
from collections import deque, defaultdict
from shapely.geometry import Point
from shapely.prepared import prep
from park import C,OUT,PathRef,paths,body,road,slot
D=C['dt']
L=C['wheelbase']
MAX=math.radians(C['max_steer_deg'])
RATE=math.radians(C['max_rate_deg'])
surface=prep(road)
refs={name:PathRef(*v) for name,v in paths().items()}
def wrap(h):return math.atan2(math.sin(h),math.cos(h))
@lru_cache(None)
def gain(v,d):
    # e is signed left of travel. Vehicle heading error is relative to the body reference.
    A=np.array([[1.,D*v],[0.,1.]])
    B=np.array([[0.],[D*v*d/L]])
    Q=np.diag(np.array(C['Q'],float))
    P=Q.copy()
    for _ in range(C['horizon']):
        K=(B.T@P@A)/(C['R']+(B.T@P@B).item())
        P=Q+A.T@P@(A-B@K)
    return K[0]
def switches(a,dead=.03):
    side=count=last=run=0
    for z in a:
        sign=int(z>dead)-int(z< -dead)
        run=run+1 if sign==last else 1
        last=sign
        if sign and run==2 and sign!=side:
            count+=int(side!=0)
            side=sign
    return count
def detect(a,dead=.03):
    # 12 s sliding window. Four sustained side changes and non-decaying amplitude.
    n=round(12/D)
    if len(a)<n:return -1
    if switches(a,dead)<4:return 0
    for i in range(len(a)-n+1):
        w=a[i:i+n]
        if switches(w,dead)>=4 and np.ptp(w[n//2:])>=.8*np.ptp(w[:n//2]):return 1
    return 0
def drive(name,speed,case,lag=0,yielding=True):
    ref=refs[name]
    d=ref.d
    err,angle=C['initial'][case]
    yaw0=ref.theta[0]
    x,y=ref.xy[0]+err*np.array([-np.sin(yaw0),np.cos(yaw0)])
    h=wrap(yaw0+(math.pi if d<0 else 0)+math.radians(angle))
    u=0.;idx=0;queue=deque([0.]*lag)
    margin=999.; outside=False; tr=[]; reason='timeout'
    ped=C['pedestrian']
    assert speed<= (C['max_reverse'] if d<0 else C['max_forward'])
    # Constant cruise from first sample. Brake to end; yield from t=4 with a 1 m/s^2 deceleration.
    for k in range(int((ref.L/speed+20)/D)):
        t=k*D
        idx,s,e=ref.project(x,y,idx)
        H=np.interp(s,ref.s,ref.theta)+(math.pi if d<0 else 0)
        a=wrap(h-H)
        v=min(speed,math.sqrt(max(0,1.6*(ref.L-s))),max(0,(ref.L-s)/D))
        if name=='crossing' and yielding:
            v=min(v,max(0.,4.+speed-t,t-10.))
        ff=math.atan(d*L*np.interp(s,ref.s,ref.k))
        ke,kh=gain(speed,d)
        target=np.clip(ff-ke*e-kh*a,-MAX,MAX)
        queue.append(target)
        next_u=u+np.clip(queue.popleft()-u,-RATE*D,RATE*D)
        footprint=body(x,y,h)
        off=not surface.covers(footprint)
        outside|=off
        gap=999.
        if name=='crossing':
            center=Point(ped['x'],(t-ped['t_cross'])*ped['speed'])
            gap=footprint.distance(center)-ped['radius']
            margin=min(gap,margin)
        tr.append([t,x,y,h,d*v,s,e,a,ff,target,next_u,(next_u-u)/D,gap,int(off)])
        if abs(e)>2.5 or abs(a)>1.45:
            reason='diverged';break
        if ref.L-s<1.e-5:
            reason='reached';break
        u=next_u
        w=d*v*math.tan(u)/L
        x+=D*d*v*math.cos(h+.5*D*w)
        y+=D*d*v*math.sin(h+.5*D*w)
        h=wrap(h+D*w)
    tr=np.asarray(tr)
    final=np.linalg.norm(ref.xy[-1]-[x,y])
    in_slot=slot.covers(footprint) if name=='dock' else True
    ok=reason=='reached' and final<=.20 and abs(math.degrees(a))<=5 and in_slot and not outside and margin>0
    # Only use a straight, constant direction section for vibration classification.
    mask=(tr[:,0]>=1)&(np.abs(tr[:,4])>=.2)
    if name=='dock':mask &= tr[:,5]>=13.5
    seq=tr[mask,6]
    eligible=name in ('reverse','dock')
    summ=dict(scene=name,speed=speed,initial=case,delay_steps=lag,yielding=int(yielding),
      outcome=reason,success=int(ok),outside=int(outside),in_bay=int(in_slot) if name=='dock' else '',
      duration_s=t,steps=len(tr),mae_m=np.mean(np.abs(tr[:,6])),rms_m=np.sqrt(np.mean(tr[:,6]**2)),
      max_m=max(abs(tr[:,6])),end_m=final,end_heading_deg=abs(math.degrees(a)),
      max_steer_deg=math.degrees(max(abs(tr[:,10]))),max_rate_deg_s=math.degrees(max(abs(tr[:,11]))),
      closest_m=margin if name=='crossing' else '',collision=int(margin<=0),
      pp_m=np.ptp(seq) if eligible and len(seq) else '',side_changes=switches(seq) if eligible else '',
      residual_changes=switches((tr[:,10]-tr[:,8])[mask],math.radians(2)) if eligible else '')
    for cm in [2,3,5]:
        summ['osc_%dcm'%cm]=detect(seq,cm/100) if eligible else ''
    return summ,tr
def save(path,rows):
    with path.open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0],lineterminator=chr(10))
        writer.writeheader()
        for r in rows:writer.writerow({k:round(float(v),7) if isinstance(v,(float,np.floating)) else v for k,v in r.items()})
def run():
    rows=[];groups=defaultdict(list)
    traces=OUT/'traces'
    traces.mkdir(exist_ok=True)
    for name,ref in refs.items():
        speeds=[.4,.6] if ref.d<0 else ([1.2] if name=='crossing' else ([.4,.6,.8,1.,1.2,1.5] if name=='uturn' else [1.2,1.5]))
        for v in speeds:
            for lag in C['delays'] if ref.d<0 else [0]:
                for giveway in ([True,False] if name=='crossing' else [True]):
                    for j in range(len(C['initial'])):
                        r,a=drive(name,v,j,lag,giveway)
                        rid=f'{name}_{v:.1f}_{j}_{lag}_{int(giveway)}'
                        r['trace']=rid
                        np.savetxt(traces/(rid+'.csv'),a,delimiter=',',comments='',fmt='%.7f',
                                   header='t,x,y,body_yaw,signed_speed,station,lateral,heading_error,feedforward,requested,applied,steer_rate,clearance_or_999,outside')
                        rows.append(r)
                        groups[(name,v,lag,int(giveway))].append(r)
    save(OUT/'trials.csv',rows)
    table=[]
    for (name,v,lag,gw),g in groups.items():
        count=lambda key:sum(r[key]==1 for r in g)
        mean=lambda key:np.mean([r[key] for r in g])
        table.append(dict(scene=name,speed=v,lag=lag,yielding=gw,n=len(g),success=count('success'),
          outside=count('outside'),collision=count('collision'),mae=mean('mae_m'),rms=mean('rms_m'),end=mean('end_m'),
          max_abs=max(r['max_m'] for r in g),duration=mean('duration_s'),
          min_clearance=min(r['closest_m'] for r in g),osc2=count('osc_2cm'),osc3=count('osc_3cm'),osc5=count('osc_5cm'),
          eligible=sum(r['osc_3cm'] in (0,1) for r in g),mean_pp=np.mean([r['pp_m'] for r in g if r['pp_m']!='']) if any(r['pp_m']!='' for r in g) else ''))
    save(OUT/'groups.csv',table)
    print('trials',len(rows),'steps',sum(r['steps'] for r in rows))
if __name__=='__main__':run()
