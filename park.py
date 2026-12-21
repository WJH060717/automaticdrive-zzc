"""Shared geometry. Metres, radians, path stations increase in direction of travel."""
from pathlib import Path
import json
import numpy as np
from shapely.geometry import LineString, box, Polygon
from shapely.ops import unary_union
ROOT = Path(__file__).resolve().parent
C = json.loads((ROOT/'config.json').read_text())
OUT = ROOT/'results'
OUT.mkdir(exist_ok=True)
def line(x,y,X,Y):
    return np.linspace([x,y],[X,Y],1+int(np.ceil(np.hypot(X-x,Y-y)/.04)))
def arc(x,y,r,a,b):
    t=np.linspace(a,b,1+int(np.ceil(r*abs(a-b)/.04)))
    return np.c_[x+r*np.cos(t),y+r*np.sin(t)]
def join(*pieces):
    for a,b in zip(pieces,pieces[1:]):
        assert np.linalg.norm(a[-1]-b[0])<1e-7
    return np.concatenate([pieces[0]]+[a[1:] for a in pieces[1:]])
lanes=[
    ('entry',line(0,0,26,0),1.55,1),
    ('bend',arc(26,4,4,-np.pi/2,0),1.55,2),
    ('north',line(30,4,30,18),1.55,1),
    ('hairpin',arc(27.6,18,2.4,0,np.pi),1.15,4),
    ('south',line(25.2,18,25.2,7),1.15,1)]
slot=box(.8,-3,5.4,-1.2)
loading=box(6,1.55,12,4.55)
apron=box(0,-3.5,23,.2)
road=unary_union([LineString(a).buffer(w,cap_style=1) for _,a,w,_ in lanes]+[loading,apron]).buffer(1e-7)
def paths():
    t=np.linspace(0.,1.,301)
    shift=np.c_[22-12*t,-2.1*t**3*(10-15*t+6*t**2)]
    return {
        'straight':(line(2,0,23,0),1),
        'left':(join(line(19,0,26,0),lanes[1][1],line(30,4,30,12)),1),
        'reverse':(line(23,0,2,0),-1),
        'dock':(join(line(23,0,22,0),shift,line(10,-2.1,2,-2.1)),-1),
        'uturn':(join(line(30,10,30,18),lanes[3][1],line(25.2,18,25.2,10)),1),
        'crossing':(line(2,0,23,0),1)}
class PathRef:
    def __init__(self,xy,d):
        self.xy,self.d=xy,d
        self.delta=np.diff(xy,axis=0)
        lens=np.linalg.norm(self.delta,axis=1)
        self.u=self.delta/lens[:,None]
        self.s=np.r_[0,np.cumsum(lens)]
        self.L=self.s[-1]
        self.theta=np.unwrap(np.arctan2(*np.gradient(xy,self.s,axis=0).T[::-1]))
        self.k=np.gradient(self.theta,self.s)
    def project(self,x,y,index):
        lo=max(0,index-3)
        hi=min(len(self.u),index+18)
        z=np.array([x,y])-self.xy[lo:hi]
        ds=np.maximum(0,np.minimum((z*self.u[lo:hi]).sum(1),np.diff(self.s[lo:hi+1])))
        r=z-ds[:,None]*self.u[lo:hi]
        j=int(np.argmin((r*r).sum(1)))
        i=lo+j
        ux,uy=self.u[i]
        return i,self.s[i]+ds[j],ux*r[j,1]-uy*r[j,0]
def body(x,y,h):
    cs,sn=np.cos(h),np.sin(h)
    f,b,w=C['front'],C['rear'],C['width']/2
    return Polygon([(x+a*cs-bb*sn,y+a*sn+bb*cs) for a,bb in [(f,w),(-b,w),(-b,-w),(f,-w)]])
