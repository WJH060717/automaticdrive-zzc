"""Offline Apollo 9.0 protobuf adapter. No CyberRT channels are opened."""
import json, math
import numpy as np
from shapely.geometry import box,mapping
from modules.common_msgs.map_msgs.map_pb2 import Map
from modules.common_msgs.planning_msgs.planning_pb2 import ADCTrajectory
from modules.common_msgs.chassis_msgs.chassis_pb2 import Chassis
from park import C,ROOT,OUT,lanes,slot,loading,apron,road,paths,PathRef
base=ROOT/'apollo'
base.mkdir(exist_ok=True)
offset=np.array(C['offset'])
def point(p,xy):
    p.x,p.y=xy+offset
    p.z=0.
def curve(dst,xy):
    seg=dst.segment.add()
    seg.s=0
    seg.heading=math.atan2(*(xy[1]-xy[0])[::-1])
    seg.length=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum())
    point(seg.start_position,xy[0])
    for v in xy:point(seg.line_segment.point.add(),v)
    return seg.length
def overlap(m,lane,obj,kind,a,b):
    ov=m.overlap.add()
    ov.id.id='entry_'+obj.id.id
    lane.overlap_id.add().CopyFrom(ov.id)
    obj.overlap_id.add().CopyFrom(ov.id)
    link=ov.object.add()
    link.id.CopyFrom(lane.id)
    info=link.lane_overlap_info
    info.start_s=a;info.end_s=b;info.is_merge=False
    ref=ov.object.add()
    ref.id.CopyFrom(obj.id)
    getattr(ref,kind+'_overlap_info').SetInParent()
def mapfile():
    m=Map()
    h=m.header
    h.version=b'1.0';h.vendor=b'campus-simulation';h.district=b'local_test'
    h.projection.proj='+proj=utm +zone=51 +datum=WGS84 +units=m +no_defs'
    h.left,h.bottom,h.right,h.top=np.array(road.bounds)+np.tile(offset,2)
    for i,(name,xy,w,turn) in enumerate(lanes):
        lane=m.lane.add()
        lane.id.id=name;lane.speed_limit=C['max_forward'];lane.type=2;lane.turn=turn;lane.direction=1
        lane.length=curve(lane.central_curve,xy)
        if i:lane.predecessor_id.add().id=lanes[i-1][0]
        if i+1<len(lanes):lane.successor_id.add().id=lanes[i+1][0]
        ref=PathRef(xy,1)
        normal=np.c_[-np.sin(ref.theta),np.cos(ref.theta)]
        r=m.road.add()
        r.id.id='road_'+name
        r.type=3
        section=r.section.add()
        section.id.id='s_'+name
        section.lane_id.add().id=name
        for side,sign in [('left',1),('right',-1)]:
            edge=xy+sign*w*normal
            boundary=getattr(lane,side+'_boundary')
            boundary.length=curve(boundary.curve,edge)
            boundary.virtual=False
            typ=boundary.boundary_type.add()
            typ.s=0.
            typ.types.append(2 if i==0 else 4)
            b=section.boundary.outer_polygon.edge.add()
            b.type=2 if sign==1 else 3
            width=np.full(len(xy),w)
            if i==0:
                if sign==-1:width[ref.s<=23]=3.5
                else:width[(ref.s>=6)&(ref.s<=12)]=4.55
            outer=xy+sign*width[:,None]*normal
            curve(b.curve,outer if sign==1 else outer[::-1])
            for j in sorted(set(range(0,len(xy),5))|{len(xy)-1}):
                for suffix,value in [('_sample',w),('_road_sample',width[j])]:
                    q=getattr(lane,side+suffix).add()
                    q.s=ref.s[j];q.width=value
    cross=box(11.5,-1.55,12.5,1.55)
    for name,shape,kind in [('dock',slot,'parking_space'),('loading',loading,'parking_space'),('walk',cross,'crosswalk')]:
        obj=getattr(m,kind).add()
        obj.id.id=name
        if kind=='parking_space':obj.heading=0.
        for xy in list(shape.exterior.coords)[:-1]:point(obj.polygon.point.add(),np.array(xy))
        overlap(m,m.lane[0],obj,kind,shape.bounds[0],shape.bounds[2])
    target=base/'base_map.bin'
    target.write_bytes(m.SerializeToString())
    chk=Map.FromString(target.read_bytes())
    assert chk==m and len(chk.lane)==5 and len(chk.parking_space)==2 and len(chk.crosswalk)==1
    for a,b in zip(chk.lane,chk.lane[1:]):
        assert a.successor_id[0]==b.id and b.predecessor_id[0]==a.id
        p=a.central_curve.segment[0].line_segment.point[-1]
        q=b.central_curve.segment[0].line_segment.point[0]
        assert math.hypot(p.x-q.x,p.y-q.y)<1e-6
    for a in chk.lane:
        assert a.length>0 and a.speed_limit>0 and a.left_boundary.length>0 and a.right_boundary.length>0
    features=[dict(type='Feature',geometry=mapping(shape),properties={'name':n}) for n,shape in
              [('surface',road),('dock',slot),('apron',apron),('loading',loading),('walk',cross)]]
    (base/'areas_local.json').write_text(json.dumps(dict(frame='local metres',offset_m=offset.tolist(),features=features)))
    return {'lanes':len(chk.lane),'roads':len(chk.road),'links':4,'parking_spaces':2,'crosswalks':1,
            'overlaps':len(chk.overlap),'round_trip':True}
def trajectory(name,speed,d):
    # Recorded pose samples for offline interface tests, not plans for vehicle control.
    a=np.loadtxt(OUT/'traces'/f'{name}_{speed:.1f}_0_0_1.csv',skiprows=1,delimiter=',')
    msg=ADCTrajectory()
    msg.header.module_name='simulated_replay'
    msg.gear=Chassis.GEAR_REVERSE if d==-1 else Chassis.GEAR_DRIVE
    ds=np.r_[0,np.cumsum(np.linalg.norm(np.diff(a[:,1:3],axis=0),axis=1))]
    msg.total_path_length=ds[-1]
    msg.total_path_time=a[-1,0]
    for row,s in zip(a,ds):
        t,x,y,h,v=row[:5]
        p=msg.trajectory_point.add()
        p.relative_time=t;p.v=v
        pt=p.path_point
        pt.s=s;pt.x=x+offset[0];pt.y=y+offset[1];pt.theta=h;pt.kappa=math.tan(row[10])/C['wheelbase']
    f=base/(name+'.pb')
    f.write_bytes(msg.SerializeToString())
    back=ADCTrajectory.FromString(f.read_bytes())
    assert back==msg and all(p.v*d>=0 for p in back.trajectory_point)
    assert all(a.relative_time<b.relative_time and a.path_point.s<=b.path_point.s
               for a,b in zip(back.trajectory_point,back.trajectory_point[1:]))
    return len(a)
if __name__=='__main__':
    result=mapfile()
    result['samples']={n:trajectory(n,.6 if d<0 else (1. if n=='uturn' else 1.2),d) for n,(_,d) in paths().items()}
    (base/'checked.json').write_text(json.dumps(result,indent=2))
    print(result)
