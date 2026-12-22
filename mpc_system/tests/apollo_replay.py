"""python -m tests.apollo_replay APOLLO9_REPO MAP_AND_FIXTURES OUTPUT"""
from pathlib import Path
import sys,subprocess,shutil,math,tempfile,re,json,time
ap,fixtures,dst=map(lambda x:Path(x).resolve(),sys.argv[1:])
dst.mkdir(exist_ok=True,parents=True)
with tempfile.TemporaryDirectory() as t:
    files=set()
    def add(f):
        if f.startswith('google/') or f in files:return
        if not f.startswith('modules/common_msgs/') or '..' in Path(f).parts:raise ValueError(f)
        files.add(f)
        for i in re.findall('^import +"([^"]+)"',(ap/f).read_text(),re.M):add(i)
    for f in ['map_msgs/map','localization_msgs/localization','planning_msgs/planning','chassis_msgs/chassis']:
        add('modules/common_msgs/'+f+'.proto')
    subprocess.run(['protoc','-I.','-I'+str(Path(shutil.which('protoc')).resolve().parents[1]/'include'),
                    '--python_out='+t,*sorted(files)],cwd=ap,check=True)
    sys.path.insert(0,t)
    from modules.common_msgs.map_msgs.map_pb2 import Map
    from adapters.apollo_node import ADCTrajectory,LocalizationEstimate,Chassis,Engine,optimize,INPUT,OUTPUT
    mapdata=Map.FromString((fixtures/'base_map.bin').read_bytes())
    assert len(mapdata.lane)==5 and len(mapdata.parking_space)==2 and INPUT!=OUTPUT
    result={'lanes':len(mapdata.lane),'overlaps':len(mapdata.overlap),'crosswalks':len(mapdata.crosswalk),'shadow_topic':OUTPUT}
    with Engine() as engine:
        for scene in ('straight','reverse','left','uturn','dock','crossing'):
            msg=ADCTrajectory.FromString((fixtures/(scene+'.pb')).read_bytes())
            d=-1 if msg.gear==Chassis.GEAR_REVERSE else 1
            msg.header.timestamp_sec=1000.
            loc=LocalizationEstimate()
            f=msg.trajectory_point[0];p=f.path_point
            loc.header.timestamp_sec=1000.
            loc.pose.position.x=p.x;loc.pose.position.y=p.y+.1
            loc.pose.heading=p.theta
            loc.pose.linear_velocity.x=f.v*math.cos(p.theta)
            loc.pose.linear_velocity.y=f.v*math.sin(p.theta)
            out=optimize(msg,loc,engine)
            b=out.SerializeToString()
            (dst/(scene+'.pb')).write_bytes(b)
            a=ADCTrajectory.FromString(b).trajectory_point
            assert len(a)==27 and out.gear==msg.gear and abs(a[0].path_point.y-p.y-.1)<1e-7
            assert all(d*q.v>=-1e-6 and abs(q.path_point.kappa)<.67 for q in a)
            assert all(z.relative_time>q.relative_time and d*(z.path_point.s-q.path_point.s)>=0 for q,z in zip(a,a[1:]))
            result[scene]={'points':len(a),'signed_s':a[-1].path_point.s,'v0':a[0].v}
        for test in ('estop','stale','direction','time','short','nan'):
            x=ADCTrajectory();x.CopyFrom(msg)
            if test=='estop':x.estop.is_estop=True
            if test=='stale':x.header.timestamp_sec-=1
            if test=='direction':x.gear=Chassis.GEAR_REVERSE
            if test=='time':x.trajectory_point[1].relative_time=-1
            if test=='short':del x.trajectory_point[4:]
            if test=='nan':x.trajectory_point[0].path_point.x=float('nan')
            try:optimize(x,loc,engine)
            except ValueError:continue
            raise AssertionError(test)
    result['invalid_rejections']=6
    (dst/'replay.json').write_text(json.dumps(result,indent=2))
    print(result)
