"""Apollo v9 shadow node, for recorded or simulated messages only."""
import math,logging,bisect,threading
from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationEstimate
from modules.common_msgs.planning_msgs.planning_pb2 import ADCTrajectory
from modules.common_msgs.chassis_msgs.chassis_pb2 import Chassis
from .engine import Engine
INPUT='/apollo/planning'
OUTPUT='/logistics/sim/mpc_trajectory'
POSE='/apollo/localization/pose'

def optimize(msg,loc,engine):
    d={Chassis.GEAR_DRIVE:1,Chassis.GEAR_REVERSE:-1}.get(msg.gear)
    if not d or not msg.HasField('gear') or msg.estop.is_estop or len(msg.trajectory_point)<2:
        raise ValueError('missing gear, emergency or empty input')
    if not (msg.header.HasField('timestamp_sec') and loc.header.HasField('timestamp_sec')):
        raise ValueError('timestamp required')
    delta=loc.header.timestamp_sec-msg.header.timestamp_sec
    if not math.isfinite(delta) or abs(delta)>.2:raise ValueError('stale pose/plan pair')
    pose=loc.pose
    if not pose.HasField('heading') or not pose.HasField('position') or not pose.HasField('linear_velocity'):
        raise ValueError('incomplete localization')
    h=pose.heading
    v=pose.linear_velocity.x*math.cos(h)+pose.linear_velocity.y*math.sin(h)
    u=math.atan(1.05*pose.angular_velocity.z/v) if abs(v)>.1 and pose.HasField('angular_velocity') else 0.
    state=dict(x=pose.position.x,y=pose.position.y,h=h,v=v,u=u)
    pts=msg.trajectory_point
    times=[p.relative_time for p in pts]
    if any(not math.isfinite(z) for z in times) or any(b<=a for a,b in zip(times,times[1:])):
        raise ValueError('time must increase')
    if times[0]>delta+.025 or times[-1]<delta+2.6-1e-5:raise ValueError('insufficient future coverage')
    if any(p.v*d<-.001 or not p.HasField('path_point') or not p.HasField('v') for p in pts):
        raise ValueError('mixed direction or missing field')
    ref=[]
    for j in range(27):
        t=delta+j*.1;i=max(1,min(len(times)-1,bisect.bisect_left(times,t)))
        a,b=pts[i-1],pts[i];f=max(0,min(1,(t-times[i-1])/(times[i]-times[i-1])))
        A,B=a.path_point,b.path_point
        dh=math.remainder(B.theta-A.theta,2*math.pi)
        ref.append(dict(x=A.x+f*(B.x-A.x),y=A.y+f*(B.y-A.y),h=A.theta+f*dh,
                        k=d*(A.kappa+f*(B.kappa-A.kappa)),v=a.v+f*(b.v-a.v)))
    data=engine.plan(ref,state,d)
    out=ADCTrajectory()
    out.header.CopyFrom(msg.header)
    out.header.timestamp_sec=loc.header.timestamp_sec
    out.header.module_name='logistics_shadow_mpc'
    out.gear=msg.gear
    s=0.
    for i,z in enumerate(data):
        if i:s+=d*math.hypot(z['x']-data[i-1]['x'],z['y']-data[i-1]['y'])
        a=out.trajectory_point.add()
        a.relative_time=i*.1;a.v=z['v']
        a.a=(data[min(i+1,26)]['v']-a.v)*10
        pt=a.path_point
        pt.x=z['x'];pt.y=z['y'];pt.theta=z['h'];pt.kappa=d*z['k'];pt.s=s
    out.total_path_length=abs(s);out.total_path_time=2.6
    return out

def main():
    from cyber.python.cyber_py3 import cyber
    cyber.init()
    try:
        node=cyber.Node('logistics_shadow_mpc')
        writer=node.create_writer(OUTPUT,ADCTrajectory)
        lock=threading.Lock()
        latest=None
        with Engine() as engine:
            def on_pose(msg):
                nonlocal latest
                with lock:latest=msg
            def on_plan(msg):
                with lock:loc=latest
                if loc is None:return
                try:writer.write(optimize(msg,loc,engine))
                except (ValueError,OSError,TimeoutError) as exc:logging.warning('skipped: %s',exc)
            readers=[node.create_reader(POSE,LocalizationEstimate,on_pose),
                     node.create_reader(INPUT,ADCTrajectory,on_plan)]
            node.spin()
    finally:cyber.shutdown()
if __name__=='__main__':main()
