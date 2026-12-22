"""Actual devkit objects, generated tracks, no nuPlan database or scoring."""
import csv,sys,json,math
from pathlib import Path
from adapters.engine import Engine
from adapters.nuplan_planner import YardPlanner
from nuplan.planning.simulation.planner.abstract_planner import PlannerInput,PlannerInitialization
from nuplan.common.actor_state.ego_state import EgoState
from nuplan.common.actor_state.state_representation import StateSE2,StateVector2D,TimePoint
from nuplan.common.actor_state.dynamic_car_state import DynamicCarState
from nuplan.common.actor_state.vehicle_parameters import VehicleParameters
from nuplan.common.actor_state.tracked_objects import TrackedObjects
from nuplan.planning.simulation.history.simulation_history_buffer import SimulationHistoryBuffer
from nuplan.planning.simulation.controller.motion_model.kinematic_bicycle import KinematicBicycleModel
from nuplan.planning.simulation.observation.observation_type import DetectionsTracks
from nuplan.planning.simulation.simulation_time_controller.simulation_iteration import SimulationIteration
def test(d,angle):
    v=.6*d
    param=VehicleParameters(.86,1.35,.35,.52,1.05,'sim_cart','logistics',1.4)
    ego=EgoState.build_from_rear_axle(StateSE2(0.,.1,math.radians(angle)),StateVector2D(v,0.),
                    StateVector2D(0.,0.),0.,TimePoint(1000000),param)
    model=KinematicBicycleModel(param,math.radians(35))
    obs=DetectionsTracks(TrackedObjects([]))
    history=SimulationHistoryBuffer.initialize_from_list(10,[ego],[obs],.1)
    def ref(inp,init):
        x=inp.history.current_state[0].rear_axle.x
        return [dict(x=x+i*.1*v,y=0,h=0,k=0,v=v) for i in range(27)]
    series=[]
    with Engine() as e:
        planner=YardPlanner(e,ref,d)
        planner.initialize(PlannerInitialization([],StateSE2(20*d,0.,0.),None))
        for i in range(150):
            plan=planner.compute_trajectory(PlannerInput(SimulationIteration(ego.time_point,i),history,[]))
            assert plan.end_time.time_us-ego.time_us==2600000
            next_pose=plan.get_state_at_time(TimePoint(ego.time_us+100000))
            rate=(next_pose.tire_steering_angle-ego.tire_steering_angle)*10
            rate=max(-math.pi/6,min(math.pi/6,rate))
            action=DynamicCarState.build_from_rear_axle(param.rear_axle_to_center,
                StateVector2D(v,0.),StateVector2D(0.,0.),tire_steering_rate=rate)
            ego=model.propagate_state(ego,action,TimePoint(100000))
            history.append(ego,obs)
            series.append([d,angle,i+1,ego.time_us,ego.rear_axle.x,ego.rear_axle.y,ego.rear_axle.heading,ego.tire_steering_angle])
    assert ego.rear_axle.x*d>8 and all(math.isfinite(v) for a in series for v in a)
    return series
if __name__=='__main__':
    out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
    result=[]
    with (out/'nuplan_steps.csv').open('w') as f:
        w=csv.writer(f);w.writerow('direction start_deg step time_us x y heading steer'.split())
        for d in (1,-1):
            for a in (-3,0,3):
                tr=test(d,a);w.writerows(tr)
                result.append(dict(direction=d,initial_deg=a,steps=len(tr),end_y=tr[-1][5],mae=sum(abs(z[5]) for z in tr)/len(tr)))
    print(result)
    (out/'nuplan.json').write_text(json.dumps(result,indent=2))
