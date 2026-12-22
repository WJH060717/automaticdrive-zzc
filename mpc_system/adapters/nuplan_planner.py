"""nuPlan 1.1.1 adapter for a supplied low-speed reference, single gear only."""
import math
from nuplan.common.actor_state.ego_state import EgoState
from nuplan.common.actor_state.state_representation import StateSE2,StateVector2D,TimePoint
from nuplan.planning.simulation.planner.abstract_planner import AbstractPlanner
from nuplan.planning.simulation.observation.observation_type import DetectionsTracks
from nuplan.planning.simulation.trajectory.interpolated_trajectory import InterpolatedTrajectory

class YardPlanner(AbstractPlanner):
    def __init__(self,engine,reference,gear):
        self.engine,self.reference,self.gear=engine,reference,gear
        self.initialization=None
    def name(self):return 'YardMPC'
    def initialize(self,initialization):self.initialization=initialization
    def observation_type(self):return DetectionsTracks
    def compute_planner_trajectory(self,current_input):
        ego,objects=current_input.history.current_state
        vehicle=ego.car_footprint.vehicle_parameters
        if abs(vehicle.wheel_base-1.05)>1e-5:
            raise ValueError('provide a 1.05 m wheelbase simulation vehicle')
        p=ego.rear_axle
        state=dict(x=p.x,y=p.y,h=p.heading,v=ego.dynamic_car_state.rear_axle_velocity_2d.x,
                   u=ego.tire_steering_angle)
        ref=self.reference(current_input,self.initialization)
        points=self.engine.plan(ref,state,self.gear)
        states=[ego]
        for i,a in enumerate(points[1:],1):
            states.append(EgoState.build_from_rear_axle(
                StateSE2(a['x'],a['y'],a['h']),StateVector2D(a['v'],0.),
                StateVector2D((a['v']-points[i-1]['v'])*10,0.),
                math.atan(1.05*self.gear*a['k']),TimePoint(ego.time_us+i*100000),vehicle))
        return InterpolatedTrajectory(states)
