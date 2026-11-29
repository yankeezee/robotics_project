from dataclasses import replace
import math
import pytest
from navigation.core import Circle,Command,Observation,Parameters,Pose,advance
from navigation.scenarios import make_scenario
from navigation.reactive import ReactivePlanner
from navigation.predictive import PredictivePlanner
from navigation.maneuvers import lane_command
from navigation.recovery_planning import sequence_rollout
from development import simulate


def parameters():
    return Parameters(recovery_enabled=True,recovery_yield_edges=True,
        recovery_velocity_samples=3,recovery_yaw_samples=7,recovery_sidestep_lead=-.18,
        horizon=4,recovery_soft_model_buffer=True,recovery_drive_during_turn=True,
        recovery_heading_gain=6,recovery_lane_primitive=True,recovery_dynamic_escape=True,
        recovery_primitive_nearest_side=True)


def test_continuing_escape_can_be_safe_when_stopping_into_an_approaching_person_is_not():
    class Approaching(ReactivePlanner):
        def pedestrian_positions(self,obs,tau):
            return tuple(Circle(c.x-.4948878782037416*tau,c.y,c.radius) for c in obs.pedestrians)
    p=parameters();scenario=make_scenario('multi_oncoming_5',56)
    old,new=Approaching(replace(p,recovery_dynamic_escape=False)),Approaching(p)
    pose,previous,t=scenario.start,Command(),0.
    found=False
    for _ in range(55):
        people=tuple(s.position(t) for s in scenario.pedestrians)
        obs=Observation(t,pose,scenario.goal,people,(),1.3,
                        pedestrian_ids=tuple(f'p{i}' for i in range(5)))
        cmd=lane_command(pose,-.86,scenario.goal,previous,.064,p,.2)
        safe=sequence_rollout(new,obs,cmd,.064,(pose.x+.4,-.86),.2,model_buffer=0,primitive_lane=-.86)
        stopping=sequence_rollout(old,obs,cmd,.064,(pose.x+.4,-.86),.2,model_buffer=0,primitive_lane=-.86)
        if safe is not None and stopping is None:
            found=True
            assert safe[1]>=p.safety_margin
            break
        pose,previous,t=advance(pose,cmd,.064),cmd,t+.064
    assert found,'The regression must expose the stop-in-front-of-a-moving-person trap'


@pytest.mark.parametrize('kind',['wall','static'])
def test_dynamic_escape_still_requires_a_bounded_stop_against_static_geometry(kind):
    p=parameters();planner=ReactivePlanner(p)
    if kind=='wall':
        obs=Observation(0,Pose(0,.94,math.pi/2),(3,0),(),(),1.3)
    else:
        obs=Observation(0,Pose(0,0,0),(3,0),(),(Circle(.64,0,.25),),1.3)
    assert sequence_rollout(planner,obs,Command(.2,0),.064,(3,0),.2,model_buffer=0) is None


def test_stationary_models_share_the_lane_primitive_exactly():
    p=parameters();obs=Observation(0,Pose(-3,0,0),(3,0),
        tuple(Circle(-.8+.9*i,.01,.25) for i in range(5)),(),1.3,
        pedestrian_ids=tuple(f'p{i}' for i in range(5)))
    a,b=ReactivePlanner(p),PredictivePlanner(p)
    assert a.command(obs,Command(),.064)==b.command(obs,Command(),.064)
    assert a.diagnostics['continuation_policy']==b.diagnostics['continuation_policy']=='lane_primitive'
    assert a.diagnostics['continuation_commands']==b.diagnostics['continuation_commands']
    assert a.diagnostics['lane_y']<0


@pytest.mark.parametrize('mode',['reactive','predictive'])
def test_fast_oncoming_development_regression_clears_the_encounter(mode):
    p=replace(parameters(),timeout=6)
    result=simulate('multi_oncoming_5',56,p,mode=mode)
    assert result['outcome']!='collision'
    assert result['min_pedestrian_clearance_m']>=p.safety_margin
    assert result['min_obstacle_clearance_m']>=p.safety_margin
    assert all(result['events_reached'].values())
