from dataclasses import replace
import math
from navigation.core import Circle,Command,Observation,Parameters,Pose
from navigation.reactive import ReactivePlanner


def parameters():
    return Parameters(recovery_enabled=True,recovery_yield_edges=True,recovery_goal_shortcut=True,
        recovery_lane_primitive=True,recovery_dynamic_escape=True,recovery_soft_model_buffer=True,
        recovery_primitive_nearest_side=True,recovery_primitive_cruise_priority=True,horizon=4)


def test_clear_goal_corridor_releases_a_passing_lane_even_after_x_overshoot():
    obs=Observation(0,Pose(3.05,.86,0),(3,0),(Circle(2.8,-1,.25),),(),1.3,pedestrian_ids=('p',))
    planner=ReactivePlanner(parameters())
    planner.recovery_guidance.choose(replace(obs,pose=Pose(0,0,0),pedestrians=(Circle(2.4,-1,.25),)))
    planner._lane_commitment=.86
    planner.command(obs,Command(),.064)
    assert planner.diagnostics['guidance_reason']=='goal_corridor'
    assert planner.diagnostics['target']==obs.goal
    assert planner._lane_commitment is None
    assert planner.diagnostics['feasible_candidates']>0


def test_goal_turn_facing_a_nearby_wall_can_rotate_without_pushing_forward():
    obs=Observation(0,Pose(2.9,.86,math.pi/2),(3,0),(),(),1.3)
    planner=ReactivePlanner(parameters())
    command=planner.command(obs,Command(),.064)
    assert command.v==0
    assert abs(command.omega)>0
    assert planner.diagnostics['feasible_candidates']>0


def test_goal_shortcut_does_not_ignore_an_obstruction_on_the_direct_segment():
    obs=Observation(0,Pose(1,.86,0),(3,0),(Circle(2,.43,.25),),(),1.3,pedestrian_ids=('p',))
    planner=ReactivePlanner(parameters());planner.command(obs,Command(),.064)
    assert planner.diagnostics['guidance_reason']!='goal_corridor'
