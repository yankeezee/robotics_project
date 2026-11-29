"""Physical feasibility and model-isolation checks for the optional controller."""
from dataclasses import replace
import math
import random
import pytest

from navigation.core import Circle,Command,Observation,Parameters,Pose,wheel_speeds
from navigation.reactive import ReactivePlanner
from navigation.predictive import PredictivePlanner
from navigation.recovery_planning import reachable_command,sequence_rollout
from navigation.guidance import proximity_speed_limit


def observation(people=(),pose=Pose(0,0,0)):
    return Observation(0,pose,(3,0),tuple(people),(),1.3,
                       pedestrian_ids=tuple(f'p{i}' for i in range(len(people))))


def assert_reachable(current,previous,dt,p):
    assert 0 <= current.v <= p.max_speed+1e-10
    assert abs(current.omega) <= p.max_turn_rate+1e-10
    assert abs(current.v-previous.v) <= p.max_acceleration*dt+1e-10
    assert abs(current.omega-previous.omega) <= p.max_angular_acceleration*dt+1e-10
    assert max(map(abs,wheel_speeds(current,p))) <= p.max_wheel_speed+1e-10


def test_joint_projection_respects_dynamic_window_and_coupled_wheel_limit():
    p=Parameters(recovery_enabled=True)
    rng=random.Random(51)
    previous=Command()
    for _ in range(600):
        dt=rng.uniform(.015,.10)
        current=reachable_command(previous,rng.uniform(-.1,.4),rng.uniform(-3,3),dt,p,rng.uniform(0,.2))
        assert_reachable(current,previous,dt,p)
        previous=current


def test_continuation_timestamps_bound_each_velocity_change_including_first_transition():
    p=Parameters(recovery_enabled=True)
    planner=ReactivePlanner(p)
    first=Command(.0224,.16)
    result=sequence_rollout(planner,observation(),first,.064,(.18,.75),p.max_speed)
    assert result is not None
    profile=result[2]
    assert profile[0]['start_s']==0
    assert profile[1]['start_s']==pytest.approx(.064)
    previous=Command()
    previous_start=-.064
    for row in profile:
        cmd=Command(row['v_m_s'],row['omega_rad_s'])
        assert_reachable(cmd,previous,row['start_s']-previous_start,p)
        previous,previous_start=cmd,row['start_s']


def test_tail_rejects_a_trajectory_whose_horizon_alone_is_clear():
    p=Parameters(recovery_enabled=True,horizon=.8)
    planner=ReactivePlanner(p)
    assert sequence_rollout(planner,observation(),Command(.2,0),.064,(3,0),.2) is not None
    assert sequence_rollout(planner,observation([Circle(.9,0,.25)]),Command(.2,0),.064,(3,0),.2) is None


def test_prediction_hook_is_used_for_a_person_approaching_from_behind():
    class Approaching( ReactivePlanner ):
        def pedestrian_positions(self,obs,tau):
            return tuple(Circle(c.x+.5*tau,c.y,c.radius) for c in obs.pedestrians)
    p=Parameters(recovery_enabled=True)
    obs=observation([Circle(-.8,0,.25)])
    assert sequence_rollout(ReactivePlanner(p),obs,Command(.2,0),.064,(3,0),.2) is not None
    assert sequence_rollout(Approaching(p),obs,Command(.2,0),.064,(3,0),.2) is None


def test_stationary_models_produce_identical_commands_and_continuation():
    p=Parameters(recovery_enabled=True)
    obs=observation([Circle(0,-.05,.25)],pose=Pose(-3,0,0))
    reactive,predictive=ReactivePlanner(p),PredictivePlanner(p)
    assert reactive.command(obs,Command(),.064)==predictive.command(obs,Command(),.064)
    assert reactive.diagnostics['continuation_commands']==predictive.diagnostics['continuation_commands']


def test_checked_rear_escape_can_move_faster_than_the_radial_heuristic():
    p=Parameters(recovery_enabled=True)
    obs=observation([Circle(-.4,-.6,.25)])
    planner=ReactivePlanner(p)
    command=planner.command(obs,Command(),.064)
    assert planner.diagnostics['guidance_reason']=='forward_escape'
    assert planner.diagnostics['cap_override']
    assert command.v>proximity_speed_limit(obs,p)
    assert planner.diagnostics['predicted_min_clearance_m']>=p.safety_margin
    assert_reachable(command,Command(),.064,p)


def test_no_checked_path_does_not_claim_that_cap_override_was_executed():
    p=Parameters(recovery_enabled=True)
    obs=observation([Circle(.45,0,.25),Circle(-.45,0,.25)])
    planner=ReactivePlanner(p)
    assert planner.command(obs,Command(),.064)==Command()
    assert planner.diagnostics['failure_reason']=='no_checked_continuation'
    assert not planner.diagnostics['cap_override']


def test_predictive_reset_clears_committed_lane():
    p=Parameters(recovery_enabled=True)
    planner=PredictivePlanner(p)
    planner.command(observation([Circle(0,0,.25)],pose=Pose(-3,0,0)),Command(),.064)
    assert planner.recovery_guidance.lane_y is not None
    planner.reset()
    assert planner.recovery_guidance.lane_y is None
    assert planner._velocities==()
