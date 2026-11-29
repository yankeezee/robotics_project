from dataclasses import replace
import math
import pytest
from navigation.core import Circle,Command,Observation,Parameters,Pose,wheel_speeds
from navigation.reactive import ReactivePlanner
from navigation.recovery_guidance import RecoveryGuidance


def test_retreating_sidestep_changes_target_without_allowing_negative_body_speed():
    p=Parameters(recovery_enabled=True,recovery_yield_edges=True,
                 recovery_turn_before_drive=False,recovery_velocity_samples=3,
                 recovery_yaw_samples=7,recovery_sidestep_lead=-.18,horizon=4)
    obs=Observation(0,Pose(-3,0,0),(3,0),tuple(Circle(-.8+.9*i,-.074,.25) for i in range(5)),
                    (),1.3,pedestrian_ids=tuple(f'p{i}' for i in range(5)))
    guide=RecoveryGuidance(p).choose(obs)
    assert guide.target[0]<obs.pose.x and guide.target[1]>.6
    planner=ReactivePlanner(p)
    cmd=planner.command(obs,Command(),.064)
    assert 0<=cmd.v<=p.max_acceleration*.064+1e-10
    assert abs(cmd.omega)<=p.max_angular_acceleration*.064+1e-10
    assert max(map(abs,wheel_speeds(cmd,p)))<=p.max_wheel_speed
    assert planner.diagnostics['feasible_candidates']>0


def test_turn_before_drive_limits_the_first_executed_command_too():
    p=Parameters(recovery_enabled=True,recovery_turn_before_drive=True)
    obs=Observation(0,Pose(-3,0,0),(3,0),(Circle(-.8,-.07,.25),),(),1.3,pedestrian_ids=('p',))
    planner=ReactivePlanner(p)
    cmd=planner.command(obs,Command(),.064)
    assert cmd.v==0
    assert cmd.omega>0
