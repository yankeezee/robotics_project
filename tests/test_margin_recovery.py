from dataclasses import replace
import pytest
from navigation.core import Circle,Command,Observation,Parameters,Pose
from navigation.reactive import ReactivePlanner
from navigation.predictive import PredictivePlanner
from navigation.recovery_planning import sequence_rollout

def params():
    return Parameters(recovery_enabled=True,recovery_dynamic_escape=True,
        recovery_restore_margin=True,recovery_soft_model_buffer=True,horizon=4.)

def scene(person=Circle(-.55,0,.25),obstacles=(),y=0):
    return Observation(0,Pose(0,y,0),(3,0),(person,),obstacles,1.3,pedestrian_ids=('a',))

def test_old_controller_traps_a_robot_inside_an_existing_margin_intrusion():
    p=replace(params(),recovery_restore_margin=False)
    assert sequence_rollout(ReactivePlanner(p),scene(),Command(.02,0),.064,(1,0),.2,model_buffer=0) is None

def test_escape_restores_margin_and_reports_the_actual_submargin_minimum():
    p=params()
    result=sequence_rollout(ReactivePlanner(p),scene(),Command(.02,0),.064,(1,0),.2,model_buffer=0)
    assert result is not None
    assert result[1]==pytest.approx(.16)
    assert result[2][-1]['phase']=='braking_tail'

def test_holding_inside_the_margin_is_not_a_valid_recovery():
    p=params()
    assert sequence_rollout(ReactivePlanner(p),scene(),Command(),.064,(1,0),0,True,0) is None

@pytest.mark.parametrize('kind',['wall','static','overlap','approaching'])
def test_recovery_cannot_accept_static_intrusion_overlap_or_further_approach(kind):
    p=params();obs=scene()
    if kind=='wall':obs=scene(y=1.)
    if kind=='static':obs=scene(obstacles=(Circle(.55,0,.25),))
    if kind=='overlap':obs=scene(person=Circle(-.35,0,.25))
    if kind=='approaching':obs=scene(person=Circle(.55,0,.25))
    assert sequence_rollout(ReactivePlanner(p),obs,Command(.02,0),.064,(1,obs.pose.y),.2,model_buffer=0) is None

def test_reactive_and_predictive_share_recovery_when_observed_people_are_stationary():
    p=params();obs=scene()
    a,b=ReactivePlanner(p),PredictivePlanner(p)
    assert a.command(obs,Command(),.064)==b.command(obs,Command(),.064)
    assert a.diagnostics['continuation_commands']==b.diagnostics['continuation_commands']


def test_curved_outward_motion_is_not_rejected_by_chord_error_at_initial_gap():
    from navigation.margin_recovery import MarginRecoveryGuard
    from navigation.core import advance
    p=params();obs=scene();guard=MarginRecoveryGuard(obs,p)
    cmd=Command(.1,.5);end=advance(obs.pose,cmd,.064)
    arc_error=abs(cmd.v*cmd.omega)*.064**2/8
    assert guard.check(obs,obs.pose,end,obs.pedestrians,obs.pedestrians,arc_error,cmd,.064)


def test_zero_translation_cannot_hide_an_inward_moving_person():
    from navigation.margin_recovery import MarginRecoveryGuard
    p=params();obs=scene();guard=MarginRecoveryGuard(obs,p)
    assert not guard.check(obs,obs.pose,obs.pose,obs.pedestrians,(Circle(-.54,0,.25),),0,Command(),.064)


def test_reserve_cannot_be_dropped_for_motion_from_an_initially_clear_state():
    p=replace(params(),recovery_keep_model_reserve=True)
    obs=scene(person=Circle(-1.,0,.25))
    assert sequence_rollout(ReactivePlanner(p),obs,Command(.02,0),.064,(1,0),.2,model_buffer=0) is None
    assert sequence_rollout(ReactivePlanner(p),obs,Command(.02,0),.064,(1,0),.2) is not None


def test_existing_reserve_intrusion_requires_restoration_but_preserves_hard_margin():
    obs=scene(person=Circle(-.64,0,.25))  # .25 m physical gap.
    p=replace(params(),recovery_keep_model_reserve=True)
    result=sequence_rollout(ReactivePlanner(p),obs,Command(.02,0),.064,(1,0),.2,model_buffer=0)
    assert result is not None and result[1]==pytest.approx(.25)
    assert sequence_rollout(ReactivePlanner(p),obs,Command(),.064,(1,0),0,True,0) is None
    assert sequence_rollout(ReactivePlanner(params()),obs,Command(),.064,(1,0),0,True,0) is not None


def test_protected_reserve_rejects_incompatible_parameters():
    with pytest.raises(ValueError):
        ReactivePlanner(Parameters(recovery_keep_model_reserve=True))
