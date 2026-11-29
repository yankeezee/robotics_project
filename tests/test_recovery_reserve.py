from dataclasses import replace
import pytest
from navigation.core import Circle,Command,Observation,Parameters,Pose
from navigation.reactive import ReactivePlanner
from navigation.recovery_planning import sequence_rollout


def observation(people=(),obstacles=(),pose=Pose(0,0,0)):
    return Observation(0,pose,(3,0),tuple(people),tuple(obstacles),1.3,
                       pedestrian_ids=tuple(f'p{i}' for i in range(len(people))))


def test_soft_extra_buffer_can_accept_a_hard_margin_safe_stopped_state():
    p=Parameters(recovery_enabled=True)
    obs=observation([Circle(0,.64,.25)])  # Physical gap .25, nominal adjusted gap .15.
    planner=ReactivePlanner(p)
    assert sequence_rollout(planner,obs,Command(),.064,(1,0),0,True) is None
    result=sequence_rollout(planner,obs,Command(),.064,(1,0),0,True,0)
    assert result is not None and result[1]==pytest.approx(.25)


@pytest.mark.parametrize('kind',['person','static','wall'])
def test_contingency_never_reduces_the_hard_margin_for_any_geometry(kind):
    p=Parameters(recovery_enabled=True,recovery_soft_model_buffer=True)
    if kind=='person': obs=observation([Circle(0,.58,.25)])
    elif kind=='static': obs=observation(obstacles=[Circle(0,.58,.25)])
    else: obs=observation(pose=Pose(0,.98,0))
    assert sequence_rollout(ReactivePlanner(p),obs,Command(),.064,(1,0),0,True,0) is None


def test_nominal_extra_reserve_remains_preferred_when_feasible():
    p=Parameters(recovery_enabled=True,recovery_soft_model_buffer=True)
    planner=ReactivePlanner(p)
    planner.command(observation(),Command(),.064)
    assert planner.diagnostics['strict_feasible_candidates']>0
    assert not planner.diagnostics['reserve_relaxed']
    assert planner.diagnostics['selected_model_buffer_m']==p.pedestrian_model_buffer
