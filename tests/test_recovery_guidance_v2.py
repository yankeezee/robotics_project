"""Staged tests: no active simulation source is changed by these drafts."""
from dataclasses import asdict,replace
from types import SimpleNamespace
import pytest

from navigation.core import Circle,Observation,Parameters,Pose
from navigation.recovery_guidance import RecoveryGuidance
from navigation.recovery_guidance_v2 import RecoveryGuidanceV2


def parameters(enabled=True):
    values=asdict(Parameters())
    values['recovery_yield_edges']=enabled
    return SimpleNamespace(**values)


def observation(people,ids=None,pose=Pose(-3.,0.,0.),goal=(3.,0.)):
    return Observation(0.,pose,goal,tuple(people),(),1.3,
                       pedestrian_ids=tuple(ids or [f'p{i}' for i in range(len(people))]))


def test_disabled_policy_matches_current_guidance_exactly():
    p=parameters(False)
    old,new=RecoveryGuidance(p),RecoveryGuidanceV2(p)
    for obs in [observation([Circle(0,-1,.25)]),
                observation([Circle(0,-.3,.25)]),
                observation([])]:
        assert new.choose(obs)==old.choose(obs)


def test_initial_five_person_station_requests_retreat_before_crossing():
    guide=RecoveryGuidanceV2(parameters())
    obs=observation([Circle(-2.396,-1,.25),Circle(-1.2,1,.25)],['first','second'])
    answer=guide.choose(obs)
    assert answer.reason=='edge_yield_retreat'
    assert answer.escape
    assert answer.target[0]==pytest.approx(-3.186)
    assert answer.target[0]<obs.pose.x
    assert guide.diagnostics['yield_person_id']=='first'


def test_yield_approach_and_hold_use_same_unchanged_margin_offset():
    guide=RecoveryGuidanceV2(parameters())
    obs=observation([Circle(0,-1,.25)])
    approach=guide.choose(obs)
    assert approach.reason=='edge_yield_approach'
    assert approach.target==pytest.approx((-.79,0))
    near=replace(obs,pose=Pose(-.81,0,0))
    hold=guide.choose(near)
    assert hold.reason=='edge_yield_hold'
    assert hold.target==(-.81,0)
    assert not hold.escape


def test_observed_opposite_edge_permanently_releases_gate():
    guide=RecoveryGuidanceV2(parameters())
    obs=observation([Circle(0,-1,.25)])
    guide.choose(obs)
    during=guide.choose(replace(obs,pedestrians=(Circle(0,-.1,.25),)))
    assert during.reason.startswith('edge_yield_')
    after=guide.choose(replace(obs,pedestrians=(Circle(0,.80,.25),)))
    assert not after.reason.startswith('edge_yield_')
    assert guide.edge_states['p0'].completed
    again=guide.choose(obs)
    assert not again.reason.startswith('edge_yield_')


def test_longitudinal_turn_releases_gate_after_observed_displacement():
    guide=RecoveryGuidanceV2(parameters())
    obs=observation([Circle(0,-1,.25)])
    guide.choose(obs)
    before=guide.choose(replace(obs,pedestrians=(Circle(.29,-.1,.25),)))
    assert before.reason.startswith('edge_yield_')
    after=guide.choose(replace(obs,pedestrians=(Circle(.31,-.1,.25),)))
    assert not after.reason.startswith('edge_yield_')
    assert guide.edge_states['p0'].completed


def test_center_oncoming_person_is_not_reclassified_at_a_later_edge():
    guide=RecoveryGuidanceV2(parameters())
    obs=observation([Circle(0,0,.25)])
    guide.choose(obs)
    answer=guide.choose(replace(obs,pedestrians=(Circle(0,1.,.25),)))
    assert not answer.reason.startswith('edge_yield_')
    assert guide.edge_states['p0'].initial_side==0


def test_stable_ids_make_yield_selection_invariant_to_observation_order():
    obs=observation([Circle(0,-1,.25),Circle(1,1,.25)],['a','b'])
    one=RecoveryGuidanceV2(parameters()).choose(obs)
    changed=replace(obs,pedestrians=tuple(reversed(obs.pedestrians)),pedestrian_ids=('b','a'))
    two=RecoveryGuidanceV2(parameters()).choose(changed)
    assert one==two


def test_static_edge_person_has_no_implicit_timeout_release():
    guide=RecoveryGuidanceV2(parameters())
    obs=observation([Circle(0,1,.25)],pose=Pose(-.8,0,0))
    first=guide.choose(obs)
    after=guide.choose(replace(obs,time=1000.))
    assert first==after
    assert after.reason=='edge_yield_hold'


def test_negative_goal_direction_has_mirrored_yield_and_retreat():
    guide=RecoveryGuidanceV2(parameters())
    obs=observation([Circle(0,-1,.25)],pose=Pose(.5,0,3.14),goal=(-3.,0.))
    answer=guide.choose(obs)
    assert answer.reason=='edge_yield_retreat'
    assert answer.target[0]==pytest.approx(.79)
    assert answer.target[0]>obs.pose.x


def test_reset_clears_first_observation_classification():
    guide=RecoveryGuidanceV2(parameters())
    guide.choose(observation([Circle(0,-1,.25)]))
    guide.reset()
    guide.choose(observation([Circle(0,0,.25)]))
    assert guide.edge_states['p0'].initial_side==0
