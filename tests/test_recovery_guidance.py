"""Geometric/hysteresis checks for shared current-position recovery guidance."""
from dataclasses import replace
import math
import pytest

from navigation.core import Circle,Observation,Parameters,Pose
from navigation.recovery_guidance import RecoveryGuidance


def observation(people,ids=None,pose=Pose(-3,0,0),obstacles=()):
    return Observation(0,pose,(3,0),tuple(people),tuple(obstacles),1.3,
                       pedestrian_ids=tuple(ids or [f'p{i}' for i in range(len(people))]))


def test_near_behind_crossing_person_acquires_forward_escape():
    obs=observation([Circle(-2.396,-.70,.25)],pose=Pose(-2.20,0,0))
    answer=RecoveryGuidance(Parameters()).choose(obs)
    assert answer.active and answer.escape
    assert answer.reason=='forward_escape'
    assert answer.target[0]>obs.pose.x
    assert answer.target[1]==obs.pose.y
    assert answer.pedestrian_ids==('p0',)


def test_oncoming_caravan_gets_an_early_lateral_target():
    obs=observation([Circle(-.8+.9*i,-.074,.25) for i in range(5)])
    answer=RecoveryGuidance(Parameters()).choose(obs)
    assert answer.active and answer.escape
    assert answer.lane_y>.60
    assert answer.target[0]-obs.pose.x<=.20
    assert answer.corridor_clearance_m>=.30-1e-9


def test_choice_checks_static_obstacles_and_people_on_both_sides():
    center=Circle(-.8,0,.25)
    upper=Circle(-1.0,.8,.25)
    obs=observation([center,upper])
    answer=RecoveryGuidance(Parameters()).choose(obs)
    assert answer.lane_y<-.60
    obstacle=Circle(-1.0,-.8,.25)
    # Blocking the lower lane too cannot retain the same false-clear score.
    both=RecoveryGuidance(Parameters()).choose(replace(obs,obstacles=(obstacle,)))
    assert both.corridor_clearance_m<answer.corridor_clearance_m


def test_reordering_stable_ids_and_small_noise_preserves_commitment():
    guide=RecoveryGuidance(Parameters())
    obs=observation([Circle(-.8,-.001,.25),Circle(.1,.001,.25)],['a','b'])
    first=guide.choose(obs)
    changed=replace(obs,time=.064,pedestrians=(Circle(.1,-.001,.25),Circle(-.8,.001,.25)),
                    pedestrian_ids=('b','a'))
    second=guide.choose(changed)
    assert first.lane_y*second.lane_y>0
    assert abs(first.lane_y-second.lane_y)<.03
    assert first.pedestrian_ids==second.pedestrian_ids


def test_commitment_keeps_next_person_after_first_is_behind():
    guide=RecoveryGuidance(Parameters())
    obs=observation([Circle(-.8,-.05,.25),Circle(.1,-.05,.25)],['a','b'])
    first=guide.choose(obs)
    later=replace(obs,pose=Pose(-.2,first.lane_y,0),
                  pedestrians=(Circle(-1.2,-.05,.25),Circle(.1,-.05,.25)))
    answer=guide.choose(later)
    assert answer.active
    assert 'b' in answer.pedestrian_ids
    assert answer.lane_y*first.lane_y>0


def test_no_people_restores_nominal_waypoint_and_reset():
    guide=RecoveryGuidance(Parameters())
    guide.choose(observation([Circle(-.8,-.05,.25)]))
    empty=replace(observation([]),waypoint=(-1.,.2))
    answer=guide.choose(empty)
    assert answer.target==empty.waypoint
    assert not answer.active and not answer.escape
    assert guide.lane_y is None


def test_forward_escape_does_not_ignore_front_obstacle():
    obs=observation([Circle(-2.4,-.55,.25)],pose=Pose(-2.2,0,0),
                    obstacles=(Circle(-1.7,0,.25),))
    answer=RecoveryGuidance(Parameters()).choose(obs)
    assert answer.reason!='forward_escape'


@pytest.mark.parametrize('ids',[(),('same','same')])
def test_missing_or_duplicate_ids_are_rejected(ids):
    obs=observation([Circle(0,0,.25),Circle(1,0,.25)])
    with pytest.raises(ValueError,match='stable ID'):
        RecoveryGuidance(Parameters()).choose(replace(obs,pedestrian_ids=ids))
