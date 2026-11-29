"""Script feasibility and legacy-benchmark preservation checks."""
import json
from pathlib import Path
import pytest
from navigation.core import Pose
from navigation.scenarios import PedestrianScript,Scenario,make_scenario
from navigation.pedestrian_behaviors import KINDS,make_pedestrian_scenario,validate_scripts


def test_all_legacy_heldout_cases_are_unchanged():
    archived=Path(__file__).resolve().parents[1]/'experiments/webots_paired_2026-11-24/cases.json'
    for case in json.loads(archived.read_text()):
        actual=json.loads(json.dumps(make_scenario(case['family'],case['seed']).to_dict()))
        assert actual==case


@pytest.mark.parametrize('kind',KINDS)
@pytest.mark.parametrize('count',[1,2,3,4,5])
def test_seeded_scripts_are_feasible_and_repeatable(kind,count):
    for seed in (30,31,32,100,777):
        case=make_pedestrian_scenario(kind,seed,count)
        assert case==make_scenario(f'multi_{kind}_{count}',seed)
        assert case==make_pedestrian_scenario(kind,seed,count)
        stats=validate_scripts(case)
        assert stats['pedestrians']==count
        assert stats['minimum_pedestrian_wall_gap_m'] >= .05-1e-10
        assert stats['minimum_pedestrian_pair_gap_m'] is None or stats['minimum_pedestrian_pair_gap_m'] >= .05
        assert stats['maximum_script_speed_m_s'] <= .8
        assert stats['initial_robot_gap_m'] > 0


def test_continuous_validation_rejects_between_endpoint_collision():
    a=PedestrianScript(.25,((0.,-1.,0.),(4.,1.,0.)))
    b=PedestrianScript(.25,((0.,1.,0.),(4.,-1.,0.)))
    case=Scenario('synthetic',0,Pose(-3.,0.,0.),(3.,0.),1.3,(a,b),())
    with pytest.raises(ValueError,match='paths overlap'):
        validate_scripts(case)


def test_stop_turn_has_a_real_pause_then_direction_change():
    case=make_pedestrian_scenario('stop_turn',30,5)
    for script in case.pedestrians:
        stop,turn,corner=script.waypoints[2:5]
        assert turn[0]-stop[0]==2
        assert stop[1:]==turn[1:]
        assert corner[1]>turn[1]
        assert corner[2]==turn[2]


@pytest.mark.parametrize('count',[0,6,True,1.5])
def test_invalid_counts_are_rejected(count):
    with pytest.raises(ValueError):
        make_pedestrian_scenario('crossing',30,count)


def test_validator_rejects_nonfinite_radius():
    person=PedestrianScript(float('nan'),((0.,0.,0.),))
    case=Scenario('synthetic',0,Pose(-3.,0.,0.),(3.,0.),1.3,(person,),())
    with pytest.raises(ValueError,match='radius'):
        validate_scripts(case)


def test_validator_checks_stationary_single_waypoint_people():
    a=PedestrianScript(.25,((0.,0.,0.),))
    b=PedestrianScript(.25,((0.,.2,0.),))
    case=Scenario('synthetic',0,Pose(-3.,0.,0.),(3.,0.),1.3,(a,b),())
    with pytest.raises(ValueError,match='paths overlap'):
        validate_scripts(case)
