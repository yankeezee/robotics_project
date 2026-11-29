"""Interactive people: reproducibility, bounded motion and actual interactions."""
from dataclasses import replace
import math

import pytest

from navigation.interactive_pedestrians import PedestrianPopulation,PedestrianSpec,RobotSnapshot,STATES


def spec(key,position,goals,**kwargs):
    return PedestrianSpec(key,position,tuple(goals),pause_interval_s=(0.,0.),
                          turn_interval_s=(0.,0.),**kwargs)


def test_deterministic_population_is_invariant_to_spec_order():
    specs=[spec('b',(-1.,-.65),[(1.,-.65)]),spec('a',(1.,.65),[(-1.,.65)])]
    one=PedestrianPopulation(specs,seed=42)
    two=PedestrianPopulation(list(reversed(specs)),seed=42)
    robot=RobotSnapshot(0,0)
    for tick in range(50):
        assert one.step(tick*.064,.064,robot)==two.step(tick*.064,.064,robot)
    assert one.scene_definition()==two.scene_definition()
    assert one.transitions==two.transitions


def test_motion_respects_acceleration_speed_and_wall_bounds():
    person=spec('walker',(-2.,.95),[(2.,.95),(-2.,.95)],preferred_speed=1.2)
    pop=PedestrianPopulation([person])
    previous=pop.states[0]
    for tick in range(160):
        state=pop.step(tick*.064,.064,RobotSnapshot(0,-1.))[0]
        assert math.hypot(state.vx-previous.vx,state.vy-previous.vy)<=person.max_acceleration*.064+1e-9
        assert math.hypot(state.vx,state.vy)<=1.2+1e-9
        assert -3.75+state.radius<=state.x<=3.75-state.radius
        assert -1.3+state.radius<=state.y<=1.3-state.radius
        assert not state.constraint_violation
        previous=state


def test_crossing_bot_goes_around_a_stationary_robot_and_resumes():
    pop=PedestrianPopulation([spec('cross',(0.,-1.),[(0.,1.)],repeat=False)])
    robot=RobotSnapshot(0.,0.)
    minimum=math.inf
    states=set()
    maximum_side=0.
    for tick in range(260):
        state=pop.step(tick*.064,.064,robot)[0]
        minimum=min(minimum,math.hypot(state.x,state.y)-state.radius-robot.radius)
        maximum_side=max(maximum_side,abs(state.x))
        states.add(state.state)
        assert not state.constraint_violation
    assert minimum>=pop.hard_buffer-1e-8
    assert maximum_side>.35
    assert pop.states[0].y>.75
    assert 'YIELD' in states and 'RESUME' in states


def test_two_head_on_people_do_not_overlap_and_make_progress():
    pop=PedestrianPopulation([spec('east',(-1.3,0.),[(1.8,0.)],repeat=False),
                              spec('west',(1.3,0.),[(-1.8,0.)],repeat=False)])
    for tick in range(220):
        a,b=pop.step(tick*.064,.064,RobotSnapshot(3.3,1.))
        assert math.hypot(a.x-b.x,a.y-b.y)>=a.radius+b.radius+pop.hard_buffer-1e-8
        assert not a.constraint_violation and not b.constraint_violation
    assert pop.states[0].x>1.4
    assert pop.states[1].x<-1.4


def test_presampled_intents_stay_identical_under_different_robot_interactions():
    person=PedestrianSpec('person',(0.,-1.),((0.,1.),(0.,-1.)),seed=77,
        pause_interval_s=(.8,1.1),pause_duration_s=(.2,.3),turn_interval_s=(1.,1.5),turn_probability=1.)
    a,b=PedestrianPopulation([person],seed=10),PedestrianPopulation([person],seed=10)
    declared=a.scene_definition()
    assert declared==b.scene_definition()
    for tick in range(70):
        a.step(tick*.064,.064,RobotSnapshot(0.,0.))
        b.step(tick*.064,.064,RobotSnapshot(3.,0.))
    assert a.scene_definition()==declared==b.scene_definition()
    # Event values and scheduled times are unaffected by interaction branches.
    assert [(e['time_s'],e['kind'],e['event_index']) for e in a.intent_log]==[(e['time_s'],e['kind'],e['event_index']) for e in b.intent_log]
    assert a.snapshot()!=b.snapshot()
    assert any(e['kind']=='pause' for e in a.intent_log)
    assert any(e['kind']=='turn' for e in a.intent_log)


def test_person_intent_stream_is_independent_of_population_order_and_size():
    a=PedestrianSpec('a',(-1.,-.7),((1.,-.7),),seed=123)
    b=PedestrianSpec('b',(1.,.7),((-1.,.7),),seed=456)
    alone=PedestrianPopulation([a],seed=80).scene_definition()['intent_events']['a']
    together=PedestrianPopulation([b,a],seed=80).scene_definition()['intent_events']['a']
    assert alone==together


def test_unobstructed_nearby_robot_does_not_freeze_a_pedestrian():
    pop=PedestrianPopulation([spec('flow',(-1.,.8),[(1.5,.8)],repeat=False)])
    for tick in range(45):
        pop.step(tick*.064,.064,RobotSnapshot(0.,0.))
    assert pop.states[0].x>.8
    assert pop.states[0].yield_time_s==0.


def test_repeated_crossing_has_real_state_progress_and_no_teleport():
    pop=PedestrianPopulation([spec('repeat',(.6,-1.),[(.6,1.),(.6,-1.)],preferred_speed=1.)])
    ys=[]
    previous=pop.states[0]
    for tick in range(220):
        state=pop.step(tick*.064,.064,RobotSnapshot(-3.,0.))[0]
        assert math.hypot(state.x-previous.x,state.y-previous.y)<=1.2*.064+1e-9
        assert state.state in STATES
        ys.append(state.y)
        previous=state
    assert max(ys)>.75
    assert any(y<-.75 for y in ys[100:])
    assert pop.states[0].path_length_m>4.


def test_wait_pause_and_noncooperative_profile_are_explicit():
    person=PedestrianSpec('wait',(-1.,-.7),((1.,-.7),),initial_wait_s=.5,profile='noncooperative',
        pause_interval_s=(1.,1.),pause_duration_s=(.25,.25),turn_interval_s=(0.,0.))
    pop=PedestrianPopulation([person])
    observed=set()
    for tick in range(50):
        state=pop.step(tick*.064,.064,RobotSnapshot(3.,1.))[0]
        observed.add(state.state)
        assert not state.constraint_violation
    assert {'WAIT','PAUSE','RESUME'}.issubset(observed)


def test_unavoidable_robot_contact_is_logged_without_teleport_or_acceleration_bypass():
    person=spec('blocked',(0.,0.),[(1.,0.)])
    pop=PedestrianPopulation([person])
    before=pop.states[0]
    after=pop.step(0.,.064,RobotSnapshot(0.,0.))[0]
    assert after.constraint_violation
    assert not pop.diagnostics['joint_feasible']
    assert math.hypot(after.vx,after.vy)<=person.max_acceleration*.064+1e-9
    assert math.hypot(after.x-before.x,after.y-before.y)<=1.2*.064


@pytest.mark.parametrize('bad',[float('nan'),float('inf')])
def test_nonfinite_spec_or_robot_is_rejected(bad):
    with pytest.raises(ValueError):
        PedestrianPopulation([spec('bad',(bad,0.),[(1.,0.)])])
    pop=PedestrianPopulation([spec('ok',(0.,0.),[(1.,0.)])])
    with pytest.raises(ValueError):
        pop.step(0.,.064,RobotSnapshot(bad,0.))
