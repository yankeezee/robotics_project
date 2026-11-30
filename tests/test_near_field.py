from dataclasses import replace
from navigation.core import Circle,Command,Observation,Parameters,Pose
from navigation.near_field import observed_velocities,interval_clear

def obs(time,x,ids=('a',)):
    return Observation(time,Pose(0,0,0),(3,0),(Circle(x,0,.25),),(),1.6,pedestrian_ids=ids)

def params():
    return Parameters(robot_radius=.4,recovery_restore_margin=True,
        recovery_near_field_guard=True)

def test_velocity_history_is_causal_and_stable_id_based():
    assert observed_velocities(None,obs(0,1),1.2)==(None,)
    assert observed_velocities(obs(0,1),obs(.1,.92),1.2)[0][0] < -.79
    assert observed_velocities(obs(0,1),obs(.1,.92,('new',)),1.2)==(None,)
    assert observed_velocities(obs(0,1),obs(1,.92),1.2)==(None,)

def test_guard_rejects_an_approaching_person_that_stationary_geometry_misses():
    p=params();o=obs(0,.95)
    assert not interval_clear(o,o.pose,Command(.2,0),0,.4,.064,((-.8,0),),p)

def test_acceleration_uncertainty_can_reject_a_stationary_model_acceptance():
    p=params();o=obs(0,.95)
    assert interval_clear(o,o.pose,Command(),0,.4,.064,((0.,0.),),replace(p,pedestrian_acceleration_bound=0))
    assert not interval_clear(o,o.pose,Command(),0,.4,.064,((0.,0.),),p)

def test_far_person_does_not_prevent_motion_and_guard_has_a_finite_horizon():
    p=params();o=obs(0,3.)
    assert interval_clear(o,o.pose,Command(.2,0),0,.4,.064,((-.8,0.),),p)
    assert interval_clear(o,o.pose,Command(.2,0),.4,.064,.064,((-.8,0.),),p)


def test_both_navigation_models_use_the_same_causal_near_field_estimates():
    from navigation.reactive import ReactivePlanner
    from navigation.predictive import PredictivePlanner
    p=replace(params(),recovery_enabled=True)
    a,b=ReactivePlanner(p),PredictivePlanner(p)
    for current in [obs(0,3.),obs(.064,2.95)]:
        a.command(current,Command(),.064)
        b.command(current,Command(),.064)
        assert a.diagnostics['near_field_velocity_m_s']==b.diagnostics['near_field_velocity_m_s']
    assert a.diagnostics['near_field_velocity_m_s'][0][0]<-.78
    b.reset()
    assert b._previous_observation is None
