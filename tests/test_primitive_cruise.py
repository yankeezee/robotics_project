from navigation.core import Circle,Command,Observation,Parameters,Pose
from navigation.reactive import ReactivePlanner


def test_clear_lane_does_not_choose_slower_cruise_to_hit_a_nearby_scoring_target():
    p=Parameters(recovery_enabled=True,recovery_lane_primitive=True,recovery_dynamic_escape=True,
                 recovery_soft_model_buffer=True,recovery_primitive_nearest_side=True,
                 recovery_primitive_cruise_priority=True,horizon=4)
    obs=Observation(0,Pose(0,.86,0),(3,0),(Circle(-.4,0,.25),),(),1.3,pedestrian_ids=('p',))
    planner=ReactivePlanner(p)
    cmd=planner.command(obs,Command(.10,0),.064)
    assert planner.diagnostics['continuation_policy']=='lane_primitive'
    assert planner.diagnostics['speed_limit_m_s']==p.max_speed
    assert cmd.v>.10
    assert cmd.v<=.10+p.max_acceleration*.064+1e-10
    assert planner.diagnostics['predicted_min_clearance_m']>=p.safety_margin
