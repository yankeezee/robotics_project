import math
from navigation.interactive_scenarios import INTERACTIVE_FAMILIES, make_interactive_scenario
from navigation.interactive_pedestrians import RobotSnapshot

def test_all_scenes_fit_the_proxy_world_and_have_consistent_ids():
    for family in INTERACTIVE_FAMILIES:
        scene=make_interactive_scenario(family,110)
        population=scene.make_population()
        assert len(scene.specs)==(5 if family.endswith('_hard') else 3)
        for adapter,state in zip(scene.pedestrians,population.states):
            assert adapter.spec.id==state.id
            assert adapter.position(0)==population.circles[population.ids.index(state.id)]
            assert abs(state.y)+state.radius<scene.half_width
            assert math.hypot(state.x-scene.start.x,state.y-scene.start.y)>state.radius+.4
        for i,a in enumerate(population.states):
            for b in population.states[i+1:]:
                assert math.hypot(a.x-b.x,a.y-b.y)>a.radius+b.radius
        assert len(scene.obstacles)==10

def test_repeated_seed_reproduces_latent_events_and_current_motion():
    scene=make_interactive_scenario('interactive_stop_turn',110)
    a,b=scene.make_population(),scene.make_population()
    assert a.scene_definition()==b.scene_definition()
    for i in range(30):
        robot=RobotSnapshot(-3.,0.,radius=.4)
        assert a.step(i*.064,.064,robot)==b.step(i*.064,.064,robot)
    assert a.snapshot()==b.snapshot()
