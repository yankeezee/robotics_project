"""Separate development scenarios with responsive actors, not scripted paths."""
from dataclasses import dataclass
import hashlib
from .core import Pose, Circle
from .interactive_pedestrians import PedestrianSpec, PedestrianPopulation

INTERACTIVE_FAMILIES = tuple('interactive_'+k+s for s in ('','_hard')
    for k in ('crossing','oncoming','negotiation','stop_turn'))

@dataclass(frozen=True)
class InitialPedestrian:
    spec: PedestrianSpec
    @property
    def radius(self): return self.spec.radius
    def position(self,t):
        if t != 0: raise ValueError('Use the responsive population after initialization')
        from .core import Circle
        return Circle(*self.spec.initial_position,self.radius)

@dataclass(frozen=True)
class InteractiveScenario:
    family: str
    seed: int
    specs: tuple
    start: Pose = Pose(-3.,0.,0.)
    goal: tuple = (3.,0.)
    half_width: float = 1.6
    obstacles: tuple = ()
    events: tuple = ()
    @property
    def pedestrians(self): return tuple(InitialPedestrian(s) for s in sorted(self.specs,key=lambda s:s.id))
    def make_population(self):
        return PedestrianPopulation(self.specs,bounds=(-3.75,3.75,-self.half_width,self.half_width),seed=self.seed)
    def to_dict(self):
        from dataclasses import asdict
        return dict(family=self.family,seed=self.seed,start=asdict(self.start),goal=self.goal,
            half_width=self.half_width,obstacles=[asdict(c) for c in self.obstacles],events=[],population=self.make_population().scene_definition(),
            reference_robot_speed_m_s=.30,pairing='Identical initial conditions, policies and latent events; responsive paths may differ',
            dataset_role='development; not held-out evaluation')

def make_interactive_scenario(family,seed=0):
    if family not in INTERACTIVE_FAMILIES: raise ValueError(family)
    kind=family.removeprefix('interactive_').removesuffix('_hard')
    def person(id,pos,goals,**kwargs):
        digest=hashlib.sha256(f'{seed}:{id}'.encode()).digest()
        speed=.65+.12*int.from_bytes(digest[:2],'big')/65535
        return PedestrianSpec(id,pos,tuple(goals),seed=seed,preferred_speed=speed,**kwargs)
    if kind=='crossing':
        specs=[person('a_cross',(-.5,-1.15),[(-.5,1.15),(-.5,-1.15)],initial_wait_s=6.5),
            person('b_parallel',(1.5,1.15),[(-2.5,1.15),(2.5,1.15)]),
            person('c_center',(.8,.35),[(.8,-1.15),(.8,1.15)],initial_wait_s=9.)]
    elif kind=='oncoming':
        specs=[person('a_oncoming',(1.5,0.),[(-2.6,0.),(2.6,0.)]),
            person('b_reverse',(-1.3,-1.1),[(2.5,-1.1),(-2.5,-1.1)]),
            person('c_oncoming',(2.7,1.1),[(-2.5,1.1),(2.5,1.1)])]
    elif kind=='negotiation':
        specs=[person('a_cross',(-.6,-1.15),[(-.6,1.15),(-.6,-1.15)],initial_wait_s=6.,profile='noncooperative'),
            person('b_edge',(.8,1.15),[(2.8,1.15),(-2.,1.15)],initial_wait_s=3.),
            person('c_center',(2.4,0.),[(-2.4,0.),(2.4,0.)])]
    else:
        specs=[person('a_intent',(0.,-1.1),[(0.,.2),(1.8,.2),(0.,-1.1)],initial_wait_s=7.,waypoint_wait_s=1.5,turn_probability=.7,pause_interval_s=(3.,6.)),
            person('b_parallel',(2.6,1.15),[(-2.5,1.15),(2.5,1.15)]),
            person('c_center',(1.7,-.25),[(1.7,1.15),(-1.5,1.15)],initial_wait_s=12.)]
    if family.endswith('_hard'):
        specs += [person('d_extra',(-1.9,.95),[(2.6,.95),(-2.5,.95)],initial_wait_s=2.),
                  person('e_extra',(2.9,-1.15),[(-2.5,-1.15),(2.8,-1.15)],initial_wait_s=4.)]
    boundary = tuple(Circle(x,y,.30) for x in (-4.4,4.4) for y in (-1.2,-.6,0.,.6,1.2))
    return InteractiveScenario(family,seed,tuple(specs),obstacles=boundary)
