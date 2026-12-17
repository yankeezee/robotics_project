"""Kinematic development checks only. No Webots, robot, network or camera."""
import json
import math
import unittest
from pathlib import Path

try:
    from .policy import Policy, GOAL, DT, VMAX, WMAX, ACC, ALPHA, YAW
except ImportError:
    from policy import Policy, GOAL, DT, VMAX, WMAX, ACC, ALPHA, YAW


ORIGIN = (0., 0., 0.)
REST = (0., 0.)
ROOT = Path(__file__).resolve().parents[1]


def replay(at, predictive=True, memory=True):
    """The solver sees the current point only. at(index) supplies scripted positions."""
    controller = Policy(predictive, memory)
    x = y = yaw = v = w = peak = 0.
    closest = math.inf
    states = []
    for j in range(630):
        if j % 6 == 0:
            action = controller.step(j*.032, (x, y, yaw), (v, w), at(j), False)
            json.dumps(action, allow_nan=False)
            nv, nw = action['cmd']
            assert 0. <= nv <= VMAX and abs(nw) <= WMAX
            assert abs(nv) + .19*abs(nw) <= .60
            if action['state'] not in ('unknown', 'stop_limit', 'arrived'):
                assert abs(nv-v) <= ACC*DT+1e-8
                assert abs(nw-w) <= ALPHA*DT+1e-8
            v, w = nv, nw
            states.append(action['state'])
        x += v*.032*math.cos(yaw+w*.016)
        y += v*.032*math.sin(yaw+w*.016)
        yaw += w*.032
        assert abs(yaw) <= YAW+1e-8
        peak = max(peak, abs(y))
        px, py = at(j+1)
        dx, dy = px-x, py-y
        c, s = math.cos(yaw), math.sin(yaw)
        gap = math.hypot(max(0., abs(dx*c+dy*s)-.24), max(0., abs(dy*c-dx*s)-.21))-.30
        wall = 2.1-abs(y)-.24*abs(s)-.21*abs(c)
        closest = min(closest, gap, wall)
        reached = math.hypot(GOAL-x, y) < .18
        if closest <= 0. or reached:
            break
    return dict(clean=reached and closest > 0., min_gap=closest, peak=peak, states=states,
                end_y=y, seconds=(j+1)*.032)


class TestPolicy(unittest.TestCase):
    def test_unknown_stays_stopped(self):
        p = Policy(True, True)
        for t in (0., .192, 1., 10.):
            self.assertEqual(p.step(t, ORIGIN, REST, None, False)['cmd'], [0., 0.])
        self.assertGreater(p.step(11., ORIGIN, REST, None, True)['cmd'][0], 0.)

    def test_independent_factors(self):
        for predictive in (False, True):
            for memory in (False, True):
                p = Policy(predictive, memory)
                p.step(0., ORIGIN, REST, (2., .20), False)
                now = p.step(.2, ORIGIN, REST, (1.90, .20), False)
                lost = p.step(.4, ORIGIN, REST, None, False)
                self.assertTrue(lost['coast'])
                self.assertAlmostEqual(lost['used'][0], 1.8 if memory else 1.9)
                for r in (now, lost):
                    self.assertAlmostEqual(r['velocity'][0], -.5)
                    self.assertAlmostEqual(r['rollout_velocity'][0], -.5 if predictive else 0.)
                self.assertTrue(p.step(.6, ORIGIN, REST, None, False)['coast'])
                off = p.step(.601, ORIGIN, REST, None, False)
                self.assertEqual(off['cmd'], [0., 0.])
                self.assertFalse(off['coast'])
                self.assertEqual(off['state'], 'unknown')

    def test_clear_clears_old_observation(self):
        p = Policy(True, True)
        p.step(0., ORIGIN, REST, (2.1, .10), False)
        free = p.step(.192, ORIGIN, REST, None, True)
        self.assertIsNone(free['last_seen'])
        self.assertIsNone(free['used'])
        self.assertGreater(free['cmd'][0], 0.)
        self.assertEqual(p.step(.384, ORIGIN, REST, None, False)['state'], 'unknown')

    def test_expired_history_does_not_set_new_velocity(self):
        p = Policy(True, True)
        p.step(.1, ORIGIN, REST, (2., .1), False)
        r = p.step(.9, ORIGIN, REST, (1., -.1), False)
        self.assertEqual(r['velocity'], [0., 0.])

    def test_old_traces(self):
        for scene in ('cross', 'oncoming'):
            for seed in (511, 512):
                path = ROOT/'dec16'/'webots'/f'{scene}{seed}.json'
                points = json.loads(path.read_text())
                for pred in (True, False):
                    at = lambda j: points[min(j, len(points)-1)]
                    outcome = replay(at, pred, True)
                    self.assertEqual(outcome, replay(at, pred, False))
                    print(path.stem, pred, {k: v for k, v in outcome.items() if k != 'states'})
                    if pred:
                        self.assertTrue(outcome['clean'])
                        if scene == 'cross':
                            self.assertIn('yield', outcome['states'])
                        else:
                            self.assertGreater(outcome['peak'], .18)
                            self.assertLess(abs(outcome['end_y']), .05)

    def test_synthetic_paths(self):
        for at in (lambda j: (1.55, 0.),
                   lambda j: (2.55-.55*j*.032, 0.),
                   lambda j: (1.45, .95-.7*max(0., j*.032-2.2))):
            self.assertTrue(replay(at)['clean'])


if __name__ == '__main__':
    unittest.main()
