import math
import unittest
from animate_navigation import advance,continuation

class LoggedPlanningGeometryTests(unittest.TestCase):
    def test_straight_and_quarter_circle(self):
        self.assertEqual(advance((0.,0.,0.),.2,0.,2.),(.4,0.,0.))
        x,y,a=advance((0.,0.,0.),1.,1.,math.pi/2)
        self.assertAlmostEqual(x,1.);self.assertAlmostEqual(y,1.);self.assertAlmostEqual(a,math.pi/2)

    def test_stored_braking_tail_is_preserved(self):
        diag={'continuation_commands':[
            {'start_s':0.,'duration_s':1.,'v_m_s':.2,'omega_rad_s':0.,'phase':'continuation'},
            {'start_s':1.,'duration_s':.5,'v_m_s':.1,'omega_rad_s':0.,'phase':'braking_tail'}]}
        points,phases=continuation((0.,0.,0.),diag)
        self.assertAlmostEqual(points[-1][0],.25)
        self.assertIn('braking_tail',phases)
        self.assertEqual(len(phases),len(points)-1)

    def test_missing_plan_is_not_invented(self):
        points,phases=continuation((1.,2.,.3),{})
        self.assertEqual(points,[(1.,2.,.3)]);self.assertEqual(phases,[])
        with self.assertRaises(ValueError):continuation((0.,0.,0.),{'continuation_commands':[
            {'start_s':.1,'duration_s':.1,'v_m_s':.2,'omega_rad_s':0.}]})

if __name__=='__main__':unittest.main()
