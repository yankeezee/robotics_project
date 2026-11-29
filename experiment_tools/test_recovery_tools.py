"""Checks that failed runs cannot become apparent efficiency improvements."""
import unittest
from analyze_recovery import summarize,decode_family
from run_recovery import scenario_names,validate_resume


def record(mode,outcome,time,seed=30):
    return dict(scenario='multi_oncoming_5',seed=seed,planner=mode,outcome=outcome,
                elapsed_s=time,path_length_m=time/10,waiting_s=1.,
                min_pedestrian_clearance_m=-.01 if outcome=='collision' else .3,
                clearance_violation=outcome=='collision')


class RecoveryEvidenceTests(unittest.TestCase):
    def test_failure_does_not_gain_time(self):
        rows=[record('reactive','success',60),record('predictive','collision',3)]
        summary,diffs=summarize(rows)
        self.assertTrue(all(r['median_travel_time_both_success_s'] is None for r in summary))
        self.assertIsNone(diffs[0]['predictive_minus_reactive_time_s'])
        self.assertEqual(summary[1]['collisions'],1)
        self.assertLess(summary[1]['worst_gap_all_m'],0)

    def test_efficiency_uses_only_joint_success(self):
        rows=[record('reactive','success',60),record('predictive','collision',3),
              record('reactive','success',40,31),record('predictive','success',45,31)]
        summary,diffs=summarize(rows)
        self.assertEqual([r['median_travel_time_both_success_s'] for r in summary],[40,45])
        self.assertEqual([r['both_success_pairs'] for r in summary],[1,1])
        self.assertEqual(diffs[1]['predictive_minus_reactive_time_s'],5)

    def test_missing_duplicate_pairs_refused(self):
        with self.assertRaises(ValueError):summarize([record('reactive','success',60)])
        with self.assertRaises(ValueError):summarize([record('reactive','success',60)]*2)

    def test_original_names_and_resume_freeze(self):
        self.assertEqual(scenario_names(['stop_turn'],[1,5]),['stop_turn','multi_stop_turn_5'])
        self.assertEqual(decode_family('multi_stop_turn_5'),('stop_turn',5))
        expected=dict(seeds=[30],scenarios=['crossing'],parameters={},source_manifest={'a':'x'},tool_manifest={'b':'y'},phase='development')
        validate_resume(expected,[30],['crossing'],{}, {'a':'x'},{'b':'y'},'development')
        with self.assertRaises(ValueError):validate_resume(expected,[30],['crossing'],{}, {'a':'changed'},{'b':'y'},'development')


if __name__=='__main__':
    unittest.main()
