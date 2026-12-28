import os
import sys
import unittest
from fractions import Fraction

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rcmplacelab import core as c  # noqa: E402


class TestRcmPlace(unittest.TestCase):
    def test_world_size(self):
        self.assertEqual(len(c.TARGETS), 9)
        self.assertEqual(len(c.placements()), 225)

    def test_wrist_reflection(self):
        self.assertEqual(c.wrist((1, 1), (0, 2)), (2, 0))
        self.assertEqual(c.wrist((0, 1), (0, 1)), (0, 1))

    def test_coverage_distribution(self):
        self.assertEqual(
            c.coverage_distribution(),
            {0: 12, 1: 20, 2: 16, 3: 28, 5: 16, 6: 28, 7: 16, 8: 73, 9: 16},
        )
        self.assertEqual(sum(c.coverage_distribution().values()), 225)

    def test_mean_coverage(self):
        self.assertEqual(c.mean_coverage(), Fraction(136, 225))

    def test_full_placements(self):
        full = c.full_placements()
        self.assertEqual(len(full), 16)
        self.assertIn(((1, -1), (1, 1)), full)
        for b, p in full:
            self.assertTrue(all(c.coverage(b, p)))

    def test_no_placement_covers_exactly_four(self):
        self.assertNotIn(4, c.coverage_distribution())

    def test_sequential_equals_joint_in_symmetric_toy(self):
        self.assertEqual(
            c.sequential_best(),
            {"fix_port": 9, "fix_base": 9, "manual": 9, "joint": 9},
        )
        self.assertEqual(c.alternating()[2], 9)

    def test_pruning(self):
        self.assertEqual(c.prune(2), (180, Fraction(4, 5), 12))
        self.assertEqual(c.prune(5), (120, Fraction(8, 15), 8))

    def test_reach_cliff_R2(self):
        sweep = c.reach_sweep("R2", [8, 10])
        self.assertEqual(sweep[8][:2], (8, 0))
        self.assertEqual(sweep[10][:2], (9, 16))

    def test_inner_radius_kills_full_coverage(self):
        sweep = c.reach_sweep("r2", [0, 1, 2])
        self.assertEqual(sweep[0][1], 49)
        self.assertEqual(sweep[1][1], 16)
        self.assertEqual(sweep[2][:2], (8, 0))

    def test_instrument_sweep(self):
        sweep = c.reach_sweep("I2", [4, 8, 9, 12])
        self.assertEqual(sweep[4][0], 1)
        self.assertEqual(sweep[8][1], 4)
        self.assertEqual(sweep[9][1], 16)
        self.assertEqual(sweep[12][1], 24)

    def test_multistart_all_reach_full(self):
        m = c.multistart_census()
        self.assertEqual(m["reach_full_coverage"], 225)
        self.assertEqual(m["reach_best_objective"], 225)
        self.assertEqual(m["mean_steps"], Fraction(377, 225))
        self.assertEqual(m["max_steps"], 4)

    def test_multistart_short_arm_traps(self):
        m = c.multistart_census(R2=8)
        self.assertEqual(m["final_coverage_dist"], {7: 4, 8: 221})
        self.assertEqual(m["reach_best_objective"], 221)

    def test_perturbation_never_stays_full(self):
        p = c.perturbation_census()
        self.assertEqual(p["perturbations"], 96)
        self.assertEqual(p["still_full"], 0)
        self.assertEqual(p["mean_coverage"], Fraction(161, 216))
        self.assertEqual(p["dist"], {3: 12, 6: 28, 7: 8, 8: 48})

    def test_two_arm(self):
        t = c.two_arm_census()
        self.assertEqual(t["pairs"], 16416)
        self.assertEqual(t["best_union"], 9)
        self.assertEqual(t["full_union"], 6768)
        self.assertEqual(t["full_fraction"], Fraction(47, 114))

    def test_extremes(self):
        e = c.extremes_census()
        self.assertEqual(e["max_within_R2"], 73)
        self.assertEqual(e["min_above_r2"], 176)
        self.assertEqual(e["both"], 24)

    def test_scenarios(self):
        s = c.scenario_census()
        self.assertEqual(s["base_corners"], {"placements": 36, "best": 9, "full": 8})
        self.assertEqual(s["south_and_east"]["full"], 4)
        self.assertEqual(s["base_outside_footprint"]["full"], 12)

    def test_abstract_arithmetic(self):
        a = c.abstract_arithmetic()
        self.assertEqual(a["volume_remaining"], Fraction(61, 1000))
        self.assertEqual(a["total_seconds_9_combos"], 468)


if __name__ == "__main__":
    unittest.main()
