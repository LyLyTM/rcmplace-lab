"""Print the 10 census tables of rcmplace-lab (exact, stdlib only)."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from rcmplacelab import core as c  # noqa: E402


def main():
    t0 = time.time()
    print("1. coverage distribution over 225 placements:", c.coverage_distribution())
    print("   mean coverage:", c.mean_coverage(), "=", float(c.mean_coverage()))
    print("2. full-coverage placements:", len(c.full_placements()), c.full_placements())
    print("3. sequential vs joint:", c.sequential_best(),
          "alternating:", c.alternating())
    print("4. pruning sep2>=2 (kept, fraction, full kept):", c.prune(2),
          "sep2>=5:", c.prune(5))
    print("5. arm reach R2 sweep (best, full, mean):", c.reach_sweep("R2", [1, 2, 4, 5, 8, 10, 13, 18, 25]))
    print("6. inner radius r2 sweep:", c.reach_sweep("r2", [0, 1, 2, 4]))
    print("7. instrument I2 sweep:", c.reach_sweep("I2", [4, 5, 8, 9, 12]))
    print("8. multi-start hill-climb census:", c.multistart_census())
    print("   multi-start at R2=8:", c.multistart_census(R2=8))
    print("9. perturbation of full placements:", c.perturbation_census())
    print("10. two-arm census:", c.two_arm_census())
    print("    extremes census:", c.extremes_census())
    print("    scenarios:", c.scenario_census())
    print("    abstract arithmetic:", c.abstract_arithmetic())
    print(f"elapsed {time.time() - t0:.2f}s")


if __name__ == "__main__":
    main()
