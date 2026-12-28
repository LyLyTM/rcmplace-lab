"""Exact census of a toy base + trocar-port placement problem.

Inspired by the abstract of arXiv:2612.38586 (Yoon et al., submitted
23 Dec 2026): software-defined remote center of motion (RCM) control
lets general-purpose serial manipulators do laparoscopic surgery, but
the robot base and trocar ports must be placed so the target workspace
is reachable. Their Base and Port Placement Optimization (BPO)
framework prunes the candidate space with geometric reach constraints,
optimizes many initial placements in parallel on a GPU (repeatedly
looking at the workspace targets needing the largest and smallest
shoulder-to-wrist distances), then verifies top candidates with
full-body inverse kinematics and collision checking. On UR3 / FR3 /
RB-Y1 in three laparoscopic scenarios they report up to 93.9%
reduction of nominal search-space volume, IK feasibility at all
evaluated workspace samples, and about 52 s for the full pipeline.

This lab does NOT reproduce that system. It formalizes a small exact
world and enumerates all of it with fractions.Fraction:

- Workspace targets: 3x3 grid (x, y in {0,1,2}) at depth z=0.
- Trocar port candidates: 3x3 grid (x, y in {0,1,2}) on the surface
  plane z=2. The instrument passes through the port (the RCM point).
- Robot base candidates: 5x5 grid (x, y in {-1..3}) at z=4.
- For a target t and port p, the wrist sits on the instrument line
  extended past the port by the same vector: w = 2p - t (so z=4,
  the base plane). A target is *covered* by placement (base, port) iff
    * instrument length: |p - t|^2 + 4 <= I2   (default I2 = 9), and
    * shoulder-to-wrist annulus: r2 <= |base - w|^2 <= R2
      (default r2 = 1, R2 = 10; the inner radius models the
      singularity / minimum reach when the wrist coincides with the
      shoulder projection).

All counts below are exact censuses over the 225 placements.
"""
from collections import Counter
from fractions import Fraction
from itertools import product

TARGETS = [(x, y) for x in range(3) for y in range(3)]
PORTS = [(x, y) for x in range(3) for y in range(3)]
BASES = [(x, y) for x in range(-1, 4) for y in range(-1, 4)]

DEFAULT_R2 = 10
DEFAULT_r2 = 1
DEFAULT_I2 = 9


def wrist(port, target):
    return (2 * port[0] - target[0], 2 * port[1] - target[1])


def instrument_d2(port, target):
    return (port[0] - target[0]) ** 2 + (port[1] - target[1]) ** 2 + 4


def shoulder_wrist_d2(base, port, target):
    w = wrist(port, target)
    return (base[0] - w[0]) ** 2 + (base[1] - w[1]) ** 2


def coverage(base, port, R2=DEFAULT_R2, r2=DEFAULT_r2, I2=DEFAULT_I2):
    """Tuple of 9 bools: which workspace targets this placement covers."""
    return tuple(
        instrument_d2(port, t) <= I2 and r2 <= shoulder_wrist_d2(base, port, t) <= R2
        for t in TARGETS
    )


def placements(bases=BASES, ports=PORTS):
    return [(b, p) for b in bases for p in ports]


def coverage_distribution(**kw):
    return dict(sorted(Counter(sum(coverage(b, p, **kw)) for b, p in placements()).items()))


def full_placements(**kw):
    return [(b, p) for b, p in placements() if all(coverage(b, p, **kw))]


def mean_coverage(**kw):
    total = sum(sum(coverage(b, p, **kw)) for b, p in placements())
    return Fraction(total, len(placements()) * len(TARGETS))


def best_coverage(bases=BASES, ports=PORTS, **kw):
    return max(sum(coverage(b, p, **kw)) for b in bases for p in ports)


def sequential_best(fixed_port=(1, 1), fixed_base=(1, -1), **kw):
    """Best coverage when one side is placed by hand and only the other
    is optimized (the manual / sequential setup the paper replaces)."""
    return {
        "fix_port": max(sum(coverage(b, fixed_port, **kw)) for b in BASES),
        "fix_base": max(sum(coverage(fixed_base, p, **kw)) for p in PORTS),
        "manual": sum(coverage(fixed_base, fixed_port, **kw)),
        "joint": best_coverage(**kw),
    }


def alternating(fixed_base=(1, -1), fixed_port=(1, 1), rounds=10, **kw):
    """Coordinate ascent: optimize base given port, then port given base."""
    b, p = fixed_base, fixed_port
    for _ in range(rounds):
        b = max(BASES, key=lambda bb: sum(coverage(bb, p, **kw)))
        p = max(PORTS, key=lambda pp: sum(coverage(b, pp, **kw)))
    return b, p, sum(coverage(b, p, **kw))


def prune(sep2=2):
    """Geometric pruning stage: drop placements whose base sits too
    close (horizontally) to the port -- a collision proxy. Returns
    (kept, kept_fraction, full_among_kept)."""
    kept = [
        (b, p) for b, p in placements()
        if (b[0] - p[0]) ** 2 + (b[1] - p[1]) ** 2 >= sep2
    ]
    full = sum(1 for b, p in kept if all(coverage(b, p)))
    return len(kept), Fraction(len(kept), len(placements())), full


def reach_sweep(param, values):
    """Best coverage / full-placement count as one reach parameter varies."""
    out = {}
    for v in values:
        kw = {param: v}
        out[v] = (best_coverage(**kw), len(full_placements(**kw)), mean_coverage(**kw))
    return out


def objective(base, port, **kw):
    """Hill-climb objective: coverage first, then smaller total
    shoulder-to-wrist distance (the extremes the paper tracks)."""
    total_sw = sum(shoulder_wrist_d2(base, port, t) for t in TARGETS)
    return (sum(coverage(base, port, **kw)), -total_sw)


def hill_climb(base, port, **kw):
    b, p, steps = base, port, 0
    cur = objective(b, p, **kw)
    while True:
        cand = []
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (b[0] + dx, b[1] + dy)
            if nb in BASES:
                cand.append((nb, p))
            np_ = (p[0] + dx, p[1] + dy)
            if np_ in PORTS:
                cand.append((b, np_))
        better = [c for c in cand if objective(*c, **kw) > cur]
        if not better:
            return b, p, cur, steps
        b, p = max(better, key=lambda c: objective(*c, **kw))
        cur = objective(b, p, **kw)
        steps += 1


def multistart_census(**kw):
    """Hill-climb from every one of the 225 initial placements (the
    discrete analogue of the paper's parallel multi-start)."""
    results = [hill_climb(b, p, **kw) for b, p in placements()]
    best = max(objective(b, p, **kw) for b, p in placements())
    return {
        "starts": len(results),
        "reach_best_objective": sum(1 for r in results if r[2] == best),
        "reach_full_coverage": sum(1 for r in results if r[2][0] == len(TARGETS)),
        "mean_steps": Fraction(sum(r[3] for r in results), len(results)),
        "max_steps": max(r[3] for r in results),
        "final_coverage_dist": dict(sorted(Counter(r[2][0] for r in results).items())),
    }


def perturbation_census():
    """Placement error: move base or port one grid step from each
    full-coverage placement; how much coverage survives?"""
    outcomes = []
    for b, p in full_placements():
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (b[0] + dx, b[1] + dy)
            if nb in BASES:
                outcomes.append(sum(coverage(nb, p)))
            np_ = (p[0] + dx, p[1] + dy)
            if np_ in PORTS:
                outcomes.append(sum(coverage(b, np_)))
    return {
        "perturbations": len(outcomes),
        "still_full": sum(1 for o in outcomes if o == len(TARGETS)),
        "mean_coverage": Fraction(sum(outcomes), len(outcomes) * len(TARGETS)),
        "dist": dict(sorted(Counter(outcomes).items())),
    }


def two_arm_census(base_sep2=4):
    """Two robots / two ports: distinct ports, distinct bases at least
    sqrt(base_sep2) apart; union coverage over the workspace."""
    cov = {(b, p): coverage(b, p) for b, p in placements()}
    pairs = full = best = 0
    items = list(cov.items())
    for (b1, p1), c1 in items:
        for (b2, p2), c2 in items:
            if p1 >= p2 or b1 == b2:
                continue
            if (b1[0] - b2[0]) ** 2 + (b1[1] - b2[1]) ** 2 < base_sep2:
                continue
            pairs += 1
            union = sum(1 for a, bb in zip(c1, c2) if a or bb)
            best = max(best, union)
            full += union == len(TARGETS)
    return {
        "pairs": pairs,
        "best_union": best,
        "full_union": full,
        "full_fraction": Fraction(full, pairs),
    }


def extremes_census(R2=DEFAULT_R2, r2=DEFAULT_r2):
    """Per placement, the min/max shoulder-to-wrist distance over the
    workspace -- the two extremes BPO updates from. How many placements
    satisfy each side of the annulus for *all* targets?"""
    max_ok = min_ok = both = 0
    max_dist = Counter()
    for b, p in placements():
        sws = [shoulder_wrist_d2(b, p, t) for t in TARGETS]
        max_dist[max(sws)] += 1
        max_ok += max(sws) <= R2
        min_ok += min(sws) >= r2
        both += max(sws) <= R2 and min(sws) >= r2
    return {
        "max_within_R2": max_ok,
        "min_above_r2": min_ok,
        "both": both,
        "max_sw_dist": dict(sorted(max_dist.items())),
    }


def scenario_census():
    """Restricted candidate sets (anatomy / room layout): how many
    placements exist and how many cover the whole workspace?"""
    scenarios = {
        "symmetric": (BASES, PORTS),
        "port_east_patch": (BASES, [(x, y) for x in (1, 2) for y in range(3)]),
        "base_south_only": ([(x, -1) for x in range(-1, 4)], PORTS),
        "south_and_east": ([(x, -1) for x in range(-1, 4)],
                           [(x, y) for x in (1, 2) for y in range(3)]),
        "base_corners": ([(-1, -1), (-1, 3), (3, -1), (3, 3)], PORTS),
        "base_outside_footprint": (
            [b for b in BASES if not (0 <= b[0] <= 2 and 0 <= b[1] <= 2)], PORTS),
    }
    out = {}
    for name, (bs, ps) in scenarios.items():
        pairs = [(b, p) for b in bs for p in ps]
        out[name] = {
            "placements": len(pairs),
            "best": max(sum(coverage(b, p)) for b, p in pairs),
            "full": sum(1 for b, p in pairs if all(coverage(b, p))),
        }
    return out


def abstract_arithmetic():
    """Exact arithmetic on the numbers stated in the abstract."""
    return {
        # "reduction of up to 93.9% in nominal search-space volume"
        "volume_remaining": 1 - Fraction(939, 1000),
        "volume_ratio": Fraction(1000, 61),
        # UR3, FR3, RB-Y1 x three scenarios; ~52 s average pipeline
        "robot_scenario_combos": 3 * 3,
        "total_seconds_9_combos": 52 * 9,
    }
