"""Check objective f3 (integrated squared jerk) on an exported trajectory.

Role in the pipeline: none (verification script). Run it on a trajectory exported by
trajectory/bspline.py, e.g. data/trajectories/<batch>/path_001_deg5.json.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/checks/check_f3_jerk.py <trajectory>.json

The trapezoidal integral must be close to a simple rectangle sum.
"""

import sys

from otsm.objectives.f3_jerk import jerk_cost, jerk_peak
from otsm.trajectory.bspline import load_trajectory


def main():
    """Command-line entry point (see the module docstring)."""
    samples = load_trajectory(sys.argv[1])

    print("Integral of jerk^2      =", jerk_cost(samples), "rad^2/s^5")
    print("peak jerk               =", jerk_peak(samples), "rad/s^3")

    dt = samples["t"][1] - samples["t"][0]
    print(
        "check: rectangle sum    =",
        float((samples["qddd"] ** 2).sum() * dt),
        "(close to f3)",
    )


if __name__ == "__main__":
    main()
