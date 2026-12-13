"""Check objective f1 (time) on an exported trajectory.

Role in the pipeline: none (verification script). Run it on a trajectory exported by
trajectory/bspline.py, e.g. data/trajectories/<batch>/path_001_deg5.json.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/checks/check_f1_time.py <trajectory>.json

The sum of the segment durations must equal the last time stamp of the
sampled trajectory.
"""

import sys

from otsm.objectives.f1_time import time_cost
from otsm.trajectory.bspline import load_trajectory


def main():
    """Command-line entry point (see the module docstring)."""
    samples = load_trajectory(sys.argv[1])  # exported trajectory (.json)
    dts = samples["meta"]["dts"]  # segment durations = the decision variables

    print("segment durations:", dts)
    print("Time =", time_cost(dts), "s")
    print("check: last time stamp in the file =", samples["t"][-1], "s")


if __name__ == "__main__":
    main()
