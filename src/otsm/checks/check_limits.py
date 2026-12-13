"""Check the limit constraints and the start timing on an exported trajectory.

Role in the pipeline: none (verification script). Run it on a trajectory exported by
trajectory/bspline.py, e.g. data/trajectories/<batch>/path_001_deg5.json.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/checks/check_limits.py $URDF $LIMITS <trajectory>.json

Prints every limit value g of the file's timing (constraints/limits.py), then
computes the start timing (constraints/start_timing.py) and checks that it
keeps all limits.
"""

import sys

from otsm.constraints.limits import NAMES, constraint_values, load_limits
from otsm.constraints.start_timing import adjust_timings
from otsm.objectives.f2_energy import Robot
from otsm.trajectory.bspline import build_trajectory, load_trajectory, sample


def main():
    """Command-line entry point (see the module docstring)."""
    robot = Robot(sys.argv[1])
    limits = load_limits(robot, sys.argv[2])
    samples = load_trajectory(sys.argv[3])
    g = constraint_values(robot, samples, limits)

    for name, value in zip(NAMES, g):
        status = "BROKEN" if value > 0 else "ok"
        print(f"{name:18s} g = {value:+.3f}  {status}")

    print("\nall limits kept:", bool((g <= 0).all()))

    waypoints = samples["meta"]["waypoints"]
    old_dts = samples["meta"]["dts"]
    degree = samples["meta"]["degree"]

    new_dts = adjust_timings(waypoints, old_dts, limits, degree)
    new_samples = sample(build_trajectory(waypoints, new_dts, degree), new_dts.sum())
    new_g = constraint_values(robot, new_samples, limits)

    print("\nold dts:", old_dts, " total:", round(sum(old_dts), 3), "s")
    print("new dts:", " ".join(f"{d:.6f}" for d in new_dts))
    print("new total:", round(new_dts.sum(), 3), "s")
    print("all limits kept with new dts:", bool((new_g <= 0).all()))


if __name__ == "__main__":
    main()
