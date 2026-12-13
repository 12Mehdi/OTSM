"""Test limits.py on an exported B-spline trajectory.

Usage:  python3 check_limits.py <urdf> <joint_limits.yaml> <trajectory.json>
"""

import sys

from otsm.trajectory.bspline import load_trajectory
from otsm.objectives.f2_energy import Robot
from otsm.constraints.limits import (
    NAMES,
    load_limits,
    constraint_values,
)

robot = Robot(sys.argv[1])
limits = load_limits(robot, sys.argv[2])
s = load_trajectory(sys.argv[3])
g = constraint_values(robot, s, limits)

for name, value in zip(NAMES, g):
    status = "BROKEN" if value > 0 else "ok"
    print(f"{name:18s} g = {value:+.3f}  {status}")

print("\nall limits kept:", bool((g <= 0).all()))

from otsm.trajectory.bspline import build_trajectory, sample
from otsm.constraints.start_timing import adjust_timings

wps = s["meta"]["waypoints"]
old_dts = s["meta"]["dts"]
degree = s["meta"]["degree"]

new_dts = adjust_timings(wps, old_dts, limits, degree)
new_s = sample(build_trajectory(wps, new_dts, degree), new_dts.sum())
new_g = constraint_values(robot, new_s, limits)

print("\nold dts:", old_dts, " total:", round(sum(old_dts), 3), "s")
print("new dts:", " ".join(f"{d:.6f}" for d in new_dts))
print("new total:", round(new_dts.sum(), 3), "s")
print("all limits kept with new dts:", bool((new_g <= 0).all()))
