"""Test f2_energy on an exported trajectory.

Usage:  python3 check_f2_energy.py <fairino5_v6.urdf> <trajectory.json>
"""

import sys
import numpy as np
from otsm.objectives.f2_energy import Robot, _integrate, energy_cost, joint_torques
from otsm.trajectory.bspline import load_trajectory

robot = Robot(sys.argv[1])
s = load_trajectory(sys.argv[2])

# 1. The numbers
print(
    "max |torque| per joint [N m]:",
    np.round(np.abs(joint_torques(robot, s)).max(axis=0), 1),
)
for kind in ("bus", "positive", "abs"):
    print(f"energy ({kind:8s}, mu=0.85) = {energy_cost(robot, s, 0.85, kind):8.2f} J")

# 2. Check: the order of the variants is always abs >= positive >= bus >= 0.
e = {k: energy_cost(robot, s, 1.0, k) for k in ("abs", "positive", "bus")}
print(
    "check 1: abs >= positive >= bus >= 0 :", e["abs"] >= e["positive"] >= e["bus"] >= 0
)

# 3. Check: mu only scales the result (half the efficiency -> double the energy).
print(
    "check 2: E(mu=0.5) / E(mu=1.0) =",
    round(energy_cost(robot, s, 0.5) / energy_cost(robot, s, 1.0), 6),
    "(must be 2)",
)
