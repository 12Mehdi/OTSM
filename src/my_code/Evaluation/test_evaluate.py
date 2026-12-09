"""Test evaluate.py on an exported B-spline trajectory.

Usage:  python3 test_evaluate.py <urdf> <joint_limits.yaml> <trajectory.json>

It evaluates the file's timings and slower/faster versions of them
(all intervals multiplied by the same factor), for all three energy variants.
"""

import sys
import time

import numpy as np

from my_code.b_splines.bspline_traj import load_trajectory
from my_code.Objective_Functions.f2_energy import Robot
from my_code.Constraints.constraints import load_limits
from my_code.Evaluation.evaluate import NAMES, Evaluator

robot = Robot(sys.argv[1])
limits = load_limits(robot, sys.argv[2])
meta = load_trajectory(sys.argv[3])["meta"]
wps, dts, degree = meta["waypoints"], np.array(meta["dts"]), meta["degree"]

print("dts:", dts, f"({len(dts)} decision variables)\n")
print("factor  time[s]   E_bus[J]  E_pos[J]  E_abs[J]      jerk  limits")
for factor in (0.8, 1.0, 1.25, 1.5, 2.0, 3.0):
    energies = []
    for kind in ("bus", "positive", "abs"):
        F, G = Evaluator(robot, limits, wps, degree, kind)(dts * factor)
        energies.append(F[1])
    status = "ok" if (G <= 0).all() else f"{int((G > 0).sum())} broken"
    print(
        f"{factor:6.2f} {F[0]:8.3f} {energies[0]:10.2f} {energies[1]:9.2f} "
        f"{energies[2]:9.2f} {F[2]:9.3f}  {status}"
    )

evaluate = Evaluator(robot, limits, wps, degree)
start = time.perf_counter()
F, G = evaluate(dts)
elapsed = time.perf_counter() - start
worst = int(np.argmax(G))
print(f"\none evaluation: {elapsed * 1000:.1f} ms")
print(f"closest to (or furthest over) a limit: {NAMES[worst]}  g = {G[worst]:+.3f}")
