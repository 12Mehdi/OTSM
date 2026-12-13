"""Check the evaluator (objectives + constraints) on an exported trajectory.

Role in the pipeline: none (verification script). Run it on a trajectory exported by
trajectory/bspline.py, e.g. data/trajectories/<batch>/path_001_deg5.json.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/checks/check_evaluate.py $URDF $LIMITS <trajectory>.json

Evaluates the file's timing and slower/faster versions of it (all intervals
multiplied by the same factor), for all three energy variants, and times one
evaluation.
"""

import sys
import time

import numpy as np

from otsm.constraints.limits import load_limits
from otsm.evaluation.evaluate import NAMES, Evaluator
from otsm.objectives.f2_energy import Robot
from otsm.trajectory.bspline import load_trajectory


def main():
    """Command-line entry point (see the module docstring)."""
    robot = Robot(sys.argv[1])
    limits = load_limits(robot, sys.argv[2])
    meta = load_trajectory(sys.argv[3])["meta"]
    waypoints, dts, degree = meta["waypoints"], np.array(meta["dts"]), meta["degree"]

    print("dts:", dts, f"({len(dts)} decision variables)\n")
    print("factor  time[s]   E_bus[J]  E_pos[J]  E_abs[J]      jerk  limits")
    for factor in (0.8, 1.0, 1.25, 1.5, 2.0, 3.0):
        energies = []
        for kind in ("bus", "positive", "abs"):
            F, G = Evaluator(robot, limits, waypoints, degree, kind)(dts * factor)
            energies.append(F[1])
        status = "ok" if (G <= 0).all() else f"{int((G > 0).sum())} broken"
        print(
            f"{factor:6.2f} {F[0]:8.3f} {energies[0]:10.2f} {energies[1]:9.2f} "
            f"{energies[2]:9.2f} {F[2]:9.3f}  {status}"
        )

    evaluate = Evaluator(robot, limits, waypoints, degree)
    start = time.perf_counter()
    F, G = evaluate(dts)
    elapsed = time.perf_counter() - start
    worst = int(np.argmax(G))
    print(f"\none evaluation: {elapsed * 1000:.1f} ms")
    print(f"closest to (or furthest over) a limit: {NAMES[worst]}  g = {G[worst]:+.3f}")


if __name__ == "__main__":
    main()
