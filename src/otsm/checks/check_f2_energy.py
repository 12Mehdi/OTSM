"""Check objective f2 (energy) on an exported trajectory.

Role in the pipeline: none (verification script). Run it on a trajectory exported by
trajectory/bspline.py, e.g. data/trajectories/<batch>/path_001_deg5.json.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/checks/check_f2_energy.py $URDF <trajectory>.json

Prints the peak torques and the energy for all three variants, and checks two
properties that must always hold: abs >= positive >= bus >= 0, and that the
efficiency mu only scales the result.
"""

import sys

import numpy as np

from otsm.objectives.f2_energy import Robot, energy_cost, joint_torques
from otsm.trajectory.bspline import load_trajectory


def main():
    """Command-line entry point (see the module docstring)."""
    robot = Robot(sys.argv[1])
    samples = load_trajectory(sys.argv[2])

    # 1. The numbers.
    print(
        "max |torque| per joint [N m]:",
        np.round(np.abs(joint_torques(robot, samples)).max(axis=0), 1),
    )
    for kind in ("bus", "positive", "abs"):
        energy = energy_cost(robot, samples, 0.85, kind)
        print(f"energy ({kind:8s}, mu=0.85) = {energy:8.2f} J")

    # 2. Check: the order of the variants is always abs >= positive >= bus >= 0.
    energies = {
        kind: energy_cost(robot, samples, 1.0, kind)
        for kind in ("abs", "positive", "bus")
    }
    print(
        "check 1: abs >= positive >= bus >= 0 :",
        energies["abs"] >= energies["positive"] >= energies["bus"] >= 0,
    )

    # 3. Check: mu only scales the result (half the efficiency -> double the energy).
    print(
        "check 2: E(mu=0.5) / E(mu=1.0) =",
        round(energy_cost(robot, samples, 0.5) / energy_cost(robot, samples, 1.0), 6),
        "(must be 2)",
    )


if __name__ == "__main__":
    main()
