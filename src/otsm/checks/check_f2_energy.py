"""Check objective f2 (energy) on an exported trajectory.

Role in the pipeline: none (verification script). Run it on a trajectory exported by
trajectory/bspline.py, e.g. data/trajectories/<batch>/path_001_deg5.json.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/checks/check_f2_energy.py $URDF <trajectory>.json

Prints the peak torques and the energy for all three variants, and checks
properties that must always hold:
  1. abs >= positive >= bus >= 0;
  2. the efficiency mu only scales the result;
  3. the "drive" model without losses (no friction, no rotor inertia, R = 0)
     equals the "efficiency" model with mu = 1;
  4. copper losses and friction never lower the energy ("bus", "positive").
Checks 3 and 4 use made-up drive data, so they need none in config.py.
"""

import sys

import numpy as np

from otsm.objectives.f2_energy import Robot, energy_cost, joint_torques
from otsm.trajectory.bspline import load_trajectory


def main():
    """Command-line entry point (see the module docstring)."""
    robot = Robot(sys.argv[1], energy_model="efficiency")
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

    # 4. The "drive" model. Fresh samples for every robot: the torques are
    # cached in the samples and differ between the models.
    def energy(drive, kind):
        model = Robot(sys.argv[1], energy_model="drive", drive=drive)
        return energy_cost(model, load_trajectory(sys.argv[2]), kind=kind)

    def drive(resistance=0.0, coulomb=0.0, viscous=0.0, inertia=0.0):
        return {
            "gear_ratio": np.full(6, 100.0),
            "torque_constant": np.full(6, 0.1),
            "resistance": np.full(6, resistance),
            "rotor_inertia": np.full(6, inertia),
            "friction_viscous": np.full(6, viscous),
            "friction_coulomb": np.full(6, coulomb),
        }

    lossless = {kind: energy(drive(), kind) for kind in energies}
    print(
        "check 3: drive without losses == efficiency with mu=1 :",
        all(np.isclose(lossless[k], energies[k]) for k in energies),
    )
    lossy = drive(resistance=0.5, coulomb=1.0, viscous=0.5)
    print(
        "check 4: losses never lower the energy (bus, positive) :",
        all(energy(lossy, k) >= lossless[k] for k in ("bus", "positive")),
    )


if __name__ == "__main__":
    main()
