"""Constraints: joint position, velocity, acceleration and torque limits.

Role in the pipeline: the first 24 of the 25 constraint values computed by
evaluation/evaluate.py for every candidate timing.

Sign convention (pymoo): g <= 0 -> limit kept, g > 0 -> limit broken.

Limits come from:
  position, torque ("effort")  -> the URDF
  velocity, acceleration       -> joint_limits.yaml (MoveIt config)
"""

import numpy as np
import yaml

from otsm.objectives.f2_energy import joint_torques

JOINTS = [f"j{i}" for i in range(1, 7)]
KINDS = ["position", "velocity", "acceleration", "torque"]
NAMES = [f"{kind}_{joint}" for kind in KINDS for joint in JOINTS]  # order of g


def load_limits(robot, yaml_path):
    """Collect all joint limits in one dict.

    Args:
        robot: Robot instance (f2_energy.Robot); position and torque limits
            are read from its URDF model.
        yaml_path: MoveIt joint_limits.yaml with max_velocity and
            max_acceleration for joints j1..j6.

    Returns:
        dict of (6,) arrays: "q_min", "q_max" [rad], "tau_max" [N m],
        "qd_max" [rad/s], "qdd_max" [rad/s^2]. Load once and reuse.
    """
    with open(yaml_path) as f:
        joint_limits = yaml.safe_load(f)["joint_limits"]
    model = robot.model
    return {
        "q_min": np.array(model.lowerPositionLimit),
        "q_max": np.array(model.upperPositionLimit),
        "tau_max": np.array(model.effortLimit),
        "qd_max": np.array(
            [joint_limits[j]["max_velocity"] for j in JOINTS], dtype=float
        ),
        "qdd_max": np.array(
            [joint_limits[j]["max_acceleration"] for j in JOINTS], dtype=float
        ),
    }


def constraint_values(robot, samples, limits):
    """Worst value over time for every limit and joint.

    velocity, acceleration, torque:  g = max|value| / limit - 1
    position:                        g = largest overshoot / joint range
                                     (negative = remaining margin)
    Example: g = 0.25 for velocity means 25 % above the limit.

    The values are normalized (relative to the limit or joint range) so that
    all 24 constraints have a comparable scale for NSGA-II's constraint
    violation sum.

    Args:
        robot: Robot instance (for the torques).
        samples: Dict from bspline.sample() with "q", "qd", "qdd" (N, 6).
        limits: Dict from load_limits().

    Returns:
        ndarray (24,): g, ordered as NAMES (position j1..j6, velocity j1..j6,
        acceleration j1..j6, torque j1..j6).
    """
    q = samples["q"]
    q_range = limits["q_max"] - limits["q_min"]
    g_pos = np.maximum(limits["q_min"] - q, q - limits["q_max"]).max(axis=0) / q_range
    g_vel = np.abs(samples["qd"]).max(axis=0) / limits["qd_max"] - 1.0
    g_acc = np.abs(samples["qdd"]).max(axis=0) / limits["qdd_max"] - 1.0
    tau = joint_torques(robot, samples)
    g_tau = np.abs(tau).max(axis=0) / limits["tau_max"] - 1.0
    return np.concatenate((g_pos, g_vel, g_acc, g_tau))
