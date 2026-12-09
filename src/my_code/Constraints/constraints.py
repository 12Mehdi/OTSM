"""Constraint check: joint position, velocity, acceleration and torque limits.

Sign convention: g <= 0 -> limit kept, g > 0 -> limit broken.

Limits come from:
  position, torque ("effort")  -> the URDF
  velocity, acceleration       -> MoveIt's joint_limits.yaml
"""

import numpy as np
import yaml

from my_code.Objective_Functions.f2_energy import joint_torques

JOINTS = [f"j{i}" for i in range(1, 7)]
KINDS = ["position", "velocity", "acceleration", "torque"]
NAMES = [f"{kind}_{joint}" for kind in KINDS for joint in JOINTS]  # order of g


def load_limits(robot, yaml_path):
    """Return a dict of (6,) arrays. Call once and reuse."""
    with open(yaml_path) as f:
        joints = yaml.safe_load(f)["joint_limits"]
    m = robot.model
    return {
        "q_min": np.array(m.lowerPositionLimit),
        "q_max": np.array(m.upperPositionLimit),
        "tau_max": np.array(m.effortLimit),
        "qd_max": np.array([joints[j]["max_velocity"] for j in JOINTS], dtype=float),
        "qdd_max": np.array(
            [joints[j]["max_acceleration"] for j in JOINTS], dtype=float
        ),
    }


def constraint_values(robot, s, limits):
    """Return g, shape (24,): the worst value over time for every limit and joint.

    velocity, acceleration, torque:  g = max|value| / limit - 1
    position:                        g = largest overshoot / joint range
                                     (negative = remaining margin)
    Example: g = 0.25 for velocity means 25 % above the limit.
    """
    q = s["q"]
    q_range = limits["q_max"] - limits["q_min"]
    g_pos = np.maximum(limits["q_min"] - q, q - limits["q_max"]).max(axis=0) / q_range
    g_vel = np.abs(s["qd"]).max(axis=0) / limits["qd_max"] - 1.0
    g_acc = np.abs(s["qdd"]).max(axis=0) / limits["qdd_max"] - 1.0
    tau = joint_torques(robot, s)
    g_tau = np.abs(tau).max(axis=0) / limits["tau_max"] - 1.0
    return np.concatenate((g_pos, g_vel, g_acc, g_tau))
