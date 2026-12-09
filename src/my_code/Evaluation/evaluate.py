"""Evaluate one candidate: segment durations -> 3 objectives + 25 constraints.

F = [f1 time [s], f2 energy [J], f3 integrated squared jerk [rad^2/s^5]]
G = 24 limit values + 1 collision value, g <= 0 -> kept
    The collision value is only computed if a CollisionChecker is given;
    without one it is always -1 (= "not checked", counts as kept).
"""

import numpy as np

from my_code.b_splines.bspline_traj import build_trajectory, sample
from my_code.Objective_Functions.f1_time import time_cost
from my_code.Objective_Functions.f2_energy import energy_cost
from my_code.Objective_Functions.f3_jerk import jerk_cost
from my_code.Constraints.constraints import NAMES as LIMIT_NAMES, constraint_values

NAMES = LIMIT_NAMES + ["collision"]  # order of G


class Evaluator:
    """Create once per path, then call it for every candidate."""

    def __init__(
        self,
        robot,
        limits,
        waypoints,
        degree=5,
        kind="bus",
        mu=0.85,
        dt=0.002,
        collision=None,
    ):
        self.robot = robot
        self.limits = limits
        self.waypoints = waypoints
        self.degree = degree
        self.kind = kind  # "bus", "positive" or "abs"
        self.mu = mu
        self.dt = dt  # sampling step [s]
        self.n_var = len(waypoints) - 1  # number of time intervals
        self.collision = collision  # CollisionChecker or None

    def __call__(self, dts):
        """Return (F, G): a list of 3 objectives and an array of 25 constraints."""
        total = time_cost(dts)
        traj = build_trajectory(self.waypoints, dts, self.degree)
        s = sample(traj, total, self.dt)
        F = [
            total,
            energy_cost(self.robot, s, self.mu, self.kind),
            jerk_cost(s),
        ]
        G = constraint_values(self.robot, s, self.limits)
        g_col = self.collision.g(s["q"]) if self.collision is not None else -1.0
        return F, np.append(G, g_col)
