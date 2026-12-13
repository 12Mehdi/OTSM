"""Evaluate one candidate: segment durations -> 3 objectives + 25 constraints.

Role in the pipeline: the fitness function of the optimization
(optimization/optimize_path.py and optimize_batch.py). It builds the B-spline
for the candidate timing, samples it, and computes

F = [f1 time [s], f2 energy [J], f3 integrated squared jerk [rad^2/s^5]]
G = 24 limit values + 1 collision value, g <= 0 -> kept
    The collision value is only computed if a CollisionChecker is given;
    without one it is always -1 (= "not checked", counts as kept).
"""

import numpy as np

from otsm import config
from otsm.constraints.limits import NAMES as LIMIT_NAMES
from otsm.constraints.limits import constraint_values
from otsm.objectives.f1_time import time_cost
from otsm.objectives.f2_energy import energy_cost
from otsm.objectives.f3_jerk import jerk_cost
from otsm.trajectory.bspline import build_trajectory, sample

NAMES = LIMIT_NAMES + ["collision"]  # order of G


class Evaluator:
    """Fitness function for one path.

    Create once per path, then call it for every candidate.

    Args:
        robot: f2_energy.Robot instance.
        limits: Dict from limits.load_limits().
        waypoints: Fixed joint waypoints of the path [rad], shape (n + 1, 6).
        degree: B-spline degree.
        kind: Energy variant, "bus", "positive" or "abs" (see energy_cost).
        mu: Motor efficiency.
        dt: Sampling step [s].
        collision: collision.CollisionChecker, or None to skip the check.

    Attributes:
        n_var: Number of decision variables (= time intervals = n).
    """

    def __init__(
        self,
        robot,
        limits,
        waypoints,
        degree=config.SPLINE_DEGREE,
        kind=config.ENERGY_KIND,
        mu=config.MOTOR_EFFICIENCY,
        dt=config.SAMPLE_DT,
        collision=None,
    ):
        self.robot = robot
        self.limits = limits
        self.waypoints = waypoints
        self.degree = degree
        self.kind = kind
        self.mu = mu
        self.dt = dt
        self.n_var = len(waypoints) - 1
        self.collision = collision

    def __call__(self, dts):
        """Evaluate one timing.

        Args:
            dts: Segment durations [s], shape (n_var,).

        Returns:
            (F, G): F is a list of the 3 objectives [time, energy, jerk];
            G is an ndarray (25,) of constraint values, ordered as NAMES.
        """
        total = time_cost(dts)
        traj = build_trajectory(self.waypoints, dts, self.degree)
        samples = sample(traj, total, self.dt)
        F = [
            total,
            energy_cost(self.robot, samples, self.mu, self.kind),
            jerk_cost(samples),
        ]
        G = constraint_values(self.robot, samples, self.limits)
        g_col = self.collision.g(samples["q"]) if self.collision is not None else -1.0
        return F, np.append(G, g_col)
