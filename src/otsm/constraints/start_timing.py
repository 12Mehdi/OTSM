"""Initial timing: adjust each segment duration until the motion just meets the limits.

Role in the pipeline: gives NSGA-II a feasible starting timing (the first
individual of the initial population, see optimization/optimize_batch.py) and
the --safe timing of trajectory/bspline.py.

Only the velocity and acceleration limits are used. The result is not
guaranteed to be the fastest feasible timing.
"""

import numpy as np

from otsm.trajectory.bspline import build_trajectory, knot_times, sample


def interval_factors(samples, knots, limits):
    """How much each segment would have to be stretched to keep the limits.

    Stretching time by a factor c scales velocity by 1/c and acceleration by
    1/c^2, so the factor needed for a velocity ratio v is v and for an
    acceleration ratio a it is sqrt(a); the larger one decides.

    Args:
        samples: Dict from bspline.sample() with "t" (N,), "qd", "qdd" (N, 6).
        knots: Waypoint times [s], shape (n_segments + 1,), from knot_times().
        limits: Dict from limits.load_limits().

    Returns:
        ndarray (n_segments,): > 1 means the segment is too fast,
        < 1 means there is room to speed it up.
    """
    factors = np.empty(len(knots) - 1)
    for i in range(len(factors)):
        inside = (samples["t"] >= knots[i]) & (samples["t"] <= knots[i + 1])
        vel_ratio = (np.abs(samples["qd"][inside]) / limits["qd_max"]).max()
        acc_ratio = (np.abs(samples["qdd"][inside]) / limits["qdd_max"]).max()
        factors[i] = max(vel_ratio, np.sqrt(acc_ratio))
    return factors


def adjust_timings(waypoints, dts, limits, degree=5, iterations=100, step=0.5):
    """Return new dts that keep the speed and acceleration limits.

    Each round changes all intervals a bit and rebuilds the spline. After every
    round, the timing is also stretched uniformly so that it is within the
    limits; the shortest such timing is returned. The search stops early if it
    runs away (total time > 3x the best safe timing).

    Args:
        waypoints: Joint waypoints [rad], shape (n_segments + 1, 6).
        dts: Initial segment durations [s], shape (n_segments,).
        limits: Dict from limits.load_limits().
        degree: B-spline degree.
        iterations: Number of update rounds.
        step: Exponent of the per-segment update dts *= factor**step
            (0.5 = move half way, in log scale, towards the factor; damps
            oscillations because the segments influence each other).

    Returns:
        ndarray (n_segments,): The shortest limit-keeping timing found [s].
    """
    dts = np.array(dts, dtype=float)
    dts_initial = dts.copy()
    best = None
    for _ in range(iterations + 1):
        knots = knot_times(dts)
        # Safety stop: if the search drifts to far longer times than the best
        # safe timing found so far, it has run away (some intervals grow while
        # others shrink). Sampling such long times would also fill the memory.
        if best is not None and knots[-1] > 3.0 * best.sum():
            break
        samples = sample(build_trajectory(waypoints, dts, degree), knots[-1])
        factors = interval_factors(samples, knots, limits)
        # Uniform stretch by the worst factor makes this timing feasible
        # (all limits scale together); 0.1 % margin against rounding.
        safe = dts * factors.max() * 1.001
        if best is None or safe.sum() < best.sum():
            best = safe
        # Keep every interval between 0.2x and 5x of its starting value.
        dts = np.clip(dts * factors**step, 0.2 * dts_initial, 5.0 * dts_initial)
    return best
