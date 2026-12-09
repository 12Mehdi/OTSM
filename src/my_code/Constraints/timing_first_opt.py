"""Adjust each time interval until the motion just meets the speed and
acceleration limits.

This finds a good STARTING timing. It is not guaranteed to be the fastest one.
"""

import numpy as np

from my_code.b_splines.bspline_traj import build_trajectory, knot_times, sample


def interval_factors(s, knots, limits):
    """One factor per interval: > 1 means too fast, < 1 means room to speed up."""
    k = np.empty(len(knots) - 1)
    for i in range(len(k)):
        inside = (s["t"] >= knots[i]) & (s["t"] <= knots[i + 1])
        v = (np.abs(s["qd"][inside]) / limits["qd_max"]).max()
        a = (np.abs(s["qdd"][inside]) / limits["qdd_max"]).max()
        k[i] = max(v, np.sqrt(a))
    return k


def adjust_timings(waypoints, dts, limits, degree=5, iterations=100, step=0.5):
    """Return new dts that keep the speed and acceleration limits.

    Each round changes all intervals a bit and rebuilds the spline. After every
    round, the timing is also stretched uniformly so that it is within the
    limits; the shortest such timing is returned. The search stops early if it
    runs away (total time > 3x the best safe timing).
    """
    dts = np.array(dts, dtype=float)
    dts0 = dts.copy()
    best = None
    for _ in range(iterations + 1):
        knots = knot_times(dts)
        # Safety stop: if the search drifts to far longer times than the best
        # safe timing found so far, it has run away (some intervals grow while
        # others shrink). Sampling such long times would also fill the memory.
        if best is not None and knots[-1] > 3.0 * best.sum():
            break
        s = sample(build_trajectory(waypoints, dts, degree), knots[-1])
        k = interval_factors(s, knots, limits)
        safe = dts * k.max() * 1.001  # 0.1 % margin
        if best is None or safe.sum() < best.sum():
            best = safe
        # keep every interval between 0.2x and 5x of its starting value
        dts = np.clip(dts * k**step, 0.2 * dts0, 5.0 * dts0)
    return best
