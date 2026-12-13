"""Objective f3: smoothness, as the integrated squared jerk [rad^2/s^5].

Role in the pipeline: third of the three objectives computed by
evaluation/evaluate.py.

Jerk (the third time derivative of the joint angles) excites vibrations and
wears the gears; integrating its square over the motion is the usual
smoothness measure for trajectory optimization.
"""

import numpy as np

# numpy >= 2.0 has np.trapezoid; older versions only have np.trapz.
_integrate = getattr(np, "trapezoid", None) or np.trapz


def jerk_cost(samples):
    """f3 = integral over time of sum_j (jerk_j)^2 dt.

    Args:
        samples: Dict from bspline.sample() with "t" (N,) [s] and
            "qddd" (N, 6) joint jerk [rad/s^3].

    Returns:
        float: Integrated squared jerk [rad^2/s^5] (trapezoidal rule).
    """
    return float(_integrate((samples["qddd"] ** 2).sum(axis=1), samples["t"]))


def jerk_peak(samples):
    """Largest absolute jerk of any joint at any sample.

    Not used by the optimizer; reported by the check scripts.

    Args:
        samples: Dict from bspline.sample() with "qddd" (N, 6).

    Returns:
        float: max |qddd| [rad/s^3].
    """
    return float(np.abs(samples["qddd"]).max())
