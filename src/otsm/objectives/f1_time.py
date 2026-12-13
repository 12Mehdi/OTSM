"""Objective f1: total motion time [s].

Role in the pipeline: first of the three objectives computed by
evaluation/evaluate.py for every candidate timing.

The decision variables of the optimization are the segment durations `dts`
between consecutive OMPL waypoints. f1 is simply their sum, i.e. the duration
of the whole trajectory.
"""

import numpy as np


def time_cost(dts):
    """Total motion time.

    Args:
        dts: Segment durations [s], array-like of shape (n_segments,).

    Returns:
        float: Sum of the durations [s].
    """
    return float(np.sum(dts))
