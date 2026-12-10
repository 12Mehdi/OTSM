"""Small helpers for comparing planned paths (no ROS needed)."""

import numpy as np


def resample(path, n=50):
    """n points spread evenly along the path (distance measured in joint space)."""
    P = np.asarray(path, dtype=float)
    steps = np.linalg.norm(np.diff(P, axis=0), axis=1)
    length = np.concatenate(([0.0], np.cumsum(steps)))
    if length[-1] == 0.0:
        return np.repeat(P[:1], n, axis=0)
    u = np.linspace(0.0, length[-1], n)
    return np.column_stack([np.interp(u, length, P[:, j]) for j in range(P.shape[1])])


def path_difference(a, b):
    """Largest distance [rad] between two paths, compared point by point."""
    return float(np.linalg.norm(resample(a) - resample(b), axis=1).max())


def path_length(path):
    """Length of the path in joint space [rad]."""
    P = np.asarray(path, dtype=float)
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())
