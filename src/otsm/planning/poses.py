"""Named start and goal poses for the FR5 (joints j1..j6) [rad].

Role in the pipeline: the poses that planning/plan_paths.py plans between
(given by name on its command line).

The poses are test cases defined by the author, not taken from a real task;
more will be added to test the pipeline on further motions.

Add a new pose by adding a line to POSES:
    "name": [j1, j2, j3, j4, j5, j6],
    "name": deg([45, -90, 90, 0, 90, 0]),
"""

import math


def deg(angles):
    """Convert angles from degrees to radians.

    Args:
        angles: Angles [deg].

    Returns:
        list of float: Angles [rad].
    """
    return [math.radians(a) for a in angles]


POSES = {
    "home": deg([0, 0, 0, -90, -90, 0]),
    "pick": deg([-160, 0, 45, -45, 90, 0]),
    "place": deg([-90, -90, 90, 0, 90, 0]),
}
