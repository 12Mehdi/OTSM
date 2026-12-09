"""Plan several different geometric paths between two poses (one batch).

Usage (start ./run.sh first):
    python3 src/my_code/OMPL_planning/plan_paths.py pick --n 20
    python3 src/my_code/OMPL_planning/plan_paths.py pick --start home --n 20
    python3 src/my_code/OMPL_planning/plan_paths.py pick --n 20 --attempts 10

Without --start the paths begin at the robot's current pose.
RRT-Connect is random, so every call gives a different path. A path that is
almost the same as an earlier one (see --min-diff) is dropped.

All paths of one run are saved in one folder:
    OMPL_traj/<time>_<start>_to_<goal>_batch/path_001.json, path_002.json, ...
"""

import argparse
import os
import sys
from datetime import datetime

import numpy as np

from my_code.OMPL_planning.goals import GOALS
from my_code.OMPL_planning.path_io import PATHS_DIR, get_obstacles, save_path
from my_code.OMPL_planning.plan_joint_space import (
    ARM,
    GROUP,
    get_current_joints,
    plan_waypoints,
)

PLANNER = "RRTConnectkConfigDefault"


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


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("goal", help="name from goals.py")
    p.add_argument(
        "--start", default=None, help="name from goals.py (default: current pose)"
    )
    p.add_argument("--n", type=int, default=10, help="number of different paths wanted")
    p.add_argument(
        "--tries", type=int, default=None, help="max planner calls (default 3 * n)"
    )
    p.add_argument("--time", type=float, default=5.0, help="planning time per call [s]")
    p.add_argument(
        "--min-diff",
        type=float,
        default=0.05,
        help="paths closer than this [rad] count as the same",
    )
    p.add_argument(
        "--attempts",
        type=int,
        default=1,
        help="planning attempts inside one planner call (MoveIt returns one path per call)",
    )
    p.add_argument("--planner", default=PLANNER)
    args = p.parse_args(argv)

    for name in [args.goal] + ([args.start] if args.start else []):
        if name not in GOALS:
            print("Unknown pose:", name, "- available:", ", ".join(GOALS))
            sys.exit(1)
    goal = GOALS[args.goal]

    if args.start:
        start, start_name = GOALS[args.start], args.start
    else:
        print("Reading current joint state...")
        start, start_name = get_current_joints(), "current"
        if start is None:
            print("Could not read the current joint state. Is /joint_states published?")
            sys.exit(1)

    obstacles = get_obstacles()
    if obstacles is None:
        print("Warning: could not read the obstacles; they will not be saved.")
    tries = args.tries or 3 * args.n
    folder = os.path.join(
        PATHS_DIR, f"{datetime.now():%Y%m%d_%H%M%S}_{start_name}_to_{args.goal}_batch"
    )

    kept, failed, duplicates = [], 0, 0
    for _ in range(tries):
        if len(kept) >= args.n:
            break
        wp = plan_waypoints(
            start,
            goal,
            planner_id=args.planner,
            planning_time=args.time,
            attempts=args.attempts,
        )
        if wp is None:
            failed += 1
            if failed >= 5 and not kept:
                sys.exit("Planning failed 5 times in a row. Is MoveIt running?")
            continue
        diff = min((path_difference(wp, k) for k in kept), default=None)
        if diff is not None and diff < args.min_diff:
            duplicates += 1
            continue
        file = save_path(
            wp,
            start,
            goal,
            args.goal,
            ARM,
            pipeline="ompl_raw",
            planner_id=args.planner,
            group=GROUP,
            start_name=start_name,
            obstacles=obstacles,
            folder=folder,
            note=f"batch path {len(kept) + 1}",
        )
        os.replace(file, os.path.join(folder, f"path_{len(kept) + 1:03d}.json"))
        kept.append(wp)
        nearest = "-" if diff is None else f"{diff:.2f} rad"
        print(
            f"path {len(kept):3d}: {len(wp):3d} waypoints, "
            f"length {path_length(wp):5.2f} rad, difference to nearest earlier path: {nearest}"
        )

    print(
        f"\n{len(kept)} paths saved, {failed} planner calls failed, "
        f"{duplicates} dropped as duplicates"
    )
    if not kept:
        sys.exit(1)
    print("Folder:", folder)


if __name__ == "__main__":
    main()
