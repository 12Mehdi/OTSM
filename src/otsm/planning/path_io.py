"""Save and load raw geometric paths (waypoints) as self-contained JSON files.

One file per planned path. Each file stores everything needed to reproduce
and describe the experiment later: waypoints, start/goal, planner settings,
the obstacles in the planning scene at planning time, and the code version.
"""

import glob
import json
import os
import subprocess
from datetime import datetime

# Generated data lives outside the code, in <repository>/data/ (git-ignored).
REPO_DIR = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..")
)
DATA_DIR = os.path.join(REPO_DIR, "data")
PATHS_DIR = os.path.join(DATA_DIR, "paths")  # plan_paths.py writes here
TRAJ_DIR = os.path.join(DATA_DIR, "trajectories")  # bspline.py writes here
RESULTS_DIR = os.path.join(DATA_DIR, "results")  # optimize_batch/optimize_path write here

FORMAT_VERSION = 1


def find_batch(arg, base=PATHS_DIR):
    """Folder or file given on the command line. "latest" = newest *_batch folder in base
    (the names start with date and time, so the last one sorted is the newest)."""
    if arg != "latest":
        return arg
    folders = sorted(glob.glob(os.path.join(base, "*_batch")))
    if not folders:
        raise SystemExit(f"No *_batch folder in {base}. Run plan_paths.py first.")
    return folders[-1]


def batch_files(folder):
    """The path_*.json files of a batch folder, in order."""
    files = sorted(glob.glob(os.path.join(folder, "path_*.json")))
    if not files:
        raise SystemExit(f"No path_*.json files in {folder}")
    return files


def _git_commit():
    """Commit hash of the code that produced the path (None if not in a git repo)."""
    try:
        out = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            check=True,
            cwd=os.path.dirname(os.path.abspath(__file__)),
        )
        dirty = subprocess.run(
            ["git", "status", "--porcelain"],
            capture_output=True,
            text=True,
            cwd=os.path.dirname(os.path.abspath(__file__)),
        )
        return out.stdout.strip() + ("-dirty" if dirty.stdout.strip() else "")
    except Exception:
        return None


def save_path(
    waypoints,
    start,
    goal,
    goal_name,
    joint_names,
    *,
    pipeline,
    planner_id,
    group,
    start_name="current",
    obstacles=None,
    folder=PATHS_DIR,
    filename=None,
    note="",
):
    """Write one planned path to folder/filename (default name:
    <timestamp>_<start>_to_<goal>.json) and return the file path."""
    os.makedirs(folder, exist_ok=True)
    now = datetime.now()
    data = {
        "format_version": FORMAT_VERSION,
        "created": now.isoformat(timespec="seconds"),
        "git_commit": _git_commit(),
        "note": note,
        "units": "rad",
        "joint_names": list(joint_names),
        "group": group,
        "pipeline": pipeline,
        "planner_id": planner_id,
        "start": {"name": start_name, "joints": list(start)},
        "goal": {"name": goal_name, "joints": list(goal)},
        "obstacles": obstacles if obstacles is not None else [],
        "num_waypoints": len(waypoints),
        "waypoints": [list(w) for w in waypoints],
    }
    filename = filename or f"{now:%Y%m%d_%H%M%S}_{start_name}_to_{goal_name}.json"
    path = os.path.join(folder, filename)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    return path


def load_path(path):
    """Read a saved path file. Returns the dict exactly as saved."""
    with open(path) as f:
        data = json.load(f)
    if data.get("format_version") != FORMAT_VERSION:
        raise ValueError(
            f"{path}: unexpected format_version {data.get('format_version')}"
        )
    return data
