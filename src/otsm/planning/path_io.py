"""Save and load planned geometric paths as self-contained JSON files.

Role in the pipeline: the file format between step 1 (planning/plan_paths.py)
and the later steps. It also defines where all generated data lives
(data/paths, data/trajectories, data/results) and the run metadata (git
commit, package versions, config) that every result file stores.

One file per planned path. Each file stores everything needed to reproduce
and describe the experiment later: waypoints, start/goal, planner settings,
the obstacles in the planning scene at planning time, the seed, and the code
version.
"""

import glob
import importlib.metadata
import json
import os
import platform
import subprocess
from datetime import datetime

from otsm import config

# Generated data lives outside the code, in <repository>/data/ (git-ignored).
REPO_DIR = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..")
)
DATA_DIR = os.path.join(REPO_DIR, "data")
PATHS_DIR = os.path.join(DATA_DIR, "paths")  # plan_paths.py writes here
TRAJ_DIR = os.path.join(DATA_DIR, "trajectories")  # bspline.py writes here
# optimize_batch.py and optimize_path.py write here
RESULTS_DIR = os.path.join(DATA_DIR, "results")

FORMAT_VERSION = 1


def find_batch(arg, base=PATHS_DIR):
    """Resolve a command-line folder/file argument.

    Args:
        arg: A path, or "latest" for the newest *_batch folder in `base`
            (the names start with date and time, so the last one sorted is
            the newest).
        base: Folder searched for "latest".

    Returns:
        str: `arg` unchanged, or the newest batch folder.
    """
    if arg != "latest":
        return arg
    folders = sorted(glob.glob(os.path.join(base, "*_batch")))
    if not folders:
        raise SystemExit(f"No *_batch folder in {base}. Run plan_paths.py first.")
    return folders[-1]


def batch_files(folder):
    """The path files of a batch folder.

    Args:
        folder: Batch folder (or trajectory folder: same file names).

    Returns:
        list of str: The path_*.json files, sorted by name (= path number).
        Exits with a message if there are none.
    """
    files = sorted(glob.glob(os.path.join(folder, "path_*.json")))
    if not files:
        raise SystemExit(f"No path_*.json files in {folder}")
    return files


def git_commit():
    """Commit hash of the code that is running.

    Returns:
        str or None: The hash, with "-dirty" appended if there are uncommitted
        changes; None if the code is not in a git repository.
    """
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


def _version(package):
    """Installed version of a package, or None if it is unknown."""
    try:
        return importlib.metadata.version(package)
    except importlib.metadata.PackageNotFoundError:
        # apt/ROS packages may have no pip metadata; ask the module itself
        try:
            return getattr(importlib.import_module(package), "__version__", None)
        except ImportError:
            return None


def run_metadata():
    """What a result was made with, stored in every result file.

    Returns:
        dict: "git_commit" (see git_commit()), "versions" (Python and the
        main packages) and "config" (config.snapshot(): all defaults,
        including the internal ones without a command-line option).
    """
    packages = ("numpy", "scipy", "pymoo", "ompl", "pinocchio", "coal")
    return {
        "git_commit": git_commit(),
        "versions": {
            "python": platform.python_version(),
            **{name: _version(name) for name in packages},
        },
        "config": config.snapshot(),
    }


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
    seed=None,
    settings=None,
):
    """Write one planned path to a JSON file.

    Args:
        waypoints: Joint angles [rad], shape (k, 6).
        start, goal: Start and goal joint angles [rad], (6,).
        goal_name: Name of the goal pose (poses.py).
        joint_names: Joint names, in the order of the waypoint columns.
        pipeline, planner_id, group: Planner description (metadata).
        start_name: Name of the start pose ("current" = read from ROS).
        obstacles: Obstacle dicts (scenes.to_obstacle format) of the scene the
            path was planned in; the optimizer re-checks collisions with them.
        folder: Output folder (created if missing).
        filename: File name; default <timestamp>_<start>_to_<goal>.json.
        note: Free text.
        seed: Random seed of the planning run.
        settings: Planner settings used for this run (dict).

    Returns:
        str: Path of the written file.
    """
    os.makedirs(folder, exist_ok=True)
    now = datetime.now()
    data = {
        "format_version": FORMAT_VERSION,
        "created": now.isoformat(timespec="seconds"),
        "note": note,
        "seed": seed,
        "settings": settings,
        **run_metadata(),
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
    """Read a saved path file.

    Args:
        path: Path .json file written by save_path().

    Returns:
        dict: The data exactly as saved (see save_path for the keys).

    Raises:
        ValueError: If the file has another format_version.
    """
    with open(path) as f:
        data = json.load(f)
    if data.get("format_version") != FORMAT_VERSION:
        raise ValueError(
            f"{path}: unexpected format_version {data.get('format_version')}"
        )
    return data
