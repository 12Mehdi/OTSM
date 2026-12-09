"""Plot the joint angles of a saved path, one subplot per joint.

Usage:
    python3 plot_path.py paths/<file>.json            # x-axis = path length
    python3 plot_path.py paths/<file>.json --index    # x-axis = waypoint number
    python3 plot_path.py paths/<file>.json --deg      # angles in degrees
    python3 plot_path.py OMPL_traj/<batch folder>     # one PNG per path in the batch
    python3 plot_path.py latest                       # newest batch folder

Saves a PNG next to each JSON file. A single file also opens a window.
"""

import argparse
import glob
import math
import os

import matplotlib.pyplot as plt

from my_code.OMPL_planning.path_io import PATHS_DIR, load_path


def path_length_axis(waypoints):
    """Cumulative joint-space distance at each waypoint (s = 0 at the start)."""
    s = [0.0]
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        s.append(s[-1] + math.dist(a, b))
    return s


def plot_one(file, args, show):
    data = load_path(file)
    wps = data["waypoints"]
    names = data["joint_names"]
    goal = data["goal"]["joints"]
    conv = math.degrees if args.deg else (lambda v: v)
    unit = "deg" if args.deg else "rad"

    if args.index:
        x = list(range(len(wps)))
        xlabel = "waypoint number"
    else:
        x = path_length_axis(wps)
        xlabel = "joint-space path length s [rad]"

    fig, axes = plt.subplots(len(names), 1, sharex=True, figsize=(8, 1.8 * len(names)))
    for j, (ax, name) in enumerate(zip(axes, names)):
        y = [conv(w[j]) for w in wps]
        ax.plot(x, y, "-o", color="tab:blue", markersize=5, label="waypoints")
        ax.axhline(
            conv(goal[j]), color="tab:gray", linestyle="--", linewidth=1, label="goal"
        )
        ax.set_ylabel(f"{name} [{unit}]")
        ax.grid(True, alpha=0.3)
    axes[0].legend(loc="best", fontsize=8)
    axes[-1].set_xlabel(xlabel)

    title = (
        f"{data['start']['name']} -> {data['goal']['name']}  |  "
        f"{data['num_waypoints']} waypoints  |  {data['pipeline']}"
    )
    if data["obstacles"]:
        title += f"  |  {len(data['obstacles'])} obstacle(s)"
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()

    out = os.path.splitext(file)[0] + ".png"
    fig.savefig(out, dpi=150)
    print("Saved plot to", out)
    if show:
        try:
            plt.show()
        except Exception:
            pass
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("file", help="saved path (.json), batch folder, or 'latest'")
    parser.add_argument("--index", action="store_true", help="x-axis = waypoint number")
    parser.add_argument("--deg", action="store_true", help="show angles in degrees")
    args = parser.parse_args()

    target = args.file
    if target == "latest":
        folders = sorted(glob.glob(os.path.join(PATHS_DIR, "*_batch")))
        if not folders:
            raise SystemExit(f"No *_batch folder in {PATHS_DIR}")
        target = folders[-1]

    if os.path.isdir(target):
        files = sorted(glob.glob(os.path.join(target, "path_*.json")))
        if not files:
            raise SystemExit(f"No path_*.json files in {target}")
        for f in files:
            plot_one(f, args, show=False)  # no window: that would be one per path
    else:
        plot_one(target, args, show=True)


if __name__ == "__main__":
    main()
