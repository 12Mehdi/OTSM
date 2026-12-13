"""Plot the joint angles of a planned (untimed) path, one subplot per joint.

Role in the pipeline: inspection of the output of step 1
(planning/plan_paths.py).

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/planning/plot_paths.py data/paths/<batch>/path_001.json
    python3 src/otsm/planning/plot_paths.py data/paths/<batch>   # every path
    python3 src/otsm/planning/plot_paths.py latest               # newest batch
    ... --index                      # x-axis = waypoint number (default: path length)
    ... --deg                        # angles in degrees

Saves a PNG next to each JSON file. A single file also opens a window.
"""

import argparse
import math
import os

import matplotlib.pyplot as plt

from otsm.planning.path_io import batch_files, find_batch, load_path


def path_length_axis(waypoints):
    """Cumulative joint-space (Euclidean) distance at each waypoint.

    Args:
        waypoints: Joint angles [rad], shape (k, 6).

    Returns:
        list of float (k,): Path length s [rad] at each waypoint, s = 0 at the start.
    """
    lengths = [0.0]
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        lengths.append(lengths[-1] + math.dist(a, b))
    return lengths


def plot_one(file, args, show):
    """Plot one path file and save the figure as <file>.png.

    Args:
        file: Path .json file.
        args: Parsed command line (uses args.deg and args.index).
        show: Also open a window.
    """
    data = load_path(file)
    waypoints = data["waypoints"]
    names = data["joint_names"]
    goal = data["goal"]["joints"]
    to_unit = math.degrees if args.deg else (lambda v: v)
    unit = "deg" if args.deg else "rad"

    if args.index:
        x = list(range(len(waypoints)))
        xlabel = "waypoint number"
    else:
        x = path_length_axis(waypoints)
        xlabel = "joint-space path length s [rad]"

    fig, axes = plt.subplots(len(names), 1, sharex=True, figsize=(8, 1.8 * len(names)))
    for j, (ax, name) in enumerate(zip(axes, names)):
        y = [to_unit(w[j]) for w in waypoints]
        ax.plot(x, y, "-o", color="tab:blue", markersize=5, label="waypoints")
        ax.axhline(
            to_unit(goal[j]),
            color="tab:gray",
            linestyle="--",
            linewidth=1,
            label="goal",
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
        except Exception:  # no display (e.g. over SSH): the PNG is enough
            pass
    plt.close(fig)


def main():
    """Command-line entry point (see the module docstring)."""
    parser = argparse.ArgumentParser()
    parser.add_argument("file", help="saved path (.json), batch folder, or 'latest'")
    parser.add_argument("--index", action="store_true", help="x-axis = waypoint number")
    parser.add_argument("--deg", action="store_true", help="show angles in degrees")
    args = parser.parse_args()

    target = find_batch(args.file)
    if os.path.isdir(target):
        for path_file in batch_files(target):
            plot_one(
                path_file, args, show=False
            )  # no window: that would be one per path
    else:
        plot_one(target, args, show=True)


if __name__ == "__main__":
    main()
