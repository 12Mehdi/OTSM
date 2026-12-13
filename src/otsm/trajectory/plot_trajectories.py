"""Plot an exported (timed) trajectory made by trajectory/bspline.py, per joint.

Role in the pipeline: inspection of the output of step 2 (and of the
trajectories exported by step 3).

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/trajectory/plot_trajectories.py <trajectory>.json
    python3 src/otsm/trajectory/plot_trajectories.py data/trajectories/<batch>
    python3 src/otsm/trajectory/plot_trajectories.py latest      # newest batch
    ... --deg                        # angles in degrees

Plots position (with the waypoints), velocity, acceleration and jerk: one row
per joint, one column per quantity. Saves a PNG in data/trajectories/ (for a
folder: next to each JSON file), named after the JSON file, so plots of
different trajectories do not overwrite each other.
"""

import argparse
import math
import os

import matplotlib.pyplot as plt

from otsm.planning.path_io import batch_files, find_batch
from otsm.trajectory.bspline import DEFAULT_OUT_DIR, load_trajectory

# (sample key, column title, unit suffix after rad/deg).
QUANTITIES = [
    ("q", "position", ""),
    ("qd", "velocity", "/s"),
    ("qdd", "acceleration", "/s²"),
    ("qddd", "jerk", "/s³"),
]


def plot_one(file, args, out_dir, show):
    """Plot one trajectory file and save the figure as <out_dir>/<name>_plot.png.

    Args:
        file: Trajectory .json file (bspline.export_trajectory).
        args: Parsed command line (uses args.deg).
        out_dir: Folder for the PNG.
        show: Also open a window.
    """
    samples = load_trajectory(file)
    meta = samples["meta"]
    waypoints = meta["waypoints"]
    knot_t = meta["knot_times"]
    dts = meta["dts"]
    degree = meta["degree"]
    names = meta["joint_names"] or [f"j{i + 1}" for i in range(samples["q"].shape[1])]

    scale = math.degrees(1.0) if args.deg else 1.0
    unit = "deg" if args.deg else "rad"

    fig, axes = plt.subplots(
        len(names), len(QUANTITIES), sharex=True, figsize=(14, 1.9 * len(names))
    )
    for j, name in enumerate(names):
        for col, (key, label, suffix) in enumerate(QUANTITIES):
            ax = axes[j, col]
            ax.plot(
                samples["t"],
                samples[key][:, j] * scale,
                color="tab:blue",
                linewidth=1.5,
            )
            if key == "q":
                ax.plot(
                    knot_t,
                    [w[j] * scale for w in waypoints],
                    "o",
                    color="tab:orange",
                    markersize=5,
                    label="waypoints",
                )
            for t in knot_t[1:-1]:  # interior waypoint times
                ax.axvline(t, color="tab:gray", linestyle=":", linewidth=0.8)
            ax.grid(True, alpha=0.3)
            if j == 0:
                ax.set_title(label, fontsize=10)
            if col == 0:
                ax.set_ylabel(f"{name}\n[{unit}]")
            elif j == 0:
                ax.set_ylabel(f"[{unit}{suffix}]", fontsize=8)
    axes[0, 0].legend(loc="best", fontsize=8)
    for col in range(len(QUANTITIES)):
        axes[-1, col].set_xlabel("time [s]")

    dts_txt = ", ".join(f"{d:g}" for d in dts)
    start = (meta.get("start") or {}).get("name", "start")
    goal = (meta.get("goal") or {}).get("name", "goal")
    fig.suptitle(
        f"{start} -> {goal}  |  "
        f"B-spline degree {degree}  |  "
        f"dt = [{dts_txt}] s  |  T = {knot_t[-1]:g} s",
        fontsize=10,
    )
    fig.tight_layout()

    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(
        out_dir, os.path.splitext(os.path.basename(file))[0] + "_plot.png"
    )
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
    parser.add_argument(
        "file", help="exported trajectory (.json), batch folder, or 'latest'"
    )
    parser.add_argument("--deg", action="store_true", help="show angles in degrees")
    args = parser.parse_args()

    base = DEFAULT_OUT_DIR
    target = find_batch(args.file, base)
    if os.path.isdir(target):
        for traj_file in batch_files(target):
            plot_one(
                traj_file, args, target, show=False
            )  # no window: one per file is too many
    else:
        plot_one(target, args, base, show=True)


if __name__ == "__main__":
    main()
