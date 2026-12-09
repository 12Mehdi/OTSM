"""Interpolating B-spline trajectory through fixed joint-space waypoints.

Run it to build a trajectory from a saved path and export ALL values to JSON:
    python3 bspline_traj.py <file>.json --dts 1.5 1.5
    python3 bspline_traj.py <file>.json --dts 1.5 1.5 --degree 5 --dt 0.005
    python3 bspline_traj.py <file>.json --dts 1.5 1.5 --out my_traj.json
  --dts:    one duration in seconds per segment (number of waypoints - 1).
  --degree: spline degree (default 5).
  --dt:     sampling step of the exported grid in seconds (default 0.002).
  --out:    output file (default: src/trajectories/<path name>_deg<degree>.json).

Whole batch (folder made by plan_paths.py, or "latest"): one trajectory per path,
saved together in b_splines_traj/<batch name>/. The paths have different numbers
of waypoints, so the timing is given differently:
    python3 bspline_traj.py latest --dts 1.5        # every segment 1.5 s
    python3 bspline_traj.py latest --safe <urdf> <joint_limits.yaml>
                                                    # per path: shortest timing that
                                                    # keeps speed/acceleration limits
"""

import argparse
import glob
import json
import os
from datetime import datetime

import numpy as np
from scipy.interpolate import make_interp_spline

DEFAULT_DEGREE = 5
FORMAT_VERSION = 1
DEFAULT_OUT_DIR = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "b_splines_traj")
)


def knot_times(dts):
    """Segment durations -> times at which the waypoints are reached."""
    dts = np.asarray(dts, dtype=float)
    if dts.ndim != 1 or np.any(dts <= 0.0):
        raise ValueError("all segment durations must be > 0")
    return np.concatenate(([0.0], np.cumsum(dts)))


def knot_vector(t, degree):
    """Clamped knot vector for waypoint times t"""
    if degree % 2 == 1:
        interior = t[1:-1]  # at the interior waypoints
    else:
        interior = (t[:-1] + t[1:]) / 2.0  # middle of every segment
    return np.concatenate(([t[0]] * (degree + 1), interior, [t[-1]] * (degree + 1)))


def n_end_conditions(degree):
    """Number of derivatives set to zero at EACH end (1 = velocity, 2 = + acceleration, ...)."""
    total = degree - 1 if degree % 2 == 1 else degree
    return total // 2


def build_trajectory(waypoints, dts, degree=DEFAULT_DEGREE):
    """Return a spline q(t) for all joints at once.

    waypoints: (n+1) x 6 joint angles [rad]
    dts:       n segment durations [s]
    degree:    spline degree p (>= 3)
    The result is callable: traj(t) -> angles, traj(t, 1) -> velocities, etc.
    """
    if degree < 3:
        raise ValueError("degree must be at least 3")
    Q = np.asarray(waypoints, dtype=float)
    t = knot_times(dts)
    if len(t) != len(Q):
        raise ValueError(
            f"{len(Q)} waypoints need {len(Q) - 1} durations, got {len(dts)}"
        )
    zero = np.zeros(Q.shape[1])  # one zero per joint
    rest = [(d, zero) for d in range(1, n_end_conditions(degree) + 1)]
    return make_interp_spline(
        t, Q, k=degree, t=knot_vector(t, degree), bc_type=(rest, rest)
    )


def sample(traj, total_time, dt=0.002):
    """Evaluate position, velocity, acceleration and jerk on a time grid.
    Values come from the spline's exact derivatives (no numerical differencing)."""
    t = np.linspace(0.0, total_time, int(round(total_time / dt)) + 1)
    return {
        "t": t,
        "q": traj(t),  # rad
        "qd": traj(t, 1),  # rad/s
        "qdd": traj(t, 2),  # rad/s^2
        "qddd": traj(t, 3),  # rad/s^3
    }


def export_trajectory(
    out_file,
    waypoints,
    dts,
    degree=DEFAULT_DEGREE,
    dt=0.002,
    joint_names=None,
    start=None,
    goal=None,
    source=None,
):
    """Build the spline, sample it, and write everything to out_file (JSON)."""
    tk = knot_times(dts)
    s = sample(build_trajectory(waypoints, dts, degree), tk[-1], dt)
    data = {
        "format_version": FORMAT_VERSION,
        "created": datetime.now().isoformat(timespec="seconds"),
        "source_path_file": source,
        "start": start,
        "goal": goal,
        "joint_names": joint_names,
        "degree": degree,
        "dts": [float(d) for d in dts],
        "knot_times": tk.tolist(),
        "total_time": float(tk[-1]),
        "sample_dt": dt,
        "waypoints": np.asarray(waypoints, dtype=float).tolist(),
        "units": {
            "t": "s",
            "q": "rad",
            "qd": "rad/s",
            "qdd": "rad/s^2",
            "qddd": "rad/s^3",
        },
        "t": s["t"].tolist(),
        "q": s["q"].tolist(),
        "qd": s["qd"].tolist(),
        "qdd": s["qdd"].tolist(),
        "qddd": s["qddd"].tolist(),
    }
    os.makedirs(os.path.dirname(os.path.abspath(out_file)), exist_ok=True)
    with open(out_file, "w") as f:
        json.dump(data, f)
    return data


def load_trajectory(file):
    """Read an exported file. Returns the same dict as sample() (numpy arrays
    t, q, qd, qdd, qddd) plus the metadata under the key "meta"."""
    with open(file) as f:
        data = json.load(f)
    s = {k: np.asarray(data[k], dtype=float) for k in ("t", "q", "qd", "qdd", "qddd")}
    s["meta"] = {k: v for k, v in data.items() if k not in s}
    return s


def find_batch(arg, base):
    """Folder with the path files. "latest" = newest *_batch folder in base."""
    if arg != "latest":
        return arg
    folders = sorted(glob.glob(os.path.join(base, "*_batch")))
    if not folders:
        raise SystemExit(f"No *_batch folder in {base}. Run plan_paths.py first.")
    return folders[-1]


def main():
    from my_code.OMPL_planning.path_io import (
        PATHS_DIR,
        load_path,
    )

    parser = argparse.ArgumentParser()
    parser.add_argument("file", help="saved path (.json), batch folder, or 'latest'")
    parser.add_argument(
        "--dts",
        type=float,
        nargs="+",
        default=None,
        help="segment durations in seconds (batch: one number = every segment)",
    )
    parser.add_argument(
        "--safe",
        nargs=2,
        metavar=("URDF", "LIMITS"),
        default=None,
        help="batch only: per path the shortest timing that keeps the limits",
    )
    parser.add_argument(
        "--degree",
        type=int,
        default=DEFAULT_DEGREE,
        help=f"spline degree (default {DEFAULT_DEGREE})",
    )
    parser.add_argument("--dt", type=float, default=0.002, help="sampling step [s]")
    parser.add_argument(
        "--out", default=None, help="output .json file (or folder for a batch)"
    )
    args = parser.parse_args()

    target = find_batch(args.file, PATHS_DIR)

    if not os.path.isdir(target):
        if not args.dts:
            parser.error("--dts is required for a single path")
        data = load_path(target)
        out = args.out or os.path.join(
            DEFAULT_OUT_DIR,
            os.path.splitext(os.path.basename(target))[0] + f"_deg{args.degree}.json",
        )
        d = export_trajectory(
            out,
            data["waypoints"],
            args.dts,
            args.degree,
            args.dt,
            data["joint_names"],
            data.get("start"),
            data.get("goal"),
            os.path.basename(target),
        )
        print(f"Saved {len(d['t'])} samples, T = {d['total_time']:g} s -> {out}")
        return

    # ---- whole batch ----
    files = sorted(glob.glob(os.path.join(target, "path_*.json")))
    if not files:
        raise SystemExit(f"No path_*.json files in {target}")
    if args.safe:
        from my_code.Constraints.constraints import load_limits
        from my_code.Constraints.timing_first_opt import adjust_timings
        from my_code.Objective_Functions.f2_energy import Robot

        limits = load_limits(Robot(args.safe[0]), args.safe[1])
    elif args.dts and len(args.dts) == 1:
        limits = None
    else:
        parser.error("batch: give --dts <one number> or --safe <urdf> <limits.yaml>")

    out_dir = args.out or os.path.join(
        DEFAULT_OUT_DIR, os.path.basename(os.path.normpath(target))
    )
    for f in files:
        data = load_path(f)
        wps = data["waypoints"]
        if limits is None:
            dts = [args.dts[0]] * (len(wps) - 1)
        else:
            dts = adjust_timings(wps, np.ones(len(wps) - 1), limits, args.degree)
        out = os.path.join(
            out_dir,
            os.path.splitext(os.path.basename(f))[0] + f"_deg{args.degree}.json",
        )
        d = export_trajectory(
            out,
            wps,
            dts,
            args.degree,
            args.dt,
            data["joint_names"],
            data.get("start"),
            data.get("goal"),
            os.path.basename(f),
        )
        print(
            f"{os.path.basename(f)}: {len(wps)} waypoints, T = {d['total_time']:.2f} s"
        )
    print(f"{len(files)} trajectories saved in {out_dir}")


if __name__ == "__main__":
    main()
