"""Interpolating B-spline trajectory through fixed joint-space waypoints.

Role in the pipeline: step 2. The planned path fixes the geometry (the
waypoints); this module turns a choice of segment durations `dts` (the
optimizer's decision variables) into a smooth time-parametrized trajectory
q(t) and samples it. The spline is clamped, passes exactly through every
waypoint, and starts and ends at rest. Run as a script, it exports
trajectories with a fixed or limit-keeping timing.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/trajectory/bspline.py data/paths/<batch>/path_001.json --dts 1 2
    python3 src/otsm/trajectory/bspline.py latest --dts 1.5      # whole batch
    python3 src/otsm/trajectory/bspline.py latest --safe $URDF $LIMITS
    ... --dts 1.5 1.5                # one duration [s] per segment (single path);
                                     # one number = every segment (batch)
    ... --safe $URDF $LIMITS         # batch: per path the shortest timing that
                                     # keeps the velocity/acceleration limits
    ... --degree 5                   # spline degree (default 5)
    ... --dt 0.002                   # sampling step [s] (default 0.002)
    ... --out <file or folder>       # default: data/trajectories/...

Output: data/trajectories/<path name>_deg<degree>.json for a single path,
data/trajectories/<batch name>/path_XXX_deg<degree>.json for a batch.
"""

import argparse
import json
import os
from datetime import datetime

import numpy as np
from scipy.interpolate import make_interp_spline

from otsm import config
from otsm.planning.path_io import TRAJ_DIR, batch_files, find_batch, load_path

FORMAT_VERSION = 1
DEFAULT_OUT_DIR = TRAJ_DIR


def knot_times(dts):
    """Times at which the waypoints are reached.

    Args:
        dts: Segment durations [s], shape (n,), all > 0.

    Returns:
        ndarray (n + 1,): [0, dts[0], dts[0] + dts[1], ...] [s].

    Raises:
        ValueError: If dts is not 1-D or any duration is <= 0.
    """
    dts = np.asarray(dts, dtype=float)
    if dts.ndim != 1 or np.any(dts <= 0.0):
        raise ValueError("all segment durations must be > 0")
    return np.concatenate(([0.0], np.cumsum(dts)))


def knot_vector(t, degree):
    """Clamped knot vector for interpolation at the waypoint times.

    Odd degree: interior knots at the interior waypoints. Even degree: knots
    at the segment midpoints instead, the usual choice that keeps the
    interpolation system well-posed (Schoenberg-Whitney condition) for even
    degrees.

    Args:
        t: Waypoint times [s], shape (n + 1,).
        degree: Spline degree p.

    Returns:
        ndarray: Knot vector with each end knot repeated p + 1 times
        (clamped: the spline starts/ends exactly at the first/last waypoint).
    """
    if degree % 2 == 1:
        interior = t[1:-1]  # at the interior waypoints
    else:
        interior = (t[:-1] + t[1:]) / 2.0  # middle of every segment
    return np.concatenate(([t[0]] * (degree + 1), interior, [t[-1]] * (degree + 1)))


def n_end_conditions(degree):
    """Number of derivatives set to zero at each end of the spline.

    With the knot vector above the spline has more coefficients than
    waypoints: p - 1 extra for odd p, p extra for even p. They are fixed by
    rest conditions split equally between start and end, e.g. degree 5 ->
    velocity and acceleration are zero at both ends.

    Args:
        degree: Spline degree p.

    Returns:
        int: 1 = velocity, 2 = velocity + acceleration, ...
    """
    total = degree - 1 if degree % 2 == 1 else degree
    return total // 2


def build_trajectory(waypoints, dts, degree=config.SPLINE_DEGREE):
    """Interpolating spline q(t) for all joints at once.

    Args:
        waypoints: Joint angles [rad], shape (n + 1, 6).
        dts: Segment durations [s], shape (n,).
        degree: Spline degree p (>= 3, so that jerk exists).

    Returns:
        scipy.interpolate.BSpline: Callable, traj(t) -> angles (len(t), 6),
        traj(t, 1) -> velocities, traj(t, 2) -> accelerations, etc.

    Raises:
        ValueError: If degree < 3 or len(dts) != len(waypoints) - 1.
    """
    if degree < 3:
        raise ValueError("degree must be at least 3")
    Q = np.asarray(waypoints, dtype=float)
    t = knot_times(dts)
    if len(t) != len(Q):
        raise ValueError(
            f"{len(Q)} waypoints need {len(Q) - 1} durations, got {len(dts)}"
        )
    # Rest at both ends: derivatives 1..n_end_conditions are zero for every joint.
    zero = np.zeros(Q.shape[1])
    rest = [(d, zero) for d in range(1, n_end_conditions(degree) + 1)]
    return make_interp_spline(
        t, Q, k=degree, t=knot_vector(t, degree), bc_type=(rest, rest)
    )


def sample(traj, total_time, dt=config.SAMPLE_DT):
    """Evaluate position, velocity, acceleration and jerk on a uniform time grid.

    The values come from the spline's exact derivatives (no numerical
    differencing).

    Args:
        traj: Spline from build_trajectory().
        total_time: Duration [s] (= sum of dts).
        dt: Sampling step [s].

    Returns:
        dict: "t" (N,) [s]; "q", "qd", "qdd", "qddd" (N, 6) in rad, rad/s,
        rad/s^2, rad/s^3, with N = round(total_time / dt) + 1. This dict is
        the input of the objective and constraint functions.
    """
    t = np.linspace(0.0, total_time, int(round(total_time / dt)) + 1)
    return {
        "t": t,
        "q": traj(t),  # [rad]
        "qd": traj(t, 1),  # [rad/s]
        "qdd": traj(t, 2),  # [rad/s^2]
        "qddd": traj(t, 3),  # [rad/s^3]
    }


def export_trajectory(
    out_file,
    waypoints,
    dts,
    degree=config.SPLINE_DEGREE,
    dt=config.SAMPLE_DT,
    joint_names=None,
    start=None,
    goal=None,
    source=None,
):
    """Build the spline, sample it, and write everything to a JSON file.

    Args:
        out_file: Output .json path (folders are created).
        waypoints: Joint angles [rad], shape (n + 1, 6).
        dts: Segment durations [s], shape (n,).
        degree: Spline degree.
        dt: Sampling step [s].
        joint_names, start, goal: Metadata copied from the path file.
        source: Name of the path file the waypoints came from (used by
            optimize_path.py to find the obstacles).

    Returns:
        dict: The data written to the file.
    """
    knot_t = knot_times(dts)
    samples = sample(build_trajectory(waypoints, dts, degree), knot_t[-1], dt)
    data = {
        "format_version": FORMAT_VERSION,
        "created": datetime.now().isoformat(timespec="seconds"),
        "source_path_file": source,
        "start": start,
        "goal": goal,
        "joint_names": joint_names,
        "degree": degree,
        "dts": [float(d) for d in dts],
        "knot_times": knot_t.tolist(),
        "total_time": float(knot_t[-1]),
        "sample_dt": dt,
        "waypoints": np.asarray(waypoints, dtype=float).tolist(),
        "units": {
            "t": "s",
            "q": "rad",
            "qd": "rad/s",
            "qdd": "rad/s^2",
            "qddd": "rad/s^3",
        },
        "t": samples["t"].tolist(),
        "q": samples["q"].tolist(),
        "qd": samples["qd"].tolist(),
        "qdd": samples["qdd"].tolist(),
        "qddd": samples["qddd"].tolist(),
    }
    os.makedirs(os.path.dirname(os.path.abspath(out_file)), exist_ok=True)
    with open(out_file, "w") as f:
        json.dump(data, f)
    return data


def load_trajectory(file):
    """Read a file written by export_trajectory().

    Args:
        file: Trajectory .json path.

    Returns:
        dict: The same arrays as sample() ("t", "q", "qd", "qdd", "qddd"),
        plus all other fields (dts, waypoints, degree, ...) under "meta".
    """
    with open(file) as f:
        data = json.load(f)
    samples = {
        k: np.asarray(data[k], dtype=float) for k in ("t", "q", "qd", "qdd", "qddd")
    }
    samples["meta"] = {k: v for k, v in data.items() if k not in samples}
    return samples


def main():
    """Command-line entry point (see the module docstring)."""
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
        default=config.SPLINE_DEGREE,
        help=f"spline degree (default {config.SPLINE_DEGREE})",
    )
    parser.add_argument(
        "--dt", type=float, default=config.SAMPLE_DT, help="sampling step [s]"
    )
    parser.add_argument(
        "--out", default=None, help="output .json file (or folder for a batch)"
    )
    args = parser.parse_args()

    target = find_batch(args.file)

    if not os.path.isdir(target):
        if not args.dts:
            parser.error("--dts is required for a single path")
        data = load_path(target)
        out = args.out or os.path.join(
            DEFAULT_OUT_DIR,
            os.path.splitext(os.path.basename(target))[0] + f"_deg{args.degree}.json",
        )
        exported = export_trajectory(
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
        print(
            f"Saved {len(exported['t'])} samples, "
            f"T = {exported['total_time']:g} s -> {out}"
        )
        return

    # ---------- whole batch ----------
    files = batch_files(target)
    if args.safe:
        # Imported here: start_timing imports this module (circular import),
        # and pinocchio is only needed for --safe.
        from otsm.constraints.limits import load_limits
        from otsm.constraints.start_timing import adjust_timings
        from otsm.objectives.f2_energy import Robot

        limits = load_limits(Robot(args.safe[0]), args.safe[1])
    elif args.dts and len(args.dts) == 1:
        limits = None
    else:
        parser.error("batch: give --dts <one number> or --safe <urdf> <limits.yaml>")

    out_dir = args.out or os.path.join(
        DEFAULT_OUT_DIR, os.path.basename(os.path.normpath(target))
    )
    for path_file in files:
        data = load_path(path_file)
        waypoints = data["waypoints"]
        if limits is None:
            dts = [args.dts[0]] * (len(waypoints) - 1)
        else:
            # Start from START_DT per segment; adjust_timings rescales it.
            first_guess = np.full(len(waypoints) - 1, config.START_DT)
            dts = adjust_timings(waypoints, first_guess, limits, args.degree)
        out = os.path.join(
            out_dir,
            os.path.splitext(os.path.basename(path_file))[0]
            + f"_deg{args.degree}.json",
        )
        exported = export_trajectory(
            out,
            waypoints,
            dts,
            args.degree,
            args.dt,
            data["joint_names"],
            data.get("start"),
            data.get("goal"),
            os.path.basename(path_file),
        )
        print(
            f"{os.path.basename(path_file)}: {len(waypoints)} waypoints, "
            f"T = {exported['total_time']:.2f} s"
        )
    print(f"{len(files)} trajectories saved in {out_dir}")


if __name__ == "__main__":
    main()
