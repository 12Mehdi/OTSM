"""Optimize the segment durations of many paths with NSGA-II and combine the results.

Role in the pipeline: step 3. Input: a batch of planned paths (step 1).
Output: one combined Pareto front over all paths, and the picked solutions
as trajectory files for playback (step 4).

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/optimization/optimize_batch.py $URDF $LIMITS latest
    python3 src/otsm/optimization/optimize_batch.py $URDF $LIMITS data/paths/<batch>
    ... --pop 20 --gen 20 --jobs 4   # small test run, 4 paths at the same time
    ... --kind positive --seed 2     # other energy variant / random start
    ... --no-collision               # skip the collision check
    ... --margin 0.02                # collision safety gap [m] (default as planner)
    ... --sbx-eta 20 --pm-eta 15     # NSGA-II operators (see --help)

All defaults come from config.py.

By default (--jobs 0) all CPU cores are used, but never more than there are
paths. "latest" means the newest *_batch folder in data/paths.

For every path:   start timing (just inside the speed/acceleration limits)
                  -> NSGA-II on the time intervals (same as optimize_path.py)
Then all solutions of all paths are put together and only the solutions that
no other solution beats in time, energy AND jerk are kept (combined front).

Collision check: every candidate is checked against the table, cylinders,
back wall and the obstacle boxes saved in its path file
(constraints/collision.py). Candidates that hit something are not kept.

Output: data/results/<time>_<batch>_<kind>_seed<seed>/ with batch.json,
pareto_all_paths.png and one trajectory file per pick.
"""

import os

# One thread per process: with several paths running at once, extra math
# threads would only get in each other's way. Must be set before numpy loads.
for _var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import argparse
import json
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from datetime import datetime

import matplotlib

matplotlib.use("Agg")  # file output only; must be set before pyplot is imported
import matplotlib.pyplot as plt
import numpy as np
from pymoo.util.nds.non_dominated_sorting import NonDominatedSorting

from otsm import config
from otsm.constraints.limits import load_limits
from otsm.constraints.start_timing import adjust_timings
from otsm.evaluation.evaluate import Evaluator
from otsm.objectives.f2_energy import Robot
from otsm.optimization.optimize_path import (
    LABELS,
    STYLES,
    add_optimizer_arguments,
    collision_checker,
    draw_picks,
    generations_run,
    operator_settings,
    optimize,
    pick_solutions,
)
from otsm.planning.path_io import (
    RESULTS_DIR,
    batch_files,
    find_batch,
    load_path,
    run_metadata,
)
from otsm.scenes.scenes import WORKCELL_NAMES
from otsm.trajectory.bspline import export_trajectory


def load_paths(folder):
    """Load all paths of a batch folder.

    Args:
        folder: Batch folder made by plan_paths.py.

    Returns:
        list of dict: [{"name": file name, "data": path dict}], in file order.
    """
    return [
        {"name": os.path.basename(path_file), "data": load_path(path_file)}
        for path_file in batch_files(folder)
    ]


def optimize_one(job):
    """Start timing + NSGA-II for one path. Runs in its own process when --jobs > 1.

    Args:
        job: Dict with the run settings (the command-line options, see
            add_optimizer_arguments, plus "collision") and the path (name,
            waypoints, obstacles). Plain data only, so it can be sent to a
            worker process.

    Returns:
        dict: name, n_waypoints, start_dts, start_F, start_ok, start_free,
        generations and evaluations (actually run), dts (list of timings on
        the path's front), F (their objectives), seconds; or "error" with
        empty dts/F if the path failed.
    """
    t0 = time.time()
    out = {"name": job["name"], "n_waypoints": len(job["waypoints"])}
    try:
        robot = Robot(job["urdf"])
        limits = load_limits(robot, job["limits"])
        waypoints, degree = job["waypoints"], job["degree"]
        collision = None
        if job["collision"]:
            if job["obstacles"] is None:
                raise ValueError("path file has no obstacle list (plan it again)")
            collision = collision_checker(job["urdf"], job["obstacles"], job)
        evaluator = Evaluator(
            robot,
            limits,
            waypoints,
            degree,
            job["kind"],
            job["mu"],
            dt=job["dt"],
            collision=collision,
        )
        # Start from START_DT per segment; adjust_timings rescales it to the limits.
        first_guess = np.full(len(waypoints) - 1, config.START_DT)
        start = adjust_timings(waypoints, first_guess, limits, degree)
        F0, G0 = evaluator(start)
        lower, upper = job["low"] * start, job["high"] * start
        res = optimize(
            evaluator,
            start,
            lower,
            upper,
            job["pop"],
            job["gen"],
            job["seed"],
            **operator_settings(job),
        )
        out.update(
            start_dts=start.tolist(),
            start_F=[float(v) for v in F0],
            start_ok=bool((G0[:-1] <= 0).all()),  # speed/acc/torque limits
            start_free=None if collision is None else bool(G0[-1] <= 0),
            generations=generations_run(res),
            evaluations=int(res.algorithm.evaluator.n_eval),
            dts=[] if res.X is None else np.atleast_2d(res.X).tolist(),
            F=[] if res.F is None else np.atleast_2d(res.F).tolist(),
        )
    except Exception as e:  # one bad path must not stop the whole batch
        out.update(error=f"{type(e).__name__}: {e}", dts=[], F=[])
    out["seconds"] = time.time() - t0
    return out


def plot_all(results, front, picks, file, title):
    """Save the combined Pareto front of all paths as a figure.

    Three 2-D projections (time-energy, time-jerk, energy-jerk) show every
    path's own front (faint, one color per path), the combined front, the
    start timings and the picks.

    Args:
        results: List of dicts from optimize_one().
        front: Combined front, list of {"path": index, "F": [...], "dts": [...]}.
        picks: Dict from pick_solutions() (indices into `front`).
        file: Output image path.
        title: Figure title.
    """
    cmap = plt.get_cmap("tab20")
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.2))
    for ax, (a, b) in zip(axes, [(0, 1), (0, 2), (1, 2)]):
        for i, result in enumerate(results):
            if result["F"]:
                F = np.array(result["F"])
                ax.scatter(F[:, a], F[:, b], s=10, alpha=0.35, color=cmap(i % 20))
            if "start_F" in result:
                ax.scatter(
                    result["start_F"][a],
                    result["start_F"][b],
                    s=60,
                    marker="*",
                    color="red",
                    edgecolors="white",
                    linewidths=0.5,
                    zorder=4,
                )
        ax.scatter(
            [sol["F"][a] for sol in front],
            [sol["F"][b] for sol in front],
            s=45,
            c=[cmap(sol["path"] % 20) for sol in front],
            edgecolors="black",
            linewidths=0.9,
            zorder=3,
        )
        draw_picks(ax, [sol["F"] for sol in front], picks, a, b, scale=1.2, zorder=5)
        ax.set_xlabel(LABELS[a])
        ax.set_ylabel(LABELS[b])
        if b == 2:
            ax.set_yscale("log")  # jerk spans orders of magnitude
        ax.grid(True, alpha=0.3)
    handles = [
        plt.Line2D([], [], marker="*", color="red", ls="", label="start of each path"),
        plt.Line2D(
            [],
            [],
            marker="o",
            color="grey",
            mec="black",
            ls="",
            label="combined front (colour = path)",
        ),
    ] + [
        plt.Line2D(
            [],
            [],
            marker=STYLES[name][0],
            ls="",
            label=name,
            color=STYLES[name][1],
            mfc="none" if name == "fastest" else STYLES[name][1],
        )
        for name in picks
    ]
    fig.legend(handles=handles, loc="lower center", ncol=len(handles))
    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(file, dpi=150)


def main():
    """Command-line entry point (see the module docstring)."""
    parser = argparse.ArgumentParser()
    parser.add_argument("urdf")
    parser.add_argument("limits")
    parser.add_argument("batch", help="folder made by plan_paths.py, or 'latest'")
    parser.add_argument(
        "--degree", type=int, default=config.SPLINE_DEGREE, help="B-spline degree"
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=0,
        help="paths optimized at the same time (0 = all CPU cores)",
    )
    add_optimizer_arguments(parser)
    args = parser.parse_args()

    folder = find_batch(args.batch)
    paths = load_paths(folder)
    print(f"{len(paths)} paths from {folder}")
    # Everything that decides the result (not: input folder, jobs, output, display).
    settings = {
        name: value
        for name, value in vars(args).items()
        if name not in ("batch", "jobs", "out", "no_show")
    }
    settings["collision"] = not args.no_collision
    jobs = [
        dict(
            settings,
            name=path["name"],
            waypoints=path["data"]["waypoints"],
            obstacles=path["data"].get("obstacles"),
        )
        for path in paths
    ]
    if settings["collision"]:
        names = sorted(
            {o["id"] for j in jobs for o in (j["obstacles"] or [])} - WORKCELL_NAMES
        )
        print(
            "Collision check ON: workcell (table, cylinders, back_wall) + "
            f"{names or 'no boxes'}"
        )
    else:
        print("Collision check OFF")

    jobs_n = args.jobs if args.jobs > 0 else (os.cpu_count() or 1)
    jobs_n = max(1, min(jobs_n, len(jobs)))
    print(
        f"Running {jobs_n} path(s) at the same time ({os.cpu_count()} CPU cores found)"
    )

    t0 = time.time()
    results = []
    # One job: run in this process (easier to debug, no pickling).
    with ProcessPoolExecutor(max_workers=jobs_n) if jobs_n > 1 else nullcontext() as ex:
        for result in (ex.map if ex else map)(optimize_one, jobs):
            results.append(result)
            print(
                f"  {result['name']}: "
                f"{result.get('error') or str(len(result['F'])) + ' solutions'} "
                f"({result.get('generations', 0)} generations, "
                f"{result['seconds']:.0f} s)"
            )

    # Put all solutions together and keep only the combined front.
    # rows[g] = (path number, solution number within that path).
    rows = [(i, k) for i, result in enumerate(results) for k in range(len(result["F"]))]
    if not rows:
        raise SystemExit(
            "No path gave a solution that keeps all limits"
            + (" and avoids all obstacles." if settings["collision"] else ".")
        )
    F_all = np.array([results[i]["F"][k] for i, k in rows])
    keep = NonDominatedSorting().do(F_all, only_non_dominated_front=True)
    keep = keep[np.argsort(F_all[keep, 0])]
    front = [
        {
            "path": rows[g][0],
            "F": F_all[g].tolist(),
            "dts": results[rows[g][0]]["dts"][rows[g][1]],
        }
        for g in keep
    ]

    picks = pick_solutions([f["F"] for f in front])

    out = args.out or os.path.join(
        RESULTS_DIR,
        f"{datetime.now():%Y%m%d_%H%M%S}_{os.path.basename(folder)}"
        f"_{args.kind}_seed{args.seed}",
    )
    os.makedirs(out, exist_ok=True)

    print(
        f"\n{'path':16s}{'wp':>4s}{'start[s]':>10s}{'solutions':>11s}{'on front':>10s}"
        f"{'min time':>10s}{'min E[J]':>10s}{'min jerk':>10s}"
    )
    for i, result in enumerate(results):
        if not result["F"]:
            reason = result.get("error", "no solution (limits or collision)")
            print(f"{result['name']:16s}{result['n_waypoints']:4d}   {reason}")
            continue
        F = np.array(result["F"])
        print(
            f"{result['name']:16s}{result['n_waypoints']:4d}"
            f"{result['start_F'][0]:10.2f}{len(F):11d}"
            f"{sum(sol['path'] == i for sol in front):10d}"
            f"{F[:, 0].min():10.2f}{F[:, 1].min():10.2f}{F[:, 2].min():10.3f}"
        )

    print(f"\n{len(front)} solutions on the combined front")
    print(f"{'':15s}{'path':16s}{'time[s]':>9s}{'energy[J]':>11s}{'jerk':>10s}")
    for label, j in picks.items():
        sol = front[j]
        path_name = results[sol["path"]]["name"]
        print(
            f"{label:15s}{path_name:16s}"
            f"{sol['F'][0]:9.3f}{sol['F'][1]:11.2f}{sol['F'][2]:10.3f}"
        )
        path_data = paths[sol["path"]]["data"]
        export_trajectory(
            os.path.join(out, f"{label}_{path_name}"),
            path_data["waypoints"],
            sol["dts"],
            args.degree,
            args.dt,
            path_data["joint_names"],
            path_data.get("start"),
            path_data.get("goal"),
            path_name,
        )

    with open(os.path.join(out, "batch.json"), "w") as fh:
        json.dump(
            {
                "settings": settings,
                **run_metadata(),
                "batch_folder": folder,
                "paths": results,
                "front": [
                    dict(sol, path=results[sol["path"]]["name"]) for sol in front
                ],
                "picks": {k: v for k, v in picks.items()},
                "seconds": round(time.time() - t0, 1),  # whole optimization
            },
            fh,
            indent=2,
        )
    plot_all(
        results,
        front,
        picks,
        os.path.join(out, "pareto_all_paths.png"),
        f"{len(paths)} paths, energy: {config.ENERGY_MODEL}/{args.kind}, pop {args.pop}, gen {args.gen}, "
        f"seed {args.seed}",
    )
    print(f"\nSaved to {out}  (total {time.time() - t0:.0f} s)")
    if not args.no_show:
        try:
            subprocess.Popen(["xdg-open", os.path.join(out, "pareto_all_paths.png")])
        except OSError:  # no desktop (e.g. over SSH): the PNG is saved anyway
            pass


if __name__ == "__main__":
    main()
