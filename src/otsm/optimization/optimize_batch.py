"""Optimize the timing of many geometric paths with NSGA-II and combine the results.

Usage:
    python3 optimize_batch.py <urdf> <joint_limits.yaml> <batch folder | latest>
    ... --pop 20 --gen 20 --jobs 4     small test run, 4 paths at the same time
By default (--jobs 0) all CPU cores are used, but never more than there are paths.

The batch folder is made by plan_paths.py (path_001.json, path_002.json, ...).
"latest" means the newest *_batch folder in data/paths.

For every path:   start timing (just inside the speed/acceleration limits)
                  -> NSGA-II on the time intervals (same as optimize_path.py)
Then all solutions of all paths are put together and only the solutions that
no other solution beats in time, energy AND jerk are kept (combined front).

Collision check: every candidate is checked against the table, cylinders,
back wall and the obstacle boxes saved in its path file (collision.py).
Candidates that hit something are not kept. --no-collision turns this off.
"""

import os

# One thread per process: with several paths running at once, extra math
# threads would only get in each other's way. Must be set before numpy loads.
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import argparse
import json
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from datetime import datetime

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pymoo.util.nds.non_dominated_sorting import NonDominatedSorting

from otsm.trajectory.bspline import DEFAULT_DT, export_trajectory
from otsm.constraints.collision import CollisionChecker
from otsm.constraints.limits import load_limits
from otsm.constraints.start_timing import adjust_timings
from otsm.evaluation.evaluate import Evaluator
from otsm.objectives.f2_energy import Robot
from otsm.planning.path_io import RESULTS_DIR, batch_files, find_batch, load_path
from otsm.optimization.optimize_path import (
    LABELS,
    STYLES,
    draw_picks,
    optimize,
    pick_solutions,
)


def load_paths(folder):
    return [{"name": os.path.basename(f), "data": load_path(f)} for f in batch_files(folder)]


def optimize_one(job):
    """NSGA-II for one path. Runs in its own process when --jobs > 1."""
    t0 = time.time()
    out = {"name": job["name"], "n_waypoints": len(job["waypoints"])}
    try:
        robot = Robot(job["urdf"])
        limits = load_limits(robot, job["limits"])
        wps, degree = job["waypoints"], job["degree"]
        collision = None
        if job["collision"]:
            if job["obstacles"] is None:
                raise ValueError("path file has no obstacle list (plan it again)")
            collision = CollisionChecker(job["urdf"], job["obstacles"])
        evaluator = Evaluator(
            robot, limits, wps, degree, job["kind"], job["mu"], collision=collision
        )
        start = adjust_timings(wps, np.ones(len(wps) - 1), limits, degree)
        F0, G0 = evaluator(start)
        lower, upper = job["low"] * start, job["high"] * start
        res = optimize(
            evaluator, start, lower, upper, job["pop"], job["gen"], job["seed"]
        )
        out.update(
            start_dts=start.tolist(),
            start_F=[float(v) for v in F0],
            start_ok=bool((G0[:-1] <= 0).all()),  # speed/acc/torque limits
            start_free=None if collision is None else bool(G0[-1] <= 0),
            dts=[] if res.X is None else np.atleast_2d(res.X).tolist(),
            F=[] if res.F is None else np.atleast_2d(res.F).tolist(),
        )
    except Exception as e:  # one bad path must not stop the whole batch
        out.update(error=f"{type(e).__name__}: {e}", dts=[], F=[])
    out["seconds"] = time.time() - t0
    return out


def plot_all(results, front, picks, file, title):
    cmap = plt.get_cmap("tab20")
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.2))
    for ax, (a, b) in zip(axes, [(0, 1), (0, 2), (1, 2)]):
        for i, r in enumerate(results):
            if r["F"]:
                F = np.array(r["F"])
                ax.scatter(F[:, a], F[:, b], s=10, alpha=0.35, color=cmap(i % 20))
            if "start_F" in r:
                ax.scatter(
                    r["start_F"][a],
                    r["start_F"][b],
                    s=60,
                    marker="*",
                    color="red",
                    edgecolors="white",
                    linewidths=0.5,
                    zorder=4,
                )
        ax.scatter(
            [f["F"][a] for f in front],
            [f["F"][b] for f in front],
            s=45,
            c=[cmap(f["path"] % 20) for f in front],
            edgecolors="black",
            linewidths=0.9,
            zorder=3,
        )
        draw_picks(ax, [f["F"] for f in front], picks, a, b, scale=1.2, zorder=5)
        ax.set_xlabel(LABELS[a])
        ax.set_ylabel(LABELS[b])
        if b == 2:
            ax.set_yscale("log")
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
            marker=STYLES[n][0],
            ls="",
            label=n,
            color=STYLES[n][1],
            mfc="none" if n == "fastest" else STYLES[n][1],
        )
        for n in picks
    ]
    fig.legend(handles=handles, loc="lower center", ncol=len(handles))
    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(file, dpi=150)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("urdf")
    p.add_argument("limits")
    p.add_argument("batch", help="folder made by plan_paths.py, or 'latest'")
    p.add_argument("--kind", default="bus", choices=["bus", "positive", "abs"])
    p.add_argument("--mu", type=float, default=0.85)
    p.add_argument("--pop", type=int, default=60, help="candidates per generation")
    p.add_argument("--gen", type=int, default=100, help="number of generations")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--low", type=float, default=0.5, help="min = low * start dts")
    p.add_argument("--high", type=float, default=3.0, help="max = high * start dts")
    p.add_argument("--degree", type=int, default=5, help="B-spline degree")
    p.add_argument(
        "--jobs",
        type=int,
        default=0,
        help="paths optimized at the same time (0 = all CPU cores)",
    )
    p.add_argument("--out", default=None, help="output folder")
    p.add_argument("--no-collision", action="store_true", help="skip collision check")
    args = p.parse_args()

    folder = find_batch(args.batch)
    paths = load_paths(folder)
    print(f"{len(paths)} paths from {folder}")
    settings = {
        k: getattr(args, k)
        for k in (
            "urdf",
            "limits",
            "kind",
            "mu",
            "pop",
            "gen",
            "seed",
            "low",
            "high",
            "degree",
        )
    }
    settings["collision"] = not args.no_collision
    jobs = [
        dict(
            settings,
            name=q["name"],
            waypoints=q["data"]["waypoints"],
            obstacles=q["data"].get("obstacles"),
        )
        for q in paths
    ]
    if settings["collision"]:
        from otsm.scenes.scenes import WORKCELL_NAMES

        names = sorted(
            {o["id"] for j in jobs for o in (j["obstacles"] or [])} - WORKCELL_NAMES
        )
        print(
            f"Collision check ON: workcell (table, cylinders, back_wall) + {names or 'no boxes'}"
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
    with ProcessPoolExecutor(max_workers=jobs_n) if jobs_n > 1 else nullcontext() as ex:
        for r in (ex.map if ex else map)(optimize_one, jobs):
            results.append(r)
            print(
                f"  {r['name']}: {r.get('error') or str(len(r['F'])) + ' solutions'} "
                f"({r['seconds']:.0f} s)"
            )

    # Put all solutions together and keep only the combined front.
    rows = [(i, k) for i, r in enumerate(results) for k in range(len(r["F"]))]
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
        f"{datetime.now():%Y%m%d_%H%M%S}_{os.path.basename(folder)}_{args.kind}_seed{args.seed}",
    )
    os.makedirs(out, exist_ok=True)

    print(
        f"\n{'path':16s}{'wp':>4s}{'start[s]':>10s}{'solutions':>11s}{'on front':>10s}"
        f"{'min time':>10s}{'min E[J]':>10s}{'min jerk':>10s}"
    )
    for i, r in enumerate(results):
        if not r["F"]:
            print(
                f"{r['name']:16s}{r['n_waypoints']:4d}   {r.get('error', 'no solution (limits or collision)')}"
            )
            continue
        F = np.array(r["F"])
        print(
            f"{r['name']:16s}{r['n_waypoints']:4d}{r['start_F'][0]:10.2f}{len(F):11d}"
            f"{sum(f['path'] == i for f in front):10d}"
            f"{F[:, 0].min():10.2f}{F[:, 1].min():10.2f}{F[:, 2].min():10.3f}"
        )

    print(f"\n{len(front)} solutions on the combined front")
    print(f"{'':15s}{'path':16s}{'time[s]':>9s}{'energy[J]':>11s}{'jerk':>10s}")
    for label, j in picks.items():
        f = front[j]
        print(
            f"{label:15s}{results[f['path']]['name']:16s}"
            f"{f['F'][0]:9.3f}{f['F'][1]:11.2f}{f['F'][2]:10.3f}"
        )
        d = paths[f["path"]]["data"]
        export_trajectory(
            os.path.join(out, f"{label}_{results[f['path']]['name']}"),
            d["waypoints"],
            f["dts"],
            args.degree,
            DEFAULT_DT,
            d["joint_names"],
            d.get("start"),
            d.get("goal"),
            results[f["path"]]["name"],
        )

    with open(os.path.join(out, "batch.json"), "w") as fh:
        json.dump(
            {
                "settings": settings,
                "batch_folder": folder,
                "paths": results,
                "front": [dict(f, path=results[f["path"]]["name"]) for f in front],
                "picks": {k: v for k, v in picks.items()},
            },
            fh,
            indent=2,
        )
    plot_all(
        results,
        front,
        picks,
        os.path.join(out, "pareto_all_paths.png"),
        f"{len(paths)} paths, energy: {args.kind}, pop {args.pop}, gen {args.gen}, "
        f"seed {args.seed}",
    )
    print(f"\nSaved to {out}  (total {time.time() - t0:.0f} s)")
    try:
        subprocess.Popen(["xdg-open", os.path.join(out, "pareto_all_paths.png")])
    except OSError:
        pass


if __name__ == "__main__":
    main()
