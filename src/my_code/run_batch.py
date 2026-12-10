"""Optimize the timing of many geometric paths with NSGA-II and combine the results.

Usage:
    python3 run_batch.py <urdf> <joint_limits.yaml> <batch folder | latest>
    ... --pop 20 --gen 20 --jobs 4     small test run, 4 paths at the same time
By default (--jobs 0) all CPU cores are used, but never more than there are paths.

The batch folder is made by plan_paths.py (path_001.json, path_002.json, ...).
"latest" means the newest *_batch folder in OMPL_traj.

For every path:   start timing (just inside the speed/acceleration limits)
                  -> NSGA-II on the time intervals (same as run_nsga2.py)
Then all solutions of all paths are put together and only the solutions that
no other solution beats in time, energy AND jerk are kept (combined front).

Collision check: every candidate is checked against the table, cylinders,
back wall and the obstacle boxes saved in its path file (collision.py).
Candidates that hit something are not kept. --no-collision turns this off.
For the final proof, check the picked results with MoveIt itself:
    python3 Evaluation/verify_moveit.py results/<run>/*_path_*.json
"""

import os

# One thread per process: with several paths running at once, extra math
# threads would only get in each other's way. Must be set before numpy loads.
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import argparse
import glob
import json
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pymoo.algorithms.moo.nsga2 import NSGA2
from pymoo.optimize import minimize
from pymoo.util.nds.non_dominated_sorting import NonDominatedSorting

from my_code.b_splines.bspline_traj import export_trajectory
from my_code.Constraints.collision import CollisionChecker
from my_code.Constraints.constraints import load_limits
from my_code.Constraints.timing_first_opt import adjust_timings
from my_code.Evaluation.evaluate import Evaluator
from my_code.Objective_Functions.f2_energy import Robot
from my_code.Optimization.run_nsga2 import (
    LABELS,
    STYLES,
    TimingProblem,
    initial_population,
)


def _my_code_dir():
    """Folder of the my_code package (works wherever this file is stored)."""
    import importlib.util

    spec = importlib.util.find_spec("my_code")
    return list(spec.submodule_search_locations)[0]


PATHS_DIR = os.path.join(_my_code_dir(), "OMPL_traj")


def find_batch(arg):
    """Folder with the path files. "latest" = newest *_batch folder."""
    if arg != "latest":
        return arg
    folders = sorted(glob.glob(os.path.join(PATHS_DIR, "*_batch")))
    if not folders:
        raise SystemExit(f"No *_batch folder in {PATHS_DIR}. Run plan_paths.py first.")
    return folders[-1]


def load_paths(folder):
    files = sorted(glob.glob(os.path.join(folder, "path_*.json")))
    if not files:
        raise SystemExit(f"No path_*.json files in {folder}")
    paths = []
    for f in files:
        with open(f) as fh:
            d = json.load(fh)
        paths.append({"name": os.path.basename(f), "data": d})
    return paths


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
        algorithm = NSGA2(
            pop_size=job["pop"],
            sampling=initial_population(start, lower, upper, job["pop"], job["seed"]),
        )
        res = minimize(
            TimingProblem(evaluator, lower, upper),
            algorithm,
            ("n_gen", job["gen"]),
            seed=job["seed"],
            verbose=False,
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
        for name, j in picks.items():
            marker, color, size = STYLES[name]
            hollow = name == "fastest"
            ax.scatter(
                front[j]["F"][a],
                front[j]["F"][b],
                s=size * 1.2,
                marker=marker,
                zorder=5,
                facecolors="none" if hollow else color,
                edgecolors=color if hollow else "white",
                linewidths=2 if hollow else 0.8,
            )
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
        from my_code.scenes.scenes import WORKCELL_NAMES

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
    if jobs_n == 1:
        for job in jobs:
            results.append(optimize_one(job))
            r = results[-1]
            print(
                f"  {r['name']}: {r.get('error') or str(len(r['F'])) + ' solutions'} "
                f"({r['seconds']:.0f} s)"
            )
    else:
        with ProcessPoolExecutor(max_workers=jobs_n) as ex:
            for r in (f.result() for f in [ex.submit(optimize_one, j) for j in jobs]):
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

    Ff = np.array([f["F"] for f in front])
    span = np.where(np.ptp(Ff, axis=0) > 0, np.ptp(Ff, axis=0), 1.0)
    picks = {
        "fastest": int(np.argmin(Ff[:, 0])),
        "lowest_energy": int(np.argmin(Ff[:, 1])),
        "lowest_jerk": int(np.argmin(Ff[:, 2])),
        "compromise": int(
            np.argmin(np.linalg.norm((Ff - Ff.min(axis=0)) / span, axis=1))
        ),
    }

    out = args.out or os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "results",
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
            0.002,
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
