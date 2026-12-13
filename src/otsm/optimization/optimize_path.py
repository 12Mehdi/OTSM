"""Optimize the time intervals of one path with NSGA-II (pymoo).

Usage:
    python3 optimize_path.py <urdf> <joint_limits.yaml> <trajectory.json>
    ... --pop 20 --gen 20          small test run
    ... --kind positive --seed 2   other energy variant / random start
    ... --path <OMPL path.json>    where the obstacles are read from (see below)
    ... --no-collision             skip the collision check

Each interval may vary between --low and --high times its starting value.

Collision check: the obstacles are taken from the planned path file
(data/paths/<batch>/path_XXX.json). For a trajectory in data/trajectories/<batch>/
it is found automatically; otherwise give it with --path.
"""

import argparse
import json
import os
import subprocess
from datetime import datetime

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pymoo.algorithms.moo.nsga2 import NSGA2
from pymoo.core.problem import ElementwiseProblem
from pymoo.optimize import minimize

from otsm.trajectory.bspline import export_trajectory, load_trajectory
from otsm.objectives.f2_energy import Robot
from otsm.constraints.collision import CollisionChecker
from otsm.constraints.limits import load_limits
from otsm.evaluation.evaluate import NAMES, Evaluator
from otsm.planning.path_io import PATHS_DIR, RESULTS_DIR, load_path


class TimingProblem(ElementwiseProblem):
    """Connects pymoo to evaluate.py."""

    def __init__(self, evaluator, lower, upper):
        super().__init__(
            n_var=evaluator.n_var, n_obj=3, n_ieq_constr=len(NAMES), xl=lower, xu=upper
        )
        self.evaluator = evaluator

    def _evaluate(self, x, out, *args, **kwargs):
        out["F"], out["G"] = self.evaluator(x)


def find_path_file(trajectory, meta):
    """The OMPL path file a B-spline trajectory was made from (has the obstacles)."""
    source = meta.get("source_path_file")
    if not source:
        return None
    batch = os.path.basename(os.path.dirname(os.path.abspath(trajectory)))
    guess = os.path.join(PATHS_DIR, batch, os.path.basename(source))
    return guess if os.path.isfile(guess) else None


def make_collision_checker(urdf, path_file):
    """CollisionChecker with the obstacles saved in the path file."""
    obstacles = load_path(path_file).get("obstacles")
    if obstacles is None:
        raise SystemExit(
            f"{path_file} has no obstacle list. Plan again with plan_paths.py or use --no-collision."
        )
    checker = CollisionChecker(urdf, obstacles)
    from otsm.scenes.scenes import WORKCELL_NAMES

    boxes = [n for n in checker.obstacle_names if n not in WORKCELL_NAMES]
    print(f"collision check: workcell + {boxes or 'no boxes'} from {path_file}")
    return checker


def initial_population(start, lower, upper, size, seed):
    """Random timings, with the starting timing as the first one."""
    rng = np.random.default_rng(seed)
    X = rng.uniform(lower, upper, size=(size, len(start)))
    X[0] = np.clip(start, lower, upper)
    return X


def optimize(evaluator, start, lower, upper, pop, gen, seed, verbose=False):
    """NSGA-II on the time intervals, starting from the timing `start`."""
    algorithm = NSGA2(
        pop_size=pop, sampling=initial_population(start, lower, upper, pop, seed)
    )
    return minimize(
        TimingProblem(evaluator, lower, upper),
        algorithm,
        ("n_gen", gen),
        seed=seed,
        verbose=verbose,
    )


def pick_solutions(F):
    """Example solutions: the best in each score, and the one closest to the ideal
    point (all scores scaled to 0..1). Returns {name: row of F}."""
    F = np.asarray(F)
    span = np.where(np.ptp(F, axis=0) > 0, np.ptp(F, axis=0), 1.0)
    return {
        "fastest": int(np.argmin(F[:, 0])),
        "lowest_energy": int(np.argmin(F[:, 1])),
        "lowest_jerk": int(np.argmin(F[:, 2])),
        "compromise": int(np.argmin(np.linalg.norm((F - F.min(axis=0)) / span, axis=1))),
    }


LABELS = ["time [s]", "energy [J]", "jerk [rad^2/s^5]"]

# name -> (symbol, colour, size)
STYLES = {
    "fastest": ("s", "#ff7f0e", 220),  # hollow square, so the start stays visible
    "lowest_energy": ("^", "#2ca02c", 130),  # triangle
    "lowest_jerk": ("D", "#9467bd", 100),  # diamond
    "compromise": ("X", "black", 130),  # cross
}


def draw_picks(ax, F, picks, a, b, scale=1.0, zorder=3, label=False):
    """Mark the picked solutions (rows of F) in the a-b plot."""
    for name, i in picks.items():
        marker, color, size = STYLES[name]
        hollow = name == "fastest"
        ax.scatter(
            F[i][a],
            F[i][b],
            s=size * scale,
            marker=marker,
            label=name if label else None,
            zorder=zorder,
            facecolors="none" if hollow else color,
            edgecolors=color if hollow else "white",
            linewidths=2 if hollow else 0.8,
        )


def plot_front(F, F_start, picks, file, title):
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    for ax, (a, b) in zip(axes, [(0, 1), (0, 2), (1, 2)]):
        ax.scatter(F[:, a], F[:, b], s=18, label="NSGA-II result")
        ax.scatter(
            F_start[a],
            F_start[b],
            s=120,
            marker="*",
            color="red",
            label="start",
            zorder=4,
        )
        draw_picks(ax, F, picks, a, b, zorder=3, label=True)
        ax.set_xlabel(LABELS[a])
        ax.set_ylabel(LABELS[b])
        if b == 2:
            ax.set_yscale("log")
        ax.grid(True, alpha=0.3)
    handles, names = axes[0].get_legend_handles_labels()
    fig.legend(handles, names, loc="lower center", ncol=len(names))
    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(file, dpi=150)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("urdf")
    p.add_argument("limits")
    p.add_argument("trajectory")
    p.add_argument("--kind", default="bus", choices=["bus", "positive", "abs"])
    p.add_argument("--mu", type=float, default=0.85)
    p.add_argument("--pop", type=int, default=60, help="candidates per generation")
    p.add_argument("--gen", type=int, default=100, help="number of generations")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--low", type=float, default=0.5, help="min = low * start dts")
    p.add_argument("--high", type=float, default=3.0, help="max = high * start dts")
    p.add_argument("--out", default=None, help="output folder")
    p.add_argument("--path", default=None, help="OMPL path file with the obstacles")
    p.add_argument("--no-collision", action="store_true", help="skip collision check")
    args = p.parse_args()

    s = load_trajectory(args.trajectory)
    meta = s["meta"]
    wps, degree = meta["waypoints"], meta["degree"]
    start = np.array(meta["dts"], dtype=float)
    lower, upper = args.low * start, args.high * start

    robot = Robot(args.urdf)
    collision = None
    if args.no_collision:
        print("collision check: OFF")
    else:
        path_file = args.path or find_path_file(args.trajectory, meta)
        if path_file is None:
            raise SystemExit(
                "Could not find the planned path file (for the obstacles). "
                "Give it with --path data/paths/<batch>/path_XXX.json, or use --no-collision."
            )
        collision = make_collision_checker(args.urdf, path_file)
    evaluator = Evaluator(
        robot,
        load_limits(robot, args.limits),
        wps,
        degree,
        args.kind,
        args.mu,
        collision=collision,
    )
    F_start, G_start = evaluator(start)
    print(
        "start dts:",
        start,
        "limits kept:",
        bool((G_start[:-1] <= 0).all()),
        "collision-free:",
        "not checked" if collision is None else bool(G_start[-1] <= 0),
    )

    res = optimize(
        evaluator, start, lower, upper, args.pop, args.gen, args.seed, verbose=True
    )
    if res.X is None:
        raise SystemExit(
            "No candidate kept all limits and avoided all obstacles. Try a larger "
            "--high, or another path (this one may pass too close to an obstacle)."
        )

    X, F, G = np.atleast_2d(res.X), np.atleast_2d(res.F), np.atleast_2d(res.G)
    order = np.argsort(F[:, 0])
    X, F, G = X[order], F[order], G[order]

    picks = pick_solutions(F)

    name = os.path.splitext(os.path.basename(args.trajectory))[0]
    out = args.out or os.path.join(
        RESULTS_DIR,
        f"{datetime.now():%Y%m%d_%H%M%S}_{name}_{args.kind}_seed{args.seed}",
    )
    os.makedirs(out, exist_ok=True)

    kept = "all limits kept" + ("" if collision is None else ", collision-free")
    print(f"\n{len(F)} solutions on the final front ({kept})")
    print(f"{'':14s}{'time[s]':>9s}{'energy[J]':>11s}{'jerk':>10s}   dts [s]")
    rows = [("start", start, F_start)] + [(k, X[i], F[i]) for k, i in picks.items()]
    for label, x, f in rows:
        print(f"{label:14s}{f[0]:9.3f}{f[1]:11.2f}{f[2]:10.3f}   {np.round(x, 3)}")

    # Export the examples as normal trajectory files (for plot / playback).
    for label, i in picks.items():
        export_trajectory(
            os.path.join(out, f"{label}.json"),
            wps,
            X[i],
            degree,
            meta["sample_dt"],
            meta["joint_names"],
            meta.get("start"),
            meta.get("goal"),
            meta.get("source_path_file"),
        )

    with open(os.path.join(out, "pareto.json"), "w") as f:
        json.dump(
            {
                "settings": vars(args),
                "waypoints": wps,
                "degree": degree,
                "start": {"dts": start.tolist(), "F": list(F_start)},
                "dts": X.tolist(),
                "F": F.tolist(),
                "G": G.tolist(),
                "constraint_names": NAMES,
                "picks": picks,
            },
            f,
            indent=2,
        )
    plot_front(
        F,
        F_start,
        picks,
        os.path.join(out, "pareto.png"),
        f"energy: {args.kind}, pop {args.pop}, gen {args.gen}, seed {args.seed}",
    )
    print("\nSaved to", out)
    on_edge = (np.isclose(X, lower, rtol=0.01) | np.isclose(X, upper, rtol=0.01)).any(
        axis=1
    )
    print(f"{on_edge.sum()} of {len(X)} solutions have an interval at --low or --high")
    subprocess.Popen(["xdg-open", os.path.join(out, "pareto.png")])


if __name__ == "__main__":
    main()
