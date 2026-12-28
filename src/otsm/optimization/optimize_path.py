"""Optimize the segment durations of one path with NSGA-II (pymoo).

Role in the pipeline: step 3 for a single path (optimize_batch.py does the
same for a whole batch). The geometric path is fixed; NSGA-II searches the
segment durations dts that trade off f1 time, f2 energy and f3 jerk, subject
to the joint limits and the collision constraint (evaluation/evaluate.py).
The result is a Pareto front, from which four example solutions are picked
and exported as trajectories.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/optimization/optimize_path.py $URDF $LIMITS <trajectory>.json
    ... --pop 20 --gen 20            # small test run
    ... --kind positive --seed 2     # other energy variant / random start
    ... --path <path>.json           # where the obstacles are read from (see below)
    ... --no-collision               # skip the collision check
    ... --margin 0.02                # collision safety gap [m] (default as planner)
    ... --sbx-eta 20 --pm-eta 15     # NSGA-II operators (see --help)

All defaults come from config.py.

The starting timing is the one in the trajectory file. Each interval may vary
between --low and --high times its starting value.

Collision check: the obstacles are taken from the planned path file
(data/paths/<batch>/path_XXX.json). For a trajectory in
data/trajectories/<batch>/ it is found automatically; otherwise give it with
--path.

Output: data/results/<time>_<trajectory>_<kind>_seed<seed>/ with pareto.json,
pareto.png and one trajectory file per pick.
"""

import argparse
import json
import os
import subprocess
from datetime import datetime

import matplotlib

matplotlib.use("Agg")  # file output only; must be set before pyplot is imported
import matplotlib.pyplot as plt
import numpy as np
from pymoo.algorithms.moo.nsga2 import NSGA2
from pymoo.core.problem import ElementwiseProblem
from pymoo.operators.crossover.sbx import SBX
from pymoo.operators.mutation.pm import PM
from pymoo.core.termination import Termination
from pymoo.indicators.hv import HV
from pymoo.optimize import minimize
from pymoo.termination.collection import TerminationCollection
from pymoo.termination.max_gen import MaximumGenerationTermination

from otsm import config
from otsm.constraints.collision import add_collision_arguments, make_checker
from otsm.constraints.limits import load_limits
from otsm.evaluation.evaluate import NAMES, Evaluator
from otsm.objectives.f2_energy import Robot
from otsm.planning.path_io import PATHS_DIR, RESULTS_DIR, load_path, run_metadata
from otsm.scenes.scenes import WORKCELL_NAMES
from otsm.trajectory.bspline import export_trajectory, load_trajectory


class TimingProblem(ElementwiseProblem):
    """pymoo problem wrapper around an Evaluator.

    3 objectives, 25 inequality constraints (g <= 0), one variable per segment
    duration.

    Args:
        evaluator: Evaluator for the path.
        lower, upper: Variable bounds [s], shape (n_var,).
    """

    def __init__(self, evaluator, lower, upper):
        super().__init__(
            n_var=evaluator.n_var, n_obj=3, n_ieq_constr=len(NAMES), xl=lower, xu=upper
        )
        self.evaluator = evaluator

    def _evaluate(self, x, out, *args, **kwargs):
        out["F"], out["G"] = self.evaluator(x)


def find_path_file(trajectory, meta):
    """The OMPL path file a B-spline trajectory was made from (it has the obstacles).

    Args:
        trajectory: Trajectory .json path, expected in data/trajectories/<batch>/.
        meta: The trajectory's metadata (load_trajectory()["meta"]).

    Returns:
        str or None: data/paths/<batch>/<source file>, if it exists.
    """
    source = meta.get("source_path_file")
    if not source:
        return None
    batch = os.path.basename(os.path.dirname(os.path.abspath(trajectory)))
    guess = os.path.join(PATHS_DIR, batch, os.path.basename(source))
    return guess if os.path.isfile(guess) else None


def add_optimizer_arguments(parser):
    """Add the options shared by optimize_path.py and optimize_batch.py.

    All defaults come from config.py.

    Args:
        parser: argparse.ArgumentParser.
    """
    parser.add_argument(
        "--kind", default=config.ENERGY_KIND, choices=config.ENERGY_KINDS
    )
    parser.add_argument(
        "--mu", type=float, default=config.MOTOR_EFFICIENCY, help="motor efficiency"
    )
    parser.add_argument(
        "--pop", type=int, default=config.POP_SIZE, help="candidates per generation"
    )
    parser.add_argument(
        "--gen", type=int, default=config.N_GEN, help="number of generations"
    )
    parser.add_argument("--seed", type=int, default=config.SEED)
    parser.add_argument(
        "--stop",
        default=config.STOP_RULE,
        choices=config.STOP_RULES,
        help="stopping rule: always --gen generations, or stop when converged",
    )
    parser.add_argument(
        "--stop-tol",
        type=float,
        default=config.STOP_TOL,
        help="'converged': smallest relative hypervolume gain over --stop-period "
        "generations that counts as progress",
    )
    parser.add_argument(
        "--stop-period",
        type=int,
        default=config.STOP_PERIOD,
        help="'converged': window length [generations]",
    )
    parser.add_argument(
        "--low", type=float, default=config.LOW, help="min = low * start dts"
    )
    parser.add_argument(
        "--high", type=float, default=config.HIGH, help="max = high * start dts"
    )
    parser.add_argument(
        "--dt", type=float, default=config.SAMPLE_DT, help="sampling step [s]"
    )
    operators = parser.add_argument_group("NSGA-II operators")
    for option, value, text in (
        ("--sbx-prob", config.SBX_PROB, "crossover probability per mating"),
        ("--sbx-eta", config.SBX_ETA, "crossover distribution index"),
        ("--sbx-prob-var", config.SBX_PROB_VAR, "probability a variable is crossed"),
        ("--sbx-prob-exch", config.SBX_PROB_EXCH, "probability of exchange"),
        ("--sbx-prob-bin", config.SBX_PROB_BIN, "probability of binomial exchange"),
        ("--pm-prob", config.PM_PROB, "mutation probability per individual"),
        ("--pm-eta", config.PM_ETA, "mutation distribution index"),
        ("--pm-prob-var", config.PM_PROB_VAR, "mutation probability per variable"),
    ):
        operators.add_argument(option, type=float, default=value, help=text)
    operators.add_argument(
        "--keep-duplicates",
        action="store_true",
        default=not config.ELIMINATE_DUPLICATES,
        help="do not drop duplicate candidates",
    )
    add_collision_arguments(parser)
    parser.add_argument(
        "--no-collision", action="store_true", help="skip the collision check"
    )
    parser.add_argument("--out", default=None, help="output folder")
    parser.add_argument(
        "--no-show", action="store_true", help="do not open the Pareto plot when done"
    )


def operator_settings(settings):
    """The NSGA-II operator settings from the command-line options.

    Args:
        settings: Dict of the options (vars(args)), see add_optimizer_arguments.

    Returns:
        dict: Keyword arguments for optimize(): sbx, pm (dicts of operator
        parameters) and eliminate_duplicates.
    """
    return {
        "sbx": {
            "prob": settings["sbx_prob"],
            "eta": settings["sbx_eta"],
            "prob_var": settings["sbx_prob_var"],
            "prob_exch": settings["sbx_prob_exch"],
            "prob_bin": settings["sbx_prob_bin"],
        },
        "pm": {
            "prob": settings["pm_prob"],
            "eta": settings["pm_eta"],
            "prob_var": settings["pm_prob_var"],
        },
        "eliminate_duplicates": not settings["keep_duplicates"],
        "stop": {
            "rule": settings["stop"],
            "tol": settings["stop_tol"],
            "period": settings["stop_period"],
        },
    }


def collision_checker(urdf, obstacles, settings):
    """CollisionChecker with the collision options of the command line.

    Args:
        urdf: Robot URDF.
        obstacles: Obstacle dicts as saved in path files.
        settings: Dict with collision_step, margin, no_self_collision.

    Returns:
        CollisionChecker (same settings as the planner by default).
    """
    return make_checker(
        urdf,
        obstacles,
        step=settings["collision_step"],
        margin=settings["margin"],
        self_collision=not settings["no_self_collision"],
    )


def make_collision_checker(urdf, path_file, settings):
    """CollisionChecker with the obstacles saved in a path file.

    Args:
        urdf: Robot URDF.
        path_file: Path .json file with an "obstacles" list.
        settings: Dict with the collision options (see collision_checker).

    Returns:
        CollisionChecker. Exits with a message if the path file has no
        obstacle list.
    """
    obstacles = load_path(path_file).get("obstacles")
    if obstacles is None:
        raise SystemExit(
            f"{path_file} has no obstacle list. "
            "Plan again with plan_paths.py or use --no-collision."
        )
    checker = collision_checker(urdf, obstacles, settings)
    boxes = [n for n in checker.obstacle_names if n not in WORKCELL_NAMES]
    print(f"collision check: workcell + {boxes or 'no boxes'} from {path_file}")
    return checker


def initial_population(start, lower, upper, size, seed):
    """Initial NSGA-II population.

    Args:
        start: Starting timing dts [s], shape (n,).
        lower, upper: Variable bounds [s], shape (n,).
        size: Population size.
        seed: Random seed.

    Returns:
        ndarray (size, n): Uniform random timings; row 0 is `start` (clipped to
        the bounds), so the known feasible timing is in the population.
    """
    rng = np.random.default_rng(seed)
    X = rng.uniform(lower, upper, size=(size, len(start)))
    X[0] = np.clip(start, lower, upper)
    return X


def optimize(
    evaluator,
    start,
    lower,
    upper,
    pop,
    gen,
    seed,
    sbx=None,
    pm=None,
    eliminate_duplicates=config.ELIMINATE_DUPLICATES,
    stop=None,
    verbose=False,
    callback=None,
):
    """Run NSGA-II on the time intervals.

    Args:
        evaluator: Evaluator for the path.
        start: Starting timing [s], put into the initial population.
        lower, upper: Variable bounds [s].
        pop: Population size.
        gen: Number of generations.
        seed: Random seed (initial population and NSGA-II).
        sbx: Simulated binary crossover parameters (prob, eta, prob_var,
            prob_exch, prob_bin); None = the config.py defaults (SBX_*).
        pm: Polynomial mutation parameters (prob, eta, prob_var); None = the
            config.py defaults (PM_*).
        eliminate_duplicates: Drop duplicate candidates in each generation.
        stop: Stopping rule, dict(rule, tol, period); None = the config.py
            defaults (STOP_*). See termination().
        verbose: Print pymoo's progress table.
        callback: Called with the pymoo algorithm after every generation
            (e.g. to record the front over time, tuning/optimizer_study.py);
            None = nothing.

    Returns:
        pymoo Result: res.X (dts), res.F (objectives) and res.G (constraints)
        of the final non-dominated feasible solutions; res.X is None if no
        feasible solution was found.
    """
    if sbx is None:
        sbx = dict(
            prob=config.SBX_PROB,
            eta=config.SBX_ETA,
            prob_var=config.SBX_PROB_VAR,
            prob_exch=config.SBX_PROB_EXCH,
            prob_bin=config.SBX_PROB_BIN,
        )
    if pm is None:
        pm = dict(prob=config.PM_PROB, eta=config.PM_ETA, prob_var=config.PM_PROB_VAR)
    algorithm = NSGA2(
        pop_size=pop,
        sampling=initial_population(start, lower, upper, pop, seed),
        crossover=SBX(**sbx),
        mutation=PM(**pm),
        eliminate_duplicates=eliminate_duplicates,
    )
    if stop is None:
        stop = dict(rule=config.STOP_RULE, tol=config.STOP_TOL, period=config.STOP_PERIOD)
    return minimize(
        TimingProblem(evaluator, lower, upper),
        algorithm,
        termination(gen, **stop),
        seed=seed,
        verbose=verbose,
        callback=callback,
    )


class HypervolumeStagnation(Termination):
    """Stop when the front's hypervolume has stopped growing.

    Every generation, the current feasible front is compared with the front
    of `period` generations earlier: both are scaled together to 0 ... 1 per
    objective (ideal to nadir of the two), and their hypervolumes are computed
    with the reference point 1.1. The run stops when the gain is at most
    `tol` x the current hypervolume. Comparing over a window (not generation
    to generation) and scaling both fronts together makes the test robust
    against the front's points being reshuffled along the front, which
    changes its extremes from one generation to the next without real
    progress. Never stops before a feasible solution exists.

    Args:
        tol: Smallest relative hypervolume gain over `period` generations
            that counts as progress (0.005 = 0.5 %).
        period: Window length [generations].
    """

    def __init__(self, tol, period):
        super().__init__()
        self.tol, self.period = tol, period
        self.fronts = []  # feasible fronts of the last period + 1 generations

    def _update(self, algorithm):
        opt = algorithm.opt
        front = opt.get("F")[opt.get("feas")]
        self.fronts = (self.fronts + [front])[-(self.period + 1):]
        old = self.fronts[0]
        if len(self.fronts) <= self.period or len(old) == 0 or len(front) == 0:
            return 0.0
        both = np.vstack((old, front))
        ideal = both.min(axis=0)
        span = np.where(both.max(axis=0) > ideal, both.max(axis=0) - ideal, 1.0)
        indicator = HV(ref_point=np.full(both.shape[1], 1.1))
        hv_old = indicator.do((old - ideal) / span)
        hv_now = indicator.do((front - ideal) / span)
        return 1.0 if hv_now - hv_old <= self.tol * hv_now else 0.0


def termination(gen, rule, tol, period):
    """When NSGA-II stops.

    "generations": after exactly `gen` generations.
    "converged": also earlier, as soon as the hypervolume of the front has
    grown by at most `tol` (relative) over the last `period` generations
    (see HypervolumeStagnation).

    Args:
        gen: Number of generations (the maximum for "converged").
        rule: "generations" or "converged".
        tol: Smallest relative hypervolume gain that counts as progress.
        period: Window length [generations].

    Returns:
        pymoo Termination.
    """
    max_gen = MaximumGenerationTermination(gen)
    if rule == "generations":
        return max_gen
    if rule != "converged":
        raise ValueError(f"unknown stopping rule: {rule}")
    return TerminationCollection(max_gen, HypervolumeStagnation(tol, period))


def generations_run(res):
    """Number of generations NSGA-II actually ran (pymoo's counter is one ahead)."""
    return int(res.algorithm.n_gen) - 1


def pick_solutions(F, weights=config.COMPROMISE_WEIGHTS):
    """Pick four example solutions from a front.

    The best in each objective, and the one closest to the ideal point (all
    objectives scaled to 0..1, then multiplied by `weights`).

    Args:
        F: Objective values, shape (m, 3).
        weights: Weights of (time, energy, jerk) for the compromise pick.

    Returns:
        dict: {"fastest", "lowest_energy", "lowest_jerk", "compromise": row index in F}.
    """
    F = np.asarray(F)
    # Range of each objective; 1 where all values are equal (avoids 0/0).
    span = np.where(np.ptp(F, axis=0) > 0, np.ptp(F, axis=0), 1.0)
    return {
        "fastest": int(np.argmin(F[:, 0])),
        "lowest_energy": int(np.argmin(F[:, 1])),
        "lowest_jerk": int(np.argmin(F[:, 2])),
        "compromise": int(
            np.argmin(
                np.linalg.norm((F - F.min(axis=0)) / span * np.asarray(weights), axis=1)
            )
        ),
    }


LABELS = ["time [s]", "energy [J]", "jerk [rad^2/s^5]"]  # axis labels for F

# Pick name -> (marker symbol, color, marker size).
STYLES = {
    "fastest": ("s", "#ff7f0e", 220),  # hollow square, so the start stays visible
    "lowest_energy": ("^", "#2ca02c", 130),  # triangle
    "lowest_jerk": ("D", "#9467bd", 100),  # diamond
    "compromise": ("X", "black", 130),  # cross
}


def draw_picks(ax, F, picks, a, b, scale=1.0, zorder=3, label=False):
    """Mark the picked solutions in one 2-D projection of the front.

    Args:
        ax: Matplotlib axes.
        F: Objective values (rows indexed by `picks`).
        picks: Dict from pick_solutions().
        a, b: Objective indices on the x and y axis.
        scale: Marker size factor.
        zorder: Drawing order.
        label: Add legend entries.
    """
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
    """Save the Pareto front of one path as a figure.

    Three 2-D projections (time-energy, time-jerk, energy-jerk) with the
    starting timing and the picks.

    Args:
        F: Objective values of the front, shape (m, 3).
        F_start: Objective values of the starting timing, (3,).
        picks: Dict from pick_solutions().
        file: Output image path.
        title: Figure title.
    """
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
            ax.set_yscale("log")  # jerk spans orders of magnitude
        ax.grid(True, alpha=0.3)
    handles, names = axes[0].get_legend_handles_labels()
    fig.legend(handles, names, loc="lower center", ncol=len(names))
    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(file, dpi=150)


def main():
    """Command-line entry point (see the module docstring)."""
    parser = argparse.ArgumentParser()
    parser.add_argument("urdf")
    parser.add_argument("limits")
    parser.add_argument("trajectory")
    parser.add_argument(
        "--path", default=None, help="OMPL path file with the obstacles"
    )
    add_optimizer_arguments(parser)
    args = parser.parse_args()
    # Everything that decides the result (not: whether the plot is opened).
    settings = {name: value for name, value in vars(args).items() if name != "no_show"}

    meta = load_trajectory(args.trajectory)["meta"]
    waypoints, degree = meta["waypoints"], meta["degree"]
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
                "Give it with --path data/paths/<batch>/path_XXX.json, "
                "or use --no-collision."
            )
        collision = make_collision_checker(args.urdf, path_file, settings)
    evaluator = Evaluator(
        robot,
        load_limits(robot, args.limits),
        waypoints,
        degree,
        args.kind,
        args.mu,
        dt=args.dt,
        collision=collision,
    )
    F_start, G_start = evaluator(start)
    print(
        "start dts:",
        start,
        "limits kept:",
        bool((G_start[:-1] <= 0).all()),  # G[-1] is the collision value
        "collision-free:",
        "not checked" if collision is None else bool(G_start[-1] <= 0),
    )

    res = optimize(
        evaluator,
        start,
        lower,
        upper,
        args.pop,
        args.gen,
        args.seed,
        **operator_settings(settings),
        verbose=True,
    )
    generations = generations_run(res)
    print(
        f"{generations} generations ({args.stop}), "
        f"{res.algorithm.evaluator.n_eval} evaluations"
    )
    if res.X is None:
        raise SystemExit(
            "No candidate kept all limits and avoided all obstacles. Try a larger "
            "--high, or another path (this one may pass too close to an obstacle)."
        )

    # pymoo returns 1-D arrays when the front has a single solution.
    X, F, G = np.atleast_2d(res.X), np.atleast_2d(res.F), np.atleast_2d(res.G)
    order = np.argsort(F[:, 0])  # sort the front by time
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
    rows = [("start", start, F_start)] + [
        (name, X[i], F[i]) for name, i in picks.items()
    ]
    for label, x, objectives in rows:
        print(
            f"{label:14s}{objectives[0]:9.3f}{objectives[1]:11.2f}"
            f"{objectives[2]:10.3f}   {np.round(x, 3)}"
        )

    # Export the examples as normal trajectory files (for plot / playback).
    for label, i in picks.items():
        export_trajectory(
            os.path.join(out, f"{label}.json"),
            waypoints,
            X[i],
            degree,
            args.dt,
            meta["joint_names"],
            meta.get("start"),
            meta.get("goal"),
            meta.get("source_path_file"),
        )

    with open(os.path.join(out, "pareto.json"), "w") as f:
        json.dump(
            {
                "settings": settings,
                **run_metadata(),
                "waypoints": waypoints,
                "degree": degree,
                "start": {"dts": start.tolist(), "F": list(F_start)},
                "dts": X.tolist(),
                "F": F.tolist(),
                "G": G.tolist(),
                "constraint_names": NAMES,
                "picks": picks,
                "generations": generations,
                "evaluations": int(res.algorithm.evaluator.n_eval),
            },
            f,
            indent=2,
        )
    plot_front(
        F,
        F_start,
        picks,
        os.path.join(out, "pareto.png"),
        f"energy: {config.ENERGY_MODEL}/{args.kind}, pop {args.pop}, gen {args.gen}, "
        f"seed {args.seed}",
    )
    print("\nSaved to", out)
    # Solutions at a bound suggest the bounds (--low/--high) are too tight.
    tolerance = config.BOUND_TOLERANCE
    on_edge = (
        np.isclose(X, lower, rtol=tolerance) | np.isclose(X, upper, rtol=tolerance)
    ).any(axis=1)
    print(f"{on_edge.sum()} of {len(X)} solutions have an interval at --low or --high")
    if not args.no_show:
        try:
            subprocess.Popen(["xdg-open", os.path.join(out, "pareto.png")])
        except OSError:  # no desktop (e.g. over SSH): the PNG is saved anyway
            pass


if __name__ == "__main__":
    main()
