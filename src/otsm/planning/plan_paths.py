"""Plan several different collision-free geometric paths with OMPL.

Role in the pipeline: step 1. Produces the joint waypoints (no timing) that
the later steps keep fixed. OMPL is used directly (no ROS, no MoveIt).

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/planning/plan_paths.py pick --scene stage_a --n 10
    ... --start home                 # start pose from poses.py (default: the
                                     # robot's current pose, read from ROS)
    ... --attempts 10                # 10 tries per path, best parts combined
    ... --jobs 4                     # use 4 CPU cores (default: all);
                                     # jobs // attempts paths at the same time
    ... --seed 42                    # repeatable run (same seed -> same paths)
    ... --margin 0.02                # safety gap to everything [m] (default 0.01)
    ... --no-self-collision          # do not check the robot against itself
    ... --planner RRTstar --time 10  # other OMPL planner / more time per path
    ... --urdf <file>                # default: $URDF

All defaults come from config.py.

Output (read by trajectory/bspline.py and optimization/optimize_batch.py):
    data/paths/<time>_<start>_to_<goal>_batch/path_001.json, path_002.json, ...

  - MoveIt does not need to run. The obstacles come from scenes/scenes.py.
    (ROS is only used to read the robot's current pose, see --start.)
  - "Is this pose free?" is answered by constraints/collision.py
    (robot vs. table, cylinders, back wall, boxes AND robot vs. itself),
    the same checker the optimizer uses.
  - Every run gives new random paths, unless --seed is given: the same seed
    gives the same paths (the seed of every run is printed and saved).
  - The planner keeps a safety gap (--margin, default 1 cm), so the robot
    cannot graze an obstacle between two checked poses.
"""

import argparse
import heapq
import multiprocessing as mp
import os
import queue
import random
import sys
from datetime import datetime

import numpy as np

from otsm import config
from otsm.constraints.collision import add_collision_arguments, make_checker
from otsm.constraints.limits import JOINTS as ARM
from otsm.planning.path_io import PATHS_DIR, save_path
from otsm.planning.poses import POSES
from otsm.scenes.scenes import SCENES, WORKCELL, to_obstacle

GROUP = "fairino5_v6_group"  # MoveIt planning group name (metadata only)


def get_current_joints(joint_names=ARM, timeout_sec=5.0):
    """Read the robot's current joint angles from ROS (/joint_states).

    ROS is imported here, not at the top, so that planning from a named start
    pose works without a ROS installation.

    Args:
        joint_names: Joints to return, in this order.
        timeout_sec: How long to wait for messages [s].

    Returns:
        list of float or None: Angles [rad], or None if not all joints were
        received in time.
    """
    import rclpy
    from sensor_msgs.msg import JointState

    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("joint_state_reader")

    result = {}

    def on_joint_state(msg):
        """Store the latest angle of every joint in the message."""
        for name, position in zip(msg.name, msg.position):
            result[name] = position

    node.create_subscription(JointState, "/joint_states", on_joint_state, 10)

    end_time = node.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
    while node.get_clock().now().nanoseconds < end_time:
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(n in result for n in joint_names):
            break

    node.destroy_node()

    if not all(n in result for n in joint_names):
        print("Did not receive current joint states in time")
        return None
    return [result[n] for n in joint_names]


def resample(path, n=config.RESAMPLE_POINTS):
    """Points spread evenly along a path (distance measured in joint space).

    Args:
        path: Waypoints [rad], shape (k, 6).
        n: Number of output points.

    Returns:
        ndarray (n, 6): Piecewise-linear interpolation at equal arc length.
    """
    points = np.asarray(path, dtype=float)
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    length = np.concatenate(([0.0], np.cumsum(steps)))
    if length[-1] == 0.0:  # all points equal: nothing to spread out
        return np.repeat(points[:1], n, axis=0)
    arc = np.linspace(0.0, length[-1], n)
    return np.column_stack(
        [np.interp(arc, length, points[:, j]) for j in range(points.shape[1])]
    )


def path_difference(a, b):
    """Largest distance between two paths, used to drop near-duplicates.

    Args:
        a, b: Waypoints [rad], shapes (k_a, 6) and (k_b, 6).

    Returns:
        float: Max point-by-point distance [rad] after resampling both paths
        to equal arc length.
    """
    return float(np.linalg.norm(resample(a) - resample(b), axis=1).max())


def path_length(path):
    """Length of a path in joint space.

    Args:
        path: Waypoints [rad], shape (k, 6).

    Returns:
        float: Sum of the Euclidean steps between waypoints [rad].
    """
    points = np.asarray(path, dtype=float)
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def scene_obstacles(scene):
    """Workcell + the boxes of the scene (scenes.py) as obstacle dicts.

    They stay in the table_surface frame; collision.py places them in the
    robot base frame.

    Args:
        scene: Scene name (key of scenes.SCENES).

    Returns:
        list of dict: Obstacles in the path-file format (scenes.to_obstacle).
    """
    return [to_obstacle(obj) for obj in WORKCELL + SCENES[scene]]


def to_array(path):
    """Convert an OMPL path to an array.

    Args:
        path: ompl.geometric.PathGeometric.

    Returns:
        ndarray (k, 6): Joint angles [rad].
    """
    return np.array(
        [[path.getState(i)[j] for j in range(6)] for i in range(path.getStateCount())]
    )


def combine(paths, motion_ok, near=config.COMBINE_NEAR):
    """Hybridize: join several paths into one shorter path.

    All waypoints of all paths become points of one road map. Roads are
      - the pieces of each path (known to be free), and
      - shortcuts to the `near` closest points of every OTHER path,
        if the straight move there is collision-free.
    Then the shortest way from start to goal through this map is taken.

    Args:
        paths: List of arrays (k_i, 6) [rad], all with the same start and goal.
        motion_ok: Function (q_a, q_b) -> bool, True if the straight joint
            motion between the two configurations is collision-free.
        near: Number of nearest points of each other path to try a shortcut to.

    Returns:
        ndarray (m, 6): The shortest combined path.
    """
    points, edges = [], {}  # edges[a] = [(b, distance), ...]

    def add_edge(a, b):
        """Connect points a and b in both directions, weighted by their distance."""
        dist = float(np.linalg.norm(points[a] - points[b]))
        edges.setdefault(a, []).append((b, dist))
        edges.setdefault(b, []).append((a, dist))

    index = []  # index[i] = point numbers of path i
    for path in paths:
        ids = list(range(len(points), len(points) + len(path)))
        points.extend(np.asarray(path, dtype=float))
        index.append(ids)
        for a, b in zip(ids[:-1], ids[1:]):
            add_edge(a, b)
    start, goals = index[0][0], {ids[-1] for ids in index}
    for ids in index[1:]:  # all paths share the start point
        add_edge(start, ids[0])
    points = np.array(points)

    tested = set()
    for i, ids in enumerate(index):
        for u in ids:
            for k, other in enumerate(index):
                if k == i:
                    continue
                dist = np.linalg.norm(points[other] - points[u], axis=1)
                for v in np.array(other)[np.argsort(dist)[:near]]:
                    key = (min(u, v), max(u, v))
                    if key in tested:
                        continue
                    tested.add(key)
                    if motion_ok(points[u], points[v]):
                        add_edge(u, int(v))

    # Shortest way (Dijkstra).
    cost_to, previous, heap = {start: 0.0}, {}, [(0.0, start)]
    while heap:
        cost, u = heapq.heappop(heap)
        if u in goals:
            way = [u]
            while way[-1] != start:
                way.append(previous[way[-1]])
            return points[way[::-1]]
        if cost > cost_to.get(u, np.inf):
            continue  # outdated heap entry
        for v, dist in edges.get(u, []):
            if cost + dist < cost_to.get(v, np.inf):
                cost_to[v], previous[v] = cost + dist, u
                heapq.heappush(heap, (cost + dist, v))
    return points[index[0]]  # cannot happen: path 0 itself connects start and goal


class Planner:
    """Everything OMPL needs for one robot + scene.

    Each worker process builds its own (OMPL objects cannot be pickled).
    `ss` (SimpleSetup) and `si` (SpaceInformation) follow OMPL's naming.

    Args:
        cfg: Settings dict built in main() (urdf, scene, collision_step,
            margin, self_collision, planner, range, time, no_simplify,
            simplify_rounds, combine_near).
        seed: Seed for OMPL's random number generator.
    """

    def __init__(self, cfg, seed):
        # The seed must be set before OMPL draws its first random number.
        from ompl import base as ob
        from ompl import geometric as og
        from ompl import util as ou

        ou.RNG.setSeed(int(seed))
        ou.setLogLevel(ou.LOG_ERROR)
        self.og = og
        self.cfg = cfg
        self.obstacles = scene_obstacles(cfg["scene"])
        self.checker = make_checker(
            cfg["urdf"],
            self.obstacles,
            step=cfg["collision_step"],
            margin=cfg["margin"],
            self_collision=cfg["self_collision"],
        )
        model = self.model = self.checker.model

        self.space = ob.RealVectorStateSpace(6)
        bounds = ob.RealVectorBounds(6)
        for j in range(6):
            bounds.setLow(j, float(model.lowerPositionLimit[j]))
            bounds.setHigh(j, float(model.upperPositionLimit[j]))
        self.space.setBounds(bounds)
        self.ss = og.SimpleSetup(self.space)
        self.ss.setStateValidityChecker(
            lambda state: self.free([state[j] for j in range(6)])
        )
        self.si = self.ss.getSpaceInformation()
        # OMPL checks motions every (fraction * size of the joint space); this
        # fraction makes that spacing `step` rad, the same as collision.g().
        self.si.setStateValidityCheckingResolution(
            cfg["collision_step"] / self.space.getMaximumExtent()
        )
        self.si.setup()  # (SimpleSetup.setup() needs start/goal first)
        self.simplifier = og.PathSimplifier(self.si)
        self.planner_cls = getattr(og, cfg["planner"])

    def free(self, q):
        """True if joint configuration q [rad], shape (6,), is collision-free."""
        return not self.checker.hits(np.asarray(q, dtype=float), first=True)

    def state(self, q):
        """Convert joint angles q [rad], shape (6,), to an OMPL state."""
        ompl_state = self.space.allocState()
        for j in range(6):
            ompl_state[j] = float(q[j])
        return ompl_state

    def motion_ok(self, a, b):
        """True if the straight joint motion a -> b ([rad], (6,)) is collision-free."""
        return self.si.checkMotion(self.state(a), self.state(b))

    def shorten(self, path_points):
        """Cut corners and drop detours while staying collision-free.

        Uses OMPL's strongest simplification, cfg["simplify_rounds"] rounds.

        Args:
            path_points: Waypoints [rad], shape (k, 6).

        Returns:
            ndarray (m, 6): Simplified waypoints (unchanged if --no-simplify).
        """
        if self.cfg["no_simplify"]:
            return np.asarray(path_points)
        path = self.og.PathGeometric(self.si)
        for q in path_points:
            path.append(self.state(q))
        for _ in range(self.cfg["simplify_rounds"]):
            self.simplifier.simplifyMax(path)
        return to_array(path)

    def plan_once(self, start, goal):
        """One planner run from start to goal.

        Args:
            start, goal: Joint angles [rad], shape (6,).

        Returns:
            ndarray (k, 6) or None: The shortened path, or None if no exact
            solution was found within cfg["time"] seconds.
        """
        self.ss.clear()
        self.ss.setStartAndGoalStates(self.state(start), self.state(goal))
        planner = self.planner_cls(self.si)
        if self.cfg["range"] > 0 and hasattr(planner, "setRange"):
            planner.setRange(self.cfg["range"])  # else OMPL's choice
        self.ss.setPlanner(planner)
        solved = self.ss.solve(self.cfg["time"])
        if not (solved and self.ss.haveExactSolutionPath()):
            return None
        return self.shorten(to_array(self.ss.getSolutionPath()))


def read_current_pose():
    """The robot's joint angles right now, from ROS (/joint_states).

    Returns:
        ndarray (6,): Joint angles [rad]. Exits with a message if ROS is not
        available or no joint states arrive.
    """
    print("Reading current joint state...")
    try:
        q = get_current_joints(ARM)
    except ImportError:
        sys.exit("ROS is not available here. Give a start pose, e.g. --start home")
    if q is None:
        sys.exit(
            "Could not read /joint_states. Is ./run.sh rviz (or gazebo) running? Or use --start home"
        )
    return np.array(q, dtype=float)


def one_try(job):
    """One planner try with its own seed (runs in a fresh worker process).

    Args:
        job: Tuple (cfg, seed, start, goal).

    Returns:
        ndarray (k, 6) or None: See Planner.plan_once.
    """
    cfg, seed, start, goal = job
    return Planner(cfg, seed).plan_once(start, goal)


def combine_tries(job):
    """Join the tries of one round into one path (runs in a fresh worker process).

    Args:
        job: Tuple (cfg, seed, found) with found = the paths of the tries.

    Returns:
        ndarray (m, 6): The combined path (see combine), shortened again.
    """
    cfg, seed, found = job
    planner = Planner(cfg, seed)
    return planner.shorten(combine(found, planner.motion_ok, cfg["combine_near"]))


def main(argv=None):
    """Command-line entry point (see the module docstring).

    Returns:
        int: Exit code, 0 if at least one path was saved.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("goal", help="name from poses.py")
    parser.add_argument(
        "--scene", required=True, help="name from scenes.py: " + ", ".join(SCENES)
    )
    parser.add_argument(
        "--start",
        default=None,
        help="name from poses.py (default: current pose of the robot, needs ROS)",
    )
    parser.add_argument(
        "--n",
        type=int,
        default=config.N_PATHS,
        help="number of different paths wanted",
    )
    parser.add_argument(
        "--tries",
        type=int,
        default=None,
        help=f"max planning rounds before giving up "
        f"(default {config.TRIES_PER_PATH} * n)",
    )
    parser.add_argument(
        "--time",
        type=float,
        default=config.PLAN_TIME,
        help="planning time per try [s]",
    )
    parser.add_argument(
        "--min-diff",
        type=float,
        default=config.MIN_PATH_DIFF,
        help="paths closer than this [rad] count as the same",
    )
    parser.add_argument(
        "--attempts",
        type=int,
        default=config.ATTEMPTS,
        help="tries per path; their best parts are combined (hybridize)",
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=os.cpu_count(),
        help="tries running at the same time (CPU cores)",
    )
    parser.add_argument(
        "--planner",
        default=config.PLANNER,
        help="OMPL planner, e.g. RRTConnect, RRTstar, PRM",
    )
    parser.add_argument(
        "--range",
        type=float,
        default=config.PLANNER_RANGE,
        help="longest step [rad] of RRT-type planners (0 = OMPL's choice)",
    )
    add_collision_arguments(parser)
    parser.add_argument(
        "--no-simplify", action="store_true", help="keep the raw planner path"
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="random seed; the same seed gives the same paths "
        "(default: a new one each run)",
    )
    parser.add_argument(
        "--urdf", default=os.environ.get("URDF"), help="robot model (default: $URDF)"
    )
    args = parser.parse_args(argv)

    if not args.urdf:
        sys.exit(
            "No URDF: set $URDF or give --urdf "
            "(use the full model src/ros/fr5_full.urdf)."
        )
    for name in [args.goal] + ([args.start] if args.start else []):
        if name not in POSES:
            sys.exit(f"Unknown pose: {name} - available: {', '.join(POSES)}")
    if args.scene not in SCENES:
        sys.exit(f"Unknown scene: {args.scene} - available: {', '.join(SCENES)}")
    from ompl import geometric as og

    if not hasattr(og, args.planner):
        sys.exit(f"Unknown OMPL planner: {args.planner}")
    if args.range < 0:
        sys.exit("--range must be >= 0 (0 = OMPL's choice)")
    if args.range > 0 and not hasattr(getattr(og, args.planner), "setRange"):
        print(f"Note: {args.planner} has no step length; --range is ignored.")

    # Without --seed: new random paths every run. The seed is printed and saved in
    # every path file, so any run can be repeated with --seed.
    seed = (
        args.seed
        if args.seed is not None
        else random.SystemRandom().randint(1, 2**31 - 1)
    )
    cfg = dict(
        urdf=os.path.abspath(args.urdf),
        scene=args.scene,
        collision_step=args.collision_step,
        margin=args.margin,
        self_collision=not args.no_self_collision,
        planner=args.planner,
        range=args.range,
        time=args.time,
        no_simplify=args.no_simplify,
        simplify_rounds=config.SIMPLIFY_ROUNDS,
        combine_near=config.COMBINE_NEAR,
    )
    try:
        main_planner = Planner(cfg, seed)  # for the start/goal checks
    except FileNotFoundError as error:
        sys.exit(str(error))
    if main_planner.model.nq != 6:
        sys.exit(f"Expected 6 joints in the URDF, found {main_planner.model.nq}")

    if args.start:
        start, start_name = np.array(POSES[args.start]), args.start
    else:
        start, start_name = read_current_pose(), "current"
    goal = np.array(POSES[args.goal])
    model = main_planner.model
    for name, q in ((start_name, start), (args.goal, goal)):
        hit = main_planner.checker.hits(q)
        if hit:
            sys.exit(
                f"Pose '{name}' is in collision (or closer than --margin): "
                f"{sorted(hit)}"
            )
        if np.any(q < model.lowerPositionLimit) or np.any(q > model.upperPositionLimit):
            sys.exit(f"Pose '{name}' is outside the joint limits")

    tries = args.tries or config.TRIES_PER_PATH * args.n
    # Everything that decides the result, stored in every path file.
    run_settings = dict(
        cfg,
        scene=args.scene,
        start=start_name,
        goal=args.goal,
        n=args.n,
        tries=tries,
        attempts=args.attempts,
        min_diff=args.min_diff,
        max_failed_rounds=config.MAX_FAILED_ROUNDS,
        resample_points=config.RESAMPLE_POINTS,
    )
    folder = os.path.join(
        PATHS_DIR, f"{datetime.now():%Y%m%d_%H%M%S}_{start_name}_to_{args.goal}_batch"
    )
    obstacles = main_planner.obstacles
    # One round = the tries for one path. Several rounds run at the same time,
    # as many as fit on the cores (but never more than paths are still missing).
    parallel = max(1, args.jobs // args.attempts)
    print(
        f"scene {args.scene}: {[o['id'] for o in obstacles]}, planner {args.planner}, "
        f"{args.attempts} attempt(s) per path, up to {parallel} path(s) at once "
        f"on {args.jobs} core(s), "
        f"start '{start_name}' {np.round(np.degrees(start), 1).tolist()} deg, "
        f"seed {seed}"
    )

    # Every task runs in a new process (spawn), so each one starts OMPL's
    # random numbers fresh with its own seed.
    pool = mp.get_context("spawn").Pool(args.jobs, maxtasksperchild=1)
    done = queue.Queue()  # (round, kind, result), filled as the workers finish

    def submit(fn, job, round_no, kind):
        """Start fn(job) in the pool; the result arrives in `done`."""
        pool.apply_async(
            fn,
            (job,),
            callback=lambda res: done.put((round_no, kind, res)),
            error_callback=lambda e: done.put((round_no, "error", e)),
        )

    def round_seeds(round_no):
        """Seeds of one round: one per try, plus one for the combine step.

        They depend only on the run's seed and the round number, not on which
        process finishes first, so a run is repeatable.
        """
        rng = np.random.default_rng([seed, round_no])
        return [int(v) for v in rng.integers(1, 2**31 - 1, size=args.attempts + 1)]

    kept, failed, duplicates = [], 0, 0

    def add_path(found, waypoints):
        """Save the path of a finished round, unless it duplicates an earlier one."""
        nonlocal duplicates
        waypoints = [[float(v) for v in q] for q in waypoints]
        # Store the requested start and goal values exactly.
        waypoints[0], waypoints[-1] = start.tolist(), goal.tolist()
        diff = min(
            (path_difference(waypoints, earlier) for earlier in kept), default=None
        )
        if diff is not None and diff < args.min_diff:
            duplicates += 1
            return
        save_path(
            waypoints,
            start.tolist(),
            goal.tolist(),
            args.goal,
            ARM,
            pipeline="ompl_python",
            planner_id=args.planner,
            group=GROUP,
            start_name=start_name,
            obstacles=obstacles,
            folder=folder,
            filename=f"path_{len(kept) + 1:03d}.json",
            note=f"batch path {len(kept) + 1}, scene {args.scene}, "
            f"attempts {args.attempts}, margin {args.margin} m, seed {seed}",
            seed=seed,
            settings=run_settings,
        )
        kept.append(waypoints)
        nearest = "-" if diff is None else f"{diff:.2f} rad"
        best_try = min(path_length(path) for path in found)
        print(
            f"path {len(kept):3d}: {len(waypoints):3d} waypoints, "
            f"length {path_length(waypoints):5.2f} rad "
            f"(best single try {best_try:5.2f}, "
            f"{len(found)}/{args.attempts} tries found one), "
            f"difference to nearest earlier path: {nearest}"
        )

    rounds = {}  # running rounds: number -> results of its tries so far
    # Finished rounds waiting for their turn: number -> (found, waypoints) or None.
    finished = {}
    started = next_round = 0
    try:
        while True:
            # Start rounds while cores are free and paths are still missing.
            while started < tries and started - next_round < min(
                parallel, args.n - len(kept)
            ):
                for try_seed in round_seeds(started)[:-1]:
                    submit(one_try, (cfg, try_seed, start, goal), started, "try")
                rounds[started] = []
                started += 1
            if len(kept) >= args.n or next_round == started:
                break

            # Wait for the next result.
            round_no, kind, res = done.get()
            if kind == "error":
                raise res
            if kind == "try":
                rounds[round_no].append(res)
                if len(rounds[round_no]) < args.attempts:
                    continue  # other tries of this round still running
                found = [path for path in rounds.pop(round_no) if path is not None]
                if len(found) > 1:  # hybridize: join the best parts of all tries
                    rounds[round_no] = found
                    job = (cfg, round_seeds(round_no)[-1], found)
                    submit(combine_tries, job, round_no, "combined")
                    continue
                finished[round_no] = (found, found[0]) if found else None
            else:  # "combined"
                finished[round_no] = (rounds.pop(round_no), res)

            # Use finished rounds in order (0, 1, 2, ...), so the same seed gives
            # the same paths in the same order however fast each process was.
            while next_round in finished and len(kept) < args.n:
                outcome = finished.pop(next_round)
                next_round += 1
                if outcome is None:
                    failed += 1
                    if failed >= config.MAX_FAILED_ROUNDS and not kept:
                        sys.exit(
                            f"Planning failed {failed} times before finding any "
                            "path. Is the goal reachable in this scene?"
                        )
                    continue
                add_path(*outcome)
    finally:
        pool.terminate()  # stop tries still running once enough paths are saved

    print(
        f"\n{len(kept)} paths saved, {failed} planning rounds failed, "
        f"{duplicates} dropped as duplicates"
    )
    if kept:
        print("Folder:", folder)
    return 0 if kept else 1


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code)  # skip the binding library's noisy leak report at shutdown
