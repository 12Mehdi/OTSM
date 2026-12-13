"""Plan several different geometric paths with OMPL directly (no ROS, no MoveIt).

Same job and same output files as plan_paths.py, but:
  - MoveIt does not need to run. The obstacles come from scenes.py.
    (ROS is only used to read the robot's current pose, see --start.)
  - "Is this pose free?" is answered by Constraints/collision.py
    (robot vs. table, cylinders, back wall, boxes AND robot vs. itself;
    table, cylinders and wall = WORKCELL in scenes.py),
    the same checker the optimizer uses.
  - Every run gives new random paths.
  - The planner keeps a safety gap (--margin, default 1 cm), so the robot
    cannot graze an obstacle between two checked poses.

Usage:
    python3 src/my_code/OMPL_planning/plan_ompl.py pick --scene stage_a --n 10
    ... --start home                  start pose from goals.py
                                      (default: the robot's current pose, read from ROS)
    ... --attempts 10                 like MoveIt: 10 tries per path, best parts combined
    ... --jobs 4                      tries run in parallel on 4 CPU cores (default: all)
    ... --margin 0.02                 safety gap to everything [m] (default 0.01)
    ... --planner RRTstar --time 10   other OMPL planner / more time per path
    ... --urdf <file>                 default: $URDF

Output (same format as plan_paths.py, so b-splines/run_batch work unchanged):
    OMPL_traj/<time>_<start>_to_<goal>_batch/path_001.json, path_002.json, ...
"""

import argparse
import heapq
import multiprocessing as mp
import os
import random
import sys
from datetime import datetime

import numpy as np

from my_code.Constraints.collision import CollisionChecker, default_srdf
from my_code.OMPL_planning.goals import GOALS
from my_code.OMPL_planning.path_io import PATHS_DIR, save_path
from my_code.scenes.scenes import SCENES, WORKCELL, to_obstacle

ARM = [f"j{i}" for i in range(1, 7)]
GROUP = "fairino5_v6_group"
SCENE_FRAME = "table_surface"  # scenes.py positions are relative to this frame


def get_current_joints(joint_names=ARM, timeout_sec=5.0):
    """Listen to /joint_states once and return the current angles for
    joint_names, in that order. Returns None if no message arrives."""
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("joint_state_reader")

    result = {}

    def cb(msg):
        for n, p in zip(msg.name, msg.position):
            result[n] = p

    node.create_subscription(JointState, "/joint_states", cb, 10)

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


def resample(path, n=50):
    """n points spread evenly along the path (distance measured in joint space)."""
    P = np.asarray(path, dtype=float)
    steps = np.linalg.norm(np.diff(P, axis=0), axis=1)
    length = np.concatenate(([0.0], np.cumsum(steps)))
    if length[-1] == 0.0:
        return np.repeat(P[:1], n, axis=0)
    u = np.linspace(0.0, length[-1], n)
    return np.column_stack([np.interp(u, length, P[:, j]) for j in range(P.shape[1])])


def path_difference(a, b):
    """Largest distance [rad] between two paths, compared point by point."""
    return float(np.linalg.norm(resample(a) - resample(b), axis=1).max())


def path_length(path):
    """Length of the path in joint space [rad]."""
    P = np.asarray(path, dtype=float)
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


def scene_obstacles(checker_model, scene):
    """Workcell + the boxes of the scene (scenes.py) -> obstacle dicts in the robot
    base frame (the same format MoveIt's scene is saved in by plan_paths.py)."""
    import pinocchio as pin

    model = checker_model
    data = model.createData()
    pin.framesForwardKinematics(model, data, pin.neutral(model))
    M = data.oMf[model.getFrameId(SCENE_FRAME)]
    quat = pin.Quaternion(M.rotation)  # objects are not rotated in scenes.py
    out = []
    for obj in WORKCELL + SCENES[scene]:
        o = to_obstacle(obj, frame="base_link")
        pos = M.rotation @ np.array(obj["position"], dtype=float) + M.translation
        o["pose"] = {
            "position": pos.tolist(),
            "orientation_xyzw": [quat.x, quat.y, quat.z, quat.w],
        }
        out.append(o)
    return out


def combine(paths, motion_ok, near=3):
    """MoveIt's "hybridize" idea: join several paths into one shorter path.

    All waypoints of all paths become points of one road map. Roads are
      - the pieces of each path (known to be free), and
      - shortcuts to the `near` closest points of every OTHER path,
        if the straight move there is collision-free.
    Then the shortest way from start to goal through this map is taken.
    paths: list of arrays (k_i x 6), all with the same start and goal.
    """
    pts, edges = [], {}

    def add_edge(a, b):
        d = float(np.linalg.norm(pts[a] - pts[b]))
        edges.setdefault(a, []).append((b, d))
        edges.setdefault(b, []).append((a, d))

    index = []  # index[i] = point numbers of path i
    for P in paths:
        ids = list(range(len(pts), len(pts) + len(P)))
        pts.extend(np.asarray(P, dtype=float))
        index.append(ids)
        for a, b in zip(ids[:-1], ids[1:]):
            add_edge(a, b)
    start, goals = index[0][0], {ids[-1] for ids in index}
    for ids in index[1:]:  # all paths share the start point
        add_edge(start, ids[0])
    pts = np.array(pts)

    tested = set()
    for i, ids in enumerate(index):
        for u in ids:
            for k, other in enumerate(index):
                if k == i:
                    continue
                d = np.linalg.norm(pts[other] - pts[u], axis=1)
                for v in np.array(other)[np.argsort(d)[:near]]:
                    key = (min(u, v), max(u, v))
                    if key in tested:
                        continue
                    tested.add(key)
                    if motion_ok(pts[u], pts[v]):
                        add_edge(u, int(v))

    # shortest way (Dijkstra)
    best, came, todo = {start: 0.0}, {}, [(0.0, start)]
    while todo:
        cost, u = heapq.heappop(todo)
        if u in goals:
            way = [u]
            while way[-1] != start:
                way.append(came[way[-1]])
            return pts[way[::-1]]
        if cost > best.get(u, np.inf):
            continue
        for v, d in edges.get(u, []):
            if cost + d < best.get(v, np.inf):
                best[v], came[v] = cost + d, u
                heapq.heappush(todo, (cost + d, v))
    return pts[index[0]]  # cannot happen: path 0 itself connects start and goal


class Planner:
    """Everything OMPL needs for one robot + scene. Each worker process builds its own."""

    def __init__(self, cfg, seed):
        # the seed must be set before OMPL draws its first random number
        from ompl import base as ob
        from ompl import geometric as og
        from ompl import util as ou

        ou.RNG.setSeed(int(seed))
        ou.setLogLevel(ou.LOG_ERROR)
        self.og = og
        self.cfg = cfg
        probe = CollisionChecker(cfg["urdf"])  # only to read the table_surface frame
        self.obstacles = scene_obstacles(probe.model, cfg["scene"])
        self.checker = CollisionChecker(
            cfg["urdf"],
            self.obstacles,
            step=cfg["step"],
            margin=cfg["margin"],
            srdf=cfg["srdf"],
        )
        model = self.model = self.checker.model

        self.space = ob.RealVectorStateSpace(6)
        self.bounds = ob.RealVectorBounds(6)
        for j in range(6):
            self.bounds.setLow(j, float(model.lowerPositionLimit[j]))
            self.bounds.setHigh(j, float(model.upperPositionLimit[j]))
        self.space.setBounds(self.bounds)
        self.ss = og.SimpleSetup(self.space)
        self.ss.setStateValidityChecker(lambda s: self.free([s[j] for j in range(6)]))
        self.si = self.ss.getSpaceInformation()
        # OMPL checks motions every (fraction * size of the joint space)
        self.si.setStateValidityCheckingResolution(
            cfg["step"] / self.space.getMaximumExtent()
        )
        self.si.setup()  # (SimpleSetup.setup() needs start/goal first)
        self.simplifier = og.PathSimplifier(self.si)
        self.planner_cls = getattr(og, cfg["planner"])

    def free(self, q):
        return not self.checker.hits(np.asarray(q, dtype=float))

    def state(self, q):
        s = self.space.allocState()
        for j in range(6):
            s[j] = float(q[j])
        return s

    def motion_ok(self, a, b):
        return self.si.checkMotion(self.state(a), self.state(b))

    def shorten(self, P):
        """Cut corners and drop detours while staying collision-free
        (OMPL's strongest simplification, a few rounds). Same as MoveIt's step."""
        if self.cfg["no_simplify"]:
            return np.asarray(P)
        path = self.og.PathGeometric(self.si)
        for q in P:
            path.append(self.state(q))
        for _ in range(3):
            self.simplifier.simplifyMax(path)
        return np.array(
            [
                [path.getState(i)[j] for j in range(6)]
                for i in range(path.getStateCount())
            ]
        )

    def plan_once(self, start, goal):
        """One planner run, shortened. None if no path was found in time."""
        self.ss.clear()
        self.ss.setStartAndGoalStates(self.state(start), self.state(goal))
        self.ss.setPlanner(self.planner_cls(self.si))
        solved = self.ss.solve(self.cfg["time"])
        if not (solved and self.ss.haveExactSolutionPath()):
            return None
        path = self.ss.getSolutionPath()
        P = [
            [path.getState(i)[j] for j in range(6)] for i in range(path.getStateCount())
        ]
        return self.shorten(P)


def read_current_pose():
    """The robot's joint angles right now, from ROS (/joint_states)."""
    try:
        from my_code.OMPL_planning.plan_joint_space import get_current_joints
    except ImportError:
        sys.exit("ROS is not available here. Give a start pose, e.g. --start home")
    print("Reading current joint state...")
    q = get_current_joints(ARM)
    if q is None:
        sys.exit(
            "Could not read /joint_states. Is ./run.sh running? Or use --start home"
        )
    return np.array(q, dtype=float)


def one_try(job):
    """Run in a fresh worker process: one planner try with its own seed."""
    cfg, seed, start, goal = job
    return Planner(cfg, seed).plan_once(start, goal)


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("goal", help="name from goals.py")
    p.add_argument(
        "--scene", required=True, help="name from scenes.py: " + ", ".join(SCENES)
    )
    p.add_argument(
        "--start",
        default=None,
        help="name from goals.py (default: current pose of the robot, needs ROS)",
    )
    p.add_argument("--n", type=int, default=10, help="number of different paths wanted")
    p.add_argument(
        "--tries",
        type=int,
        default=None,
        help="max paths to plan before giving up (default 3 * n)",
    )
    p.add_argument("--time", type=float, default=10.0, help="planning time per try [s]")
    p.add_argument(
        "--min-diff",
        type=float,
        default=0.05,
        help="paths closer than this [rad] count as the same",
    )
    p.add_argument(
        "--attempts",
        type=int,
        default=1,
        help="tries per path; their best parts are combined (MoveIt: hybridize)",
    )
    p.add_argument(
        "--jobs",
        type=int,
        default=os.cpu_count(),
        help="tries running at the same time (CPU cores)",
    )
    p.add_argument(
        "--planner",
        default="RRTConnect",
        help="OMPL planner, e.g. RRTConnect, RRTstar, PRM",
    )
    p.add_argument(
        "--step",
        type=float,
        default=0.01,
        help="max joint motion [rad] between two collision checks",
    )
    p.add_argument(
        "--margin",
        type=float,
        default=0.01,
        help="keep at least this distance [m] to everything (safety gap)",
    )
    p.add_argument(
        "--no-simplify", action="store_true", help="keep the raw planner path"
    )
    p.add_argument(
        "--urdf", default=os.environ.get("URDF"), help="robot model (default: $URDF)"
    )
    args = p.parse_args(argv)

    if not args.urdf:
        sys.exit(
            "No URDF: set $URDF or give --urdf (use the full model src/fr5_full.urdf)."
        )
    for name in [args.goal] + ([args.start] if args.start else []):
        if name not in GOALS:
            sys.exit(f"Unknown pose: {name} - available: {', '.join(GOALS)}")
    if args.scene not in SCENES:
        sys.exit(f"Unknown scene: {args.scene} - available: {', '.join(SCENES)}")
    srdf = default_srdf(args.urdf)
    if srdf is None:
        sys.exit("SRDF not found (needed for robot-vs-itself checks).")

    from ompl import geometric as og

    if not hasattr(og, args.planner):
        sys.exit(f"Unknown OMPL planner: {args.planner}")

    # new random paths every run: every try gets its own random seed
    rng = np.random.default_rng(random.SystemRandom().randint(1, 2**63 - 1))
    cfg = dict(
        urdf=os.path.abspath(args.urdf),
        scene=args.scene,
        step=args.step,
        margin=args.margin,
        srdf=srdf,
        planner=args.planner,
        time=args.time,
        no_simplify=args.no_simplify,
    )
    main_planner = Planner(cfg, int(rng.integers(1, 2**31 - 1)))  # for combining
    if main_planner.model.nq != 6:
        sys.exit(f"Expected 6 joints in the URDF, found {main_planner.model.nq}")

    if args.start:
        start, start_name = np.array(GOALS[args.start]), args.start
    else:
        start, start_name = read_current_pose(), "current"
    goal = np.array(GOALS[args.goal])
    m = main_planner.model
    for name, q in ((start_name, start), (args.goal, goal)):
        hit = main_planner.checker.hits(q)
        if hit:
            sys.exit(
                f"Pose '{name}' is in collision (or closer than --margin): {sorted(hit)}"
            )
        if np.any(q < m.lowerPositionLimit) or np.any(q > m.upperPositionLimit):
            sys.exit(f"Pose '{name}' is outside the joint limits")

    tries = args.tries or 3 * args.n
    folder = os.path.join(
        PATHS_DIR, f"{datetime.now():%Y%m%d_%H%M%S}_{start_name}_to_{args.goal}_batch"
    )
    obstacles = main_planner.obstacles
    print(
        f"scene {args.scene}: {[o['id'] for o in obstacles]}, planner {args.planner}, "
        f"{args.attempts} attempt(s) per path on {args.jobs} core(s), "
        f"start '{start_name}' {np.round(np.degrees(start), 1).tolist()} deg"
    )

    # every try runs in a new process (spawn), so each one starts OMPL's
    # random numbers fresh with its own seed
    pool = mp.get_context("spawn").Pool(args.jobs, maxtasksperchild=1)
    kept, failed, duplicates = [], 0, 0
    try:
        for _ in range(tries):
            if len(kept) >= args.n:
                break
            jobs = [
                (cfg, int(rng.integers(1, 2**31 - 1)), start, goal)
                for _ in range(args.attempts)
            ]
            found = [P for P in pool.map(one_try, jobs, chunksize=1) if P is not None]
            if not found:
                failed += 1
                if failed >= 5 and not kept:
                    sys.exit(
                        "Planning failed 5 times in a row. Is the goal reachable in this scene?"
                    )
                continue
            if len(found) > 1:  # MoveIt's "hybridize": best parts of all tries
                wp = main_planner.shorten(combine(found, main_planner.motion_ok))
            else:
                wp = found[0]
            wp = [[float(v) for v in q] for q in wp]
            wp[0], wp[-1] = start.tolist(), goal.tolist()  # exact start and goal

            diff = min((path_difference(wp, k) for k in kept), default=None)
            if diff is not None and diff < args.min_diff:
                duplicates += 1
                continue
            file = save_path(
                wp,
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
                note=f"batch path {len(kept) + 1}, scene {args.scene}, "
                f"attempts {args.attempts}, margin {args.margin} m",
            )
            os.replace(file, os.path.join(folder, f"path_{len(kept) + 1:03d}.json"))
            kept.append(wp)
            nearest = "-" if diff is None else f"{diff:.2f} rad"
            best_try = min(path_length(P) for P in found)
            print(
                f"path {len(kept):3d}: {len(wp):3d} waypoints, length {path_length(wp):5.2f} rad "
                f"(best single try {best_try:5.2f}, {len(found)}/{args.attempts} tries found one), "
                f"difference to nearest earlier path: {nearest}"
            )
    finally:
        pool.close()

    print(
        f"\n{len(kept)} paths saved, {failed} planning rounds failed, {duplicates} dropped as duplicates"
    )
    if kept:
        print("Folder:", folder)
    return 0 if kept else 1


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code)  # skip the binding library's noisy leak report at shutdown
