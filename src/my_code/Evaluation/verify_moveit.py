"""Ask MoveIt itself whether trajectories are collision-free (final proof).

MoveIt must be running (./run.sh) with the SAME obstacles loaded as when the
paths were planned. This checks robot vs. obstacles AND robot vs. itself.

Usage:
    python3 verify_moveit.py <file.json> [<file.json> ...]
    python3 verify_moveit.py src/my_code/results/<run>/*_path_*.json   # optimizer picks
    python3 verify_moveit.py src/my_code/OMPL_traj/<batch>/path_*.json # raw MoveIt paths
    ... --compare <urdf>     also run collision.py on the same poses and say
                             whether both checks agree (tests collision.py)

Accepted files:
    trajectory files (have "q": samples over time) - B-spline / optimizer output
    path files from plan_paths.py (have "waypoints") - straight lines in between
"""

import argparse
import json
import os

import numpy as np
import rclpy
from moveit_msgs.srv import GetStateValidity

GROUP = "fairino5_v6_group"


def poses_from_file(d, step):
    """Joint positions to check, about `step` rad apart."""
    if "q" in d:
        return np.asarray(d["q"], dtype=float)
    wps = np.asarray(d["waypoints"], dtype=float)
    out = [wps[0]]
    for a, b in zip(wps[:-1], wps[1:]):
        n = max(1, int(np.ceil(np.abs(b - a).max() / step)))
        out += [a + (b - a) * s for s in np.linspace(0, 1, n + 1)[1:]]
    return np.array(out)


def describe(obstacles):
    """Short text of the boxes: name@position(size), rounded to mm.
    The workcell (table, cylinders, wall) is left out: it is the same in every scene."""
    from my_code.scenes.scenes import WORKCELL_NAMES

    parts = []
    for o in sorted(obstacles, key=lambda o: o["id"]):
        if o["id"] in WORKCELL_NAMES:
            continue
        pos = np.round(o["pose"]["position"], 3)
        for prim in o["primitives"]:
            p = pos + np.round(prim["pose"]["position"], 3)
            parts.append(f"{o['id']}@{np.round(p, 3).tolist()}{prim['dimensions']}")
    return ", ".join(parts)


def thin_out(q, step):
    idx, last = [0], q[0]
    for k in range(1, len(q) - 1):
        if np.abs(q[k] - last).max() >= step:
            idx.append(k)
            last = q[k]
    idx.append(len(q) - 1)
    return idx


def main():
    p = argparse.ArgumentParser()
    p.add_argument("files", nargs="+")
    p.add_argument("--step", type=float, default=0.01, help="rad between checks")
    p.add_argument("--compare", metavar="URDF", default=None)
    args = p.parse_args()

    rclpy.init()
    node = rclpy.create_node("verify_moveit")
    client = node.create_client(GetStateValidity, "/check_state_validity")
    if not client.wait_for_service(timeout_sec=5.0):
        raise SystemExit("MoveIt is not running (/check_state_validity not found)")

    def moveit_hits(names, q):
        req = GetStateValidity.Request()
        req.group_name = GROUP
        req.robot_state.joint_state.name = names
        req.robot_state.joint_state.position = [float(v) for v in q]
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut)
        r = fut.result()
        return (
            set()
            if r.valid
            else {(c.contact_body_1, c.contact_body_2) for c in r.contacts}
        )

    from my_code.OMPL_planning.path_io import get_obstacles

    from my_code.scenes.scenes import WORKCELL_NAMES

    scene = get_obstacles() or []
    missing = WORKCELL_NAMES - {o["id"] for o in scene}
    if missing:
        print(
            f"  !! Workcell not (fully) loaded in MoveIt, missing: {', '.join(sorted(missing))}"
        )
        print("     Run: python3 src/my_code/scenes/scene_loader.py workcell\n")
    print("Boxes in MoveIt now:", describe(scene) or "NONE")
    if not describe(scene):
        print("  !! No boxes loaded -> MoveIt only sees table/cylinders/wall.")
        print("     Load the scene you planned with first (e.g. stage_a).\n")

    all_ok = True
    for f in args.files:
        with open(f) as fh:
            d = json.load(fh)
        saved = d.get("obstacles")
        if saved is not None and describe(saved) != describe(scene):
            print(
                f"  !! {os.path.basename(f)} was planned with: {describe(saved) or 'NONE'}"
            )
        names = d.get("joint_names") or [f"j{i}" for i in range(1, 7)]
        q = poses_from_file(d, args.step)
        idx = thin_out(q, args.step)
        mine = None
        if args.compare:
            from my_code.Constraints.collision import CollisionChecker

            obstacles = d.get("obstacles")
            if obstacles is None:
                print(
                    f"  ({os.path.basename(f)} has no obstacle list -> --compare skipped)"
                )
            else:
                mine = CollisionChecker(args.compare, obstacles, step=args.step)

        bad, disagree, first = 0, 0, None
        for k in idx:
            h = moveit_hits(names, q[k])
            if h:
                bad += 1
                first = first or (k, sorted(h))
            if mine is not None and bool(h) != bool(mine.hits(q[k])):
                disagree += 1
        all_ok &= bad == 0
        status = "FREE" if bad == 0 else f"COLLISION in {bad}/{len(idx)} poses"
        print(f"{os.path.basename(f):36s} {status}")
        if first:
            k, h = first
            when = f"t = {d['t'][k]:.2f} s" if "t" in d else f"pose {k}"
            print(f"    first at {when}: {h}")
        if mine is not None:
            print(
                f"    collision.py agrees with MoveIt on {len(idx) - disagree}/{len(idx)} poses"
            )

    node.destroy_node()
    rclpy.shutdown()
    print("\nAll free." if all_ok else "\nSome trajectories collide (see above).")


if __name__ == "__main__":
    main()
