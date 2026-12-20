"""Constraint: does the robot hit the environment anywhere along a trajectory?

Role in the pipeline: used by the planner (planning/plan_paths.py, "is this
pose free?") and by the optimizer as the 25th constraint (the B-spline
between the waypoints depends on the timing, so it can leave the
collision-free straight segments found by the planner).

Checked: every moving robot part (arm links, gripper, payload) against
  - the fixed parts in the URDF (the cylinder under the robot),
  - the obstacles that were in the scene when the path was planned
    (saved in the path file under "obstacles"), and
  - the workcell from scenes/scenes.py (table, cylinders, back wall) if the
    path file doesn't contain it (e.g. older paths, planned when it was still
    in the URDF).
Also (config.SELF_COLLISION, on by default): the robot against itself, e.g.
  wrist vs. upper arm. Pairs listed in the SRDF as <disable_collisions> are
  skipped.

Planner and optimizer build their checker with make_checker(), so both use the
same step, safety margin (config.COLLISION_MARGIN, 1 cm: closer counts as a
collision) and self-collision setting.

Sign convention (same as limits.py): g <= 0 -> no collision.
    g = share of the checked poses that collide (0.25 = a quarter of them)

The poses are not checked at every time sample (too slow) but evenly along the
joint-space path, at most `step` rad apart (default 0.01 rad = 0.57 deg, about
1 cm at 1 m reach), interpolated between two samples where needed. So the
check does not depend on config.SAMPLE_DT: fast motion and coarse sampling
leave no unchecked gaps. The timing does not change how far the joints move,
so the number of checks stays about the same for every candidate.
"""

import os
import xml.etree.ElementTree as ET

import numpy as np

from otsm import config
from otsm.scenes.scenes import WORKCELL, to_obstacle

import coal

# The ROS packages of this repository (src/ros), next to this Python package.
ROS_DIR = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "ros")
)


def package_dirs(urdf_path):
    """Folders in which pinocchio looks for package://... meshes.

    Args:
        urdf_path: Path to the URDF.

    Returns:
        list of str: The URDF's own folder, src/ros, and <prefix>/share of
        every installed ROS package in $AMENT_PREFIX_PATH (existing ones only).
    """
    dirs = [os.path.dirname(os.path.abspath(urdf_path)), ROS_DIR]
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            dirs.append(os.path.join(prefix, "share"))
    return [d for d in dirs if os.path.isdir(d)]


def default_srdf(urdf_path):
    """Path of the FR5 SRDF (MoveIt config), or None if it is not found.

    Args:
        urdf_path: Path to the URDF (its folder is searched first).
    """
    for folder in package_dirs(urdf_path):
        srdf_file = os.path.join(
            folder, "fairino5_v6_moveit2_config", "config", "fairino5_v6_robot.srdf"
        )
        if os.path.isfile(srdf_file):
            return srdf_file
    return None


def disabled_pairs(srdf_path):
    """Link pairs the SRDF says never need checking.

    Args:
        srdf_path: Path to the SRDF.

    Returns:
        set of (str, str): Link name pairs, each tuple sorted so that the
        lookup does not depend on the order.
    """
    root = ET.parse(srdf_path).getroot()
    return {
        tuple(sorted((e.get("link1"), e.get("link2"))))
        for e in root.iter("disable_collisions")
    }


def _shape(prim):
    """coal geometry for one obstacle primitive (box or cylinder) [m]."""
    dims = [float(v) for v in prim["dimensions"]]
    if prim["type"] == "box":
        return coal.Box(*dims)
    if prim["type"] == "cylinder":
        # ROS (shape_msgs) order is [height, radius]; coal wants (radius, length).
        return coal.Cylinder(dims[1], dims[0])
    raise ValueError(
        f"obstacle type {prim['type']!r} not supported (only box, cylinder)"
    )


def with_workcell(obstacles):
    """Add the workcell (scenes.py) parts that are missing from the obstacle list.

    Args:
        obstacles: Obstacle dicts as saved in path files.

    Returns:
        list: `obstacles` plus every missing table/cylinder/wall part.
    """
    have = {o["id"] for o in obstacles}
    return list(obstacles) + [to_obstacle(w) for w in WORKCELL if w["name"] not in have]


def add_collision_arguments(parser):
    """Add the shared collision options to a command-line parser.

    Used by the planner and both optimizers, so the options and their
    defaults (config.py) are the same everywhere.

    Args:
        parser: argparse.ArgumentParser. Adds args.collision_step,
            args.margin and args.no_self_collision.
    """
    parser.add_argument(
        "--collision-step",
        "--step",
        type=float,
        default=config.COLLISION_STEP,
        help="max joint motion [rad] between two collision checks",
    )
    parser.add_argument(
        "--margin",
        type=float,
        default=config.COLLISION_MARGIN,
        help="keep at least this distance [m] to everything (safety gap)",
    )
    parser.add_argument(
        "--no-self-collision",
        action="store_true",
        default=not config.SELF_COLLISION,
        help="do not check the robot against itself",
    )


def make_checker(
    urdf_path,
    obstacles,
    step=config.COLLISION_STEP,
    margin=config.COLLISION_MARGIN,
    self_collision=config.SELF_COLLISION,
):
    """CollisionChecker with the project's SRDF found automatically.

    The planner and the optimizer both build their checker here, so both use
    the same step, margin and self-collision setting (config.py).

    Args:
        urdf_path: Robot URDF.
        obstacles: Obstacle dicts as saved in path files.
        step: Max joint motion [rad] between two checked poses.
        margin: Safety distance [m].
        self_collision: Also check robot vs. itself.

    Returns:
        CollisionChecker.

    Raises:
        FileNotFoundError: If self_collision is on and no SRDF is found.
    """
    srdf = None
    if self_collision:
        srdf = default_srdf(urdf_path)
        if srdf is None:
            raise FileNotFoundError(
                "SRDF not found (needed for robot-vs-itself checks); "
                "build the workspace or turn self-collision off."
            )
    return CollisionChecker(urdf_path, obstacles, step=step, margin=margin, srdf=srdf)


def _se3(pin, pose):
    """Pose dict {"position": [x, y, z], "orientation_xyzw": [...]} -> pin.SE3."""
    x, y, z, w = pose.get("orientation_xyzw", (0.0, 0.0, 0.0, 1.0))
    if x == y == z == w == 0.0:
        # An all-zero quaternion (unset ROS message field) means "no rotation".
        w = 1.0
    R = pin.Quaternion(w, x, y, z).normalized().toRotationMatrix()
    return pin.SE3(R, np.array(pose["position"], dtype=float))


class CollisionChecker:
    """Robot-vs-environment (and optionally robot-vs-itself) collision checks.

    Create once per path (it loads the meshes), then call g() or hits() often.

    Args:
        urdf_path: Robot URDF (with collision meshes).
        obstacles: Obstacle dicts as saved in path files (scenes.to_obstacle
            format). The workcell is added if missing.
        step: Max joint motion [rad] between two checked poses (see g()).
        margin: Safety distance [m]: closer than this counts as a collision.
        srdf: SRDF path to also check robot vs. itself; None = skip.
            make_checker() finds the SRDF automatically.

    Attributes:
        obstacle_names: Ids of all obstacles that are checked.
        model: pinocchio.Model of the robot.
    """

    def __init__(
        self,
        urdf_path,
        obstacles=(),
        step=config.COLLISION_STEP,
        margin=config.COLLISION_MARGIN,
        srdf=None,
    ):
        import pinocchio as pin

        self.pin = pin
        self.step = step
        self.model, self.cmodel, _ = pin.buildModelsFromUrdf(
            urdf_path, package_dirs=package_dirs(urdf_path)
        )
        self.data = self.model.createData()
        self.gdata = pin.GeometryData(self.cmodel)
        pin.updateGeometryPlacements(
            self.model, self.data, self.cmodel, self.gdata, pin.neutral(self.model)
        )
        self.request = coal.CollisionRequest()
        self.request.security_margin = margin  # > 0: also count "closer than margin"

        geoms = self.cmodel.geometryObjects
        frame = lambda g: self.model.frames[g.parentFrame].name  # noqa: E731
        # Moving = attached to a joint; static = fixed to the world (table, wall, ...).
        self.moving = [(i, frame(g)) for i, g in enumerate(geoms) if g.parentJoint > 0]
        # Quick pre-test: a bounding sphere around each part (center in its own
        # frame; radius = half the diagonal of its local bounding box, + margin)
        # so the exact coal test only runs for parts that can actually touch.
        self.spheres = {}
        for i in range(len(geoms)):
            geometry = geoms[i].geometry
            geometry.computeLocalAABB()
            box_min = np.array(geometry.aabb_local.min_)
            box_max = np.array(geometry.aabb_local.max_)
            self.spheres[i] = (
                (box_min + box_max) / 2,
                np.linalg.norm(box_max - box_min) / 2 + margin,
            )
        # Static parts: (name, coal geometry, world placement M).
        self.static = [
            (frame(g), g.geometry, self.gdata.oMg[i].copy())
            for i, g in enumerate(geoms)
            if g.parentJoint == 0 and frame(g) != "base_link"  # base: robot itself
        ]
        self.obstacle_names = []
        for obstacle in with_workcell(obstacles):
            # World <- obstacle frame (e.g. table_surface) <- object <- primitive.
            M_obj = self._frame_pose(obstacle.get("frame_id", "base_link")) * _se3(
                pin, obstacle["pose"]
            )
            for prim in obstacle["primitives"]:
                M = M_obj * _se3(pin, prim["pose"])
                self.static.append((obstacle["id"], _shape(prim), M))
            self.obstacle_names.append(obstacle["id"])
        # Robot vs. itself: every pair of robot parts that can move relative to
        # each other, except the pairs the SRDF switches off.
        self.self_pairs = []
        if srdf:
            disabled = disabled_pairs(srdf)
            robot_parts = self.moving + [
                (i, frame(g)) for i, g in enumerate(geoms) if frame(g) == "base_link"
            ]
            for n, (i, link_i) in enumerate(robot_parts):
                for j, link_j in robot_parts[n + 1 :]:
                    same_body = geoms[i].parentJoint == geoms[j].parentJoint
                    if (
                        link_i != link_j
                        and not same_body
                        and tuple(sorted((link_i, link_j))) not in disabled
                    ):
                        self.self_pairs.append((i, j, link_i, link_j))
        # World-axis box around every obstacle, for the quick pre-test.
        boxes = [self._world_box(shape, M) for _, shape, M in self.static]
        self.lo = np.array([b[0] for b in boxes])
        self.hi = np.array([b[1] for b in boxes])

    @staticmethod
    def _world_box(shape, M):
        """World-axis-aligned bounding box (min, max) [m] of a shape placed at M.

        The 8 corners of the local box are transformed to the world, so the
        result also encloses rotated shapes.
        """
        shape.computeLocalAABB()
        lo, hi = np.array(shape.aabb_local.min_), np.array(shape.aabb_local.max_)
        corners = np.array(
            [
                [x, y, z]
                for x in (lo[0], hi[0])
                for y in (lo[1], hi[1])
                for z in (lo[2], hi[2])
            ]
        )
        world = corners @ M.rotation.T + M.translation
        return world.min(axis=0), world.max(axis=0)

    def _frame_pose(self, name):
        """World placement of a URDF frame at the neutral pose.

        Obstacles are given relative to such a frame; base_link and world
        are the identity.
        """
        if name in ("base_link", "world", ""):
            return self.pin.SE3.Identity()
        if not self.model.existFrame(name):
            raise ValueError(f"obstacle frame {name!r} is not in the URDF")
        q0 = self.pin.neutral(self.model)
        self.pin.framesForwardKinematics(self.model, self.data, q0)
        return self.data.oMf[self.model.getFrameId(name)].copy()

    def hits(self, q, first=False):
        """Collision pairs at one joint configuration.

        Args:
            q: Joint angles [rad], shape (6,).
            first: Stop at the first contact (enough for a yes/no answer).

        Returns:
            set of (str, str): (robot link, obstacle) or (link, link) pairs
            that touch (or are closer than `margin`). Empty = free.
        """
        pin, geoms = self.pin, self.cmodel.geometryObjects
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateGeometryPlacements(self.model, self.data, self.cmodel, self.gdata)
        found = set()
        for i, link in self.moving:
            Mi = self.gdata.oMg[i]
            center, radius = self.spheres[i]
            center_world = Mi.rotation @ center + Mi.translation
            # Per-axis distance from the sphere center to each obstacle box
            # (0 inside); sphere and box overlap if its norm <= radius.
            gap = np.maximum(self.lo - center_world, 0) + np.maximum(
                center_world - self.hi, 0
            )
            near = np.flatnonzero((gap * gap).sum(axis=1) <= radius * radius)
            for j in near:  # only obstacles close enough to touch
                name, shape, M = self.static[j]
                result = coal.CollisionResult()
                if coal.collide(geoms[i].geometry, Mi, shape, M, self.request, result):
                    found.add((link, name))
                    if first:
                        return found
        for i, j, link_i, link_j in self.self_pairs:
            Mi, Mj = self.gdata.oMg[i], self.gdata.oMg[j]
            (ci, ri), (cj, rj) = self.spheres[i], self.spheres[j]
            gap = (Mi.rotation @ ci + Mi.translation) - (
                Mj.rotation @ cj + Mj.translation
            )
            if gap @ gap > (ri + rj) ** 2:
                continue  # bounding spheres apart
            result = coal.CollisionResult()
            if coal.collide(
                geoms[i].geometry, Mi, geoms[j].geometry, Mj, self.request, result
            ):
                found.add((link_i, link_j))
                if first:
                    return found
        return found

    def check_poses(self, q):
        """The poses to check along a sampled trajectory.

        The poses are spread evenly along the joint-space path (measured as
        the largest joint motion, summed over the samples), one every `step`
        rad, interpolated linearly between two samples where needed. So two
        checked poses are never more than `step` apart, however far apart the
        time samples are (fast motion, coarse SAMPLE_DT).

        Args:
            q: Sampled joint angles [rad], shape (N, 6).

        Returns:
            ndarray: Joint angles [rad] of the poses to check, shape (M, 6),
            the first and last sample included.
        """
        q = np.asarray(q, dtype=float)
        if len(q) < 2:
            return q
        seg = np.abs(np.diff(q, axis=0)).max(axis=1)  # largest joint motion per sample
        along = np.concatenate(([0.0], np.cumsum(seg)))  # path position of each sample
        n = max(int(np.ceil(along[-1] / self.step)), 1)  # spacing <= step
        targets = np.linspace(0.0, along[-1], n + 1)
        k = np.clip(np.searchsorted(along, targets, side="right") - 1, 0, len(seg) - 1)
        frac = np.divide(
            targets - along[k], seg[k], out=np.zeros_like(targets), where=seg[k] > 0
        )
        return q[k] + np.clip(frac, 0.0, 1.0)[:, None] * (q[k + 1] - q[k])

    def g(self, q):
        """Collision constraint value for a sampled trajectory.

        A fraction (not just 0/1) lets NSGA-II rank infeasible candidates by
        how much they collide.

        Args:
            q: Sampled joint angles [rad], shape (N, 6).

        Returns:
            float: Share of the checked poses in collision, in [0, 1]
            (0 = free, so g <= 0 means the constraint is kept).
        """
        poses = self.check_poses(q)
        n_colliding = sum(1 for pose in poses if self.hits(pose, first=True))
        return n_colliding / len(poses)
