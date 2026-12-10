"""Collision check: does the robot hit the environment anywhere along a trajectory?

Checked: every moving robot part (arm links, gripper, payload) against
  - the fixed parts in the URDF (the cylinder under the robot),
  - the obstacles that were in MoveIt's scene when the path was planned
    (saved in the path file under "obstacles" by plan_paths.py), and
  - the workcell from scenes.py (table, cylinders, back wall) if the path file
    doesn't contain it (e.g. older paths, planned when it was still in the URDF).
Optional (give an SRDF): the robot against itself, e.g. wrist vs. upper arm.
  Pairs listed in the SRDF as <disable_collisions> are skipped, as in MoveIt.
  The planner (plan_ompl.py) uses this; the optimizer does not need it.

Sign convention (same as constraints.py): g <= 0 -> no collision.
    g = share of the checked poses that collide (0.25 = a quarter of them)

The poses are not checked at every time sample (too slow) but whenever some joint
has moved by `step` rad since the last checked pose (default 0.01 rad = 0.57 deg,
about 1 cm at 1 m reach). The timing does not change how far the joints move,
so the number of checks stays about the same for every candidate.
"""

import os
import xml.etree.ElementTree as ET

import numpy as np

try:
    import coal
except ImportError:  # older installs call it hppfcl
    import hppfcl as coal


def package_dirs(urdf_path):
    """Folders in which pinocchio looks for package://... meshes."""
    # the folder "src" of the workspace: the URDF's own folder or one above it
    here = os.path.dirname(os.path.abspath(urdf_path))
    src = here if os.path.basename(here) == "src" else os.path.join(here, "src")
    dirs = [src, os.path.join(src, "frcobot_ros2")]
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            dirs.append(os.path.join(prefix, "share"))
    return [d for d in dirs if os.path.isdir(d)]


def default_srdf(urdf_path):
    """The FR5 SRDF in the workspace, or None if it is not there."""
    dirs = package_dirs(urdf_path)
    for d in dirs:
        f = os.path.join(
            d, "fairino5_v6_moveit2_config", "config", "fairino5_v6_robot.srdf"
        )
        if os.path.isfile(f):
            return f
    return None


def disabled_pairs(srdf_path):
    """Link pairs the SRDF says never need checking (as sorted tuples)."""
    root = ET.parse(srdf_path).getroot()
    return {
        tuple(sorted((e.get("link1"), e.get("link2"))))
        for e in root.iter("disable_collisions")
    }


def _shape(prim):
    d = [float(v) for v in prim["dimensions"]]
    if prim["type"] == "box":
        return coal.Box(*d)
    if prim["type"] == "cylinder":  # MoveIt order: [height, radius]
        return coal.Cylinder(d[1], d[0])
    raise ValueError(
        f"obstacle type {prim['type']!r} not supported (only box, cylinder)"
    )


def with_workcell(obstacles):
    """Add the workcell (scenes.py) parts that are missing from the obstacle list."""
    from my_code.scenes.scenes import WORKCELL, to_obstacle

    have = {o["id"] for o in obstacles}
    return list(obstacles) + [to_obstacle(w) for w in WORKCELL if w["name"] not in have]


def _se3(pin, pose):
    x, y, z, w = pose.get("orientation_xyzw", (0.0, 0.0, 0.0, 1.0))
    if x == y == z == w == 0.0:
        w = 1.0
    R = pin.Quaternion(w, x, y, z).normalized().toRotationMatrix()
    return pin.SE3(R, np.array(pose["position"], dtype=float))


class CollisionChecker:
    """Create once per path (it loads the meshes), then call check() often."""

    def __init__(self, urdf_path, obstacles=(), step=0.01, margin=0.0, srdf=None):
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
        # moving = attached to a joint; static = fixed to the world (table, wall, ...)
        self.moving = [(i, frame(g)) for i, g in enumerate(geoms) if g.parentJoint > 0]
        # quick pre-test: a sphere around each moving part (centre in its own frame)
        self.spheres = {}
        for i in range(len(geoms)):
            bv = geoms[i].geometry
            bv.computeLocalAABB()
            lo, hi = np.array(bv.aabb_local.min_), np.array(bv.aabb_local.max_)
            self.spheres[i] = ((lo + hi) / 2, np.linalg.norm(hi - lo) / 2 + margin)
        self.static = [
            (frame(g), g.geometry, self.gdata.oMg[i].copy())
            for i, g in enumerate(geoms)
            if g.parentJoint == 0 and frame(g) != "base_link"  # base: robot itself
        ]
        self.obstacle_names = []
        for o in with_workcell(obstacles):
            M_obj = self._frame_pose(o.get("frame_id", "base_link")) * _se3(
                pin, o["pose"]
            )
            for prim in o["primitives"]:
                M = M_obj * _se3(pin, prim["pose"])
                self.static.append((o["id"], _shape(prim), M))
            self.obstacle_names.append(o["id"])
        # robot vs. itself: every pair of robot parts that can move relative to
        # each other, except the pairs the SRDF switches off
        self.self_pairs = []
        if srdf:
            off = disabled_pairs(srdf)
            robot = self.moving + [
                (i, frame(g)) for i, g in enumerate(geoms) if frame(g) == "base_link"
            ]
            for a, (i, li) in enumerate(robot):
                for j, lj in robot[a + 1 :]:
                    same_body = geoms[i].parentJoint == geoms[j].parentJoint
                    if (
                        li != lj
                        and not same_body
                        and tuple(sorted((li, lj))) not in off
                    ):
                        self.self_pairs.append((i, j, li, lj))
        # world-axis box around every obstacle, for the quick pre-test
        boxes = [self._world_box(s, M) for _, s, M in self.static]
        self.lo = np.array([b[0] for b in boxes])
        self.hi = np.array([b[1] for b in boxes])

    @staticmethod
    def _world_box(shape, M):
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
        if name in ("base_link", "world", ""):
            return self.pin.SE3.Identity()
        if not self.model.existFrame(name):
            raise ValueError(f"obstacle frame {name!r} is not in the URDF")
        q0 = self.pin.neutral(self.model)
        self.pin.framesForwardKinematics(self.model, self.data, q0)
        return self.data.oMf[self.model.getFrameId(name)].copy()

    def hits(self, q):
        """Set of (robot part, obstacle) pairs that touch at joint position q."""
        pin, geoms = self.pin, self.cmodel.geometryObjects
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateGeometryPlacements(self.model, self.data, self.cmodel, self.gdata)
        found = set()
        for i, link in self.moving:
            Mi = self.gdata.oMg[i]
            centre, radius = self.spheres[i]
            c = Mi.rotation @ centre + Mi.translation
            gap = np.maximum(self.lo - c, 0) + np.maximum(c - self.hi, 0)
            near = np.flatnonzero((gap * gap).sum(axis=1) <= radius * radius)
            for j in near:  # only obstacles close enough to touch
                name, shape, M = self.static[j]
                res = coal.CollisionResult()
                if coal.collide(geoms[i].geometry, Mi, shape, M, self.request, res):
                    found.add((link, name))
        for i, j, li, lj in self.self_pairs:
            Mi, Mj = self.gdata.oMg[i], self.gdata.oMg[j]
            (ci, ri), (cj, rj) = self.spheres[i], self.spheres[j]
            gap = (Mi.rotation @ ci + Mi.translation) - (
                Mj.rotation @ cj + Mj.translation
            )
            if gap @ gap > (ri + rj) ** 2:
                continue  # far apart
            res = coal.CollisionResult()
            if coal.collide(
                geoms[i].geometry, Mi, geoms[j].geometry, Mj, self.request, res
            ):
                found.add((li, lj))
        return found

    def check_indices(self, q):
        """Indices of the samples to check: first, last, and every `step` rad."""
        idx, last = [0], q[0]
        for k in range(1, len(q) - 1):
            if np.abs(q[k] - last).max() >= self.step:
                idx.append(k)
                last = q[k]
        idx.append(len(q) - 1)
        return idx

    def g(self, q):
        """Constraint value: share of checked poses in collision (0 = free)."""
        idx = self.check_indices(np.asarray(q))
        bad = sum(1 for k in idx if self.hits(q[k]))
        return bad / len(idx)

    def report(self, t, q):
        """For printing: list of (time, pairs) for every colliding checked pose."""
        q = np.asarray(q)
        out = []
        for k in self.check_indices(q):
            h = self.hits(q[k])
            if h:
                out.append((float(t[k]), sorted(h)))
        return out
