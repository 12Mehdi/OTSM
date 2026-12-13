"""Load obstacles into MoveIt (RViz) and, if it is running, into Gazebo too.

Role in the pipeline: visualization only. The planner and optimizer read the
obstacles from scenes/scenes.py and the path files, not from MoveIt.

Usage (from the repository root, after `source env.sh`):
    python3 src/otsm/scenes/scene_loader.py stage_a    # the boxes of stage_a
    python3 src/otsm/scenes/scene_loader.py workcell   # only table, cylinders, wall
    ... --wait                       # wait until MoveIt is up (used by run.sh)

The workcell (table, cylinders, back wall) is loaded by run.sh. Loading a
scene only adds the parts of it that are missing (e.g. after "Clear" in RViz),
so it can't be forgotten.
"""

import re
import shutil
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA

from otsm.scenes.scenes import SCENES, WORKCELL, shape_of

FRAME = "table_surface"
# Where "table_surface" is in the Gazebo world: the robot base sits at
# (0, 0, 1.354) (see world_to_base in the robot xacro), and table_surface is
# (0, 0.6, -0.354) from the base.
TABLE_SURFACE_IN_GAZEBO = (0.0, 0.6, 1.0)
# Steel blue, 60 % opaque, for scene boxes without their own color.
BOX_COLOR = (0.25, 0.45, 0.75, 0.6)

# ---------- Gazebo (optional: only if Gazebo is running) ----------


def _gz_world():
    """Name of the running Gazebo world, or None if Gazebo isn't running."""
    if shutil.which("gz") is None:
        return None
    try:
        out = subprocess.run(
            ["gz", "service", "-l"], capture_output=True, text=True, timeout=5
        ).stdout
    except subprocess.TimeoutExpired:
        return None
    for line in out.splitlines():
        if line.startswith("/world/") and line.endswith("/create"):
            return line.split("/")[2]
    return None


def _gz_call(world, service, reqtype, req):
    """Call a Gazebo world service with the gz CLI; True if it answered "true"."""
    cmd = [
        "gz",
        "service",
        "-s",
        f"/world/{world}/{service}",
        "--reqtype",
        reqtype,
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "3000",
        "--req",
        req,
    ]
    out = subprocess.run(cmd, capture_output=True, text=True).stdout
    return "true" in out


def _gz_models(world):
    """Names of the models that are in the Gazebo world right now."""
    cmd = [
        "gz",
        "service",
        "-s",
        f"/world/{world}/scene/info",
        "--reqtype",
        "gz.msgs.Empty",
        "--reptype",
        "gz.msgs.Scene",
        "--timeout",
        "3000",
        "--req",
        "",
    ]
    out = subprocess.run(cmd, capture_output=True, text=True).stdout
    return set(re.findall(r'model\s*\{\s*name:\s*"([^"]+)"', out))


def _gz_remove(world, name, existing=None):
    """Remove a model from the Gazebo world (no-op if it is not in `existing`)."""
    if existing is not None and name not in existing:
        return True  # nothing to remove (avoids "not found" errors in the Gazebo log)
    return _gz_call(world, "remove", "gz.msgs.Entity", f'name: "{name}" type: MODEL')


def _gz_add(world, obj, existing=None):
    """Show a scene object in the Gazebo world (replacing it if it exists).

    Visual only: no collision geometry, so it can't jam the robot.
    """
    name = obj["name"]
    _gz_remove(world, name, existing)  # replace it if it is already there
    kind, dims = shape_of(obj)
    if kind == "cylinder":
        geometry = (
            f"<cylinder><radius>{dims[1]}</radius><length>{dims[0]}</length></cylinder>"
        )
    else:
        geometry = f"<box><size>{dims[0]} {dims[1]} {dims[2]}</size></box>"
    color = " ".join(str(c) for c in obj.get("color", BOX_COLOR))
    sdf = (
        f"<sdf version='1.9'><model name='{name}'><static>true</static>"
        f"<link name='link'>"
        f"<visual name='visual'><geometry>{geometry}</geometry>"
        f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>"
        f"</visual></link></model></sdf>"
    )
    x, y, z = (p + o for p, o in zip(obj["position"], TABLE_SURFACE_IN_GAZEBO))
    req = f'sdf: "{sdf}" pose: {{position: {{x: {x} y: {y} z: {z}}}}}'
    return _gz_call(world, "create", "gz.msgs.EntityFactory", req)


# ---------- MoveIt ----------


def _call(srv_type, srv_name, req, wait=False):
    """Call one MoveIt service.

    Returns:
        The service response, or None if MoveIt is not running.
    """
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("scene_client")
    client = node.create_client(srv_type, srv_name)
    if not client.wait_for_service(timeout_sec=120.0 if wait else 5.0):
        node.get_logger().error("MoveIt (move_group) is not running")
        node.destroy_node()
        return None
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    node.destroy_node()
    return future.result()


def _apply(objects, colors=(), wait=False):
    """Send collision objects (and their colors) to MoveIt's planning scene."""
    req = ApplyPlanningScene.Request()
    req.scene.is_diff = True  # change the scene, don't replace it
    req.scene.world.collision_objects = list(objects)
    req.scene.object_colors = list(colors)
    res = _call(ApplyPlanningScene, "/apply_planning_scene", req, wait)
    return res is not None and res.success


def _in_moveit(wait=False):
    """Names of the objects already in MoveIt's scene.

    Returns:
        set of str, or None if MoveIt is not running.
    """
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
    res = _call(GetPlanningScene, "/get_planning_scene", req, wait)
    return None if res is None else {o.id for o in res.scene.world.collision_objects}


def _collision_object(obj, frame=FRAME):
    """Scene object -> moveit_msgs CollisionObject (ADD operation)."""
    kind, dims = shape_of(obj)
    shape = SolidPrimitive()
    shape.type = SolidPrimitive.CYLINDER if kind == "cylinder" else SolidPrimitive.BOX
    shape.dimensions = dims

    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = [
        float(p) for p in obj["position"]
    ]
    pose.orientation.w = 1.0

    collision_object = CollisionObject()
    collision_object.header.frame_id = frame
    collision_object.id = obj["name"]
    collision_object.primitives.append(shape)
    collision_object.primitive_poses.append(pose)
    collision_object.operation = CollisionObject.ADD
    return collision_object


def _color(obj):
    """Scene object -> moveit_msgs ObjectColor (its own color or BOX_COLOR)."""
    r, g, b, a = obj.get("color", BOX_COLOR)
    return ObjectColor(
        id=obj["name"], color=ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))
    )


def add_objects(objs, wait=False):
    """Add (or move) objects in MoveIt and, if it runs, in Gazebo.

    Args:
        objs: Scene object dicts (scenes.py format).
        wait: Wait up to 120 s for MoveIt instead of 5 s.

    Returns:
        (bool, str or None): MoveIt accepted the objects; Gazebo world name
        (None if Gazebo is not running).
    """
    ok = _apply(
        [_collision_object(o) for o in objs], [_color(o) for o in objs], wait=wait
    )
    world = _gz_world()
    if world:
        existing = _gz_models(world)
        for o in objs:
            if o.get("gazebo", True):
                _gz_add(world, o, existing)
    return ok, world


def load_workcell(wait=False):
    """Load the workcell (table, cylinders, back wall).

    Args:
        wait: Wait for MoveIt to start.

    Returns:
        bool: True on success.
    """
    ok, world = add_objects(WORKCELL, wait=wait)
    where = "RViz + Gazebo" if world else "RViz"
    print(
        f"Loaded the workcell (table, cylinders, back wall) into {where}"
        if ok
        else "Could not load the workcell"
    )
    return ok


def load_scene(name, wait=False):
    """Add the boxes of a scene.

    The workcell is only added if something of it is missing (normally run.sh
    has loaded it already, so it is left alone).

    Args:
        name: Scene name (key of scenes.SCENES).
        wait: Wait for MoveIt to start.

    Returns:
        bool: True on success.
    """
    have = _in_moveit(wait=wait)
    if have is None:
        print(f"Could not load scene '{name}'")
        return False
    missing = [w for w in WORKCELL if w["name"] not in have]
    ok, world = add_objects(missing + SCENES[name], wait=wait)
    where = "RViz + Gazebo" if world else "RViz"
    extra = " + the missing workcell parts" if missing else ""
    print(
        f"Loaded scene '{name}' ({len(SCENES[name])} box(es){extra}) into {where}"
        if ok
        else f"Could not load scene '{name}'"
    )
    return ok


def main():
    """Command-line entry point (see the module docstring)."""
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    wait = "--wait" in sys.argv
    name = args[0] if args else "workcell"
    if name == "workcell":
        if wait:
            time.sleep(2.0)  # let move_group finish starting after its service appears
        sys.exit(0 if load_workcell(wait=wait) else 1)
    if name not in SCENES:
        sys.exit(f"Unknown scene: {name} - available: workcell, {', '.join(SCENES)}")
    sys.exit(0 if load_scene(name, wait=wait) else 1)


if __name__ == "__main__":
    main()
