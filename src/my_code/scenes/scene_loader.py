"""Load obstacles into MoveIt (RViz) and, if it is running, into Gazebo too.

    python3 src/my_code/scenes/scene_loader.py stage_a     # the boxes of stage_a
    python3 src/my_code/scenes/scene_loader.py workcell    # only table, cylinders, wall
    ... --wait                                             # wait until MoveIt is up (run.sh)

The workcell (table, cylinders, back wall) is loaded by run.sh. Loading a scene only adds
the parts of it that are missing (e.g. after "Clear" in RViz), so it can't be forgotten.
"""

import re
import shutil
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, ObjectColor
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA

from my_code.scenes.scenes import SCENES, WORKCELL, shape_of

FRAME = "table_surface"
# Where "table_surface" is in the Gazebo world: the robot base sits at (0, 0, 1.354)
# (see world_to_base in the robot xacro), and table_surface is (0, 0.6, -0.354) from the base.
TABLE_SURFACE_IN_GAZEBO = (0.0, 0.6, 1.0)
BOX_COLOR = (
    0.25,
    0.45,
    0.75,
    0.6,
)  # steel blue, 60% solid, for scene boxes without their own color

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
    if existing is not None and name not in existing:
        return True  # nothing to remove (avoids "not found" errors in the Gazebo log)
    return _gz_call(world, "remove", "gz.msgs.Entity", f'name: "{name}" type: MODEL')


def _gz_add(world, obj, existing=None):
    """Show the object in Gazebo (look only: no collision, so it can't jam the robot)."""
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
        f"<sdf version='1.9'><model name='{name}'><static>true</static><link name='link'>"
        f"<visual name='visual'><geometry>{geometry}</geometry>"
        f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>"
        f"</visual></link></model></sdf>"
    )
    x, y, z = (p + o for p, o in zip(obj["position"], TABLE_SURFACE_IN_GAZEBO))
    req = f'sdf: "{sdf}" pose: {{position: {{x: {x} y: {y} z: {z}}}}}'
    return _gz_call(world, "create", "gz.msgs.EntityFactory", req)


# ---------- MoveIt ----------


def _apply(objects, colors=(), wait=False):
    """Send collision objects (and their colors) to MoveIt's planning scene."""
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("scene_editor")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    timeout = 120.0 if wait else 5.0
    if not client.wait_for_service(timeout_sec=timeout):
        node.get_logger().error("MoveIt (move_group) is not running")
        node.destroy_node()
        return False

    req = ApplyPlanningScene.Request()
    req.scene.is_diff = True  # change the scene, don't replace it
    req.scene.world.collision_objects = list(objects)
    req.scene.object_colors = list(colors)

    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    ok = future.result().success
    node.destroy_node()
    return ok


def _collision_object(obj, frame=FRAME):
    kind, dims = shape_of(obj)
    shape = SolidPrimitive()
    shape.type = SolidPrimitive.CYLINDER if kind == "cylinder" else SolidPrimitive.BOX
    shape.dimensions = dims

    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = [
        float(p) for p in obj["position"]
    ]
    pose.orientation.w = 1.0

    co = CollisionObject()
    co.header.frame_id = frame
    co.id = obj["name"]
    co.primitives.append(shape)
    co.primitive_poses.append(pose)
    co.operation = CollisionObject.ADD
    return co


def _color(obj):
    r, g, b, a = obj.get("color", BOX_COLOR)
    return ObjectColor(
        id=obj["name"], color=ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))
    )


def add_objects(objs, wait=False):
    """Add (or move) objects in MoveIt and, if it runs, in Gazebo."""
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


def add_box(name, position, size, frame=FRAME, orientation=(0.0, 0.0, 0.0, 1.0)):
    """Add (or move) one box (kept for older code)."""
    obj = {"name": name, "position": position, "size": size}
    co = _collision_object(obj, frame)
    (
        co.primitive_poses[0].orientation.x,
        co.primitive_poses[0].orientation.y,
        co.primitive_poses[0].orientation.z,
        co.primitive_poses[0].orientation.w,
    ) = orientation
    ok = _apply([co], [_color(obj)])
    world = _gz_world()
    if world and frame == FRAME and tuple(orientation) == (0.0, 0.0, 0.0, 1.0):
        _gz_add(world, obj, _gz_models(world))
    return ok


def remove_box(name, frame=FRAME):
    """Remove one object by name."""
    co = CollisionObject()
    co.header.frame_id = frame
    co.id = name
    co.operation = CollisionObject.REMOVE
    ok = _apply([co])
    world = _gz_world()
    if world:
        _gz_remove(world, name, _gz_models(world))
    return ok


def load_workcell(wait=False):
    ok, world = add_objects(WORKCELL, wait=wait)
    where = "RViz + Gazebo" if world else "RViz"
    print(
        f"Loaded the workcell (table, cylinders, back wall) into {where}"
        if ok
        else "Could not load the workcell"
    )
    return ok


def _in_moveit():
    """Names of the objects already in MoveIt's scene (empty set if it can't be read)."""
    from my_code.OMPL_planning.path_io import get_obstacles

    return {o["id"] for o in (get_obstacles() or [])}


def load_scene(name, wait=False):
    """Add the boxes of this scene. The workcell is only added if something of it is missing
    (normally run.sh has loaded it already, so it is left alone)."""
    have = _in_moveit()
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


def clear_scene(name):
    """Remove the boxes of this scene (the workcell stays)."""
    for box in SCENES[name]:
        remove_box(box["name"])
    print(f"Cleared scene '{name}'")


if __name__ == "__main__":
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
