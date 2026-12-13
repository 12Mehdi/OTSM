"""Obstacle definitions of the experiments.

Role in the pipeline: the single source of the obstacles. The planner
(planning/plan_paths.py) builds its collision scene from them and saves them
in every path file; scenes/scene_loader.py shows them in RViz and Gazebo.

The scenes are test cases defined by the author (box sizes and positions
chosen, not measured); more will be added to test the pipeline. The workcell
models the lab setup around the robot.

All positions in meters, relative to the frame "table_surface" (the middle of
the table top). Objects are not rotated.

Box:      {"name": ..., "position": (x, y, z), "size": (length_x, width_y, height_z)}
Cylinder: {"name": ..., "shape": "cylinder", "position": (x, y, z),
           "radius": r, "height": h}
Optional: "color": (r, g, b, a)   and   "gazebo": False   (don't show it in Gazebo)

WORKCELL = the fixed lab setup (table, cylinders, back wall). It is loaded
           automatically by run.sh and also by every load_scene(), so it
           can't be forgotten.
SCENES   = the extra boxes for each experiment.
"""

GAP = 0.001  # [m] small buffer so obstacles don't touch the table exactly

# ---------- the fixed lab setup ----------
TABLE = (3.35, 1.52, 1.0)  # x, y, z size [m]; the robot stands at (0, -0.6) on it
CYL_RADIUS, CYL_HEIGHT = 0.15, 0.353  # [m]
# Wall behind the table (open side): distance from the table edge [m],
# thickness [m], height [m].
WALL_GAP, WALL_THICKNESS, WALL_HEIGHT = 0.24, 0.02, 2.5

GRAY = (0.7, 0.7, 0.7, 1.0)
DARK_GRAY = (0.55, 0.55, 0.58, 1.0)


def _cylinder(name, x, y):
    """One of the workcell cylinders standing on the table at (x, y) [m]."""
    return {
        "name": name,
        "shape": "cylinder",
        "position": (x, y, CYL_HEIGHT / 2 + GAP),
        "radius": CYL_RADIUS,
        "height": CYL_HEIGHT,
        "color": DARK_GRAY,
    }


WORKCELL = [
    {
        "name": "table",
        "position": (0.0, 0.0, -TABLE[2] / 2),  # top face at z = 0
        "size": TABLE,
        "color": GRAY,
    },
    # The cylinder under the robot (zylinder_base) is part of the robot model,
    # not here.
    _cylinder("zylinder_1", 1.5, -0.6),
    _cylinder("zylinder_2", -1.5, -0.6),
    _cylinder("zylinder_3", 0.0, 0.6),
    _cylinder("zylinder_4", 1.5, 0.6),
    _cylinder("zylinder_5", -1.5, 0.6),
    # Keeps the arm from swinging out over the table edge; almost invisible in
    # RViz, not shown in Gazebo.
    {
        "name": "back_wall",
        "position": (
            0.0,
            -(TABLE[1] / 2 + WALL_GAP + WALL_THICKNESS / 2),
            WALL_HEIGHT / 2 - TABLE[2],
        ),
        "size": (TABLE[0], WALL_THICKNESS, WALL_HEIGHT),
        "color": (0.6, 0.6, 0.9, 0.08),
        "gazebo": False,
    },
]

# ---------- the boxes of each experiment ----------
SCENES = {
    "empty": [],
    "stage_a": [
        {"name": "box1", "position": (-1, -0.3, 0.75 + GAP), "size": (0.9, 0.1, 1.5)},
        {"name": "box2", "position": (0, 0, 0.3 + GAP), "size": (0.5, 0.5, 0.6)},
        {"name": "box3", "position": (1, 0, 1.0 + GAP), "size": (0.8, 1.5, 0.6)},
    ],
    "stage_b": [
        {"name": "box1", "position": (0.5, 0.3, 0.3), "size": (0.2, 0.2, 0.2)},
        {"name": "box2", "position": (0.3, -0.2, 0.4), "size": (0.15, 0.15, 0.4)},
        {"name": "box3", "position": (0.5, 0.0, 0.55), "size": (0.2, 0.2, 0.2)},
    ],
}

WORKCELL_NAMES = {o["name"] for o in WORKCELL}


def shape_of(obj):
    """Shape and dimensions of a scene object, in the ROS (shape_msgs) order.

    Args:
        obj: Scene object dict (see the module docstring).

    Returns:
        ("box", [x, y, z]) or ("cylinder", [height, radius]) [m].
    """
    if obj.get("shape", "box") == "cylinder":
        return "cylinder", [float(obj["height"]), float(obj["radius"])]
    return "box", [float(v) for v in obj["size"]]


def to_obstacle(obj, frame="table_surface"):
    """Scene object -> the obstacle format saved in path files (read by collision.py).

    The format mirrors a MoveIt CollisionObject (id, frame, pose, primitives)
    so that obstacles from MoveIt and from scenes.py are stored the same way.

    Args:
        obj: Scene object dict (see the module docstring).
        frame: Frame the position is given in.

    Returns:
        dict: {"id", "frame_id", "pose", "primitives", "num_meshes"}.
    """
    kind, dims = shape_of(obj)
    return {
        "id": obj["name"],
        "frame_id": frame,
        "pose": {
            "position": [float(v) for v in obj["position"]],
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        },
        "primitives": [
            {
                "type": kind,
                "dimensions": dims,
                "pose": {
                    "position": [0.0, 0.0, 0.0],
                    "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
                },
            }
        ],
        "num_meshes": 0,
    }
