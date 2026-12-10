"""Obstacle definitions. All positions in metres, relative to the frame "table_surface"
(the middle of the table top). Objects are not rotated.

Box:      {"name": ..., "position": (x, y, z), "size": (length_x, width_y, height_z)}
Cylinder: {"name": ..., "shape": "cylinder", "position": (x, y, z), "radius": r, "height": h}
Optional: "color": (r, g, b, a)   and   "gazebo": False   (don't show it in Gazebo)

WORKCELL = the fixed lab setup (table, cylinders, back wall). It is loaded automatically
by run.sh and also by every load_scene(), so it can't be forgotten.
SCENES   = the extra boxes for each experiment.
"""

GAP = 0.001  # small buffer so obstacles don't touch the table exactly

# ---------- the fixed lab setup ----------
TABLE = (3.35, 1.52, 1.0)  # x, y, z size; the robot stands at (0, -0.6) on it
CYL_RADIUS, CYL_HEIGHT = 0.15, 0.353
WALL_GAP, WALL_THICKNESS, WALL_HEIGHT = (
    0.24,
    0.02,
    2.5,
)  # wall behind the table (open side)

GRAY = (0.7, 0.7, 0.7, 1.0)
DARK_GRAY = (0.55, 0.55, 0.58, 1.0)


def _cylinder(name, x, y):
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
        "position": (0.0, 0.0, -TABLE[2] / 2),
        "size": TABLE,
        "color": GRAY,
    },
    # the cylinder under the robot (zylinder_base) is part of the robot model, not here
    _cylinder("zylinder_1", 1.5, -0.6),
    _cylinder("zylinder_2", -1.5, -0.6),
    _cylinder("zylinder_3", 0.0, 0.6),
    _cylinder("zylinder_4", 1.5, 0.6),
    _cylinder("zylinder_5", -1.5, 0.6),
    # keeps the arm from swinging out over the table edge; almost invisible in RViz, not in Gazebo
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
    """("box", [x, y, z]) or ("cylinder", [height, radius]) - MoveIt's order."""
    if obj.get("shape", "box") == "cylinder":
        return "cylinder", [float(obj["height"]), float(obj["radius"])]
    return "box", [float(v) for v in obj["size"]]


def to_obstacle(obj, frame="table_surface"):
    """Object -> the obstacle format saved in path files (and read by collision.py)."""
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
