"""Show an optimized trajectory on the robot (RViz preview or Gazebo).

Role in the pipeline: step 4. Plays a trajectory exported by step 3, either as
an RViz animation or executed by the simulated controller in Gazebo.

Usage (from the repository root, after `source env.sh`):
    ./run.sh rviz                    # first: RViz + MoveIt (or ./run.sh gazebo)
    python3 src/otsm/play.py                     # menu with the latest result
    python3 src/otsm/play.py compromise          # or fastest, lowest_energy, ...
    python3 src/otsm/play.py <trajectory>.json   # any trajectory file
    ... --run <folder>               # another results folder (default: latest)
    ... --gazebo                     # move the simulated robot (default: RViz preview)
"""

import argparse
import glob
import json
import os
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from otsm.planning.path_io import RESULTS_DIR
from otsm.planning.plan_paths import get_current_joints
from otsm.trajectory.bspline import load_trajectory

ACTION = "/fairino5_controller/follow_joint_trajectory"
PICKS = ["fastest", "compromise", "lowest_energy", "lowest_jerk"]
# Max joint error [rad] allowed between the robot and the trajectory start.
START_TOLERANCE = 0.01


def latest_run():
    """Newest folder in data/results (names start with the date and time).

    Returns:
        str: Folder path. Exits with a message if there is none.
    """
    runs = sorted(
        d for d in glob.glob(os.path.join(RESULTS_DIR, "*")) if os.path.isdir(d)
    )
    if not runs:
        sys.exit(
            f"No results in {RESULTS_DIR}. "
            "Run optimize_batch.py or optimize_path.py first."
        )
    return runs[-1]


def pick_files(run):
    """The exported pick trajectories of a results folder.

    optimize_batch.py saves <pick>_path_XXX.json, optimize_path.py saves <pick>.json.

    Args:
        run: Results folder.

    Returns:
        dict: {pick name: file}. Exits if there are none.
    """
    found = {}
    for name in PICKS:
        files = glob.glob(os.path.join(run, f"{name}_path_*.json")) + glob.glob(
            os.path.join(run, f"{name}.json")
        )
        if files:
            found[name] = files[0]
    if not found:
        sys.exit(f"No fastest/compromise/... files in {run}")
    return found


def scores(run):
    """Objective values of the picks, for the menu.

    Args:
        run: Results folder.

    Returns:
        dict: {pick name: (time, energy, jerk)} from batch.json or
        pareto.json; empty if neither exists.
    """
    for summary, key in (("batch.json", "front"), ("pareto.json", "F")):
        summary_file = os.path.join(run, summary)
        if os.path.isfile(summary_file):
            with open(summary_file) as f:
                data = json.load(f)
            # Batch.json: front = list of dicts with "F"; pareto.json: F = list of rows.
            rows = [r["F"] if isinstance(r, dict) else r for r in data[key]]
            return {name: rows[i] for name, i in data["picks"].items()}
    return {}


def choose(run, wanted=None):
    """Choose the trajectory file to play.

    Args:
        run: Results folder.
        wanted: Pick name, or None to ask with a menu.

    Returns:
        str: Trajectory file. Exits on an invalid choice.
    """
    files = pick_files(run)
    print(f"Results folder: {os.path.basename(run)}")
    if wanted:
        if wanted not in files:
            sys.exit(f"'{wanted}' not in this folder. Available: {', '.join(files)}")
        return files[wanted]
    names = list(files)
    F = scores(run)
    print(f"     {'':14s}{'time[s]':>9s}{'energy[J]':>11s}{'jerk':>9s}")
    for i, name in enumerate(names, 1):
        time_s, energy, jerk = F.get(name, (float("nan"),) * 3)
        print(
            f"  {i}  {name:14s}{time_s:9.2f}{energy:11.2f}{jerk:9.3f}   "
            f"{os.path.basename(files[name])}"
        )
    answer = input(f"Which one? [1-{len(names)}]: ").strip()
    if answer in names:
        return files[answer]
    if not answer.isdigit() or not 1 <= int(answer) <= len(names):
        sys.exit("No valid choice.")
    return files[names[int(answer) - 1]]


def to_message(samples, every=0.02):
    """Trajectory (load_trajectory dict) -> ROS JointTrajectory.

    The 2 ms samples are thinned to one point about every `every` seconds;
    the controller interpolates between points, and a full-rate message would
    be needlessly large.

    Args:
        samples: Dict from bspline.load_trajectory().
        every: Approximate time between message points [s].

    Returns:
        trajectory_msgs/JointTrajectory with positions, velocities and
        accelerations.
    """
    step = max(1, int(round(every / samples["meta"]["sample_dt"])))
    last = len(samples["t"]) - 1
    indices = list(range(0, last, step)) + [last]  # always keep the end point
    msg = JointTrajectory()
    msg.joint_names = list(samples["meta"]["joint_names"])
    for k in indices:
        point = JointTrajectoryPoint()
        point.positions = samples["q"][k].tolist()
        point.velocities = samples["qd"][k].tolist()
        point.accelerations = samples["qdd"][k].tolist()
        # Integer nanoseconds, so sec/nanosec are exact.
        ns = int(round(float(samples["t"][k]) * 1e9))
        point.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
        msg.points.append(point)
    return msg


def preview(node, traj):
    """Animate the trajectory in RViz; the robot itself does not move.

    Args:
        node: rclpy node used to publish.
        traj: JointTrajectory from to_message().
    """
    pub = node.create_publisher(DisplayTrajectory, "/display_planned_path", 10)
    for _ in range(50):  # wait up to 5 s for RViz
        if pub.get_subscription_count() > 0:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        sys.exit("Nothing is listening on /display_planned_path. Is RViz running?")

    msg = DisplayTrajectory()
    msg.trajectory_start.joint_state = JointState(
        name=traj.joint_names, position=traj.points[0].positions
    )
    msg.trajectory_start.is_diff = True  # only the arm joints are given
    msg.trajectory.append(RobotTrajectory(joint_trajectory=traj))
    pub.publish(msg)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    print("Sent to RViz.")


def execute(node, traj):
    """Send the trajectory to the controller of the simulated robot.

    Refuses to run if the simulation is not running or the robot is not at
    the trajectory's start (the controller would jump to it).

    Args:
        node: rclpy node used for the action client.
        traj: JointTrajectory from to_message().
    """
    for _ in range(20):  # let the node discover the other nodes (~2 s)
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers("/clock") == 0:
        sys.exit(
            "No /clock found: Gazebo is not running (the RViz-only ./run.sh rviz has no "
            "/clock). Start it with ./run.sh gazebo, or play without --gazebo for "
            "an RViz preview. Stopped."
        )

    current = get_current_joints(traj.joint_names)
    if current is None:
        sys.exit("Could not read the current joint angles.")
    error = np.abs(np.array(current) - np.array(traj.points[0].positions))
    if error.max() > START_TOLERANCE:
        print("The robot is not at the start of the trajectory.")
        print("Start  [deg]:", np.round(np.degrees(traj.points[0].positions), 2))
        print("Robot  [deg]:", np.round(np.degrees(current), 2))
        sys.exit("Move it to the start first (or restart the simulation).")

    client = ActionClient(node, FollowJointTrajectory, ACTION)
    if not client.wait_for_server(timeout_sec=5.0):
        sys.exit(f"Controller not found: {ACTION}")

    goal = FollowJointTrajectory.Goal(trajectory=traj)
    sending = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sending)
    handle = sending.result()
    if not handle.accepted:
        sys.exit("The controller rejected the trajectory.")
    print("Moving...")
    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result)
    outcome = result.result().result
    if outcome.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
        print("Done.")
    else:
        print("Failed:", outcome.error_code, outcome.error_string)


def main():
    """Command-line entry point (see the module docstring)."""
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "file",
        nargs="?",
        default=None,
        help="trajectory .json, or fastest / compromise / lowest_energy / lowest_jerk "
        "(empty = menu with the latest result)",
    )
    parser.add_argument("--run", default=None, help="results folder (default: latest)")
    parser.add_argument(
        "--gazebo", action="store_true", help="move the simulated robot"
    )
    args = parser.parse_args()

    if args.file is None or args.file in PICKS:
        file = choose(args.run or latest_run(), args.file)
    else:
        file = args.file
    print("Playing", file)
    traj = to_message(load_trajectory(file))
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("trajectory_player")
    (execute if args.gazebo else preview)(node, traj)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
