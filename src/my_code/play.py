"""Show an exported B-spline trajectory on the robot.

Usage (start ./run.sh first, or for --gazebo: ros2 launch fairino_gazebo otsm_gazebo.launch.py):
    python3 play.py                          # choose from the LATEST result (menu)
    python3 play.py compromise               # fastest / lowest_energy / lowest_jerk / compromise
    python3 play.py compromise --run <folder>   # from another results folder
    python3 play.py <trajectory.json>        # any trajectory file
    ... --gazebo                             # move the SIMULATED robot (default: RViz preview)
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

from my_code.b_splines.bspline_traj import load_trajectory
from my_code.OMPL_planning.plan_joint_space import get_current_joints

ACTION = "/fairino5_controller/follow_joint_trajectory"
PICKS = ["fastest", "compromise", "lowest_energy", "lowest_jerk"]
RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
START_TOLERANCE = 0.01  # rad


def latest_run():
    """Newest folder in results/ (names start with the date and time)."""
    runs = sorted(
        d for d in glob.glob(os.path.join(RESULTS_DIR, "*")) if os.path.isdir(d)
    )
    if not runs:
        sys.exit(
            f"No results in {RESULTS_DIR}. Run run_batch.py or run_nsga2.py first."
        )
    return runs[-1]


def pick_files(run):
    """{pick name: file} in a results folder.
    run_batch.py saves <pick>_path_XXX.json, run_nsga2.py saves <pick>.json."""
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
    """{pick name: (time, energy, jerk)} from batch.json / pareto.json, if there."""
    for summary, key in (("batch.json", "front"), ("pareto.json", "F")):
        f = os.path.join(run, summary)
        if os.path.isfile(f):
            with open(f) as fh:
                d = json.load(fh)
            rows = [r["F"] if isinstance(r, dict) else r for r in d[key]]
            return {name: rows[i] for name, i in d["picks"].items()}
    return {}


def choose(run, wanted=None):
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
        t, e, j = F.get(name, (float("nan"),) * 3)
        print(
            f"  {i}  {name:14s}{t:9.2f}{e:11.2f}{j:9.3f}   {os.path.basename(files[name])}"
        )
    answer = input(f"Which one? [1-{len(names)}]: ").strip()
    if answer in names:
        return files[answer]
    if not answer.isdigit() or not 1 <= int(answer) <= len(names):
        sys.exit("No valid choice.")
    return files[names[int(answer) - 1]]


def to_message(s, every=0.02):
    """JSON trajectory -> ROS JointTrajectory with one point about every 0.02 s."""
    step = max(1, int(round(every / s["meta"]["sample_dt"])))
    last = len(s["t"]) - 1
    indices = list(range(0, last, step)) + [last]  # always keep the end point
    msg = JointTrajectory()
    msg.joint_names = list(s["meta"]["joint_names"])
    for k in indices:
        p = JointTrajectoryPoint()
        p.positions = s["q"][k].tolist()
        p.velocities = s["qd"][k].tolist()
        p.accelerations = s["qdd"][k].tolist()
        ns = int(round(float(s["t"][k]) * 1e9))
        p.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
        msg.points.append(p)
    return msg


def preview(node, traj):
    """Animate in RViz. The robot itself does not move."""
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
    msg.trajectory_start.is_diff = True
    msg.trajectory.append(RobotTrajectory(joint_trajectory=traj))
    pub.publish(msg)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    print("Sent to RViz.")


def execute(node, traj):
    """Send the trajectory to the controller of the simulated robot."""
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers("/clock") == 0:
        sys.exit("No /clock found, so the simulation seems not to run. Stopped.")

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
    r = result.result().result
    if r.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
        print("Done.")
    else:
        print("Failed:", r.error_code, r.error_string)


def main():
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
