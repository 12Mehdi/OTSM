#!/bin/bash
# ./run.sh          -> the GUI (settings, simulation, algorithm, results)
# ./run.sh rviz     -> RViz only (pretend robot)
# ./run.sh gazebo   -> Gazebo + RViz (simulated robot)
# RViz and Gazebo load the workcell (table, cylinders, back wall) automatically
# once MoveIt is up. The GUI's "Run simulation" button calls ./run.sh rviz|gazebo.
cd "$(dirname "$0")"
source ./env.sh   # ROS 2 (ROS_DISTRO, default jazzy), venv, PYTHONPATH, URDF, LIMITS

case "$1" in
    "")
        exec python3 src/otsm/gui.py
        ;;
    rviz | gazebo)
        ;;
    *)
        echo "Usage: ./run.sh [rviz | gazebo]   (no argument: the GUI)" >&2
        exit 1
        ;;
esac

colcon build
source install/setup.bash
# Full robot model (robot + gripper + payload) for the Python code (energy,
# torque limits). Only changes the tracked file if the xacro sources were changed.
ros2 run xacro xacro src/ros/fairino5_v6_moveit2_config/config/fairino5_v6_robot.urdf.xacro > "$URDF"

# Load the workcell in the background as soon as MoveIt is ready.
python3 src/otsm/scenes/scene_loader.py workcell --wait &

if [ "$1" == "gazebo" ]; then
    ros2 launch fairino_gazebo otsm_gazebo.launch.py
else
    ros2 launch fairino5_v6_moveit2_config demo.launch.py
fi
