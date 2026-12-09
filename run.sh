#!/bin/bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
# full robot model (robot + gripper + payload) for the Python code (energy, torque limits)
ros2 run xacro xacro src/frcobot_ros2/fairino5_v6_moveit2_config/config/fairino5_v6_robot.urdf.xacro > src/fr5_full.urdf
ros2 launch fairino5_v6_moveit2_config demo.launch.py
 