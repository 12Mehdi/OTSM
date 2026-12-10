"""Gazebo + MoveIt + RViz for OTSM, with the SAME robot model the planner uses.

    ros2 launch fairino_gazebo otsm_gazebo.launch.py              # Gazebo + RViz
    ros2 launch fairino_gazebo otsm_gazebo.launch.py rviz:=false  # Gazebo only

Use this INSTEAD of ./run.sh (not together with it).
Robot model: fairino5_v6_moveit2_config/config/fairino5_v6_robot.urdf.xacro with sim_gazebo:=true
(robot + gripper + 3 kg payload + table + cylinders + back wall, robot straight, start = home pose).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder

MOVEIT_PKG = "fairino5_v6_moveit2_config"
CONTROLLER = (
    "fairino5_controller"  # same name as in MoveIt, so RViz "Execute" also moves Gazebo
)


def generate_launch_description():
    gz_pkg = get_package_share_directory("fairino_gazebo")
    moveit_pkg = get_package_share_directory(MOVEIT_PKG)
    config = os.path.join(moveit_pkg, "config")

    # Gazebo finds meshes written as package://<name>/... in the parent of each share folder.
    resource_path = ":".join(
        [
            os.path.join(gz_pkg, "models"),
            os.path.dirname(get_package_share_directory("fairino_description")),
            os.path.dirname(get_package_share_directory("schnuck_fr_description")),
        ]
    )

    robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    "xacro ",
                    os.path.join(config, "fairino5_v6_robot.urdf.xacro"),
                    " sim_gazebo:=true",
                    " initial_positions_file:=",
                    os.path.join(config, "initial_positions.yaml"),
                    " gazebo_controllers:=",
                    os.path.join(config, "ros2_controllers.yaml"),
                ],
                on_stderr="ignore",  # don't stop on xacro warnings
            ),
            value_type=str,
        )
    }
    sim_time = {"use_sim_time": True}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": [
                os.path.join(gz_pkg, "world", ""),
                LaunchConfiguration("world"),
                " -r -v2",
            ]
        }.items(),
    )
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, sim_time],
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "fr5"],
    )
    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[name, "--controller-manager", "/controller_manager"],
        )

    # MoveIt + RViz (same settings as run.sh, but on simulation time)
    moveit = (
        MoveItConfigsBuilder("fairino5_v6_robot", package_name=MOVEIT_PKG)
        .planning_pipelines(
            pipelines=["ompl", "ompl_raw"], default_planning_pipeline="ompl"
        )
        .to_moveit_configs()
    )
    # send the robot pose to RViz 30x per second (MoveIt default: 4) -> smooth motion in RViz
    moveit.planning_scene_monitor["publish_planning_scene_hz"] = 60.0
    show = IfCondition(LaunchConfiguration("rviz"))
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit.to_dict(), sim_time],
        condition=show,
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", os.path.join(config, "moveit.rviz")],
        parameters=[
            moveit.robot_description,
            moveit.robot_description_semantic,
            moveit.robot_description_kinematics,
            moveit.planning_pipelines,
            moveit.joint_limits,
            sim_time,
        ],
        condition=show,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="otsm.sdf",
                description="world file from fairino_gazebo/world",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", description="also start MoveIt + RViz"
            ),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
            gazebo,
            rsp,
            clock,
            TimerAction(period=2.0, actions=[spawn]),
            TimerAction(
                period=5.0,
                actions=[spawner("joint_state_broadcaster"), spawner(CONTROLLER)],
            ),
            TimerAction(period=7.0, actions=[move_group, rviz]),
        ]
    )
