from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder(
            "fairino5_v6_robot", package_name="fairino5_v6_moveit2_config"
        )
        .planning_pipelines(
            pipelines=["ompl", "ompl_raw"],
            default_planning_pipeline="ompl",
        )
        .to_moveit_configs()
    )
    # send the robot pose to RViz 60x per second (MoveIt default: 4) -> smooth motion in RViz
    moveit_config.planning_scene_monitor["publish_planning_scene_hz"] = 60.0
    return generate_demo_launch(moveit_config)
