from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("fairino5_v6_robot", package_name="fairino5_v6_moveit2_config")
        .planning_pipelines(
            pipelines=["ompl", "ompl_raw"],
            default_planning_pipeline="ompl",
        )
        .to_moveit_configs()
    )
    return generate_demo_launch(moveit_config)