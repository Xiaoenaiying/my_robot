from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("generated_robot", package_name="bbot_arm_conifg")
        .robot_description(
            "config/bbot_gazebo.xacro",
            mappings={"sim_gripper": LaunchConfiguration("sim_gripper", default="false")},
        )
        .robot_description_semantic("config/bbot_gazebo.srdf")
        .to_moveit_configs()
    )
    return generate_move_group_launch(moveit_config)
