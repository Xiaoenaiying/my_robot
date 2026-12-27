from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def launch_move_group(context):
    model = LaunchConfiguration("model").perform(context)
    sim_gripper = LaunchConfiguration("sim_gripper").perform(context)
    moveit_config = (
        MoveItConfigsBuilder("bbot_robot", package_name="bbot_arm_conifg")
        .robot_description(model, mappings={"sim_gripper": sim_gripper})
        .robot_description_semantic("config/bbot_gazebo.srdf")
        .to_moveit_configs()
    )
    return generate_move_group_launch(moveit_config).entities


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="config/bbot_real.xacro"),
        DeclareLaunchArgument("sim_gripper", default_value="false"),
        OpaqueFunction(function=launch_move_group),
    ])
